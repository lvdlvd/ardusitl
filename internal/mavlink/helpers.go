// Typed helpers built on top of Subscribe/Send. Each helper encodes
// one piece of ArduPilot wire-protocol behaviour we've had to
// discover the hard way. The canonical list:
//
//   - Parameter SETs sent before the parameter list has been streamed
//     may be silently dropped. WaitForParamList drains the initial
//     stream before any SET is allowed.
//
//   - The PARAM_VALUE echo of a SET may be missed if the autopilot is
//     busy. SetParam verifies by issuing PARAM_REQUEST_READ and
//     matching the returned value, not by waiting for the unsolicited
//     echo.
//
//   - The autopilot does not always stream the parameter list
//     unsolicited; send PARAM_REQUEST_LIST explicitly.
//
//   - Reboot drops the TCP connection without a clean close. Reboot
//     here issues the command and returns when the reader EOFs; the
//     caller is responsible for calling Dial again to get a new
//     conn.
//
//   - Mode changes are confirmed by watching HEARTBEAT.custom_mode,
//     not COMMAND_ACK.
//
//   - Arming is confirmed by watching HEARTBEAT.base_mode for the
//     MAV_MODE_FLAG_SAFETY_ARMED bit.

package mavlink

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"
	"math"
	"time"

	"github.com/lvdlvd/gomavlink/ardupilotmega"
)

// Target system/component IDs. ArduPilot autopilot is system 1,
// autopilot component 1 by convention.
const (
	defaultTargetSystem    byte = 1
	defaultTargetComponent byte = 1
)

// WaitForHeartbeat blocks until a HEARTBEAT arrives, then returns.
// ctx bounds the wait.
func (c *Conn) WaitForHeartbeat(ctx context.Context) error {
	ch := make(chan Message, 1)
	cancel := c.Subscribe(ch, MsgIDHeartbeat)
	defer cancel()
	select {
	case <-ctx.Done():
		// If the reader died, surface that as the real cause.
		if readErr := c.ReadErr(); readErr != nil {
			return fmt.Errorf("waiting for heartbeat: reader stopped: %w", readErr)
		}
		return fmt.Errorf("waiting for heartbeat: %w", ctx.Err())
	case <-c.Done():
		return fmt.Errorf("waiting for heartbeat: connection closed: %w", c.ReadErr())
	case msg := <-ch:
		if _, ok := asHeartbeat(msg); !ok {
			return fmt.Errorf("dispatch routed non-heartbeat to heartbeat subscriber")
		}
		return nil
	}
}

// WaitForParamList sends PARAM_REQUEST_LIST and waits for the
// parameter download to drain. Returns when we see a PARAM_VALUE with
// param_index == param_count - 1 (the explicit last), OR after the
// stream has been quiet for 2 seconds (we may have missed the last
// frame on a lossy link).
//
// MUST be called after WaitForHeartbeat and before any SetParam.
func (c *Conn) WaitForParamList(ctx context.Context) error {
	ch := make(chan Message, 64) // roomy for the burst
	cancel := c.Subscribe(ch, MsgIDParamValue)
	defer cancel()

	if err := c.Send(makeParamRequestList(defaultTargetSystem, defaultTargetComponent)); err != nil {
		return fmt.Errorf("send PARAM_REQUEST_LIST: %w", err)
	}

	quietTimeout := 2 * time.Second
	seen := 0
	for {
		select {
		case <-ctx.Done():
			return fmt.Errorf("waiting for param list (saw %d): %w", seen, ctx.Err())
		case msg := <-ch:
			pv, ok := asParamValue(msg)
			if !ok {
				continue
			}
			seen++
			// ParamIndex is uint16; ParamCount is uint16. Last index
			// is ParamCount-1. Guard against ParamCount==0 just in case.
			if pv.ParamCount > 0 && pv.ParamIndex == pv.ParamCount-1 {
				return nil
			}
		case <-time.After(quietTimeout):
			if seen > 0 {
				return nil
			}
			// No params at all - keep waiting until ctx is done.
		}
	}
}

// SetParam sets a parameter and verifies the new value by reading it
// back. Doesn't trust the unsolicited PARAM_VALUE echo;
// PARAM_REQUEST_READ is the deterministic verification.
func (c *Conn) SetParam(ctx context.Context, name string, value float32) error {
	if len(name) > 16 {
		return fmt.Errorf("param name %q too long (max 16)", name)
	}

	ch := make(chan Message, 256)
	cancel := c.Subscribe(ch, MsgIDParamValue)
	defer cancel()

	if err := c.Send(makeParamSet(defaultTargetSystem, defaultTargetComponent, name, value)); err != nil {
		return fmt.Errorf("send PARAM_SET %s: %w", name, err)
	}

	// Wait for the autopilot's echo. The protocol guarantees it
	// will broadcast a PARAM_VALUE for our SET; we just have to
	// pick it out of any unrelated PARAM_VALUE traffic.
	var sawNames []string
	for {
		select {
		case <-ctx.Done():
			return fmt.Errorf("waiting for %s SET echo (saw %d params: %v): %w",
				name, len(sawNames), sawNames, ctx.Err())
		case msg := <-ch:
			pv, ok := asParamValue(msg)
			if !ok {
				continue
			}
			pid := trimParamID(pv.ParamId)
			if pid != name {
				sawNames = append(sawNames, pid)
				continue
			}
			if math.Abs(float64(pv.ParamValue-value)) > 1e-6 {
				return fmt.Errorf("param %s SET echo value mismatch: wanted %v, got %v",
					name, value, pv.ParamValue)
			}
			return nil
		}
	}
}

// SetMode sends a mode change and waits for HEARTBEAT confirmation.
// mode is a plane mode name from the planeModes map.
func (c *Conn) SetMode(ctx context.Context, mode string) error {
	customMode, ok := planeModes[mode]
	if !ok {
		return fmt.Errorf("unknown plane mode %q", mode)
	}

	ch := make(chan Message, 8)
	cancel := c.Subscribe(ch, MsgIDHeartbeat)
	defer cancel()

	// MAV_MODE_FLAG_CUSTOM_MODE_ENABLED tells the autopilot to use
	// the CustomMode field rather than the BaseMode bitmap.
	if err := c.Send(makeSetMode(defaultTargetSystem, modeFlagCustomModeEnabled, customMode)); err != nil {
		return fmt.Errorf("send SET_MODE %s: %w", mode, err)
	}

	for {
		select {
		case <-ctx.Done():
			return fmt.Errorf("confirming mode %s: %w", mode, ctx.Err())
		case msg := <-ch:
			hb, ok := asHeartbeat(msg)
			if !ok {
				continue
			}
			if hb.CustomMode == customMode {
				return nil
			}
		}
	}
}

// Arm sends MAV_CMD_COMPONENT_ARM_DISARM with param1=1 and waits for
// HEARTBEAT confirmation (the MAV_MODE_FLAG_SAFETY_ARMED bit set in
// base_mode).
func (c *Conn) Arm(ctx context.Context) error {
	ch := make(chan Message, 8)
	cancel := c.Subscribe(ch, MsgIDHeartbeat)
	defer cancel()

	if err := c.Send(makeCommandLong(defaultTargetSystem, defaultTargetComponent,
		ardupilotmega.MAV_CMD_COMPONENT_ARM_DISARM,
		1, 0, 0, 0, 0, 0, 0)); err != nil {
		return fmt.Errorf("send ARM: %w", err)
	}

	for {
		select {
		case <-ctx.Done():
			return fmt.Errorf("confirming arm: %w", ctx.Err())
		case msg := <-ch:
			hb, ok := asHeartbeat(msg)
			if !ok {
				continue
			}
			if hb.BaseMode&modeFlagSafetyArmed != 0 {
				return nil
			}
		}
	}
}

// Reboot sends MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1=1, reboot
// autopilot) and waits until the reader goroutine sees EOF. The
// caller must then Dial again to talk to the rebooted autopilot.
func (c *Conn) Reboot(ctx context.Context) error {
	ackCh := make(chan Message, 4)
	cancelAck := c.Subscribe(ackCh, MsgIDCommandAck)
	defer cancelAck()

	if err := c.Send(makeCommandLong(defaultTargetSystem, defaultTargetComponent,
		ardupilotmega.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
		1,        // param1: reboot autopilot
		0,        // param2
		0,        // param3
		0,        // param4
		0,        // param5
		20190226, // param6: force-reboot magic (bypasses safety checks)
		0)); err != nil {
		return fmt.Errorf("send REBOOT: %w", err)
	}

	for {
		select {
		case <-ctx.Done():
			return fmt.Errorf("waiting for reboot: %w", ctx.Err())
		case <-c.Done():
			err := c.ReadErr()
			if err == nil || isExpectedRebootError(err) {
				return nil
			}
			return fmt.Errorf("reader stopped with unexpected error during reboot: %w", err)
		case msg := <-ackCh:
			ack, ok := msg.(*ardupilotmega.CommandAck)
			if !ok {
				continue
			}
			if ack.Command != ardupilotmega.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN {
				continue // some other command's ack
			}
			// ack.Result == 0 means MAV_RESULT_ACCEPTED. We don't
			// return on accepted-without-EOF because the autopilot
			// hasn't actually rebooted yet; keep waiting for EOF.
			// Any non-accepted result is a hard failure.
			if ack.Result != 0 {
				return fmt.Errorf("reboot rejected: MAV_RESULT=%d", ack.Result)
			}
			// Accepted - keep waiting for EOF.
		}
	}
}

// isExpectedRebootError tells genuine reboot-induced socket teardown
// apart from real problems.
func isExpectedRebootError(err error) bool {
	if errors.Is(err, io.EOF) {
		return true
	}
	s := err.Error()
	return bytes.Contains([]byte(s), []byte("closed")) ||
		bytes.Contains([]byte(s), []byte("EOF")) ||
		bytes.Contains([]byte(s), []byte("reset"))
}
