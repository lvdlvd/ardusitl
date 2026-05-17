// This file collects all references to dialect-specific
// (ardupilotmega-generated) types, constants, and message
// constructors. The rest of the package uses what's exported from
// here and never imports the dialect directly.
//
// Layout choices:
//
//   - Generated message types are named without a "Message" prefix
//     (e.g. ardupilotmega.Heartbeat, ardupilotmega.ParamSet).
//   - Generated enum types are uint32 underneath, with constants in
//     SCREAMING_SNAKE_CASE (e.g. ardupilotmega.MAV_CMD_COMPONENT_ARM_DISARM).
//   - The dialect provides a Dialect(int) Message factory used by the
//     gomavlink decoder; we re-export it via dialectFactory().
//   - There are NO MSG_ID_* constants in the generated code. IDs are
//     hardcoded in each message's ID() method. We define our own
//     constants below (matching the IDs we read off the generated
//     methods) and assert them at init.

package mavlink

import (
	"fmt"

	gomav "github.com/lvdlvd/gomavlink"
	"github.com/lvdlvd/gomavlink/ardupilotmega"
)

// dialectFactory returns the dialect's Message constructor for use
// with gomavlink.NewDecoder.
func dialectFactory() func(int) gomav.Message {
	return ardupilotmega.Dialect
}

// Message ID constants. The MAVLink wire IDs are stable; we hardcode
// them here for readability and assert them at init against the
// generated message methods, so a future dialect-renumber (extremely
// unlikely but possible) would be caught at startup rather than
// causing silent misroute.
const (
	MsgIDHeartbeat          = 0
	MsgIDSetMode            = 11
	MsgIDParamRequestRead   = 20
	MsgIDParamRequestList   = 21
	MsgIDParamValue         = 22
	MsgIDParamSet           = 23
	MsgIDMissionRequest     = 40
	MsgIDMissionCount       = 44
	MsgIDMissionClearAll    = 45
	MsgIDMissionItemReached = 46
	MsgIDMissionAck         = 47
	MsgIDMissionItemInt     = 73
	MsgIDCommandLong        = 76
	MsgIDCommandAck         = 77
)

func init() {
	checks := []struct {
		want int
		got  int
		name string
	}{
		{MsgIDHeartbeat, (&ardupilotmega.Heartbeat{}).ID(), "Heartbeat"},
		{MsgIDSetMode, (&ardupilotmega.SetMode{}).ID(), "SetMode"},
		{MsgIDParamRequestRead, (&ardupilotmega.ParamRequestRead{}).ID(), "ParamRequestRead"},
		{MsgIDParamRequestList, (&ardupilotmega.ParamRequestList{}).ID(), "ParamRequestList"},
		{MsgIDParamValue, (&ardupilotmega.ParamValue{}).ID(), "ParamValue"},
		{MsgIDParamSet, (&ardupilotmega.ParamSet{}).ID(), "ParamSet"},
		{MsgIDMissionRequest, (&ardupilotmega.MissionRequest{}).ID(), "MissionRequest"},
		{MsgIDMissionCount, (&ardupilotmega.MissionCount{}).ID(), "MissionCount"},
		{MsgIDMissionClearAll, (&ardupilotmega.MissionClearAll{}).ID(), "MissionClearAll"},
		{MsgIDMissionItemReached, (&ardupilotmega.MissionItemReached{}).ID(), "MissionItemReached"},
		{MsgIDMissionAck, (&ardupilotmega.MissionAck{}).ID(), "MissionAck"},
		{MsgIDMissionItemInt, (&ardupilotmega.MissionItemInt{}).ID(), "MissionItemInt"},
		{MsgIDCommandLong, (&ardupilotmega.CommandLong{}).ID(), "CommandLong"},
		{MsgIDCommandAck, (&ardupilotmega.CommandAck{}).ID(), "CommandAck"},
	}
	for _, c := range checks {
		if c.want != c.got {
			panic(fmt.Sprintf("dialect drift: %s expected ID %d, got %d", c.name, c.want, c.got))
		}
	}
}

// MissionRequestInt has a different message ID; some dialects don't
// generate it under that exact name. We check separately so a missing
// type generates a clearer failure.
const MsgIDMissionRequestInt = 51

func init() {
	if got := (&ardupilotmega.MissionRequestInt{}).ID(); got != MsgIDMissionRequestInt {
		panic(fmt.Sprintf("dialect drift: MissionRequestInt expected ID %d, got %d",
			MsgIDMissionRequestInt, got))
	}
}

// Plane custom mode numbers (PlaneMode is a uint32 enum in the
// dialect). Used by SetMode to translate human names.
var planeModes = map[string]uint32{
	"MANUAL":     uint32(ardupilotmega.PLANE_MODE_MANUAL),
	"CIRCLE":     uint32(ardupilotmega.PLANE_MODE_CIRCLE),
	"STABILIZE":  uint32(ardupilotmega.PLANE_MODE_STABILIZE),
	"FBWA":       uint32(ardupilotmega.PLANE_MODE_FLY_BY_WIRE_A),
	"FBWB":       uint32(ardupilotmega.PLANE_MODE_FLY_BY_WIRE_B),
	"AUTO":       uint32(ardupilotmega.PLANE_MODE_AUTO),
	"RTL":        uint32(ardupilotmega.PLANE_MODE_RTL),
	"LOITER":     uint32(ardupilotmega.PLANE_MODE_LOITER),
	"GUIDED":     uint32(ardupilotmega.PLANE_MODE_GUIDED),
	"TAKEOFF":    uint32(ardupilotmega.PLANE_MODE_TAKEOFF),
	"QSTABILIZE": uint32(ardupilotmega.PLANE_MODE_QSTABILIZE),
	"QHOVER":     uint32(ardupilotmega.PLANE_MODE_QHOVER),
	"QLOITER":    uint32(ardupilotmega.PLANE_MODE_QLOITER),
	"QLAND":      uint32(ardupilotmega.PLANE_MODE_QLAND),
}

// Mode flag bits we test on incoming Heartbeats. The Heartbeat's
// BaseMode field is typed MavModeFlag (uint32 underneath).
const (
	modeFlagSafetyArmed       = ardupilotmega.MAV_MODE_FLAG_SAFETY_ARMED
	modeFlagCustomModeEnabled = ardupilotmega.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
)

// ---------------------------------------------------------------------------
// Type-assertion helpers
// ---------------------------------------------------------------------------

func asHeartbeat(msg Message) (*ardupilotmega.Heartbeat, bool) {
	m, ok := msg.(*ardupilotmega.Heartbeat)
	return m, ok
}

func asParamValue(msg Message) (*ardupilotmega.ParamValue, bool) {
	m, ok := msg.(*ardupilotmega.ParamValue)
	return m, ok
}

func asMissionRequest(msg Message) (*ardupilotmega.MissionRequest, bool) {
	m, ok := msg.(*ardupilotmega.MissionRequest)
	return m, ok
}

func asMissionRequestInt(msg Message) (*ardupilotmega.MissionRequestInt, bool) {
	m, ok := msg.(*ardupilotmega.MissionRequestInt)
	return m, ok
}

func asMissionAck(msg Message) (*ardupilotmega.MissionAck, bool) {
	m, ok := msg.(*ardupilotmega.MissionAck)
	return m, ok
}

// ---------------------------------------------------------------------------
// Message constructors
//
// All target system/component arguments are filled here; outbound
// commands typically go to (defaultTargetSystem, defaultTargetComponent)
// defined in helpers.go.
// ---------------------------------------------------------------------------

func makeParamRequestList(targetSys, targetComp byte) Message {
	return &ardupilotmega.ParamRequestList{
		TargetSystem:    targetSys,
		TargetComponent: targetComp,
	}
}

func makeParamRequestRead(targetSys, targetComp byte, name string) Message {
	var n [16]byte
	copy(n[:], name)
	return &ardupilotmega.ParamRequestRead{
		TargetSystem:    targetSys,
		TargetComponent: targetComp,
		ParamId:         n,
		ParamIndex:      -1, // -1 = "use ParamId field, not index"
	}
}

func makeParamSet(targetSys, targetComp byte, name string, value float32) Message {
	var n [16]byte
	copy(n[:], name)
	return &ardupilotmega.ParamSet{
		TargetSystem:    targetSys,
		TargetComponent: targetComp,
		ParamId:         n,
		ParamValue:      value,
		ParamType:       ardupilotmega.MAV_PARAM_TYPE_REAL32,
	}
}

func makeCommandLong(targetSys, targetComp byte, cmd ardupilotmega.MavCmd,
	p1, p2, p3, p4, p5, p6, p7 float32) Message {
	return &ardupilotmega.CommandLong{
		TargetSystem:    targetSys,
		TargetComponent: targetComp,
		Command:         cmd,
		Confirmation:    0,
		Param1:          p1, Param2: p2, Param3: p3, Param4: p4,
		Param5: p5, Param6: p6, Param7: p7,
	}
}

// makeSetMode constructs SET_MODE. The base mode field is typed
// MavMode (a different enum from MavModeFlag), but the underlying
// byte value is the same; we cast the flag we want into MavMode.
func makeSetMode(targetSys byte, baseMode ardupilotmega.MavModeFlag, customMode uint32) Message {
	return &ardupilotmega.SetMode{
		TargetSystem: targetSys,
		BaseMode:     ardupilotmega.MavMode(baseMode),
		CustomMode:   customMode,
	}
}

// trimParamID returns a [16]byte ParamId as a clean Go string,
// stopping at the first NUL byte.
func trimParamID(raw [16]byte) string {
	for i, b := range raw {
		if b == 0 {
			return string(raw[:i])
		}
	}
	return string(raw[:])
}
