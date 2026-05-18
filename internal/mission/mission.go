// Package mission parses QGC WPL 110 waypoint files and uploads them
// to an ArduPilot autopilot over MAVLink.
//
// The package has two responsibilities, kept separate:
//
//   - Parse: turn a .waypoints file on disk into a slice of Items.
//     Pure, no I/O beyond reading the file. Unit-testable.
//
//   - Upload: drive the MAVLink mission-upload protocol against a
//     connection abstracted by the Conn interface. The Conn
//     interface captures exactly what the protocol needs - send
//     these specific messages, subscribe to those specific incoming
//     types - so the package compiles without the real MAVLink
//     bindings and can be exercised against a fake Conn in tests.
//
// The QGC WPL 110 format is one header line "QGC WPL 110" followed by
// one tab-separated row per item:
//
//	INDEX  CURRENT  FRAME  COMMAND  P1  P2  P3  P4  LAT  LON  ALT  AUTOCONTINUE
//
// Index 0 is conventionally the home position and the autopilot may or
// may not respect it; we parse and send it anyway and let the autopilot
// decide.
package mission

import (
	"bufio"
	"context"
	"fmt"
	"math"
	"os"
	"strconv"
	"strings"
)

// Item is a single mission entry. Field semantics follow the MAVLink
// MISSION_ITEM_INT message: X and Y are latitude and longitude in
// 1e7-degree fixed point, Z is altitude in metres, the meaning of
// Param1..4 depends on Command.
//
// This type intentionally mirrors MISSION_ITEM_INT (not MISSION_ITEM)
// because INT is the canonical form for ArduPilot and storing in
// floats loses precision at the seventh decimal.
type Item struct {
	Seq          uint16
	Frame        uint8 // MAV_FRAME_*
	Command      uint16
	Current      uint8 // 0 or 1
	AutoContinue uint8 // 0 or 1
	Param1       float32
	Param2       float32
	Param3       float32
	Param4       float32
	X            int32   // lat * 1e7
	Y            int32   // lon * 1e7
	Z            float32 // altitude, metres
}

// Parse reads a QGC WPL 110 file and returns its items in file order.
// Item.Seq is taken from the file's index column (and is expected to
// match the row position).
func Parse(path string) ([]Item, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", path, err)
	}
	defer f.Close()

	scanner := bufio.NewScanner(f)
	// 1 MiB line buffer is overkill for WPL but cheap; default 64 KiB
	// is also fine here. Leaving default.

	var items []Item
	lineNo := 0
	headerSeen := false
	for scanner.Scan() {
		lineNo++
		line := strings.TrimSpace(scanner.Text())
		if line == "" {
			continue
		}
		if !headerSeen {
			if !strings.HasPrefix(line, "QGC WPL 110") {
				return nil, fmt.Errorf("%s:%d: missing or wrong header (got %q, expected \"QGC WPL 110\")", path, lineNo, line)
			}
			headerSeen = true
			continue
		}
		item, err := parseRow(line)
		if err != nil {
			return nil, fmt.Errorf("%s:%d: %w", path, lineNo, err)
		}
		items = append(items, item)
	}
	if err := scanner.Err(); err != nil {
		return nil, fmt.Errorf("read %s: %w", path, err)
	}
	if !headerSeen {
		return nil, fmt.Errorf("%s: empty or missing header", path)
	}
	if len(items) == 0 {
		return nil, fmt.Errorf("%s: no items", path)
	}
	return items, nil
}

// parseRow parses one tab-separated WPL data row.
//
// Columns:
//
//	0: INDEX        - integer, becomes Item.Seq
//	1: CURRENT      - 0 or 1
//	2: FRAME        - MAV_FRAME_* integer (typically 3 = GLOBAL_RELATIVE_ALT)
//	3: COMMAND      - MAV_CMD_* integer (16=WAYPOINT, 22=TAKEOFF, 20=RTL, ...)
//	4-7: PARAM1..4  - command-specific float parameters
//	8: LAT          - decimal degrees, converted to int32 * 1e7
//	9: LON          - decimal degrees, converted to int32 * 1e7
//	10: ALT         - metres, kept as float32
//	11: AUTOCONTINUE - 0 or 1
//
// We accept either tab or whitespace separators (some editors mangle
// tabs); strings.Fields handles both.
func parseRow(line string) (Item, error) {
	fields := strings.Fields(line)
	if len(fields) != 12 {
		return Item{}, fmt.Errorf("expected 12 columns, got %d: %q", len(fields), line)
	}

	var it Item

	// Helper closures keep the field-by-field parsing readable.
	parseUint := func(idx int, bits int, name string) (uint64, error) {
		v, err := strconv.ParseUint(fields[idx], 10, bits)
		if err != nil {
			return 0, fmt.Errorf("column %d (%s): %w", idx, name, err)
		}
		return v, nil
	}
	parseFloat := func(idx int, name string) (float64, error) {
		v, err := strconv.ParseFloat(fields[idx], 64)
		if err != nil {
			return 0, fmt.Errorf("column %d (%s): %w", idx, name, err)
		}
		return v, nil
	}

	seq, err := parseUint(0, 16, "INDEX")
	if err != nil {
		return Item{}, err
	}
	it.Seq = uint16(seq)

	cur, err := parseUint(1, 8, "CURRENT")
	if err != nil {
		return Item{}, err
	}
	it.Current = uint8(cur)

	frame, err := parseUint(2, 8, "FRAME")
	if err != nil {
		return Item{}, err
	}
	it.Frame = uint8(frame)

	cmd, err := parseUint(3, 16, "COMMAND")
	if err != nil {
		return Item{}, err
	}
	it.Command = uint16(cmd)

	for i := 0; i < 4; i++ {
		v, err := parseFloat(4+i, fmt.Sprintf("PARAM%d", i+1))
		if err != nil {
			return Item{}, err
		}
		switch i {
		case 0:
			it.Param1 = float32(v)
		case 1:
			it.Param2 = float32(v)
		case 2:
			it.Param3 = float32(v)
		case 3:
			it.Param4 = float32(v)
		}
	}

	lat, err := parseFloat(8, "LAT")
	if err != nil {
		return Item{}, err
	}
	lon, err := parseFloat(9, "LON")
	if err != nil {
		return Item{}, err
	}
	it.X = degreesToE7(lat)
	it.Y = degreesToE7(lon)

	alt, err := parseFloat(10, "ALT")
	if err != nil {
		return Item{}, err
	}
	it.Z = float32(alt)

	ac, err := parseUint(11, 8, "AUTOCONTINUE")
	if err != nil {
		return Item{}, err
	}
	it.AutoContinue = uint8(ac)

	return it, nil
}

// degreesToE7 converts decimal degrees to int32 * 1e7. Uses round-half-
// to-even via math.Round (which rounds half away from zero, but for
// coordinates the bias is irrelevant).
func degreesToE7(deg float64) int32 {
	scaled := math.Round(deg * 1e7)
	if scaled > math.MaxInt32 {
		return math.MaxInt32
	}
	if scaled < math.MinInt32 {
		return math.MinInt32
	}
	return int32(scaled)
}

// ---------------------------------------------------------------------------
// Upload protocol
// ---------------------------------------------------------------------------

// MissionRequest is delivered by the autopilot to ask for the item at
// the given Seq during an upload. Both MISSION_REQUEST (deprecated)
// and MISSION_REQUEST_INT use this same shape; the IsInt field tells
// us which form to reply with.
type MissionRequest struct {
	Seq   uint16
	IsInt bool // true if MISSION_REQUEST_INT, false if MISSION_REQUEST
}

// MissionAck is the autopilot's final response to an upload.
type MissionAck struct {
	Type uint8 // MAV_MISSION_ACCEPTED == 0; non-zero indicates an error
}

// Conn is what mission.Upload needs from a MAVLink connection. The
// real mavlink package will implement this; tests can use a fake.
//
// The methods are intentionally specific (one per protocol message)
// rather than a generic Send(msg)/Recv() pair, because that keeps the
// upload code free of MAVLink-specific message construction and lets
// the mavlink package handle the wire-level details.
type Conn interface {
	// SendMissionCount tells the autopilot how many items will follow.
	SendMissionCount(count uint16) error

	// SendMissionItemInt sends one item in the INT form, used for
	// MISSION_REQUEST_INT.
	SendMissionItemInt(item Item) error

	// SendMissionItem sends one item in the float (deprecated) form,
	// used for MISSION_REQUEST. The implementation converts the int32
	// X, Y back to float degrees.
	SendMissionItem(item Item) error

	// SendMissionClearAll clears any existing mission before upload.
	SendMissionClearAll() error

	// NextMissionRequest returns the next MISSION_REQUEST or
	// MISSION_REQUEST_INT from the autopilot, or the MissionAck that
	// terminates the upload. Exactly one of *MissionRequest or
	// *MissionAck is non-nil on success. Blocks until ctx is done or
	// one is received.
	NextMissionRequest(ctx context.Context) (*MissionRequest, *MissionAck, error)
}

// Upload performs the MAVLink mission-upload protocol:
//
//  1. Clear any existing mission.
//  2. Send MISSION_COUNT with the new item count.
//  3. For each item the autopilot requests via MISSION_REQUEST or
//     MISSION_REQUEST_INT, send the corresponding mission item in the
//     matching form.
//  4. Receive MISSION_ACK and check its status code.
//
// The number of items requested should equal len(items), but the
// autopilot drives the protocol - we follow its requests rather than
// pushing items proactively. If the autopilot requests the same item
// twice (rare but possible on packet loss) we resend; if it requests
// an out-of-range Seq we return an error.
//
// ctx must be honored - the upload is bounded by it. Typical timeouts
// are 30 seconds for a small mission.
func Upload(ctx context.Context, conn Conn, items []Item) error {
	if len(items) == 0 {
		return fmt.Errorf("nothing to upload")
	}
	if len(items) > math.MaxUint16 {
		return fmt.Errorf("too many items: %d (max %d)", len(items), math.MaxUint16)
	}

	// We deliberately do NOT send MISSION_CLEAR_ALL first: sending
	// MISSION_COUNT implicitly tells the autopilot to discard any
	// existing mission and prepare to receive a new one. The CLEAR_ALL
	// path produced its own MISSION_ACK which raced with the
	// subscription that NextMissionRequest sets up, causing the upload
	// to misread the CLEAR_ALL ACK as a premature ACK for the new
	// mission.

	count := uint16(len(items))
	if err := conn.SendMissionCount(count); err != nil {
		return fmt.Errorf("send mission count: %w", err)
	}

	sent := make(map[uint16]bool)
	for len(sent) < int(count) {
		req, ack, err := conn.NextMissionRequest(ctx)
		if err != nil {
			return fmt.Errorf("receive request: %w", err)
		}
		if ack != nil {
			// Premature ack - we haven't sent everything yet.
			return fmt.Errorf("got MISSION_ACK type=%d before all items sent (%d/%d)", ack.Type, len(sent), count)
		}
		if req.Seq >= count {
			return fmt.Errorf("autopilot requested out-of-range item %d (have %d)", req.Seq, count)
		}
		item := items[req.Seq]
		// Ensure the item's Seq matches the request - the autopilot
		// uses the Seq field on the message it receives.
		item.Seq = req.Seq

		if req.IsInt {
			if err := conn.SendMissionItemInt(item); err != nil {
				return fmt.Errorf("send item %d (int): %w", req.Seq, err)
			}
		} else {
			if err := conn.SendMissionItem(item); err != nil {
				return fmt.Errorf("send item %d (float): %w", req.Seq, err)
			}
		}
		sent[req.Seq] = true
	}

	// Wait for the terminating ACK.
	req, ack, err := conn.NextMissionRequest(ctx)
	if err != nil {
		return fmt.Errorf("waiting for ack: %w", err)
	}
	if req != nil {
		// Some autopilots send an extra request after the last item;
		// treat anything in-range as a duplicate and re-send, anything
		// out-of-range as the spurious post-completion request that
		// some versions emit.
		if int(req.Seq) < int(count) {
			// Duplicate request after we thought we were done; resend.
			item := items[req.Seq]
			item.Seq = req.Seq
			if req.IsInt {
				if err := conn.SendMissionItemInt(item); err != nil {
					return fmt.Errorf("resend item %d: %w", req.Seq, err)
				}
			} else {
				if err := conn.SendMissionItem(item); err != nil {
					return fmt.Errorf("resend item %d: %w", req.Seq, err)
				}
			}
			// And try once more for the ack.
			_, ack, err = conn.NextMissionRequest(ctx)
			if err != nil {
				return fmt.Errorf("waiting for ack after resend: %w", err)
			}
		}
	}
	if ack == nil {
		return fmt.Errorf("no MISSION_ACK received")
	}
	// MAV_MISSION_ACCEPTED == 0 in the MAV_MISSION_RESULT enum.
	if ack.Type != 0 {
		return fmt.Errorf("mission upload rejected: MAV_MISSION_RESULT=%d", ack.Type)
	}
	return nil
}
