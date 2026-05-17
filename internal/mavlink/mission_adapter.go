// Adapter wiring *Conn into the mission.Conn interface. The mission
// package defined its required surface from the consumer side; this
// file is the production implementation.

package mavlink

import (
	"context"
	"fmt"

	"github.com/lvdlvd/gomavlink/ardupilotmega"

	"github.com/lvdlvd/ardusitl/internal/mission"
)

// MissionAdapter wraps a *Conn so it satisfies mission.Conn.
//
//	adapter := mavlink.NewMissionAdapter(conn)
//	err := mission.Upload(ctx, adapter, items)
type MissionAdapter struct {
	conn *Conn
}

// NewMissionAdapter returns an adapter satisfying mission.Conn.
func NewMissionAdapter(c *Conn) *MissionAdapter {
	return &MissionAdapter{conn: c}
}

// Compile-time assertion that we satisfy mission.Conn.
var _ mission.Conn = (*MissionAdapter)(nil)

func (a *MissionAdapter) SendMissionClearAll() error {
	msg := &ardupilotmega.MissionClearAll{
		TargetSystem:    defaultTargetSystem,
		TargetComponent: defaultTargetComponent,
		MissionType:     ardupilotmega.MAV_MISSION_TYPE_MISSION,
	}
	return a.conn.Send(msg)
}

func (a *MissionAdapter) SendMissionCount(count uint16) error {
	msg := &ardupilotmega.MissionCount{
		TargetSystem:    defaultTargetSystem,
		TargetComponent: defaultTargetComponent,
		Count:           count,
		MissionType:     ardupilotmega.MAV_MISSION_TYPE_MISSION,
	}
	return a.conn.Send(msg)
}

func (a *MissionAdapter) SendMissionItemInt(item mission.Item) error {
	msg := &ardupilotmega.MissionItemInt{
		TargetSystem:    defaultTargetSystem,
		TargetComponent: defaultTargetComponent,
		Seq:             item.Seq,
		Frame:           ardupilotmega.MavFrame(item.Frame),
		Command:         ardupilotmega.MavCmd(item.Command),
		Current:         item.Current,
		Autocontinue:    item.AutoContinue,
		Param1:          item.Param1,
		Param2:          item.Param2,
		Param3:          item.Param3,
		Param4:          item.Param4,
		X:               item.X,
		Y:               item.Y,
		Z:               item.Z,
		MissionType:     ardupilotmega.MAV_MISSION_TYPE_MISSION,
	}
	return a.conn.Send(msg)
}

// SendMissionItem converts the int32 X/Y (1e7-degree fixed point) back
// to float32 degrees for the deprecated MISSION_ITEM form. This loses
// precision in the seventh decimal, which the deprecated form does
// anyway by design.
func (a *MissionAdapter) SendMissionItem(item mission.Item) error {
	msg := &ardupilotmega.MissionItem{
		TargetSystem:    defaultTargetSystem,
		TargetComponent: defaultTargetComponent,
		Seq:             item.Seq,
		Frame:           ardupilotmega.MavFrame(item.Frame),
		Command:         ardupilotmega.MavCmd(item.Command),
		Current:         item.Current,
		Autocontinue:    item.AutoContinue,
		Param1:          item.Param1,
		Param2:          item.Param2,
		Param3:          item.Param3,
		Param4:          item.Param4,
		X:               float32(item.X) / 1e7,
		Y:               float32(item.Y) / 1e7,
		Z:               item.Z,
		MissionType:     ardupilotmega.MAV_MISSION_TYPE_MISSION,
	}
	return a.conn.Send(msg)
}

// NextMissionRequest subscribes to all three relevant message types
// on one channel, returns whichever arrives first.
func (a *MissionAdapter) NextMissionRequest(ctx context.Context) (*mission.MissionRequest, *mission.MissionAck, error) {
	ch := make(chan Message, 4)
	cancel := a.conn.Subscribe(ch,
		MsgIDMissionRequest,
		MsgIDMissionRequestInt,
		MsgIDMissionAck)
	defer cancel()

	select {
	case <-ctx.Done():
		return nil, nil, ctx.Err()
	case msg := <-ch:
		if m, ok := asMissionRequest(msg); ok {
			return &mission.MissionRequest{Seq: m.Seq, IsInt: false}, nil, nil
		}
		if m, ok := asMissionRequestInt(msg); ok {
			return &mission.MissionRequest{Seq: m.Seq, IsInt: true}, nil, nil
		}
		if m, ok := asMissionAck(msg); ok {
			// MissionAck.Type is MavMissionResult (uint32 underneath).
			// mission.MissionAck.Type is uint8. Truncate - the wire
			// value fits in a byte (the enum doesn't go beyond
			// MAV_MISSION_OPERATION_CANCELLED = 15 or so).
			return nil, &mission.MissionAck{Type: uint8(m.Type)}, nil
		}
		return nil, nil, fmt.Errorf("unexpected message id %d on mission subscription", msg.ID())
	}
}
