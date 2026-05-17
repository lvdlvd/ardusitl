// This file is the only place in the package that imports
// github.com/lvdlvd/gomavlink directly. The Message, Encoder, and
// Decoder interfaces declared in conn.go are abstracted to allow
// testing without the wire protocol library; this file wires them up
// to the real implementations.
//
// If lvdlvd/gomavlink's API changes, the entirety of the breakage
// should land in this file.

package mavlink

import (
	"context"
	"io"

	gomav "github.com/lvdlvd/gomavlink"
)

// GCS identity used in outgoing frames. Conventional GCS sysId is 255,
// componentId 190 (MAV_COMP_ID_MISSIONPLANNER). LinkId is 0 since we
// run a single TCP connection.
const (
	gcsSysID  byte = 255
	gcsCompID byte = 190
	gcsLinkID byte = 0
)

// gomavlinkEncoderFactory adapts gomav.Encoder to our local Encoder
// interface.
func gomavlinkEncoderFactory(w io.Writer) Encoder {
	enc := gomav.NewEncoder(w, gomav.Stream(gcsSysID, gcsCompID, gcsLinkID))
	// Default protocol is V2 unsigned per gomav's docs; explicit for
	// clarity.
	enc.Protocol = gomav.V2
	return &gomavlinkEncoderAdapter{enc: enc}
}

// gomavlinkDecoderFactory adapts gomav.Decoder. NewDecoder requires
// the dialect factory function so it knows which messages to
// construct on receive.
func gomavlinkDecoderFactory(r io.Reader) Decoder {
	return &gomavlinkDecoderAdapter{dec: gomav.NewDecoder(r, dialectFactory())}
}

// Dial connects to the given TCP address using the gomavlink codec
// factories. This is the canonical way for ardusitl callers to open
// a connection; Connect with explicit factories is for tests with
// fake codecs.
func Dial(ctx context.Context, address string) (*Conn, error) {
	return Connect(ctx, ConnectOptions{
		Address:        address,
		EncoderFactory: gomavlinkEncoderFactory,
		DecoderFactory: gomavlinkDecoderFactory,
	})
}

// ---------------------------------------------------------------------------
// Encoder adapter
// ---------------------------------------------------------------------------

type gomavlinkEncoderAdapter struct {
	enc *gomav.Encoder
}

func (a *gomavlinkEncoderAdapter) Encode(msg Message) error {
	gm, ok := msg.(gomav.Message)
	if !ok {
		return errNotAGomavMessage
	}
	return a.enc.Encode(gm)
}

// ---------------------------------------------------------------------------
// Decoder adapter
// ---------------------------------------------------------------------------

type gomavlinkDecoderAdapter struct {
	dec *gomav.Decoder
}

func (a *gomavlinkDecoderAdapter) Decode() (Message, error) {
	// gomav.Decoder.Decode returns (Message, StreamID, error). We
	// discard the StreamID for now - we only run one autopilot per
	// connection and don't multiplex by sysid.
	msg, _, err := a.dec.Decode()
	if err != nil {
		return nil, err
	}
	return msg, nil
}

// Resync discards bytes until the next valid STX marker. Used to
// recover from a single garbage byte / bad CRC without tearing down
// the connection.
func (a *gomavlinkDecoderAdapter) Resync() error {
	_, err := a.dec.Resync()
	return err
}

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

type adapterError string

func (e adapterError) Error() string { return string(e) }

const errNotAGomavMessage = adapterError("encoder received a non-gomavlink Message; use a custom EncoderFactory for tests")
