// Package mavlink wraps github.com/lvdlvd/gomavlink to provide a
// connection abstraction tailored to the ardusitl test harness.
//
// The package handles:
//
//   - TCP connection lifecycle (Connect, Close).
//   - A background reader goroutine that decodes incoming frames and
//     dispatches them to subscribers indexed by message ID.
//   - A subscription primitive (Subscribe) where the caller owns the
//     channel and may route multiple message IDs into it, simplifying
//     the common case of a goroutine that wants to react to several
//     kinds of message in a single select / type-switch.
//   - Typed helpers (SetParam, WaitForParamList, SetMode, Arm, Reboot)
//     that encode the ArduPilot quirks we discovered the hard way.
//     See the comment block in helpers.go for the canonical list.
//
// The package does not import lvdlvd/gomavlink directly. Instead it
// declares Message, Encoder, and Decoder interfaces matching the
// gomavlink surface, and an adapter file (gomavlink_adapter.go)
// instantiates them with real gomavlink types. This keeps the package
// testable without the wire protocol library and isolates any future
// gomavlink API drift to one file.
package mavlink

import (
	"context"
	"errors"
	"fmt"
	"io"
	"net"
	"sync"
	"time"
)

// Message is the interface satisfied by every gomavlink-generated
// message type. We re-declare it here so the package doesn't have a
// hard dependency on gomavlink for testing; the real gomavlink.Message
// interface satisfies this one.
//
// Note we only require ID() for dispatch; encoding/decoding happens
// via the Encoder/Decoder interfaces below.
type Message interface {
	ID() int
}

// Encoder writes one MAVLink message to an underlying stream.
// gomavlink's Encoder satisfies this.
type Encoder interface {
	Encode(msg Message) error
}

// Decoder reads one MAVLink message from an underlying stream.
// gomavlink's Decoder satisfies this. On a clean EOF Decode must
// return io.EOF.
//
// Resync attempts to recover from a sync-loss error (e.g.
// ErrMustSync, ErrBadCRC) by discarding bytes until the next valid
// STX. Implementations that can't resync should make this a no-op
// that returns the input error; the read loop will then exit as
// before.
type Decoder interface {
	Decode() (Message, error)
	Resync() error
}

// EncoderFactory and DecoderFactory let callers (and tests) plug in
// alternative codec implementations. The gomavlink_adapter.go file
// provides the production implementations.
type EncoderFactory func(w io.Writer) Encoder
type DecoderFactory func(r io.Reader) Decoder

// Conn is a logical MAVLink connection over a single net.Conn.
// A Conn owns one reader goroutine; closing the Conn (or the underlying
// connection EOF'ing) terminates it.
//
// Conn is safe for concurrent use: Send may be called from multiple
// goroutines, and Subscribe / cancel may be called concurrently with
// message dispatch.
type Conn struct {
	tcp     net.Conn
	enc     Encoder
	dec     Decoder

	// writeMu serialises Send. The encoder is not assumed to be
	// reentrant.
	writeMu sync.Mutex

	// subMu protects subs and closed.
	subMu  sync.Mutex
	subs   map[int][]chan<- Message
	closed bool

	// done is closed when the reader exits (EOF or explicit Close).
	done chan struct{}

	// readErr captures the reason the reader stopped (typically io.EOF
	// on Close or reboot, but may be a decode error). Read after done
	// is closed.
	readErr error
}

// ConnectOptions configures a new connection. Either Address (for a
// TCP dial) or NetConn (for a pre-established connection, useful in
// tests) must be set. Encoder / Decoder factories default to the
// gomavlink-backed ones in gomavlink_adapter.go but may be overridden.
type ConnectOptions struct {
	Address        string
	DialTimeout    time.Duration
	NetConn        net.Conn         // overrides Address if set
	EncoderFactory EncoderFactory   // defaults to gomavlinkEncoderFactory
	DecoderFactory DecoderFactory   // defaults to gomavlinkDecoderFactory
}

// Connect establishes a MAVLink connection. With Address set, it dials
// the given TCP endpoint with DialTimeout (default 30s). With NetConn
// set, it adopts the provided connection.
//
// The reader goroutine starts before Connect returns; messages begin
// arriving on subscribers immediately after.
//
// Connect does NOT wait for a heartbeat. Callers wanting to confirm
// the autopilot is talking should call WaitForHeartbeat next.
func Connect(ctx context.Context, opts ConnectOptions) (*Conn, error) {
	var nc net.Conn
	var err error

	if opts.NetConn != nil {
		nc = opts.NetConn
	} else if opts.Address != "" {
		timeout := opts.DialTimeout
		if timeout == 0 {
			timeout = 30 * time.Second
		}
		dialCtx, cancel := context.WithTimeout(ctx, timeout)
		defer cancel()
		d := net.Dialer{}
		nc, err = d.DialContext(dialCtx, "tcp", opts.Address)
		if err != nil {
			return nil, fmt.Errorf("dial %s: %w", opts.Address, err)
		}
	} else {
		return nil, errors.New("ConnectOptions: must set Address or NetConn")
	}

	encFactory := opts.EncoderFactory
	if encFactory == nil {
		return nil, errors.New("ConnectOptions.EncoderFactory is required")
	}
	decFactory := opts.DecoderFactory
	if decFactory == nil {
		return nil, errors.New("ConnectOptions.DecoderFactory is required")
	}

	c := &Conn{
		tcp:  nc,
		enc:  encFactory(nc),
		dec:  decFactory(nc),
		subs: make(map[int][]chan<- Message),
		done: make(chan struct{}),
	}
	go c.readLoop()
	return c, nil
}

// Close terminates the connection. The reader goroutine exits;
// subscribers receive no further messages but their channels are NOT
// closed by Conn (the caller owns those).
func (c *Conn) Close() error {
	c.subMu.Lock()
	c.closed = true
	c.subMu.Unlock()
	// Closing the TCP socket makes the reader's Decode return EOF / error.
	return c.tcp.Close()
}

// Done returns a channel closed when the reader goroutine exits.
// After Done is closed, ReadErr returns the cause.
func (c *Conn) Done() <-chan struct{} { return c.done }

// ReadErr is the error that terminated the reader goroutine. Returns
// nil before the reader has exited, io.EOF for a clean close, or some
// other error for a decode failure.
func (c *Conn) ReadErr() error {
	select {
	case <-c.done:
		return c.readErr
	default:
		return nil
	}
}

// Send writes a single message to the wire. Safe to call concurrently
// from multiple goroutines.
func (c *Conn) Send(msg Message) error {
	c.writeMu.Lock()
	defer c.writeMu.Unlock()
	if err := c.enc.Encode(msg); err != nil {
		return fmt.Errorf("encode msg %d: %w", msg.ID(), err)
	}
	return nil
}

// Subscribe routes messages whose ID is in msgIDs to ch. The caller
// owns ch - its allocation, its buffer capacity, and its eventual
// close. Multiple Subscribe calls may use the same channel for
// different sets of IDs; the cancel returned by each only undoes that
// subscription. If ch is full when a matching message arrives, the
// message is DROPPED rather than blocking the reader.
//
// Subscribe after Close is a no-op returning a no-op cancel.
func (c *Conn) Subscribe(ch chan<- Message, msgIDs ...int) (cancel func()) {
	c.subMu.Lock()
	defer c.subMu.Unlock()
	if c.closed {
		return func() {}
	}
	for _, id := range msgIDs {
		c.subs[id] = append(c.subs[id], ch)
	}
	// Capture msgIDs by value (the variadic slice is fine to hold; it
	// won't be reused by the caller).
	ids := msgIDs
	return func() {
		c.subMu.Lock()
		defer c.subMu.Unlock()
		for _, id := range ids {
			list := c.subs[id]
			// Remove the first occurrence of ch from this id's list.
			// We compare channel values by sending interface equality;
			// since chan<- Message has the same underlying value as
			// the chan we stored, this works.
			for i, sub := range list {
				if sub == ch {
					c.subs[id] = append(list[:i], list[i+1:]...)
					break
				}
			}
		}
	}
}

// readLoop reads frames from the decoder and dispatches them to
// subscribers. It runs until Decode returns an error that isn't
// recoverable by Resync (typically io.EOF on Close or remote
// reboot).
//
// Transient sync-loss errors (a single garbage byte where an STX
// was expected, a bad CRC, etc.) trigger a resync and the loop
// continues. Without this, a single corrupted byte on the wire
// kills the connection - which has been observed in practice when
// the autopilot emits non-MAVLink text on the same TCP socket
// during boot or shutdown.
func (c *Conn) readLoop() {
	defer close(c.done)
	for {
		msg, err := c.dec.Decode()
		if err != nil {
			// Try to resync. If that also fails, give up.
			if rerr := c.dec.Resync(); rerr != nil {
				c.readErr = err
				return
			}
			// Resync succeeded; continue reading.
			continue
		}
		c.dispatch(msg)
	}
}

// dispatch sends msg to every subscriber for msg.ID(). Non-blocking;
// full subscriber channels lose this message.
func (c *Conn) dispatch(msg Message) {
	c.subMu.Lock()
	// Snapshot the subscribers under the lock so we can release it
	// before doing any sends - sends are non-blocking but we still
	// don't want to hold the lock across them.
	list := c.subs[msg.ID()]
	if len(list) == 0 {
		c.subMu.Unlock()
		return
	}
	snapshot := make([]chan<- Message, len(list))
	copy(snapshot, list)
	c.subMu.Unlock()

	for _, ch := range snapshot {
		select {
		case ch <- msg:
		default:
			// Subscriber channel full; drop this message for that
			// subscriber. Deliberate - never block the reader.
		}
	}
}
