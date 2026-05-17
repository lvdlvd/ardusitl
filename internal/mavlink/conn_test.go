package mavlink

import (
	"context"
	"errors"
	"io"
	"net"
	"sync"
	"testing"
	"time"
)

// ---------------------------------------------------------------------------
// Test infrastructure: fake Message, fake Encoder, fake Decoder.
//
// We test Conn's machinery against these fakes rather than gomavlink,
// so the tests exercise the dispatch logic without dragging in real
// MAVLink encoding. The gomavlink_adapter.go and mission_adapter.go
// files require lvdlvd/gomavlink to compile and are exercised by
// integration tests against real SITL.
// ---------------------------------------------------------------------------

type fakeMsg struct {
	id      int
	payload string // arbitrary identifier so tests can tell instances apart
}

func (m *fakeMsg) ID() int { return m.id }

// fakeChannelTransport is a bidirectional pipe of fakeMsg values
// shared between a fake encoder and a fake decoder.
type fakeChannelTransport struct {
	ch     chan *fakeMsg
	closed chan struct{}
	once   sync.Once
}

func newFakeTransport(bufSize int) *fakeChannelTransport {
	return &fakeChannelTransport{
		ch:     make(chan *fakeMsg, bufSize),
		closed: make(chan struct{}),
	}
}

func (t *fakeChannelTransport) Close() {
	t.once.Do(func() { close(t.closed) })
}

type fakeEncoder struct {
	t *fakeChannelTransport
}

func (e *fakeEncoder) Encode(msg Message) error {
	fm, ok := msg.(*fakeMsg)
	if !ok {
		return errors.New("fakeEncoder requires *fakeMsg")
	}
	select {
	case e.t.ch <- fm:
		return nil
	case <-e.t.closed:
		return io.ErrClosedPipe
	}
}

type fakeDecoder struct {
	t *fakeChannelTransport
}

func (d *fakeDecoder) Decode() (Message, error) {
	select {
	case msg := <-d.t.ch:
		return msg, nil
	case <-d.t.closed:
		return nil, io.EOF
	}
}

// Resync for the fake decoder: there's no byte stream to resync
// against, so any sync error from the fake is unrecoverable. Return
// io.EOF so the readLoop gives up and exits, matching the behaviour
// callers expect for a hard error.
func (d *fakeDecoder) Resync() error {
	return io.EOF
}

// makeFakeConn builds a Conn backed by an in-process pipe so the
// reader goroutine can be exercised end-to-end. The Conn's "incoming"
// stream is fed by writing fakeMsg values to inbound.ch.
func makeFakeConn(t *testing.T) (conn *Conn, inbound *fakeChannelTransport, outbound *fakeChannelTransport) {
	t.Helper()
	inbound = newFakeTransport(32)
	outbound = newFakeTransport(32)

	// We need a net.Conn for Conn.tcp to close on shutdown. A
	// net.Pipe gives us one without going through the OS.
	left, right := net.Pipe()
	_ = right // we don't actually use the other end - the fake codecs
	// don't read/write the net.Conn at all. We just need a non-nil
	// thing to Close.

	conn = &Conn{
		tcp:  left,
		enc:  &fakeEncoder{t: outbound},
		dec:  &fakeDecoder{t: inbound},
		subs: make(map[int][]chan<- Message),
		done: make(chan struct{}),
	}
	go conn.readLoop()
	t.Cleanup(func() {
		inbound.Close()
		outbound.Close()
		conn.Close()
	})
	return conn, inbound, outbound
}

// ---------------------------------------------------------------------------
// Subscribe / dispatch tests
// ---------------------------------------------------------------------------

func TestSubscribe_SingleID(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)

	ch := make(chan Message, 4)
	cancel := conn.Subscribe(ch, 42)
	defer cancel()

	inbound.ch <- &fakeMsg{id: 42, payload: "hello"}

	select {
	case msg := <-ch:
		fm := msg.(*fakeMsg)
		if fm.payload != "hello" {
			t.Errorf("payload = %q, want hello", fm.payload)
		}
	case <-time.After(time.Second):
		t.Fatal("did not receive message within 1s")
	}
}

func TestSubscribe_MultipleIDsOneChannel(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)

	ch := make(chan Message, 8)
	cancel := conn.Subscribe(ch, 1, 2, 3)
	defer cancel()

	inbound.ch <- &fakeMsg{id: 2, payload: "two"}
	inbound.ch <- &fakeMsg{id: 1, payload: "one"}
	inbound.ch <- &fakeMsg{id: 3, payload: "three"}
	inbound.ch <- &fakeMsg{id: 99, payload: "ignored"} // not subscribed

	got := map[int]string{}
	timeout := time.After(time.Second)
	for len(got) < 3 {
		select {
		case msg := <-ch:
			fm := msg.(*fakeMsg)
			got[fm.id] = fm.payload
		case <-timeout:
			t.Fatalf("timeout, got %d/3 messages", len(got))
		}
	}

	if got[1] != "one" || got[2] != "two" || got[3] != "three" {
		t.Errorf("unexpected payloads: %v", got)
	}

	// Should NOT have received id=99.
	select {
	case msg := <-ch:
		t.Errorf("unexpected extra message: %v", msg)
	case <-time.After(100 * time.Millisecond):
	}
}

func TestSubscribe_MultipleSubscribersSameID(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)

	a := make(chan Message, 4)
	b := make(chan Message, 4)
	cancelA := conn.Subscribe(a, 7)
	cancelB := conn.Subscribe(b, 7)
	defer cancelA()
	defer cancelB()

	inbound.ch <- &fakeMsg{id: 7, payload: "to both"}

	for _, ch := range []chan Message{a, b} {
		select {
		case msg := <-ch:
			if msg.(*fakeMsg).payload != "to both" {
				t.Errorf("wrong payload on one of the channels")
			}
		case <-time.After(time.Second):
			t.Fatal("a subscriber missed its message")
		}
	}
}

func TestSubscribe_Cancel(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)

	ch := make(chan Message, 4)
	cancel := conn.Subscribe(ch, 5)

	inbound.ch <- &fakeMsg{id: 5, payload: "before cancel"}
	select {
	case <-ch:
	case <-time.After(time.Second):
		t.Fatal("missed pre-cancel message")
	}

	cancel()

	inbound.ch <- &fakeMsg{id: 5, payload: "after cancel"}
	select {
	case msg := <-ch:
		t.Errorf("received message after cancel: %v", msg)
	case <-time.After(200 * time.Millisecond):
	}
}

func TestSubscribe_CancelOnlyOneOfTwoIDs(t *testing.T) {
	// Subscribe ch to {1, 2}, cancel removes both. Verify that
	// re-subscribing only one of them works as expected (it's a
	// separate subscription).
	conn, inbound, _ := makeFakeConn(t)

	ch := make(chan Message, 8)
	cancel := conn.Subscribe(ch, 1, 2)
	cancel()

	cancel2 := conn.Subscribe(ch, 2) // only 2
	defer cancel2()

	inbound.ch <- &fakeMsg{id: 1, payload: "no"}
	inbound.ch <- &fakeMsg{id: 2, payload: "yes"}

	select {
	case msg := <-ch:
		fm := msg.(*fakeMsg)
		if fm.id != 2 {
			t.Errorf("received unexpected id %d", fm.id)
		}
	case <-time.After(time.Second):
		t.Fatal("missed the message we should have gotten")
	}

	// Confirm no second message.
	select {
	case msg := <-ch:
		t.Errorf("unexpected second message: %v", msg)
	case <-time.After(100 * time.Millisecond):
	}
}

func TestSubscribe_FullChannelDrops(t *testing.T) {
	// A full channel must not block the reader. After sending more
	// messages than the buffer holds, additional messages are dropped
	// and the reader keeps going (we verify by sending a message to a
	// second subscriber after the full one).
	conn, inbound, _ := makeFakeConn(t)

	full := make(chan Message, 1) // tiny buffer
	cancelFull := conn.Subscribe(full, 10)
	defer cancelFull()

	other := make(chan Message, 4)
	cancelOther := conn.Subscribe(other, 11)
	defer cancelOther()

	// Send several messages to id=10 (only first fits) and one to id=11.
	inbound.ch <- &fakeMsg{id: 10, payload: "a"}
	inbound.ch <- &fakeMsg{id: 10, payload: "b"}
	inbound.ch <- &fakeMsg{id: 10, payload: "c"}
	inbound.ch <- &fakeMsg{id: 11, payload: "z"}

	// The reader should have processed all four despite 'full' being full.
	select {
	case msg := <-other:
		if msg.(*fakeMsg).payload != "z" {
			t.Errorf("wrong payload on 'other': %v", msg)
		}
	case <-time.After(time.Second):
		t.Fatal("reader appears blocked by full subscriber")
	}
}

func TestSubscribe_AfterClose(t *testing.T) {
	conn, _, _ := makeFakeConn(t)
	conn.Close()

	ch := make(chan Message, 1)
	cancel := conn.Subscribe(ch, 1)
	// Cancel must be a usable no-op.
	cancel()
}

// ---------------------------------------------------------------------------
// Send / read-loop lifecycle
// ---------------------------------------------------------------------------

func TestSend_Roundtrips(t *testing.T) {
	conn, _, outbound := makeFakeConn(t)
	if err := conn.Send(&fakeMsg{id: 100, payload: "x"}); err != nil {
		t.Fatal(err)
	}
	select {
	case got := <-outbound.ch:
		if got.id != 100 || got.payload != "x" {
			t.Errorf("got %+v", got)
		}
	case <-time.After(time.Second):
		t.Fatal("send did not arrive at outbound transport")
	}
}

func TestReadLoop_ExitsOnEOF(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)
	inbound.Close()

	select {
	case <-conn.Done():
	case <-time.After(time.Second):
		t.Fatal("readLoop did not exit on EOF")
	}
	if err := conn.ReadErr(); err != io.EOF {
		t.Errorf("ReadErr = %v, want io.EOF", err)
	}
}

func TestReadLoop_ExitsOnClose(t *testing.T) {
	conn, _, _ := makeFakeConn(t)
	go func() {
		time.Sleep(50 * time.Millisecond)
		conn.Close()
	}()
	// Close terminates the underlying net.Conn but our fakeDecoder
	// is driven by inbound.ch / inbound.closed, so it won't see the
	// net.Conn close. Instead we simulate by closing inbound:
	// realistically the gomavlink decoder would EOF on real socket
	// close. For this test we simulate it.
	conn.dec.(*fakeDecoder).t.Close()

	select {
	case <-conn.Done():
	case <-time.After(time.Second):
		t.Fatal("readLoop did not exit after Close")
	}
}

// ---------------------------------------------------------------------------
// Context cancellation propagation through Subscribe-using helpers
// ---------------------------------------------------------------------------

func TestSubscribeRespectsContext(t *testing.T) {
	// The conn.Subscribe primitive itself doesn't take a ctx (it's
	// callback-style); ctx handling is in the helpers above it. But
	// we can verify that a Subscribe+select pattern terminates on
	// ctx done, since that's the canonical use:
	conn, _, _ := makeFakeConn(t)

	ch := make(chan Message, 1)
	cancel := conn.Subscribe(ch, 999)
	defer cancel()

	ctx, ctxCancel := context.WithTimeout(context.Background(), 50*time.Millisecond)
	defer ctxCancel()

	select {
	case <-ch:
		t.Fatal("unexpected message")
	case <-ctx.Done():
		// expected
	}
}

// ---------------------------------------------------------------------------
// Concurrent subscribe / cancel / dispatch
//
// Smoke test that the locks hold under stress. Doesn't assert any
// particular outcome - just that we don't deadlock or race.
// (Run with -race in CI.)
// ---------------------------------------------------------------------------

func TestConcurrentSubscribeAndDispatch(t *testing.T) {
	conn, inbound, _ := makeFakeConn(t)
	stop := make(chan struct{})

	var wg sync.WaitGroup

	// Producer: spam messages at a few IDs.
	wg.Add(1)
	go func() {
		defer wg.Done()
		for i := 0; ; i++ {
			select {
			case <-stop:
				return
			case inbound.ch <- &fakeMsg{id: i % 4, payload: "p"}:
			}
		}
	}()

	// Subscribers: keep subscribing and cancelling.
	for w := 0; w < 8; w++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for {
				select {
				case <-stop:
					return
				default:
				}
				ch := make(chan Message, 2)
				cancel := conn.Subscribe(ch, 0, 1, 2, 3)
				// drain briefly
				deadline := time.After(5 * time.Millisecond)
			drain:
				for {
					select {
					case <-ch:
					case <-deadline:
						break drain
					}
				}
				cancel()
			}
		}()
	}

	time.Sleep(200 * time.Millisecond)
	close(stop)
	wg.Wait()
}
