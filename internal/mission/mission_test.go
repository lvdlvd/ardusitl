package mission

import (
	"context"
	"errors"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"
)

// ---------------------------------------------------------------------------
// Parser tests
// ---------------------------------------------------------------------------

// validWPL is the canonical triangle mission we've been flying. Keep it
// here as a string fixture so the parser tests don't depend on file
// layout. The actual file used in flight is vfr_nav/vfr_triangle.waypoints.
const validWPL = `QGC WPL 110
0	1	0	16	0	0	0	0	-35.363261	149.165230	0	1
1	0	3	22	15	0	0	0	-35.363261	149.165230	200	1
2	0	3	16	0	50	0	0	-35.2672084	149.1652300	200	1
3	0	3	16	0	50	0	0	-35.4112873	149.2672338	200	1
4	0	3	16	0	50	0	0	-35.4112873	149.0632262	200	1
5	0	3	20	0	0	0	0	0	0	0	1
`

func writeTemp(t *testing.T, content string) string {
	t.Helper()
	dir := t.TempDir()
	p := filepath.Join(dir, "mission.waypoints")
	if err := os.WriteFile(p, []byte(content), 0644); err != nil {
		t.Fatal(err)
	}
	return p
}

func TestParse_ValidTriangle(t *testing.T) {
	path := writeTemp(t, validWPL)
	items, err := Parse(path)
	if err != nil {
		t.Fatalf("Parse: %v", err)
	}
	if got, want := len(items), 6; got != want {
		t.Fatalf("len(items) = %d, want %d", got, want)
	}

	// Spot-check the takeoff item (index 1).
	tk := items[1]
	if tk.Command != 22 {
		t.Errorf("takeoff Command = %d, want 22 (MAV_CMD_NAV_TAKEOFF)", tk.Command)
	}
	if tk.Frame != 3 {
		t.Errorf("takeoff Frame = %d, want 3 (GLOBAL_RELATIVE_ALT)", tk.Frame)
	}
	if tk.Param1 != 15.0 {
		t.Errorf("takeoff Param1 (pitch) = %v, want 15", tk.Param1)
	}
	// -35.363261 * 1e7 = -353632610.
	if tk.X != -353632610 {
		t.Errorf("takeoff X = %d, want -353632610", tk.X)
	}
	if tk.Y != 1491652300 {
		t.Errorf("takeoff Y = %d, want 1491652300", tk.Y)
	}
	if tk.Z != 200 {
		t.Errorf("takeoff Z = %v, want 200", tk.Z)
	}

	// Spot-check vertex 2 (index 3): a NAV_WAYPOINT with non-default Param2 (acceptance radius).
	v2 := items[3]
	if v2.Command != 16 {
		t.Errorf("v2 Command = %d, want 16 (NAV_WAYPOINT)", v2.Command)
	}
	if v2.Param2 != 50.0 {
		t.Errorf("v2 Param2 = %v, want 50", v2.Param2)
	}

	// Final item is RTL.
	last := items[5]
	if last.Command != 20 {
		t.Errorf("final Command = %d, want 20 (RTL)", last.Command)
	}
}

func TestParse_MissingHeader(t *testing.T) {
	path := writeTemp(t, "0\t1\t0\t16\t0\t0\t0\t0\t-35\t149\t0\t1\n")
	_, err := Parse(path)
	if err == nil {
		t.Fatal("expected error for missing header")
	}
	if !strings.Contains(err.Error(), "header") {
		t.Errorf("error should mention header, got %q", err)
	}
}

func TestParse_WrongHeader(t *testing.T) {
	path := writeTemp(t, "QGC WPL 120\n0\t1\t0\t16\t0\t0\t0\t0\t-35\t149\t0\t1\n")
	_, err := Parse(path)
	if err == nil {
		t.Fatal("expected error for wrong header version")
	}
}

func TestParse_EmptyAfterHeader(t *testing.T) {
	path := writeTemp(t, "QGC WPL 110\n")
	_, err := Parse(path)
	if err == nil {
		t.Fatal("expected error for empty mission")
	}
	if !strings.Contains(err.Error(), "no items") {
		t.Errorf("error should mention no items, got %q", err)
	}
}

func TestParse_WrongColumnCount(t *testing.T) {
	path := writeTemp(t, "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35\t149\t0\n")
	_, err := Parse(path)
	if err == nil {
		t.Fatal("expected error for wrong column count")
	}
	if !strings.Contains(err.Error(), "12 columns") {
		t.Errorf("error should mention column count, got %q", err)
	}
}

func TestParse_NonNumeric(t *testing.T) {
	path := writeTemp(t, "QGC WPL 110\n0\t1\t0\tHELLO\t0\t0\t0\t0\t-35\t149\t0\t1\n")
	_, err := Parse(path)
	if err == nil {
		t.Fatal("expected error for non-numeric field")
	}
	if !strings.Contains(err.Error(), "COMMAND") {
		t.Errorf("error should name the offending column, got %q", err)
	}
}

func TestParse_BlankLinesIgnored(t *testing.T) {
	content := "QGC WPL 110\n\n0\t1\t0\t16\t0\t0\t0\t0\t-35\t149\t0\t1\n\n"
	path := writeTemp(t, content)
	items, err := Parse(path)
	if err != nil {
		t.Fatalf("Parse: %v", err)
	}
	if len(items) != 1 {
		t.Errorf("len(items) = %d, want 1", len(items))
	}
}

func TestDegreesToE7(t *testing.T) {
	cases := []struct {
		in   float64
		want int32
	}{
		{0, 0},
		{1, 10000000},
		{-1, -10000000},
		{-35.363261, -353632610},
		{149.1652300, 1491652300},
		// Rounding: 1.00000005 * 1e7 = 10000000.5, rounds to 10000001.
		{1.00000005, 10000001},
	}
	for _, c := range cases {
		got := degreesToE7(c.in)
		if got != c.want {
			t.Errorf("degreesToE7(%v) = %d, want %d", c.in, got, c.want)
		}
	}
}

// ---------------------------------------------------------------------------
// Upload protocol tests
// ---------------------------------------------------------------------------

// fakeConn records calls made by Upload and feeds it a scripted
// sequence of MissionRequest/MissionAck responses. Suitable for
// testing the upload protocol logic without touching MAVLink.
type fakeConn struct {
	// Scripted responses. Each call to NextMissionRequest consumes one.
	// Use req or ack non-nil to choose what to deliver.
	script []fakeResp

	// Recorded calls.
	clearCalled  bool
	countSent    uint16
	itemsSent    []Item  // both forms; check sentAsInt for which.
	sentAsInt    []bool

	// For triggering errors mid-test.
	sendItemErr error
}

type fakeResp struct {
	req *MissionRequest
	ack *MissionAck
	err error
}

func (f *fakeConn) SendMissionClearAll() error {
	f.clearCalled = true
	return nil
}

func (f *fakeConn) SendMissionCount(count uint16) error {
	f.countSent = count
	return nil
}

func (f *fakeConn) SendMissionItemInt(item Item) error {
	if f.sendItemErr != nil {
		return f.sendItemErr
	}
	f.itemsSent = append(f.itemsSent, item)
	f.sentAsInt = append(f.sentAsInt, true)
	return nil
}

func (f *fakeConn) SendMissionItem(item Item) error {
	if f.sendItemErr != nil {
		return f.sendItemErr
	}
	f.itemsSent = append(f.itemsSent, item)
	f.sentAsInt = append(f.sentAsInt, false)
	return nil
}

func (f *fakeConn) NextMissionRequest(ctx context.Context) (*MissionRequest, *MissionAck, error) {
	if len(f.script) == 0 {
		return nil, nil, errors.New("fakeConn: script exhausted")
	}
	resp := f.script[0]
	f.script = f.script[1:]
	return resp.req, resp.ack, resp.err
}

// Helper to build a small mission for tests.
func threeItems() []Item {
	return []Item{
		{Seq: 0, Command: 16, X: -35_3632610, Y: 149_1652300, Z: 100},
		{Seq: 1, Command: 16, X: -35_2672084, Y: 149_1652300, Z: 200},
		{Seq: 2, Command: 20}, // RTL
	}
}

func TestUpload_HappyPathInt(t *testing.T) {
	items := threeItems()
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{req: &MissionRequest{Seq: 1, IsInt: true}},
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			{ack: &MissionAck{Type: 0}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	if err := Upload(ctx, conn, items); err != nil {
		t.Fatalf("Upload: %v", err)
	}
	if conn.clearCalled {
		t.Error("CLEAR_ALL should not be sent - MISSION_COUNT implicitly clears")
	}
	if conn.countSent != 3 {
		t.Errorf("count sent = %d, want 3", conn.countSent)
	}
	if len(conn.itemsSent) != 3 {
		t.Errorf("items sent = %d, want 3", len(conn.itemsSent))
	}
	for i, isInt := range conn.sentAsInt {
		if !isInt {
			t.Errorf("item %d sent as float, expected int", i)
		}
	}
}

func TestUpload_HappyPathMixed(t *testing.T) {
	// Some autopilots may interleave REQUEST and REQUEST_INT; verify
	// we respond in the matching form for each.
	items := threeItems()
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{req: &MissionRequest{Seq: 1, IsInt: false}}, // float form
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			{ack: &MissionAck{Type: 0}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	if err := Upload(ctx, conn, items); err != nil {
		t.Fatalf("Upload: %v", err)
	}
	wantForms := []bool{true, false, true}
	for i, want := range wantForms {
		if conn.sentAsInt[i] != want {
			t.Errorf("item %d: sentAsInt=%v, want %v", i, conn.sentAsInt[i], want)
		}
	}
}

func TestUpload_OutOfOrderRequests(t *testing.T) {
	// Autopilot can request items in any order. Make sure we send the
	// right one based on Seq.
	items := threeItems()
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{req: &MissionRequest{Seq: 1, IsInt: true}},
			{ack: &MissionAck{Type: 0}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	if err := Upload(ctx, conn, items); err != nil {
		t.Fatalf("Upload: %v", err)
	}
	if len(conn.itemsSent) != 3 {
		t.Fatalf("items sent = %d, want 3", len(conn.itemsSent))
	}
	// The Seq written on each sent item must match what was requested,
	// and the payload must come from the right index.
	if conn.itemsSent[0].Command != 20 { // First request was Seq=2 (RTL).
		t.Errorf("first sent item Command = %d, want 20 (RTL)", conn.itemsSent[0].Command)
	}
}

func TestUpload_PrematureAck(t *testing.T) {
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{ack: &MissionAck{Type: 0}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	err := Upload(ctx, conn, threeItems())
	if err == nil {
		t.Fatal("expected error on premature ACK")
	}
	if !strings.Contains(err.Error(), "before all items sent") {
		t.Errorf("error should mention premature ACK, got %q", err)
	}
}

func TestUpload_RejectedAck(t *testing.T) {
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{req: &MissionRequest{Seq: 1, IsInt: true}},
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			{ack: &MissionAck{Type: 5}}, // MAV_MISSION_INVALID_PARAM1 or similar
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	err := Upload(ctx, conn, threeItems())
	if err == nil {
		t.Fatal("expected error on rejected ACK")
	}
	if !strings.Contains(err.Error(), "rejected") || !strings.Contains(err.Error(), "5") {
		t.Errorf("error should mention rejection and code, got %q", err)
	}
}

func TestUpload_OutOfRangeSeq(t *testing.T) {
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 99, IsInt: true}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	err := Upload(ctx, conn, threeItems())
	if err == nil {
		t.Fatal("expected error on out-of-range Seq")
	}
	if !strings.Contains(err.Error(), "out-of-range") {
		t.Errorf("error should mention out-of-range, got %q", err)
	}
}

func TestUpload_DuplicateRequestAfterCompletion(t *testing.T) {
	// Some autopilot versions send one final spurious request after
	// the last item. Verify we handle it gracefully by re-sending and
	// then expecting the real ACK.
	items := threeItems()
	conn := &fakeConn{
		script: []fakeResp{
			{req: &MissionRequest{Seq: 0, IsInt: true}},
			{req: &MissionRequest{Seq: 1, IsInt: true}},
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			// After 'sent' covers all 3, we get one more request - resend.
			{req: &MissionRequest{Seq: 2, IsInt: true}},
			{ack: &MissionAck{Type: 0}},
		},
	}
	ctx, cancel := context.WithTimeout(context.Background(), 1*time.Second)
	defer cancel()
	if err := Upload(ctx, conn, items); err != nil {
		t.Fatalf("Upload should succeed on duplicate request: %v", err)
	}
	if len(conn.itemsSent) != 4 {
		t.Errorf("expected 4 sends (3 + 1 resend), got %d", len(conn.itemsSent))
	}
}

func TestUpload_EmptyMission(t *testing.T) {
	conn := &fakeConn{}
	ctx := context.Background()
	err := Upload(ctx, conn, nil)
	if err == nil {
		t.Fatal("expected error on empty mission")
	}
}

func TestUpload_ContextCancellation(t *testing.T) {
	// fakeConn.NextMissionRequest doesn't actually honor ctx (it's a
	// synchronous test fake), so simulate by injecting a context error
	// through the script.
	conn := &fakeConn{
		script: []fakeResp{
			{err: context.Canceled},
		},
	}
	ctx, cancel := context.WithCancel(context.Background())
	cancel()
	err := Upload(ctx, conn, threeItems())
	if err == nil {
		t.Fatal("expected error on cancelled context")
	}
}
