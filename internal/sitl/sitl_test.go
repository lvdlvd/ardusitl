package sitl

import (
	"context"
	"errors"
	"fmt"
	"net"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"
	"testing"
	"time"
)

// ---------------------------------------------------------------------------
// Test helper: a tiny standalone binary we build inside the test that
// can be told (via env vars) how long to sleep, whether to listen on
// a port, and whether to spawn a child. This stands in for arduplane
// across lifecycle tests without coupling to ArduPilot internals.
// ---------------------------------------------------------------------------

const fakeArduplaneSrc = `package main

import (
	"fmt"
	"net"
	"os"
	"os/exec"
	"os/signal"
	"strconv"
	"syscall"
	"time"
)

func main() {
	// FAKE_LISTEN_AFTER_MS: delay before opening a TCP listener
	// FAKE_LISTEN_ADDR: addr to listen on, empty = never
	// FAKE_EXIT_AFTER_MS: total lifetime; 0 = run until signaled
	// FAKE_SPAWN_CHILD: if "1", fork a copy of ourselves with no env
	//                   so we have a child for process-group kill tests
	listenDelay := envInt("FAKE_LISTEN_AFTER_MS", 0)
	listenAddr := os.Getenv("FAKE_LISTEN_ADDR")
	exitAfter := envInt("FAKE_EXIT_AFTER_MS", 0)
	spawnChild := os.Getenv("FAKE_SPAWN_CHILD") == "1"

	if spawnChild {
		cmd := exec.Command(os.Args[0])
		// Strip env so the child doesn't itself spawn or listen.
		cmd.Env = []string{}
		cmd.SysProcAttr = &syscall.SysProcAttr{}
		_ = cmd.Start()
		// Don't wait on the child; let the process-group signaling
		// handle cleanup of both.
	}

	if listenAddr != "" {
		time.Sleep(time.Duration(listenDelay) * time.Millisecond)
		ln, err := net.Listen("tcp", listenAddr)
		if err != nil {
			fmt.Fprintln(os.Stderr, "listen:", err)
			os.Exit(1)
		}
		go func() {
			for {
				c, err := ln.Accept()
				if err != nil {
					return
				}
				c.Close()
			}
		}()
	}

	sigs := make(chan os.Signal, 1)
	signal.Notify(sigs, syscall.SIGTERM, syscall.SIGINT)

	var done <-chan time.Time
	if exitAfter > 0 {
		done = time.After(time.Duration(exitAfter) * time.Millisecond)
	}

	select {
	case <-sigs:
		os.Exit(0)
	case <-done:
		os.Exit(0)
	}
}

func envInt(name string, def int) int {
	v := os.Getenv(name)
	if v == "" {
		return def
	}
	n, err := strconv.Atoi(v)
	if err != nil {
		return def
	}
	return n
}
`

// buildFakeArduplane compiles the test helper binary into a temp dir
// and returns the absolute path. The binary survives for the test's
// lifetime (t.TempDir() cleans it up).
func buildFakeArduplane(t *testing.T) string {
	t.Helper()
	if runtime.GOOS == "windows" {
		t.Skip("subprocess tests require Unix-like signals")
	}
	dir := t.TempDir()
	src := filepath.Join(dir, "main.go")
	if err := os.WriteFile(src, []byte(fakeArduplaneSrc), 0644); err != nil {
		t.Fatal(err)
	}
	bin := filepath.Join(dir, "fake_arduplane")
	cmd := exec.Command("go", "build", "-o", bin, src)
	if out, err := cmd.CombinedOutput(); err != nil {
		t.Fatalf("build helper: %v\n%s", err, out)
	}
	return bin
}

// pickFreePort returns a TCP port that nothing is currently using.
// Useful so concurrent tests don't collide.
func pickFreePort(t *testing.T) int {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	port := ln.Addr().(*net.TCPAddr).Port
	ln.Close()
	return port
}

// makeBaseOpts returns LaunchOptions with sensible defaults for
// using the fake binary. Tests override the bits they need.
func makeBaseOpts(t *testing.T, bin string) LaunchOptions {
	t.Helper()
	cwd := t.TempDir()
	logPath := filepath.Join(cwd, "stdout.log")
	return LaunchOptions{
		BinaryPath: bin,
		CWD:        cwd,
		Home:       HomeString(-35.363261, 149.165230, 584.0, 353.0),
		Model:      "plane",
		LogPath:    logPath,
	}
}

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

func TestLaunch_MissingBinary(t *testing.T) {
	cwd := t.TempDir()
	_, err := Launch(LaunchOptions{
		BinaryPath: "/nonexistent/binary",
		CWD:        cwd,
		Home:       "0,0,0,0",
		Model:      "plane",
		LogPath:    filepath.Join(cwd, "log"),
	})
	if err == nil {
		t.Fatal("expected error for missing binary")
	}
}

func TestLaunch_RelativeBinaryPath(t *testing.T) {
	cwd := t.TempDir()
	_, err := Launch(LaunchOptions{
		BinaryPath: "relative/path",
		CWD:        cwd,
		Home:       "0,0,0,0",
		Model:      "plane",
		LogPath:    filepath.Join(cwd, "log"),
	})
	if err == nil || !strings.Contains(err.Error(), "absolute") {
		t.Fatalf("expected absolute-path error, got %v", err)
	}
}

func TestLaunch_NonExecutable(t *testing.T) {
	dir := t.TempDir()
	bin := filepath.Join(dir, "not_executable")
	if err := os.WriteFile(bin, []byte("x"), 0644); err != nil {
		t.Fatal(err)
	}
	_, err := Launch(LaunchOptions{
		BinaryPath: bin,
		CWD:        dir,
		Home:       "0,0,0,0",
		Model:      "plane",
		LogPath:    filepath.Join(dir, "log"),
	})
	if err == nil || !strings.Contains(err.Error(), "executable") {
		t.Fatalf("expected non-executable error, got %v", err)
	}
}

func TestLaunch_MissingRequired(t *testing.T) {
	// Use a stub executable created in a tempdir so the test doesn't
	// depend on a system binary path. /bin/true exists on Linux but
	// is at /usr/bin/true on macOS; rather than discover one, we
	// make our own.
	stubDir := t.TempDir()
	stub := filepath.Join(stubDir, "noop")
	if err := os.WriteFile(stub, []byte("#!/bin/sh\nexit 0\n"), 0755); err != nil {
		t.Fatal(err)
	}

	cases := []struct {
		name string
		opts LaunchOptions
		want string
	}{
		{"no binary", LaunchOptions{}, "BinaryPath"},
		{"no cwd", LaunchOptions{BinaryPath: stub}, "CWD"},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			_, err := Launch(c.opts)
			if err == nil || !strings.Contains(err.Error(), c.want) {
				t.Errorf("expected error mentioning %q, got %v", c.want, err)
			}
		})
	}
}

func TestHomeString(t *testing.T) {
	got := HomeString(-35.363261, 149.165230, 584.0, 353.0)
	want := "-35.3632610,149.1652300,584.00,353.00"
	if got != want {
		t.Errorf("HomeString = %q, want %q", got, want)
	}
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

func TestLaunchAndStop(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}
	if p.PID() <= 0 {
		t.Errorf("PID = %d, want > 0", p.PID())
	}

	// Give it a moment to actually start.
	time.Sleep(100 * time.Millisecond)

	if err := p.Stop(2 * time.Second); err != nil {
		t.Errorf("Stop: %v", err)
	}

	// Stop again - should be a clean no-op.
	if err := p.Stop(time.Second); err != nil {
		t.Errorf("second Stop: %v", err)
	}
}

func TestExited_FiresOnNormalExit(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)
	// Have the fake exit on its own after 200ms.
	cmd := exec.Command(bin)
	cmd.Env = append(os.Environ(), "FAKE_EXIT_AFTER_MS=200")
	_ = cmd // we configured via env, but Launch builds its own cmd;
	// what we actually need is a way to pass env. Use ExtraArgs-like
	// shape? No - it's easier to add an Env field to LaunchOptions.
	// For now, set the env on this test process so the child inherits it.
	t.Setenv("FAKE_EXIT_AFTER_MS", "200")

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}

	select {
	case err := <-p.Exited():
		if err != nil {
			t.Errorf("Exited with error: %v", err)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("Exited channel did not fire")
	}
}

func TestStop_GracefulSIGTERM(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}

	start := time.Now()
	if err := p.Stop(2 * time.Second); err != nil {
		t.Errorf("Stop: %v", err)
	}
	elapsed := time.Since(start)
	// SIGTERM should be honored quickly; well under the grace period.
	if elapsed > 500*time.Millisecond {
		t.Errorf("Stop took %v; expected fast SIGTERM exit", elapsed)
	}
}

func TestStop_EscalatesToSIGKILL(t *testing.T) {
	// Build a tiny Go helper that ignores SIGTERM and SIGINT, so we
	// can exercise the SIGKILL escalation path. A shell-based version
	// would be more compact but trap behaviour varies between sh
	// implementations (dash vs bash); Go is portable.
	//
	// The helper writes a "ready" file once signal.Ignore has been
	// called, and the test waits for that file before calling Stop.
	// Without this synchronisation, SIGTERM can arrive during Go
	// runtime startup (before signal.Ignore takes effect) and the
	// default handler exits the process - making the test pass the
	// "exited quickly" assertion for entirely the wrong reason.
	const ignoreSrc = `package main

import (
	"os"
	"os/signal"
	"syscall"
	"time"
)

func main() {
	signal.Ignore(syscall.SIGTERM, syscall.SIGINT)
	readyFile := os.Getenv("READY_FILE")
	if readyFile != "" {
		// Touch the ready file to signal the test that it's safe
		// to send the SIGTERM that we expect to ignore.
		f, err := os.Create(readyFile)
		if err != nil {
			os.Exit(2)
		}
		f.Close()
	}
	time.Sleep(60 * time.Second)
}
`
	dir := t.TempDir()
	src := filepath.Join(dir, "main.go")
	if err := os.WriteFile(src, []byte(ignoreSrc), 0644); err != nil {
		t.Fatal(err)
	}
	bin := filepath.Join(dir, "ignore_term")
	if out, err := exec.Command("go", "build", "-o", bin, src).CombinedOutput(); err != nil {
		t.Fatalf("build ignore helper: %v\n%s", err, out)
	}

	readyFile := filepath.Join(dir, "ready")
	t.Setenv("READY_FILE", readyFile)

	opts := LaunchOptions{
		BinaryPath: bin,
		CWD:        dir,
		Home:       "0,0,0,0",
		Model:      "plane",
		LogPath:    filepath.Join(dir, "log"),
	}
	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}

	// Wait for the helper to confirm signal.Ignore is in effect.
	deadline := time.Now().Add(5 * time.Second)
	for {
		if _, err := os.Stat(readyFile); err == nil {
			break
		}
		if time.Now().After(deadline) {
			t.Fatal("helper never wrote ready file")
		}
		time.Sleep(10 * time.Millisecond)
	}

	start := time.Now()
	err = p.Stop(300 * time.Millisecond) // short grace period
	elapsed := time.Since(start)

	if err != nil {
		t.Errorf("Stop after SIGKILL escalation: %v", err)
	}
	if elapsed < 300*time.Millisecond {
		t.Errorf("Stop returned in %v; expected at least grace period 300ms", elapsed)
	}
	if elapsed > 2*time.Second {
		t.Errorf("Stop took %v; SIGKILL should have killed faster", elapsed)
	}
}

func TestStop_KillsProcessGroup(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)

	// Have the fake spawn a child so we can verify the child also dies.
	t.Setenv("FAKE_SPAWN_CHILD", "1")

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}
	parentPID := p.PID()
	// Give the parent time to fork the child.
	time.Sleep(200 * time.Millisecond)

	if err := p.Stop(2 * time.Second); err != nil {
		t.Errorf("Stop: %v", err)
	}

	// After Stop, no process should remain with our parent as its
	// parent. We don't have an easy portable way to enumerate the
	// child PIDs (we'd need to know it ahead of time), so this test
	// is more about exercising the Setpgid path - the SIGTERM the
	// group, no orphans complaint at test end. A proper assertion
	// would need pgrep, which not all CI images have.
	_ = parentPID
}

// ---------------------------------------------------------------------------
// WaitForListen
// ---------------------------------------------------------------------------

func TestWaitForListen_OpensQuickly(t *testing.T) {
	bin := buildFakeArduplane(t)
	port := pickFreePort(t)
	addr := fmt.Sprintf("127.0.0.1:%d", port)

	opts := makeBaseOpts(t, bin)
	t.Setenv("FAKE_LISTEN_ADDR", addr)
	t.Setenv("FAKE_LISTEN_AFTER_MS", "100")

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}
	defer p.Stop(2 * time.Second)

	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	if err := p.WaitForListen(ctx, addr); err != nil {
		t.Errorf("WaitForListen: %v", err)
	}
}

func TestWaitForListen_TimesOut(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)
	// Do not set FAKE_LISTEN_ADDR - the fake won't listen at all.

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}
	defer p.Stop(2 * time.Second)

	ctx, cancel := context.WithTimeout(context.Background(), 500*time.Millisecond)
	defer cancel()
	err = p.WaitForListen(ctx, "127.0.0.1:1") // unlikely to be open
	if err == nil {
		t.Fatal("expected timeout error")
	}
	if !errors.Is(err, context.DeadlineExceeded) {
		t.Errorf("error should wrap context.DeadlineExceeded, got %v", err)
	}
}

func TestWaitForListen_SubprocessExits(t *testing.T) {
	bin := buildFakeArduplane(t)
	opts := makeBaseOpts(t, bin)
	// Make the fake exit immediately without listening.
	t.Setenv("FAKE_EXIT_AFTER_MS", "100")
	port := pickFreePort(t)
	addr := fmt.Sprintf("127.0.0.1:%d", port)

	p, err := Launch(opts)
	if err != nil {
		t.Fatal(err)
	}
	defer p.Stop(time.Second)

	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	err = p.WaitForListen(ctx, addr)
	if err == nil {
		t.Fatal("expected error after subprocess exit")
	}
	if !strings.Contains(err.Error(), "exited") {
		t.Errorf("error should mention exit, got %v", err)
	}
}
