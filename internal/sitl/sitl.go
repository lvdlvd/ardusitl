// Package sitl manages the lifecycle of an ArduPilot SITL autopilot
// subprocess.
//
// The package's responsibility is narrow on purpose: fork the
// arduplane binary in the right working directory, wait until it
// starts accepting MAVLink connections on TCP, expose an "exited"
// channel for the state machine, and shut it down cleanly when
// asked.
//
// It deliberately does NOT speak MAVLink. The mavlink package is the
// other side of that boundary; here we only deal with the OS-level
// concerns of starting and stopping a binary and watching its
// listening socket.
//
// Subprocess lifecycle notes:
//
//   - arduplane is launched in its own process group (Setpgid: true)
//     so that Stop() can signal the whole tree. arduplane forks
//     helper processes for some configurations; without the group,
//     killing the parent would leave orphans.
//
//   - The autopilot's working directory is its data directory: it
//     reads Lua scripts from ./scripts/ and writes binary logs to
//     ./logs/, both relative to its cwd. The caller sets cwd to the
//     per-run output directory so everything for a run is collocated.
//
//   - Stdout/stderr are redirected to a log file. The autopilot
//     itself prints diagnostic information there that's useful when
//     debugging launch failures (e.g. "Waiting for connection..." or
//     a parameter-file read error).
package sitl

import (
	"context"
	"errors"
	"fmt"
	"net"
	"os"
	"os/exec"
	"path/filepath"
	"sync"
	"syscall"
	"time"
)

// LaunchOptions configures a SITL launch.
type LaunchOptions struct {
	// BinaryPath is the absolute path to the arduplane binary.
	// Typically <ardupilot-root>/build/sitl/bin/arduplane.
	BinaryPath string

	// CWD is the working directory for the autopilot process.
	// arduplane reads Lua scripts from <CWD>/scripts/ and writes
	// binary logs to <CWD>/logs/. Must exist; both subdirectories
	// should be created (with scripts populated) before launch.
	CWD string

	// Home is the takeoff location in the form expected by
	// arduplane's --home flag: "lat,lon,alt,heading". Lat/lon in
	// decimal degrees, alt in metres, heading in degrees from North.
	// Use HomeString to build this.
	Home string

	// SpeedUp is the simulator speed multiplier (1 = real time, 5 =
	// 5x faster, etc).
	SpeedUp float64

	// Model is the SITL vehicle model. For ArduPlane the standard
	// value is "plane".
	Model string

	// InstanceID is the SITL instance number (-I flag). 0 for a
	// single-instance run. Higher numbers shift the port allocation
	// (5760 + I*10) and are only needed for multi-vehicle.
	InstanceID int

	// LogPath is where the autopilot's stdout and stderr go. The
	// file is created at launch; the caller usually wants this to
	// be inside the run's output directory.
	LogPath string

	// AppendLog, if true, opens the log file in append mode rather
	// than truncating it. Use this for a relaunch that should
	// preserve the previous run's output in the same file.
	AppendLog bool

	// ExtraArgs lets the caller pass through additional flags
	// (e.g. --uartA=tcp:14550). Empty by default.
	ExtraArgs []string
}

// HomeString formats lat/lon/alt/heading for the LaunchOptions.Home
// field. Keeps the comma-separated convention in one place.
func HomeString(lat, lon, alt, heading float64) string {
	return fmt.Sprintf("%.7f,%.7f,%.2f,%.2f", lat, lon, alt, heading)
}

// Process is a running SITL autopilot subprocess. Use Launch to
// create one; close it with Stop.
type Process struct {
	cmd       *exec.Cmd
	logFile   *os.File
	exited    chan error
	stopOnce  sync.Once
	stopErr   error
	stopMu    sync.Mutex
}

// Launch starts the autopilot subprocess. Returns once the process
// has been forked; does NOT wait for the autopilot to be ready to
// accept connections - use WaitForListen for that.
//
// On error, no goroutines are started and the log file is closed.
func Launch(opts LaunchOptions) (*Process, error) {
	if err := validateLaunch(opts); err != nil {
		return nil, err
	}

	flags := os.O_WRONLY | os.O_CREATE
	if opts.AppendLog {
		flags |= os.O_APPEND
	} else {
		flags |= os.O_TRUNC
	}
	logFile, err := os.OpenFile(opts.LogPath, flags, 0o644)
	if err != nil {
		return nil, fmt.Errorf("open log file %s: %w", opts.LogPath, err)
	}

	args := buildArgs(opts)
	cmd := exec.Command(opts.BinaryPath, args...)
	cmd.Dir = opts.CWD
	cmd.Stdout = logFile
	cmd.Stderr = logFile

	// Put the child in its own process group so Stop can signal the
	// whole tree. Setpgid is a POSIX/Linux/macOS feature; on Windows
	// we'd need a different attribute. This package targets
	// Unix-likes only; build tags can split that out later if needed.
	cmd.SysProcAttr = &syscall.SysProcAttr{Setpgid: true}

	if err := cmd.Start(); err != nil {
		logFile.Close()
		return nil, fmt.Errorf("start %s: %w", opts.BinaryPath, err)
	}

	p := &Process{
		cmd:     cmd,
		logFile: logFile,
		exited:  make(chan error, 1),
	}

	// Reap the child in a goroutine; this also fires the exited
	// channel so the state machine can react to unexpected death.
	go func() {
		err := cmd.Wait()
		// Close the log file *after* Wait returns - until then the
		// kernel may still flush data to it.
		logFile.Close()
		p.exited <- err
		close(p.exited)
	}()

	return p, nil
}

func validateLaunch(opts LaunchOptions) error {
	if opts.BinaryPath == "" {
		return errors.New("BinaryPath is required")
	}
	if !filepath.IsAbs(opts.BinaryPath) {
		return fmt.Errorf("BinaryPath must be absolute: %s", opts.BinaryPath)
	}
	info, err := os.Stat(opts.BinaryPath)
	if err != nil {
		return fmt.Errorf("stat BinaryPath: %w", err)
	}
	if info.IsDir() {
		return fmt.Errorf("BinaryPath is a directory: %s", opts.BinaryPath)
	}
	if info.Mode()&0o111 == 0 {
		return fmt.Errorf("BinaryPath is not executable: %s", opts.BinaryPath)
	}
	if opts.CWD == "" {
		return errors.New("CWD is required")
	}
	if !filepath.IsAbs(opts.CWD) {
		return fmt.Errorf("CWD must be absolute: %s", opts.CWD)
	}
	if info, err := os.Stat(opts.CWD); err != nil {
		return fmt.Errorf("stat CWD: %w", err)
	} else if !info.IsDir() {
		return fmt.Errorf("CWD is not a directory: %s", opts.CWD)
	}
	if opts.Home == "" {
		return errors.New("Home is required")
	}
	if opts.Model == "" {
		return errors.New("Model is required")
	}
	if opts.LogPath == "" {
		return errors.New("LogPath is required")
	}
	return nil
}

func buildArgs(opts LaunchOptions) []string {
	args := []string{
		"--model", opts.Model,
		"-I" + fmt.Sprintf("%d", opts.InstanceID),
		"--home", opts.Home,
	}
	if opts.SpeedUp > 0 {
		args = append(args, "--speedup", fmt.Sprintf("%g", opts.SpeedUp))
	}
	args = append(args, opts.ExtraArgs...)
	return args
}

// PID returns the subprocess PID, useful for diagnostics.
func (p *Process) PID() int {
	if p.cmd == nil || p.cmd.Process == nil {
		return -1
	}
	return p.cmd.Process.Pid
}

// Exited returns a channel that delivers the subprocess's exit error
// (or nil for a clean exit) exactly once, then closes. The state
// machine can select on this to detect "autopilot died unexpectedly"
// alongside other events.
func (p *Process) Exited() <-chan error {
	return p.exited
}

// WaitForListen polls TCP at addr (e.g. "127.0.0.1:5760") until a
// connection succeeds, with a small retry interval. Returns
// immediately on success, an error on context expiry, or an error if
// the subprocess has exited before becoming reachable.
//
// Uses a short dial timeout per attempt so a stale TCP port stuck in
// a non-listening state doesn't hold us for the full retry interval.
func (p *Process) WaitForListen(ctx context.Context, addr string) error {
	const retryInterval = 250 * time.Millisecond
	const dialTimeout = 500 * time.Millisecond

	ticker := time.NewTicker(retryInterval)
	defer ticker.Stop()

	dialer := net.Dialer{Timeout: dialTimeout}

	for {
		// Try once before the first tick so a fast-starting SITL
		// doesn't get penalised by an unnecessary interval wait.
		conn, err := dialer.DialContext(ctx, "tcp", addr)
		if err == nil {
			conn.Close()
			return nil
		}

		// Check whether the subprocess has died - if so, no amount
		// of waiting will make the port appear.
		select {
		case exitErr := <-p.exited:
			if exitErr != nil {
				return fmt.Errorf("subprocess exited before listening on %s: %w", addr, exitErr)
			}
			return fmt.Errorf("subprocess exited cleanly before listening on %s", addr)
		default:
		}

		select {
		case <-ctx.Done():
			return fmt.Errorf("waiting for %s: %w", addr, ctx.Err())
		case <-ticker.C:
		}
	}
}

// Stop sends SIGTERM to the process group, waits up to gracePeriod
// for clean exit, then SIGKILLs if the group is still alive. Safe to
// call multiple times; subsequent calls are no-ops.
//
// Returns nil on a clean exit, the subprocess's exit error if it died
// non-zero, or a kill/timeout error if the cleanup itself had trouble.
func (p *Process) Stop(gracePeriod time.Duration) error {
	p.stopOnce.Do(func() {
		p.stopErr = p.stopInternal(gracePeriod)
	})
	return p.stopErr
}

func (p *Process) stopInternal(gracePeriod time.Duration) error {
	if p.cmd == nil || p.cmd.Process == nil {
		return errors.New("process not started")
	}

	// If it already exited, return that result. Signal-termination
	// errors are surfaced - the caller called Stop on an
	// already-dead process and is entitled to know what killed it.
	select {
	case err := <-p.exited:
		return err
	default:
	}

	// Signal the whole process group.
	pgid := p.cmd.Process.Pid
	if err := syscall.Kill(-pgid, syscall.SIGTERM); err != nil {
		if !errors.Is(err, syscall.ESRCH) {
			return fmt.Errorf("SIGTERM pgid %d: %w", pgid, err)
		}
	}

	select {
	case <-p.exited:
		// We told it to terminate; signal-exit is the expected
		// outcome, not an error to surface.
		return nil
	case <-time.After(gracePeriod):
		// Didn't shut down in time - escalate to SIGKILL.
	}

	if err := syscall.Kill(-pgid, syscall.SIGKILL); err != nil {
		if !errors.Is(err, syscall.ESRCH) {
			return fmt.Errorf("SIGKILL pgid %d: %w", pgid, err)
		}
	}

	// After SIGKILL, Wait() must return. Bound it generously.
	select {
	case <-p.exited:
		return nil
	case <-time.After(5 * time.Second):
		return fmt.Errorf("subprocess did not exit %v after SIGKILL", 5*time.Second)
	}
}
