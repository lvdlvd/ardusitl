// Package run is the ardusitl state machine. It launches the SITL
// autopilot, configures it via MAVLink, uploads a mission, arms,
// switches to AUTO, monitors the flight, and tears everything down.
//
// Run is the only public entry point. The sequence is implemented
// top-to-bottom in Run() itself, so a reader can follow what happens
// without jumping between helper functions.
//
// All async I/O is bridged into channels and consumed via select, so
// every step honours the context's cancellation deadline. SIGINT
// handling belongs to the caller (cmd/ardusitl/main.go); this
// package just takes a ctx and respects it.
//
// We previously tried using `--defaults defaults.parm` to apply
// pre-flight parameters at boot, which would have collapsed the
// launch-set-restart-relaunch dance into a single launch. It works
// in a standalone arduplane invocation but did not produce the
// expected runtime parameter values when invoked from this harness;
// the divergence was never fully diagnosed. We use the MAVLink
// SET path here because it's what we can observe end-to-end (the
// SET produces a PARAM_VALUE echo we can confirm) and because the
// one previous failure mode - SETs lost across restart due to
// async EEPROM commit - is fixed by an explicit commit delay.
package run

import (
	"context"
	"errors"
	"fmt"
	"io"
	"log"
	"os"
	"path/filepath"
	"strings"
	"time"

	"github.com/lvdlvd/gomavlink/ardupilotmega"

	"github.com/lvdlvd/ardusitl/internal/mavlink"
	"github.com/lvdlvd/ardusitl/internal/mission"
	"github.com/lvdlvd/ardusitl/internal/sitl"
)

// Config is the input to Run. cmd/ardusitl/main.go builds it from
// CLI flags.
type Config struct {
	// ArdupilotRoot is the absolute path of the ArduPilot checkout.
	// The autopilot binary is derived as
	// <root>/build/sitl/bin/arduplane.
	ArdupilotRoot string

	// MissionFile is the path to a QGC WPL 110 .waypoints file.
	MissionFile string

	// ScriptsDir is the source directory whose *.lua and *.txt files
	// are copied into the run's <output-dir>/scripts/ before the
	// autopilot is launched. May be empty.
	ScriptsDir string

	// OutputDir is the directory for this run's outputs. Created if
	// missing. Becomes the autopilot's working directory, so it ends
	// up containing scripts/, logs/, sitl.log, and ardusitl.log.
	OutputDir string

	// HomeLat, HomeLon, HomeAlt, HomeHeading are the takeoff location.
	HomeLat, HomeLon, HomeAlt, HomeHeading float64

	// WindSpeed (m/s) and WindDir (degrees) configure SITL wind.
	WindSpeed, WindDir float64

	// SpeedUp is the SITL speed multiplier passed to arduplane.
	SpeedUp float64
}

// Instance 0 listens on TCP 5760. Hardcoded; we don't run multiple
// instances in a single ardusitl invocation.
const mavlinkAddr = "127.0.0.1:5760"

// Run executes the full SITL test run. Returns nil on a successful
// flight, or an error explaining what failed.
//
// Cleanup runs unconditionally via defer; cleanup errors are joined
// onto the primary error rather than overwriting it.
func Run(ctx context.Context, cfg Config) (retErr error) {
	// ---- Step 0: resolve paths and validate inputs ----
	if cfg.ArdupilotRoot == "" {
		return errors.New("ArdupilotRoot is required")
	}
	autopilotBin := filepath.Join(cfg.ArdupilotRoot, "build", "sitl", "bin", "arduplane")
	if info, err := os.Stat(autopilotBin); err != nil {
		return fmt.Errorf("autopilot binary at %s: %w", autopilotBin, err)
	} else if info.Mode()&0o111 == 0 {
		return fmt.Errorf("autopilot binary at %s is not executable", autopilotBin)
	}
	missionPath, err := filepath.Abs(cfg.MissionFile)
	if err != nil {
		return fmt.Errorf("mission path: %w", err)
	}
	missions, err := mission.Parse(missionPath)
	if err != nil {
		return fmt.Errorf("mission file: %w", err)
	}
	if len(missions) == 0 {
		return errors.New("mission file has no items")
	}
	lastSeq := missions[len(missions)-1].Seq

	outputDir, err := filepath.Abs(cfg.OutputDir)
	if err != nil {
		return fmt.Errorf("output dir: %w", err)
	}
	var scriptsSrc string
	if cfg.ScriptsDir != "" {
		scriptsSrc, err = filepath.Abs(cfg.ScriptsDir)
		if err != nil {
			return fmt.Errorf("scripts dir: %w", err)
		}
		if info, err := os.Stat(scriptsSrc); err != nil {
			return fmt.Errorf("scripts dir: %w", err)
		} else if !info.IsDir() {
			return fmt.Errorf("scripts dir is not a directory: %s", scriptsSrc)
		}
	}

	// ---- Step 1: prepare the output directory ----
	if err := os.MkdirAll(outputDir, 0o755); err != nil {
		return fmt.Errorf("mkdir output dir: %w", err)
	}
	scriptsDst := filepath.Join(outputDir, "scripts")
	if err := os.MkdirAll(scriptsDst, 0o755); err != nil {
		return fmt.Errorf("mkdir scripts: %w", err)
	}
	if err := os.MkdirAll(filepath.Join(outputDir, "logs"), 0o755); err != nil {
		return fmt.Errorf("mkdir logs: %w", err)
	}
	logFile, err := os.Create(filepath.Join(outputDir, "ardusitl.log"))
	if err != nil {
		return fmt.Errorf("create ardusitl.log: %w", err)
	}
	defer func() {
		if err := logFile.Close(); err != nil {
			retErr = errors.Join(retErr, fmt.Errorf("close log file: %w", err))
		}
	}()
	lg := log.New(io.MultiWriter(os.Stdout, logFile), "[ardusitl] ", log.LstdFlags|log.Lmicroseconds)
	lg.Printf("output dir: %s", outputDir)

	// Stage Lua scripts and landmark data. Only *.lua and *.txt are
	// copied; the source directory may contain design docs, helper
	// scripts in other languages, etc. that the autopilot would
	// either ignore or choke on.
	if scriptsSrc != "" {
		entries, err := os.ReadDir(scriptsSrc)
		if err != nil {
			return fmt.Errorf("read scripts dir: %w", err)
		}
		copied := 0
		for _, e := range entries {
			if e.IsDir() {
				continue
			}
			name := e.Name()
			if !strings.HasSuffix(name, ".lua") && !strings.HasSuffix(name, ".txt") {
				continue
			}
			src := filepath.Join(scriptsSrc, name)
			dst := filepath.Join(scriptsDst, name)
			if err := copyFile(src, dst); err != nil {
				return fmt.Errorf("copy %s: %w", name, err)
			}
			copied++
		}
		lg.Printf("staged %d Lua/data files from %s", copied, scriptsSrc)
	}

	// launchOpts is captured here so the initial launch and the
	// post-SCR_ENABLE relaunch use identical args.
	launchOpts := sitl.LaunchOptions{
		BinaryPath: autopilotBin,
		CWD:        outputDir,
		Home:       sitl.HomeString(cfg.HomeLat, cfg.HomeLon, cfg.HomeAlt, cfg.HomeHeading),
		Model:      "plane",
		SpeedUp:    cfg.SpeedUp,
		InstanceID: 0,
		LogPath:    filepath.Join(outputDir, "sitl.log"),
		// --serial0 tcp:0 binds the primary MAVLink port to TCP
		// at base-port+0. --base-port 5760 makes that our well-
		// known 5760. Without these, SITL puts a serial console
		// (not MAVLink) on 5760 by default.
		ExtraArgs: []string{"--serial0", "tcp:0", "--base-port", "5760"},
	}

	// ---- Step 2: launch the autopilot subprocess ----
	proc, err := sitl.Launch(launchOpts)
	if err != nil {
		return fmt.Errorf("launch autopilot: %w", err)
	}
	defer func() {
		if err := proc.Stop(5 * time.Second); err != nil {
			retErr = errors.Join(retErr, fmt.Errorf("stop autopilot: %w", err))
		}
	}()
	lg.Printf("autopilot launched, pid=%d", proc.PID())

	// ---- Step 3: wait for the autopilot to listen on TCP ----
	listenCtx, cancel := context.WithTimeout(ctx, 60*time.Second)
	if err := proc.WaitForListen(listenCtx, mavlinkAddr); err != nil {
		cancel()
		return fmt.Errorf("wait for listen: %w", err)
	}
	cancel()
	lg.Printf("autopilot is listening on %s", mavlinkAddr)

	// ---- Step 4: open MAVLink and wait for HEARTBEAT ----
	conn, err := mavlink.Dial(ctx, mavlinkAddr)
	if err != nil {
		return fmt.Errorf("dial mavlink: %w", err)
	}
	// The connection is replaced after the restart in step 7, so we
	// can't simply `defer conn.Close()` here - it'd close a stale
	// pointer. Track via a closure variable.
	currentConn := conn
	defer func() {
		if currentConn != nil {
			if err := currentConn.Close(); err != nil {
				retErr = errors.Join(retErr, fmt.Errorf("close mavlink: %w", err))
			}
		}
	}()

	hbCtx, cancel := context.WithTimeout(ctx, 30*time.Second)
	if err := conn.WaitForHeartbeat(hbCtx); err != nil {
		cancel()
		return fmt.Errorf("wait for heartbeat: %w", err)
	}
	cancel()
	lg.Printf("got heartbeat")

	// ---- Step 5: request and drain the parameter list ----
	plCtx, cancel := context.WithTimeout(ctx, 60*time.Second)
	if err := conn.WaitForParamList(plCtx); err != nil {
		cancel()
		return fmt.Errorf("param list: %w", err)
	}
	cancel()
	lg.Printf("param list drained")

	// ---- Step 6: set pre-restart params ----
	//
	// SCR_ENABLE requires a restart to take effect. The SIM_* and
	// ARMING_REQUIRE are runtime-changeable but set in the same
	// batch because they all persist to EEPROM and survive the
	// restart. SIM_SPEEDUP is NOT set here because it's passed on
	// the autopilot command line and double-setting has been
	// observed to conflict.
	preRestartParams := []struct {
		name  string
		value float32
	}{
		{"ARMING_REQUIRE", 0},
		{"SIM_WIND_SPD", float32(cfg.WindSpeed)},
		{"SIM_WIND_DIR", float32(cfg.WindDir)},
		{"SCR_ENABLE", 1},
	}
	for _, p := range preRestartParams {
		setCtx, cancel := context.WithTimeout(ctx, 15*time.Second)
		err := conn.SetParam(setCtx, p.name, p.value)
		cancel()
		if err != nil {
			return fmt.Errorf("set %s: %w", p.name, err)
		}
		lg.Printf("set %s = %v", p.name, p.value)
	}

	// ---- Step 7: wait for EEPROM commit ----
	//
	// ArduPilot's `param_set_and_save` echoes back when the value is
	// in memory and queued for write, but the eeprom.bin write itself
	// happens on a slow timer. Empirically, ~1s is enough; we use 5s
	// to be definitively safe. Without this delay, params can be lost
	// across the restart.
	const eepromCommitDelay = 5 * time.Second
	lg.Printf("waiting %v for EEPROM commit", eepromCommitDelay)
	select {
	case <-ctx.Done():
		return fmt.Errorf("EEPROM commit delay: %w", ctx.Err())
	case <-time.After(eepromCommitDelay):
	}

	// ---- Step 8: restart the autopilot subprocess ----
	//
	// SCR_ENABLE=1 (and other reboot-required params) take effect on
	// restart. We do a full process restart (rather than a MAVLink
	// soft-reboot) because we own the subprocess; the lower-level
	// API is simpler and the post-soft-reboot SERIAL0 rebinding has
	// been observed to be unreliable on our SITL build. EEPROM
	// persists across the restart, so the params we set are visible
	// to the new process.
	lg.Printf("restarting autopilot to apply pre-flight params")
	if err := conn.Close(); err != nil {
		lg.Printf("close pre-restart conn: %v", err)
	}
	conn = nil
	currentConn = nil
	if err := proc.Stop(5 * time.Second); err != nil {
		return fmt.Errorf("stop autopilot for restart: %w", err)
	}

	// Relaunch with AppendLog so we preserve the first launch's
	// sitl.log content rather than truncating it.
	relaunchOpts := launchOpts
	relaunchOpts.AppendLog = true
	proc, err = sitl.Launch(relaunchOpts)
	if err != nil {
		return fmt.Errorf("relaunch autopilot: %w", err)
	}
	lg.Printf("autopilot relaunched, pid=%d", proc.PID())

	postRestartListenCtx, cancel := context.WithTimeout(ctx, 60*time.Second)
	if err := proc.WaitForListen(postRestartListenCtx, mavlinkAddr); err != nil {
		cancel()
		return fmt.Errorf("wait for post-restart listen: %w", err)
	}
	cancel()
	lg.Printf("autopilot back up")

	// ---- Step 9: reopen MAVLink, drain params ----
	conn, err = mavlink.Dial(ctx, mavlinkAddr)
	if err != nil {
		return fmt.Errorf("dial post-restart: %w", err)
	}
	currentConn = conn

	hbCtx2, cancel := context.WithTimeout(ctx, 30*time.Second)
	if err := conn.WaitForHeartbeat(hbCtx2); err != nil {
		cancel()
		return fmt.Errorf("heartbeat post-restart: %w", err)
	}
	cancel()

	plCtx2, cancel := context.WithTimeout(ctx, 60*time.Second)
	if err := conn.WaitForParamList(plCtx2); err != nil {
		cancel()
		return fmt.Errorf("param list post-restart: %w", err)
	}
	cancel()
	lg.Printf("post-restart setup done")

	// ---- Step 10: upload the mission ----
	uploadCtx, cancel := context.WithTimeout(ctx, 60*time.Second)
	if err := mission.Upload(uploadCtx, mavlink.NewMissionAdapter(conn), missions); err != nil {
		cancel()
		return fmt.Errorf("upload mission: %w", err)
	}
	cancel()
	lg.Printf("uploaded %d mission items", len(missions))

	// ---- Step 11: MANUAL, arm, AUTO ----
	manCtx, cancel := context.WithTimeout(ctx, 15*time.Second)
	if err := conn.SetMode(manCtx, "MANUAL"); err != nil {
		cancel()
		return fmt.Errorf("set MANUAL: %w", err)
	}
	cancel()

	armCtx, cancel := context.WithTimeout(ctx, 20*time.Second)
	if err := conn.Arm(armCtx); err != nil {
		cancel()
		return fmt.Errorf("arm: %w", err)
	}
	cancel()

	autoCtx, cancel := context.WithTimeout(ctx, 15*time.Second)
	if err := conn.SetMode(autoCtx, "AUTO"); err != nil {
		cancel()
		return fmt.Errorf("set AUTO: %w", err)
	}
	cancel()
	lg.Printf("flight started")

	// ---- Step 12: monitor the flight ----
	//
	// Exit on whichever happens first: MISSION_ITEM_REACHED with
	// seq == last, or disarm-after-armed via HEARTBEAT (which fires
	// after RTL landing). We also watch the autopilot's exit channel:
	// unexpected death mid-flight is a hard error.
	//
	// armedOnce guards against the "disarmed before takeoff" race:
	// the first heartbeats may arrive before the arm command has
	// taken effect, and we must not interpret those as mission
	// complete.
	events := make(chan mavlink.Message, 32)
	cancelSub := conn.Subscribe(events,
		mavlink.MsgIDMissionItemReached,
		mavlink.MsgIDHeartbeat)
	lg.Printf("monitoring flight (last seq=%d)", lastSeq)
	armedOnce := false
monitorLoop:
	for {
		select {
		case <-ctx.Done():
			cancelSub()
			time.Sleep(2 * time.Second)
			return fmt.Errorf("monitor flight: %w", ctx.Err())
		case err := <-proc.Exited():
			cancelSub()
			if err != nil {
				return fmt.Errorf("autopilot died mid-flight: %w", err)
			}
			return fmt.Errorf("autopilot exited cleanly mid-flight")
		case msg := <-events:
			switch m := msg.(type) {
			case *ardupilotmega.MissionItemReached:
				lg.Printf("waypoint %d reached", m.Seq)
				if m.Seq == lastSeq {
					lg.Printf("final waypoint reached")
					break monitorLoop
				}
			case *ardupilotmega.Heartbeat:
				armed := m.BaseMode&ardupilotmega.MAV_MODE_FLAG_SAFETY_ARMED != 0
				if armed && !armedOnce {
					armedOnce = true
					lg.Printf("armed bit observed")
				}
				if armedOnce && !armed {
					lg.Printf("disarmed - taking as mission complete")
					break monitorLoop
				}
			}
		}
	}
	cancelSub()

	// ---- Step 13: brief flush delay for Lua logs ----
	//
	// logger:write in the Lua script buffers asynchronously. Wait a
	// few wall-seconds so the buffer flushes before we kill the
	// autopilot.
	const flushDelay = 3 * time.Second
	select {
	case <-ctx.Done():
		return fmt.Errorf("flush delay: %w", ctx.Err())
	case <-time.After(flushDelay):
	}

	// ---- Step 14: shutdown happens in the deferred cleanups above ----
	lg.Printf("run complete")
	return nil
}

// copyFile copies a single file, preserving the source's file mode.
func copyFile(src, dst string) error {
	in, err := os.Open(src)
	if err != nil {
		return err
	}
	defer in.Close()
	info, err := in.Stat()
	if err != nil {
		return err
	}
	out, err := os.OpenFile(dst, os.O_WRONLY|os.O_CREATE|os.O_TRUNC, info.Mode())
	if err != nil {
		return err
	}
	if _, err := io.Copy(out, in); err != nil {
		out.Close()
		return err
	}
	return out.Close()
}
