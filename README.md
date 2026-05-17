# ardusitl

A minimal Go test harness for ArduPilot SITL. Runs a pre-built
autopilot binary through a scripted mission and captures the binary
log, without depending on `sim_vehicle.py`, MAVProxy, Python, or any
other part of the ArduPilot development environment.

Built specifically to support iteration on visual-navigation Lua
scripts where the test cycle ("change a script, fly the mission, look
at the log") happens many times an hour, and the orchestration layer
needs to be invisible.

This README is also the design document. Sections 1-3 explain what and
why; section 4 lays out the implementation; section 5 records the
ArduPilot quirks the harness has to handle, so they live in one
discoverable place.

---

## 1. Goals and non-goals

### Goals

- **Run a SITL flight from a pre-built ArduPilot tree.** Given the
  path to an ardupilot checkout that has already built
  `build/sitl/bin/arduplane`, launch it, fly a mission, capture the
  log, exit. No build steps.
- **Single static binary.** No Python, no virtualenvs, no system
  packages. Build it once, point it at any ardupilot checkout, run.
- **One run = one directory.** All inputs and outputs for a run live
  in the run's output directory: staged scripts, the SITL stdout/
  stderr log, and the binary flight log. No cross-run interference.
- **Deterministic failure.** Every wait has a timeout. Every failure
  carries the step name in its error message. A failing run takes
  seconds to diagnose, not minutes.
- **No coupling to ArduPilot internals beyond MAVLink and the
  on-disk layout.** The harness lives in a separate repo; it can be
  pointed at any ardupilot checkout (clean upstream, modified
  branch, a coworker's tree) without changes.

### Non-goals

- Building ArduPilot. The harness assumes the binary already exists.
- Replacing MAVProxy as an interactive GCS.
- Real-time visualization or a live map.
- Log analysis. That's a separate tool that runs on the captured BIN.
- Multi-vehicle, external physics engines (FlightGear, Gazebo),
  hardware-in-the-loop. Single-binary SITL only.
- Configuration files. Flags only.

The non-goals are as important as the goals. Adding any one of them
later is easy; backing it out after we have users is hard.

## 2. Why a new harness

The previous iteration used `sim_vehicle.py` + MAVProxy + a Python
driver + a shell wrapper. Every layer added a failure mode:

- `sim_vehicle.py` on macOS tries to open Terminal windows for child
  processes and silently fails to start MAVProxy when it can't.
- MAVProxy's `--cmd` has no synchronization primitives (no working
  `wait_ready`, no `sleep`); commands fire as fast as MAVProxy can
  speak and can be silently dropped while the parameter download is
  in progress.
- Working directory conventions (where SITL looks for scripts, where
  it writes logs) are implicit in `sim_vehicle.py`'s code, not
  documented, and discovered by reading shell errors.

The cumulative effect was that most debugging time went into the
orchestration layer, not the actual problem being tested. The
autopilot binary itself is well-behaved and self-contained; the
orchestration cruft is what hurt.

This harness talks MAVLink to `arduplane` directly over TCP 5760,
sequences operations with explicit waits on actual state, and uses
the autopilot's own working directory to control where it reads
scripts and writes logs. No Python, no MAVProxy.

## 3. What SITL actually is

Relevant facts that shape the design:

- **`arduplane` is a self-contained binary.** It contains the full
  ArduPlane flight stack and a linked-in physics model. No external
  simulator at runtime. Only runtime deps are libc and a working
  TCP stack.
- **It opens TCP 5760 for MAVLink.** That's the entire control and
  telemetry interface. Anything we need to do — set params, upload
  missions, change modes, arm, monitor flight — happens over this
  one socket.
- **Its working directory is its data directory.** SITL reads Lua
  scripts from `./scripts/` and writes binary logs to `./logs/`,
  both relative to the cwd it was launched with. This is what lets
  us collocate everything for a run by setting the subprocess's cwd
  to our output directory.
- **Parameters set via MAVLink persist to an on-disk EEPROM file**
  in the same cwd. So setting `SCR_ENABLE=1` before reboot survives
  the reboot — and resetting `ARMING_CHECK=0` after reboot is
  defensive (it usually persists, but not always).

The Python tooling in `Tools/autotest/` exists to manage this binary
plus optional external simulators plus multi-vehicle setups plus
build automation. None of which we need. The minimal interface to
SITL is "fork a binary in the right cwd, then speak MAVLink to it."

## 4. Implementation

### 4.1 CLI

Flat CLI, no subcommands:

```
ardusitl \
    --ardupilot-root /path/to/ardupilot \
    --mission /path/to/triangle.waypoints \
    --scripts /path/to/lua-dir \
    --output-dir ./runs/$(date +%s) \
    --wind-speed 8 \
    --wind-dir 270 \
    --speedup 5 \
    --timeout 30m
```

- `--ardupilot-root` — used only to find `build/sitl/bin/arduplane`.
- `--mission` — QGC WPL 110 format mission file.
- `--scripts` — directory whose contents (Lua + any data files)
  are copied into the run's working directory under `scripts/`.
- `--output-dir` — the run's working directory. Created if missing.
  Becomes the autopilot's cwd, so its `scripts/` and `logs/` end up
  here.
- `--wind-speed`, `--wind-dir`, `--speedup` — SITL parameters.
- `--timeout` — overall wall-clock cap on the run.

### 4.2 The state machine

Sequential, top-to-bottom, in the `run` package:

1. Validate inputs (binary exists, mission parses, paths writable).
2. Prepare output dir: create it, create `scripts/` and `logs/`
   underneath, copy `--scripts` contents into `scripts/`.
3. Launch `arduplane` with `cwd = output-dir`. Capture stdout/stderr
   to `sitl.log`. Put the child in its own process group so cleanup
   kills the whole tree.
4. Wait for TCP 5760 to listen (with PID death-check).
5. Open MAVLink connection, exchange heartbeats.
6. Request the parameter list (`PARAM_REQUEST_LIST`), drain until
   `param_index == param_count - 1` or a quiet-timeout fallback.
7. Set pre-reboot params (`SCR_ENABLE`, `SIM_WIND_*`, `ARMING_CHECK`).
   Each set is verified by read-back, not by waiting for the echo.
8. Reboot the autopilot. Close the connection. Wait for TCP 5760
   to listen again. Reopen MAVLink.
9. Re-request the parameter list. Re-set `ARMING_CHECK=0` defensively.
10. Upload the mission (`MAV_MISSION_TYPE_MISSION` protocol: send
    `MISSION_COUNT`, respond to each `MISSION_REQUEST`, expect a
    final `MISSION_ACK`).
11. Set mode MANUAL, arm, set mode AUTO. Each gated on HEARTBEAT
    confirmation.
12. Monitor flight: wait for *either* `MISSION_ITEM_REACHED` with
    `seq == N-1` *or* HEARTBEAT clearing the armed bit. Whichever
    fires first.
13. Wait 3 seconds wall time for the Lua script to flush its last
    log entries.
14. Stop the autopilot (SIGTERM the process group, SIGKILL fallback).
    The BIN log is already in `<output-dir>/logs/`.

Cleanup runs unconditionally via `defer` and never overrides the
original error.

### 4.3 Concurrency model

One process. Four goroutines:

- **Main goroutine.** The state machine. Sequential. Calls into
  helpers that may block. Reads from subscription channels when it
  needs to wait for MAVLink events.
- **MAVLink reader goroutine.** One per connection (so two over the
  life of a run, separated by the reboot). Reads frames, dispatches
  to subscribed channels by message type. Drops messages for
  full-buffered subscribers (deliberate — never block the reader).
- **Subprocess waiter goroutine.** `cmd.Wait()` on `arduplane`,
  posts the exit info to a channel so the state machine can
  `select` on "autopilot died" alongside other events.
- **Signal handler goroutine.** SIGINT/SIGTERM → cancel the run's
  `context.Context`.

The state machine never spawns goroutines itself, never deals with
raw frames. All async I/O is bridged into channels it reads.

### 4.4 Package layout

```
ardusitl/
├── cmd/
│   └── ardusitl/
│       └── main.go        # flags, signal setup, calls run.Run(cfg)
├── internal/
│   ├── mavlink/           # connection, MessageBus, helpers, quirks
│   ├── sitl/              # subprocess launch, cwd setup, listen-wait
│   ├── mission/           # WPL parser + upload protocol
│   └── run/               # the state machine
├── go.mod
├── go.sum
├── README.md              # this file
└── LICENSE
```

Dependency direction: `run → {mavlink, sitl, mission}`, no
back-edges. The lower packages are independently testable: you can
unit-test `mission.Parse` without spinning up SITL, and you can
write a fake MAVLink endpoint to test `mavlink` helpers without
running the autopilot.

External dependency: `github.com/daedaleanai/gomavlink` for the
generated MAVLink bindings. If protocol issues arise, we regenerate
the bindings from ArduPilot's XML using `gomavgen` and the fix is
in-tree, not a wait on an upstream library.

### 4.5 The `mavlink` package surface

```go
type Conn struct { /* ... */ }

func Connect(ctx context.Context, addr string) (*Conn, error)
func (c *Conn) Close() error
func (c *Conn) Subscribe(msgType uint32) (<-chan Message, func())

func (c *Conn) SetParam(ctx context.Context, name string, value float32) error
func (c *Conn) WaitForParamList(ctx context.Context) error
func (c *Conn) SetMode(ctx context.Context, mode string) error
func (c *Conn) Arm(ctx context.Context) error
func (c *Conn) Reboot(ctx context.Context) error  // returns when socket EOFs
```

The quirks (param-set-without-echo verification, explicit
PARAM_REQUEST_LIST, reboot EOF expectation) live inside these
helpers. Callers in `run` see clean ctx-cancellable operations.

### 4.6 The `sitl` package surface

```go
type LaunchOptions struct {
    BinaryPath string
    CWD        string   // becomes the autopilot's data dir
    Home       string   // "lat,lon,alt,heading" string
    SpeedUp    float64
    LogPath    string   // where stdout/stderr go
}

type Process struct { /* ... */ }

func Launch(opts LaunchOptions) (*Process, error)
func (p *Process) WaitForListen(ctx context.Context, addr string) error
func (p *Process) Exited() <-chan error   // closes when the proc exits
func (p *Process) Stop(ctx context.Context) error  // SIGTERM, fallback SIGKILL
```

Knows nothing about MAVLink. Sole responsibility: run a binary, tell
me when it's accepting connections, kill it cleanly later.

### 4.7 The `mission` package surface

```go
type Item struct {
    Seq, Command, Frame uint16
    Param1, Param2, Param3, Param4 float32
    X, Y int32   // lat, lon * 1e7
    Z float32
    Current, AutoContinue bool
}

func Parse(path string) ([]Item, error)
func Upload(ctx context.Context, conn *mavlink.Conn, items []Item) error
```

The upload protocol's MISSION_REQUEST loop lives inside `Upload`,
not in the state machine.

## 5. ArduPilot quirks the harness must handle

This list lives here so it's discoverable in one place. Each is
encoded in the relevant helper and tagged with a code comment that
points back to this section.

- **Parameter SETs sent before the parameter list has been streamed
  may be silently dropped.** Always send `PARAM_REQUEST_LIST` and
  wait for it to drain before any SETs.
- **The `PARAM_VALUE` echo of a SET may be missed if the autopilot
  is busy.** Verify SET by issuing `PARAM_REQUEST_READ` and matching
  the returned value, not by waiting for the unsolicited echo.
- **Reboot drops the TCP connection without a clean close.** The
  reader goroutine sees EOF; the state machine expects this and
  reconnects.
- **The autopilot does not always stream the parameter list
  unsolicited.** Send `PARAM_REQUEST_LIST` explicitly after every
  connection (initial and post-reboot).
- **Some parameters do not survive reboot reliably.** Re-set
  `ARMING_CHECK=0` after the reboot reconnect as insurance.
- **Mission upload may receive either `MISSION_REQUEST` or
  `MISSION_REQUEST_INT`.** Handle both.
- **`MISSION_ITEM_REACHED` is not always emitted for the final RTL
  item.** Use disarm-detection (HEARTBEAT armed bit clears) as a
  parallel signal for mission completion.
- **Lua scripts log via `logger:write`, which buffers asynchronously.**
  Wait a few seconds after detecting mission completion before
  killing the autopilot, so the buffer flushes.

## 6. Output directory contents

After a successful run, `<output-dir>/` contains:

```
<output-dir>/
├── scripts/
│   ├── vfr_nav.lua            # copied from --scripts
│   └── vfr_landmarks.txt
├── logs/
│   └── 00000001.BIN           # the flight log
├── sitl.log                   # autopilot stdout/stderr
└── ardusitl.log               # the harness's own log
```

Everything for that run is reproducible from this directory — no
state lives outside it.

## 7. What's not in this harness, intentionally

- **Log analysis.** A separate tool reads the BIN log and produces
  plots / metrics. The harness's job ends when the log file is
  written. This separation also lets the same analysis tool run on
  logs from real flights, not just SITL.
- **A second autopilot.** Multi-vehicle adds substantial complexity
  for no current need.
- **Anything reading the autopilot stdout for orchestration.** The
  control plane is MAVLink. `sitl.log` is for human debugging only.
- **Auto-rebuild on source changes.** The harness assumes the binary
  exists. A separate Makefile or shell command can rebuild before
  invoking the harness.
