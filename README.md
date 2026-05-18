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
- **TCP 5760 carries MAVLink only when SERIAL0 is bound to it.**
  Without `--serial0 tcp:0 --base-port 5760` on the command line, SITL
  puts a serial console (ASCII text) on 5760 instead. This is the
  first thing that bit us.
- **Its working directory is its data directory.** SITL reads Lua
  scripts from `./scripts/*.lua` and writes binary logs to `./logs/`,
  both relative to the cwd it was launched with. This is what lets
  us collocate everything for a run by setting the subprocess's cwd
  to our output directory.
- **Parameters set via MAVLink persist to an on-disk EEPROM file**
  (`eeprom.bin`) in the same cwd. But the commit is asynchronous:
  the autopilot acks a `PARAM_SET` when the value is in RAM, not
  when it's on disk. See section 5.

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
- `--scripts` — directory whose `*.lua` and `*.txt` files are copied
  into the run's working directory under `scripts/`. Other file types
  (design docs, helper scripts) are ignored so they don't end up in
  the autopilot's script-load path.
- `--output-dir` — the run's working directory. Created if missing.
  Becomes the autopilot's cwd, so its `scripts/`, `logs/`,
  `eeprom.bin`, and `terrain/` end up here.
- `--wind-speed`, `--wind-dir`, `--speedup` — SITL parameters.
- `--timeout` — overall wall-clock cap on the run.

### 4.2 The state machine

Sequential, top-to-bottom, in the `run` package. Implemented as one
long function in `Run()` so a reader can follow what happens without
chasing helpers.

1. **Validate inputs.** Binary exists and is executable, mission file
   parses, paths writable.
2. **Prepare output dir.** Create it; create `scripts/` and `logs/`
   under it; copy `*.lua` and `*.txt` from `--scripts` into
   `scripts/`; open `ardusitl.log` for the harness's own logging.
3. **Launch arduplane.** With `cwd = output-dir`, args including
   `--model plane`, `-I 0`, `--home lat,lon,alt,heading`,
   `--speedup N`, **`--serial0 tcp:0 --base-port 5760`** (so SERIAL0
   carries MAVLink on the well-known port). stdout/stderr captured
   to `sitl.log`. Child in its own process group so cleanup kills
   the whole tree.
4. **Wait for TCP 5760 to listen,** with a 60s timeout and a
   PID-death check that fails fast if arduplane exits during boot.
5. **Open MAVLink, exchange heartbeats.** We send a GCS-flavored
   heartbeat first; some autopilots wait for one before they speak.
6. **Drain the parameter list.** Send `PARAM_REQUEST_LIST` and read
   `PARAM_VALUE` messages until `param_index == param_count - 1` or
   2s of silence after at least one value. Just to confirm the
   autopilot is healthy; we don't store the values.
7. **Set pre-restart params via MAVLink** — `ARMING_REQUIRE=0`,
   `RTL_AUTOLAND=1`, `SIM_WIND_SPD`, `SIM_WIND_DIR`, `SCR_ENABLE=1`.
   Each SET is confirmed by its `PARAM_VALUE` echo.
8. **Wait 5 seconds for EEPROM commit.** The autopilot acks SETs
   when the value is in RAM, not on disk; without this delay, params
   set just before a restart are lost. Five seconds is comfortable
   margin over the ~1s commit interval.
9. **Restart the autopilot subprocess.** Close MAVLink, `proc.Stop`
   with SIGTERM (5s grace, then SIGKILL), then `sitl.Launch` again
   with the same args. Process restart, not MAVLink soft-reboot —
   see section 5. EEPROM persists, so SCR_ENABLE is now in effect.
10. **Reconnect MAVLink after the restart.** Wait for listen, dial,
    heartbeat exchange, redrain param list. Same dance as step 5-6.
11. **Upload the mission.** Send `MISSION_COUNT` (no `MISSION_CLEAR_ALL`
    — see section 5), respond to each `MISSION_REQUEST_INT`, expect
    a final `MISSION_ACK`.
12. **MANUAL, arm, AUTO.** Each mode change gated on `HEARTBEAT`
    confirmation. `Arm` waits for the armed bit to set in HEARTBEAT.
13. **Monitor flight.** Subscribe to `MISSION_ITEM_REACHED` and
    `HEARTBEAT`. Exit on whichever happens first:
    * `MISSION_ITEM_REACHED` with `seq == lastSeq`, or
    * armed→disarmed transition in `HEARTBEAT` (which fires after
      RTL landing completes and the autopilot auto-disarms).
    Also watch `proc.Exited()` — unexpected death mid-flight is a
    hard error.
14. **Flush delay.** Sleep 2-3 wall-seconds so Lua's `logger:write`
    buffer commits to the BIN log before we kill the autopilot.
15. **Shutdown.** Deferred cleanups: `Conn.Close`, `proc.Stop`,
    close `ardusitl.log`. Cleanup errors are joined onto the
    primary error rather than overwriting it.

### 4.3 Concurrency model

One process. Four goroutines:

- **Main goroutine.** The state machine. Sequential. Reads from
  subscription channels when it needs to wait for MAVLink events.
- **MAVLink reader goroutine.** One per connection (two over the
  life of a run, separated by the restart). Reads frames, dispatches
  to subscribed channels by message type. Drops messages for
  full-buffered subscribers (deliberate — never block the reader).
  Recovers from single-byte sync errors by calling `Resync` on the
  decoder; only unrecoverable errors (EOF, etc.) kill the reader.
- **Subprocess waiter goroutine.** `cmd.Wait()` on arduplane, posts
  the exit info to a channel so the state machine can `select` on
  "autopilot died" alongside other events.
- **Signal handler.** SIGINT/SIGTERM → `signal.NotifyContext`
  cancels the run's `context.Context`. Lives in `cmd/ardusitl/main.go`,
  not the `run` package.

The state machine never spawns goroutines itself, never deals with
raw frames. All async I/O is bridged into channels it reads.

### 4.4 Package layout

```
ardusitl/
├── main.go                # flags, signal setup, calls run.Run(cfg)
├── internal/
│   ├── mavlink/           # connection, dispatch, helpers, dialect adapter
│   │   ├── conn.go              # *Conn, readLoop with Resync recovery
│   │   ├── helpers.go           # SetParam, WaitForHeartbeat, etc.
│   │   ├── mission_adapter.go   # MissionAdapter wrapping *Conn
│   │   ├── dialect.go           # message IDs, type assertions
│   │   └── gomavlink_adapter.go # only file importing gomavlink
│   ├── sitl/              # subprocess launch, listen-wait, lifecycle
│   ├── mission/           # WPL parser + upload protocol
│   └── run/               # the state machine (single file)
├── go.mod
├── go.sum
├── README.md              # this file
├── decisions.md           # rationale for the non-obvious choices
└── LICENSE
```

Dependency direction: `run → {mavlink, sitl, mission}`, no
back-edges. The lower packages are independently testable: you can
unit-test `mission.Parse` without spinning up SITL, and you can
write a fake MAVLink endpoint to test `mavlink` helpers without
running the autopilot.

External dependency: `github.com/lvdlvd/gomavlink` (a fork of the
upstream library) for the generated MAVLink bindings. The
ardupilotmega dialect lives under that. Only one file in our tree —
`mavlink/gomavlink_adapter.go` — imports gomavlink; everything else
uses our own `Message`/`Decoder` interfaces. That keeps the surface
swappable if the library ever moves.

### 4.5 The `mavlink` package surface

```go
type Conn struct { /* ... */ }

func Dial(ctx context.Context, addr string) (*Conn, error)
func (c *Conn) Close() error
func (c *Conn) Send(msg Message) error
func (c *Conn) Subscribe(ch chan<- Message, msgIDs ...uint32) (cancel func())
func (c *Conn) Done() <-chan struct{}
func (c *Conn) ReadErr() error

func (c *Conn) WaitForHeartbeat(ctx context.Context) error
func (c *Conn) WaitForParamList(ctx context.Context) error
func (c *Conn) SetParam(ctx context.Context, name string, value float32) error
func (c *Conn) SetMode(ctx context.Context, mode string) error
func (c *Conn) Arm(ctx context.Context) error
func (c *Conn) Reboot(ctx context.Context) error  // unused in current state machine
```

`Subscribe` takes the channel from the caller (so the caller controls
buffering) and a variable list of message IDs (one channel can
multiplex several message types). The returned `cancel` removes the
subscription. Dispatch is non-blocking; messages to full subscriber
channels are dropped.

`Conn.Reboot` builds a `COMMAND_LONG` for `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`
with the force-reboot magic in `param6`. It's kept around as a
building block but the current state machine uses process restart
instead (section 5).

### 4.6 The `sitl` package surface

```go
type LaunchOptions struct {
    BinaryPath string
    CWD        string   // becomes the autopilot's data dir
    Home       string   // "lat,lon,alt,heading" - sitl.HomeString builds this
    Model      string   // "plane" for arduplane
    SpeedUp    float64
    InstanceID int      // -I N
    LogPath    string   // where stdout/stderr go
    AppendLog  bool     // false truncates, true appends (used for a relaunch)
    ExtraArgs  []string // appended to the command line as-is
}

type Process struct { /* ... */ }

func Launch(opts LaunchOptions) (*Process, error)
func (p *Process) PID() int
func (p *Process) WaitForListen(ctx context.Context, addr string) error
func (p *Process) Exited() <-chan error   // closes when proc exits
func (p *Process) Stop(grace time.Duration) error  // SIGTERM, then SIGKILL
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
func Upload(ctx context.Context, conn Conn, items []Item) error

// Conn is satisfied by *mavlink.MissionAdapter, so the mission
// package has no dependency on mavlink.
type Conn interface {
    SendMissionCount(count uint16) error
    SendMissionItemInt(item Item) error
    NextMissionRequest(ctx context.Context) (*MissionRequest, *MissionAck, error)
    SendMissionClearAll() error  // implemented but not currently used
}
```

The upload protocol's request/response loop lives inside `Upload`,
not in the state machine.

## 5. ArduPilot quirks the harness must handle

This list lives here so it's discoverable in one place. Each is
encoded in the relevant helper and tagged with a code comment that
points back to this section. Each entry is something that cost
real debugging time during development.

- **TCP 5760 carries a serial console by default, not MAVLink.** You
  have to pass `--serial0 tcp:0 --base-port 5760` to bind SERIAL0
  to a TCP listener on 5760. Symptom without it: decoder error on
  the first read, byte `0x4c` ('L', start of "Loaded defaults...").
- **Parameter names change between ArduPilot versions.** `ARMING_CHECK`
  was renamed to `ARMING_REQUIRE` / `ARMING_SKIPCHK` / etc. A `PARAM_SET`
  for an unknown name is silently dropped — no echo, no error. If
  `SetParam` times out waiting for the echo while other params
  succeed, suspect a rename first. Discover the correct name with
  `mavproxy.py` and `param show ARMING*`.
- **`PARAM_SET` acks before the EEPROM write completes.** The
  autopilot returns the `PARAM_VALUE` echo when the value is in RAM
  and queued for the EEPROM commit timer; the actual `eeprom.bin`
  write happens up to ~1 second later. Killing the autopilot before
  that write loses the param. We wait 5 seconds after the last SET
  before any restart, comfortably over the commit interval.
- **MAVLink soft-reboot is unreliable on SITL.** `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`
  requires the force-reboot magic `20190226` in `param6` or returns
  `MAV_RESULT_FAILED=4`. Even with the magic, post-reboot SERIAL0
  rebinding has been observed to leave non-MAVLink bytes on 5760.
  Since we own the subprocess, we use `proc.Stop` + `sitl.Launch`
  instead; same effect, deterministic.
- **SCR_ENABLE requires a restart to take effect.** Setting it
  during a run does nothing for the current run; we set it
  pre-restart, wait for EEPROM commit, then restart so the second
  arduplane process starts with scripting enabled.
- **The Lua sandbox does not expose the `os` library.** `os.time`,
  `os.remove`, `os.date`, etc. all crash with "attempt to index a
  nil value (global 'os')". The `io` library *is* available, so
  reading data files works. Use `millis()` for time.
- **Lua GCS messages do not appear in `sitl.log`.** `gcs:send_text`
  emits MAVLink `STATUSTEXT` messages, which only go over the
  MAVLink connection. To see Lua's output, attach `mavproxy.py` to
  port 5760. (The harness owns the only TCP slot during a run; to
  see Lua output, run a separate manual SITL session pointed at the
  same `eeprom.bin`.)
- **Lua deprecation warnings continue execution; Lua errors don't.**
  `AP: Lua: ahrs:get_yaw Use get_yaw_rad` is a warning — script
  keeps running. `AP: Lua: ./scripts/foo.lua:N: attempt to index a
  nil value` is an error — script stops.
- **`MISSION_CLEAR_ALL` before `MISSION_COUNT` is not needed and is
  actively harmful.** `MISSION_COUNT` implicitly discards the
  existing mission. Sending `CLEAR_ALL` first produces its own
  `MISSION_ACK` whose timing races with the subscription that
  `NextMissionRequest` sets up, causing the upload to mistake the
  CLEAR_ALL ACK for a premature acceptance of the new mission.
- **Mission upload may use either `MISSION_REQUEST` or
  `MISSION_REQUEST_INT`.** Handle both. The autopilot picks based on
  the `MISSION_COUNT.mission_type` and its own internal version
  state.
- **`MISSION_ITEM_REACHED` may not fire for the final RTL item if
  the plane loiters indefinitely.** Use armed→disarmed transition
  in `HEARTBEAT` as a parallel signal. Setting `RTL_AUTOLAND=1`
  makes the plane attempt to land at home after RTL, which produces
  the disarm.
- **gomavlink's `Decoder.Decode` returns `ErrMustSync` on a single
  bad byte.** Callers must call `Resync()` to recover. Without it,
  one byte of non-MAVLink in the stream (e.g. during a noisy boot
  transition) kills the reader for the rest of the run. Our
  `readLoop` calls `Resync` on any decode error and only gives up
  if Resync itself fails.

## 6. Output directory contents

After a successful run, `<output-dir>/` contains:

```
<output-dir>/
├── scripts/
│   ├── vfr_nav.lua            # copied from --scripts
│   └── vfr_landmarks.txt
├── logs/
│   └── 00000001.BIN           # the flight log
├── terrain/                   # downloaded by the autopilot at boot
├── eeprom.bin                 # autopilot persistent params
├── sitl.log                   # autopilot stdout/stderr (both launches)
└── ardusitl.log               # the harness's own log
```

Everything for that run is reproducible from this directory — no
state lives outside it. To replay/inspect, point a fresh `arduplane`
at this directory as its cwd:

```
cd <output-dir>
arduplane --model plane -I0 \
    --home <lat>,<lon>,<alt>,<hdg> \
    --serial0 tcp:0 --base-port 5760
mavproxy.py --master=tcp:127.0.0.1:5760
```

The eeprom.bin will be picked up automatically. This is also the
escape hatch when an ardusitl run hangs: kill ardusitl, then attach
MAVProxy this way to see what the autopilot is doing.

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
- **Parallel MAVProxy attachment.** Only one TCP client can hold
  port 5760 at a time, and the harness holds it. To inspect a
  running flight, you'd need to multiplex MAVLink through the
  harness and expose a secondary port. Doable, not currently
  worth the complexity.