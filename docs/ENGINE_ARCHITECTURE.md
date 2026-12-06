# Engine and UI: architecture

The rig software (`stewart-engine.exe`, the "engine") is a tray process without graphics that owns the R14 board link, the game
plugins and the game profiles, and serves a local API to clients: the new small app ([UI2_DESIGN.md](UI2_DESIGN.md)), scripts
and, later, the full UI. **APP48:** the engine runs the real rig functions of a build-47 board through the build-47 link
(sections 6, 12-14); the board is found by its USB identity, never by a COM number (section 13); a test-only serial-over-TCP
transport reaches a spare board on a Linux test host (section 14). What the firmware does on its own (homing rules, auto-home,
silence walk, the Pause button): [R14_FIRMWARE_BEHAVIOUR.md](R14_FIRMWARE_BEHAVIOUR.md).

Legend used below: **[M0]** built and tested in milestone M0; **[M1]** built and tested in M1 (simulated board only);
**[spec]** specified here, not built yet (the milestone that builds it is named).

## 1. Processes and ownership

```mermaid
flowchart LR
  subgraph PC["Windows user session"]
    G["Game (Assetto Corsa / iRacing)\nshared memory pages"]
    subgraph ENG["stewart-engine.exe (tray, no graphics)"]
      MAIN["main thread\ntray icon, menu, single instance,\nend-of-session"]
      API["control API server\n127.0.0.1:8775, exclusive\nconnection + push threads"]
      CORE["core thread\nstate / motion verbs, 1 Hz housekeeping"]
      STOP["stopAll(kind)\nany thread"]
      PM["plugin manager\nAC Raw SHM, iRacing SHM"]
      ST["stream thread\nplugin samples -> link"]
      LINK["R14Link\nlink thread (TIME_CRITICAL),\nheartbeat thread, log writer"]
      PS["profile store\none JSON per game"]
    end
    UI["stewart-platform.exe (full UI)\n[M4: a client of the engine]"]
    TOOLS["scripts, MCP bridge,\nbench runners"]
  end
  BOARD["R14 board (USB serial, found by its USB identity)\n[M0/M1: the simulated board\ninside the engine]"]
  G -- "shared memory" --> PM
  PM --> ST --> LINK
  PS -- "profile of the active game" --> LINK
  LINK -- "COBS lines" --> BOARD
  UI -- "JSON lines + subscribe" --> API
  TOOLS -- "JSON lines" --> API
  MAIN -- "STOP / E-STOP" --> STOP
  API -- "stop, estop" --> STOP
  API -- "state, motion verbs" --> CORE
  STOP --> LINK
  CORE --> LINK
  CORE --> PM
```

| Thing | Owner | Where it lives | State |
|---|---|---|---|
| Board port (the R14 by USB identity, or the simulated board) | engine only (`EngineCore` -> `R14Link`) | in the engine process | [M0] simulated board, status-only open; [M1] dry game streams; **[APP48] one open for the engine's life (homing and runs on the same open), the R14 found by its USB identity, port loss -> reopen for status** |
| Game plugins (DLLs) | engine (`PluginManager`) | `<exe_dir>\plugins` | [M0] scanned at start; [M1] activated, streamed |
| Game plugin packages (`*.simgame`) | engine (`games::Catalog`, `engine_games.cpp`) | `<exe_dir>\plugins` (shipped), `%LOCALAPPDATA%\stewart-engine\plugins` (user), extracted to `...\plugin-cache` | read at start: one file per game ([GAME_PLUGIN_FORMAT.md](GAME_PLUGIN_FORMAT.md), [ADDING_A_GAME.md](ADDING_A_GAME.md)); `game_list`, `game_activate` |
| Game profiles | engine (`gp::ProfileStore`) | `%LOCALAPPDATA%\stewart-engine\profiles` (`STEWART_PROFILE_DIR` overrides) | [M0] made / loaded; [M1] selected by the active plugin, handshake; [spec M4] edited from the UI (`profile_set`) |
| Engine settings | engine | `%LOCALAPPDATA%\stewart-engine\engine_settings.json` (own format; the app's `stewart_settings.json` is not touched) | [M0] |
| Per-user token | engine writes it once | `%LOCALAPPDATA%\stewart-engine\token` (64 hex) | [M0] |
| Engine log | engine | `...\stewart-engine\logs\engine-<date>-<pid>.log` + an in-memory ring (log_tail, subscribe) | [M0] |
| Board link logs (every TX / RX line, QPC time) | engine (`R14Link`) | `...\stewart-engine\logs\board-*.log` (or the path a client gives) | [M0] |
| Crash records | engine | `...\stewart-engine\crash\crash-*.log` + `.dmp` | [M0] |
| Session recipe (the game run's r14_open values) | engine | `<exe_dir>\config\game_session_ac.json` (versioned) | [M1] |
| Drawing, plots, 3D preview, tuning analysis, screenshots | full UI | `stewart-platform.exe` | today; [spec M4] as a client |

The full UI keeps working exactly as before (it owns its own link when it is started alone). Running both against the same
real board is not allowed until M4 (one program owns the port); in M0 / M1 the engine never opens a real port.

## 2. Build structure [M0]

- `stewart_core` (static library, `app/core/core.cmake`): `r14_link.cpp`, `plugin_manager.cpp`, `input_stream.cpp`,
  `automation.cpp`, `plugin_stats.cpp`, `serial_port.cpp`, `udp_transport.cpp`. It links `stewart_tune` (game profiles, the
  firmware's cue code, the tuning engine) and `stewart_math` (stewart-core submodule). No GLFW, ImGui or OpenGL.
- The GUI app and every existing test link `stewart_core` instead of listing those sources (the sources are unchanged).
- `stewart-engine` (`app/engine/`, `app/engine/engine.cmake`): links `stewart_core` only. A GUI-subsystem exe (no console
  window) with a plain `main()`.
- Not in the core yet: `profile_api.cpp`, `hil_handshake.cpp`, `pipeline_config.cpp` (they reach into the app's `App`);
  the engine has its own read-only profile verbs. The r14_open argument parser is a copy (`engine/r14_config_json.cpp`)
  so that `control_server.cpp` stays untouched; [spec M4] the app calls the shared one.

## 3. Thread model of the engine

| Thread | Does | Wakes | Priority | State |
|---|---|---|---|---|
| main (`engine-main`) | tray window and menu, the single-instance "show" event, the quit event, end-of-session | only on a message or an event (`MsgWaitForMultipleObjectsEx`, INFINITE) | normal | [M0] |
| core (`engine-core`) | state-changing and motion verbs one at a time; housekeeping once a second (tray state, power throttling) | a queued command, or 1 / s | normal | [M0] |
| accept (`engine-accept`) | accepts connections | per connection | normal | [M0] |
| one per connection (`engine-conn`) | reads lines; answers read verbs from snapshots; runs stops through `stopAll`; queues the rest for the core thread | per request | normal | [M0] |
| one push thread per subscribed connection (`engine-push`) | status / log push at the asked rate (absolute schedule, high-resolution waitable timer) | at the rate (1..100 Hz) | normal | [M0] |
| link (R14Link) | the board protocol, the arm / stop sequences, the profile handshake, COM:RAW per sample | per received line, sample, request or deadline (event-driven) | TIME_CRITICAL | [M0] (unchanged code) |
| heartbeat (R14Link) | COM:KEEP for boards before build 41; idle against a homing=41 board | never on build 41 | TIME_CRITICAL | [M0] (unchanged) |
| link log writer (R14Link) | writes the TX / RX log | per batch | below normal | [M0] (unchanged) |
| motion tick (`engine-tick`) | the PC side's fixed-rate motion work (section 3.1) | at the tick rate while the gate is open or a run is in hand; parked (1 check / s) otherwise | HIGHEST, power throttling off for the thread | [M1] |
| stream (`engine-stream`) | `InputStreamStage::run`: the active plugin's samples -> `R14Link::push` | per plugin sample (the plugin's notify event) | above normal | [M1]; started at the first plugin activation, ended at deactivation / quit |
| plugin threads (inside the DLLs) | read the game's shared memory | the plugin's own | the plugin's | [M1] |

### 3.1 The motion tick

The PC-side motion logic is not attached to a screen frame: it runs on its own low-latency background thread.

- One dedicated thread, `engine-tick` (`EngineCore::tickLoop`), THREAD_PRIORITY_HIGHEST (below the link thread's
  TIME_CRITICAL, above everything else), with Windows power throttling switched off for the thread (EcoQoS otherwise coalesces
  a background process's timers by up to ~300 ms on the measured PC).
- Paced by a **high-resolution waitable timer** (`CREATE_WAITABLE_TIMER_HIGH_RESOLUTION`) on an absolute schedule
  `t0 + n / rate`: no dependence on the 15.6 ms sleep granularity and **no process-wide `timeBeginPeriod`** (not needed: the
  high-resolution timer gives sub-millisecond wakes on its own, and the global timer resolution would raise the whole
  system's tick rate). A tick that is late by a whole period or more is counted as missed and skipped: never a burst to
  catch up.
- Rate: **250 Hz default** (settings `tick_hz`, 50..1000; `tick_set {hz}` at run time). Configurable up to 1000 Hz.
- Runs while the gate is open or a run is in hand; parked otherwise (no idle cost; it rechecks once a second and a verb that
  opens the gate or arms wakes it at once).
- Measured and exposed in `engine_state.tick`: `hz`, `running`, `ticks`, `late_over_1ms`, `missed`, and the lateness (actual
  wake minus scheduled time) p50 / p99 / p99.9 / max over the newest 20000 ticks plus the max since the start (test
  `engine_m1_tick`).
- Work on it in M1: the gate is re-asserted closed whenever motion is off (the tick never opens the gate: only the motion and
  arm verbs do, so a tick racing a stop cannot undo it), and the next arm's profile follows the active plugin's game and its
  profile revision (as the app's per-frame `App::profileSync`). Both are also pushed at once by the verbs and hooks, and
  **stops never wait for the tick** (`stopAll` acts on the link directly).
- The rate is a setting (`tick_hz`) and a verb (`tick_set`), and it changes **at rest only** (motion off, no run in hand:
  `tick_set` is refused `REFUSED` otherwise), so a run keeps one grid.
- **Hold policy (explicit, tested):** when a tick is late by a whole period or more (a process hold: the measured PC shows
  ~200 ms holds of the whole process about every 121 s, in the app AND in the engine), every grid point that passed is **skipped**
  (counted in `missed`) and the next tick runs at the **next grid point after now**. No catch-up burst, no late half-tick
  squeezed in, no phase shift of the grid (no drift). Proven by `engine_tick_timing` with injected 200 ms holds: skipped
  points = the hold length x rate (+-1), shortest interval after a hold >= half a period (measured 3.59 ms at 250 Hz,
  0.53 ms at 1000 Hz).

The iteration (`tick_bench`, `tick_timing.py compare`, 20 s per cell, a Ryzen 7 4700U laptop with the full app running beside
it; "LOAD" = another process with one busy thread per logical core; lateness = wake - scheduled; `missed` = grid points
skipped):

| Variant | 1000 Hz late p50 / p99.9 ms | 1000 Hz LOAD p50 / p99.9, missed | 250 Hz p99.9 / LOAD p99.9 | CPU at 1 kHz | Verdict |
|---|---|---|---|---|---|
| high-res timer, HIGHEST, throttling off | 0.300 / 0.651 | 0.257 / 0.568, 2 | 0.983* / 0.526 | 1.07 % | **chosen** |
| high-res timer, TIME_CRITICAL | 0.299 / 0.701 | 0.259 / 0.575, 0 | 0.625 / 0.531* | 1.08 % | same as HIGHEST; kept below the link thread |
| high-res timer, NORMAL priority | 0.305 / 0.810 | starved: 19867 of 20000 missed, 1.19 s stalls | 2.419 / starved | 1.11 % | rejected: a loaded PC starves it |
| high-res timer, HIGHEST, EcoQoS left on | 0.301 / 0.683 | 0.256 / 0.546, 0 | 0.608 / 0.536 | 1.07 % | no difference while measured in a console; kept off (the engine is a background process) |
| + MMCSS "Pro Audio" | 0.294 / 0.729 | 0.258 / 0.617, 228* | 0.612 / - | 0.97 % | no gain, a service dependency: rejected |
| + affinity to the last core | 0.312 / 0.838 | 0.259 / 0.643, 65 | 3.273 (584 ms stall) | 1.17 % | worse: rejected |
| spin-assisted (timer to due - 200 us, then spin) | 0.106 / 0.539 | 0.066 / 0.338, 0 | 0.584* / - | 3.35-3.97 % | better p50 at 1 kHz, no measurable gain at 250 Hz, 3-4x the CPU: not the default |
| Sleep(ms) + process-wide timeBeginPeriod(1) | -0.300 / 0.938 (ticks EARLY) | -0.328 / 0.728 | 1.242 / - | 0.49 % | early and coarser, changes the whole system's timer: rejected |
| timer-queue one-shot | no ticks in this implementation | - | - | - | whole-millisecond resolution by design: rejected |

(*) a cell that caught one of the PC's ~228 ms process holds (it shows as missed grid points, not as lateness).

Why the iteration stopped: the remaining lateness is the high-resolution timer's own wake latency (a steady ~0.26-0.30 ms,
p99.9 0.5-0.7 ms, max under 1 ms); every variant without spinning lands there, and spinning buys ~0.1-0.2 ms at 1 kHz only, at
3-4x the CPU, with no measurable gain at the default 250 Hz. A constant lead (aiming the timer early by the median) would only
move the distribution, not narrow it. What limits it: the OS timer / scheduler wake latency (~0.3 ms) and, far larger, the
PC's periodic process-wide holds (~200-230 ms about every 121 s), which no thread setting removes; the hold policy makes them
skips, never bursts. `tick_timing.py soak` runs the 10-minute soaks per rate and under load.

- Ready for later milestones (not in this task): the Mini and legacy board outputs (today driven per frame in
  `App::update`, `src/app.cpp:2050-2093`) move onto this thread: their per-tick output is the tick's work list; their
  transports keep their own threads.

There is no frame tick anywhere in the engine. The gate (motion on / off), the profile of the next arm and every stop are
pushed when they change: the `motion` verb and `stopAll` set the gate; the plugin activation and parameter hooks call
`R14Link::setProfile`; a plugin switch bumps the stop epoch. (The app does the same once per drawn frame in `App::update`.)

Power: Windows throttles background processes (EcoQoS), which delays timer wakes by up to ~300 ms (measured; `r14_link.cpp`
APP39 note). The engine is always a background process, so while a run is in hand (arming, streaming,
holding) it opts out of power throttling and switches back to the system's choice when the run ends [M1]. Idle, it stays
throttled (cheap). Homing (M3) still uses the link's own boost.

## 4. IPC contract

Transport: newline-delimited JSON over TCP on `127.0.0.1` only (no firewall prompt, nothing from the network). One request
per line, replies in order on the same connection; a connection may carry many requests. Port: the engine's settings
`control_port` (default **8775**), `STEWART_CTRL_PORT` or `--port`; **8770 is refused** until M4, because a running full app may
hold it. Bound with `SO_EXCLUSIVEADDRUSE`: no second program can bind `127.0.0.1:<port>` [M0, tested]. A program may still bind
`0.0.0.0:<port>` beside it (Windows allows a wildcard bind next to a specific one), but the loopback connections reach the
engine (the most specific binding wins) [M0, tested].

```
request : {"id": <int>, "cmd": "<verb>", "args": {...}, "token": "<64 hex>"}       token only where needed
reply   : {"id": <int>, "ok": true, "result": {...}}
       or {"id": <int>, "ok": false, "error": "<words>", "code": "<CODE>"}
push    : {"topic": "status", "seq": <n>, "t": <QPC s>, "data": {...}}
          {"topic": "log", "seq": <newest log seq>, "lines": [{"seq", "t", "source", "msg"}, ...]}
```

A first line that is not a JSON object closes the connection with no reply; so does any line starting with an HTTP method
(`GET`, `POST`, `OPTIONS`, ...): a web page cannot drive the engine through a browser [M0, tested with GET, a POST carrying an
E-STOP line in its body, an OPTIONS preflight and plain text].

### Verb classes [M0]

| Class | Token | Runs on | Verbs |
|---|---|---|---|
| read | no | the connection's thread, from thread-safe snapshots (never waits for the core thread) | `hello`, `ping`, `capabilities`, `engine_state`, `status`, `r14_status`, `log_tail`, `perf`, `plugin_list`, `game_list`, `profile_list`, `profile_get`, `profile_state`, `settings_get`, `autostart_get`, `session_get`, `stream_stats`, `subscribe`, `unsubscribe` |
| stop | no (stopping is always allowed) | the connection's thread, through `stopAll` | `stop`, `estop`, `r14_stop`, `r14_estop`, `motion {on:false}` |
| state | yes | the core thread | `r14_open`, `r14_close`, `board_status_open`, `plugin`, `game_activate`, `plugin_param_set`, `ui_launch`, `autostart_set`, `quit` |
| motion | yes | the core thread | `motion {on:true}`, `r14_arm`, `session_arm` [M1] |
| ui_only | - | refused `UI_ONLY` | screenshots, windows, plots, recordings, entities, MCA / geometry / HIL pages (the app's UI verbs) |
| later | - | refused `NOT_IN_ENGINE` | homing, gear, limit, tilt, css, cueax, live tune, PCB status, profile edits ([spec M3 / M4]) |
| test | yes, and only with `--test-seams` | the core thread | `debug_sleep`, `debug_crash`, `debug_sim_cued`, `debug_flush_board_log` |

`capabilities` prints the table (verb, class, one line). Error codes: `BAD_JSON`, `BAD_ARGS`, `UNKNOWN_VERB`, `UI_ONLY`,
`NOT_IN_ENGINE`, `TOKEN_REQUIRED`, `TOKEN_BAD`, `REFUSED` (with the link's own reason, e.g. `REAL_PORT_REFUSED`,
`NEEDS_HOME`, `ARM_REFUSED_NO_TOKEN`), `VERSION`, `TIMEOUT` (the core thread did not answer in 10 s, 65 s for `r14_close` /
`session_arm`; the command still runs), `SHUTDOWN`, `INTERNAL`.

### Version handshake [M0]

`hello {client, api}` -> `{app: "stewart-engine", engine_version, api: 5, api_min: 2, protocol: "jsonl-1", instance, pid,
state, token_required_for: [state, motion, test], topics: [status, log, rig, plot], subscribe_hz_min: 1, subscribe_hz_max: 100}`.
A client with `api` below `api_min` is refused `VERSION`. api 2 is the app's verb set (scripts written for the app work for the
verbs the engine carries, under the same names and argument keys); api 3 adds the engine verbs, classes, codes and subscribe.
[spec M4] The UI says hello first and refuses an engine whose api it does not know.
**api 4 (UI2)** adds the rig model for clients: `rig_state`, the `rig` and `plot` subscribe topics and the verbs `follow`, `home`,
`rig_load_set`, `drives_recheck`, `profile_resend`, `rig_settings_set`, `profile_set`, `profile_reset`, `profile_undo`,
`logs_export`, `board_command`, `boards_list` (and the test seam `debug_scenario`). **api 5 (APP48, current)**: the real build-47
board model (no MOCK facts on a build-47 board) and the verbs `home_stop`, `board_approve`, `board_forget`, `autohome_offer`,
`gear_confirm`, `pause_resume`, `pause_calibrate`. The fields and verbs: [UI2_DESIGN.md](UI2_DESIGN.md) section 4.

### Subscribe [M0]

`subscribe {topics: ["status", "log"], hz: 1..100}` on a connection: the reply, then push lines on the same connection.
`status` every 1/hz s on an absolute schedule (a late push is not followed by a burst); `log`: the new engine log lines,
checked at the same rate, sent only when there are any. One subscription per connection; requests on that connection still
work (replies and pushes are whole lines, never interleaved). A client that stops reading is dropped after a 2 s send timeout;
a client that dies is dropped at the next send. [spec M4] topics `samples` (the plugin stream, decimated), `board`
(the PCB status page), `metrics` (COM:LIVEM?), rates per topic.

## 5. The engine state machine (as the tray shows it) [M0]

```mermaid
stateDiagram-v2
  [*] --> no_board
  no_board --> status_only: status-only open (at start)
  status_only --> needs_home: COM:HOME? homed != 0x3f
  needs_home --> status_only: homed 0x3f (home verb or the board's own auto-home)
  status_only --> ready: session open with a token (session_arm / r14_open)
  needs_home --> ready: dry session (dry is not gated)
  ready --> streaming: arm (profile handshake on a profile=1 board)
  streaming --> holding: no new game data (build 41: the board holds)
  holding --> streaming: data again (the board ramps in)
  streaming --> ready: STOP / run end / plugin switch / gate closed
  streaming --> fault: E-STOP / board fault / profile mismatch
  holding --> fault: E-STOP
  fault --> status_only: board_status_open / a new session
  ready --> no_board: r14_close
  status_only --> no_board: r14_close
```

Mapping from the link (`tray_state_of`, `engine_core.cpp`): link closed -> `no_board`; FAULT -> `fault`; HOLDING -> `holding`;
SETUP / ARMING / STARTING / STREAMING / STOPPING -> `streaming`; HOMING or the board needs a home -> `needs_home`; a
status-only open (token taken from the board) or still OPENING -> `status_only`; READY / ENDED with a session token -> `ready`.
Icon colours: grey, blue, amber, green, cyan, yellow, red. Tooltip: "6DOF engine: <words> [simulated board]".
The simulated homing=41 board boots not homed, so the engine at start shows `needs_home` (correct: that is what the rig
shows after power-on).

## 6. Safety rules

Implemented [M0 / M1, APP48]. The rule in one line (header comment of `app/engine/engine_rig.cpp`): the engine never homes,
arms or moves by itself, except that it arms after a completed homing while automatic follow is on; the run then ramps in when
game data arrives.

- Nothing moves without a deliberate act. **APP48:** the engine opens its board ONCE at start with the session recipe's run
  bounds and the board's own token (11, the token the board's auto-home and every homing reference use), gate closed; the open
  itself sends only queries (COM:BUILD?, COM:STATUS, COM:GEAR?, COM:HOME?, COM:HINT?, R14:STATUS, COM:SILENCE?, COM:AUTOHOME?,
  COM:ESTOP?). M0/M1's status-only open (`token_auto`) could never arm; the APP48 open can, but only through these verbs, each with
  the token: `follow` (Start), `home`, `profile_resend`, `pause_resume`, and the M1 test verbs `session_arm` / `r14_arm`.
- **When the engine arms (the complete list, `engine_rig.cpp`):** (1) the driver's Start (`follow`); (2) the continuation of that
  Start: a retry every 3 s while it cannot start yet, the re-arm after a settings change while following (the board binds a
  profile at the arm), "Send settings again"; (3) after a completed homing while automatic follow is on: a homing the driver
  started with "Home the rig" OR the board's own homing (auto-home on motor power-on or at boot). `observe()` sets `want_follow`
  when the homing ends with all six homed; `rigHousekeeping()` then arms once the board is ready, and the armed run waits for
  game data and ramps in when it arrives. This is announced before it happens (`rig_state.next`, see
  [UI2_DESIGN.md](UI2_DESIGN.md) section 5).
- **Exceptions, where it waits for Start:** bare arms (bench test), the homing after a motor driver alarm (once), automatic
  follow off, and the state found after a restart of the engine, a lost port or a board fault. STOP also clears the wish to
  follow until the next Start.
- **When something homes:** the engine homes only on the driver's `home` verb. The BOARD homes by itself only when its own stored
  switches say so (`COM:AUTOHOME POWER 1` / `BOOT 1`, written only by the driver's answer to the first-run question or the
  Settings switch, read back); the engine never writes them otherwise and a blank board has both off
  ([R14_FIRMWARE_BEHAVIOUR.md](R14_FIRMWARE_BEHAVIOUR.md)). The engine only shows that homing (`rig_state.home.by =
  "rig controller"`) and sends nothing that moves during it (test `a48_autohome`: no SEEK from the PC during the board's homing;
  the arming afterwards is the follow of rule (3)).
- **The board's own settings** (rig setup, the two auto-home switches, the silence time, the pause mode and pause way, the gear
  confirmation) are written only by a driver's verb, between runs, and read back from the board; the engine stores none of them
  itself.
- **The sensor field:** `home` switches it on (R14:FIELD=1) when it is off, as the homing builds require; nothing else does.
- One stop routine, `EngineCore::stopAll(kind)`, for every stop (the API's stops, the tray, a plugin deactivation, the shutdown,
  `lastGasp`). It never waits for the core thread. **APP48:** a homing in hand (the engine's or the board's own auto-home) is
  stopped at once by COM:STOP (`homeStop`), before the ordered end of any run; `home_stop` is a stop-class verb (no token).
- Stops need no token (anyone on the PC may stop the rig); everything that changes state or moves needs the token.
- The board's own rules stay authoritative: the hold on data loss and the walk back to the middle on silence, needs-home, the 42b
  start guard and its refusals, the profile handshake, the LIVE bounds, the pause (E-stop) and its re-reference, the auto-home
  decision table. The engine shows them; it does not second-guess them.
- No run time cap on a run_cap=0 board (build 45 and later): the link sends max_s 0, so a run never ends for its time and the
  engine never re-arms for that reason (the M1 recipe's max_s 200 applies to older boards only).
- A plugin switch mid-run ends the run in order (build 43 rule).
- Engine killed: no stop goes out; the board holds, then walks back to the middle on silence. A new engine opens the board again
  (for status: gate closed) and never re-arms by itself (`stop_reason` "restart") [M1, tested; APP48 a48 tests]. A run still on
  the board is shown as "An earlier run is still on the rig controller"; STOP ends it.
- **Port loss (APP48):** reads failing for 0.5 s or three failed writes in a row = PORT_LOST: the link sends nothing more, the
  engine closes it, the app says "Connection to the rig controller lost", and the engine opens it again (status: gate closed)
  every 2 s once the board's USB identity is present again. The driver's Start is needed to move (`stop_reason` "lost").
- Crash: the handler requests the ordered stop, flushes the logs, writes a crash log and a minidump, ends the process.
- Real board: only with `--allow-real-port`, only by an approved USB identity (section 13); a port that is not an approved
  identity is refused (`BOARD_NOT_APPROVED`). Dry streams only unless the setting `board_dry` is false (default true; real motion
  is switched on deliberately at the M3 rig session).

Specified, not built:
- PC sleep: ordered stop first, then close the port (keeping the PC awake during a run is built: setting `keep_awake`).
- [spec M3] game detection; Engage / Park in the tray with a confirmation.

## 7. Single instance and token rules [M0]

- One engine per user session and instance name: a named mutex `Local\stewart-engine-<instance>` (instance `default` unless
  `--instance` / `STEWART_ENGINE_INSTANCE`; tests use their own names). A second launch sets the event
  `Local\stewart-engine-<instance>-show` (the first engine logs it, counts it in `engine_state.second_launches` and shows a
  balloon) and exits with code 3.
- Exit codes: 0 clean quit, 2 bad arguments (or port 8770), 3 already running, 4 control port taken, 5 data folder / token /
  log could not be set up; after a crash the exception code.
- The token: 32 random bytes (BCryptGenRandom) as 64 hex characters in `<data_dir>\token`, made at the first start (CREATE_NEW,
  so two racing starts agree), read at every start, compared in constant time, never logged. It is a per-user file in the
  user's profile: any program of that user can read it (the threat it stops is a web page or another user, not the user's own
  programs). [spec M4] the UI reads it; [spec] a "new token" tray action.

## 8. File locations [M0]

| What | Path | Override (tests) |
|---|---|---|
| exe, plugins | `<exe_dir>`, `<exe_dir>\plugins` | `STEWART_ENGINE_PLUGIN_DIR` |
| data folder | `%LOCALAPPDATA%\stewart-engine` | `STEWART_ENGINE_HOME` |
| settings | `<data>\engine_settings.json` | |
| token | `<data>\token` | |
| profiles | `<data>\profiles` | `STEWART_PROFILE_DIR` |
| logs | `<data>\logs` | |
| crash | `<data>\crash` | |
| auto-start dry-run record | `<data>\autostart_dryrun.json` | |
| session recipe | `<exe_dir>\config\game_session_ac.json` | settings `session_file`, `session_arm {file}` |

Never the working directory (a start from the Windows startup entry runs elsewhere): tested by starting from a foreign
directory (nothing written there, plugins found).

## 9. What is measured

- Idle with the simulated board open for status: engine vs the full app minimized in the same state.
- Stop latency: verb -> COM:STOP / COM:STREAM STOP on the simulated board, while the core thread is busy and while streaming.
- Streams at 60 / 250 / 1000 Hz: CPU of the engine vs the full app minimized.
- Holds over 60 ms of the whole process (`holdprobe.dll`, the same DLL in both programs) over 30 min of 1 kHz streaming. Result:
  the full app 18, the engine 15, every ~121.4 s in both (200-260 ms each). The engine draws nothing, so the freezes are not from
  the graphics side; they hit whichever process is measured, on a fixed cadence.
- The motion tick: `tick_bench` 10 min per rate (100 / 250 / 500 / 1000 Hz), under load, through holds (section 3.1).
- The new app's cost and the engine beside it: [UI2_DESIGN.md](UI2_DESIGN.md) section 9.

## 10. Milestones and what is built

| # | Built | Not yet |
|---|---|---|
| M0 | all of the above marked [M0] | - |
| M1 | session recipe file, plugins + stream thread in the engine, profile selection by plugin, build-43 handshake, arm, one stop, tests (rates, stop latency, plugin switch, kill, client kill, identical lines, soak) | the hotkey, game detection |
| M2 | APP48: the board by USB identity (approved identities, never a COM number), port loss and return, the test relay to a spare board (section 14), the real build-47 functions (section 12) | sleep handling; real motion on the rig (M3) |
| M3 | - | game mode in the tray (Engage, Park), hotkey, game detection |
| M4 | the subscribe channel (status, log, rig, plot) | the full UI as a client, panels moved, more topics |
| M5 | the auto-start toggle code path (dry-run record; the real HKCU Run write is compiled, switched off) | turning it on, retiring the in-process path |

## 11. Tests

`app/engine/tests/test_engine.py` (ctest `engine_*`, Python 3, each test its own engine instance and port 8791..8799):
`smoke`, `modules` (no opengl32 / glfw / d3d / dxgi loaded, no GL or ImGui symbol in the image), `single_instance`, `token`,
`http`, `exclusive_port`, `subscribe` (10 / 50 / 100 Hz within 3 %), `foreign_cwd`, `tray` (skips without a desktop),
`stop_latency`, `shutdown`, `crash`, `ui_launch`, `autostart`, `verbs`; M1 (`m1_tests.py`, the AC plugin fed by `ac_feed.py`
under a test prefix): `m1_stream`, `m1_stop_latency`, `m1_plugin_switch`, `m1_kill`, `m1_client_kill`, `m1_session_lines`
(launches the app on its own port), `m1_soak` (60 s in the suite; the 20-minute run is evidence), `m1_tick` (the tick in the
engine: parked at rest, rate refused mid-run, 250 / 1000 Hz lateness while streaming). `tick_timing.py` (ctest
`engine_tick_timing` on `tick_bench.exe`: 100 / 250 / 500 / 1000 Hz and the hold policy; `soak` and `compare` modes for the
long runs and the iteration).
**APP48** (`app48_tests.py`, ctest `engine_a48_*`, the simulated build-47 board): `a48_homing` (every homing start state through
the engine's verbs with the plain-word reason: no hint, in the magnet, below with a hint, above needing the confirmation, a stale
hint after a board reboot, platform mounted -> the torque-drop phases, bare arms), `a48_autohome` (first run on a blank board, the
board homing by itself on a power-on with no homing command from the PC and then following the game with automatic follow on,
alarm -> power cycle -> board homes -> waits for Start once, day two after a board reboot), `a48_silence`, `a48_pause` (rehome / ramp / wait / stop, power lost in a pause), `a48_rates` (AC
fixed tick at the plugin's ~333 /s, iRacing 360 /s play-out; zero lost / wrong-tag / out-of-order at the board model, zero
capped at the link; it found that two iRacing rows read in one late link wake were cut to the 8-sample burst: the link's wait
queue is now `kTickQueue` 24, the token bucket still caps the average), `a48_lap`
(the recorded lap through the engine vs the study, per axis), `a48_old_board` (build 41: status only), `a48_port_loss`,
`a48_identity`. `a48_lap` needs the recorded lap (folder in `STEWART_TEST_DATA`) and skips without it. `ui2_rig` /
`ui2_consistency` / `ui2_graph` run the rig-model walks on the real board flow ([UI2_DESIGN.md](UI2_DESIGN.md) section 8.3). A run
against a spare board through the test transport (section 14) is a manual check, not a ctest (it needs the test host).

## 12. APP48: the real rig functions

Every board fact the app shows comes from the board (`engine_rig.cpp` `BoardView`, from the link's status of a build-47 board,
real or simulated); `rig_state.mock` is empty on a build-47 board:

| Function | From the board | Engine verb / topic |
|---|---|---|
| Drive power, driver alarms | R14:STATUS alarm lines (all six = "Motor power off", one or more = a driver alarm), polled 2 Hz between runs | `rig_state.drives`, `drives_recheck` (a read) |
| Homed, homing, its result | COM:HOME? (1 Hz), the link's homing action (42b rules, `homeAll` with the rig setup), COM:SEEK6? / COM:DROP? progress, the guard's refusal line | `home {confirm}`, `home_stop`, `rig_state.home` (`by`, `result_code`, `drop_phase`) |
| Rig setup | COM:AUTOHOME? `rig_load` (NVS), written by COM:AUTOHOME LOAD | `rig_load_set` (read back) |
| Homing by itself (power-on / boot) | COM:AUTOHOME? `on_power` / `at_boot`; AUTOHOMEA state; AUTOHOME:END | `autohome_offer`, `rig_settings_set {auto_home_power, auto_home_boot}` |
| Silence time and phases | COM:SILENCE? `home_after_ms`, `phase` HOLD / WALKING_HOME / WAITING_HOME (1 Hz in a run) | `rig_settings_set {silence_s}`; phases `holding` / `walking_home` / `waiting_home` |
| Pause (E-stop) button | COM:ESTOP? state (HELD / DEBOUNCE / SETTLE / WAIT / REARM / REOPEN / REREF_* / FASTREF), `mode`, and on build 47c `way` and the fast re-reference phase | phases `paused` / `resuming` / `re_referencing`; `pause_resume`, `pause_calibrate`, `rig_settings_set {pause_mode, pause_way}` |
| Gear confirmation | COM:GEAR? `confirmed` (stored since build 46) | `gear_confirm` |
| Fixed tick, play-out, iRacing rate / gravity | the profile's cue mode (COM:CUEMODE, COM:RAWT at the plugin's rate), plugin parameters | `profile_set {cue_mode, tick_hz, playout, send_cap, plugin_param}`; raw_emit / rate_mode follow the cue mode (`syncPluginTiming`) |
| Refusal reasons | every board / link code | one plain sentence + what to do (`engine_reasons.h`; [UI2_DESIGN.md](UI2_DESIGN.md) section 6); the code under Technical details |

`next_up()` (the one rule for what happens next, [UI2_DESIGN.md](UI2_DESIGN.md) section 5) covers the board states: homing by
itself, motor power off, the pause states, a lost port, the first-run question, an old firmware, a refused setting. A board older
than build 47 (for example build 41) gets the status only: every motion and board-setting verb is refused `FIRMWARE_TOO_OLD` in
words.

Still not real (and why): the auto-start registry entry (written at install, M5; stored as a setting); "easing in" is timed 3.5 s
(the board reports no ramp-in state); the rig line is calculated with the controller's code, not read back.

## 13. APP48: the board by USB identity

- The R14's USB-Serial-JTAG function is identified by its parent USB device: VID 303A, PID 1001 and the USB serial number (the
  chip's MAC, of the form `AA:BB:CC:DD:EE:FF`). `r14_usb_list()` reads it with SetupAPI and the configuration manager,
  read-only; nothing is opened. The port spec `usb:303A:1001:<serial>` opens the ONE present port with exactly that identity
  (none: `BOARD_NOT_PRESENT`; two: `BOARD_AMBIGUOUS`; nothing opened either way). No serial device is ever opened to look at it.
- Approved identities live in the engine settings (`boards: [{name: rig|spare, vid, pid, serial}]`, `board_mode: usb`,
  `board_use: rig`). First connection: the engine opens nothing, `rig_state.phase = choose_board`, `boards_list.present` shows each
  R14 present (VID 303A only) by its serial number; the user clicks "Approve the rig controller <serial>" (`board_approve`); the
  engine stores it and opens that board from then on. `board_forget` removes one. A new rig PC needs only this one approval.
- The board is never chosen by a COM number, and nothing depends on machine-specific paths: exe-relative plugins / config,
  `%LOCALAPPDATA%` data, the identity.
- Port loss / re-plug: section 6. Before reopening, the engine checks the identity is present again (enumeration only).

## 14. APP48: the test-only transport to a spare board (milestone M2, dry)

For tests against a spare R14 that is plugged into another machine (a Linux test host), the link has a **test-only**
serial-over-TCP transport, used with a relay that the tester starts on that host for one test.

- Relay (on the test host, not part of the engine): listens on the host's LAN address only (never `0.0.0.0`), accepts one
  client at a time and only from the test PC; opens only the spare's port by its stable name (`/dev/serial/by-id/<board>`); holds
  a lock file for that board so no other job uses it meanwhile; sends one identity line `R14RELAY vid=303A pid=1001
  serial=AA:BB:CC:DD:EE:FF` first, then relays bytes unchanged; ends by itself after a maximum time or on SIGTERM. It is stopped
  after every test; nothing is installed.
- The test PC connects out to it (no listener, no firewall prompt).
- Engine: `--allow-real-port --test-board-tcp <host>:<port>` (for example `192.0.2.10:<port>`; command line only, never from
  the settings file). The link opens `tcp:<host>:<port>` only with `allow_tcp` (set only by that option), and only when the
  relay's identity line names the approved identity called "spare" (`BOARD_NOT_APPROVED` otherwise). Such a board is always
  DRY (COM:STREAM LIVE DRY; no REF, ARM, FIELD, SEEK: `home` is refused `DRY_TEST_MODE`).
- A dropped connection is a lost port (section 6): stopping and restarting the relay is the re-plug test.
