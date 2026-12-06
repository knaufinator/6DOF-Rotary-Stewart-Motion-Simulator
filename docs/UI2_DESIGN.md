# UI2: the small rig app (stewart-app.exe)

Design reference for the new small Windows app (`app/ui2/`, `stewart-app.exe`, called UI2 in the code) and the part of the
engine it relies on (`app/engine/engine_rig.cpp`, `engine_reasons.h`). The engine itself (threads, IPC, safety, board identity)
is described in [ENGINE_ARCHITECTURE.md](ENGINE_ARCHITECTURE.md); what the R14 firmware does on its own (homing, auto-home, the
silence walk, the Pause button) is in [R14_FIRMWARE_BEHAVIOUR.md](R14_FIRMWARE_BEHAVIOUR.md).

## 1. What the app is

Two programs run on the rig PC:

| Program | Words used in the app | Role |
|---|---|---|
| `stewart-engine.exe` | "rig software" | Tray process, no graphics. Owns the R14 board link (the only program that opens the port), the game plugins, the game profiles and the motion tick. Serves a local JSON-lines API on `127.0.0.1:8775`. Starts with Windows. |
| `stewart-app.exe` | "this app" | A window that only shows and changes. A client of the engine's API: it opens no board port, loads no plugin and keeps no motion state. |
| R14 board | "rig controller" | The electronics box on the rig. Keeps its own safety rules and its own stored setup (rig setup, homing by itself, silence time, pause mode, drive gear). |

Consequences:

- Closing the app changes nothing on the rig: the engine keeps running in the tray and a run in progress continues. Settings >
  About says so ("Closing this app does not stop the rig software or the rig"). A closed app costs nothing; the engine's own cost
  is in section 9.
- The app starts the engine only on the user's click ("Start the rig software", shown when the engine is not reachable),
  detached, so the engine does not end with the app.
- One app window per engine port (named mutex `Local\stewart-app-<port>`); a second start brings the first window to the front.
- Every sentence about the rig's state (headline, detail, what to do, what happens next) is composed by the engine in
  `rig_state`. The app composes none of them, so every client (this app, a script, a later phone client) shows the same words.

### 1.1 App structure

| File | Content |
|---|---|
| `ui2_main_d3d.cpp` | `stewart-app.exe`: Win32 + Direct3D 11 + Dear ImGui, drawn strictly on demand. Command line: `--engine-port N`, `--engine-home DIR`, `--engine-exe PATH`, `--engine-args "..."`, `--size WxH`, `--pos X,Y`, `--start-page drive\|feel\|rig\|games\|settings\|live`, `--automation-port N` (test only). Port 8770 is refused. |
| `ui2_main_gl.cpp` | `stewart-app-gl.exe`: the same UI on GLFW + OpenGL 3, built only for the cost comparison. |
| `ui2_app.cpp/.h` | The screens (platform-free ImGui code). |
| `ui2_net.cpp/.h` | The engine client: `ui2-net-state` (hello, `subscribe {topics:[rig]}`, reconnect every 1 s while the engine is gone), `ui2-net-request` (verbs on one connection, replies queued), `ui2-net-plot` (subscribed only while a graph is on screen). |
| `ui2_auto.cpp/.h` | The test-only automation channel (section 8.1). |
| `ui2_return.h` | The high-pass-only estimate of the return-to-the-middle time (used as a cross-check; the shown number comes from the engine). |

Drawing loop: the UI thread sleeps in `MsgWaitForMultipleObjectsEx` until a window message, the wake event (an engine push, a
reply, a plot batch, an automation command) or the app's own timer (a message that expires). It then draws as few frames as
needed (3 after input so ImGui settles, 1 after a data change) and sleeps again. Minimized: nothing is drawn. No frame loop, no
vsync spinning, no change of the system timer resolution.

Window: default client size 1100 x 780, minimum 900 x 620. Every click target is at least 40 px tall (most 46-54 px). One
window; nothing floats.

## 2. Navigation

```
Top bar (always): "6DOF Rig" + the engine's short state | message of the last action | STOP
Left rail (always): Drive | Feel | Rig | Games | Settings

depth 0  Drive     status card: headline (colour = level), detail, what to do, the one action for this state
                   "Automatic: ..." summary line + "Change in Settings >"
                   tiles: GAME > (Games) | MOTION: OPEN THE LIVE GRAPH > | RIG > (Rig)
                   Motion strength  -5 [slider 0..200 %] +5
depth 1  Feel      Motion feel for [game]: Motion strength (AC also: "45 % start", "65.6 % last rig runs");
                   Seat tilt for braking and long corners (Off, 1-4); Each motion: -10 -5 value +5 +10, Adjust >;
                   Live graph >; Undo: <last change>; Reset feel to defaults (two clicks)
         Rig       Now: <short state>; Rig setup: what is on the six arms? (Save: platform mounted / Save: arms bare);
                   Homing (Home the rig, the automatic line, Change in Settings >); Rig controller (approved identity,
                   drive gear) + Mini line; Motors 0-5 (top-view diagram + list); Technical details >
         Games     one card per game with a plugin: tested? in use? Open >
         Settings  Automatic behaviour (all switches, silence time, after the Pause button, re-finding home after a pause);
                   Help and logs (Export logs for support); About (versions, "Explain the three parts")
depth 2  Feel > Adjust (one motion): Strength, Smoothing (Off / Light / Medium / Strong), Return to the middle, its live
                   graph, "Compare before / after my last change", Reset this motion
         Feel > Live graph: one motion (game and rig panels) or All six; Show: "What the rig does (after your settings)" /
                   "What the game sends (before)"; Fit scale
         Rig > Technical details: rig software state and API, rig controller link and build, profile handshake and
                   digests, the rig software log (newest 30 lines), a raw command field (refused until milestone M4)
         Games > a game: Set up this game: Change its motion feel >, Copy settings from <other game> (two-step confirm),
                   Mark as tested / NOT tested, Reset to the defaults (two clicks), Undo
```

Rules:

- The top level answers "can I drive, and if not, what do I do" in one glance. Strength is the only setting at depth 0.
- Everything automatic is switched in ONE place (Settings > Automatic behaviour). Drive and Rig show only the engine's
  `next.summary` line with a link there.
- Advanced and technical detail is one or two deliberate steps away: Adjust per motion and the live graph (depth 2), board codes,
  digests, the raw link state and the engine log only under Rig > Technical details. A refusal shows its plain sentence on top and
  its code only under Technical details.
- Depth 2 pages have "< Back" top left and keep the rail; the live graph opened from Drive stays under Drive.
- Layout stability: the status card has one fixed height in every state, the action row sits at a fixed y, STOP never moves.
  The Undo button is always drawn last in its row so nothing shifts when it appears. A two-step confirm ("Click again: ...")
  accepts its second click only after a short delay, so a double click never confirms.
- Board settings (homing by itself, silence time, pause mode, pause way) are taken by the rig controller between runs only;
  while the rig follows, their controls are disabled with "Change it after STOP".

## 3. Vocabulary

The words come from the engine (`engine_rig.cpp`, `engine_reasons.h`) and the app's labels (`ui2_app.cpp`).

| Internal | Shown |
|---|---|
| engine, `stewart-engine.exe` | "rig software" (tray: "6DOF rig software: ...", "Start the rig software") |
| R14 board | "rig controller" |
| drive alarm (one or more alarm lines, not all six) | "motor driver alarm", "Motor 3 (rear left): motor driver alarm" |
| all six alarm lines (drive power gone) | "Motor power off" (its own state, not an alarm) |
| E-stop input of a build-47 board | "Pause (E-stop) button"; pausing is a state, never a fault |
| `stopAll(STOP)` | "STOP" ("the rig eases back to the middle and holds there") |
| motors | numbered 0..5 as on the rig; names from one layout table (`RigModel::motors`, `rig_state.motors`) |
| `rig_load` loaded / unloaded | "platform mounted on the arms" / "arms bare (bench test)"; "Rig setup: what is on the arms?" |
| homing (procedure) | "homing", "Home the rig"; the rest position is "the middle" (mid-height, seat level: the homed position) |
| homing started by the board (auto-home) | "Homing by itself...", `rig_state.home.by = "rig controller"` |
| `COM:AUTOHOME POWER` / `BOOT` | "Home by itself when I switch the motor power on" / "... when the rig controller starts and the motor power is already on" |
| session arm (`follow`) | "Start"; running: "Following <game>"; first 3.5 s after an arm: "Easing in to <game>..." |
| automatic follow setting | "Follow the game automatically after homing" |
| silence phases HOLD / WALKING_HOME / WAITING_HOME | "Holding: no game data" / "No game data: moving back to the middle" / "Waiting in the middle for the game" |
| profile handshake VERIFIED / MISMATCH | "confirmed by the rig controller" / "Game settings refused" + "Send settings again" |
| profile `verified` | "Tested on the rig" / "Not tested on the rig yet" |
| `COM:CUE gain_milli` | "Motion strength N %" |
| per-axis names | Accelerate and brake, Cornering, Bumps, Lean, Nose, Turning (short: Accel/brake ... Turning) |
| `COM:CUEAX lp` | "Smoothing": Off / Light (12 Hz) / Medium (6 Hz) / Strong (3 Hz) |
| washout (`COM:CUEWASH hp`) | "Return to the middle" (the word washout is not shown) |
| `COM:TILT` | "Seat tilt for braking and long corners" |
| digests, COBS, link and tray state names | only under Rig > Technical details |

## 4. The engine side: `rig_state` and the verbs (api 5)

`hello` answers `api: 5` (`api_min: 2`). Api 4 added the rig model for clients; api 5 is the real build-47 board model (no MOCK
facts on a build-47 board: `rig_state.mock` is empty there).

`rig_state` (also pushed by `subscribe {topics:[rig]}` whenever it changes, and at least every 2 s as a keep-alive):

| Field | Content |
|---|---|
| `phase`, `level`, `headline`, `short`, `detail`, `fix`, `actions[]` | the status card; `level` ok / info / warn / error; `short` is the top-bar text |
| `blockers[{code, text, fix}]`, `can_follow` | everything that prevents a run, in the order it must be resolved; the first one is the card |
| `next {now, after_home, power_on, summary, exceptions, home_then_follow}` | the "what happens next" sentences (section 5) |
| `stop_reason`, `stopped_by_you` | why the rig is not following (you, alarm, bench, auto_off, refused, fault, restart, lost, run_ended) |
| `run_end {code, text, todo, raw, ago_s, count_60s, recent, stopped_starting}` | the newest run the rig controller ended by itself (section 5.4) |
| `board {connected, simulated, dry, lost, engine_state, link_state, why, build, level, full, port, gear, gear_confirmed, identity}` | the rig controller |
| `drives {known, power, alarm_drive, alarm_lines, power_label, alarm_episode}` | motor power and driver alarms from R14:STATUS |
| `home {homed_mask, homing, by, progress_pct, result, result_code, result_todo, drop_phase, lost, board_attempt}` | homing |
| `rig_load`, `motors[{motor, name, angle_deg}]` | rig setup, motor layout |
| `game {plugin, name, key, active, data_hz, data_flowing, peak_pct, rig_peak_pct, peak_window_s, rig_following}` | game data; peaks over the last 2 s in 5 % steps |
| `profile {key, name, tested, board, board_raw, digest_app, digest_board, strength_pct, rev, undo, cue_mode, tick_hz, playout, dropped_other_game}` | the game's settings and their check by the board (`board`: confirmed, confirmed_kept, pending, ready, applying, not_accepted) |
| `motion {want_follow, moving, applying, silence_phase, last_stop, follow_error, fixed_tick}` | run state |
| `pause {state, label, paused, mode, fast_caps, way, fr_phase}` | the Pause (E-stop) button (section 7) |
| `settings {auto_start, auto_follow, notify, keep_awake, board_known, auto_home_power, auto_home_boot, silence_s, pause_mode, pause_way, autohome_offer, run_window_deg, run_window_max_deg, run_window_counts}` | engine settings and the board settings read back; `run_window_*`: the arm travel a game run may use (below) |
| `undo[{key, label, kind, restore, depth}]`, `attached`, `previous_app {path, exists}` | undo per game, run in hand, the full app's location |
| `mock[]`, `not_yet[]` | honest lists: `mock` only for a pre-47 board; `not_yet`: auto-start entry (written at install, M5), easing in (timed 3.5 s), the rig line (calculated, not read back) |

Verbs used by the app (class in brackets; state and motion verbs need the per-user token):

| Verb | What |
|---|---|
| `follow` (motion) | Start: arm on the open board (profile handshake on a profile=1 board). Refused `REFUSED` with the first standing blocker's text and fix (`[code: <blocker>]` for details) and nothing wanted, except for `board_fault` (Start clears it), `settings_not_accepted` (Start re-sends the settings) and `autohome_question` (test `a48_follow_blocked`) |
| `stop`, `home_stop` (stop) | ordered stop; stop a homing now |
| `home {confirm: below\|above, stop_first}` (motion) | home all six through the board's 42b rules; `stop_first` = stop following, then home |
| `pause_resume` (motion) | resume a paused run in pause mode "wait" |
| `profile_resend` (motion) | Send settings again (a fresh arm and handshake) |
| `rig_load_set {load}`, `autohome_offer {answer}`, `gear_confirm {gear}` (state) | board settings, written and read back |
| `rig_settings_set {...}` (state) | engine: `auto_start`, `auto_follow`, `notify`, `keep_awake`; board: `auto_home_power`, `auto_home_boot`, `silence_s` (0 or 0.5..600), `pause_mode` (rehome / ramp / wait / stop), `pause_way` (fast / full, build 47c); engine, between runs: `run_window_deg` (see below) |
| `drives_recheck` (state) | read the board's drive lines again (changes nothing) |
| `profile_set`, `profile_reset`, `profile_undo` (state) | edit / reset / undo a game's profile (undo is a stack of the newest 20 changes per game, in memory: `undo[].label` names the newest one, `undo[].depth` how many can be undone in turn; test `a48_undo_stack`); while following: ordered stop and an automatic re-arm with ramp-in ("applying your change", about 2 s) |
| `board_approve {serial, name}`, `board_forget {serial}` (state); `boards_list` (read) | the rig controller by USB identity |
| `logs_export` (state) | one `.zip` (newest logs, profiles, settings, state) to `Documents\6DOF Rig support\` (`STEWART_EXPORT_DIR` overrides) |
| `board_command {line}` (state) | refused `NOT_IN_ENGINE` until M4; nothing is sent |
| `subscribe {topics:[plot]}` (read) | every plugin sample since the last push: 13 columns (`t`, six game axes, six `rig_*` axes) in % |

**Arm travel while following (`run_window_deg`).** An engine setting in `engine_settings.json` (default 5.76 degrees = 8000
counts at gear 1, the session recipe's bench value, so nothing changes until the driver raises it). At each arm `rigArm()`
converts it with the board's `COM:GEAR? ppd_milli` and hands it to the link (`R14Link::setRunWindow`): the run's lane `limit` and
`live_win` take the counts, `window_cap` is raised to them when they are larger (it is never lowered below the recipe's: it also
caps the COM:TUNE window). It is never above the board's travel limit (`COM:LIMIT?` counts) or the link's LIVE ceiling (41000
counts, `kRunWindowMaxCounts`): `rig_settings_set {run_window_deg}` refuses a value outside 1..`run_window_max_deg` in words, and
while following ("Press STOP first"). The board's scale not read yet: the recipe's values. Rig page: "Arm travel allowed while
following: N degrees" with -1 / +1 (+1 asks for a second click). Test `a48_run_window` (the arm line the simulated board receives).

The plot's "rig" line is the rig controller's own cue code (`R14CueStage.h` via `gp::cue_tune`) run by the engine on every game
sample, including seat tilt; it is a calculation, not a read-back from the board.

## 5. What happens next: one rule

ONE function, `next_up(RigModel, BoardView, mismatch)` in `app/engine/engine_rig.cpp`, produces every sentence about what the
rig will do by itself. Its output is `rig_state.next`; the status card, the Rig page, the toasts (the replies of `follow` and
`drives_recheck` carry the same `next`) and Settings read these strings. The per-phase `next.now` is set in `rigStateJson()`
from the same values.

### 5.1 `after_home` (what follows a completed homing)

| Condition (checked in this order) | Sentence | `home_then_follow` |
|---|---|---|
| rig setup "arms bare" | "After homing it waits for Start: with bare arms it never follows the game by itself." | false |
| a motor driver alarm now or in the current alarm episode | "After homing it waits for Start: after a motor alarm it always waits for you once." | false |
| automatic follow off | "After homing it waits for Start: automatic follow is off." | false |
| otherwise | "After homing (yours or the rig controller's own) it eases in to the game by itself (automatic follow is on)." | true |

### 5.2 `power_on` (what the motor power coming on does)

| Condition | Sentence |
|---|---|
| no rig setup stored | "When the motor power comes on, nothing moves until the rig setup is chosen." |
| board switch "home by itself on power-on" on | "When the motor power comes on, the rig controller homes by itself (...is on), then eases in to the game by itself." or "... then waits for Start." (from `home_then_follow`) |
| switch off | "When the motor power comes on, it waits for you to press \"Home the rig\" (homing by itself is off on the rig controller)." |

### 5.3 `summary` and `exceptions`

`summary` = "Automatic: <homing part>; <follow part>; <silence part>." The follow part, in order: bare arms (never follows by
itself), an alarm (waits for Start once), settings refused (follows again once accepted), then for a homed rig that is not
following the `stop_reason` (alarm, refused, fault, you stopped it, the rig software restarted, the connection was lost, or
automatic follow off), else "waits for Start after homing" / "follows the game after homing". The silence part reads the board's
`home_after_ms` (0 = holds still, no walk back).

`exceptions` (shown once, Settings > Automatic behaviour): "It always waits for Start with bare arms (bench test), after a motor
alarm, after a restart of the rig software and after a lost connection."

### 5.4 The behaviour behind the sentences (`observe()` and `rigHousekeeping()`)

`observe()` turns board status transitions into PC-side facts:

- A drive alarm (alarm lines set, not all six) starts an alarm episode: `want_follow = false`.
- A homing (the engine's `home` or the board's own auto-home on motor power-on / at boot) is tracked while it runs. When it ends
  with all six homed:
  - after an alarm episode: the episode ends, `stop_reason = "alarm"` (waits for Start once);
  - bare arms: `stop_reason = "bench"`;
  - automatic follow on: `want_follow = true` (the rig follows by itself);
  - automatic follow off: `stop_reason = "auto_off"`.
- A homing that ends without all six homed keeps its result code (the guard's refusal or the board's AUTOHOME result) for the
  status card.

`rigHousekeeping()` (core thread, 1 Hz) arms while `want_follow` is set and the board is ready (connected, build 47, homed, motor
power on, no alarm, rig setup stored, no homing, no refused settings): a retry every 3 s (0.5 s while applying a feel change).
The armed run waits for game data and ramps in when it arrives ("Ready: start driving", then "Easing in", then "Following").

`want_follow` is cleared, and the rig waits for Start, by: STOP (`stop_reason = "you"`), a run fault (`"fault"` or `"alarm"`),
a start of the engine (`rigStart()` sets `"restart"`), a lost port (`"lost"`, set by the engine's port watch), and the second run
in a minute that the rig controller ended by itself (`"run_ended"`, below).

**Runs the rig controller ends by itself.** The board ends a run on its own for its own reasons (`STREAM:END end=CUE_CLIP`: an arm
reached the edge of the allowed travel; `end=LIVE_DIVERGENCE`: the motion asked for was faster than the motors could follow;
[motion-guide.md](motion-guide.md)); it eases back to the middle and keeps its reference. `rigHousekeeping()` sees each ended run
once (the link's run count): an end that is not `CONSOLE_STOP` (a stop from this PC) is counted, written to the engine log as one
line with the raw `STREAM:END6` line, and kept in `rig_state.run_end {code, text, todo, raw, ago_s, count_60s, recent,
stopped_starting}`. One such end: the rig is armed again by itself as before, and for a minute the card's detail adds "The last run
ended early: <reason> It started again by itself." Two within 60 s: no more automatic arms; phase `run_ended` (level warn, actions
`follow` and `open_feel`) with the reason and the fix "Lower Motion strength or add smoothing on the Feel page, then press Start."
Start (`follow`) clears it and the count; STOP and a homing replace it as usual. Test: `a48_run_end` (the simulated board ends a
run through `debug_scenario {run_end: "CUE_CLIP" | "LIVE_DIVERGENCE"}`).

### 5.5 `next.now` per phase

| Phase | `next.now` |
|---|---|
| `choose_board` | "Nothing moves; the rig software opens no port until you approve one." |
| `no_board` | "Nothing moves from here; the rig controller keeps its own safety rules (it walks back to the middle when the game data stops)." |
| `firmware_old` | "Nothing moves from this app." |
| `motors_off` | `power_on` |
| `fault` (motor driver alarm) | "Nothing moves until the motor power is switched off and on. " + `power_on` |
| `fault` (board fault) | "It waits for Start." / "It waits for \"Home the rig\"." |
| `board_run` | "STOP ends it; then the rig waits for Start." |
| `choose_load`, `gear_unconfirmed` | "Nothing moves until the rig setup is chosen." / "... until the drive gear is confirmed." |
| `autohome_question` | "Nothing moves now. Your answer is stored on the rig controller." |
| `homing` | `after_home` (homing by the rig software) |
| `needs_home` | "Nothing moves until you press \"Home the rig\". " + `after_home` |
| `settings_not_accepted` | "After \"Send settings again\" it eases in to the game right away." |
| `starting`, `waiting_game` | "It eases in as soon as the game sends motion." |
| `easing_in`, `following` | "It follows the game now. STOP eases it back to the middle." (easing in: "gently for a few seconds" first) |
| `following` while applying a change | "It eases back in to the game in about 2 s." |
| `holding`, `walking_home`, `waiting_home` | section 7.2 |
| `paused`, `resuming`, `re_referencing`, `stopping` | section 7.1 |
| `stopped` | "It waits for Start (<why>); after Start it eases in to the game." |
| `run_ended` | "It waits for Start (the rig controller ended the run twice within a minute); after Start it eases in to the game." |

The homing card of a homing the rig controller started by itself carries the same after-home sentence as a homing the driver
started. The `stopped` branch for `stop_reason = "board_home"` is kept for older states but is no longer produced by `observe()`.

## 6. Refusals and reasons in plain words

`app/engine/engine_reasons.h` holds one table, `reason_table()`: every reason code the rig controller, the link or the engine
gives for a refusal, a stop or a failed homing, with ONE plain sentence (`text`), what to do (`todo`) and whether it is a fault.
`reason_code_in()` finds the code inside a board or link message; `reason_text()` / `reason_todo()` return the words, and an
unknown code gets a general sentence ("the code is under Technical details"), never a raw code on top. A verb refused by the
engine answers `REFUSED` with "<text> <todo> [code: <CODE>]" (`refuse_code()` in `engine_rig.cpp`); the app shows the words and
puts the code under Technical details.

The table covers: the homing start guard (build 42 / 42b), the firmware's homing parameter checks, the seek and drop-homing
results, the board's own auto-home results, runs and the settings check, the board identity, and the Pause button. A
representative part:

| Code | What the app says | What to do |
|---|---|---|
| `CLOSED_NO_HINT` | An arm is not at its sensor and the rig controller has no saved position for it, so it cannot tell whether the arm is above or below home. Nothing moved. | Look at the arms; press "Home the rig" and choose "The arms are below home" or "The arms are above home". |
| `ABOVE_NEEDS_CONFIRM` | An arm is above its home by more than the 10 degrees the rig controller may move down without your confirmation. Nothing moved. | If they are above home, press "Home the rig" and choose "The arms are above home". |
| `RIG_LOAD_UNSET` | The rig controller does not know what is on the arms: the rig setup is not chosen yet. Nothing moved. | Choose the rig setup. |
| `FIELD_OFF` | The sensor power is off, so the arms' sensors cannot be read. Nothing moved. | Press "Home the rig" again: it switches the sensor power on first. If it stays off, check the 12 V sensor supply. |
| `NO_CALIBRATION` | The rig controller has no home calibration for an arm. Nothing moved. | Set it up once with the full app (Equipment > Homing). |
| `SEEK_DOWN_CAP` | An arm went down the allowed 10 degrees without reaching its sensor and stopped there. | If it is above home, press "Home the rig" and choose "The arms are above home". |
| `SEEK_ESTOP` | The Pause (E-stop) button was pressed during homing; the arms stopped where they were. | Release the button and press "Home the rig" again. |
| `SEEK_DRIVE_ALARM` | A motor driver reported an alarm during homing; the arms stopped. | Switch the motor power off and on, then home again. |
| `DROP_TORQUE_NOT_RELEASED` | The motors did not let go of the arms when asked, so the drop homing stopped. | Check the drives' torque-enable wiring and settings, then home again. |
| `SETTING_OFF` | Homing by itself is switched off on the rig controller. | Press "Home the rig", or switch "Home by itself when I switch the motor power on" on in Settings. |
| `BOOT_SETTING_OFF` | The motor power was already on when the rig controller started, and "Home by itself when the rig controller starts" is off. | Press "Home the rig", or switch the motor power off and on. |
| `GEAR_NEVER_CONFIRMED` | The drive gear has never been confirmed on the rig controller, so it does not home or move. | Confirm the drive gear on the Rig page. |
| `NEEDS_HOME` | The rig needs homing before it can move. | Press "Home the rig". |
| `PROFILE_MISMATCH` | The rig controller checked this game's motion settings and they did not match what the rig software sent, so it will not move for this game. | Press "Send settings again". If it repeats, reset this game's settings in Games. |
| `LIVE6_REFUSED` (the start of a run refused) | The rig controller refused to start the run. (Shown on the `stopped` card after the refusal; on a dry board: "The rig controller refused to start the dry test run. In dry test mode it starts a run only while its Pause (E-stop) input is held, so that the motors cannot move.") | Press Start again. If it repeats, export the logs. (Dry: "Hold the Pause (E-stop) input (press the button, or connect the input as on the rig), then press Start.") |
| `CUE_CLIP` (a run the rig controller ended) | An arm reached the edge of the allowed travel, so the rig controller ended the run and eased back to the middle. | Lower Motion strength on the Feel page, or allow more arm travel on the Rig page ("Arm travel allowed while following"), then press Start. |
| `LIVE_DIVERGENCE` (a run the rig controller ended) | The motion asked for was faster than the motors could follow, so the rig controller ended the run and eased back to the middle. | Lower Motion strength or add smoothing on the Feel page, then press Start. |
| `ARM_REFUSED_PROFILE_NEEDS_PLAYOUT` | This game's settings use "play out every sample", which this rig controller's firmware does not have. | Switch it off in Games > this game > Advanced, or update the firmware. |
| `ARM_REFUSED_LANE_RATES` | The speed limits of the motion preset in force were refused by the rig software's own check before the start (they are outside what this rig allows), so nothing moved. | Feel page: choose another motion preset, then press Start. If it is one of your own presets, correct its speed values (they must stay within the shipped presets' limits). |
| `PORT_LOST` | The connection to the rig controller was lost (cable, USB or its power). | Check the USB cable and power. The rig software reconnects by itself and then only shows the status; press Start again to move. |
| `BOARD_NOT_PRESENT` | The approved rig controller is not plugged in (no USB device with its serial number). | Plug in the rig controller's USB cable. |
| `BOARD_NOT_APPROVED` | No rig controller has been approved on this PC yet. | Rig page: check the serial number shown and approve the rig controller. |
| `BOARD_AMBIGUOUS` | Two USB devices carry the same rig controller identity, so none is opened. | Unplug the one that is not the rig controller. |
| `FIRMWARE_TOO_OLD` | The rig controller's firmware is older than build 47, so the rig software only shows its status; nothing moves from here. | Update the rig controller to build 47 (or use the previous app). |
| `DRY_TEST_MODE` | The rig software runs this rig controller in dry test mode: it streams without motion and does not home. | Nothing (a test setup). |
| `ESTOP_DURING_REREFERENCE` | The Pause button was pressed while the rig was re-finding its home, so the position is lost. | Release it and press "Home the rig" (nobody in the seat). |
| `STREAM_ESTOP_REFERENCE_DROPPED` | The Pause (E-stop) button ended the run (the pause setting is "stop"). | Release it and press "Home the rig". |
| `DRIVE_POWER_LOST_ALARMS_3F` | The motor power went off, so the arms' position is no longer known. | Switch the motor power on. |

The full list (about 80 codes) is `reason_table()` in `app/engine/engine_reasons.h`. Besides the table, `rigStateJson()` builds the
blocker texts for states that are not a board code (no approved board, lost connection, old firmware, an earlier run still on the
board, motor power off, a motor driver alarm naming the motor and its position, rig setup missing, the first-run question,
homing, needs homing, settings refused).

## 7. Pause (E-stop) and silence states

### 7.1 The Pause (E-stop) button (build 47 and later)

A pause is a state (level info), never a blocker and never a fault: the run, its reference and its settings stay. The phases
come from `COM:ESTOP?` (`rig_state.pause`):

| Phase | When | Headline | `next.now` |
|---|---|---|---|
| `paused` | button pressed | "Paused (Pause button)" | by pause mode: rehome: "After the release it re-finds its home by itself, the fast way (about 5 s; nobody in the seat), then eases back in to the game." (fast) or "..., the full way (about 21 s; nobody in the seat) ..." (full, build 47c) or "..., a full re-homing (about 20 s on this rig controller; ...) ..." (boards before 47c); ramp: "After the release it eases back in to the game by itself."; wait: "After the release it waits for Resume."; stop: "This pause setting ends the run: then press \"Home the rig\"." |
| `paused` (state WAIT) | released, mode wait | "Paused (Pause button): press Resume" | "It waits for Resume, then eases back in." (action `pause_resume`) |
| `resuming` | released, motion switching back on | "Resuming after the pause..." | "It eases back in to the game." |
| `re_referencing` (state FASTREF, build 47c) | fast re-reference after the release | "Re-finding home after the pause (fast)..." | "Then it eases back in to the game (about 5 s from the release)." |
| `re_referencing` | full re-homing after the release | "Re-finding home after the pause..." | "Then it eases back in to the game." |
| `stopping` | STOP during a pause | "Stopping: back to the middle..." | "Then it holds in the middle and waits for Start." |

The fast re-reference of a build-47c board (capability `estop_fastref=1`, `pause.fast_caps`) shows its step from `pause.fr_phase`
in the detail line: PLAN / MOVE "each arm moves briskly to just below its home sensor", CHECK "checking every arm is below its
home sensor", APPROACH "each arm moves slowly up to its home sensor's lower edge, where its count is set again", STOPPING "stopping
(an arm is not where it should be: the full re-homing follows)", otherwise "finishing". The detail always ends "Keep out of the
seat."

Settings (stored on the rig controller, between runs only):

- "After the Pause button is released": Re-find home, then ease in (`rehome`, default) | Ease in at once (`ramp`) | Wait for
  Resume (`wait`) | End the run (`stop`).
- Build 47c only: "Re-finding home after a pause": **Fast (about 5 s)** (default) | **Full re-homing (about 21 s)** (measured on build 47c: about 4.6 s fast, about 21 s full)
  (`pause_way` fast / full). Fast: each arm moves to just below its home sensor, then slowly up across the sensor's lower edge,
  where its count is set again; any arm not where it should be falls back to the full re-homing.

A pause that loses the position ends in a reason code (`ESTOP_PAUSE_DRIVE_ALARM`, `ESTOP_PAUSE_TORQUE_LOST`,
`ESTOP_PAUSE_FIELD_OR_POWER_LOST`, `ESTOP_DURING_REREFERENCE`, `STREAM_ESTOP_REFERENCE_DROPPED`): then "Home the rig".

### 7.2 Silence: the game stops sending

The board holds on data loss and walks back to the middle after its silence time (`COM:SILENCE?`: `home_after_ms`, phase). The
engine shows the phases while a run is in hand:

| Phase | Board phase | Headline | `next.now` |
|---|---|---|---|
| `holding` | HOLD | "Holding: no game data" | "If the game stays silent, after N s the rig controller moves it slowly back to the middle; when the game sends again it eases back in." (silence time 0: "It holds until the game sends again, then eases back in.") |
| `walking_home` | WALKING_HOME | "No game data: moving back to the middle" | "When the game sends again it eases back in." |
| `waiting_home` | WAITING_HOME | "Waiting in the middle for the game" | "When the game sends again it eases back in." |

The rig stays homed throughout; no time limit applies while the game is silent. Settings > "When the game stops sending, wait":
1 / 3 / 5 / 10 / 30 s or Never (0); the board accepts 0 or 0.5..600 s.

## 8. Test harness

### 8.1 App automation channel

`stewart-app.exe --automation-port N` (test only) opens a local JSON-lines channel. Commands: `size`, `truth` (the app's page,
recorded control rects and state, for judges only), `screenshot {path}`, `move` / `click` (`button`, `double` / `count`) /
`down` / `up` / `scroll` at `x, y` (window client pixels), `type`, `key`, `resize {width, height}` (client size; the window's minimum of 900 x 620 applies), `quit`. In this mode the window title is "6DOF Rig
(test mode)", synthetic input wins over the real mouse and Explorer is never opened. Every important control records its rect
(`App::rect`), so scripts can click by name instead of by pixel. `truth.buttons` lists every button of the last whole frame that is on screen, with its rect and the x range of the window (card) it sits in: `[label, x0, y0, x1, y1, window x0, window x1]`.

### 8.2 Tools in `app/ui2/tools/`

| Tool | Use |
|---|---|
| `ui2scenario.py` | `list`, `start <scenario>`, `stop`, `status`, `truth`, `judge <task-id>`, `feed <hz>`, `kill-app` / `kill-engine`, `start-app` / `start-engine`, `physical <action>`. Starts a fresh engine (own data folder under `app/ui2/run/home`, ports 8791-8795, `--test-seams`, the simulated build-47 board, fast homing values), the AC test feed under a test shared-memory prefix and the app with its automation channel (ports 8796-8799). Every scenario is reached through the real verbs; `debug_scenario` moves only the simulated hardware. Physical actions: `motor-power-off`, `motor-power-on`, `motor-power-cycle`, `pause-press`, `pause-release`, `motor-3-alarm`, `game-pause`, `game-resume`. State in `app/ui2/run/current.json`. Never touches a COM port or port 8770. |
| `ui2drive.py` | Operates the app from outside like a user: `size`, `screenshot`, `click`, `move`, `drag`, `scroll`, `type`, `key`, `wait`. Reads the automation port from the state file. |
| `tasks.json` | 36 tasks: scenario, the user's words, an objective check on `truth` (`t`, and `t0` at the scenario start), an answer key, a click budget. |
| `designer_walk.py <out-name> [task ids]` | Scripted regression walk of the tasks: clicks per task, a screenshot per step, the judge's verdict; writes `shots/<name>/walk.txt`. |
| `layout_check.py` | Part 1: STOP, the Settings link, the three tiles and the strength slider at the same pixels in every steady phase (15 scenarios). Part 2: no control moves on Feel, Adjust and the game page when Undo or a confirm row appears; a double click does not confirm. Part 3: the return time on Adjust and in the graph box equal `profile_get.return_s`. Part 4: the before/after caption equals the graph marker; the sign line of an inverted axis. Part 5 (`truth.buttons`): on Drive and Rig in every steady phase, and on Rig with a rig controller waiting for approval at 1100, 1000 and 900 px wide, no button covers another and none runs past its card's edge (the waiting controller is a made-up one, `debug_scenario {usb_present: [{serial}]}`, listed only). `--rig-only` runs Part 5's window sizes alone. |
| `measure_ui2.py --out DIR [--secs 30 --windows 3]` | CPU / GPU / wakes / memory of both app builds and the engine (section 9). Imports `measure_engine.py` from the folder named by `STEWART_ENGINE_TOOLS`. |
| `resilience_ui2.py` | Kills the app while following and the engine while the app is open; checks the run continues and the app recovers. |
| `ui2feed.py`, `ui2lapfeed.py` | Synthetic AC feed; a recorded AC lap replayed under a test prefix (from `STEWART_TEST_DATA`). |
| `lap_rms.py [--secs 300]` | Follows the recorded lap, takes the cue trace (`debug_cue_trace`), replays it through `ui2_cue_check` and prints game / rig RMS and peak per motion. |
| `try_it.py`, `TRY_IT.cmd`, `TRY_IT.txt` | Hands-on trial with the real mouse: engine (port 8791, own instance and data folder under `app/ui2/run`, exports kept there) on the simulated build-47c board, the recorded lap as the game, the app in normal input mode, all children in one kill-on-close job object. Console keys: P game pause, M motor power cycle, A motor 3 alarm, B Pause button, K / O close / open the app, E stop the engine, R reset, Q quit. `--script "P,P,M,..." [--step-wait 6]` runs keys without a console. `TRY_IT.txt` is the walkthrough. |
| `build.ps1 [-Build dir] [-Deps dir] [-Target t] [-Config] [-Log name]` | Configures and builds the app tree at below-normal priority, one job; logs in `<build>/logs`. |
| `ctest.ps1 [-Build dir] -Name tag [-Regex r] [-Exclude r] [-ExcludeLabel l]` | ctest one test at a time, below-normal priority. |
| `make_bin.ps1 [-Build dir]` | Copies the engine, both app builds, the full app, plugins and config into `app/ui2/bin` with `SHA256SUMS.txt`; refuses while a process runs from there. |

Environment variables:

| Variable | Read by | Meaning |
|---|---|---|
| `STEWART_RIG_BUSY` | `build.ps1`, `ctest.ps1`, `ui2scenario.py`, `try_it.py` | names a file that marks a live rig session; if it exists, nothing is built, tested or started |
| `STEWART_APP_BIN` | `try_it.py` | the folder with the built programs (default `app/ui2/bin`) |
| `STEWART_UI2_STATE` | `ui2drive.py` | the harness state file (default `app/ui2/run/current.json`) |
| `STEWART_TEST_DATA` | `ui2lapfeed.py`, `engine/tests/app48_tests.py` | the folder with the recorded lap and its study; `a48_lap` skips without it |
| `STEWART_ENGINE_TOOLS` | `measure_ui2.py` | the folder of `measure_engine.py` (not in the repository) |
| `UI2_SIZE`, `UI2_FEED=synth` | `ui2scenario.py` | app window size (default 1100x780); synthetic feed instead of the lap |
| `STEWART_ENGINE_HOME`, `STEWART_AC_SHM_PREFIX`, `STEWART_EXPORT_DIR` | set by the harness for the engine | data folder, test shared-memory prefix, export folder |

### 8.3 Engine tests

`app/engine/tests/test_engine.py <test> --exe <stewart-engine.exe> --work <dir>`, registered in `app/engine/engine.cmake` as ctest
`engine_<test>`; each test starts its own engine instance on its own port, on the simulated board, and exits 77 to skip.

- `ui2_rig`, `ui2_consistency`, `ui2_graph` (`tests/ui2_tests.py`): the rig model's phases and words in order, refusals with reason
  and fix, pushes on change, the plot topic, a profile change while following re-arms, a stop is not undone by automatic follow,
  logs export, raw commands refused; the consistency walk over the board model's states (incl. the pause and the board homing at
  power-on and after an alarm) checks headline, detail, fix, `next.*` and the short state never contradict; the graph test
  replays the traced samples through an independent cue stage (`ui2_cue_check`, `tests/cue_check.cpp`) and compares sample for
  sample, units and return times.
- `a48_homing`, `a48_autohome`, `a48_silence`, `a48_pause`, `a48_rates`, `a48_lap`, `a48_old_board`, `a48_port_loss`,
  `a48_identity`, `a48_autohome_end` (the board keeps its auto-home end state DONE / FAIL, as firmware 47c does: not "homing",
  the rig setup accepted, STOP is the ordered stop), `a48_run_end` (section 5.4) (`tests/app48_tests.py`): see [ENGINE_ARCHITECTURE.md](ENGINE_ARCHITECTURE.md) section 11. `a48_autohome` checks
  that after the board's own homing with automatic follow on the engine follows the game, with no homing command from the PC, and
  that after an alarm and a power cycle it waits for Start once.

## 9. Measured cost

Method (`measure_ui2.py`): process cycle counts at the start and end of each window / nominal clock / window = % of one core;
context switches per thread per second = wakes; the GPU engine utilisation counters of the process, summed, mean of 1 s samples.
Three 30 s windows per case, a fresh scenario per case, simulated board, the AC test feed writing its page 1000 times a second
(the AC plugin hands the engine at most 100 samples/s). Hardware: Ryzen 7 4700U laptop, integrated Radeon graphics.

| Case | stewart-app (D3D11) CPU / GPU | GL build CPU / GPU | Engine CPU |
|---|---|---|---|
| App closed (engine alone, armed, waiting for the game) | - | - | 1.5-1.9 % |
| Open, idle on Drive | 0.008-0.010 % / 0 % (about 0.5 wakes/s, 0 frames/s, 27.5 MB working set) | 0.010-0.017 % / 0 % | 1.7-2.3 % |
| Drive during the stream | 0.20-0.28 % / 0.34-0.43 % | 0.46-0.90 % / 0.24-0.48 % | 2.8-3.0 % |
| Live graph during the stream | 1.94-2.07 % / 2.8-2.9 % | 5.6-6.1 % / 2.6-2.9 % | 3.0-3.3 % |
| App minimized during the stream | 0.056-0.072 % / 0 % | 0.055-0.11 % / 0 % | 2.7-3.1 % |

Both builds cost almost nothing when nothing changes: the saving is the on-demand loop, not the toolkit. Where frames are drawn
(the live graph) D3D11 costs about a third of the CPU of the OpenGL path and less memory (the OpenGL driver adds about 60 MB of
private memory and its own threads), so `stewart-app.exe` is the D3D11 build. Drive during a stream redraws when the Motion
tile's 2 s peak (5 % steps) or the rounded data rate changes.

Engine side: idle with the board open it polls the board's settings (`COM:AUTOHOME?` every 1.5 s, `COM:ESTOP?` every 5 s, not
while a run is wanted) and wakes about 1100 times a second (the link thread and the 250 Hz motion tick). Armed and waiting for the
game, the AC plugin's reader polls the shared memory, which is most of the difference to an unarmed engine.

## 10. Design facts kept from the evaluation

- Return to the middle has ONE definition (`ui2::cue_return_s`, `app/engine/ui2_return_cue.h`): a steady 20 % push on one motion
  through the rig controller's motion code (`r14::CueStage` from the profile, 100 samples/s); the time from the start of the push
  until the output stays below 10 % of its peak. `profile_get.return_s[6]` carries it; Adjust, the graph box and the change words
  all print it. Shipped AC profile: Cornering 0.75 s, Bumps 0.63 s, Lean 1.11 s; smoothing adds to it.
- Sign words follow the plugin contract (`app/plugins/ac_shm.h`): surge + = speeding up, sway + = accelerating right, heave + = up,
  roll + = right side down, pitch + = nose up, yaw rate + = nose turns left; both graph lines are after the game's invert
  settings.
- "Easing in" is timed (3.5 s after an arm while data flows): the board reports no ramp-in state.
- A feel change while following is applied by an ordered stop and a re-arm (the board binds a profile at the arm), felt as a
  short ease-out and back in (about 2 s).
- The motor layout is one table in the engine (`ui2_rig.json` `motor_layout`, sent as `rig_state.motors`), drawn as a top view:
  Motor 0 front right, counter-clockwise.
- The Mini board has a reserved line under Rig ("not supported by this app yet") and a `boards_list` entry.
