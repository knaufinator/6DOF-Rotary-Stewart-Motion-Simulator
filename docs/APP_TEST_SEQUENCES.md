# App Test Sequences: design note and status

Date: 2026-11-19. Branch `r14-fixture-handshake`, uncommitted working tree.

**Status: built and run against the simulated board only. Nothing in this note has been tried on
hardware through the app.**

- Built and unit tested: the sequence core, the baked-run source, the simulated board, the link
  driver, the app glue, the control-server commands (`testseq_*`), the "Test Sequences" window and
  the "Commissioning" tab of Platform setup, the MCP wrappers (`stewart_testseq_*`).
- Run in the app (2026-11-19, documentation mode, port `sim`): preflight, heave ladder on motors
  0+5, lap ladder 2/4/6/8 deg on all six, stop mid-lap, recovery by counts, declare home, rerun.
  Screenshots and the export are local bench evidence, not in the repository.
- Not done: any run on COM10 (bench order in section 5.6), the rev 10 engagement states in the
  sequencer (section 5.5), `testseq_end` (answers "not available yet").
- Correction 2026-11-19 (later the same day): the app source now reads the rev 10 keys
  `engage`, `in_ms`, `out_ms`, `gap_ms`, handles states 8 and 9, and the simulated board defaults
  to rev 10. Statements below that say rev 10 is "not usable from the app yet" or that the
  simulated board models rev 9 describe the earlier state. Still simulated board only; bench
  state of the firmware: [R14 bench status](R14_BENCH_STATUS.md).

## 1. Purpose

Run the bring-up sequence from the desktop app instead of the Python tools
(`controller/tools/r14_pose_run.py`, `r14_track_run.py`):

1. direction check per motor (small positive move, operator confirms the arm rises),
2. heave sine ladder on a chosen motor set (2, 5, 7.5, 10 degrees, then longer and faster steps),
3. a baked simulator run (`.m6p` file or a saved recording) scaled into the bench envelope,

with a per-step verdict, a Stop that always reaches the board, recovery to home after a stop,
and a TCP control interface (port 8770) so another session can start, watch and stop a run.

## 2. Files

| File | State | Content |
|---|---|---|
| `app/src/test_sequence.h`, `.cpp` | built, tested | `namespace tseq`: limits, presets, parsers, `Sequencer` state machine, CSV/JSON export text |
| `app/src/baked_run.h`, `.cpp` | built, tested | `namespace baked`: `.m6p` reader, most-active slice, resample, percent to pose, `buildTrack` scaling |
| `app/src/r14_sim_board.h`, `.cpp` | built, tested | `namespace r14sim`: simulated rev 9 board (`SimBoard`) behind an `ITransport` (`SimTransport`), port name `sim` |
| `app/src/test_sequence_driver.h`, `.cpp` | built, tested | `tseq::Driver`: link thread that owns the transport, streams, polls status, hard stop from any thread |
| `app/src/test_sequence_app.h`, `.cpp` | built, tested | glue: connect helper, pre-check worker, lap ladder / slices, export to a folder |
| `app/src/test_sequence_api.cpp` | built, run in the app | the `testseq_*` control-server commands (section 5.2) |
| `app/src/test_sequence_panel.h`, `.cpp` | built, run in the app | "Test Sequences" window and the "Commissioning" wizard tab |
| `app/tools/stewart_mcp.py` | edited | `stewart_testseq_*` MCP tools (section 5.3) |
| `app/tests/test_test_sequence.cpp` | passes | sequencer and baked-run tests, ctest `test_sequences` |
| `app/tests/test_testseq_driver.cpp` | passes | driver against the simulated board, ctest `testseq_driver` (about 2 minutes, real time) |
| `app/tests/test_testseq_app.cpp` | passes | glue, ctest `testseq_app` |

## 3. Sequence core (`tseq::Sequencer`)

Time is injected (`tick(now)`, `onLine(line, now)`), commands leave through one send callback.
`onLine` returns true when the line was a reply to the sequencer, so the caller can pass every
other line on to the app's normal `handleHilLine`.

Run of one step:

    preflight -> COM:TUNE -> COM:TUNE? -> R14:FIELD=1 -> COM:REF token mask -> COM:ARM token
      -> settle 1.2 s -> ramp in -> hold -> ramp out (COM:POSE every 10 ms, COM:KEEP every 50 ms)
      -> wait for pos = target = goal = 0 -> COM:POSE? / COM:ENG? / R14:STATUS
      -> COM:DISARM (skipped when the pad residual is not 0) -> COM:STOP -> R14:FIELD=0
      -> verdict -> pause -> next step

Preflight (before the first step, nothing is armed when it fails): `FINGERPRINT?` (must match
the paired board when one is given), `FIXTURE?` (`COM_CONFIG` rev 5 or later), `COM:STATUS`
(engine ready, no E-stop, firmware idle, axis 0 at count 0), `R14:STATUS` (no drive alarm,
pulse permission off), `COM:IK? 0 0 z 0 0 0` for z = -50..50 mm in 2.5 mm steps (the heave
table the sine uses), one heave cross-check, the probe poses of every baked step compared with
the firmware IK (tolerance 3 counts), `COM:ENG?` (`dir_invert=42`).

A sine step is a heave sine: counts for axis 0 -> heave from the firmware's own IK table ->
`COM:POSE token arm_id 15 0 0 z 0 0 0`.

Limits, same numbers as the Python runner (checked in the unit and again before anything is sent):

- amplitude at most 10 degrees (694.4445 pulses per degree),
- window: `int(amp_pulses * hypot(1, 2*pi*hz*0.028) * 1.05) + 56 <= 7000` with lead, `amp_pulses + 56 <= 7000` without
  (10 degrees with lead needs 7375 and is refused; 9.4 degrees with lead needs 6936; 10 degrees without lead needs 7000),
- rate: `amp_pulses * 2*pi*hz <= 200000` pulses/s,
- frequency 0.05 to 5 Hz, hold 1 to 120 s,
- tune A: rate 200000, low-pass 40 Hz q 0.707, interpolation on, divider 2, lead 24 ms, lead smoothing 4 ms,
  `COM:POSE` interval 15 ms, stream period 10 ms.

Presets: "Heave ramp-up" = 2, 5, 7.5 degrees (lead on) and 10 degrees (lead off) at 0.5 Hz, 6 s hold.
"Larger/faster" = 10 degrees 20 s lead off, 9.4 degrees 20 s lead on, 5 degrees at 0.75, 1.0 and 1.5 Hz,
3 degrees at 2.0 Hz (10 s each, lead on).

Motor set: any mask that contains motor 0 (status and pad counter are axis 0 only). Anything beyond
motor 0 needs `operator_present`. (The control-server rule that masks 1 and 33 are the owner's standing
permission for camera-supervised runs belongs in the API layer, which is not written.)

Verdict per step: `PASS`; `PASS (warning)` (pad residual not 0 but within tolerance, or pose clamp/limit
counters not 0); `PAD RESIDUAL` (above tolerance, sequence stops); `STOPPED` (operator or API stop);
`FAULT` (firmware went to state 6 by itself, or a drive alarm); `ABORTED` (timeouts, rejects, stale status,
lost link). Pad residual tolerance: 0 for one or two motors, 64 for more (the known six-axis pulse drift
of firmware rev 5 is recorded as a warning and the sequence goes on; the app never waits for a disarm
that cannot come). Auto-advance only after a pass.

Recorded per step: requested amplitude, frequency, hold, lead; measured axis-0 peak counts; largest
`perr`; largest `pad - pos`; pad residual; final count; tracking error of axis 0 (`pos - target`: n, mean,
rms, max; and `pos` against the count the app commanded at that instant: rms, max); engine timing
(isr max, period, gap min, guard_cap and resync as the change over the step); pose stage counters;
alarms, torque, pulse permission; status sample count and largest gap; stop reason.

Stop: `Sequencer::stop()` sends `COM:STOP` inside the call in every state, idle included, then resends
every 0.25 s until the status shows state 0 or 6. Other automatic stops: status older than 0.5 s while
armed (`STATUS_STALE`), firmware fault, drive alarm, any reject, phase timeouts. When the link is lost
nothing can be sent and the app records `LINK_LOST`. What the board then does depends on its firmware:
up to `COM_CONFIG` rev 9 the 250 ms heartbeat stops it where it stands (state 6, reference dropped);
from rev 10, while it follows poses, the same heartbeat makes it ramp back to home by itself and end
parked there with the reference kept (section 9).

Recovery after a stop away from home: the stop records a plan. After a stopped heave all driven arms
share the axis-0 count (exact). After a stopped baked run axis 0 is exact and the other arms are
estimated from `COM:POSE?` (`want1..want5`) or from the last commands sent. The recovery re-references
at the stopped position, moves back by the recorded counts with `COM:TRACK` (step cap 330 counts per
20 ms), and ends with "operator confirms home" before `COM:REF` zeroes the counters again
(`startDeclareHome`). A new run is refused until this is done. A recorded plan is refused when the
axis-0 counter no longer matches the value at the stop (reboot); explicit counts can be given instead.

Direction check: one motor, `COM:REF token (1 << motor)`, +1 degree (694 counts, at most 2 degrees) with
`COM:TRACK`, hold, back, then the operator answers rose / dropped / did not move. Motors 1 to 5 need
`operator_present`.

## 4. Baked run as a motion source (`baked::`)

Path, as designed: file or recording -> slice (start, duration, speed) resampled to 100 Hz ->
(M6P2 and recordings only) input filter + motion cueing with the entity's tuning, as `bake_sequence()`
in `control_server.cpp` does, then intensity, per-axis gain and invert -> percent to pose -> IK ->
one global scale factor -> pose track -> `COM:POSE` stream.

What is built: everything from "slice" on except the input filter and motion cueing call, which
belongs to the glue (it needs the entity's `PipelineConfig`).

- `.m6p` reader: M6P1 (uint16, wire order, after cueing; converted back to percent and to app axis
  order) and M6P2 (float32, app order, before cueing). Truncated files, wrong magic, zero rate or count
  and non-finite values are refused; a CRC mismatch is reported (`crcOk()`), not fatal.
- `mostActiveStart`: start of the window with the largest sum of |change of percent| over the six axes.
- Percent to pose: `value = percent / 100 * range[i]`, range = the entity's `AxisScaleConfig`
  (`computeAxisScalesFromGeometry(.., 0.9)`: mm for surge, sway, heave; degrees for roll, pitch, yaw, converted
  to radians). Output in `COM:POSE` order x = sway, y = surge, z = heave, rx = roll, ry = pitch, rz = yaw:
  the same surge/sway swap the app does before its own IK (`app.cpp`, SIL path).
- `buildTrack`: cosine fade in and out (1 s) so the first and last frame are exactly the home pose;
  every pose is quantised to um / urad as it will be sent; the IK is a callback (the glue will pass
  `calculateAllServoAngles` on the geometry the firmware reports, the same function the firmware uses
  for `COM:POSE`). One factor is searched so that on every driven motor: arm angle <= limit (default 8,
  hard maximum 10 degrees); led target x 1.05 + 56 <= 7000 pulses with lead (target + 56 without);
  rate <= 200000 pulses/s; pose inside the `COM:POSE` bounds (200 mm, 0.7 rad); no servo limit in the IK.
  **The rate limit is met by scaling down, not by low-pass filtering.** The source is never amplified
  (factor at most 1). The lead is taken in pose space (pose + 28 ms x pose velocity), as the firmware does;
  the firmware's 40 Hz low-pass is ignored, which makes the estimate slightly conservative.
- The result carries the figures the UI must show before the run: scale factor, what limited it,
  peak arm angle and peak rate per motor, window, duration, and the probe poses for the preflight
  comparison with `COM:IK?`.

Figures for the default lap (`controller/profiles/mini/laps123_moderate.m6p`, "Nordschleife Lap 3",
M6P2, 50 Hz, 22886 frames, 457.7 s, CRC good), computed by the unit test `m6p_repo_lap` with the default
geometry and the stewart-core IK, **without input filter and motion cueing** (raw percentages; with the
entity's cueing the figures will differ):

- ranges at 100 % for the default geometry: surge, sway, heave 177 mm each; roll, pitch, yaw 16 degrees each,
- most active 30 s start at 370.8 s,
- all six motors, limit 8 degrees, lead on: scale factor 0.097, limited by the arm angle; peak arm angle
  per motor 6.69, 6.66, 8.00, 7.01, 7.49, 7.48 degrees; largest rate 99385 pulses/s; window 6830 pulses.

At full scale the same slice drives every arm into the 60 degree servo limit of the IK, so a baked run
on the bench is about a tenth of the simulator motion.

## 5. Integration in the app

### 5.1 Link, simulated board, modes of the app

The Test Sequences link is its own link (`tseq::Driver`, one thread at about 1 ms): it is not the
HIL handshake link of the entity. Ports:

- `sim`: the simulated board inside the app (`r14sim::SimBoard`, firmware admission model of
  COM_CONFIG rev 9, fingerprint `10BDA3538C0C`). Opens no device. It takes its arm geometry from
  the HIL entity named in `testseq_connect` (`entity`).
- `auto`: the R14 board found by its USB identity; `COMn`: that port.

In documentation mode (`STEWART_DOCUMENTATION_MODE=1`, the default of `stewart_launch`) no serial
port is listed or opened and `testseq_connect` accepts `sim` only; `COM10` and `auto` are refused
with `documentation mode: testseq_connect opens only the simulated board (port "sim")`. A real
port needs an app started in normal mode.

A run on the simulated board proves the app's sequencing, its timing on this PC and the screens.
It proves nothing about the drives, the pulse engine or the arms; exports of such a run carry
`"sim": true`.

### 5.2 Control-server commands

JSON lines on 127.0.0.1:8770 (`STEWART_CTRL_PORT` overrides). Every request has the form
`{"id":n,"cmd":"...","args":{...}}`; arguments outside `args` are not read. One request per
connection; the reply is `{"id":n,"ok":true,"result":{...}}` or `{"id":n,"ok":false,"error":"..."}`.
`testseq_stop`, `testseq_estop`, `testseq_end` and `testseq_status` are answered on the connection
thread and do not wait for the render loop; the others start work and return, and the caller polls
`testseq_status`.

    {"id":1,"cmd":"testseq_connect","args":{"port":"sim","entity":1}}
    {"id":2,"cmd":"testseq_preflight","args":{}}
    {"id":3,"cmd":"testseq_presets","args":{}}
    {"id":4,"cmd":"testseq_load","args":{"preset":"heave_rampup","mask":33}}
    {"id":5,"cmd":"testseq_load","args":{"mask":1,"steps":[
        {"source":"sine","amp_deg":2,"hz":0.5,"hold_s":6,"lead":false},
        {"source":"baked","file":"C:/GitHub/6dof-r14-fixture-handshake/controller/profiles/mini/laps123_moderate.m6p",
         "start_s":"most_active","duration_s":30,"limit_deg":8,"lead":false}]}}
    {"id":6,"cmd":"testseq_lap","args":{"file":"C:/.../laps123_moderate.m6p","start_s":"most_active",
        "duration_s":30,"mask":63,"limits_deg":[2,4,6,8]}}
    {"id":7,"cmd":"testseq_precheck","args":{"entity":1}}
    {"id":8,"cmd":"testseq_start","args":{"owner_present":true}}
    {"id":9,"cmd":"testseq_status","args":{"results":true}}
    {"id":10,"cmd":"testseq_stop","args":{"why":"operator"}}
    {"id":11,"cmd":"testseq_recover","args":{"owner_present":true}}
    {"id":12,"cmd":"testseq_declare_home","args":{"confirm":true,"owner_present":true}}
    {"id":13,"cmd":"testseq_export","args":{"folder":"C:/6dof-soak/some-folder","note":"text"}}
    {"id":14,"cmd":"testseq_disconnect","args":{}}

| Command | Arguments | Notes |
|---|---|---|
| `testseq_connect` | `port` (required), `fingerprint`, `baud`, `entity` | sends nothing beyond the framing bytes |
| `testseq_disconnect` | none | a running operation gets `COM:STOP` first |
| `testseq_presets` | none | ids `heave_rampup`, `larger_faster`, `lap_as_proven`, `lap_ladder`, and the lap defaults |
| `testseq_load` | `preset` or `steps` (exactly one), `mask`, `tune`, `file`, `pause_s`, `auto_advance` | moves nothing |
| `testseq_lap` | `start_s` (seconds or `"most_active"`, required), `file`, `duration_s`, `mask`, `limits_deg`, `profile`, `pause_s`, `auto_advance` | one slice at each limit; moves nothing |
| `testseq_precheck` | `entity` | worker thread; result in `status.precheck` (`state`, `ok`, `rows`, `ready_to_start`) |
| `testseq_preflight` | `mask`, `poll_mode`, `poll_entry` | questions only, no arming; sends `COM:ENGMODE 1 20` unless `poll_mode` is false |
| `testseq_start` | `owner_present`, `first_step`, `auto_advance`, `poll_mode`, `poll_entry` | needs a passed pre-check of the loaded steps |
| `testseq_stop`, `testseq_estop` | `why` | `COM:STOP` at once from any state; fails when no link is open |
| `testseq_end` | none | refused: the sequencer has no clean end of run yet (section 5.5) |
| `testseq_direction` | `motor` 0..5, `owner_present`, `deg` | then `status.direction_pending` names the motor |
| `testseq_direction_answer` | `motor`, `answer`: `rose`, `dropped`, `no_move` | what the arm was seen to do |
| `testseq_recover` | `owner_present`, `plan`, `mask` | drives back by the recorded counts; ends with `recover.home_confirm_pending` |
| `testseq_declare_home` | `confirm` (must be true), `mask`, `owner_present` | zeroes the counters; moves nothing |
| `testseq_monitor` | `on` | idle status polling |
| `testseq_export` | `folder`, `note` | results CSV and JSON, samples CSV, events text; never overwrites |
| `testseq_sim` | exactly one of `stall_ms`, `estop`, `fault`, `drop_link` | simulated board only; refused on a real port |
| `testseq_status` | `results`, `samples_from`, `samples_max`, `events_from`, `log_from` | see below |

`testseq_status` returns `link` (state, port, sim, counters, `send_gap` and `loop_gap` statistics),
`op`, `phase`, `busy`, `message`, `last_stop_reason`, `mask`, `step_index`, `step_count`,
`commanded` (pose, arm angles, axis counts), `firmware_status`, `board`, `live`, `firmware_caps`,
`engine_mode`, `identity`, `preflight {done, ok, checks[]}`, `direction[]`, `direction_pending`,
`recover {needed, axis0_counts, mask, plan[], note, home_confirm_pending, home_confirm_mask}`,
`loaded`, `precheck`, `results_count`, and on request `results`, `samples`, `events`, `log`.

Rules the app enforces (not the caller):

- Motion on a real port needs `"owner_present": true` in `testseq_start`, `testseq_direction`,
  `testseq_recover` and `testseq_declare_home`. No tool or wrapper fills it in. On the simulated
  board without it only motor 0 (mask 1) runs; with it any mask that contains motor 0.
- A sequence starts only from a passed pre-check of the steps loaded now.
- After a stop away from home `testseq_start` is refused (`the last run stopped away from the
  reference: recover to home first`) until recovery and `testseq_declare_home` with `confirm` true.
- Verdicts: any non-zero pad residual in poll mode is not a pass; a non-zero firmware `sat`,
  `clamp` or `lim` count marks the step "not clean". Unknown board states abort.
- Lap defaults: raw lap percentages (no cueing), limit 8 deg, lead off, interval 15 ms, stream
  10 ms, 60 s slices (30 s for "most active"), ladder 2/4/6/8 deg.

Typical order: connect, preflight, load or lap, precheck, preflight again (it then also probes the
loaded run against the firmware IK), start, poll status, export. After a stop: status, recover,
look at the arms, declare home.

### 5.3 MCP tools

`app/tools/stewart_mcp.py` has one thin tool per command: `stewart_testseq_status`, `_stop`,
`_connect` (default port `sim`), `_disconnect`, `_presets`, `_load`, `_lap`, `_precheck`,
`_preflight`, `_start`, `_direction`, `_direction_answer`, `_recover`, `_declare_home`, `_monitor`,
`_export`, `_sim`, and `stewart_testseq_wait(until="idle"|"precheck"|"preflight")`, which only
polls. Arguments left out are not sent, so the app's defaults apply. `testseq_estop` and
`testseq_end` have no wrapper; `stewart_raw` reaches them. See `docs/APP_AUTOMATION.md`.

### 5.4 Screens

One content function drawn in two places:

- View menu, "Test Sequences" window: link, preflight, direction check, sequence source, motors
  with the "Operator at the machine" gate, pre-check, run, live readback, results, export.
- Platform setup, "Commissioning" tab (HIL entities only), six steps: 1 link and preflight,
  2 direction check, 3 heave ramp-up, 4 all six, 5 lap playback, 6 larger/faster or custom.

Both have the full-width red STOP on top; Esc does the same (`COM:STOP`). After a stop away from
home a banner shows the counts per motor (motors 1 to 5 marked "est." after a lap) with "Recover:
drive back by these counts" and "Arms levelled by hand: declare home...".

The editors on the screen and a sequence loaded through the control server are separate: a
`testseq_load` or `testseq_lap` does not change the motor ticks or the lap fields shown in the
editor (seen in the sim run: the editor still showed motors 0+5 while an API run of all six was
streaming). The status lines, the results table and the recover banner show the real run.

### 5.5 Two firmware modes

The app reads the mode from the board at preflight (`COM_CONFIG` line), never from a setting.

- Legacy, COM_CONFIG rev 9 and older ("freeze-on-stop"): every stop drops the reference. The
  host fades the stream in and out, the first pose must come from home, any stop needs Recover
  and Declare home. This is the only mode the sequencer runs today, and the mode of the
  simulated board.
- Rev 10 graceful engagement (section 9): the firmware ramps in and out, holds over a stream gap
  and keeps its count. **Not usable from the app yet.** Two gaps: `parseFirmwareCaps` looks for
  `ramp`, `ramp_in_ms`, `ramp_out_ms`, `gap_hold`, `estop_keeps_count` while the firmware sends
  `engage=1,in_ms,out_ms,gap_ms`, so a rev 10 board is not recognised as ramp firmware; and the
  sequencer does not know states 8 (PARKING) and 9 (HELD), so it aborts on them (fail closed).
  `testseq_end` (clean end of run) waits for the same work.
  SUPERSEDED 2026-11-19: both gaps were closed in the app source later the same day (see the
  correction in the status list at the top); not checked against the real board.

### 5.6 Bench order

Owner present; ask before each step that moves; no flash before step 9.

0. Arms off home after a stop: the owner decides between recovery by counts and levelling by hand.
   The app can drive back by the counts it recorded itself in this session (axis 0 counted, motors
   1 to 5 estimated after a lap stop) and still asks for a look and a home declaration; it has no
   sensor for home and no counts from a stop it did not see.
1. App in normal mode, connect COM10, no field, no arm: preflight only. Compare every check with
   `r14_preflight.py`.
   The entity's HIL link and Test Sequences never share the port. If the device card holds COM10,
   press Disconnect there first; its **Auto-connect** (retry every 3 s) does not have to be switched
   off: it leaves alone the port Test Sequences holds or keeps reserved, and while Test Sequences has
   a real port an entity with no port configured does not auto-detect another one. The port stays
   reserved after the Test Sequences link is closed while a recovery or a home confirmation is
   pending on it (also across an app restart: `stewart_testseq_state.txt` next to the settings
   file); `link.reserved_port` in `testseq_status` and the Link section of the panel show it, and
   the panel's Release button gives the port back without dropping the stored recovery plan.
   An export says `"sim": true` and carries the SIMULATED BOARD note from the port stamped on each
   result when it was made, whatever link is open at export time; results from more than one link
   in one export are marked `"mixed_links": true`.
2. Monitor only for 10 minutes with the UI in use; record the link gap figures. Pass: max gap well
   under 100 ms (firmware heartbeat 250 ms).
3. Motor 0 only: direction check, then 2 deg heave sine.
4. Mask 33, then mask 63: heave ladder 2 / 5 / 7.5 deg, residual 0 at each step.
5. Lap, mask 63, most active 30 s at limits 2, 4, 6, 8 deg; compare scale, peak rate, residual and
   clamp/lim/sat with the Python run of the same slice.
6. Lap 60 s slices 0..397 at 8 deg, one cycle; then repeated cycles with a home check between
   slices.
7. Operator Stop at 2 deg on motor 0, then Recover and Declare home through the app.
8. Stop mid-lap at 2 deg on mask 63, per-axis recovery through the app.
9. After the ramp firmware is built and PC-tested, and the owner agrees to the flash (torque
   drops): repeat 1 to 6, then at 2 deg a stream pause of 300 ms and of 2 s, a clean end of run
   mid-lap, e-stop press and release; each first on motor 0, then mask 33, then 63. Needs the
   app work of section 5.5 first.

### 5.7 Simulated run of 2026-11-19

App `build-app-tests/Release/stewart-platform.exe`, documentation mode, empty working directory,
control port 8795, port `sim`, geometry of a HIL entity "R14 bench", poll mode (entry 20).

| Run | Mask | Result |
|---|---|---|
| Heave preset `heave_rampup` (2 / 5 / 7.5 / 10 deg, 0.5 Hz, 6 s hold) | 33 | 4 of 4 PASS, clean; peak counts +1389/-1388, +3471/-3472, +5208/-5207, +6944/-6943 |
| Lap ladder, Nordschleife Lap 3 from 290.24 s, 12 s, limits 2/4/6/8 deg | 63 | 4 of 4 PASS, clean; scale 0.0216, 0.0435, 0.0655, 0.0877 |
| Same lap, 8 deg step, `testseq_stop` about 6 s in | 63 | STOPPED; reply in 15 ms; recover plan +699 (motor 0, counted), +46, -60, +3835, +2140, +1898 (estimates) |
| `testseq_start` while recovery was needed | 63 | refused |
| `testseq_recover`, then `testseq_declare_home` (`confirm` false refused, true accepted) | 63 | position 0, "Home declared for all six: counters zeroed" |
| Lap 2 deg step again | 63 | PASS, clean |

Command gap on this PC with the UI drawing and screenshots being taken: p99 about 20.7 ms, late 0,
one maximum of 81.6 ms during the lap ladder, against the 250 ms heartbeat.

## 6. Firmware gaps found (firmware not changed)

- `COM:STATUS` reports `pos`, `target`, `pad`, `perr` for axis 0 only. For motors 1 to 5 the app sees only
  `span` and, after a stop, `COM:POSE?` `want` values. Recovery of those arms after a stopped baked run is
  an estimate; a per-axis position readout would make it exact.
- `COM:DISARM` is rejected while the pad counter differs from the position; with six axes that is the
  normal end of a run today, so the step ends with `COM:STOP`.
- `COM:STOP` overwrites the fault reason with `STOP_OR_EXTERNAL_FAULT`. The app asks for the status
  before its own stop when a stream request is refused; a "last fault reason" field that survives a
  stop would be cleaner.
- `COM:REF` of a sub-mask is rejected while another axis is not at zero, so recovery starts by zeroing
  every counter where it stands.
- Recovery ends with an operator declaration of home; there is no sensor to confirm it.
- The commanded pose is the value before the firmware filter; the arm follows 55 to 79 ms later
  (owner's camera measurement). A supervisor comparing image and command must allow for that.
- Nothing above 0.5 Hz has been run on six axes.

## 7. Build and test

    cmake --build C:\GitHub\6dof-r14-fixture-handshake\build-app-tests --config Release
    ctest --test-dir C:\GitHub\6dof-r14-fixture-handshake\build-app-tests -C Release --output-on-failure
    ctest --test-dir C:\GitHub\6dof-r14-fixture-handshake\build-app-tests -C Release -R "test_sequences|testseq_driver|testseq_app"

`build-app-tests` is the existing Visual Studio 2022 x64 build directory (ignored through
`.git/info/exclude`); it builds the app (`Release\stewart-platform.exe`) and every test target.
The tests need no hardware and open no port. Targets: `stewart-testseq-tests` (ctest
`test_sequences`), `stewart-testseq-driver-tests` (`testseq_driver`, runs in real time, about
115 s), `stewart-testseq-app-tests` (`testseq_app`). On 2026-11-19 the full ctest run was 26 of 26
passed in 180 s.

The state-machine tests run against a fake board built on the firmware's own admission model
(`R14CommissionModel.h`): pass and advance, single step, start refusals, preflight failures (wrong
`dir_invert`, old firmware, wrong board, alarm, silent board, firmware IK differing from the app's),
six-axis pad drift of 21 counts (warning, continues), two-axis residual (stops the sequence), drift of
80 (firmware `TRACK_PAD_MISMATCH`), operator stop -> recover -> declare home -> run again, stop in every
state, silent board (stop within 0.6 s), lost link, drive alarm in motion, direction check, explicit
recovery, baked step on motors 0+5 with tracking statistics, stop in a baked step with per-arm
recovery, recorded recovery refused after a counter change, idle monitor.

## 8. Not verified without hardware

Everything that touches the board: command timing on the real link, the reply formats beyond what
the firmware source prints, the reject-before-status ordering, the 10 ms stream from a desktop thread,
status polling at 50 Hz next to the stream, the recovery moves, the direction check, and every figure
in a verdict. The fake board follows the firmware's admission model but not its filter, lead,
pulse engine or drives.

## 9. Firmware rev 10: graceful engagement (firmware side)

Written from `controller/main/R14Commission.cpp`; the host scenarios in section 9.5 run that file
unchanged against the plant model. Nothing here had run on the bench when this was written;
for the first bench runs of rev 10 see the [R14 bench status](R14_BENCH_STATUS.md). The remark
below about `parseFirmwareCaps` is superseded (see the correction at the top).

`FIXTURE?` answers `COM_CONFIG:rev=10,...,engage=1,in_ms=3000,out_ms=3000,gap_ms=100`. The four new
keys are the firmware defaults of the ramp settings (`hz_max` left the line to keep it inside one
255 character reply). The app's `parseFirmwareCaps` looks for `ramp`, `ramp_in_ms`, `ramp_out_ms`,
`gap_hold` and `estop_keeps_count`, which this firmware does not send: one side has to change before
the app treats a rev 10 board as ramp firmware.

### 9.1 States

States 0-7 are unchanged. New:

| State | Name | Meaning |
|---|---|---|
| 8 | PARKING | The firmware is ramping every driven axis back to count 0 by itself. Moves and tracks are refused. |
| 9 | HELD | Stopped away from home with pulses inhibited, torque left alone and the reference kept. `COM:ARM`, `COM:POSE` and `COM:PARK` are refused; the way out is `COM:REARM` (or `COM:REF` for a new datum). |

What ends where:

| Event while following poses (state 7) | Result |
|---|---|
| A pose is later than `gap_ms` | Stays in 7: the stage brakes to rest (`eng=4`), counts a gap, and after three good packets cross-fades back onto the stream over `in_ms` (`eng=1`, `rejoins` +1). |
| A pose jumps more than `jump_um` / `jump_urad` from the last one | Same brake and rejoin, `jumps` +1. |
| No `COM:KEEP` or pose for 250 ms (host or link lost) | 8 `HOST_LOST_PARKING`, then 0 `HOST_LOST_PARKED_REFERENCE_KEPT` at count 0, `ref=1`, pulses inhibited. |
| `COM:PARK token arm_id` | 8 `PARKING_ON_COMMAND`, then 0 `PARKED_REFERENCE_KEPT`. |
| `COM:STOP`, E-stop, pulse permission lost, park over its time budget | 9 with a `COM:HELD` line (`STOP_OR_EXTERNAL_HELD`, `ESTOP_HELD`, `PULSE_LOST_HELD`, `PARK_TIMEOUT`). |
| Drive alarm, torque lost, pad mismatch, window exceeded, engine fault | 6, reference dropped, as before. |

The first pose after `COM:ARM` (or `COM:REARM`) starts a ramp-in over `in_ms` from where the axes
stand, so a stream no longer has to begin at the current position. Parking takes about
`out_ms` to brake plus `in_ms / 2` to return; a park still not home 2 s after that is stopped and
held.

### 9.2 New commands (USB console only, like the other motion commands)

| Command | Reply | Meaning |
|---|---|---|
| `COM:PARK token arm_id` | `COM:ACCEPT kind=9 token=T arm_id=A` or `COM:REJECT kind=9 ...` | From 7 (or 4 away from home): ramp out and return to count 0. |
| `COM:REARM token` | `COM:ACCEPT kind=10 token=T arm_id=A+1` or `COM:REJECT kind=10 ...` | From 9 only: arm again at the held counts without a new reference. Needs torque on all six, E-stop released, pulses still inhibited and the pad counter within 1 count of the engine position. Runs states 1-3 and ends in 4 `ARMED_AT_HELD_COUNTS` with a new `arm_id`. |
| `COM:AXES?` | `AXES:phase=P ref=R away=W exact=X pos=a,b,c,d,e,f tgt=... stop=... unc=...` | Read-only. Per-axis engine count, target count, count at the last stop, and how many counts may have been lost at that stop. |

After `COM:REARM` the next pose ramps in from the held counts; `COM:PARK` takes the fixture home from
there.

### 9.3 Stop report

Every stop prints one line:

    COM:HELD phase=9 ref=1 reason=STOP_OR_EXTERNAL_HELD pos=1073,1073,1073,1073,1073,1073 unc=0,0,0,0,0,0
    COM:HELD phase=9 ref=1 reason=ESTOP_HELD pos=-18,-18,-18,-18,-18,-18 unc=90,90,90,90,90,90

`pos` is the engine count of each axis after the stop. `unc` is the largest number of counts each
axis may physically be away from `pos`: 0 when the axis stood still or the engine was stopped before
the pulse inhibit, and otherwise the distance it could have covered in one 5 ms poll because the
inhibit came first (E-stop, pulse permission lost, `COM:STOP`). While any `unc` is not 0 the status
shows `exact=0`: poses are refused, and the only way out is `COM:REARM` then `COM:PARK`, which ends
in state 0 with `RETURNED_UNVERIFIED_HOME` and `ref=0`, so a new `COM:REF` at the verified home
position is required. `COM:REF` clears `unc`.

### 9.4 Added status fields

Appended at the end of the existing lines, so parsers that read by key are unaffected:

    COM:state=7 ... sample_us=700000 time_us=700050 eng=1 g=784 b=0 parked=0 gaps=0 jumps=0 rejoins=0 away=0 exact=1

| Field | Meaning |
|---|---|
| `eng` | Pose stage: 0 parked, 1 ramping in, 2 running at full gain, 3 ramping out, 4 braking after a gap or jump |
| `g` | Engagement gain in thousandths (1000 = the stream is followed exactly) |
| `b` | Brake blend in thousandths (0 = none) |
| `parked` | 1 when the stage has finished a ramp-out and stands at home |
| `gaps`, `jumps`, `rejoins` | Counters since the stream started |
| `away` | 1 when the reference is held away from count 0 |
| `exact` | 0 when a stop may have lost counts (see `unc`) |

`COM:POSE?` carries the same fields after `cap=`. `COM:TUNE` takes five optional trailing numbers
after the lead pair, `in_ms out_ms gap_ms jump_um jump_urad` (500..20000, 500..20000, 30..200), and
`COM:TUNE?` reports them at the end of the `TUNE:` line.

### 9.5 Host scenarios

`r14-plant-commission` (in `controller/tests`) compiles the firmware file with the real state model,
pose stage, IK and step engine against the plant model and a simulated board. Scenarios, also ctest
tests `plant_<name>`: `start_ramp`, `gap_rejoin`, `host_lost_park`, `held_rearm_park`,
`park_from_pose`. Each requires the booked count to equal the plant count at the end and no poll
window to carry more step edges than the rate cap allows. A second argument `log` prints every
firmware line with its model time.
