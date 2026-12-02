# R14 bench output: the app as the game-to-motor-0 bridge

Board: R14 firmware build 25 or later (COM:STREAM LIVE).

Chain: the game (Assetto Corsa) -> its input plugin (`plugin_ac_raw.dll`, stream export) -> the app's stream
thread (`InputStreamStage`, every accepted sample) -> `R14Link` (its own thread, `src/r14_link.*`) -> the board's USB serial
port -> the board: cue stage -> pose stage -> IK axis 0 -> LIVE generator (engine 1, up to 500k pps) -> motor 0.
The app normalizes the plugin output (per-axis sign and gain, milli-percent, clamp +-100 %) and sends it as
`COM:RAW` frames at the data rate. It never computes a motor target: the ESP is the single cue engine.

Nothing of the R14 output runs on the render thread. The control API only posts requests and reads a copied status.

## Control API (line JSON on `STEWART_CTRL_PORT`)

| verb | args | does |
|---|---|---|
| `r14_open` | `port` (the board's serial port, `usb:<VID>:<PID>:<serial>`, or "capture:<log file>"), `token` (the bench session's COM:REF token), `dry`, `limit`, `vmax`, `w20`, `acc`, `w100`, `stale_ms`, `max_s`, `setup` [lines], `sign` [6], `gain` [6], `hold_after_ms`, `stop_after_ms`, `log`, `entity`, `expect_build` (default builds include 37), `token_auto` (APP39b: a status / homing open with no token given: the board's own token, or 11 if it holds none; such a link cannot start a game run), `sim_build` / `sim_homing` (simulated board only, with `capture:<file>`) | opens the port (no device enumeration), starts the link thread, asks the board COM:BUILD? and COM:STATUS |
| `r14_arm` | | READY/ENDED only, gate open: setup lines, COM:ARM (motor) and state 4, COM:STREAM LIVE src 1 (dry: COM:STREAM LIVE DRY), then streaming |
| `r14_stop` | | ordered end: COM:STREAM STOP |
| `r14_estop` | | COM:STOP (the board drops the reference) |
| `r14_close` | | ordered end if a run is in hand, thread ends, port closed |
| `r14_status` | | state, why, counters: sent (raw, keep, query), acked, rejected, raw_rejected, queue_full, decimated, dup, holds, board_feeds, board_pose_puts, board_n500, booked, pin, diff, pos, pad, mismatch, last lines |
| `r14_hall` | | APP37, build 37: one `R14:STATUS`; returns the newest `home` object (hall_nc, closed [6]: true = away from the magnet, field_good_local, age_ms) |
| `r14_seek` | `axis`, `dir` (+1 up / -1: the motor's up), `speed_dps` (10), `approach_dps` (1), `travel_deg` (60), `reps` (1), `timeout_s` (120), `far`, `down` (first pass down: an arm above home), `confirm` (needed with `far` or `down`) | APP37: a measure seek (COM:SEEK mode 0, kind 31): the board read first (R14:STATUS, COM:GEAR?, COM:LIMIT?, COM:HOMECAL?, COM:STATUS) and the app refuses by the firmware's own make_params (FAR_REQUIRED, NO_MAX_STEPS, ...), field off, a drive alarm or an active board; then COM:REF token 1<<axis, COM:ARM, ARMED, COM:SEEK, COM:KEEP 10 Hz and COM:SEEK? 5 Hz until SEEK:END. OK: the edge in counts (and deg) from the start, back at count 0. START_OPEN: no motion. Any other failure stops in place and the board faults (the reference dropped) |
| `r14_home_ref` | as `r14_seek`, plus `confirm: true` (required) | APP37: reference from the sensor (COM:SEEK mode 1): the seek, then to edge + the stored offset, the axis re-zeroed there (needs a stored calibration of this axis at the board's gear and direction) |
| `r14_seek_status` | `read` (COM:SEEK? once, between seeks) | APP37: the `home` object: op (ok / failed / refused / busy), op_msg, step, seek (COM:SEEK?), seek_end and seek_end_axis [6] (edge, spread, edges, home, rebased, offset_from_edge, in counts and deg), homecal, hall |
| `r14_homecal_set` | `axis`, `dir`, `clock` (0 at the sensor / 12 / 3 / 6), one of `offset_counts`, `offset_deg`, `use_edge` (offset = -edge of the axis' newest good measure), `at_sensor` (offset 0, clock 0: the default plan) | APP37: COM:HOMECAL axis offset dir clock (RAM on the ESP), then COM:HOMECAL? |
| `r14_homecal_max` | `axis`, `counts` or `deg` (0 clears) | APP37: COM:HOMECAL axis MAX counts: the axis' seek bound (the worst-case fall from home down plus margin; required for every seek), then COM:HOMECAL? |
| `r14_homecal_off` | `axis` | APP37: COM:HOMECAL axis OFF (the home; max steps stay), then COM:HOMECAL? |
| `r14_homecal_save` / `r14_homecal_load` / `r14_homecal_read` | | APP37: COM:HOMECAL SAVE (NVS, disarmed only) / LOAD (RAM from NVS) / COM:HOMECAL? |
| `r14_home_stop` | | APP37: COM:STOP at once from any state (a seek in hand ends FAULT on the board, the reference dropped). `r14_stop` during a seek does the same |
| `r14_home_finetune` | `axis`, `offset_counts` (or `offset_deg`; within +-5 deg), `confirm: true` (required), and the seek args of `r14_home_ref` (`dir`, `speed_dps`, `approach_dps`, `travel_deg`, `reps`, `timeout_s`, `far`, `down`) | APP37b (build 37b): the Equipment window's "Go to home (slow)": COM:HOMECAL <axis> <offset> <dir> 0, the readback must hold it (else FINETUNE_NOT_STORED, nothing moved), then reference from the sensor (mode 1): the edge found again and the slow ramp (approach speed) to edge + offset, the axis re-zeroed there. `down` (needs confirm) when the sensor reads OPEN at the start (the arm in the magnet). `r14_homecal_save` then keeps it |
| `r14_home_all` | `mask` (1..63, default 63), `mode` (0 measure, 1 reference from sensor; default 1), `speed_dps` (3), `approach_dps` (0.5), `travel_deg` (110), `reps` (1), `timeout_s` (300), `far` (travel past the LIMIT), `down` (bool: every axis of the mask goes down first, or a mask), `confirm: true` (required) | APP39, build 39 (COM:BUILD? `homing=39`): home every axis of the mask AT THE SAME TIME (COM:REF token mask, COM:ARM, COM:SEEK6 kind 33). Each axis takes its up direction and home offset from its stored HOMECAL; every axis needs HOMECAL set and max steps (refused by the app before COM:REF otherwise, nothing moves). Any fault on any axis stops all (FAULT, the reference dropped). A board without `homing=39` refuses at the call, nothing sent |
| `r14_home_all_status` | | APP39: the six-at-once state: per axis stage, result, edge, home, count, hall (COM:SEEK6? two lines) and the SEEK6:END (rebased, open, fault_axis, reason); `keep_gap_max_ms` of the heartbeat. `r14_seek_status` carries the same object as `home6` |
| `r14_pcb_status` | | APP39: the PCB status (read-only): `link` (port, state, build, homing tag, gear, LIMIT, status age), `power` (field, E-stop, alarms per motor, torque, pulse enable, 5 V, IO / ADC fresh, phase, reason), `homing` (COM:HOME?), `sensors` (six lines closed / OPEN), `warnings` and `events` (the newest 20), each with code, severity, message and action from the one table in app/src/r14_pcb.h |
| `r14_field` | `on` (bool, required), `confirm` (true required for off) | APP39b: the sensor (field) supply, R14:FIELD=1 / R14:FIELD=0, between runs only (READY, ENDED, FAULT). Off drops homed on all six (the board counts a power event; Home all six again). The outcome is in `r14_pcb_status` `power.field_op` / `field_op_msg` |

The toolbar STOP, source switch and `motion {"on":false}` end a run in order at once (stop epoch, review M3);
the toolbar E-STOP and the `estop` verb also send COM:STOP.

## Homing (APP37, build 37; Admin > Equipment)

Design rules. Default plan, home at the sensor: each motor seeks UP from where it fell
(offset 0, clock 0); home at 3 / 6 / 12 o'clock with an offset stays possible (from a measure seek that started at the hand-set
home, offset = -edge). Every seek is bounded by the motor's stored max steps (COM:HOMECAL axis MAX); a seek that fails never
reverses, it stops in place and the board faults. "Seek down" (an arm left above home) is explicit only. Hall: no magnet = closed
= bit 1 (LED on), magnet = OPEN = bit 0. The admin window `Admin > Equipment (homing)...` (`src/equipment_panel.cpp`) and
the verbs above are the only ways in; every action is one explicit call, FAR and reference-from-sensor need a confirmation.
Grammar and replies: `src/r14_homing.h`; the firmware's own seek, parser, refusals and store: `src/r14fw/R14Homing.h`.

- Only on a board that answered build 37 or later and was the build expected at the open; otherwise every call is refused and
  nothing is sent. Between runs only (READY / ENDED); the link is `HOMING` while a seek runs (no arm, no other page's write).
- The homing lines (R14:STATUS, COM:REF token 1<<axis, COM:ARM, COM:KEEP, COM:SEEK, COM:SEEK?, COM:HOMECAL, COM:DISARM,
  COM:STOP) pass the link's guard only while the homing step sends them (`r14wire::homing_line_ok`, one canonical form each,
  checked by the firmware's parsers); `verb_allowed()` / `verb_allowed_live6()` are unchanged (still no COM:REF).
- After a seek the board's reference mask is 1<<axis: the stream arm needs the bench tool's COM:REF token 63 again
  (`ARM_REFUSED_BOARD_STATE` otherwise).
- r14.log: `EV home <what> requested / checks passed / seek sent / seek end / <outcome>: <message>`, every line as TX / RX.

## Home all six (APP39, build 39 homing=39)

- **Protocol** (read from the build 39 `R14Homing.h` / `R14CommissionModel.h` and the build 39 console text): `COM:REF <tok> <mask>`, `COM:ARM <tok>`,
  then `COM:SEEK6 <tok> <arm> <mask> <mode> <speed_mdps> <approach_mdps> <travel_md> <reps> <timeout_s> [FAR] [DOWN [<down_mask>]]` (kind 33,
  phase SEEK6 13). `SEEK6:REFUSED reason=<R> axis=<a|-1>` + COM:REJECT on a refusal. `COM:SEEK6?` answers two lines (`SEEK6:seq=...` and
  `SEEK6:AX st= res= n= edge= spread= home= pos=`); `SEEK6:END ... rebased= open= fault_axis= res= edge= spread= home= peak= reason=` once at the end.
- **The app** (`R14Link::homeAll`): the pre-reads of a single seek (R14:STATUS, COM:GEAR?, COM:LIMIT?, COM:HOMECAL?, COM:STATUS), then the
  firmware's own `make_params6` (NO_CALIBRATION / NO_MAX_STEPS / FAR_REQUIRED / CAL_GEAR_MISMATCH name the axis): a refusal sends no COM:REF.
  COM:SEEK6? at 5 Hz until SEEK6:END (or SEEK6? DONE / COM:STATUS FAULT for 0.5 s, or the app deadline timeout_s + 15 s with COM:STOP).
- **Heartbeat on its own thread** (APP39, a `homing=39` board): COM:KEEP every 50 ms (`R14Link::kKeepPeriodMs`) on an absolute schedule
  from a dedicated time-critical thread, from the arm to the end of every homing seek (single or six); the board's lease is 250 ms. It takes
  only the port lock (held by any thread for one write / read call, never while a reply is awaited) and no status lock, so a slow poll, a
  stalled link thread or a UI holding the status cannot delay it. Measured in the simulation with every poll reply stalling the link thread
  400 ms under the status lock: KEEP gap < 150 ms (unit test `six`). Its gap monitor: a gap of its own past 180 ms
  (`R14Link::kKeepStallStopMs`) sends COM:STOP once instead of the KEEP and the action ends failed `HEARTBEAT_STALL: ...`.
- **No heartbeat in a seek** (APP40, build 40 `COM:BUILD? ... homing=40 seek_keep_ms=0`): the board has no host lease in
  SEEK / SEEK6; a seek ends only by its own completion, its travel bound (HOMECAL max), its timeout, a sensor / drive alarm / field fault,
  the E-stop or COM:STOP. `COM:SEEK?` / `COM:SEEK6?` add `keep_ms=0` after `reason=` (every build-39 field kept). The app sends COM:KEEP
  (50 ms) only from the arm until the board takes COM:SEEK / COM:SEEK6 (the arm and ARMED keep their 250 ms lease) and none after it; its
  gap monitor never stops on this board (no `HEARTBEAT_STALL`). The app only starts the seek, polls COM:SEEK6? at 5 Hz and sends COM:STOP
  when asked (`r14_home_stop`, the Equipment STOP) or at its deadline (timeout_s + 15 s). No reply at all for 3 s
  (`R14Link::kSeekLinkLostMs`) mid-seek: the action ends failed `LINK_LOST: ...` and nothing more is sent; the board finishes the seek by
  itself (then OFF, gate closed, the reference kept or re-zeroed; or FAULT, the reference dropped). `homing=40` is taken wherever
  `homing=39` is (Home all six, `r14_home_all`, COM:HOME? needs-home). `r14_home_all_status` adds `seek_no_lease`, `seek_keep_ms`,
  `seek_keeps_in_run` (COM:KEEPs after the board took the seek: 0 expected). Unit test `six40`.
- **No heartbeat at all** (APP41, build 41 `COM:BUILD? ... homing=41 seek_keep_ms=0 keep_ms=0`): see the section below. Against such a
  board the heartbeat thread is never switched on: no COM:KEEP in the arm, in ARMED or in the seek; no stall stop; the LINK_LOST rule of
  APP40 applies to the seek unchanged. Unit test `six41`.
- **Admin > Equipment**: "Home all six" (motor checkboxes, measure / reference from sensor, speed, approach, travel, reps, timeout, FAR,
  DOWN), a confirmation, live per-motor rows (stage, result, edge, home, count, hall, end), the big STOP (COM:STOP).
- Rig defaults (bench rig): gear 1 (1388.889 counts/deg), speed 3 deg/s, approach 0.5 deg/s, reps 1, up = dir +1 on all six, edges 53..88
  deg up, max 110 deg each: a 110 deg travel is past the 60 deg LIMIT and needs FAR.

## No heartbeat at all (APP41, build 41 homing=41 keep_ms=0)

Design rules: no heartbeat at all, not even during a game; no telemetry data means no movement. When game data stops the
platform stays where it is until more data comes, then ramps in so there is no sudden jerk. The board runs on its own and
responds to the E-stop normally; it does not depend on a PC heartbeat, nor the PC on the board's.

- **Board** (build 41): `COM:BUILD?` says ` homing=41 seek_keep_ms=0 keep_ms=0` (in place of ` homing=40 seek_keep_ms=0`, every other field
  unchanged). No host lease in any phase (arming, ARMED, MOVING, TRACKING, PARKING, BURST, pattern and LIVE streams, SEEK, SEEK6);
  COM:KEEP is still ACKed and does nothing. A LIVE stream never ends `HOST_SILENT`: it ends by COM:STREAM STOP (walk home, the reference
  kept), its own `max_s` (TIME_BUDGET), a divergence / cue clip end, or at once on a fault, COM:STOP, the E-stop, a drive alarm or a field
  loss. When COM:RAW stops for the pose stage's `gap_ms` (30..200 ms) the stage **holds the last pose** (`eng=5` HOLD: the pose frozen, gain
  and blend brought to rest, torque on, armed, the reference kept, no time limit; `gaps=` counts each loss). Three good frames in a row
  rejoin with the engagement cross-fade: counts = b * B + IK(g * pose), B the held counts, g 0 -> 1 and b 1 -> 0 over `in_ms` (COM:TUNE,
  500..20000, default 3000) with the Ease profile (speed <= 2/T, acceleration <= 4/T^2 of the blend), `rejoins` + 1; the LIVE generator's
  vmax / acc / w20 / w100 bound every block on top. No position step.
- **The app** (`r14wire::no_host_lease(build line)`: `keep_ms=0`, or homing 41 or later when `keep_ms=` is absent): status `no_lease`
  and `keep_ms` (`r14_status`: `no_lease`, `board_keep_ms`; `r14_home_all_status` / `home6`: `no_lease`, `keep_ms`).
  Against such a board:
  - **no COM:KEEP at all, ever**: not in a stream's arm (ARMING / STARTING), not in a game stream, not in a six-axis park, not in a
    homing arm or seek (the heartbeat thread is never switched on; its gap monitor never stops);
  - **no self-stop on a data gap**: `stop_after_ms` is not applied (no `PLUGIN_SILENT`); after `hold_after_ms` without a new sample
    the link shows `HOLDING` (why `PLUGIN_STALE_BOARD_HOLDS`, `holds` + 1) and sends nothing; the next new sample goes out as COM:RAW and
    the link is `STREAMING` again (why `DATA_AGAIN_BOARD_RAMPS_IN`); the board ramps in. The app sends COM:RAW when it has new game data
    and nothing when it has none; the newest-sample / seq-order / gate rules are unchanged.
  - **stops**: only an explicit stop (`r14_stop`, the toolbar STOP, motion off / the gate, a source switch / stop epoch, close: the ordered
    COM:STREAM STOP or COM:PARK), the E-stop (`r14_estop` / toolbar E-STOP: COM:STOP), the run's `max_s` (`RUN_TIME`, ordered), the board
    refusing 20 frames in a row (`BOARD_REJECTS_FRAMES`, ordered), or the board's own end / fault.
  - **quiet link**: there is no reply-gap watchdog in a stream (there was none before either; the handshake waits SETUP_NO_REPLY,
    ARM_NO_REPLY, LIVE_NO_REPLY, END_NOT_SEEN only mark the link FAULT and send nothing). A gap never makes the app send COM:STOP. In a
    seek the APP40 rule stands: no reply for 3 s ends the action failed `LINK_LOST`, nothing more is sent, the board finishes by itself.
- Against `homing=39` (KEEP every 50 ms from the arm through the seek, stall stop at 180 ms) and `homing=40` (KEEP from the arm until the
  board takes the seek) homing is as before; game streaming on every board before 41 keeps KEEP every 100 ms (50 ms in the arm), the hold
  after `hold_after_ms` and the ordered `PLUGIN_SILENT` stop after `stop_after_ms`, exactly as before.
- **Simulated board** (`sim_homing` "41"; SIMULATION): the BUILD line above, no lease anywhere (KEEP taken and ignored), no HOST_SILENT /
  HOST_LOST; its pose stage on the LIVE stream (1 ms steps) holds on RAW silence past `gap_ms` (eng 5) and rejoins after three good frames
  with `r14::Ease` of R14PoseStage.h over `in_ms` (P = frame value / 10 counts, the identity IK; the LIVE generator's own bound is not
  modelled on top); the E-stop chain, a field loss or a drive alarm fault a stream at once (STREAM_ESTOP_REFERENCE_DROPPED /
  FIELD_OR_POWER_LOST / DRIVE_ALARM). `COM:LIVE?` adds `eng= gaps= rejoins=`. Unit tests read the stage with `r14_sim_pose_trace`.
- **Unit test `six41`** (ctest `r14_homing_unit`): home all six with the heartbeat thread held 2 s and the board taking no KEEP: completes,
  0 COM:KEEP; stop / E-stop / field / alarm end a seek at once; a game stream with a 2 s hole: 0 COM:KEEP, no COM:STREAM STOP / COM:STOP,
  HOLDING, the board in eng 5 at the held counts, then the ramp-in: largest 1 ms change 2.667 counts for a 4000-count move over 3 s,
  speed <= 2/T * D, acceleration (10 ms windows) <= 4/T^2 * D (the Ease's single landing period may reach 2x: a velocity step under
  4 counts/s); the same hole against homing=40 still ends `PLUGIN_SILENT` with KEEPs; `r14_stop`, `r14_estop`, the E-stop chain, a drive
  alarm and a field loss each end a 41 game stream within 1 s.

## Homing required (APP39 needs-home)

- **Board** (read from the build 39 `R14Commission.cpp`): `COM:HOME?` -> `HOME:homed=0x.. needs_home=0|1 gate=0|1 lost=<REASON> power_events=<n> refused=<n>`.
  At boot homed 0x00, lost BOOT. Bits are set only by a completed sensor-reference seek (COM:SEEK / COM:SEEK6 mode 1, the rebased axes);
  COM:REF at home (count 0) keeps them; every fault that drops the reference and every power event (field / power not good, any drive
  alarm; all six = DRIVE_POWER_LOST_ALARMS_3F) clears them. Motion other than homing (COM:MOVE, REARM, BURST, STREAM, STREAM LIVE / LIVE6
  on the motors, the first TRACK / POSE / RAW of an arm) is refused `HOME:REFUSED reason=NEEDS_HOME homed=0x.. kind=<k> lost=<R>` + COM:REJECT.
  Dry streams are not gated.
- **App**: COM:HOME? at the open, at 1 Hz between runs (and while homing / in FAULT) and at once after every homing action or fault, only
  on a `homing=39` (or later: 40, 41) board. An arm (game / stream start) is refused before anything is sent while the board needs a home
  (`r14_arm` error `NEEDS_HOME: ...`, status why `ARM_REFUSED_NEEDS_HOME`; `ARM_REFUSED_HOME_NOT_READ` when COM:HOME? is older than 3 s).
  A HOME:REFUSED from the board ends the run FAULT `NEEDS_HOME` (not a generic reject).
- **UI**: a "HOMING REQUIRED" banner (lost, homed per motor) in Admin > Equipment and in the R14 Board window, which has "Home all six..."
  (the Equipment window's confirmation). Gone when homed = 0x3f.
- **Control API**: `r14_status`, `r14_hall`, `r14_seek_status` and `r14_home_all_status` carry `homed`, `needs_home`, `home_lost`,
  `power_events` and a `home_required` object (known, homed, needs_home, lost, power_events, refused, gate, age_ms, line, refused_line).

## PCB Status (APP39)

- A **PCB Status** window in the main window while the R14 link is open: link, power / safety, homing (COM:HOME?), the six sensor lines
  (closed = no magnet, OPEN = magnet), the active warnings and the event log (the newest 20 errors, refusals and abnormal ends).
- **R14:STATUS** is polled by the link at 2 Hz between runs on a homing board (build 37+ expected); never while streaming or homing (a
  seek's own hall= is shown then).
- **One table** (`app/src/r14_pcb.h`, `r14pcb::kReasons`): code -> severity -> meaning -> action, used by the panel and `r14_pcb_status`.
  `app/src/r14fw/reasons.txt` lists every reason / refusal code string literal of the build 39 firmware sources (extraction script in its
  header); unit test `pcb` fails if one has no entry. Exact codes, `_AXIS<n>` suffixes and explicit prefix entries (`SEEK_*`,
  `REFERENCE_LOST_*`, `STREAM_*`, `BURST_*`, `HARDWARE_*`, `ARM_REFUSED_*`).
- **Issue detection** (behaviour measured on the rig): all six OPEN with the field on -> "Sensor cable unplugged?" unless all six are
  homed and within 2 deg of home; a homed motor more than 10 deg from home reading OPEN -> "sensor line open / disconnected?"; not homed and
  OPEN -> "magnet or open line" (info); START_OPEN on an upward seek -> "line open?"; field off / field fault; alarms 0x3f -> drive power off;
  each drive alarm; E-stop; board FAULT / HELD with its reason; NEEDS_HOME; HOMECAL none / bad / unsaved; status older than 3 s; dropped
  samples; reply gaps.
- **APP39b**: the panel is a docked column on the right of the main window with link Open / Close, sensor power on / off (off asks for
  confirmation), a HOMING REQUIRED banner and a **Home all six...** button (same confirmation as Admin > Equipment). Idle torque and pulse
  enable show a neutral "off", not an error colour.

## Guards

- Port: only the app's fixed bench port name (`COM10` in the code), `usb:<VID>:<PID>:<serial>` (the board found by its USB identity)
  or `capture:` (no port; a simulated board answers). Others refused.
- Verbs: every outgoing line passes `r14wire::verb_allowed()`: queries, MCA:preset/COM:CUE/COM:TUNE setup,
  COM:ARM, COM:STREAM LIVE with src 1 only, COM:RAW, COM:KEEP, COM:STREAM STOP, COM:STOP. Never COM:REF,
  COM:TRACK/POSE/MOVE/PARK/DISARM/REARM/RATEMAX/WIDTH/BURST/PRB/PADSEL/ENGMODE n/LT, pattern streams, R14:*.
- Board check before an arm: build 25 (not dirty) and state 0, ref 1, the token, mask 1, pos/target/pad 0, exact 1
  (dry: ref 0).
- LIVE bounds (`r14wire::live_refusal`): limit <= 29000 and <= 41666 - 2000 (+-60 deg minus margin), vmax <= 500000,
  w20 <= 3800 and acc <= 3800 (drive proof 2), stale 10..250 ms, max_s <= 240.
- Stale plugin data (boards before build 41): no COM:RAW after `hold_after_ms` (KEEP only, the board's pose stage eases home);
  ordered end after `stop_after_ms`. Build 41 (`homing=41 keep_ms=0`): no COM:RAW and no KEEP after `hold_after_ms` (HOLDING), no
  end at all on stale data: the board holds the last pose and ramps in again (engagement cross-fade over `in_ms`) when COM:RAW comes
  back (section "No heartbeat at all" above). Backlog: only the newest sample of a pass is sent (review M5). Samples go out in
  plugin seq order only, never an older value (review M4). Gate: motion on and the bound entity enabled (M2).
- Log: every frame sent (`TX <hex> <text>`) and every line received (`RX`), QPC seconds.

## Tests

`stewart-r14-link-tests` (ctest `r14_link_unit`): framing (the FW_PATH.md example bytes), deframing, the verb
guard (allowed and refused lists), normalize, the frame index, bounds, and the link against the simulated board
(dry and motor): open, refusals, arm, 100 Hz streaming, backlog, hold, resume, stop, gate, silent plugin, log.
