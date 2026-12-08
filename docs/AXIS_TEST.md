# Motion test (axis test)

The rig walks through its six motions one at a time, with no game running, so the owner can see every axis work. On the
Rig page, card "Test the motion" (under Homing): tick "Nobody is in the seat and the area around the rig is clear", press
"Start the motion test". STOP (the card's red button, or the top bar, the tray, any stop verb) ends it at once.

## The sequence

Each move starts and ends in the middle (the homed pose), on a raised-cosine (S-curve) path, with a hold of 0.75 s at full
extension and 0.5 s in the middle between moves.

| Step | Moves | Speed |
|---|---|---|
| 1 Heave, slow | up, middle, down, middle | slow |
| 2 Heave, fast | up, middle, down, middle | fast |
| 3 Roll | tilt left, middle, tilt right, middle | slow |
| 4 Pitch | tilt forward, middle, tilt back, middle | slow |
| 5 Yaw | turn left, middle, turn right, middle | slow |
| 6 Surge | forward, middle, back, middle | slow |
| 7 Sway | left, middle, right, middle | slow |

Before the first move the rig stays in the middle for the board's ease-in (the profile's COM:TUNE `in_ms`, 3 s) + 0.5 s; after
the last one 0.5 s, then the ordered stop (the board's walk home, reference kept). It ends "stopped, homed": the card says "Motion
test done: press Start" (`rig_state.stop_reason` = `axis_test`). Directions are the plugins' sign contract (heave + up, roll +
right side down, pitch + nose up, yaw + nose turns left, surge + forward, sway + right): not yet checked on the rig.

## How far: "full extension"

For each axis and each direction separately: the largest excursion whose six arm angles all stay inside the travel in force,
found on the rig geometry the board computes with (stewart-core IK, the `tune::RigModel` geometry, the board's gear):

- the travel window of game runs: `run_window_deg` at the board's gear (counts from home), at most the board's own travel limit;
- with a margin: at most 95 % of that window and at least 0.5 arm degrees inside it (the pose governor plans to the window minus
  0.5 deg);
- inside the IK's arm range (+-60 deg) and the board's pose bounds (200 mm, 0.7 rad);
- at most the cue's full scale (100 % = 177 mm / 16 deg): the board's own limit for anything sent as a game.

The amplitude setting (10..100 %, default 100) takes a share of it. Figures with the installed presets (gear 1):

| Travel (preset) | heave up / down mm | roll deg | pitch fwd / back deg | yaw deg | surge fwd / back mm | sway mm |
|---|---|---|---|---|---|---|
| 5.76 deg (default, no preset) | 17.3 / 16.5 | 2.5 | 2.5 / 2.4 | 4.9 | 32.8 / 35.8 | 35.6 |
| 15 deg (gentle, soft, moderate) | 48.1 / 42.6 | 6.5 | 7.0 / 6.2 | 12.7 | 84.3 / 109.8 | 90.4 |
| 28.8 deg (big-slow, big-moderate) | 94.4 / 74.8 | 11.4 | 13.9 / 11.0 | 16.0 (cue 100 %) | 153.0 / 177.0 (cue 100 %) | 161.9 |

`axis_test_plan` gives the numbers for the settings in force (percent of the cue's scale, mm or deg, arm degrees used).

## How fast

Two speeds, the peak arm speed in degrees per second (the fastest arm, at the middle of a move): slow (default 10) and fast
(default 30), each 1..120 and each held under 70 % of the speed cap in force (the motion preset's lane vmax, else the session
recipe's, divided by the board's pulses per degree; the pose governor plans to 80 % of it). Each move's duration follows from
the IK along its path (at least 0.5 s). The fast speed is used for the second heave only. Total: about 43 s at 5.76 deg, 78 s at
15 deg, 123 s at 28.8 deg (defaults).

## Same path as a game

The test feeds `R14Link::push` exactly as a game plugin does (one sample every 10 ms on the motion tick's clock, the profile's
per-frame rate). Everything that protects a game run applies unchanged: the session recipe's open (LIVE6, its lane rules and
LIVECFG ceilings), the motion preset's speed cap (lane vmax / w20 / w100), the travel window (`run_window_deg`), the pose
governor (`gov` in the recipe), the board's travel limit, needs-home and gear checks, the Pause (E-stop) button, the board's walk
home on silence, and every STOP. No new command reaches the board: the run is a normal COM:STREAM LIVE run of a game profile.

The game's cueing must not reshape the test's poses, so the test arms its own profile (game id 65000, `axis_test`, reserved in
`plugin_game.h`; a game package may not use it), checked by the board's digest handshake as any game's:

| Setting | Test profile | Why |
|---|---|---|
| MCA preset | off | no washout (it would pull a held pose back to the middle) and no preset tilt |
| COM:CUE gain / soft limit / input low-pass | 1000 / 0 (none) / 0 | the percent sent is the pose asked; the excursion is computed inside the limits instead |
| seat tilt, per-axis gain and low-pass, custom washout | off / unset | they would add or filter motion |
| COM:TUNE (pose stage) | the followed game's, except field 3 | its rate, window, interpolation, divider, slews, lead, ease in / out, gap and jump guards stay |
| pose filter (COM:TUNE field 3) | 10 Hz | the test's path is already smooth; a game preset's 1-2 Hz would lag the fast moves and cut their peak. 10 Hz only rounds the 10 ms frame steps (about 20 ms of lag) |

The session recipe's per-arm app-side shaping (`shape`, if set) is skipped for the test run only (`R14Link::setRawNextRun`).
While the test runs the game stream's samples are held back (the link takes samples from one source); afterwards the game's
profile and samples are back.

## Rules

- Start only from a stopped, homed rig: connected, build 47, not dry, motor power on, no drive alarm, rig setup chosen, gear
  confirmed, all six homed, not homing, not following or about to (Start in hand), no Pause, no run of the board's own, no
  bench-only preset on a mounted platform. Each refusal is said in words (`rig_state.axis_test.why_not` / `fix`).
- The "nobody in the seat, the area clear" confirmation is required (`confirm_clear: true`; refused with
  `AXIS_TEST_NOT_CONFIRMED` otherwise). The app's tick is cleared after every start.
- While it runs, Start (follow), homing, Send settings again, game choice, motion presets, the rig setup, gear, pause resume,
  board approval, a second test and other arms are refused ("The motion test is running. Press STOP to end it ...").
- STOP ends it at once (ordered stop: the rig eases back to the middle). The Pause button ends it too. A run the board ends by
  itself (for example an arm at its travel limit) ends it with the reason.

## API (engine, JSON lines)

- `axis_test_start {confirm_clear: true, axes?: ["heave", "roll", "pitch", "yaw", "surge", "sway"], amplitude_pct?, slow_dps?,
  fast_dps?}` (motion, token): the optional values are for this test only. Reply: `started`, `steps`, `total_s`, `plan`.
- `axis_test_stop` (stop, no token) = `stop`.
- `axis_test_settings_set {amplitude_pct 10..100, slow_dps 1..120, fast_dps 1..120}` (token): stored in `engine_settings.json`
  `"axis_test": {amplitude_pct, slow_dps, fast_dps}`, taken at the next test.
- `axis_test_plan` (read): the plan with today's settings and limits: `axes.<axis>.pos|neg {pct, value, test_value, arm_deg,
  cue_full}`, `travel_deg`, `usable_deg`, `speed_cap_dps`, `speed_limit_dps`, `slow_dps`, `fast_dps`, `steps [{key, title,
  t0, t1, peak_arm_dps}]`, `total_s`.
- `rig_state.axis_test`: `running`, `stage` (arming, lead_in, running, ending), `allowed`, `why_not`, `fix`, `step_index`,
  `steps_total`, `step_title`, `move`, `elapsed_s`, `total_s`, `progress_pct`, `steps [{key, title, state: next | now | done |
  not_done}]`, `result` (done | stopped | failed), `result_text`, `settings`, `plan {total_s, slow_dps, fast_dps, speed_cap_dps,
  speed_limit_dps, travel_deg}`. While it runs `rig_state.phase` is `axis_test` (headline "Motion test: <step>").
- `debug_axis_test` (`--test-seams` only): the newest test's plan and, on the simulated board, what its motion chain did in
  each step (pose min / max per axis, peak arm counts, peak arm speed over 100 ms).

Test: `engine_a48_axis_test` (simulated build-47 board, governor on, travel 15 deg, speed cap 86000 pps): the whole sequence
to the end (stopped, homed), each axis's excursion on the board's own chain equal to the plan with the other five at 0, every arm
inside the window, the speeds, STOP mid-sequence, refused when not homed / while following / without the confirmation, the game
following again afterwards.
