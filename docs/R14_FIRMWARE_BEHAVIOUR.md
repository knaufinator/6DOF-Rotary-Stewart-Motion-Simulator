# R14 firmware behaviour: homing, auto-home, silence, E-stop pause

This is the technical reference for how the R14 controller firmware (ESP32-S3) homes the six arms, homes by itself, reacts to
game-data silence and treats the E-stop button as a pause. It describes firmware build 47c. The numeric field of `COM:BUILD?` stays
`build=37` for compatibility; builds 39 to 47c are identified by the capability tags listed in section 1.

Related documents:

- [ENGINE_ARCHITECTURE.md](ENGINE_ARCHITECTURE.md): the desktop engine and UI client that drive the board.
- [R14_OUTPUT.md](R14_OUTPUT.md): the step/dir output path.
- [AASD15A_DRIVE_SETTINGS.md](AASD15A_DRIVE_SETTINGS.md): the drive parameters, including the electronic gear.
- [FIXED_TICK_CUE.md](FIXED_TICK_CUE.md): the fixed-tick motion cue and play-out.
- [GAME_PROFILES.md](GAME_PROFILES.md): per-game cue profiles and the profile handshake.

Conventions used here:

- Angles are degrees of the arm. Commands take milli-degrees (`md`) and milli-degrees per second (`mdps`).
- Counts are drive pulses at the gear in force. One arm turn is 500 000 encoder counts. Gear 1 is 1388.889 pulses per degree;
  gear 2 is 694.444 pulses per degree.
- "Up" is the direction of the stored per-axis `dir`, toward the Hall sensor from a fallen arm.
- Numbers marked **(simulation)** come from the firmware host tests or the plant model. Numbers marked **(spare board, dry)**
  come from a bare R14 board without drives, field supply or motion. Everything else is a constant in the code.

## 1. Capability line (`COM:BUILD?`)

```
BUILD:rev=11 build=37 commit=<git sha> mark=b gear=<1|2> limit_md=<travel limit> net=<0|1> homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1 profile=1 run_cap=0 fixtick=1 silence=1 autohome=1 playout=1 estop_pause=1 estop_fastref=1
```

A test image built with the optimisation option adds ` opt=1 ble=0` after `drop=1`. Tags are only ever appended. A host must
search for a tag, not rely on its position.

| Tag | Meaning to a host |
|---|---|
| `gear=` | The drive gear the board scales by (1 or 2). See section 10. |
| `limit_md=` | The arm travel limit in milli-degrees from home (1..60 degrees, default 60). |
| `net=` | 0: WiFi and Ethernet are compiled out of this image. |
| `homing=42` | Sensor homing with the start guard (section 2): position hints, refusals instead of blind moves. |
| `seek_keep_ms=0` | Homing seeks need no host keep-alive. |
| `keep_ms=0` | No host lease in any phase. The board never stops a run because the PC went quiet. |
| `hint=1` | Per-axis position hints, read with `COM:HINT?`. |
| `drop=1` | The 10 degree ceiling on unconfirmed downward moves, the `ABOVE` confirmation, and torque-drop homing (`DROP`). |
| `profile=1` | Game profile binding and game-tagged frames (section 7). |
| `run_cap=0` | A LIVE game run has no time limit. A host may send `max_s` 0; positive values are accepted and ignored. |
| `fixtick=1` | `COM:CUEMODE TICK` and `COM:RAWT` (section 6). |
| `silence=1` | Walk home on silence (`COM:HOMEAFTER`, `COM:SILENCE?`), section 4. |
| `autohome=1` | Auto-home as a stored board setting (`COM:AUTOHOME`), section 3. |
| `playout=1` | `COM:CUEMODE PLAY`: fixed tick with play-out of every sample (section 6). |
| `estop_pause=1` | The E-stop button pauses a game run and the board resumes by itself (section 5). |
| `estop_fastref=1` | The fast re-reference after a pause (section 5.6). |

A host should gate each feature on its tag and behave as for the older build when the tag is missing.

## 2. Homing

### 2.1 Sensor and reference

- Each arm has one NPN normally-closed Hall sensor (NJK-5002D type). No magnet reads **CLOSED** (bit 1). Magnet present reads
  **OPEN** (bit 0). The sensors are powered from the 12 V field supply only, so the field must be on (and good) to home.
- The magnet zone has a lower edge and an upper edge. Its width is not known to the firmware.
- **The reference is taken only at the lower edge of the magnet zone, crossed moving up**, at the slow approach speed, from a start
  at rest below the edge that read CLOSED. A downward crossing gives a different position (sensor hysteresis and the upper edge),
  so it never sets the reference. Downward readings only mark where an arm left the zone, which places the clear-out move.
- Home is the lower edge plus a stored per-axis offset (`COM:HOMECAL`). Offset 0 puts home at the edge. A positive offset puts
  home above the edge (inside or above the zone). A negative offset puts it below the edge.
- Both seekers (`r14home::Seeker` for every normal homing path, `r14fast::Seeker` for the fast re-reference) accept an edge only
  in their APPROACH stage. Host builds assert that the edge was first seen while moving up. The fast seeker also checks it at run
  time (`FAST_DIR_FAULT`).
- A Hall state needs 2 consecutive samples (`kDebounce`).

### 2.2 Seek stages

| Stage | Motion |
|---|---|
| `DFAST` | Down at `speed` until the sensor opens (only when the plan starts downward). |
| `DTHRU` | On down through the zone until the sensor closes again below it (`reclose`). |
| `CLEAR_OUT` | On down by the backoff (3 degrees) below `reclose`. |
| `FAST` | Up at `speed` until the sensor opens: the coarse edge. After a downward pass this search ends 6 degrees above `reclose` (`REFIND_LOST`). |
| `STOP1` | Controlled deceleration past the coarse edge. |
| `BACK` | Down to coarse edge - 3 degrees. The sensor must read CLOSED there (`NO_RECLOSE` otherwise). |
| `APPROACH` | Up at `approach` until it opens: one fine edge. `BACK`/`APPROACH` repeat `reps` times; the edge is the mean, `spread` = max - min. |
| `STOPN` | Deceleration after each fine edge. |
| `RETURN` | Mode 0 (measure): back to the start count. |
| `GOHOME` | Mode 1 (sensor reference): to edge + offset at the approach speed. The axis is re-zeroed there. |
| `SETTLE` | 50 ms at rest at the exact target, then done. |

Fixed motion constants: acceleration 20 deg/s^2, backoff 3 degrees, minimum creep speed 50 counts/s near a target. A failed seek
decelerates and stops where it is. It never reverses on its own and ends as a latched fault with the named reason (`SEEK_*`). The
only non-fault failure is `START_OPEN` on a build-37-style start, which moves nothing.

### 2.3 Bounds

- **Max steps per axis** (`COM:HOMECAL <axis> MAX <counts>`, 0..270 degrees): the hard search bound counted from the seek's start.
  An axis without max steps cannot seek (`NO_MAX_STEPS`). Reaching it without the edge is `SEEK_MAX_STEPS`.
- **Travel** (`travel_md`, 1..270 degrees): the requested search range. Above the travel limit (`COM:LIMIT`) it needs `FAR` in the
  same command (`FAR_REQUIRED`).
- The effective bound is min(travel, max steps), narrowed further by the start plan (section 2.5).
- Every commanded position is checked against the plan's up and down bounds behind the seeker; the engine's soft limits are set to
  the same bounds plus 64 counts.
- `timeout_s` 5..900 s bounds the whole seek (`SEEK_TIMEOUT`).
- Speeds: `speed` 0.1..20 deg/s, `approach` 0.05..2 deg/s and not above `speed`; `reps` 1..5.

### 2.4 Commands

```
COM:SEEK  <token> <arm_id> <axis 0-5> <dir +1|-1> <mode 0|1> <speed_mdps> <approach_mdps> <travel_md> <reps 1-5> <timeout_s> [FAR] [DOWN] [ABOVE] [BELOW]
COM:SEEK6 <token> <arm_id> <mask 1-63> <mode 0|1> <speed_mdps> <approach_mdps> <travel_md> <reps 1-5> <timeout_s> [FAR] [DOWN [m]] [ABOVE [m]] [BELOW [m]] [DROP <1000-10000 ms>]
```

- `COM:SEEK6` seeks every axis of the mask at the same time, one seeker per axis, all stepped in the same pass. Each axis takes its
  direction and offset from its stored calibration, so every axis of the mask needs `COM:HOMECAL` set and max steps.
- `COM:SEEK6` is all or nothing: one refused axis refuses the request (`SEEK6:REFUSED reason=<first> axis=<n>`, then
  `SEEK6:GUARD refused=<mask> hall=<bits> need=<6 counts>`).
- Flag order is fixed: `FAR DOWN ABOVE BELOW DROP`. A mask after `DOWN`, `ABOVE` or `BELOW` limits it to those axes. `ABOVE` and
  `BELOW` must not share an axis. `BELOW` alone means the mask minus the `DOWN` and `ABOVE` axes. `DROP` takes no `DOWN` or `ABOVE`.
- A seek starts from ARMED at an untouched reference with all books zero (`BOOKS`, `STATE` otherwise).
- Until all six axes are homed since boot and the last drive power event, every motion request except homing is refused
  (`HOME:REFUSED reason=NEEDS_HOME`).
- Status: `COM:SEEK?`, `COM:SEEK6?` (two lines), `COM:HOME?` (homed mask, `needs_home`, torque-off dwell), `COM:HINT?`,
  `COM:DROP?`.

### 2.5 Start decision (start guard)

The CLOSED reading is ambiguous: a loaded arm that fell is below the zone; an unloaded arm left by the game can be above it, up to
the travel limit above home. Every seek start is planned per axis from three inputs: the sensor now, the axis' **position hint**,
and the host's confirmation (`BELOW`, `ABOVE`, `DOWN`).

**Position hint.** The last known position of the axis, in counts from its lower edge, plus the Hall bit when it was taken.

| Class | Source | Used for direction |
|---|---|---|
| RAM | Taken this boot; no drive power or alarm event since. | yes |
| POWER | Taken this boot; a drive power or alarm event since. | yes |
| NVS | Loaded at boot from a complete rest save. | yes |
| STALE | Loaded at boot, but the store says the axes moved after the save. | no |
| NONE | No hint. | no |

A homed axis' hint follows its count. Hints are saved to NVS at rest: every count still for 1 s with the engine stopped, saves at
least 10 s apart, only when a hint moved by more than 1 degree (or its Hall bit, validity or gear changed). `hn_mv = 1` is
written once before the engine starts from a saved rest, so a power loss in motion makes the stored hints STALE. No flash write
happens while the engine runs.

Constants (degrees): hint margin 10, tolerance 1, re-find window 6, **down ceiling 10**, down margin 5.
`down_cap` per axis = min(10, |offset| + 3 + 5). `eu` = hint distance above the lower edge; `hu` = hint distance above home.

| Sensor | Confirmation | Hint | Plan (letter) | Down bound | Up bound |
|---|---|---|---|---|---|
| any | `DOWN` + `ABOVE` | any | Down first, then up re-find (`D`) | max steps | re-find window |
| any | `DOWN` only | any | Down first, capped (`D`) | `down_cap`; reached without the magnet: `SEEK_DOWN_CAP` | re-find window |
| OPEN | not `DOWN` | usable, `eu < -1 deg` | **Refused** `HINT_BELOW_BUT_OPEN` | - | - |
| OPEN | `ABOVE` | other | Down through the zone, up re-find (`M`) | max(eu, 0) + 10 deg with a usable hint, else max steps | re-find window |
| OPEN | none / `BELOW` | other | Down through the zone, clear out, up re-find (`M`) | `down_cap`; still OPEN there: `SEEK_OPEN_NOT_CLEARED`, stopped | re-find window |
| CLOSED | `BELOW` | ignored | Up (`B`) | 10 deg (BACK and GOHOME only) | max steps |
| CLOSED | `ABOVE` | usable, `eu > 1 deg` | Down first (`A`) | eu + 10 deg (`SEEK_HINT_BOUND`) | max(0, 10 deg - min(eu, hu)) |
| CLOSED | `ABOVE` | none / unusable | Down first (`D`) | max steps | re-find window |
| CLOSED | none | usable, taken CLOSED, `eu <= 1 deg` | Up (`U`) | 10 deg | max(-eu, -hu, 0) + 10 deg (`SEEK_HINT_BOUND`) |
| CLOSED | none | usable, taken CLOSED, `eu > 1 deg`, eu + 3 + 5 deg <= 10 deg | Down first, capped (`A`) | eu + 8 deg (`SEEK_DOWN_CAP`) | max(0, 10 deg - min(eu, hu)) |
| CLOSED | none | usable, taken CLOSED, eu + 8 deg > 10 deg | **Refused** `ABOVE_NEEDS_CONFIRM` (`need=` the travel) | - | - |
| CLOSED | none | usable, taken OPEN | **Refused** `HINT_LEFT_MAGNET` | - | - |
| CLOSED | none | none / STALE / other gear | **Refused** `CLOSED_NO_HINT` / `CLOSED_HINT_STALE` / `CLOSED_HINT_GEAR` | - | - |
| all six | `DROP <ms>` | ignored | Torque-drop homing (2.6) | 10 deg in the seek | max steps |

Further rules:

- **10 degree ceiling.** Without `ABOVE`, no start drives an arm down by more than 10 degrees.
- If the sensor at the first tick differs from the reading the plan was made on, the seek ends with no motion (`START_CHANGED`).
- Refusals move nothing. A refused `COM:SEEK` prints `SEEK:GUARD axis= hall= hint= need=`.
- The plan letter of the last start per axis is shown in `COM:HINT?` (`plan=`): `T` (build-37 start), `D`, `M`, `B`, `U`, `A`.
- Rig load matters only to the host's choice of confirmation and to auto-home (section 3). On a loaded rig, "the arms fell" is
  `BELOW`. On an unloaded rig the board's plan is used unconfirmed. `ABOVE` is never sent automatically.

### 2.6 Torque-drop homing (`DROP`)

For a loaded rig whose arm positions are unknown. The R14 has one torque latch for all six drives, so a drop is all six or nothing
(`DROP_NEEDS_ALL_SIX`). Taken from ARMED at an untouched six-axis reference, at rest.

| Phase | What happens | Failure (torque stays off; nothing reverses) |
|---|---|---|
| DROP | The arm ends as fault `HOMING_DROP_TORQUE_RELEASED` (gate closed, engine stopped, reference, homed mask and every hint dropped); torque clear is asserted. | `DROP_RELEASE_WRITE_FAILED` |
| DWELL | The torque readback must read off within 500 ms, then `<ms>` (1..10 s) with torque off. | `DROP_TORQUE_NOT_RELEASED`, `DROP_ESTOP`, `DROP_FIELD_OR_POWER_LOST`, `DROP_DRIVE_ALARM`, `DROP_INPUT_FAULT`, `DROP_STOPPED` |
| CHECK | Every axis must read CLOSED (fell below its zone). | `DROP_AXIS_STILL_OPEN` (`open=` mask) |
| ENERGISE | The board queues its own `COM:REF 63` and `COM:ARM` with every normal check, until ARMED (within 3 s). | `DROP_ENERGISE_FAILED` |
| SETTLE | 300 ms with torque on; every axis still CLOSED. | `DROP_ENERGISE_LOST`, `DROP_AXIS_OPEN_AFTER_ENERGISE` |
| SEEK | The board's own `COM:SEEK6 63 ... BELOW`, hints ignored. | the seek's reason, `DROP_SEEK_REFUSED` |

Progress lines: `DROP:PHASE seq= state=`, `DROP:END seq= result=HOMED|FAIL`. Requests from outside are refused `DROP:BUSY` from
DROP to SETTLE; `COM:STOP` and the E-stop still end it.

Known limits: whether the drives really release torque on the clear signal, and how far a loaded arm falls, are not measured on
hardware. An unloaded arm left above its zone reads CLOSED, passes CHECK and seeks up; only its max steps bounds that move.

## 3. Auto-home

Auto-home makes the board home all six by itself, with no PC. Every setting is off or unset on a blank board.

### 3.1 Settings (NVS, `COM:AUTOHOME`)

| Setting | Values | Meaning |
|---|---|---|
| `POWER` | 0/1 | Home once when **all six** drives go from power-off to power-on. |
| `BOOT` | 0/1 | Home once when the board boots and all six drives are already on. |
| `LOAD` | `unset` / `unloaded` / `loaded` | Rig load; `unset` refuses every attempt. |
| `PARAMS` | `<speed_mdps> <approach_mdps> <travel_md> <reps> <timeout_s> [FAR]` | Homing parameters (mode 1, all six). Same bounds as `COM:SEEK6`. Unset until given. |
| `CLEAR` | | All off, unset, no parameters. |

A typical parameter set is 6 deg/s, 0.5 deg/s approach, 110 degrees travel with `FAR`, 1 rep, 120 s. These are also the defaults
the pause re-reference uses when no parameters are stored. Two RAM-only test hooks exist: `DRY 1` (every check and the decision,
then stop before anything is armed: result `DRY_PLAIN` / `DRY_BELOW` / `DRY_DROP`) and `SIMPOWER <hex>|OFF` (feeds a mask to the
power watch only; every other check still reads the real lines).

### 3.2 Triggers: drive power from the alarm lines

The board sees drive power only through the six drive alarm inputs (pulled up on the PCB; HIGH = drive absent or in alarm). All
six HIGH (0x3f) means the drives' supply is off. All six LOW (0x00) means all six are powered and not in alarm. One HIGH line
cannot be told apart from an alarm or one unpowered drive.

| Lines | Watch state | Stable for |
|---|---|---|
| 0x3f | OFF | 500 ms |
| 0x00 | ON | 2 s (drive start-up; alarm outputs settle) |
| any other | PARTIAL | 2 s |

- The first classification after boot is the boot state. ON gives the **boot trigger**. OFF arms the watch. PARTIAL is reported
  and arms nothing.
- After a stable OFF (armed), the first stable ON is the **power trigger**, once; the watch is disarmed until the next stable OFF.
- Staggered power-on is allowed while every line is LOW within 10 s of the first line that dropped. Otherwise the event is
  PARTIAL (`AUTOHOME:POWER event=PARTIAL`), disarmed, no homing.
- A drive alarm while powered and dips shorter than 500 ms never trigger.
- One attempt per trigger. A trigger during an attempt is counted and ignored.
- **E-stop retry:** an automatic attempt aborted by the E-stop (`ESTOP`, `SEEK_ESTOP`, `DROP_ESTOP`) starts once more after the
  E-stop is released (200 ms debounce + 1 s settle), if the setting of its trigger is still on (trigger `ESTOP_RETRY`). A retry
  is not retried.

### 3.3 The attempt and its refusals

Checks in order, before anything is switched on (`pre_refusal`):

| Result | Condition |
|---|---|
| `SETTING_OFF` | The trigger's switch is off (counted as `skipped`, nothing printed). |
| `BOOT_GUARD_UNFINISHED` / `BOOT_GUARD_RESET` | Boot trigger only: the reboot guard (3.4). |
| `RIG_LOAD_UNSET` | Rig load not set. |
| `PARAMS_UNSET` | No stored parameters. |
| `GEAR_INVALID` / `GEAR_NEVER_CONFIRMED` / `GEAR_MISMATCH` | The stored gear is not 1 or 2, was never confirmed, or the stored confirmation differs from it. |
| `ESTOP` | E-stop asserted. |
| `DRIVES_OFF` / `DRIVE_ALARM` | Lines 0x3f / any line HIGH. |
| `BOARD_BUSY` | A run, seek, drop, probe or pad set in hand. |
| `ALREADY_HOMED` | All six already homed. |

Then: `ah_live = 1` (and `ah_boot = 1` for a boot trigger) is written to NVS (`NVS_WRITE` on failure). The sensor field is switched
on if needed; it must be good within 3 s (`FIELD_NOT_GOOD`, `INPUT_FAULT`), then 300 ms for the sensors. The decision
(`post_decide`) on the Hall bits:

| Rig load | Condition | Action |
|---|---|---|
| any | The board's own checks of the plain request refuse (`NO_CALIBRATION`, `NO_MAX_STEPS`, `FAR_REQUIRED`, `CAL_GEAR_MISMATCH`, ...) | refused, named axis |
| unloaded | The start guard refuses the plain start (`CLOSED_NO_HINT`, `CLOSED_HINT_STALE`, `CLOSED_HINT_GEAR`, `HINT_LEFT_MAGNET`, `HINT_BELOW_BUT_OPEN`, `ABOVE_NEEDS_CONFIRM`) | refused before arming |
| unloaded | The guard plans it | `PLAIN`: `COM:SEEK6 63` mode 1, unconfirmed (10 degree ceiling) |
| loaded | Every axis CLOSED and the plain plan is `U` on all six | `PLAIN` |
| loaded | Torque off for at least 3 s and every axis CLOSED (the arms fell) | `BELOW 63` |
| loaded | anything else | `DROP 3000` (torque-drop homing) |

Then `COM:REF 63` and `COM:ARM` with the board's own token (11); ARMED within 3 s (`ARM_FAILED` or the model's reason); then
`COM:SEEK6` through the normal request path, which must start within 0.5 s (its `SEEK6:REFUSED` reason or `SEEK_NOT_STARTED`).
Every start-guard rule applies unchanged. While an attempt runs, other requests are refused `AUTOHOME:BUSY` (`COM:STOP` still
works). The end is `HOMED` or the named result; `ah_live` returns to 0.

### 3.4 Reboot guard (boot trigger only)

- `ah_live = 1` at boot (the board restarted inside an attempt): `BOOT_GUARD_UNFINISHED`.
- `ah_boot = 1` at boot and a reset that was not a power-on reset (brown-out, panic, watchdog, software, external pin):
  `BOOT_GUARD_RESET`. `ah_boot` is cleared after 10 minutes of uptime at rest.
- A real power-on reset is allowed. A brown-out reboot loop with the drives on therefore homes once, then refuses until the board
  has been up 10 minutes.

### 3.5 Reports

- `COM:AUTOHOME?` answers two lines:
  - `AUTOHOME:on_power= at_boot= rig_load= params= speed_mdps= approach_mdps= travel_md= reps= timeout_s= far= stored= gear_cf= power= lines= alarms= watch_armed= last_event= sim= dry=`
  - `AUTOHOMEA:state= seq= trig= action= result= axis= attempts= refusals= homed_n= skipped= ignored= triggers= partials= guard= live_nvs= boot_nvs= poweron_reset= homed=`
- Event lines: `AUTOHOME:POWER event=`, `AUTOHOME:TRIGGER`, `AUTOHOME:DECIDE action= why= hall= torque_off= off_ms= plain_u=`,
  `AUTOHOME:END seq= trig= result= action= axis= homed= needs_home=`, `AUTOHOME:RETRY_ARMED`.
- Releasing the E-stop alone never starts an automatic homing, except the one retry above.

## 4. Walk home on silence

There is no host heartbeat and no run time limit. During a game run the board reacts only to the game data itself. It goes from
following, to holding in place, to walking home, to waiting at home, and comes back in when data returns. A paused game, a
crashed game and a dead PC all look the same to the board.

| `COM:SILENCE?` phase | Pose stage | Entered when | Left when |
|---|---|---|---|
| `NONE` | RUN / RAMP_IN / BRAKE (or no run) | frames flow | a gap over `gap_ms` (default 100 ms), a refused jump or a late frame |
| `HOLD` | HOLD: pose frozen, gain and held weight braked to rest | as above | 3 good frames in a row: BRAKE, rebase, RAMP_IN over `in_ms`; or `home_after_ms` of silence: walk |
| `WALKING_HOME` | RAMP_OUT (the park ease over `out_ms`) | silent for `home_after_ms` in HOLD (never with 0) | home reached: `WAITING_HOME`; 3 good frames: BRAKE where it is, rebase, RAMP_IN; `COM:PARK` takes over |
| `WAITING_HOME` | PARKED at home, every target 0 | the walk reached home | 3 good frames: RAMP_IN from home over `in_ms` |

- **Silence** means no frame at all, counted from the newest frame the pose stage took. After a pause resume it is counted from the
  resume.
- **Stored silence time:** `COM:HOMEAFTER <ms>`, NVS `home_aft`. Default 3000 ms when nothing is stored, range 500..600000 ms,
  **0 = hold forever**. Set between runs only.
- **Ramp-in.** Every rejoin is a cross-fade from the held counts over `in_ms` (default 3000 ms): blend speed at most 2/T,
  acceleration at most 4/T^2. The walk home uses the same limits over `out_ms`. In a six-axis LIVE run the lane limits apply on
  top.
- The run does not end and no fault is raised in any of these phases. The run stays armed and bound to its profile.
- **Stop budgets** (`COM:SILENCE?`), for a host's own waits:
  - `park_budget_ms` = `out_ms` + `in_ms`/2 + 2 s of the tune in force (each term capped at 20 s). `COM:PARK` holds
    `PARK_TIMEOUT` past it.
  - `home_budget_ms` = ceil(travel limit / home step) x 12 ms + 2 s: the walk home after a LIVE run's end. About 27 s at
    60 degrees. Past it: `STREAM_HOME_TIMEOUT`.
  - A host should wait at least these budgets (plus a margin) before treating a stop as failed.

`COM:SILENCE?` (alias `COM:HOMEAFTER?`) answers
`SILENCE:phase= eng= silent_ms= home_after_ms= stored= run= walks= home= back_walk= back_home= total= run_home_after_ms= park_budget_ms= home_budget_ms=`.

Measured: `WALKING_HOME` 3.02..3.08 s after the last frame with the 3000 ms default, ramp-in starting about 70 ms after frames
came back **(spare board, dry)**; home reached 2.99..3.00 s after the walk began with `out_ms` 3000 **(simulation)**.

## 5. The E-stop button as a pause

### 5.1 Pause, not fault

The E-stop button on J2 **pauses** a game run. All six arms stop as fast as the hardware allows, torque stays on, and the run,
its arm id and its profile binding are kept. After the button is released the board resumes by itself. A pause is not a fault.

A real emergency stop is removing drive power. The board sees that only as all six alarm lines going HIGH. It is a real loss of
position: a fault, the reference dropped, homing needed (auto-home on power-on if that setting is on).

A pause applies only to a LIVE run of more than one axis (a game run) in its running stage. Outside a game run the E-stop
behaves as before: an armed hold ends `ESTOP_HELD`, a seek ends `SEEK_ESTOP`, a drop ends `DROP_ESTOP` (each needs homing), and an
automatic homing is aborted with one retry (section 3.2).

### 5.2 The hardware path on this PCB, and why the count cannot be exact

```
J2 loop to GND -> ESTOP (R1 10k pull-up) -> R60 1k -> ESTOP_MCU node (C36 100 nF)
   ESTOP_MCU -> U12 (LVC1G98) IN1: CONTROL_PERMIT = NOT(ESTOP_MCU OR MCU_INHIBIT[GPIO47])
              -> U13 supervisor MR# -> U14 -> U41 AND3 (with FIELD_VGOOD, ALL_TORQUE_ENABLED)
              -> U11 flip-flop CLR# -> DRIVE_ENABLE low -> line drivers tri-state every STEP and DIR line
   ESTOP_MCU -> GPIO21 (the MCU reads the same RC node)
```

- The gate closes **in hardware**, without the firmware. It opens again only on an `ARM_PULSE` (GPIO48) rising edge from the
  firmware. The six torque latches are not on this path.
- U12 and GPIO21 sample the **same RC rise** (tau about 1.1 ms, +-15 %) at different thresholds. U12's Schmitt input crosses
  0.55..1.02 ms after the loop opens; GPIO21 (guaranteed only at 0.75 VDD) crosses 0.32..1.52 ms after.
- So the gate can close **up to about 1 ms before** the MCU sees the button (design bound `kGateLeadUs` = 1200 us), or the MCU can
  see it first by up to about 0.9 ms, in which case the firmware's own inhibit closes the gate (lag bound `kGateLagUs` = 20 us).
- There is **no MCU-readable point downstream of the gate**. `DRIVE_ENABLE` reaches the MCU only through an I2C expander input
  polled at the poll rate. The line-driver outputs go only to the drive connectors.
- Pulses the engine plays after the gate closed reach the pin counters and are booked, but never reach the drive. The firmware
  cannot know exactly how many. That is the only position error of a pause with torque held. A count-exact pause needs a hardware
  change (a pause input that is not wired into the gate clear, or `DRIVE_ENABLE` to a free MCU pin).

### 5.3 Working backward from the pulse schedule

The engine knows every pulse it played. A block is 1000 LCD words at 2 MHz in a 500 us slot; each lane of a block carries pulses of
one direction only, at known word positions (first pulse at most 36 words in). Per pause the firmware records the last blocks
and the times:

- `t_ok`: the last engine service (every 250 us) that read the input released;
- `t_stop`: its inhibit write;
- `t_edge`: the GPIO21 rising edge, timestamped by its interrupt (latency bound 5 us).

The gate closed inside a window: with a calibrated gate lead D (`COM:ESTOP CAL`, NVS `es_gate`), `t_edge - D +- 100 us`; with the
edge only, `[t_edge - 5 us - 1200 us, t_stop + 20 us]`; without the edge, `[t_ok - 1200 us, t_stop + 20 us]`. Never later than
`t_stop + 20 us`.

Pulse by pulse per lane: pulses surely before the window reached the drive; pulses surely after it were held back (booked off in
full); pulses inside it are ambiguous. The board books `est = tail + (amb_pos - amb_neg)/2` off the count (and off the pin
counters, so counts and pads still agree exactly) and adds `half = ceil((amb_pos + amb_neg)/2)` to a per-axis accumulated bound
since the last reference (`COM:ESTOP?` `acc`, `acc_md`). A pause at rest is exact (est 0, half 0).

Residual per pause **(simulation**: 200 simulated boards with parts across their tolerance, 500 pauses each, six lanes, pulse-by-pulse
truth; no lane was ever outside its bound):

| Lane rate | Gate time known from | Worst bound per pause | Mean real error after correction | Worst real error |
|---|---|---|---|---|
| 500 kpps | schedule, polled input | 382 counts (0.275 deg at gear 1) | 203 | 371 |
| 500 kpps | schedule + edge, D not calibrated | 376 counts (0.271 deg) | 190 | 365 |
| 500 kpps | schedule + edge + D calibrated | 56 counts (0.040 deg) | 6.3 | 56 |
| 60 kpps | schedule, polled input | 46 counts (0.033 deg) | 25 | 45 |
| 60 kpps | schedule + edge, D not calibrated | 46 counts | 23 | 44 |
| 60 kpps | schedule + edge + D calibrated | 7 counts (0.005 deg) | 0.7 | 7 |

D itself is not known on real parts: from the netlist tolerances it lies between about -0.9 ms (GPIO21 first) and +1.2 ms (gate
first), about -0.2 ms with nominal parts. Without calibration D's uncertainty dominates. `COM:ESTOP CAL` makes the next reset run a
full re-reference and solves D by least squares from the error it finds; the result is stored only with enough motion and axes
agreeing within 150 us. Neither D nor the real loss has been measured on the rig.

Because the count cannot be exact, the default is to re-reference after every pause (mode `rehome`).

### 5.4 Modes and settings

| `COM:ESTOP MODE` | After the release |
|---|---|
| `rehome` (default) | Re-arm, re-reference all six (fast path if allowed, 5.6), then ramp in. |
| `ramp` | Re-arm and resume at the held counts, unless the accumulated bound is above `es_unc` or `es_npause` pauses since the last reference are reached: then re-reference first. |
| `wait` | Stay paused (state `WAIT`) until `COM:ESTOP RESUME <token> <arm_id>`. |
| `stop` | The run ends as before build 47 (`STREAM_ESTOP_REFERENCE_DROPPED`, homing needed). |

| Setting | NVS | Range | Default |
|---|---|---|---|
| `COM:ESTOP MODE ramp\|wait\|stop\|rehome` | `es_mode` | | `rehome` |
| `COM:ESTOP UNC <md>` | `es_unc` | 0..5000 | 0 (any non-zero bound re-references in mode `ramp`) |
| `COM:ESTOP NPAUSE <n>` | `es_npause` | 0..1000 (0 = never by count) | 20 |
| `COM:ESTOP CAL` | `es_gate` | -1500..1500 us | not calibrated |
| `COM:ESTOP FAST fast\|full` | `ef_way` | | `fast` |
| `COM:ESTOP FASTCFG <spd_mdps> <acc_mdps2> <dn_md> <unc_md> <reps>` | `ef_spd ef_acc ef_dn ef_unc ef_reps` | 2000..40000, 10000..200000, 5000..60000, 0..3000, 1..3 | 20000, 60000, 20000, 1500, 1 |

A missing or out-of-range store loads the defaults, so a cut-short store never switches the pause off.

### 5.5 Release, re-arm and what is watched in a pause

| Step | Time | Notes |
|---|---|---|
| Engine report of the cut | within 1 s | else `STREAM_ENGINE_TIMEOUT` |
| Release debounce | 200 ms released without a break | state `DEBOUNCE`; a new press goes back to `HELD` |
| Settle | 1 s more | state `SETTLE`: contact bounce, supervisor delay, hands off |
| Re-arm: supervisor wait | 300 ms | inhibit released, then arm edge |
| Re-arm: pulse permission readback | within 50 ms | else back to the pause, waiting (`PULSE_GATE_TIMEOUT`) |
| Reopen of the engine session | within 1.5 s | else back to the pause (`OPEN_TIMEOUT`) |

There is no time limit on a pause. Game frames during a pause, re-arm or re-reference are taken, ignored and counted. While
paused the board watches torque, drive alarms, the field, input freshness, every count and every pin counter. Any change is a
real loss of position and ends the run as a fault with the reference dropped:
`ESTOP_PAUSE_TORQUE_LOST`, `ESTOP_PAUSE_DRIVE_ALARM`, `ESTOP_PAUSE_FIELD_OR_POWER_LOST`, `ESTOP_PAUSE_INPUT_FAULT`,
`ESTOP_PAUSE_COUNT_MOVED`, `ESTOP_PAUSE_PAD_MISMATCH`, `ESTOP_PAUSE_UNEXPECTED_PULSE`. A press during re-arm or reopen returns to
the pause. A `COM:STREAM STOP` taken in a pause is booked; after the release the arms walk home and the run ends in order.

After a direct resume (`N_RUN`), the pose stage restarts **held** at the counts the axes hold, and the next good frames ramp it in
over `in_ms`, as any rejoin does. Its silence clock starts at the resume. Release to running in mode `ramp` with no
re-reference: 1.51..1.55 s **(simulation)**.

The **full re-reference** (`ef_way full`, or a fallback): the arms walk home at the stream engine's walk pace, then a `COM:SEEK6`-
style seek of all six, mode 1, with the stored auto-home parameters (defaults if none), under the start guard and its 10 degree
ceiling; the axes are re-zeroed at edge + offset and a new session opens at home. Its timeout is the parameters' `timeout_s`
(`REREF_TIMEOUT`). A refused start is `ESTOP_REREF_NOT_POSSIBLE` (a fault). An E-stop press during the full re-reference is a fault
(`ESTOP_DURING_REREFERENCE`, homing needed) and never starts an automatic homing. Release to following: 21.9..22.0 s
**(simulation**, 6 deg/s and 0.5 deg/s homing speeds).

### 5.6 Fast re-reference (build 47c)

Offered at the release when `ef_way` is `fast`, the accumulated bound is at most `ef_unc` (default 1.5 degrees), all six axes are
in the run, and the pause ended normally (torque, drive power and field held throughout; otherwise it was already a fault). Never
for a `COM:ESTOP CAL` run. All six arms run at the same time; per arm, with E the expected lower edge (`-offset` in its count
frame):

| Step | Phase (`fr_phase`) | What the arm does | Checks |
|---|---|---|---|
| 0 | PLAN | margin m = max(1 deg, accumulated bound + 0.5 deg). Approach start P = E - m; window top W = E + m. | `FAST_DOWN_BOUND` (worst downward travel over `ef_dn`, default 20 deg), `FAST_BELOW_HOME_CAP` (would go more than 10 deg below home), `FAST_NO_CALIBRATION`, `FAST_CAL_GEAR`, `FAST_NOT_SIX`, `FAST_ENGINE` |
| 1 | MOVE | Brisk move to P (`ef_spd` 20 deg/s, `ef_acc` 60 deg/s^2). An arm that meets the magnet on the way down continues down until the sensor reads no magnet again, then 1 deg further, then back up to P. Moving up, the sensor must stay CLOSED. | `FAST_OPEN_NOT_CLEARED` (zone not left by E - m - 1 deg hysteresis - 1 deg), `FAST_ZONE_NOT_SEEN` (believed above the zone, never met it), `FAST_EDGE_EARLY` (magnet on the way up to P) |
| 2 | CHECK | At rest at P; the sensor must read CLOSED (debounced). | `FAST_OPEN_AT_P` |
| 3 | APPROACH | Slow approach **up** toward W at the approach speed the reference in force was taken with (the stored homing approach if none since boot). The first OPEN sample of a debounced run is the edge, exactly as the normal seek takes it. `ef_reps` > 1: back down 1 deg briskly and repeat; the mean is used. | `FAST_NO_EDGE` (none up to W), `FAST_DIR_FAULT` (edge not on an upward crossing: never taken) |
| 4 | END | The count is re-zeroed **at the edge**: count = (pos - edge) - offset. No move to home. Pads must agree exactly. The axis is homed; the bound and the pause count are cleared. | `FASTREF_END_PAD_MISMATCH` |
| 5 | REOPEN | A new session at those counts; the pose stage starts held there and ramps in over `in_ms`. | as 5.5 |

- **Fallback.** Any arm's failure decelerates every arm. Once all six rest, the board runs the full re-reference (5.5) from where
  they stand (`ESTOP:FASTREF fallback why= axis=`). This is not a fault; the full path may still refuse with a named fault.
- **Loss during it.** Torque, drive alarm, field, input freshness, pulse permission, following error, bounds or a timeout of 40 s:
  a fault (`FASTREF_*`), reference dropped.
- **A press during it** is a pause like any other: the gate shuts in hardware, engine 0 stops, and the board books a bound of
  what the gate may have held back (arm speed x the gate lead, poll latency and margin). After the next release the
  re-reference starts again, fast if the bound still allows.
- **Downward travel.** The 10 degree ceiling of section 2.5 is for moves on an unconfirmed position. The fast path runs only on a
  position known within the accumulated bound with torque held, so it has its own bound `ef_dn` (default 20 deg); it never goes
  more than 10 deg below home.

Timings and accuracy **(simulation**, plant model, 6 pauses in game motion, approach 0.5 deg/s):

| | Full re-reference | Fast re-reference |
|---|---|---|
| Release to resumed | 21.2..21.3 s | 4.23..4.44 s |
| Release to arms following frames | 21.9..22.0 s | 4.49..4.71 s |
| Position after the re-reference | within 1 count | within 1 count |

The fast 4.5 s is: debounce 0.2 s, settle 1.0 s, re-arm 0.35 s, the sequence about 2.8 s (mostly the slow approach over the last
degree, 2.0 s), reopen and first frames about 0.3 s. With `ef_reps` 3 it takes about 9.3 s. Edge repeatability with 1 rep was
-3..+1 counts at gear 1 in the host model with 1..5 ms sensor latency; with 3 reps -2..+1 **(simulation)**.

### 5.7 Reports

- `COM:ESTOP?`: `ESTOP:state=` NONE / HELD / DEBOUNCE / SETTLE / WAIT / REARM / REOPEN / FASTREF / REREF_WALK / REREF_SEEK /
  END_WALK, plus `raw`, `mode`, `unc_md`, `npause`, `gate_us`, `stored`, `wait`, `next`, `reason`, counters, `acc_md`, `acc=`,
  `est_sum=`, `last_end`, `retry`, `way`, `fr_phase`, `fastrefs`, `falls`; then `ESTOP:LAST` (the newest cut).
- `COM:ESTOP FAST?`: `ESTOP:FAST way ef stored phase reason axis result fastrefs falls presses seq err= acc= margin= ms rel_ms last_rel_ms`.
  `err` is, per arm, the error the counts held at the edge (believed - true) against `acc` and the margin.
- `COM:ESTOP EDGES?`: the last 16 GPIO21 edges (installs the interrupt).
- Event lines: `ESTOP:PAUSE`, `ESTOP:CUT`, `ESTOP:REOPEN`, `ESTOP:RESUMED`, `ESTOP:REREF start/done/err`, `ESTOP:FASTREF
  start/err/done/fallback/paused`, `ESTOP:CAL`.
- `COM:ESTOP SIM -1|0|1` is a RAM-only test hook: the commission side reads a simulated input. The engine and the hardware gate
  still read the real input, so a simulated release cannot open a gate the real button holds.

## 6. Fixed-tick cue and play-out

Details: [FIXED_TICK_CUE.md](FIXED_TICK_CUE.md).

- `COM:CUEMODE FRAME` (boot default): one cue step per `COM:RAW` frame.
- `COM:CUEMODE TICK <250|500>`: the board steps the cue on its own clock at 250 or 500 Hz, each tick on the newest sample that
  arrived at or before the tick (zero-order hold, nothing interpolated). Frames come as `COM:RAWT` with `dt_us` 1000..20000. The
  pose stage runs on its own 4 ms timer (250 Hz). A wake runs every tick due, at most 25; older ones are skipped and counted.
- `COM:CUEMODE PLAY <250|500>`: TICK with every sample played at its own time: source time + the lowest transport offset seen +
  20 ms play-out delay, never before its arrival and never out of order. A sample more than 50 ms later than expected
  re-anchors the clock. At most 500 samples per source second (`dt_us` >= 2000).
- The mode is between runs only, RAM only, and part of the profile digest.
- `COM:TICK?` (alias `COM:CUEMODE?`) reports the mode and the counters.
- Play-out over USB: 3606 of 3606 samples used, lag mean 12.8 ms, max 20 ms **(spare board, dry)**.

## 7. Profile handshake and game tags

Details: [GAME_PROFILES.md](GAME_PROFILES.md).

- `COM:PROFILE <token> <game 1..65535> <digest 8 hex>` binds the coming run. It is taken disarmed only, and the board reports its
  own digest (32-bit FNV-1a of a canonical text of the cue values it holds now) beside the bound one (`match=`).
- A game stream starts only when bound, with the binding's token, and with the board's digest **now** equal to the bound digest
  (`PROFILE:REFUSED`).
- Every game frame carries its game tag. A frame whose tag is not the bound game is dropped and counted, as missing data (the
  pose stage holds; no fault).
- A binding is cleared by `COM:PROFILE CLEAR`, a new bind, a change of any digested value after the bind, the run's end, a
  disarm, a fault, a held stop or a seek. It is RAM only.
- `COM:PROFILE?` reports the binding, both digests, the counters and the canonical text.

## 8. Time-based bounds in the firmware

| Name | Value | Where | Effect |
|---|---|---|---|
| Hall debounce | 2 samples | `R14Homing.h` `kDebounce` | A Hall state |
| Seek settle | 50 ms | `R14Homing.h` `kSettleUs` | Rest at the end target |
| Seek tick gap clamp | 5 ms | `R14Homing.h` `kMaxDtUs` | Longer gaps count as 5 ms |
| Seek timeout | 5..900 s (`timeout_s`) | `R14CommissionModel.h` | `SEEK_TIMEOUT` |
| Hint rest save | 1 s still; saves 10 s apart | `R14Homing.h` `kHintRestUs`, `kHintGapUs` | NVS write at rest |
| Drop: torque release readback | 500 ms | `R14Commission.cpp` `kDropReleaseUs` | `DROP_TORQUE_NOT_RELEASED` |
| Drop: dwell | 1..10 s (`DROP <ms>`; 3 s in auto-home) | `R14Homing.h`, `R14AutoHome.h` | Torque off before CHECK |
| Drop: energise / settle / seek start | 3 s / 300 ms / 300 ms | `R14Commission.cpp` | `DROP_ENERGISE_FAILED`, settle check |
| Power watch: OFF | 500 ms stable | `R14AutoHome.h` `kOffStableUs` | Drive power off |
| Power watch: ON / PARTIAL | 2 s stable | `R14AutoHome.h` `kOnSettleUs` | Drive power on |
| Power watch: stagger | 10 s | `R14AutoHome.h` `kStaggerUs` | PARTIAL, no trigger |
| Auto-home field wait / settle | 3 s / 300 ms | `R14Commission.cpp` `kAhFieldWaitUs`, `kAhFieldSettleUs` | `FIELD_NOT_GOOD` |
| Auto-home arm wait / seek start | 3 s / 0.5 s | `kAhArmUs`, `kAhSeekStartUs` | `ARM_FAILED`, `SEEK_NOT_STARTED` |
| Auto-home "arms fell" dwell | 3 s torque off | `R14AutoHome.h` `kFellDwellUs` | `BELOW` instead of `DROP` |
| Reboot guard | 10 min uptime | `R14AutoHome.h` `kBootGuardClearUs` | `BOOT_GUARD_RESET` window |
| Pose stage `gap_ms` | 100 ms (30..200) | `R14PoseStage.h` | HOLD (no time limit) |
| Pose stage `in_ms` / `out_ms` | 3000 ms (500..20000) | `R14PoseStage.h` | Ramp-in, brake, walk home ease |
| Silence walk `home_after_ms` | 3000 ms (0 = never, 500..600000) | `R14PoseStage.h`, NVS `home_aft` | Walk home, no end, no fault |
| Cue hold after a prime | `gap_ms` + 10 ms | `R14CueStage.h` `kHoldUs` | Frames withheld, forces a rejoin |
| LIVE lane `stale_ms` | 50 ms (10..250) | `R14StreamM0Model.h` | Lane holds its count; does not end a run |
| LIVE run time | none (`run_cap=0`) | `R14StreamM0Model.h` | `max_s` accepted and ignored |
| Engine end report | 1 s | `R14CommissionModel.h` `kStreamEndUs` | `STREAM_ENGINE_TIMEOUT` |
| Walk home after a run | ceil(far / step) x 12 ms + 2 s | `R14CommissionModel.h` `home_budget_us` | `STREAM_HOME_TIMEOUT` |
| Park | `out_ms` + `in_ms`/2 + 2 s; 50 ms rest | `R14CommissionModel.h` | `PARK_TIMEOUT` (held) |
| Finite move | abs(count) x 20 ms + 1 s | `R14CommissionModel.h` | `MOVE_TIMEOUT` |
| Arm: torque readback | 200 ms | `R14CommissionModel.h` | `TORQUE_READBACK_TIMEOUT` |
| Arm: supervisor wait | 300 ms | `R14CommissionModel.h`, `R14EStopPause.h` | Gate re-arm |
| Arm: pulse permission | 50 ms | `R14CommissionModel.h`, `R14EStopPause.h` | `PULSE_GATE_TIMEOUT` |
| Pause release debounce | 200 ms | `R14EStopPause.h` `kDebounceUs` | |
| Pause settle | 1 s | `R14EStopPause.h` `kSettleUs` | |
| Pause reopen | 1.5 s | `R14EStopPause.h` `kReopenUs` | `OPEN_TIMEOUT` (back to the pause) |
| Gate lead / lag bounds | 1200 us / 20 us | `R14EStopPause.h` | Cut window |
| Calibrated gate tolerance | +-100 us | `R14EStopPause.h` `kGateTolUs` | Cut window |
| Fast re-reference | 40 s | `R14FastRef.h` `kTimeoutUs` | `FASTREF_TIMEOUT` |
| Full re-reference | `timeout_s` of the homing parameters | `R14CommissionModel.h` | `REREF_TIMEOUT` |
| Fixed tick catch-up | 25 ticks per wake | `R14FixTick.h` `kCatchMax` | Older ticks skipped |
| Play-out delay / start / resync | 20 ms / 15 ms / 50 ms | `R14FixTick.h` | Mode PLAY only |
| Render guard | 2 ms | `R14StreamModel.h` `kGuardUs` | `UNDERRUN`, exact counts, walk home |
| Task watchdog | 3 s | `helpers.h` | Reboot |
| Host lease | none | `R14CommissionModel.h` `kHostLeaseUs = 0`, `kSeekLeaseUs = 0` | |

## 9. Commands and stored settings

### 9.1 Commands

"Between runs" means phase OFF or FAULT, nothing active, no stream, probe or drop in hand (a flash write). "Disarmed and still"
additionally needs every count, target and book at 0. Setting commands answer with their own line and `COM:ACCEPT` /
`COM:REJECT`.

| Command | Allowed |
|---|---|
| `COM:BUILD?`, `COM:GEAR?`, `COM:LIMIT?`, `COM:HOME?`, `COM:HINT?`, `COM:HOMECAL?`, `COM:SEEK?`, `COM:SEEK6?`, `COM:DROP?`, `COM:AUTOHOME?`, `COM:SILENCE?`, `COM:ESTOP?`, `COM:ESTOP FAST?`, `COM:ESTOP EDGES?`, `COM:PROFILE?`, `COM:TICK?` | any time, read-only |
| `COM:GEAR <1\|2>` | disarmed and still; stored; clears the confirmation |
| `COM:GEAR CONFIRM <1\|2>` | disarmed and still; stored as `gear_cf` |
| `COM:LIMIT <deg>` | disarmed and still; stored; clamped to 1..60 |
| `COM:HOMECAL <axis> <offset_counts> <dir +1\|-1> <clock 0\|12\|3\|6>` | not active; RAM until SAVE |
| `COM:HOMECAL <axis> OFF` / `<axis> MAX <counts>` | not active; RAM until SAVE |
| `COM:HOMECAL SAVE` / `LOAD` | phase OFF |
| `COM:SEEK ...`, `COM:SEEK6 ...` | from ARMED at an untouched reference, books zero |
| `COM:AUTOHOME POWER\|BOOT\|LOAD\|PARAMS\|CLEAR ...` | between runs, no attempt in hand |
| `COM:AUTOHOME DRY 0\|1`, `SIMPOWER <hex>\|OFF` | outside a stream (RAM, test hooks) |
| `COM:HOMEAFTER <ms>` | between runs |
| `COM:ESTOP MODE\|UNC\|NPAUSE\|FAST\|FASTCFG ...` | between runs |
| `COM:ESTOP RESUME <token> <arm_id>` | in a pause, input released |
| `COM:ESTOP CAL` | any time; acts at the next release |
| `COM:ESTOP SIM -1\|0\|1` | any time (RAM, test hook) |
| `COM:CUEMODE FRAME\|TICK <hz>\|PLAY <hz>` | between runs (not active); RAM |
| `COM:PROFILE <token> <game> <digest>` / `CLEAR` | bind: phase OFF, nothing active, no stream; clear: outside a stream |

### 9.2 NVS keys (namespace `stewart`)

| Key(s) | Content | Written by |
|---|---|---|
| `drv_gear` | Drive gear (1 or 2) | `COM:GEAR` |
| `gear_cf` | Confirmed gear (0 = never); taken at boot only when equal to `drv_gear` | `COM:GEAR CONFIRM`; voided by `COM:GEAR` |
| `arm_lim_md` | Travel limit, milli-degrees | `COM:LIMIT` |
| `hm_ok`, `hm_gear`, `hm_off0..5`, `hm_dc0..5`, `hm_max0..5` | Home calibration: offset, direction + clock, max steps per axis | `COM:HOMECAL SAVE` |
| `hn_m`, `hn_mv`, `hn_e0..5` | Position hints, moved marker | the board, at rest |
| `ah_flags`, `ah_speed`, `ah_appr`, `ah_travel`, `ah_reps`, `ah_tmo` | Auto-home switches, rig load, parameters | `COM:AUTOHOME` |
| `ah_live`, `ah_boot` | Reboot guard markers | the board |
| `home_aft` | Silence walk time, ms | `COM:HOMEAFTER` |
| `es_mode`, `es_unc`, `es_npause`, `es_gate` | Pause mode, bound, pause count, calibrated gate lead | `COM:ESTOP` |
| `ef_way`, `ef_spd`, `ef_acc`, `ef_dn`, `ef_unc`, `ef_reps` | Fast re-reference | `COM:ESTOP FAST`, `FASTCFG` |

Each group is written store first, then RAM; a failed write changes nothing. A group whose stored values are out of range loads
its defaults.

## 10. First run on a new rig

1. **Gear.** Set the drives' electronic gear (see [AASD15A_DRIVE_SETTINGS.md](AASD15A_DRIVE_SETTINGS.md)). Send `COM:GEAR <n>`,
   then `COM:GEAR CONFIRM <n>`. Check `COM:GEAR?` (`arm_ok=1`) and `COM:BUILD?` (`gear=`). Any gear other than 2 arms only when
   confirmed; auto-home needs a stored confirmation for every gear.
2. **Travel limit.** `COM:LIMIT <deg>` if less than 60 degrees is wanted.
3. **Field and sensors.** Switch the 12 V field on. With the drives unpowered, move each arm by hand through its magnet and check its Hall bit
   in `COM:HOME?` / `COM:SEEK?` (`hall=`).
4. **Homing calibration, per axis.** Set the up direction and a provisional offset 0: `COM:HOMECAL <axis> 0 <dir> 0`. Set max steps
   to the worst case from the fallen position up to the sensor plus a margin: `COM:HOMECAL <axis> MAX <counts>`.
5. **Measure the edge.** With the rig armed, run a mode 0 seek (`COM:SEEK ... 0 ...` or `COM:SEEK6 ... 0 ...`) with the correct
   confirmation (`BELOW` for arms known to be below their zone). Read `edge` and `spread` in `COM:SEEK?` / `COM:SEEK6?`.
6. **Offsets.** Enter the offset from the edge to the wanted home for each axis, run a mode 1 seek, check where each arm lands,
   and only then `COM:HOMECAL SAVE`.
7. **Rig load.** `COM:AUTOHOME LOAD loaded|unloaded`. Choose `loaded` only when the arms really fall with torque off.
8. **Homing parameters.** `COM:AUTOHOME PARAMS <speed_mdps> <approach_mdps> <travel_md> <reps> <timeout_s> [FAR]`. These also set
   the full re-reference after a pause.
9. **Auto-home switches.** Test once with `COM:AUTOHOME DRY 1` and the trigger, read `AUTOHOMEA:result=`, then `DRY 0`. Switch on
   `COM:AUTOHOME POWER 1` and, only if wanted, `BOOT 1`. Test one supervised drive power cycle.
10. **Silence time.** `COM:HOMEAFTER <ms>` (default 3000; 0 = hold in place forever).
11. **Pause mode.** Keep `rehome` with `FAST fast`, or choose `ramp`, `wait` or `stop`. Optionally tune `FASTCFG`. For the
    `ramp` mode, consider `COM:ESTOP CAL` after a series of pauses in motion.
12. **Pause check.** At rest, press and release the E-stop several times. Each fast re-reference `err=` should be within a few
    counts. Then check pauses in motion and a press during the re-reference.
13. **Profile.** Bind the game profile (`COM:PROFILE`) and check `match=1` before the first game run.

## 11. Validation status

- **Simulated:** firmware host tests (unit tests of the seekers, the start guard, the pause cut, the fast re-reference matrix) and
  plant-model scenarios that run the real firmware sources against a simulated rig.
- **Dry on a spare board** (no drives, no field supply, no motion): build 46 silence walk, settings persistence, auto-home trigger
  handling, play-out; build 47 pause command and status paths. The fast re-reference (47c) has not been run on the spare board.
- **Not yet validated on the rig:** the real gate lead D and pulse loss per pause, magnet widths and sensor hysteresis, edge
  repeatability on hardware, torque release for `DROP`, the brisk fast re-reference move with a loaded platform, and the real time
  from release to following.
