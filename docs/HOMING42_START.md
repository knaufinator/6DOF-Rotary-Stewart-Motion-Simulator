# Build 42 / 42b: how a homing seek starts

The owner's requests, 2026-12-01:

- **Build 42:** protect against an arm that is already at or above home, whether it is loaded or not.
- **Build 42b:** "It should not move 110 back, if it's at 6 that would break things, at most 5-10 degree ... Even so I
  don't like this so if you can unlock torque this would drop it, then re energise and home".

`COM:BUILD?` reports `... homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1`. The `drop=1` sub-capability marks 42b.
The code is in:

- `controller/include/R14Homing.h`: `plan_start` / `plan_start6`, `down_cap`, `Hint` and `HintKeeper`.
- `controller/main/R14Commission.cpp`: the guard wiring, plus the torque-drop sequence (`drop_begin` / `drop_pass`).

## Sensor facts

- Each arm has one Hall sensor. Magnet present reads **OPEN** (bit 0). No magnet reads **CLOSED** (bit 1).
- The fine edge is the lower edge of the magnet zone, taken while the arm moves up.
- Home is the fine edge plus the stored offset, in counts at gear 1:
  - M0: +6944 (+5 deg)
  - M2: -5464 (-3.93 deg). Home is below the edge, so the sensor reads CLOSED at home.
  - M4: +4167 (+3 deg)
  - the others: 0
- CLOSED is ambiguous. The arm can be **below** the magnet: a loaded arm falls when torque or power is off. It can also
  be **above** the magnet: an unloaded arm stays where the game left it, up to the 60 deg LIMIT above home.

## The position hint (build 42)

Each axis may have a hint: its last known position, counted from the fine edge, plus the Hall bit at the moment the
hint was taken.

- **Following the count.** While an axis is homed, its hint follows its count.
- **Kept after a drop.** When the reference drops (fault, COM:STOP, torque drop, alarm, power), the hint is kept.
- **Rest save.** The hint is saved to NVS at rest.
  - Rest means: not in a run (OFF, FAULT, HELD), every count still for 1 s, the engine stopped.
  - Saves are at least 10 s apart, and only when some hint changed by more than 1 deg.
- **Motion marker.** `hn_mv = 1` is written once before the engine starts from a saved rest.

`COM:HINT?` reports, per axis, the class, `e`, `h` and the Hall bit. It also reports the store state, the write
counters, the plan of the last start, the last refusal, and the torque-off dwell. `COM:HOME?` reports the same torque
fields.

| Class | Meaning | Used for the direction |
|---|---|---|
| RAM | Taken this boot; no drive power or alarm event since. | yes |
| POWER | Taken this boot; a drive power or alarm event since. | yes |
| NVS | Loaded at boot from a whole rest save. | yes |
| STALE | Loaded at boot, but the axes moved after the save. | no (shown only) |
| NONE | No hint, or a board without the keys. | n/a |

NVS keys: `hn_m`, `hn_mv` and `hn_e0` to `hn_e5`. These are new keys; no existing format changed. A board without them
has no hint. The torque-drop homing voids every hint, because the arms are expected to move.

## The 10 degree down ceiling (build 42b)

**Without the owner's ABOVE, no seek drives an arm down by more than `kDownCeilMd` = 10 deg.**

Per axis, `down_cap` = min(10 deg, |offset| + 3 deg clear-out backoff + 5 deg margin). The offset counts on either side
of the edge:

- home above the edge: the way down out of the magnet;
- home below the edge (M2): the last move down to home.

Rig caps at gear 1: M0 13888, M1 11110, M2 13888, M3 11110, M4 13888, M5 11110 counts.

Rig evidence, 2026-11-30: starting at home in the magnet, the five axes went 4.1 to 7.7 deg down to clear the lower
edge. The peaks were 10738, 6159, 5726, 9446 and 6567 counts.

## Decision table: sensor × hint × confirmation → action and bounds

Margins at gear 1:

| Name | Value | Counts |
|---|---|---|
| hint margin | 10 deg | 13888 |
| tol | 1 deg | 1388 |
| re-find | 6 deg | 8333 |
| ceiling | 10 deg | 13888 |

- `eu` is the hint's distance above the fine edge, in up counts.
- `hu` is the hint's distance above home.
- "Unconfirmed" means no ABOVE.

| Sensor at start | Owner flags | Hint | Action (plan letter) | Down bound | Up bound |
|---|---|---|---|---|---|
| any | DOWN + ABOVE | any | Down first, build 37's DOWN (`D`) | max steps | re-find window after the magnet pass |
| any | DOWN | any | Down first, capped (`D`) | `down_cap`; at the cap without the magnet: **DOWN_CAP** | re-find window |
| OPEN | ABOVE | none / usable ≥ edge | Down through the magnet (`M`) | max steps, or `max(eu,0)` + 10 deg with a hint | re-find window |
| OPEN | none / BELOW | none, stale, or usable `eu ≥ -tol` | Down through the magnet, clear out, re-find up (`M`) | `down_cap`; still OPEN there: **OPEN_NOT_CLEARED**, stopped (sensor dead or unplugged, or the arm is not where home is) | re-find window |
| OPEN | any but DOWN | usable, `eu < -tol` | **Refused** HINT_BELOW_BUT_OPEN | n/a | n/a |
| CLOSED | BELOW | ignored | Up, as in builds 37-41 (`B`) | 10 deg (BACK / GOHOME) | max steps (owner's assertion) |
| CLOSED | ABOVE | usable, `eu > tol` | Down first (`A`) | `eu` + 10 deg (HINT_BOUND) | `max(0, 10 deg - min(eu,hu))` |
| CLOSED | ABOVE | none / other | Build 37's DOWN (`D`) | max steps | re-find window |
| CLOSED | none | usable, CLOSED when taken, `eu ≤ tol` | Up (`U`) | 10 deg | `max(-eu, -hu, 0)` + 10 deg (HINT_BOUND) |
| CLOSED | none | usable, CLOSED when taken, `eu > tol`, need = `eu` + 3 + 5 deg ≤ 10 deg | Down first, capped (`A`) | need (DOWN_CAP) | `max(0, 10 deg - min(eu,hu))` |
| CLOSED | none | usable, CLOSED when taken, need > 10 deg | **Refused** ABOVE_NEEDS_CONFIRM (the GUARD line carries `need=`) | n/a | n/a |
| CLOSED | none | usable, OPEN when taken | **Refused** HINT_LEFT_MAGNET | n/a | n/a |
| CLOSED | none | none / STALE / other gear | **Refused** CLOSED_NO_HINT / CLOSED_HINT_STALE / CLOSED_HINT_GEAR | n/a | n/a |
| (all six) | DROP `<ms>` | ignored | Torque-drop homing (below) | 10 deg in the seek | max steps |

Further rules:

- If the sensor at the first tick differs from the state the plan was made on, the seek ends with no motion
  (`START_CHANGED`).
- `COM:SEEK6` is all or nothing. It prints `SEEK6:REFUSED reason=<first> axis=<n>`, then
  `SEEK6:GUARD refused=0x.. hall=0x.. need=<6 counts>`.
- `COM:SEEK` prints `SEEK:GUARD axis=n hall=0x.. hint=<class> need=<counts>`.
- Every stop path and bound of builds 37-41 stays. The hard bound behind the Seeker is the plan's up/down bound. A
  failed seek never reverses on its own.

Grammar:

- `COM:SEEK ... [FAR] [DOWN] [ABOVE] [BELOW]`.
- `COM:SEEK6 ... [FAR] [DOWN [m]] [ABOVE [m]] [BELOW [m]] [DROP <1000-10000 ms>]`.
  - ABOVE alone means the whole mask.
  - ABOVE and BELOW must not overlap.
  - BELOW alone means the mask minus DOWN minus ABOVE.
  - DROP takes no DOWN or ABOVE.

## Torque-drop homing (build 42b): `COM:SEEK6 tok id 63 ... [BELOW] DROP <ms>`

**What the R14 allows.** The board has one torque latch for all six drives (MCP23017 GPA7 = clear, GPB7 = clock) and
one readback, `torque_q_all`. There is no per-axis torque enable. So the drop is all six or nothing: any other mask is
refused with `DROP_NEEDS_ALL_SIX`.

- **Releasing torque** asserts clear again (`R14BoardIo::commissioning_torque_release`, register 0x14 = 0x00). That is
  the state `initialize()` leaves at boot.
- **Energising** uses the existing arm clock.
- Before 42b, nothing in the firmware released torque. After any arm, torque stays latched on until a hardware clear:
  E-stop, power, or this drop.

The request is taken from ARMED at the untouched six-axis reference, at rest (`Model::seek6_can`). It is answered
`COM:ACCEPT kind=33`, and each phase prints `DROP:PHASE seq=n state=S`.

| Phase | What happens | Failure (torque stays off; nothing reverses) |
|---|---|---|
| DROP | The run is ended as fault `HOMING_DROP_TORQUE_RELEASED` (gate closed, engine stopped, reference and homed dropped, every hint void); torque clear is asserted. | DROP_RELEASE_WRITE_FAILED |
| DWELL | `torque_q_all` must read off within 500 ms, then `<ms>` with torque off. | DROP_TORQUE_NOT_RELEASED; DROP_ESTOP / DROP_FIELD_OR_POWER_LOST / DROP_DRIVE_ALARM / DROP_INPUT_FAULT; COM:STOP → DROP_STOPPED |
| CHECK | Every axis must read CLOSED (it fell below its magnet). | DROP_AXIS_STILL_OPEN (`open=` mask in COM:DROP?) |
| ENERGISE | The board queues its own COM:REF 63 and COM:ARM, through every normal check including the 300 ms supervisor wait, until ARMED. | DROP_ENERGISE_FAILED |
| SETTLE | 300 ms more with torque on; every axis still CLOSED. | DROP_AXIS_OPEN_AFTER_ENERGISE, DROP_ENERGISE_LOST |
| SEEK | The board's own COM:SEEK6 63 as BELOW, hints ignored: the normal upward seek, bounded by each axis' max steps, down 10 deg at most. | the seek's own reason (SEEK_MAX_STEPS ...), DROP_SEEK_REFUSED |

- On success the board prints `DROP:END seq=n result=HOMED`. On failure it prints `DROP:END seq=n result=FAIL reason=<R>`.
- `COM:DROP?` returns `DROP:seq state result dwell_ms off_ms closed open torque reason`.
- From DROP to SETTLE, every queued request from outside is refused with `DROP:BUSY kind=n state=S`. COM:STOP and the
  E-stop still end the drop.

What a drop does on each kind of rig:

- **Loaded rig (the arms fall):** from any start (paused high, in the magnet, stale "above" hints) the arms fall below
  their magnets. The only driven downward moves are BACK and GOHOME of the up seek. Plant scenarios: `drop42_high`,
  `drop42_magnet`, `drop42_stale`.
- **Unloaded rig, or a drive that keeps holding with its torque input off** (as drive Pn003 = 1 would): arms that stay
  in their magnets read OPEN, and CHECK refuses with `DROP_AXIS_STILL_OPEN`; no step is sent (`drop42_unloaded`,
  `drop42_hold`).
- **Remaining hazard of choosing "loaded" on an unloaded rig:** an unloaded arm left **above** its magnet reads CLOSED.
  It passes CHECK and seeks **UP**. The board cannot tell. Only the axis' max steps bounds it: 110 deg on the rig.
  `drop42_hazard` proves the bound with max steps set to 20 deg: every arm went up exactly to its max and stopped with
  SEEK_MAX_STEPS.
- **A drive that ignores the release, on an arm above its magnet** behaves the same as the hazard: the up seek is bounded
  by max steps. A drive that ignores the release on an arm in its magnet ends in the CHECK refusal.

## Stated bounds (host tests and plant)

1. **Down.** Without the owner's ABOVE, no arm goes more than 10 deg below its start, in any scenario. The host matrix
   checked 217 runs; the deepest was 13888 counts, exactly the ceiling.
   - The plant checks this on every hint42 / drop scenario. That includes:
     - a dead sensor (stuck OPEN) and an unplugged one (OPEN);
     - a magnet wider than the cap;
     - the rig offsets;
     - hints above, below and stale;
     - six at once with mixed states.
2. **Up.** Peak height above home ≤ max(start height, 0) + max(0, −offset) + 10 deg + 1 deg, when the hint is not
   wrong upward. A hint that is wrong upward is still bounded in upward travel: hinted distance + 10 deg. BELOW, ABOVE
   and DROP are the owner's choices; their up bound is the max steps.

## Flash writes (build 42)

- During game play: none. The store refuses writes while the engine runs.
- Per run: 1 marker write at the start, plus at most 9 writes at the next rest.
- Worst case, with start/stop every 10 s: 3600 NVS entries an hour. That is about 5 page erases a page an hour on the
  24 kB partition, roughly 20000 h to a 100k-cycle rating.

## Tests

- `controller/tests/test_r14_homing42.cpp`, ctest `commission_homing42`:
  - every table row, per axis M0 to M5 with the rig offsets, magnets 4, 12 and 30 deg (and 1 deg for the narrow case);
  - stuck open; six at once with mixed masks; the store;
  - the ABOVE / DROP grammar.
- Plant scenarios `hint42_*` and `drop42_*` through `main/R14Commission.cpp` and the step engine. In the plant, a
  loaded rig makes the arms fall at about 144 deg/s while torque is off.
- The existing seek scenarios of builds 37-41 send BELOW, and their DOWN carries ABOVE, because they are owner-confirmed
  starts.

## Doubts / not verified

1. **Torque release is unverified on hardware.** No hardware test has shown that asserting torque clear actually takes
   torque off the drives. The readback is the latch output, not the drive.
2. **The fall itself is unverified.** How far and how fast a loaded arm falls with torque off has not been measured. The
   dwell defaults to 3 s.
3. **Unloaded arm above its magnet.** If "loaded" is chosen on an unloaded rig, such an arm seeks up to max steps (see
   the hazard above).
4. **Magnet width is unknown.** An OPEN start that does not clear within the cap stops with OPEN_NOT_CLEARED; the owner
   then decides.
5. **No save during an in-run pause.** A game-data HOLD inside a run cannot be saved, because flash writes are refused
   while the engine runs. The first save after a stop comes up to 10 s later.
6. **The plant cannot boot twice in one process.** The reboot scenarios start a fresh process seeded with the store that
   `hint42_above` proves the board writes.
