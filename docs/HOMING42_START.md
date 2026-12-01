# Build 42: how a homing seek starts

Owner request, 2026-12-01: protect against an arm that is already at or above home, whether it is loaded or not.

Build 42 reports `COM:BUILD? ... homing=42 seek_keep_ms=0 keep_ms=0 hint=1`. The code is in
`controller/include/R14Homing.h`: `plan_start` / `plan_start6`, `Hint` and `HintKeeper`. The firmware wiring is in
`controller/main/R14Commission.cpp`.

## Sensor facts

- Each arm has one Hall sensor. Magnet present reads **OPEN** (bit 0). No magnet reads **CLOSED** (bit 1).
- The fine edge is the lower edge of the magnet zone, taken while the arm moves up.
- Home is the fine edge plus the stored offset:
  - M0: +5 deg
  - M2: -3.93 deg. Home is below the edge, so the sensor reads CLOSED at home.
  - M4: +3 deg
- CLOSED is ambiguous. The arm can be **below** the magnet: a loaded arm falls when power is off. It can also be
  **above** the magnet: an unloaded arm stays where the game left it, up to the 60 deg LIMIT above home.

## The position hint

Each axis may have a hint: its last known position, counted from the fine edge, plus the Hall bit at the moment the
hint was taken.

- **Following the count.** While an axis is homed, its hint follows its count.
- **Kept after a drop.** When the reference drops, the hint is kept: by a fault, a COM:STOP, a torque drop, a drive
  alarm or power loss, or a NEEDS_HOME.
- **Rest save.** The hint is saved to NVS when the arms come to rest outside a run.
  - Rest means the phase is OFF, FAULT or HELD, every count and target has been still for 1 s, and the step engine is
    stopped.
  - Saves are at least 10 s apart, and happen only if some hint moved by more than 1 deg or changed state.
- **Motion marker.** Before the step engine starts from a saved rest (an arm, or the start of a seek), the board
  writes `hn_mv = 1` once. The next rest save clears it.

`COM:HINT?` reports, per axis, the class, `e` (counts from the edge), `h` (counts from home) and the Hall bit. It also
reports the store state, the write counters, the plan of the last start, the last refusal, and the torque-off dwell.

| Class | Meaning | Used for the direction |
|---|---|---|
| RAM | Taken this boot; no drive power or alarm event since. | yes |
| POWER | Taken this boot; a drive power or alarm event since, so a loaded arm may have fallen. | yes |
| NVS | Loaded at boot from a whole rest save, and nothing moved after it. | yes |
| STALE | Loaded at boot, but the marker says the axes moved after the save. Either power was lost in motion, or the save was cut short. | no (shown only) |
| NONE | No hint, or a board without the keys. | n/a |

NVS keys: `hn_m` (valid mask, Hall bits, gear, format), `hn_mv` and `hn_e0` to `hn_e5`. These are new keys; no
existing key or format changed. A board without them has no hint.

## Decision table: sensor state × hint × confirmation → action and bound

Margins at gear 1: margin = 10 deg (13888 counts), tol = 1 deg, re-find = 6 deg.

- `eu` is the hint's distance above the fine edge, in up counts.
- `hu` is the hint's distance above home.

| Sensor at start | Owner flag | Hint | Action (plan letter) | Bounds |
|---|---|---|---|---|
| any | DOWN | any | Down first, as in build 37 (`D`). | Down: max steps. Up: after the magnet pass, at most 6 deg above where the sensor closed again (`REFIND_LOST`). |
| OPEN | none / BELOW | none, stale or usable with `eu >= -tol` | Down through the magnet, clear out by 3 deg, then re-find the edge going up (`M`). This replaces START_OPEN. | Down: max steps, or `max(eu,0) + margin` with a hint (`HINT_BOUND`). Up: the re-find window. |
| OPEN | any but DOWN | usable, `eu < -tol` | **Refused** `HINT_BELOW_BUT_OPEN`. No motion. | n/a |
| CLOSED | BELOW | ignored | Up, as in builds 37-41 (`B`). | Up: max steps (110 deg on the rig). This rests on the owner's assertion. |
| CLOSED | none | usable, Hall CLOSED when taken, `eu <= tol` | Up (`U`). | Up: `max(-eu, -hu, 0) + margin` (`HINT_BOUND`). |
| CLOSED | none | usable, Hall CLOSED when taken, `eu > tol` | Down first (`A`). | Down: `eu + margin` (`HINT_BOUND`). Up: `max(0, margin - min(eu, hu))`, so it never rises above the start unless home needs it. |
| CLOSED | none | usable, Hall OPEN when taken | **Refused** `HINT_LEFT_MAGNET`. The arm moved; which way is unknown. | n/a |
| CLOSED | none | none | **Refused** `CLOSED_NO_HINT`. | n/a |
| CLOSED | none | STALE | **Refused** `CLOSED_HINT_STALE`. | n/a |
| CLOSED | none | taken at another gear | **Refused** `CLOSED_HINT_GEAR`. | n/a |

Further rules:

- If the sensor at the first seek tick differs from the state the plan was made on, the seek ends with no motion as
  a latched fault, `SEEK_START_CHANGED`.
- `COM:SEEK6` plans every axis of the mask. If any axis is refused, the whole run is refused. The board prints
  `SEEK6:REFUSED reason=<first> axis=<n>` and then `SEEK6:GUARD refused=0x.. hall=0x..`.
- `COM:SEEK` prints `SEEK:REFUSED reason=..` and then `SEEK:GUARD axis=n hall=0x.. hint=<class>`.
- Every stop path and bound of builds 37-41 stays: E-stop, field, alarm, torque, timeout, follow, pad checks, and the
  hard bound behind the Seeker. The hard bound is now the plan's up/down bound. A failed seek still never reverses on
  its own beyond the designed stages.

Grammar:

- `COM:SEEK ... [FAR] [DOWN] [BELOW]`. DOWN and BELOW together are malformed.
- `COM:SEEK6 ... [FAR] [DOWN [m]] [BELOW [m]]`. BELOW alone means the mask minus the down mask. The two masks must not
  overlap.

## Stated bound (proven in the host tests and the plant)

For every start the board makes without the owner's BELOW or DOWN, and when the hint is not wrong upward:

    peak height above home <= max(start height above home, 0) + max(0, -offset) + margin + tol

At gear 1 this is 15277 counts, or about 11 deg, plus 3.93 deg for M2. An arm that the hint or the sensor places above
the edge never rises above its start; the only exception is a final move up to a home that lies above it. A hint that
is wrong upward (the arm was lifted while the board could not see it) is bounded in upward travel instead:
`hinted distance below edge/home + margin`.

BELOW and DOWN are the owner's assertions. With BELOW, the arm may travel up to the stored max steps, as in builds
37-41.

## Tests

- `controller/tests/test_r14_homing42.cpp`, ctest `commission_homing42`. Covers every row, per axis M0 to M5 with the
  rig offsets and magnets 4 and 12 deg wide, and six at once with mixed masks. Also covers the store: rest save, marker,
  rate limit, a cut at each write, bad values, reboot, and stale. Builds 37-41 behave unchanged when the guard is off.
- Plant scenarios `hint42_noh`, `hint42_magnet`, `hint42_above`, `hint42_reboot`, `hint42_moving`, `hint42_fell`,
  `hint42_left`, `hint42_mixed` and `hint42_torque`, run through `main/R14Commission.cpp` and the step engine.
  - The plant cannot boot twice in one process, because its counters can only be made once. `hint42_reboot` and
    `hint42_moving` therefore boot a fresh process seeded with the store. `hint42_above` checks key by key that the
    board itself writes that store at a pause.
  - The existing seek scenarios of builds 37-41 send BELOW (`auto_below`), because their arms start fallen.
    `seek_refusals` and `seek6_start_open` now expect the magnet path instead of START_OPEN.

## Flash writes

- During a run, while the engine streams or holds: **none**. The store refuses writes while the step engine runs.
- Per run: 1 marker write when the run starts, plus at most 9 writes at the next rest.
- Worst case, with starts and stops every 10 s: 360 saves an hour, at most 10 writes each (3600 NVS entries an hour).
  The nvs partition is 24 kB (6 pages of 126 entries), so that wears it at roughly 5 page erases a page an hour, about
  20000 hours to a 100k-cycle flash rating. These are estimates; the nvs library's own overhead is not counted.

## Doubts

1. **A stale "above" hint on a loaded arm.** If drive power went off after a high pause, a loaded arm falls but keeps
   an "above" hint (class POWER, or NVS after a reboot). The first seek then goes DOWN from the fallen position, by up
   to hint + 10 deg (at most about 70 deg past the bottom), before it faults with `SEEK_HINT_BOUND`. The owner's BELOW,
   or the app's loaded-rig rule, avoids this. Whether driving a fallen loaded arm further down is mechanically safe on
   the rig is not verified.
2. **The magnet zone width is unknown.**
   - A CLOSED arm at the edge counts as below it (tol 1 deg).
   - Without a hint, an OPEN start (or a dead or unplugged sensor, which also reads OPEN) goes down by up to max steps.
     This is the same as build 37's explicit DOWN.
   - With M0 at +5 deg and M4 at +3 deg, whether home reads OPEN depends on the width. The hint stores the Hall bit at
     the time it was taken, so the contradiction check does not rely on the width.
3. **No save during a game pause.** A game-data HOLD inside a run cannot be saved, because the store refuses flash
   writes while the engine runs. A PCB power loss during an in-run pause leaves the hint STALE, which is refused
   without confirmation. Pauses that end the run (COM:STOP → HELD, park, fault) are saved after 1 s still, but no
   sooner than 10 s after the previous save.
4. **The hint near a hard stop.** When a hard stop or fault drops the reference, the hint is the count from the pass
   before. It is off by at most one pass of motion, plus the stop uncertainty `unc`, which is not added to the hint.
