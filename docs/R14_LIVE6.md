# R14 output, six-axis LIVE mode (`live6`)

Board: R14 firmware build 28 or build 29 (build 28 + the 26d COM:TILT + LIVE limit up to 41,000 with the run's own pose
window `win`); later builds as listed below.

Chain: game (Assetto Corsa) -> plugin -> stream thread -> `R14Link` (own 1 ms thread) -> the board's USB serial port -> the board's cue stage (+ COM:TILT)
-> pose stage (mask 63) -> IK of all six legs -> `LiveGen6` on engine 1 (up to 500k pps per lane) -> six motors.
The app sends `COM:RAW` frames as in the motor-0 mode; it never computes a motor target.

## Sequence (read from the build 28 and build 29 firmware sources)

| step | app sends | board answers | app requires |
|---|---|---|---|
| open | `COM:BUILD?`, `COM:STATUS`, `COM:AXES?`, `COM:TILT?` | `BUILD:`, `COM:state=`, `AXES:`, `TILT:` (29) or `COM:ERR` (28) | build in `expect_build` (default {26, 28, 29}) |
| arm | [`COM:PADSEL 1|3`], `MCA:preset:`, `COM:CUE`, `COM:TUNE`, [`COM:TILT ..|OFF`], `COM:ARM token` | `PADSEL:set=`, accepts, state 4 | a LIVE6 build (28/29), state 0, ref 1, token, mask 63, all six pos/tgt 0, limit and window within the build, tilt level > 0 only with a `TILT:` answer |
| start | `COM:STREAM LIVE token arm 1 limit vmax w20 acc w100 stale max_s 63 div_max [0 win]` (win: build 29) | `COM:ACCEPT kind=23` or `STREAM:REFUSED reason=..` | |
| run | `COM:RAW` per sample, `COM:KEEP` every 100 ms without one, `COM:STATUS` / `COM:LIVE?` in turn at 4 Hz | | stale 100 ms: KEEP only; silent 1.5 s, gate, run time: ordered end |
| end | `COM:STREAM STOP token arm` (or the board ends: HOST_SILENT, CUE_CLIP, LIVE_DIVERGENCE, ...) | `STREAM:END`, `STREAM:END6` | booked == pin on every counted lane (END6), then state 0 `STREAM_DONE_DISARMED_REFERENCE_KEPT`; then `COM:LIVE6?` and `COM:AXES?` once |

## Control API additions

- `r14_open`: `live6` true, `div_max` (1..21000, default 2000), `padsel` (0, 1, 3), `padsel_alternate` (1 <-> 3 after every run),
  `window_cap` (default 10500), `live_win` (build 29: the run's pose window 1..limit; 0 = the COM:TUNE window <= 10500), `tilt_level` (0 off .. `tilt_levels`), the full tilt profile `tilt_k_surge` `tilt_k_sway`
  `tilt_lp_mhz` `tilt_rate_mdps` `tilt_max_mdeg` `tilt_hp_mhz` `tilt_fs` [3] `tilt_levels` (defaults 70 70 500 3000 4000 0
  [1000 1500 1500] 4: the recommended tilt mix). The setup holds exactly one preset, COM:CUE and COM:TUNE and no COM:TILT.
- `r14_tilt` `{level}`: the operator's tilt step for the next arm (between runs only). Level L sends k = round(k_full * L / levels).
- `r14_status`: `live6`, `board_build`, `tilt_on_board`, `tilt_level`, `tilt_line`, `window_max`, `limit_max`, `padsel_set`,
  `padsel_next`, `counted`, `end6_exact`, `booked6`/`pin6`/`diff6` (null = lane not counted), `board_end`, `end_reason`, `refused`,
  `last_end6`, `last_live6*`.

## Tests

`stewart-r14-live6-tests` (ctest `r14_live6_unit`): framing bytes, the live6 verb guard, END6 parse and judgement, bounds,
the simulated board (builds 26/28/29, PADSEL alternation, tilt per level, polls <= 4 Hz), a strict fake board (the exact COM:RAW
byte stream of a fixed sequence, the lease, a refusal, the board's own CUE_CLIP end, a lost ARM reply, stale data, the gate).

## Builds 30 and 31: the drive gear and the arm travel limit

Design rule: the gear and the travel limit are board settings, set over the link from the app, like the other settings.
Read from the build 31 firmware sources:

- Before every arm the link reads `COM:GEAR?` (build 30+) and `COM:LIMIT?` (build 31+); READY waits for both.
  A run is bounded by the board's own figures: limit and win <= `live_max` (the travel limit at the gear: 41666 at
  gear 2, 83333 at gear 1 for 60 degrees), divergence <= the board's `div_max`. A `GEAR?`/`LIMIT?` pair that does
  not fit leaves no run of any size. Builds 28/29 keep their own caps (29000 / 41000, app bound 39666).
- An arm is refused unless the board says `arm_ok=1` (gear 1 needs `COM:GEAR CONFIRM 1` this boot), and, with
  `expect_gear` 1|2 in `r14_open`, unless the board is at that gear.
- Control API: `r14_gear {"gear": 1|2, "confirm": false|true}` sends `COM:GEAR n` (stored on the board, clears the
  confirmation) or `COM:GEAR CONFIRM n`; `r14_limit {"deg": 1..60}` sends `COM:LIMIT <deg>` (3 decimals). Between
  runs only (READY or ENDED); the board itself takes them only disarmed with every count 0. Afterwards the link reads
  both again before the next arm. `r14_status` reports gear, gear_confirmed, gear_arm_ok, gear_why, ppd_milli,
  live_max, limit_md / limit_deg / limit_counts, `owner_max` (the app's own static bound), div_cap and the last GEAR:/LIMIT: lines.
- UI: the "R14 Board" window (while the R14 output is open, board build 30+) shows the same and has the two controls.
- `r14_open` with `live6` defaults `expect_build` to 26, 28, 29, 30, 31. The motor-0 LIVE mode takes `expect_build`
  31 and is bounded the same way (limit <= the board's live_max).
