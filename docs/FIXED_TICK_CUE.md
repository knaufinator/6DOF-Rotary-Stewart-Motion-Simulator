# Fixed-tick motion cue (build 44)

Design rules: the motion cue runs on the board's own clock at a fixed 500 Hz tick (250 Hz selectable), whatever rate the game
delivers (50 to 1000 samples a second); the pose stage runs on its own 250 Hz timer, not 1000 Hz. Every sample a game provides
is forwarded (for iRacing all 360 samples a second of its `_ST` motion channels); the board ticks a little faster than the game
can provide. Gravity is removed exactly on banked tracks (see [IRACING.md](IRACING.md)). The cue-step cost was measured on a
spare board without motion before the design was built.

Design source: an offline cue-rate study (variant B) and design review notes C1, C3, C4, C5 (referred to below).

Status: built and tested on simulated boards and on a spare R14 board (dry, no motion). Not yet run on the motion rig.

## 1. What changed

| Part | Per frame (builds 41 / 43, unchanged) | Fixed tick (build 44, new) |
|---|---|---|
| Selected by | `COM:CUEMODE FRAME` (boot default) | `COM:CUEMODE TICK 500` (or `250`), disarmed only, part of the profile digest |
| Frames | `COM:RAW token arm 10 n s0..s5 tag` every 10 ms | `COM:RAWT token arm dt_us n s0..s5 tag`, every new sample, 50..1000 per second (`dt_us` 1000..20000) |
| Rate rule | interval x hz == 1000 (100 Hz from the app) | none: the board steps on its own clock |
| Cue step | one `CueStage::feed` per frame, coefficients for `hz`, frame index time base, `kSkipMax` = 10 indices | one step per tick of the board clock (esp_timer, task `r14cue`, core 1, priority 4), coefficients for `tick_hz`, each tick on the newest sample whose arrival is at or before the tick (zero-order hold; catch-up ticks each take their own) |
| Gaps | index gap > `kSkipMax` or arrival gap > `gap_ms` primes the cue | arrival gap > `gap_ms` only (no frame count) |
| Pose stage | task woken by the 500 us track tick, evaluates every `div` wakes (about 209 Hz measured), priority 3 | its own 4 ms esp_timer, evaluates at every wake: 250 Hz; `div` forced 8, interpolation forced off (study variant B); priority 5 during the run (above the cue task) |
| Pose input | seq / t0 per forwarded frame | seq / t0 change only when a tick took a NEW real sample (C1): hold, gap and rejoin judge real samples on board time |
| Hold / ramp-in | build 41: data gap > gap_ms -> HOLD (eng 5), no time limit; 3 good packets -> ramp-in over in_ms | identical (the same PoseStage code) |
| Intake | console -> request queue -> poll task R14IO -> cue job | the run's first frame as per frame; every further frame straight from the console into the tick ring (same token / arm / tag / index checks); console priority 4 during the run |
| Index rule | DUP: index not advancing inside gap_ms | the same rule on `n` of COM:RAWT; after a longer silence any index starts again (C3) |
| Profile digest | format 1 text (`P1 ...`), build 43 digests unchanged (AC afda4597) | format 2 text: `P2 ...` + ` m=1,<tick_hz>` (AC tick 500: b55d1416) |
| Capability | `COM:BUILD? ... profile=1` | `... profile=1 fixtick=1`; `COM:TICK?` (two lines, TICK: and TICKP:) |

Both modes (build 44b, the whole image): COM:RAW / COM:RAWT are parsed first by a fast path (same bounds and replies), the
console reads the USB driver ring directly (512 bytes, one-tick wait; RX ring 16 kB, request queue 24), and the R14 image has a
**32 kB instruction cache** (`sdkconfig.defaults.r14opt`; was 16 kB). COM:RTS is a diagnostic (below).

Board files: `include/R14FixTick.h` (new: Ring, Ticker, the rules above; pure logic, host-tested, byte-copied into the app),
`include/R14CueStage.h` (CueTune::mode / tick_hz, `CueGlide::lp_ppm` for 250 / 500), `include/R14Profile.h` + `R14ProfileBoard.h`
(format 2), `main/R14Commission.cpp` (COM:CUEMODE, COM:RAWT, COM:TICK?, the cue task, the two timers, pose pacing, the direct
intake, priorities), `main/CobsTransport.cpp` (driver read, console counters), `include/R14CueBench.h` + `main/R14CueBench.cpp`
(COM:CUEBENCH, COM:CPU, COM:RTS), `sdkconfig.defaults.r14opt` (instruction cache).

## 2. Mode table (what the link does)

| Board says | Profile per frame | Profile fixed tick |
|---|---|---|
| no `profile=1` (build <= 41) | as before build 43 (untagged COM:RAW, the open's setup) | refused `ARM_REFUSED_PROFILE_NEEDS_FIXTICK`, nothing sent |
| `profile=1`, no `fixtick=1` (build 43) | exactly build 43 (no COM:CUEMODE line) | refused `ARM_REFUSED_PROFILE_NEEDS_FIXTICK` |
| `profile=1 fixtick=1` (build 44) | build 43 + `COM:CUEMODE FRAME` before the bind; COM:RAW every 10 ms | `COM:CUEMODE TICK n` before the bind; COM:RAWT per new sample |

Fixed tick: the link sends EVERY new sample of the bound game, oldest first, each as its own COM:RAWT with `dt_us` from the
source clock. A token bucket keeps the average at most `send_cap` a second (profile, default 500, 50..1000) and lets up to 8 go
at once; above the cap the oldest waiting sample is dropped (`tick_capped`). `tick_in` (samples taken) and `tick_order_err`
(must stay 0) are reported in `r14_status` / `profile_state`.

The plugin follows the profile's mode (set at activation and at every profile change):

| Game | Per frame | Fixed tick |
|---|---|---|
| Assetto Corsa (AC Raw) | `raw_emit` 0: one sample per 10 ms frame | `raw_emit` 1: every physics packet, about 333/s |
| iRacing | `rate_mode` 0 (60 Hz rows) or 1 (10 ms grid); never 2 | `rate_mode` 2: every 360 Hz `_ST` sub-sample (below) |

The shipped profiles stay per frame; a game is switched to fixed tick in the Game Profile window (or `profile_set
{"cue_mode":"fixed_tick"}`).

### iRacing at 360 a second

iRacing writes its map 60 times a second; the accelerations and the three rates also come as `*_ST` float[6] arrays (360 Hz).
Rate mode 2 hands on every sub-sample of every row, oldest element first, each at its own source time
`row - (5 - j) x 2778 us`. Roll and Pitch exist only at 60 Hz: each sub-sample takes them **interpolated** linearly between the
previous row and this row at its own instant (the newest sub-sample is the row's instant, so nothing is extrapolated and no
latency is added; held at the row's value only for the first row after a break). Why not held: a held angle is a 60 Hz staircase
that the 500 Hz cue would pass on (the study's 20 Hz line); interpolation errs by at most alpha h^2/8 (0.17 mrad at 5 rad/s^2)
against omega h for holding (8 mrad at 0.5 rad/s). A tick skip loses that row's six (counted `st_lost`). The link sends the six
together (token bucket) as six COM:RAWT, in order. On the board the cue steps on the newest sample at each 2 ms tick: of a burst
of six that arrives within about a millisecond, the board's ZOH uses the newest at each tick and counts the rest as
overwritten (`over`). Measured over a 20 s burst run at 360/s: 2096 of 7200 used (29 %), 5099 superseded. Giving each of the six
its own tick would need a play-out delay of about one row (17 ms) on the board: not built (section 8).
The order inside the `_ST` arrays (element 0 = oldest) is an assumption until verified against the real game
([IRACING.md](IRACING.md), Unverified 3).

## 3. Timing budget (measured on a spare R14, ESP32-S3 at 240 MHz)

**Step 1: compute cost** (build 43 + `COM:CUEBENCH` / `COM:CPU`; AC profile with tilt on; 2000 calls each, cycle counts;
compute alone, no stream engine):

| Work | min | p50 | mean | p99 | max |
|---|---|---|---|---|---|
| cue step at 500 Hz coefficients (interrupts of core 1 masked) | 15.6 us | 15.6 us | 17.8 us | 59.8 us | 158 us |
| cue step at 500 Hz, in a priority 4 task | 15.6 us | 15.6 us | 17.9 us | 51.7 us | 275 us |
| cue step at 100 / 250 / 1000 Hz | 15.6 us | 15.6 us | 17.8-18.1 us | 47-63 us | 160-397 us |
| pose evaluation + IK of six arms | 79.8 us | 84.6 us | 113 us | 332 us | 673 us |
| IK of six arms alone | 70.3 us | 70.4 us | 82 us | 193 us | 381 us |

Rate does not change the cost (same filters, other coefficients): 500 Hz cue + 250 Hz pose = 3.7 % of a core in arithmetic.

**The limit was frame intake, not arithmetic.** In the first build 44 image, above about 80 frames/s the USB console ring
overflowed (`COM:LINK? rxdrop / rxbad`), core 0 sat at 99-100 % and the pose stage lost 4 ms evaluations. Three alternative
timer structures (one esp_timer with ISR dispatch; one task-dispatched timer with the pose task woken by the cue task; the cue
task pacing itself with vTaskDelayUntil) did not change this and were reverted. The first design (two task-dispatched
esp_timers) had the best pose timing and is the final one.

**Where the time went** (FreeRTOS run-time stats, `COM:RTS`, per mille of one core over 12 s): a COM:RAW / COM:RAWT cost about
1-1.5 ms of console CPU and the same again in the poll task R14IO, on a core 0 that the stream engine's 4 kHz service (in the
esp_timer task) held at 35-55 %; at priority 2 the console starved; at 6 the poll task starved. Every task running from flash ran
5-10x slower in a run than on the bench because both cores share a 16 kB instruction cache. Fixes, each measured:

| Run (dry six-axis LIVE, 12 s; frames lost = sent - taken by the board) | A: first build 44 | B: + fast parse, driver read, direct intake, console prio 4 | C: + pose prio 5 | D: + 32 kB instruction cache |
|---|---|---|---|---|
| no frames: core 0 / core 1 busy | 60 % / 28 % | 55 % / 27 % | 61 % / 29 % | 35 % / 19 % |
| TICK 500, 333/s | 2137 of 3996 lost | 0 lost | 0 lost | 0 lost |
| TICK 500, 360/s in bursts of 6 | (not run) | 0 lost | 0 lost | 0 lost |
| TICK 500, 500/s | (not run) | 1076 of 6000 lost | 0 lost | 0 lost |
| TICK 500, 1000/s | 10326 of 12000 lost | 6344 of 12000 lost | 2465 of 12000 lost | 0 lost (core 0 77 %, core 1 45 %) |
| per frame, 333/s (not a used mode: per frame is 100/s) | 2208 of 3996 lost | 208 lost | 697 lost | 0 lost |
| pose stage at 333/s | (intake 84/s) | 228 Hz, 236 evaluations lost | 250.00 Hz, 0 lost | 250.00 Hz, 0 lost |

Per task at 1000 frames/s with the 32 kB cache (per mille): core 0 esp_timer (engine service, track and the two tick timers)
354, R14IO 245, console 134, r14m0 26, idle 231; core 1 engine renderer 198, pose 134, cue 81, GPIOLoop 34, idle 551.

**The final image** (`COM:TICK?` and `COM:CPU` over 20 s runs, dry six-axis TICK 500):

| Input (20 s each) | frames sent / taken | ticks | late ticks | tick lag mean / max | overruns | samples used / superseded | pose rate / longest interval / lost | cue task wall per tick mean / max | core 0 / core 1 busy |
|---|---|---|---|---|---|---|---|---|---|
| 60/s | 1200 / 1200 | 10200 | 42 % | 1.31 / 2.89 ms | 0 | 1200 / 0 | 250.000 Hz / 4.07 ms / 0 | 123 us / 0.86 ms | 53 % / 37 % |
| 100/s | 2000 / 2000 | 10198 | 40 % | 1.29 / 2.78 ms | 0 | 2000 / 0 | 250.000 Hz / 4.03 ms / 0 | 124 us / 0.96 ms | 55 % / 38 % |
| 333/s (AC raw) | 6660 / 6660 | 10199 | 16 % | 0.71 / 2.92 ms | 0 | 6659 / 1 | 249.999 Hz / 4.05 ms / 0 | 147 us / 1.06 ms | 58 % / 43 % |
| 360/s even | 7200 / 7200 | 10198 | 49 % | 1.65 / 2.89 ms | 0 | 7180 / 20 | 250.000 Hz / 4.03 ms / 0 | 100 us / 1.14 ms | 60 % / 41 % |
| 360/s in bursts of 6 every 1/60 s (iRacing) | 7200 / 7200 | 10197 | 50 % | 1.47 / 2.84 ms | 0 | 2096 / 5099 | 249.999 Hz / 4.03 ms / 0 | 121 us / 0.95 ms | 55 % / 38 % |
| 500/s | 10000 / 10000 | 10199 | 50 % | 1.67 / 2.86 ms | 0 | 9986 / 13 | 250.000 Hz / 4.04 ms / 0 | 92 us / 1.02 ms | 61 % / 42 % |
| 750/s | 15000 / 15000 | 10197 | 11 % | 1.76 / 2.03 ms | 0 | 9924 / 5073 | 250.000 Hz / 4.05 ms / 0 | 389 us / 1.04 ms | 60 % / 40 % |
| 1000/s | 20000 / 20000 | 10197 | 50 % | 1.54 / 3.12 ms | 0 | 9979 / 10021 | 250.000 Hz / 4.08 ms / 0 | 106 us / 1.01 ms | 63 % / 40 % |

No frame was lost (COM:TICK? frames_rx = sent; `COM:LINK?` rxdrop 0, rxbad 0) and no HOLD happened while frames flowed
(`COM:POSE?` asked 0.5 s before each run's end: gaps 0, eng 2). Busy = idle-hook meter (`COM:CPU`), whole run.

- Tick jitter: a tick runs on average 0.7-1.8 ms after its slot, at most 3.1 ms (lag_max); "late" counts ticks that ran one
  period (2 ms) or more after their slot: 11-50 %. Overruns (more than 25 due at once): 0. Because a late tick still takes
  the sample of its own slot (C4), lateness delays the cue output by that much but does not change what it computes.
- Cue task wall time per tick: 92-147 us mean (389 us in the 750/s run), max 0.86-1.14 ms (preemption by the engine's renderer
  at priority 23 included); compute 18 us (step 1).
- Pose stage: 249.999-250.000 Hz, longest interval 4.03-4.08 ms, no 4 ms evaluation lost at any rate.
- Budget at 500 Hz: core 0 53-63 % busy and core 1 37-43 % at 60..1000 frames/s; headroom 37-47 % and 57-63 %. 250 Hz stays
  selectable (`COM:CUEMODE TICK 250`; 1000/s at tick 250 measured: all frames taken, pose 250 Hz).
- Cue bench on the final image (32 kB cache): cue step at 500 Hz 11.4 us p50, 11.5 us mean, 15.5 us p99, 35 us max (16 kB
  cache: 32-60 us p99, up to 213 us); pose + IK 81 us p50, 84 us mean, 104 us p99 (was 332 us p99).

## 4. Bounds that were per frame and are now per time

Every motion bound downstream of the cue is unchanged and was already per time: the soft limit and the pose bounds (per pose),
the window and IK clamps (per evaluation, now every 4 ms instead of about every 4.8 ms), the LIVE6 lanes (vmax, w20, acc, w100 per
block of 500 us), the divergence ceiling (per block), E-stop, alarms, needs-home, COM:STOP. What was counted in frames:

| Bound | Per frame (build 43) | Fixed tick (build 44) | Conversion / note |
|---|---|---|---|
| Frame index skip (`kSkipMax`) | more than 10 indices skipped primes the cue (100 ms at 100 Hz) | gone | in the cue-rate study, at 200 Hz it turned late frames into holds (11 holds for 5 freezes); replaced by the arrival gap below |
| Stream gap (cue prime + pose stage stale) | arrival gap > `gap_ms` (100 ms) | the same, arrival time on the board clock | already per time |
| Duplicate index | index not advancing inside `gap_ms` | the same rule on COM:RAWT `n` (poll task) | per time; after a longer silence a restarted source is taken (C3) |
| Pose jump limit (`jump_lin` / `jump_ang`, COM:TUNE) | per forwarded frame: 10 ms apart at 100 Hz | per new real sample: 1 to 20 ms apart | NOT converted: the same mm / rad per sample. At 333 frames/s the allowed change per second is 3.3x the 100 Hz one, at 1000/s 10x. The shipped AC values (50 mm, 0.5 rad per sample) are the maximum the board takes; the lanes' rate bounds are the binding limit either way. Open point (review C2). |
| Rejoin after a hold | 3 good frames in a row (30 ms at 100 Hz) | 3 good real samples (3 ms at 1000/s, 9 ms at 333/s, 50 ms at 60/s) | kept as the spec says (build 41 semantics exactly); review C2 proposed "30 ms of good samples": open point |
| Live glide of COM:CUELIVE | per frame at hz | per tick at tick_hz | converted: `CueGlide` per second -> per tick (`lp_ppm` 2776 / 1387 ppm at 250 / 500 Hz) |
| Cue filters | coefficients for hz | coefficients for tick_hz | corners in Hz unchanged (section 6: within 0.11 % / 0.09 deg of the analog design at 250 / 500 Hz) |
| Input rate | interval x hz == 1000 (100 Hz from the app) | dt_us 1000..20000 (1000..50 frames/s) per frame | the board's clock decides the steps |
| Catch-up | none (one step per frame) | at most 25 ticks per wake (50 ms at 500 Hz); more are skipped and counted (`overruns`) | the grid is kept; skipped ticks are time the filters do not see (never reached in any test) |

## 5. Compatibility

- A build 43 or older board never receives COM:CUEMODE, COM:RAWT or COM:TICK?.
- Per-frame mode on a build 44 board computes exactly what build 43 computes: the build 41 regression vector
  (`cue_regress41.inc`) passes, every build 43 plant scenario passes, and the build 43 dry spare-board checks pass on the final
  image. What build 44b changed for per frame too: the console fast path and driver read, the 32 kB instruction cache
  (timing only: per frame at 333/s now loses no frame where build 43's image lost 17-55 %).
- Profile files: version 1 (build 43) loads as per frame with its digest unchanged; the store rewrites it as version 2 at once and
  keeps the old file as `<key>.json.v1`.

## 6. Tests

Firmware host tests:
- `commission_fixtick_unit` (43 checks): the response of the cue at tick 250 / 500 against the analog design
  (HP2 x LP2 x gain of the moderate preset, heave and roll, 0.3-8 Hz, normalised at 1.5 Hz): within 0.11 % and 0.09 deg (gate
  0.5 % / 0.5 deg); per frame at 100 Hz for comparison: 0.71 % / 0.53 deg. Input at 60 / 100 / 333 / 1000 frames/s into tick 500:
  the response differs from the input at 500/s by the input's own sample-and-hold only (rest <= 0.05 % / 0.003 deg). Catch-up
  (each late tick takes the sample of its own time), overrun (60 due -> 25 run, 35 skipped, grid kept). The study's PC event
  model over 300 s (5 freezes 154-218 ms, 67 late windows 20-50 ms): at 100 / 200 / 333 / 1000 frames/s and tick 500 / 250
  exactly 5 holds and 5 ramp-ins; at 60/s 6, because two adjacent late windows make one real arrival gap of more than 100 ms
  there (the check is holds = real gaps > gap_ms); per frame at 200/s for comparison: 11. Random thinning of 30 / 60 % of the
  frames: no hold. A dead source: HOLD 103 ms after the last real arrival while the ticks keep stepping (C1).
- `commission_profile_unit`: the format 2 vectors (`ac_tick500` b55d1416, `ac_tick250` 9454496a, `iracing_tick500` d628b9dd), the
  five build 43 vectors unchanged, every field flips the digest, the board's readback carries the mode, tick 250/500 only.
- Plant scenarios (the unchanged R14Commission.cpp): `fixtick_mode` (grammar, disarmed only, digested, a bound TICK run, the
  cued engine-0 arm refuses COM:RAW in TICK), `fixtick_rates` (60 / 100 / 333 / 1000 frames/s at tick 500 and 333/s at 250:
  every frame taken, 90 % or more by the direct intake, console priority 4 during the run and 2 after, 1509 ticks in 3 s, 0 late,
  pose 250.000 Hz, used + superseded = received), `fixtick_gap` (a 200 ms pause -> one HOLD with the targets still and one
  ramp-in; 50 / 80 ms pauses none; at 333, 1000, 60/s), `fixtick_compat` (FRAME runs take COM:RAW only and start nothing of the
  tick; TICK runs take COM:RAWT only, dt bounds, the index rule), `fixtick_dry` (the spare board's dry path).
- Per-frame regression: the build 41 regression vector passes (CueStage unchanged); every build 43 profile scenario passes.
- The full host suite passes (the plant scenario matrix and plant_timing excluded as in earlier builds).
- Cross-check against the cue-rate study: build 44's `R14FixTick.h` on the study's simulated AC lap, analysed by the study's own
  analysis script (simulation):

| Input | build 44, pose on its 4 ms timer: motor lag / drive lag / motor 20 Hz line | build 44 with the study's pose-task model | study row B500 | equal? |
|---|---|---|---|---|
| 60/s | 12.76 / 12.68 ms / 0.0063 deg | 15.46 / 14.77 ms / 0.0092 deg | B500_in60: 15.46 / 14.77 / 0.0092 | yes |
| 100/s | 9.48 / 9.23 ms / 0.0065 deg | 11.83 / 11.33 ms / 0.0095 deg | B500_in100: 11.83 / 11.33 / 0.0095 (and B500_in100_f250 = the first column exactly) | yes |
| 333/s | 4.79 / 4.39 ms / 0.0067 deg | 7.29 / 6.48 ms / 0.0095 deg | B500_in333: 7.29 / 6.48 / 0.0095 | yes |

  The per-frame path (study variant A, 100 Hz) has 17.6 ms motor lag. The 4 ms pose timer of build 44 takes another 2.4-2.7 ms
  off the study's B500 rows and lowers the 20 Hz line from 0.0092-0.0095 to 0.0063-0.0067 deg at the motor.

App tests (all app ctest targets pass):
- `game_profile_unit`: the vectors through the app's copies, refusals, JSON version 2 and the version 1 migration, the simulated
  build 44 board (AC at 333/s: 503 COM:RAWT, all cued, dt 3003-3004 us; iRacing rows at 60/s; 1000/s with cap 500: 507/s sent,
  744 oldest dropped), iRacing at 360/s in bursts (726 sub-samples taken, 726 COM:RAWT, n without gaps, dt 2777/2778 on all 725,
  all cued), per frame on a build 44 board and on build 43 / older boards, and the wizard replay against the firmware's own
  Ticker (1500 ticks each over 3 s of 333/s frames: replay = board).
- `game_profile_unit` `fixtick_iracing360`: the simulated build 44 board and an iRacing fixed-tick profile fed six sub-samples at
  once every 1/60 s for 2 s: every sub-sample taken is sent as its own COM:RAWT (tick_in = COM:RAWT count), n 1, 2, 3 ... with no
  gap, dt_us 2777/2778 on every frame, tagged 2, every one cued by the simulated board, tick_capped 0, tick_order_err 0.
- `iracing_plugin_fake` (fake iRacing memory map): gravity removal (a car at rest on a 31 degree bank, a 10 degree slope and
  both together reads 0 in all three channels with the default full removal; the vertical-only mode keeps surge sin p and sway
  -cos p sin r with heave 0; the fixed 1 g mode shows its heave error -(1 - cos r cos p), -0.143 g on the 31 degree bank; the
  parameter's default is 1 with three choices) and rate mode 2 (60 rows -> 360 samples, element 0..5 of every row in order,
  none lost or reordered, source times 2777/2778 us apart, seq +1, values from the right sub-sample, Roll and Pitch
  interpolated between rows and held at the first; a skipped tick counts 6 sub-samples lost and the next row is whole).
  With real fixtures (a dump of the live map and a real .ibt): 305 checks, 0 failed.

## 7. Spare-board checks (dry, no motion)

All on a spare R14 board: dry six-axis LIVE runs with no field, no reference, no drive and nothing on the pins. On the final
image every check passed:
- The build 43 per-frame checks unchanged (with the app's per-frame profiles, a reset, the after-reset check).
- `COM:BUILD? ... profile=1 fixtick=1`; COM:CUEMODE grammar; FRAME = afda4597 and TICK 500 = b55d1416 on the board, equal to the
  app's vectors; the canonical text ends ` m=1,500`.
- Rates 60, 100, 333, 360 (even), 360 (iRacing bursts of 6), 500, 750, 1000 frames/s, 20 s each: every frame taken, ticks on the
  grid, pose 250 Hz with no evaluation lost, no HOLD while frames flow (table in section 3).
- A 200 ms sender pause at 360/s in bursts: exactly one HOLD and one ramp-in, back in RUN (`gaps=1 rejoins=1 eng=2`).
- Soak, 21 minutes at 360/s in iRacing bursts (back-to-back LIVE runs, because this image still ends a LIVE run at `max_s`
  240 s): 453600 frames sent, 453600 taken, 631188 ticks, 0 overruns, tick lag max 3.0 ms (mean 1.3-1.8 ms), 0 pose evaluations
  lost (249.999-250.000 Hz, longest interval 4.04-4.17 ms), no HOLD while frames flowed; core 0 54-55 %, core 1 35-38 % busy.

## 8. Open points

- iRacing's six sub-samples per row reach the board but its ZOH uses about one in three (the newest at each tick); a play-out
  delay of one row (about 17 ms) would let each take a tick. Not built: it costs latency, which the study shows matters more.
- Pose jump limits (`jump_lin` / `jump_ang`) are per sample, not per time (section 4): at 333-1000 samples/s they allow 3.3-10x
  the per-second change of 100 Hz. Rejoin after a hold is "3 good samples" (3 ms at 1000/s). Both kept as build 41 has them.
- A LIVE run still ends at `max_s` (240 s) on this image; a later build removes the limit (see
  [R14_FIRMWARE_BEHAVIOUR.md](R14_FIRMWARE_BEHAVIOUR.md)).
- The 32 kB instruction cache and the console changes affect per-frame runs' timing too; the motion rig has not run this image.
