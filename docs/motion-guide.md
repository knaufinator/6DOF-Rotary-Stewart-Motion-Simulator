<a id="top"></a>
# Motion guide: how the rig turns a game into motion

This guide explains what happens between a frame of game telemetry and the movement of the six arms. It covers what each setting in the tuning wizard does, and what you feel on the rig and why. The same text is built into the app: **Help > Motion guide**, and the **?** buttons on every wizard page open it at the matching section.

In short:
1. The game sends 100 frames a second. The app scales them and passes them to the board. The board's **cue stage** turns them into a seat pose: quick onsets that wash out, plus a slow **tilt** that lets gravity stand in for a sustained G.
2. The board's **pose stage** smooths that pose and eases it in and out. The **IK** turns it into six arm angles, and six **lanes** play them out at up to **500,000 pulses per second** per arm.
3. When the game asks for more than the arms can do, today each arm is held back on its own. The arms then disagree, and the seat briefly takes a pose nobody asked for. Past a limit the run ends (**divergence**).
4. The **pose governor** (firmware build 34, the "fall-off governor") makes that decision once for the whole seat instead. It does a portion of the move: heave is given up first, then surge and sway, and rotations last. It is **off by default**, and you turn it on in the wizard.
5. The **drive** adds about **40 ms** of lag on its own (a 15 ms S-curve plus about 26 ms of following). From game sample to seat it is about 85-95 ms in total.

Written 2026-11-23 for the app branch `app-tune-wizard` and firmware build 34 (t34 52b540a). The figures are in [`figs/`](figs/).

<a id="labels"></a>
## 1. Labels used in this guide

Every number carries one of these labels:

| Label | Meaning |
|---|---|
| **MEASURED** | Read on the rig or on a board: a camera, a board reply, a log. The source is named. |
| **SIMULATION** | A PC (or Voron) replay of the firmware's own code on recorded laps. That includes the wizard. |
| **READ-FROM-CODE** | Read from the source at the commit named. These are the defaults and the rules. |
| **REASONED** | A model or an argument, not measured end to end. |
| **OWNER-STATED** | Set or said by the owner and not read back from the device. This applies to the drive Pn values. |

Build 34 has been built, tested on the host and archived. As of this writing it has not been flashed to the rig. Its own spare-board gate had not reported (FIX34 section 7). So every governor number below is SIMULATION, except where it says it was measured on the spare board, which is a bare board with no motors.

<a id="chain"></a>
## 2. From game frame to arm, in one picture

![The chain from game frame to arm](figs/motion-chain.svg)

The rows of the figure, from top to bottom (READ-FROM-CODE):

| # | Where | What happens | How often |
|---|---|---|---|
| 1 | Game and plugin (PC) | Assetto Corsa shared memory → each channel is scaled to a percentage by its min/max | 100 Hz |
| 2 | App (PC) | the wizard's optional per-axis shaping → sign × gain → clamp to ±100 % → frame index → `COM:RAW` over USB | every frame |
| 3 | Cue stage (board) | washout, tilt coordination, overall gain, soft limit, % → mm and rad | one step per frame |
| 4 | Pose stage (board) | hold or interpolate, 40 Hz low-pass, engagement ease, stream checks | every 4 ms nominal |
| 5 | Pose governor (board, build 34) | does a portion of an over-limit pose; **off by default** | each pose evaluation |
| 6 | IK (board) | pose → six arm angles → pulses about home | each pose evaluation |
| 7 | Lanes (board) | per arm: 500k rate, window and accel rules, clamp, divergence check | every 0.5 ms |
| 8 | Drive and arm | gear 1:1, S-curve, position loop, speed cap, 50:1 gearbox | continuous |

There are three hard stops. When one fires, the run ends and all six arms ease home:
- **CUE_CLIP**: an arm reaches the IK's ±60 deg or passes the run window;
- **LIVE_DIVERGENCE**: the six arms disagree by more than the divergence ceiling;
- **drive alarm**: the following error passes Pn103.

### 2.1 Game and plugin

The Assetto Corsa plugin (`plugin_ac_raw.c`) hands the app one 10 ms frame at a time (100 Hz) and scales each channel to a signed percentage (READ-FROM-CODE, `plugin_ac_raw.c` defaults):

| Channel | Full scale |
|---|---|
| surge | −1.5 G (braking) to +1.0 G |
| sway | ±1.5 G |
| heave | ±1.0 G |
| roll, pitch | ±0.5 rad |
| yaw | rate, ±1.5 rad/s |

Past full scale the value is flat-topped at ±100 %. That is a source clip, and the wizard reports it as `SOURCE_CLIP`.

### 2.2 The app's part

The app does very little to the motion, on purpose. The board is the single cue engine.

1. **Wizard shaping** (optional, off by default). A per-axis gain and second-order low-pass, stepped on the frame index exactly as the board's cue stage steps. This is the wizard's per-axis lever, because the board has no per-axis setting.
2. **Sign and gain** per axis (`r14_open`; the rig runs 1 × 6).
3. A **clamp** to ±100,000 milli-percent.
4. The **frame index** `n`, from game time in 10 ms steps. The board uses it to spot skipped frames.
5. `COM:RAW` per frame over USB.

The app's own SIL motion settings do not shape the rig's motion.

<a id="cue"></a>
## 3. The cue stage (board)

The cue stage takes each frame and turns it into a seat pose. It runs the firmware's `R14CueStage.h` with stewart-core's `MotionCueing`, and the wizard replays the same code (READ-FROM-CODE).

```
frame (%) → [input low-pass, optional] → washout per axis → [tilt coordination] → × overall gain
          → soft limit → % of axis scale → surge/sway swap → pose (mm, rad) → pose bound 200 mm / 0.7 rad
```

The axis scale at 100 % is **177 mm** for surge, sway and heave, and **16.0 deg** for roll, pitch and yaw (MEASURED, the board's `COM:CUE?` reply). Heave at 100 % is about 52.5 deg of arm.

Skipped frames: up to 10 skipped frames are interpolated across. A longer gap re-primes the filters at the next frame (READ-FROM-CODE `kSkipMax`).

<a id="washout"></a>
### 3.1 Washout: quick onsets that drift back

A seat cannot travel far. So each axis passes a **high-pass** (the onset gets through and then washes back to centre) and a **low-pass** (to cut grit). Preset **moderate** is the rig's default (READ-FROM-CODE, `MotionCueing.cpp`):

| Axis | High-pass (Hz) | Low-pass (Hz) | Channel gain |
|---|---|---|---|
| surge | 0.8 | 12 | 1.0 |
| sway | 0.8 | 12 | 1.0 |
| heave | 1.0 | 10 | 1.2 |
| roll | 0.5 | 8 | 1.0 |
| pitch | 0.5 | 8 | 1.0 |
| yaw | 0.8 | 10 | 0.8 |

Yaw is special: the game's yaw **rate** feeds the yaw **angle** channel, so a turn-in gives a short twist that washes out.

The other presets:
- **gentle**: lower corners;
- **aggressive** and **race_pro**: higher corners, higher gains;
- **off**: no washout at all.

<a id="tilt"></a>
### 3.2 Tilt coordination

![Tilt coordination](figs/tilt-coordination.svg)

Washout gives the *onset* of a G but cannot hold it. Tilt coordination holds it: tilting the seat by θ puts g·sin θ along the seat. A sustained acceleration then feels like a lean into the seat back. The directions:
- accelerating: nose up;
- braking: nose down, into the belts;
- right turn: left side down.

The board's `COM:TILT` (from build 26d; TILT_MIX.md) does this as `angle = asin(k × sustained acceleration / g)`. The profile the app uses (READ-FROM-CODE `r14_wire6.h TiltProfile`):

| Setting | Value | Why |
|---|---|---|
| k (surge, sway) | 0.07 | the share of the force shown, a few degrees |
| low-pass | 0.5 Hz | only the sustained part tilts |
| rate limit | 3 deg/s | slower than the inner ear notices as rotation (ASSUMED textbook value) |
| angle limit | 4 deg | the pose window leaves about this much room alongside the onsets |
| washout | 0 | the tilt is held for as long as the G lasts |
| full scale | 1.0 G forward, 1.5 G back, 1.5 G sideways | the plugin's scales |

The level is chosen per run on the six-axis panel: 0 to 4, in steps of 25 % of k.

**Level 0 means `COM:TILT OFF`, which is not zero tilt.** The preset's own tilt is then active. It is band-passed (0.5 Hz low-pass, then a 0.3 Hz washout), so it shows about 0.2 deg and is gone within 4 s. In a held turn it first leans the **wrong way**: +0.24 deg at 0.3 s for a 0.75 G right turn (READ-FROM-CODE + SIMULATION, TILT_MIX.md).

With the profile on (SIMULATION, the 354 s recorded drive at onset gain 0.25):

| Condition | Mean tilt |
|---|---|
| braking | −2.17 deg |
| accelerating | +0.67 deg |
| left turn | +2.72 deg |
| right turn | −2.91 deg |

The tilt rate never went over 3.00 deg/s, and the tilt costs at most about 24k pps of arm speed. One degree of platform tilt costs about 1.45 deg of arm, so it is the pose window, not speed, that limits how much tilt fits.

<a id="soft-limit"></a>
### 3.3 Overall gain and the soft limit

- **Overall gain** (`COM:CUE` field 1; the wizard's `cue.gain`) scales all six axes. It is the main global intensity. The rig model's default is 0.45. TILT_MIX recommends 0.25 when tilt is on, to leave room in the window for the tilt.
- **Soft limit** (`COM:CUE` field 2, `lim`, percent of the axis scale). The output is exactly linear up to 80 % of `lim`, then compressed with a tanh "knee".
  - At lim 100 it held pure heave at **52.47 deg** of arm (MEASURED, build 32 ladder).
  - Build 33b adds **lim 0 = no soft limit**. The output is then linear up to the pose bound and the window.
  - On the 12 recorded laps at gains 0.6 to 1.5, lim 0 and lim 100 give bit-identical results, because the cue never passes its knee there (SIMULATION, FIX34 4.2).
- **Input low-pass** (`COM:CUE` field 3): one corner for all six axes, off by default.

<a id="filters"></a>
## 4. The pose stage: filters, easing and the stream

The pose stage (`R14PoseStage.h`, `COM:TUNE`) runs every `div` × 0.5 ms (READ-FROM-CODE, the rig's `COM:TUNE` line):

| Setting | Rig value | What it does |
|---|---|---|
| div | 8 (4 ms nominal) | how often a pose is evaluated. Measured on the board: about 5.2-5.3 ms on build 33b, and **6.0 ms median with the governor on** (MEASURED, FIX34 section 1: the pose task folds the 0.5 ms ticks that arrive during an evaluation) |
| interp | 1 | moves linearly between frames instead of holding each one; adds about one frame (10 ms) of delay |
| pose low-pass | 40 Hz, Q 0.707 | one smoothing corner for all six axes |
| slew | 0 (off) | a speed cap for x, y and z together, or for the three angles together |
| lead | 0 (off) | a drive-lag lead. It was tried on motor 0 (MEASURED, 2026-11-18) and overshoots at the 500k ceiling |
| ease in / out | 3000 ms | the seat rises gently at the start and eases home at the end or after a lost stream |
| gap | 100 ms | no frame for this long: the pose freezes and eases out |
| jump | 50 mm / 0.5 rad | a frame that jumps further than this is refused: the pose freezes and eases out |

After a freeze the stage waits for three good frames in a row, then **re-engages**: it eases back in from where the arms are.

<a id="pose-window"></a>
### 4.1 The travel limit and the run window

- The **travel limit** (`COM:LIMIT`, 1-60 deg, stored on the board) bounds every target. At gear 1, 60 deg is **83,333 pulses** (1,388.889 pulses per arm degree; MEASURED, `COM:GEAR?`).
- The **run window** `win` is the window of a six-axis run. Since FIX32 it equals the limit (READ-FROM-CODE).
- An arm that would pass the window ends the run with **CUE_CLIP**.
- The governor plans to the window minus its edge margin (0.5 deg by default, so 59.5 deg), so it stays clear of this stop.

<a id="ik"></a>
### 4.2 The IK

stewart-core's `calculateAllServoAngles` turns the pose into six arm angles. The board and the app run the same code, at the same commit 118e6b0.
- Counts are angle × 1,388.889 at gear 1, measured from home (home is 0.000 deg).
- An arm at the IK's **±60 deg** servo limit ends the run with **CUE_CLIP**.
- The rig's geometry is the firmware default (ASSUMED: the board's `CONFIG?` is not read): base radius 400.05 mm, platform radius 406.4 mm, arm 184.15 mm, rod 723.9 mm, home height 648.13 mm.

<a id="lanes"></a>
## 5. Lanes: the 500k rules, one per arm

Each arm's count target goes to its own **lane** (`LiveGen6` / `LiveShaper` in `R14StreamM0Model.h`). The lane plays it out in 0.5 ms blocks, under these rules (READ-FROM-CODE, build 33b; values are the wizard's lane set B, "500k sustained"):

| Rule | Value | Meaning at the arm (gear 1) | Binds at 500k? |
|---|---|---|---|
| rate (`vmax`) | 250 pulses per block = **500,000 pps** | 360 deg/s, which is the motor's 3000 rpm (Pn051) | **yes**: the only speed rule that binds |
| window `w20` | 10,000 per 20 ms | 500k for a whole 20 ms | never below the rate rule |
| accel `acc` | 5,000 in the rig model (hard maximum 10,000) | change of the 20 ms sum per 10 ms | soft; 5,000 is the value proven on the rig |
| dwell `w100` | 50,000 per 100 ms | 500k for 100 ms | never |
| clamp | the travel limit | 60 deg | at travel only |

Two more settings shape how the lanes behave together:
- **css** (`COM:LIVE6CFG css`). 0: each lane is cut on its own. 1: one shared speed scale for all six, so the shape is kept and only the timing stretches.
- Build 33b's **window look-ahead**. It never binds at these full windows, so at these values build 33b is build 33 bit for bit (READ-FROM-CODE, FIX33b).

What 500k means on the rig (MEASURED, motor 0, bench-g31, camera, SPEED500K.md):
- the arm ran **350 deg/s** through the middle of 144 sweep legs, 97 % of the 360 deg/s target;
- none of the 6 endurance runs slowed down.

The lap demand is the problem (SIMULATION, SPEED.md, gain 0.6, gear 1):
- the worst arm asks for **925k pps for 1 ms** and **743k pps averaged over 20 ms**;
- about 90 % of the over-limit demand comes from **heave**: bumps and kerbs, mostly above 5 Hz.

<a id="divergence"></a>
## 6. Divergence: the backstop

When a lane cannot reach its target, its arm falls behind. One pose change asks a different speed of each arm (the IK's Jacobian), so some arms fall behind and others do not. For a moment the six arms then describe a pose **nobody asked for**: heave too small with a sideways shift, or a pitch nod inside a bump (SIMULATION, STUDY.md and SPEED.md).

The board measures this every block as the **spread** = (largest lag − smallest lag) over the six arms. If the spread passes the **divergence ceiling**, the run ends with `LIVE_DIVERGENCE`:
- the default ceiling is **4,000 pulses at gear 1**, which is 2.88 deg of arm (READ-FROM-CODE, `COM:GEAR?` `div_default`);
- it can be set as high as 42,000.

It is the **fault backstop**: it stays in place with the governor on.

A pure heave with the platform centred stays in sync (spread exactly 0, SIMULATION). The same bump while the platform is tilted or shifted does not.

Today, without the governor, at 500k sustained (SIMULATION, FIX34 4.1, 12 laps, css 1 lanes):
- gain 1.0 would end **12 of 12** laps at a 4,000 ceiling;
- gain 1.5 would end all 12 even at 12,000.

<a id="governor"></a>
## 7. The pose governor ("fall-off governor", build 34)

![Clip each arm, or do a portion of it](figs/governor-concept.svg)

### 7.1 What it does

The governor (`R14PoseGovernor.h`) sits between the pose stage and the IK. Each pose evaluation:

1. It takes the pose the stage asks for (the **request**) and the pose it gave the IK last time.
2. It works out the step each arm would need. It uses the IK's Jacobian in closed form, so no extra IK call is needed.
3. If every arm's step fits inside **0.95 × 500k pps** over the evaluation period, and inside travel (59.5 deg), it passes the request through untouched.
4. If not, it **gives up a fraction of the motion**, group by group:
   - **heave first**;
   - then **surge and sway**;
   - **roll, pitch and yaw last**.
   
   It takes the largest fractions (0 to 1) that make every arm fit. In practice only heave is trimmed on the recorded laps, and rotations never are (SIMULATION).
5. The IK turns that **one real pose** into six arm targets. The arms stay together, so the lanes have almost nothing left to cut.

Its rules:
- **Never the wrong way.** On every axis the seat moves the way the game moves it, a little less, or holds still (firmware host test, 240,000+ evaluations; the app's `tune_unit` checks the same on its replay).
- **Smooth.**
  - A fraction drops as far as it must in one evaluation, so no arm is ever asked for more than it can do.
  - It comes back at most **25 per second**, so from 0 to full takes 40 ms.
  - What was given up is caught up with a 30 ms time constant, never against the request.
- **At the travel edge** ("heaved all the way up and asked to go right"): heave eases down so the sway can still be done, and no arm passes 59.5 deg (SIMULATION, Fig. below).
- **Off is off.** With the governor off, build 34 is build 33b bit for bit (firmware host test; the app's `tune_unit` checks the vendored copy).

The lanes and the divergence ceiling stay as they are: they are the safety net and the fault backstop.

![Travel edge: heave eases down so sway can be done](figs/governor-edge-sim.png)

<a id="governor-settings"></a>
### 7.2 Its settings (wizard page 2, `COM:GOV`)

| Setting | Default | What it does | What changing it does (SIMULATION, DESIGN.md T4 / FIX34 4.3) |
|---|---|---|---|
| **on** | **off** | the governor is used | off: each arm is cut by its lane as today |
| **give-up order** (groups) | heave 1st, surge + sway 2nd, rotations last (`110222`) | which axes yield first | "one fraction for all" (`000000`): about 0.9 mm less heave error at gain 1.0, but surge and sway are trimmed too (1.8 mm p99). "Rotations first" (`221000`): worse on every figure, because it bends the platform the way clipping does |
| **fade-back rate** (rise) | 25 /s | how fast a trimmed group comes back | 100 /s: about 0.7 mm less heave error at gain 1.0, a quicker return. 8 /s: smoother, about 1.1 mm more error |
| **return time constant** | 30 ms | how fast the given-up motion is caught up | 100 or 300 ms only add lag: 30 ms gives the least give-up |
| **budget share** (use) | 0.95 | the share of each arm's 500k step budget it plans to | 1.00 brings lane misses back (14,623 lane-evaluations at gain 1.0) because of the IK's curvature. 0.95 is the floor that keeps the lanes untouched |
| **budget period** (per) | 5,500 µs | the time between evaluations its budget is sized for | the board's real period with it on is 6.01 ms median, 5.58 ms p05 (MEASURED). 5,000 is the conservative choice: about 1.8 points less heave at gain 1.0. A per longer than the real period brings lane misses back |
| **speed** (vmax) | 0 = the run's LIVE vmax | the pps it plans to | keep it tied to the lanes (gov REVIEW F6) |
| **edge margin** | 0.5 deg | it plans travel to the window minus this | — |
| **replay divider** (model only) | 12 (6 ms) | the wizard's replay evaluates every 6 ms while the governor is on, as the board does (MEASURED period). It is never sent | — |

The board takes all of these in one line, disarmed, before the arm:

```
COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500
```

It answers with a `GOV:` line that carries the setting and the last run's figures:
- cuts per group;
- smallest fractions;
- run time;
- the real interval between evaluations (`iv_min`, `iv_max`, `iv_short`, `iv_n`).

### 7.3 What it costs and what it buys

Build 34, `per` 5.5 ms, replayed at the board's real 6 ms period, on 12 laps (SIMULATION, FIX34 4.1; values are medians of the laps):

| Gain | Chain | Heave delivered | Heave trimmed (% of time) | Pose error p99 | Laps ended at 4,000 / 12,000 | Lane misses | Rotations given up |
|---|---|---|---|---|---|---|---|
| 1.0 | no governor (css 1 lanes) | — | — | 7.46 mm | **12 / 0** | 54,164 (DESIGN T1, 4 ms timing) | — |
| 1.0 | **build 34 governor** | **95.0 %** | 3.80 | 10.92 mm | **0 / 0** | **0** | **0** |
| 1.5 | no governor | — | — | 31.65 mm | **12 / 12** | 148,189 (DESIGN T1, 4 ms timing) | — |
| 1.5 | **build 34 governor** | **87.2 %** | 8.28 | 33.08 mm | **0 / 0** | **0** | **0** |

- At gains 0.6 and 0.8, 99.3 % and 97.7 % of the heave is delivered (SIMULATION).
- The six-arm spread stays at about one evaluation step, about 2,400 pulses, against a 4,000 or 12,000 ceiling.
- Where the heave is given up (SIMULATION, DESIGN.md section 5, gain 1.0): 40 % under braking, 14 % braking while cornering, 25 % cornering, 22 % elsewhere. About half of the episodes are short (150 ms or less: bump or kerb texture). The rest are swells, crests and long bumpy braking zones.

![Heave given up, by gain (SIMULATION, governor build at 4 ms)](figs/governor-giveup-sim.png)

![One of the hardest places: R1 at 52.7 s, gain 1.0 (SIMULATION, governor build at 4 ms)](figs/governor-example-sim.png)

The two figures above come from the first governor build (973735c), which planned to 4 ms. Build 34 plans to the measured 5.5 ms and keeps more heave (95.0 % against 88.7 % at gain 1.0 at the real 6 ms period: FIX34).

On a board (MEASURED, spare board, dry: no motors and no drives, session sGOVa, governor build 973735c, cue gain 2.0):
- two recorded laps ran to the end with a six-arm spread of 1,650-1,673 pulses. Without the governor the same laps ended on divergence at 13,100-13,700;
- the governor adds about 0.7 ms of core-1 time to each evaluation;
- `COM:STOP` inside a governed run answered in 6.8 ms and ended exact.

### 7.4 What is not known yet

- Build 34's own spare gate (core-1 load, STOP timing, the `iv_*` interval figures against `per`) had not reported when this was written. It has not run on the rig.
- The simulations have ideal drives: there is no following error in them. The 5 % of speed it leaves in hand is margin the per-lane clipping does not leave.
- Whether giving up some heave in the hardest bumps *feels* right is a question for the rig. The wizard lets you trade it against sway ("one fraction for all") or a quicker fade-back.
- The wizard's replay with the governor has no board comparison yet. The wizard's fidelity check (motor 0, MEASURED: pulses within −1.2 to +0.3 % on 13 runs) predates the governor.

<a id="drive"></a>
## 8. The drive: S-curve and position-loop lag

![Where the time goes](figs/latency-budget.svg)

The AASD-15A drives take STEP/DIR pulses. In the drive (READ-FROM-MANUAL; MEASURED fit; DRIVE_LAG.md and DRIVE_LAG_CHECK.md):

1. **× gear** (Pn098/Pn102, 1:1). At 1:1, 500k pps is the motor's top speed.
2. **Command S-curve** (Pn109 = 2, Ta = Pn111 = 20 ms, Ts = Pn112 = 10 ms). This is the rig's fail-safe smoothing. It adds about **15 ms** of pure delay, (Ta + Ts)/2, and loses no amplitude below about 10 Hz. The two-moving-average form is ASSUMED.
3. **Position loop**, feed-forward off (Pn113 = 0). The arm "chases" the command with a first-order lag of **τ ≈ 24-28 ms** (MEASURED fits; plan with about 28 ms for slow cues). That leaves the arm about **10 deg behind** at 500k.
4. **Speed cap** Pn051 = 3000 rpm, which is exactly 360 deg/s of arm at 1:1. So 500k pps leaves **no speed headroom**.

Together, a slow cue reaches the arm about **40 ms** after the pulses. From game sample to seat it is about **85-95 ms** (REASONED; not measured end to end).

What that looks like (MEASURED, motor 0, SPEED500K.md):
- a 33 deg move is 91 ms of pulses but **162 ms** from start to stop;
- in a back-and-forth sweep at 500k the arm turns about **5.7 deg short** of the commanded end (3.4 deg at 250k);
- hold moves still reach their full angle, with at most 0.2 deg of overshoot.

The drive is also the main low-pass for road texture (REASONED, from the fit):
- it passes 1 Hz at 99 %, 3 Hz at 92 % and 6 Hz at 75 %;
- a 40 ms rock hit arrives at 45 % of its height.

<a id="pn"></a>
### 8.1 The Pn settings that matter

**The app never writes a drive Pn.** There is no link to the drives' Modbus port. The wizard knows the Pn values only from the owner-confirmed file (`drive_pn_confirmed.json`, refused unless `"confirmed": true`).

| Pn | Value | Label | What it does to motion |
|---|---|---|---|
| Pn098 / Pn102 | 1 / 1 | OWNER-STATED / ASSUMED | the electronic gear; must equal the board's `COM:GEAR` (1) |
| Pn051 | 3000 rpm | OWNER-STATED | the speed cap: 500k pps at gear 1, no headroom |
| Pn109 | 2 (S-curve) | OWNER-STATED | the fail-safe smoothing; 0 would remove 15 ms and the fail-safe |
| Pn111 / Pn112 | 20 / 10 ms | OWNER-STATED | S-curve times. 10/5 would save about 7.5 ms (REASONED) |
| Pn113 / Pn114 | 0 % / 5 ms | trial values | feed-forward. The largest lever: 50 % roughly halves the following lag (REASONED, untested on the rig) |
| Pn115 / Pn116 | unknown | — | position-loop gain, sets 1 and 2. Raising it is the change most likely to buzz or ring |
| Pn045 / Pn046 | 5 / 80 rpm (defaults) | READ-FROM-MANUAL | gain set 1 above 9.6 arm deg/s, set 2 below: slow cues may run on different gains |
| Pn103 | unknown (trial 20) | — | the following-error alarm, a hard stop. The manual gives two different defaults; read it at the panel |

The proposed drive test runs motor 0 only, one change at a time, with someone at the rig.

<a id="wizard"></a>
## 9. The tuning wizard, page by page

![The six pages](figs/wizard-pages.svg)

Open it with **View > Tuning Wizard**. Pages 1-5 are SIMULATION on the PC. They run the firmware's own cue, pose, governor, IK and lane code, compiled into the app from `app/src/r14fw/` (byte copies of build 34, sha256-pinned). Nothing is sent from them. The same engine runs headless:

```
stewart-platform.exe --tune-analyze <lap> --report <dir> [--set gov.on=1] ...
```

<a id="wizard-rig"></a>
### 9.1 Page 1: Rig model

The rig model lists every parameter from game to arm: its value, its unit, and a **source tag** saying where the value came from:

| Tag | Source |
|---|---|
| READ-FROM-CODE | the default |
| APP-SETTINGS | the saved wizard |
| BOARD-REPLY | read from the open link |
| RUN-LOG | from a lap's r14.log |
| PN-FILE | the owner-confirmed Pn file |
| OWNER-STATED | said by the owner |
| ASSUMED | a modelling choice |
| USER | edited by hand |
| MEASURED | measured on the rig or a board |

The buttons fill it:
- **Take settings from the selected lap's r14.log**: the run's own `COM:CUE`, `COM:TUNE`, `COM:TILT`, `COM:STREAM LIVE` and `COM:GOV` lines;
- **Read from the open R14 link**: gear, limit, css, tilt and the governor in force;
- **Load owner-confirmed Pn file**.

Section **4b** holds the governor settings.

<a id="wizard-governor"></a>
### 9.2 Page 2: Governor

- **Governor ON** turns the governor on in the rig model. It is **off by default**. Turning it on here changes only the analysis until page 6 sends it.
- The **give-up order** has three presets (heave first, one fraction for all, rotations first) and a per-axis order.
- The other settings are the fade-back rate, the return time constant, the budget share, the budget period, speed, edge margin and the replay divider. Each has a **?** with its plain meaning and the simulated effect (section 7.2).
- **What it gave up on the analysed lap** shows:
  - per axis: motion delivered, given-up mean, p99 and most, and when;
  - where it happened (braking, corners and so on);
  - the episodes;
  - the board-style counters (cuts per group, smallest fractions, near-edge evaluations);
  - a plot of requested against governed pose, with the three fractions under it.

<a id="wizard-laps"></a>
### 9.3 Page 3: Laps

- **Record** the game through the plugin. These are the same samples the R14 link gets, and the recording is saved as an r14.log-style lap.
- Or **load** a lap:
  - an `r14.log` (its `COM:RAW` lines, the exact board input).
- The known laps (P1, P7, P10, R1, R2, L2, R1b29, R2b29) are one click each.

<a id="wizard-analyze"></a>
### 9.4 Page 4: Analyze

This page replays the lap through the board's chain and shows:
- **budget bars** per arm: demand peak against each limit (travel, speed, w20, accel, w100, drive speed, following error), with a 90 % aim line. The 10 % margin is for model error;
- **cause**: which axis and which band (<1, 1-5, >5 Hz) made the demand;
- **timeline**: every limit event against the maneuver strip (braking, turn-in, kerb and so on);
- **spectra**;
- **events**: one line each;
- **Governor** (when it is on): what it gave up.

Each event gets a sentence:

> "you are clipping here because this braking was too hard on heave (> 5 Hz, 80 % of the demand)"

**Stream gaps** (two or more skipped frames, a repeated frame, or a 30 ms stall) are the game or USB, not an axis. They are listed apart and never blamed on an axis.

**Lap settings**:
- **model** (default): today's rig;
- **as recorded**: the lap's own r14.log settings on top.

The choice is printed with every verdict.

<a id="wizard-suggest"></a>
### 9.5 Page 5: Suggest

This page finds a per-axis gain and low-pass on the app side that keeps every arm inside its limits with the margin. Each step is a full replay:
1. the axis and band with the most blame gets one notch more filter (or gain × 0.9);
2. then each changed axis is backed off while it still fits;
3. a confirming replay checks the result.

You can tick several laps to get **one** setting that is verified on each.

The table shows, per axis:
- **amplitude kept**: how much of the motion is still there;
- **lag**: the delay added;
- **shape match**.

Example (SIMULATION, FIX1): one setting for R1 + R2 + L2 is a 6 Hz heave low-pass. It keeps about 90 % of the heave amplitude with about 36 ms of lag.

With the governor on, try the governor first. It removes the hard stops without filtering every bump. Then use the suggestion for what is left.

<a id="wizard-send"></a>
### 9.6 Page 6: Send to board

This page hands the governor setting to the **open** R14 link, for the **next arm only**.

The app-side shaping of page 5 is **not sent** any more (APP35: one source of cue and filter; the settings are saved on the
ESP). The ESP is the one cue engine and the board feed stays raw. Per-axis gain and low-pass are board
settings now: page 7.

The wizard never opens a port.

- **Engage-gated**: tick "I am at the rig, the e-stop is in reach..." and type `ENGAGE`. Both clear after one send.
- **One-shot**: the link clears both when that run starts, and on open and close.
- **Governor, build 34 only**:
  - every arm on a build-34 board sends `COM:GOV` in its setup, disarmed, before `COM:ARM`. That is this setting when one was sent, else **off**;
  - the board's `GOV:` reply must carry exactly what was sent, or the arm ends `GOV_NOT_SET`;
  - a governor that is on refuses the arm on any other build (`ARM_REFUSED_GOV_NEEDS_BUILD_34`);
  - after each run the link asks `COM:GOV?` and logs what the governor did.
- **Clear** buttons need no engage, because they only remove shaping or turn the governor off.
- No drive Pn is ever written.

<a id="wizard-esp-cue"></a>
### 9.7 Page 7: ESP cue

The board's own per-axis cue settings (build 35, `COM:CUEAX`). The ESP is the one cue engine: the app edits, the board
holds and applies them, and it keeps them over a reboot.

Per axis (surge, sway, heave, roll, pitch, yaw):
- **gain** in milli (1000 = unchanged, 0..2000). It scales that axis before the board's cue preset.
- **low-pass**:
  - *follow COM:CUE* (-1): the all-axis input low-pass of `COM:CUE` (the runner's 4 Hz today);
  - *off* (0);
  - *own corner*: 500..20000 mHz. It **replaces** the all-axis corner on that axis (one 2-pole stage, Q 0.707). It does
    not stack on top of it.

Buttons:
- **Write to ESP and save**: `COM:CUEAX RESET`, one `COM:CUEAX <axis> <gain> <lp>` per axis you set, `COM:CUEAX SAVE`,
  then the board is read back. Axes you leave unset are not sent and stay -1.
- **Read from ESP**: `COM:CUE?` and `COM:CUEAX?` only.
- The board's answer is the truth. Each axis shows what the board runs, what it has saved, and **BOARD DIFFERS** or
  **not saved** when it is not this page.

Writing moves nothing and needs no ENGAGE: it is a setting the next run uses. The board takes it between runs only, and
SAVE only disarmed. A runner that opens the link with `"cueax": {"mode": "verify", ...}` refuses to stream when the
board does not hold the values it expects (`CUEAX_MISMATCH`).

Example (SIMULATION, FW35.md section 3): heave own corner 2000 mHz, the other five following COM:CUE's 4 Hz, all gains
1000: the worst jump lag in the run 3/4 captures falls from 31.9 deg to 5.2 deg and about 88 % of typical heave motion is
kept. At 2500 mHz it is 13.9 deg and 93 %.

<a id="wizard-live"></a>
### 9.8 Page 8: Live (build 36)

Live cue tuning while a run streams, with no app restart and no walk home. The ESP takes new cue
targets (`COM:CUELIVE`) only inside the **envelope** it holds (`COM:CUEENV`, stored on the board, your setting) and
glides every value to its target:
- overall gain 250 milli/s (86 to 656 in 2.3 s), soft limit 25 %/s, low-pass corners 1 octave/s (4 to 2 Hz in 1 s);
- tilt k goes through the tilt angle's own rate limit (3 deg/s).

What you can change live: the overall gain (the rung gain), the soft limit, the all-axis cue low-pass (for the axes that
follow it), each axis's gain and low-pass, and the tilt level. What stays the arm's, whatever the page does: LIMIT, the
window, the divergence ceiling, w20 / acc / w100, css, stale, the run time, STOP and every clamp.

The page:
- **Envelope** (between runs): shows the board's envelope and whether it is the saved one; you can edit it and **Write
  envelope to ESP and save**. With no envelope on the board every live change is refused (Revert still works).
- **Sliders**: each is bounded by the envelope and sends on release, not while dragging. Next to it: the **target**,
  the **board now** (it moves during the glide) and the **arm** value.
- **Revert**: every target back to the arm's values, glided.
- **Keep** (between runs): writes the per-axis live values as `COM:CUEAX` and saves them, so the next arm starts there.
  The overall gain of the next arm is the runner's `COM:CUE` (its `--gain`).
- **Metrics** (`COM:LIVEM?`, the link's rate, 10 Hz by default in the build-36 runner): per-arm lag in degrees (the
  generator lag of FALLBEHIND, err_max, not mechanical following), divergence as a % of the ceiling, n500, clip / soft /
  held, frames per second and the board's timings; a plot of lag, divergence and gain.
- **Change log**: every change from any source (this page, the control API, the MCP, a tune script, a policy), with the
  board's values before and after, also in `live_tune.jsonl` next to `r14.log`.

The board resets every live value at the next run start. On the app's simulated board (capture runs) the values and
metrics are the board's own code run on the frames sent (SIMULATION), marked SIMULATED.

<a id="what-you-see"></a>
## 10. What you see on the rig, and why

| You see or feel | Why | Label |
|---|---|---|
| The seat rises gently over about 3 s at the start, and eases home at the end | the pose stage's engagement ease (in and out 3000 ms) | READ-FROM-CODE |
| A short hiccup in the game: nothing. A longer one: the motion freezes, eases out, then eases back in | up to 10 skipped frames are interpolated; after 100 ms without frames the pose freezes; it re-engages after 3 good frames | READ-FROM-CODE |
| Under a sustained G the seat leans slowly, a few degrees | tilt coordination: 3 deg/s, at most 4 deg, held while the G lasts | READ-FROM-CODE, SIMULATION |
| With tilt at level 0 the seat hardly leans, and in a turn leans the wrong way for a moment | `COM:TILT OFF` leaves the preset's band-passed tilt | READ-FROM-CODE, SIMULATION |
| An onset (braking, turn-in) is felt, then drifts back | washout: high-pass per axis | READ-FROM-CODE |
| The seat moves about a tenth of a second after the car | about 40 ms in the drive, about 85-95 ms in all | MEASURED (drive), REASONED (total) |
| Kerbs and road texture feel softer than in the game | the drive passes 6 Hz at about 75 %; the washout low-pass and the 40 Hz pose filter add to it | REASONED |
| At full speed, back and forth, the arm turns a few degrees short | the drive's following lag: about 5.7 deg short at 500k | MEASURED |
| Without the governor, at high gain: a nod or a sideways twitch inside a bump under braking, or the run stops and eases home | per-arm clipping bends the pose; past the ceiling, `LIVE_DIVERGENCE` | SIMULATION |
| With the governor: the hardest bumps are a little smaller, rotations stay exact, the run keeps going | it gives up heave first, never the wrong way | SIMULATION |
| A very big cue flattens out near its peak | the soft limit's knee at 80 % of lim (lim 0 removes it, build 33b) | READ-FROM-CODE, MEASURED (52.47 deg cap) |
| The run stops and all six arms ease home | a hard stop: `CUE_CLIP` (±60 deg or the window), `LIVE_DIVERGENCE`, or a drive alarm | READ-FROM-CODE |

<a id="numbers"></a>
## 11. The numbers in one place

| Quantity | Value | Label | Source |
|---|---|---|---|
| Frame rate | 100 Hz | READ-FROM-CODE | plugin, `COM:CUE hz` |
| Axis scale at 100 % | 177 mm, 16.0 deg | MEASURED | `COM:CUE?` |
| Pulses per arm degree (gear 1) | 1,388.889 | MEASURED | `COM:GEAR?` |
| Travel limit 60 deg | 83,333 pulses | READ-FROM-CODE | `COM:LIMIT` |
| Lane rate | 250 per 0.5 ms = 500k pps = 360 deg/s | READ-FROM-CODE | build 33b |
| Arm speed at 500k | 350 deg/s (97 %) | MEASURED | SPEED500K.md |
| Worst lap demand (gain 0.6) | 925k pps (1 ms), 743k (20 ms) | SIMULATION | SPEED.md |
| Heave share of over-limit demand | about 90 % | SIMULATION | SPEED.md |
| Divergence ceiling, gear 1 | 4,000 pulses (2.88 deg) | READ-FROM-CODE | `div_default` |
| Pose evaluation period | 4 ms nominal; 5.2-5.3 ms (33b), 6.0 ms with governor | MEASURED | FIX34 section 1 |
| Governor budget period | 5.5 ms | MEASURED basis (p05 5.58 ms) | FIX34 |
| Heave delivered with governor, gain 1.0 / 1.5 | 95.0 % / 87.2 % | SIMULATION | FIX34 4.1 |
| Laps ended at 4,000, gain 1.0: no governor / governor | 12 of 12 / 0 of 12 | SIMULATION | FIX34 4.1 |
| Governor core-1 cost | about +0.7 ms per evaluation | MEASURED (spare, dry) | DESIGN 8b |
| Drive S-curve delay | 15 ms | OWNER-STATED values, REASONED delay | DRIVE_LAG.md |
| Drive following lag τ | 24-28 ms | MEASURED fit | DRIVE_LAG.md |
| Game sample to seat | 85-95 ms | REASONED | DRIVE_LAG.md section 6 |
| 33 deg move at 500k | 91 ms of pulses, 162 ms start to stop | MEASURED | SPEED500K.md |
| Sweep reversal shortfall at 500k | 5.7 deg | MEASURED | SPEED500K.md |
| Tilt, mean braking / accelerating / turns | −2.17 / +0.67 / ±2.7-2.9 deg | SIMULATION | TILT_MIX.md |

<a id="sources"></a>
## 12. Sources

| What | Where |
|---|---|
| The app | `app/src/tune/` (rig model, replay, analysis, suggestion, report, this guide's viewer), `app/src/r14fw/` (firmware headers, pinned in its README), `app/src/r14_link.*`, `app/src/r14_wire6.h` (`COM:GOV`) |
| Firmware | `controller/include/` (cue stage, pose stage, pose governor, lanes), `controller/main/R14Commission.cpp` |
| Studies behind the MEASURED / SIMULATION values | bench notes kept with the rig (governor design, lane speed and divergence, tilt mix, drive lag, wizard parameters); not in the repository |
| Video tutorial | [video-storyboard.md](video-storyboard.md) |
