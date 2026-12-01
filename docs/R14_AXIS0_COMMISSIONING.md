# R14 Hall-absent axis 0 commissioning

> **Status note 2026-11-19.** Everything below that is not marked "rev 10" records the 17 November
> axis 0 build: one pulse per 10 ms, a window of 500 counts, one finite move per arm, axis 0 only.
> Later commissioning revisions follow a pose stream on six motors, and the image named below is
> no longer the installed one. Current summary: [R14 bench status](R14_BENCH_STATUS.md).

17 November 2026. This is an explicit engineering commissioning mode, not normal six-axis motion admission or homing. Application installed on 17 November, SHA-256: 4926b4ccf6958c2f764fa4cb9b27e9f63c03362582721a78773dcd044785c1c7. Full pre-flash 8 MB backup and flash verification receipt are local bench evidence, not in the repository.

## Build and unchanged normal gate

Select profile r14, R14_AXIS0_COMMISSION=ON, FIXTURE_HALL_MASK=0, FIXTURE_ESTOP_PRESENT=1; R14_BOARD_IO and R14_FAIL_CLOSED remain ON. Release/CI builds reject the commissioning option. The normal MotionAdmission<false>, general data/IK motion and homing remain locked. The new command dispatcher also rejects ordinary parameter setters and diagnostics capable of moving pins. Only explicit COM commands, observational queries, field-feed control and unconditional stop are allowed. Normal PC streaming remains blocked by motion_locked=1. COM_CONFIG reports the separate bounded mode; the desktop does not yet provide a commissioning UI.

The real SharedMcpwmStepEngine is initialized on core 1 with its period timer stopped. Axis 0 has hard engine soft limits -500..500 pulse counts, and axes 1-5 have limits 0..0. Runtime scheduling advances only axis 0 by one target pulse at least 10 ms apart; it never batches catch-up targets. The six-axis update task does not own this engine while the commissioning build is selected. PCNT observes the actual ESP STEP0 pad via GPIO loopback and DIR0 sign. It is independent of engine count bookkeeping, but is upstream of the differential line driver; it is not a scope measurement at DB25 or a drive encoder readback.

## Admission and bounds

- Boot is electrically inhibited with no automatic servo-arm edge, reference or motion.
- A manual relative reference is required; Hall absence does not create a home. Homing commands are unavailable.
- Exactly axis 0 participates in pulse output. The original hardware still requires all six drive alarm inputs healthy and all six servo latches enabled. COM:ARM explicitly requests ALL SIX torque latches; the firmware does not bypass this hardware condition.
- Valid inputs require closed raw GPIO21 E-stop, all six alarm bits zero, healthy/fresh MCP23017 and INA226 samples, field-good, no field-fault, driver rail 4750-5250 mV, initialized engine and pad counter, no engine stop-timing fault, and the checked 694.4445 pulses/degree controller scale.
- Maximum single move: 350 signed pulses. Cumulative relative window: +/-500 pulses from the explicit manual reference. The current confirmed mechanical clearance was about +/-1 degree; the firmware window is about +/-0.72 degree at configured gearing.
- Host heartbeat uses the reference token and current arm generation. Missing heartbeat for 250 ms triggers a polled stop/invalidation; physical latency has not been scoped. The stationary test confirmed expiry/zero count, not moving-stop latency.
  **Build 41 (2026-11-30): there is no host heartbeat any more** (`COM:BUILD? ... homing=41 seek_keep_ms=0 keep_ms=0`). No phase stops, disarms or parks because the host is silent: arming completes by its readbacks, ARMED stays armed, a move / burst / park completes, count tracking rests at its last target, a pose or LIVE run holds the last pose (pose stage `eng=5` HOLD) until data comes back and then ramps in over in_ms. COM:KEEP is still accepted and changes nothing. Every hard stop (E-stop, alarm, field / power, IO, permissions, counts, window, COM:STOP, COM:STREAM STOP) is as before.
- One finite move per arm. A completed move automatically inhibits pulses and stops the engine. A fresh arm is needed for the next move. Fault/STOP/reconnect-related aborts invalidate reference and clear queued requests; a manual reference and fresh arm are then required.
- Input loss, any required drive alarm, stale state, loss of pulse/torque permission, unexpected other-axis state, count/target mismatch or move deadline triggers stop. No automatic retry or re-arm.
- Common pulse inhibition does not deliberately release healthy torque latches. Servos may remain enabled to hold after stop. Do not flash/reboot or cut drive power assuming this preserves holding torque.

## Commands

Use the reviewed one-run host tool rather than hand typing timing-dependent sequences. Only local USB is accepted for reference/arm/keep/move. COM:STOP asserts immediate pulse inhibition from any source.

| Command | Meaning |
|---|---|
| COM:STATUS | State, readiness, reference/token/arm generation, axis-0 engine/target/pad counts and raw E-stop |
| COM:REF token | Operator-confirmed relative datum; engine/pad count zeroing while inhibited, not physical homing |
| COM:ARM token | Explicit all-six latch request, torque readback, supervisor delay, common arm edge and pulse-permit readback |
| COM:KEEP token arm_id | Renew the short host lease for that arm generation (build 41: accepted, does nothing; there is no lease) |
| COM:MOVE token arm_id count | One bounded axis-0 move, count -350..350 excluding zero |
| COM:STOP | Inhibit pulses, discard pending motion and invalidate reference; healthy drives can keep holding |
| COM:PARK token arm_id | Rev 10. While following poses (or armed away from home): ramp out and return every driven axis to count 0; ends in state 0 with the reference kept |
| COM:REARM token | Rev 10. From HELD only: arm again at the held counts without a new reference (torque on all six, E-stop released, pad within 1 count of the engine position) |
| COM:AXES? | Rev 10, read-only. Per-axis engine count, target, count at the last stop and possible lost counts |

States: 0 OFF, 1 torque wait, 2 supervisor wait, 3 pulse-gate wait, 4 ARMED, 5 MOVING, 6 FAULT/explicit-stop invalidation. From rev 10 also 7 TRACKING (following poses), 8 PARKING and 9 HELD; see Graceful engagement below, which also changes what COM:STOP and a lost host do while poses are followed. STOP_OR_EXTERNAL_FAULT after the host tool's closing COM:STOP is expected. Existing ESTOP? reports the normal-mode software pause (ACTIVE); COM:STATUS raw_estop=0 is the independently sampled closed physical loop. A normal-mode reset is not used to arm commissioning.

## Graceful engagement (COM_CONFIG rev 10)

Host-tested (plant scenarios below). First bench runs on 2026-11-19 covered start, park, host stalls and a killed host program on motor 0; stop by command, re-arm and the E-stop have not been run on the bench ([R14 bench status](R14_BENCH_STATUS.md)). FIXTURE? reports `COM_CONFIG:rev=10,...,engage=1,in_ms=3000,out_ms=3000,gap_ms=100`; the last three are the default ramp-in time, ramp-out time and longest tolerated pose gap. `hz_max` is no longer on that line (one reply holds 255 characters). The heartbeat stays 250 ms.

- Start: the first COM:POSE after arming ramps in over in_ms from where the axes stand. Status shows `eng=1` and the gain `g` rising to 1000, then `eng=2`.
- Late or jumping stream: a pose later than gap_ms, or one further than jump_um / jump_urad from the last, makes the stage brake to rest (`eng=4`). Three good poses in a row start a cross-fade back onto the stream over in_ms. The state stays 7; `gaps`, `jumps` and `rejoins` count the events.
- Host or link lost (builds up to 40): with no COM:KEEP or pose for 250 ms while following poses the firmware goes to state 8 (HOST_LOST_PARKING), ramps out, returns to count 0 and ends in state 0 with HOST_LOST_PARKED_REFERENCE_KEPT: parked at home, pulses inhibited, torque left on, reference kept. Before rev 10 the same loss froze the fixture where it stood and dropped the reference.
- Build 41: a lost stream or host is no end. After gap_ms without a good pose (or a refused jump) the stage holds (`eng=5` HOLD): the pose frozen, the ease braked to rest, the counts standing, torque on, armed, reference kept, with no time limit. Three good poses in a row then brake / re-base on the held counts and cross-fade onto the stream over in_ms (`rejoins` counts it): no position step, speed at most 2/T and acceleration at most 4/T^2 of the counts involved. The end of a run is COM:PARK, COM:DISARM, COM:STREAM STOP or a stop; HOST_LOST_PARKING, HOST_LOST_PARKED_REFERENCE_KEPT, HOST_LOST_DISARMED_REFERENCE_KEPT, HOST_LOST_HELD, HOST_HEARTBEAT_LOST and the stream end HOST_SILENT no longer occur.
- COM:PARK does the same on request (PARKING_ON_COMMAND, then PARKED_REFERENCE_KEPT). A park still not home after out_ms + in_ms/2 + 2 s is stopped and held (PARK_TIMEOUT).
- Stops away from home: COM:STOP, the E-stop and loss of pulse permission end in state 9 HELD: pulses inhibited, torque not touched, reference and counts kept. Drive alarm, torque loss, pad mismatch, window exceeded and engine faults still end in state 6 with the reference dropped. When in doubt the firmware chooses state 6.
- Every stop prints `COM:HELD phase=P ref=R reason=TEXT pos=a,b,c,d,e,f unc=a,b,c,d,e,f`. `pos` is the engine count per axis. `unc` is how many counts each axis may have lost: 0 when it stood still or the firmware stopped the engine before the inhibit, otherwise the distance the axis could cover in one 5 ms poll because the inhibit came first (E-stop, pulse loss, COM:STOP).
- Leaving HELD: COM:REARM token arms at the held counts (states 1 to 3, then 4 ARMED_AT_HELD_COUNTS with a new arm_id). COM:ARM is refused there. The next pose ramps in from the held counts, or COM:PARK returns home. While any `unc` is not 0 (`exact=0` in the status) poses are refused; COM:PARK then ends in state 0 with RETURNED_UNVERIFIED_HOME and no reference, and a new COM:REF at the checked home position is required. COM:REF clears `unc`.

COM:STATUS and COM:POSE? gained fields at the end of the line: `eng` (0 parked, 1 ramp in, 2 run, 3 ramp out, 4 brake), `g` and `b` (gain and brake blend in thousandths), `parked`, `gaps`, `jumps`, `rejoins`, `away` (reference held away from count 0) and `exact`. COM:TUNE accepts five optional trailing numbers `in_ms out_ms gap_ms jump_um jump_urad` (in and out 500..20000 ms, gap 30..200 ms) and COM:TUNE? reports them. COM:AXES? answers `AXES:phase=P ref=R away=W exact=X pos=... tgt=... stop=... unc=...` with six comma-separated counts each.

Host check: `controller/tests` builds `r14-plant-commission`, which compiles `main/R14Commission.cpp` unchanged with the real state model, pose stage, IK and step engine against the plant model. ctest runs it as plant_start_ramp, plant_gap_rejoin, plant_host_lost_park, plant_held_rearm_park and plant_park_from_pose; each requires the booked count to equal the plant count at the end and no step burst above the rate cap.

## Host tools and physical evidence

`controller/tools/r14_commission_run.py` binds to USB serial 10:BD:A3:53:8C:0C, verifies declarations and inputs, records COBS/events and camera frame read timestamps, requires explicit --manual-reference for arming/moves, and sends COM:STOP on exit. It never starts normal motion or homing. Camera capture runs independently of serial pumping; unavailable/stale camera reads abort the run. Frozen-frame/content interpretation and camera timing are not qualified safety functions.

Examples after verifying the physical fixture/mapping and accessible stop:

```
.venv-preflight/Scripts/python.exe controller/tools/r14_commission_run.py --manual-reference --arm-check --out NEW_RUN_FOLDER
.venv-preflight/Scripts/python.exe controller/tools/r14_commission_run.py --manual-reference --counts 70 --return-to-reference --out NEW_RUN_FOLDER
```

Each run folder must be new. The host enables the protected field feed for admission and maintains heartbeat while armed. It requires explicit command execution for every new run; no background loop retries a failure.

## Actual 17 November results

The owner confirmed all DB25 cables restored, J3/MOTOR 0 drives the camera-visible motor, an accessible working stop or power cutoff, and about +/-1 degree clear travel. No Hall or limit switches are connected. All six drive alarm bits read zero before/after tests. Raw E-stop read closed. Field enable produced field_good=1/field_fault=0. No physical bypass or PCB change was made.

| Case | Requested pulses | Engine/pad result | Apparent image rotation at out plateau | Return image residual |
|---|---|---|---|---|
| No-motion heartbeat expiry | 0 | 0/0; reference invalidated, pulse enable off | No commanded movement | Not an angle test |
| Small out/back | +70, -70 | +70 then 0, exact PCNT match | 0.1044 deg magnitude vs 0.1008 deg configured | 0.0011 deg image magnitude |
| Larger small out/back | +350, -350 | +350 then 0, exact PCNT match | 0.5338 deg magnitude vs 0.5040 deg configured | 0.0030 deg image magnitude |

Host send-to-completion receipt: about 0.891 seconds each 70-pulse leg and 4.329/4.328 seconds for the 350-pulse legs. These include host/USB query latency and are not a scoped pulse-rate measurement. The schedule is capped at 100 Hz and actual effective rate here is roughly 80 pulses/second. Positive pulses move the visible arm upward in the image; the image-rotation sign is normalized in the plot.

The camera analysis uses ECC Euclidean registration of visible arm ROI [800,210,1270,400]. The camera is near frontal but has no homography/lens/angle calibration. Static registration noise is small (~0.001-0.002 degree in these averaged groups), but it is not a total accuracy bound. Do not call the ~6% image/command difference calibrated tracking error or change gearing from it. Original AVI frames, monotonic after-read timestamps, raw USB and derived CSVs are saved; nominal AVI playback rate is not actual acquisition timing (~10.55 ms mean frame-read interval).

## Known logging issue and next work

The installed COM:STATUS line repeats static configuration and can exceed the existing 256-byte formatted-response buffer, truncating its tail (sometimes reason/time_us). Core count fields were intact for these runs. Firmware time_us from these long lines is NOT valid analysis data. Analysis explicitly uses host monotonic timestamps and records truncation counts. Before more advanced testing, compact/split this status response and add a wire-length regression; retain this installed binary/source snapshot for reproduction.

No physical E-stop opening, injected drive alarm during motion, motion-phase transport loss, rail dropout, pad-level differential STEP/DIR waveform, external pulse-count instrument, geometric camera calibration, encoder-following error, homing, game telemetry or faster/larger travel has been qualified. Do not expand the bounds automatically. Next smallest work: fix status framing length and preserve the no-motion/finite-count behavior, then qualify a deliberate low-energy stop and calibrated camera measurement within the existing window.

Session end (17 November): COM:STOP, protected field feed off, pulse_enable=0, torque_q_all=1 (healthy drives may hold), ref=0, all six positions/targets and axis-0 pad count zero, alarms=0x00. Serial/camera handles closed. No home is valid. Changes are uncommitted; no push performed.
