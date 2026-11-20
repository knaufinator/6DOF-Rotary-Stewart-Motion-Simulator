# R14 motor 0 IK pose-stream test report

| | |
|---|---|
| **Unit under test** | Arm 0 (axis mask 1) of the 6DOF rotary Stewart platform: R14 PCB (ESP32-S3, fingerprint `10BDA3538C0C`, COM10), AASD-15A drive, 694.4445 pulses per arm degree |
| **Firmware** | Production firmware with the commissioning pose interface, `COM_CONFIG rev=3` (runs 001–064) and `rev=4` (runs 070–143); rev 4 image sha256 `e01d1ef22dd57d4202d8605fb003c187162a5dcf7ce65e546c8bc26c0dcbdd03` |
| **Runs** | 79 camera-monitored runs (60 sine, 19 step), 2026-11-18T01:21:49Z to 2026-11-18T14:34:10Z; all 79 passed |
| **Evidence** | `G:\My Drive\projects\6dof\firmware\bringup\2026-11-17-motor0-ik\` (one folder per run: `result.json`, `capture.csv`, `camera-angle.csv`, `camera.avi`) |

## 1 Summary

Arm 0 was driven through the firmware's inverse kinematics from a stream of platform poses, one motion cue setting at a time, while a camera measured the real arm. This report lists, for every setting, what was **requested**, what the firmware's step engine **counted**, what the **arm** did, and the differences. A motion cue setting here is one combination of the pose-stage parameters set by `COM:TUNE`: hold or interpolate, pose stream period, low-pass, and lead.

- **Arm lag behind the request:** 73–84 ms → 57–61 ms (baseline → tune A, over all sine runs, by camera (camera latency included))
- **Arm amplitude at 10 Hz:** −56.4 % → +4.6 % (difference from the 1° request, baseline → tune A)
- **Engine tracking error:** 0.40° → 0.05° rms (engine count against the request at the same instant, 5° at 1 Hz)
- **Fastest arm motion:** 283 °/s (16° swing at the 288 °/s (200 000 pps) firmware ceiling, no drive alarm)
- **Runs passed:** 79 of 79 (engine count back at 0 every time, arm home within 0.015°)

- **Baseline (S04, interpolate over 20 ms, no lead):** the arm follows 73 to 84 ms behind the request and its amplitude falls with frequency: −4.1 % at 2 Hz, −17.5 % at 4 Hz, −56.4 % at 10 Hz.
- **Tune A (S12, interpolate over 15 ms, low-pass 40 Hz, lead 24 ms):** arm lag 57 to 61 ms at every frequency and amplitude tested, arm amplitude within +0.5 to +6.3 % of the request from 1 to 10 Hz. At 8° and 2 Hz the amplitude difference went from −6.1 % to +1.1 %.
- **What is left:** the drive itself. Fitted to the baseline runs it behaves as a 22.6 ms first-order lag plus 33.9 ms of pure delay (the delay includes the camera's own latency, which is not known separately). The lead cancels the first-order part; a pure delay cannot be cancelled by a filter.
- **Steps:** the engine reaches the 288 °/s ceiling and completes a 5° step in about 14 ms; the arm's 10–90 % rise time stops improving near 58–59 ms once the rate cap is 140 000 pps or more. That floor is the drive, not the firmware. With tune A and the full ±10° window the lead drives the engine count 1.6 to 2.5° past every step target and back; the arm overshoot stays within 0.17° (section 7).
- **Limits found:** the firmware pose rate ceiling of 200 000 pps (288 °/s at the arm) was reached without a drive alarm. With lead the engine has to swing wider than the request at high frequency (up to +83.8 % at 10 Hz), so tune A touches the ceiling at about 7.5° at 4 Hz, 6° at 5 Hz, 3° at 8 Hz and 2.2° at 10 Hz. No torque or following-error limit of the drive was found inside the ±10° travel allowed for this test.
- **Not covered:** motors 1 to 5 (they wait for the owner to be present), all six arms moving together, and any change to drive parameters.

## 2 Setup and method

### Hardware and firmware

- R14 PCB (ESP32-S3 native USB, COM10, fingerprint `10BDA3538C0C`) driving AASD-15A servo drives by step and direction. 694.4445 pulses move the arm one degree (250 000 pulses per arm revolution).
- Only arm 0 moved. The firmware computes the IK for all six arms on every pose and admits only the axes in the axis mask (mask 1) to the step engine.
- There are no hall sensors: the reference is the home position the arms were resting in, stated by the operator at the start of each run (`--manual-reference`). Requested travel never exceeded ±10°; the largest engine excursion over all runs was 9.999° and the largest camera reading 10.16°.
- No test-only firmware was built. The pose stage is part of the production image behind the commissioning interface (`COM:POSE`, `COM:TUNE`, `COM:CAP`). Rev 3 ran 001–064; rev 4 (070 onward) added the lead term and spreads each interval's steps evenly. Rev 4 image sha256 `e01d1ef22dd57d4202d8605fb003c187162a5dcf7ce65e546c8bc26c0dcbdd03`.
- Drive parameters (Pn) were not read or changed.

### Signal path

The host converts the wanted arm-0 angle into a platform heave through the firmware's own IK table (read back at the start of each run) and streams it as poses. In the firmware each pose passes through, in order:

- **Hold or interpolate:** the pose is applied at once (hold), or reached linearly over the interval sent with it (interpolate).
- **Low-pass:** optional second-order low-pass (Q 0.707) on the pose.
- **Lead:** optional; adds lead time × pose rate to the pose, the rate being smoothed over the lead smoothing time (4 ms in every run). It makes up for a first-order lag downstream.
- **IK:** pose to six arm targets in pulses.
- **Window clamp:** the arm-0 target is limited to ±window pulses around the reference. The tool sets the window per run to the requested amplitude plus the predicted lead swing plus a margin; runs 140 to 143 open it to the full ±10° (`--window-deg 10`).
- **Rate cap:** the move issued per 1 ms stage tick is limited to the rate cap (20 000 to 200 000 pps; 200 000 pps = 288 °/s is the firmware maximum).
- **Step engine:** generates the step pulses; its position count is the last thing the firmware knows. The drive closes its own loop; there is no position feedback to the firmware.

### What is compared

- **Requested:** the arm-0 angle the host asked for, a sine (amplitude, frequency) or a square step profile. Requested peak speed of a sine is amplitude × 2π × frequency.
- **Engine:** the step engine's position count for arm 0, captured inside the firmware every 2 to 16 ms depending on the run length (up to 2048 samples per run), in degrees. It shows what the pose stage did to the request.
- **Arm:** the arm angle measured by the camera about every 10 ms (about every 20 ms in runs 001–017, 140 and 141, which measured every second frame), relative to its angle just before the run. It shows what the drive and the mechanics added.
- **Amplitude and Δ:** amplitude of the best-fit sine at the requested frequency over the full-amplitude part of the run. Δ is actual minus requested, in degrees and in percent of the request.
- **Lag and phase:** delay of the best-fit sine behind the request (positive = late), and the same as a phase angle at that frequency.
- **Error rms and max:** actual minus requested at the same instant. It is dominated by lag: 80 ms of lag on a 5° 1 Hz sine alone gives 1.76° rms. **Shape residual** is what is left of the arm trace after its own best-fit sine is removed: noise plus distortion.
- **Rate ripple:** rms difference between the issued step rate and the ideal sinusoidal rate, in pulses per second. It measures how rough the pulse train is.
- **Cap-bound ticks:** number of 1 ms stage ticks in which the wanted move exceeded the rate cap, so less was issued than wanted. **Window clamps:** ticks in which the target was held at the window.
- **Steps:** delay = time from the requested edge to 10 % of the step, t50 = to 50 %, rise = 10 % to 90 %, settle = last time outside the larger of ±2 % of the step and ±0.05°, final error = median of the last fifth of the dwell minus the target. Ramp at cap = step size ÷ rate cap, the fastest the cap allows.
- **Home residual:** camera angle after the run minus before it.

### Accuracy of the measurement

- Camera noise with the drive enabled and the arm still: 0.022 to 0.053° rms. Detection ratio 1.00 in every run.
- The camera scale is not calibrated. Slow runs read +3.2 % at 1° and +0.5 % at 10°, so amplitude differences below about 3 % at 1–2° and below about 1 % at 5–10° are within the scale error.
- Arm lag includes the camera's capture latency, which is unknown. Differences in lag between settings are not affected by it; the absolute value is.
- Arm settle times near the dwell length (about 900 ms or more) mean the trace never stayed inside the band, which for 2° and 5° steps is as narrow as the camera noise. Read those as not resolved, not as slow settling.

## 3 Motion cue settings tested

Settings are numbered in the order they were first used. S04 is the reference (baseline) and S12 (tune A) is the recommended setting. The rate cap is not part of the setting; it is listed per run.

**Table 1. Motion cue settings**

| Setting | Pose handling | Stream period (ms) | Low-pass | Lead | Firmware | Rate caps used (pps) | Runs | Run numbers |
|---|---|---:|---|---|---|---|---|---|
| S01 | hold | 10 | off | off | rev 3 | 20000, 40000, 60000, 70000, 100000, 140000, 150000, 200000 | 3 sine, 12 step | 001–002, 011, 040–051 |
| S02 | hold | 20 | off | off | rev 3 | 60000 | 1 sine | 010 |
| S03 | interpolate over 10 ms | 10 | off | off | rev 3, rev 4 | 60000, 200000 | 2 sine | 012, 071 |
| S04 (baseline) | interpolate over 20 ms | 10 | off | off | rev 3, rev 4 | 60000, 100000, 200000 | 18 sine, 1 step | 013, 020–030, 060–064, 070, 131 |
| S05 | interpolate over 20 ms | 20 | off | off | rev 3 | 60000 | 1 sine | 014 |
| S06 | hold | 10 | 20 Hz | off | rev 3 | 60000 | 1 sine | 015 |
| S07 | hold | 10 | 10 Hz | off | rev 3 | 60000 | 1 sine | 016 |
| S08 | interpolate over 10 ms | 10 | 40 Hz | off | rev 3 | 60000 | 1 sine | 017 |
| S09 | interpolate over 20 ms | 10 | off | 10 ms | rev 4 | 200000 | 1 sine | 072 |
| S10 | interpolate over 20 ms | 10 | off | 20 ms | rev 4 | 200000 | 7 sine | 073, 080–085 |
| S11 | interpolate over 20 ms | 10 | off | 30 ms | rev 4 | 200000 | 7 sine | 074, 086–091 |
| S12 (tune A) | interpolate over 15 ms | 10 | 40 Hz | 24 ms | rev 4 | 200000 | 15 sine, 6 step | 100, 110–115, 120–127, 130, 132, 140–143 |
| S13 (tune B) | interpolate over 15 ms | 10 | 30 Hz | 24 ms | rev 4 | 200000 | 1 sine | 101 |
| S14 (tune C) | interpolate over 20 ms | 10 | 30 Hz | 30 ms | rev 4 | 200000 | 1 sine | 102 |

As a firmware command a setting is `COM:TUNE <rate> <window> <low-pass mHz> <Q x1000> <interpolate> <divider> <slew um/s> <slew urad/s> <lead us> <lead smoothing us>`. Tune A at the 200 000 pps cap is `COM:TUNE 200000 <window> 40000 707 1 2 0 0 24000 4000`. The exact command of every run is in its `result.json` (`tune_command`).

## 4 One request through every setting

Sixteen runs asked for the same motion, a 5.000° sine at 1 Hz (requested peak speed 31.4 °/s), so the settings can be compared directly. Rows are in run order. The rate cap differs between runs; the requested peak rate is 21815 pps, below every cap used.

**Table 2. Requested 5.000° at 1 Hz: actual and difference by setting**

| Setting | Run | FW | Rate cap (pps) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Engine lag (ms) | Arm lag (ms) | Engine error rms (°) | Arm error rms (°) | Rate ripple rms (pps) | Cap-bound ticks |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| S02 hold, stream 20 ms | 010 | rev 3 | 60000 | 4.994 | −0.1 | 4.960 | −0.040 | −0.8 | 19.6 | 75.9 | 0.365 | 1.66 | 16696 | 3520 |
| S01 hold | 011 | rev 3 | 60000 | 4.998 | 0.0 | 4.972 | −0.028 | −0.6 | 12.5 | 69.2 | 0.233 | 1.52 | 10034 | 3304 |
| S03 interp 10 ms | 012 | rev 3 | 60000 | 4.996 | −0.1 | 4.995 | −0.005 | −0.1 | 17.4 | 73.6 | 0.318 | 1.62 | 5112 | 204 |
| S04 baseline | 013 | rev 3 | 60000 | 4.980 | −0.4 | 4.978 | −0.022 | −0.4 | 26.0 | 82.4 | 0.473 | 1.81 | 1905 | 0 |
| S05 interp 20 ms, stream 20 ms | 014 | rev 3 | 60000 | 4.992 | −0.2 | 4.970 | −0.030 | −0.6 | 26.9 | 82.8 | 0.490 | 1.81 | 2212 | 1 |
| S06 hold, low-pass 20 Hz | 015 | rev 3 | 60000 | 4.998 | 0.0 | 4.985 | −0.015 | −0.3 | 22.6 | 78.5 | 0.413 | 1.72 | 2109 | 0 |
| S07 hold, low-pass 10 Hz | 016 | rev 3 | 60000 | 4.996 | −0.1 | 4.970 | −0.030 | −0.6 | 33.9 | 90.0 | 0.617 | 1.96 | 663 | 0 |
| S08 interp 10 ms, low-pass 40 Hz | 017 | rev 3 | 60000 | 4.996 | −0.1 | 4.987 | −0.013 | −0.3 | 22.6 | 78.7 | 0.412 | 1.73 | 2971 | 42 |
| S04 baseline | 070 | rev 4 | 200000 | 4.987 | −0.3 | 4.972 | −0.027 | −0.5 | 23.2 | 81.8 | 0.399 | 1.78 | 1265 | 0 |
| S03 interp 10 ms | 071 | rev 4 | 200000 | 4.998 | 0.0 | 4.984 | −0.015 | −0.3 | 14.5 | 74.3 | 0.252 | 1.62 | 10212 | 0 |
| S09 interp 20 ms, lead 10 ms | 072 | rev 4 | 200000 | 5.006 | +0.1 | 4.955 | −0.044 | −0.9 | 13.3 | 71.8 | 0.231 | 1.58 | 3662 | 0 |
| S10 interp 20 ms, lead 20 ms | 073 | rev 4 | 200000 | 5.042 | +0.8 | 5.022 | +0.022 | +0.4 | 3.6 | 61.6 | 0.073 | 1.36 | 6719 | 0 |
| S11 interp 20 ms, lead 30 ms | 074 | rev 4 | 200000 | 5.101 | +2.0 | 5.060 | +0.060 | +1.2 | −6.2 | 51.7 | 0.127 | 1.15 | 8738 | 0 |
| S12 tune A | 100 | rev 4 | 200000 | 5.072 | +1.5 | 5.045 | +0.045 | +0.9 | −0.2 | 57.3 | 0.046 | 1.28 | 3678 | 0 |
| S13 tune B | 101 | rev 4 | 200000 | 5.074 | +1.5 | 5.008 | +0.008 | +0.2 | 1.8 | 58.2 | 0.055 | 1.29 | 3057 | 0 |
| S14 tune C | 102 | rev 4 | 200000 | 5.101 | +2.0 | 5.034 | +0.034 | +0.7 | 1.4 | 57.8 | 0.063 | 1.29 | 2414 | 0 |

- At 1 Hz every setting reproduces the amplitude: arm amplitude is within −0.9 to +1.2 % of the request, inside the camera scale error. The settings differ in timing and smoothness.
- Arm lag spans 51.7 ms (S11 interp 20 ms, lead 30 ms) to 90.0 ms (S07 hold, low-pass 10 Hz). The arm is always about 56 ms behind the engine, so engine lag sets the order.
- Without lead, smoothness costs lag: hold is quickest at the engine (12.5 ms) and roughest (10034 pps ripple); the 10 Hz low-pass is smoothest (663 pps) and slowest (33.9 ms).
- Lead removes engine lag at a cost in ripple: 20 ms of lead brings the engine to 3.6 ms, 30 ms to −6.2 ms (ahead of the request), with ripple rising from 1265 to 6719 and 8738 pps.
- Tune A puts the engine on the request (lag −0.2 ms, error 0.046° rms against 0.399° for the baseline) with 3678 pps ripple, because its 40 Hz low-pass smooths what the lead amplifies.

![Requested, engine and arm angle over one second of the same 5° 1 Hz request](figures/fig1-trace-5deg-1hz.svg)

_Figure 1. Requested, engine and arm angle over one second of the same 5° 1 Hz request. Baseline (run 070): engine 23 ms and arm 82 ms behind. Tune A (run 100): engine on the request, arm 57 ms behind._

![Arm minus requested angle at the same instant, same two runs, two seconds](figures/fig2-error-5deg-1hz.svg)

_Figure 2. Arm minus requested angle at the same instant, same two runs, two seconds. Baseline 1.78° rms, tune A 1.28° rms. The remaining error is a sine a quarter period away from the request: it is lag, not amplitude._

## 5 Frequency response by setting

Four settings were swept in frequency at small amplitude: 2° up to 6 Hz and 1° at 8 and 10 Hz for the lead settings and tune A; the baseline used 2° up to 4 Hz and 1° from 5 Hz. Each cell is actual minus requested amplitude in percent, or the lag in milliseconds.

**Table 3. Engine amplitude minus requested (%)**

| Freq (Hz) | S04 baseline | S10 lead 20 ms | S11 lead 30 ms | S12 tune A |
|---|---:|---:|---:|---:|
| 0.5 | −0.1 | — | — | — |
| 1 | −0.4 | +0.9 | +2.0 | +1.5 |
| 2 | −1.8 | +3.4 | +7.8 | +5.7 |
| 3 | −3.6 | — | — | — |
| 4 | −5.8 | +12.1 | +26.3 | +20.8 |
| 5 | −9.3 | — | — | — |
| 6 | −12.6 | +23.0 | +48.3 | +40.9 |
| 8 | −18.5 | +33.7 | +69.4 | +63.5 |
| 10 | −27.4 | +44.1 | +83.8 | +83.8 |

_The lead settings make the engine swing wider than the request on purpose; that is what holds the arm amplitude up._

**Table 4. Arm amplitude minus requested (%)**

| Freq (Hz) | S04 baseline | S10 lead 20 ms | S11 lead 30 ms | S12 tune A |
|---|---:|---:|---:|---:|
| 0.5 | +2.0 | — | — | — |
| 1 | +1.1 | +2.5 | +3.6 | +2.5 |
| 2 | −4.1 | +1.6 | **+5.2** | +3.2 |
| 3 | **−10.8** | — | — | — |
| 4 | **−17.5** | −2.6 | **+9.6** | +4.8 |
| 5 | **−25.5** | — | — | — |
| 6 | **−32.6** | **−7.1** | **+11.4** | **+5.9** |
| 8 | **−45.3** | **−11.0** | **+12.2** | **+6.3** |
| 10 | **−56.4** | **−16.9** | +4.0 | +4.6 |

_Bold: more than 5 % from the request. Runs 082–085, 087–091 and 112–115 had some window clamps (the tool's window margin was too small for the lead swing at the time), which trims the peaks slightly; see the per-setting tables._

**Table 5. Arm lag behind the request (ms)**

| Freq (Hz) | S04 baseline | S10 lead 20 ms | S11 lead 30 ms | S12 tune A |
|---|---:|---:|---:|---:|
| 0.5 | 82.3 | — | — | — |
| 1 | 83.2 | 62.3 | 52.2 | 57.6 |
| 2 | 82.3 | 60.4 | 51.7 | 57.7 |
| 3 | 81.6 | — | — | — |
| 4 | 79.7 | 59.4 | 54.6 | 58.3 |
| 5 | 78.8 | — | — | — |
| 6 | 77.4 | 60.0 | 55.5 | 58.7 |
| 8 | 74.7* | 59.5 | 56.9 | 61.0 |
| 10 | 72.6* | 60.7 | 57.4 | 60.8 |

_* The sine fit of runs 029 and 030 reported the lag one period early; one period has been added._

![Actual against requested by frequency for the four swept settings](figures/fig3-frequency-response.svg)

_Figure 3. Actual against requested by frequency for the four swept settings. The dashed line is the request (0 % difference). Values are in Tables 3 to 5._

- **Baseline:** the engine itself loses amplitude (−27.4 % at 10 Hz, from the 20 ms interpolation) and the drive loses more; the arm ends at −56.4 %. Lag stays 73 to 83 ms.
- **Lead 20 ms:** lag is flat near 60 ms, but the lead is shorter than the lag it has to cancel, so the arm still droops to −16.9 % at 10 Hz.
- **Lead 30 ms:** too much. The arm overshoots the request by +9.6 to +12.2 % from 4 to 8 Hz and the engine swings +83.8 % wide at 10 Hz.
- **Tune A:** arm amplitude +2.5 to +6.3 % and lag 57.6 to 61.0 ms across the band: the flattest response of the four.

### Drive model from the baseline sweep

Dividing arm by engine in the nine baseline runs (020–024, 027–030) gives the response of everything after the firmware. It fits a gain of 1.016, a first-order lag of 22.6 ms and a pure delay of 33.9 ms (rms misfit 0.008 in amplitude ratio). The gain above 1 is the camera scale at small amplitude. The lead time of tune A (24 ms) was set from this lag; the interpolation interval and the 40 Hz low-pass were then chosen so the engine neither leads nor lags at low frequency.

## 6 Requested against actual for every run, by setting

One block per setting. The first table of a block compares amplitude and speed, the second timing, error and pulse-train quality, the third (where the setting has step runs) each step edge. Notes are generated from fixed rules: arm amplitude more than 5 % from the request, any cap-bound tick, any window clamp, issued rate within 0.5 % of the cap, and a corrected lag.

### S01: hold, stream 10 ms, no low-pass, no lead

Every pose is applied as a step and held until the next; the rate cap is the only smoothing, which is why the cap-bound count is high in every run (each 10 ms pose step runs at the cap). Quickest unfiltered sine tracking at the engine, roughest pulse train. All rate-cap step runs used this setting so that nothing but the cap shapes the edge.

**Table 6. S01 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 001 | rev 3 | 20000 | 1.08 | 0.999 | 0.5 | 3.1 | 0.999 | 0.0 | 1.031 | +0.032 | +3.2 | 3.2 | +0.1 |
| 002 | rev 3 | 20000 | 10.08 | 9.999 | 0.2 | 12.6 | 9.998 | 0.0 | 10.049 | +0.050 | +0.5 | 12.6 | +0.1 |
| 011 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.998 | 0.0 | 4.972 | −0.028 | −0.6 | 31.2 | −0.2 |

**Table 7. S01 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 001 | 11.0 | 68.5 | 12.3 | 0.16 | 0.27 | 0.020 | 0.030 | 858 | 4252 | 886 | 0 | −0.009 | rate cap bound |
| 002 | 12.6 | 69.1 | 5.0 | 0.62 | 1.00 | 0.086 | 0.071 | 1834 | 13264 | 10136 | 0 | +0.006 | rate cap bound |
| 011 | 12.5 | 69.2 | 24.9 | 1.52 | 2.81 | 0.233 | 0.100 | 10034 | 39507 | 3304 | 0 | 0.000 | rate cap bound |

**Table 8. S01 step runs: every edge**

| Run | Rate cap (pps) | Window (±°) | Requested edge (°) | Ramp at cap (ms) | Engine t50 (ms) | Engine rise (ms) | Engine settle (ms) | Engine overshoot (%) | Engine peak (°/s) | Arm delay (ms) | Arm t50 (ms) | Arm rise (ms) | Arm settle (ms) | Arm overshoot (%) | Arm final error (°) | Arm peak (°/s) | Arm t50 − engine t50 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 040 | 20000 | 2.08 | 0 → +2 | 69.5 | 42.8 | 58.1 | 74.8 | 0.0 | 28.6 | 60.5 | 95.1 | 72.0 | 970 | **7.0** | +0.065 | 31.6 | 52.3 |
| 040 | 20000 | 2.08 | +2 → 0 | 69.5 | 42.5 | 57.8 | 73.8 | 0.0 | 29.0 | 63.1 | 101.1 | 84.7 | 938 | 3.8 | +0.002 | 33.5 | 58.6 |
| 040 | 20000 | 2.08 | 0 → −2 | 69.5 | 41.8 | 58.1 | 75.8 | 0.0 | 29.0 | 61.8 | 95.4 | 71.8 | 916 | 4.0 | −0.019 | 33.0 | 53.7 |
| 040 | 20000 | 2.08 | −2 → 0 | 69.5 | 41.6 | 57.8 | 74.8 | 0.0 | 28.6 | 62.0 | 95.5 | 74.9 | 918 | 2.2 | −0.015 | 34.7 | 53.9 |
| 041 | 20000 | 5.08 | 0 → +5 | 173.6 | 95.1 | 144.5 | 179.2 | 0.0 | 29.3 | 75.6 | 150.5 | 149.6 | 968 | 2.6 | −0.008 | 40.5 | 55.4 |
| 041 | 20000 | 5.08 | +5 → 0 | 173.6 | 93.5 | 144.8 | 178.2 | 0.0 | 29.0 | 71.1 | 154.5 | 155.5 | 274 | 0.8 | +0.026 | 39.4 | 61.0 |
| 041 | 20000 | 5.08 | 0 → −5 | 173.6 | 96.4 | 144.3 | 180.2 | 0.0 | 29.3 | 76.5 | 153.1 | 148.8 | 264 | 1.8 | −0.008 | 41.8 | 56.7 |
| 041 | 20000 | 5.08 | −5 → 0 | 173.6 | 97.2 | 144.5 | 182.2 | 0.0 | 29.0 | 76.7 | 154.0 | 152.2 | 265 | 1.9 | +0.018 | 41.3 | 56.8 |
| 042 | 40000 | 5.08 | 0 → +5 | 86.8 | 54.2 | 70.8 | 94.0 | 0.0 | 57.4 | 77.4 | 113.9 | 85.4 | 955 | 2.8 | −0.004 | 77.9 | 59.7 |
| 042 | 40000 | 5.08 | +5 → 0 | 86.8 | 51.1 | 70.8 | 93.0 | 0.0 | 58.3 | 72.8 | 119.2 | 86.5 | 222 | 0.7 | +0.004 | 80.7 | 68.0 |
| 042 | 40000 | 5.08 | 0 → −5 | 86.8 | 53.1 | 70.8 | 95.0 | 0.0 | 57.8 | 72.3 | 112.3 | 155.3 | 237 | 1.8 | −0.025 | 72.0 | 59.2 |
| 042 | 40000 | 5.08 | −5 → 0 | 86.8 | 52.2 | 70.7 | 94.0 | 0.0 | 58.1 | 66.0 | 107.3 | 85.5 | 207 | 1.1 | −0.003 | 67.1 | 55.1 |
| 043 | 70000 | 5.08 | 0 → +5 | 49.6 | 28.4 | 40.1 | 51.4 | 0.0 | 101.0 | 56.0 | 83.2 | 66.6 | 980 | 2.7 | +0.038 | 111.8 | 54.8 |
| 043 | 70000 | 5.08 | +5 → 0 | 49.6 | 32.4 | 40.1 | 53.4 | 0.0 | 101.2 | 55.4 | 88.6 | 71.1 | 189 | 1.3 | +0.011 | 104.9 | 56.2 |
| 043 | 70000 | 5.08 | 0 → −5 | 49.6 | 28.4 | 40.1 | 52.4 | 0.0 | 100.6 | 57.3 | 77.7 | 63.2 | 165 | 2.0 | −0.039 | 115.4 | 49.3 |
| 043 | 70000 | 5.08 | −5 → 0 | 49.6 | 31.4 | 40.2 | 54.4 | 0.0 | 101.1 | 56.4 | 85.6 | 69.4 | 160 | 1.1 | −0.010 | 108.8 | 54.1 |
| 044 | 100000 | 5.08 | 0 → +5 | 34.7 | 24.7 | 28.0 | 39.2 | 0.0 | 143.5 | 53.3 | 77.4 | 62.7 | 949 | 2.8 | 0.000 | 101.8 | 52.7 |
| 044 | 100000 | 5.08 | +5 → 0 | 34.7 | 26.7 | 28.0 | 41.2 | 0.0 | 143.7 | 58.9 | 79.5 | 61.0 | 155 | 1.1 | −0.011 | 107.8 | 52.8 |
| 044 | 100000 | 5.08 | 0 → −5 | 34.7 | 22.6 | 28.0 | 37.2 | 0.0 | 143.8 | 50.6 | 77.0 | 63.8 | 162 | 1.6 | −0.012 | 97.6 | 54.3 |
| 044 | 100000 | 5.08 | −5 → 0 | 34.7 | 23.6 | 28.0 | 39.2 | 0.0 | 144.5 | 52.3 | 75.1 | 61.9 | 148 | 1.1 | +0.011 | 131.7 | 51.5 |
| 045 | 140000 | 5.08 | 0 → +5 | 24.8 | 15.8 | 19.9 | 27.3 | 0.0 | 201.9 | 45.9 | 65.7 | 63.4 | 903 | 2.4 | +0.007 | 118.8 | 49.9 |
| 045 | 140000 | 5.08 | +5 → 0 | 24.8 | 20.7 | 19.9 | 32.3 | 0.0 | 204.3 | 54.8 | 73.2 | 56.6 | 148 | 1.2 | +0.002 | 142.2 | 52.5 |
| 045 | 140000 | 5.08 | 0 → −5 | 24.8 | 15.8 | 20.0 | 25.3 | 0.0 | 201.8 | 46.2 | 65.5 | 58.1 | 122 | 1.7 | −0.028 | 141.1 | 49.8 |
| 045 | 140000 | 5.08 | −5 → 0 | 24.8 | 15.7 | 19.9 | 27.3 | 0.0 | 202.1 | 48.8 | 68.2 | 57.7 | 138 | 1.2 | +0.001 | 124.3 | 52.4 |
| 046 | 200000 | 5.08 | 0 → +5 | 17.4 | 13.4 | 14.1 | 21.7 | 0.0 | 288.0 | 48.5 | 65.2 | 61.2 | 794 | 2.4 | +0.026 | 123.0 | 51.8 |
| 046 | 200000 | 5.08 | +5 → 0 | 17.4 | 14.4 | 14.1 | 20.7 | 0.0 | 288.1 | 48.6 | 67.2 | 56.8 | 143 | 1.3 | −0.001 | 142.7 | 52.8 |
| 046 | 200000 | 5.08 | 0 → −5 | 17.4 | 18.4 | 13.9 | 25.7 | 0.0 | 287.6 | 57.5 | 74.8 | 53.5 | 156 | 1.8 | −0.025 | 117.9 | 56.4 |
| 046 | 200000 | 5.08 | −5 → 0 | 17.4 | 13.4 | 14.1 | 21.7 | 0.0 | 287.1 | 48.1 | 70.7 | 60.5 | 140 | 1.4 | +0.013 | 122.3 | 57.3 |
| 047 | 100000 | 8.08 | 0 → +8 | 55.6 | 33.3 | 44.8 | 57.4 | 0.0 | 144.2 | 55.1 | 93.8 | 78.9 | 914 | 4.1 | +0.013 | 141.0 | 60.5 |
| 047 | 100000 | 8.08 | +8 → 0 | 55.6 | 31.3 | 44.8 | 56.4 | 0.0 | 143.8 | 55.9 | 89.9 | 75.7 | 178 | 1.1 | −0.010 | 117.3 | 58.6 |
| 047 | 100000 | 8.08 | 0 → −8 | 55.6 | 32.3 | 44.8 | 58.4 | 0.0 | 144.0 | 56.8 | 90.8 | 69.1 | 935 | 2.3 | −0.092 | 119.5 | 58.5 |
| 047 | 100000 | 8.08 | −8 → 0 | 55.6 | 31.3 | 44.8 | 57.4 | 0.0 | 143.8 | 55.4 | 85.6 | 72.9 | 173 | 0.9 | −0.006 | 146.2 | 54.3 |
| 048 | 200000 | 8.08 | 0 → +8 | 27.8 | 21.9 | 22.3 | 33.0 | 0.0 | 287.9 | 53.1 | 71.5 | 61.2 | 949 | 3.4 | −0.013 | 178.2 | 49.6 |
| 048 | 200000 | 8.08 | +8 → 0 | 27.8 | 16.9 | 22.3 | 29.0 | 0.0 | 288.0 | 48.2 | 70.0 | 62.5 | 157 | 0.6 | +0.007 | 249.0 | 53.0 |
| 048 | 200000 | 8.08 | 0 → −8 | 27.8 | 19.9 | 22.3 | 31.0 | 0.0 | 287.9 | 48.5 | 68.7 | 57.3 | 877 | 2.1 | −0.100 | 174.4 | 48.8 |
| 048 | 200000 | 8.08 | −8 → 0 | 27.8 | 17.0 | 22.3 | 30.0 | 0.0 | 288.1 | 48.8 | 68.1 | 56.9 | 145 | 1.0 | +0.017 | 196.1 | 51.2 |
| 049 | 100000 | 8.08 | 0 → +8 | 55.6 | 37.2 | 44.8 | 62.3 | 0.0 | 144.1 | 60.3 | 91.2 | 73.1 | 887 | 3.8 | +0.029 | 150.2 | 54.0 |
| 049 | 100000 | 8.08 | +8 → −8 | 111.1 | 61.2 | 89.5 | 112.3 | 0.0 | 144.7 | 63.3 | 116.7 | 101.1 | 199 | 1.1 | −0.095 | 181.9 | 55.5 |
| 049 | 100000 | 8.08 | −8 → +8 | 111.1 | 59.2 | 89.6 | 111.3 | 0.0 | 144.0 | 65.3 | 127.3 | 106.8 | 194 | 1.8 | +0.060 | 194.0 | 68.1 |
| 049 | 100000 | 8.08 | +8 → 0 | 55.6 | 36.2 | 44.8 | 62.3 | 0.0 | 144.6 | 59.0 | 89.8 | 68.7 | 179 | 0.9 | +0.006 | 125.0 | 53.6 |
| 050 | 150000 | 8.08 | 0 → +8 | 37.0 | 29.5 | 29.8 | 45.0 | 0.0 | 216.3 | 57.8 | 82.5 | 64.2 | 804 | 2.3 | +0.002 | 166.3 | 53.0 |
| 050 | 150000 | 8.08 | +8 → −8 | 74.1 | 45.2 | 59.6 | 79.9 | 0.0 | 216.2 | 61.5 | 96.4 | 77.2 | 169 | 1.1 | −0.113 | 243.3 | 51.3 |
| 050 | 150000 | 8.08 | −8 → +8 | 74.1 | 46.1 | 59.6 | 79.0 | 0.0 | 216.7 | 63.4 | 101.9 | 77.8 | 184 | 1.0 | +0.003 | 223.4 | 55.8 |
| 050 | 150000 | 8.08 | +8 → 0 | 37.0 | 27.6 | 29.8 | 44.9 | 0.0 | 216.0 | 56.4 | 80.2 | 64.3 | 149 | 0.7 | +0.003 | 150.7 | 52.6 |
| 051 | 200000 | 8.08 | 0 → +8 | 27.8 | 21.6 | 22.3 | 33.6 | 0.0 | 288.0 | 52.8 | 75.8 | 59.4 | 535 | 2.2 | −0.012 | 197.1 | 54.3 |
| 051 | 200000 | 8.08 | +8 → −8 | 55.6 | 36.5 | 44.7 | 62.6 | 0.0 | 288.2 | 57.7 | 89.5 | 69.8 | 154 | 1.1 | −0.087 | 283.5 | 53.0 |
| 051 | 200000 | 8.08 | −8 → +8 | 55.6 | 31.5 | 44.6 | 55.6 | 0.0 | 288.0 | 55.8 | 82.6 | 70.7 | 159 | 0.9 | +0.058 | 263.6 | 51.1 |
| 051 | 200000 | 8.08 | +8 → 0 | 27.8 | 23.5 | 22.3 | 36.6 | 0.0 | 287.7 | 52.2 | 75.7 | 60.0 | 155 | 0.9 | −0.013 | 145.2 | 52.1 |

_Bold: overshoot above 5 %. Arm settle values near the dwell length are not resolved (see section 2)._

### S02: hold, stream 20 ms, no low-pass, no lead

Hold at half the pose rate: about 7 ms more lag than S01 and the roughest pulse train of the whole test. Nothing gained.

**Table 9. S02 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 010 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.994 | −0.1 | 4.960 | −0.040 | −0.8 | 31.2 | −0.3 |

**Table 10. S02 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 010 | 19.6 | 75.9 | 27.3 | 1.66 | 2.72 | 0.365 | 0.093 | 16696 | 59510 | 3520 | 0 | −0.005 | rate cap bound |

### S03: interpolate over 10 ms, stream 10 ms, no low-pass, no lead

Interpolation over exactly one stream period. A pose that arrives late leaves the output waiting, so the pulse train is about 3 (rev 3) to 8 (rev 4) times rougher than with the 20 ms interval, for 9 ms less lag.

**Table 11. S03 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 012 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.996 | −0.1 | 4.995 | −0.005 | −0.1 | 31.4 | 0.0 |
| 071 | rev 4 | 200000 | 5.08 | 5.000 | 1 | 31.4 | 4.998 | 0.0 | 4.984 | −0.015 | −0.3 | 31.3 | −0.1 |

**Table 12. S03 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 012 | 17.4 | 73.6 | 26.5 | 1.62 | 3.26 | 0.318 | 0.099 | 5112 | 31667 | 204 | 0 | +0.001 | rate cap bound |
| 071 | 14.5 | 74.3 | 26.8 | 1.62 | 3.06 | 0.252 | 0.120 | 10212 | 46000 | 0 | 0 | −0.004 | — |

### S04: interpolate over 20 ms, stream 10 ms, no low-pass, no lead (baseline)

The reference. Interpolating over two stream periods gives the smoothest unfiltered pulse train and no cap-bound ticks on a sine in rev 4, at the price of 23 to 26 ms of engine lag and an amplitude that falls with frequency. Runs 062–064 (8° at 3 to 5 Hz, rev 3) show cap-bound ticks although the requested peak speed is below the cap: rev 3 issued each interval's steps in bursts, which rev 4 spreads evenly.

**Table 13. S04 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 013 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.980 | −0.4 | 4.978 | −0.022 | −0.4 | 31.3 | −0.1 |
| 020 | rev 3 | 100000 | 2.08 | 2.000 | 0.5 | 6.3 | 1.998 | −0.1 | 2.041 | +0.040 | +2.0 | 6.4 | +0.1 |
| 021 | rev 3 | 100000 | 2.08 | 2.000 | 1 | 12.6 | 1.992 | −0.4 | 2.022 | +0.022 | +1.1 | 12.7 | +0.1 |
| 022 | rev 3 | 100000 | 2.08 | 2.000 | 2 | 25.1 | 1.965 | −1.8 | 1.919 | −0.081 | −4.1 | 24.1 | −1.0 |
| 023 | rev 3 | 100000 | 2.08 | 2.000 | 3 | 37.7 | 1.928 | −3.6 | 1.784 | −0.216 | **−10.8** | 33.6 | −4.1 |
| 024 | rev 3 | 100000 | 2.08 | 2.000 | 4 | 50.3 | 1.884 | −5.8 | 1.650 | −0.351 | **−17.5** | 41.5 | −8.8 |
| 025 | rev 3 | 100000 | 1.08 | 0.999 | 2 | 12.6 | 0.983 | −1.6 | 0.972 | −0.027 | −2.7 | 12.2 | −0.3 |
| 026 | rev 3 | 100000 | 1.08 | 0.999 | 4 | 25.1 | 0.939 | −6.1 | 0.828 | −0.171 | **−17.1** | 20.8 | −4.3 |
| 027 | rev 3 | 100000 | 1.08 | 0.999 | 5 | 31.4 | 0.907 | −9.3 | 0.745 | −0.255 | **−25.5** | 23.4 | −8.0 |
| 028 | rev 3 | 100000 | 1.08 | 0.999 | 6 | 37.7 | 0.873 | −12.6 | 0.673 | −0.326 | **−32.6** | 25.4 | −12.3 |
| 029 | rev 3 | 100000 | 1.08 | 0.999 | 8 | 50.2 | 0.814 | −18.5 | 0.546 | −0.453 | **−45.3** | 27.5 | −22.8 |
| 030 | rev 3 | 100000 | 1.08 | 0.999 | 10 | 62.8 | 0.726 | −27.4 | 0.436 | −0.564 | **−56.4** | 27.4 | −35.4 |
| 060 | rev 3 | 200000 | 8.08 | 8.001 | 1 | 50.3 | 7.967 | −0.4 | 7.963 | −0.038 | −0.5 | 50.0 | −0.2 |
| 061 | rev 3 | 200000 | 8.08 | 8.001 | 2 | 100.5 | 7.866 | −1.7 | 7.516 | −0.485 | **−6.1** | 94.4 | −6.1 |
| 062 | rev 3 | 200000 | 8.08 | 8.001 | 3 | 150.8 | 7.715 | −3.6 | 7.054 | −0.946 | **−11.8** | 133.0 | −17.8 |
| 063 | rev 3 | 200000 | 8.08 | 8.001 | 4 | 201.1 | 7.489 | −6.4 | 6.388 | −1.613 | **−20.2** | 160.5 | −40.5 |
| 064 | rev 3 | 200000 | 8.08 | 8.001 | 5 | 251.3 | 7.252 | −9.4 | 5.802 | −2.198 | **−27.5** | 182.3 | −69.1 |
| 070 | rev 4 | 200000 | 5.08 | 5.000 | 1 | 31.4 | 4.987 | −0.3 | 4.972 | −0.027 | −0.5 | 31.2 | −0.2 |

**Table 14. S04 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 013 | 26.0 | 82.4 | 29.7 | 1.81 | 3.07 | 0.473 | 0.089 | 1905 | 26500 | 0 | 0 | −0.002 | — |
| 020 | 25.2 | 82.3 | 14.8 | 0.37 | 0.62 | 0.082 | 0.033 | 385 | 5430 | 0 | 0 | −0.006 | — |
| 021 | 25.9 | 83.2 | 29.9 | 0.74 | 1.21 | 0.178 | 0.041 | 757 | 10406 | 0 | 0 | −0.004 | — |
| 022 | 26.0 | 82.3 | 59.2 | 1.37 | 2.19 | 0.363 | 0.047 | 1778 | 21250 | 0 | 0 | −0.004 | — |
| 023 | 26.0 | 81.6 | 88.1 | 1.86 | 2.84 | 0.541 | 0.100 | 2650 | 31000 | 0 | 0 | −0.001 | arm amplitude off by more than 5 % |
| 024 | 25.8 | 79.7 | 114.8 | 2.18 | 3.33 | 0.706 | 0.074 | 3592 | 40490 | 0 | 0 | +0.007 | arm amplitude off by more than 5 % |
| 025 | 25.8 | 82.7 | 59.6 | 0.69 | 1.11 | 0.179 | 0.037 | 864 | 10524 | 0 | 0 | +0.003 | — |
| 026 | 25.7 | 80.4 | 115.7 | 1.10 | 1.69 | 0.351 | 0.045 | 1768 | 20250 | 0 | 0 | +0.007 | arm amplitude off by more than 5 % |
| 027 | 25.4 | 78.8 | 141.9 | 1.17 | 1.76 | 0.424 | 0.047 | 2315 | 24268 | 0 | 0 | +0.001 | arm amplitude off by more than 5 % |
| 028 | 25.2 | 77.4 | 167.2 | 1.18 | 1.74 | 0.492 | 0.053 | 2855 | 28707 | 0 | 0 | −0.005 | arm amplitude off by more than 5 % |
| 029 | 24.6 | 74.7 | 215.2 | 1.05 | 1.57 | 0.605 | 0.067 | 4099 | 34776 | 0 | 0 | +0.002 | arm amplitude off by more than 5 %; lag unwrapped by one period |
| 030 | 23.8 | 72.6 | 261.5 | 0.81 | 1.24 | 0.683 | 0.058 | 5140 | 38000 | 0 | 0 | −0.002 | arm amplitude off by more than 5 %; lag unwrapped by one period |
| 060 | 26.6 | 83.5 | 30.1 | 2.93 | 4.53 | 0.730 | 0.114 | 3254 | 42600 | 0 | 0 | −0.012 | — |
| 061 | 26.2 | 82.8 | 59.6 | 5.48 | 8.38 | 1.502 | 0.336 | 7077 | 84021 | 0 | 0 | +0.011 | arm amplitude off by more than 5 % |
| 062 | 26.1 | 81.3 | 87.8 | 7.40 | 11.61 | 2.174 | 0.254 | 11275 | 125000 | 651 | 0 | −0.009 | arm amplitude off by more than 5 %; rate cap bound |
| 063 | 26.3 | 80.9 | 116.5 | 8.70 | 12.85 | 2.891 | 0.355 | 16437 | 162225 | 1447 | 0 | +0.003 | arm amplitude off by more than 5 %; rate cap bound |
| 064 | 25.7 | 78.5 | 141.4 | 9.22 | 13.25 | 3.490 | 0.297 | 19351 | 194139 | 1704 | 0 | +0.006 | arm amplitude off by more than 5 %; rate cap bound |
| 070 | 23.2 | 81.8 | 29.4 | 1.78 | 2.89 | 0.399 | 0.085 | 1265 | 25025 | 0 | 0 | +0.002 | — |

**Table 15. S04 step runs: every edge**

| Run | Rate cap (pps) | Window (±°) | Requested edge (°) | Ramp at cap (ms) | Engine t50 (ms) | Engine rise (ms) | Engine settle (ms) | Engine overshoot (%) | Engine peak (°/s) | Arm delay (ms) | Arm t50 (ms) | Arm rise (ms) | Arm settle (ms) | Arm overshoot (%) | Arm final error (°) | Arm peak (°/s) | Arm t50 − engine t50 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 131 | 200000 | 5.08 | 0 → +5 | 17.4 | 14.4 | 24.8 | 51.0 | 0.0 | 276.6 | 53.2 | 70.5 | 59.3 | 978 | 2.2 | −0.024 | 118.8 | 56.1 |
| 131 | 200000 | 5.08 | +5 → 0 | 17.4 | 14.7 | 25.4 | 50.0 | 0.0 | 271.5 | 59.4 | 80.5 | 69.7 | 199 | 1.0 | −0.010 | 91.7 | 65.8 |
| 131 | 200000 | 5.08 | 0 → −5 | 17.4 | 13.6 | 26.6 | 49.0 | 0.0 | 271.7 | 81.5 | 96.5 | 59.5 | 169 | 1.9 | +0.004 | 101.1 | 82.9 |
| 131 | 200000 | 5.08 | −5 → 0 | 17.4 | 16.9 | 24.7 | 48.0 | 0.0 | 287.9 | 50.2 | 81.2 | 64.8 | 150 | 1.4 | +0.005 | 126.5 | 64.2 |

_Bold: overshoot above 5 %. Arm settle values near the dwell length are not resolved (see section 2)._

### S05: interpolate over 20 ms, stream 20 ms, no low-pass, no lead

S04 at half the pose rate. Indistinguishable from S04 at 1 Hz (lag +1 ms).

**Table 16. S05 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 014 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.992 | −0.2 | 4.970 | −0.030 | −0.6 | 31.2 | −0.2 |

**Table 17. S05 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 014 | 26.9 | 82.8 | 29.8 | 1.81 | 2.75 | 0.490 | 0.059 | 2212 | 28667 | 1 | 0 | +0.002 | rate cap bound |

### S06: hold, stream 10 ms, low-pass 20 Hz, no lead

Hold with a 20 Hz low-pass: about 3 ms less engine lag than the baseline interpolation at 1 Hz and about the same smoothness.

**Table 18. S06 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 015 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.998 | 0.0 | 4.985 | −0.015 | −0.3 | 31.3 | −0.1 |

**Table 19. S06 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 015 | 22.6 | 78.5 | 28.3 | 1.72 | 2.56 | 0.413 | 0.051 | 2109 | 28324 | 0 | 0 | +0.010 | — |

### S07: hold, stream 10 ms, low-pass 10 Hz, no lead

Hold with a 10 Hz low-pass: the smoothest pulse train of the test and the largest lag.

**Table 20. S07 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 016 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.996 | −0.1 | 4.970 | −0.030 | −0.6 | 31.2 | −0.2 |

**Table 21. S07 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 016 | 33.9 | 90.0 | 32.4 | 1.96 | 2.95 | 0.617 | 0.058 | 663 | 23686 | 0 | 0 | +0.002 | — |

### S08: interpolate over 10 ms, stream 10 ms, low-pass 40 Hz, no lead

The 10 ms interpolation of S03 smoothed by a 40 Hz low-pass: lag and ripple land between S03 and S04.

**Table 22. S08 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 017 | rev 3 | 60000 | 5.08 | 5.000 | 1 | 31.4 | 4.996 | −0.1 | 4.987 | −0.013 | −0.3 | 31.3 | −0.1 |

**Table 23. S08 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 017 | 22.6 | 78.7 | 28.3 | 1.73 | 2.60 | 0.412 | 0.050 | 2971 | 30005 | 42 | 0 | +0.006 | rate cap bound |

### S09: interpolate over 20 ms, stream 10 ms, no low-pass, lead 10 ms (rate smoothing 4 ms)

Baseline plus 10 ms of lead: 10 ms less lag at the engine and the arm, ripple roughly tripled.

**Table 24. S09 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 072 | rev 4 | 200000 | 5.09 | 5.000 | 1 | 31.4 | 5.006 | +0.1 | 4.955 | −0.044 | −0.9 | 31.1 | −0.3 |

**Table 25. S09 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 072 | 13.3 | 71.8 | 25.9 | 1.58 | 3.17 | 0.231 | 0.118 | 3662 | 30400 | 0 | 0 | +0.005 | — |

### S10: interpolate over 20 ms, stream 10 ms, no low-pass, lead 20 ms (rate smoothing 4 ms)

Baseline plus 20 ms of lead. Lag is flat near 60 ms from 1 to 10 Hz. The lead is shorter than the drive lag plus the interpolation lag, so the arm amplitude still falls from 6 Hz up.

**Table 26. S10 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 073 | rev 4 | 200000 | 5.12 | 5.000 | 1 | 31.4 | 5.042 | +0.8 | 5.022 | +0.022 | +0.4 | 31.6 | +0.1 |
| 080 | rev 4 | 200000 | 2.10 | 2.000 | 1 | 12.6 | 2.017 | +0.9 | 2.050 | +0.049 | +2.5 | 12.9 | +0.3 |
| 081 | rev 4 | 200000 | 2.14 | 2.000 | 2 | 25.1 | 2.069 | +3.4 | 2.031 | +0.031 | +1.6 | 25.5 | +0.4 |
| 082 | rev 4 | 200000 | 2.32 | 2.000 | 4 | 50.3 | 2.241 | +12.1 | 1.948 | −0.052 | −2.6 | 49.0 | −1.3 |
| 083 | rev 4 | 200000 | 2.58 | 2.000 | 6 | 75.4 | 2.460 | +23.0 | 1.859 | −0.142 | **−7.1** | 70.1 | −5.3 |
| 084 | rev 4 | 200000 | 1.50 | 0.999 | 8 | 50.2 | 1.336 | +33.7 | 0.889 | −0.110 | **−11.0** | 44.7 | −5.5 |
| 085 | rev 4 | 200000 | 1.68 | 0.999 | 10 | 62.8 | 1.441 | +44.1 | 0.831 | −0.168 | **−16.9** | 52.2 | −10.6 |

**Table 27. S10 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 073 | 3.6 | 61.6 | 22.2 | 1.36 | 2.22 | 0.073 | 0.072 | 6719 | 42783 | 0 | 0 | −0.003 | — |
| 080 | 3.2 | 62.3 | 22.4 | 0.56 | 1.07 | 0.025 | 0.056 | 3035 | 17237 | 0 | 0 | −0.005 | — |
| 081 | 3.5 | 60.4 | 43.5 | 1.06 | 1.75 | 0.065 | 0.060 | 5177 | 32333 | 0 | 0 | −0.005 | — |
| 082 | 5.2 | 59.4 | 85.5 | 1.90 | 3.20 | 0.215 | 0.096 | 12454 | 67045 | 0 | 18 | 0.000 | window clamped |
| 083 | 7.6 | 60.0 | 129.5 | 2.48 | 3.75 | 0.503 | 0.145 | 30023 | 133799 | 0 | 61 | −0.005 | arm amplitude off by more than 5 %; window clamped |
| 084 | 9.1 | 59.5 | 171.5 | 1.33 | 1.96 | 0.398 | 0.090 | 21532 | 95000 | 0 | 29 | +0.002 | arm amplitude off by more than 5 %; window clamped |
| 085 | 10.9 | 60.7 | 218.5 | 1.23 | 1.85 | 0.580 | 0.124 | 30486 | 132198 | 0 | 22 | +0.010 | arm amplitude off by more than 5 %; window clamped |

### S11: interpolate over 20 ms, stream 10 ms, no low-pass, lead 30 ms (rate smoothing 4 ms)

Baseline plus 30 ms of lead: over-compensated. The arm exceeds the request by about 10 % from 4 to 8 Hz, the engine demand nearly doubles at 10 Hz, and cap-bound ticks appear at 1–2° amplitudes.

**Table 28. S11 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 074 | rev 4 | 200000 | 5.17 | 5.000 | 1 | 31.4 | 5.101 | +2.0 | 5.060 | +0.060 | +1.2 | 31.8 | +0.4 |
| 086 | rev 4 | 200000 | 2.12 | 2.000 | 1 | 12.6 | 2.040 | +2.0 | 2.072 | +0.072 | +3.6 | 13.0 | +0.5 |
| 087 | rev 4 | 200000 | 2.22 | 2.000 | 2 | 25.1 | 2.156 | +7.8 | 2.104 | +0.104 | **+5.2** | 26.4 | +1.3 |
| 088 | rev 4 | 200000 | 2.58 | 2.000 | 4 | 50.3 | 2.527 | +26.3 | 2.192 | +0.192 | **+9.6** | 55.1 | +4.8 |
| 089 | rev 4 | 200000 | 3.10 | 2.000 | 6 | 75.4 | 2.966 | +48.3 | 2.227 | +0.227 | **+11.4** | 84.0 | +8.6 |
| 090 | rev 4 | 200000 | 1.89 | 0.999 | 8 | 50.2 | 1.693 | +69.4 | 1.122 | +0.122 | **+12.2** | 56.4 | +6.1 |
| 091 | rev 4 | 200000 | 2.21 | 0.999 | 10 | 62.8 | 1.836 | +83.8 | 1.040 | +0.040 | +4.0 | 65.3 | +2.5 |

**Table 29. S11 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 074 | −6.2 | 51.7 | 18.6 | 1.15 | 1.88 | 0.127 | 0.081 | 8738 | 48000 | 0 | 0 | +0.004 | — |
| 086 | −6.4 | 52.2 | 18.8 | 0.47 | 0.79 | 0.051 | 0.045 | 4222 | 25000 | 0 | 0 | +0.005 | — |
| 087 | −4.8 | 51.7 | 37.2 | 0.93 | 1.51 | 0.116 | 0.053 | 10658 | 45000 | 0 | 11 | +0.002 | arm amplitude off by more than 5 %; window clamped |
| 088 | −0.8 | 54.6 | 78.6 | 1.87 | 3.70 | 0.312 | 0.207 | 21994 | 93031 | 11 | 86 | −0.003 | arm amplitude off by more than 5 %; rate cap bound; window clamped |
| 089 | 2.8 | 55.5 | 119.9 | 2.59 | 3.85 | 0.643 | 0.178 | 32716 | 144072 | 11 | 82 | +0.001 | arm amplitude off by more than 5 %; rate cap bound; window clamped |
| 090 | 6.0 | 56.9 | 163.7 | 1.49 | 2.17 | 0.508 | 0.122 | 31361 | 123000 | 0 | 50 | −0.013 | arm amplitude off by more than 5 %; window clamped |
| 091 | 8.1 | 57.4 | 206.5 | 1.41 | 2.10 | 0.686 | 0.151 | 39376 | 167084 | 31 | 7 | +0.007 | rate cap bound; window clamped |

### S12: interpolate over 15 ms, stream 10 ms, low-pass 40 Hz, lead 24 ms (rate smoothing 4 ms) (tune A)

The recommended setting. Sine: lag 57 to 61 ms and amplitude within about 6 % at every point tested, including 8° at 1 to 3 Hz and 30 s at 8° 2 Hz. Runs 123–126 were sized to sit at the rate ceiling and show cap-bound ticks with the arm still on amplitude. Steps: the lead makes the engine overshoot a step edge. With the tool's default window just above the step (runs 130, 132), the window stops it on outward edges at 6.6 to 9.0 % of the step, and on edges that return to zero the engine count runs 1.7 to 2.2° past zero. With the window opened to the full ±10° (runs 140–143) nothing bounds it and the engine count runs 1.6 to 2.5° past the target on every edge, about the same for a 2° and a 5° step. The drive lag absorbs it: the arm overshoot stays at or below 0.17° (8.4 % of a 2° step) in all six runs. Section 7 compares the two windows.

**Table 30. S12 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | rev 4 | 200000 | 5.29 | 5.000 | 1 | 31.4 | 5.072 | +1.5 | 5.045 | +0.045 | +0.9 | 31.7 | +0.3 |
| 110 | rev 4 | 200000 | 2.16 | 2.000 | 1 | 12.6 | 2.030 | +1.5 | 2.049 | +0.049 | +2.5 | 12.9 | +0.3 |
| 111 | rev 4 | 200000 | 2.23 | 2.000 | 2 | 25.1 | 2.115 | +5.7 | 2.064 | +0.064 | +3.2 | 25.9 | +0.8 |
| 112 | rev 4 | 200000 | 2.49 | 2.000 | 4 | 50.3 | 2.416 | +20.8 | 2.096 | +0.096 | +4.8 | 52.7 | +2.4 |
| 113 | rev 4 | 200000 | 2.86 | 2.000 | 6 | 75.4 | 2.817 | +40.9 | 2.119 | +0.119 | **+5.9** | 79.9 | +4.5 |
| 114 | rev 4 | 200000 | 1.69 | 0.999 | 8 | 50.2 | 1.634 | +63.5 | 1.062 | +0.063 | **+6.3** | 53.4 | +3.2 |
| 115 | rev 4 | 200000 | 1.94 | 0.999 | 10 | 62.8 | 1.837 | +83.8 | 1.045 | +0.046 | +4.6 | 65.7 | +2.9 |
| 120 | rev 4 | 200000 | 8.61 | 8.001 | 1 | 50.3 | 8.119 | +1.5 | 8.037 | +0.037 | +0.5 | 50.5 | +0.2 |
| 121 | rev 4 | 200000 | 8.99 | 8.001 | 2 | 100.5 | 8.463 | +5.8 | 8.085 | +0.084 | +1.1 | 101.6 | +1.1 |
| 122 | rev 4 | 200000 | 9.58 | 8.001 | 3 | 150.8 | 9.001 | +12.5 | 8.146 | +0.145 | +1.8 | 153.5 | +2.7 |
| 123 | rev 4 | 200000 | 9.71 | 7.500 | 4 | 188.5 | 9.071 | +21.0 | 7.762 | +0.262 | +3.5 | 195.1 | +6.6 |
| 124 | rev 4 | 200000 | 8.47 | 6.000 | 5 | 188.5 | 7.835 | +30.6 | 6.235 | +0.235 | +3.9 | 195.9 | +7.4 |
| 125 | rev 4 | 200000 | 5.52 | 3.000 | 8 | 150.8 | 4.875 | +62.5 | 3.056 | +0.057 | +1.9 | 153.6 | +2.8 |
| 126 | rev 4 | 200000 | 4.75 | 2.200 | 10 | 138.3 | 4.039 | +83.5 | 2.267 | +0.067 | +3.0 | 142.4 | +4.2 |
| 127 | rev 4 | 200000 | 8.99 | 8.001 | 2 | 100.5 | 8.458 | +5.7 | 8.102 | +0.101 | +1.3 | 101.8 | +1.3 |

**Table 31. S12 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 100 | −0.2 | 57.3 | 20.6 | 1.28 | 2.02 | 0.046 | 0.065 | 3678 | 37970 | 0 | 0 | +0.008 | — |
| 110 | −0.4 | 57.6 | 20.7 | 0.52 | 0.86 | 0.018 | 0.046 | 1315 | 14493 | 0 | 0 | 0.000 | — |
| 111 | 0.9 | 57.7 | 41.5 | 1.02 | 1.60 | 0.068 | 0.060 | 3753 | 32688 | 0 | 0 | −0.015 | — |
| 112 | 3.6 | 58.3 | 84.0 | 1.94 | 3.16 | 0.268 | 0.101 | 8182 | 59333 | 0 | 6 | +0.001 | window clamped |
| 113 | 6.3 | 58.7 | 126.9 | 2.61 | 3.83 | 0.631 | 0.160 | 12018 | 100950 | 0 | 78 | +0.003 | arm amplitude off by more than 5 %; window clamped |
| 114 | 9.2 | 61.0 | 175.8 | 1.46 | 2.17 | 0.544 | 0.158 | 12407 | 88176 | 0 | 33 | +0.002 | arm amplitude off by more than 5 %; window clamped |
| 115 | 11.3 | 60.8 | 218.7 | 1.37 | 2.04 | 0.786 | 0.152 | 16037 | 109328 | 0 | 9 | −0.010 | window clamped |
| 120 | 0.3 | 58.7 | 21.1 | 2.07 | 3.47 | 0.080 | 0.136 | 8555 | 59788 | 0 | 0 | −0.003 | — |
| 121 | 1.1 | 58.3 | 42.0 | 4.08 | 8.17 | 0.290 | 0.301 | 16887 | 125843 | 0 | 0 | +0.006 | — |
| 122 | 2.2 | 59.5 | 64.2 | 6.13 | 10.58 | 0.618 | 0.558 | 26786 | 197000 | 0 | 0 | +0.003 | — |
| 123 | 3.4 | 57.7 | 83.1 | 7.20 | 11.18 | 1.005 | 0.394 | 29022 | 199667 | 188 | 0 | −0.003 | rate cap bound; issued rate at the cap |
| 124 | 5.4 | 58.8 | 105.8 | 6.91 | 11.69 | 1.272 | 0.381 | 39513 | 200000 | 918 | 0 | −0.006 | rate cap bound; issued rate at the cap |
| 125 | 9.1 | 60.2 | 173.5 | 4.34 | 6.22 | 1.608 | 0.558 | 33002 | 200000 | 457 | 0 | −0.004 | rate cap bound; issued rate at the cap |
| 126 | 11.5 | 59.6 | 214.7 | 3.02 | 4.43 | 1.746 | 0.183 | 36282 | 200000 | 871 | 0 | +0.005 | rate cap bound; issued rate at the cap |
| 127 | 0.7 | 56.6 | 40.8 | 3.97 | 6.48 | 0.331 | 0.150 | 6438 | 100925 | 0 | 0 | −0.015 | — |

**Table 32. S12 step runs: every edge**

| Run | Rate cap (pps) | Window (±°) | Requested edge (°) | Ramp at cap (ms) | Engine t50 (ms) | Engine rise (ms) | Engine settle (ms) | Engine overshoot (%) | Engine peak (°/s) | Arm delay (ms) | Arm t50 (ms) | Arm rise (ms) | Arm settle (ms) | Arm overshoot (%) | Arm final error (°) | Arm peak (°/s) | Arm t50 − engine t50 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 130 | 200000 | 2.18 | 0 → +2 | 6.9 | 14.0 | 5.7 | 44.1 | **9.0** | 280.6 | 56.1 | 67.2 | 36.5 | 955 | **7.5** | +0.048 | 73.2 | 53.2 |
| 130 | 200000 | 2.18 | +2 → 0 | 6.9 | 13.9 | 6.1 | 46.1 | **108.9** | 288.0 | 45.0 | 59.0 | 25.7 | 960 | 4.9 | −0.012 | 68.1 | 45.0 |
| 130 | 200000 | 2.18 | 0 → −2 | 6.9 | 11.9 | 6.1 | 36.1 | **9.0** | 277.9 | 48.5 | 59.8 | 44.9 | 923 | 3.5 | −0.027 | 79.8 | 47.9 |
| 130 | 200000 | 2.18 | −2 → 0 | 6.9 | 12.0 | 6.2 | 38.1 | **108.9** | 287.3 | 44.3 | 57.0 | 22.4 | 979 | **5.1** | +0.004 | 81.4 | 45.0 |
| 132 | 200000 | 5.33 | 0 → +5 | 17.4 | 17.3 | 13.9 | 45.5 | **6.6** | 288.2 | 53.4 | 74.1 | 59.8 | 954 | 2.0 | −0.056 | 108.6 | 56.9 |
| 132 | 200000 | 5.33 | +5 → 0 | 17.4 | 20.9 | 14.1 | 47.5 | **33.7** | 288.6 | 54.8 | 73.9 | 56.0 | 155 | 1.0 | +0.009 | 138.4 | 53.0 |
| 132 | 200000 | 5.33 | 0 → −5 | 17.4 | 15.4 | 13.9 | 37.5 | **6.6** | 288.0 | 50.7 | 74.5 | 54.4 | 431 | 2.1 | −0.020 | 144.2 | 59.0 |
| 132 | 200000 | 5.33 | −5 → 0 | 17.4 | 15.5 | 14.1 | 36.5 | **36.1** | 287.8 | 48.0 | 64.7 | 56.1 | 133 | 1.6 | +0.006 | 132.0 | 49.2 |
| 140 | 200000 | 10.00 | 0 → +2 | 6.9 | 13.0 | 6.1 | 45.2 | **89.2** | 287.0 | 40.5 | 53.8 | 29.1 | 948 | **8.2** | +0.059 | 51.6 | 40.7 |
| 140 | 200000 | 10.00 | +2 → 0 | 6.9 | 10.8 | 6.4 | 38.2 | **126.9** | 287.9 | 44.9 | 54.4 | 19.0 | 873 | 4.7 | −0.002 | 47.9 | 43.6 |
| 140 | 200000 | 10.00 | 0 → −2 | 6.9 | 13.9 | 6.0 | 46.2 | **100.0** | 287.8 | 38.0 | 56.8 | 29.0 | 857 | 3.5 | −0.025 | 49.9 | 43.0 |
| 140 | 200000 | 10.00 | −2 → 0 | 6.9 | 13.9 | 6.4 | 45.2 | **97.5** | 287.5 | 41.3 | 59.0 | 27.7 | 967 | 3.2 | +0.026 | 55.8 | 45.1 |
| 141 | 200000 | 10.00 | 0 → +5 | 17.4 | 14.6 | 14.0 | 39.2 | **39.4** | 288.2 | 43.7 | 65.1 | 50.1 | 951 | 2.1 | −0.086 | 102.5 | 50.5 |
| 141 | 200000 | 10.00 | +5 → 0 | 17.4 | 16.2 | 13.9 | 38.2 | **41.9** | 287.8 | 45.1 | 62.7 | 53.6 | 129 | 1.5 | −0.004 | 92.7 | 46.5 |
| 141 | 200000 | 10.00 | 0 → −5 | 17.4 | 15.7 | 14.0 | 43.2 | **38.8** | 288.1 | 43.2 | 64.2 | 47.9 | 133 | 1.8 | −0.009 | 93.7 | 48.5 |
| 141 | 200000 | 10.00 | −5 → 0 | 17.4 | 14.8 | 14.0 | 39.2 | **38.7** | 288.7 | 41.5 | 61.3 | 51.7 | 128 | 1.6 | −0.015 | 89.6 | 46.6 |
| 142 | 200000 | 10.00 | 0 → +2 | 6.9 | 13.1 | 5.9 | 39.9 | **120.1** | 288.4 | 52.4 | 68.8 | 22.1 | 937 | **7.3** | +0.041 | 101.9 | 55.8 |
| 142 | 200000 | 10.00 | +2 → 0 | 6.9 | 16.2 | 6.2 | 47.9 | **103.4** | 287.1 | 57.5 | 66.1 | 16.7 | 913 | 3.6 | −0.008 | 111.8 | 49.8 |
| 142 | 200000 | 10.00 | 0 → −2 | 6.9 | 13.6 | 6.2 | 46.9 | **94.5** | 286.9 | 44.7 | 60.0 | 24.2 | 929 | **8.4** | −0.027 | 89.5 | 46.4 |
| 142 | 200000 | 10.00 | −2 → 0 | 6.9 | 15.4 | 6.3 | 45.9 | **98.2** | 287.6 | 54.6 | 64.6 | 18.7 | 863 | 4.4 | −0.002 | 101.7 | 49.2 |
| 143 | 200000 | 10.00 | 0 → +5 | 17.4 | 19.6 | 14.0 | 51.9 | **31.9** | 288.0 | 53.0 | 76.0 | 42.7 | 979 | 2.2 | −0.069 | 145.5 | 56.3 |
| 143 | 200000 | 10.00 | +5 → 0 | 17.4 | 17.8 | 14.1 | 47.9 | **39.9** | 288.0 | 72.4 | 81.5 | 23.8 | 144 | 1.3 | +0.007 | 227.2 | 63.7 |
| 143 | 200000 | 10.00 | 0 → −5 | 17.4 | 19.6 | 14.1 | 46.9 | **37.9** | 288.2 | 58.0 | 69.6 | 46.6 | 137 | 1.3 | +0.003 | 181.7 | 50.0 |
| 143 | 200000 | 10.00 | −5 → 0 | 17.4 | 15.4 | 14.0 | 39.9 | **38.9** | 288.5 | 50.3 | 66.9 | 47.5 | 138 | 1.7 | +0.011 | 126.7 | 51.5 |

_Bold: overshoot above 5 %. Arm settle values near the dwell length are not resolved (see section 2)._

### S13: interpolate over 15 ms, stream 10 ms, low-pass 30 Hz, lead 24 ms (rate smoothing 4 ms) (tune B)

Tune A with the low-pass at 30 Hz: the same at 1 Hz with slightly less ripple. Not swept in frequency.

**Table 33. S13 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 101 | rev 4 | 200000 | 5.29 | 5.000 | 1 | 31.4 | 5.074 | +1.5 | 5.008 | +0.008 | +0.2 | 31.5 | +0.1 |

**Table 34. S13 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 101 | 1.8 | 58.2 | 20.9 | 1.29 | 1.98 | 0.055 | 0.078 | 3057 | 30606 | 0 | 0 | 0.000 | — |

### S14: interpolate over 20 ms, stream 10 ms, low-pass 30 Hz, lead 30 ms (rate smoothing 4 ms) (tune C)

20 ms interpolation, 30 Hz low-pass and 30 ms of lead: the same at 1 Hz with the least ripple of the lead settings. Not swept in frequency.

**Table 35. S14 sine runs: requested and actual amplitude and speed**

| Run | FW | Rate cap (pps) | Window (±°) | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Engine amp (°) | Δ engine (%) | Arm amp (°) | Δ arm (°) | Δ arm (%) | Arm peak (°/s) | Δ peak (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 102 | rev 4 | 200000 | 5.32 | 5.000 | 1 | 31.4 | 5.101 | +2.0 | 5.034 | +0.034 | +0.7 | 31.6 | +0.2 |

**Table 36. S14 sine runs: timing, error and pulse train**

| Run | Engine lag (ms) | Arm lag (ms) | Arm phase (°) | Arm error rms (°) | Arm error max (°) | Engine error rms (°) | Arm shape residual (°) | Rate ripple rms (pps) | Peak issued (pps) | Cap-bound ticks | Window clamps | Home residual (°) | Notes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 102 | 1.4 | 57.8 | 20.8 | 1.29 | 2.08 | 0.063 | 0.084 | 2414 | 31019 | 0 | 0 | −0.002 | — |

## 7 Step response and speed

A step asks for an instant change, so the request cannot be met; the comparison is against the fastest ramp the rate cap allows (step size ÷ cap). Each run has four edges; the table gives the mean over edges of the same size and the worst overshoot and final error.

**Table 37. Step runs: requested step and cap against engine and arm response**

| Run | Setting | Edge size (°) | Rate cap (pps) | Window (±°) | Cap (°/s) | Ramp at cap (ms) | Engine t50 (ms) | Engine rise (ms) | Engine overshoot max (%) | Engine peak (°/s) | Arm t50 (ms) | Arm rise (ms) | Arm overshoot max (%) | Arm peak (°/s) | Arm final error max (°) | Arm t50 − engine t50 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 040 | S01 hold | 2 | 20000 | 2.08 | 29 | 69.5 | 42.2 | 57.9 | 0.0 | 29 | 96.8 | 75.9 | 7.0 | 35 | 0.065 | 54.6 |
| 041 | S01 hold | 5 | 20000 | 5.08 | 29 | 173.6 | 95.5 | 144.5 | 0.0 | 29 | 153.0 | 151.5 | 2.6 | 42 | 0.026 | 57.5 |
| 042 | S01 hold | 5 | 40000 | 5.08 | 58 | 86.8 | 52.7 | 70.8 | 0.0 | 58 | 113.2 | 103.2 | 2.8 | 81 | 0.025 | 60.5 |
| 043 | S01 hold | 5 | 70000 | 5.08 | 101 | 49.6 | 30.2 | 40.1 | 0.0 | 101 | 83.8 | 67.6 | 2.7 | 115 | 0.039 | 53.6 |
| 044 | S01 hold | 5 | 100000 | 5.08 | 144 | 34.7 | 24.4 | 28.0 | 0.0 | 144 | 77.2 | 62.4 | 2.8 | 132 | 0.012 | 52.9 |
| 045 | S01 hold | 5 | 140000 | 5.08 | 202 | 24.8 | 17.0 | 19.9 | 0.0 | 204 | 68.1 | 58.9 | 2.4 | 142 | 0.028 | 51.1 |
| 046 | S01 hold | 5 | 200000 | 5.08 | 288 | 17.4 | 14.9 | 14.1 | 0.0 | 288 | 69.5 | 58.0 | 2.4 | 143 | 0.026 | 54.6 |
| 047 | S01 hold | 8 | 100000 | 8.08 | 144 | 55.6 | 32.0 | 44.8 | 0.0 | 144 | 90.0 | 74.1 | 4.1 | 146 | 0.092 | 58.0 |
| 048 | S01 hold | 8 | 200000 | 8.08 | 288 | 27.8 | 18.9 | 22.3 | 0.0 | 288 | 69.6 | 59.5 | 3.4 | 249 | 0.100 | 50.6 |
| 049 | S01 hold | 8 | 100000 | 8.08 | 144 | 55.6 | 36.7 | 44.8 | 0.0 | 145 | 90.5 | 70.9 | 3.8 | 150 | 0.029 | 53.8 |
| 049 | S01 hold | 16 | 100000 | 8.08 | 144 | 111.1 | 60.2 | 89.6 | 0.0 | 145 | 122.0 | 104.0 | 1.8 | 194 | 0.095 | 61.8 |
| 050 | S01 hold | 8 | 150000 | 8.08 | 216 | 37.0 | 28.6 | 29.8 | 0.0 | 216 | 81.4 | 64.2 | 2.3 | 166 | 0.003 | 52.8 |
| 050 | S01 hold | 16 | 150000 | 8.08 | 216 | 74.1 | 45.7 | 59.6 | 0.0 | 217 | 99.2 | 77.5 | 1.1 | 243 | 0.113 | 53.5 |
| 051 | S01 hold | 8 | 200000 | 8.08 | 288 | 27.8 | 22.5 | 22.3 | 0.0 | 288 | 75.8 | 59.7 | 2.2 | 197 | 0.013 | 53.2 |
| 051 | S01 hold | 16 | 200000 | 8.08 | 288 | 55.6 | 34.0 | 44.6 | 0.0 | 288 | 86.1 | 70.2 | 1.1 | 283 | 0.087 | 52.1 |
| 130 | S12 tune A | 2 | 200000 | 2.18 | 288 | 6.9 | 13.0 | 6.0 | 108.9 | 288 | 60.7 | 32.4 | 7.5 | 81 | 0.048 | 47.8 |
| 131 | S04 baseline | 5 | 200000 | 5.08 | 288 | 17.4 | 14.9 | 25.4 | 0.0 | 288 | 82.2 | 63.3 | 2.2 | 127 | 0.024 | 67.2 |
| 132 | S12 tune A | 5 | 200000 | 5.33 | 288 | 17.4 | 17.3 | 14.0 | 36.1 | 289 | 71.8 | 56.6 | 2.1 | 144 | 0.056 | 54.5 |
| 140 | S12 tune A | 2 | 200000 | 10.00 | 288 | 6.9 | 12.9 | 6.2 | 126.9 | 288 | 56.0 | 26.2 | 8.2 | 56 | 0.059 | 43.1 |
| 141 | S12 tune A | 5 | 200000 | 10.00 | 288 | 17.4 | 15.3 | 14.0 | 41.9 | 289 | 63.3 | 50.8 | 2.1 | 102 | 0.086 | 48.0 |
| 142 | S12 tune A | 2 | 200000 | 10.00 | 288 | 6.9 | 14.6 | 6.1 | 120.1 | 288 | 64.9 | 20.4 | 8.4 | 112 | 0.041 | 50.3 |
| 143 | S12 tune A | 5 | 200000 | 10.00 | 288 | 17.4 | 18.1 | 14.0 | 39.9 | 289 | 73.5 | 40.2 | 2.2 | 227 | 0.069 | 55.4 |

![5° steps in hold mode (runs 041–046): time to half the step and 10–90 % rise against the rate cap, mean of four edges](figures/fig4-step-vs-rate-cap.svg)

_Figure 4. 5° steps in hold mode (runs 041–046): time to half the step and 10–90 % rise against the rate cap, mean of four edges. The engine follows the cap all the way; the arm stops gaining above about 200 °/s (140 000 pps)._

![First edge (0 to +5°) of four step runs at the 200 000 pps cap](figures/fig5-step-traces.svg)

_Figure 5. First edge (0 to +5°) of four step runs at the 200 000 pps cap. The engine reaches the step within about 25 ms in all four; the arm starts about 50 ms after the edge and rises in about 45 to 60 ms. With tune A the engine overshoots: to the window with the tool's default window (run 132), to 6.6° with the full ±10° window (run 143). The arm does not follow it._

- **The engine does what the cap allows.** In hold mode its 10–90 % rise tracks the ramp at cap from 145 ms at 20 000 pps to 14 ms at 200 000 pps, with no overshoot and zero final error.
- **The arm has a floor.** Arm rise goes 152, 103, 68, 62, 59, 58 ms over the same six caps. A first-order lag of 22.6 ms alone has a 10–90 % rise of 50 ms, so above 140 000 pps the edge is shaped by the drive.
- **The arm trails the engine by a near-constant amount:** arm t50 minus engine t50 has a median of 53.0 ms over all 76 edges, and 60 of them fall between 48 and 62 ms. The largest, 82.9 ms, is one edge of run 131 where the arm started late.
- **Fastest motion:** a 16° swing at the ceiling (run 051) had the engine at 288 °/s and the arm at 283 °/s by camera, overshoot 1.1 %, final error −0.087°.
- **Arm overshoot** is 0.6 to 4.1 % on 5° to 16° edges and up to 8.4 % on 2° edges, where 0.05° of camera noise is already 2.5 %.
- **Lead shortens the arm's rise only where it is free to overshoot.** With the default window, tune A (run 132) and the baseline (run 131) have a similar arm rise (57 and 63 ms): the engine is already at the rate ceiling during the edge. With the full window (runs 141, 143) the arm rise on 5° edges has a median of 48 ms. The comparison follows.

### Tune A steps: default window against the full ±10° window

The lead adds lead time × pose rate to the pose. A step interpolated over 15 ms is a pose rate of 133 °/s for 2° and 333 °/s for 5°, so 24 ms of lead asks for about 3° and 8° beyond the step while the edge lasts, before the low-pass and the rate smoothing round it off. Runs 130 and 132 used the tool's default window, which sits just above the step and cuts the led target off on outward edges. Runs 140 to 143 repeat the same steps with the window opened to the full ±10° (`--window-deg 10`), so only the rate cap limits how far the engine gets while the led target is ahead of it. Runs 142 and 143 repeat 140 and 141 with the arm measured on every camera frame.

**Table 38. Tune A step runs at 200 000 pps: requested step against engine and arm, by travel window**

| Run | Requested step (±°) | Window (±°) | Camera sample (ms) | Window clamps | Engine past target, outward edges (°) | Engine past target, return edges (°) | Engine count max / min (°) | Engine target max / min (°) | Arm overshoot max (°) | Arm overshoot max (%) | Arm rise (ms) | Arm t50 (ms) | Arm final error max (°) | Home residual (°) | Alarm word |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 130 | 2 | 2.18 | 10 | 60 | 0.18 | 2.18 | +2.18 / −2.18 | +2.18 / −2.18 | 0.15 | 7.5 | 22 to 45 | 57 to 67 | 0.048 | −0.003 | 0x00 |
| 140 | 2 | 10.00 | 20 | 0 | 1.78 to 2.00 | 1.95 to 2.54 | +3.78 / −4.00 | +3.79 / −4.09 | 0.16 | 8.2 | 19 to 29 | 54 to 59 | 0.059 | +0.011 | 0x00 |
| 142 | 2 | 10.00 | 10 | 0 | 1.89 to 2.40 | 1.96 to 2.07 | +4.40 / −3.89 | +4.87 / −4.04 | 0.17 | 8.4 | 17 to 24 | 60 to 69 | 0.041 | −0.011 | 0x00 |
| 132 | 5 | 5.33 | 11 | 69 | 0.33 | 1.69 to 1.80 | +5.33 / −5.33 | +5.33 / −5.33 | 0.11 | 2.1 | 54 to 60 | 65 to 74 | 0.056 | +0.008 | 0x00 |
| 141 | 5 | 10.00 | 20 | 16 | 1.94 to 1.97 | 1.94 to 2.09 | +6.97 / −6.94 | +10.00 / −10.00 | 0.11 | 2.1 | 48 to 54 | 61 to 65 | 0.086 | −0.001 | 0x00 |
| 143 | 5 | 10.00 | 10 | 12 | 1.59 to 1.90 | 1.95 to 2.00 | +6.59 / −6.90 | +10.00 / −10.00 | 0.11 | 2.2 | 24 to 48 | 67 to 82 | 0.069 | +0.008 | 0x00 |

_Engine past target is the engine overshoot of an edge in degrees. Engine count and engine target extremes are read from each run's `capture.csv` (one sample every 3 ms). Arm rise and t50 are the range over the four edges._

- **Unbounded, the engine count runs 1.6 to 2.5° past the target on every edge** (16 edges, outward and return, both step sizes). With the default window that happened only on return edges (1.7 to 2.2°). The overshoot is about the same for a 2° and a 5° step, which fits the rate cap limiting how far the engine gets before the lead term ends. The largest engine position was 6.97° on a 5° step.
- **The led target reached the ±10° window on the 5° step** (runs 141 and 143, 16 and 12 window clamps) and peaked at 4.87° on the 2° step. The travel window is the only bound on the led target.
- **The arm does not follow the overshoot.** Arm overshoot is at most 0.17° with the full window and 0.15° with the default one, both near the camera noise. Final error, home residual (within 0.011°) and the alarm word (`0x00`) are unchanged.
- **The arm's rise is shorter with the full window:** median 48 ms against 56 ms on 5° edges and 23 ms against 31 ms on 2° edges. The time to half the step shows no consistent change: 61 to 65 ms (run 141) and 67 to 82 ms (run 143) against 65 to 74 ms (run 132). Differences of a few milliseconds are below what a 10 ms camera sample resolves.
- **What this does not show:** the six-arm loaded case. Here the drive carried one unloaded arm, and reversing a 2° excursion at the rate ceiling cost it nothing measurable.

## 8 Limits found

**Table 39. Tune A at large amplitude: requested speed against what the engine had to issue**

| Run | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Δ engine (%) | Engine sine peak (°/s) | Engine peak as % of cap | Peak issued (pps) | Cap-bound ticks | Window clamps | Arm amp (°) | Δ arm (%) | Arm peak (°/s) | Arm lag (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 120 | 8.00 | 1 | 50.3 | +1.5 | 51.0 | 18 | 59788 | 0 | 0 | 8.037 | +0.5 | 50.5 | 58.7 |
| 121 | 8.00 | 2 | 100.5 | +5.8 | 106.3 | 37 | 125843 | 0 | 0 | 8.085 | +1.1 | 101.6 | 58.3 |
| 122 | 8.00 | 3 | 150.8 | +12.5 | 169.7 | 59 | 197000 | 0 | 0 | 8.146 | +1.8 | 153.5 | 59.5 |
| 123 | 7.50 | 4 | 188.5 | +21.0 | 228.0 | 79 | 199667 | 188 | 0 | 7.762 | +3.5 | 195.1 | 57.7 |
| 124 | 6.00 | 5 | 188.5 | +30.6 | 246.1 | 85 | 200000 | 918 | 0 | 6.235 | +3.9 | 195.9 | 58.8 |
| 125 | 3.00 | 8 | 150.8 | +62.5 | 245.0 | 85 | 200000 | 457 | 0 | 3.056 | +1.9 | 153.6 | 60.2 |
| 126 | 2.20 | 10 | 138.3 | +83.5 | 253.8 | 88 | 200000 | 871 | 0 | 2.267 | +3.0 | 142.4 | 59.6 |
| 127 (30 s) | 8.00 | 2 | 100.5 | +5.7 | 106.3 | 37 | 100925 | 0 | 0 | 8.102 | +1.3 | 101.8 | 56.6 |

**Table 40. Baseline at 8° (rev 3) for comparison**

| Run | Requested amp (°) | Freq (Hz) | Requested peak (°/s) | Δ engine (%) | Peak issued (pps) | Cap-bound ticks | Arm amp (°) | Δ arm (%) | Arm peak (°/s) | Arm lag (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 060 | 8.00 | 1 | 50.3 | −0.4 | 42600 | 0 | 7.963 | −0.5 | 50.0 | 83.5 |
| 061 | 8.00 | 2 | 100.5 | −1.7 | 84021 | 0 | 7.516 | **−6.1** | 94.4 | 82.8 |
| 062 | 8.00 | 3 | 150.8 | −3.6 | 125000 | 651 | 7.054 | **−11.8** | 133.0 | 81.3 |
| 063 | 8.00 | 4 | 201.1 | −6.4 | 162225 | 1447 | 6.388 | **−20.2** | 160.5 | 80.9 |
| 064 | 8.00 | 5 | 251.3 | −9.4 | 194139 | 1704 | 5.802 | **−27.5** | 182.3 | 78.5 |

![Arm peak speed against requested peak speed for every sine run of the baseline and of tune A](figures/fig6-speed-requested-vs-actual.svg)

_Figure 6. Arm peak speed against requested peak speed for every sine run of the baseline and of tune A. On the dashed line the arm delivers the speed that was asked for. The baseline falls below it as speed and frequency rise; tune A stays on it up to the highest speed requested._

- **Firmware rate ceiling: 200 000 pps = 288 °/s at the arm (2400 motor rpm).** Reached on steps (runs 046, 048, 051, 130–132, 140–143) and on sines (124–126) with no drive alarm, no lost reference and the arm returning home within 0.015°. This is the limit of the firmware setting, not of the drive.
- **Speed envelope with lead.** The engine has to swing wider than the request as frequency rises (Table 3), so the ceiling is met at a lower requested speed. From the measured tune A engine gain, the sine peak of the engine meets the ceiling at about 9.5° at 4 Hz, 5.4° at 6 Hz, 3.5° at 8 Hz, 2.5° at 10 Hz. Cap-bound ticks start earlier than that (run 123, 7.5° at 4 Hz), because the ripple on the pulse train rides on top of the sine. Inside the cap-bound region the arm amplitude was still within 4 % of the request.
- **Drive response.** 22.6 ms first-order lag plus 33.9 ms delay (camera latency included). It sets the remaining 57–61 ms arm lag and the 58–59 ms floor of the arm's step rise. It can only be reduced at the drive.
- **Lead limit.** 24 ms is the most the arm takes cleanly; 30 ms over-drives it by about 10 % at 4 to 8 Hz (S11). Lead multiplies the pulse-train ripple by 3 to 7 without a low-pass.
- **Not found within ±10°.** No following-error or overload alarm at any point (alarm word `0x00` in all 79 runs), up to 283 °/s at the arm and a requested peak acceleration of 8687 °/s² (run 126). Torque saturation was not reached.
- **Travel.** Not explored on purpose: without hall sensors the test stayed inside the prescribed ±10°.

## 9 Integrity checks

**Table 41. Checks over all 79 runs**

| Check | Requested or expected | Actual |
|---|---|---|
| Run status | pass | 79 of 79 pass, no abort |
| Drive alarm word after the run | `0x00` | `0x00` |
| Engine count after the run | 0 pulses | 0 pulses |
| Arm back at home (camera) | 0° | −0.015° to +0.011° |
| Largest engine excursion | within ±10° | 9.999° |
| Poses rejected by the firmware | 0 | 0 |
| IK evaluation time, mean per run | well under the 1000 µs stage tick | 66 to 241 µs |
| IK evaluation time, worst case | under 1000 µs | 463 µs |
| Pose stage period | 1000 µs | mean 1000.0 µs, standard deviation up to 3.0 µs |
| Host stream period (10 ms runs) | 10 ms | mean 9.972 to 10.002 ms, standard deviation up to 0.60 ms, longest gap 16.8 ms |
| Camera detection ratio | 1.00 | 1.00 |
| Camera noise, arm still, drive enabled | — | 0.022 to 0.053° rms |

## 10 Recommended setting and next steps

Use **tune A (S12)** for arm 0 at the current drive parameters:

```
python controller/tools/r14_pose_run.py --manual-reference --out <folder> --amp-deg <deg> --hz <Hz> \
    --rate 200000 --interp --interval-ms 15 --stream-ms 10 --lp-hz 40 --lead-ms 24 --lead-tau-ms 4 --cam-every 1

firmware command:  COM:TUNE 200000 <window> 40000 707 1 2 0 0 24000 4000
```

- **What it gives:** arm lag 57–61 ms instead of 73–84 ms, flat amplitude to 10 Hz, engine on the request at low frequency.
- **What it costs:** about three times the pulse-train ripple of the baseline (3678 against 1265 pps at 5° 1 Hz), less speed headroom at high frequency (section 8), and engine overshoot on step-like input: with the full ±10° window the engine count ran 1.6 to 2.5° past every step target and back, while the arm overshoot stayed within 0.17° (section 7).
- **Firmware follow-up, optional on this evidence:** bound the lead term so a step-like cue cannot push the engine target past the pose. On arm 0 alone the overshoot did no harm (runs 140–143: no alarm, arm overshoot within 0.17°, home within 0.011°). The reasons to bound it anyway: today only the travel window limits the led target (it reached ±10° on a 5° step), the engine reverses at the rate ceiling on every edge, and the six-arm loaded case is untested. Cues that are already rate-limited, such as the sine runs, do not show the effect.
- **Drive side, owner's decision:** the remaining lag is in the drive. Position feed-forward (Pn113, with its filter Pn114) or a higher position-loop gain (Pn115, Pn116) would reduce the 23 ms lag at its source, and the drive's own command smoothing (Pn109 to Pn112), if it is on, would account for part of the 34 ms delay. None of these were read or changed in this test. If any is changed, the lead has to be re-fitted (lead time ≈ the remaining first-order lag) by repeating runs 020–030 and 110–115.
- **Motors 1 to 5:** not commanded. The tool refuses any axis mask other than arm 0 without `--owner-present`. The same sweep (5° 1 Hz, the small-amplitude frequency sweep, one 5° step at 200 000 pps) per motor will show whether one tune fits all six drives.

## 11 Known issues and caveats

- **Camera scale and latency** are uncalibrated (section 2). Small amplitude differences and the absolute value of the arm lag carry that uncertainty; differences between settings do not.
- **Runs 029 and 030:** the sine fit reported the arm lag one period early (negative). This report adds one period (74.7 and 72.6 ms); the `result.json` files hold the raw values.
- **Window clamps in runs 082–085, 087–091 and 112–115:** the tool's travel window did not yet allow for the full lead swing, so the led target was clipped for a few ticks per cycle. The arm amplitude in those runs is slightly understated. The margin was corrected before runs 120–127, which have no clamps.
- **Window clamps in step runs 130 and 132** are by design: the tool's default window sits just above the step and stops the lead overshoot on outward edges. Runs 141 and 143 have clamps because the led target reached the full ±10° window; runs 140 and 142 have none.
- **Runs 140 and 141** measured the arm on every second camera frame (about 20 ms, the tool's default) instead of every frame (about 10 ms, `--cam-every 1`) as in runs 020 to 132. Runs 142 and 143 repeat them on every frame. The engine figures of 140 and 141 are not affected; their arm timing has half the resolution and their arm peak speed reads low.
- **Run 143, edge +5 → 0:** the camera delivered no sample between 33 and 70 ms after the edge, so the arm rise (24 ms), arm t50 and arm peak speed (227 °/s) of that edge are not reliable.
- **Rev 3 cap-bound ticks with interpolation** (runs 012, 017, 062–064) come from rev 3 issuing an interval's steps in bursts. Rev 4 issues them evenly; the same request in rev 4 (run 070) has none.
- **Hold-mode cap-bound ticks** (S01, S02) are expected: each pose is a small step that runs at the cap. There the cap acts as the smoother.
- **Arm settle time** is not resolved where it is near the dwell length; the settle band is the size of the camera noise.
- **One arm only.** With all six arms moving the platform, the inertia and gravity load on each drive differ from this test, which will change the drive response and may change the best lead.

## 12 Reproducing the test

- Firmware source: branch `r14-fixture-handshake` (working tree, uncommitted at the time of the test). Pose stage in `controller/include/R14PoseStage.h`, commissioning commands in `controller/main/R14Commission.cpp`, host tests in `controller/tests/test_r14_pose_stage.cpp`.
- Flashed image: `firmware-rev4/stewart_platform-rev4.bin` in the evidence folder, sha256 `e01d1ef22dd57d4202d8605fb003c187162a5dcf7ce65e546c8bc26c0dcbdd03`; the source difference from rev 3 is `firmware-rev4/rev3-to-rev4.patch`.
- Host tools: `controller/tools/r14_pose_run.py` (one run: stream, capture, camera, metrics), `r14_armcam.py` (arm angle from the camera), `r14_pose_summary.py` (one line per run, `summary.csv`). Copies are in the evidence folder under `host-tools/`.
- This report: `make_report.py <evidence folder> <output folder>` with `report_data.py` and `report_charts.py`, kept in `generator/` beside this file and in the evidence folder under `host-tools/`. It reads only the run folders.

```
# sine, tune A, 5 deg at 1 Hz (run 100)
python r14_pose_run.py --manual-reference --out run-100 --amp-deg 5 --hz 1 --hold 4 --cam-every 1 \
    --rate 200000 --interp --interval-ms 15 --lp-hz 40 --lead-ms 24

# 5 deg bipolar step at the rate ceiling, hold mode (run 046)
python r14_pose_run.py --manual-reference --out run-046 --amp-deg 5 --step --bipolar --dwell 1.0 --rate 200000 --cam-every 1

# 5 deg bipolar step, tune A, full +/-10 deg window, refused unless the arm rests at its home image angle (run 143)
python r14_pose_run.py --manual-reference --out run-143 --amp-deg 5 --step --bipolar --dwell 1.0 --cam-every 1 \
    --rate 200000 --interp --interval-ms 15 --lp-hz 40 --lead-ms 24 --window-deg 10 --home-raw-deg 0.93

# summary table and this report
python r14_pose_summary.py <evidence folder> --csv
python generator/make_report.py <evidence folder> <output folder>
```

Preconditions for any run: arms resting at home, drive powered, camera on the arm-0 marker, and the operator present for anything other than arm 0.
