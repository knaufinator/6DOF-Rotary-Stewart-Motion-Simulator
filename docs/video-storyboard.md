# Video storyboard: "From game to seat" (screen recording, about 12 minutes)

This is a plan for a later screen-recorded tutorial. It follows [motion-guide.md](motion-guide.md) and is shot in the app.

Rules for the recording:
- It is screen and voice only, plus rig footage in scene 9.
- **No serial port is opened while recording scenes 1-8.** Use the simulated board (`capture:` port) if the R14 panel must be shown.
- Every number said on camera is read from the screen or the guide, with its label: measured, simulation or from the code.

| # | Time | Screen | Narration (key points) | On-screen label |
|---|---|---|---|---|
| 1 | 0:00-0:40 | App main window, then **Help > Motion guide** at the top section | "This is how a frame of telemetry becomes arm motion. Everything here is also in Help > Motion guide." List the five summary points. | — |
| 2 | 0:40-2:00 | Guide section 2, the chain figure (`figs/motion-chain.svg`), zoom row by row | Walk the eight rows: game and plugin, app, cue stage, pose stage, governor, IK, lanes, drive. Point at the three red hard stops: CUE_CLIP, LIVE_DIVERGENCE, drive alarm. | READ-FROM-CODE |
| 3 | 2:00-3:30 | Guide section 3.1 (washout table), then 3.2 with `figs/tilt-coordination.svg` | Washout gives the onset and drifts back. Tilt lets gravity hold a sustained G: 0.07 share, 0.5 Hz, at most 3 deg/s, 4 deg. Level 0 is not zero tilt: the preset's tilt stays, small, and briefly the wrong way in a turn. | READ-FROM-CODE, SIMULATION (mean tilts) |
| 4 | 3:30-4:30 | Guide sections 4-5: pose stage table, lanes table | Pose stage: 40 Hz smoothing, 3 s ease in/out, a freeze after 100 ms without frames. Lanes: 250 pulses per 0.5 ms = 500k pps = 360 deg/s; the arm measured 350 deg/s. | READ-FROM-CODE, MEASURED (350 deg/s) |
| 5 | 4:30-6:00 | Guide section 6, then section 7 with `figs/governor-concept.svg` | Divergence: arms clipped one by one disagree, and the seat takes a pose nobody asked for. The governor makes one decision for the whole seat: heave first, then surge and sway, rotations last. Never the wrong way; fades back at 25 per second. Off by default. | SIMULATION (12 of 12 laps end at gain 1.0 without it; 0 with it) |
| 6 | 6:00-8:30 | **View > Tuning Wizard**. Page 3: click lap R1. Page 2: tick **Governor ON**, hover each **?**. Click **Analyze the selected lap with this setting**. | Show the give-up order presets and the fade-back slider. When the analysis is done, show the Governor results: heave delivered %, given up p99, where (braking, corners), the requested-vs-governed plot with the fractions under it. Untick the governor, analyze again, and show the divergence events coming back on page 4. | SIMULATION |
| 7 | 8:30-9:45 | Page 4 tabs: Budgets, Cause, Timeline, Events; then page 5 Suggest with R1 + R2 + L2 ticked | Read one event sentence aloud ("too hard on heave in this braking"). Stream gaps are the game, not an axis. Suggest: one setting for three laps, checked by full replays; amplitude kept against lag. | SIMULATION |
| 8 | 9:45-10:45 | Page 6 Send (link not open, or open on the simulated board): the engage checkbox, ENGAGE, the governor lines, the Clear buttons | Send is for the next arm only and needs ENGAGE. The governor goes to a build-34 board only, every other arm sends it off, and the board must echo exactly what was sent. No drive Pn is ever written. **Do not press Send on the rig in this recording.** | READ-FROM-CODE |
| 9 | 10:45-11:45 | Guide section 8 with `figs/latency-budget.svg`; optional rig clip from the bench camera (an earlier session's recording, not a new run) | The drive adds about 40 ms: a 15 ms S-curve and about 26 ms of following. A 33 deg move takes 162 ms. A sweep at 500k turns 5.7 deg short. In all, game sample to seat is about 85-95 ms. | MEASURED (drive fits, camera), REASONED (total) |
| 10 | 11:45-12:15 | Guide section 10 table "What you see on the rig, and why" | Close on the table: every feeling on the rig has a row and a reason. Point to the guide and the headless `--tune-analyze` for reports. | — |

## Before recording

- Build the app (Release). Check that **Help > Motion guide** opens and that each wizard **?** lands on its section.
- Have the 12 known laps on disk (wizard page 3 buttons).
- Window size 1920 × 1080. Wizard window at 1250 × 860. Guide window at 1100 × 820.
- Pre-run the scene 6 analyses once, so the recording does not wait on the replay. R1 takes a few seconds.
- Keep the R14 output closed, or open it on `capture:` (simulated board) only.

## Later, when build 34 has run on the rig

- Re-shoot scene 6 with the governor's `GOV:` reply from a real run: `iv_min`, `iv_short`, cuts per group and smallest fractions. Shoot it beside the wizard's prediction for the same lap, with each side labelled MEASURED or SIMULATION.
- Add a rig clip of the same braking zone with the governor off and on, once those runs are approved for the rig.
