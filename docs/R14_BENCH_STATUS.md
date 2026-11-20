# R14 bench status

[Documentation](README.md) · [R14 hardware](../hardware/pcb/6dof2_r14/README.md) · [Firmware evidence](../hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md) · [Bring-up plan](../hardware/pcb/6dof2_r14/BRINGUP.md) · [Commissioning mode](R14_AXIS0_COMMISSIONING.md)

Status as of 2026-11-19. This page is the dated summary that other documents in the repository link to
when they mention R14 bench work. The run data, firmware images and the lab notebook behind it are local
bench evidence, not in the repository. Where a figure is quoted it is marked measured or recorded;
anything else is a plain statement of what has not been done.

## Summary

- An R14 controller board is powered and driving six AASD-15A drives and motors on the bench.
- All bench motion so far used the **engineering commissioning build** (`R14_AXIS0_COMMISSION=ON`,
  home sensors declared absent). The normal firmware is unchanged in this respect: it still uses
  `MotionAdmission<false>` and admits no motion, arming or homing.
- None of this is a qualification. The acceptance cases in the [bring-up plan](../hardware/pcb/6dof2_r14/BRINGUP.md)
  have not been run as written and stay NOT RUN there.
- Home sensors are not connected. Home is set by hand by the owner and checked by a camera that sees
  two of the six arms.
- Nothing from this work has been pushed. The branch holds local commits and uncommitted work.

## What has been exercised (commissioning build)

| Item | What was seen | Kind |
| --- | --- | --- |
| Motor direction | Motors 1, 3 and 5 are mounted mirrored and need the DIR output inverted (`dir_invert=42`). Fixed in commissioning rev 5 and kept since. | Measured (owner observation, then camera on arms 0 and 5) |
| Step engine | The original interrupt-driven engine lost agreement between the booked step count and the pulse counter on the axis 0 STEP pin once six motors moved (tens of counts per run). A reworked engine run from a polling task (rev 9, `COM:ENGMODE 1 20`, set by the host after every reset) removed the disagreement. The exact mechanism of the original fault was never confirmed. | Measured symptom and fix; mechanism inferred |
| Six motors, sine heave, 9.4 degrees arm angle | 638 runs on rev 9, peak rate about 185,000 pulses/s; booked count and axis 0 pin counter agreed at the end of every run. | Measured (count agreement); rate recorded |
| Recorded lap played through the firmware kinematics, arm limit 8 degrees | 29 slices of 60 s on rev 9; count agreement on axis 0 after every slice. | Measured |
| Graceful start and stop (rev 10: ramp in, ramp out, park at home, hold) | Motor 0 only: plain start and park, host stalls of 60 to 1000 ms, and a killed host program all ended at home with count agreement and the reference kept. Six-motor runs on rev 10 exist as logs and have not been reviewed or written up. | Measured on motor 0; six-motor not reviewed |
| Start/stop scenario tests | 171 scenario rows pass on the PC against the real state model, pose stage and step engine with a plant model. | Host test, not bench |

Limits of the above:

- The pulse counter exists on axis 0 only and counts at the microcontroller pin, upstream of the
  differential line driver. It is not a measurement at the DB25 connector or at the drive.
- The camera checks arm 0 and arm 5 at home. Arms 1 to 4 have no independent check.
- No drive-side position or following-error data has been collected.
- Rate cap in the pose stage is 200,000 pulses/s in the last reviewed build.

## In progress, not proven

- Commissioning rev 11 (a motion cue stage ahead of the pose stage) and a build with the rate cap
  raised to 250,000 pulses/s. A work-in-progress image was first run on the bench on 2026-11-19. It
  is unreviewed; no figure from it is a proven limit. A later rev 11 build (rate cap not raised) has
  been built and, per its build notes, not flashed.
- Desktop app test sequences: built and run against the app's simulated board only
  ([design note](APP_TEST_SEQUENCES.md)). Not run on the real board.

## Not done

- Home sensors (Hall) and any homing.
- Physical E-stop opened during motion; stop by command during motion on rev 10; re-arm paths on the bench.
- Injected drive alarm, field power loss, rail dropout during motion.
- Scope captures of STEP/DIR at the connector; stop latency measurement.
- Ethernet transport on the board (no bench record found).
- Any loaded-platform test.
- The bring-up plan's acceptance table.

## Known bench problems

- The bench PC freezes for roughly 0.2 to 0.26 s at a time. The freeze was reproduced on demand
  through the laptop's firmware TPM (measured). It came about every two minutes until a licensing
  service on the PC was stopped on 2026-11-19; the bench record says the two-minute series then did
  not occur in 34 minutes of capture (the service was not restarted to confirm). Freezes at irregular
  times continue; their trigger is inferred, not proven. Rev 10 treats each freeze as a gap in the
  pose stream and ramps out and back in. The freeze itself is not fixed.
- The firmware is compiled with `-ffast-math`. The rev 11 build notes record that this option removed
  finite-number checks from the new cue stage until they were rewritten. Whether the same kind of
  check in the pose stage (the rev 10 refusal of non-finite pose values) is present in the flashed
  image has not been examined; it is proven by the PC tests only.
- After one stop in the middle of a run the two camera-watched arms rested about 0.1 degree from the
  earlier home while the counts agreed. Not explained; the owner accepted that position as home.
- The firmware version string does not always change between builds of one revision (incremental
  builds), so a build is identified by the image hash recorded at flash time.

## Commissioning firmware revisions

| Rev | Outcome |
| --- | --- |
| 3, 4 | First motor 0 runs ([motor 0 pose tests](testing/r14-motor0-ik/README.md)). Rev 4 moved alternate arms the wrong way with six motors. |
| 5 | Direction fix kept. Count disagreement with six motors. |
| 6 | Diagnostic: reproduced the count disagreement on motor 0 by lengthening the step interrupt. |
| 7 | Failed: the reworked engine never locked its timing frame, no motion ran. |
| 8 | Diagnostic: engine timing taken from the timer count; used to choose settings. |
| 9 | Builds 1 to 4 superseded (start-up pulse defect, no timing headroom in interrupt mode, diagnostics). Build 5 added poll mode and was used for the soak and lap runs. |
| 10 | Graceful engagement. Builds 1 and 2 never flashed (review findings; a not-a-number pose was accepted). Build 3 flashed 2026-11-19. |
| 11 | In progress, not proven. |

The detailed ledger with run folders and image hashes is kept with the local bench evidence, not in
the repository.
