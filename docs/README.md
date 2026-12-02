# Documentation

[Repository overview](../README.md) · [Controller](../controller/README.md) · [App](../app/README.md) · [Hardware](../hardware/README.md)

Controller firmware and the desktop application are separate root projects.
Shared build instructions, user guides and developer references live here.

| Guide | Purpose |
| --- | --- |
| [Build guide](BUILD.md) | Desktop and ESP-IDF prerequisites, project paths and fresh builds |
| [Firmware variants](FIRMWARE.md) | Full-size controller, mini firmware and shared math |
| [App guide](APP_GUIDE.md) | Desktop controls, entities, motion pipeline and recordings |
| [Motion guide](motion-guide.md) | How a game frame becomes arm motion on the R14 rig: washout, tilt coordination, pose stage, lanes at 500k, the pose governor, divergence, the drive's lag, and every tuning-wizard setting (also in the app: Help > Motion guide) |
| [Game profiles](GAME_PROFILES.md) | Per-game profiles, the canonical text and digest, and the arm-time profile handshake with the board |
| [Fixed-tick motion cue](FIXED_TICK_CUE.md) | The board-clocked cue (500 / 250 Hz) for game input at 50-1000 samples a second: design, measured timing budget, bounds and tests |
| [iRacing input](IRACING.md) | The iRacing telemetry plugin (first version, tested offline only): variables, axis signs, 60 vs 360 Hz, setup and the first live session |
| [Video storyboard](video-storyboard.md) | Scene plan for a screen-recorded tutorial of the motion guide and the wizard |
| [App automation](APP_AUTOMATION.md) | Repository-local MCP setup, isolated documentation mode and real UI captures |
| [Architecture](ARCHITECTURE.md) | Implemented software boundaries, data flow and shared kinematics |
| [Firmware simulation plan](FIRMWARE_SIMULATION_PLAN.md) | Implemented host lanes, remaining ESP32-S3 emulation and physical-test boundaries |
| [R14 safety composition results](testing/r14-composition/README.md) | Twenty combined protocol/board/admission/engine scenarios, fault detection and explicit exclusions |
| [Desktop through R14 safety](testing/r14-desktop-safety/README.md) | Ten real desktop transport/handshake scenarios connected to the combined safety runner |
| [R14 firmware behaviour](R14_FIRMWARE_BEHAVIOUR.md) | R14 firmware behaviour: homing, auto-home, silence, E-stop pause, fast re-reference, commands |
| [Engine architecture](ENGINE_ARCHITECTURE.md) | The tray rig software (engine): board link, plugins, profiles, local API, threads and safety |
| [UI2 design](UI2_DESIGN.md) | Design reference for the new small rig app (`stewart-app.exe`) |
| [R14 output](R14_OUTPUT.md) | The desktop app as the game-to-board bridge: control API verbs, homing, heartbeat rules, guards |
| [R14 six-axis LIVE](R14_LIVE6.md) | The app's six-axis LIVE stream mode: sequence, API additions, gear and travel limit |
| [R14 motor 0 pose-stream test](testing/r14-motor0-ik/README.md) | Measured motor 0 IK pose-stream test report (79 camera-monitored runs) |
| [R14 bench status](R14_BENCH_STATUS.md) | Dated summary of what has and has not been run on the R14 board |
| [R14 commissioning mode](R14_AXIS0_COMMISSIONING.md) | Engineering commissioning build: bounds, commands and states |
| [AASD-15A drive settings](AASD15A_DRIVE_SETTINGS.md) | Servo drive settings required by the R14 interface, with the full parameter checklist and readback worksheet |
| [History](history/) | Superseded documents, each with a note saying what replaced it |

R13 one-axis bench evidence and the recovered firmware are documented in the
[R14 firmware status](../hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md). The
[current R14 release](../hardware/pcb/6dof2_r14/README.md) is ordered, with PCB and
schematic drawings, design decisions and a pending hardware-test plan. [Design philosophy](../hardware/pcb/6dof2_r14/DESIGN_PHILOSOPHY.md)
explains pulse permission, holding torque and the new hardware checks.
For what has and has not been run on the R14 board, see the [R14 bench status](R14_BENCH_STATUS.md).
Board-specific build/buy/bench guidance stays with the hardware package.

Unless stated otherwise, command examples start at the repository root. The app
normally runs with `app/` as its working directory to retain its existing settings
and recordings. Documentation automation instead uses an isolated empty session;
see the automation guide. The unified firmware project is `controller/`; `controller/test_harness/` is the
independent analyzer project; the shared core is `controller/stewart-core/`.
