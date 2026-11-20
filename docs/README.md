# Documentation

[Repository overview](../README.md) · [Controller](../controller/README.md) · [App](../app/README.md) · [Hardware](../hardware/README.md)

Controller firmware and the desktop application are separate root projects.
Shared build instructions, user guides and developer references live here.

| Guide | Purpose |
| --- | --- |
| [Build guide](BUILD.md) | Desktop and ESP-IDF prerequisites, project paths and fresh builds |
| [Firmware variants](FIRMWARE.md) | Full-size controller, mini firmware and shared math |
| [App guide](APP_GUIDE.md) | Desktop controls, entities, motion pipeline and recordings |
| [App automation](APP_AUTOMATION.md) | Repository-local MCP setup, isolated documentation mode and real UI captures |
| [Architecture](ARCHITECTURE.md) | Implemented software boundaries, data flow and shared kinematics |
| [Firmware simulation plan](FIRMWARE_SIMULATION_PLAN.md) | Implemented host lanes, remaining ESP32-S3 emulation and physical-test boundaries |
| [R14 safety composition results](testing/r14-composition/README.md) | Twenty combined protocol/board/admission/engine scenarios, fault detection and explicit exclusions |
| [Desktop through R14 safety](testing/r14-desktop-safety/README.md) | Ten real desktop transport/handshake scenarios connected to the combined safety runner |
| [R14 bench status](R14_BENCH_STATUS.md) | Dated summary of what has and has not been run on the R14 board |
| [R14 commissioning mode](R14_AXIS0_COMMISSIONING.md) | Engineering commissioning build: bounds, commands and states |
| [App test sequences](APP_TEST_SEQUENCES.md) | Design note for the desktop test sequencer (simulated board only) |
| [History](history/) | Superseded documents, each with a note saying what replaced it |

R13 one-axis bench evidence and the recovered firmware are documented in the
[R14 firmware status](../hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md). The
[current R14 release](../hardware/pcb/6dof2_r14/README.md) is ordered, with PCB and
schematic drawings, design decisions and a pending hardware-test plan. [Design philosophy](../hardware/pcb/6dof2_r14/DESIGN_PHILOSOPHY.md)
explains pulse permission, holding torque and the new hardware checks.
As of 2026-11-19 an R14 board is on the bench in a commissioning build; the hardware-test plan
itself is still not run. See the [R14 bench status](R14_BENCH_STATUS.md).
Board-specific build/buy/bench guidance stays with the hardware package.

Unless stated otherwise, command examples start at the repository root. The app
normally runs with `app/` as its working directory to retain its existing settings
and recordings. Documentation automation instead uses an isolated empty session;
see the automation guide. The unified firmware project is `controller/`; `controller/test_harness/` is the
independent analyzer project; the shared core is `controller/stewart-core/`.
