# 6DOF Rotary Stewart Motion Simulator

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Controller: ESP32 / ESP32-S3](https://img.shields.io/badge/Controller-ESP32%20%2F%20ESP32--S3-blue.svg)](controller/README.md)

A DIY, open-source motion simulator built around a **six-axis rotary Stewart
platform**: six servo-driven arms and connecting rods move a platform in surge,
sway, heave, roll, pitch and yaw. The project brings together the mechanical
build, custom electronics, ESP32 controller firmware and a desktop app for
simulation, motion cueing and testing.

It began as a full-size racing-simulator build and has grown into a development
platform of its own, including a smaller hobby-servo version. This repository
shares the build history and videos as well as the code, design files and lessons
learned along the way—not just the latest PCB package.

[Watch the videos](#demo-and-build-videos) · [Project history](#a-bit-of-project-history) ·
[Desktop app](#desktop-app) · [Get started](#getting-started) · [Support the project](#support-the-project)

<div align="center">
  <a href="https://www.paypal.me/knaufinator">
    <img src="https://img.shields.io/badge/Support_This_Project-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white" alt="Donate via PayPal"/>
  </a>
</div>

## Current development status

> **R14 firmware with six-axis game streaming, Hall-sensor homing, auto-home, walk home on silence and the
> E-stop button as a pause (firmware build 47c), with the tray rig software and a new app.** This work is proven on
> simulated boards (host tests, plant scenarios, the desktop and engine test suites) and dry on a spare R14 board
> without drives. **It has not yet been validated on the rig.** See [R14 firmware behaviour](docs/R14_FIRMWARE_BEHAVIOUR.md)
> and the earlier [R14 bench status](docs/R14_BENCH_STATUS.md). R14C2 was ordered on 2026-11-02.
> The frozen snapshot contains all 324 fitted parts, including the Amphenol DB25 sockets and Hanrun MagJack.
> Fresh EasyEDA exports match the reviewed C2 source and manufacturing geometry.
> See the [ordered snapshot and acceptance limits](hardware/pcb/6dof2_r14/review/2026-11-02-ordered/README.md).
> Ethernet performance, external mounting fit and the bring-up acceptance cases still require bench qualification.
> The R14C1 J12 correction is retained; the original ordered placement still has confirmed interference.
> The recovered R13 firmware baseline and original ordered exports are preserved.
> See the [R14 board, schematic and status](hardware/pcb/6dof2_r14/README.md),
> [design philosophy](hardware/pcb/6dof2_r14/DESIGN_PHILOSOPHY.md) and
> [firmware evidence](hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md).

> **2026-11-19:** The six home sensors reach the controller through the
> [home-sensor collector board](hardware/pcb/sensor_collector/README.md) on J12;
> its hook-up is documented from the drawings and still needs a meter check.

Heavy rotating machinery can cause serious injury or death. Independent emergency
stop hardware must be in place before powered operation; the app's E-STOP button
is not a substitute for a physical safety system. Earlier working builds and
signal captures do **not** validate the current PCB/firmware combination.

## R14C2 controller hardware

[![R14C2 top copper and silkscreen](hardware/pcb/6dof2_r14/images/r14c2-pcb-top.png)](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-PCB.pdf)

[PCB PDF](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-PCB.pdf) ·
[Schematic PDF](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-schematic.pdf) ·
[Native schematic SVG](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-schematic.svg) ·
[Editable EasyEDA project](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-project.epro2) ·
[Assembly BOM](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/R14-BOM-JLC.csv) ·
[Frozen ordered snapshot](hardware/pcb/6dof2_r14/exports/2026-11-02-ordered/README.md)

The R14C2 order was confirmed on 2 November 2026. Read the
[design decisions](hardware/pcb/6dof2_r14/DECISIONS.md),
[review methodology](hardware/pcb/6dof2_r14/REVIEW_METHOD.md) and
[hardware-test plan](hardware/pcb/6dof2_r14/BRINGUP.md). The C2 source retains the
J12 clearance correction; the current firmware keeps normal motion admission
locked until physical qualification. A separate commissioning build has been
run on the bench ([status, 2026-11-19](docs/R14_BENCH_STATUS.md)).

<details>
<summary>R14 schematic preview — full sheet and detail pages in the PDF</summary>

![R14C2 native schematic detail regions](hardware/pcb/6dof2_r14/images/r14c2-schematic-details.png)

These are crops of the native schematic, retaining named-net stubs and source
label placement. Use the linked vector PDF/SVG to inspect the complete sheet.

</details>

## Home-sensor collector board

[![Home-sensor hook-up: three sensor wires per terminal, six terminals onto J12](hardware/pcb/sensor_collector/images/collector-wiring.svg)](hardware/pcb/sensor_collector/README.md)

[Hook-up guide](hardware/pcb/sensor_collector/README.md) ·
[Schematic](hardware/pcb/sensor_collector/exports/Schematic_Sensor_array.png) ·
[PCB top view](hardware/pcb/sensor_collector/exports/PCB_Sensor_Array.png) ·
[Gerber/drill ZIP](hardware/pcb/sensor_collector/exports/Sensor_Array_Gerber_PCB.zip) ·
[Recovered files and hashes](hardware/pcb/sensor_collector/exports/README.md) ·
[Sensor selection](hardware/pcb/6dof2_r14/SENSOR_IO_SELECTION.md)

The six arm home sensors do not wire to the controller directly. They land on
this small collector board (the original 2020 "Sensor array for 6dof" REV 1.0:
one RJ45 and six 3-pole screw terminals), and one straight-through 8P8C cable
carries all six to R14C2 jack **J12 "HALL COLLECTOR"**. The sensors selected
for R14 are NJK-5002D: M12, 3-wire, NPN, normally closed. Every sensor is wired
the same way (wire colours are assumed from the NJK-5002C datasheet and are not
yet confirmed for the NJK-5002D):

| Sensor wire (assumed) | Screw on the collector | Function |
| --- | --- | --- |
| Brown | `V+` (middle screw) | +12 V sensor supply, shared (J12 contact 2) |
| Blue | `Gnd` | 0 V, shared (J12 contact 1) |
| Black | `Out` | Switched output, one J12 contact per sensor |

| Motor | Collector terminal | J12 contact | R14 net | `hall_nc` status bit |
| ---: | :---: | ---: | --- | --- |
| 0 | M1 | 3 | `HALL_0_FIELD` | `0x01` |
| 1 | M2 | 4 | `HALL_1_FIELD` | `0x02` |
| 2 | M3 | 5 | `HALL_2_FIELD` | `0x04` |
| 3 | M4 | 6 | `HALL_3_FIELD` | `0x08` |
| 4 | M5 | 7 | `HALL_4_FIELD` | `0x10` |
| 5 | M6 | 8 | `HALL_5_FIELD` | `0x20` |

- **Wire colours are not yet confirmed for the NJK-5002D.** They come from
  datasheets for the normally-open NJK-5002C. Read the label on your sensor,
  follow it if it differs, and confirm it says NJK-5002D (NPN, normally closed);
  an NJK-5002C reads inverted.
- **J12 contact 2 carries +12 V.** Never plug the collector cable into J10
  "NETWORK" or any Ethernet device, and do not use a crossover cable or the old
  R13 crossover adapter.
- **Meter before powering.** The pin mapping is traced from the collector
  schematic, its Gerber copper and the R14C2 netlist; the physical board and
  cable have not been continuity-checked, and no powered sensor test has run.
- **Do not plug, unplug or wire J12 during a run.** A short from `V+` to `Gnd`
  trips the field supply and stops motion.

The [hook-up guide](hardware/pcb/sensor_collector/README.md) has the screw order
on each row, the meter check, the first power-up check and the full chain from
sensor to status bit and LED. The firmware homes each arm on its sensor: the reference is the
lower edge of the magnet zone, crossed moving up ([R14 firmware behaviour](docs/R14_FIRMWARE_BEHAVIOUR.md)).

<details>
<summary>Collector schematic and board — six terminals to one RJ45</summary>

![Collector schematic: terminals M1 to M6 to RJ45 contacts 1 to 8](hardware/pcb/sensor_collector/images/collector-schematic.png)

![Collector PCB top view](hardware/pcb/sensor_collector/images/collector-pcb-top.png)

Terminal pin 1 is ground (RJ45 contact 1), pin 2 is 12 V (contact 2) and pin 3
is that terminal's output (M1 to M6 on contacts 3 to 8). Silkscreen at every
terminal reads `Out V+ Gnd` from the wire-entry side.

</details>

## Demo and build videos

Watch the original platform demonstrations and controller build videos below.
Click a thumbnail to open YouTube. These document earlier builds, not an assembled
or tested r13 board.

### Platform demonstrations

<div align="center">
  <a href="https://www.youtube.com/watch?v=_NR_MUGvmUo">
    <img src="https://img.youtube.com/vi/_NR_MUGvmUo/0.jpg" alt="Original motion-platform demonstration" width="400"/>
  </a>
  <a href="https://www.youtube.com/watch?v=CdDkL8X6qOE">
    <img src="https://img.youtube.com/vi/CdDkL8X6qOE/0.jpg" alt="Additional motion-platform demonstration" width="400"/>
  </a>
</div>

[Platform demo 1](https://www.youtube.com/watch?v=_NR_MUGvmUo) ·
[Platform demo 2](https://www.youtube.com/watch?v=CdDkL8X6qOE)

### Controller PCB build videos

<div align="center">
  <a href="https://www.youtube.com/watch?v=fEcdGIq_Jzc">
    <img src="https://img.youtube.com/vi/fEcdGIq_Jzc/0.jpg" alt="Original controller PCB video, part 1" width="400"/>
  </a>
  <a href="https://www.youtube.com/watch?v=1WXx59tWYc4">
    <img src="https://img.youtube.com/vi/1WXx59tWYc4/0.jpg" alt="Original controller PCB video, part 2" width="400"/>
  </a>
</div>

[PCB video — part 1](https://www.youtube.com/watch?v=fEcdGIq_Jzc) ·
[PCB video — part 2](https://www.youtube.com/watch?v=1WXx59tWYc4)

## A bit of project history

**2020–2021 — the original rig.** The repository started in January 2020 around
a full-size rotary Stewart platform, six AC servos and an ESP32 controller taking
SimTools input. Development included custom controller and magnetic-sensor PCBs,
dual-core Arduino firmware, MCP23S17 I/O expansion, Android BLE controls and a
.NET platform tester. The build and demo videos above come from this early period.

**2025 — the “Phoenix” modernization.** Work resumed with Python visualization,
an ESP32-S3 migration and, later that year, a move from Arduino to ESP-IDF. The
controller and its development tools evolved alongside the mechanical project.

**2026 — a shared simulation and hardware workbench.** A native C++ desktop app
arrived in February, bringing 3D visualization, motion cueing, recording and
software/hardware-in-the-loop workflows together. In July, the shared math was
extracted into `stewart-core`, and the desktop-scale Mini-6DOF hobby-servo firmware
joined this repository. October work includes manufactured R13 single-axis bench testing, recovery of the
exact tested firmware, and R14 power, torque-latch and Hall-interface review. November work includes the first powered R14 bench runs in an
engineering commissioning build ([status](docs/R14_BENCH_STATUS.md)). The
hardware/controller/app split and illustrated app documentation remain separate
from physical hardware qualification.

The project has evolved through several hardware and software generations. Old
videos, timing measurements and design files are preserved as history; use the
[current R14 status](hardware/pcb/6dof2_r14/README.md) and
[firmware evidence](hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md) for today's implementation
and testing requirements.

## The hardware behind the project

The original full-size build described in this repository uses:

- A **31-inch-diameter, ½-inch steel base plate**.
- **Six 750 W AC servo motors**, 50:1 planetary gearboxes and couplers.
- **AASD-15A servo drives** with step/direction signaling ([drive settings](#aasd-15a-drive-settings)).
- Twelve ½-inch Panhard bar kits with rod ends and high-misalignment spacers for the linkage.

These describe the original build, not a complete shopping list or a claim that
all historical controller revisions are interchangeable.

The newer **“6DOF 2” controller** is an ESP32-S3 PCB design with W5500 Ethernet,
six matching DB25 servo connectors, differential STEP/DIR outputs, conditioned
alarm inputs and a supervised stop/inhibit circuit. R13 has one-axis bench evidence. R14 adds independent torque latches, protected
remote Hall power and additional monitoring; its new circuits and six-axis
firmware still need physical qualification. As of 2026-11-19 six motors have run
bounded commissioning motion on the bench; that is not a qualification
([R14 bench status](docs/R14_BENCH_STATUS.md)).

The six arm home sensors (NJK-5002D Hall switches) wire to a separate
**[home-sensor collector board](#home-sensor-collector-board)**, which a single
straight-through 8P8C cable connects to R14 jack J12. The
[hook-up guide](hardware/pcb/sensor_collector/README.md) gives the wire, screw
and contact mapping.

![R14 control boundaries](hardware/pcb/6dof2_r14/images/r14-permission-paths.svg)

The [Mini-6DOF variant](controller/mini/README.md) uses an ESP32 and six hobby
servos for desktop-scale development. Mechanical assets live under
[hardware/mechanical/](hardware/mechanical/); the
[geometry guide](hardware/mechanical/platform_geometry.md) explains platform
dimensions and calibration.

### AASD-15A drive settings

The controller cannot read or write the drives' parameters; they are set by hand on each
drive's front panel (edit the Pn value, then run `Fn001` to save, then power-cycle and read
back). These are the settings this project changed from the original 2020 build or depends
on. Everything else is left as delivered for the motor.

| Pn | Meaning | Set to | 2020 build | Why | Status |
|---|---|---|---|---|---|
| Pn098 | Electronic gear, numerator | **1** | 80 | 10,000 pulses per motor turn; 1388.889 pulses per arm degree with the 50:1 gearbox | Set by the owner on all six drives, 22 Nov 2026 |
| Pn102 | Electronic gear, denominator | **1** | 1 | Same | Assumed, not read back |
| Pn003 | Servo-enable source | **0** (enable input) | 1 (enables itself at power-on) | The R14 board must control torque; with 1 a drive holds torque whatever the board says | Required; not read back on the six drives |
| Pn052 | Function of input SigIn1 (CN2 pin 6) | **1** (servo on) | 22 (drive homing trigger) | This is the pin the board's torque signal arrives on | Required; not read back |
| Pn033 | Drive's own origin return | **0** (off) | 3 (homes itself at power-on) | The controller homes with its own Hall sensors | Set on the bench drive, Oct 2026; other drives not read back |
| Pn051 | Top speed, r/min | **3000** | 3000 | 3000 r/min is 500 kHz at gear 1:1 | Recorded on one drive, Oct 2026 |
| Pn109 | Command filter type | **2** (S-curve) | 2 | Smooths the pulse command | Trial value on one drive, Oct 2026; six drives unknown |
| Pn111 / Pn112 | S-curve times Ta / Ts, ms | **20 / 10** | 300 / 150 | 450 ms of filter delay was far too slow for motion cueing | Trial value on one drive; six drives unknown |
| Pn103 | Following-error alarm, x1000 pulses | **20** | 50 (default) | Trips sooner on a bind or runaway | Trial value on one drive; six drives unknown |

Depended on, not changed: Pn002 = 2 (position mode), Pn096 = 0 (pulse + direction),
Pn117 = 0 (external pulse source), Pn061 = 1 (alarm output on CN2 pin 23), Pn068 and
Pn069 = 0 (inputs owned by the wiring, not by communication), Pn082 = 0 (no forced
outputs). The rig moving count-exact by step and direction and reporting drive alarms is
consistent with these; they have not been read on the panels.

"Not read back" means nobody has recorded the value from that drive's panel. The
[six-drive worksheet](docs/AASD15A_PARAMETER_READBACK.csv) is the place to record them.
Full detail, reasons and the drive manual pages: [AASD-15A settings](docs/AASD15A_DRIVE_SETTINGS.md);
every parameter: [parameter reference](docs/AASD15A_PARAMETER_REFERENCE.md).

## Desktop app

<div align="center">
  <img src="docs/images/app/overview.png" alt="Native desktop app with a simulated Stewart platform, motion-cueing controls and six-axis plots" width="1100"/>
  <br><em>Actual app screenshot using synthetic SIL data in hardware-disabled documentation mode—not r13 hardware telemetry.</em>
</div>

The native C++/OpenGL/ImGui app is both a simulator and a development workbench:

- **3D platform views** with servo-angle readouts and editable geometry.
- **Independent entities** for software-in-the-loop (SIL) experiments and hardware-in-the-loop (HIL) development.
- **Motion cueing and filtering** with per-axis controls and frequency-response views.
- **Input plugins** for Assetto Corsa, SimTools, manual controls and test signals.
- **Recording and playback**, time-series plots, spectrograms and diagnostic logs.
- **Shared math** for inverse kinematics, axis scaling and motion cueing, used by the desktop app and controller firmware.
- **MCP automation** for repeatable UI setup and genuine app screenshots, including an isolated mode that blocks hardware access.

Start with the [illustrated app guide](docs/APP_GUIDE.md). The
[app README](app/README.md) contains deeper technical detail, and
[app automation](docs/APP_AUTOMATION.md) explains the MCP interface and its
current coverage. Software tests and synthetic demonstrations are not physical
hardware acceptance tests.

### Tray rig software and the new app

Two newer Windows programs sit beside the full app:

- **Rig software (`stewart-engine.exe`)** runs in the tray and owns the R14 board link. It finds the board by its USB
  identity (approved once, never by a COM port number), runs the game plugins and a motion tick on its own
  high-resolution thread, reads the board's stored settings back, and says in plain words what the rig is doing and
  what it will do next. It never homes or moves the rig by itself; with automatic follow on, it follows the game after
  a completed homing (yours or the board's own on motor power-on) and ramps in when game data arrives. Details:
  [engine architecture](docs/ENGINE_ARCHITECTURE.md).
- **New app (`stewart-app.exe`)** is a small client of the rig software: Drive, Feel, Rig and Settings pages, with the
  technical details one or two steps deeper. Design reference: [UI2 design](docs/UI2_DESIGN.md).

**Try them on a simulated rig controller** (Windows; nothing opens a serial port or moves a rig): build the app tree
(`app/ui2/tools/build.ps1`, or the CMake steps of the [build guide](docs/BUILD.md)), collect the programs with
`app/ui2/tools/make_bin.ps1`, then start `app/ui2/tools/TRY_IT.cmd`. It starts the rig software on its own test port
with a simulated build-47c board and a recorded-game feed, and opens the new app; the console window has keys for the
"hands at the rig" events (game pause, motor power, a driver alarm, the Pause button). See
[`app/ui2/tools/TRY_IT.txt`](app/ui2/tools/TRY_IT.txt).

## Getting started

1. **Explore the software:** follow the [build guide](docs/BUILD.md), then use the
   [app guide](docs/APP_GUIDE.md). For an explicitly hardware-disabled session,
   use the [documentation-mode workflow](docs/APP_AUTOMATION.md).
2. **Choose the right controller:** read the [firmware variant map](docs/FIRMWARE.md)
   before working with the full-size, Mini or analyzer firmware. Output formats
   and hardware requirements differ between variants.
3. **Review the PCB:** use the [R14 overview](hardware/pcb/6dof2_r14/README.md),
   [review evidence](hardware/pcb/6dof2_r14/review/README.md),
   and [bench qualification plan](hardware/pcb/6dof2_r14/BRINGUP.md).
   Wire the home sensors with the
   [collector board hook-up guide](hardware/pcb/sensor_collector/README.md).
   Buying and bench-use guidance is indexed in [Hardware](hardware/README.md);
   R14C2 was ordered on 2026-11-02. The current firmware is tested on simulated boards and dry on a
   spare board; it is **not yet validated on the rig** ([R14 firmware behaviour](docs/R14_FIRMWARE_BEHAVIOUR.md)).

## Repository layout

| Start here | Contents |
| --- | --- |
| [Hardware](hardware/README.md) | `hardware/pcb/` design packages, buying/bench-use guides and `hardware/mechanical/` models |
| [Controller](controller/README.md) | Full-size firmware, Mini firmware, shared math, diagnostics and tests |
| [App](app/README.md) | Native desktop simulator/control app and MCP tools |
| [Documentation](docs/README.md) | Build instructions, illustrated app usage, firmware, architecture and automation references |

For source paths, submodule setup and build directories, see the
[build guide](docs/BUILD.md#repository-layout).

## Support the project

If you enjoy the project or find the code, designs and build videos useful,
you can support its continued development: **[Donate via PayPal](https://www.paypal.me/knaufinator)**.

Bug reports, documentation corrections and reproducible test results are welcome
too. When reporting hardware behavior, include the board revision and firmware
version so results from different generations do not get mixed together.

## License

MIT — see [LICENSE](LICENSE). Use at your own risk.
