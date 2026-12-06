# 6DOF Motion Simulator Controller

[Repository overview](../README.md) · [Desktop app](../app/README.md) · [Build guide](../docs/BUILD.md) · [Firmware variants](../docs/FIRMWARE.md)

Paths and commands in this guide start at the repository root unless noted otherwise.
The [unification verification record](../docs/testing/firmware-unification/README.md) documents preserved behavior and validation limits.
`controller/` is the unified firmware project. Select `r14`, `r13-bench`, `mini` or
`legacy` using `FIRMWARE_PROFILE`; see the [profile/build guide](../docs/FIRMWARE.md).
`controller/test_harness/` remains a separate signal-analyzer project.

> **2026-11-19:** an R14 board has run six motors on the bench in the engineering
> commissioning build only; the normal R14 build stays locked.
> [R14 bench status](../docs/R14_BENCH_STATUS.md)
>
> **2026-11-02:** R14C2 is ordered; R13 one-axis source and evidence are retained. The R14
> diagnostic build is locked against motion while new hardware and timing changes
> await qualification. [R14 firmware status](../hardware/pcb/6dof2_r14/FIRMWARE_STATUS.md)
> ? [Hardware release status](../hardware/pcb/6dof2_r14/README.md).

ESP-IDF v5.5 firmware for the Stewart motion platform. Supports two hardware variants from a single codebase:

| | **PCBv1** (ESP32 DevKit) | **PCBv2** (ESP32-S3 "6DOF 2" board, see [`hardware/pcb/6DOF2_BOARD.md`](../hardware/pcb/6DOF2_BOARD.md)) |
|---|---|---|
| **MCU** | ESP32 (CP2102/CH340 USB-UART) | ESP32-S3 (native USB CDC) |
| **Motor I/O** | MCP23S17 SPI GPIO expander | Direct GPIO; selected shared MCPWM backend uses software counts, not independent output measurement |
| **Step/Dir** | 6 step + 6 dir on MCP23S17 ports A/B | 6 STEP GPIOs + 6 DIR GPIOs |
| **E-Stop** | GPIO 22, active LOW | GPIO 21, active HIGH (NC loop opened / broken = stop) |
| **Baud** | 115200 (UART0) | 115200 (USB CDC — nominal) |

The selected profile determines the required chip and board I/O. Mini uses `PCB_VERSION=0`; the STEP/DIR profiles retain PCBv1/PCBv2 mappings. Conflicting targets or safety flags are rejected.

## Project Structure

```text
controller/
├── main/                Shared entry/transports and selected hardware runtime
├── include/             Controller I/O, pulse engines, protocol and platform headers
├── CMakeLists.txt       Unified ESP-IDF project
├── sdkconfig.defaults*  Common and target-specific configuration defaults
├── build-esp-idf.ps1     Local Windows build helper
├── mini/                Mini profile hardware/command guide (no second project)
├── test_harness/        Separate ESP32-S3 step/dir analyzer project
├── stewart-core/        Shared Git submodule: IK, axis scaling and motion cueing
├── tests/               Host-side regression tests
└── tools/               Serial diagnostics and signal validation scripts
```

Shared math implementations and headers live in `stewart-core/src/` and
`stewart-core/include/`, not in the main firmware's `main/` or `include/`.
The desktop app also builds this same core; changes require both builds.


## Hardware

### PCBv1 — ESP32 DevKit

- **MCU**: ESP32 DevKit V1 (CP2102 or CH340 USB-UART)
- **Motor I/O**: MCP23S17 on HSPI (SPI2_HOST)
- **Servo drivers**: 6 × AASD-15A
- **E-Stop**: GPIO 22, active LOW with internal pull-up

#### MCP23S17 SPI Wiring

| MCP23S17 Pin | ESP32 GPIO |
|---|---|
| CS | 15 |
| MOSI (SI) | 13 |
| MISO (SO) | 12 |
| SCLK (SCK) | 14 |

#### Motor Pin Map (MCP23S17 ports)

| Motor | STEP (Port A) | DIR (Port B) |
|---|---|---|
| 1 | GPA0 (bit 0) | GPB0 (bit 0) |
| 2 | GPA1 (bit 1) | GPB1 (bit 1) |
| 3 | GPA2 (bit 2) | GPB2 (bit 2) |
| 4 | GPA3 (bit 3) | GPB3 (bit 3) |
| 5 | GPA4 (bit 4) | GPB4 (bit 4) |
| 6 | GPA5 (bit 5) | GPB5 (bit 5) |

### PCBv2 — ESP32-S3 ("6DOF 2" board)

- **MCU**: ESP32-S3-WROOM-1-N8R2 module on the custom 6DOF 2 board (8 MB flash, 2 MB PSRAM); not a socketed DevKit
- **Motor I/O**: Direct GPIO (shared MCPWM pulse generation; independent pulse validation pending; the commissioning build has a pulse counter on the axis 0 STEP pin only)
- **Servo drivers**: 6 × AASD-15A
- **Interface**: Three AM26LS31 quad differential line drivers; the SN75174N breadboard interface is historical
- **E-Stop**: GPIO 21, active HIGH — J2 normally-closed loop with 10 k pull-up; monitoring enabled, boot holds paused if the loop is open
- **Status LED / r13 arm**: the GPIO48 WS2812 implementation belongs to the earlier DevKit setup. R13/R14 use GPIO48 for `ARM_PULSE` and GPIO47 for `MCU_INHIBIT`; the current PCBv2 build excludes the conflicting RGB LED initialization. The earlier r12 unconnected-pin statement does not apply to r13.

#### STEP/DIR GPIO mapping (not a commissioning acceptance test)

These GPIO assignments match the r12 schematic reviewed September 22 and are
retained in the saved r13 schematic. The selected shared MCPWM backend's counters are software
counters, not independent PCNT/RMT evidence. Diagnostic output commands remain subject to the current motion-admission guard;
physical output timing and fault behavior still require qualification.
The commissioning build adds a PCNT counter on the axis 0 STEP pin (at the MCU pin, not at the
connector); see the [R14 bench status](../docs/R14_BENCH_STATUS.md), 2026-11-19.

| Motor / board port | STEP | DIR |
|---|---|---|
| 1 / M0 | GPIO 4 | GPIO 10 |
| 2 / M1 | GPIO 5 | GPIO 11 |
| 3 / M2 | GPIO 6 | GPIO 12 |
| 4 / M3 | GPIO 7 | GPIO 13 |
| 5 / M4 | GPIO 8 | GPIO 14 |
| 6 / M5 | GPIO 9 | GPIO 17 |

> ⚠️ **GPIO wiring note**: DevKitC header placement can vary by revision and is not strictly sequential by GPIO number. Always wire by printed GPIO labels (or continuity check), not by assumed physical order.

#### LED Status Indicator

**Legacy DevKit hardware only.** This section describes firmware support for an
external/DevKit WS2812; it does not mean the custom 6DOF 2 PCB contains that LED.

The onboard WS2812 RGB LED on GPIO 48 provides at-a-glance system status using color and blink patterns. A priority system ensures the most urgent state is always shown.

> ⚠️ **Hardware note**: On the ESP32-S3-DevKitC-1-N8R2, the RGB LED requires a **solder bridge on the RGB junction pad** (located near the LED on the PCB) to connect GPIO 48 to the LED data line. Without this bridge, the LED will not respond even though the driver initializes successfully.

| State | Color | Pattern | Meaning |
|---|---|---|---|
| `BOOT` | White | Solid | Initializing |
| `READY` | Green | Breathe | Idle, waiting for commands |
| `COMMS_ACTIVE` | Blue | Slow blink (1Hz) | Receiving serial/WiFi/BLE data |
| `MOTORS_ACTIVE` | Cyan | Solid | Motors stepping |
| `CONFIG` | Purple | Breathe | Configuration/setup mode |
| `WARN_POSITION` | Yellow | Double pulse | Position error / missed steps |
| `WARN_COMMS` | Blue | Fast blink (5Hz) | Communication timeout |
| `ESTOP` | Red | Fast blink (5Hz) | Emergency stop active |
| `ERROR` | Red | Triple pulse | Hardware or fatal error |

Multiple states can be active simultaneously — the highest-priority state (lowest in the table) always wins. Use from firmware code:

```cpp
#include "LedStatus.h"

led_status_set(LED_STATE_MOTORS_ACTIVE);    // cyan solid
led_status_clear(LED_STATE_MOTORS_ACTIVE);  // revert to next highest
led_status_set(LED_STATE_ESTOP);            // red fast blink (overrides all)
led_status_reset();                         // clear all, back to READY
```

## Building

Requires [ESP-IDF v5.5](https://docs.espressif.com/projects/esp-idf/en/v5.5/get-started/index.html).

```bash
cd controller
idf.py -B build-r14 -D FIRMWARE_PROFILE=r14 build
idf.py -B build-mini -D FIRMWARE_PROFILE=mini build
idf.py -B build-legacy -D FIRMWARE_PROFILE=legacy build
```

Each directory contains `stewart_platform.bin` and its matching bootloader/partition table. Use that same directory for any later flash command. The [profile guide](../docs/FIRMWARE.md) also documents the local-only R13 bench build.

> **Note**: The ESP32 DevKit may require manual boot mode for flashing (hold BOOT, press EN, release both) if auto-reset via DTR/RTS is unreliable.

The build system rejects chip/profile mismatches and conflicting safety flags. It selects the board runtime, drivers, SDK defaults and Mini partition table before ESP-IDF configures components. R14 requires its motion lock and board monitoring; Mini links no STEP/DIR runtime.

### Build Options

- **Debug UART** (disabled by default for safety):
  ```cmake
  target_compile_definitions(${COMPONENT_LIB} PRIVATE ENABLE_DEBUG_UART=1)
  ```
- **Optimization**: `-O2 -ffast-math` set in `main/CMakeLists.txt`

### NVS Geometry Persistence

Platform geometry (`CONFIG:key=value` commands) is automatically saved to NVS flash. On boot, the firmware loads saved geometry if present, otherwise uses factory defaults. This means the desktop app only needs to push geometry once — it persists across reboots and reconnects.

## Communication Protocol

Intended transport interfaces. September 22 source review found two integration
defects: native USB is an output-only secondary console while reception uses UART0;
Ethernet's 12-byte payload is rejected by the 18-byte motion decoder. The documented
interfaces below require TODO F06–F08 before use as a commissioning contract.

### Transport A: Serial (native USB receive fix pending)

921600 baud over USB Serial JTAG / COBS-framed stream (native USB CDC — baud rate is nominal).

**COBS Binary (preferred):**

| Channel | Payload | Notes |
|---|---|---|
| `CH_DATA18` (`0x06`) | 18 bytes = `6 × uint24` LE (low 18 bits used) | Motion data (all bit depths use this single wire format) |
| `CH_CMD` (`0x02`) | ASCII command text | Runtime commands (`BITS`, `CONFIG`, etc.) |

COBS framing adds a `0x00` delimiter between encoded frames and self-recovers after line noise.

All runtime commands (`FINGERPRINT?`, `CONFIG?`, `BITS?`, etc.) are sent on `CH_CMD`.

**COBS metadata diagnostics (visible in app HIL panel):**

- Delimiters seen (`delim`)
- Decode success/fail counters (`ok`, `fail`)
- Per-channel receive counters (`tel`, `resp`, `log`)
- Serial byte totals (`RX`, `TX`) and telemetry quality (`Hz`, `seq`, rejected count)

### Transport B: UDP over Ethernet (compile-time opt-in)

The custom PCB includes W5500. Enable with `-DENABLE_ETHERNET=1` after repairing
its MAC initialization and payload dispatch. The following legacy packet format
is not compatible with the current motion decoder; update sender and receiver together.

- **Port**: 4210 (configurable via `ETH_UDP_PORT`)
- **Packet**: 12 raw bytes (6 × `uint16_t` LE) — no sync/checksum needed, UDP provides framing
- **Also accepts**: 15-byte framed packets (same as serial binary) for sender simplicity
- **DHCP**: automatic IP assignment
- SimTools "Network Interface" sends UDP to the ESP32's IP:4210

#### W5500 Wiring

| W5500 Pin | ESP32-S3 GPIO |
|-----------|---------------|
| MOSI | 35 |
| MISO | 37 |
| SCLK | 36 |
| CS | 38 |
| INT | 39 |
| VCC | 3.3 V |
| GND | GND |

### SimTools mode over USB (R14, build 49)

The R14 commissioning firmware can be put into SimTools mode (`COM:MODE simtools`, stored on the board; the default is native).
SimTools then drives the board over the same USB port with the 2020 string `<Axis1a>,<Axis2a>,<Axis3a>,<Axis4a>,<Axis5a>,<Axis6a>X`
(decimal, 12 bits, 10 ms; the 2020 axes x y z Ry Rx Rz), with no PC app: the board homes at drive power-on, adds no cueing or
filtering (every limit kept), follows the data and holds when it stops. Native command frames are still accepted in SimTools mode.
Setup and use: [docs/SIMTOOLS_MODE.md](../docs/SIMTOOLS_MODE.md). The UDP path above is not part of it.

### Debug Telemetry (10 Hz, when enabled)

```
DEBUG,<timestamp_us>,<a0>,<a1>,<a2>,<a3>,<a4>,<a5>,<tX>,<tY>,<tZ>,<rX>,<rY>,<rZ>
```

## FreeRTOS Tasks

| Task | Core | Priority | Purpose |
|------|------|----------|---------|
| `EStopMonitorTask` | 0 | MAX−1 | Debounced E-stop with GPTimer pause |
| `InterfaceMonitorTask` | 0 | 2 | UART RX → COBS frame processing |
| `UDPListenerTask` | 0 | 2 | W5500 UDP RX (when `ENABLE_ETHERNET`) |
| `GPIOLoopTask` | 1 | 3 | 100 µs deterministic motor update |
| `LedStatusTask` | 0 | 1 | RGB LED status indicator (PCBv2 only) |

## Desktop App

A native C++/OpenGL/ImGui desktop application for SIL simulation, HIL ESP32 control, test signal generation, capture playback, and spectrogram analysis. See the [app README](../app/README.md#desktop-app) for full feature list.

```bash
cd app
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./build/Release/stewart-platform
```

### Serial Commands (Runtime Axis Scaling)

The firmware supports live axis scale adjustment over serial:

- **`SCALE:8,8,7,30,30,30`** — set all 6 axis scales
- **`SCALE?`** — query current scales (responds `SCALE:8.00,8.00,7.00,30.00,30.00,30.00`)

## Troubleshooting

```bash
idf.py --version              # verify v5.5.x
idf.py fullclean && idf.py build   # clean rebuild
idf.py -p COM6 flash          # explicit port (PCBv1 on COM6)
idf.py -p COM3 flash          # explicit port (PCBv2 on COM3)
idf.py monitor --print-filter '*:V'  # verbose log filter
```

**ESP32 DevKit flashing issues**: If auto-reset doesn't work, manually enter boot mode (hold BOOT, press EN, release both) before running `idf.py flash`. Use `--before no_reset` with esptool if needed.

**App won't connect**: Check `app_debug.log` next to the executable for serial RX trace. The Windows app asserts DTR for the identified native USB Serial/JTAG device (`303A:1001`) and leaves RTS deasserted. USB-UART adapters retain disabled modem lines. The Python native-USB clients use DTR asserted / RTS deasserted.

## Continuous integration

Pull requests to the default `phoenix` branch run the controller C++ suite on Linux and Windows, the Python E-stop/R14 source contracts, and the R13 bench-host tests without connecting hardware. The main ESP32-S3 build explicitly enables `R14_BOARD_IO` and `R14_FAIL_CLOSED`, with `R13_BENCH_ONE_AXIS` disabled. The separate Mini firmware build remains covered. Bench-only firmware stays excluded from CI/release builds by its existing CMake restriction.

The Windows application build also runs CTest, including recording precision and documentation-mode transport guards. The engineering-review workflow checks owned README local links, frozen order/replacement artifact hashes, J12 outline regressions, every R14C1 body outline, reviewed body/access bounds, and the complete 324-component STEP interference audit. Generated geometric/link receipts are uploaded as CI artifacts; the frozen manufacturing files are not rewritten. These checks preserve static evidence and cannot establish physical motion, cable, mating-interface or factory qualification.

See [build workflow](../.github/workflows/ci.yml), [controller tests](../.github/workflows/unit_tests.yml) and [engineering review](../.github/workflows/engineering_review.yml).

CTest now also runs ten scenarios compiled from the unchanged production COBS transport and R14 board-monitor task, with isolated SDK/device adapters. Two deliberately faulty source copies confirm that the bus-fault and remote-command tests fail when the corresponding protections are removed. CI uploads the event traces and also runs the MCP tooling tests against the pinned SDK. Read the [runtime integration results and QEMU limitation](../docs/testing/r14-runtime/README.md) before interpreting these as whole-controller coverage.

The [independent plant lane](../docs/testing/r14-step-plant/README.md) adds 29 actual-engine scenarios, and the [production safety composition](../docs/testing/r14-composition/README.md) joins COBS, board monitoring, shared decoding/admission/stop decisions and the pulse model in twenty more. Controller CTest has 60 entries including the unit executable; seven additional engine/composition mutants verify detection. Production `main.cpp` uses the same extracted safety helpers, while the R14 lock remains closed. Complete task/NVS/application execution and physical timing remain outside these host lanes.

The [desktop-to-safety lane](../docs/testing/r14-desktop-safety/README.md) now connects real Windows sockets and App handshake handling to that combined runner in ten additional scenarios. It verifies zero admitted output under faults, reconnects and delayed packets, and documents the bridge raw-channel boundary. The app has 22 CTest entries; three isolated production defects verify this new lane's detection. The full App TX worker and controller task graph remain separate work.

## References

- [Firmware variants and validation](../docs/FIRMWARE.md)
- [Single Motor Test Plan](../hardware/pcb/single_motor_test_plan.md)
- [Firmware and commissioning requirements](../hardware/pcb/6DOF2_FIRMWARE_TODO.md)
- [Platform Geometry](../hardware/mechanical/platform_geometry.md)
- [Desktop App](../app/)
- [ESP-IDF v5.5 Docs](https://docs.espressif.com/projects/esp-idf/en/v5.5/)

## License

MIT — see [LICENSE](../LICENSE).
