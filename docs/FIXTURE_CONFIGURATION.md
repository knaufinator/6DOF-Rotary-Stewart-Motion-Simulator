# Fixture configuration handshake

The controller build declares fitted Hall channels and E-stop presence. The declaration is not a live sensor reading, verified wiring, or motion qualification.

Configure from controller/ with an explicit build directory:

```
idf.py -B build-r14-fixture -D FIRMWARE_PROFILE=r14 -D FIXTURE_HALL_MASK=0 -D FIXTURE_ESTOP_PRESENT=0 build
```

`FIXTURE_HALL_MASK` is a decimal six-bit mask (0-63): bit 0 is logical axis 0. The default 63 declares all six channels fitted. `FIXTURE_ESTOP_PRESENT` is 0 or 1, default 1. These CMake cache settings become C++ defines with the same names. Read back the actual build before relying on a configuration; changing a source default does not replace an existing CMake cache value.

`FIXTURE?` returns a single line, for example:

```
FIXTURE:rev=1,hall_mask=0,estop_present=0,hw_estop=1,hw_all_torque=1,motion_locked=1
```

`hw_estop` and `hw_all_torque` declare hardwired requirements; `motion_locked` declares the profile's qualification lock. R14 reports all three as 1 even with missing equipment declared. Other profiles report -1 (not established). Nothing in this change suppresses E-stop sampling, changes the homing state machine, drives latch pins, or enables an absent-Hall commissioning path. A future commissioning implementation must consume the fixture declarations and preserve independently measured bounds. Note 2026-11-19: such a commissioning path was added later as a separate build option; see [R14 commissioning mode](R14_AXIS0_COMMISSIONING.md) and the [R14 bench status](R14_BENCH_STATUS.md).

Direct USB/Ethernet PC handshake order is FINGERPRINT?, CONFIG?, FIXTURE?, BITS?, BITS:N. Motion streaming remains gated until the handshake succeeds. Missing/invalid/duplicate/unsupported fixture fields fail the handshake; lost replies retry and then time out. Old firmware without FIXTURE? therefore needs updating for the new direct handshake.

Device Connection settings contain independent `Block missing Hall sensors` and `Block missing E-stop` preferences. Both default on, persist per entity as `block_missing_hall` and `block_missing_estop`, and can be changed while disconnected. Unchecking a preference selects warning-only for that condition. Missing configuration is never treated as a healthy configuration. Firmware-reported motion lock always blocks, independently of the preferences. Declaration and hardware fields are shown in settings and exposed by the HIL control API. A visible warning and console warning record declared missing equipment.

The existing bridge control handshake (via a Linux bridge host) is separate and unchanged; it does not perform this direct-controller fixture exchange. PC policy gates normal app streaming, not an operator's arbitrary external console program. Firmware and electrical interlocks remain authoritative.

Validation: controller host suite, production app/controller loopback handshake scenarios (including retry, timeout, reconnect, malformed declarations, independent block policies, warning-only, and lock precedence), and Windows Release desktop build. No hardware flash or powered motion is part of this change.
