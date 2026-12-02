> **Superseded (note added 2026-11-19, file moved from `docs/`).** This 14 November preparation for a USB handshake image was overtaken by the commissioning build described in [R14 commissioning mode](../R14_AXIS0_COMMISSIONING.md). Current state: [R14 bench status](../R14_BENCH_STATUS.md).

# R14 laptop test preparation - 14 November 2026

Scope: prepare and qualify a USB configuration-handshake image. No motion admission, hardware bypass, powered-rail qualification, or Hall-free commissioning is implemented by this preparation.

## Fixture and image

Earlier reported state: USB connected, no external 12 V, E-stop loop open. Observed board: on its USB serial port, identified by its USB serial (for example `AA:BB:CC:DD:EE:FF`) and the matching fingerprint. The first bounded read-only preflight passes the USB baseline with motion_qualified=0, pulse_enable=0, torque_q_all=0, field_good_local=0, driver rail 6 mV, all six engine positions/targets zero. FIXTURE? has no response on that installed older image. Absence of that response is not a successful configuration-handshake test.

Prepared build: ESP-IDF 5.5.2; r14 profile; FIXTURE_HALL_MASK=0; FIXTURE_ESTOP_PRESENT=0. This is an explicit absent-equipment test declaration, not proof that an E-stop device is physically absent. No 12 V or E-stop wiring change is required for USB handshake testing. The previously proven USB CR/LF binary-framing correction is retained. Exact binary and configuration hashes belong in the dated evidence manifest.

## USB acceptance sequence

1. Keep the existing image/rollback bundle and capture current firmware identity before replacement. If the board has changed since the known rollback, preserve its flash contents before flashing.
2. Verify the finished build flags, image hash, generated flash offsets and board USB serial. A completed host build is not an ESP firmware build.
3. Install only the reviewed locked image, using the discovered matching device. Installation is a separate action from these preparation scripts. No port-number-only flashing.
4. Run the command below into a new, nonexistent run folder. It sends only the fixed read-query allowlist, asserts DTR/deasserts RTS, saves received bytes and timestamped decoded events, and closes the port. It never resets, arms, enables field power, flashes or sends motion.

```
python controller/tools/r14_preflight.py --expect-usb-only --require-fixture --expect-hall-mask 0 --expect-estop-present 0 --out <new-run-directory>
```

Expected FIXTURE line: rev=1, hall_mask=0, estop_present=0, hw_estop=1, hw_all_torque=1, motion_locked=1. E-stop ACTIVE is expected with the loop open. Firmware/readback inhibition must persist. Unavailable telemetry must be distinguished from observed stationary telemetry.

5. Use an isolated desktop settings file, no game input. Default block preferences must reject the missing-equipment configuration before streaming. With warning-only selected while disconnected, the missing-equipment warning must remain visible and the reported firmware lock must still reject readiness. This locked image cannot demonstrate successful live streaming with warning-only; loopback tests cover that branch with a synthetic unlocked peer.
6. Repeat after closing/reopening the PC connection. Missing/invalid FIXTURE replies must fail closed. Retain logs and hashes, and close all serial handles.

## Hardware gate worksheet before motor testing

Use the ordered 2 November R14C2 schematic/netlist, not the historical C4 trials. In the actual assembly verify revision, axis 0/J3 cable contact continuity, drive settings, arm/load/support and instruments before powered tests.

- U23-U28 Q outputs are SRV_0_LATCHED through SRV_5_LATCHED. Each uses shared SRV_ARM_CLOCK and an independent active-low clear.
- U29/U30 implement SRV_i_CLEAR_N = NOT(Mi_ALARM OR SYS_TORQUE_CLEAR_H). Missing drives leave their alarm optocoupler collectors pulled high, holding those latches cleared.
- U31/U32/U33 combine all six Q outputs into ALL_TORQUE_ENABLED.
- U41 pin 1 ARM_CLEAR_N, pin 3 FIELD_VGOOD_3V3, pin 6 ALL_TORQUE_ENABLED; output pin 4 PULSE_CLEAR_N.
- U11 pin 6 clear, pin 1 ARM_PULSE, pin 5 DRIVE_ENABLE. DRIVE_ENABLE gates the differential STEP/DIR line drivers.
- Hall conditioned signals go to MCP23017 GPA0-GPA5 and indicators. They are not direct inputs to the above latch clears. U18 monitors FIELD_12V independently of sensor attachment.

With one drive and five absent, the common hardware gate remains blocked regardless of firmware axis mask. With the E-stop loop open, its hardware permission path also remains blocked regardless of FIXTURE_ESTOP_PRESENT. Resolve these requirements with a concrete circuit/fixture proposal before motion. This worksheet authorizes no jumper/bypass or PCB modification.

Next powered work requires the actual fixture and instruments: stationary rail measurements with outputs inhibited, then drive-alarm/SRV-ON polarity and measured gate behavior. Define current limit from the board/fixture review; retain the reviewed 12.6 V input ceiling. No motor move is authorized by a PC handshake PASS or a firmware latch readback.
