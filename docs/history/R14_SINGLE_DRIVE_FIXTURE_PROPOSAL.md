> **Superseded (note added 2026-11-19, file moved from `docs/`).** No record was found that this fixture was built; by 2026-11-18 all six drives were connected, and bench work continued in the commissioning build described in [R14 commissioning mode](../R14_AXIS0_COMMISSIONING.md). Current state: [R14 bench status](../R14_BENCH_STATUS.md).

# R14C2 single-drive bench fixture proposal, 14 November 2026

Status: PROPOSAL ONLY. Not assembled, connected, flashed or qualified. This changes absent-drive fault coverage and needs a project decision before implementation. It does not itself enable motor testing.

## Current evidence

Reported bench state: 12 V connected, E-stop header shorted, axis-0 drive/motor powered, arm attached and external camera focused. Read-only status over the board's USB serial port: driver rail 5001 mV, alarms=0x3e (axis 0 low/healthy; axes 1-5 high), pulse_enable=0, torque_q_all=0, motion_qualified=0, field_good_local=0, field_fault=1. Field feed is disabled by the installed locked firmware initialization. Its E-stop query reports the latched software state ACTIVE, not the raw loop voltage. Neither field_fault=1 nor latched ACTIVE alone proves a wiring failure.

Camera index 1 shows the output hub and arm extending right; its end and full swept travel are outside the view. That view cannot establish a collision-free angle envelope. A fresh camera frame is an observation, not an independent stop function.

## Why the PCB blocks a single drive

Each absent drive leaves its optocoupler collector high. U29/U30 hold that axis's servo latch clear. U31/U32/U33 AND all six latches. U41 ANDs ALL_TORQUE_ENABLED, FIELD_VGOOD_3V3 and ARM_CLEAR_N into U11's clear input. An axis mask in software cannot change those connections.

## Concrete proposed fixture

Keep J3/MOTOR 0 connected only to the real drive. On the five unused drive connectors, use isolated, clearly labelled mating diagnostic plugs with a single connection per plug:

| PCB connector | Absent logical axis | Proposed plug connection |
| --- | --- | --- |
| J4 | 1 | pin 23 to pin 10 |
| J5 | 2 | pin 23 to pin 10 |
| J6 | 3 | pin 23 to pin 10 |
| J7 | 4 | pin 23 to pin 10 |
| J8 | 5 | pin 23 to pin 10 |

Every other plug contact remains unconnected. In particular pin 9 carries the approximately 16.47 V auxiliary supply and is NOT involved. Verify physical connector numbers and continuity with all power removed; these are electrical pin numbers, not a front/back drawing. Do not add bare jumpers or alter J3.

Each proposed plug closes only its existing optocoupler input circuit:

```
VINRAW -> existing 1.5 kohm resistor -> alarm optocoupler LED
       -> connector pin 23 -> proposed diagnostic link -> pin 10/GND
```

The existing optocoupler then pulls the corresponding logic alarm low, simulating a healthy absent drive. Schematic and PCB netlists in the ordered 2 November C2 snapshot both independently map J4-J8 pin 23 to M1-M5_ALARM_DRV and pin 10 to GND. The current R30-R35 resistance is 1.5 kohm. At an illustrative 12 V and 1.2 V LED drop the added load is about 7.2 mA per plug / 36 mA for five; actual rail/current/logic levels need measurement.

## Consequences and remaining gates

This deliberately prevents detecting a missing/faulted drive on the five simulated channels. Therefore the fixture must never be used for six-drive operation, or while any real drive occupies a simulated channel. Remove all diagnostic plugs before normal qualification. Preserve the original PCB and real-axis alarm circuit. No PCB cuts/solder changes or short across U41/U11 is proposed.

The real axis-0 alarm remains connected and should still clear its own latch and the common pulse gate. The E-stop, power supervision and hardware latch chain remain in circuit. Those are circuit predictions requiring physical validation, not measured stopping behavior.

The commissioning image would have to explicitly report active_axis_mask=0x01 and simulated_alarm_mask=0x3e in its PC handshake/status, reject axes 1-5, disable automatic homing with Hall absent, impose finite pulse/time/rate bounds, and discard queued motion on every fault/reconnect. A fresh arm request and independent starting pose/travel reference are required. The current prepared image implements none of that motion admission; it remains locked.

Before a move, independently verify supply and field-good, raw E-stop level, alarm/enable polarity and pulse inhibition using the multimeter and oscilloscope. Measure STEP/DIR with the drive motion path isolated first. The arm is attached, so mechanical clearance and stopping margin must be established before choosing the first pulse count/rate. A short across E-stop pins provides no operator-operated emergency-stop control; disposition a real accessible stop for powered motion.

Alternative: connect all six real drives with their actual healthy alarm paths, retaining the original hardware chain, while commissioning firmware still allows only axis 0. This avoids the proposed absent-drive simulation but does not remove the firmware/mechanical acceptance requirements.
