# Home-sensor collector board

[Repository](../../../README.md) · [Hardware](../../README.md) · [R14 controller](../6dof2_r14/README.md) · [Recovered design files](exports/README.md)

**Design traced from the drawings; the physical board, cable and sensors are not yet checked.** This is the small breakout that gathers the six arm home sensors onto one cable. It is the original 2020 "Sensor array for 6dof" REV 1.0 board: one RJ45 jack (U1) and six 3-pole screw terminals (M1 to M6), with no active parts. One straight-through 8P8C cable connects it to jack **J12 "HALL COLLECTOR"** on the [R14C2 controller](../6dof2_r14/README.md), which supplies the 12 V sensor feed and reads the six outputs.

[![Hook-up diagram: one sensor's three wires on a terminal, and six terminals onto J12 contacts 3 to 8](images/collector-wiring.svg)](images/collector-wiring.svg)

[Schematic (PNG)](exports/Schematic_Sensor_array.png) · [PCB top view (PNG)](exports/PCB_Sensor_Array.png) · [Gerber/drill ZIP](exports/Sensor_Array_Gerber_PCB.zip) · [BOM](exports/BOM_Sensor_array.csv) · [Sensor selection](../6dof2_r14/SENSOR_IO_SELECTION.md) · [Field interface contract](../6dof2_r14/FIELD_INTERFACE_CONTRACT.md)

## The short version

Every sensor is wired the same way; only the terminal changes.

| Sensor wire (assumed) | Screw on the collector (silk) | Function | Shared or per sensor |
| --- | --- | --- | --- |
| Brown | `V+` (middle screw) | +12 V sensor supply | Shared: J12 contact 2, `FIELD_12V` |
| Blue | `Gnd` | 0 V | Shared: J12 contact 1, `GND` |
| Black | `Out` | Switched output, sinks to 0 V | One per sensor: J12 contacts 3 to 8 |

| Motor | Collector terminal | J12 contact | Status bit in `hall_nc` |
| ---: | :---: | ---: | --- |
| 0 | M1 | 3 | `0x01` |
| 1 | M2 | 4 | `0x02` |
| 2 | M3 | 5 | `0x04` |
| 3 | M4 | 6 | `0x08` |
| 4 | M5 | 7 | `0x10` |
| 5 | M6 | 8 | `0x20` |

Three things to know before touching it:

- **The wire colours are not confirmed for this sensor.** They come from two datasheets for the NJK-5002C, the normally-open version of the same body. No NJK-5002D sheet stating colours was found. Read the legend on your sensor and follow it if it differs.
- **J12 contact 2 carries +12 V.** The cable goes only between this board and J12. Never plug it into J10 "NETWORK", a computer, a switch or any Ethernet device.
- **Nothing here has been proven on the real parts.** The mapping is read from the schematic, the Gerber copper and the R14C2 netlist. The [meter check](#wiring-step-by-step) below is what proves it.

## What is confirmed and what is not

| Item | Status | Basis |
| --- | --- | --- |
| Terminal screw to RJ45 contact, all 18 screws | Traced | 2020 schematic and, independently, the copper in the Gerbers; they agree |
| J12 contact to net, optocoupler, expander pin and LED | Traced | R14C2 ordered netlist, 2 November 2026 |
| Expander bit to `hall_nc` status bit | Traced | Firmware source: `hall_closed_mask = ~GPA & 0x3f` |
| J12 silkscreen "HALL COLLECTOR", J10 "NETWORK" | Traced | R14 board-label register |
| Brown = V+, blue = 0 V, black = output | **Assumed** | NJK-5002C datasheets only; not confirmed for the NJK-5002D |
| The sensors in hand are NJK-5002D (NPN, normally closed) | **Not checked** | Selected in the design notes; the labels have not been read |
| Physical collector board matches these drawings | **Not checked** | Never continuity-tested |
| Cable is straight-through, contact 1 to 1 through 8 to 8 | **Not checked** | Required by the design; the actual cable is unmeasured |
| Collector U1 footprint pad numbers equal the jack's contact numbers | Traced | Pad 1 position in the Gerbers matches the Stewart SS-6488S-A-NF drawing (CT640092, PCB layout seen from component side) |
| R14C2 J12 footprint pad numbers equal the jack's contact numbers | **Not checked** | J12 (Amphenol RJHSE-5080) uses a custom footprint laid out as the mirror image of the collector jack's. That is correct if the RJHSE-5080 is a tab-up jack, as distributors list it, but the Amphenol drawing does not label its contact tails and was not checked. The [jumper check](#wiring-step-by-step) through J12 is the proof |
| Motor n is wired to terminal M(n+1) | Convention | Keeps status bit n equal to motor n |
| Behaviour with sensors fitted and powered | **Not tested** | No powered sensor test has been run on R14 |

## The board

![Assembled collector board from the original build](images/collector-photo.jpg)

The photo does not show the terminal numbers; use the top view below and the M1 to M6 silkscreen on the board.

The board is 61.7 × 41.1 mm (2.43 × 1.62 in), two copper layers. U1 is a shielded 8P8C jack (BOM: `SS-6488S-A-NF`). M1, M2 and M3 are along one long edge and M4, M5 and M6 along the other, each with its wire entry facing outward.

![Collector PCB top view from the original export](images/collector-pcb-top.png)

### Screw order

The silkscreen beside every terminal reads `Out V+ Gnd` when you face that terminal's wire entry, so `V+` is always the middle screw. Because the two rows face opposite ways, the order differs when you look at the whole board from above:

| Row, seen from the top with the RJ45 on the left | Left screw | Middle screw | Right screw |
| --- | --- | --- | --- |
| Top row: M1, M2, M3 | `Gnd` | `V+` | `Out` |
| Bottom row: M4, M5, M6 | `Out` | `V+` | `Gnd` |

This order comes from the copper: on each terminal the pad wired to RJ45 contact 1 is `Gnd`, the pad wired to contact 2 is `V+`, and the remaining pad runs alone to that terminal's contact.

### Schematic

![Collector schematic: six terminals to one RJ45](images/collector-schematic.png)

Terminal pin 1 is ground, pin 2 is 12 V and pin 3 is that terminal's output. The [full sheet](exports/Schematic_Sensor_array.png) and the other recovered files are in [exports/](exports/README.md).

## Full signal chain

From the sensor to the number you read on the console:

| Motor | Terminal | U1 / J12 contact | R14 net | Optocoupler | MCP23017 U15 | `hall_nc` bit | Green / red LED |
| ---: | :---: | ---: | --- | --- | --- | --- | --- |
| 0 | M1 | 3 | `HALL_0_FIELD` | U19 channel 1 | GPA0 (pin 21) | `0x01` | D16 / D22 |
| 1 | M2 | 4 | `HALL_1_FIELD` | U19 channel 2 | GPA1 (pin 22) | `0x02` | D17 / D23 |
| 2 | M3 | 5 | `HALL_2_FIELD` | U19 channel 3 | GPA2 (pin 23) | `0x04` | D18 / D24 |
| 3 | M4 | 6 | `HALL_3_FIELD` | U19 channel 4 | GPA3 (pin 24) | `0x08` | D19 / D25 |
| 4 | M5 | 7 | `HALL_4_FIELD` | U20 channel 1 | GPA4 (pin 25) | `0x10` | D20 / D26 |
| 5 | M6 | 8 | `HALL_5_FIELD` | U20 channel 2 | GPA5 (pin 26) | `0x20` | D21 / D27 |

| J12 contact | R14 net | Function | Collector screws |
| ---: | --- | --- | --- |
| 1 | `GND` | Sensor 0 V return | All six `Gnd` |
| 2 | `FIELD_12V` | Switched, protected +12 V sensor feed | All six `V+` |
| 3 | `HALL_0_FIELD` | Motor 0 output | M1 `Out` |
| 4 | `HALL_1_FIELD` | Motor 1 output | M2 `Out` |
| 5 | `HALL_2_FIELD` | Motor 2 output | M3 `Out` |
| 6 | `HALL_3_FIELD` | Motor 3 output | M4 `Out` |
| 7 | `HALL_4_FIELD` | Motor 4 output | M5 `Out` |
| 8 | `HALL_5_FIELD` | Motor 5 output | M6 `Out` |

How one channel works on the controller: `FIELD_12V` feeds a 1.1 kΩ resistor (R84 to R89) and the optocoupler LED, and the LED's cathode goes out on the `Out` wire. When the sensor conducts it sinks roughly 10 mA to ground, the optocoupler turns on and pulls the 3.3 V sense line low. The firmware inverts that reading, so a **1** in `hall_nc` means "sensor conducting". The controller already provides the pull-up; do not add one at the collector.

- **Green LED on, bit = 1:** the sensor is conducting. For a normally-closed sensor this is the arm away from its magnet.
- **Red LED on, bit = 0:** the line is open. That is either the arm at its magnet, or an unplugged cable, a broken wire or a missing sensor. The signal alone cannot tell these apart.
- **Both LEDs dark:** the 5 V indicator supply, or the separately switched feed to the red LEDs, is off. This is not a sensor reading.

![R14C2 corner with J12, J10 and the twelve indicator LEDs](images/r14c2-j12-location.jpg)

Seen from the top with the connector edge toward you, J12 is the right-hand 8P8C jack on the R14C2, with J10 "NETWORK" to its left. The LEDs run channel 0 to channel 5 from left to right.

## Sensor compatibility

The R14 design selects the **NJK-5002D**: an M12, 3-wire, NPN, normally-closed Hall proximity switch. See the [sensor selection](../6dof2_r14/SENSOR_IO_SELECTION.md) for the reasoning.

| Requirement | Why | If it is wrong |
| --- | --- | --- |
| NPN (sinking) output | The input sources current from 12 V through the optocoupler and needs a switch to ground | A PNP sensor never turns the input on; the bit stays 0 |
| Normally closed (suffix D) | The firmware treats "conducting" as the healthy away-from-magnet state, so a cut wire shows as a fault | An NJK-5002C (normally open) reads inverted: 0 away from the magnet, 1 at it |
| Runs on 12 V | The controller supplies nominal 12 V on contact 2 through a protected feed | See the supply note below |
| Sinks at least 10 mA | Each input draws roughly 10 mA when closed | The family is rated well above this |

Supply note: the selected OMCH NJK-5002D is rated 10 to 30 V DC ([decisions](../6dof2_r14/DECISIONS.md)); some other vendors publish a lower minimum. The controller's field-supply monitor trips at about 11 V falling. A 10 V-minimum part therefore has little margin at the far end of a long cable, so bench-check each sensor at 12 V before fitting it.

## Cable

- **Straight-through 8P8C**, contact 1 to 1 through 8 to 8, all eight conductors present. An ordinary straight Ethernet patch cable has this pinning. The bench plan assumes a 15 ft run.
- **Not a crossover cable**, and not the crossover adapter used with the older R13 setup. A crossover moves 12 V and ground onto signal contacts.
- Do not identify contacts by conductor colour. Meter them.

## Wiring, step by step

Do all of this with the controller unpowered, except step 4, which powers it briefly with no sensors fitted. Nothing in this procedure moves a motor.

1. Stop any running test. Remove 12 V from the controller (J9 "12V IN") and unplug the cable from J12.
2. Read each sensor's label. It must say **NJK-5002D**, NPN, NC. Compare its printed colour legend with brown = +, blue = −, black = output. If the label differs, follow the label and note it.
3. Meter the collector with the cable plugged into the collector only. Contact 1 is at the left when you hold the plug with the latch tab down, the gold contacts up and the cable toward you.
   - all six `Gnd` screws are connected together, and to contact 1 at the free plug;
   - all six `V+` screws are connected together, and to contact 2;
   - `Gnd` to `V+` is open;
   - each `Out` screw is isolated from the others, and M1 to M6 `Out` reach contacts 3 to 8 in order.

   If any reading differs, stop: do not fit sensors or plug into J12.
4. Prove the J12 end before any sensor is fitted. Step 3 tests only the collector and cable; this is the only test of the J12 footprint numbering. Plug the cable into J12, power the controller, send `R14:FIELD=1`, wait a second, then send `R14:STATUS`:
   - a meter across `V+` and `Gnd` at any terminal reads about +12 V, with `V+` positive;
   - `hall_nc=0x00` with nothing connected;
   - a jumper from M1 `Out` to M1 `Gnd` sets bit `0x01` and lights green D16, and likewise M2 to M6 set `0x02` to `0x20`, one bit each. Take care not to touch `V+` with the jumper.

   If the voltage is missing or reversed, or a jumper sets the wrong bit, stop and do not fit sensors. Then power off and unplug the cable from J12. This is the expected behaviour from the schematic and has not yet been tried on the hardware.
5. Bench-check each sensor before fitting it: brown to +12 V, blue to 0 V, a 1 kΩ to 10 kΩ resistor from brown to black, and a meter from black to blue. With no magnet it should read near 0 V (closed); with the magnet at the face it should read near 12 V (open). Try both magnet faces, because many Hall switches respond to one pole only.
6. Land the wires, motor 0 on M1 through motor 5 on M6: **black to `Out`, brown to `V+`, blue to `Gnd`**. Leave no stray strands between screws and tug-test each wire.
7. Meter `V+` to `Gnd` at the collector again with the sensors fitted. It must not read as a short.
8. Plug the cable into the collector and into J12 "HALL COLLECTOR".

## First power-up check

1. Power the controller. On the local serial console send `R14:FIELD=1`, wait a second, then `R14:STATUS` (repeat it if `field_good_local` is still 0).
2. Expect `field_good_local=1` and `field_fault=0`. If `field_fault=1`, or `field_good_local` stays 0, power off: something is shorted or reversed.
3. With every arm away from its magnet, expect `hall_nc=0x3f` and six green LEDs (D16 to D21). With nothing plugged into J12 it reads `hall_nc=0x00`.
4. Bring a magnet to one sensor at a time. That sensor's bit must clear and its LED change from green to red:

| Magnet at | none | Motor 0 | Motor 1 | Motor 2 | Motor 3 | Motor 4 | Motor 5 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `hall_nc` | `0x3f` | `0x3e` | `0x3d` | `0x3b` | `0x37` | `0x2f` | `0x1f` |
| LED that turns red | none | D22 | D23 | D24 | D25 | D26 | D27 |

Reading the result:

- A bit that is 0 with no magnet: that channel is open. Check for an unplugged or broken wire, black on the wrong screw, or a normally-open (5002C) sensor.
- A different bit clears: two `Out` wires are swapped.
- No bit clears: wrong magnet pole or too large a gap.

If a result does not make sense, unplug the sensors and repeat the jumper check from [step 4 of the wiring procedure](#wiring-step-by-step): it tests the cable, the jack and the bit order without the sensors.

## Hazards

- **12 V on a network-style plug.** Contact 2 is +12 V. Plugging this cable into J10 "NETWORK" or any Ethernet port puts 12 V into equipment that is not built for it; the field fuse does not protect that port. Never plug an Ethernet device into J12 either.
- **Crossover cables and the old R13 adapter are incompatible.** Use a straight-through cable only.
- **Brown and blue swapped is reverse polarity on the sensor.** Whether these sensors survive that is unknown, which is why the colour check comes first.
- **Do not plug, unplug or wire J12 during a run.** A `V+` to `Gnd` short trips the field supply protection, the field-good signal drops and the controller withdraws pulse permission, stopping motion.
- **The LEDs are not a safety verdict.** Red can mean a magnet, an open wire or a lost feed.

## What the firmware does with the sensors today

The sensors appear in `R14:STATUS` (`hall_nc`) and on the LEDs. The current firmware configuration does not use them for homing: arm/home commands are blocked pending physical qualification, and the bench work uses a camera as the home reference for now. Wiring the sensors therefore does not change how the platform homes or moves until that firmware work is done. See the [firmware evidence](../6dof2_r14/FIRMWARE_STATUS.md) and [bring-up plan](../6dof2_r14/BRINGUP.md).

## Files in this package

| Path | Contents |
| --- | --- |
| [images/collector-wiring.svg](images/collector-wiring.svg) | Hook-up diagram drawn for this guide |
| [images/](images/) | Schematic excerpt, PCB top view, board photo and the annotated R14C2 J12 corner |
| [exports/](exports/README.md) | Original schematic and PCB images, BOM and Gerbers, byte-identical to the 2021 commit, with hashes |

Controller-side sources used for the trace: the [R14C2 schematic netlist](../6dof2_r14/exports/2026-11-02-ordered/R14-schematic.net), the [field interface contract](../6dof2_r14/FIELD_INTERFACE_CONTRACT.md) and `controller/include/R14BoardIo.h`.
