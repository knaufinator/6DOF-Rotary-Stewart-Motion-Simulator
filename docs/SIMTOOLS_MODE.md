# SimTools mode

The R14 controller can be driven by [SimTools](https://www.xsimulator.net/) over its USB port, with no PC app running. You set the board up once with the project's app. After that you start SimTools and a game, and the board does the rest: homing, easing in, following, limits, and walking home when the data stops.

This page is for builders who use SimTools. Firmware build 49 or later is needed: `COM:MODE?` must answer `MODE:... st=1`.

## How it works, in one paragraph

SimTools sends six motion values (surge, sway, heave, roll, pitch, yaw) about 100 times a second as a short line of text. The board treats them like the motion the project's app would send. Its own motion cueing, pose filter, speed and acceleration governor, travel limits and kinematics turn them into arm positions. **SimTools never moves an arm directly**, so the board's limits always apply. The settings for how the motion feels (the "SimTools run settings") are stored on the board by the app.

## 1. One-time setup with the app

Do this with the app connected and SimTools closed. Only one program can have the USB port at a time.

1. **Commission the rig in native mode first.** Gear confirmed, travel limit set, all six arms homed and their home calibration saved, rig load set (unloaded / loaded), and **"home when the drive power comes on" switched on**. The board must be able to home itself, because nothing else will home it once the app is gone.
2. On the **Rig** page, set **Board mode** to **SimTools**. The wizard:
   - stores the SimTools run settings: the motion profile the board uses with SimTools (cue, filter, governor, travel window);
   - stores the SimTools options: bit range 12, axis order, and how long after the data stops the board ends the run (10 s);
   - switches the board to SimTools mode. The board refuses this and tells you why if anything from step 1 is missing.
3. The wizard then shows the SimTools settings below. Close the app.

The setting survives power-offs. A board that was never switched stays in native mode and behaves exactly as before.

## 2. SimTools settings (Interface Settings, Interface 1)

| Field | Value |
|---|---|
| Interface Type | Serial |
| ComPort | the board's USB port (the same COM port the app used) |
| BitsPerSec | 115200 (any value works: the port is USB) |
| Data Bits / Parity / Stop Bits | 8 / None / One |
| Output - Bit Range | **12** |
| Output - Type | **Decimal** (not Binary) |
| Startup - Output | *(empty)* |
| Interface - Output | **`<Axis1a>,<Axis2a>,<Axis3a>,<Axis4a>,<Axis5a>,<Axis6a>X`** |
| Shutdown - Output | *(empty)* |
| Output Rate | **10** ms |

Copy the Interface - Output line exactly, with the commas and the capital `X` at the end. It is the same string the 2020 firmware used, so an old setup only needs the axis order checked.

**Axis Assignments** (one motion per axis, 100 %):

| Axis | DOF |
|---|---|
| Axis1a | Surge |
| Axis2a | Sway |
| Axis3a | Heave |
| Axis4a | Roll |
| Axis5a | Pitch |
| Axis6a | Yaw |

Leave SimTools's axis limits and filters at their game defaults to begin with, and tune the feel there per game. The board's own limits stay in charge whatever SimTools sends.

**If an axis moves the wrong way** (for example, braking tilts the seat back), tick that axis's invert box in the app's SimTools options, or invert it in SimTools.

## 3. Everyday use (no app)

1. Switch on the board's power, then the **drive power**. The board homes all six arms by itself, in about 20 s.
2. Start SimTools, then the game. About half a second after the data starts, the platform **eases in** from home and follows the game.
3. **Pause, menus, loading screens.** If SimTools stops sending, the platform holds where it is. After 3 s it walks home slowly and waits there. When the data comes back it eases in again.
4. **Quit the game or SimTools.** The board walks home. 10 s after the last data it ends the run and the arms are at rest, still referenced.
5. **E-stop.** Pressing it pauses the run at once and nothing moves. When you release it, the board re-references and eases back in by itself.
6. **Switching off.** Stop the game, wait until the arms are home, then switch off the drive power.

What the board will **not** do:

- It will not move before all six arms are homed since power-on. If homing failed, switch the drive power off and on again.
- It will not start with the E-stop pressed, a drive in alarm, or the drives off.
- It will not start from a single stray line of data. It needs a steady stream.
- After it ends a run itself (a fault, a drive alarm, motion beyond its limits), it waits 3 s before it accepts data again. After **two** such ends within a minute it stops following until SimTools has been silent for 5 s. Stop the game or SimTools, check the rig, and start again.

## 4. What the board is doing: reading its state

The app's status panel shows this. With a serial terminal that sends the project's command frames, `COM:SIMTOOLS?` answers one line, for example:

```
SIMTOOLS:mode=simtools state=RUN why=RUNNING setup=OK data=1 age_ms=4 bits=12 map=1,2,3,4,5,6 end_ms=10000 recipe=ok lines=11 ...
```

| `state` / `why` | Meaning |
|---|---|
| `IDLE` / `NO_DATA` | Ready, waiting for SimTools data |
| `IDLE` / `NEEDS_HOME` | Not homed: switch the drive power off and on |
| `IDLE` / `DRIVES_OFF`, `DRIVE_ALARM` | Drive power is off, or a drive is in alarm |
| `IDLE` / `ESTOP` | The E-stop is pressed |
| `IDLE` / `AUTOHOME_BUSY` | The board is homing |
| `IDLE` / `NOT_AT_REST` | The previous run is still walking home |
| `IDLE` / `NO_RECIPE`, `GEAR_NOT_CONFIRMED`, `LIMIT_NOT_STORED`, `HOMECAL_NOT_STORED`, `RIG_LOAD_UNSET` | The one-time setup is incomplete: connect the app |
| `SETUP`, `ARM`, `OPEN` / `STARTING` | Starting a run (under a second) |
| `RUN` / `RUNNING` | Following SimTools |
| `RUN` / `SILENCE` | Data stopped: holding, walking home or waiting at home |
| `STOP` / `ENDING` | Ending the run in order (walking home) |
| `COOL` / `COOLDOWN` | 3 s pause after a run the board ended itself (`last_end=` names why) |
| `LOCKED` / `LOCKED_TWO_ENDS` | Two such ends in a minute: stop SimTools for 5 s |
| `IDLE` / `APP_CONNECTED` | The app is talking to the board. SimTools runs wait 5 s after its last command |
| `OFF` / `NATIVE` | The board is in native mode |

`bad=` counts lines that were not valid SimTools frames, and `clamped=` counts values above the bit range. If `bad` keeps rising, check the Interface - Output string, the bit range and Output Type Decimal.

## 5. Back to native mode

Close SimTools, connect the app, and set **Board mode** to **Native** on the Rig page. The command is `COM:MODE native`, accepted at any time. If the board was following SimTools, it first walks home. Everything in native mode then works exactly as before. The SimTools settings stay stored for next time.

The app can always talk to the board, even in SimTools mode. The board recognises the app's command frames, and SimTools's text can never look like one.

## 6. Troubleshooting

| Symptom | Check |
|---|---|
| Nothing moves, `why=NO_DATA` | SimTools is not sending to this port: check the COM port, start a game, look at SimTools's output test |
| `bad=` rising, nothing moves | Interface - Output string (commas, capital `X`), Output - Type **Decimal**, bit range 12 |
| Moves, but an axis is the wrong way round | Invert that axis (app SimTools options, or SimTools) |
| Moves far too little / too much | Tune in SimTools (DOF strength) first; the board's own feel is the SimTools run settings in the app |
| The board homes again whenever SimTools starts | SimTools resets the board when it opens the port. See the note below and report it |
| `LOCKED` | The board ended two runs in a minute. Read `last_end=` (for example `CUE_CLIP`: the motion asked for more than the travel allows; `LIVE_DIVERGENCE`: too fast). Lower the strength in SimTools, then stop SimTools for 5 s |

Note on the USB port: the board's port can reset the processor when a program raises RTS while opening it. SimTools normally does not. If yours does, tell the project, and switch on "home at boot" in the app so the board homes itself after such a reset.

## Reference (for developers)

- Wire: `d,d,d,d,d,dX` (six decimal fields of 1..6 digits; spaces, CR and LF ignored; anything else drops the whole frame). Value v maps to (2v − max)/max × 100 % of the axis scale; above max is clamped.
- Board commands: `COM:MODE? | native | simtools`, `COM:SIMTOOLS? | CFG <bits> <m1..m6> <end_ms> | CLEAR | ADD <line> | SAVE | ERASE | LINE? <i>`.
- Code: `controller/include/R14SimTools.h` (parser, value map, run settings rules, the board's runner); host tests `controller/tests/test_r14_simtools.cpp` and the `st49_*` plant scenarios.
