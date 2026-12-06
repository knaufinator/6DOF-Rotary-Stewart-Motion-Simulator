# SimTools mode

The R14 controller can be driven by [SimTools](https://www.xsimulator.net/) over its USB port, with no PC app running. You set the board up once with the project's app. After that, you start SimTools and a game. The board homes itself and follows SimTools while keeping all its speed and travel limits. When SimTools stops sending, it holds the last position.

This page is for builders who use SimTools. You need firmware build 49 or later: `COM:MODE?` must answer `MODE:... st=1`.

## How it works

SimTools sends six motion values (surge, sway, heave, pitch, roll, yaw) as a short line of text about 100 times a second. It uses the same string, axis order and signs as the project's 2020 firmware.

**In SimTools mode the board adds no motion cueing and no smoothing.** There is no washout, no tilt coordination and no low-pass filter on the board. The feel comes entirely from SimTools: its axis assignments, DOF strength and filters. The board turns each value straight into a platform position, then applies its limits and kinematics. **SimTools never moves an arm directly.**

The board keeps all of its protections:

- no motion until all six arms are homed
- the speed and acceleration governor
- lane speed and step limits
- the travel window
- the soft limit at full scale
- ending the run on clipping or divergence
- the E-stop
- drive alarm handling

## 1. One-time setup with the app

Do this with the app connected and SimTools closed. Only one program can use the USB port at a time.

1. **Commission the rig in native mode first.** All of these must be done:
   - gear confirmed
   - travel limit set
   - all six arms homed, with their home calibration saved
   - rig load set (unloaded or loaded)
   - **"home when the drive power comes on" switched on**. The board has to be able to home itself, because nothing else will once the app is gone.
2. On the **Rig** page, set **Board mode** to **SimTools**. The wizard:
   - stores the SimTools run settings. The built-in default uses no cueing and no filters, keeps the governor on, and sets a 15° travel window with gentle speed caps.
   - stores the SimTools options: bit range 12, the 2020 axis order and signs, and "hold when the data stops".
   - switches the board to SimTools mode. If anything from step 1 is missing, the board refuses and says why.
3. The wizard shows the SimTools settings below. Close the app.

The setting survives power-offs. A board that was never switched stays in native mode and behaves exactly as before.

## 2. SimTools settings (Interface Settings, Interface 1)

| Field | Value |
|---|---|
| Interface Type | Serial |
| ComPort | the board's USB port (the same COM port the app used) |
| BitsPerSec | 250000 (any value works, because the port is USB) |
| Data Bits / Parity / Stop Bits | 8 / None / 1 |
| Output - Bit Range | **12** |
| Output - Type | **Decimal** (not Binary, not Hex) |
| Startup - Output | *(empty)* |
| Interface - Output | **`<Axis1a>,<Axis2a>,<Axis3a>,<Axis4a>,<Axis5a>,<Axis6a>X`** |
| Shutdown - Output | *(empty)* |
| Output Rate | **10** ms (1 ms also works) |

Copy the Interface - Output line exactly, including the commas and the capital `X` at the end. **A SimTools setup made for the 2020 firmware works unchanged.**

**Axis Assignments** (the 2020 order):

| Axis | DOF | Positive means |
|---|---|---|
| Axis1a | Surge | platform forward |
| Axis2a | Sway | platform to the **left** |
| Axis3a | Heave | platform up |
| Axis4a | Pitch | nose **down** |
| Axis5a | Roll | left side up |
| Axis6a | Yaw | nose turns left |

On each axis, 0 means the full travel the board allows in the negative direction, 2048 is neutral, and 4095 is the full positive travel. The board's full travel on an axis is about 90 % of what the rig can reach on that axis alone; on the default geometry that is 177 mm and 16°. Whatever combination of axes SimTools asks for, the board's travel window and governor cap the result.

**If an axis moves the wrong way**, tick that axis's invert box in the app's SimTools options, or invert it in SimTools.

## 3. Everyday use (no app)

1. Switch on the board, then the **drive power**. The board homes all six arms by itself in about 20 s.
2. Start SimTools, then the game. About half a second after the data arrives, the platform eases in from home over about 3 s, then follows SimTools.
3. **When SimTools stops sending** (pause, menu, game quit), the platform **holds where it was** and the drives stay on. When data comes again, it carries on, catching up at the governor's speed. At the end of a game, SimTools brings the rig back to neutral itself.
4. **E-stop.** Pressing it pauses everything at once; nothing moves. When you release it, the board re-references and eases back in by itself.
5. **If the board ends a run itself**, it is because the motion asked for more travel or speed than allowed (`CUE_CLIP`, `LIVE_DIVERGENCE`). The board eases home, waits 3 s, and starts again if data is still arriving. If this happens often, lower the strength in SimTools.
6. **Switching off.** Let SimTools bring the rig to neutral, close SimTools, then switch off the drive power.

The board does **not** move:

- before all six arms have been homed since power-on. If homing failed or a drive alarmed, switch the drive power off and on.
- while the E-stop is pressed, a drive is in alarm, or the drives are off.
- on a single stray line of data. It needs a steady stream.

Two options can be set from the app. Both are off by default:

- **walk home after N seconds of silence**
- **end the run after N seconds of silence** (the arms walk home and the drives disarm)

## 4. Reading the board's state

The app's status panel shows the state. Over the project's command link, `COM:SIMTOOLS?` answers one line, for example:

```
SIMTOOLS:mode=simtools state=RUN why=RUNNING setup=OK data=1 age_ms=4 bits=12 map=1,-2,3,5,-4,6 walk_ms=0 end_ms=0 recipe=ok lines=10 ...
```

| `state` / `why` | Meaning |
|---|---|
| `IDLE` / `NO_DATA` | ready, waiting for SimTools data |
| `IDLE` / `NEEDS_HOME` | not homed: switch the drive power off and on |
| `IDLE` / `DRIVES_OFF`, `DRIVE_ALARM` | the drive power is off, or a drive is in alarm |
| `IDLE` / `ESTOP` | the E-stop is pressed |
| `IDLE` / `AUTOHOME_BUSY` | the board is homing |
| `IDLE` / `NOT_AT_REST` | the previous run is still walking home |
| `IDLE` / `NO_RECIPE`, `GEAR_NOT_CONFIRMED`, `LIMIT_NOT_STORED`, `HOMECAL_NOT_STORED`, `RIG_LOAD_UNSET` | the one-time setup is incomplete: connect the app |
| `SETUP`, `ARM`, `OPEN` / `STARTING` | starting a run (takes under a second) |
| `RUN` / `RUNNING` | following SimTools |
| `RUN` / `SILENCE` | SimTools has stopped sending: holding the last position |
| `STOP` / `ENDING` | ending the run in order (the optional end, or the app took over) |
| `COOL` / `COOLDOWN` | a 3 s pause after a run the board ended itself (`last_end=` says why) |
| `IDLE` / `APP_CONNECTED` | the app is talking to the board; SimTools waits until 5 s after the app's last command |
| `OFF` / `NATIVE` | the board is in native mode |

`bad=` counts lines that were not valid SimTools frames. `clamped=` counts values above the bit range. If `bad` keeps rising, check the Interface - Output string, the bit range, and that Output - Type is Decimal.

## 5. Back to native mode

Close SimTools, connect the app, and set **Board mode** to **Native** on the Rig page. This sends `COM:MODE native`, which the board accepts at any time. If the board was following SimTools, it first walks home. Native mode then works exactly as before. The SimTools settings stay stored for next time.

The app can always talk to the board, even in SimTools mode. The board recognises the app's command frames, and SimTools's text can never look like one.

## 6. Troubleshooting

| Symptom | Check |
|---|---|
| Nothing moves, `why=NO_DATA` | SimTools is not sending to this port. Check the COM port, start a game, or use SimTools's Output Testing |
| `bad=` rising, nothing moves | the Interface - Output string (commas, capital `X`), Output - Type **Decimal**, bit range 12 |
| An axis moves the wrong way | invert that axis (in the app's SimTools options, or in SimTools) |
| Too little or too much motion | tune in SimTools (DOF strength, axis limits). The board passes the values through unfiltered and only limits them |
| Harsh, jerky motion | the board does no smoothing in SimTools mode; use SimTools's filters |
| The board homes again whenever SimTools starts | SimTools resets the board when it opens the port. Report it, and ask for "home at boot" in the app |
| Runs keep ending (`COOL`, `last_end=CUE_CLIP` or `LIVE_DIVERGENCE`) | SimTools asks for more travel or speed than the board allows. Lower the strength in SimTools |

## Reference (for developers)

- **Wire format:** `d,d,d,d,d,dX`, six decimal fields of 1 to 6 digits. Spaces, CR and LF are ignored; any other character drops the whole frame.
- **Value mapping:** value v maps to (2v − max)/max × 100 % of the axis scale. Values above max are clamped.
- **Default axis map:** board surge, sway, heave, roll, pitch, yaw ← SimTools axes `+1, −2, +3, +5, −4, +6`.
- **Board commands:**
  - `COM:MODE? | native | simtools`
  - `COM:SIMTOOLS? | CFG <bits> <m1..m6> <walk_ms> <end_ms> | DEFAULT | CLEAR | ADD <line> | SAVE | ERASE | LINE? <i>`
- **Default run settings** (`COM:SIMTOOLS DEFAULT`):
  - `MCA:preset:off`
  - `COM:CUE 1000 100000 0 100`
  - `COM:TUNE` with the pose low-pass off and no interpolation
  - `COM:TILT OFF`
  - `COM:CUEAX RESET`
  - `COM:CUEMODE FRAME`
  - `COM:GOV on 1 use 800 …`
  - `COM:PADSEL 1`
  - `COM:PROFILE $T 65000 $D`
  - `COM:STREAM LIVE $T $A 1 <15° in pulses> 86000 1720 3800 0 50 0 63`
- **Code:** `controller/include/R14SimTools.h`. Host tests: `controller/tests/test_r14_simtools.cpp` and the `st49_*` plant scenarios.
