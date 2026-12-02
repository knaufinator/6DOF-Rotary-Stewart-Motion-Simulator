# iRacing input (first version, tested offline only)

[Documentation](README.md) · [Repository overview](../README.md)

**Status: written and tested without the game.** It has not yet been run against an installed iRacing. The plugin `plugin_iracing.dll` ("iRacing SHM") builds, and the app lists it
like the Assetto Corsa plugin. It passes its tests against a fake iRacing made inside the test process, against
a dump of the real live memory map, and against a real `.ibt` telemetry file. Nothing has been run against the
game itself. Every point that still needs the real game is listed under [Unverified](#unverified-until-iracing-runs).

Supported now: **Assetto Corsa** (in testing on the rig). Next: **iRacing** (this plugin). Retired: Live for Speed.

## What it does

| | |
|---|---|
| Source | iRacing's live telemetry memory map `Local\IRSDKMemMapFileName`, read only. Nothing is sent to iRacing. |
| Wake-up | A reader thread sleeps on iRacing's data-valid event `Local\IRSDKDataValidEvent` and on its own stop event. It does not poll, so CPU stays near zero (tests: under 0.15 s of CPU per 1 s while waiting, with or without iRacing). |
| Variables | Every variable is looked up by name in the var headers. This happens at connect and again whenever the header's layout fields or `sessionInfoUpdate` change. All offsets are bounds checked. |
| Row | The newest of iRacing's rotating rows (the highest `tickCount`). The whole row is copied, then that row's `tickCount` is read again. If it is unchanged the copy is used. If it changed, the copy is torn: it is counted, and the plugin tries once more. |
| Output | The same six channels, units, signs, channel numbers and asymmetric percent scaling as `plugin_ac_raw` (contract in `app/plugins/ac_shm.h`), so the cueing downstream does not change. |
| Gate | Samples only while the player is in the car on track (`IsOnTrack`), with no replay playing (`IsReplayPlaying`), out of the garage (`IsInGarage`), and with `SessionTime` moving (not paused). Otherwise it delivers **no data**: the stream gets nothing, so the board holds, and `process()` fades to zero exactly as for an AC stall. |
| Restart | If `status` clears (iRacing closing) for `lost_ms` (3 s), the map is let go and reopened once a second until iRacing is back. The first sample after any break carries `RESYNC`, and the source time keeps increasing. |
| Per tick | No allocation and no logging. The row buffer is allocated at connect. Log lines appear only on connect, disconnect, re-resolve, and once every 10 s. |

Files:

* `app/plugins/plugin_iracing.c`: the plugin.
* `app/plugins/ir_shm.h`: layout, lookup, gate, conversion and copy rule. Pure C, shared with the test.
* `app/plugins/iracing.cmake`: build and tests, included from `app/CMakeLists.txt` and `app/plugins/CMakeLists.txt`.
* `app/tests/test_iracing.c`: the fake iRacing and the checks.
* `tools/iracing/ibt.py`: reads and writes `.ibt` files and dumps of the live map (no numpy).
* `tools/iracing/ir_axis_check.py`: measures iRacing's axis signs from a recorded `.ibt` file.
* `tools/iracing/test_ibt_tools.py`: tests the two tools.

### Licensing decision

iRacing's SDK (`irsdk_defines.h`, `irsdk_utils.cpp`) is distributed through the iRacing members' forum. No licence
could be verified a licence that allows copying it into this repository: third-party ports only quote a 2013
"all rights reserved" BSD-style attribution, and iRacing's general terms reserve all its software. So **no SDK
file and no SDK code is copied**. `ir_shm.h` defines the four structures the plugin needs (header 112 bytes,
var buffer 16, var header 144, disk sub header 32). They are written from the publicly described layout (pyirsdk,
the `iracing-telem` crate) and checked byte for byte against a dump of the real map. The struct names differ from
the SDK's. If the SDK is obtained later, its licence text should be read before any of it enters the repository.

## Memory map layout (what the plugin relies on)

All values are little-endian `int32` unless noted. The real dump shows `ver 2`, `tickRate 60`, 323 variables,
`numBuf 3`, `bufLen 8154`, rows 24 KiB apart, and a map of 1 191 936 bytes (1164 KiB).

| Offset | Field | Use |
|---|---|---|
| 0 | `ver` | Logged (2 in the dump) |
| 4 | `status` | Bit 0 = connected. Clear = iRacing closing or gone |
| 8 | `tickRate` | Rows per second (60), used for source time |
| 12 | `sessionInfoUpdate` | Changes on a session change: re-resolve |
| 16 / 20 | `sessionInfoLen` / `sessionInfoOffset` | Session YAML (not read by the plugin) |
| 24 / 28 | `numVars` / `varHeaderOffset` | Var header array |
| 32 / 36 | `numBuf` / `bufLen` | Rotating rows (3, at most 4) and their length |
| 48 + 16 i | `varBuf[i] = { tickCount, bufOffset, pad[2] }` | Row i |

Var header (144 bytes): `type, offset, count`, `countAsTime` (u8) + 3 pad, `name[32]`, `desc[64]`, `unit[32]`.
Types: 0 char, 1 bool, 2 int, 3 bitfield, 4 float, 5 double (1, 1, 4, 4, 4, 8 bytes).

`.ibt` disk file: the same header at 0, a 32-byte sub header at 112 (`sessionStartDate` i64,
`sessionStartTime` f64, `sessionEndTime` f64, `sessionLapCount`, `sessionRecordCount`), then the var headers.
Record i is at `varBuf[0].bufOffset + i * bufLen`, and the session YAML is in the file too. The C test and
`tools/iracing/ibt.py` both read this format.

The broadcast message `IRSDK_BROADCASTMSG` (camera, replay and pit commands) is not used. This plugin only reads.

## Variables and conversion

iRacing reports the car in its own frame: **X forward, Y left, Z up** (right-handed). **Accelerations include
gravity.** The plugin's contract (the same as AC's):
surge G + = speeding up, sway G + = accelerating right, heave G + = accelerating up, roll + = right side down,
pitch + = nose up, yaw rate + = nose turns left. Angles are in rad, rates in rad/s.

| App channel (number) | iRacing variable (unit) | Conversion (default) | Sign status |
|---|---|---|---|
| Surge G (1) | `LongAccel` (m/s², incl. gravity) | `+LongAccel / 9.80665` | **MEASURED** (real file) |
| Sway G (2) | `LatAccel` (m/s², incl. gravity, + = left) | `-LatAccel / 9.80665` | Frame-derived. Left/right not yet measured |
| Heave G (3) | `VertAccel` (m/s², incl. gravity) | `+VertAccel / 9.80665 - cos p cos r` (gravity mode 1, the default since build 44) | **MEASURED**: +1.000 g parked |
| Roll (4) | `Roll` (rad) | `+Roll` | Tied to `LatAccel` by gravity (MEASURED). Absolute side follows sway |
| Pitch (5) | `Pitch` (rad, + = nose down) | `-Pitch` | **MEASURED** through gravity on a parked car |
| Roll rate (6) | `RollRate` (rad/s) | `+RollRate` | Frame-derived, not measured |
| Pitch rate (7) | `PitchRate` (rad/s) | `-PitchRate` | Frame-derived, not measured |
| Yaw rate (8) | `YawRate` (rad/s, + = left) | `+YawRate` | Frame-derived, not measured |
| Speed (10) | `Speed` (m/s), or `\|VelocityX,Y,Z\|` | as is | Unit from the var header |

The 360 Hz variants `LongAccel_ST`, `LatAccel_ST`, `VertAccel_ST`, `RollRate_ST`, `PitchRate_ST` and
`YawRate_ST` (float[6]) use the same conversion. `Roll`, `Pitch` and `Speed` have no `_ST` form.

Also read, for the stats only: `IsOnTrack`, `IsOnTrackCar` (fallback gate), `IsInGarage`, `IsReplayPlaying`,
`SessionTime`, `SessionNum`, `SessionFlags`, `RPM`, `Gear`, `VelocityX/Y/Z`. Present in the map but **not yet
delivered** (the app has six motion axes, no vibration channel): shock deflection and velocity, at 60 Hz and
360 Hz. The names depend on the car: published lists show `LFshockVel_ST` and the like; the car in both real
samples has `CFshockVel(_ST)`, `CRshockVel(_ST)`, `ROLLFshockVel(_ST)` and `ROLLRshockVel(_ST)`, `SteeringWheelTorque_ST`, tyre rumble pitch, RPM. These are candidates for a future
vibration / bass-shaker output.

**Gravity** (`grav_mode`; design rule: banked ovals of 30-40 degrees must not read as a sustained lateral or vertical
force):

* 1 **(default since build 44)** "Full": removes the true gravity share from all three channels using roll and pitch:
  `surge -= sin p`, `sway += cos p sin r`, `heave -= cos p cos r`, where p is nose-up pitch and r is
  right-side-down roll in the contract frame. In the contract frame (forward, right, up) the world's up direction seen
  from the car is (sin p, -cos p sin r, cos p cos r) and the accelerometer reads a + g x up, so this is exact for any
  roll and pitch (the order of the two rotations does not matter for the gravity vector of a yaw-pitch-roll car). It
  gives the car's kinematic acceleration: a car at rest on a 31 degree bank or a 10 degree slope reads 0 on all three
  (tested with the fake map, section 4b of `test_iracing.c`).
* 2 "Vertical only": removes only `g cos p cos r` from heave and leaves the slope's shares in surge (`sin p`) and sway
  (`-cos p sin r`): the bank is felt as a force, which the platform then renders through tilt coordination. **With this
  mode lower the roll and pitch angle gains** (the `roll_*` / `pitch_*` channels and the profile's cue gains), or the
  bank is felt twice: once as the sway force tilted into the seat and once as the roll angle itself.
* 0 "Heave -1 g" (the old default, kept selectable): removes a fixed 1 g from heave only. On a bank its heave error is
  `-(1 - cos r cos p)` g: **-0.143 g on a 31 degree bank** (tested), -0.015 g on a 10 degree slope; surge and sway keep
  their full gravity shares.

The roll / pitch **signs** used here are measured only through gravity on a parked car with small angles (below); the
side of a bank (left versus right) is still **unverified until iRacing runs** (Unverified 5). A wrong roll sign would
turn the full removal into a doubled lateral error on a bank, so the first banked session must check that `sway` reads
about 0 at constant speed on the banking.

**Roll and pitch in the 360/s mode** (`rate_mode` 2): they exist only at 60 Hz. Each sub-sample takes them linearly
interpolated between the previous row's value and this row's, at the sub-sample's own instant (the last sub-sample of
a row is the row's instant, so it carries the row's angles exactly; nothing is extrapolated and no latency is added).
The gravity removal uses those interpolated angles. Error bound: linear interpolation over h = 16.7 ms errs by at most
alpha h^2 / 8 for an angular acceleration alpha: 0.17 mrad at alpha = 5 rad/s^2 (a hard kerb strike), i.e. under
0.0002 g in any channel. Holding the row's value instead would err by up to omega h: 8.3 mrad = 0.008 g at a
0.5 rad/s roll rate. Before the first row after a break the angles are held at the row's value.

**Missing variables:** an axis whose variable is missing reads 0. Its name appears in the plugin stats
(`missing`, `motion_missing`) and in the log line at resolve. A missing `VertAccel` reads as 1 g, so heave is 0.
If `IsOnTrack` is missing, `IsOnTrackCar` is used. If both are missing, the gate does not block.

**Arrays:** in the real live map, `LongAccel`, `LatAccel`, `VertAccel`, the rates and the velocities are
float[6]. In disk files they are float[1]. The plugin reads the **last** element (see Unverified, item 2).

### Axis signs: what is measured and how

`tools/iracing/ir_axis_check.py` judges every sign from relations inside one `.ibt` file. It uses no documents:

* Gravity on a slow or parked car: `LongAccel/g ≈ sin(nose-up pitch)`, `LatAccel/g ≈ sin(roll toward that side)`, `VertAccel ≈ +g`.
* Driving: `LongAccel ≈ dSpeed/dt`, `LatAccel ≈ Speed × YawRate`, each rate ≈ the derivative of its angle.
* GPS (`Lat`/`Lon`, disk files only): the compass heading of the track against `YawRate` gives left versus right in absolute terms.

On the real sample file (a car parked in the pits, then 2 m/s forward and back to stop):

* `VertAccel` mean is 0.9997 g.
* `LongAccel/g ÷ sin(Pitch)` is −0.90, so Pitch + = nose down.
* `LatAccel/g ÷ sin(Roll)` is +0.98.
* `LongAccel` against dSpeed/dt has correlation 0.94, with matching magnitude, in gear 1 with `VelocityX` > 0.

There was no cornering in that file, so left versus right (sway, yaw rate) and the rate signs are still
frame-derived. The tool's test drives a synthetic car built in the assumed frame. The tool recovers every
relation from it, and gives the opposite answers on a mirrored copy.

A forum post by a SimTools v3 user (gp66, 2023) negates `LatAccel` for sway and uses `LongAccel` and
`VertAccel` as they are, with the factor 0.101971621 (= 1/9.80665). That matches the table above. No public
iRacing sign conventions were found for SimHub, FlyPT Mover or Sim Racing Studio, so their source code was
not consulted.

## Sample rate: 60 Hz rows, 360 Hz `_ST` arrays

iRacing writes the map **60 times a second** (`tickRate 60`). Several variables also carry the
physics' **360 Hz** sub-steps as `*_ST` float[6] arrays: six values per row. Those include the accelerations,
the three rates, the velocities and the shocks (all present in the real map dump; when iRacing added them was
not checked). The app's R14 link sends 10 ms frames, and its frame number
comes from the plugin's source time (`r14wire::FrameIndex`). Assetto Corsa gives about 333 raw samples a
second, and its plugin hands over one per 10 ms (100 frames a second).

| `rate_mode` | What the app gets | Effect on the motion path |
|---|---|---|
| 0 (default) "60 Hz rows" | One sample per row. `t_src_us` = ticks × 16 667 µs | 60 frames a second. Frame numbers step by 1 or 2 (pattern 2,1,2,2,1,2...), and the board's cue stage interpolates each skipped index (up to 10, `R14CueStage kSkipMax`). The newest value is up to 16.7 ms old when it arrives, against about 3 ms for AC |
| 1 "360 Hz `_ST` (10 ms grid)" | The newest `_ST` sub-sample of each new 10 ms step. `t_src_us` = step × 10 000 µs | 100 frames a second with real data in every frame, the same frame rate as AC. They arrive in bursts of 1 or 2 per iRacing row, so latency is the same as mode 0. `Roll`, `Pitch` and `Speed` stay at 60 Hz (no `_ST` form) |
| 2 "360 Hz `_ST` (every sub-sample)" (build 44) | **Every** `_ST` sub-sample of every row, oldest element first, each at its own instant `t_src_us` = row time - (5 - j) x 2 778 µs (1e6 / (tickRate x 6)). Roll and Pitch interpolated between rows (above) | 360 samples a second, delivered in order (six at once per 60 Hz row) for a fixed-tick cue profile: the link sends each as its own `COM:RAWT` ([FIXED_TICK_CUE.md](FIXED_TICK_CUE.md)). A tick skip loses that row's six (counted `st_lost`). Stats `st_subs`, `st_lost`, `st_old`, `st_interp` |

Tested offline: 60 rows in mode 1 give 100 samples, each on the next 10 ms step, each one whole sub-sample.
Mode 0 gives a 16 666/16 667 µs source step.

Neither mode adds latency beyond iRacing's own 60 Hz publication. Lower latency is not possible through this
interface.

## Unverified until iRacing runs

1. **Event behaviour.** The data-valid event's reset mode (auto, manual or pulsed) is not documented. The plugin
   works with each: a manual-reset event left signalled is tested, with no spin and under 0.15 s of CPU per second.
   Whether iRacing raises it once per row at 60 Hz is not known.
2. **Which element of the float[6] 60 Hz arrays is newest** (`LongAccel` and the others in the live map). The plugin reads the last.
3. **Order inside the `_ST` arrays** (element 0 oldest, element 5 = the row's own instant), which modes 1 and 2 assume for timing (mode 2 sends them in that order with those time stamps).
4. **`tickCount` steps by 1 per row**, at `tickRate`. This is used for source time; a skip counts in `tick_skips`.
5. **Sway and yaw rate side** (left versus right) and the **roll rate / pitch rate signs**. They are frame-derived and need a cornering `.ibt` (procedure below).
6. **The gate in practice**: `IsOnTrack` during the pit-exit countdown, tow, reset and spectating; `IsInGarage`
   while the setup screen is open on track; and whether rows keep coming (with `SessionTime` frozen) when paused.
7. **Session changes**: whether iRacing rewrites the var headers in place, or only appends, when practice turns
   into qualifying or race. The plugin re-resolves either way, but the moment it does so is untested.
8. **Exit and restart**: that `status` clears on exit, and that a restarted iRacing reuses or recreates the map
   while the plugin holds it.
9. **Torn rows**: iRacing's write order within a row. The re-check catches a lap of the row during the copy. A
   writer that changes data before its `tickCount` without lapping would not be caught. With three rows at
   60 Hz and an 8 KB copy taking about 1 µs, this is very unlikely.
10. **Telemetry on by default**: the memory map is believed to be on by default (`irsdkEnableMem` in
    `app.ini`). Not checked.
11. **Full scale per axis**: the `*_min`/`*_max` defaults are AC's. iRacing's cars and tracks (curbs, compressions)
    will need their own values from the first sessions.
12. **CPU and timing on the rig PC**: row arrival gaps, `torn`, and `spurious_wakes` under real load.

## Setup when iRacing is installed

1. Install iRacing and run it once. Check that `Documents\iRacing\app.ini` has `irsdkEnableMem=1` (believed to
   be the default) and leave disk telemetry as it is.
2. Build the plugin with the app as usual (`plugin_iracing.dll` lands in `<build>/Release/plugins/`), or alone:
   `cmake -S app/plugins -B <dir>` then `cmake --build <dir> --config Release --target plugin_iracing`.
3. In the app, choose the input source **iRacing SHM**. With iRacing closed the toolbar shows `iR NO_SIM`.
4. Leave the defaults for the first session: rate 60 Hz, gravity "Heave −1 g", AC's min/max.

## First live session (no rig motion)

Run the app with the rig **not armed**. These steps check the plugin only.

1. Start iRacing and open a test drive. The toolbar should show `iR WAITING: not on track` in the menus and `garage`
   in the garage. `plugin_stats` should show `connected 1`, `tick_rate 60`, `vars_found 28`, `motion_missing 0`,
   `st_available 1` and `st_per_row 6`.
2. Get in the car. Expect `iR LIVE`, `rows ~60/s`, `samples ~60/s`, and `torn`, `rows_bad` and `spurious_wakes` near 0.
3. Press **Alt+L** to arm disk telemetry. (iRacing writes a new `.ibt` to `Documents\iRacing\telemetry\` each time
   you get in the car.) Then drive this short script on a track with slopes, for example Okayama:
   1. Stop for 10 s on a visible slope in the pit lane.
   2. Accelerate hard, then brake hard, in a straight line.
   3. Take a slow left-hand corner, then a slow right-hand corner (about 60 km/h, constant speed).
   4. Drive over a kerb.
4. Run `python tools/iracing/ir_axis_check.py "<Documents>\iRacing\telemetry\<file>.ibt" --json ir_axes.json`.
   Every row should judge `+1` or `−1` and agree with `plugin_defaults`. The rows are: gravity, Pitch, Roll,
   LongAccel/dSpeed, LatAccel/Speed×YawRate, YawRate/compass, and the three rate/angle pairs. Where a row
   disagrees, set the axis's `*_inv` in the app and report it. (The defaults in `ir_shm.h` get fixed in the next build.)
5. Repeat step 2 with `rate_mode` 1. Expect `samples ~100/s`.
6. Esc to the garage, watch a replay, then exit iRacing. The toolbar should go `WAITING: garage`, then
   `WAITING: replay`, then `NO_SIM`, and the output should fade to 0 each time. Start iRacing again: `LIVE`
   returns without restarting the app.
7. Keep the `.ibt` and the app's stdout (`[IR]` lines). They answer Unverified items 1-9.

Rig motion with iRacing comes after that, under the same rules as Assetto Corsa: dry runs first, operator present at the rig.

## Tests (offline)

`ctest -R iracing` (Windows):

* **`iracing_plugin_fake`**: `test_iracing.exe` creates the real map and event names in its own process and
  drives the built DLL through its exports (274 checks). It exits with 77 (skipped) if a real iRacing map
  exists. It covers:
  * no iRacing: idle CPU, `NO_SIM`, zero output;
  * connect, then values, signs, units and percent scaling for all nine channels, `*_inv`, and source time
    16 667 µs per row;
  * the full-gravity formula (a parked car on a slope and a bank reads 0);
  * not on track, replay, garage and paused: no samples, gated counts, the output fades to 0, and `RESYNC` on return;
  * a session change that reverses every offset and changes `bufLen`: one re-resolve, then correct values;
  * missing `VertAccel` and `YawRate`: those axes read 0 and are named, the rest stay correct;
  * float[6] arrays (decoys in the other elements);
  * a torn copy (a hook laps the row during the copy): the retry delivers the newer row whole; torn twice delivers nothing;
  * 360 Hz mode on the 10 ms grid;
  * exit and restart with a new map, a lower tick counter and a new layout: reopen, `RESYNC`, increasing source time;
  * a manual-reset event left signalled: no spin.
* **`iracing_plugin_real_samples`** (needs `-DIRACING_SAMPLE_DIR`): the same program, plus two real files.
  * A dump of the real live map: 323 variables resolved, all 28 found, `_ST` ×6, and the replay seen. Patched
    to on track, it reads `LongAccel[last]`.
  * A real `.ibt`: every one of its 390 rows replayed through the fake map, and every sample checked against
    the file's own values with the conversion written out independently. Result: 285 checks, 0 failures.
* **`iracing_ibt_tools`**: the `.ibt` writer and reader round trip, and the axis-sign check on the synthetic and
  mirrored drives. With the sample directory set, it also runs on the real file.

Sample files (not in the repository; Apache-2.0, from [teamjorge/ibt](https://github.com/teamjorge/ibt) `.testing/`):

* `live_test_file.ibt` (a dump of the live map), sha256 `1824473f84b659380b3551a6f14902b46374205bc5921f7c272a6198cb704291`
* `valid_test_file.ibt` (a disk file), sha256 `ef71b3811273ce235660c51f7cdd5e6367780a4385eff4729f2df55035af925a`

## Sources

Each layout fact was taken from at least two independent sources and then checked against the real dump.

* pyirsdk, `irsdk.py` (map and event names, header, var header, `.ibt` sub header, enums): <https://github.com/kutu/pyirsdk/blob/master/irsdk.py>
* `iracing-telem` Rust crate source (struct layout with padding, the newest-row and copy-recheck rule, waiting on the event): <https://docs.rs/crate/iracing-telem/latest/source/src/lib.rs>
* goirsdk variable list (names, types, counts, units, descriptions, `_ST` at 360 Hz): <https://github.com/mpapenbr/goirsdk/blob/v0.6.0/variables.md>
* iRacing telemetry documentation gist (60 Hz live and disk, `_ST` sub-tick variables): <https://gist.github.com/teknologika/0127fa9a031ec686537277a954972ad0>
* teamjorge/ibt (Apache-2.0), the real sample files: <https://github.com/teamjorge/ibt>
* SimTools v3 public beta thread, post #983 (iRacing motion mapping: sway negated, 1/9.80665): <https://www.xsimulator.net/community/threads/simtools-v3-public-beta.17329/page-50>
* X-Sim forum (right-hand rotation convention said to match iRacing; search summary only): <https://x-sim.de/forum/viewtopic.php?f=19&t=345>
* SIMRacingApps NOTICE (how a third party attributes `irsdk_defines.h`; licence context): <https://github.com/SIMRacingApps/SIMRacingApps/blob/master/NOTICE.TXT>
* iRacing, "Getting started with iRacing telemetry" (Alt+L, `Documents\iRacing\telemetry`, `.ibt`). PDF: <https://ir-core-sites.iracing.com/members/atlas/atlas_quickstart.pdf>
* AiM, "Sim Racing iRacing setup" release 1.02 (iRacing channel names cross-check). PDF: <https://www.aimsports.com/download/doc/eng/simracing/iRacing_102_eng.pdf>
