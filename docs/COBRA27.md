# Cobra 27 simulator

The Cobra simulator (repository `cobra-assetto`) publishes its physics on this computer in the shared page `Local\CobraPhysics150`:
up to 1000 rows a second, each with a sequence number, a time and 51 values. `app/plugins/plugin_cobra27.c` reads every row and
hands the rig software one sample per 10 ms of the car's own time, or every sample when the game's profile uses the fixed tick.

| axis | from | + means |
|---|---|---|
| surge, sway, heave | body acceleration without gravity, g | speeding up, accelerating right, accelerating up |
| roll, pitch | attitude, rad | right side down, nose up |
| yaw | yaw rate, rad/s | nose turning left (the simulator's own + is right, turned round in the plugin) |

The signs come from the simulator's own path: accelerations and turn rate worked out from 120,000 positions of a lap agree with
the published values (correlation 0.97 or better).

## Use

1. In the Cobra's driver settings: motion feed 1000 Hz, shared memory.
2. In the rig software: right-click the tray icon, **Game: Cobra 27**.

The profile starts from Assetto Corsa's cue settings and is marked as not tested on the rig. Try it first with low motion strength.

`tools/cobra/test_cobra_plugin.py` checks the built plugin with a synthetic page.
