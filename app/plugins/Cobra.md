# Cobra 27 input

The Windows plugin accepts the driver’s SI telemetry from the V150 and V151 Cobra builds. The normal application discovers plugin_cobra.dll in its plugins directory. The default source is shared memory. The transport selector also offers UDP at 127.0.0.1 port 47727. The installer leaves the current input selection, motion state and hardware configuration alone.

A background receiver drains each source independently. It checks the stream ID, rate, packet order, age and finite values. The ordinary Stewart input callback sees the latest sample once per application frame. The callback returns neutral after 100 ms without fresh data. The six inputs are surge, sway, heave, roll rate, pitch rate and yaw rate. Full scale is ±2 g for translations and ±π rad/s for rotations. Those are preview scales with no physical calibration. The plugin does not open a controller or arm motion.

## Build and test

Build target plugin_cobra with a 64-bit Release configuration. Copy the DLL to the plugins folder of the desired app working directory. With the game and receiver closed, run python3.11 -B app/tools/test_cobra_plugin.py followed by the DLL path. This isolated DLL test checks axis polarity, both transports and stale input neutralization.

For instrumentation, configure a separate application build with -DCOBRA_SIL_FIXTURE=ON. This compiles the same receiver into the test program. It only starts in documentation mode, creates a hidden window, uses the documentation hardware interlocks, and keeps both streams out of the active source selector. Each accepted sample runs through an isolated stewart-core motion cueing instance. The test uses default software cue settings at the declared rate, separate from the user's live presets.

Set STEWART_APP_EXE to that test build and STEWART_CTRL_PORT to an unused local port for app/tools/stewart_mcp.py. Use stewart_launch in documentation mode, stewart_status, stewart_cobra_report and stewart_quit. The report exposes per-transport counts, delays, errors and last software cues. The test records memory.bin and udp.bin in the temporary documentation session. The standard app has no fixture command.

## Packet format

Windows x64 little endian. The shared page Local\CobraPhysics150 starts with eight uint64 values followed by 4,096 rows. The header contains 15001, session QPC, rate Hz, mode bits, last committed sequence, QPC frequency, pause bit and PID. Each row contains a uint64 sequence, uint64 QPC timestamp and 51 float64 values. UDP prepends 15001, session QPC and rate as uint64 to the same row. QPC timestamps refer to publication on the local computer. A fresh session has a new epoch. Simulation resets restart the tick counter inside a row and preserve packet ordering.

The sample schema is defined in the Cobra project in simulator/studies/Pair146.inl and simulator/tools/check146.py. The solver advances in 1 ms steps. V150 groups updates within render frames. The V151 driver menu runs physics on an independent clock, using the same stream layout and mapping name. The local game samples controls once per game frame. An average of 1,000 samples/s still allows irregular packet intervals.

## Local setup

For the V151 driver menu choose 1,000 Hz and Shared memory on the game side. Choose Cobra 27 and Shared memory in Stewart for the same-machine input. For UDP choose UDP on both sides. The game can also publish both for comparison. Leave physical output disarmed during setup. Receiving 1,000 samples/s does not establish the update rate of the controller, display or hardware.

The Cobra repository stores the two-car game test and deck collision results in simulator/verification/clock151.json. The timing test compares the same 40 seconds of driving with telemetry on and off. Its checks cover the entire 51-value payload for the driver's car, sequence continuity, receipt latency and a separate software motion cue per sample for each receiver. The test uses the isolated documentation executable.
