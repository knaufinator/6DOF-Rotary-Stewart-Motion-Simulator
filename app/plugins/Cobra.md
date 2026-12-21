# Cobra 27 input

The Windows plugin accepts the driver’s SI telemetry from the Cobra builds using the V150 wire format, including V156. The normal application discovers plugin_cobra.dll in its plugins directory. The default source is shared memory. The transport selector also offers UDP at 127.0.0.1 port 47727. The installer leaves the current input selection, motion state and hardware configuration alone.

A background receiver drains each source independently. It checks the stream ID, rate, packet order, age and finite values. The ordinary Stewart input callback sees the latest sample once per application frame. The callback returns neutral after 100 ms without fresh data. The six inputs are surge, sway, heave, roll rate, pitch rate and yaw rate. Full scale is ±2 g for translations and ±π rad/s for rotations. Those are preview scales with no physical calibration. The plugin does not open a controller or arm motion.

## Preview while motion is stopped

In the Windows release app open **View → Cobra telemetry**. Keep motion stopped and the live input plugin inactive. Pick an enabled software (SIL) entity and start preview. The monitor snapshots that entity’s settings. Stop and start it again after changing a profile. Closing the panel stops the receiver. The preview never writes the input bus, commands a motion device or selects a live plugin.

The embedded receiver uses the same wire protocol as the standalone DLL. It observes both sources independently and runs the selected input conditioning, motion cueing, intensity, gains, inversions and inverse kinematics for each accepted sample on a background thread. The display reads a snapshot. Missing, out-of-order and rejected records are counted separately in MCP. The panel blanks stale values after 100 ms. A changed session, skipped sample, reset of the vehicle tick or gap over 200 ms resets filter state. A limit hit counts one sample where any predicted servo is at or beyond its configured travel. This is a diagnostic for the selected software geometry and does not qualify a physical setup.

Use `stewart_cobra_monitor(action="start", entity=-1)` for the first enabled SIL, `stewart_cobra_report()` for the live report and `stewart_cobra_monitor(action="stop")` to stop. The report retains the last sample for inspection. Always check fresh before using it as current data. The release executable supports hidden documentation runs with STEWART_DOCS_HIDDEN=1 and documentation mode enabled. This mode uses temporary settings, blocks hardware and never loads external plugins.

## Build and test

Build target plugin_cobra with a 64-bit Release configuration. Copy the DLL to the plugins folder of the desired app working directory. With the game and receiver closed, run python3.11 -B app/tools/test_cobra_plugin.py followed by the DLL path. This isolated DLL test checks axis polarity, both transports and stale input neutralization.

For instrumentation, configure a separate application build with -DCOBRA_SIL_FIXTURE=ON. This compiles the same receiver into the test program. It only starts in documentation mode, creates a hidden window, uses the documentation hardware interlocks, and keeps both streams out of the active source selector. Each accepted sample runs through an isolated stewart-core motion cueing instance. New fixture builds use Race Pro at the declared rate. The original V150 and V151 receiver tests used the default bypassed filters.

Set STEWART_APP_EXE to that test build and STEWART_CTRL_PORT to an unused local port for app/tools/stewart_mcp.py. Use stewart_launch in documentation mode, stewart_status, stewart_cobra_report and stewart_quit. The report exposes per-transport counts, delays, errors and last software cues. The test records memory.bin and udp.bin in the temporary documentation session. The release app uses the explicit preview controls above and reports monitor_running. The standalone fixture reports fixture_running.

## Packet format

Windows x64 little endian. The shared page Local\CobraPhysics150 starts with eight uint64 values followed by 4,096 rows. The header contains 15001, session QPC, rate Hz, mode bits, last committed sequence, QPC frequency, pause bit and PID. Each row contains a uint64 sequence, uint64 QPC timestamp and 51 float64 values. UDP prepends 15001, session QPC and rate as uint64 to the same row. QPC timestamps refer to publication on the local computer. A fresh session has a new epoch. Simulation resets restart the tick counter inside a row and preserve packet ordering.

The sample schema is defined in the Cobra project in simulator/studies/Pair146.inl and simulator/tools/check146.py. The solver advances in 1 ms steps. V150 groups updates within render frames. The V151 driver menu runs physics on an independent clock, using the same stream layout and mapping name. The local game samples controls once per game frame. An average of 1,000 samples/s still allows irregular packet intervals.

## Local setup

For the V151 driver menu choose 1,000 Hz and Shared memory on the game side. Choose Cobra 27 and Shared memory in Stewart for the same-machine input. For UDP choose UDP on both sides. The game can also publish both for comparison. Leave physical output disarmed during setup. Receiving 1,000 samples/s does not establish the update rate of the controller, display or hardware.

The Cobra repository stores the two-car game test and deck collision results in simulator/verification/clock151.json. The timing test compares the same 40 seconds of driving with telemetry on and off. Its checks cover the entire 51-value payload for the driver's car, sequence continuity, receipt latency and a separate software motion cue per sample for each receiver. The test uses the isolated documentation executable.


V152 exercises the normal release executable in documentation mode through MCP with the Race Pro preset. Build stewart-platform and stewart-cobra-tests with BUILD_TESTING=ON and COBRA_SIL_FIXTURE=OFF. The test target checks the input filter, gains, inversion, washout, reset and Stewart math using one-sample impulses at 100, 250, 500 and 1,000 Hz. The Cobra repository stores measured results and software intensity sweeps in simulator/verification/monitor152.json.


## V156 setup verification

In Cobra select 1,000 Hz with shared memory on this PC, or Both to compare transports. In the Stewart preview, a 1,000 Hz filter consumes each 1 ms simulation step even when the game renders at 60 fps. Windows can deliver several samples together. Compare processed counts and signatures after pausing, and check the missing, invalid and reordered counters. The live input callback still samples once per application frame. A preview rate does not indicate the update rate of a physical controller.

The Cobra repository includes simulator/verification/profiles156.json. It covers a two-car Ring drive with tire pressure changes, rotating heat sectors and resets, then a deck drive with a focus interruption and wall impacts. The 51 values belong to the driver's car. Use Cobra MCP cobra_tire_telemetry for the second car or more detailed tire data. The preview does not need either the tire mapping or the steering queue.

## Garage event receiver

The V166 Garage uses the V162 receiver with the existing 15001 packet format. Choose Shared memory and 1,000 Hz on this PC. The game signals a session-specific Windows event after committing samples. The reader drains the sequence queue, so one wake may account for several packets. A 1 ms timeout keeps servicing UDP and shutdown. When an event is unavailable the receiver polls the mapping. Windows scheduling can extend either wait.

Use the Cobra software preview for per-sample checks with physical outputs disarmed. Compare processed to received after stopping and check missing, reordered and invalid counters. Receiver latency measures publication to software receipt on this computer. The live plugin callback still returns the latest values at the app's frame rate. It does not command a 1 kHz motion platform. The Garage dashboard is independent of this packet and can be disabled while the preview is running.

Cobra's simulator/tools/receiver166.py verifies the tested release executable, backs up the previous build, and checks signed axes and stale neutral on both transports. The normal offscreen Garage verification uses the installed Release app in documentation mode and compares it with game logs in simulator/verification/garage166.json.
