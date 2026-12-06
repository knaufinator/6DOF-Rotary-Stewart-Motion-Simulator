cmake_minimum_required(VERSION 3.20)
project(stewart-tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

# ── Shared math from the stewart-core submodule (single source of truth = atan2f) ──
set(STEWART_CORE ${CMAKE_SOURCE_DIR}/../stewart-core)

add_library(stewart_math STATIC
    ${STEWART_CORE}/src/InverseKinematics.cpp
    ${STEWART_CORE}/src/AxisScaling.cpp
    ${STEWART_CORE}/src/MotionCueing.cpp
)
target_include_directories(stewart_math PUBLIC ${STEWART_CORE}/include)
target_compile_definitions(stewart_math PRIVATE
    SIL_BUILD=1
    _USE_MATH_DEFINES
)

# ── Test executable ─────────────────────────────────────────────────
add_executable(stewart-tests
    test_main.cpp
    test_inverse_kinematics.cpp
    test_axis_scaling.cpp
    test_motion_cueing.cpp
    test_estop_safety.cpp
    test_r14_six_axis_trajectory.cpp
    test_r14_seek_interlock.cpp
    test_r14_drive_alarm_latch.cpp
    test_r14_motion_admission.cpp
    test_r13_bench_pulse.cpp
    test_step_quiescence.cpp
    test_r14_board_io.cpp
)
target_include_directories(stewart-tests PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/../include
)
target_link_libraries(stewart-tests PRIVATE stewart_math)
target_compile_definitions(stewart-tests PRIVATE
    SIL_BUILD=1
    _USE_MATH_DEFINES
)

# Link math library on non-Windows
if(NOT WIN32)
    target_link_libraries(stewart-tests PRIVATE m)
endif()

# ── CTest integration ──────────────────────────────────────────────
enable_testing()
add_test(NAME unit_tests COMMAND stewart-tests)

foreach(profile mini full)
    add_executable(unified-${profile}-protocol integration/unified_protocol.cpp
        ../main/Application.cpp ../main/CobsTransport.cpp)
    target_include_directories(unified-${profile}-protocol PRIVATE integration/sdk ../include)
    target_compile_definitions(unified-${profile}-protocol PRIVATE CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1)
    if(profile STREQUAL "mini")
        target_compile_definitions(unified-${profile}-protocol PRIVATE FIRMWARE_PROFILE_MINI=1 FIRMWARE_PROFILE_NAME="mini")
    endif()
    if(MSVC)
        target_compile_options(unified-${profile}-protocol PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/integration/sdk/compat.h)
    endif()
    add_test(NAME unified_${profile}_protocol COMMAND unified-${profile}-protocol)
endforeach()

# Production runtime sources, with SDK/board substitutes scoped to this executable.
# No changes to ESP-IDF build bindings or hardware firmware options.
find_package(Threads REQUIRED)
add_executable(r14-runtime-scenarios
    integration/runtime_scenarios.cpp
    ../main/R14Hardware.cpp
    ../main/CobsTransport.cpp
)
target_include_directories(r14-runtime-scenarios PRIVATE integration/sdk ../include)
target_compile_definitions(r14-runtime-scenarios PRIVATE CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1)
target_link_libraries(r14-runtime-scenarios PRIVATE Threads::Threads)
if(MSVC)
    target_compile_options(r14-runtime-scenarios PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/integration/sdk/compat.h)
endif()
foreach(scenario cold_boot retained_boot retained_bank1 bus_failure startup_bus_failure
        missing_adc remote_rejection alarm_during_bus_failure stale_status malformed_frame)
    add_test(NAME runtime_${scenario}
        COMMAND r14-runtime-scenarios ${scenario} ${CMAKE_CURRENT_BINARY_DIR}/runtime-${scenario}.json)
    set_tests_properties(runtime_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# Compose board and pulse lanes without leaking incompatible test SDK types.
# The board-only gpio_config type/function get private names; pulse operations
# keep the engine model's own SDK surface. No firmware compile definitions change.
add_library(r14-composed-board STATIC integration/runtime_scenarios.cpp
    ../main/R14Hardware.cpp ../main/CobsTransport.cpp)
target_include_directories(r14-composed-board PRIVATE integration/sdk ../include)
target_compile_definitions(r14-composed-board PRIVATE CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1
    R14_RUNTIME_NO_MAIN=1 gpio_config=runtime_gpio_config gpio_config_t=runtime_gpio_config_t)
target_link_libraries(r14-composed-board PRIVATE Threads::Threads)
if(MSVC)
    target_compile_options(r14-composed-board PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/integration/sdk/compat.h)
endif()
add_executable(r14-composed-scenarios integration/composed_scenarios.cpp plant/plant_model.cpp)
target_include_directories(r14-composed-scenarios PRIVATE plant/sdk ../include)
target_link_libraries(r14-composed-scenarios PRIVATE r14-composed-board stewart_math)
target_compile_definitions(r14-composed-scenarios PRIVATE SMSE_FRESH_GAP_CYC=400) # see r14-plant-scenarios
if(MSVC)
    target_compile_options(r14-composed-scenarios PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/integration/sdk/compat.h)
endif()
foreach(scenario locked_serial locked_ethernet protocol diagnostics reconnect bus_recovery
        startup_alarm startup_bus_failure
        alarm_0 alarm_1 alarm_2 alarm_3 alarm_4 alarm_5
        bus_alarm_0 bus_alarm_1 bus_alarm_2 bus_alarm_3 bus_alarm_4 bus_alarm_5)
    add_test(NAME composed_${scenario} COMMAND r14-composed-scenarios ${scenario}
        ${CMAKE_CURRENT_BINARY_DIR}/composed-${scenario}.json)
    set_tests_properties(composed_${scenario} PROPERTIES TIMEOUT 15)
endforeach()

# Isolated actual-engine integration against a declared ideal peripheral/plant.
# No test SDK include or macro is added to a firmware target.
add_executable(r14-plant-scenarios plant/plant_scenarios.cpp plant/plant_model.cpp)
target_include_directories(r14-plant-scenarios PRIVATE plant/sdk ../include)
# The model charges the handler exit after the engine returns, so a back-to-back re-entry
# shows a larger gap here (about 343 cycles) than on the board (about 139). The engine's
# fresh-entry threshold is set above it for the model builds only.
target_compile_definitions(r14-plant-scenarios PRIVATE SMSE_FRESH_GAP_CYC=400)
foreach(scenario vectors wrap trajectory locked limits stop_resume stop_phases irq_gap stop_timeout
        seek stall missed_steps hall_closed hall_open_boot hall_early hall_late
        wrong_direction drive_direction physical_limit estop field_loss stale deadline
        alarm_0 alarm_1 alarm_2 alarm_3 alarm_4 alarm_5 poll_mode pulse_width)
    add_test(NAME plant_${scenario} COMMAND r14-plant-scenarios ${scenario}
        ${CMAKE_CURRENT_BINARY_DIR}/plant-${scenario}.json)
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 15)
endforeach()

# Graceful engagement end to end: the unchanged main/R14Commission.cpp (commands, poll tick,
# stage tick) with the real model, pose stage, IK and step engine against the plant model and
# a simulated board. plant/glue holds the few SDK surfaces that source needs on top of the
# engine's; no other target sees that directory.
add_executable(r14-plant-commission plant/plant_commission.cpp plant/plant_model.cpp
    ../main/R14Commission.cpp)
target_include_directories(r14-plant-commission PRIVATE plant/glue plant/sdk plant ../include)
target_compile_definitions(r14-plant-commission PRIVATE R14_AXIS0_COMMISSION=1 SMSE_FRESH_GAP_CYC=400)
target_link_libraries(r14-plant-commission PRIVATE stewart_math)
if(MSVC)
    target_compile_options(r14-plant-commission PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/integration/sdk/compat.h)
endif()
# Rev 11 build 23: stream_m0_field (the field rail and the reference of a bench session: no reference without the field, the field
# off drops it, one reference carries the runs while the field stays on, a rail lost in a stream is a fault).
# Rev 11 build 24: stream_m0_drive (COM:STREAM with rate_back and hold_ms: the refusals, the two patterns booked and on the pin,
# the pin still through a hold, the ordered ends and COM:STOP inside a hold).
# Rev 11 build 21: stream_m0_run, stream_m0_stops, stream_m0_estop, stream_m0_fault, stream_m0_mismatch (COM:STREAM: the stream engine on
# motor 0 alone; refusals, booking, every stop, the way home by engine 0, a count that disagrees).
# Rev 11 build 12: burst_long (COM:BURST to 2000 pulses, hold_ms: counts, edges and timing of a
# run of 2000 with a hold, bounds, no hold == hold 2, a host lost or COM:STOP in a long hold).
# Rev 11 build 10: burst_relead (DIR0 read before every burst; the other way, the lead is done
# again and no burst leaves).
# Rev 11 build 5: width_cmd (COM:WIDTH), burst_run and burst_fault (COM:BURST: booking of a
# counted burst, refusals, a miscounted burst books nothing).
# Rev 11 build 4: probe_hold (COM:PRB ENTER only in phase OFF, every other request refused
# under the hold, EXIT only with the probe idle).
# Rev 11 build 3: rate_max_* (COM:RATEMAX and its store), status_snapshot (COM:STATUS is the
# sample of one critical section), pad_peak (COM:PERR?, fault threshold unchanged).
# Review fixes: rate_max_boot (tune bound at boot), rate_max_held (no save at a held stop or in
# a fault), peak_edges (end-of-tick sample held, rearm clears, unread counter), status_whole
# (COM:STATUS asked in the middle of a poll tick is one whole status).
foreach(scenario start_ramp gap_rejoin host_lost_park held_rearm_park park_from_pose
        held_tune_window stop_mid_tick fault_gate_first estop_in_drain reversal_estop
        rate_max_setting rate_max_default status_snapshot pad_peak
        rate_max_boot rate_max_held peak_edges status_whole probe_hold
        width_cmd width_profile burst_run burst_fault burst_relead burst_long
        stream_m0_run stream_m0_stops stream_m0_estop stream_m0_fault stream_m0_mismatch stream_m0_field stream_m0_drive stream_m0_live
        stream_live6 stream_live6_dry gear_cmd gear1_live6_dry gear2_home_far
        limit_cmd limit_boot limit_boot_bad live6_css live_cfg cue_live cue_live_boot cue_live_boot_bad
        seek_measure seek_sensor_ref seek_max_steps seek_max_inside seek_refusals seek_fault_0 seek_fault_1 seek_fault_2 seek_fault_3 seek_fault_4 seek_up_above seek_down homecal_cmd homecal_boot homecal_boot_bad
        seek6_all seek6_measure seek6_start_open seek6_down seek6_max_steps seek6_fault_0 seek6_fault_1 seek6_fault_2 seek6_fault_3 seek6_fault_4 seek6_fault_5
        seek6_refusals seek6_far home_gate_0 home_gate_1 home_gate_2
        hint42_noh hint42_magnet hint42_above hint42_reboot hint42_moving hint42_fell hint42_left hint42_mixed hint42_torque
        drop42_high drop42_magnet drop42_stale drop42_unloaded drop42_hold drop42_hazard drop42_faults gov_cfg)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 120)
endforeach()
# Rev 11 build 22: stream_m0_cut_<tail>_<wait ms>: COM:STOP in a stream of motor 0 with <tail> blocks
# played behind the closed gate (booked, counted on the pin, not at the drive), at times in a leg
# and about the reversals: always a fault with the reference dropped, never held.
foreach(tail 0 1 2 4)
    foreach(wait 60 139 140 141 142 143 278 280)
        add_test(NAME plant_stream_m0_cut_${tail}_${wait} COMMAND r14-plant-commission stream_m0_cut_${tail}_${wait})
        set_tests_properties(plant_stream_m0_cut_${tail}_${wait} PROPERTIES TIMEOUT 120)
    endforeach()
endforeach()
# Rev 11 build 13: pad counters on the STEP pins of axes 1-5 (COM:PADSEL; the chip has four
# counters, so axis 0 plus set 1 = axes 1 2 3 or set 2 = axes 4 5). pads_select: selection,
# the units, the probes. A name with pads1_ or pads2_ in front runs that scenario with the set
# selected before its reference: pads_clean (every sample of a six-axis run agrees),
# pads_inject (a pulse too many or missing on each counted axis stops the run, names the
# axis, latches the record until the next reference), pads_unmasked, pads_rest (count
# tracking back at the reference, held stops), pads_burst, pads_ref (a reference or a new
# selection over a pin count nobody booked is refused), and the scenarios above unchanged
# (no stop where there was none), with the matrix rows of count tracking and of the stops
# (start-41, start-42, stop-and-loss-47). Not probe_hold and width_cmd: they take the probe
# hold, which is refused while a set is selected.
add_test(NAME plant_pads_select COMMAND r14-plant-commission pads_select)
set_tests_properties(plant_pads_select PROPERTIES TIMEOUT 120)
foreach(set pads1 pads2)
    foreach(scenario pads_clean pads_inject pads_unmasked pads_rest pads_burst pads_ref
            start-41 start-42 stop-and-loss-47
            start_ramp gap_rejoin host_lost_park held_rearm_park park_from_pose
            held_tune_window stop_mid_tick fault_gate_first estop_in_drain reversal_estop
            rate_max_held status_snapshot pad_peak peak_edges status_whole
            width_profile burst_run burst_fault burst_relead burst_long)
        add_test(NAME plant_${set}_${scenario} COMMAND r14-plant-commission ${set}_${scenario})
        set_tests_properties(plant_${set}_${scenario} PROPERTIES TIMEOUT 240)
    endforeach()
endforeach()

# Timing hunt: the same engine and model with board-like interrupt timing (long handler
# bodies, back-to-back re-entry, entry latency, masked bursts). Built with the commission
# engine variant for its ISR delay knob and counters. Every test compares the engine's booked
# position with the pulses the modeled pins emitted, at each rest point and at the end.
#   label timing_hunt   all of them; leave them out with:  ctest -C Release -LE timing_hunt
#   label timing_repro  the repro_* reproducers only: the modeled register latch sits 8 cycles
#                       off the boundary the engine assumes and the gate write is placed where
#                       a capped boundary guard drops it into that window. They failed on the
#                       engine up to COM_CONFIG rev 6 and pass since the latch accounting was
#                       reworked (rev 7); control_* are one and two motors at the same
#                       settings. Run them with:  ctest -C Release -L timing_repro
add_executable(r14-plant-timing plant/plant_timing.cpp plant/plant_model.cpp)
target_include_directories(r14-plant-timing PRIVATE plant/sdk ../include)
target_compile_definitions(r14-plant-timing PRIVATE R14_AXIS0_COMMISSION=1 SMSE_FRESH_GAP_CYC=400)
target_link_libraries(r14-plant-timing PRIVATE stewart_math)
foreach(scenario ideal_six_sine ideal_six_square
        one_sine two_sine six_sine one_square two_square six_square
        one_sine_bursts two_sine_bursts six_sine_bursts
        one_square_bursts two_square_bursts six_square_bursts
        one_sine_step200 one_sine_step200_bursts)
    add_test(NAME plant_timing_${scenario} COMMAND r14-plant-timing ${scenario})
    set_tests_properties(plant_timing_${scenario} PROPERTIES TIMEOUT 300 LABELS timing_hunt)
endforeach()
foreach(scenario control_one_sine control_two_sine)
    add_test(NAME plant_timing_${scenario} COMMAND r14-plant-timing ${scenario})
    set_tests_properties(plant_timing_${scenario} PROPERTIES TIMEOUT 300 LABELS timing_hunt)
endforeach()
# Poll mode of the engine (COM:ENGMODE 1): the body is run by the poll loop instead of the
# interrupt, with the frame shifted by the entry figure. Besides the count they check the
# frame statistics (late_min, ref_early, write_unsure) and the deadman counter.
#   label timing_poll   these only:  ctest -C Release -L timing_poll
foreach(scenario poll_one_sine poll_six_sine poll_one_square poll_six_square
        poll_six_sine_bursts poll_six_square_bursts poll_one_sine_step200_bursts
        poll_entry_low)
    add_test(NAME plant_timing_${scenario} COMMAND r14-plant-timing ${scenario})
    set_tests_properties(plant_timing_${scenario} PROPERTIES TIMEOUT 300 LABELS "timing_hunt;timing_poll")
endforeach()
foreach(scenario repro_one_step repro_six_step repro_six_sine repro_six_sine_early
        repro_one_sine_step200)
    add_test(NAME plant_timing_${scenario} COMMAND r14-plant-timing ${scenario})
    set_tests_properties(plant_timing_${scenario} PROPERTIES TIMEOUT 300 LABELS "timing_hunt;timing_repro")
endforeach()

# The targets above run the engine defaults (COM_CONFIG rev 9): phase frame from the hardware
# timer count (SMSE_LOCK_SRC 1; the model's count becomes 0 where the board's does relative
# to the frame, one pass of the reading loop is 16 model cycles) and the gate latched at TEP.
# The same scenarios with the settings of rev 7/8: frame from the interrupt entries and the
# gate latched at TEZ (COM:ENGCAL / COM:LATCHCAL can still select them at run time).
add_executable(r14-plant-timing-tez plant/plant_timing.cpp plant/plant_model.cpp)
target_include_directories(r14-plant-timing-tez PRIVATE plant/sdk ../include)
target_compile_definitions(r14-plant-timing-tez PRIVATE R14_AXIS0_COMMISSION=1 SMSE_FRESH_GAP_CYC=400
    SMSE_LOCK_SRC=0 SMSE_TV_OFFSET_CYC=0 SMSE_FORCE_UPMETHOD=1 SMSE_TEP_BOUNDARY_CYC=955 SMSE_BAND_BEFORE_CYC=192)
target_link_libraries(r14-plant-timing-tez PRIVATE stewart_math)
foreach(scenario ideal_six_sine one_sine six_sine six_square six_sine_bursts six_square_bursts
        one_sine_step200_bursts repro_six_step repro_six_sine repro_one_sine_step200)
    add_test(NAME plant_timing_tez_${scenario} COMMAND r14-plant-timing-tez ${scenario})
    set_tests_properties(plant_timing_tez_${scenario} PROPERTIES TIMEOUT 300 LABELS timing_hunt)
endforeach()

# Verify configured absence is explicit and never changes R14 hardware/lock reporting.
foreach(fixture full absent)
    add_executable(fixture-${fixture} test_fixture_config.cpp)
    target_include_directories(fixture-${fixture} PRIVATE ../include)
    target_compile_definitions(fixture-${fixture} PRIVATE R14_BOARD_IO=1)
    if(fixture STREQUAL "absent")
        target_compile_definitions(fixture-${fixture} PRIVATE FIXTURE_HALL_MASK=0 FIXTURE_ESTOP_PRESENT=0)
    endif()
    add_test(NAME fixture_${fixture} COMMAND fixture-${fixture})
endforeach()

add_executable(r14-commission-model test_r14_commission_model.cpp)
target_include_directories(r14-commission-model PRIVATE ../include)
add_test(NAME commission_axis0_model COMMAND r14-commission-model)

add_executable(r14-pose-stage test_r14_pose_stage.cpp)
target_include_directories(r14-pose-stage PRIVATE ../include)
target_link_libraries(r14-pose-stage PRIVATE stewart_math)
add_test(NAME commission_pose_stage COMMAND r14-pose-stage)
# Governor build: the pose governor (R14PoseGovernor.h) and its hook in the pose stage: the closed-form Jacobian against
# the IK, off/null = the stage as it was, never the wrong way, the lane budget, travel, the fade, the give-up order,
# the travel edge (a portion of the sway at the top of heave) and exact following within the budget.
add_executable(r14-pose-governor test_r14_pose_governor.cpp)
target_include_directories(r14-pose-governor PRIVATE ../include)
target_link_libraries(r14-pose-governor PRIVATE stewart_math)
add_test(NAME commission_pose_governor COMMAND r14-pose-governor)

# Working maximum of the pose rate (COM:RATEMAX): bounds, store keys, boot load, presets.
add_executable(r14-rate-limit test_r14_rate_limit.cpp)
target_include_directories(r14-rate-limit PRIVATE ../include)
target_link_libraries(r14-rate-limit PRIVATE stewart_math)
add_test(NAME commission_rate_limit COMMAND r14-rate-limit)

# Stage-1 probes of the 500 kpps plan (COM:PRB): block renderer against a sample model, the
# descriptor chain against a model of the DMA, width histogram, grammar and refusals.
add_executable(r14-probe test_r14_probe.cpp)
target_include_directories(r14-probe PRIVATE ../include)
add_test(NAME commission_probe COMMAND r14-probe)
# Stream engine model (R14StreamModel.h): renderer, planner and chain rules against a pin model
# and a model of the DMA. The long random run is 500000 blocks here; --long 10000000 is the full one.
add_executable(r14-stream-model test_r14_stream_model.cpp)
target_include_directories(r14-stream-model PRIVATE ../include)
add_test(NAME commission_stream_model COMMAND r14-stream-model)
set_tests_properties(commission_stream_model PROPERTIES TIMEOUT 300)

# Stream engine, stage S2: the service of the engine (R14StreamEngineModel.h) on a model of the
# DMA and the pins. Stops between a render and its link, underruns, the counters against the books.
add_executable(r14-stream-engine test_r14_stream_engine.cpp)
target_include_directories(r14-stream-engine PRIVATE ../include)
add_test(NAME commission_stream_engine COMMAND r14-stream-engine)
set_tests_properties(commission_stream_engine PROPERTIES TIMEOUT 300)

# Build 21: the stream engine on motor 0 alone: the early-reversal pattern on the renderer and
# a model of the pins, its bounds, and the STREAM phase of the commissioning model.
add_executable(r14-stream-m0 test_r14_stream_m0.cpp)
target_include_directories(r14-stream-m0 PRIVATE ../include)
add_test(NAME commission_stream_m0 COMMAND r14-stream-m0)
set_tests_properties(commission_stream_m0 PROPERTIES TIMEOUT 300)
# Build 25: the LIVE generator of the stream of motor 0 (R14StreamM0Model.h LiveGen) on the
# renderer and a model of the pins, against a reference of its rules (GAME_MAP.md sim.py), and
# the model's LIVE start, feed and ends.
# Build 28: LIVE6 (r14m0::LiveGen6): lane a against LiveGen and against sim.py plan() per axis, block
# for block; whole sets; stale on all six in one block; clamp; divergence; the six-axis commissioning model.
add_executable(r14-stream-live6 test_r14_stream_live6.cpp)
target_include_directories(r14-stream-live6 PRIVATE ../include)
add_test(NAME commission_stream_live6 COMMAND r14-stream-live6)
set_tests_properties(commission_stream_live6 PROPERTIES TIMEOUT 600)
# Build 31css: the coherent speed scale (LiveParams::css): css 0 against build 31 (r14_live6_b31.h, frozen
# from 9a68a03) bit for bit; css 1 books, every lane's rules every block, one vector along T - P.
add_executable(r14-live6-css test_r14_live6_css.cpp)
target_include_directories(r14-live6-css PRIVATE ../include)
add_test(NAME live6_css COMMAND r14-live6-css)
set_tests_properties(live6_css PROPERTIES TIMEOUT 600)
# Build 33: the LIVE ceilings of w20 / acc / w100 as board settings (LiveCaps, COM:LIVECFG): the defaults are build
# 32's refusal bit for bit (frozen copy), the setting's bounds, the generators never read it, and 500k sustained
# on motor 0 and on all six at the new limits (renderer + pins, every rule every block, books exact).
add_executable(r14-live-caps test_r14_live_caps.cpp)
target_include_directories(r14-live-caps PRIVATE ../include)
add_test(NAME live_caps COMMAND r14-live-caps)
set_tests_properties(live_caps PROPERTIES TIMEOUT 900)
# Build 30: the drive gear (R14Gear.h): the scale of every position bound at gear 1 and 2, the arm
# rule, the gear of a steps_per_degree from stewart-core's own formula.
add_executable(r14-gear test_r14_gear.cpp)
target_include_directories(r14-gear PRIVATE ../include)
target_link_libraries(r14-gear PRIVATE stewart_math)
add_test(NAME commission_gear COMMAND r14-gear)
add_executable(r14-stream-m0-live test_r14_stream_m0_live.cpp)
target_include_directories(r14-stream-m0-live PRIVATE ../include)
add_test(NAME commission_stream_m0_live COMMAND r14-stream-m0-live)
set_tests_properties(commission_stream_m0_live PROPERTIES TIMEOUT 300)

# Cue stage of the commissioning profile (rev 11): telemetry frames through the cue engine of
# stewart-core to pose packets. Unit tests, and the PC replay the host tool calls before motion.
add_executable(r14-cue-stage test_r14_cue_stage.cpp)
target_include_directories(r14-cue-stage PRIVATE ../include)
target_compile_definitions(r14-cue-stage PRIVATE R14_LAP_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../profiles/mini/laps123_moderate.m6p")
target_link_libraries(r14-cue-stage PRIVATE stewart_math)
add_test(NAME commission_cue_stage COMMAND r14-cue-stage)
# Build 35: COM:CUEAX, per-axis input gain and low-pass of the cue stage (parser, store, bit-for-bit rules).
add_executable(r14-cue-axes test_r14_cue_axes.cpp)
target_include_directories(r14-cue-axes PRIVATE ../include)
target_compile_definitions(r14-cue-axes PRIVATE R14_LAP_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../profiles/mini/laps123_moderate.m6p")
target_link_libraries(r14-cue-axes PRIVATE stewart_math)
add_test(NAME commission_cue_axes COMMAND r14-cue-axes)
# PC replay of a cued playback: frames -> cue stage -> IK -> pose stage, JSON out. The host tool
# runs it before any motion (gain search and limit pre-check).
# Build 28: the six-axis LIVE simulation of a capture (cue, pose, IK, LiveGen6, forward kinematics). A tool, not a test.
# Build 29: the 60 degree geometry check (SIMULATION tool, not a test).
add_executable(r14-geom60 ../tools/r14_geom60.cpp)
target_link_libraries(r14-geom60 PRIVATE stewart_math)
add_executable(r14-live6-sim ../tools/r14_live6_sim.cpp)
target_include_directories(r14-live6-sim PRIVATE ../include)
target_link_libraries(r14-live6-sim PRIVATE stewart_math)
add_executable(r14-cue-replay ../tools/r14_cue_replay.cpp)
target_include_directories(r14-cue-replay PRIVATE ../include)
target_link_libraries(r14-cue-replay PRIVATE stewart_math)

# Graceful engagement, stage layer: one named case per scenario matrix row (start, stop and loss,
# return and rejoin) on r14::PoseStage alone. Prints one SCENARIO line per case.
add_executable(r14-engage-stage test_r14_engage_scenarios_stage.cpp)
target_include_directories(r14-engage-stage PRIVATE ../include)
target_link_libraries(r14-engage-stage PRIVATE stewart_math)
add_test(NAME engage_scenarios_stage COMMAND r14-engage-stage)

# Graceful engagement, model layer: one named case per scenario matrix row on the production
# CommissionModel and PoseStage through a test copy of the glue's calls. One SCENARIO line per row.
add_executable(r14-engage-model test_r14_engage_scenarios_model.cpp)
target_include_directories(r14-engage-model PRIVATE ../include)
target_link_libraries(r14-engage-model PRIVATE stewart_math)
add_test(NAME engage_scenarios_model COMMAND r14-engage-model)

# Graceful engagement, plant layer: every scenario matrix row through the unchanged
# main/R14Commission.cpp, the real step engine and the plant model. One SCENARIO line per row.
add_test(NAME engage_scenarios_plant_matrix COMMAND r14-plant-commission matrix)
set_tests_properties(engage_scenarios_plant_matrix PROPERTIES TIMEOUT 900)

# Graceful engagement, host layer: the host tools' link, park, re-arm and report code on a
# byte-buffer wire (no serial module, no port), and source contracts of the stop entries.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    # Rev 11 build 4, host layer: tools/r14_probe.py on a fake port (no serial module, no
    # port): order of the sequences, clean-up on failure and timeout, the result file, and
    # every command it can send through the firmware's own parser (r14-probe --parse).
    add_test(NAME commission_probe_host
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_probe_host
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(commission_probe_host PROPERTIES TIMEOUT 300
        ENVIRONMENT "R14_PROBE_PARSER=$<TARGET_FILE:r14-probe>")
    # Rev 11 build 21, host layer: tools/r14_stream_m0.py, its bounds against the model and its verdict.
    add_test(NAME commission_stream_m0_host
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_stream_m0_host
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(commission_stream_m0_host PROPERTIES TIMEOUT 120)
    # Rev 11 build 23, host layer: tools/r14_stream_m0_bench.py, the order of one unattended bench session
    # (field on, field good, ONE reference at camera home, the runs with the field kept on, rest and a
    # status read before the field goes off) against a board that answers as the firmware does.
    add_test(NAME commission_stream_m0_bench_host
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_stream_m0_bench_host
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(commission_stream_m0_bench_host PROPERTIES TIMEOUT 120)
    # Rev 11 build 24, host layer of the drive proof: the two new values (rate back, hold) against the model,
    # the camera record of a step and its bands, R14:STATUS while armed and streaming, the check for other
    # python processes, and the steps of tools/r14_stream_m0_driveproof.steps.
    add_test(NAME commission_stream_m0_drive_host
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_stream_m0_drive_host
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(commission_stream_m0_drive_host PROPERTIES TIMEOUT 300)
    # Build 27, host layer of the slow full swing: --swing steps, --allow-python, the camera hub ring (r14_camsrc.py).
    add_test(NAME commission_swing_camhub_host
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_swing_camhub_host
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(commission_swing_camhub_host PROPERTIES TIMEOUT 120)
    add_test(NAME engage_scenarios_host_contract
        COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_host_stop_contract
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    set_tests_properties(engage_scenarios_host_contract PROPERTIES TIMEOUT 300)
    # Rev 11 build 3, host layer: the --cue flow of r14_pose_run.py (gate, MCA:preset, COM:CUE,
    # COM:CUE?, COM:CUEDRY, COM:RAW every 10 ms, COM:PARK) and the pulse-rate limits read from
    # the board, on the same byte-buffer wire. Needs numpy (the tool does); the replay program
    # built here is the board's cue code. Another interpreter: -DPython3_EXECUTABLE=<python>.
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import numpy"
        RESULT_VARIABLE R14_PYTHON_NO_NUMPY OUTPUT_QUIET ERROR_QUIET)
    if(R14_PYTHON_NO_NUMPY EQUAL 0)
        add_test(NAME cue_flow_host
            COMMAND ${Python3_EXECUTABLE} -m unittest -v test_r14_cue_flow
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
        set_tests_properties(cue_flow_host PROPERTIES TIMEOUT 300
            ENVIRONMENT "R14_CUE_REPLAY_EXE=$<TARGET_FILE:r14-cue-replay>")
    else()
        message(STATUS "cue_flow_host not added: ${Python3_EXECUTABLE} has no numpy")
    endif()
endif()
# Build 36: COM:CUELIVE / COM:CUEENV (R14CueLive.h, the live glide of R14CueStage.h) and LiveGen6's live metrics window.
add_executable(r14-cue-live test_r14_cue_live.cpp)
target_include_directories(r14-cue-live PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(r14-cue-live PRIVATE R14_LAP_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../profiles/mini/laps123_moderate.m6p")
target_link_libraries(r14-cue-live PRIVATE stewart_math)
add_test(NAME commission_cue_live COMMAND r14-cue-live)
set_tests_properties(commission_cue_live PROPERTIES TIMEOUT 900)
# Build 37: the homing seek (R14Homing.h) and Model::seek_start / seek_tick.
add_executable(r14-homing test_r14_homing.cpp)
target_include_directories(r14-homing PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(r14-homing PRIVATE stewart_math)
add_test(NAME commission_homing COMMAND r14-homing)
set_tests_properties(commission_homing PROPERTIES TIMEOUT 900)
# Build 42: the homing start guard (plan_start, the hint, its store) on a modelled arm, per axis and six at once.
add_executable(r14-homing42 test_r14_homing42.cpp)
target_include_directories(r14-homing42 PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME commission_homing42 COMMAND r14-homing42)
set_tests_properties(commission_homing42 PROPERTIES TIMEOUT 900)
# Build 43: per-game cue profiles (R14Profile.h, R14ProfileBoard.h): the digest vectors shared with the app (profile_vectors.inc),
# every digested field flips the digest, the board readback of the firmware's parse arithmetic, the binding's refusal matrix,
# the per-frame tag (untagged, wrong game, interleaved games, a switch racing an arm, tag bounds), the COM:PROFILE grammar.
add_executable(r14-profile-unit test_r14_profile.cpp)
target_include_directories(r14-profile-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(r14-profile-unit PRIVATE stewart_math)
add_test(NAME commission_profile_unit COMMAND r14-profile-unit)
set_tests_properties(commission_profile_unit PROPERTIES TIMEOUT 300)
# Build 43, the unchanged main/R14Commission.cpp: COM:PROFILE bind / readback / refusals, a LIVE6 COM:RAW run on a bound
# profile with tagged, untagged and wrong-tag frames, the binding cleared at the run's end, by a fault, a disarm, COM:STOP and
# a change after the bind; the cued six-axis arm (engine 0) as well.
foreach(scenario profile_handshake profile_frames profile_clears profile_six profile_dry profile_wash)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 300)
endforeach()
# Build 45: no LIVE run time limit (owner A39): a bound LIVE6 run fed one virtual hour (max_s 0) and 300 s with an old host's
# max_s 240; a 15-minute hold on lost data; builds 42b + 43 together (needs home, seek / drop clear the binding, DROP:BUSY).
foreach(scenario run45_long hold45_long combo45)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 3600)
endforeach()
# Build 44: the fixed-tick cue (R14FixTick.h): coefficients for the tick rate against the analog design (250 / 500 Hz),
# input-rate independence (60 / 100 / 333 / 1000 frames/s), the catch-up sample rule, overruns, hold and ramp-in on gaps
# including the PC event model of the cue1k study (late frames 20-50 ms, freezes 120-220 ms), no frame-count dependence.
add_executable(r14-fixtick-unit test_r14_fixtick.cpp)
target_include_directories(r14-fixtick-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(r14-fixtick-unit PRIVATE stewart_math)
add_test(NAME commission_fixtick_unit COMMAND r14-fixtick-unit)
set_tests_properties(commission_fixtick_unit PROPERTIES TIMEOUT 600)
# Build 44, the unchanged main/R14Commission.cpp: COM:CUEMODE (disarmed only, digested), a TICK LIVE6 run with COM:RAWT at
# 60 / 100 / 333 / 1000 frames/s (tick 500 and 250, pose evaluations every 4 ms), a sender pause (one HOLD, one ramp-in),
# COM:RAW refused in a TICK run, COM:RAWT refused per frame, the timers stopped at the run's end, the per-frame run unchanged.
foreach(scenario fixtick_mode fixtick_rates fixtick_gap fixtick_compat fixtick_dry)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 600)
endforeach()
# Build 46 (pure logic): walk home on silence (R14PoseStage.h), auto-home (R14AutoHome.h: settings, drive power watch, decision
# table, reboot guard), the play-out of every sample (R14FixTick.h PlayOut) on iRacing's burst timing.
add_executable(r14-auto46-unit test_r14_auto46.cpp)
target_include_directories(r14-auto46-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(r14-auto46-unit PRIVATE stewart_math)
add_test(NAME commission_auto46_unit COMMAND r14-auto46-unit)
set_tests_properties(commission_auto46_unit PROPERTIES TIMEOUT 600)
# Build 46, the unchanged main/R14Commission.cpp: walk home on silence in a bound LIVE6 run (per frame and TICK; at home, during
# the walk, at once; 0 = never; 10 minutes waiting; the binding kept), COM:HOMEAFTER / COM:SILENCE?; the automatic homing at
# boot and at drive power-on through the real request path (the 42b start matrix x both triggers x both rig_load values, a blank
# board, rig_load unset, partial power, one attempt per trigger, the reboot guard, gear / field / E-stop / COM:STOP), COM:AUTOHOME;
# the play-out (COM:CUEMODE PLAY) of iRacing bursts.
foreach(scenario silence46_frame silence46_tick silence46_cmd ah46_cmd ah46_blank ah46_unset ah46_partial ah46_once ah46_gear ah46_field
                 ah46_abort ah46_dry ah46_guard_live ah46_guard_reset ah46_guard_poweron ah46_owner_speeds play46_burst play46_digest)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 3600)
endforeach()
# Build 47: the E-stop pauses a game run and the board ramps back in after the reset (owner A67 / A68), the unchanged
# main/R14Commission.cpp: every phase (fast, slow, HOLD, easing in, walking home, waiting) x 0.2 s / 5 s / 10 min, the lost
# pulses at the gate against the bound (100 pauses), the re-reference, torque / drive power / field lost in the pause, the
# auto-home rules, the three es_mode settings, bounce, the E-stop in a resume, the spare's dry path.
# Build 47c: the fast re-reference after a pause (lower edge from below, re-zero at the edge, ramp-in from there): timing at the owner's
# speeds, zone widths 2 / 5 / 12 deg with hysteresis, lost pulses up to the bound after 1 and 20 pauses, the fallback to the full path,
# the Pause button pressed during it, torque / drive power lost, grammar and the full way.
foreach(scenario es47c_fast es47c_zones es47c_inject es47c_fallback es47c_press es47c_loss es47c_cmd)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 3600)
endforeach()
foreach(scenario es47_phases_frame es47_phases_tick es47_loss es47_reref es47_loss_real es47_power es47_modes es47_sim es47_rehome es47_cal)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 3600)
endforeach()
# Build 49: SimTools mode (R14SimTools.h) through the unchanged main/R14Commission.cpp: the whole life with no PC (power-on homes,
# SimTools data opens a run from the stored recipe, follows inside the lane limit, silence walks home and ends the run, data again),
# the gates (drives off, not homed, E-stop, no recipe: zero motion), garbage / partial / binary / out-of-range frames, the app back
# in (queries do not count, a command ends the run in order, COM:MODE native / simtools), the E-stop pause, the lock after two
# board-ended runs, the setup stored and a reboot that runs alone, native mode ignoring SimTools bytes.
# Owner 2026-12-06: the default run settings (no cue, no filter, every limit), the 2020 axis order / signs (st49_map against the IK),
# hold on silence by default (walk / end as options), restart after a board-ended run once homed (st49_restart, no lock).
foreach(scenario st49_run st49_gate st49_garbage st49_native st49_estop st49_restart st49_map st49_persist st49_native_default)
    add_test(NAME plant_${scenario} COMMAND r14-plant-commission ${scenario})
    set_tests_properties(plant_${scenario} PROPERTIES TIMEOUT 3600)
endforeach()
# Build 49 (pure logic): the SimTools parser, the value map, the recipe rules, the settings, the runner's life, and the console's
# byte demultiplexing against a COBS reader with the board's rules (cobs.h).
add_executable(r14-simtools-unit test_r14_simtools.cpp)
target_include_directories(r14-simtools-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME commission_simtools49_unit COMMAND r14-simtools-unit)
set_tests_properties(commission_simtools49_unit PROPERTIES TIMEOUT 600)
# Build 47 (pure logic): the cut and the books of R14EStopPause.h on the engine's own chain (R14StreamEngineModel.h).
add_executable(r14-estop47-unit test_r14_estop47.cpp)
target_include_directories(r14-estop47-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME commission_estop47_unit COMMAND r14-estop47-unit)
set_tests_properties(commission_estop47_unit PROPERTIES TIMEOUT 600)
# Build 47c (pure logic): the fast re-reference after an E-stop pause (R14FastRef.h) on a modelled arm with a Schmitt Hall sensor.
add_executable(r14-fastref47c-unit test_r14_fastref.cpp)
target_include_directories(r14-fastref47c-unit PRIVATE ../include ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME commission_fastref47c_unit COMMAND r14-fastref47c-unit)
set_tests_properties(commission_fastref47c_unit PROPERTIES TIMEOUT 600)
foreach(st fallen magnet paused stale)
    foreach(trig boot power)
        foreach(load unloaded loaded)
            add_test(NAME plant_ah46_m_${st}_${trig}_${load} COMMAND r14-plant-commission ah46_m_${st}_${trig}_${load})
            set_tests_properties(plant_ah46_m_${st}_${trig}_${load} PROPERTIES TIMEOUT 1800)
        endforeach()
    endforeach()
endforeach()
