# stewart-engine: the tray engine (ENGINE M0 / M1, docs/ENGINE_ARCHITECTURE.md). Links stewart_core only: no GLFW, no
# Dear ImGui, no OpenGL. Its tests drive the built exe as a separate process (tools/test_engine.py, Python 3, ctest).
set(ENGINE_DIR ${CMAKE_CURRENT_LIST_DIR})
add_executable(stewart-engine WIN32
    ${ENGINE_DIR}/engine_main.cpp
    ${ENGINE_DIR}/engine_core.cpp
    ${ENGINE_DIR}/engine_server.cpp
    ${ENGINE_DIR}/engine_tray.cpp
    ${ENGINE_DIR}/engine_chooser.cpp
    ${ENGINE_DIR}/engine_paths.cpp
    ${ENGINE_DIR}/engine_settings.cpp
    ${ENGINE_DIR}/engine_log.cpp
    ${ENGINE_DIR}/r14_config_json.cpp
    ${ENGINE_DIR}/engine_rig.cpp
    ${ENGINE_DIR}/engine_games.cpp
    ${ENGINE_DIR}/engine_presets.cpp
    ${ENGINE_DIR}/engine_axistest.cpp
)
target_include_directories(stewart-engine PRIVATE ${ENGINE_DIR})
target_link_libraries(stewart-engine PRIVATE stewart_core cjson ws2_32 shell32 user32 gdi32 dbghelp bcrypt psapi ole32)
target_compile_definitions(stewart-engine PRIVATE _CRT_SECURE_NO_WARNINGS UNICODE _UNICODE NOMINMAX)
# A GUI-subsystem exe (no console window at a start from the tray / the startup entry) with a plain main().
set_target_properties(stewart-engine PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")
# The session recipe (M1) next to the exe.
add_custom_command(TARGET stewart-engine POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:stewart-engine>/config
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ENGINE_DIR}/config/game_session_ac.json $<TARGET_FILE_DIR:stewart-engine>/config/game_session_ac.json
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ENGINE_DIR}/config/motion_presets.json $<TARGET_FILE_DIR:stewart-engine>/config/motion_presets.json)
# The game plugin packages (<exe_dir>\plugins\*.simgame, app/games/games.cmake) the engine loads at its start.
if(TARGET game_packages)
    add_dependencies(stewart-engine game_packages)
endif()

# Test-only: a hold probe DLL (a 1 ms high-resolution timer thread that records every gap over 60 ms of its own process).
# Loaded into the engine and into the app the same way (dropped into the plugins folder of a measurement copy, it pins itself
# at load; STEWART_HOLDPROBE_OUT names its JSON file). Never in the plugins folder of a build: its own output folder.
add_library(holdprobe MODULE ${ENGINE_DIR}/tests/holdprobe.c)
set_target_properties(holdprobe PROPERTIES PREFIX "" LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/testtools RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/testtools)
target_compile_definitions(holdprobe PRIVATE _CRT_SECURE_NO_WARNINGS)

# The motion tick's timing harness (tests/tick_bench.cpp on motion_tick.h, the engine's own clock).
add_executable(tick_bench ${ENGINE_DIR}/tests/tick_bench.cpp)
target_include_directories(tick_bench PRIVATE ${ENGINE_DIR})
target_compile_definitions(tick_bench PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
set_target_properties(tick_bench PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/testtools)

# UI2 round 4: the graph correctness check (an independent CueStage replays the preview's samples; tests/cue_check.cpp).
add_executable(ui2_cue_check ${ENGINE_DIR}/tests/cue_check.cpp)
target_link_libraries(ui2_cue_check PRIVATE stewart_tune cjson)
target_include_directories(ui2_cue_check PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../src ${cjson_SOURCE_DIR})
target_compile_definitions(ui2_cue_check PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
set_target_properties(ui2_cue_check PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/testtools)
add_dependencies(stewart-engine ui2_cue_check)

# ── tests (ctest): each one starts its own engine instance on its own port with STEWART_ENGINE_HOME in the build folder,
# never port 8770, never a COM port, and closes every instance it started.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(BUILD_TESTING AND Python3_Interpreter_FOUND)
    set(ENGINE_TEST_PY ${ENGINE_DIR}/tests/test_engine.py)
    set(ENGINE_TEST_ARGS --exe $<TARGET_FILE:stewart-engine> --work ${CMAKE_BINARY_DIR}/engine-tests)
    foreach(t smoke modules single_instance token http exclusive_port subscribe foreign_cwd tray stop_latency shutdown crash
              ui_launch autostart verbs)
        add_test(NAME engine_${t} COMMAND ${Python3_EXECUTABLE} -I ${ENGINE_TEST_PY} ${t} ${ENGINE_TEST_ARGS})
        set_tests_properties(engine_${t} PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    endforeach()
    # M1: streams on the simulated board (the AC plugin fed by a test shared-memory page under its own prefix)
    foreach(t m1_tick m1_stream m1_stop_latency m1_plugin_switch m1_kill m1_client_kill m1_session_lines ui2_rig ui2_consistency ui2_graph
              games_shipped games_legacy_only games_dropin games_bad_packages games_tray)
        add_test(NAME engine_${t} COMMAND ${Python3_EXECUTABLE} -I ${ENGINE_TEST_PY} ${t} ${ENGINE_TEST_ARGS})
        set_tests_properties(engine_${t} PROPERTIES TIMEOUT 600 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    endforeach()
    # The motion tick's timing (100/250/500/1000 Hz, the hold policy); the 10-minute soak and the comparison: tick_timing.py
    # APP48: the engine on the simulated build-47 board (no MOCK): homing start states, the board's own auto-home, silence, the
    # pause, rates, the recorded lap, a build-41 board, port loss, the USB identity
    # a48_autohome_end: the board keeps its auto-home end state (DONE / FAIL) like the rig board's firmware 47c; a48_run_end: runs
    # the board ends by itself (CUE_CLIP, LIVE_DIVERGENCE): one is started again, two in a minute wait for Start
    foreach(t a48_homing a48_autohome a48_silence a48_pause a48_rates a48_lap a48_old_board a48_port_loss a48_identity
              a48_autohome_end a48_run_end a48_follow_blocked a48_undo_stack a48_run_window a48_start_refused a48_motion_presets a48_lane_reason a48_reboot_after_home
              a48_axis_test)
        add_test(NAME engine_${t} COMMAND ${Python3_EXECUTABLE} -I ${ENGINE_TEST_PY} ${t} ${ENGINE_TEST_ARGS})
        set_tests_properties(engine_${t} PROPERTIES TIMEOUT 900 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    endforeach()
    add_test(NAME engine_tick_timing COMMAND ${Python3_EXECUTABLE} -I ${ENGINE_DIR}/tests/tick_timing.py ctest --bench $<TARGET_FILE:tick_bench> --out ${CMAKE_BINARY_DIR}/engine-tests/tick)
    set_tests_properties(engine_tick_timing PROPERTIES TIMEOUT 300 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    # The 1 kHz soak, 60 s in the suite (the 20-min evidence run: ENGINE_SOAK_S=1200, tools/m1_evidence.py)
    add_test(NAME engine_m1_soak COMMAND ${Python3_EXECUTABLE} -I ${ENGINE_TEST_PY} m1_soak ${ENGINE_TEST_ARGS})
    set_tests_properties(engine_m1_soak PROPERTIES TIMEOUT 600 RUN_SERIAL TRUE SKIP_RETURN_CODE 77 ENVIRONMENT "ENGINE_SOAK_S=60")
endif()
