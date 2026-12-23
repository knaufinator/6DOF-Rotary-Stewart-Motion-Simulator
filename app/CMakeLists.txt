cmake_minimum_required(VERSION 3.20)
project(stewart-platform LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Some fetched deps (e.g. cJSON v1.7.18) still declare cmake_minimum_required
# < 3.5, which CMake >= 4.0 (the VS 2026 CI runner) rejects outright. Provide a
# compatible policy floor so those subprojects still configure. This variable is
# read by each subproject's cmake_minimum_required; it is silently ignored on
# CMake < 3.31, so it is safe for older local toolchains too.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

# ── Fetch dependencies ──────────────────────────────────────────────
include(FetchContent)

# GLFW (windowing + OpenGL context)
FetchContent_Declare(glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.4
    GIT_SHALLOW    TRUE
)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(glfw)

# Dear ImGui (immediate-mode GUI)
FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.91.8-docking
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

# ImPlot (plotting for ImGui)
FetchContent_Declare(implot
    GIT_REPOSITORY https://github.com/epezent/implot.git
    GIT_TAG        v0.16
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(implot)

# cJSON (lightweight JSON parser)
FetchContent_Declare(cjson
    GIT_REPOSITORY https://github.com/DaveGamble/cJSON.git
    GIT_TAG        v1.7.18
    GIT_SHALLOW    TRUE
)
set(ENABLE_CJSON_TEST OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_AND_STATIC_LIBS OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(cjson)

# ── ImGui library (compiled from fetched sources) ───────────────────
add_library(imgui_lib STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui_lib PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui_lib PUBLIC glfw)
# ImGui uses its own built-in GL loader (imgui_impl_opengl3_loader.h) by default

# ── ImPlot library ──────────────────────────────────────────────────
add_library(implot_lib STATIC
    ${implot_SOURCE_DIR}/implot.cpp
    ${implot_SOURCE_DIR}/implot_items.cpp
)
target_include_directories(implot_lib PUBLIC ${implot_SOURCE_DIR})
target_link_libraries(implot_lib PUBLIC imgui_lib)

# ── Shared math from the stewart-core submodule (single source of truth = atan2f) ──
set(CONTROLLER_DIR ${CMAKE_SOURCE_DIR}/../controller)     # still needed below for cobs.h
set(STEWART_CORE ${CONTROLLER_DIR}/stewart-core)

add_library(stewart_math STATIC
    ${STEWART_CORE}/src/InverseKinematics.cpp
    ${STEWART_CORE}/src/AxisScaling.cpp
    ${STEWART_CORE}/src/MotionCueing.cpp
)
target_include_directories(stewart_math PUBLIC ${STEWART_CORE}/include)
# Desktop build — disable ESP-IDF specific code
target_compile_definitions(stewart_math PRIVATE
    SIL_BUILD=1
    _USE_MATH_DEFINES
)

# ── Tuning wizard engine (tune/): the rig model, the replay through the firmware's own cue / pose / IK / lane
# code (r14fw/, copied unmodified from the firmware tree), the analysis, the suggestion and the report. Shared by
# the app window, its headless mode (--tune-analyze) and the unit test. No port, no transport.
# The motion guide (docs/motion-guide.md) is embedded into the app at build time, so the Help window and
# the wizard's info buttons show the repo's own text (src/tune/motion_guide.h).
set(MOTION_GUIDE_MD ${CMAKE_CURRENT_SOURCE_DIR}/../docs/motion-guide.md)
set(MOTION_GUIDE_CPP ${CMAKE_CURRENT_BINARY_DIR}/motion_guide_text.cpp)
add_custom_command(
    OUTPUT ${MOTION_GUIDE_CPP}
    COMMAND ${CMAKE_COMMAND} -DIN=${MOTION_GUIDE_MD} -DOUT=${MOTION_GUIDE_CPP} -DNAME=kMotionGuideMd -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_text.cmake
    DEPENDS ${MOTION_GUIDE_MD} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_text.cmake
    COMMENT "Embedding docs/motion-guide.md"
    VERBATIM)
add_library(stewart_tune STATIC
    src/tune/tune_rig.cpp
    src/tune/tune_replay.cpp
    src/tune/tune_chain.cpp
    src/tune/tune_analysis.cpp
    src/tune/tune_suggest.cpp
    src/tune/tune_report.cpp
    src/tune/motion_guide.cpp
    src/game_profile.cpp
    ${MOTION_GUIDE_CPP}
)
target_include_directories(stewart_tune PUBLIC src/tune src/r14fw PRIVATE src plugins ${cjson_SOURCE_DIR})
target_link_libraries(stewart_tune PUBLIC stewart_math PRIVATE cjson)
target_compile_definitions(stewart_tune PRIVATE SIL_BUILD=1 _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)

# ── stewart_core: the UI-free core (ENGINE M0; app/core/core.cmake) ──
include(core/core.cmake)

# ── Main application ────────────────────────────────────────────────
add_executable(stewart-platform WIN32
    src/main.cpp
    src/app.cpp
    src/hil_handshake.cpp
    src/pipeline_config.cpp
    src/ui_panels.cpp
    src/platform_viz.cpp
    src/test_harness_panel.cpp
    src/control_server.cpp
    src/profile_api.cpp
    src/game_profile_panel.cpp
    src/tune/tune_cli.cpp
    src/tune/tune_panel.cpp
    src/tune/help_panel.cpp
    src/equipment_panel.cpp
)
target_include_directories(stewart-platform PRIVATE
    src
    ${CONTROLLER_DIR}/include
    ${cjson_SOURCE_DIR}
)
target_link_libraries(stewart-platform PRIVATE
    imgui_lib
    implot_lib
    stewart_core
    stewart_math
    stewart_tune
    cjson
)
target_compile_definitions(stewart-platform PRIVATE
    SIL_BUILD=1
    _USE_MATH_DEFINES
)

# Windows: link winsock2 for UDP, setupapi for serial enumeration, suppress console
if(WIN32)
    target_link_libraries(stewart-platform PRIVATE ws2_32 setupapi opengl32)
    set_target_properties(stewart-platform PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")
endif()

# Headless loopback integration. SDK substitutes apply only to the firmware
# fixture library, never to desktop socket code or the ESP-IDF firmware build.
include(CTest)
if(BUILD_TESTING AND WIN32)
    set(R14_TEST_FIXTURE ${CONTROLLER_DIR}/tests/integration)
    add_library(r14-transport-runtime STATIC
        ${R14_TEST_FIXTURE}/runtime_scenarios.cpp
        ${R14_TEST_FIXTURE}/runtime_handshake.cpp
        ${CONTROLLER_DIR}/main/R14Hardware.cpp
        ${CONTROLLER_DIR}/main/CobsTransport.cpp
    )
    target_include_directories(r14-transport-runtime PRIVATE
        ${R14_TEST_FIXTURE}/sdk ${CONTROLLER_DIR}/include)
    target_compile_definitions(r14-transport-runtime PRIVATE
        CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1 R14_RUNTIME_NO_MAIN=1)
    target_link_libraries(r14-transport-runtime PRIVATE stewart_math)
    if(MSVC)
        target_compile_options(r14-transport-runtime PRIVATE /FI${R14_TEST_FIXTURE}/sdk/compat.h)
    endif()
    add_executable(stewart-runtime-transport-tests
        tests/test_runtime_transport.cpp)
    target_include_directories(stewart-runtime-transport-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_link_libraries(stewart-runtime-transport-tests PRIVATE
        r14-transport-runtime stewart_core cjson ws2_32)
    add_test(NAME desktop_runtime_direct COMMAND stewart-runtime-transport-tests
        direct ${CMAKE_CURRENT_BINARY_DIR}/runtime-desktop-direct.json)
    set_tests_properties(desktop_runtime_direct PROPERTIES TIMEOUT 30
        ENVIRONMENT "STEWART_DOCUMENTATION_MODE=0")
    add_executable(stewart-handshake-tests tests/test_handshake.cpp
        tests/handshake_app_shell.cpp src/hil_handshake.cpp src/pipeline_config.cpp)
    target_include_directories(stewart-handshake-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_compile_definitions(stewart-handshake-tests PRIVATE DEV_LOG_ENABLED=0)
    target_link_libraries(stewart-handshake-tests PRIVATE
        r14-transport-runtime stewart_core stewart_math stewart_tune cjson ws2_32)
    foreach(scenario happy retry timeout reconnect identity bad_bits malformed compatibility no_host)
        add_test(NAME handshake_${scenario} COMMAND stewart-handshake-tests
            ${scenario} ${CMAKE_CURRENT_BINARY_DIR}/runtime-handshake-${scenario}.json)
        set_tests_properties(handshake_${scenario} PROPERTIES TIMEOUT 30
            ENVIRONMENT "STEWART_DOCUMENTATION_MODE=0")
    endforeach()

    # Full desktop transport/handshake -> shared safety -> actual engine model.
    # The board and pulse SDK substitutes stay in separate translation units.
    add_library(r14-desktop-safety-board STATIC
        ${R14_TEST_FIXTURE}/runtime_scenarios.cpp ${R14_TEST_FIXTURE}/runtime_handshake.cpp
        ${CONTROLLER_DIR}/main/R14Hardware.cpp ${CONTROLLER_DIR}/main/CobsTransport.cpp)
    target_include_directories(r14-desktop-safety-board PRIVATE
        ${R14_TEST_FIXTURE}/sdk ${CONTROLLER_DIR}/include)
    target_compile_definitions(r14-desktop-safety-board PRIVATE
        CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1 R14_RUNTIME_NO_MAIN=1
        gpio_config=runtime_gpio_config gpio_config_t=runtime_gpio_config_t)
    target_link_libraries(r14-desktop-safety-board PRIVATE stewart_math)
    add_library(r14-desktop-safety-engine STATIC ${R14_TEST_FIXTURE}/composed_scenarios.cpp
        ${CONTROLLER_DIR}/tests/plant/plant_model.cpp)
    target_include_directories(r14-desktop-safety-engine PRIVATE
        ${CONTROLLER_DIR}/tests/plant/sdk ${CONTROLLER_DIR}/include)
    target_compile_definitions(r14-desktop-safety-engine PRIVATE R14_COMPOSED_NO_MAIN=1)
    target_link_libraries(r14-desktop-safety-engine PRIVATE r14-desktop-safety-board stewart_math)
    if(MSVC)
        target_compile_options(r14-desktop-safety-board PRIVATE /FI${R14_TEST_FIXTURE}/sdk/compat.h)
        target_compile_options(r14-desktop-safety-engine PRIVATE /FI${R14_TEST_FIXTURE}/sdk/compat.h)
    endif()
    add_executable(stewart-safety-runtime-tests tests/test_safety_runtime.cpp
        tests/handshake_app_shell.cpp src/hil_handshake.cpp src/pipeline_config.cpp)
    target_include_directories(stewart-safety-runtime-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_compile_definitions(stewart-safety-runtime-tests PRIVATE DEV_LOG_ENABLED=0)
    target_link_libraries(stewart-safety-runtime-tests PRIVATE
        r14-desktop-safety-engine stewart_core stewart_math stewart_tune cjson ws2_32)
    foreach(scenario direct_locked direct_alarm direct_bus_recovery direct_reconnect
            direct_handshake_fault)
        add_test(NAME desktop_safety_${scenario} COMMAND stewart-safety-runtime-tests
            ${scenario} ${CMAKE_CURRENT_BINARY_DIR}/runtime-safety-${scenario}.json)
        set_tests_properties(desktop_safety_${scenario} PROPERTIES TIMEOUT 30
            ENVIRONMENT "STEWART_DOCUMENTATION_MODE=0")
    endforeach()
endif()

# Tuning wizard engine: rig model parsing, the shaper, a replay of a synthetic lap (deterministic, inside the
# firmware's bounds), the analysis and the report files. No port, no window.
if(BUILD_TESTING)
    add_executable(stewart-tune-tests tests/test_tune.cpp)
    target_include_directories(stewart-tune-tests PRIVATE src)
    target_link_libraries(stewart-tune-tests PRIVATE stewart_tune)
    target_compile_definitions(stewart-tune-tests PRIVATE _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
    add_test(NAME tune_unit COMMAND stewart-tune-tests ${CMAKE_CURRENT_BINARY_DIR}/tune-test-report)
    set_tests_properties(tune_unit PROPERTIES TIMEOUT 300)
endif()

# Read-only safety regression: hardware transports are disabled before any I/O.
if(BUILD_TESTING)
    add_executable(stewart-recording-tests tests/test_recording.cpp)
    add_test(NAME recording_precision COMMAND stewart-recording-tests)
endif()
if(BUILD_TESTING AND WIN32)
    add_executable(stewart-docs-safety-tests
        tests/test_documentation_mode.cpp
    )
    target_include_directories(stewart-docs-safety-tests PRIVATE src ${cjson_SOURCE_DIR})
    target_link_libraries(stewart-docs-safety-tests PRIVATE stewart_core cjson ws2_32 setupapi)
    add_test(NAME documentation_transport_guards COMMAND stewart-docs-safety-tests)
    set_tests_properties(documentation_transport_guards PROPERTIES
        ENVIRONMENT "STEWART_DOCUMENTATION_MODE=1")
endif()

# ── Game input plugins + tests (Assetto Corsa: plugins/ac_raw.cmake, iRacing: plugins/iracing.cmake) ─
enable_testing()
include(plugins/ac_raw.cmake)
include(plugins/iracing.cmake)
include(plugins/cobra27.cmake)
# Game plugin packages (*.simgame, docs/GAME_PLUGIN_FORMAT.md): every shipped game / input plugin as one file in <config>/plugins
include(games/games.cmake)

# ── Plugin stream (plugin_stream.h, input_stream.h): host-side tests ─
# No window, no entity, no transport, no serial port, no game.
#   input_stream_unit        stage alone: virtual clock, fake plugin
if(BUILD_TESTING)
    add_executable(stewart-input-stream-tests tests/test_input_stream.cpp)
    target_include_directories(stewart-input-stream-tests PRIVATE src)
    target_link_libraries(stewart-input-stream-tests PRIVATE stewart_core)
    if(NOT WIN32)
        find_package(Threads REQUIRED)
        target_link_libraries(stewart-input-stream-tests PRIVATE Threads::Threads)
    endif()
    add_test(NAME input_stream_unit COMMAND stewart-input-stream-tests)
    set_tests_properties(input_stream_unit PROPERTIES TIMEOUT 120)
    # R14 bench output (r14_link.h): framing, the verb guard, values, frame index, the link
    # against the simulated board (no port is opened).
    add_executable(stewart-r14-link-tests tests/test_r14_link.cpp)
    target_include_directories(stewart-r14-link-tests PRIVATE src)
    target_link_libraries(stewart-r14-link-tests PRIVATE stewart_core stewart_tune)
    add_test(NAME r14_link_unit COMMAND stewart-r14-link-tests)
    set_tests_properties(r14_link_unit PROPERTIES TIMEOUT 120)
    # Six-axis LIVE (r14_wire6.h, the live6 option): framing, guard, END6, bounds, the simulated board, a strict fake board
    add_executable(stewart-r14-live6-tests tests/test_r14_live6.cpp)
    target_include_directories(stewart-r14-live6-tests PRIVATE src)
    target_link_libraries(stewart-r14-live6-tests PRIVATE stewart_core stewart_tune)
    add_test(NAME r14_live6_unit COMMAND stewart-r14-live6-tests)
    set_tests_properties(r14_live6_unit PROPERTIES TIMEOUT 180)
    # APP35, build 35: COM:CUEAX (r14_cueax.h): the wire against the firmware parser, the ESP cue page, the r14_open plan
    # (verify / set / save, CUEAX_MISMATCH before COM:ARM), the raw feed, the shaping refusal, the wizard model and replay
    add_executable(stewart-r14-cueax-tests tests/test_r14_cueax.cpp)
    target_include_directories(stewart-r14-cueax-tests PRIVATE src)
    target_link_libraries(stewart-r14-cueax-tests PRIVATE stewart_core stewart_tune winmm)
    add_test(NAME r14_cueax_unit COMMAND stewart-r14-cueax-tests)
    set_tests_properties(r14_cueax_unit PROPERTIES TIMEOUT 300)
    # APP36, build 36: COM:CUELIVE / COM:CUEENV / COM:LIVEM? (r14_cuelive.h): the wire against the firmware parser, the envelope
    # transaction and verify plan (CUEENV_MISMATCH before COM:ARM), live tuning while streaming against the simulated build-36
    # board (the board's own CueStage glide and refusal), the rate limit and merge, the metrics window, the JSONL log
    add_executable(stewart-r14-cuelive-tests tests/test_r14_cuelive.cpp)
    target_include_directories(stewart-r14-cuelive-tests PRIVATE src)
    target_link_libraries(stewart-r14-cuelive-tests PRIVATE stewart_core stewart_tune winmm)
    add_test(NAME r14_cuelive_unit COMMAND stewart-r14-cuelive-tests)
    set_tests_properties(r14_cuelive_unit PROPERTIES TIMEOUT 600)
    # APP37, build 37: the homing seek (COM:SEEK / COM:SEEK? / SEEK:END), the home calibration (COM:HOMECAL) and the Hall read
    # (R14:STATUS hall_nc) (r14_homing.h): the wire against the firmware's own parsers (r14fw/R14Homing.h), the simulated board
    # (the firmware's Seeker on a Hall model), the link's transaction (REF + ARM + SEEK + KEEP), refusals, faults mid-seek, build 36
    add_executable(stewart-r14-homing-tests tests/test_r14_homing.cpp)
    target_include_directories(stewart-r14-homing-tests PRIVATE src)
    target_link_libraries(stewart-r14-homing-tests PRIVATE stewart_core stewart_tune winmm)
    target_compile_definitions(stewart-r14-homing-tests PRIVATE R14_REASONS_TXT="${CMAKE_CURRENT_SOURCE_DIR}/src/r14fw/reasons.txt")   # APP39 PCB status coverage
    add_test(NAME r14_homing_unit COMMAND stewart-r14-homing-tests)
    set_tests_properties(r14_homing_unit PROPERTIES TIMEOUT 3600)
    # APP42, build 42 (homing=42 hint=1): the homing start guard on the simulated board 42 (plan_start / plan_start6, HintKeeper, the
    # torque-off dwell): BELOW passed through (owner / the loaded-rig rule), guard refusals with nothing moved, a 41 board never gets BELOW
    add_executable(stewart-r14-homing42-tests tests/test_r14_homing42.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-homing42-tests PRIVATE src)
    target_link_libraries(stewart-r14-homing42-tests PRIVATE stewart_tune winmm)
    add_test(NAME r14_homing42_unit COMMAND stewart-r14-homing42-tests)
    set_tests_properties(r14_homing42_unit PROPERTIES TIMEOUT 900)
    # APP45, build 45 (COM:BUILD? run_cap=0): no live run time limit. Old boards (build 36, build 43 profile=1): max_s
    # sent and RUN_TIME as before; a run_cap=0 board: max_s 0, no RUN_TIME; build 45 together (homing=42 drop=1 + profile=1 +
    # run_cap=0): NEEDS_HOME before homing, home -> COM:PROFILE -> COM:ARM -> LIVE max_s 0. r14_run45_soak: 600 real seconds.
    add_executable(stewart-r14-run45-tests tests/test_r14_run45.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-run45-tests PRIVATE src tests)
    target_link_libraries(stewart-r14-run45-tests PRIVATE stewart_tune winmm)
    add_test(NAME r14_run45_unit COMMAND stewart-r14-run45-tests)
    set_tests_properties(r14_run45_unit PROPERTIES TIMEOUT 900 RUN_SERIAL TRUE)
    add_test(NAME r14_run45_soak COMMAND stewart-r14-run45-tests soak 600)
    set_tests_properties(r14_run45_soak PROPERTIES TIMEOUT 1500 RUN_SERIAL TRUE LABELS soak)
    # APP46, build 46: walk home on silence (the app shows the phase, no app timer fires, the run and the binding kept; COM:HOMEAFTER),
    # the board's auto-home settings (COM:AUTOHOME), the app's stop waits above the board's budgets (COM:SILENCE?), the play-out profile.
    add_executable(stewart-r14-b46-tests tests/test_r14_b46.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-b46-tests PRIVATE src tests)
    target_link_libraries(stewart-r14-b46-tests PRIVATE stewart_tune winmm)
    add_test(NAME r14_b46_unit COMMAND stewart-r14-b46-tests)
    set_tests_properties(r14_b46_unit PROPERTIES TIMEOUT 1800 RUN_SERIAL TRUE)
    # Build 47 (docs/R14_FIRMWARE_BEHAVIOUR.md): the Pause (E-stop) button pauses a run on an estop_pause=1 board; the app shows it, never faults,
    # never stops; a stop in a pause waits for the reset; the pause settings; a build-46 board unchanged.
    add_executable(stewart-r14-b47-tests tests/test_r14_b47.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-b47-tests PRIVATE src tests)
    target_link_libraries(stewart-r14-b47-tests PRIVATE stewart_tune winmm)
    add_test(NAME r14_b47_unit COMMAND stewart-r14-b47-tests)
    set_tests_properties(r14_b47_unit PROPERTIES TIMEOUT 1800 RUN_SERIAL TRUE)
    # Build 47c: the fast re-reference after a pause (estop_fastref=1), simulated boards only (docs/R14_FIRMWARE_BEHAVIOUR.md).
    add_executable(stewart-r14-b47c-tests tests/test_r14_b47c.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-b47c-tests PRIVATE src tests)
    target_link_libraries(stewart-r14-b47c-tests PRIVATE stewart_tune winmm)
    add_test(NAME r14_b47c_unit COMMAND stewart-r14-b47c-tests)
    set_tests_properties(r14_b47c_unit PROPERTIES TIMEOUT 1800 RUN_SERIAL TRUE)
    # APP46b: the shipped AC profile on real recorded laps (plugin code + defaults_ac + link + simulated board) against a
    # pre-profile rig run and the cue1k study's input (the builds 43-46 channel bug). Data outside the repo: skipped (77) without it.
    add_executable(stewart-r14-lap46-tests tests/test_r14_lap46.cpp src/r14_link.cpp)
    target_include_directories(stewart-r14-lap46-tests PRIVATE src tests plugins)
    target_link_libraries(stewart-r14-lap46-tests PRIVATE stewart_tune winmm)
    # The recorded laps live outside the repository: set STEWART_TEST_DATA at configure time (or in the environment) to the folder
    # that holds them; without it the test skips (77).
    if(NOT DEFINED STEWART_TEST_DATA)
        set(STEWART_TEST_DATA "$ENV{STEWART_TEST_DATA}")
    endif()
    if(NOT STEWART_TEST_DATA)
        set(STEWART_TEST_DATA "${CMAKE_BINARY_DIR}/no-test-data")
    endif()
    add_test(NAME r14_lap46_unit COMMAND stewart-r14-lap46-tests
             "${STEWART_TEST_DATA}/ac/runs/ACAP-nurb-ai1-s0/ac_raw.acraw" "${STEWART_TEST_DATA}/ac/runs/ACAP-nurb-ai1-s0/r14.log"
             "${STEWART_TEST_DATA}/ac/caps/AC-20261125-1238.acraw" "${STEWART_TEST_DATA}/cue1k/in/fr_lap_100_clean.txt")
    set_tests_properties(r14_lap46_unit PROPERTIES TIMEOUT 900 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    # APP39b: the PCB Status panel's link side: default builds (37), the build mismatch in words, token_auto (status / homing open,
    # never streams), the sensor (field) switch R14:FIELD=0|1 on the simulated board (refusals, homed dropped), the field warnings.
    add_executable(stewart-r14-panel-tests tests/test_r14_panel.cpp)
    target_include_directories(stewart-r14-panel-tests PRIVATE src)
    target_link_libraries(stewart-r14-panel-tests PRIVATE stewart_core stewart_tune winmm)
    add_test(NAME r14_panel_unit COMMAND stewart-r14-panel-tests)
    set_tests_properties(r14_panel_unit PROPERTIES TIMEOUT 300)
    # g31b (REVIEW8 R8-1): the motor-0 LIVE end (the board's own end, a late end, a fault end, COM:STOP) on a strict fake board
    add_executable(stewart-r14-m0-end-tests tests/test_r14_m0_end.cpp)
    target_include_directories(stewart-r14-m0-end-tests PRIVATE src)
    target_link_libraries(stewart-r14-m0-end-tests PRIVATE stewart_core stewart_tune)
    add_test(NAME r14_m0_end_unit COMMAND stewart-r14-m0-end-tests)
    set_tests_properties(r14_m0_end_unit PROPERTIES TIMEOUT 180)
    # Build 43: per-game cue profiles (game_profile.h, the handshake, the tag): shared digest vectors with the firmware, the AC
    # default = the AC runner, refusals, the store, the built plugins' game ids and parameter restore, the simulated profile
    # board (AC / iRacing handshake, a switch mid-run, interleaved games, a lying board, an old board), the washout.
    add_executable(stewart-game-profile-tests tests/test_game_profile.cpp)
    target_include_directories(stewart-game-profile-tests PRIVATE src tests)
    target_link_libraries(stewart-game-profile-tests PRIVATE stewart_core stewart_tune winmm)
    if(TARGET plugin_ac_raw)
        add_dependencies(stewart-game-profile-tests plugin_ac_raw plugin_iracing)
        add_test(NAME game_profile_unit COMMAND stewart-game-profile-tests $<TARGET_FILE_DIR:plugin_ac_raw>)
    else()
        add_test(NAME game_profile_unit COMMAND stewart-game-profile-tests)
    endif()
    set_tests_properties(game_profile_unit PROPERTIES TIMEOUT 300 RUN_SERIAL TRUE)
    # Game plugin packages (game_catalog.h): the container, the manifests, the shipped games' profiles = the compiled defaults
    add_executable(stewart-game-catalog-tests tests/test_game_catalog.cpp)
    target_include_directories(stewart-game-catalog-tests PRIVATE src tests)
    target_link_libraries(stewart-game-catalog-tests PRIVATE stewart_core stewart_tune)
    add_test(NAME game_catalog_unit COMMAND stewart-game-catalog-tests ${CMAKE_CURRENT_SOURCE_DIR}/games)
    set_tests_properties(game_catalog_unit PROPERTIES TIMEOUT 120)
endif()

# ── stewart-engine: the tray engine (no graphics) and its tests (ENGINE M0; app/engine/engine.cmake) ─
if(WIN32)
    include(engine/engine.cmake)
endif()

# ── stewart-app (UI2): the new small native app, a pure client of the engine (app/ui2/ui2.cmake, docs/UI2_DESIGN.md) ─
if(WIN32)
    include(ui2/ui2.cmake)
endif()
