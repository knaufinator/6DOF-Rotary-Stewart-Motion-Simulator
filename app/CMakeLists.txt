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

# ── Main application ────────────────────────────────────────────────
add_executable(stewart-platform WIN32
    src/main.cpp
    src/automation.cpp
    src/app.cpp
    src/hil_handshake.cpp
    src/pipeline_config.cpp
    src/ui_panels.cpp
    src/platform_viz.cpp
    src/serial_port.cpp
    src/udp_transport.cpp
    src/plugin_manager.cpp
    src/test_harness_panel.cpp
    src/control_server.cpp
    # Test Sequences (docs/APP_TEST_SEQUENCES.md): core, baked-run source, simulated
    # board ("sim" port), link driver, glue, control-server commands, panel.
    src/test_sequence.cpp
    src/baked_run.cpp
    src/r14_sim_board.cpp
    src/test_sequence_driver.cpp
    src/test_sequence_app.cpp
    src/test_sequence_api.cpp
    src/test_sequence_panel.cpp
)
target_include_directories(stewart-platform PRIVATE
    src
    ${CONTROLLER_DIR}/include
    ${cjson_SOURCE_DIR}
)
target_link_libraries(stewart-platform PRIVATE
    imgui_lib
    implot_lib
    stewart_math
    cjson
)
target_compile_definitions(stewart-platform PRIVATE
    SIL_BUILD=1
    _USE_MATH_DEFINES
)

# Windows: link winsock2 for UDP, setupapi for serial enumeration, suppress console
if(WIN32)
    target_link_libraries(stewart-platform PRIVATE ws2_32 setupapi opengl32 winmm avrt)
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
        tests/test_runtime_transport.cpp src/automation.cpp src/udp_transport.cpp)
    target_include_directories(stewart-runtime-transport-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_link_libraries(stewart-runtime-transport-tests PRIVATE
        r14-transport-runtime cjson ws2_32)
    foreach(mode direct bridge)
        add_test(NAME desktop_runtime_${mode} COMMAND stewart-runtime-transport-tests
            ${mode} ${CMAKE_CURRENT_BINARY_DIR}/runtime-desktop-${mode}.json)
        set_tests_properties(desktop_runtime_${mode} PROPERTIES TIMEOUT 30
            ENVIRONMENT "STEWART_DOCUMENTATION_MODE=0")
    endforeach()
    add_executable(stewart-handshake-tests tests/test_handshake.cpp
        tests/handshake_app_shell.cpp src/hil_handshake.cpp src/pipeline_config.cpp
        src/automation.cpp src/udp_transport.cpp)
    target_include_directories(stewart-handshake-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_compile_definitions(stewart-handshake-tests PRIVATE DEV_LOG_ENABLED=0)
    target_link_libraries(stewart-handshake-tests PRIVATE
        r14-transport-runtime stewart_math cjson ws2_32)
    foreach(scenario happy retry timeout reconnect identity bad_bits malformed compatibility fixture)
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
        tests/handshake_app_shell.cpp src/hil_handshake.cpp src/pipeline_config.cpp
        src/automation.cpp src/udp_transport.cpp)
    target_include_directories(stewart-safety-runtime-tests PRIVATE
        src ${cjson_SOURCE_DIR} ${R14_TEST_FIXTURE})
    target_compile_definitions(stewart-safety-runtime-tests PRIVATE DEV_LOG_ENABLED=0)
    target_link_libraries(stewart-safety-runtime-tests PRIVATE
        r14-desktop-safety-engine stewart_math cjson ws2_32)
    foreach(scenario direct_locked bridge_locked direct_alarm bridge_alarm
            direct_bus_recovery bridge_bus_recovery direct_reconnect bridge_reconnect
            direct_handshake_fault bridge_control_loss)
        add_test(NAME desktop_safety_${scenario} COMMAND stewart-safety-runtime-tests
            ${scenario} ${CMAKE_CURRENT_BINARY_DIR}/runtime-safety-${scenario}.json)
        set_tests_properties(desktop_safety_${scenario} PROPERTIES TIMEOUT 30
            ENVIRONMENT "STEWART_DOCUMENTATION_MODE=0")
    endforeach()
endif()

# Read-only safety regression: hardware transports are disabled before any I/O.
if(BUILD_TESTING)
    add_executable(stewart-recording-tests tests/test_recording.cpp)
    add_test(NAME recording_precision COMMAND stewart-recording-tests)
endif()
if(BUILD_TESTING AND WIN32)
    add_executable(stewart-docs-safety-tests
        tests/test_documentation_mode.cpp
        src/automation.cpp
        src/serial_port.cpp
        src/udp_transport.cpp
    )
    target_include_directories(stewart-docs-safety-tests PRIVATE src ${cjson_SOURCE_DIR})
    target_link_libraries(stewart-docs-safety-tests PRIVATE cjson ws2_32 setupapi)
    add_test(NAME documentation_transport_guards COMMAND stewart-docs-safety-tests)
    set_tests_properties(documentation_transport_guards PROPERTIES
        ENVIRONMENT "STEWART_DOCUMENTATION_MODE=1")
endif()

# Test Sequences core (step limits, firmware reply parsers, state machine against a fake
# of the R14 commissioning firmware) and the baked-run source (.m6p reader, pre-run scaling).
# Pure logic: no serial port, no UI. See docs/APP_TEST_SEQUENCES.md.
if(BUILD_TESTING)
    add_executable(stewart-testseq-tests
        tests/test_test_sequence.cpp
        src/test_sequence.cpp
        src/baked_run.cpp
        src/r14_sim_board.cpp
    )
    target_include_directories(stewart-testseq-tests PRIVATE src ${CONTROLLER_DIR}/include)
    target_compile_definitions(stewart-testseq-tests PRIVATE _USE_MATH_DEFINES
        TSEQ_REPO_M6P="${CONTROLLER_DIR}/profiles/mini/laps123_moderate.m6p")
    target_link_libraries(stewart-testseq-tests PRIVATE stewart_math)
    add_test(NAME test_sequences COMMAND stewart-testseq-tests)
    set_tests_properties(test_sequences PROPERTIES TIMEOUT 120)
endif()

# Test Sequences link driver (against the simulated board transport) and app glue.
# Both run with STEWART_DOCUMENTATION_MODE=1, so SerialPort::open and enumerate refuse
# before any device access: these tests can only reach the "sim" port.
if(BUILD_TESTING AND WIN32)
    set(TSEQ_TEST_SUPPORT
        src/test_sequence.cpp
        src/baked_run.cpp
        src/r14_sim_board.cpp
        src/test_sequence_driver.cpp
        src/automation.cpp
        src/serial_port.cpp
        src/udp_transport.cpp
    )
    add_executable(stewart-testseq-driver-tests
        tests/test_testseq_driver.cpp
        ${TSEQ_TEST_SUPPORT}
    )
    add_executable(stewart-testseq-app-tests
        tests/test_testseq_app.cpp
        src/test_sequence_app.cpp
        ${TSEQ_TEST_SUPPORT}
    )
    foreach(tseq_target stewart-testseq-driver-tests stewart-testseq-app-tests)
        target_include_directories(${tseq_target} PRIVATE
            src ${CONTROLLER_DIR}/include ${cjson_SOURCE_DIR})
        target_compile_definitions(${tseq_target} PRIVATE SIL_BUILD=1 _USE_MATH_DEFINES
            TSEQ_REPO_M6P="${CONTROLLER_DIR}/profiles/mini/laps123_moderate.m6p")
        target_link_libraries(${tseq_target} PRIVATE
            stewart_math cjson ws2_32 setupapi winmm avrt)
    endforeach()
    add_test(NAME testseq_driver COMMAND stewart-testseq-driver-tests)
    add_test(NAME testseq_app COMMAND stewart-testseq-app-tests)
    set_tests_properties(testseq_driver testseq_app PROPERTIES TIMEOUT 300
        ENVIRONMENT "STEWART_DOCUMENTATION_MODE=1")
endif()
