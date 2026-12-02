# Main component for Stewart Platform ESP-IDF project
#
# PCB version is auto-detected from the IDF target chip:
#   ESP32    → PCB_VERSION=1 (original DevKit + MCP23S17 SPI expander)
#   ESP32-S3 → PCB_VERSION=2 (new board, direct MCPWM GPIO + W5500 Ethernet)

# ── Source files (common to both PCB versions) ──
set(COMMON_SRCS
    "Application.cpp"
    "helpers.cpp"
    "WifiTransport.cpp"
    "BleTransport.cpp"
    "CobsTransport.cpp"
)

# ── PCB-version-specific sources and dependencies ──
# IK / AxisScaling / MotionCueing now come from the stewart-core component (submodule).
set(PRIV_REQS
    stewart-core
    driver esp_timer nvs_flash freertos
    esp_netif esp_event esp_wifi bt esp_driver_usb_serial_jtag
)

if(PROFILE_MINI)
    set(PCB_SRCS ${COMMON_SRCS} "MiniRuntime.cpp")
    set(PRIV_REQS stewart-core driver esp_timer nvs_flash freertos bt vfs)
    set(PCB_VERSION 0)
elseif(IDF_TARGET STREQUAL "esp32")
    # PCBv1: MCP23S17 SPI expander for step/dir, no W5500 Ethernet
    set(PCB_SRCS ${COMMON_SRCS} "StepDirRuntime.cpp" "MCP23S17.cpp")
    set(PCB_VERSION 1)
elseif(IDF_TARGET STREQUAL "esp32s3")
    # PCBv2: Direct GPIO MCPWM + W5500 SPI Ethernet
    set(PCB_SRCS ${COMMON_SRCS} "StepDirRuntime.cpp" "EthernetTransport.cpp" "LedStatus.cpp")
    list(APPEND PRIV_REQS esp_eth)
    set(PCB_VERSION 2)
    # R13_BENCH_ONE_AXIS: console-only axis-0 bench mode, M1_OUTPUT_TEST_PLAN.md step 12
    # (hardware/pcb/6dof2_r13/bringup/). Bench builds only: idf.py -DR13_BENCH_ONE_AXIS=ON build
    option(R13_BENCH_ONE_AXIS "R13 console-only one-axis bench mode (never a release image)" OFF)
    if(R13_BENCH_ONE_AXIS)
        if(DEFINED ENV{CI} OR "$ENV{GITHUB_REF}" MATCHES "^refs/tags/")
            message(FATAL_ERROR "R13_BENCH_ONE_AXIS is a bench-only option and must not be built for CI or a release")
        endif()
        list(APPEND PCB_SRCS "R13BenchAxis.cpp")
    endif()
    if(R13_BENCH_ONE_AXIS)
        set(R14_IO_DEFAULT OFF)
    else()
        set(R14_IO_DEFAULT ON)
    endif()
    option(R14_BOARD_IO "R14 MCP23017/INA226 diagnostics, with motion locked" ${R14_IO_DEFAULT})
    if(R14_BOARD_IO)
        if(R13_BENCH_ONE_AXIS)
            message(FATAL_ERROR "R14_BOARD_IO must be OFF on the R13 bench board")
        endif()
        list(APPEND PCB_SRCS "R14Hardware.cpp")
        option(R14_AXIS0_COMMISSION "USB-only bounded axis-0 commissioning; normal motion stays locked" OFF)
        if(R14_AXIS0_COMMISSION)
            if(DEFINED ENV{CI} OR "$ENV{GITHUB_REF}" MATCHES "^refs/tags/")
                message(FATAL_ERROR "Commissioning is not a release profile")
            endif()
            list(APPEND PCB_SRCS "R14Commission.cpp" "R14Probe.cpp" "R14LcdStream.cpp" "R14Burst.cpp" "R14StreamEngine.cpp" "R14CueBench.cpp")
        endif()
        list(APPEND PRIV_REQS esp_driver_i2c)
    endif()
else()
    message(FATAL_ERROR "Unsupported target '${IDF_TARGET}': only esp32 (PCBv1) and esp32s3 (PCBv2) are supported")
endif()

if(PROFILE_MINI)
    list(REMOVE_ITEM PCB_SRCS "WifiTransport.cpp")
    set(PROFILE_ASSETS "../profiles/mini/laps123_moderate.m6p")
endif()
# Build 31opt: the opt image needs none of the radio or network components (their sources compile to nothing
# without ENABLE_BLE / ENABLE_WIFI / ENABLE_ETHERNET).
if(R14_TEST_OPT)
    list(REMOVE_ITEM PRIV_REQS bt esp_wifi esp_netif esp_event esp_eth)
endif()
idf_component_register(
    SRCS ${PCB_SRCS}
    INCLUDE_DIRS 
        "."
        "../include"
    PRIV_REQUIRES ${PRIV_REQS}
    EMBED_FILES ${PROFILE_ASSETS}
)

# Physical fixture declarations are reported in the PC handshake. They do not
# override the hardwired E-stop, torque gates, or current motion qualification lock.
set(FIXTURE_HALL_MASK "63" CACHE STRING "Declared fitted Hall channels (0-63)")
set(FIXTURE_ESTOP_PRESENT "1" CACHE STRING "Declared fitted E-stop (0 or 1)")
if(NOT FIXTURE_HALL_MASK MATCHES "^(0|[1-9][0-9]?)$" OR FIXTURE_HALL_MASK GREATER 63)
    message(FATAL_ERROR "FIXTURE_HALL_MASK must be 0-63")
endif()
if(NOT FIXTURE_ESTOP_PRESENT MATCHES "^[01]$")
    message(FATAL_ERROR "FIXTURE_ESTOP_PRESENT must be 0 or 1")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    FIXTURE_HALL_MASK=${FIXTURE_HALL_MASK}
    FIXTURE_ESTOP_PRESENT=${FIXTURE_ESTOP_PRESENT})

if(R14_AXIS0_COMMISSION)
    if(NOT FIRMWARE_PROFILE STREQUAL "r14" OR NOT FIXTURE_HALL_MASK STREQUAL "0" OR NOT FIXTURE_ESTOP_PRESENT STREQUAL "1")
        message(FATAL_ERROR "Axis-0 commissioning requires r14, explicit Hall mask 0, E-stop present 1")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE R14_AXIS0_COMMISSION=1)
    # COM:BUILD? names the git commit of the image. Looked up at every build, not at configure
    # time: a build directory outlives a checkout.
    add_custom_target(r14_git_commit
        COMMAND ${CMAKE_COMMAND} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/r14_git_commit.h -DSRC=${CMAKE_CURRENT_SOURCE_DIR}
                -P ${CMAKE_CURRENT_SOURCE_DIR}/r14_git_commit.cmake
        BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/r14_git_commit.h)
    add_dependencies(${COMPONENT_LIB} r14_git_commit)
    target_include_directories(${COMPONENT_LIB} PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    # Panic path forces the STEP gates LOW first (StepDirRuntime.cpp).
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
    # Poll mode of the step engine (COM:ENGMODE 1): a flash operation needs the other core,
    # which the poll loop does not give up. Stop the engine first (StepDirRuntime.cpp).
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=spi_flash_disable_interrupts_caches_and_other_cpu")
    # Settings writes are refused while a stream has the LCD (design 4.7, R14StreamEngine.cpp):
    # every writing call of the store, of any caller in the image.
    foreach(r14_nvs_call nvs_set_i8 nvs_set_u8 nvs_set_i16 nvs_set_u16 nvs_set_i32 nvs_set_u32 nvs_set_i64 nvs_set_u64
            nvs_set_str nvs_set_blob nvs_erase_key nvs_erase_all nvs_commit nvs_open)
        target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=${r14_nvs_call}")
    endforeach()
endif()

# Enable C++11 support for all source files
set_source_files_properties(${PCB_SRCS}
    PROPERTIES COMPILE_FLAGS "-std=gnu++11"
)

# Performance optimization flags
target_compile_options(${COMPONENT_LIB} PRIVATE 
    -O2                    # Optimization level 2
    -ffast-math           # Fast floating point math
    -fno-exceptions       # Disable C++ exceptions (saves space)
    -fno-rtti             # Disable RTTI (saves space)
)

# ── Compile definitions ──
# PCB_VERSION: 1 = original ESP32 DevKit, 2 = ESP32-S3 new board
# ENABLE_ETHERNET: only on PCBv2 (W5500 SPI wired on that board)
#
# STEP_DRIVER backend (PCBv2 only) — change this line to switch:
#   STEP_DRIVER_SSE           = SimpleStepEngine        (1 GPTimer ISR, 125 kHz/motor, needs GPTIMER_ISR_IRAM_SAFE=y)
#   STEP_DRIVER_MCPWM_ISR     = McpwmStepEngine          (1 MCPWM TEZ ISR, 125 kHz/motor, IRAM auto)
#   STEP_DRIVER_SHARED_MCPWM  = SharedMcpwmStepEngine   (1 direct TEP ISR + hw generator pulses gated by gen_force, 250 kHz/motor — recommended, bench-verified 2026-10-20)
#   STEP_DRIVER_MCPWM         = MCPWMMotorControl        (per-motor MCPWM+PCNT+RMT, 250 kHz/motor, complex)
set(STEP_DRIVER_BACKEND "STEP_DRIVER_SHARED_MCPWM")

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    FIRMWARE_PROFILE_MINI=${PROFILE_MINI}
    FIRMWARE_PROFILE_NAME="${FIRMWARE_PROFILE}"
    PCB_VERSION=${PCB_VERSION}
    ENABLE_DEBUG_UART=1
)
# Build 31opt (owner msg 96): R14_TEST_OPT (top-level CMakeLists.txt, sdkconfig.defaults.r14opt, CONFIG_BT_ENABLED=n)
# leaves the BLE GATT server out of the commissioning test image; every other image keeps it.
if(NOT R14_TEST_OPT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ENABLE_BLE=1)
endif()
# Build 31: R14_TEST_NET_OFF (set ON by the top-level CMakeLists.txt for the R14 commissioning image,
# owner msg 89): no WiFi and no Ethernet code (the console over USB is the only link of that image).
if(R14_AXIS0_COMMISSION AND R14_TEST_NET_OFF)
    set(R14_NET_OFF ON)
    message(STATUS "R14_TEST_NET_OFF=ON: WiFi and Ethernet left out of this commissioning test image")
else()
    set(R14_NET_OFF OFF)
endif()
if(NOT PROFILE_MINI AND NOT R14_NET_OFF)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ENABLE_WIFI=1)
endif()
if(R14_NET_OFF)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE R14_NET_OFF=1)
endif()
if(R14_TEST_OPT)
    if(NOT R14_NET_OFF)
        message(FATAL_ERROR "R14_TEST_OPT needs R14_TEST_NET_OFF=ON (the commissioning test image)")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE R14_TEST_OPT=1)
    message(STATUS "R14_TEST_OPT=ON: BLE off, flash DIO 80 MHz (QIO out), CPU 240 MHz pinned (owner msg 96)")
endif()
if(PCB_VERSION EQUAL 2)
    # R14 integration is intentionally locked until the installed Hall, local
    # enable and drive-alarm IO adapter is electrically qualified. Existing
    # PCBv2/R13 bench firmware can opt out explicitly at configure time.
    option(R14_FAIL_CLOSED "Keep ESP32-S3 STEP outputs disarmed for R14 bringup" ON)
    if(R14_BOARD_IO)
        if(NOT R14_FAIL_CLOSED)
            message(FATAL_ERROR "R14_BOARD_IO currently requires R14_FAIL_CLOSED=ON; physical motion qualification is open")
        endif()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE R14_BOARD_IO=1)
    endif()
    if(NOT R14_NET_OFF)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE ENABLE_ETHERNET=1)
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        ${STEP_DRIVER_BACKEND}=1
    )
    if(R14_FAIL_CLOSED)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE R14_FAIL_CLOSED=1)
    endif()
    if(R13_BENCH_ONE_AXIS)
        if(NOT R14_FAIL_CLOSED)
            message(FATAL_ERROR "R13_BENCH_ONE_AXIS requires R14_FAIL_CLOSED=ON (the six-axis gate must stay closed)")
        endif()
        execute_process(COMMAND git rev-parse --short=12 HEAD
                        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                        OUTPUT_VARIABLE R13_BENCH_SHA OUTPUT_STRIP_TRAILING_WHITESPACE
                        ERROR_QUIET)
        execute_process(COMMAND git status --porcelain --untracked-files=no
                        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                        OUTPUT_VARIABLE R13_BENCH_DIRTY OUTPUT_STRIP_TRAILING_WHITESPACE
                        ERROR_QUIET)
        if(NOT R13_BENCH_SHA)
            set(R13_BENCH_SHA "unknown")
        endif()
        if(R13_BENCH_DIRTY)
            set(R13_BENCH_SHA "${R13_BENCH_SHA}-dirty")
        endif()
        message(STATUS "R13_BENCH_ONE_AXIS=ON (R14_FAIL_CLOSED=ON), firmware ${R13_BENCH_SHA}")
        target_compile_definitions(${COMPONENT_LIB} PRIVATE
            R13_BENCH_ONE_AXIS=1
            FW_GIT_SHA="${R13_BENCH_SHA}"
        )
    endif()
endif()

# Optional overrides of the shared-engine timing (idf.py -DSMSE_...=...). The header defaults
# match the verified bench values: PULSE_US=2 PERIOD_US_DEFAULT=4 PULSE_START=1 FORCE_UPMETHOD=1
# TEP_BOUNDARY_CYC=955 BAND_BEFORE_CYC=192 BAND_AFTER_CYC=64 LOCK_TICKS=1024 FRESH_GAP_CYC=200.
# CMake caches -D values per build dir.
foreach(v SMSE_PULSE_US SMSE_PERIOD_US_DEFAULT SMSE_PULSE_START SMSE_FORCE_UPMETHOD
          SMSE_TEP_BOUNDARY_CYC SMSE_BAND_BEFORE_CYC SMSE_BAND_AFTER_CYC SMSE_LOCK_TICKS
          SMSE_FRESH_GAP_CYC)
    if(DEFINED ${v})
        target_compile_definitions(${COMPONENT_LIB} PRIVATE ${v}=${${v}})
    endif()
endforeach()
