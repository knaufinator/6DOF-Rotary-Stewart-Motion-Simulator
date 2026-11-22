# ESP-IDF CMakeLists.txt for Stewart Platform Controller
# For native ESP-IDF build (not Arduino)
#
# Unified firmware: choose FIRMWARE_PROFILE=mini|r14|r13-bench|legacy.
# Each profile fixes its chip, I/O and safety configuration.
cmake_minimum_required(VERSION 3.16)
include(cmake/FirmwareProfile.cmake)
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig" CACHE FILEPATH "Per-build hardware configuration")
if(PROFILE_MINI)
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/profiles/mini/sdkconfig.defaults")
endif()
# Build 31 (owner msgs 89/90): the commissioning test image has WiFi and Ethernet off. The defaults of
# every build plus sdkconfig.defaults.r14test (W5500 SPI Ethernet off, WiFi IRAM options off); WiFi
# itself is a hidden SoC option in ESP-IDF 5.5, so main/CMakeLists.txt leaves its code out
# (no ENABLE_WIFI / ENABLE_ETHERNET). -DR14_TEST_NET_OFF=OFF builds it as build 30 did.
if(R14_AXIS0_COMMISSION AND NOT PROFILE_MINI AND NOT DEFINED R14_TEST_NET_OFF)
    set(R14_TEST_NET_OFF ON CACHE BOOL "R14 commissioning test image: WiFi and Ethernet off (owner msg 89)")
endif()
if(R14_AXIS0_COMMISSION AND R14_TEST_NET_OFF AND NOT PROFILE_MINI)
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults;${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.r14test")
endif()
# Build 31opt (owner msg 96, "an optimization pass on the ESP ... 240 megahertz"): -DR14_TEST_OPT=ON adds
# sdkconfig.defaults.r14opt after r14test: Bluetooth off (the BLE stack is unused at the bench), flash DIO 80 MHz kept (QIO out, OPT.md 5),
# CPU pinned at 240 MHz with power management off, IDF log strings above INFO compiled out, no certificate bundle.
# Only on top of the commissioning test image with the network off; off by default (build 31 unchanged).
option(R14_TEST_OPT "R14 commissioning test image, optimisation pass (owner msg 96): BLE off, flash DIO kept, 240 MHz pinned" OFF)
if(R14_TEST_OPT)
    if(PROFILE_MINI OR NOT R14_AXIS0_COMMISSION OR NOT R14_TEST_NET_OFF)
        message(FATAL_ERROR "R14_TEST_OPT needs the R14 commissioning test image with R14_TEST_NET_OFF=ON")
    endif()
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.r14opt")
endif()

# Both ESP32 and ESP32-S3 are supported targets
set(SUPPORTED_TARGETS esp32 esp32s3)

# Shared IK / AxisScaling / MotionCueing come from the stewart-core submodule at the
# controller root (single source of truth = atan2f), consumed as an extra component.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/stewart-core")

# Include ESP-IDF build system
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_CURRENT_LIST_DIR}/profiles/dependencies.${PROFILE_TARGET}.lock")

# Define the project
project(stewart_platform)
