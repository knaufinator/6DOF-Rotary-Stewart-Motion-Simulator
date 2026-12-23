# Standalone build of the game plugins and their tests: Assetto Corsa raw shared memory (ac_raw.cmake) and
# iRacing telemetry (iracing.cmake). No GLFW / ImGui download, no app. From the repo root:
#
#   cmake -S app/plugins -B app/build/ac-plugin
#   cmake --build app/build/ac-plugin --config Release
#   ctest --test-dir app/build/ac-plugin -C Release --output-on-failure
#
# The other plugins in this folder are still built by build_plugin.bat.
cmake_minimum_required(VERSION 3.20)
project(stewart-plugin-ac-raw LANGUAGES C)
enable_testing()
include(${CMAKE_CURRENT_SOURCE_DIR}/ac_raw.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/iracing.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cobra27.cmake)
