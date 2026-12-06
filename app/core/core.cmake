# stewart_core: the UI-free core of the desktop app (ENGINE M0, docs/ENGINE_ARCHITECTURE.md).
# No GLFW, no Dear ImGui, no OpenGL: the board link (R14Link, its wire and the simulated board), the plugin manager, the
# plugin input stream, the documentation-mode guard, the serial / UDP transports and the plugin stats. The game profiles,
# the tuning engine and the firmware's cue code stay in stewart_tune (linked PUBLIC); the shared math in stewart_math.
# Linked by the GUI app (stewart-platform), every existing test that used to list these sources, and stewart-engine.
# The sources are unchanged; only where they are compiled moved. Included from app/CMakeLists.txt after stewart_tune.
set(STEWART_CORE_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
add_library(stewart_core STATIC
    ${STEWART_CORE_APP_DIR}/src/r14_link.cpp
    ${STEWART_CORE_APP_DIR}/src/plugin_manager.cpp
    ${STEWART_CORE_APP_DIR}/src/game_catalog.cpp
    ${STEWART_CORE_APP_DIR}/src/game_loader.cpp
    ${STEWART_CORE_APP_DIR}/src/input_stream.cpp
    ${STEWART_CORE_APP_DIR}/src/automation.cpp
    ${STEWART_CORE_APP_DIR}/src/plugin_stats.cpp
    ${STEWART_CORE_APP_DIR}/src/serial_port.cpp
    ${STEWART_CORE_APP_DIR}/src/udp_transport.cpp
)
target_include_directories(stewart_core PUBLIC ${STEWART_CORE_APP_DIR}/src ${cjson_SOURCE_DIR})
target_link_libraries(stewart_core PUBLIC stewart_tune stewart_math cjson)
if(WIN32)
    target_link_libraries(stewart_core PUBLIC ws2_32 setupapi winmm)
endif()
if(NOT WIN32)
    find_package(Threads REQUIRED)
    target_link_libraries(stewart_core PUBLIC Threads::Threads)
endif()
