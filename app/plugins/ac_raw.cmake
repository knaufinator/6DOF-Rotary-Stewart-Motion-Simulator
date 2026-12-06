# Assetto Corsa raw shared-memory plugin (plugin_ac_raw.dll, "AC Raw SHM") and its unit test.
# Included from app/CMakeLists.txt and app/plugins/CMakeLists.txt (Windows only: AC shared memory).
#   <build>/<config>/plugin-dlls/plugin_ac_raw.dll   (shipped inside <build>/<config>/plugins/<game>.simgame: app/games/games.cmake)
#   <build>/<config>/test_ac_shm(.exe)        ctest: ac_shm_unit
if(WIN32)
    set(AC_RAW_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
    add_library(plugin_ac_raw MODULE
        ${AC_RAW_APP_DIR}/plugins/plugin_ac_raw.c
        ${AC_RAW_APP_DIR}/plugins/ac_shm.h)
    target_include_directories(plugin_ac_raw PRIVATE ${AC_RAW_APP_DIR}/src ${AC_RAW_APP_DIR}/plugins)
    set_target_properties(plugin_ac_raw PROPERTIES
        PREFIX ""
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls)
    target_compile_definitions(plugin_ac_raw PRIVATE _CRT_SECURE_NO_WARNINGS)

    add_executable(test_ac_shm ${AC_RAW_APP_DIR}/tests/test_ac_shm.c)
    target_include_directories(test_ac_shm PRIVATE ${AC_RAW_APP_DIR}/plugins)
    set_target_properties(test_ac_shm PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>)
    add_test(NAME ac_shm_unit COMMAND test_ac_shm)

    # The built DLL through its exports as the host calls them (process() at ~60 Hz, stream_read every ~1 ms on another
    # thread, get_stats) against ac_synth.py on a TEST shared-memory prefix (never the real AC pages), with injected stalls.
    # Covers the plugin stream export end to end (the earlier stream-host tests needed a UDP game plugin). Needs Python 3.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(NAME ac_plugin_stream COMMAND ${Python3_EXECUTABLE} ${AC_RAW_APP_DIR}/../tools/ac/test_ac_plugin.py
            --dll $<TARGET_FILE:plugin_ac_raw> --out ${CMAKE_BINARY_DIR}/ac_plugin_stream)
        set_tests_properties(ac_plugin_stream PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE)
    else()
        message(STATUS "Python 3 not found: ac_plugin_stream test not registered")
    endif()
endif()
