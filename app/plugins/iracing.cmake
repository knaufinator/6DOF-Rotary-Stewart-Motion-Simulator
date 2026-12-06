# iRacing telemetry plugin (plugin_iracing.dll, "iRacing SHM") and its tests.
# Included from app/CMakeLists.txt and app/plugins/CMakeLists.txt (Windows only: iRacing memory map). docs/IRACING.md.
#   <build>/<config>/plugin-dlls/plugin_iracing.dll   (shipped inside <build>/<config>/plugins/<game>.simgame: app/games/games.cmake)
#   <build>/<config>/test_iracing(.exe)      ctest: iracing_plugin_fake   (fake iRacing map + event in the test process)
# Optional real-data tests: configure with -DIRACING_SAMPLE_DIR=<dir> holding live_test_file.ibt (a dump of the real
# live map) and/or valid_test_file.ibt (a real disk file), both from github.com/teamjorge/ibt .testing (Apache-2.0),
# NOT kept in this repository.
if(WIN32)
    set(IR_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
    add_library(plugin_iracing MODULE
        ${IR_APP_DIR}/plugins/plugin_iracing.c
        ${IR_APP_DIR}/plugins/ir_shm.h)
    target_include_directories(plugin_iracing PRIVATE ${IR_APP_DIR}/src ${IR_APP_DIR}/plugins)
    set_target_properties(plugin_iracing PROPERTIES
        PREFIX ""
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls)
    target_compile_definitions(plugin_iracing PRIVATE _CRT_SECURE_NO_WARNINGS)

    add_executable(test_iracing ${IR_APP_DIR}/tests/test_iracing.c)
    target_include_directories(test_iracing PRIVATE ${IR_APP_DIR}/src ${IR_APP_DIR}/plugins)
    target_compile_definitions(test_iracing PRIVATE _CRT_SECURE_NO_WARNINGS)
    set_target_properties(test_iracing PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>)
    add_dependencies(test_iracing plugin_iracing)
    add_test(NAME iracing_plugin_fake COMMAND test_iracing $<TARGET_FILE:plugin_iracing>)
    # 77 = a real iRacing map exists on this PC: the test does not touch it.
    set_tests_properties(iracing_plugin_fake PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)

    if(IRACING_SAMPLE_DIR AND EXISTS ${IRACING_SAMPLE_DIR}/live_test_file.ibt AND EXISTS ${IRACING_SAMPLE_DIR}/valid_test_file.ibt)
        add_test(NAME iracing_plugin_real_samples COMMAND test_iracing $<TARGET_FILE:plugin_iracing>
            --live-dump ${IRACING_SAMPLE_DIR}/live_test_file.ibt --ibt ${IRACING_SAMPLE_DIR}/valid_test_file.ibt)
        set_tests_properties(iracing_plugin_real_samples PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
    endif()

    # tools/iracing: the .ibt reader/writer and the axis-sign check on a synthetic drive with known signs (Python 3,
    # no numpy). With IRACING_SAMPLE_DIR also on the real disk file.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        set(IR_TOOL_ARGS --out ${CMAKE_BINARY_DIR}/iracing_tools)
        if(IRACING_SAMPLE_DIR AND EXISTS ${IRACING_SAMPLE_DIR}/valid_test_file.ibt)
            list(APPEND IR_TOOL_ARGS --real ${IRACING_SAMPLE_DIR}/valid_test_file.ibt)
        endif()
        add_test(NAME iracing_ibt_tools COMMAND ${Python3_EXECUTABLE} ${IR_APP_DIR}/../tools/iracing/test_ibt_tools.py ${IR_TOOL_ARGS})
        set_tests_properties(iracing_ibt_tools PROPERTIES TIMEOUT 120)
    else()
        message(STATUS "Python 3 not found: iracing_ibt_tools test not registered")
    endif()
endif()
