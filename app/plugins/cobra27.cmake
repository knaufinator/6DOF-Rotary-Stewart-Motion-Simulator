# Cobra 27 simulator plugin (plugin_cobra27.dll, "Cobra 27") and its test. Included from app/CMakeLists.txt and
# app/plugins/CMakeLists.txt (Windows only: shared memory).
if(WIN32)
    set(COBRA_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
    add_library(plugin_cobra27 MODULE ${COBRA_APP_DIR}/plugins/plugin_cobra27.c)
    target_include_directories(plugin_cobra27 PRIVATE ${COBRA_APP_DIR}/src ${COBRA_APP_DIR}/plugins)
    set_target_properties(plugin_cobra27 PROPERTIES
        PREFIX ""
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls)
    target_compile_definitions(plugin_cobra27 PRIVATE _CRT_SECURE_NO_WARNINGS)

    # The built DLL through its exports, fed by a synthetic page under a TEST name (never the game's own page).
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(NAME cobra27_plugin COMMAND ${Python3_EXECUTABLE} ${COBRA_APP_DIR}/../tools/cobra/test_cobra_plugin.py --dll $<TARGET_FILE:plugin_cobra27>)
        set_tests_properties(cobra27_plugin PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
    endif()
endif()
