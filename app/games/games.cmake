# Game plugin packages (docs/GAME_PLUGIN_FORMAT.md, docs/ADDING_A_GAME.md): every shipped game and input plugin as ONE
# .simgame file in <build>/<config>/plugins, made from app/games/<key>/ (game.json, profile.json, ...) and its plugin DLL by
# tools/games/pack_game.py. The DLLs themselves are built into <build>/<config>/plugin-dlls (not a folder the engine scans).
# Included from app/CMakeLists.txt after the AC / iRacing plugin targets (plugins/ac_raw.cmake, plugins/iracing.cmake).
if(WIN32)
    set(GAMES_SRC_DIR ${CMAKE_CURRENT_LIST_DIR})
    set(GAMES_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
    set(GAME_PLUGIN_DLL_DIR ${CMAKE_BINARY_DIR}/$<CONFIG>/plugin-dlls)
    set(GAME_PACKAGE_DIR ${CMAKE_BINARY_DIR}/$<CONFIG>/plugins)
    # The input plugins that shipped as prebuilt DLLs in app/plugins (build_plugin.bat), now built from their sources.
    foreach(p simtools_udp sine_demo manual_sliders test_signal)
        add_library(plugin_${p} MODULE ${GAMES_APP_DIR}/plugins/plugin_${p}.c)
        target_include_directories(plugin_${p} PRIVATE ${GAMES_APP_DIR}/src ${GAMES_APP_DIR}/plugins)
        set_target_properties(plugin_${p} PROPERTIES PREFIX "" LIBRARY_OUTPUT_DIRECTORY ${GAME_PLUGIN_DLL_DIR} RUNTIME_OUTPUT_DIRECTORY ${GAME_PLUGIN_DLL_DIR})
        target_compile_definitions(plugin_${p} PRIVATE _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES)
    endforeach()
    target_link_libraries(plugin_simtools_udp PRIVATE ws2_32)

    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        set(GAME_PACKAGES assetto_corsa:plugin_ac_raw iracing:plugin_iracing cobra27:plugin_cobra27 simtools_udp:plugin_simtools_udp
                          sine_demo:plugin_sine_demo manual_sliders:plugin_manual_sliders test_signal:plugin_test_signal)
        set(_cmds)
        set(_deps)
        foreach(entry ${GAME_PACKAGES})
            string(REPLACE ":" ";" kv ${entry})
            list(GET kv 0 key)
            list(GET kv 1 tgt)
            list(APPEND _cmds COMMAND ${Python3_EXECUTABLE} -I ${GAMES_APP_DIR}/../tools/games/pack_game.py ${GAMES_SRC_DIR}/${key}
                              --dll $<TARGET_FILE:${tgt}> --out ${GAME_PACKAGE_DIR}/${key}.simgame)
            list(APPEND _deps ${tgt})
        endforeach()
        add_custom_target(game_packages ALL
            COMMAND ${CMAKE_COMMAND} -E make_directory ${GAME_PACKAGE_DIR}
            # the loose DLLs earlier builds put here: a package brings each of them now
            COMMAND ${CMAKE_COMMAND} -E rm -f ${GAME_PACKAGE_DIR}/plugin_ac_raw.dll ${GAME_PACKAGE_DIR}/plugin_iracing.dll
            ${_cmds}
            COMMENT "Packing the shipped game plugins (*.simgame)"
            VERBATIM)
        add_dependencies(game_packages ${_deps})
    else()
        message(WARNING "Python 3 not found: no game plugin packages are made (the engine then finds no games)")
    endif()
endif()
