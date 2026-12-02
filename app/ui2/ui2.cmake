# stewart-app (UI2, round 1, docs/UI2_DESIGN.md): the new small native app. A pure client of stewart-engine: it holds no motion
# state, opens no board port and loads no plugin. Dear ImGui on Direct3D 11 with strictly on-demand redraw (Win32 message loop
# that sleeps until input, a change pushed by the engine, or an automation command arrives).
#   stewart-app.exe     the app (D3D11). --automation-port N opens the TEST-ONLY automation channel (127.0.0.1).
#   stewart-app-gl.exe  the same UI on GLFW + OpenGL 3 with the same on-demand loop: built only for the toolkit measurement.
set(UI2_DIR ${CMAKE_CURRENT_LIST_DIR})
set(UI2_COMMON ${UI2_DIR}/ui2_app.cpp ${UI2_DIR}/ui2_net.cpp ${UI2_DIR}/ui2_auto.cpp)

add_executable(stewart-app WIN32
    ${UI2_COMMON}
    ${UI2_DIR}/ui2_main_d3d.cpp
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp
)
target_include_directories(stewart-app PRIVATE ${UI2_DIR} ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends ${cjson_SOURCE_DIR})
target_link_libraries(stewart-app PRIVATE cjson d3d11 dxgi d3dcompiler windowscodecs ole32 ws2_32 shell32 user32 gdi32 dwmapi)
target_compile_definitions(stewart-app PRIVATE _CRT_SECURE_NO_WARNINGS UNICODE _UNICODE NOMINMAX UI2_D3D11=1)
set_target_properties(stewart-app PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")

add_executable(stewart-app-gl WIN32
    ${UI2_COMMON}
    ${UI2_DIR}/ui2_main_gl.cpp
)
target_include_directories(stewart-app-gl PRIVATE ${UI2_DIR} ${cjson_SOURCE_DIR})
target_link_libraries(stewart-app-gl PRIVATE imgui_lib cjson opengl32 ws2_32 shell32 user32 gdi32)
target_compile_definitions(stewart-app-gl PRIVATE _CRT_SECURE_NO_WARNINGS UNICODE _UNICODE NOMINMAX UI2_GL=1)
set_target_properties(stewart-app-gl PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")
