/*
 * stewart-app-gl.exe (UI2, MEASUREMENT ONLY): the same screens as stewart-app.exe on today's path (GLFW + OpenGL 3, the old
 * app's toolkit), with the same strictly on-demand loop: glfwWaitEventsTimeout until input or a wake (glfwPostEmptyEvent from
 * the network threads), then as few frames as needed. No automation channel.
 *   stewart-app-gl.exe [--engine-port N] [--engine-home DIR] [--size WxH] [--start-page drive|feel|rig|games|settings|live]
 */
#include "ui2_app.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shlobj.h>
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <string>

namespace {
std::atomic<int> g_need{2};
void wake() { glfwPostEmptyEvent(); }
std::string local_appdata() { wchar_t* p = nullptr; std::string s; if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &p))) { char b[1024]; WideCharToMultiByte(CP_UTF8, 0, p, -1, b, sizeof(b), nullptr, nullptr); s = b; } CoTaskMemFree(p); return s; }
}  // namespace

int main(int argc, char** argv) {
    ui2::AppOptions o;
    int w = 1100, h = 780;
    std::string home;
    { const char* e = getenv("STEWART_ENGINE_HOME"); if (e && *e) home = e; }
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
        if (a == "--engine-port") o.engine_port = atoi(next().c_str());
        else if (a == "--engine-home") home = next();
        else if (a == "--start-page") o.start_page = next();
        else if (a == "--size") { const std::string s = next(); sscanf(s.c_str(), "%dx%d", &w, &h); }
    }
    if (o.engine_port == 8770) return 2;
    if (home.empty()) home = local_appdata() + "\\stewart-engine";
    o.token_file = home + "\\token";
    o.version = "ui2-r1-gl";
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3); glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    GLFWwindow* win = glfwCreateWindow(w, h, "6DOF Rig (GL measurement build)", nullptr, nullptr);
    if (!win) return 1;
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().ConfigInputTextCursorBlink = false;
    ui2::App app;
    app.setupStyle(1.0f);
    ImGui_ImplGlfw_InitForOpenGL(win, true);
    ImGui_ImplOpenGL3_Init("#version 130");
    app.init(o, wake);
    while (!glfwWindowShouldClose(win)) {
        if (g_need.load() <= 0) {
            const double t = app.nextTimer();
            if (t >= 1e8) glfwWaitEvents(); else glfwWaitEventsTimeout(t);
            g_need = std::max(g_need.load(), 0);
        } else glfwPollEvents();
        if (app.poll()) g_need = std::max(g_need.load(), 1);
        if (GImGui->InputEventsQueue.Size > 0) g_need = std::max(g_need.load(), 3);   // any input queued by the GLFW callbacks
        if (glfwGetWindowAttrib(win, GLFW_ICONIFIED)) { g_need = 0; continue; }
        if (g_need.load() <= 0) continue;
        --g_need;
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        app.frame();
        ImGui::Render();
        int fw, fh; glfwGetFramebufferSize(win, &fw, &fh);
        glViewport(0, 0, fw, fh);
        glClearColor(0.086f, 0.094f, 0.110f, 1.f); glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }
    app.shutdown();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
