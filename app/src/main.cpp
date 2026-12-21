/*
 * Stewart Platform Controller — Native C++ Application
 * GLFW + Dear ImGui + OpenGL 3.3
 *
 * Single executable, single render loop, no server, no browser.
 */
#include <cstdio>
#include <cstdlib>
#include <cmath>

// ImGui + backends (uses ImGui's built-in GL loader)
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

// ImGui's built-in GL function loader (provides glViewport, glClear, etc.)
#include "imgui_impl_opengl3_loader.h"

// GLFW (include after imgui to avoid GL header conflicts)
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif

// Application
#include "app.h"
#ifdef COBRA_MONITOR
#include "cobra_monitor.h"
#endif
#include "test_harness_panel.h"
#include "ui_panels.h"
#include "control_server.h"
#include "automation.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
#include <vector>
#include <cstring>

// ── Globals for modal-loop rendering ────────────────────────────────
static GLFWwindow* g_window = nullptr;
static int         g_frame_counter = 0;
static double      g_fps_timer = 0.0;

bool SetAppWindowSize(int width, int height) {
    if (!g_window || width < 640 || width > 4096 || height < 480 || height > 2160)
        return false;
    glfwRestoreWindow(g_window);
    glfwSetWindowSize(g_window, width, height);
    return true;
}

void GetAppWindowSize(int* width, int* height) {
    int w = 0, h = 0;
    if (g_window) glfwGetWindowSize(g_window, &w, &h);
    if (width) *width = w;
    if (height) *height = h;
}

static int windowDimension(const char* name, int fallback, int low, int high) {
    const char* text = std::getenv(name);
    if (!text || !text[0]) return fallback;
    char* end = nullptr;
    long value = std::strtol(text, &end, 10);
    return end && !*end && value >= low && value <= high ? (int)value : fallback;
}

// ── Framebuffer → PNG (called on render thread by the control server) ─
#ifndef GL_RGB
#define GL_RGB 0x1907
#endif
#ifndef GL_UNSIGNED_BYTE
#define GL_UNSIGNED_BYTE 0x1401
#endif
#ifndef GL_PACK_ALIGNMENT
#define GL_PACK_ALIGNMENT 0x0D05
#endif

bool CaptureWindowPNG(const char* path, int* out_w, int* out_h) {
    if (!g_window) return false;
    int w = 0, h = 0;
    glfwGetFramebufferSize(g_window, &w, &h);
    if (w <= 0 || h <= 0) return false;
    std::vector<unsigned char> px((size_t)w * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    // Default read buffer of a double-buffered default FBO is GL_BACK, which
    // holds the just-rendered frame (drain() runs after RenderDrawData).
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    // GL origin is bottom-left; flip rows so PNG is top-down.
    std::vector<unsigned char> flip((size_t)w * h * 3);
    int stride = w * 3;
    for (int y = 0; y < h; y++)
        memcpy(&flip[(size_t)(h - 1 - y) * stride], &px[(size_t)y * stride], stride);
    int ok = stbi_write_png(path, w, h, 3, flip.data(), stride);
    if (out_w) *out_w = w;
    if (out_h) *out_h = h;
    return ok != 0;
}

// Full update + render frame (called from main loop AND modal-loop timer)
static void doFrame() {
    double now = glfwGetTime();
    g_app.frame_time = now;
    g_app.frame_count++;

    g_frame_counter++;
    if (now - g_fps_timer >= 1.0) {
        g_app.fps = g_frame_counter / (now - g_fps_timer);
        g_frame_counter = 0;
        g_fps_timer = now;
    }

    g_app.update();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    PreFrameUI();        // apply pending workspace ini BEFORE NewFrame
    ImGui::NewFrame();
    DrawUI();
    ImGui::Render();

    int display_w, display_h;
    glfwGetFramebufferSize(g_window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.06f, 0.06f, 0.08f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    // Execute any queued control-API commands on the render thread. Runs after
    // RenderDrawData so `screenshot` captures the current frame's back buffer.
    if (g_ctrl.running()) g_ctrl.drain();

    ImGuiIO& io = ImGui::GetIO();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        GLFWwindow* backup = glfwGetCurrentContext();
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
        glfwMakeContextCurrent(backup);
    }

    glfwSwapBuffers(g_window);
}

// ── Win32: keep rendering during window move/resize modal loops ─────
#ifdef _WIN32
#define MODAL_TIMER_ID 1
#define MODAL_TIMER_MS 16   // ~60fps
static WNDPROC g_original_wndproc = nullptr;

static LRESULT CALLBACK modalLoopWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_ENTERSIZEMOVE:
            SetTimer(hwnd, MODAL_TIMER_ID, MODAL_TIMER_MS, nullptr);
            break;
        case WM_EXITSIZEMOVE:
            KillTimer(hwnd, MODAL_TIMER_ID);
            break;
        case WM_TIMER:
            if (wParam == MODAL_TIMER_ID) {
                doFrame();
                return 0;
            }
            break;
    }
    return CallWindowProcW(g_original_wndproc, hwnd, msg, wParam, lParam);
}
#endif

static void glfw_error_callback(int error, const char* description) {
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

#ifdef COBRA_SIL_FIXTURE
extern "C" int stewart_plugin_init(float);
extern "C" void stewart_plugin_shutdown();
#endif
int main(int, char**) {
    // ── GLFW Init ───────────────────────────────────────────────────
    glfwSetErrorCallback(glfw_error_callback);
    if (!glfwInit()) {
        fprintf(stderr, "Failed to initialize GLFW\n");
        return 1;
    }

    // OpenGL 3.3 core profile
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    const bool documentation = IsDocumentationMode();
#ifdef COBRA_SIL_FIXTURE
    if (!documentation) return 3;
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
#elif defined(COBRA_MONITOR)
    const char* hidden=std::getenv("STEWART_DOCS_HIDDEN");
    if (documentation && hidden && !std::strcmp(hidden,"1")) {
        glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
        glfwWindowHint(GLFW_FOCUSED,GLFW_FALSE);
    }
#endif
    int initial_width = windowDimension("STEWART_WINDOW_WIDTH", documentation ? 1920 : 1600, 640, 4096);
    int initial_height = windowDimension("STEWART_WINDOW_HEIGHT", documentation ? 1080 : 900, 480, 2160);
    GLFWwindow* window = glfwCreateWindow(initial_width, initial_height,
        documentation ? "Stewart Platform Controller - Documentation (hardware disabled)"
                      : "Stewart Platform Controller", nullptr, nullptr);
    if (!window) {
        fprintf(stderr, "Failed to create GLFW window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);  // vsync

    // ── ImGui Init ──────────────────────────────────────────────────
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    if (!documentation) io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
    // Captures include the complete docked UI; documentation mode neither loads
    // nor overwrites a user's persistent ImGui layout.
    io.IniFilename = documentation ? nullptr : "stewart_imgui.ini";

    // ── Modern Fluent-Inspired Dark Theme ────────────────────────────
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();

    // Load system font (Segoe UI on Windows) for modern look
    {
        const char* font_paths[] = {
            "C:\\Windows\\Fonts\\segoeui.ttf",
            "C:\\Windows\\Fonts\\SegoeUI.ttf",
        };
        bool font_loaded = false;
        for (auto path : font_paths) {
            FILE* f = fopen(path, "rb");
            if (f) {
                fclose(f);
                io.Fonts->AddFontFromFileTTF(path, 19.0f);
                font_loaded = true;
                break;
            }
        }
        if (!font_loaded) {
            // Fallback: use default font at a reasonable size
            ImFontConfig cfg;
            cfg.SizePixels = 19.0f;
            io.Fonts->AddFontDefault(&cfg);
        }
    }

    // Geometry: generous rounding, modern spacing
    style.WindowRounding    = 8.0f;
    style.ChildRounding     = 6.0f;
    style.FrameRounding     = 6.0f;
    style.PopupRounding     = 6.0f;
    style.ScrollbarRounding = 8.0f;
    style.GrabRounding      = 4.0f;
    style.TabRounding       = 6.0f;

    style.WindowPadding     = ImVec2(12, 12);
    style.FramePadding      = ImVec2(8, 5);
    style.ItemSpacing       = ImVec2(8, 6);
    style.ItemInnerSpacing  = ImVec2(6, 4);
    style.IndentSpacing     = 20.0f;
    style.ScrollbarSize     = 12.0f;
    style.GrabMinSize       = 8.0f;

    style.WindowBorderSize  = 1.0f;
    style.ChildBorderSize   = 1.0f;
    style.FrameBorderSize   = 0.0f;
    style.PopupBorderSize   = 1.0f;
    style.TabBorderSize     = 0.0f;
    style.TabBarBorderSize  = 1.0f;

    style.WindowTitleAlign  = ImVec2(0.0f, 0.5f);
    style.SeparatorTextAlign = ImVec2(0.0f, 0.5f);

    // Color palette: Fluent dark with teal accent
    ImVec4* c = style.Colors;
    // Accent: teal (#0ea5e9 → 0.05, 0.65, 0.91)
    const ImVec4 accent     = ImVec4(0.05f, 0.65f, 0.91f, 1.00f);
    const ImVec4 accentDim  = ImVec4(0.04f, 0.45f, 0.68f, 1.00f);
    const ImVec4 accentHov  = ImVec4(0.10f, 0.72f, 0.96f, 1.00f);

    // Backgrounds
    c[ImGuiCol_WindowBg]            = ImVec4(0.07f, 0.07f, 0.09f, 1.00f);
    c[ImGuiCol_ChildBg]             = ImVec4(0.08f, 0.08f, 0.10f, 1.00f);
    c[ImGuiCol_PopupBg]             = ImVec4(0.10f, 0.10f, 0.13f, 0.98f);
    c[ImGuiCol_MenuBarBg]           = ImVec4(0.09f, 0.09f, 0.11f, 1.00f);

    // Borders
    c[ImGuiCol_Border]              = ImVec4(0.18f, 0.18f, 0.22f, 0.60f);
    c[ImGuiCol_BorderShadow]        = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);

    // Title bar
    c[ImGuiCol_TitleBg]             = ImVec4(0.07f, 0.07f, 0.09f, 1.00f);
    c[ImGuiCol_TitleBgActive]       = ImVec4(0.10f, 0.10f, 0.13f, 1.00f);
    c[ImGuiCol_TitleBgCollapsed]    = ImVec4(0.07f, 0.07f, 0.09f, 0.80f);

    // Frames (input boxes, combo boxes)
    c[ImGuiCol_FrameBg]             = ImVec4(0.12f, 0.12f, 0.15f, 1.00f);
    c[ImGuiCol_FrameBgHovered]      = ImVec4(0.16f, 0.16f, 0.20f, 1.00f);
    c[ImGuiCol_FrameBgActive]       = ImVec4(0.20f, 0.20f, 0.25f, 1.00f);

    // Tabs
    c[ImGuiCol_Tab]                 = ImVec4(0.10f, 0.10f, 0.13f, 1.00f);
    c[ImGuiCol_TabHovered]          = ImVec4(accentDim.x, accentDim.y, accentDim.z, 0.40f);
    c[ImGuiCol_TabSelected]         = ImVec4(0.14f, 0.14f, 0.18f, 1.00f);
    c[ImGuiCol_TabSelectedOverline] = accent;
    c[ImGuiCol_TabDimmed]           = ImVec4(0.08f, 0.08f, 0.10f, 1.00f);
    c[ImGuiCol_TabDimmedSelected]   = ImVec4(0.12f, 0.12f, 0.15f, 1.00f);

    // Buttons
    c[ImGuiCol_Button]              = ImVec4(0.14f, 0.14f, 0.18f, 1.00f);
    c[ImGuiCol_ButtonHovered]       = ImVec4(accentDim.x, accentDim.y, accentDim.z, 0.60f);
    c[ImGuiCol_ButtonActive]        = accent;

    // Headers (collapsing headers, selectable)
    c[ImGuiCol_Header]              = ImVec4(0.14f, 0.14f, 0.18f, 1.00f);
    c[ImGuiCol_HeaderHovered]       = ImVec4(accentDim.x, accentDim.y, accentDim.z, 0.40f);
    c[ImGuiCol_HeaderActive]        = ImVec4(accentDim.x, accentDim.y, accentDim.z, 0.60f);

    // Separators
    c[ImGuiCol_Separator]           = ImVec4(0.18f, 0.18f, 0.22f, 0.50f);
    c[ImGuiCol_SeparatorHovered]    = accentDim;
    c[ImGuiCol_SeparatorActive]     = accent;

    // Resize grip
    c[ImGuiCol_ResizeGrip]          = ImVec4(0.18f, 0.18f, 0.22f, 0.25f);
    c[ImGuiCol_ResizeGripHovered]   = accentDim;
    c[ImGuiCol_ResizeGripActive]    = accent;

    // Scrollbar
    c[ImGuiCol_ScrollbarBg]         = ImVec4(0.07f, 0.07f, 0.09f, 0.50f);
    c[ImGuiCol_ScrollbarGrab]       = ImVec4(0.22f, 0.22f, 0.26f, 1.00f);
    c[ImGuiCol_ScrollbarGrabHovered]= ImVec4(0.30f, 0.30f, 0.35f, 1.00f);
    c[ImGuiCol_ScrollbarGrabActive] = ImVec4(0.38f, 0.38f, 0.44f, 1.00f);

    // Slider
    c[ImGuiCol_SliderGrab]          = accentDim;
    c[ImGuiCol_SliderGrabActive]    = accent;

    // Checkbox / radio
    c[ImGuiCol_CheckMark]           = accent;

    // Docking
    c[ImGuiCol_DockingPreview]      = ImVec4(accent.x, accent.y, accent.z, 0.30f);
    c[ImGuiCol_DockingEmptyBg]      = ImVec4(0.05f, 0.05f, 0.07f, 1.00f);

    // Text
    c[ImGuiCol_Text]                = ImVec4(0.92f, 0.93f, 0.95f, 1.00f);
    c[ImGuiCol_TextDisabled]        = ImVec4(0.45f, 0.45f, 0.50f, 1.00f);

    // Table
    c[ImGuiCol_TableHeaderBg]       = ImVec4(0.10f, 0.10f, 0.13f, 1.00f);
    c[ImGuiCol_TableBorderStrong]   = ImVec4(0.18f, 0.18f, 0.22f, 0.60f);
    c[ImGuiCol_TableBorderLight]    = ImVec4(0.14f, 0.14f, 0.18f, 0.40f);
    c[ImGuiCol_TableRowBg]          = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
    c[ImGuiCol_TableRowBgAlt]       = ImVec4(0.10f, 0.10f, 0.13f, 0.40f);

    // Nav
    c[ImGuiCol_NavHighlight]        = accent;

    // When viewports are enabled, tweak style for platform windows
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        style.WindowRounding = 0.0f;
        c[ImGuiCol_WindowBg].w = 1.0f;
    }

    // Setup backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    // ── App Init ────────────────────────────────────────────────────
    g_app.loadSettings();  // recreates entities from saved JSON
    if (g_app.entities.empty()) {
        // First launch — create a default SIL entity
        g_app.addEntity(documentation ? "SIL Documentation" : "SIL Default", EntityType::SIL);
    }
    g_app.loadRecordingsFromDisk();
    g_app.loadMcaPresetsFromDisk();
    TestHarnessInit();
    g_app.log(-1, "system", "Stewart Platform Controller started");
    g_app.log(-1, "system", "Add entities via Entity menu or [+ Add SIL/HIL]");
    if (documentation)
        g_app.log(-1, "system", "Documentation mode: hardware disabled; user settings and recordings isolated");

    printf("Stewart Platform Controller started\n");
    printf("  OpenGL: %s\n", (const char*)glGetString(GL_VERSION));
    printf("  Renderer: %s\n", (const char*)glGetString(GL_RENDERER));

    // Store window globally for doFrame() and modal-loop timer
    g_window = window;
    g_fps_timer = glfwGetTime();

    // ── Control API (TCP JSON, for programmatic / MCP driving) ──────
    {
        int cport = 8770;
        const char* pe = getenv("STEWART_CTRL_PORT");
        if (pe) { int p = atoi(pe); if (p > 0 && p <= 65535) cport = p; }
        if (!g_ctrl.start(cport))
            g_app.log(-1, "system", "Control API failed to start on port %d", cport);
    }

#ifdef _WIN32
    // Subclass the native HWND to intercept WM_ENTERSIZEMOVE/WM_EXITSIZEMOVE
    // This keeps full update+render running during window drag/resize modal loops
    {
        HWND hwnd = glfwGetWin32Window(window);
        g_original_wndproc = (WNDPROC)SetWindowLongPtrW(hwnd, GWLP_WNDPROC, (LONG_PTR)modalLoopWndProc);
    }
#endif

    // ── Main Loop ───────────────────────────────────────────────────
#ifdef COBRA_SIL_FIXTURE
    if (stewart_plugin_init(1000.f)) return 4;
#endif
    while (!glfwWindowShouldClose(window) && g_app.running) {
        glfwPollEvents();
        doFrame();
    }

    // ── Cleanup ─────────────────────────────────────────────────────
    g_ctrl.stop();
#ifdef COBRA_MONITOR
    StopCobraPreview();
#endif
#ifdef COBRA_SIL_FIXTURE
    stewart_plugin_shutdown();
#endif
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();

    printf("Stewart Platform Controller exited cleanly\n");
    return 0;
}
