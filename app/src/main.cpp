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
#include "imgui_internal.h"   // GImGui->InputEventsQueue: input since the last drawn frame (draw on demand)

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
#include "test_harness_panel.h"
#include "ui_panels.h"
#include "control_server.h"
#include "automation.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
#include <vector>
#include <cstring>
#include <algorithm>
#include "cJSON.h"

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

// ── Frame timer (control verbs `perf` / `perf_reset`) ───────────────
// Per tick: the time spent in update(), the UI build (NewFrame..Render), the GL draw (clear + RenderDrawData,
// CPU side only: the GPU runs later), the control drain, the extra-viewport render and the swap (includes the
// vsync wait). Kept in a fixed ring (no allocation per tick); `perf` reports mean / p95 / max over the last 5 s.
namespace perf {
enum Phase { P_UPDATE, P_UI, P_GL, P_DRAIN, P_VIEWPORTS, P_SWAP, P_TICK, P_INTERVAL, P_COUNT };
static const char* kPhaseNames[P_COUNT] = {"update", "ui_build", "gl_draw", "control_drain", "viewports", "swap",
                                           "tick_total", "tick_interval"};
struct Rec { double t; float ms[P_COUNT]; bool drawn; };
static const int kRing = 8192;          // 5 s at up to 1.6 kHz
static Rec    g_ring[kRing];
static int    g_head = 0, g_count = 0;
static long long g_ticks = 0, g_drawn = 0, g_skipped = 0;
static double g_reset_t = 0.0, g_prev_tick = 0.0, g_max_interval_ms = 0.0;
static Rec    g_cur;
static void record(const Rec& r) {
    g_ring[g_head] = r;
    g_head = (g_head + 1) % kRing;
    if (g_count < kRing) g_count++;
    g_ticks++;
    if (r.drawn) g_drawn++; else g_skipped++;
    if (r.ms[P_INTERVAL] > g_max_interval_ms) g_max_interval_ms = r.ms[P_INTERVAL];
}
}  // namespace perf
static bool   g_iconified = false;      // no window of ours is shown (draw on demand)
static long long g_early_drains = 0;   // control drains between ticks (woken by a queued command)
static long long g_input_events = 0;   // ImGui input events seen by the draw-on-demand loop
static int    g_last_input_type = -1;  // ImGuiInputEventType of the newest one
static int    g_input_seen = 0;        // ImGui input queue length already accounted for (reset by a drawn frame)

cJSON* PerfJson(bool reset) {
    using namespace perf;
    const double now = glfwGetTime(), window = 5.0;
    cJSON* r = cJSON_CreateObject();
    std::vector<float> v; v.reserve(g_count);
    int n = 0, drawn = 0; double t_first = now;
    for (int i = 0; i < g_count; i++) {
        const Rec& x = g_ring[(g_head - 1 - i + kRing) % kRing];
        if (now - x.t > window) break;
        n++; if (x.drawn) drawn++; t_first = x.t;
    }
    const double span = n > 1 ? now - t_first : 0.0;
    cJSON_AddNumberToObject(r, "window_s", span);
    cJSON_AddNumberToObject(r, "update_hz", span > 0 ? n / span : 0.0);
    cJSON_AddNumberToObject(r, "draw_hz", span > 0 ? drawn / span : 0.0);
    cJSON_AddNumberToObject(r, "window_ticks", n);
    cJSON_AddNumberToObject(r, "window_drawn", drawn);
    cJSON_AddNumberToObject(r, "window_skipped", n - drawn);
    cJSON* ph = cJSON_AddObjectToObject(r, "phases_ms");
    for (int p = 0; p < P_COUNT; p++) {
        v.clear();
        for (int i = 0; i < n; i++) {
            const Rec& x = g_ring[(g_head - 1 - i + kRing) % kRing];
            // Draw phases are averaged over drawn ticks only; update / drain / tick over every tick.
            if (!x.drawn && (p == P_UI || p == P_GL || p == P_VIEWPORTS || p == P_SWAP)) continue;
            v.push_back(x.ms[p]);
        }
        cJSON* o = cJSON_AddObjectToObject(ph, kPhaseNames[p]);
        double sum = 0; for (float f : v) sum += f;
        std::sort(v.begin(), v.end());
        cJSON_AddNumberToObject(o, "mean", v.empty() ? 0.0 : sum / v.size());
        cJSON_AddNumberToObject(o, "p95", v.empty() ? 0.0 : v[(size_t)((v.size() - 1) * 0.95)]);
        cJSON_AddNumberToObject(o, "max", v.empty() ? 0.0 : v.back());
        cJSON_AddNumberToObject(o, "n", (double)v.size());
    }
    cJSON_AddNumberToObject(r, "since_reset_s", now - g_reset_t);
    cJSON_AddNumberToObject(r, "ticks", (double)g_ticks);
    cJSON_AddNumberToObject(r, "frames_drawn", (double)g_drawn);
    cJSON_AddNumberToObject(r, "frames_skipped", (double)g_skipped);
    cJSON_AddNumberToObject(r, "max_tick_interval_ms", g_max_interval_ms);
    cJSON_AddNumberToObject(r, "early_drains", (double)g_early_drains);
    cJSON_AddNumberToObject(r, "input_events", (double)g_input_events);
    cJSON_AddNumberToObject(r, "last_input_type", g_last_input_type);
    cJSON_AddNumberToObject(r, "background_fps_setting", g_app.ui_background_fps);
    cJSON_AddNumberToObject(r, "fps_field", g_app.fps);
    cJSON* st = cJSON_AddObjectToObject(r, "window");
    cJSON_AddBoolToObject(st, "iconified", g_window && glfwGetWindowAttrib(g_window, GLFW_ICONIFIED));
    cJSON_AddBoolToObject(st, "focused", g_window && glfwGetWindowAttrib(g_window, GLFW_FOCUSED));
    cJSON_AddBoolToObject(st, "nothing_shown", g_iconified);
    {
        ImGuiPlatformIO& pio = ImGui::GetPlatformIO();
        cJSON* vps = cJSON_AddArrayToObject(st, "viewports");
        for (int i = 1; i < pio.Viewports.Size; i++) {
            GLFWwindow* w = (GLFWwindow*)pio.Viewports[i]->PlatformHandle;
            cJSON* o = cJSON_CreateObject();
            ImGuiWindow* win = ((ImGuiViewportP*)pio.Viewports[i])->Window;
            cJSON_AddStringToObject(o, "window", win ? win->Name : "?");
            if (w) {
                cJSON_AddBoolToObject(o, "visible", glfwGetWindowAttrib(w, GLFW_VISIBLE));
                cJSON_AddBoolToObject(o, "iconified", glfwGetWindowAttrib(w, GLFW_ICONIFIED));
                cJSON_AddBoolToObject(o, "focused", glfwGetWindowAttrib(w, GLFW_FOCUSED));
            }
            cJSON_AddItemToArray(vps, o);
        }
    }
    if (reset) {
        g_ticks = g_drawn = g_skipped = 0; g_max_interval_ms = 0.0; g_reset_t = now; g_count = 0;
    }
    return r;
}

static double g_last_draw = 0.0;
static void doTick(bool draw);

// Full update + render frame (the modal-loop timer: window move / resize)
static void doFrame() {
    doTick(true);
}

// One update() tick (motion logic, control drain), drawn or not. g_app.fps counts ticks, not drawn frames:
// filters use it as their sample rate, so it must follow update() whatever the draw rate.
static void doTick(bool draw) {
    double now = glfwGetTime();
    g_app.frame_time = now;
    g_app.frame_count++;
    perf::Rec& pr = perf::g_cur;
    memset(&pr, 0, sizeof(pr));
    pr.t = now; pr.drawn = draw;
    pr.ms[perf::P_INTERVAL] = perf::g_prev_tick > 0 ? (float)((now - perf::g_prev_tick) * 1000.0) : 0.0f;
    perf::g_prev_tick = now;

    g_frame_counter++;
    if (now - g_fps_timer >= 1.0) {
        g_app.fps = g_frame_counter / (now - g_fps_timer);
        g_frame_counter = 0;
        g_fps_timer = now;
    }

    g_app.update();
    double t1 = glfwGetTime(); pr.ms[perf::P_UPDATE] = (float)((t1 - now) * 1000.0);

    if (!draw) {
        // No frame: commands that need a drawn frame (screenshot) wait for the next drawn tick.
        // Minimized: nothing can be drawn, so they run (a screenshot then fails as it always did when minimized).
        if (g_ctrl.running()) g_ctrl.drain(g_iconified);
        double t4 = glfwGetTime(); pr.ms[perf::P_DRAIN] = (float)((t4 - t1) * 1000.0);
        pr.ms[perf::P_TICK] = (float)((t4 - now) * 1000.0);
        perf::record(pr);
        return;
    }
    g_last_draw = now;

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    PreFrameUI();        // apply pending workspace ini BEFORE NewFrame
    ImGui::NewFrame();
    DrawUI();
    ImGui::Render();
    g_input_seen = GImGui->InputEventsQueue.Size;   // NewFrame consumed the queue (what is left was already seen)
    double t2 = glfwGetTime(); pr.ms[perf::P_UI] = (float)((t2 - t1) * 1000.0);

    int display_w, display_h;
    glfwGetFramebufferSize(g_window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.06f, 0.06f, 0.08f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    double t3 = glfwGetTime(); pr.ms[perf::P_GL] = (float)((t3 - t2) * 1000.0);

    // Execute any queued control-API commands on the render thread. Runs after
    // RenderDrawData so `screenshot` captures the current frame's back buffer.
    if (g_ctrl.running()) g_ctrl.drain();
    double t4 = glfwGetTime(); pr.ms[perf::P_DRAIN] = (float)((t4 - t3) * 1000.0);

    ImGuiIO& io = ImGui::GetIO();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        GLFWwindow* backup = glfwGetCurrentContext();
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
        glfwMakeContextCurrent(backup);
    }
    double t5 = glfwGetTime(); pr.ms[perf::P_VIEWPORTS] = (float)((t5 - t4) * 1000.0);

    glfwSwapBuffers(g_window);
    double t6 = glfwGetTime(); pr.ms[perf::P_SWAP] = (float)((t6 - t5) * 1000.0);
    pr.ms[perf::P_TICK] = (float)((t6 - now) * 1000.0);
    perf::record(pr);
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

// ── Draw on demand, steady update() tick ────────────────────────────
// update() and the control drain still live on this thread (stage 2 moves them), so they run at a steady
// kTickHz in every window state; only the drawing follows the window:
//   main window minimized: no drawing (floating panels included, perf41)
//   within kActiveHoldS of any input event or non-query control command: drawn every tick
//   focused but idle (no input for kActiveHoldS): drawn at kFocusedIdleFps (perf41)
//   visible but not focused and idle: drawn at g_app.ui_background_fps (setting, default 10)
// The wait is a high-resolution waitable timer that also wakes on window messages and glfwPostEmptyEvent
// (WakeMainLoop, called by the control server when a command is queued): queued commands then run at once
// instead of a frame later. Never a spin: at most kMaxEarlyWakes message wakes per tick, then timer only.
static const double kTickHz = 60.0;
static const double kActiveHoldS = 2.0;
// perf41: the window in front with nobody touching it (no mouse, key or focus event and no command for kActiveHoldS)
// draws at this rate instead of every tick. Measured: each drawn frame costs about 1% of one core (mostly the AMD GL
// driver's own threads), so 60 -> 30 halves the "app in front" cost. Any input brings the full rate back at once.
static const int    kFocusedIdleFps = 30;
static const int    kMaxEarlyWakes = 64;
static double g_last_activity = -1e9;   // input event or non-query control command
static double g_last_input = -1e9;      // input event (mouse, keyboard, focus) on any of our windows
#ifdef _WIN32
static HANDLE g_tick_timer = nullptr;
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

void WakeMainLoop() { glfwPostEmptyEvent(); }

// Wait until deadline (glfwGetTime seconds); messages_too: also return on a window message / posted empty event.
static void waitUntil(double deadline, bool messages_too) {
    const double dt = deadline - glfwGetTime();
    if (dt <= 0.0) return;
#ifdef _WIN32
    if (g_tick_timer) {
        LARGE_INTEGER due; due.QuadPart = -(LONGLONG)(dt * 1e7);
        if (due.QuadPart == 0) due.QuadPart = -1;
        if (SetWaitableTimer(g_tick_timer, &due, 0, nullptr, nullptr, FALSE)) {
            if (messages_too) MsgWaitForMultipleObjectsEx(1, &g_tick_timer, INFINITE, QS_ALLINPUT, MWMO_INPUTAVAILABLE);
            else WaitForSingleObject(g_tick_timer, INFINITE);
            return;
        }
    }
#endif
    glfwWaitEventsTimeout(dt);
}

// focused: any of our windows (the main one or a floating ImGui viewport) has the keyboard focus.
// main_shown: the main window is not minimized. floating_shown: a floating ImGui viewport window is on screen
// (they are separate OS windows without an owner, so they stay up when the main window is minimized).
static void windowState(GLFWwindow* main_window, bool& focused, bool& main_shown, bool& floating_shown) {
    focused = glfwGetWindowAttrib(main_window, GLFW_FOCUSED) != 0;
    main_shown = !glfwGetWindowAttrib(main_window, GLFW_ICONIFIED) && glfwGetWindowAttrib(main_window, GLFW_VISIBLE);
    floating_shown = false;
    ImGuiPlatformIO& pio = ImGui::GetPlatformIO();
    for (int i = 1; i < pio.Viewports.Size; i++) {
        GLFWwindow* w = (GLFWwindow*)pio.Viewports[i]->PlatformHandle;
        if (!w) continue;
        if (glfwGetWindowAttrib(w, GLFW_FOCUSED)) focused = true;
        if (!glfwGetWindowAttrib(w, GLFW_ICONIFIED) && glfwGetWindowAttrib(w, GLFW_VISIBLE)) floating_shown = true;
    }
}

static void runMainLoop(GLFWwindow* window) {
#ifdef _WIN32
    g_tick_timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!g_tick_timer) g_tick_timer = CreateWaitableTimerW(nullptr, FALSE, nullptr);
#endif
    const double period = 1.0 / kTickHz;
    double next_tick = glfwGetTime();
    g_last_activity = next_tick;   // full rate for the first moments (layout settles)
    int early = 0;
    while (!glfwWindowShouldClose(window) && g_app.running) {
        waitUntil(next_tick, early < kMaxEarlyWakes);
        glfwPollEvents();
        double now = glfwGetTime();
        // New input since the last look (the queue is only emptied by a drawn frame's NewFrame).
        if (GImGui && GImGui->InputEventsQueue.Size > g_input_seen) {
            g_input_events += GImGui->InputEventsQueue.Size - g_input_seen;
            g_last_input_type = (int)GImGui->InputEventsQueue.back().Type;
            g_last_activity = g_last_input = now;
        }
        if (GImGui) g_input_seen = GImGui->InputEventsQueue.Size;
        if (now < next_tick) {
            // Woken early (a window message or a queued command): run the queued commands now, no update().
            early++;
            if (g_ctrl.running()) { g_ctrl.drain(g_iconified); g_early_drains++; }
            continue;
        }
        early = 0;
        next_tick += period;
        if (next_tick < now) next_tick = now + period;   // behind (a stall): resync, no burst of ticks
        if (g_ctrl.takeBoost()) g_last_activity = now;
        bool focused = false, main_shown = false, floating_shown = false;
        windowState(window, focused, main_shown, floating_shown);
        g_iconified = !main_shown;
        bool draw;
        // Main window minimized: no drawing at all, floating panels included (perf41, 2026-12-01). An ImGui frame built
        // while the main viewport is minimized cannot merge a window into it (UpdateTryMergeWindowIntoHostViewport refuses
        // a minimized host): panels docked or placed in the main window (seen: R14 Six-axis, the entity card, the
        // toolbar, the input strip) were moved into OS windows of their own and stayed so after the restore. Measured
        // with a game stream on the simulated board: 3 -> 5 OS windows, the process from ~60% to ~255% of one core
        // (AMD GL driver threads), drawn in front. Windows activates a floating panel when the main window is minimized
        // and that focus event counted as input, so a plain minimize was enough. Floating panels now freeze while the
        // main window is minimized; they draw again with it.
        (void)floating_shown;
        if (!main_shown) draw = false;
        else if (now - g_last_activity < kActiveHoldS || (g_ctrl.running() && g_ctrl.needsFrame())) draw = true;
        else if (focused) draw = now - g_last_draw >= 1.0 / kFocusedIdleFps - 0.5 * period;
        else {
            const int fps = g_app.ui_background_fps < 1 ? 1 : g_app.ui_background_fps > 60 ? 60 : g_app.ui_background_fps;
            draw = now - g_last_draw >= 1.0 / fps - 0.5 * period;
        }
        doTick(draw);
    }
#ifdef _WIN32
    if (g_tick_timer) { CloseHandle(g_tick_timer); g_tick_timer = nullptr; }
#endif
}

static void glfw_error_callback(int error, const char* description) {
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

// Tuning wizard, headless mode (tune/tune_cli.cpp): --tune-analyze <lap> --report <dir>. No window, no port.
bool TuneCliRequested(int argc, char** argv);
int  TuneCliMain(int argc, char** argv);
void TuneWizardShutdown();

int main(int argc, char** argv) {
    if (TuneCliRequested(argc, argv)) return TuneCliMain(argc, argv);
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
    // No vsync: the loop paces itself (runMainLoop, 60 Hz). With vsync the swap blocked the thread that runs
    // update() for one or more refresh periods (measured 33 ms with a second GL app on screen), so motion
    // logic and the control API ran at 25-30 Hz. Windowed under the compositor this does not tear.
    glfwSwapInterval(0);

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

    // ── Main Loop (steady update() tick, draw on demand) ────────────
    runMainLoop(window);
    g_app.flushSettings();   // a debounced auto-save still pending (update(), 0.75 s after the last change)

    // ── Cleanup ─────────────────────────────────────────────────────
    g_ctrl.stop();
    TuneWizardShutdown();   // the wizard's worker (a replay in progress is cancelled)
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();

    printf("Stewart Platform Controller exited cleanly\n");
    return 0;
}
