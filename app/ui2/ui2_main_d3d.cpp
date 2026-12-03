/*
 * stewart-app.exe (UI2): Win32 + Direct3D 11 + Dear ImGui, drawn strictly on demand.
 *
 * The loop sleeps in MsgWaitForMultipleObjectsEx until (a) a window message (input, size, paint), (b) the wake event (the
 * engine pushed a change, a verb answered, a live-plot batch arrived, an automation command), or (c) the app's own timer (a
 * message that expires). Then it draws as few frames as needed (3 after input so that ImGui settles, 1 after a data change)
 * and sleeps again. Minimized: nothing is drawn. No frame loop, no vsync spinning, no timer resolution change.
 *
 *   stewart-app.exe [--engine-port N] [--engine-home DIR] [--engine-exe PATH] [--engine-args "..."] [--size WxH]
 *                   [--start-page drive|feel|rig|games|settings|live] [--automation-port N (TEST ONLY)] [--pos X,Y]
 */
#include "ui2_app.h"
#include "ui2_auto.h"
#include "cJSON.h"
#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_dx11.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <wincodec.h>
#include <shlobj.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

namespace {
ID3D11Device* g_dev = nullptr;
ID3D11DeviceContext* g_ctx = nullptr;
IDXGISwapChain* g_sc = nullptr;
ID3D11RenderTargetView* g_rtv = nullptr;
HANDLE g_wake = nullptr;
int g_need = 2;                 // frames still to draw
bool g_auto = false;            // automation (test) mode: only synthetic input reaches the UI
ImVec2 g_auto_mouse(-1, -1);
UINT g_resize_w = 0, g_resize_h = 0;
uint64_t g_frames = 0;

void wake() { if (g_wake) SetEvent(g_wake); }

void create_rtv() {
    ID3D11Texture2D* bb = nullptr;
    g_sc->GetBuffer(0, IID_PPV_ARGS(&bb));
    if (bb) { g_dev->CreateRenderTargetView(bb, nullptr, &g_rtv); bb->Release(); }
}
void release_rtv() { if (g_rtv) { g_rtv->Release(); g_rtv = nullptr; } }

bool create_device(HWND hwnd) {
    DXGI_SWAP_CHAIN_DESC sd = {};
    sd.BufferCount = 2; sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM; sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd; sd.SampleDesc.Count = 1; sd.Windowed = TRUE; sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    const D3D_FEATURE_LEVEL fl[] = {D3D_FEATURE_LEVEL_11_0, D3D_FEATURE_LEVEL_10_0};
    D3D_FEATURE_LEVEL got;
    HRESULT hr = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, fl, 2, D3D11_SDK_VERSION, &sd, &g_sc, &g_dev, &got, &g_ctx);
    if (hr == DXGI_ERROR_UNSUPPORTED) hr = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, fl, 2, D3D11_SDK_VERSION, &sd, &g_sc, &g_dev, &got, &g_ctx);
    if (FAILED(hr)) return false;
    // No Alt+Enter full screen.
    IDXGIFactory* f = nullptr; if (SUCCEEDED(g_sc->GetParent(IID_PPV_ARGS(&f)))) { f->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER); f->Release(); }
    create_rtv();
    return true;
}

bool is_input(UINT m) {
    return (m >= WM_MOUSEFIRST && m <= WM_MOUSELAST) || (m >= WM_KEYFIRST && m <= WM_KEYLAST) || m == WM_MOUSELEAVE || m == WM_NCMOUSELEAVE ||
           m == WM_SETFOCUS || m == WM_KILLFOCUS || m == WM_SETCURSOR || m == WM_INPUTLANGCHANGE;
}

LRESULT WINAPI wndproc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (!(g_auto && is_input(m) && m != WM_SETCURSOR)) {
        if (ImGui_ImplWin32_WndProcHandler(h, m, w, l)) { g_need = std::max(g_need, 3); return 1; }
    }
    if (is_input(m) && m != WM_SETCURSOR && !g_auto) g_need = std::max(g_need, 3);
    switch (m) {
        case WM_SIZE: if (w != SIZE_MINIMIZED) { g_resize_w = LOWORD(l); g_resize_h = HIWORD(l); g_need = std::max(g_need, 2); } return 0;
        case WM_PAINT: { PAINTSTRUCT ps; BeginPaint(h, &ps); EndPaint(h, &ps); g_need = std::max(g_need, 1); return 0; }
        case WM_ERASEBKGND: return 1;
        case WM_GETMINMAXINFO: { MINMAXINFO* mi = (MINMAXINFO*)l; mi->ptMinTrackSize.x = 900; mi->ptMinTrackSize.y = 620; return 0; }
        case WM_SYSCOMMAND: if ((w & 0xfff0) == SC_KEYMENU) return 0; break;
        case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, m, w, l);
}

// The back buffer of the frame just drawn -> PNG (WIC). Called before Present.
bool save_png(const std::wstring& path, std::string& err) {
    ID3D11Texture2D* bb = nullptr;
    if (FAILED(g_sc->GetBuffer(0, IID_PPV_ARGS(&bb))) || !bb) { err = "no back buffer"; return false; }
    D3D11_TEXTURE2D_DESC d; bb->GetDesc(&d);
    d.Usage = D3D11_USAGE_STAGING; d.BindFlags = 0; d.CPUAccessFlags = D3D11_CPU_ACCESS_READ; d.MiscFlags = 0;
    ID3D11Texture2D* st = nullptr;
    if (FAILED(g_dev->CreateTexture2D(&d, nullptr, &st))) { bb->Release(); err = "staging texture"; return false; }
    g_ctx->CopyResource(st, bb); bb->Release();
    D3D11_MAPPED_SUBRESOURCE mp;
    if (FAILED(g_ctx->Map(st, 0, D3D11_MAP_READ, 0, &mp))) { st->Release(); err = "map"; return false; }
    std::vector<unsigned char> px(size_t(d.Width) * d.Height * 4);
    for (UINT y = 0; y < d.Height; ++y) {
        const unsigned char* s = (const unsigned char*)mp.pData + size_t(y) * mp.RowPitch;
        unsigned char* o = px.data() + size_t(y) * d.Width * 4;
        for (UINT x = 0; x < d.Width; ++x) { o[4 * x] = s[4 * x + 2]; o[4 * x + 1] = s[4 * x + 1]; o[4 * x + 2] = s[4 * x]; o[4 * x + 3] = 255; }
    }
    g_ctx->Unmap(st, 0); st->Release();
    IWICImagingFactory* f = nullptr; IWICStream* ws = nullptr; IWICBitmapEncoder* enc = nullptr; IWICBitmapFrameEncode* fr = nullptr; IPropertyBag2* pb = nullptr;
    bool ok = SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f)));
    ok = ok && SUCCEEDED(f->CreateStream(&ws)) && SUCCEEDED(ws->InitializeFromFilename(path.c_str(), GENERIC_WRITE));
    ok = ok && SUCCEEDED(f->CreateEncoder(GUID_ContainerFormatPng, nullptr, &enc)) && SUCCEEDED(enc->Initialize(ws, WICBitmapEncoderNoCache));
    ok = ok && SUCCEEDED(enc->CreateNewFrame(&fr, &pb)) && SUCCEEDED(fr->Initialize(pb)) && SUCCEEDED(fr->SetSize(d.Width, d.Height));
    WICPixelFormatGUID fmt = GUID_WICPixelFormat32bppBGRA;
    ok = ok && SUCCEEDED(fr->SetPixelFormat(&fmt));
    ok = ok && SUCCEEDED(fr->WritePixels(d.Height, d.Width * 4, UINT(px.size()), px.data())) && SUCCEEDED(fr->Commit()) && SUCCEEDED(enc->Commit());
    if (pb) pb->Release(); if (fr) fr->Release(); if (enc) enc->Release(); if (ws) ws->Release(); if (f) f->Release();
    if (!ok) err = "PNG write failed (path?)";
    return ok;
}

struct Main {
    HWND hwnd = nullptr;
    ui2::App app;
    ui2::AutoServer autosrv;

    void render(const std::wstring* shot = nullptr, std::string* err = nullptr, bool* ok = nullptr) {
        if (g_resize_w) { release_rtv(); g_sc->ResizeBuffers(0, g_resize_w, g_resize_h, DXGI_FORMAT_UNKNOWN, 0); g_resize_w = g_resize_h = 0; create_rtv(); }
        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        if (g_auto && g_auto_mouse.x >= 0) ImGui::GetIO().AddMousePosEvent(g_auto_mouse.x, g_auto_mouse.y);   // synthetic input wins
        ImGui::NewFrame();
        app.frame();
        ImGui::Render();
        const float cc[4] = {0.086f, 0.094f, 0.110f, 1.f};
        g_ctx->OMSetRenderTargets(1, &g_rtv, nullptr);
        g_ctx->ClearRenderTargetView(g_rtv, cc);
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        if (shot) { std::string e; const bool r = save_png(*shot, e); if (ok) *ok = r; if (err) *err = e; }
        g_sc->Present(1, 0);
        ++g_frames;
    }
    void frames(int n) { for (int i = 0; i < n; ++i) { app.poll(); render(); } }

    std::string automation(const std::string& line) {
        cJSON* r = cJSON_Parse(line.c_str());
        if (!r) return "{\"ok\":false,\"error\":\"bad JSON\"}";
        struct Del { cJSON* r; ~Del() { cJSON_Delete(r); } } del{r};
        auto num = [&](const char* k, double d) { cJSON* v = cJSON_GetObjectItem(r, k); return cJSON_IsNumber(v) ? v->valuedouble : d; };
        auto str = [&](const char* k) { cJSON* v = cJSON_GetObjectItem(r, k); return std::string(cJSON_IsString(v) ? v->valuestring : ""); };
        const std::string cmd = str("cmd");
        ImGuiIO& io = ImGui::GetIO();
        RECT rc; GetClientRect(hwnd, &rc);
        const int W = rc.right - rc.left, H = rc.bottom - rc.top;
        auto inside = [&](double x, double y) { return x >= 0 && y >= 0 && x < W && y < H; };
        if (cmd == "size") return "{\"ok\":true,\"width\":" + std::to_string(W) + ",\"height\":" + std::to_string(H) + "}";
        if (cmd == "truth") return "{\"ok\":true,\"app\":" + app.truthJson() + ",\"frames\":" + std::to_string(g_frames) + "}";
        if (cmd == "resize") {   // the layout check: the same page at another window size (client area; the window's minimum applies)
            RECT wr = {0, 0, (LONG)num("width", W), (LONG)num("height", H)}; AdjustWindowRect(&wr, WS_OVERLAPPEDWINDOW, FALSE);
            SetWindowPos(hwnd, nullptr, 0, 0, wr.right - wr.left, wr.bottom - wr.top, SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE);
            MSG m; while (PeekMessageW(&m, hwnd, 0, 0, PM_REMOVE)) { TranslateMessage(&m); DispatchMessageW(&m); }
            frames(3); GetClientRect(hwnd, &rc);
            return "{\"ok\":true,\"width\":" + std::to_string(rc.right - rc.left) + ",\"height\":" + std::to_string(rc.bottom - rc.top) + "}";
        }
        if (cmd == "quit") { PostMessageW(hwnd, WM_CLOSE, 0, 0); return "{\"ok\":true}"; }
        if (cmd == "screenshot") {
            const std::string p = str("path");
            if (p.empty()) return "{\"ok\":false,\"error\":\"path required\"}";
            std::wstring wp(p.begin(), p.end());
            app.poll(); render();   // settle with the newest state, then the captured frame
            std::string err; bool ok = false; app.poll(); render(&wp, &err, &ok);
            return ok ? "{\"ok\":true,\"width\":" + std::to_string(W) + ",\"height\":" + std::to_string(H) + "}" : "{\"ok\":false,\"error\":\"" + err + "\"}";
        }
        if (cmd == "move" || cmd == "click" || cmd == "scroll" || cmd == "down" || cmd == "up") {
            const double x = num("x", g_auto_mouse.x), y = num("y", g_auto_mouse.y);
            if (!inside(x, y)) return "{\"ok\":false,\"error\":\"outside the window (see size)\"}";
            g_auto_mouse = ImVec2(float(x), float(y));
            io.AddMousePosEvent(float(x), float(y)); frames(2);
            const int btn = str("button") == "right" ? 1 : 0;
            if (cmd == "click") {
                const int n = str("double") == "true" || num("count", 1) >= 2 ? 2 : 1;
                for (int i = 0; i < n; ++i) { io.AddMouseButtonEvent(btn, true); frames(1); io.AddMouseButtonEvent(btn, false); frames(1); }
                frames(3);
            } else if (cmd == "down") { io.AddMouseButtonEvent(btn, true); frames(2); }
            else if (cmd == "up") { io.AddMouseButtonEvent(btn, false); frames(3); }
            else if (cmd == "scroll") { io.AddMouseWheelEvent(0, float(num("dy", -1))); frames(3); }
            return "{\"ok\":true}";
        }
        if (cmd == "drag") {
            const double x1 = num("x1", -1), y1 = num("y1", -1), x2 = num("x2", -1), y2 = num("y2", -1);
            if (!inside(x1, y1) || !inside(x2, y2)) return "{\"ok\":false,\"error\":\"outside the window (see size)\"}";
            const int steps = std::max(2, std::min(60, (int)num("steps", 12)));
            g_auto_mouse = ImVec2(float(x1), float(y1)); io.AddMousePosEvent(g_auto_mouse.x, g_auto_mouse.y); frames(2);
            io.AddMouseButtonEvent(0, true); frames(1);
            for (int i = 1; i <= steps; ++i) {
                g_auto_mouse = ImVec2(float(x1 + (x2 - x1) * i / steps), float(y1 + (y2 - y1) * i / steps));
                io.AddMousePosEvent(g_auto_mouse.x, g_auto_mouse.y); frames(1);
            }
            io.AddMouseButtonEvent(0, false); frames(3);
            return "{\"ok\":true}";
        }
        if (cmd == "type") { io.AddInputCharactersUTF8(str("text").c_str()); frames(3); return "{\"ok\":true}"; }
        if (cmd == "key") {
            const std::string k = str("name");
            struct KM { const char* n; ImGuiKey k; } km[] = {{"enter", ImGuiKey_Enter}, {"tab", ImGuiKey_Tab}, {"backspace", ImGuiKey_Backspace}, {"escape", ImGuiKey_Escape},
                {"delete", ImGuiKey_Delete}, {"left", ImGuiKey_LeftArrow}, {"right", ImGuiKey_RightArrow}, {"up", ImGuiKey_UpArrow}, {"down", ImGuiKey_DownArrow},
                {"home", ImGuiKey_Home}, {"end", ImGuiKey_End}, {"pageup", ImGuiKey_PageUp}, {"pagedown", ImGuiKey_PageDown}, {"space", ImGuiKey_Space}};
            bool ctrl = false; std::string name = k;
            if (name.rfind("ctrl+", 0) == 0) { ctrl = true; name = name.substr(5); }
            ImGuiKey key = ImGuiKey_None;
            for (auto& m : km) if (name == m.n) key = m.k;
            if (key == ImGuiKey_None && name.size() == 1 && name[0] >= 'a' && name[0] <= 'z') key = ImGuiKey(ImGuiKey_A + (name[0] - 'a'));
            if (key == ImGuiKey_None) return "{\"ok\":false,\"error\":\"unknown key (enter tab backspace escape delete left right up down home end pageup pagedown space, ctrl+<letter>)\"}";
            if (ctrl) io.AddKeyEvent(ImGuiMod_Ctrl, true);
            io.AddKeyEvent(key, true); frames(1); io.AddKeyEvent(key, false); frames(1);
            if (ctrl) io.AddKeyEvent(ImGuiMod_Ctrl, false);
            frames(2);
            return "{\"ok\":true}";
        }
        return "{\"ok\":false,\"error\":\"unknown command (screenshot click move drag scroll type key size resize)\"}";
    }
};

std::string local_appdata() { wchar_t* p = nullptr; std::string s; if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &p))) { char b[1024]; WideCharToMultiByte(CP_UTF8, 0, p, -1, b, sizeof(b), nullptr, nullptr); s = b; } CoTaskMemFree(p); return s; }
}  // namespace

int main(int argc, char** argv) {
    ui2::AppOptions o;
    int auto_port = 0, w = 1100, h = 780, px = -1, py = -1;
    std::string home;
    { const char* e = getenv("STEWART_ENGINE_HOME"); if (e && *e) home = e; }
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
        if (a == "--engine-port") o.engine_port = atoi(next().c_str());
        else if (a == "--engine-home") home = next();
        else if (a == "--engine-exe") o.engine_exe = next();
        else if (a == "--engine-args") o.engine_args = next();
        else if (a == "--automation-port") auto_port = atoi(next().c_str());
        else if (a == "--start-page") o.start_page = next();
        else if (a == "--size") { const std::string s = next(); sscanf(s.c_str(), "%dx%d", &w, &h); }
        else if (a == "--pos") { const std::string s = next(); sscanf(s.c_str(), "%d,%d", &px, &py); }
    }
    if (o.engine_port == 8770) { fprintf(stderr, "stewart-app: port 8770 is the live app's; refused\n"); return 2; }
    if (home.empty()) home = local_appdata() + "\\stewart-engine";
    o.token_file = home + "\\token";
    char exe[MAX_PATH]; GetModuleFileNameA(nullptr, exe, MAX_PATH);
    std::string dir(exe); dir = dir.substr(0, dir.find_last_of("\\/"));
    if (o.engine_exe.empty()) o.engine_exe = dir + "\\stewart-engine.exe";
    o.automation = auto_port > 0;
    g_auto = o.automation;

    // One window per engine port: a second start brings the first to the front.
    const std::wstring mx = L"Local\\stewart-app-" + std::to_wstring(o.engine_port);
    HANDLE mutex = CreateMutexW(nullptr, TRUE, mx.c_str());
    if (GetLastError() == ERROR_ALREADY_EXISTS) {
        HWND other = FindWindowW(L"StewartApp2", nullptr);
        if (other) { ShowWindow(other, SW_RESTORE); SetForegroundWindow(other); }
        return 3;
    }
    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    g_wake = CreateEventW(nullptr, FALSE, FALSE, nullptr);

    WNDCLASSEXW wc = {sizeof(wc), CS_CLASSDC, wndproc, 0, 0, GetModuleHandleW(nullptr), LoadIconW(nullptr, IDI_APPLICATION), LoadCursorW(nullptr, IDC_ARROW), nullptr, nullptr, L"StewartApp2", nullptr};
    RegisterClassExW(&wc);
    RECT r = {0, 0, w, h}; AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE);
    std::wstring title = o.automation ? L"6DOF Rig (test mode)" : L"6DOF Rig";
    Main M;
    M.hwnd = CreateWindowExW(0, wc.lpszClassName, title.c_str(), WS_OVERLAPPEDWINDOW, px >= 0 ? px : CW_USEDEFAULT, px >= 0 ? py : CW_USEDEFAULT,
                             r.right - r.left, r.bottom - r.top, nullptr, nullptr, wc.hInstance, nullptr);
    if (!create_device(M.hwnd)) { MessageBoxW(nullptr, L"Direct3D 11 is not available.", L"6DOF Rig", MB_ICONERROR); return 1; }
    ShowWindow(M.hwnd, o.automation ? SW_SHOWNOACTIVATE : SW_SHOWDEFAULT);
    UpdateWindow(M.hwnd);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().ConfigInputTextCursorBlink = false;   // a blinking caret would need frames
    M.app.setupStyle(1.0f);
    ImGui_ImplWin32_Init(M.hwnd);
    ImGui_ImplDX11_Init(g_dev, g_ctx);
    M.app.init(o, wake);
    if (auto_port > 0) {
        std::string err;
        if (!M.autosrv.start(auto_port, wake, err)) { fprintf(stderr, "stewart-app: %s\n", err.c_str()); return 4; }
    }

    bool running = true;
    while (running) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) { running = false; break; }
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        if (!running) break;
        while (auto c = M.autosrv.take()) c->reply.set_value(M.automation(c->line));
        if (M.app.poll()) g_need = std::max(g_need, 1);
        if (IsIconic(M.hwnd)) g_need = 0;   // minimized: nothing is drawn
        if (g_need > 0) { M.render(); --g_need; continue; }
        const double t = M.app.nextTimer();
        const DWORD ms = t >= 1e8 ? INFINITE : DWORD(t * 1000.0 + 1);
        const DWORD rr = MsgWaitForMultipleObjectsEx(1, &g_wake, ms, QS_ALLINPUT, MWMO_INPUTAVAILABLE);
        if (rr == WAIT_TIMEOUT) g_need = std::max(g_need, 1);
    }
    M.autosrv.stop();
    M.app.shutdown();
    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    release_rtv();
    if (g_sc) g_sc->Release(); if (g_ctx) g_ctx->Release(); if (g_dev) g_dev->Release();
    DestroyWindow(M.hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    CoUninitialize();
    if (mutex) CloseHandle(mutex);
    return 0;
}
