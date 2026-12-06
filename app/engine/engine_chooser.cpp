#include "engine_chooser.h"
#include "engine_paths.h"
#include <cstring>

namespace eng {

static const wchar_t* kChooserClass = L"StewartEngineGameChooser";
enum { ID_CLOSE = IDCANCEL, ID_OPEN_APP = 10, ID_MSG = 11, ID_TITLE = 12, ID_GAME = 100 };
static const int kW = 360, kPad = 16, kBtnH = 48, kGap = 8;

void GameChooser::show(const std::vector<GameEntry>& games, bool activate) {
    close();
    m_games = games;
    HINSTANCE hi = GetModuleHandleW(nullptr);
    static bool registered = false;
    if (!registered) {
        WNDCLASSEXW wc; memset(&wc, 0, sizeof(wc));
        wc.cbSize = sizeof(wc); wc.lpfnWndProc = &GameChooser::proc; wc.hInstance = hi; wc.lpszClassName = kChooserClass;
        wc.hCursor = LoadCursorW(nullptr, IDC_ARROW); wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
        wc.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
        registered = RegisterClassExW(&wc) != 0;
    }
    m_font = CreateFontW(-15, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    m_big = CreateFontW(-19, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    const int n = int(m_games.size());
    const int ch = kPad + 26 + kGap + n * (kBtnH + kGap) + 40 + kGap + 32 + kPad;   // client height
    RECT r = {0, 0, kW, ch};
    const DWORD style = WS_POPUP | WS_CAPTION | WS_SYSMENU, ex = WS_EX_DLGMODALFRAME;
    AdjustWindowRectEx(&r, style, FALSE, ex);
    const int ww = r.right - r.left, wh = r.bottom - r.top;
    RECT wa; SystemParametersInfoW(SPI_GETWORKAREA, 0, &wa, 0);   // beside the tray: the work area's bottom right corner
    m_hwnd = CreateWindowExW(ex, kChooserClass, L"6DOF rig: choose the game", style, wa.right - ww - 12, wa.bottom - wh - 12, ww, wh,
                             nullptr, nullptr, hi, this);
    if (!m_hwnd) return;
    auto make = [&](const wchar_t* cls, const std::wstring& text, DWORD st, int x, int y, int w, int h, int id, HFONT f) {
        HWND c = CreateWindowExW(0, cls, text.c_str(), WS_CHILD | WS_VISIBLE | st, x, y, w, h, m_hwnd, (HMENU)(INT_PTR)id, hi, nullptr);
        SendMessageW(c, WM_SETFONT, (WPARAM)f, TRUE);
        return c;
    };
    int y = kPad;
    make(L"STATIC", n ? L"Which game do you want to drive?" : L"No game is installed.", SS_LEFT, kPad, y, kW - 2 * kPad, 26, ID_TITLE, m_font);
    y += 26 + kGap;
    for (int i = 0; i < n; ++i) {
        const GameEntry& g = m_games[size_t(i)];
        std::wstring t = (g.selected ? L"✓  " : L"") + widen(g.name) + (g.running ? L"   — running now" : L"");
        make(L"BUTTON", t, BS_PUSHBUTTON | WS_TABSTOP | (g.selected ? BS_DEFPUSHBUTTON : 0), kPad, y, kW - 2 * kPad, kBtnH, ID_GAME + i, m_big);
        y += kBtnH + kGap;
    }
    m_msg = make(L"STATIC", L"", SS_LEFT, kPad, y, kW - 2 * kPad, 40, ID_MSG, m_font);
    y += 40 + kGap;
    make(L"BUTTON", L"Open the full app", BS_PUSHBUTTON | WS_TABSTOP, kPad, y, 200, 32, ID_OPEN_APP, m_font);
    make(L"BUTTON", L"Close", BS_PUSHBUTTON | WS_TABSTOP, kW - kPad - 100, y, 100, 32, ID_CLOSE, m_font);
    if (activate) {
        ShowWindow(m_hwnd, SW_SHOWNORMAL);
        SetForegroundWindow(m_hwnd);   // the driver clicked the icon: allowed (the shell gave this process the foreground right)
    } else {
        ShowWindow(m_hwnd, SW_SHOWNOACTIVATE);   // at the start: never takes the focus from anything
    }
}

void GameChooser::close() {
    if (m_hwnd) { HWND h = m_hwnd; m_hwnd = nullptr; m_msg = nullptr; DestroyWindow(h); }
    if (m_font) { DeleteObject(m_font); m_font = nullptr; }
    if (m_big) { DeleteObject(m_big); m_big = nullptr; }
}

void GameChooser::setMessage(const std::string& text) {
    if (m_msg) SetWindowTextW(m_msg, widen(text).c_str());
}

LRESULT CALLBACK GameChooser::proc(HWND h, UINT msg, WPARAM w, LPARAM l) {
    GameChooser* c = (GameChooser*)GetWindowLongPtrW(h, GWLP_USERDATA);
    if (msg == WM_NCCREATE) {
        c = (GameChooser*)((CREATESTRUCTW*)l)->lpCreateParams;
        SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)c);
        return DefWindowProcW(h, msg, w, l);
    }
    if (c && c->m_hwnd == h) {
        switch (msg) {
            case WM_COMMAND: {
                const int id = LOWORD(w);
                if (HIWORD(w) != BN_CLICKED && id != IDCANCEL) break;
                if (id == ID_CLOSE) { c->close(); return 0; }
                if (id == ID_OPEN_APP) { if (c->onOpenApp) c->onOpenApp(); c->close(); return 0; }
                if (id >= ID_GAME && id < ID_GAME + int(c->m_games.size())) {
                    const GameEntry g = c->m_games[size_t(id - ID_GAME)];
                    c->setMessage("Setting the rig to " + g.name + "...");
                    if (c->onChoose) c->onChoose(g.key, g.name);   // closes the window when the rig took it, else sets the message
                    return 0;
                }
                break;
            }
            case WM_CLOSE: c->close(); return 0;
            case WM_DESTROY: if (c->m_hwnd == h) { c->m_hwnd = nullptr; c->m_msg = nullptr; } return 0;
            default: break;
        }
    }
    return DefWindowProcW(h, msg, w, l);
}

}  // namespace eng
