#include "engine_tray.h"
#include "engine_paths.h"
#include <shellapi.h>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace eng {

static const wchar_t* kClass = L"StewartEngineTrayWindow";
static const UINT kIconId = 1;

HICON EngineTray::iconFor(TrayState s) {
    const int i = int(s);
    if (m_icons[i]) return m_icons[i];
    // A filled disc in the state's colour with a dark rim (16 px, or the system's small icon size), alpha-blended.
    static const COLORREF col[7] = {RGB(128, 128, 128), RGB(60, 120, 220), RGB(240, 160, 20), RGB(40, 180, 60),
                                    RGB(0, 220, 220), RGB(230, 220, 40), RGB(220, 30, 30)};
    const int n = GetSystemMetrics(SM_CXSMICON) > 0 ? GetSystemMetrics(SM_CXSMICON) : 16;
    BITMAPV5HEADER bi; memset(&bi, 0, sizeof(bi));
    bi.bV5Size = sizeof(bi); bi.bV5Width = n; bi.bV5Height = -n; bi.bV5Planes = 1; bi.bV5BitCount = 32; bi.bV5Compression = BI_BITFIELDS;
    bi.bV5RedMask = 0x00FF0000; bi.bV5GreenMask = 0x0000FF00; bi.bV5BlueMask = 0x000000FF; bi.bV5AlphaMask = 0xFF000000;
    void* bits = nullptr;
    HDC dc = GetDC(nullptr);
    HBITMAP color = CreateDIBSection(dc, (BITMAPINFO*)&bi, DIB_RGB_COLORS, &bits, nullptr, 0);
    ReleaseDC(nullptr, dc);
    if (!color || !bits) return LoadIcon(nullptr, IDI_APPLICATION);
    uint32_t* px = (uint32_t*)bits;
    const double c = (n - 1) / 2.0, r = n / 2.0 - 0.5;
    for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
        const double d = sqrt((x - c) * (x - c) + (y - c) * (y - c));
        uint32_t v = 0;
        if (d <= r) {
            const bool rim = d > r - 1.5;
            const int R = rim ? GetRValue(col[i]) / 3 : GetRValue(col[i]), G = rim ? GetGValue(col[i]) / 3 : GetGValue(col[i]), B = rim ? GetBValue(col[i]) / 3 : GetBValue(col[i]);
            v = 0xFF000000u | (uint32_t(R) << 16) | (uint32_t(G) << 8) | uint32_t(B);
        }
        px[y * n + x] = v;
    }
    HBITMAP mask = CreateBitmap(n, n, 1, 1, nullptr);
    ICONINFO ii; memset(&ii, 0, sizeof(ii)); ii.fIcon = TRUE; ii.hbmColor = color; ii.hbmMask = mask;
    HICON h = CreateIconIndirect(&ii);
    DeleteObject(color); DeleteObject(mask);
    m_icons[i] = h ? h : LoadIcon(nullptr, IDI_APPLICATION);
    return m_icons[i];
}

bool EngineTray::create(bool icon, std::string& err) {
    HINSTANCE hi = GetModuleHandleW(nullptr);
    WNDCLASSEXW wc; memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc); wc.lpfnWndProc = &EngineTray::proc; wc.hInstance = hi; wc.lpszClassName = kClass;
    RegisterClassExW(&wc);
    // A top-level window that is never shown (a message-only window gets no broadcasts: no TaskbarCreated, no WM_ENDSESSION).
    m_hwnd = CreateWindowExW(WS_EX_TOOLWINDOW, kClass, L"stewart-engine", WS_POPUP, 0, 0, 0, 0, nullptr, nullptr, hi, this);
    if (!m_hwnd) { err = "CreateWindowExW failed " + std::to_string(GetLastError()); return false; }
    m_taskbar_created = RegisterWindowMessageW(L"TaskbarCreated");
    // An elevated process would not get TaskbarCreated from the shell without this (harmless otherwise).
    ChangeWindowMessageFilterEx(m_hwnd, m_taskbar_created, MSGFLT_ALLOW, nullptr);
    m_icon = icon;
    if (m_icon && !addIcon()) { err = "Shell_NotifyIconW(NIM_ADD) failed (no taskbar?)"; return false; }
    return true;
}

bool EngineTray::addIcon() {
    NOTIFYICONDATAW nd; memset(&nd, 0, sizeof(nd));
    nd.cbSize = sizeof(nd); nd.hWnd = m_hwnd; nd.uID = kIconId;
    nd.uFlags = NIF_MESSAGE | NIF_ICON | NIF_TIP | NIF_SHOWTIP;
    nd.uCallbackMessage = WM_ENGINE_TRAY; nd.hIcon = iconFor(m_state);
    wcsncpy_s(nd.szTip, m_tip.c_str(), _TRUNCATE);
    if (!Shell_NotifyIconW(NIM_ADD, &nd)) { m_added = false; return false; }
    nd.uVersion = NOTIFYICON_VERSION_4;
    Shell_NotifyIconW(NIM_SETVERSION, &nd);
    m_added = true; ++m_adds;
    return true;
}

void EngineTray::destroy() {
    if (m_hwnd && m_added) {
        NOTIFYICONDATAW nd; memset(&nd, 0, sizeof(nd));
        nd.cbSize = sizeof(nd); nd.hWnd = m_hwnd; nd.uID = kIconId;
        Shell_NotifyIconW(NIM_DELETE, &nd);
        m_added = false;
    }
    if (m_hwnd) { DestroyWindow(m_hwnd); m_hwnd = nullptr; }
    for (auto& h : m_icons) if (h) { DestroyIcon(h); h = nullptr; }
    UnregisterClassW(kClass, GetModuleHandleW(nullptr));
}

void EngineTray::setState(TrayState s, const std::string& tip) {
    m_state = s; m_tip = widen(tip);
    if (!m_added) return;
    NOTIFYICONDATAW nd; memset(&nd, 0, sizeof(nd));
    nd.cbSize = sizeof(nd); nd.hWnd = m_hwnd; nd.uID = kIconId;
    nd.uFlags = NIF_ICON | NIF_TIP | NIF_SHOWTIP; nd.hIcon = iconFor(s);
    wcsncpy_s(nd.szTip, m_tip.c_str(), _TRUNCATE);
    Shell_NotifyIconW(NIM_MODIFY, &nd);
}

void EngineTray::balloon(const std::string& title, const std::string& text) {
    if (!m_added) return;
    NOTIFYICONDATAW nd; memset(&nd, 0, sizeof(nd));
    nd.cbSize = sizeof(nd); nd.hWnd = m_hwnd; nd.uID = kIconId;
    nd.uFlags = NIF_INFO; nd.dwInfoFlags = NIIF_INFO | NIIF_NOSOUND;
    wcsncpy_s(nd.szInfoTitle, widen(title).c_str(), _TRUNCATE);
    wcsncpy_s(nd.szInfo, widen(text).c_str(), _TRUNCATE);
    Shell_NotifyIconW(NIM_MODIFY, &nd);
}

void EngineTray::showMenu() {
    // The menu as data (engine_traymenu.h, the same items the test seam debug_tray returns), drawn here.
    const std::vector<TrayMenuItem> items = build_tray_menu(gameEntries ? gameEntries() : std::vector<GameEntry>());
    HMENU m = CreatePopupMenu(), sub = nullptr;
    std::wstring sub_text;
    for (const auto& it : items) {
        HMENU dst = it.level ? sub : m;
        if (it.submenu) { sub = CreatePopupMenu(); sub_text = widen(it.text); continue; }
        if (it.level && !sub) continue;
        if (!it.level && sub) { AppendMenuW(m, MF_POPUP | MF_STRING, (UINT_PTR)sub, sub_text.c_str()); sub = nullptr; dst = m; }   // the submenu ends
        if (it.separator) { AppendMenuW(dst, MF_SEPARATOR, 0, nullptr); continue; }
        UINT f = MF_STRING | (it.checked ? MF_CHECKED : 0) | (it.disabled ? MF_GRAYED : 0);
        AppendMenuW(dst, f, UINT_PTR(it.id), widen(it.text).c_str());
    }
    if (sub) AppendMenuW(m, MF_POPUP | MF_STRING, (UINT_PTR)sub, sub_text.c_str());
    POINT pt; GetCursorPos(&pt);
    SetForegroundWindow(m_hwnd);   // the menu closes when the user clicks elsewhere
    const int cmd = TrackPopupMenu(m, TPM_RETURNCMD | TPM_RIGHTBUTTON | TPM_NONOTIFY, pt.x, pt.y, 0, m_hwnd, nullptr);
    PostMessageW(m_hwnd, WM_NULL, 0, 0);
    DestroyMenu(m);   // destroys the submenu with it
    if (!cmd) return;
    const std::string key = tray_menu_game(items, cmd);
    if (!key.empty()) { if (onGame) onGame(key); }
    else if (onCommand) onCommand(cmd);
}

LRESULT CALLBACK EngineTray::proc(HWND h, UINT msg, WPARAM w, LPARAM l) {
    EngineTray* t = (EngineTray*)GetWindowLongPtrW(h, GWLP_USERDATA);
    if (msg == WM_NCCREATE) {
        t = (EngineTray*)((CREATESTRUCTW*)l)->lpCreateParams;
        SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)t);
        return DefWindowProcW(h, msg, w, l);
    }
    if (t) {
        if (t->m_taskbar_created && msg == t->m_taskbar_created) {   // Explorer restarted: the icon must be added again
            if (t->m_icon) {
                // After a real Explorer restart the old icon is gone; when the message comes without one (a test, a shell that
                // re-broadcasts) it is still there and NIM_ADD would fail: delete first (harmless when absent), then add.
                NOTIFYICONDATAW nd; memset(&nd, 0, sizeof(nd));
                nd.cbSize = sizeof(nd); nd.hWnd = t->m_hwnd; nd.uID = kIconId;
                Shell_NotifyIconW(NIM_DELETE, &nd);
                t->m_added = false;
                if (t->addIcon()) ++t->m_readds;
            }
            return 0;
        }
        switch (msg) {
            case WM_ENGINE_TRAY:
                switch (LOWORD(l)) {
                    // NOTIFYICON_VERSION_4: a right click is WM_CONTEXTMENU (WM_RBUTTONUP comes too: not used, else the menu opened twice);
                    // a left click / Enter is NIN_SELECT / NIN_KEYSELECT: the game chooser (the menu when no chooser is wired).
                    case WM_CONTEXTMENU: t->showMenu(); break;
                    case NIN_SELECT: case NIN_KEYSELECT: if (t->onLeftClick) t->onLeftClick(); else t->showMenu(); break;
                    default: break;
                }
                return 0;
            case WM_ENGINE_STATE:
                if (t->onStateMessage) t->onStateMessage();
                return 0;
            case WM_QUERYENDSESSION: return TRUE;
            case WM_ENDSESSION:
                if (w && t->onEndSession) t->onEndSession();
                return 0;
            default: break;
        }
    }
    return DefWindowProcW(h, msg, w, l);
}

}  // namespace eng
