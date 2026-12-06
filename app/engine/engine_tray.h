#pragma once
/*
 * ENGINE M0: the tray icon with no GUI toolkit: a hidden top-level window (it receives TaskbarCreated and the end-of-session
 * broadcasts), Shell_NotifyIconW (NOTIFYICON_VERSION_4), the icon redrawn per state (a coloured disc made at run time, no
 * resource file), the tooltip, and the menu (engine_traymenu.h: the Game submenu, Open full UI, Status, STOP, E-STOP, Quit).
 * A left click opens the game chooser (engine_chooser.h). Main thread only.
 */
#include "engine_core.h"   // first: the r14 headers' enum names (LP ...) before the Windows typedefs
#include "engine_traymenu.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <functional>
#include <string>
#include <vector>

namespace eng {

constexpr UINT WM_ENGINE_TRAY = WM_APP + 1;    // the icon's callback
constexpr UINT WM_ENGINE_STATE = WM_APP + 2;   // posted by the core thread: the state changed
constexpr UINT WM_ENGINE_BALLOON = WM_APP + 3; // posted: show a balloon (the text in pending())

class EngineTray {
public:
    // Creates the hidden window always (end-of-session messages); the icon only when icon is true.
    bool create(bool icon, std::string& err);
    void destroy();
    void setState(TrayState s, const std::string& tip);
    void balloon(const std::string& title, const std::string& text);
    HWND hwnd() const { return m_hwnd; }
    bool added() const { return m_added; }
    unsigned adds() const { return m_adds; }
    unsigned readds() const { return m_readds; }
    std::function<void(int)> onCommand;       // a menu command (not a game entry)
    std::function<std::vector<GameEntry>()> gameEntries;   // the games for the Game submenu (asked when the menu opens)
    std::function<void(const std::string&)> onGame;        // a game entry of the Game submenu was chosen (its key)
    std::function<void()> onLeftClick;        // a left click / Enter on the icon (the game chooser)
    std::function<void()> onStateMessage;     // WM_ENGINE_STATE arrived (main thread re-reads the state)
    std::function<void()> onEndSession;       // the user logs off / the PC shuts down
private:
    static LRESULT CALLBACK proc(HWND h, UINT m, WPARAM w, LPARAM l);
    bool addIcon();
    void showMenu();
    HICON iconFor(TrayState s);
    HWND m_hwnd = nullptr;
    bool m_icon = false, m_added = false;
    unsigned m_adds = 0, m_readds = 0;
    UINT m_taskbar_created = 0;
    TrayState m_state = TrayState::NoBoard;
    std::wstring m_tip = L"6DOF engine";
    HICON m_icons[7] = {};
};

}  // namespace eng
