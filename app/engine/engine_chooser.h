#pragma once
/*
 * The game chooser: a tiny native window (Win32 buttons, no GUI toolkit) that asks "Which game?" with one large button per game,
 * a check mark on the game the rig is set to, "running now" on a game whose process runs, a line for a refusal in plain words,
 * "Open the full app" and "Close". A choice goes through game_activate (engine_main.cpp); the window closes itself after a
 * choice the rig took.
 *
 * When it appears: a left click on the tray icon or the menu's "Choose game..." (the driver asked: it comes to the front), and
 * once at the engine's start when no game was ever chosen (EngineCore::chooserAtStart: never while the rig follows, never with a
 * game or a full-screen program in front; it is then shown without taking the focus). Never in a test (--test-seams) and never
 * without a tray icon. Main thread only.
 */
#include "engine_traymenu.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <functional>
#include <string>
#include <vector>

namespace eng {

class GameChooser {
public:
    ~GameChooser() { close(); }
    // Shows (or refreshes) the window. activate: the driver asked for it (front, focus); false: shown without taking the focus.
    void show(const std::vector<GameEntry>& games, bool activate);
    void close();
    bool open() const { return m_hwnd != nullptr; }
    HWND hwnd() const { return m_hwnd; }
    void setMessage(const std::string& text);
    std::function<void(const std::string& key, const std::string& name)> onChoose;   // a game button
    std::function<void()> onOpenApp;                                                  // "Open the full app"
private:
    static LRESULT CALLBACK proc(HWND h, UINT m, WPARAM w, LPARAM l);
    void layout();
    HWND m_hwnd = nullptr, m_msg = nullptr;
    HFONT m_font = nullptr, m_big = nullptr;
    std::vector<GameEntry> m_games;
};

}  // namespace eng
