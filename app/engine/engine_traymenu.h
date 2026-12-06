#pragma once
/*
 * The tray icon's right-click menu as data (no Windows calls): engine_tray.cpp draws exactly these items, and the test seam
 * debug_tray returns them, so the tests check the menu the driver sees without a desktop.
 *
 *   Game: <the game the rig is set to>  >  one entry per game (kind "game"; never the test / input plugins), a check mark on
 *                                           the one the rig is set to, "(running now)" on each whose process runs; then
 *                                           "Choose game..." (the small chooser window)
 *   Open full UI / Status / STOP / E-STOP / Quit rig software (as before)
 */
#include <string>
#include <vector>

namespace eng {

// One game for the tray menu and the chooser window.
struct GameEntry {
    std::string key, name;
    bool running = false;    // one of its processes runs now
    bool selected = false;   // the rig is set to it (the active game, else the chosen / default one)
};

enum TrayCmd { TRAY_OPEN_UI = 1, TRAY_STATUS = 2, TRAY_STOP = 3, TRAY_ESTOP = 4, TRAY_CHOOSER = 5, TRAY_QUIT = 9, TRAY_GAME_BASE = 100 };

struct TrayMenuItem {
    int id = 0;               // the command (0: a separator, a submenu head or a disabled line)
    std::string text;         // UTF-8
    int level = 0;            // 0 the menu, 1 inside the Game submenu
    bool submenu = false;     // the head of the Game submenu (its items follow at level 1)
    bool separator = false;
    bool checked = false;
    bool disabled = false;
    std::string key;          // a game entry: the game's key
};

inline std::vector<TrayMenuItem> build_tray_menu(const std::vector<GameEntry>& games) {
    std::vector<TrayMenuItem> m;
    auto add = [&](int id, const std::string& t, int level = 0) { TrayMenuItem i; i.id = id; i.text = t; i.level = level; m.push_back(i); return &m.back(); };
    auto sep = [&](int level) { TrayMenuItem i; i.separator = true; i.level = level; m.push_back(i); };
    std::string head = "Game";
    for (const auto& g : games) if (g.selected) { head = "Game: " + g.name; break; }
    add(0, head)->submenu = true;
    if (games.empty()) add(0, "No game is installed", 1)->disabled = true;
    for (size_t i = 0; i < games.size(); ++i) {
        const GameEntry& g = games[i];
        TrayMenuItem* it = add(TRAY_GAME_BASE + int(i), g.name + (g.running ? "   (running now)" : ""), 1);
        it->checked = g.selected; it->key = g.key;
    }
    sep(1);
    add(TRAY_CHOOSER, "Choose game...", 1);
    add(TRAY_OPEN_UI, "Open full UI");
    add(TRAY_STATUS, "Status");
    sep(0);
    add(TRAY_STOP, "STOP (ease to a hold, stop following)");
    add(TRAY_ESTOP, "E-STOP (COM:STOP now)");
    sep(0);
    add(TRAY_QUIT, "Quit rig software");
    return m;
}

// The game of a menu command ("" when the command is not a game entry).
inline std::string tray_menu_game(const std::vector<TrayMenuItem>& m, int id) {
    for (const auto& i : m) if (i.id == id && !i.key.empty()) return i.key;
    return std::string();
}

}  // namespace eng
