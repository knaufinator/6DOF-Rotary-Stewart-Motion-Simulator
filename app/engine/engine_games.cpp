// Game plugin packages in the engine (game_catalog.h, docs/GAME_PLUGIN_FORMAT.md, docs/ADDING_A_GAME.md).
//
// At the start: every *.simgame package (and unpacked package folder) of the shipped plugins folder (<exe_dir>\plugins) and the
// user's (<data_dir>\plugins) is read and extracted into <data_dir>\plugin-cache, the loose DLLs of both folders load as they
// always did (legacy) unless a package brings a DLL of the same file name, each package's DLL loads from its cache folder, and
// each game gets its profile (its package's default when new). Nothing here touches the board: the profile handshake, the
// game tag of every sample and every safety check are the ones of build 43 / APP48, unchanged.
#include "engine_core.h"
#include "game_loader.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <tlhelp32.h>
#include <shellapi.h>
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

namespace fs = std::filesystem;

namespace eng {

namespace {
std::string lower(std::string s) { for (auto& c : s) c = char(tolower((unsigned char)c)); return s; }
std::string session_path(const EngineOptions& o) {
    fs::path sp(widen(o.settings.session_file));
    if (sp.is_relative()) sp = fs::path(widen(o.paths.exe_dir)) / sp;
    return narrow(sp.wstring());
}
cJSON* read_json(const std::string& path) {
    std::ifstream f(fs::path(widen(path)), std::ios::binary); if (!f) return nullptr;
    std::stringstream ss; ss << f.rdbuf(); return cJSON_Parse(ss.str().c_str());
}
std::string jstr_of(cJSON* o, const char* k) { cJSON* v = o ? cJSON_GetObjectItem(o, k) : nullptr; return cJSON_IsString(v) ? v->valuestring : std::string(); }
const char* strarg_c(cJSON* a, const char* k) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return cJSON_IsString(v) ? v->valuestring : nullptr; }
Reply ok_of(cJSON* o) { Reply r; char* t = o ? cJSON_PrintUnformatted(o) : nullptr; r.result = t ? t : "{}"; if (t) cJSON_free(t); if (o) cJSON_Delete(o); return r; }
Reply err_of(const char* code, const std::string& msg) { Reply r; r.ok = false; r.code = code; r.error = msg; return r; }
}  // namespace

void EngineCore::loadGames() {
    const Paths& P = m_opt.paths;
    std::vector<std::pair<std::string, std::string>> dirs = {{P.plugin_dir, "shipped"}};
    if (!P.user_plugin_dir.empty() && lower(P.user_plugin_dir) != lower(P.plugin_dir)) dirs.push_back({P.user_plugin_dir, "user"});
    games::LoadResult lr = games::load_into(m_plugins, m_games, dirs, P.plugin_cache_dir);   // game_loader.cpp
    m_plugin_skips = lr.skipped;
    m_game_plugin = lr.game_plugin;

    // The profiles: a new game starts from its package's default (else the generic cue set); the plugin's parameters fill in.
    m_profiles.setDefaults([this](uint16_t game, const std::string& key, const std::string& name, gp::GameProfile& out) {
        return gameDefaultProfile(game, key, name, out);
    });
    m_profiles.setDir(P.profile_dir);
    for (auto& p : m_plugins.plugins()) {
        if (!p.valid || !p.game_id) continue;
        gp::GameProfile g = m_profiles.ensure(p.game_id, p.game_key, p.game_name);
        bool add = false;
        for (const auto& pv : p.param_values) if (!g.plugin_params.count(pv.name)) { g.plugin_params[pv.name] = pv.value; add = true; }
        std::string e;
        if (add && !m_profiles.put(g, e)) m_log.write("profile", "%s: %s", g.key.c_str(), e.c_str());
        if (!m_profiles.save(p.game_id, e)) m_log.write("profile", "save %s: %s", g.key.c_str(), e.c_str());
    }

    // The game the rig follows when none was chosen: the session recipe's "game", else (an older recipe) the game of its
    // "plugin", else the first game found.
    m_default_game.clear();
    m_legacy_rate = 100.0f;
    if (cJSON* r = read_json(session_path(m_opt))) {
        const std::string gk = jstr_of(r, "game"), pl = jstr_of(r, "plugin");
        if (cJSON* pr = cJSON_GetObjectItem(r, "plugin_rate")) if (cJSON_IsNumber(pr) && pr->valuedouble >= 1 && pr->valuedouble <= 1000) m_legacy_rate = float(pr->valuedouble);
        cJSON_Delete(r);
        { float r0 = 0; if (!gk.empty() && gamePluginByKey(gk, r0) >= 0) m_default_game = gk; }
        if (m_default_game.empty() && !pl.empty())
            for (const auto& p : m_plugins.plugins()) { const char* pn = p.info ? p.info->name : nullptr; if (p.valid && p.game_id && pn && strstr(pn, pl.c_str())) { m_default_game = p.game_key; break; } }
    }
    if (m_default_game.empty()) for (const auto& g : m_games.games()) if (g.isGame() && m_game_plugin.count(g.key)) { m_default_game = g.key; break; }
    // The driver's own choice (tray / chooser / game_activate, engine_settings.json "game") comes first when that game is still
    // installed; a choice of a game that is gone is kept in the file (it comes back with its package) but not used.
    m_chosen_game.clear();
    if (!m_opt.settings.game.empty()) {
        float r0 = 0;
        if (gamePluginByKey(m_opt.settings.game, r0) >= 0) { m_chosen_game = m_opt.settings.game; m_default_game = m_chosen_game; }
        else m_log.write("games", "the chosen game \"%s\" is not installed now: the default game is used", m_opt.settings.game.c_str());
    }

    for (const auto& g : m_games.games())
        m_log.write("games", "%s \"%s\" (%s %s%s) from %s", g.key.c_str(), g.name.c_str(), g.kind.c_str(), g.isGame() ? ("id " + std::to_string(g.game_id)).c_str() : "",
                    g.packaged ? (", package " + g.version).c_str() : ", folder", g.file.c_str());
    for (const auto& pr : m_games.problems()) m_log.write("games", "SKIPPED %s: %s", pr.path.c_str(), pr.error.c_str());
    for (const auto& pr : m_plugin_skips) m_log.write("games", "not loaded %s: %s", pr.path.c_str(), pr.error.c_str());
    m_log.write("games", "%d game(s) / input plugin(s) from packages, %d skipped; the default game: %s%s", int(m_games.games().size()),
                int(m_games.problems().size()), m_default_game.empty() ? "(none)" : m_default_game.c_str(), m_chosen_game.empty() ? " (no game chosen yet)" : " (chosen)");
}

std::vector<games::CueModeParam> EngineCore::cueModeParams(uint32_t game) const {
    const games::GameManifest* g = game ? m_games.byId(uint16_t(game)) : nullptr;
    if (g && m_game_plugin.count(g->key)) return g->cue_mode_params_given ? g->cue_mode_params : games::default_cue_mode_params();
    return games::legacy_cue_mode_params(uint16_t(game));   // a loose plugin's own game (no package): the rules of before
}

bool EngineCore::gameDefaultProfile(uint16_t game, const std::string& key, const std::string& name, gp::GameProfile& out) const {
    const games::GameManifest* g = m_games.byId(game);
    std::string err;
    if (g && g->key == key && m_game_plugin.count(key) && games::default_profile(*g, out, err)) return true;
    // A loose plugin that declares a game but has no package (an install without the packages): the defaults of before
    // (gp::defaults_for: the compiled AC / iRacing values for ids 1 / 2, else the generic cue set), so nothing changes there.
    out = gp::defaults_for(game, key, name);
    return true;
}

int EngineCore::gamePlugin(const games::GameManifest& g) const { auto it = m_game_plugin.find(g.key); return it == m_game_plugin.end() ? -1 : it->second; }

// The plugin index and rate of a game: its package's, else a loose plugin that declares the game itself (plugin_game.h, the
// old way: at the session recipe's plugin_rate). -1 = no such game.
int EngineCore::gamePluginByKey(const std::string& key, float& rate) const {
    if (const games::GameManifest* g = m_games.byKey(key)) {
        if (!g->isGame()) return -1;
        rate = g->plugin_rate; return gamePlugin(*g);
    }
    const auto& ps = m_plugins.plugins();
    for (size_t i = 0; i < ps.size(); ++i) if (ps[i].valid && ps[i].game_id && ps[i].package.empty() && ps[i].game_key == key) { rate = m_legacy_rate; return int(i); }
    return -1;
}

bool EngineCore::activateGame(const std::string& key, std::string& err, int* idx_out) {
    float rate = 100.0f;
    const int idx = gamePluginByKey(key, rate);
    if (idx < 0) { err = "no game \"" + key + "\" (game_list)"; return false; }
    if (idx_out) *idx_out = idx;
    if (m_plugins.activeIndex() == idx) return true;
    return activatePlugin(idx, rate, err);
}

std::string EngineCore::defaultGameKey() const { std::lock_guard<std::mutex> g(m_info_lock); return m_default_game; }
std::string EngineCore::chosenGameKey() const { std::lock_guard<std::mutex> g(m_info_lock); return m_chosen_game; }
bool EngineCore::gameEverChosen() const { return !chosenGameKey().empty(); }

std::set<std::string> EngineCore::runningProcesses() const {
    { std::lock_guard<std::mutex> g(m_info_lock); if (m_fake_procs_on) return m_fake_procs; }
    std::set<std::string> running;
    HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snap != INVALID_HANDLE_VALUE) {
        PROCESSENTRY32W pe; pe.dwSize = sizeof(pe);
        for (BOOL ok = Process32FirstW(snap, &pe); ok; ok = Process32NextW(snap, &pe)) running.insert(lower(narrow(pe.szExeFile)));
        CloseHandle(snap);
    }
    return running;
}

std::vector<GameEntry> EngineCore::gameEntries(bool with_running) const {
    int active = -1; std::string def;
    { std::lock_guard<std::mutex> g(m_info_lock); active = m_active_plugin; def = m_default_game; }
    const std::set<std::string> running = with_running ? runningProcesses() : std::set<std::string>();
    const auto& ps = m_plugins.plugins();
    // the rig is set to: the active plugin's game, else the chosen / default one (what the next Start activates)
    const std::string sel = (active >= 0 && size_t(active) < ps.size() && ps[size_t(active)].valid && ps[size_t(active)].game_id) ? ps[size_t(active)].game_key : def;
    std::vector<GameEntry> v;
    std::set<std::string> seen;
    for (const auto& g : m_games.games()) {
        if (!g.isGame() || gamePlugin(g) < 0) continue;   // a game whose plugin did not load cannot be chosen (Games page says why)
        GameEntry e; e.key = g.key; e.name = g.name.empty() ? g.key : g.name; e.selected = g.key == sel;
        for (const auto& n : g.processes) if (running.count(lower(n))) e.running = true;
        v.push_back(e); seen.insert(g.key);
    }
    for (const auto& p : ps) {   // a loose plugin that declares its own game (no package: no process names known)
        if (!p.valid || !p.game_id || !p.package.empty() || p.game_key.empty() || seen.count(p.game_key)) continue;
        GameEntry e; e.key = p.game_key; e.name = p.game_name.empty() ? p.game_key : p.game_name; e.selected = p.game_key == sel;
        v.push_back(e); seen.insert(p.game_key);
    }
    return v;
}

std::string EngineCore::selectedGameName() const {
    for (const auto& e : gameEntries(false)) if (e.selected) return e.name;
    return std::string();
}

bool EngineCore::rigFollowing() const {
    const TrayState t = tray_state_of(m_link.status());
    if (t == TrayState::Streaming || t == TrayState::Holding || m_motion.load()) return true;
    RigModel& R = const_cast<RigModel&>(m_rig);
    std::lock_guard<std::mutex> g(R.lock);
    return R.arming;
}

bool EngineCore::foregroundBusy(std::string& why) const {
    { std::lock_guard<std::mutex> g(m_info_lock);
      if (m_fake_fg >= 0) { why = m_fake_fg ? "a game is in front (test seam)" : ""; return m_fake_fg == 1; } }
    QUERY_USER_NOTIFICATION_STATE q;
    if (SUCCEEDED(SHQueryUserNotificationState(&q)) && (q == QUNS_BUSY || q == QUNS_RUNNING_D3D_FULL_SCREEN || q == QUNS_PRESENTATION_MODE)) {
        why = "a full-screen program is in front"; return true;
    }
    HWND fg = GetForegroundWindow();
    if (!fg) return false;
    DWORD pid = 0; GetWindowThreadProcessId(fg, &pid);
    if (pid) {
        HANDLE h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid);
        if (h) {
            wchar_t buf[MAX_PATH]; DWORD n = MAX_PATH;
            std::string exe;
            if (QueryFullProcessImageNameW(h, 0, buf, &n)) exe = lower(narrow(fs::path(buf).filename().wstring()));
            CloseHandle(h);
            if (!exe.empty()) for (const auto& g : m_games.games()) for (const auto& p : g.processes) if (lower(p) == exe) { why = (g.name.empty() ? g.key : g.name) + " is in front"; return true; }
        }
    }
    // a window that covers its whole monitor (a borderless full-screen game), not the desktop itself
    wchar_t cls[64] = {}; GetClassNameW(fg, cls, 63);
    if (wcscmp(cls, L"Progman") && wcscmp(cls, L"WorkerW") && wcscmp(cls, L"Shell_TrayWnd")) {
        RECT wr; MONITORINFO mi; mi.cbSize = sizeof(mi);
        if (GetWindowRect(fg, &wr) && GetMonitorInfoW(MonitorFromWindow(fg, MONITOR_DEFAULTTONEAREST), &mi) &&
            wr.left <= mi.rcMonitor.left && wr.top <= mi.rcMonitor.top && wr.right >= mi.rcMonitor.right && wr.bottom >= mi.rcMonitor.bottom) {
            why = "a full-screen program is in front"; return true;
        }
    }
    return false;
}

bool EngineCore::chooserAtStart(std::string& why) const {
    if (gameEverChosen()) { why = "a game was chosen before"; return false; }
    if (gameEntries(false).empty()) { why = "no game is installed"; return false; }
    if (rigFollowing()) { why = "the rig is following"; return false; }
    std::string w;
    if (foregroundBusy(w)) { why = w; return false; }
    why = "no game was ever chosen";
    return true;
}

std::string EngineCore::takeGameNote() { std::lock_guard<std::mutex> g(m_info_lock); std::string t; t.swap(m_game_note); return t; }

std::string EngineCore::choiceWords(const Reply& r, const std::string& name) {
    if (r.ok) return "The rig is set to " + name + ".";
    if (r.code == "TIMEOUT" || r.code == "BUSY") return "The rig software is busy right now: choose the game again in a moment.";
    if (r.code == "SHUTDOWN") return "The rig software is closing.";
    return r.error;
}

// game_activate: the API's, the tray menu's and the chooser's one path. Never while the rig follows (a switch would end the run
// in hand); the choice is stored at once (engine_settings.json "game") and is the game of the next Start after a restart.
Reply EngineCore::chooseGame(const std::string& key, const std::string& source) {
    float r0 = 0;
    if (gamePluginByKey(key, r0) < 0) return err_of("REFUSED", "no game \"" + key + "\" (game_list)");
    std::string name = key;
    for (const auto& e : gameEntries(false)) if (e.key == key) name = e.name;
    if (rigFollowing()) {
        m_log.write("games", "choice of %s from %s refused: the rig is following", key.c_str(), source.c_str());
        return err_of("REFUSED", "The rig is following the game: press STOP first, then choose " + name + ".");
    }
    std::string err; int idx = -1;
    if (!activateGame(key, err, &idx)) return err_of("REFUSED", name + " could not be started: " + err);
    { std::lock_guard<std::mutex> g(m_info_lock); m_chosen_game = key; m_default_game = key; }
    bool saved = true;
    if (m_opt.settings.game != key) {
        Settings& st = const_cast<Settings&>(m_opt.settings);
        st.game = key;   // kept in memory even when the file cannot be written (said in the reply and the log)
        std::string e;
        if (!save_settings(m_opt.paths.settings_file, st, e)) { saved = false; m_log.write("games", "the choice could not be stored: %s", e.c_str()); }
    }
    m_log.write("games", "the rig is set to %s (%s, from %s)%s", key.c_str(), name.c_str(), source.c_str(), saved ? "" : "; NOT stored");
    if (m_on_state) m_on_state(trayState());   // the tray's tooltip names the game
    cJSON* o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "key", key.c_str()); cJSON_AddStringToObject(o, "name", name.c_str());
    cJSON_AddNumberToObject(o, "plugin", idx); cJSON_AddNumberToObject(o, "game", m_plugins.activeGame());
    cJSON_AddBoolToObject(o, "stored", saved);
    return ok_of(o);
}

// Core thread (housekeeping, every 3 s): another game than the rig's runs, and the rig's own does not: ONE quiet note per pair
// (that game, the rig's game) until that game ends. Never a switch.
void EngineCore::gameWatch(bool now) {
    const double t = qpc_seconds();
    if (!now && t - m_game_watch_t < 3.0) return;
    m_game_watch_t = t;
    const std::vector<GameEntry> es = gameEntries();
    const GameEntry* sel = nullptr;
    for (const auto& e : es) if (e.selected) sel = &e;
    std::set<std::string> still;
    std::string note;
    for (const auto& e : es) {
        if (!e.running || (sel && e.key == sel->key)) continue;
        const std::string pair = e.key + ">" + (sel ? sel->key : std::string());
        still.insert(pair);
        if (sel && sel->running) continue;   // the rig's own game runs too: nothing to say
        std::lock_guard<std::mutex> g(m_info_lock);
        if (m_game_noted.count(pair)) continue;
        m_game_noted.insert(pair);
        if (note.empty()) note = e.name + " is running; the rig is set to " + (sel ? sel->name : std::string("no game")) + ". Right-click the rig icon to change.";
    }
    bool notify = true;
    { std::lock_guard<std::mutex> g(m_rig.lock); notify = m_rig.settings.notify; }
    {
        std::lock_guard<std::mutex> g(m_info_lock);
        for (auto it = m_game_noted.begin(); it != m_game_noted.end();) it = still.count(*it) ? std::next(it) : m_game_noted.erase(it);
        if (!note.empty()) { m_game_notes.push_back(note); if (notify) m_game_note = note; }
    }
    if (!note.empty()) {
        m_log.write("games", "note: %s (no switch: the driver chooses)", note.c_str());
        if (notify && m_on_state) m_on_state(trayState());
    }
}

// TEST ONLY (--test-seams): debug_games {processes: [exe...] | null, foreground: "free" | "busy" | "real", watch: true} fakes the
// process detection / the foreground check and runs the watch now; it answers the entries and every note given. debug_tray
// {menu: true} the tray menu as drawn; {command: id} a menu command through the menu's own mapping (a game entry: game_activate's
// path); {chooser: true} whether the chooser would open by itself at a start now, and why.
Reply EngineCore::gameSeams(const std::string& cmd, cJSON* a) {
    if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off");
    auto entries_json = [&](cJSON* o) {
        cJSON* l = cJSON_AddArrayToObject(o, "games");
        for (const auto& e : gameEntries()) {
            cJSON* x = cJSON_CreateObject();
            cJSON_AddStringToObject(x, "key", e.key.c_str()); cJSON_AddStringToObject(x, "name", e.name.c_str());
            cJSON_AddBoolToObject(x, "running", e.running); cJSON_AddBoolToObject(x, "selected", e.selected);
            cJSON_AddItemToArray(l, x);
        }
    };
    cJSON* o = cJSON_CreateObject();
    if (cmd == "debug_games") {
        if (cJSON* p = a ? cJSON_GetObjectItem(a, "processes") : nullptr) {
            std::lock_guard<std::mutex> g(m_info_lock);
            // the first fake list: forget what the real detection noted before it (a game may really run on the test PC)
            if (cJSON_IsArray(p) && !m_fake_procs_on) { m_game_noted.clear(); m_game_notes.clear(); m_game_note.clear(); }
            m_fake_procs.clear(); m_fake_procs_on = cJSON_IsArray(p);
            if (m_fake_procs_on) for (cJSON* x = p->child; x; x = x->next) if (cJSON_IsString(x)) m_fake_procs.insert(lower(x->valuestring));
        }
        if (const char* f = strarg_c(a, "foreground")) { std::lock_guard<std::mutex> g(m_info_lock); m_fake_fg = !strcmp(f, "busy") ? 1 : !strcmp(f, "free") ? 0 : -1; }
        if (a && cJSON_IsTrue(cJSON_GetObjectItem(a, "watch"))) gameWatch(true);
        entries_json(o);
        cJSON* n = cJSON_AddArrayToObject(o, "notes");
        { std::lock_guard<std::mutex> g(m_info_lock); for (const auto& s : m_game_notes) cJSON_AddItemToArray(n, cJSON_CreateString(s.c_str())); }
        cJSON_AddStringToObject(o, "chosen", chosenGameKey().c_str());
        cJSON_AddStringToObject(o, "settings_game", m_opt.settings.game.c_str());
        return ok_of(o);
    }
    // debug_tray
    const std::vector<TrayMenuItem> menu = build_tray_menu(gameEntries());
    cJSON* ml = cJSON_AddArrayToObject(o, "menu");
    for (const auto& it : menu) {
        cJSON* x = cJSON_CreateObject();
        cJSON_AddNumberToObject(x, "id", it.id); cJSON_AddStringToObject(x, "text", it.text.c_str()); cJSON_AddNumberToObject(x, "level", it.level);
        cJSON_AddBoolToObject(x, "submenu", it.submenu); cJSON_AddBoolToObject(x, "separator", it.separator);
        cJSON_AddBoolToObject(x, "checked", it.checked); cJSON_AddBoolToObject(x, "disabled", it.disabled); cJSON_AddStringToObject(x, "key", it.key.c_str());
        cJSON_AddItemToArray(ml, x);
    }
    cJSON_AddStringToObject(o, "tooltip", tooltip().c_str());
    if (cJSON* c = a ? cJSON_GetObjectItem(a, "command") : nullptr; cJSON_IsNumber(c)) {
        const std::string key = tray_menu_game(menu, c->valueint);
        if (key.empty()) { cJSON_Delete(o); return err_of("BAD_ARGS", "debug_tray: command " + std::to_string(c->valueint) + " is not a game entry of the menu"); }
        std::string name = key; for (const auto& it : menu) if (it.key == key) name = it.text.substr(0, it.text.find("   ("));
        const Reply r = chooseGame(key, "tray");
        cJSON_AddStringToObject(o, "key", key.c_str());
        cJSON_AddBoolToObject(o, "activated", r.ok);
        cJSON_AddStringToObject(o, "words", choiceWords(r, name).c_str());
    }
    if (a && cJSON_IsTrue(cJSON_GetObjectItem(a, "chooser"))) {
        std::string why; const bool show = chooserAtStart(why);
        cJSON_AddBoolToObject(o, "chooser_at_start", show); cJSON_AddStringToObject(o, "chooser_why", why.c_str());
    }
    return ok_of(o);
}

cJSON* EngineCore::gameListJson() const {
    int active = -1; uint32_t active_game = 0; std::string def, chosen;
    { std::lock_guard<std::mutex> g(m_info_lock); active = m_active_plugin; active_game = m_active_game; def = m_default_game; chosen = m_chosen_game; }
    const std::set<std::string> running = runningProcesses();
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "format_version", games::kVersion);
    cJSON_AddStringToObject(o, "package_ext", games::kPackageExt);
    cJSON_AddStringToObject(o, "default_game", def.c_str());
    cJSON_AddStringToObject(o, "chosen_game", chosen.c_str());   // "" never chosen (the chooser is offered once at start)
    {   // the game the rig is set to (the tray's check mark)
        std::string sel; for (const auto& e : gameEntries(false)) if (e.selected) sel = e.key;
        cJSON_AddStringToObject(o, "selected_game", sel.c_str());
    }
    cJSON* gl = cJSON_AddArrayToObject(o, "games");
    std::set<int> listed;
    const auto& ps = m_plugins.plugins();
    for (const auto& g : m_games.games()) {
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "key", g.key.c_str()); cJSON_AddStringToObject(x, "name", g.name.c_str());
        cJSON_AddStringToObject(x, "kind", g.kind.c_str());
        cJSON_AddNumberToObject(x, "game_id", g.game_id);
        cJSON_AddStringToObject(x, "version", g.version.c_str());
        cJSON_AddStringToObject(x, "source", g.source.c_str());
        cJSON_AddStringToObject(x, "file", g.file.c_str());
        cJSON_AddBoolToObject(x, "packaged", g.packaged);
        int idx = gamePlugin(g);
        if (idx < 0 && !g.isGame()) for (size_t i = 0; i < ps.size(); ++i) if (ps[i].package == g.file) idx = int(i);
        if (idx >= 0) listed.insert(idx);
        cJSON* pl = cJSON_AddObjectToObject(x, "plugin");
        cJSON_AddStringToObject(pl, "name", idx >= 0 ? m_plugins.pluginName(idx) : g.plugin_name.c_str());
        cJSON_AddStringToObject(pl, "file", g.plugin_file.c_str());
        cJSON_AddNumberToObject(pl, "index", idx);
        cJSON_AddBoolToObject(pl, "stream", idx >= 0 && ps[size_t(idx)].fn_stream_read != nullptr);
        cJSON_AddNumberToObject(pl, "rate_hz", g.plugin_rate);
        cJSON* pr = cJSON_AddArrayToObject(x, "processes");
        bool run = false;
        for (const auto& n : g.processes) { cJSON_AddItemToArray(pr, cJSON_CreateString(n.c_str())); if (running.count(lower(n))) run = true; }
        cJSON_AddBoolToObject(x, "running", run);
        cJSON_AddBoolToObject(x, "own_default_profile", !g.default_profile.empty());
        cJSON_AddStringToObject(x, "session", g.session.c_str());
        cJSON_AddBoolToObject(x, "active", idx >= 0 && idx == active);
        cJSON_AddBoolToObject(x, "default", g.key == def);
        cJSON_AddItemToArray(gl, x);
    }
    // A loose plugin that declares its own game (plugin_game.h, the old way) is a game too.
    for (size_t i = 0; i < ps.size(); ++i) {
        const PluginInstance& p = ps[i];
        if (listed.count(int(i)) || !p.valid || !p.game_id || !p.package.empty()) continue;
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "key", p.game_key.c_str()); cJSON_AddStringToObject(x, "name", p.game_name.c_str());
        cJSON_AddStringToObject(x, "kind", "game"); cJSON_AddNumberToObject(x, "game_id", p.game_id);
        cJSON_AddStringToObject(x, "version", ""); cJSON_AddStringToObject(x, "source", "loose plugin");
        cJSON_AddStringToObject(x, "file", p.filepath.c_str()); cJSON_AddBoolToObject(x, "packaged", false);
        cJSON* pl = cJSON_AddObjectToObject(x, "plugin");
        cJSON_AddStringToObject(pl, "name", m_plugins.pluginName(int(i))); cJSON_AddStringToObject(pl, "file", p.filename.c_str());
        cJSON_AddNumberToObject(pl, "index", double(i)); cJSON_AddBoolToObject(pl, "stream", p.fn_stream_read != nullptr);
        cJSON_AddArrayToObject(x, "processes"); cJSON_AddBoolToObject(x, "running", false);
        cJSON_AddBoolToObject(x, "own_default_profile", false); cJSON_AddStringToObject(x, "session", "");
        cJSON_AddBoolToObject(x, "active", int(i) == active); cJSON_AddBoolToObject(x, "default", p.game_key == def);
        cJSON_AddItemToArray(gl, x);
    }
    cJSON* lo = cJSON_AddArrayToObject(o, "loose_plugins");   // legacy DLLs loaded without a package
    for (size_t i = 0; i < ps.size(); ++i) {
        const PluginInstance& p = ps[i];
        if (!p.valid || !p.package.empty()) continue;
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "name", m_plugins.pluginName(int(i))); cJSON_AddStringToObject(x, "file", p.filepath.c_str());
        cJSON_AddNumberToObject(x, "index", double(i)); cJSON_AddNumberToObject(x, "game_id", p.game_id);
        cJSON_AddItemToArray(lo, x);
    }
    cJSON* sk = cJSON_AddArrayToObject(o, "skipped");
    for (const auto* v : {&m_games.problems(), &m_plugin_skips})
        for (const auto& pr : *v) {
            cJSON* x = cJSON_CreateObject();
            cJSON_AddStringToObject(x, "file", pr.path.c_str());
            cJSON_AddStringToObject(x, "name", narrow(fs::path(widen(pr.path)).filename().wstring()).c_str());
            cJSON_AddStringToObject(x, "reason", pr.error.c_str());
            cJSON_AddItemToArray(sk, x);
        }
    cJSON* dl = cJSON_AddArrayToObject(o, "dirs");
    for (const auto& d : m_games.dirs()) cJSON_AddItemToArray(dl, cJSON_CreateString(d.c_str()));
    cJSON_AddStringToObject(o, "cache_dir", m_opt.paths.plugin_cache_dir.c_str());
    cJSON_AddStringToObject(o, "user_dir", m_opt.paths.user_plugin_dir.c_str());   // where a driver drops a .simgame (the Games page's button)
    cJSON_AddNumberToObject(o, "active_game", active_game);
    return o;
}

}  // namespace eng
