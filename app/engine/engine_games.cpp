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

    for (const auto& g : m_games.games())
        m_log.write("games", "%s \"%s\" (%s %s%s) from %s", g.key.c_str(), g.name.c_str(), g.kind.c_str(), g.isGame() ? ("id " + std::to_string(g.game_id)).c_str() : "",
                    g.packaged ? (", package " + g.version).c_str() : ", folder", g.file.c_str());
    for (const auto& pr : m_games.problems()) m_log.write("games", "SKIPPED %s: %s", pr.path.c_str(), pr.error.c_str());
    for (const auto& pr : m_plugin_skips) m_log.write("games", "not loaded %s: %s", pr.path.c_str(), pr.error.c_str());
    m_log.write("games", "%d game(s) / input plugin(s) from packages, %d skipped; the default game: %s", int(m_games.games().size()),
                int(m_games.problems().size()), m_default_game.empty() ? "(none)" : m_default_game.c_str());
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

std::string EngineCore::defaultGameKey() const { return m_default_game; }

cJSON* EngineCore::gameListJson() const {
    int active = -1; uint32_t active_game = 0;
    { std::lock_guard<std::mutex> g(m_info_lock); active = m_active_plugin; active_game = m_active_game; }
    std::set<std::string> running;
    {
        HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
        if (snap != INVALID_HANDLE_VALUE) {
            PROCESSENTRY32W pe; pe.dwSize = sizeof(pe);
            for (BOOL ok = Process32FirstW(snap, &pe); ok; ok = Process32NextW(snap, &pe)) running.insert(lower(narrow(pe.szExeFile)));
            CloseHandle(snap);
        }
    }
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "format_version", games::kVersion);
    cJSON_AddStringToObject(o, "package_ext", games::kPackageExt);
    cJSON_AddStringToObject(o, "default_game", m_default_game.c_str());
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
        cJSON_AddBoolToObject(x, "default", g.key == m_default_game);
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
        cJSON_AddBoolToObject(x, "active", int(i) == active); cJSON_AddBoolToObject(x, "default", p.game_key == m_default_game);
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
    cJSON_AddNumberToObject(o, "active_game", active_game);
    return o;
}

}  // namespace eng
