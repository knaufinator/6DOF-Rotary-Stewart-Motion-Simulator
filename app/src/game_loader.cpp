// Game plugin packages into a PluginManager (game_loader.h).
#include "game_loader.h"
#include <cstring>
#include <set>

namespace games {

LoadResult load_into(PluginManager& pm, Catalog& cat, const std::vector<std::pair<std::string, std::string>>& dirs, const std::string& cache_root) {
    LoadResult r;
    cat.scan(dirs, cache_root);
    cat.pruneCache(cache_root);   // the folders of packages no longer there (before any DLL of this start loads)
    // The loose DLLs (the old way: still loaded) except those a package brings (an old copy left beside the package).
    const std::set<std::string> claimed = cat.claimedDlls();
    for (const auto& d : dirs) {
        std::vector<std::string> skipped;
        pm.scanDirectory(d.first, claimed, &skipped);
        for (const auto& s : skipped) r.skipped.push_back({s, "an older loose copy of a plugin that a package brings: not loaded (the package's copy is)"});
    }
    // Each package: its DLL from the cache (or an installed plugin by name), the plugin bound to its game.
    const std::vector<games::GameManifest> list = cat.games();
    for (const auto& g : list) {
        int idx = -1;
        if (!g.plugin_file.empty()) {
            idx = pm.loadFile(g.pluginPath());
            if (idx < 0) for (int i = 0; i < pm.pluginCount(); ++i) if (pm.plugins()[size_t(i)].filepath == g.pluginPath()) idx = i;
            if (idx < 0) { cat.refuse(g.key, "its plugin could not be loaded"); continue; }
            const PluginInstance& p = pm.plugins()[size_t(idx)];
            if (!p.valid) { pm.plugins()[size_t(idx)].package = g.file; cat.refuse(g.key, "its plugin " + g.plugin_file + " did not load: " + p.load_error); continue; }
            if (!g.plugin_name.empty() && g.plugin_name != pm.pluginName(idx)) {
                cat.refuse(g.key, "its DLL is the plugin \"" + std::string(pm.pluginName(idx)) + "\", game.json names \"" + g.plugin_name + "\""); continue;
            }
        } else {
            for (int i = 0; i < pm.pluginCount() && idx < 0; ++i) {
                const char* pn = pm.pluginName(i);
                if (pm.plugins()[size_t(i)].valid && pn && strstr(pn, g.plugin_name.c_str())) idx = i;
            }
            if (idx < 0) { cat.refuse(g.key, "the plugin \"" + g.plugin_name + "\" it uses is not installed"); continue; }
        }
        PluginInstance& p = pm.plugins()[size_t(idx)];
        if (g.isGame()) {
            if (p.dll_game_id && (p.dll_game_id != g.game_id || p.dll_game_key != g.key)) {
                cat.refuse(g.key, "its plugin declares game " + std::to_string(p.dll_game_id) + " " + p.dll_game_key + ", game.json says " + std::to_string(g.game_id) + " " + g.key);
                continue;
            }
            bool taken = false;
            for (const auto& kv : r.game_plugin) if (kv.second == idx) { cat.refuse(g.key, "its plugin already feeds the game " + kv.first); taken = true; break; }
            if (taken) continue;
            gp::GameProfile d; std::string err;
            if (!default_profile(g, d, err)) { cat.refuse(g.key, err); continue; }
            p.game_id = g.game_id; p.game_key = g.key; p.game_name = g.name;   // the tag of its samples (as a plugin_game.h export)
            r.game_plugin[g.key] = idx;
        }
        p.package = g.file;
    }
    // Plugins that did not load at all (loose DLLs): reported with their reason.
    for (const auto& p : pm.plugins()) if (!p.valid && p.package.empty()) r.skipped.push_back({p.filepath, p.load_error.empty() ? "did not load" : p.load_error});

    return r;
}

}  // namespace games
