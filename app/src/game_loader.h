#pragma once
// Game plugin packages into a PluginManager (game_catalog.h, docs/GAME_PLUGIN_FORMAT.md): shared by the engine
// (engine_games.cpp) and the legacy app (app.cpp), so both load the same packages the same way.
//
//   1. every package / unpacked package folder of the plugins folders (Catalog::scan, extracted into cache_root)
//   2. the loose DLLs of the same folders (the old way, still loaded) except an old copy of a DLL that a package brings
//   3. each package's DLL from its cache folder, checked against its manifest (plugin name; a DLL's own game export must agree)
//      and, for a game, bound to it: the plugin's samples carry the package's game id (as a plugin_game.h export did)
// A package that fails any step is skipped with its reason (Catalog::problems); nothing here stops the caller.
#include "game_catalog.h"
#include "plugin_manager.h"
#include <map>
#include <string>
#include <vector>

namespace games {

struct LoadResult {
    std::vector<Problem> skipped;           // loose DLLs not loaded (a package's copy is) or that did not load, with the reason
    std::map<std::string, int> game_plugin; // game key -> plugin index
};

LoadResult load_into(PluginManager& pm, Catalog& cat, const std::vector<std::pair<std::string, std::string>>& dirs, const std::string& cache_root);

}  // namespace games
