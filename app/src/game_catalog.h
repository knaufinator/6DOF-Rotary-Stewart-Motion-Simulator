#pragma once
/*
 * Game plugin packages (docs/GAME_PLUGIN_FORMAT.md, docs/ADDING_A_GAME.md): a game is ONE file dropped into a plugins folder,
 * found by the engine at its start. No compiled-in game list.
 *
 *   <plugins dir>\<name>.simgame    a plain zip file (entries STORED, no compression) with a fixed layout:
 *       game.json                    the manifest (format "stewart-game", version 1)
 *       <plugin>.dll                 the precompiled input plugin (its SHA-256 is in the manifest, checked before loading)
 *       profile.json                 optional: the game's default profile (format "stewart-game-profile", game_profile.h)
 *       session.json                 optional: the game's own session recipe (format "stewart-engine-session")
 *       anything else the plugin needs (extracted beside the DLL)
 *   <plugins dir>\<name>\game.json  the same, unpacked (a folder: for developing a package)
 *
 * A package is extracted into <cache>\<key>-<version>-<hash of the package> (a new folder whenever the package changes) and its
 * DLL loaded from there. The manifest says which plugin feeds the game, at which rate, which plugin parameters follow the
 * profile's cue mode, how the game is recognised (process names, reported only), and which default profile and session it
 * starts from. It carries NO board-relevant value of its own: the cue set the board verifies by digest is the profile's,
 * unchanged. The game id travels with every sample exactly as a plugin's own game export (plugin_game.h) did; a plugin that
 * exports a game must agree with its manifest, else the package is refused.
 *
 * kind "game": a game (id, key, name, profile). kind "input": a plain input plugin without a game of its own (test signal,
 * sine, manual sliders, SimTools UDP): loaded as a loose DLL always was (its samples carry no game; a profile board refuses them).
 *
 * Parsing, checking and extracting only: no DLL is loaded here (the engine binds packages to the plugins it loads).
 */
#include "game_profile.h"
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace games {

constexpr const char* kFormatName = "stewart-game";
constexpr int kVersion = 1;                         // the package format this engine reads
constexpr const char* kManifestFile = "game.json";
constexpr const char* kPackageExt = ".simgame";

// A plugin parameter that follows the game profile's cue mode (per frame / fixed tick): set before every arm and at every
// activation. Per frame: per_frame, except when keep_below is set and the current value is below it (then it is kept: a
// choice the driver made among the per-frame modes). Applied only when the active plugin declares the parameter.
struct CueModeParam {
    std::string name;
    float fixed_tick = 0, per_frame = 0;
    bool has_keep_below = false;
    float keep_below = 0;
    float value_for(bool fixed, float current) const {
        if (fixed) return fixed_tick;
        if (has_keep_below && current < keep_below) return current;
        return per_frame;
    }
};

struct GameManifest {
    std::string kind = "game";       // "game" | "input"
    std::string dir;                 // the folder its files are in (a package: its cache folder)
    std::string file;                // where it came from: the .simgame file or the folder's game.json
    std::string source;              // which plugins folder ("shipped", "user", ...)
    bool packaged = false;           // a .simgame file (else an unpacked folder)
    std::string package_sha256;      // of the whole .simgame file
    std::string version;             // the package's own version ("1.0.0")
    uint16_t game_id = 0;            // kind game: 1..65535, the tag of every sample and the profile's id (in the board's digest)
    std::string key, name;           // "assetto_corsa" (the profile file's name), "Assetto Corsa"
    std::string plugin_name;         // the plugin's display name (StewartPluginInfo.name; checked when the DLL is loaded)
    std::string plugin_file;         // the plugin DLL's file name in the package / folder ("" = an already loaded plugin by name)
    std::string plugin_sha256;       // lower-case hex SHA-256 of the DLL (required in a package)
    float plugin_rate = 100.0f;      // the rate handed to stewart_plugin_init
    std::map<std::string, float> plugin_params;   // parameter values on top of the default profile's (axis signs, scales ...)
    bool cue_mode_params_given = false;           // false: the built-in rule (raw_emit: per frame 0, fixed tick 1)
    std::vector<CueModeParam> cue_mode_params;
    std::vector<std::string> processes;           // detect.process: executable names of the running game (reported only)
    std::string default_profile;     // resolved path of the default profile ("" = the generic cue set, verified false)
    std::string session;             // resolved path of the game's session recipe ("" = the engine's session_file)
    std::string notes;
    std::string pluginPath() const;  // dir \ plugin_file ("" without a file)
    bool isGame() const { return kind == "game"; }
};

// The built-in rule for a game without its own list (and for a plugin game without a package).
std::vector<CueModeParam> default_cue_mode_params();
// LEGACY ONLY: a loose plugin that declares its game itself and has no package (an install without the packages): the rules
// the engine had compiled in before packages (raw_emit for every plugin; rate_mode for game 2, iRacing). A package's own
// cue_mode_params always win.
std::vector<CueModeParam> legacy_cue_mode_params(uint16_t game_id);

// Parse one manifest. dir = its folder (relative paths in it resolve there). false + err on any problem: a manifest is taken
// whole or not at all.
bool parse_manifest(const std::string& text, const std::string& dir, GameManifest& out, std::string& err);

// The game's default profile: its profile file (checked: same game id and key, the board's refusal rules), else the generic
// cue set (gp::defaults_generic); the manifest's plugin_params on top. false + err when the file is unreadable / refused.
bool default_profile(const GameManifest& m, gp::GameProfile& out, std::string& err);

// ── the container ──
// Every entry of a zip file whose entries are all STORED (method 0), CRC checked, names relative without "..". false + err.
bool read_zip(const std::string& path, std::map<std::string, std::string>& files, std::string& err);
// Write such a zip (the packer's format; tests and tools). false + err.
bool write_zip(const std::string& path, const std::map<std::string, std::string>& files, std::string& err);
std::string sha256_hex(const std::string& data);
bool file_sha256(const std::string& path, std::string& hex);

// Open a package: read it, parse its manifest, extract it into <cache_root>\<key>-<version>-<hash12> (once: a finished folder
// carries a marker and is reused), check the plugin DLL's SHA-256 in the cache against the manifest. false + a plain reason.
bool open_package(const std::string& path, const std::string& cache_root, GameManifest& out, std::string& err);

struct Problem { std::string path, error; };

class Catalog {
public:
    // Scan the plugins folders in order: every *.simgame file and every sub-folder holding a game.json. A package or folder
    // that cannot be read, has another format version or a wrong hash is a problem (skipped with its reason), never a stop.
    // The first package of a game id or key wins; a later one with the same id or key is a problem, never a replacement.
    // cache_root: where packages are extracted ("" = packages are skipped).
    void scan(const std::vector<std::pair<std::string, std::string>>& dirs, const std::string& cache_root);
    const std::vector<GameManifest>& games() const { return m_games; }
    const std::vector<Problem>& problems() const { return m_problems; }
    const std::vector<std::string>& dirs() const { return m_dirs; }
    const GameManifest* byKey(const std::string& key) const;
    const GameManifest* byId(uint16_t id) const;
    // The lower-case DLL file names the packages bring (a loose DLL of the same name is the old copy: not loaded).
    std::set<std::string> claimedDlls() const;
    void addProblem(const std::string& path, const std::string& err) { m_problems.push_back({path, err}); }
    // Drop a package that could not be bound (the engine: its plugin did not load, or declares another game); kept as a problem.
    void refuse(const std::string& key, const std::string& err);
    // Remove cache folders no package of this scan uses (best effort: a folder in use stays).
    void pruneCache(const std::string& cache_root) const;
private:
    std::vector<GameManifest> m_games;
    std::vector<Problem> m_problems;
    std::vector<std::string> m_dirs;
    bool add(GameManifest& m);
};

}  // namespace games
