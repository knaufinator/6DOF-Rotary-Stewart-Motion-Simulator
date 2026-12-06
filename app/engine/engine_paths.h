#pragma once
/*
 * ENGINE M0: where the engine keeps everything. Never the working directory (a start from the Windows startup entry or from a
 * shortcut runs in another directory). Every path is resolved once at start from the executable's own location and from
 * %LOCALAPPDATA%; the environment variables below exist for tests and are documented in docs/ENGINE_ARCHITECTURE.md.
 *
 *   exe_dir        the directory of stewart-engine.exe (GetModuleFileNameW)
 *   plugin_dir     <exe_dir>\plugins                         (STEWART_ENGINE_PLUGIN_DIR overrides)
 *   data_dir       %LOCALAPPDATA%\stewart-engine             (STEWART_ENGINE_HOME overrides: tests use a fresh folder)
 *   settings_file  <data_dir>\engine_settings.json           (the engine's own file; the app's stewart_settings.json is untouched)
 *   token_file     <data_dir>\token                          (per-user secret for state-changing and motion verbs)
 *   user_plugin_dir <data_dir>\plugins: game plugin packages the user dropped in (docs/ADDING_A_GAME.md)
 *   plugin_cache_dir <data_dir>\plugin-cache: the packages' extracted files (one folder per package version)
 *   profile_dir    <data_dir>\profiles                       (STEWART_PROFILE_DIR overrides, as in the app)
 *   log_dir        <data_dir>\logs                           (engine log, board link logs)
 *   crash_dir      <data_dir>\crash                          (crash text log + minidump)
 */
#include <string>

namespace eng {

struct Paths {
    std::string exe_path, exe_dir, plugin_dir, user_plugin_dir, plugin_cache_dir, data_dir, settings_file, token_file, profile_dir, log_dir, crash_dir;
};

// Resolves and creates the directories. False and err when the data directory cannot be made.
bool resolve_paths(Paths& p, std::string& err);

// UTF-8 <-> UTF-16 for the Win32 calls.
std::wstring widen(const std::string& s);
std::string narrow(const std::wstring& s);

// The per-user token: read from the file, created with 32 random bytes (64 hex chars) when missing. Never logged.
bool load_or_create_token(const std::string& path, std::string& token, bool& created, std::string& err);
// Constant-time compare of two tokens.
bool token_equal(const std::string& a, const std::string& b);

std::string getenv_str(const char* name);

}  // namespace eng
