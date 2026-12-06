#include "plugin_manager.h"
#include "automation.h"
#include <chrono>
#include <cstring>
#include <cstdio>
#include <filesystem>

namespace fs = std::filesystem;

// ── OS-specific helpers ──────────────────────────────────────────────

#ifdef _WIN32

static PluginHandle plugin_load(const char* path) {
    return LoadLibraryA(path);
}

static void plugin_unload(PluginHandle h) {
    if (h) FreeLibrary(h);
}

static void* plugin_sym(PluginHandle h, const char* name) {
    return (void*)GetProcAddress(h, name);
}

static const char* plugin_error() {
    static char buf[256];
    FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM, NULL, GetLastError(),
                   0, buf, sizeof(buf), NULL);
    return buf;
}

static const char* PLUGIN_EXT = ".dll";

#else

static PluginHandle plugin_load(const char* path) {
    return dlopen(path, RTLD_NOW | RTLD_LOCAL);
}

static void plugin_unload(PluginHandle h) {
    if (h) dlclose(h);
}

static void* plugin_sym(PluginHandle h, const char* name) {
    return dlsym(h, name);
}

static const char* plugin_error() {
    return dlerror();
}

static const char* PLUGIN_EXT = ".so";

#endif

// ── PluginManager ────────────────────────────────────────────────────

PluginManager::PluginManager()
    : m_active_index(-1)
{
}

PluginManager::~PluginManager() {
    unloadAll();
}

void PluginManager::scanDirectory(const std::string& dir) { scanDirectory(dir, {}, nullptr); }

int PluginManager::loadFile(const std::string& path) {
    if (IsDocumentationMode()) return -1;
    for (auto& p : m_plugins) if (p.filepath == path) return -1;
    loadPlugin(path);
    return (int)m_plugins.size() - 1;
}

void PluginManager::scanDirectory(const std::string& dir, const std::set<std::string>& skip, std::vector<std::string>* skipped) {
    if (IsDocumentationMode()) return;  // no external DLL loading in isolated captures
    std::error_code ec;
    if (!fs::is_directory(dir, ec)) {
        // Create the directory if it doesn't exist
        fs::create_directories(dir, ec);
        if (!fs::is_directory(dir, ec)) {
            fprintf(stderr, "[PluginManager] Cannot access plugins directory: %s\n", dir.c_str());
            return;
        }
    }

    for (auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        // Case-insensitive extension check
        for (auto& c : ext) c = (char)tolower(c);
        if (ext != PLUGIN_EXT) continue;

        std::string path = entry.path().string();
        {
            std::string low = entry.path().filename().string();
            for (auto& c : low) c = (char)tolower(c);
            if (skip.count(low)) { if (skipped) skipped->push_back(path); continue; }
        }

        // Skip if already loaded
        bool already = false;
        for (auto& p : m_plugins) {
            if (p.filepath == path) { already = true; break; }
        }
        if (already) continue;

        loadPlugin(path);
    }

    printf("[PluginManager] Scanned '%s': %d plugin(s) found\n", dir.c_str(), (int)m_plugins.size());
}

bool PluginManager::loadPlugin(const std::string& path) {
    if (IsDocumentationMode()) return false;
    PluginInstance p = {};
    p.filepath = path;
    p.filename = fs::path(path).filename().string();
    p.active = false;
    p.valid = false;
    p.fn_info = nullptr;
    p.fn_init = nullptr;
    p.fn_process = nullptr;
    p.fn_shutdown = nullptr;
    p.fn_set_param = nullptr;
    p.fn_get_toolbar = nullptr;
    p.fn_toolbar_action = nullptr;
    p.game_id = 0; p.dll_game_id = 0;

    // Load the shared library
    p.handle = plugin_load(path.c_str());
    if (!p.handle) {
        std::string why = plugin_error();
        while (!why.empty() && (why.back() == '\n' || why.back() == '\r' || why.back() == ' ')) why.pop_back();
        p.load_error = "the DLL did not load: " + why;
        fprintf(stderr, "[PluginManager] Failed to load '%s': %s\n",
                p.filename.c_str(), why.c_str());
        m_plugins.push_back(p);  // keep it in list as invalid for UI display
        return false;
    }

    // Probe for required symbols
    p.fn_info     = (StewartPluginInfoFn)plugin_sym(p.handle, STEWART_SYM_INFO);
    p.fn_init     = (StewartPluginInitFn)plugin_sym(p.handle, STEWART_SYM_INIT);
    p.fn_process  = (StewartPluginProcessFn)plugin_sym(p.handle, STEWART_SYM_PROCESS);
    p.fn_shutdown = (StewartPluginShutdownFn)plugin_sym(p.handle, STEWART_SYM_SHUTDOWN);

    // Optional
    p.fn_set_param = (StewartPluginSetParamFn)plugin_sym(p.handle, STEWART_SYM_SET_PARAM);
    p.fn_get_toolbar = (StewartPluginGetToolbarFn)plugin_sym(p.handle, STEWART_SYM_GET_TOOLBAR);
    p.fn_toolbar_action = (StewartPluginToolbarActionFn)plugin_sym(p.handle, STEWART_SYM_TOOLBAR_ACTION);
    // Optional (plugin_stream.h): stream of every sample, named counters.
    p.fn_stream_read = (StewartPluginStreamReadFn)plugin_sym(p.handle, STEWART_SYM_STREAM_READ);
    p.fn_get_stats = (StewartPluginGetStatsFn)plugin_sym(p.handle, STEWART_SYM_GET_STATS);
    p.fn_stream_notify = p.fn_stream_read ? (StewartPluginStreamNotifyFn)plugin_sym(p.handle, STEWART_SYM_STREAM_NOTIFY) : nullptr;
    // Build 43 (plugin_game.h): the game identity; a bad id (0, or a struct too short) is no game.
    if (auto fg = (StewartPluginGameFn)plugin_sym(p.handle, STEWART_SYM_GAME)) {
        const StewartGameInfo* gi = fg();
        if (gi && gi->struct_size >= sizeof(StewartGameInfo) && gi->game_id >= 1 && gi->key && gi->key[0]) {
            p.game_id = gi->game_id; p.game_key = gi->key; p.game_name = gi->name ? gi->name : gi->key;
            p.dll_game_id = p.game_id; p.dll_game_key = p.game_key;
        }
    }

    if (!p.fn_info || !p.fn_init || !p.fn_process || !p.fn_shutdown) {
        fprintf(stderr, "[PluginManager] '%s' missing required symbols (need: %s, %s, %s, %s)\n",
                p.filename.c_str(),
                STEWART_SYM_INFO, STEWART_SYM_INIT, STEWART_SYM_PROCESS, STEWART_SYM_SHUTDOWN);
        p.load_error = "not a rig plugin (the stewart_plugin_* functions are missing)";
        plugin_unload(p.handle);
        p.handle = nullptr;
        m_plugins.push_back(p);
        return false;
    }

    // Get plugin info
    p.info = p.fn_info();
    if (!p.info) {
        fprintf(stderr, "[PluginManager] '%s': stewart_plugin_info() returned NULL\n",
                p.filename.c_str());
        p.load_error = "stewart_plugin_info() returned nothing";
        plugin_unload(p.handle);
        p.handle = nullptr;
        m_plugins.push_back(p);
        return false;
    }

    // Validate API version
    if (p.info->api_version != STEWART_PLUGIN_API_VERSION) {
        fprintf(stderr, "[PluginManager] '%s': API version mismatch (plugin=%u, host=%u)\n",
                p.filename.c_str(), p.info->api_version, STEWART_PLUGIN_API_VERSION);
        p.load_error = "made for plugin API " + std::to_string(p.info->api_version) + ", this rig software has API " + std::to_string(STEWART_PLUGIN_API_VERSION);
        plugin_unload(p.handle);
        p.handle = nullptr;
        m_plugins.push_back(p);
        return false;
    }

    p.valid = true;

    // Initialize parameter defaults
    if (p.info->param_count > 0 && p.info->params) {
        for (int i = 0; i < p.info->param_count; i++) {
            PluginParamValue pv;
            pv.name = p.info->params[i].name;
            pv.value = p.info->params[i].default_val;
            p.param_values.push_back(pv);
        }
    }

    printf("[PluginManager] Loaded '%s' v%s by %s (%d params)\n",
           p.info->name ? p.info->name : p.filename.c_str(),
           p.info->version ? p.info->version : "?",
           p.info->author ? p.info->author : "?",
           p.info->param_count);

    m_plugins.push_back(p);
    return true;
}

void PluginManager::unloadPlugin(PluginInstance& p) {
    if (p.active && p.fn_shutdown) {
        p.fn_shutdown();
        p.active = false;
    }
    if (p.handle) {
        plugin_unload(p.handle);
        p.handle = nullptr;
    }
    p.valid = false;
}

void PluginManager::unloadAll() {
    std::lock_guard<std::mutex> lock(m_stream_mutex);
    m_stream_fn.store(nullptr);
    for (auto& p : m_plugins) {
        unloadPlugin(p);
    }
    m_plugins.clear();
    m_active_index = -1;
}

double PluginManager::steadySeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool PluginManager::activatePlugin(int index, float sample_rate) {
    if (IsDocumentationMode()) return false;
    if (index < 0 || index >= (int)m_plugins.size()) return false;

    // One lock for the whole switch: the stream thread sees either the old
    // plugin, no plugin, or the new plugin after its init has returned.
    std::lock_guard<std::mutex> lock(m_stream_mutex);

    // Deactivate current
    deactivateActiveLocked();

    auto& p = m_plugins[index];
    if (!p.valid || !p.fn_init) return false;

    int result = p.fn_init(sample_rate);
    if (result != 0) {
        fprintf(stderr, "[PluginManager] '%s' init failed (returned %d)\n",
                p.info ? p.info->name : p.filename.c_str(), result);
        return false;
    }

    // Build 43: the game's profile restores the parameters (the hook fills param_values) before they are pushed.
    if (m_on_activate) m_on_activate(p);
    // Push current parameter values to the plugin
    if (p.fn_set_param) {
        for (auto& pv : p.param_values) {
            p.fn_set_param(pv.name.c_str(), pv.value);
        }
    }

    p.active = true;
    m_active_index = index;
    p.process_calls = p.process_fail = p.process_changed = 0;
    p.first_process_s = p.last_process_s = 0.0;
    memset(p.last_output, 0, sizeof(p.last_output));
    m_stream_epoch.fetch_add(1);
    m_stream_game.store(p.game_id);   // build 43: before the stream function: a read sees the fn only with its game
    m_stream_fn.store(p.fn_stream_read);
    // perf41: the stream thread waits for this plugin's samples instead of polling every 1 ms (plugin_stream.h).
    if (p.fn_stream_read && p.fn_stream_notify && m_notify_ev) { p.fn_stream_notify(m_notify_ev); m_notify_armed.store(true); }

    printf("[PluginManager] Activated '%s'%s\n",
           p.info ? p.info->name : p.filename.c_str(),
           p.fn_stream_read ? " (stream export present)" : "");
    return true;
}

void PluginManager::deactivateActive() {
    std::lock_guard<std::mutex> lock(m_stream_mutex);
    deactivateActiveLocked();
}

void PluginManager::deactivateActiveLocked() {
    // No stream read can start after this line; none is running (lock held).
    m_stream_fn.store(nullptr);
    m_stream_game.store(0);
    if (m_active_index < 0 || m_active_index >= (int)m_plugins.size()) return;

    auto& p = m_plugins[m_active_index];
    // perf41: the stream thread goes back to its 1 ms poll / 20 ms nap before the plugin lets go of the event.
    m_notify_armed.store(false);
    if (p.active && p.fn_stream_notify) p.fn_stream_notify(nullptr);
    if (p.active && p.fn_shutdown) {
        p.fn_shutdown();
        printf("[PluginManager] Deactivated '%s'\n",
               p.info ? p.info->name : p.filename.c_str());
    }
    p.active = false;
    m_active_index = -1;
}

bool PluginManager::processActive(double timestamp, double dt, int frame_number,
                                   float sample_rate, float output[6]) {
    if (m_active_index < 0 || m_active_index >= (int)m_plugins.size()) return false;

    auto& p = m_plugins[m_active_index];
    if (!p.active || !p.fn_process) return false;

    StewartPluginContext ctx = {};
    ctx.timestamp = timestamp;
    ctx.dt = dt;
    ctx.frame_number = frame_number;
    ctx.sample_rate = sample_rate;
    memset(ctx.output, 0, sizeof(ctx.output));
    memset(ctx.raw_input, 0, sizeof(ctx.raw_input));

    int result = p.fn_process(&ctx);
    p.process_calls++;
    p.last_process_s = steadySeconds();
    if (p.first_process_s == 0.0) p.first_process_s = p.last_process_s;
    if (result != 0) { p.process_fail++; return false; }
    if (memcmp(p.last_output, ctx.output, sizeof(ctx.output)) != 0) p.process_changed++;
    memcpy(p.last_output, ctx.output, sizeof(ctx.output));

    memcpy(output, ctx.output, sizeof(ctx.output));
    memcpy(p.last_raw_input, ctx.raw_input, sizeof(p.last_raw_input));
    return true;
}

void PluginManager::setParam(const char* name, float value) {
    if (m_active_index < 0 || m_active_index >= (int)m_plugins.size()) return;

    auto& p = m_plugins[m_active_index];

    // Update stored value
    for (auto& pv : p.param_values) {
        if (pv.name == name) {
            pv.value = value;
            break;
        }
    }

    // Push to plugin
    if (p.fn_set_param) {
        p.fn_set_param(name, value);
    }
    if (m_on_param) m_on_param(p, name, value);   // build 43: kept in the game's profile
}

const char* PluginManager::pluginName(int index) const {
    if (index < 0 || index >= (int)m_plugins.size()) return "Unknown";
    auto& p = m_plugins[index];
    if (p.info && p.info->name) return p.info->name;
    return p.filename.c_str();
}

int PluginManager::streamRead(StewartStreamSample* out, int max, StewartStreamInfo* info,
                              uint32_t* epoch) {
    return streamRead(out, max, info, epoch, nullptr);
}

int PluginManager::streamRead(StewartStreamSample* out, int max, StewartStreamInfo* info,
                              uint32_t* epoch, uint32_t* game) {
    if (game) *game = 0;
    // Fast path without the lock: nothing to read from.
    if (m_stream_fn.load() == nullptr) return STREAM_NONE;
    std::unique_lock<std::mutex> lock(m_stream_mutex, std::try_to_lock);
    if (!lock.owns_lock()) return STREAM_BUSY;
    // Read the pointer again under the lock: the plugin can have been shut
    // down between the two lines above. m_plugins is not touched here.
    StewartPluginStreamReadFn fn = m_stream_fn.load();
    if (!fn) return STREAM_NONE;
    if (epoch) *epoch = m_stream_epoch.load();
    if (game) *game = m_stream_game.load();   // build 43: the tag of these samples, under the lock that keeps the plugin
    if (info) memset(info, 0, sizeof(*info));
    int n = fn(out, max, (int)sizeof(StewartStreamSample), info, info ? (int)sizeof(*info) : 0);
    if (n < 0 || n > max) return STREAM_ERROR;
    return n;
}
