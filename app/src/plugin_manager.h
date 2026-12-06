#pragma once

#include "plugin_api.h"
#include "plugin_stream.h"
#include "plugin_game.h"     // build 43: the game a plugin feeds (per-game cue profiles)
#include <functional>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <set>
#include <vector>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
typedef HMODULE PluginHandle;
#else
#include <dlfcn.h>
typedef void* PluginHandle;
#endif

struct PluginParamValue {
    std::string     name;
    float           value;
};

struct PluginInstance {
    std::string                 filepath;       // full path to .dll/.so
    std::string                 filename;       // just the filename
    PluginHandle                handle;         // OS library handle
    const StewartPluginInfo*    info;           // metadata (owned by plugin)
    bool                        active;         // currently selected as input source
    bool                        valid;          // loaded and probed successfully

    // Function pointers
    StewartPluginInfoFn         fn_info;
    StewartPluginInitFn         fn_init;
    StewartPluginProcessFn      fn_process;
    StewartPluginShutdownFn     fn_shutdown;
    StewartPluginSetParamFn     fn_set_param;   // optional
    StewartPluginGetToolbarFn   fn_get_toolbar; // optional — plugin provides toolbar items
    StewartPluginToolbarActionFn fn_toolbar_action; // optional — called on toolbar interaction

    // Current parameter values (persisted)
    std::vector<PluginParamValue> param_values;

    // Last raw (pre-scaling) values from plugin — for profiling/auto-cal
    float                       last_raw_input[6];

    // Optional exports from plugin_stream.h (nullptr = plugin does not have them)
    StewartPluginStreamReadFn   fn_stream_read;
    StewartPluginGetStatsFn     fn_get_stats;
    StewartPluginStreamNotifyFn fn_stream_notify;   // optional (perf41): wakes the host's stream thread per sample
    // Build 43 (plugin_game.h): the game this plugin feeds (0 / "" = none): the key of its profile, the tag of its samples.
    uint16_t                    game_id;
    std::string                 game_key, game_name;
    // Game plugin packages (game_catalog.h): the game the DLL itself exports (0 = none; game_id above can be a package's
    // binding for a plugin without its own export), the package that brought it ("" = a loose DLL), why it did not load.
    uint16_t                    dll_game_id;
    std::string                 dll_game_key;
    std::string                 package;
    std::string                 load_error;

    // Host-side call counters (render thread only). Reset at each activation.
    uint64_t                    process_calls;     // stewart_plugin_process calls
    uint64_t                    process_fail;      // of those: returned nonzero
    uint64_t                    process_changed;   // of those: output differed from the call before
    double                      first_process_s;   // steady clock, 0 = never
    double                      last_process_s;    // steady clock, 0 = never
    float                       last_output[6];
};

class PluginManager {
public:
    PluginManager();
    ~PluginManager();

    // Scan a directory for plugin shared libraries and load them. Game plugin packages: a file whose lower-case name is in
    // skip is not loaded (a package brings the same DLL); its path goes to *skipped.
    void scanDirectory(const std::string& dir);
    void scanDirectory(const std::string& dir, const std::set<std::string>& skip, std::vector<std::string>* skipped);
    // Load one plugin file (a package's DLL from its cache folder). The index of its entry (also when it did not load:
    // valid false, load_error says why), -1 when it is already loaded from the same path.
    int loadFile(const std::string& path);

    // Unload all plugins
    void unloadAll();

    // Get list of discovered plugins
    const std::vector<PluginInstance>& plugins() const { return m_plugins; }
    std::vector<PluginInstance>& plugins() { return m_plugins; }
    int pluginCount() const { return (int)m_plugins.size(); }

    // Activate a plugin (call init, mark as active)
    bool activatePlugin(int index, float sample_rate);

    // Deactivate the currently active plugin (call shutdown)
    void deactivateActive();

    // Process the active plugin (fills output[6])
    // Returns true if a plugin produced output
    bool processActive(double timestamp, double dt, int frame_number, float sample_rate, float output[6]);

    // Set a parameter on the active plugin
    void setParam(const char* name, float value);

    // Get the index of the currently active plugin (-1 if none)
    int activeIndex() const { return m_active_index; }

    // Get the name of a plugin by index
    const char* pluginName(int index) const;

    // ── Stream read (plugin_stream.h) ───────────────────────────────
    // The ONLY PluginManager call allowed off the render thread. Reads samples
    // from the active plugin if it exports stewart_plugin_stream_read.
    // Returns the sample count (>= 0), STREAM_NONE when no stream plugin is
    // active, STREAM_BUSY when the render thread is activating or shutting a
    // plugin down right now (never waits), STREAM_ERROR if the plugin refused.
    // *epoch (optional) changes at every activation.
    enum { STREAM_NONE = -1, STREAM_BUSY = -2, STREAM_ERROR = -3 };
    int streamRead(StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* epoch);
    // Build 43: the same, and *game = the game id of the plugin those samples came from (read under the same lock as the
    // samples: a switch can never give one plugin's samples another plugin's game). 0 = a plugin without a game.
    int streamRead(StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* epoch, uint32_t* game);
    // Build 43: the active plugin's game id (0 none). Any thread.
    uint32_t activeGame() const { return m_stream_game.load(); }
    // Build 43 hooks (render thread, set once at start): before an activation pushes its parameters (the profile's values go
    // into param_values here: the parameters are restored from the game's profile), and after every setParam.
    void setActivateHook(std::function<void(PluginInstance&)> f) { m_on_activate = std::move(f); }
    void setParamHook(std::function<void(const PluginInstance&, const char*, float)> f) { m_on_param = std::move(f); }
    // True while the active plugin exports stewart_plugin_stream_read.
    bool activeHasStream() const { return m_stream_fn.load() != nullptr; }
    // perf41: the host's stream wake-up event (a Win32 auto-reset event the caller owns for the manager's life). Set once,
    // before any activation. A plugin that exports stewart_plugin_stream_notify gets it after init() and NULL before
    // shutdown(); streamNotifyArmed() is true in between (the stream thread then waits on the event, not a 1 ms poll).
    void setStreamNotifyEvent(void* ev) { m_notify_ev = ev; }
    const std::atomic<bool>& streamNotifyArmed() const { return m_notify_armed; }
    // Steady-clock seconds used for the host counters.
    static double steadySeconds();

private:
    std::vector<PluginInstance>  m_plugins;
    int                          m_active_index;

    // Guards plugin init/shutdown/unload against streamRead() on another
    // thread. The render thread takes it once per public call (the private
    // helpers below expect it held); the stream thread only ever try-locks.
    // RULE for callers: stop motion (motion_started = false) BEFORE
    // deactivateActive(), because this call can wait for a stream read that
    // is inside plugin code.
    std::mutex                              m_stream_mutex;
    std::atomic<StewartPluginStreamReadFn>  m_stream_fn{nullptr};
    std::atomic<uint32_t>                   m_stream_epoch{0};
    std::atomic<uint32_t>                   m_stream_game{0};   // build 43: the game of the plugin m_stream_fn belongs to
    std::function<void(PluginInstance&)>    m_on_activate;
    std::function<void(const PluginInstance&, const char*, float)> m_on_param;
    void*                                   m_notify_ev = nullptr;
    std::atomic<bool>                       m_notify_armed{false};

    bool loadPlugin(const std::string& path);
    void unloadPlugin(PluginInstance& p);
    void deactivateActiveLocked();
};
