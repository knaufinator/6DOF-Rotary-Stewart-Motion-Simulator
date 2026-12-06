#pragma once
/*
 * ENGINE M0 / M1: EngineCore, the engine's one owner of the board link, the plugin manager, the plugin stream, the game
 * profiles, the settings and the log (docs/ENGINE_ARCHITECTURE.md).
 *
 * Threads it owns:
 *   core thread    executes the state-changing and motion verbs one at a time (a queue), and once a second its housekeeping
 *                  (the tray state, power throttling on / off). Never draws, never waits for a frame.
 *   stream thread  (M1) InputStreamStage::run: the active plugin's samples -> R14Link::push. Started at the first plugin
 *                  activation, ended at the deactivation and at shutdown.
 * Threads it holds through R14Link: the link thread (TIME_CRITICAL), the heartbeat thread (idle on a homing=41 board), the
 * link's log writer.
 *
 * Stops: stopAll(kind) is the ONE stop routine of the engine. It may be called from any thread (a connection thread for the
 * stop / estop verbs, the tray, the crash handler) and never waits for the core thread: it closes the gate, bumps the stop
 * epoch and posts the link's request (R14Link::stop() / estop() are an atomic store and an event).
 */
#include "engine_log.h"
#include "engine_paths.h"
#include "engine_settings.h"
#include "engine_rig.h"
#include "engine_presets.h"
#include "r14_link.h"
#include "plugin_manager.h"
#include "input_stream.h"
#include "game_profile.h"
#include "game_catalog.h"
#include "thread_perf.h"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct cJSON;

namespace eng {

enum class StopKind { Stop, EStop };

// The engine as the tray shows it.
enum class TrayState { NoBoard = 0, StatusOnly, NeedsHome, Ready, Streaming, Holding, Fault };
const char* tray_state_name(TrayState s);
// From the link's status (pure function, unit-tested through engine_state).
TrayState tray_state_of(const R14LinkStatus& s);

struct EngineOptions {
    Paths paths;
    Settings settings;
    std::string instance = "default";
    int port = 0;
    bool test_seams = false;       // --test-seams: debug verbs, the UI launch dry-run is forced
    bool allow_real_port = false;  // --allow-real-port: a real board may be opened (by USB identity; never a COM number)
    bool tray = true;
    std::string test_board_tcp;    // APP48 TEST ONLY: --test-board-tcp host:port (the spare's relay on a Linux test host); needs --allow-real-port
};

struct Reply {
    bool ok = true;
    std::string code;     // "" when ok; else UI_ONLY, NOT_IN_ENGINE, TOKEN_REQUIRED, BAD_ARGS, REFUSED, BUSY, TIMEOUT, SHUTDOWN, INTERNAL ...
    std::string error;    // the message
    std::string result;   // JSON text of the result object when ok
};

class EngineCore {
public:
    explicit EngineCore(EngineLog& log) : m_log(log) {}
    ~EngineCore();
    EngineCore(const EngineCore&) = delete;
    EngineCore& operator=(const EngineCore&) = delete;

    bool start(const EngineOptions& o, std::string& err);
    void shutdown();                      // ordered; idempotent

    // A state-changing / motion verb: queued for the core thread; waits up to timeout_ms for the reply (TIMEOUT otherwise:
    // the command still runs). args_json: the "args" object as text ("" none).
    Reply execute(const std::string& cmd, const std::string& args_json, int timeout_ms);
    // A read-only verb, on the caller's thread.
    Reply read(const std::string& cmd, cJSON* args);
    // The one stop routine (any thread, never blocks on the core thread). Returns a JSON object (text).
    std::string stopAll(StopKind kind, const char* source);

    TrayState trayState() const { return TrayState(m_tray.load()); }
    std::string tooltip() const;
    cJSON* engineStateJson() const;        // caller owns
    cJSON* statusPushJson() const;         // the "status" subscribe topic (compact)
    EngineLog& log() { return m_log; }
    const EngineOptions& options() const { return m_opt; }

    // Callbacks (set before start): the tray state changed (core thread); the engine was asked to quit (any thread).
    void setStateListener(std::function<void(TrayState)> f) { m_on_state = std::move(f); }
    void setQuitHandler(std::function<void()> f) { m_on_quit = std::move(f); }
    // Set by main: tray facts shown by engine_state.
    void setTrayInfo(bool added, unsigned adds, unsigned readds) { m_tray_added.store(added); m_tray_adds.store(adds); m_tray_readds.store(readds); }
    void noteSecondLaunch() { m_second_launches.fetch_add(1); }
    void setMainWakes(ThreadWakeCounter* c) { m_main_wakes = c; }

    // The crash handler's last gasp (any thread, possibly a crashed one): an ordered stop to the board, the logs flushed.
    void lastGasp();

    // The UI launch hook (tray "Open full UI" and ui_launch). dry_run: compute and log, start nothing.
    Reply launchUi(bool dry_run_forced);

    // Thread wake counters exposed by perf (subscribe pushers add theirs through this).
    ThreadWakeCounter& coreWakes() { return m_core_wakes; }

    // UI2 (engine_rig.cpp): the rig model for clients (rig_state, the rig and plot topics) and its verbs.
    cJSON* rigStateJson() const;                  // caller owns
    const RigModel& rigModel() const { return m_rig; }
    R14Link* linkPtr() { return &m_link; }
    void onStreamSample(const HostSample& h);     // the stream thread, every plugin sample (the plot ring)

private:
    bool rigRead(const std::string& cmd, cJSON* a, Reply& r);
    bool rigHandle(const std::string& cmd, cJSON* a, Reply& r);
    void rigHousekeeping();
    void rigStart();
    void rigNoteStop(const char* source);
    Reply rigArm();
    RigModel m_rig;
    LaneBounds sessionLaneBounds() const;   // motion presets: the session recipe's lane rules (the bounds of every preset)
    PresetSet loadPresets() const;          // the shipped + the user's presets, checked
    bool presetProfile(cJSON* a, gp::GameProfile& p) const;   // the game profile a preset goes to ({key}, active, last, AC)

    struct Job { std::string cmd, args; std::promise<Reply> done; };
    void coreLoop();
    void housekeeping();
    Reply handle(const std::string& cmd, cJSON* a);
    Reply openBoardStatus();               // APP48: the engine's ONE board open (by mode: simulated, USB identity, test relay)
    Reply openLink(R14LinkConfig& c);
    bool boardConfig(R14LinkConfig& c, std::string& err);   // APP48: the open's config (the session recipe + the board's port)
    void boardWatch();                     // APP48 (core thread, 1 Hz): port loss -> close; reopen for status; board reads
    void simPrepare();                     // APP48: the simulated board set up as the rig is (gear 1 confirmed, home calibration)
    std::atomic<bool> m_board_wanted{false};   // the engine keeps its board open (reopens after a loss)
    double m_board_retry_t = 0, m_board_lost_t = 0, m_board_read_t = 0, m_board_es_t = 0;
    std::string m_board_lost_why;
    uint64_t m_board_losses = 0, m_board_reopens = 0;
    std::string m_sim_flash;               // APP48: the simulated board's flash as last written to the data folder
    Reply pluginVerb(cJSON* a);
    bool activatePlugin(int idx, float rate, std::string& err);
    void deactivatePlugin();
    void startStreamThread();
    void stopStreamThread();
    R14ProfileArm profileArm(uint16_t game);
    void syncPluginTiming(uint32_t game);   // APP48: the game's cue-mode parameters (raw_emit, rate_mode ...) follow its profile
    // Game plugin packages (game_catalog.h, docs/GAME_PLUGIN_FORMAT.md): found at the start, never compiled in.
    void loadGames();                       // the packages of the plugins folders, the loose (legacy) DLLs, the bindings, the profiles
    std::vector<games::CueModeParam> cueModeParams(uint32_t game) const;
    bool gameDefaultProfile(uint16_t game, const std::string& key, const std::string& name, gp::GameProfile& out) const;
    int gamePlugin(const games::GameManifest& g) const;   // the plugin index that feeds the game (-1 none)
    bool activateGame(const std::string& key, std::string& err, int* idx_out = nullptr);
    int gamePluginByKey(const std::string& key, float& rate) const;   // a package's game, else a loose plugin's own game
    float m_legacy_rate = 100.0f;           // the session recipe's plugin_rate (a loose plugin's game)
    std::string defaultGameKey() const;     // the game the rig follows when none was chosen (the session recipe's "game")
    cJSON* gameListJson() const;
    games::Catalog m_games;
    std::vector<games::Problem> m_plugin_skips;   // loose DLLs a package replaces, plugins that did not load
    std::map<std::string, int> m_game_plugin;     // game key -> plugin index
    std::string m_default_game;
    void refreshPluginSummary();
    Reply sessionArm(cJSON* a);
    Reply autostartSet(bool on);
    void setThrottling(bool streaming);
    std::string newBoardLogPath(const char* tag);

    EngineLog& m_log;
    EngineOptions m_opt;
    R14Link m_link;
    std::mutex m_test_usb_lock;
    std::vector<R14UsbPort> m_test_usb;     // TEST ONLY (--test-seams, debug_scenario usb_present): extra R14s listed by boards_list, never opened
    PluginManager m_plugins;
    gp::ProfileStore m_profiles;
    InputStreamStage m_stream;
    bool m_stream_alloc = false;
    std::thread m_stream_thread;
    std::atomic<bool> m_stream_stop{false};

    // ── the motion tick: a dedicated thread on a high-resolution waitable timer, THREAD_PRIORITY_HIGHEST, power
    // throttling off for the thread, absolute schedule. Runs while the gate is open or a run is in hand; parked otherwise
    // (no idle cost). M1 work on it: the gate and the profile of the next arm are re-asserted every tick (they are also
    // pushed at once by the verbs and hooks; stops never wait for it). Ready for the Mini / legacy board paths (later).
    void tickLoop();
    void tickWake();
    cJSON* tickJson() const;
    std::thread m_tick;
    std::atomic<bool> m_tick_quit{false};
    void* m_tick_ev = nullptr;              // auto-reset: unpark
    std::atomic<int> m_tick_hz{250};
    std::atomic<bool> m_tick_running{false};
    std::atomic<uint64_t> m_ticks{0}, m_tick_late1{0}, m_tick_missed{0}, m_tick_parks{0}, m_tick_gate_fix{0}, m_tick_prof_fix{0};
    mutable std::mutex m_tick_lock;         // the lateness ring (the newest kTickRing ticks)
    static constexpr size_t kTickRing = 20000;
    std::vector<float> m_tick_late_ms;
    size_t m_tick_pos = 0;
    double m_tick_late_max_ms = 0;
    uint32_t m_tick_synced_game = 0;
    uint64_t m_tick_synced_rev = 0;
    ThreadWakeCounter m_tick_wakes;

    std::thread m_core;
    std::mutex m_qlock;
    std::condition_variable m_qcv;
    std::deque<Job*> m_queue;
    std::atomic<bool> m_quit{false};
    std::atomic<bool> m_started{false};
    std::atomic<bool> m_shut{false};
    ThreadWakeCounter m_core_wakes;
    ThreadWakeCounter* m_main_wakes = nullptr;

    std::atomic<int> m_tray{0};
    std::atomic<bool> m_motion{false};       // the gate (motion on)
    std::atomic<uint64_t> m_stops{0}, m_estops{0};
    std::atomic<double> m_last_stop_t{0};
    std::atomic<bool> m_throttle_off{false};
    std::atomic<bool> m_tray_added{false};
    std::atomic<unsigned> m_tray_adds{0}, m_tray_readds{0};
    std::atomic<unsigned> m_second_launches{0};
    std::function<void(TrayState)> m_on_state;
    std::function<void()> m_on_quit;

    mutable std::mutex m_info_lock;          // the snapshots below (read verbs on connection threads)
    std::string m_plugin_summary_json = "[]";
    int m_active_plugin = -1;
    std::string m_active_plugin_name;
    uint32_t m_active_game = 0;
    std::string m_board_note, m_session_note, m_last_ui_launch, m_autostart_record, m_busy;
    std::string m_notify_text;               // APP48: a notification for the tray (taken by takeNotify on the main thread)
public:
    std::string takeNotify() { std::lock_guard<std::mutex> g(m_info_lock); std::string t; t.swap(m_notify_text); return t; }
private:
    double m_t_start = 0;
};

// The process-wide engine (crash handler).
extern EngineCore* g_engine;

}  // namespace eng
