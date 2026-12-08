#include "engine_core.h"
#include "engine_verbs.h"
#include "motion_tick.h"
#include "r14_config_json.h"
#include "plugin_game.h"
#include "cJSON.h"
#include "ui2_return_cue.h"   // UI2 round 5: one definition of the return-to-the-middle time
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <psapi.h>
#include <tlhelp32.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace eng {

EngineCore* g_engine = nullptr;

static const char* kEngineVersion = "0.1.0-m1";
static const int kApi = 5;        // the engine's API (the app answers api 2); 4 = UI2: rig_state, rig / plot topics, rig verbs; 5 = APP48: the real board model
static const int kApiMin = 2;     // a client speaking api 2 (the app's verbs) is served

const char* tray_state_name(TrayState s) {
    switch (s) {
        case TrayState::NoBoard: return "no_board";
        case TrayState::StatusOnly: return "status_only";
        case TrayState::NeedsHome: return "needs_home";
        case TrayState::Ready: return "ready";
        case TrayState::Streaming: return "streaming";
        case TrayState::Holding: return "holding";
        case TrayState::Fault: return "fault";
    }
    return "?";
}

TrayState tray_state_of(const R14LinkStatus& s) {
    if (!s.open) return TrayState::NoBoard;
    const std::string& st = s.state;
    if (st == "FAULT") return TrayState::Fault;
    if (st == "HOLDING") return TrayState::Holding;
    if (st == "STREAMING" || st == "SETUP" || st == "ARMING" || st == "STARTING" || st == "STOPPING") return TrayState::Streaming;
    if (st == "HOMING") return TrayState::NeedsHome;
    if (s.needs_home()) return TrayState::NeedsHome;
    if (s.token_auto || st == "OPENING" || st == "CLOSED") return TrayState::StatusOnly;
    if (st == "READY" || st == "ENDED") return TrayState::Ready;
    return TrayState::StatusOnly;
}

namespace {
std::string print_free(cJSON* o) { char* t = cJSON_PrintUnformatted(o); std::string s = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(o); return s; }
Reply ok_of(cJSON* o) { Reply r; r.ok = true; r.result = o ? print_free(o) : "{}"; return r; }
Reply err_of(const char* code, const std::string& msg) { Reply r; r.ok = false; r.code = code; r.error = msg; return r; }
double num(cJSON* a, const char* k, double def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsNumber(v)) ? v->valuedouble : def; }
const char* strarg(cJSON* a, const char* k, const char* def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsString(v)) ? v->valuestring : def; }
bool boolarg(cJSON* a, const char* k, bool def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsBool(v)) ? cJSON_IsTrue(v) : def; }
bool starts(const std::string& s, const char* p) { return s.compare(0, strlen(p), p) == 0; }
std::string read_text(const std::string& path, bool& ok) {
    std::ifstream f(fs::path(widen(path)), std::ios::binary); ok = bool(f);
    if (!ok) return std::string();
    std::stringstream ss; ss << f.rdbuf(); return ss.str();
}
void set_thread_name(const wchar_t* n) {
    typedef HRESULT(WINAPI * SetDesc)(HANDLE, PCWSTR);
    static SetDesc f = (SetDesc)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription");
    if (f) f(GetCurrentThread(), n);
}
}  // namespace

EngineCore::~EngineCore() { shutdown(); }

// ── start / shutdown ────────────────────────────────────────────────
bool EngineCore::start(const EngineOptions& o, std::string& err) {
    m_opt = o;
    g_engine = this;
    m_t_start = qpc_seconds();
    // Game plugin packages and the loose plugins of the plugins folders, their games' profiles (engine_games.cpp).
    loadGames();
    int with_game = 0;
    for (auto& p : m_plugins.plugins()) if (p.valid && p.game_id) ++with_game;
    // Build 43 hooks: an activation restores the plugin's parameters from its game's profile and makes that profile the link's
    // next one (a run bound to another profile ends); a parameter change is kept in the profile and reaches the link at once.
    // No frame tick: the hooks and the verbs push every change (the app does the same per frame in App::profileSync).
    m_plugins.setActivateHook([this](PluginInstance& p) {
        if (!p.game_id) return;
        gp::GameProfile g;
        if (!m_profiles.get(p.game_id, g)) g = m_profiles.ensure(p.game_id, p.game_key, p.game_name);
        for (auto& pv : p.param_values) { auto it = g.plugin_params.find(pv.name); if (it != g.plugin_params.end()) pv.value = it->second; }
        // APP48 (= app-47 build 44 / 44b): the game's cue-mode parameters follow its profile (its package's cue_mode_params: AC
        // raw_emit 1 = every new physics sample for a fixed-tick profile; iRacing rate_mode 2 = every 360 Hz sub-sample, never per frame).
        const bool fixed = g.cue_mode == gp::CUE_FIXED_TICK;
        for (const auto& c : cueModeParams(p.game_id)) for (auto& pv : p.param_values) if (pv.name == c.name) pv.value = c.value_for(fixed, pv.value);
        m_link.setProfile(profileArm(p.game_id));
    });
    m_plugins.setParamHook([this](const PluginInstance& p, const char* name, float value) {
        if (!p.game_id) return;
        m_profiles.setParam(p.game_id, name, value);
        m_link.setProfile(profileArm(p.game_id));
    });
    refreshPluginSummary();
    rigStart();   // UI2: the rig model's settings and MOCK board facts (<data>\ui2_rig.json)
    m_log.write("engine", "plugins: %d found in %s and %s (%d with a game); profiles in %s", m_plugins.pluginCount(), m_opt.paths.plugin_dir.c_str(),
                m_opt.paths.user_plugin_dir.c_str(), with_game, m_opt.paths.profile_dir.c_str());
    m_quit.store(false);
    m_tick_hz.store(m_opt.settings.tick_hz);
    m_tick_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    m_tick_quit.store(false);
    m_tick = std::thread(&EngineCore::tickLoop, this);
    m_core = std::thread(&EngineCore::coreLoop, this);
    m_started.store(true);
    if (m_opt.settings.board_open_at_start) {
        Job* j = new Job; j->cmd = "board_status_open";
        std::lock_guard<std::mutex> g(m_qlock); m_queue.push_back(j); m_qcv.notify_one();
    }
    (void)err;
    return true;
}

void EngineCore::shutdown() {
    if (!m_started.load() || m_shut.exchange(true)) return;
    m_log.write("engine", "shutdown: ordered stop, link close, stream end, plugins unloaded");
    // 1. Nothing new runs: the core thread finishes the command in hand, the rest are answered SHUTDOWN.
    m_quit.store(true);
    { std::lock_guard<std::mutex> g(m_qlock); m_qcv.notify_all(); }
    if (m_core.joinable()) m_core.join();
    if (m_axt_thread.joinable()) m_axt_thread.join();   // the motion test's thread sees m_quit; the ordered stop follows below
    // The tick stops before the link closes (it touches the link's gate and profile).
    m_tick_quit.store(true); tickWake();
    if (m_tick.joinable()) m_tick.join();
    if (m_tick_ev) { CloseHandle((HANDLE)m_tick_ev); m_tick_ev = nullptr; }
    // 2. An ordered end of any run, then the port closes (R14Link::close waits for the walk home, bounded).
    if (m_link.isOpen()) {
        const R14LinkStatus s = m_link.status();
        if (tray_state_of(s) == TrayState::Streaming || tray_state_of(s) == TrayState::Holding) stopAll(StopKind::Stop, "shutdown");
        m_link.close();
    }
    // 3. The stream thread ends before the plugins shut down (no plugin code may run on it while they unload).
    stopStreamThread();
    m_plugins.deactivateActive();
    m_plugins.unloadAll();
    setThrottling(false);
    m_log.write("engine", "shutdown done");
}

// ── the core thread ─────────────────────────────────────────────────
void EngineCore::coreLoop() {
    set_thread_name(L"engine-core");
    auto next_hk = std::chrono::steady_clock::now();
    for (;;) {
        Job* j = nullptr;
        {
            std::unique_lock<std::mutex> lk(m_qlock);
            m_qcv.wait_until(lk, next_hk, [&] { return m_quit.load() || !m_queue.empty(); });
            if (m_quit.load()) break;
            if (!m_queue.empty()) { j = m_queue.front(); m_queue.pop_front(); }
        }
        m_core_wakes.tick();
        if (j) {
            cJSON* a = j->args.empty() ? nullptr : cJSON_Parse(j->args.c_str());
            Reply r;
            { std::lock_guard<std::mutex> g(m_info_lock); m_busy = j->cmd; }
            try { r = handle(j->cmd, a); }
            catch (const std::exception& e) { r = err_of("INTERNAL", std::string("handler exception: ") + e.what()); }
            { std::lock_guard<std::mutex> g(m_info_lock); m_busy.clear(); }
            if (a) cJSON_Delete(a);
            j->done.set_value(r);
            delete j;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_hk) { housekeeping(); rigHousekeeping(); gameWatch(false); next_hk = now + std::chrono::milliseconds(1000); }   // UI2: rig model
    }
    // Answer whatever is left.
    std::deque<Job*> left;
    { std::lock_guard<std::mutex> g(m_qlock); left.swap(m_queue); }
    for (Job* j : left) { j->done.set_value(err_of("SHUTDOWN", "the engine is shutting down")); delete j; }
}

void EngineCore::housekeeping() {
    const R14LinkStatus s = m_link.status();
    const TrayState t = tray_state_of(s);
    const TrayState prev = TrayState(m_tray.exchange(int(t)));
    // Power throttling: a background process is throttled by Windows (EcoQoS), which delays timer wakes by up to ~300 ms
    // (measured, r14_link.cpp APP39). While a run is in hand the engine opts out; otherwise the system decides.
    setThrottling(t == TrayState::Streaming || t == TrayState::Holding);
    if (t != prev) {
        m_log.write("state", "%s -> %s (link %s %s)", tray_state_name(prev), tray_state_name(t), s.state.c_str(), s.why.c_str());
        if (m_on_state) m_on_state(t);
    }
}

void EngineCore::setThrottling(bool streaming) {
    if (m_throttle_off.load() == streaming) return;
    m_throttle_off.store(streaming);
    PROCESS_POWER_THROTTLING_STATE st; memset(&st, 0, sizeof(st));
    st.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
#ifndef PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
#define PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION 0x4
#endif
    st.ControlMask = streaming ? (PROCESS_POWER_THROTTLING_EXECUTION_SPEED | PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION) : 0;
    st.StateMask = 0;
    SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &st, sizeof(st));
    m_log.write("power", streaming ? "a run is in hand: power throttling off" : "no run: power throttling back to the system's choice");
}

// ── the motion tick ─────────────────────────────────────────────────
void EngineCore::tickWake() { if (m_tick_ev) SetEvent((HANDLE)m_tick_ev); }

void EngineCore::tickLoop() {
    set_thread_name(L"engine-tick");
    { std::lock_guard<std::mutex> g(m_tick_lock); m_tick_late_ms.assign(kTickRing, 0.0f); m_tick_pos = 0; }
    auto wanted = [&] {
        if (m_motion.load()) return true;
        const TrayState t = trayState();
        return t == TrayState::Streaming || t == TrayState::Holding;
    };
    TickClock clk;   // motion_tick.h: the clock tick_bench measures (high-resolution waitable timer, HIGHEST, no EcoQoS)
    while (!m_tick_quit.load()) {
        if (!wanted()) {   // parked: no wakes while nothing moves (the 1 Hz housekeeping or a verb unparks it)
            m_tick_running.store(false); m_tick_wakes.park();
            WaitForSingleObject((HANDLE)m_tick_ev, 1000);
            continue;
        }
        m_tick_running.store(true);
        TickConfig tc; tc.hz = m_tick_hz.load();   // the rate changes only at rest (tick_set), so a run keeps one grid
        clk.begin(tc);
        TickResult r;
        while (!m_tick_quit.load() && tc.hz == m_tick_hz.load() && wanted() && clk.next(r, (HANDLE)m_tick_ev)) {
            m_tick_wakes.tick(); m_ticks.fetch_add(1);
            if (r.late_ms > 1.0) m_tick_late1.fetch_add(1);
            if (r.skipped) m_tick_missed.fetch_add(r.skipped);   // the hold rule: skipped, never a catch-up burst
            {
                std::lock_guard<std::mutex> g(m_tick_lock);
                m_tick_late_ms[m_tick_pos % kTickRing] = float(r.late_ms); ++m_tick_pos;
                if (r.late_ms > m_tick_late_max_ms) m_tick_late_max_ms = r.late_ms;
            }
            // ── the tick's work (M1) ──
            // Gate: closed whenever motion is off (it never OPENS the gate: only the motion / arm verbs do, so a tick racing a
            // stop cannot undo it). Stops do not wait for this: stopAll closes the gate itself.
            if (!m_motion.load()) m_link.setGate(false);
            // The next arm's profile follows the active plugin's game and its profile revision (as App::profileSync per frame).
            const uint32_t game = m_plugins.activeGame();
            const uint64_t rev = game ? m_profiles.rev(uint16_t(game)) : 0;
            // The motion test arms its own profile (game 65000): the game's profile is set again by the test's end, not here.
            if (!m_axt_on.load() && (game != m_tick_synced_game || rev != m_tick_synced_rev)) {
                m_tick_synced_game = game; m_tick_synced_rev = rev;
                // APP48 (= app-47 App::profileSync): the active plugin's raw_emit / iRacing rate_mode follow the profile's cue mode
                // (setParam saves it in the profile through the hook: rev + 1, taken at the next tick).
                syncPluginTiming(game);
                m_link.setProfile(profileArm(uint16_t(game)));
                m_tick_prof_fix.fetch_add(1);
            }
            // (Later milestone: the Mini / legacy board output at this rate.)
        }
        clk.end();
        m_tick_parks.fetch_add(1);
    }
    m_tick_running.store(false);
}

cJSON* EngineCore::tickJson() const {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "hz", m_tick_hz.load());
    cJSON_AddBoolToObject(o, "running", m_tick_running.load());
    cJSON_AddNumberToObject(o, "ticks", double(m_ticks.load()));
    cJSON_AddNumberToObject(o, "late_over_1ms", double(m_tick_late1.load()));
    cJSON_AddNumberToObject(o, "missed", double(m_tick_missed.load()));
    cJSON_AddNumberToObject(o, "parks", double(m_tick_parks.load()));
    cJSON_AddNumberToObject(o, "profile_syncs", double(m_tick_prof_fix.load()));
    std::vector<float> v;
    double mx = 0;
    {
        std::lock_guard<std::mutex> g(m_tick_lock);
        const size_t n = std::min(m_tick_pos, kTickRing);
        if (n) v.assign(m_tick_late_ms.begin(), m_tick_late_ms.begin() + long(n));
        mx = m_tick_late_max_ms;
    }
    cJSON* l = cJSON_CreateObject();
    cJSON_AddNumberToObject(l, "window_ticks", double(v.size()));
    if (!v.empty()) {
        std::sort(v.begin(), v.end());
        auto q = [&](double p) { return double(v[std::min(v.size() - 1, size_t(p * double(v.size() - 1) + 0.5))]); };
        cJSON_AddNumberToObject(l, "p50_ms", q(0.5)); cJSON_AddNumberToObject(l, "p99_ms", q(0.99));
        cJSON_AddNumberToObject(l, "p999_ms", q(0.999)); cJSON_AddNumberToObject(l, "max_ms", double(v.back()));
    }
    cJSON_AddNumberToObject(l, "max_since_start_ms", mx);
    cJSON_AddItemToObject(o, "lateness", l);
    return o;
}

Reply EngineCore::execute(const std::string& cmd, const std::string& args_json, int timeout_ms) {
    if (m_quit.load() || !m_started.load()) return err_of("SHUTDOWN", "the engine is shutting down");
    Job* j = new Job; j->cmd = cmd; j->args = args_json;
    std::future<Reply> f = j->done.get_future();
    { std::lock_guard<std::mutex> g(m_qlock); m_queue.push_back(j); m_qcv.notify_one(); }
    if (f.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready)
        return err_of("TIMEOUT", "the core thread did not answer in " + std::to_string(timeout_ms) + " ms (the command still runs)");
    return f.get();
}

// ── the one stop routine ────────────────────────────────────────────
std::string EngineCore::stopAll(StopKind kind, const char* source) {
    const double t = qpc_seconds();
    const bool open = m_link.isOpen();
    if (m_axt_on.load() && !(source && !strncmp(source, "axis test", 9))) {   // the motion test ends with any stop (its thread sees this)
        std::lock_guard<std::mutex> g(m_axt_lock); m_axt_abort_src = source ? source : "?"; m_axt_abort.store(true);
    }
    m_motion.store(false);
    {   // APP48: a homing in hand (the engine's, or the board's own auto-home) stops at once: COM:STOP (the board drops the reference)
        const R14LinkStatus hs = m_link.status();
        // An attempt under way only: the real board keeps DONE / FAIL after its last attempt (FIELD / ARMING / SEEK are the
        // running states; the simulated board says SEEKING). Testing "not IDLE" made every STOP on the rig board a COM:STOP
        // (hard stop, reference dropped) once the board had tried to home by itself: seen on the rig 2026-12-05.
        const std::string& ahl = hs.autohomea_line;
        const bool board_ah = ahl.find("state=FIELD") != std::string::npos || ahl.find("state=ARMING") != std::string::npos || ahl.find("state=SEEK") != std::string::npos;
        if (open && (hs.state == "HOMING" || hs.home_op == "busy" || board_ah)) { std::string e; m_link.homeStop(e); }
        // APP48: a run the board still holds from an earlier session (this link has none): its ordered end
        if (open && kind == StopKind::Stop && hs.board_state == 11 && (hs.state == "READY" || hs.state == "ENDED")) { std::string e; m_link.stopBoardRun(e); }
    }
    if (kind == StopKind::EStop) {
        m_link.estop();          // COM:STOP first: nothing ordered goes out ahead of it
        m_link.setGate(false);
        m_link.bumpStop();
        m_estops.fetch_add(1);
    } else {
        m_link.stop();           // COM:STREAM STOP (ordered: the walk home)
        m_link.setGate(false);
        m_link.bumpStop();
        m_stops.fetch_add(1);
    }
    m_last_stop_t.store(t);
    rigNoteStop(source);   // UI2: a stop ends "follow the game" until the next deliberate Start (or auto-follow after a home)
    m_log.write("stop", "%s from %s (link %s)", kind == StopKind::EStop ? "E-STOP" : "STOP", source ? source : "?", open ? "open" : "closed");
    cJSON* o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "kind", kind == StopKind::EStop ? "estop" : "stop");
    cJSON_AddStringToObject(o, "source", source ? source : "");
    cJSON_AddBoolToObject(o, "link_open", open);
    cJSON_AddNumberToObject(o, "t", t);
    cJSON_AddBoolToObject(o, "requested", true);
    return print_free(o);
}

void EngineCore::lastGasp() {
    // A crashed thread may hold any lock: only the link's request (an atomic and an event) and bounded sleeps.
    m_link.stop();
    m_link.setGate(false);
    Sleep(400);
    m_link.flushLog();
    m_log.flush();
}

// ── state ───────────────────────────────────────────────────────────
std::string EngineCore::tooltip() const {
    const TrayState t = trayState();
    const char* words = "";
    switch (t) {
        // UI2 round 2 vocabulary: "rig software" (this program), "rig controller" (the board)
        case TrayState::NoBoard: words = "rig controller not connected"; break;
        case TrayState::StatusOnly: words = "connected"; break;
        case TrayState::NeedsHome: words = "rig needs homing"; break;
        case TrayState::Ready: words = "ready"; break;
        case TrayState::Streaming: words = "following the game"; break;
        case TrayState::Holding: words = "no game data (holding / walking home)"; break;
        case TrayState::Fault: words = "FAULT"; break;
    }
    std::string sim = m_link.isOpen() && m_link.status().simulated ? " [simulated rig controller]" : "";
    const std::string game = selectedGameName();   // the game the rig is set to (the tray's Game menu)
    return std::string("6DOF rig software: ") + words + (game.empty() ? std::string(" | no game chosen") : " | " + game) + sim;
}

cJSON* EngineCore::statusPushJson() const {
    const R14LinkStatus s = m_link.status();
    cJSON* o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "state", tray_state_name(tray_state_of(s)));
    cJSON_AddStringToObject(o, "link_state", s.state.c_str());
    cJSON_AddStringToObject(o, "why", s.why.c_str());
    cJSON_AddBoolToObject(o, "open", s.open);
    cJSON_AddBoolToObject(o, "simulated", s.simulated);
    cJSON_AddBoolToObject(o, "gate", s.gate);
    cJSON_AddNumberToObject(o, "sent_raw", (double)s.tx_raw);
    cJSON_AddNumberToObject(o, "samples_in", (double)s.samples_in);
    cJSON_AddNumberToObject(o, "holds", (double)s.holds);
    cJSON_AddStringToObject(o, "profile_state", s.profile_state.c_str());
    cJSON_AddNumberToObject(o, "t", qpc_seconds());
    return o;
}

cJSON* EngineCore::engineStateJson() const {
    const R14LinkStatus s = m_link.status();
    cJSON* o = cJSON_CreateObject();
    const TrayState t = tray_state_of(s);
    cJSON_AddStringToObject(o, "state", tray_state_name(t));
    cJSON_AddStringToObject(o, "tooltip", tooltip().c_str());
    cJSON_AddStringToObject(o, "instance", m_opt.instance.c_str());
    cJSON_AddNumberToObject(o, "pid", (double)GetCurrentProcessId());
    cJSON_AddNumberToObject(o, "port", m_opt.port);
    cJSON_AddNumberToObject(o, "uptime_s", qpc_seconds() - m_t_start);
    cJSON_AddBoolToObject(o, "test_seams", m_opt.test_seams);
    cJSON_AddBoolToObject(o, "motion", m_motion.load());
    cJSON_AddNumberToObject(o, "stops", (double)m_stops.load());
    cJSON_AddNumberToObject(o, "estops", (double)m_estops.load());
    cJSON_AddNumberToObject(o, "last_stop_t", m_last_stop_t.load());
    cJSON_AddBoolToObject(o, "power_throttling_off", m_throttle_off.load());
    cJSON_AddNumberToObject(o, "second_launches", m_second_launches.load());
    { std::lock_guard<std::mutex> g(m_info_lock); cJSON_AddStringToObject(o, "core_busy", m_busy.c_str()); }
    cJSON* b = cJSON_CreateObject();
    cJSON_AddBoolToObject(b, "open", s.open);
    cJSON_AddBoolToObject(b, "simulated", s.simulated);
    cJSON_AddBoolToObject(b, "status_only", s.token_auto);
    cJSON_AddStringToObject(b, "link_state", s.state.c_str());
    cJSON_AddStringToObject(b, "why", s.why.c_str());
    cJSON_AddStringToObject(b, "port", s.port.c_str());
    cJSON_AddStringToObject(b, "build_line", s.build_line.c_str());
    if (s.home6_caps && s.home_state.ok) { cJSON_AddNumberToObject(b, "homed", s.home_state.homed); cJSON_AddBoolToObject(b, "needs_home", s.needs_home()); }
    else { cJSON_AddNullToObject(b, "homed"); cJSON_AddNullToObject(b, "needs_home"); }
    cJSON_AddStringToObject(b, "profile_state", s.profile_state.c_str());
    {
        std::lock_guard<std::mutex> g(m_info_lock);
        cJSON_AddStringToObject(b, "note", m_board_note.c_str());
    }
    cJSON_AddItemToObject(o, "board", b);
    {
        std::lock_guard<std::mutex> g(m_info_lock);
        cJSON* p = cJSON_CreateObject();
        cJSON_AddNumberToObject(p, "active", m_active_plugin);
        cJSON_AddStringToObject(p, "name", m_active_plugin_name.c_str());
        cJSON_AddNumberToObject(p, "game", m_active_game);
        cJSON_AddItemToObject(o, "plugin", p);
        cJSON_AddStringToObject(o, "session", m_session_note.c_str());
    }
    cJSON* tr = cJSON_CreateObject();
    cJSON_AddBoolToObject(tr, "enabled", m_opt.tray);
    cJSON_AddBoolToObject(tr, "added", m_tray_added.load());
    cJSON_AddNumberToObject(tr, "adds", m_tray_adds.load());
    cJSON_AddNumberToObject(tr, "readds", m_tray_readds.load());
    cJSON_AddItemToObject(o, "tray", tr);
    cJSON_AddItemToObject(o, "tick", tickJson());
    return o;
}

// ── read-only verbs (caller's thread) ───────────────────────────────
Reply EngineCore::read(const std::string& cmd, cJSON* a) {
    if (cmd == "hello") {
        const int capi = (int)num(a, "api", kApi);
        if (capi < kApiMin) return err_of("VERSION", "client api " + std::to_string(capi) + " is older than the engine's minimum " + std::to_string(kApiMin));
        cJSON* o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "app", "stewart-engine");
        cJSON_AddStringToObject(o, "engine_version", kEngineVersion);
        cJSON_AddNumberToObject(o, "api", kApi);
        cJSON_AddNumberToObject(o, "api_min", kApiMin);
        cJSON_AddStringToObject(o, "protocol", "jsonl-1");
        cJSON_AddStringToObject(o, "client", strarg(a, "client", ""));
        cJSON_AddStringToObject(o, "instance", m_opt.instance.c_str());
        cJSON_AddNumberToObject(o, "pid", (double)GetCurrentProcessId());
        cJSON_AddStringToObject(o, "state", tray_state_name(trayState()));
        const char* tok[] = {"state", "motion", "test"};
        cJSON_AddItemToObject(o, "token_required_for", cJSON_CreateStringArray(tok, 3));
        const char* topics[] = {"status", "log", "rig", "plot"};
        cJSON_AddItemToObject(o, "topics", cJSON_CreateStringArray(topics, 4));
        cJSON_AddNumberToObject(o, "subscribe_hz_min", 1);
        cJSON_AddNumberToObject(o, "subscribe_hz_max", 100);
        return ok_of(o);
    }
    if (cmd == "ping") {
        cJSON* o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "app", "stewart-engine");
        cJSON_AddNumberToObject(o, "api", kApi);
        cJSON_AddBoolToObject(o, "documentation_mode", false);
        cJSON_AddBoolToObject(o, "running", true);
        cJSON_AddNumberToObject(o, "frame_count", 0);   // no frames: the engine draws nothing
        return ok_of(o);
    }
    if (cmd == "capabilities") {
        int n = 0; const VerbDef* t = verb_table(&n);
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "api", kApi);
        cJSON_AddBoolToObject(o, "hardware_io_allowed", m_opt.allow_real_port);
        cJSON* arr = cJSON_CreateArray(); cJSON* cmds = cJSON_CreateArray();
        for (int i = 0; i < n; ++i) {
            if (t[i].cls == VerbClass::Test && !m_opt.test_seams) continue;
            cJSON* v = cJSON_CreateObject();
            cJSON_AddStringToObject(v, "verb", t[i].name); cJSON_AddStringToObject(v, "class", verb_class_name(t[i].cls));
            cJSON_AddStringToObject(v, "what", t[i].what);
            cJSON_AddItemToArray(arr, v);
            if (t[i].cls != VerbClass::UiOnly && t[i].cls != VerbClass::Later) cJSON_AddItemToArray(cmds, cJSON_CreateString(t[i].name));
        }
        cJSON_AddItemToObject(o, "verbs", arr);
        cJSON_AddItemToObject(o, "commands", cmds);
        return ok_of(o);
    }
    if (cmd == "engine_state") return ok_of(engineStateJson());
    if (cmd == "status") {
        cJSON* o = statusPushJson();
        cJSON_AddBoolToObject(o, "running", true);
        cJSON_AddNumberToObject(o, "frame_count", 0);
        return ok_of(o);
    }
    if (cmd == "r14_status") return ok_of(r14_status_json(m_link.status()));
    if (cmd == "log_tail") {
        int n = (int)num(a, "n", 30); if (n < 1) n = 1; if (n > 500) n = 500;
        const uint64_t newest = m_log.newest();
        std::vector<LogLine> v; m_log.since(newest > uint64_t(n) ? newest - uint64_t(n) : 0, size_t(n), v);
        cJSON* arr = cJSON_CreateArray();
        for (const auto& l : v) {
            cJSON* x = cJSON_CreateObject();
            cJSON_AddNumberToObject(x, "seq", (double)l.seq); cJSON_AddNumberToObject(x, "t", l.t);
            cJSON_AddStringToObject(x, "wall", l.wall.c_str()); cJSON_AddStringToObject(x, "source", l.src.c_str()); cJSON_AddStringToObject(x, "msg", l.msg.c_str());
            cJSON_AddItemToArray(arr, x);
        }
        cJSON* o = cJSON_CreateObject(); cJSON_AddItemToObject(o, "lines", arr); cJSON_AddStringToObject(o, "file", m_log.path().c_str());
        return ok_of(o);
    }
    if (cmd == "perf") {
        cJSON* o = cJSON_CreateObject();
        FILETIME c, e, k, u;
        if (GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u)) {
            auto ft = [](const FILETIME& f) { return double((uint64_t(f.dwHighDateTime) << 32) | f.dwLowDateTime) / 1e7; };
            cJSON_AddNumberToObject(o, "cpu_kernel_s", ft(k)); cJSON_AddNumberToObject(o, "cpu_user_s", ft(u));
        }
        ULONG64 cyc = 0; QueryProcessCycleTime(GetCurrentProcess(), &cyc); cJSON_AddNumberToObject(o, "cycles", (double)cyc);
        PROCESS_MEMORY_COUNTERS_EX pm; memset(&pm, 0, sizeof(pm)); pm.cb = sizeof(pm);
        if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pm, sizeof(pm))) {
            cJSON_AddNumberToObject(o, "working_set_mb", double(pm.WorkingSetSize) / 1048576.0);
            cJSON_AddNumberToObject(o, "private_mb", double(pm.PrivateUsage) / 1048576.0);
        }
        DWORD hc = 0; GetProcessHandleCount(GetCurrentProcess(), &hc); cJSON_AddNumberToObject(o, "handles", hc);
        int threads = 0;
        HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0);
        if (snap != INVALID_HANDLE_VALUE) {
            THREADENTRY32 te; te.dwSize = sizeof(te);
            for (BOOL okk = Thread32First(snap, &te); okk; okk = Thread32Next(snap, &te)) if (te.th32OwnerProcessID == GetCurrentProcessId()) ++threads;
            CloseHandle(snap);
        }
        cJSON_AddNumberToObject(o, "threads", threads);
        cJSON* w = cJSON_CreateObject();
        const R14ThreadPerf lp = m_link.perf(false);
        cJSON_AddNumberToObject(w, "core", (double)m_core_wakes.wakes());
        cJSON_AddNumberToObject(w, "main", m_main_wakes ? (double)m_main_wakes->wakes() : 0.0);
        cJSON_AddNumberToObject(w, "link", (double)lp.link_wakes);
        cJSON_AddNumberToObject(w, "heartbeat", (double)lp.keep_wakes);
        cJSON_AddNumberToObject(w, "stream", (double)m_stream.wakeCounter().wakes());
        cJSON_AddNumberToObject(w, "tick", (double)m_tick_wakes.wakes());
        cJSON_AddItemToObject(o, "wakes", w);
        cJSON_AddNumberToObject(o, "t", qpc_seconds());
        return ok_of(o);
    }
    if (cmd == "plugin_list") {
        std::lock_guard<std::mutex> g(m_info_lock);
        cJSON* o = cJSON_CreateObject();
        cJSON_AddItemToObject(o, "plugins", cJSON_Parse(m_plugin_summary_json.c_str()));
        cJSON_AddNumberToObject(o, "active", m_active_plugin);
        cJSON_AddNumberToObject(o, "active_game", m_active_game);
        cJSON_AddStringToObject(o, "dir", m_opt.paths.plugin_dir.c_str());
        return ok_of(o);
    }
    if (cmd == "game_list") return ok_of(gameListJson());   // immutable after the start (packages are read once)
    if (cmd == "profile_list") {
        cJSON* o = cJSON_CreateObject(); cJSON* l = cJSON_CreateArray();
        for (const auto& p : m_profiles.list()) {
            cJSON* x = cJSON_CreateObject();
            cJSON_AddNumberToObject(x, "game_id", p.game_id); cJSON_AddStringToObject(x, "key", p.key.c_str());
            cJSON_AddStringToObject(x, "name", p.name.c_str()); cJSON_AddBoolToObject(x, "verified", p.verified);
            cJSON_AddStringToObject(x, "digest", r14wire::hex8(gp::digest(p)).c_str());
            cJSON_AddNumberToObject(x, "rev", (double)m_profiles.rev(p.game_id));
            cJSON_AddItemToArray(l, x);
        }
        cJSON_AddItemToObject(o, "profiles", l); cJSON_AddStringToObject(o, "dir", m_profiles.dir().c_str());
        return ok_of(o);
    }
    if (cmd == "profile_get") {
        gp::GameProfile p; bool found = false;
        cJSON* g = a ? cJSON_GetObjectItem(a, "game") : nullptr; cJSON* k = a ? cJSON_GetObjectItem(a, "key") : nullptr;
        if (cJSON_IsNumber(g)) found = m_profiles.get(uint16_t(g->valueint), p);
        else if (cJSON_IsString(k)) found = m_profiles.getByKey(k->valuestring, p);
        else { std::lock_guard<std::mutex> gg(m_info_lock); found = m_active_game && m_profiles.get(uint16_t(m_active_game), p); }
        if (!found) return err_of("BAD_ARGS", "no such profile ({game} or {key}; none active)");
        cJSON* o = cJSON_CreateObject();
        cJSON_AddItemToObject(o, "profile", cJSON_Parse(gp::to_json(p).c_str()));
        cJSON_AddStringToObject(o, "digest", r14wire::hex8(gp::digest(p)).c_str());
        cJSON_AddStringToObject(o, "canon", gp::canon_text(p).c_str());
        cJSON* lines = cJSON_CreateArray(); for (const auto& l : gp::lines(p)) cJSON_AddItemToArray(lines, cJSON_CreateString(l.c_str()));
        cJSON_AddItemToObject(o, "lines", lines);
        {   // UI2: the preset's own washout (what "default" means for a per-axis change)
            const r14::CueWash pw = r14::cuewash::of_preset(p.preset);
            cJSON* d = cJSON_AddObjectToObject(o, "defaults");
            cJSON_AddItemToObject(d, "wash_hp_mhz", cJSON_CreateIntArray((const int*)pw.hp_mhz, 6));
            // UI2 round 5: seconds until a steady push has faded back to the middle (below 10 %), per motion (ui2::return_time_s)
            cJSON* rs = cJSON_AddArrayToObject(o, "return_s");
            for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(rs, cJSON_CreateNumber(std::round(ui2::cue_return_s(p, i) * 100.0) / 100.0));
            cJSON* sd = cJSON_AddArrayToObject(o, "smooth_delay_s");   // round 6: what the motion's extra smoothing adds (shown apart)
            for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(sd, cJSON_CreateNumber(std::round(ui2::smooth_delay_s(p, i) * 100.0) / 100.0));
        }
        return ok_of(o);
    }
    if (cmd == "profile_state") {
        const R14LinkStatus s = m_link.status();
        cJSON* o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "state", s.profile_state.c_str());
        cJSON_AddBoolToObject(o, "board_caps", s.profile_caps);
        cJSON_AddNumberToObject(o, "game", s.profile_game);
        cJSON_AddStringToObject(o, "key", s.profile_key.c_str());
        cJSON_AddStringToObject(o, "digest_app", s.profile_digest_app.c_str());
        cJSON_AddStringToObject(o, "digest_board", s.profile_digest_board.c_str());
        cJSON_AddStringToObject(o, "why", s.profile_why.c_str());
        cJSON_AddNumberToObject(o, "dropped_other_game", (double)s.profile_dropped);
        const R14ProfileArm nx = m_link.profile();   // the profile the NEXT arm binds (follows the active plugin at once)
        cJSON* n = cJSON_CreateObject();
        cJSON_AddBoolToObject(n, "set", nx.set); cJSON_AddNumberToObject(n, "game", nx.game); cJSON_AddStringToObject(n, "key", nx.key.c_str());
        cJSON_AddStringToObject(n, "digest", nx.set ? r14wire::hex8(nx.digest).c_str() : ""); cJSON_AddNumberToObject(n, "rev", double(nx.rev));
        cJSON_AddItemToObject(o, "next", n);
        { std::lock_guard<std::mutex> g(m_info_lock); cJSON_AddNumberToObject(o, "active_game", m_active_game); }
        return ok_of(o);
    }
    if (cmd == "settings_get") {
        const Settings& st = m_opt.settings; const Paths& p = m_opt.paths;
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "control_port", st.control_port); cJSON_AddNumberToObject(o, "port_in_use", m_opt.port);
        cJSON_AddStringToObject(o, "board_mode", st.board_mode.c_str()); cJSON_AddBoolToObject(o, "board_open_at_start", st.board_open_at_start);
        cJSON_AddBoolToObject(o, "ui_launch_enabled", st.ui_launch_enabled); cJSON_AddNumberToObject(o, "ui_control_port", st.ui_control_port);
        cJSON_AddBoolToObject(o, "autostart_real", st.autostart_real);
        cJSON* pp = cJSON_CreateObject();
        cJSON_AddStringToObject(pp, "exe_dir", p.exe_dir.c_str()); cJSON_AddStringToObject(pp, "plugin_dir", p.plugin_dir.c_str());
        cJSON_AddStringToObject(pp, "data_dir", p.data_dir.c_str()); cJSON_AddStringToObject(pp, "settings_file", p.settings_file.c_str());
        cJSON_AddStringToObject(pp, "token_file", p.token_file.c_str()); cJSON_AddStringToObject(pp, "profile_dir", p.profile_dir.c_str());
        cJSON_AddStringToObject(pp, "log_dir", p.log_dir.c_str()); cJSON_AddStringToObject(pp, "crash_dir", p.crash_dir.c_str());
        cJSON_AddStringToObject(pp, "log_file", m_log.path().c_str());
        char cwd[1024] = {}; GetCurrentDirectoryA(sizeof(cwd), cwd); cJSON_AddStringToObject(pp, "working_dir_not_used", cwd);
        cJSON_AddItemToObject(o, "paths", pp);
        return ok_of(o);
    }
    if (cmd == "autostart_get") {
        cJSON* o = cJSON_CreateObject();
        std::lock_guard<std::mutex> g(m_info_lock);
        cJSON_AddBoolToObject(o, "real_registry", m_opt.settings.autostart_real && !m_opt.test_seams);
        cJSON_AddStringToObject(o, "dry_run_record", m_autostart_record.c_str());
        cJSON_AddStringToObject(o, "record_file", (m_opt.paths.data_dir + "\\autostart_dryrun.json").c_str());
        return ok_of(o);
    }
    if (cmd == "stream_stats") {
        const InputStreamCounters k = m_stream.counters();
        cJSON* o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "allocated", m_stream_alloc);
        cJSON_AddBoolToObject(o, "active", k.active);
        cJSON_AddNumberToObject(o, "activations", double(k.activations));
        cJSON_AddNumberToObject(o, "pumps", double(k.pumps));
        cJSON_AddNumberToObject(o, "drained", double(k.drained));
        cJSON_AddNumberToObject(o, "first_seq", double(k.first_seq));
        cJSON_AddNumberToObject(o, "last_seq", double(k.last_seq));
        cJSON_AddNumberToObject(o, "seq_breaks", double(k.seq_breaks));
        cJSON_AddNumberToObject(o, "seq_missing", double(k.seq_missing));
        cJSON_AddNumberToObject(o, "overruns", double(k.overruns));
        cJSON_AddNumberToObject(o, "rate_hz", k.rate_hz);
        cJSON_AddNumberToObject(o, "delay_ms_mean", k.delay_ms_mean);
        cJSON_AddNumberToObject(o, "delay_ms_max", k.delay_ms_max);
        cJSON_AddNumberToObject(o, "pump_gap_ms_max", k.pump_gap_ms_max);
        cJSON_AddNumberToObject(o, "tap_total", double(k.tap_total));
        return ok_of(o);
    }
    if (cmd == "session_get") {
        fs::path sp(widen(m_opt.settings.session_file));
        if (sp.is_relative()) sp = fs::path(widen(m_opt.paths.exe_dir)) / sp;
        bool ok = false; const std::string text = read_text(narrow(sp.wstring()), ok);
        if (!ok) return err_of("BAD_ARGS", "no session file " + narrow(sp.wstring()));
        cJSON* r = cJSON_Parse(text.c_str());
        if (!r) return err_of("BAD_ARGS", "session file is not JSON");
        cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "file", narrow(sp.wstring()).c_str()); cJSON_AddItemToObject(o, "session", r);
        return ok_of(o);
    }
    { Reply rr; if (rigRead(cmd, a, rr)) return rr; }   // UI2
    return err_of("UNKNOWN_VERB", "not a read verb: " + cmd);
}

// ── state-changing / motion verbs (core thread) ─────────────────────
Reply EngineCore::handle(const std::string& cmd, cJSON* a) {
    if (m_axt_on.load()) {
        // The motion test owns the motion while it runs: whatever would start, arm, home, change the board or switch the game waits
        // for its end. STOP (any stop verb) is never queued here: it always goes straight through stopAll and ends the test.
        static const char* kBusy[] = {"follow", "home", "profile_resend", "session_arm", "r14_arm", "r14_open", "r14_close", "board_status_open",
                                      "motion", "plugin", "game_activate", "motion_preset_apply", "motion_preset_clear", "rig_load_set", "gear_confirm",
                                      "pause_resume", "pause_calibrate", "board_approve", "board_forget", "tick_set", "axis_test_start", "debug_feed"};
        for (const char* b : kBusy) if (cmd == b)
            return err_of("REFUSED", cmd == "axis_test_start" ? "The motion test is already running." :
                                     "The motion test is running. Press STOP to end it (or wait for it to finish), then try again.");
    }
    if (cmd == "axis_test_settings_set") return axisTestSettings(a);
    if (cmd == "debug_axis_test") { if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off"); return axisTestDebug(); }
    if (cmd == "board_status_open") return openBoardStatus();
    if (cmd == "r14_open") {
        R14LinkConfig c; std::string err;
        if (!r14_config_from_json(a, c, err)) return err_of("BAD_ARGS", err);
        return openLink(c);
    }
    if (cmd == "r14_close") {
        const double t0 = qpc_seconds();
        m_link.close();
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "open", false); cJSON_AddNumberToObject(o, "close_ms", (qpc_seconds() - t0) * 1000.0);
        housekeeping();
        return ok_of(o);
    }
    if (cmd == "plugin") return pluginVerb(a);
    if (cmd == "game_activate") {
        const char* key = strarg(a, "key", nullptr);
        if (!key) return err_of("BAD_ARGS", "game_activate {key}");
        // the one path of the API, the tray's Game menu and the chooser: refused while following, the choice stored
        return chooseGame(key, strarg(a, "source", "api"));
    }
    if (cmd == "debug_games" || cmd == "debug_tray") return gameSeams(cmd, a);
    if (cmd == "plugin_param_set") {
        const int idx = m_plugins.activeIndex();
        if (idx < 0) return err_of("REFUSED", "no active plugin");
        const auto& p = m_plugins.plugins()[size_t(idx)];
        const char* name = strarg(a, "name", "");
        cJSON* v = a ? cJSON_GetObjectItem(a, "value") : nullptr;
        const StewartParamDef* def = nullptr;
        if (p.info) for (int i = 0; i < p.info->param_count; ++i) if (!strcmp(p.info->params[i].name, name)) def = &p.info->params[i];
        if (!def || !p.fn_set_param) return err_of("BAD_ARGS", "unknown parameter (or the plugin takes none)");
        if (!cJSON_IsNumber(v) || !std::isfinite(v->valuedouble) || v->valuedouble < def->min_val || v->valuedouble > def->max_val)
            return err_of("BAD_ARGS", "value outside the parameter's range");
        m_plugins.setParam(name, float(v->valuedouble));
        cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "name", name); cJSON_AddNumberToObject(o, "value", v->valuedouble);
        return ok_of(o);
    }
    if (cmd == "ui_launch") return launchUi(boolarg(a, "dry_run", false));
    if (cmd == "autostart_set") {
        cJSON* on = a ? cJSON_GetObjectItem(a, "on") : nullptr;
        if (!cJSON_IsBool(on)) return err_of("BAD_ARGS", "autostart_set needs {on: true|false}");
        return autostartSet(cJSON_IsTrue(on));
    }
    if (cmd == "quit") {
        m_log.write("engine", "quit requested over the control API");
        if (m_on_quit) m_on_quit();
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "quitting", true); return ok_of(o);
    }
    if (cmd == "motion") {
        const bool on = boolarg(a, "on", true);
        if (!on) { stopAll(StopKind::Stop, "motion off"); cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "motion_started", false); return ok_of(o); }
        m_motion.store(true); m_link.setGate(true); tickWake();
        m_log.write("motion", "gate open (motion on)");
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "motion_started", true); return ok_of(o);
    }
    if (cmd == "r14_arm") {
        std::string err;
        setThrottling(true); tickWake();
        if (!m_link.arm(err)) { housekeeping(); return err_of("REFUSED", err); }
        m_log.write("motion", "arm requested");
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "requested", true); return ok_of(o);
    }
    if (cmd == "session_arm") return sessionArm(a);
    if (cmd == "tick_set") {
        const int hz = (int)num(a, "hz", 0);
        if (hz < 50 || hz > 1000) return err_of("BAD_ARGS", "tick_set {hz: 50..1000}");
        { const TrayState t = trayState();
          if (m_motion.load() || t == TrayState::Streaming || t == TrayState::Holding)
              return err_of("REFUSED", "tick_set: at rest only (motion off, no run in hand)"); }
        m_tick_hz.store(hz); tickWake();
        { std::lock_guard<std::mutex> g(m_tick_lock); m_tick_pos = 0; m_tick_late_max_ms = 0; }
        m_tick_late1.store(0); m_tick_missed.store(0);
        m_log.write("tick", "motion tick %d Hz (lateness window reset)", hz);
        cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "hz", hz); return ok_of(o);
    }
    if (cmd == "debug_sleep") {
        if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off");
        int ms = (int)num(a, "ms", 1000); if (ms < 0) ms = 0; if (ms > 60000) ms = 60000;
        Sleep(DWORD(ms));
        cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "slept_ms", ms); return ok_of(o);
    }
    if (cmd == "debug_sim_cued") {
        if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off");
        if (boolarg(a, "clear", false)) { r14_sim_cued_clear(); cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "cleared", true); return ok_of(o); }
        std::vector<R14SimCued> v; r14_sim_cued(v);
        uint64_t cued = 0, not_cued = 0, wrong = 0, back = 0, runs = 0, skips = 0; uint32_t prev = 0; bool have = false;
        for (const auto& c : v) {
            if (c.cued) ++cued; else ++not_cued;
            if (c.cued && c.tag != c.bound) ++wrong;
            // A new run starts its frame index again (small n after a large one): counted as a run, not as out of order.
            if (!have || (c.n < prev && c.n <= 2)) { ++runs; have = true; }
            else if (c.n <= prev) ++back;
            else if (c.n > prev + 1) ++skips;
            prev = c.n;
        }
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "total", double(v.size())); cJSON_AddNumberToObject(o, "cued", double(cued));
        cJSON_AddNumberToObject(o, "not_cued", double(not_cued)); cJSON_AddNumberToObject(o, "wrong_tag", double(wrong));
        cJSON_AddNumberToObject(o, "out_of_order", double(back)); cJSON_AddNumberToObject(o, "runs", double(runs));
        cJSON_AddNumberToObject(o, "index_skips", double(skips));
        return ok_of(o);
    }
    if (cmd == "debug_flush_board_log") {
        if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off");
        m_link.flushLog();
        cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "t", qpc_seconds()); return ok_of(o);
    }
    if (cmd == "debug_crash") {
        if (!m_opt.test_seams) return err_of("REFUSED", "test seams are off");
        m_log.write("engine", "debug_crash: an access violation on the core thread now");
        volatile int* p = nullptr; *p = 42;   // the crash handler takes it
        return err_of("INTERNAL", "not reached");
    }
    { Reply rr; if (rigHandle(cmd, a, rr)) return rr; }   // UI2
    return err_of("UNKNOWN_VERB", "not a core verb: " + cmd);
}

std::string EngineCore::newBoardLogPath(const char* tag) {
    SYSTEMTIME st; GetLocalTime(&st);
    char b[96]; snprintf(b, sizeof(b), "\\board-%s-%04d%02d%02d-%02d%02d%02d-%lu.log", tag, st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond,
                         (unsigned long)GetCurrentProcessId());
    return m_opt.paths.log_dir + b;
}

Reply EngineCore::openLink(R14LinkConfig& c) {
    const bool sim = starts(c.port, "capture:");
    if (!sim) {
        // APP48: a real board only by its approved USB identity (or the explicit test relay); never a COM number.
        if (!m_opt.allow_real_port)
            return err_of("REFUSED", "REAL_PORT_REFUSED: this engine opens only the simulated board; a real board needs --allow-real-port");
        bool approved = false;
        for (const auto& b : m_opt.settings.boards) if (c.port == "usb:" + b.vid + ":" + b.pid + ":" + b.serial) approved = true;
        const bool tcp = starts(c.port, "tcp:") && !m_opt.test_board_tcp.empty() && c.port == "tcp:" + m_opt.test_board_tcp;
        if (!approved && !tcp) return err_of("REFUSED", "BOARD_NOT_APPROVED: a real board opens only by an approved USB identity (boards_list, board_approve)");
        c.allow_tcp = tcp;
    }
    if (m_link.isOpen()) return err_of("REFUSED", "already open (r14_close first)");
    std::string err;
    if (!m_link.open(c, err)) return err_of("REFUSED", err);
    m_link.setGate(m_motion.load());
    // The active plugin's profile is the link's next one (the open resets it to the config's).
    uint32_t game = 0; { std::lock_guard<std::mutex> g(m_info_lock); game = m_active_game; }
    if (game) m_link.setProfile(profileArm(uint16_t(game)));
    m_log.write("board", "open %s%s%s", c.port.c_str(), c.token_auto ? " (status only)" : "", c.dry ? " dry" : "");
    cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "open", true); cJSON_AddStringToObject(o, "port", c.port.c_str());
    return ok_of(o);
}

// APP48: the engine's board config: the session recipe's r14_open (the run's bounds, setup, token 11 = the board's own token that
// auto-home and every homing reference with), the port by mode, the simulated board's build. The open NEVER arms: arming is the
// follow / session verbs (token); the gate stays closed. Unlike M0/M1's status-only open (token_auto) it can home and arm later on
// the SAME open, so the board (real or simulated) keeps its homed state between homing and the run.
bool EngineCore::boardConfig(R14LinkConfig& c, std::string& err) {
    const Settings& s = m_opt.settings;
    fs::path sp(widen(s.session_file));
    if (sp.is_relative()) sp = fs::path(widen(m_opt.paths.exe_dir)) / sp;
    bool ok = false; const std::string text = read_text(narrow(sp.wstring()), ok);
    cJSON* root = ok ? cJSON_Parse(text.c_str()) : nullptr;
    cJSON* ro = root ? cJSON_GetObjectItem(root, "r14_open") : nullptr;
    if (!cJSON_IsObject(ro)) { if (root) cJSON_Delete(root); err = "session file " + narrow(sp.wstring()) + ": r14_open missing"; return false; }
    cJSON* args = cJSON_Duplicate(ro, 1); cJSON_Delete(root);
    { static const int kB[1] = {37}; cJSON_DeleteItemFromObject(args, "expect_build"); cJSON_AddItemToObject(args, "expect_build", cJSON_CreateIntArray(kB, 1)); }
    cJSON_DeleteItemFromObject(args, "expect_gear"); cJSON_AddNumberToObject(args, "expect_gear", 0);   // the board's confirmed gear decides (gear_confirm)
    const bool ok2 = r14_config_from_json(args, c, err);
    cJSON_Delete(args);
    if (!ok2) return false;
    c.token = R14LinkConfig::kAutoToken; c.token_auto = false;
    if (!m_opt.test_board_tcp.empty()) {   // TEST ONLY: the spare through the relay; the relay must report the approved spare's identity
        c.port = "tcp:" + m_opt.test_board_tcp; c.dry = true; c.log_path = newBoardLogPath("tcp");
        for (const auto& b : s.boards) if (b.name == "spare") c.tcp_expect_serial = b.serial;
        if (c.tcp_expect_serial.empty()) { err = "BOARD_NOT_APPROVED: the test relay needs an approved identity named \"spare\""; return false; }
        return true;
    }
    if (s.board_mode == "usb") {
        for (const auto& b : s.boards) if (b.name == s.board_use) { c.port = "usb:" + b.vid + ":" + b.pid + ":" + b.serial; break; }
        if (c.port.empty()) { err = "BOARD_NOT_APPROVED: no approved board named \"" + s.board_use + "\" (boards_list, then board_approve)"; return false; }
        c.dry = s.board_dry; c.log_path = newBoardLogPath("usb"); return true;
    }
    c.port = "capture:" + newBoardLogPath("sim");
    c.dry = false;   // the simulated board models the motion (homing, pause, silence walk); nothing physical moves
    c.sim_build = 37; c.sim_homing = s.sim_level >= 47 ? "42" : "41"; c.sim_profile = s.sim_level >= 47;
    c.sim_run_cap0 = c.sim_fixtick = c.sim_b46 = c.sim_b47 = s.sim_level >= 47;
    c.sim_b47c = s.sim_level >= 47;   // the simulated board is the branch's firmware: build 47c (estop_fastref=1)
    return true;
}

Reply EngineCore::openBoardStatus() {
    R14LinkConfig c; std::string err;
    m_board_wanted.store(true);
    if (!boardConfig(c, err)) {
        { std::lock_guard<std::mutex> g(m_info_lock); m_board_note = err; }
        m_log.write("board", "open: %s", err.c_str()); housekeeping(); return err_of("REFUSED", err);
    }
    const bool sim = starts(c.port, "capture:");
    if (sim) {   // the simulated board's arms and sensors as the homing tests set them (magnet edges 53..88 deg, arms at 0 deg)
        static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
        static bool halls_set = false;
        if (!halls_set) {
            halls_set = true; r14_sim_hall_reset(); for (int a = 0; a < 6; ++a) { R14SimHall h; h.center_deg = kEdges[a] + 5; h.width_deg = 10; h.start_deg = 0; r14_sim_hall_set(a, h); }
            // the simulated board's flash (its stored settings survive a restart of the rig software, as a real board's NVS does)
            bool ok = false; const std::string t = read_text(m_opt.paths.data_dir + "\\simulated_board_flash.txt", ok);
            if (ok && r14_sim_nvs_load_text(t)) { m_sim_flash = t; m_log.write("board", "simulated board: its flash loaded from the data folder"); }
        }
    }
    Reply r = openLink(c);
    if (r.ok) {
        for (int i = 0; i < 400; ++i) { const std::string st = m_link.status().state; if (st == "READY" || st == "FAULT") break; Sleep(10); }
        if (sim) simPrepare();
        m_link.setRigLoad(r14wire::RL_UNSET, 3000);   // the board's stored rig setup replaces it as soon as COM:AUTOHOME? is read
        ++m_board_reopens;
    }
    { std::lock_guard<std::mutex> g(m_info_lock); m_board_note = r.ok ? std::string("board open: ") + (sim ? "the simulated board" : c.port) + (c.dry ? " (dry)" : "") : r.error; }
    if (!r.ok) m_log.write("board", "open refused: %s", r.error.c_str());
    housekeeping();
    return r;
}

// APP48: the simulated board prepared the way a rig is prepared with the full app (docs/R14_FIRMWARE_BEHAVIOUR.md, first run): gear 1 confirmed
// (stored by build 46), each axis' home calibration (offset 0, dir +1, clock 0; max steps 110 deg). Only the simulated board; the real
// board keeps these in its NVS and the engine never writes them.
void EngineCore::simPrepare() {
    std::string err;
    const R14LinkStatus s0 = m_link.status();
    if (!s0.simulated || s0.state != "READY") return;
    auto wait_op = [&] { for (int i = 0; i < 300; ++i) { const std::string o = m_link.status().home_op; if (o != "busy") return o == "ok"; Sleep(10); } return false; };
    if (!(s0.gear == 1 && s0.gear_confirmed == 1)) {
        m_link.setGear(1, false, err); Sleep(150); m_link.setGear(1, true, err);
        for (int i = 0; i < 300; ++i) { const R14LinkStatus s = m_link.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known) break; Sleep(10); }
    }
    for (int a = 0; a < 6; ++a) {
        if (m_link.homecalSet(a, 0, 1, 0, err)) wait_op();
        if (m_link.homecalMax(a, int32_t(r14wire::deg_counts(110, 1)), err)) wait_op();
    }
    m_log.write("board", "simulated board prepared like the rig: gear 1 confirmed, home calibration of six axes (offset 0, max 110 deg)");
}

// APP48 (core thread, 1 Hz): the board's own settings and auto-home state are read back regularly between runs (COM:AUTOHOME?,
// COM:ESTOP?); a lost port closes the link ("not connected") and the engine opens it again for status: it never arms by itself.
void EngineCore::boardWatch() {
    const double now = qpc_seconds();
    const R14LinkStatus s = m_link.status();
    if (s.simulated) {   // the simulated board's flash to the data folder when it changed
        const std::string t = r14_sim_nvs_text();
        if (t != m_sim_flash) {
            const std::string path = m_opt.paths.data_dir + "\\simulated_board_flash.txt";
            { std::ofstream f(fs::path(widen(path + ".tmp")), std::ios::binary | std::ios::trunc); if (f) f << t; }
            MoveFileExW(widen(path + ".tmp").c_str(), widen(path).c_str(), MOVEFILE_REPLACE_EXISTING);
            m_sim_flash = t;
        }
    }
    if (s.open && s.port_lost) {
        m_log.write("board", "port lost (%s): link closed; the rig software opens it again for status when the board returns", s.port.c_str());
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = false; m_rig.stop_reason = "lost"; m_rig.board_lost = true; ++m_rig.change; }
        m_motion.store(false); m_link.setGate(false);
        m_link.close(); ++m_board_losses; m_board_lost_t = now; m_board_retry_t = now;
        { std::lock_guard<std::mutex> g(m_info_lock); m_board_note = "the connection to the rig controller was lost"; }
        housekeeping();
        return;
    }
    if (!s.open) {
        if (m_board_wanted.load() && now - m_board_retry_t > 2.0) {
            m_board_retry_t = now;
            R14LinkConfig c; std::string err;
            if (boardConfig(c, err)) {
                std::string vid, pid, serial; bool present = true;
                if (r14_usb_spec(c.port, vid, pid, serial)) {   // look before opening: only a present board with the identity
                    present = false;
                    for (const auto& d : r14_usb_list()) if (_stricmp(d.serial.c_str(), serial.c_str()) == 0 && _stricmp(d.vid.c_str(), vid.c_str()) == 0) present = true;
                }
                if (present) { Reply r = openBoardStatus(); if (r.ok) m_log.write("board", "board back: opened again for status (nothing armed)"); }
            }
        }
        return;
    }
    const bool between = s.state == "READY" || s.state == "ENDED" || s.state == "FAULT";
    bool want; { std::lock_guard<std::mutex> g(m_rig.lock); want = m_rig.want_follow || m_rig.arming; }
    if (want) return;   // an arm is wanted: no board reads in its way (the link refuses an arm while a read is in hand)
    if (between && s.home_op != "busy" && s.autohome_caps && now - m_board_read_t > 1.5) {
        m_board_read_t = now; std::string err; m_link.autohomeRead(err);
        // the board's own homing in progress: its seek's progress too. Only FIELD / ARMING / SEEK are an attempt under way: the
        // board keeps DONE / FAIL after an attempt until the next trigger (before: "not IDLE" read COM:SEEK6? every 1.5 s for ever).
        const std::string& ahl = s.autohomea_line;
        if (ahl.find("state=FIELD") != std::string::npos || ahl.find("state=ARMING") != std::string::npos || ahl.find("state=SEEK") != std::string::npos) m_link.seek6Read(err);
    }
    if (between && s.home_op != "busy" && s.estop_caps && now - m_board_es_t > 5.0) { m_board_es_t = now; std::string err; m_link.estopRead(err); }
}

// APP48 (= app-47 App::profileSync): the active plugin's cue-mode parameters (its game package's cue_mode_params: AC raw_emit,
// iRacing rate_mode) follow the game profile's cue mode; a change is kept in the profile by the parameter hook. Called before an
// arm, after a profile change and by the motion tick. Only a parameter the active plugin declares is set.
void EngineCore::syncPluginTiming(uint32_t game) {
    gp::GameProfile p;
    if (!game || m_plugins.activeGame() != game || !m_profiles.get(uint16_t(game), p)) return;
    const int idx = m_plugins.activeIndex();
    if (idx < 0) return;
    const bool fixed = p.cue_mode == gp::CUE_FIXED_TICK;
    for (const auto& c : cueModeParams(game)) {
        bool declared = false;
        for (const auto& pv : m_plugins.plugins()[size_t(idx)].param_values) if (pv.name == c.name) declared = true;
        if (!declared) continue;
        auto it = p.plugin_params.find(c.name);
        const float cur = it != p.plugin_params.end() ? it->second : 0.0f, want = c.value_for(fixed, cur);
        if (it == p.plugin_params.end() || want != cur) m_plugins.setParam(c.name.c_str(), want);
    }
}
R14ProfileArm EngineCore::profileArm(uint16_t game) {
    R14ProfileArm a;
    gp::GameProfile p;
    if (!game || !m_profiles.get(game, p)) return a;
    a.set = true; a.game = game; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = m_profiles.rev(game); a.hz = p.hz;
    // APP48 (builds 44 / 46, = app-47 App::profileArm): the profile's timing (per frame / fixed tick, its tick, play-out, send cap)
    a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p); a.playout = p.playout;
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = std::string(no) + ": " + d;
    return a;
}

void EngineCore::refreshPluginSummary() {
    cJSON* arr = cJSON_CreateArray();
    const auto& ps = m_plugins.plugins();
    for (size_t i = 0; i < ps.size(); ++i) {
        const auto& p = ps[i];
        cJSON* x = cJSON_CreateObject();
        cJSON_AddNumberToObject(x, "index", double(i));
        const char* nm = m_plugins.pluginName(int(i));
        cJSON_AddStringToObject(x, "name", nm ? nm : "?");
        cJSON_AddStringToObject(x, "file", p.filename.c_str());
        cJSON_AddBoolToObject(x, "valid", p.valid);
        cJSON_AddBoolToObject(x, "stream", p.fn_stream_read != nullptr);
        cJSON_AddNumberToObject(x, "game_id", p.game_id);
        cJSON_AddStringToObject(x, "game_key", p.game_key.c_str());
        cJSON_AddItemToArray(arr, x);
    }
    const int act = m_plugins.activeIndex();
    std::lock_guard<std::mutex> g(m_info_lock);
    m_plugin_summary_json = print_free(arr);
    m_active_plugin = act;
    const char* an = act >= 0 ? m_plugins.pluginName(act) : nullptr;
    m_active_plugin_name = an ? an : "";
    m_active_game = m_plugins.activeGame();
}

// ── plugins and the stream thread ───────────────────────────────────
static void stream_sink(void* ctx, const HostSample& h) {
    R14Sample s;
    s.seq = h.s.seq;
    s.has_src = (h.s.flags & STEWART_STREAM_SRC_TIME) != 0;
    s.resync = (h.s.flags & STEWART_STREAM_RESYNC) != 0;
    s.src_us = h.s.t_src_us;
    for (int i = 0; i < 6; i++) s.pct[i] = h.s.output[i];
    s.t_host_s = h.t_host_s;
    s.game = uint16_t(h.game);   // build 43: the producing plugin's game travels with the sample
    static_cast<R14Link*>(ctx)->push(s);
}
// UI2: the same, plus the rig model's plot ring (ctx = the EngineCore).
static void stream_sink_ui2(void* ctx, const HostSample& h) {
    EngineCore* e = static_cast<EngineCore*>(ctx);
    if (!e->sinkEnter()) return;   // the motion test feeds the link now (one producer): the game's sample is held back
    e->onStreamSample(h);
    stream_sink(e->linkPtr(), h);
    e->sinkLeave();
}

void EngineCore::startStreamThread() {
    if (m_stream_thread.joinable()) return;
    if (!m_stream_alloc) {
        m_stream.allocate();
        m_stream.setSink(&stream_sink_ui2, this);
        m_plugins.setStreamNotifyEvent(m_stream.notifyEvent());   // before the first activation (perf41)
        m_stream_alloc = true;
    }
    m_stream_stop.store(false);
    m_stream_thread = std::thread([this] {
        set_thread_name(L"engine-stream");
        m_stream.run(InputStreamStage::ReadGameFn([this](StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* epoch, uint32_t* game) {
            return m_plugins.streamRead(out, max, info, epoch, game);
        }), m_stream_stop, &m_plugins.streamNotifyArmed());
    });
    SetThreadPriority((HANDLE)m_stream_thread.native_handle(), THREAD_PRIORITY_ABOVE_NORMAL);
}

void EngineCore::stopStreamThread() {
    m_stream_stop.store(true);
    if (m_stream_alloc && m_stream.notifyEvent()) SetEvent((HANDLE)m_stream.notifyEvent());
    if (m_stream_thread.joinable()) m_stream_thread.join();
}

bool EngineCore::activatePlugin(int idx, float rate, std::string& err) {
    if (idx < 0 || idx >= m_plugins.pluginCount() || !m_plugins.plugins()[size_t(idx)].valid) { err = "plugin not found"; return false; }
    const int prev = m_plugins.activeIndex();
    if (prev >= 0 && prev != idx) {
        // A plugin switch ends a run in hand (build 43: the new game's profile also differs; the stop epoch as in the app).
        m_link.bumpStop();
        m_log.write("plugin", "switch %d -> %d: the run in hand ends in order", prev, idx);
    }
    if (!m_stream_alloc) { m_stream.allocate(); m_stream.setSink(&stream_sink_ui2, this); m_plugins.setStreamNotifyEvent(m_stream.notifyEvent()); m_stream_alloc = true; }
    const bool ok = m_plugins.activatePlugin(idx, rate);   // the hook restores the parameters and sets the link's profile
    if (!ok) { err = "activation failed"; refreshPluginSummary(); return false; }
    startStreamThread();
    refreshPluginSummary();
    const char* nm = m_plugins.pluginName(idx);
    m_log.write("plugin", "active: %s (game %u)", nm ? nm : "?", m_plugins.activeGame());
    return true;
}

void EngineCore::deactivatePlugin() {
    if (m_plugins.activeIndex() < 0) return;
    stopAll(StopKind::Stop, "plugin deactivate");     // the rule of plugin_manager.h: motion off before deactivateActive()
    m_plugins.deactivateActive();
    m_link.setProfile(R14ProfileArm());
    stopStreamThread();
    refreshPluginSummary();
    m_log.write("plugin", "deactivated");
}

Reply EngineCore::pluginVerb(cJSON* a) {
    const char* action = strarg(a, "action", "list");
    if (!strcmp(action, "list")) return read("plugin_list", a);
    if (!strcmp(action, "deactivate")) { deactivatePlugin(); cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "active", -1); return ok_of(o); }
    if (strcmp(action, "activate")) return err_of("BAD_ARGS", "plugin action: list, activate or deactivate");
    int idx = (a && cJSON_GetObjectItem(a, "index")) ? (int)num(a, "index", -1) : -1;
    if (idx < 0) {
        const char* nm = strarg(a, "name", nullptr);
        if (nm) for (int i = 0; i < m_plugins.pluginCount(); i++) { const char* pn = m_plugins.pluginName(i); if (pn && strstr(pn, nm)) { idx = i; break; } }
    }
    std::string err;
    if (!activatePlugin(idx, (float)num(a, "rate", 50.0), err)) return err_of("REFUSED", err);
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "active", idx);
    const char* pn = m_plugins.pluginName(idx);
    cJSON_AddStringToObject(o, "name", pn ? pn : "");
    cJSON_AddBoolToObject(o, "activated", true);
    cJSON_AddNumberToObject(o, "game", m_plugins.activeGame());
    return ok_of(o);
}

// ── M1: the game session (the AC runner's recipe as an engine file) ─
Reply EngineCore::sessionArm(cJSON* a) {
    fs::path sp(widen(m_opt.settings.session_file));
    if (sp.is_relative()) sp = fs::path(widen(m_opt.paths.exe_dir)) / sp;
    // Game plugin packages: {game} picks the game (its package's own session recipe when it has one).
    const char* want_game = strarg(a, "game", nullptr);
    const games::GameManifest* wg = want_game ? m_games.byKey(want_game) : nullptr;
    { float r0 = 0; if (want_game && gamePluginByKey(want_game, r0) < 0) return err_of("BAD_ARGS", std::string("no game \"") + want_game + "\" (game_list)"); }
    if (wg && !wg->session.empty()) sp = fs::path(widen(wg->session));
    if (const char* f = strarg(a, "file", nullptr)) sp = fs::path(widen(f));
    bool ok = false; const std::string text = read_text(narrow(sp.wstring()), ok);
    if (!ok) return err_of("BAD_ARGS", "no session file " + narrow(sp.wstring()));
    cJSON* root = cJSON_Parse(text.c_str());
    if (!root) return err_of("BAD_ARGS", "session file is not JSON");
    struct Del { cJSON* r; ~Del() { cJSON_Delete(r); } } del{root};
    const cJSON* fm = cJSON_GetObjectItem(root, "format"); const cJSON* vr = cJSON_GetObjectItem(root, "version");
    if (!cJSON_IsString(fm) || strcmp(fm->valuestring, "stewart-engine-session") || !cJSON_IsNumber(vr) || vr->valueint != 1)
        return err_of("BAD_ARGS", "session file: format stewart-engine-session version 1");
    cJSON* ro = cJSON_GetObjectItem(root, "r14_open");
    if (!cJSON_IsObject(ro)) return err_of("BAD_ARGS", "session file: r14_open object missing");
    // The board: the simulated one (its log where asked) unless --allow-real-port. M1 runs dry on the simulated board only.
    const bool dry = boolarg(a, "dry", true);
    if (!dry && !m_opt.allow_real_port) return err_of("REFUSED", "M1: the session runs dry on the simulated board only");
    cJSON* args = cJSON_Duplicate(ro, 1);
    struct Del2 { cJSON* r; ~Del2() { cJSON_Delete(r); } } del2{args};
    const std::string log = strarg(a, "log", "");
    const std::string port = "capture:" + (log.empty() ? newBoardLogPath("session") : log);
    cJSON_DeleteItemFromObject(args, "port"); cJSON_AddStringToObject(args, "port", port.c_str());
    cJSON_DeleteItemFromObject(args, "dry"); cJSON_AddBoolToObject(args, "dry", dry);
    const bool sim_profile = boolarg(a, "sim_profile", m_opt.settings.sim_profile);
    cJSON_DeleteItemFromObject(args, "sim_build"); cJSON_AddNumberToObject(args, "sim_build", m_opt.settings.sim_build);
    cJSON_DeleteItemFromObject(args, "sim_homing"); cJSON_AddStringToObject(args, "sim_homing", m_opt.settings.sim_homing.c_str());
    cJSON_DeleteItemFromObject(args, "sim_profile"); cJSON_AddBoolToObject(args, "sim_profile", sim_profile);
    cJSON_DeleteItemFromObject(args, "expect_build");
    { cJSON* eb = cJSON_CreateArray(); cJSON_AddItemToArray(eb, cJSON_CreateNumber(m_opt.settings.sim_build)); cJSON_AddItemToObject(args, "expect_build", eb); }
    // The simulated board boots at gear 2 (the rig runs gear 1): a test may ask for expect_gear 0 (any) on it.
    if (cJSON* g = a ? cJSON_GetObjectItem(a, "expect_gear") : nullptr) {
        if (!cJSON_IsNumber(g)) return err_of("BAD_ARGS", "expect_gear: 0, 1 or 2");
        cJSON_DeleteItemFromObject(args, "expect_gear"); cJSON_AddNumberToObject(args, "expect_gear", g->valuedouble);
    }
    R14LinkConfig c; std::string err;
    if (!r14_config_from_json(args, c, err)) return err_of("BAD_ARGS", "session r14_open: " + err);
    // 1. The status-only open (if any) gives way to the session's open.
    if (m_link.isOpen()) m_link.close();
    Reply r = openLink(c);
    if (!r.ok) return r;
    for (int i = 0; i < 500; ++i) { const std::string st = m_link.status().state; if (st == "READY" || st == "FAULT") break; Sleep(10); }
    const R14LinkStatus s0 = m_link.status();
    if (s0.state != "READY") return err_of("REFUSED", "board not ready: " + s0.state + " " + s0.why);
    // 2. The session's game (its plugin at its package's rate; its game's profile becomes the link's next one): {game}, else the
    // recipe's "game", else (an older recipe) its "plugin" by name at its "plugin_rate".
    std::string gkey = want_game ? want_game : (cJSON_IsString(cJSON_GetObjectItem(root, "game")) ? cJSON_GetObjectItem(root, "game")->valuestring : "");
    std::string plug;
    int idx = -1;
    if (!gkey.empty()) {
        if (!activateGame(gkey, err, &idx)) return err_of("REFUSED", "session game " + gkey + ": " + err);
        plug = m_plugins.pluginName(idx);
    } else {
        const char* pl = strarg(root, "plugin", nullptr);
        if (!pl) return err_of("BAD_ARGS", "session file: names no game (\"game\": <key>) and no plugin");
        plug = pl;
        const float rate = (float)num(root, "plugin_rate", 100);
        for (int i = 0; i < m_plugins.pluginCount(); i++) { const char* pn = m_plugins.pluginName(i); if (pn && strstr(pn, pl)) { idx = i; break; } }
        if (idx < 0) return err_of("REFUSED", std::string("session plugin not found: ") + pl);
        if (m_plugins.activeIndex() != idx && !activatePlugin(idx, rate, err)) return err_of("REFUSED", err);
    }
    // 3. The gate, then the arm (the board's ramp-in; the profile handshake on a profile=1 board).
    m_motion.store(true); m_link.setGate(true); tickWake();
    setThrottling(true);
    if (!m_link.arm(err)) { housekeeping(); return err_of("REFUSED", err); }
    {
        std::lock_guard<std::mutex> g(m_info_lock);
        m_session_note = "session " + narrow(sp.filename().wstring()) + " armed on " + port + (dry ? " (dry)" : "");
    }
    m_log.write("session", "armed: %s, plugin %s, board %s%s", narrow(sp.wstring()).c_str(), plug.c_str(), port.c_str(), dry ? " dry" : "");
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "requested", true); cJSON_AddStringToObject(o, "port", port.c_str()); cJSON_AddStringToObject(o, "file", narrow(sp.wstring()).c_str());
    cJSON_AddNumberToObject(o, "plugin", idx);
    return ok_of(o);
}

// ── the UI launch hook and auto-start (M0: seams) ───────────────────
Reply EngineCore::launchUi(bool dry_run_forced) {
    const Settings& s = m_opt.settings;
    fs::path exe(widen(s.ui_exe));
    if (exe.is_relative()) exe = fs::path(widen(m_opt.paths.exe_dir)) / exe;
    const std::string exe_s = narrow(exe.wstring());
    const bool dry = dry_run_forced || m_opt.test_seams || !s.ui_launch_enabled;
    std::error_code ec;
    const bool exists = fs::exists(exe, ec);
    cJSON* o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "exe", exe_s.c_str());
    cJSON_AddBoolToObject(o, "exe_exists", exists);
    cJSON_AddStringToObject(o, "cwd", m_opt.paths.exe_dir.c_str());
    char env[64]; snprintf(env, sizeof(env), "STEWART_CTRL_PORT=%d", s.ui_control_port);
    cJSON_AddStringToObject(o, "env", env);
    cJSON_AddBoolToObject(o, "dry_run", dry);
    cJSON_AddStringToObject(o, "why_dry", dry_run_forced ? "asked" : m_opt.test_seams ? "test seams" : !s.ui_launch_enabled ? "ui_launch_enabled is false (M0)" : "");
    bool started = false; DWORD pid = 0;
    if (!dry) {
        if (!exists) { cJSON_Delete(o); return err_of("REFUSED", "the UI exe is not there: " + exe_s); }
        // The app reads STEWART_CTRL_PORT once at its start: never 8770 (a live app may hold it).
        std::wstring block;
        LPWCH cur = GetEnvironmentStringsW();
        for (LPWCH p = cur; p && *p; p += wcslen(p) + 1) { if (_wcsnicmp(p, L"STEWART_CTRL_PORT=", 18) == 0) continue; block.append(p); block.push_back(L'\0'); }
        if (cur) FreeEnvironmentStringsW(cur);
        block += widen(env); block.push_back(L'\0'); block.push_back(L'\0');
        std::wstring cmdline = L"\"" + exe.wstring() + L"\"";
        STARTUPINFOW si; memset(&si, 0, sizeof(si)); si.cb = sizeof(si);
        PROCESS_INFORMATION pi; memset(&pi, 0, sizeof(pi));
        if (CreateProcessW(exe.c_str(), &cmdline[0], nullptr, nullptr, FALSE, CREATE_UNICODE_ENVIRONMENT, &block[0], widen(m_opt.paths.exe_dir).c_str(), &si, &pi)) {
            started = true; pid = pi.dwProcessId; CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
        }
    }
    cJSON_AddBoolToObject(o, "started", started);
    cJSON_AddNumberToObject(o, "pid", pid);
    const std::string rec = print_free(cJSON_Duplicate(o, 1));
    { std::lock_guard<std::mutex> g(m_info_lock); m_last_ui_launch = rec; }
    m_log.write("ui", "launch %s: %s", dry ? "DRY-RUN (nothing started)" : (started ? "started" : "FAILED"), rec.c_str());
    return ok_of(o);
}

Reply EngineCore::autostartSet(bool on) {
    // a per-user startup entry, off until switched on. The real write (HKCU Run) is compiled but taken only when
    // settings.autostart_real is true and test seams are off; otherwise the toggle writes a dry-run record next to the settings.
    const std::wstring key = L"Software\\Microsoft\\Windows\\CurrentVersion\\Run";
    const std::wstring name = L"StewartEngine";
    // The engine as the desktop shortcut runs it for the real board (stewart-engine.exe --allow-real-port), in the tray. Without
    // --allow-real-port a start with Windows never opened the rig controller (only "usb" mode with an approved identity opens a
    // real board; in "sim" mode the option opens nothing real). The port, the board mode and the identity come from
    // engine_settings.json as for every start; a test's --port / --instance / --test-seams are never written.
    const std::wstring value = L"\"" + widen(m_opt.paths.exe_path) + L"\" " + widen(kAutostartArgs);
    const bool real = m_opt.settings.autostart_real && !m_opt.test_seams;
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "on", on);
    cJSON_AddStringToObject(o, "hive", "HKCU");
    cJSON_AddStringToObject(o, "key", narrow(key).c_str());
    cJSON_AddStringToObject(o, "name", narrow(name).c_str());
    cJSON_AddStringToObject(o, "value", narrow(value).c_str());
    cJSON_AddStringToObject(o, "args", kAutostartArgs);
    cJSON_AddBoolToObject(o, "real_registry", real);
    bool done = false;
    if (real) {
        HKEY h = nullptr;
        if (RegOpenKeyExW(HKEY_CURRENT_USER, key.c_str(), 0, KEY_SET_VALUE, &h) == ERROR_SUCCESS) {
            if (on) done = RegSetValueExW(h, name.c_str(), 0, REG_SZ, (const BYTE*)value.c_str(), DWORD((value.size() + 1) * sizeof(wchar_t))) == ERROR_SUCCESS;
            else { const LONG rc = RegDeleteValueW(h, name.c_str()); done = rc == ERROR_SUCCESS || rc == ERROR_FILE_NOT_FOUND; }
            RegCloseKey(h);
        }
    } else {
        const std::string rec_path = m_opt.paths.data_dir + "\\autostart_dryrun.json";
        const std::string rec = print_free(cJSON_Duplicate(o, 1));
        std::ofstream f(fs::path(widen(rec_path)), std::ios::binary | std::ios::trunc);
        if (f) { f << rec << "\n"; done = true; }
        std::lock_guard<std::mutex> g(m_info_lock); m_autostart_record = rec;
    }
    cJSON_AddBoolToObject(o, "done", done);
    m_log.write("autostart", "%s %s (%s)", on ? "on" : "off", done ? "recorded" : "FAILED", real ? "registry" : "dry-run record only");
    return ok_of(o);
}

}  // namespace eng
