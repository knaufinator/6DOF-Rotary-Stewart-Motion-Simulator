#include "game_loader.h"
#include <filesystem>
#include "app.h"
#include "automation.h"
#include "serial_port.h"
#include "dev_log.h"
#include <cstdarg>
#include <cstdio>
#include <cmath>
#include <ctime>
#include <chrono>
#include "cJSON.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")
#include "udp_transport.h"
#pragma comment(lib, "ws2_32.lib")
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>
#define INVALID_SOCKET -1
#define SOCKET_ERROR -1
#define closesocket close
typedef int SOCKET;
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Global instance
App g_app;

static inline int clampBitDepth(int bits) {
    if (bits < 8) return 8;
    if (bits > 18) return 18;
    return bits;
}

static inline float txMaxRawForBitDepth(int bits) {
    bits = clampBitDepth(bits);
    return (float)((1u << bits) - 2u);
}

// ── PipelineConfig ──────────────────────────────────────────────────

// ── App ─────────────────────────────────────────────────────────────

static float g_entity_colors[][4] = {
    {0.38f, 0.65f, 0.96f, 1.0f},  // blue
    {0.20f, 0.83f, 0.60f, 1.0f},  // green
    {0.98f, 0.74f, 0.18f, 1.0f},  // amber
    {0.75f, 0.50f, 0.95f, 1.0f},  // purple
    {0.97f, 0.44f, 0.44f, 1.0f},  // red
    {0.13f, 0.83f, 0.87f, 1.0f},  // cyan
};
static const int g_num_colors = sizeof(g_entity_colors) / sizeof(g_entity_colors[0]);

App::App()
    : next_entity_id(0)
    , input_source(InputSource::Plugin)
    , console_max(500)
    , console_auto_scroll(true)
    , console_paused(false)
    , console_filter(-1)
    , running(true)
    , motion_started(false)
    , start_ramp_active(false)
    , start_ramp_begin(0.0)
    , frame_time(0.0)
    , fps(0.0)
    , frame_count(0)
    , last_input_log_time(0.0)
    , console_log_rate(2)  // default: 10 Hz
    , capture_playback_idx(-1)
    , capture_playing(false)
    , capture_play_cursor(0)
    , capture_start_time(0.0)
    , capture_loop(false)
    , capture_speed(1.0f)
    , capture_ramp_phase(CaptureRampPhase::Playing)
    , capture_ramp_start(0.0)
    , capture_stop_requested(false)
    , record_rate_hz(200)
    , input_history_head(0)
    , input_history_count(0)
    , input_history_last_push(0.0)
    , input_spectrum_freq_max(100.0f)
    , settings_dirty(false)
    , source_switch_active(false)
    , source_switch_target(InputSource::Plugin)
    , source_switch_start(0.0)
    , active_plugin_idx(-1)
{
    memset(shared_input, 0, sizeof(shared_input));
    memset(capture_last_vals, 0, sizeof(capture_last_vals));
    memset(input_history, 0, sizeof(input_history));
    memset(input_history_time, 0, sizeof(input_history_time));
    memset(input_spectrum, 0, sizeof(input_spectrum));

    // Start background HIL TX thread
    hil_tx_stop.store(false);
    if (!IsDocumentationMode()) hil_tx_thread = std::thread(&App::hilTxLoop, this);

#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
    // APP_PERFORMANCE_PLAN stage 1: no process-wide timeBeginPeriod(1) any more. The HIL TX loop paces on a high-resolution
    // waitable timer (hil_tx_pacer.h) and holds timeBeginPeriod(1) itself only while a HIL board's serial port is open.
    // The R14 link and the stream thread use their own high-resolution timers.
#endif

    // Scan for plugins in the plugins/ directory next to the executable: the game plugin packages (*.simgame, extracted into
    // %TEMP%\stewart-platform-plugin-cache) and the loose DLLs (game_loader.h, docs/GAME_PLUGIN_FORMAT.md).
    if (!IsDocumentationMode()) {
        std::error_code ec;
        const std::string cache = (std::filesystem::temp_directory_path(ec) / "stewart-platform-plugin-cache").string();
        games::Catalog cat;
        const games::LoadResult lr = games::load_into(plugin_mgr, cat, {{"plugins", "shipped"}}, cache);
        for (const auto& pr : cat.problems()) fprintf(stderr, "[games] skipped %s: %s\n", pr.path.c_str(), pr.error.c_str());
        for (const auto& pr : lr.skipped) fprintf(stderr, "[games] not loaded %s: %s\n", pr.path.c_str(), pr.error.c_str());
    }
    // Build 43: the game profiles (one JSON per game), a profile for every plugin that declares a game (the shipped default,
    // or the plugin's own parameter defaults), and the hooks: the profile restores the parameters at every activation; a
    // parameter change is kept in the profile (saved) and reaches the R14 link (a bound run on the old values ends).
    if (!IsDocumentationMode()) {
        const char* pd = getenv("STEWART_PROFILE_DIR");
        profiles.setDir(pd && *pd ? pd : "profiles");
        for (auto& p : plugin_mgr.plugins()) {
            if (!p.valid || !p.game_id) continue;
            gp::GameProfile g = profiles.ensure(p.game_id, p.game_key, p.game_name);
            bool add = false;
            for (const auto& pv : p.param_values) if (!g.plugin_params.count(pv.name)) { g.plugin_params[pv.name] = pv.value; add = true; }
            std::string err;
            if (add && !profiles.put(g, err)) fprintf(stderr, "[profiles] %s: %s\n", g.key.c_str(), err.c_str());
            if (!profiles.save(p.game_id, err)) fprintf(stderr, "[profiles] save %s: %s\n", g.key.c_str(), err.c_str());
        }
        plugin_mgr.setActivateHook([this](PluginInstance& p) {
            if (!p.game_id) return;
            gp::GameProfile g;
            if (!profiles.get(p.game_id, g)) g = profiles.ensure(p.game_id, p.game_key, p.game_name);
            for (auto& pv : p.param_values) { auto it = g.plugin_params.find(pv.name); if (it != g.plugin_params.end()) pv.value = it->second; }
            // Build 44: a plugin with "raw_emit" (AC Raw) sends every new sample for a fixed-tick profile, one per 10 ms otherwise.
            for (auto& pv : p.param_values) if (pv.name == "raw_emit") pv.value = g.cue_mode == gp::CUE_FIXED_TICK ? 1.0f : 0.0f;
            // Build 44b: iRacing ("rate_mode"): a fixed-tick profile takes every 360 Hz sub-sample (mode 2); per frame never mode 2.
            for (auto& pv : p.param_values) if (pv.name == "rate_mode" && p.game_id == 2) { if (g.cue_mode == gp::CUE_FIXED_TICK) pv.value = 2.0f; else if (pv.value >= 1.5f) pv.value = 0.0f; }
            r14.setProfile(profileArm(p.game_id));   // selecting a plugin selects its profile
        });
        plugin_mgr.setParamHook([this](const PluginInstance& p, const char* name, float value) {
            if (!p.game_id) return;
            profiles.setParam(p.game_id, name, value);
            r14.setProfile(profileArm(p.game_id));
        });
    }

    // Plugin stream thread: after the scan, so it never runs beside a DLL load.
    if (!IsDocumentationMode()) {
        input_stream.allocate();
        // Every sample also goes to the R14 bench output (which ignores it unless a run is in hand).
        input_stream.setSink([](void* ctx, const HostSample& h) {
            R14Sample s;
            s.seq = h.s.seq;
            s.has_src = (h.s.flags & STEWART_STREAM_SRC_TIME) != 0;
            s.resync = (h.s.flags & STEWART_STREAM_RESYNC) != 0;
            s.src_us = h.s.t_src_us;
            for (int i = 0; i < 6; i++) s.pct[i] = h.s.output[i];
            s.t_host_s = h.t_host_s;
            s.game = uint16_t(h.game);   // build 43: the tag travels with the sample to the link
            static_cast<App*>(ctx)->r14.push(s);
            // Tuning wizard lap capture (one atomic load while not recording).
            if (tune::capture_active()) {
                tune::CaptureSample c; c.seq = s.seq; c.has_src = s.has_src; c.resync = s.resync; c.src_us = s.src_us; c.t_host_s = s.t_host_s;
                for (int i = 0; i < 6; i++) c.pct[i] = s.pct[i];
                tune::capture_push(c);
            }
        }, this);
        plugin_mgr.setStreamNotifyEvent(input_stream.notifyEvent());   // perf41: before any activation
        stream_stop.store(false);
        stream_thread = std::thread(&App::streamLoop, this);
    }
}

// Build 43: the link's view of one game's profile (its lines, digest, revision; a refusal when it cannot be sent).
R14ProfileArm App::profileArm(uint16_t game) {
    R14ProfileArm a;
    gp::GameProfile p;
    if (!game || !profiles.get(game, p)) return a;
    a.set = true; a.game = game; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = profiles.rev(game); a.hz = p.hz;
    a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p); a.playout = p.playout;   // build 44; 46: PLAY
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = std::string(no) + ": " + d;
    return a;
}
// Build 43 (render thread, every frame): the active plugin's game and its profile's revision; a change goes to the link.
void App::profileSync(bool force) {
    const uint32_t g = plugin_mgr.activeGame();
    const uint64_t rev = g ? profiles.rev(uint16_t(g)) : 0;
    if (!force && g == profile_synced_game && rev == profile_synced_rev) return;
    profile_synced_game = g; profile_synced_rev = rev;
    // Build 44: the active plugin's raw_emit follows the profile's cue mode (fixed tick: every sample; per frame: 10 ms frames).
    if (g) {
        gp::GameProfile p;
        if (profiles.get(uint16_t(g), p)) {
            const float want = p.cue_mode == gp::CUE_FIXED_TICK ? 1.0f : 0.0f;
            auto it = p.plugin_params.find("raw_emit");
            if (it != p.plugin_params.end() && it->second != want) plugin_mgr.setParam("raw_emit", want);   // the hook saves it (rev + 1)
            if (g == 2) {   // build 44b: iRacing rate mode 2 (every _ST sub-sample) for fixed tick; per frame falls back to 60 Hz rows
                auto r = p.plugin_params.find("rate_mode"); const float cur = r != p.plugin_params.end() ? r->second : 0.0f;
                const float rw = p.cue_mode == gp::CUE_FIXED_TICK ? 2.0f : (cur >= 1.5f ? 0.0f : cur);
                if (rw != cur || r == p.plugin_params.end()) plugin_mgr.setParam("rate_mode", rw);
            }
        }
    }
    r14.setProfile(profileArm(uint16_t(g)));
}

// Reads the active plugin's sample stream about every millisecond. Touches
// only plugin_mgr.streamRead() (try-lock, never blocks the render thread for
// longer than one read) and input_stream. No entity, no transport.
void App::streamLoop() {
    input_stream.run(
        InputStreamStage::ReadGameFn([this](StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* epoch, uint32_t* game) {
            return plugin_mgr.streamRead(out, max, info, epoch, game);   // build 43: each sample tagged with its plugin's game
        }),
        stream_stop, &plugin_mgr.streamNotifyArmed());
}

App::~App() {
    // The R14 output ends in order first (COM:STREAM STOP if a run is in hand), then the port closes.
    r14.close();
    // Stop the stream thread first: no plugin code may run on it while the
    // plugins are shut down and unloaded below.
    stream_stop.store(true);
    if (stream_thread.joinable()) stream_thread.join();
    plugin_mgr.deactivateActive();
    plugin_mgr.unloadAll();
    hil_tx_stop.store(true);
    if (hil_tx_thread.joinable()) hil_tx_thread.join();
#ifdef _WIN32
    WSACleanup();
#endif
}

#include "hil_tx_pacer.h"   // APP_PERFORMANCE_PLAN stage 1: the HIL TX thread's waits
#include <mutex>

// APP_PERFORMANCE_PLAN stage 1, item 8d: the entity list is read here while the render thread can resize it (addEntity,
// removeEntity, the settings load's clear) and reset an entity's serial port. This lock is held while this thread walks the
// list; the render thread's paths that change the list must take it too (outside this region: see the stage 1 report).
// g_hil_entities_lock (app.h, one inline definition so test targets without app.cpp link): every path that resizes `entities` or resets/assigns an entity's `serial` takes it

void App::hilTxLoop() {
    double last_send[32] = {};   // per-entity send schedule (entities beyond 32 are not streamed)
    HilTxPacer pacer;            // high-resolution timer waits (no spin, no process-wide timeBeginPeriod)
    bool period1 = false;        // timeBeginPeriod(1) held: only while a HIL board's serial port is open
    auto any_hil_open = [this]() {
        std::lock_guard<std::mutex> g(g_hil_entities_lock);
        for (auto& e : entities) if (e.type == EntityType::HIL && e.serial && e.serial->isOpen()) return true;
        return false;
    };
    auto hold_period = [&](bool want) {
#ifdef _WIN32
        if (want && !period1) { timeBeginPeriod(1); period1 = true; }
        else if (!want && period1) { timeEndPeriod(1); period1 = false; }
#else
        (void)want;
#endif
    };

    double last_motion_true = 0.0;
    while (!hil_tx_stop.load()) {
        g_hil_tx_wakes.tick();   // APP_PERFORMANCE_PLAN stage 1 (thread_perf.h, the r14_perf verb)
        // Gate the stream on motion: incoming frames auto-switch the device
        // DEMO->LIVE, so streaming while stopped locks out on-device demo
        // playback. 3s grace after STOP lets the ramp-home frames land; the
        // device cue washout settles the rest.
        {
            double now = HilTxPacer::now();
            if (motion_started) last_motion_true = now;
            if (!motion_started && now - last_motion_true > 3.0) {
                hold_period(any_hil_open());
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
        }
        int ei = 0;
        double next_due = 1e300;   // earliest upcoming send across entities, for pacing
        bool any_open = false;
        {
            std::lock_guard<std::mutex> g(g_hil_entities_lock);
            for (auto& e : entities) {
                if (ei >= 32) break;
                if (e.type == EntityType::HIL && e.serial && e.serial->isOpen()) any_open = true;
                if (e.type != EntityType::HIL || !e.serial || !e.serial->isOpen() || !e.hil_handshake_ok) { ei++; continue; }

                double interval = 1.0 / (double)e.hil_tx_hz;
                double now = HilTxPacer::now();
                if (now - last_send[ei] >= interval) {
                    // schedule on the grid, not on "now", so a late wake-up does not drift the rate
                    last_send[ei] = (now - last_send[ei] < 2.0 * interval) ? last_send[ei] + interval : now;
                    if (e.hil_raw_mode && e.hil_cap_raw) {
                        // RAW HIL: stream pre-cueing input_pct (app axis order, no swap).
                        // The ESP runs the single cue engine and swaps axes after cueing.
                        float f[6];
                        memcpy(f, e.hil_tx_raw_f, sizeof(f));
                        e.serial->sendCobsDataRaw(f);
                    } else {
                        // BAKED: hil_tx_raw already carries MCA dynamics, tilt
                        // coordination, intensity, axis gain, and the surge<->sway swap.
                        uint32_t raw[6];
                        memcpy(raw, e.hil_tx_raw, sizeof(raw));
                        e.serial->sendCobsData(raw, e.config.bit_depth);
                    }
                }
                double due = last_send[ei] + interval;
                if (due < next_due) next_due = due;
                ei++;
            }
        }
        hold_period(any_open);
        // Pace to the next due send: one high-resolution timer wait to its absolute due time (before stage 1: a 1 ms-granularity
        // sleep then a yield spin, a whole core at 1 kHz). Nothing due (motion on, no HIL board streaming): a 50 ms wait
        // (before: a 1-2 ms nap forever).
        if (next_due < 1e299) pacer.waitUntil(next_due, true);
        else pacer.waitUntil(HilTxPacer::now() + HilTxPacer::kIdleWaitS, false);
    }
    hold_period(false);
}

static const char* SETTINGS_FILE = "stewart_settings.json";

// Forward declarations (defined in MCA Dynamics Presets section below)
static cJSON* mcaConfigToJSON(const MotionCueingConfig& mca, float intensity, const float axis_gain[6]);
static void mcaConfigFromJSON(cJSON* obj, MotionCueingConfig& mca, float& intensity, float axis_gain[6]);

static void saveEntityToJSON(cJSON* ej, const Entity& e) {
    cJSON_AddStringToObject(ej, "name", e.name);
    cJSON_AddNumberToObject(ej, "type", (int)e.type);
    cJSON_AddBoolToObject(ej, "enabled", e.enabled);
    cJSON_AddNumberToObject(ej, "intensity", e.config.intensity);
    cJSON_AddNumberToObject(ej, "bit_depth", e.config.bit_depth);

    // Color
    cJSON* col = cJSON_AddArrayToObject(ej, "color");
    for (int i = 0; i < 4; i++) cJSON_AddItemToArray(col, cJSON_CreateNumber(e.color[i]));

    // Per-axis gain + inversion
    cJSON* gains = cJSON_AddArrayToObject(ej, "axis_gain");
    for (int i = 0; i < 6; i++) cJSON_AddItemToArray(gains, cJSON_CreateNumber(e.config.axis_gain[i]));
    cJSON* inverts = cJSON_AddArrayToObject(ej, "axis_invert");
    for (int i = 0; i < 6; i++) cJSON_AddItemToArray(inverts, cJSON_CreateBool(e.config.axis_invert[i]));

    // Geometry
    cJSON* geo = cJSON_AddObjectToObject(ej, "geometry");
    cJSON_AddNumberToObject(geo, "RD", e.config.geometry.RD);
    cJSON_AddNumberToObject(geo, "PD", e.config.geometry.PD);
    cJSON_AddNumberToObject(geo, "L1", e.config.geometry.ServoArmLengthL1);
    cJSON_AddNumberToObject(geo, "L2", e.config.geometry.ConnectingArmLengthL2);
    cJSON_AddNumberToObject(geo, "z_home", e.config.geometry.platformHeight);
    cJSON_AddNumberToObject(geo, "theta_r", e.config.geometry.theta_r);
    cJSON_AddNumberToObject(geo, "theta_p", e.config.geometry.theta_p);
    cJSON_AddNumberToObject(geo, "encoder_ppr", e.config.geometry.encoder_ppr);
    cJSON_AddNumberToObject(geo, "virtual_gear", e.config.geometry.virtual_gear);
    cJSON_AddNumberToObject(geo, "planetary_ratio", e.config.geometry.planetary_ratio);

    // Full MCA dynamics config (replaces old mca_preset-only save)
    cJSON* mca_obj = mcaConfigToJSON(e.config.mca, e.config.intensity, e.config.axis_gain);
    cJSON_AddItemToObject(ej, "mca_config", mca_obj);

    // Input filter config
    cJSON* iflt_obj = cJSON_AddObjectToObject(ej, "input_filter");
    cJSON_AddBoolToObject(iflt_obj, "enabled", e.config.input_filter.enabled != 0);
    cJSON* iflt_axes = cJSON_AddArrayToObject(iflt_obj, "axes");
    for (int i = 0; i < 6; i++) {
        const InputAxisFilter& ax = e.config.input_filter.axes[i];
        cJSON* a = cJSON_CreateObject();
        cJSON_AddBoolToObject(a, "lp_on", ax.lp_enabled != 0);
        cJSON_AddNumberToObject(a, "lp_fc", ax.lp.fc);
        cJSON_AddNumberToObject(a, "lp_Q", ax.lp.Q);
        cJSON_AddBoolToObject(a, "notch_on", ax.notch_enabled != 0);
        cJSON_AddNumberToObject(a, "notch_fc", ax.notch.fc);
        cJSON_AddNumberToObject(a, "notch_Q", ax.notch.Q);
        cJSON_AddItemToArray(iflt_axes, a);
    }

    // Occupant offset
    cJSON* occ = cJSON_AddArrayToObject(ej, "occupant");
    for (int i = 0; i < 3; i++) cJSON_AddItemToArray(occ, cJSON_CreateNumber(e.config.occupant[i]));

    // Platform type + servo config
    cJSON_AddNumberToObject(ej, "platform_type", (int)e.config.platform_type);
    if (e.config.isServo()) {
        cJSON* sv = cJSON_AddObjectToObject(ej, "servo");
        cJSON* centers = cJSON_AddArrayToObject(sv, "center_us");
        for (int i = 0; i < 6; i++) cJSON_AddItemToArray(centers, cJSON_CreateNumber(e.config.servo.center_us[i]));
        cJSON_AddNumberToObject(sv, "pulse_per_rad", e.config.servo.pulse_per_rad);
        cJSON_AddNumberToObject(sv, "min_pulse_us", e.config.servo.min_pulse_us);
        cJSON_AddNumberToObject(sv, "max_pulse_us", e.config.servo.max_pulse_us);
        cJSON_AddNumberToObject(sv, "pwm_freq_hz", e.config.servo.pwm_freq_hz);
        cJSON* inv = cJSON_AddArrayToObject(sv, "inverted");
        for (int i = 0; i < 6; i++) cJSON_AddItemToArray(inv, cJSON_CreateBool(e.config.servo.inverted[i]));
    }

    // HIL-specific
    if (e.type == EntityType::HIL) {
        cJSON* hil = cJSON_AddObjectToObject(ej, "hil");
        cJSON_AddStringToObject(hil, "port", e.hil_port);
        cJSON_AddNumberToObject(hil, "baud", e.hil_baud);
        cJSON_AddNumberToObject(hil, "tx_hz", e.hil_tx_hz);
        cJSON_AddNumberToObject(hil, "tick_rate_us", e.hil_tick_rate_us);
        cJSON_AddBoolToObject(hil, "auto_connect", e.hil_auto_connect);
        // Network transport (direct to the controller's Ethernet)
        cJSON_AddBoolToObject(hil, "network", e.hil_network);
        cJSON_AddStringToObject(hil, "host", e.hil_host);
        cJSON_AddNumberToObject(hil, "udp_port", e.hil_udp_port);
        cJSON_AddBoolToObject(hil, "raw_mode", e.hil_raw_mode);
        if (e.hil_fingerprint[0] != '\0')
            cJSON_AddStringToObject(hil, "fingerprint", e.hil_fingerprint);
    }
}

static void loadEntityFromJSON(Entity& e, cJSON* ej) {
    cJSON* val;
    if ((val = cJSON_GetObjectItem(ej, "name")))      snprintf(e.name, sizeof(e.name), "%s", val->valuestring);
    if ((val = cJSON_GetObjectItem(ej, "enabled")))    e.enabled = cJSON_IsTrue(val);
    if ((val = cJSON_GetObjectItem(ej, "intensity")))  e.config.intensity = (float)val->valuedouble;
    if ((val = cJSON_GetObjectItem(ej, "bit_depth")))
        e.config.bit_depth = clampBitDepth(val->valueint);

    // Color
    cJSON* col = cJSON_GetObjectItem(ej, "color");
    if (col && cJSON_IsArray(col)) {
        for (int i = 0; i < 4 && i < cJSON_GetArraySize(col); i++)
            e.color[i] = (float)cJSON_GetArrayItem(col, i)->valuedouble;
    }

    // Per-axis gain + inversion
    cJSON* gains = cJSON_GetObjectItem(ej, "axis_gain");
    if (gains && cJSON_IsArray(gains)) {
        for (int i = 0; i < 6 && i < cJSON_GetArraySize(gains); i++)
            e.config.axis_gain[i] = (float)cJSON_GetArrayItem(gains, i)->valuedouble;
    }
    cJSON* inverts = cJSON_GetObjectItem(ej, "axis_invert");
    if (inverts && cJSON_IsArray(inverts)) {
        for (int i = 0; i < 6 && i < cJSON_GetArraySize(inverts); i++)
            e.config.axis_invert[i] = cJSON_IsTrue(cJSON_GetArrayItem(inverts, i));
    }

    // Geometry
    cJSON* geo = cJSON_GetObjectItem(ej, "geometry");
    if (geo) {
        if ((val = cJSON_GetObjectItem(geo, "RD")))                e.config.geometry.RD = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "PD")))                e.config.geometry.PD = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "L1")))                e.config.geometry.ServoArmLengthL1 = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "L2")))                e.config.geometry.ConnectingArmLengthL2 = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "z_home")))            e.config.geometry.platformHeight = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "theta_r")))           e.config.geometry.theta_r = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "theta_p")))           e.config.geometry.theta_p = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "encoder_ppr")))       e.config.geometry.encoder_ppr = val->valueint;
        if ((val = cJSON_GetObjectItem(geo, "virtual_gear")))      e.config.geometry.virtual_gear = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(geo, "planetary_ratio")))   e.config.geometry.planetary_ratio = (float)val->valuedouble;
        e.config.rebuildPlatform();
    }

    // Full MCA dynamics config
    cJSON* mca_obj = cJSON_GetObjectItem(ej, "mca_config");
    if (mca_obj && cJSON_IsObject(mca_obj)) {
        initMotionCueing(&e.config.mca, 60.0f);
        mcaConfigFromJSON(mca_obj, e.config.mca, e.config.intensity, e.config.axis_gain);
        // Recalculate biquad coefficients at default sample rate
        float sr = e.config.mca.sample_rate > 0 ? e.config.mca.sample_rate : 60.0f;
        for (int i = 0; i < 6; i++) {
            if (e.config.mca.channels[i].hp_enabled && e.config.mca.channels[i].hp.fc > 0)
                biquadSetHighpass(&e.config.mca.channels[i].hp, e.config.mca.channels[i].hp.fc, sr, e.config.mca.channels[i].hp.Q);
            if (e.config.mca.channels[i].lp_enabled && e.config.mca.channels[i].lp.fc > 0)
                biquadSetLowpass(&e.config.mca.channels[i].lp, e.config.mca.channels[i].lp.fc, sr, e.config.mca.channels[i].lp.Q);
        }
        if (e.config.mca.tilt.enabled && e.config.mca.tilt.fc > 0) {
            biquadSetLowpass(&e.config.mca.tilt.surge_lp, e.config.mca.tilt.fc, sr, e.config.mca.tilt.Q);
            biquadSetLowpass(&e.config.mca.tilt.sway_lp,  e.config.mca.tilt.fc, sr, e.config.mca.tilt.Q);
        }
        if (e.config.mca.tilt.surge_hp_enabled && e.config.mca.tilt.hp_fc > 0) {
            float hq = e.config.mca.tilt.hp_Q > 0 ? e.config.mca.tilt.hp_Q : 0.707f;
            biquadSetHighpass(&e.config.mca.tilt.surge_hp, e.config.mca.tilt.hp_fc, sr, hq);
        }
        if (e.config.mca.tilt.sway_hp_enabled && e.config.mca.tilt.sway_hp_fc > 0) {
            float hq = e.config.mca.tilt.sway_hp_Q > 0 ? e.config.mca.tilt.sway_hp_Q : 0.707f;
            biquadSetHighpass(&e.config.mca.tilt.sway_hp, e.config.mca.tilt.sway_hp_fc, sr, hq);
        }
    } else if ((val = cJSON_GetObjectItem(ej, "mca_preset"))) {
        // Legacy fallback: old settings with just preset index
        int preset = val->valueint;
        if (preset > 0 && preset < MCA_PRESET_COUNT) {
            initMotionCueing(&e.config.mca, 60.0f);
            setMotionCueingPreset(&e.config.mca, preset);
        }
    }

    // Input filter config
    cJSON* iflt_obj = cJSON_GetObjectItem(ej, "input_filter");
    if (iflt_obj && cJSON_IsObject(iflt_obj)) {
        cJSON* val_if;
        if ((val_if = cJSON_GetObjectItem(iflt_obj, "enabled"))) e.config.input_filter.enabled = cJSON_IsTrue(val_if) ? 1 : 0;
        cJSON* iflt_axes = cJSON_GetObjectItem(iflt_obj, "axes");
        if (iflt_axes && cJSON_IsArray(iflt_axes)) {
            float sr = e.config.input_filter.sample_rate > 0 ? e.config.input_filter.sample_rate : 60.0f;
            for (int i = 0; i < 6 && i < cJSON_GetArraySize(iflt_axes); i++) {
                cJSON* a = cJSON_GetArrayItem(iflt_axes, i);
                InputAxisFilter& ax = e.config.input_filter.axes[i];
                if ((val_if = cJSON_GetObjectItem(a, "lp_on")))    ax.lp_enabled = cJSON_IsTrue(val_if) ? 1 : 0;
                if ((val_if = cJSON_GetObjectItem(a, "lp_fc")))    ax.lp.fc = (float)val_if->valuedouble;
                if ((val_if = cJSON_GetObjectItem(a, "lp_Q")))     ax.lp.Q = (float)val_if->valuedouble;
                if ((val_if = cJSON_GetObjectItem(a, "notch_on"))) ax.notch_enabled = cJSON_IsTrue(val_if) ? 1 : 0;
                if ((val_if = cJSON_GetObjectItem(a, "notch_fc"))) ax.notch.fc = (float)val_if->valuedouble;
                if ((val_if = cJSON_GetObjectItem(a, "notch_Q")))  ax.notch.Q = (float)val_if->valuedouble;
                if (ax.lp_enabled && ax.lp.fc > 0)
                    biquadSetLowpass(&ax.lp, ax.lp.fc, sr, ax.lp.Q > 0 ? ax.lp.Q : 0.707f);
                if (ax.notch_enabled && ax.notch.fc > 0)
                    biquadSetNotch(&ax.notch, ax.notch.fc, sr, ax.notch.Q > 0 ? ax.notch.Q : 5.0f);
            }
        }
    }

    // Occupant offset
    cJSON* occ = cJSON_GetObjectItem(ej, "occupant");
    if (occ && cJSON_IsArray(occ)) {
        for (int i = 0; i < 3 && i < cJSON_GetArraySize(occ); i++)
            e.config.occupant[i] = (float)cJSON_GetArrayItem(occ, i)->valuedouble;
    }

    // Platform type + servo config
    if ((val = cJSON_GetObjectItem(ej, "platform_type")))
        e.config.platform_type = (PlatformType)val->valueint;
    cJSON* sv = cJSON_GetObjectItem(ej, "servo");
    if (sv && cJSON_IsObject(sv)) {
        cJSON* centers = cJSON_GetObjectItem(sv, "center_us");
        if (centers && cJSON_IsArray(centers)) {
            for (int i = 0; i < 6 && i < cJSON_GetArraySize(centers); i++)
                e.config.servo.center_us[i] = cJSON_GetArrayItem(centers, i)->valueint;
        }
        if ((val = cJSON_GetObjectItem(sv, "pulse_per_rad"))) e.config.servo.pulse_per_rad = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(sv, "min_pulse_us")))  e.config.servo.min_pulse_us = val->valueint;
        if ((val = cJSON_GetObjectItem(sv, "max_pulse_us")))  e.config.servo.max_pulse_us = val->valueint;
        if ((val = cJSON_GetObjectItem(sv, "pwm_freq_hz")))   e.config.servo.pwm_freq_hz = val->valueint;
        cJSON* inv = cJSON_GetObjectItem(sv, "inverted");
        if (inv && cJSON_IsArray(inv)) {
            for (int i = 0; i < 6 && i < cJSON_GetArraySize(inv); i++)
                e.config.servo.inverted[i] = cJSON_IsTrue(cJSON_GetArrayItem(inv, i));
        }
    }
    cJSON* hil = cJSON_GetObjectItem(ej, "hil");
    if (hil) {
        if ((val = cJSON_GetObjectItem(hil, "port"))) snprintf(e.hil_port, sizeof(e.hil_port), "%s", val->valuestring);
        if ((val = cJSON_GetObjectItem(hil, "baud"))) e.hil_baud = val->valueint;
        if ((val = cJSON_GetObjectItem(hil, "tx_hz"))) e.hil_tx_hz = val->valueint;
        if ((val = cJSON_GetObjectItem(hil, "tick_rate_us"))) {
            int v = val->valueint;
            if (v >= 4 && v <= 100) e.hil_tick_rate_us = v;
        }
        if ((val = cJSON_GetObjectItem(hil, "auto_connect"))) e.hil_auto_connect = cJSON_IsTrue(val);
        if ((val = cJSON_GetObjectItem(hil, "network"))) e.hil_network = cJSON_IsTrue(val);
        if ((val = cJSON_GetObjectItem(hil, "host")) && cJSON_IsString(val)) snprintf(e.hil_host, sizeof(e.hil_host), "%s", val->valuestring);
        if ((val = cJSON_GetObjectItem(hil, "udp_port"))) e.hil_udp_port = val->valueint;
        // "tcp_port" (the removed HIL bridge's control port) may still be in older files: ignored. An entity saved
        // in bridge mode loads as a direct network entity with the same host and UDP port; network entities never
        // auto-connect, so nothing is contacted until the user presses Connect.
        if ((val = cJSON_GetObjectItem(hil, "raw_mode"))) e.hil_raw_mode = cJSON_IsTrue(val);
        if ((val = cJSON_GetObjectItem(hil, "fingerprint"))) snprintf(e.hil_fingerprint, sizeof(e.hil_fingerprint), "%s", val->valuestring);
    }
}

void App::saveSettings() {
    if (IsDocumentationMode()) { settings_dirty = false; return; }
    cJSON* root = cJSON_CreateObject();

    // Console
    cJSON_AddNumberToObject(root, "console_log_rate", console_log_rate);
    cJSON_AddNumberToObject(root, "console_max", console_max);
    cJSON_AddBoolToObject(root, "console_auto_scroll", console_auto_scroll);

    // Recording
    cJSON_AddNumberToObject(root, "record_rate_hz", record_rate_hz);
    cJSON_AddNumberToObject(root, "ui_background_fps", ui_background_fps);

    // Input source
    cJSON_AddNumberToObject(root, "input_source", (int)input_source);

    // Active plugin name (saved by name so it survives plugin reorder)
    if (active_plugin_idx >= 0 && active_plugin_idx < plugin_mgr.pluginCount()) {
        const char* pname = plugin_mgr.pluginName(active_plugin_idx);
        if (pname) cJSON_AddStringToObject(root, "active_plugin_name", pname);
    }

    // Tuning wizard: the rig model (tune/tune_rig.h), its values and their source tags.
    {
        cJSON* tr = cJSON_Parse(TuneRigJson().c_str());
        if (tr) cJSON_AddItemToObject(root, "tune_rig", tr);
    }

    // Dynamics panel selection + panel visibility
    cJSON_AddNumberToObject(root, "selected_dynamics_id", selected_dynamics_id);
    cJSON_AddBoolToObject(root, "show_dynamics",      show_dynamics);
    cJSON_AddBoolToObject(root, "show_console",       show_console);
    cJSON_AddBoolToObject(root, "show_data_streams",  show_data_streams);

    {
        // APP42b: replaced by the required rig_load (unset / unloaded / loaded; saved only once chosen) and the torque-off dwell.
        cJSON* lr = cJSON_AddObjectToObject(root, "r14_rig_load");
        cJSON_AddStringToObject(lr, "value", r14wire::rig_load_name(r14.rigLoad()));
        cJSON_AddNumberToObject(lr, "dwell_ms", (double)r14.rigDwellMs());
    }

    // Entities — full serialization
    cJSON* ents = cJSON_AddArrayToObject(root, "entities");
    for (auto& e : entities) {
        cJSON* ej = cJSON_CreateObject();
        saveEntityToJSON(ej, e);
        cJSON_AddItemToArray(ents, ej);
    }

    char* str = cJSON_Print(root);
    if (str) {
        FILE* f = fopen(SETTINGS_FILE, "w");
        if (f) {
            fputs(str, f);
            fclose(f);
        }
        cJSON_free(str);
    }
    cJSON_Delete(root);
    settings_dirty = false;
}

void App::loadSettings() {
    if (IsDocumentationMode()) return;
    FILE* f = fopen(SETTINGS_FILE, "r");
    if (!f) return;

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) { fclose(f); return; }

    char* buf = (char*)malloc(sz + 1);
    fread(buf, 1, sz, f);
    buf[sz] = 0;
    fclose(f);

    cJSON* root = cJSON_Parse(buf);
    free(buf);
    if (!root) return;

    cJSON* val;

    // Console
    if ((val = cJSON_GetObjectItem(root, "console_log_rate")))    console_log_rate = val->valueint;
    if ((val = cJSON_GetObjectItem(root, "console_max")))         console_max = val->valueint;
    if ((val = cJSON_GetObjectItem(root, "console_auto_scroll"))) console_auto_scroll = cJSON_IsTrue(val);

    // Recording
    if ((val = cJSON_GetObjectItem(root, "record_rate_hz")))    record_rate_hz = val->valueint;
    if ((val = cJSON_GetObjectItem(root, "ui_background_fps")) && cJSON_IsNumber(val))
        ui_background_fps = val->valueint < 1 ? 1 : val->valueint > 60 ? 60 : val->valueint;

    // Input source (old Manual=0 maps to Plugin; only CapturePlayback/Plugin are valid now)
    if ((val = cJSON_GetObjectItem(root, "input_source"))) {
        int src = val->valueint;
        if (src == (int)InputSource::CapturePlayback)
            input_source = InputSource::CapturePlayback;
        else
            input_source = InputSource::Plugin;
    }

    // Tuning wizard rig model (tagged APP-SETTINGS where the file carries no tag).
    if ((val = cJSON_GetObjectItem(root, "tune_rig"))) {
        char* t = cJSON_PrintUnformatted(val);
        if (t) { TuneRigFromJson(t); cJSON_free(t); }
    }

    // Active plugin name (resolve index after plugins are already scanned)
    if ((val = cJSON_GetObjectItem(root, "active_plugin_name"))) {
        const char* pname = val->valuestring;
        if (pname) {
            for (int i = 0; i < plugin_mgr.pluginCount(); i++) {
                const char* n = plugin_mgr.pluginName(i);
                if (n && strcmp(n, pname) == 0) { active_plugin_idx = i; break; }
            }
        }
    }
    // Default to Manual Sliders plugin if no plugin was saved or found
    if (active_plugin_idx < 0 && input_source == InputSource::Plugin) {
        for (int i = 0; i < plugin_mgr.pluginCount(); i++) {
            const char* n = plugin_mgr.pluginName(i);
            if (n && strcmp(n, "Manual Sliders") == 0) { active_plugin_idx = i; break; }
        }
        if (active_plugin_idx < 0 && plugin_mgr.pluginCount() > 0)
            active_plugin_idx = 0;
    }

    // Dynamics panel selection + panel visibility
    if ((val = cJSON_GetObjectItem(root, "selected_dynamics_id")))
        selected_dynamics_id = val->valueint;
    if ((val = cJSON_GetObjectItem(root, "show_dynamics")))
        show_dynamics = cJSON_IsTrue(val);
    if ((val = cJSON_GetObjectItem(root, "show_console")))
        show_console = cJSON_IsTrue(val);
    if ((val = cJSON_GetObjectItem(root, "show_data_streams")))
        show_data_streams = cJSON_IsTrue(val);

    // APP42b: the rig_load setting (absent: unset, dwell 3000 ms). The APP42 "r14_loaded_rig" key is not read (rig_load has no default).
    if ((val = cJSON_GetObjectItem(root, "r14_rig_load")) && cJSON_IsObject(val)) {
        cJSON* v = cJSON_GetObjectItem(val, "value"); cJSON* dw = cJSON_GetObjectItem(val, "dwell_ms");
        const int rl = cJSON_IsString(v) ? r14wire::rig_load_of(v->valuestring) : -1;
        r14.setRigLoad(rl < 0 ? r14wire::RL_UNSET : rl, cJSON_IsNumber(dw) ? (long long)dw->valuedouble : 3000);
    }

    // Entities — clear and recreate from saved data
    cJSON* ents = cJSON_GetObjectItem(root, "entities");
    if (ents && cJSON_IsArray(ents) && cJSON_GetArraySize(ents) > 0) {
        // Close any existing HIL serial connections before clearing
        {
            std::lock_guard<std::mutex> hg(g_hil_entities_lock);
            for (auto& e : entities) {
                if (e.serial) { e.serial->close(); e.serial.reset(); }
            }
            entities.clear();
        }

        cJSON* ej;
        cJSON_ArrayForEach(ej, ents) {
            // Determine type
            EntityType type = EntityType::SIL;
            if ((val = cJSON_GetObjectItem(ej, "type")) && val->valueint == (int)EntityType::HIL)
                type = EntityType::HIL;

            // Get name
            const char* name = "Entity";
            if ((val = cJSON_GetObjectItem(ej, "name"))) name = val->valuestring;

            Entity& e = addEntity(name, type);
            loadEntityFromJSON(e, ej);
        }
    }

    cJSON_Delete(root);
    log(-1, "system", "Settings loaded from %s (%d entities)", SETTINGS_FILE, (int)entities.size());
}

Entity& App::addEntity(const char* name, EntityType type) {
    Entity e = {};
    e.id = next_entity_id++;
    snprintf(e.name, sizeof(e.name), "%s", name);
    e.type = type;
    e.enabled = true;
    e.config.initDefaults();
    memset(&e.state, 0, sizeof(e.state));
    memset(&e.transport, 0, sizeof(e.transport));
    int ci = e.id % g_num_colors;
    memcpy(e.color, g_entity_colors[ci], sizeof(e.color));
    e.show_card = true;
    e.show_settings = false;
    e.show_platform = false;
    e.show_dynamics = false;
    e.show_console = false;
    e.viz_cam = {0.8f, 0.45f, 0.0f}; // azimuth ~45°, elevation ~25°, auto distance
    e.viz_split_ratio = 0.55f;
    e.rate_ik_hz = 0.0f;
    e.rate_tx_hz = 0.0f;
    e.rate_tel_hz = 0.0f;
    // HIL fields
    e.serial = nullptr;
    e.hil_tx_hz = 1000;   // motion stream default: 1 kHz (the board ingests 2 kHz lossless over Ethernet)
    e.hil_last_tx_time = 0.0;
    e.hil_tel_seq = 0;
    memset(e.hil_fk_pose, 0, sizeof(e.hil_fk_pose));
    memset(e.hil_tel_prev, 0, sizeof(e.hil_tel_prev));
    memset(e.hil_tel_curr, 0, sizeof(e.hil_tel_curr));
    e.hil_tel_prev_time = 0.0;
    e.hil_tel_curr_time = 0.0;
    e.hil_tel_target_hz = 30;
    e.hil_tick_rate_us = 4;
    memset(e.hil_port, 0, sizeof(e.hil_port));
    e.hil_baud = 921600;
    e.hil_auto_connect = !IsDocumentationMode();
    e.hil_last_reconnect = 0.0;
    memset(e.hil_tx_raw_f, 0, sizeof(e.hil_tx_raw_f));
    e.hil_network = false;
    memset(e.hil_host, 0, sizeof(e.hil_host));   // no default host: the user sets it (no network connect until then)
    e.hil_udp_port = 4210;                       // the controller's ETH_UDP_PORT
    e.hil_cap_raw = false;
    e.hil_raw_mode = false;
    memset(e.hil_fingerprint, 0, sizeof(e.hil_fingerprint));
    memset(e.hil_fw_version, 0, sizeof(e.hil_fw_version));
    e.hil_proto_ver = 0;
    e.hil_handshake_ok = false;
    e.hil_handshake_pending = false;
    e.hil_handshake_phase = HandshakePhase::Idle;
    e.hil_device_params.clear();
    e.hil_handshake_start = 0.0;
    memset(e.hil_handshake_msg, 0, sizeof(e.hil_handshake_msg));
    e.hil_hs_attempts = 0;
    e.hil_hs_last_send = 0.0;
    // Init TX raw to center (home) so platform doesn't jerk on connect
    {
        float max_raw = txMaxRawForBitDepth(e.config.bit_depth);
        for (int i = 0; i < 6; i++) e.hil_tx_raw[i] = (uint32_t)(max_raw * 0.5f);
    }
    // Init history ring buffers
    memset(e.history_angles, 0, sizeof(e.history_angles));
    memset(e.history_input, 0, sizeof(e.history_input));
    memset(e.history_time, 0, sizeof(e.history_time));
    e.history_head = 0;
    e.history_count = 0;
    // Init dynamics transition
    memset(e.last_scaled_pct, 0, sizeof(e.last_scaled_pct));
    e.dyn_transition_active = false;
    e.dyn_transition_start = 0.0;
    e.dyn_transition_duration = 1.5f;
    // Init cue auto-sync snapshots
    memset(e.cue_pushed, 0, sizeof(e.cue_pushed));
    memset(e.cue_prev, 0, sizeof(e.cue_prev));
    e.cue_change_time = 0.0;
    e.cue_sync_valid = false;
    e.cue_push_time = 0.0;
    e.cue_persisted = true;
    { std::lock_guard<std::mutex> hg(g_hil_entities_lock); entities.push_back(e); }
    log(e.id, "system", "Entity '%s' created (type: %s)", name, type == EntityType::SIL ? "SIL" : "HIL");
    return entities.back();
}

void App::removeEntity(int id) {
    for (auto it = entities.begin(); it != entities.end(); ++it) {
        if (it->id == id) {
            log(id, "system", "Entity '%s' removed", it->name);
            { std::lock_guard<std::mutex> hg(g_hil_entities_lock); entities.erase(it); }
            return;
        }
    }
}

// ── Recording / Playback ────────────────────────────────────────────

void App::startRecording() {
    recording.samples.clear();
    recording.start_time = frame_time;
    recording.mode = RecordMode::Recording;
    // Initialize first-order hold state
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        memcpy(recording.prev_input, shared_input, sizeof(recording.prev_input));
        memcpy(recording.curr_input, shared_input, sizeof(recording.curr_input));
    }
    recording.prev_time = frame_time;
    recording.curr_time = frame_time;
    const char* src = "plugin";
    if (input_source == InputSource::CapturePlayback) src = "capture";
    else if (active_plugin_idx >= 0) src = plugin_mgr.pluginName(active_plugin_idx);
    log(-1, "record", "Recording started (source: %s, rate: %d Hz)", src, record_rate_hz);
}

void App::stopRecording() {
    recording.mode = RecordMode::Idle;
    // Compute data range for diagnostic
    float rmin = 1e9f, rmax = -1e9f;
    for (auto& s : recording.samples) {
        for (int i = 0; i < 6; i++) {
            if (s.input[i] < rmin) rmin = s.input[i];
            if (s.input[i] > rmax) rmax = s.input[i];
        }
    }
    bool flat = !recording.samples.empty() && (fabsf(rmax - rmin) < 0.01f);
    log(-1, "record", "Recording stopped — %d samples (%.1fs) range: %.1f..%.1f%s",
        (int)recording.samples.size(), recording.duration(), rmin, rmax,
        flat ? " [FLAT — input was static during recording]" : "");

    // Auto-save with date/time + source name
    if (!recording.samples.empty()) {
        time_t now = time(nullptr);
        struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &now);
#else
        localtime_r(&now, &lt);
#endif
        const char* src = "Plugin";
        if (input_source == InputSource::CapturePlayback) src = "Capture";
        else if (active_plugin_idx >= 0) {
            const char* pn = plugin_mgr.pluginName(active_plugin_idx);
            if (pn) src = pn;
        }
        char auto_name[64];
        snprintf(auto_name, sizeof(auto_name), "%04d-%02d-%02d %02d:%02d:%02d %s",
                 lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday,
                 lt.tm_hour, lt.tm_min, lt.tm_sec, src);
        saveRecordingToLibrary(auto_name);
        // Auto-select the newly saved recording
        capture_playback_idx = (int)saved_recordings.size() - 1;
    }
}


// ── Capture Library ─────────────────────────────────────────────────

void App::saveRecordingToLibrary(const char* name) {
    if (recording.samples.empty()) {
        log(-1, "capture", "Nothing to save — no samples");
        return;
    }
    SavedRecording sr;
    snprintf(sr.name, sizeof(sr.name), "%s", name);
    // With fixed-rate oversampling, the configured rate is exact by construction.
    sr.sample_rate_hz = (double)record_rate_hz;
    sr.created_time = (double)time(nullptr);
    const char* src = "plugin";
    if (input_source == InputSource::CapturePlayback) src = "capture";
    snprintf(sr.source, sizeof(sr.source), "%s", src);
    sr.samples = recording.samples;
    saved_recordings.push_back(std::move(sr));
    log(-1, "capture", "Saved \"%s\" (%d samples, %.1fs, %.0f Hz actual)",
        name, (int)saved_recordings.back().samples.size(),
        saved_recordings.back().duration(), saved_recordings.back().sample_rate_hz);
    saveRecordingsToDisk();
}

void App::deleteRecordingFromLibrary(int idx) {
    if (idx < 0 || idx >= (int)saved_recordings.size()) return;
    if (capture_playing && capture_playback_idx == idx) stopCapturePlayback();
    log(-1, "capture", "Deleted \"%s\"", saved_recordings[idx].name);
    saved_recordings.erase(saved_recordings.begin() + idx);
    if (capture_playback_idx >= (int)saved_recordings.size())
        capture_playback_idx = (int)saved_recordings.size() - 1;
    saveRecordingsToDisk();
}

void App::startCapturePlayback(int idx) {
    if (idx < 0 || idx >= (int)saved_recordings.size()) return;
    capture_playback_idx = idx;
    capture_playing = true;
    capture_play_cursor = 0;
    capture_start_time = frame_time;
    capture_stop_requested = false;
    input_source = InputSource::CapturePlayback;

    // Start with ramp-in phase
    capture_ramp_phase = CaptureRampPhase::RampIn;
    capture_ramp_start = frame_time;
    memset(capture_last_vals, 0, sizeof(capture_last_vals));

    // Diagnostic: compute data range to detect flat recordings
    auto& sr = saved_recordings[idx];
    float vmin[6], vmax[6];
    for (int i = 0; i < 6; i++) { vmin[i] = 1e9f; vmax[i] = -1e9f; }
    for (auto& s : sr.samples) {
        for (int i = 0; i < 6; i++) {
            if (s.input[i] < vmin[i]) vmin[i] = s.input[i];
            if (s.input[i] > vmax[i]) vmax[i] = s.input[i];
        }
    }
    bool is_flat = true;
    for (int i = 0; i < 6; i++) {
        if (fabsf(vmax[i] - vmin[i]) > 0.01f) { is_flat = false; break; }
    }

    log(-1, "capture", "Playing \"%s\" (%d samples, %.1fs, %s)",
        sr.name, (int)sr.samples.size(), sr.duration(),
        capture_loop ? "loop" : "once");
    log(-1, "capture", "  Range: %.1f..%.1f  %.1f..%.1f  %.1f..%.1f  %.1f..%.1f  %.1f..%.1f  %.1f..%.1f",
        vmin[0], vmax[0], vmin[1], vmax[1], vmin[2], vmax[2],
        vmin[3], vmax[3], vmin[4], vmax[4], vmin[5], vmax[5]);
    if (is_flat)
        log(-1, "capture", "  WARNING: Recording data is flat (no variation). Record while moving sliders or use Test Signal.");
}

void App::stopCapturePlayback() {
    if (!capture_playing) return;
    // If currently playing data, initiate ramp-out instead of instant stop
    if (capture_ramp_phase == CaptureRampPhase::RampIn ||
        capture_ramp_phase == CaptureRampPhase::Playing) {
        capture_stop_requested = true;
        capture_ramp_phase = CaptureRampPhase::RampOut;
        capture_ramp_start = frame_time;
        // Snapshot current values for smooth blend to home
        if (!entities.empty())
            memcpy(capture_last_vals, entities[0].state.input_pct, sizeof(capture_last_vals));
        log(-1, "capture", "Ramping down to home...");
        return;
    }
    // Already ramping out or at home — force stop
    capture_playing = false;
    // Zero all entities to home
    for (auto& e : entities)
        memset(e.state.input_pct, 0, sizeof(e.state.input_pct));
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        memset(shared_input, 0, sizeof(shared_input));
    }
    log(-1, "capture", "Playback stopped");
}

// Smoothstep: 0→1 for t in [0,1]
static float smoothstep01(float t) {
    if (t <= 0.0f) return 0.0f;
    if (t >= 1.0f) return 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

// Sample the recording at a given elapsed time, interpolating between samples.
// Uses O(1) direct index lookup via sample_rate_hz (audio-style fixed-rate).
// The cursor parameter is updated for compatibility but not used for lookup.
static void sampleRecording(SavedRecording& sr, double elapsed, int& cursor, float out[6]) {
    auto& samples = sr.samples;
    if (samples.empty()) { memset(out, 0, 6 * sizeof(float)); return; }

    double dur = sr.duration();
    if (elapsed < 0.0) elapsed = 0.0;
    if (elapsed > dur) elapsed = dur;

    // Direct index from sample rate: O(1) lookup (no linear scan)
    double fidx = elapsed * sr.sample_rate_hz;
    int idx = (int)fidx;
    if (idx >= (int)samples.size() - 1) {
        memcpy(out, samples.back().input, 6 * sizeof(float));
        cursor = (int)samples.size() - 1;
        return;
    }
    cursor = idx;
    float alpha = (float)(fidx - (double)idx);
    for (int i = 0; i < 6; i++) {
        out[i] = samples[idx].input[i] * (1.0f - alpha) +
                 samples[idx + 1].input[i] * alpha;
    }
}

void App::updateCapturePlayback() {
    if (!capture_playing) return;
    if (capture_playback_idx < 0 || capture_playback_idx >= (int)saved_recordings.size()) {
        capture_playing = false;
        return;
    }

    auto& sr = saved_recordings[capture_playback_idx];
    if (sr.samples.empty()) { capture_playing = false; return; }

    float output[6] = {};
    double phase_elapsed = frame_time - capture_ramp_start;

    switch (capture_ramp_phase) {
        case CaptureRampPhase::RampIn: {
            // Ramp envelope from 0→1 over CAPTURE_RAMP_IN_S
            float env = smoothstep01((float)(phase_elapsed / CAPTURE_RAMP_IN_S));

            // Sample recording data (data clock runs during ramp-in)
            double data_elapsed = (frame_time - capture_start_time) * (double)capture_speed;
            float data[6];
            sampleRecording(sr, data_elapsed, capture_play_cursor, data);

            for (int i = 0; i < 6; i++)
                output[i] = data[i] * env;

            // Transition to Playing when ramp complete
            if (phase_elapsed >= CAPTURE_RAMP_IN_S)
                capture_ramp_phase = CaptureRampPhase::Playing;
            break;
        }

        case CaptureRampPhase::Playing: {
            double data_elapsed = (frame_time - capture_start_time) * (double)capture_speed;
            double dur = sr.duration();

            if (data_elapsed >= dur) {
                // End of data — start ramp-out
                // Snapshot last values for smooth blend
                if (!entities.empty())
                    memcpy(capture_last_vals, entities[0].state.input_pct, sizeof(capture_last_vals));
                capture_ramp_phase = CaptureRampPhase::RampOut;
                capture_ramp_start = frame_time;
                capture_stop_requested = !capture_loop;
                // Output the last values this frame
                memcpy(output, capture_last_vals, sizeof(output));
            } else {
                sampleRecording(sr, data_elapsed, capture_play_cursor, output);
            }
            break;
        }

        case CaptureRampPhase::RampOut: {
            // Ramp envelope from 1→0 over CAPTURE_RAMP_OUT_S
            float env = 1.0f - smoothstep01((float)(phase_elapsed / CAPTURE_RAMP_OUT_S));

            // Blend last data values toward home (0)
            for (int i = 0; i < 6; i++)
                output[i] = capture_last_vals[i] * env;

            if (phase_elapsed >= CAPTURE_RAMP_OUT_S) {
                if (capture_stop_requested) {
                    // Done — full stop
                    capture_playing = false;
                    for (auto& e : entities)
                        memset(e.state.input_pct, 0, sizeof(e.state.input_pct));
                    {
                        std::lock_guard<std::mutex> lock(input_mutex);
                        memset(shared_input, 0, sizeof(shared_input));
                    }
                    log(-1, "capture", "Playback stopped");
                    return;
                } else {
                    // Loop: hold at home briefly
                    capture_ramp_phase = CaptureRampPhase::HomeHold;
                    capture_ramp_start = frame_time;
                    memset(output, 0, sizeof(output));
                }
            }
            break;
        }

        case CaptureRampPhase::HomeHold: {
            // Hold at home for CAPTURE_HOME_HOLD_S
            memset(output, 0, sizeof(output));

            if (phase_elapsed >= CAPTURE_HOME_HOLD_S) {
                // Restart: reset data clock and cursor, ramp back in
                capture_start_time = frame_time;
                capture_play_cursor = 0;
                capture_ramp_phase = CaptureRampPhase::RampIn;
                capture_ramp_start = frame_time;
                log(-1, "capture", "Looping playback...");
            }
            break;
        }
    }

    // Feed into all entities and shared_input
    for (auto& e : entities) {
        memcpy(e.state.input_pct, output, sizeof(output));
    }
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        memcpy(shared_input, output, sizeof(output));
    }
}

static const char* RECORDINGS_DIR = "recordings";

void App::saveRecordingsToDisk() {
    if (IsDocumentationMode()) return;
#ifdef _WIN32
    CreateDirectoryA(RECORDINGS_DIR, NULL);
#else
    mkdir(RECORDINGS_DIR, 0755);
#endif

    // Remove stale .stwr/.bin files beyond current recording count
    for (int ri = (int)saved_recordings.size(); ri < 1000; ri++) {
        char old_path[256];
        bool found = false;
        snprintf(old_path, sizeof(old_path), "%s/%03d.stwr", RECORDINGS_DIR, ri);
        if (remove(old_path) == 0) found = true;
        snprintf(old_path, sizeof(old_path), "%s/%03d.bin", RECORDINGS_DIR, ri);
        if (remove(old_path) == 0) found = true;
        if (!found) break;  // no more files at this index, stop scanning
    }

    // Write manifest (JSON array with metadata per recording)
    cJSON* root = cJSON_CreateArray();
    for (int ri = 0; ri < (int)saved_recordings.size(); ri++) {
        auto& sr = saved_recordings[ri];

        // Manifest entry
        cJSON* entry = cJSON_CreateObject();
        cJSON_AddStringToObject(entry, "name", sr.name);
        cJSON_AddNumberToObject(entry, "sample_rate_hz", sr.sample_rate_hz);
        cJSON_AddNumberToObject(entry, "created_time", sr.created_time);
        cJSON_AddStringToObject(entry, "source", sr.source);
        cJSON_AddItemToArray(root, entry);

        // Write versioned binary file: recordings/000.stwr
        char path[256];
        snprintf(path, sizeof(path), "%s/%03d.stwr", RECORDINGS_DIR, ri);
        FILE* f = fopen(path, "wb");
        if (f) {
            RecordingFileHeader hdr = {};
            hdr.magic = RECORDING_MAGIC;
            hdr.version = RECORDING_VERSION;
            hdr.sample_rate_hz = sr.sample_rate_hz;
            hdr.duration_sec = sr.duration();
            hdr.sample_count = (int32_t)sr.samples.size();
            hdr.channels = 6;
            hdr.created_time = sr.created_time;
            snprintf(hdr.name, sizeof(hdr.name), "%s", sr.name);
            snprintf(hdr.source, sizeof(hdr.source), "%s", sr.source);
            memset(hdr.reserved, 0, sizeof(hdr.reserved));

            fwrite(&hdr, sizeof(RecordingFileHeader), 1, f);
            fwrite(sr.samples.data(), sizeof(RecordSample), hdr.sample_count, f);
            fclose(f);
        }
    }

    char* str = cJSON_Print(root);
    if (str) {
        char path[256];
        snprintf(path, sizeof(path), "%s/manifest.json", RECORDINGS_DIR);
        FILE* f = fopen(path, "w");
        if (f) { fputs(str, f); fclose(f); }
        cJSON_free(str);
    }
    cJSON_Delete(root);
}

void App::loadRecordingsFromDisk() {
    if (IsDocumentationMode()) return;
    char path[256];
    snprintf(path, sizeof(path), "%s/manifest.json", RECORDINGS_DIR);
    FILE* f = fopen(path, "r");
    if (!f) return;

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) { fclose(f); return; }

    char* buf = (char*)malloc(sz + 1);
    fread(buf, 1, sz, f);
    buf[sz] = 0;
    fclose(f);

    cJSON* root = cJSON_Parse(buf);
    free(buf);
    if (!root || !cJSON_IsArray(root)) { cJSON_Delete(root); return; }

    saved_recordings.clear();
    int ri = 0;
    cJSON* item;
    cJSON_ArrayForEach(item, root) {
        SavedRecording sr = {};
        sr.sample_rate_hz = 200.0;  // default
        sr.created_time = 0.0;
        snprintf(sr.source, sizeof(sr.source), "unknown");

        // New format: manifest entries are objects with metadata
        if (cJSON_IsObject(item)) {
            cJSON* v;
            if ((v = cJSON_GetObjectItem(item, "name")))
                snprintf(sr.name, sizeof(sr.name), "%s", v->valuestring ? v->valuestring : "Untitled");
            if ((v = cJSON_GetObjectItem(item, "sample_rate_hz")))
                sr.sample_rate_hz = v->valuedouble;
            if ((v = cJSON_GetObjectItem(item, "created_time")))
                sr.created_time = v->valuedouble;
            if ((v = cJSON_GetObjectItem(item, "source")))
                snprintf(sr.source, sizeof(sr.source), "%s", v->valuestring ? v->valuestring : "unknown");
        } else if (cJSON_IsString(item)) {
            // Legacy format: manifest entries are plain name strings
            snprintf(sr.name, sizeof(sr.name), "%s", item->valuestring ? item->valuestring : "Untitled");
        }

        // Try versioned .stwr file first, fall back to legacy .bin
        bool loaded = false;
        char binpath[256];
        snprintf(binpath, sizeof(binpath), "%s/%03d.stwr", RECORDINGS_DIR, ri);
        FILE* bf = fopen(binpath, "rb");
        if (bf) {
            RecordingFileHeader hdr = {};
            if (fread(&hdr, sizeof(RecordingFileHeader), 1, bf) == 1 &&
                hdr.magic == RECORDING_MAGIC && hdr.version >= 1 &&
                hdr.sample_count > 0 && hdr.sample_count < 10000000) {
                sr.sample_rate_hz = hdr.sample_rate_hz;
                sr.created_time = hdr.created_time;
                snprintf(sr.name, sizeof(sr.name), "%s", hdr.name);
                snprintf(sr.source, sizeof(sr.source), "%s", hdr.source);
                sr.samples.resize(hdr.sample_count);
                fread(sr.samples.data(), sizeof(RecordSample), hdr.sample_count, bf);
                loaded = true;
            }
            fclose(bf);
        }

        if (!loaded) {
            // Legacy .bin fallback (v0 format: int count + raw samples)
            snprintf(binpath, sizeof(binpath), "%s/%03d.bin", RECORDINGS_DIR, ri);
            bf = fopen(binpath, "rb");
            if (bf) {
                int count = 0;
                fread(&count, sizeof(int), 1, bf);
                if (count > 0 && count < 10000000) {
                    sr.samples.resize(count);
                    fread(sr.samples.data(), sizeof(RecordSample), count, bf);
                }
                fclose(bf);
            }
        }

        // Recompute actual sample rate from timestamps (fixes stale values
        // saved when configured rate exceeded achievable frame rate)
        if (sr.samples.size() > 1) {
            double dur = sr.samples.back().time;
            if (dur > 0.0)
                sr.sample_rate_hz = (double)(sr.samples.size() - 1) / dur;
        }

        saved_recordings.push_back(std::move(sr));
        ri++;
    }

    cJSON_Delete(root);
    if (!saved_recordings.empty()) {
        log(-1, "capture", "Loaded %d saved recording(s) from disk", (int)saved_recordings.size());
    }
}

// ── Device cue sync (raw-HIL) ────────────────────────────────────────
// In RAW mode the ESP is the single cue engine, so app-side tuning changes
// must be forwarded as MCA:* commands or the device feel never updates.
// Queued (one per frame) to interleave safely with the COBS data stream.

// Build the cue snapshot used for change detection (must list every parameter
// pushCueSettingsToDevice sends). 34 floats used; array is 46 with zeroed
// tail — keep the memset or memcmp compares stack garbage.
static void cueSnapshot(const Entity& e, float s[46]) {
    memset(s, 0, 46 * sizeof(float));
    int k = 0;
    s[k++] = e.config.intensity;
    for (int i = 0; i < 6; i++) s[k++] = e.config.axis_gain[i];
    for (int i = 0; i < 6; i++) s[k++] = e.config.axis_invert[i] ? 1.0f : 0.0f;
    for (int i = 0; i < 6; i++) {
        s[k++] = e.config.mca.channels[i].gain;
        s[k++] = e.config.mca.channels[i].hp_enabled ? e.config.mca.channels[i].hp.fc : 0.0f;
        s[k++] = e.config.mca.channels[i].lp_enabled ? e.config.mca.channels[i].lp.fc : 0.0f;
    }
    s[k++] = e.config.mca.tilt.enabled ? 1.0f : 0.0f;
    s[k++] = e.config.mca.tilt.surge_gain;
    s[k++] = e.config.mca.tilt.sway_gain;
}

void App::pushCueSettingsToDevice(Entity& e) {
    if (e.type != EntityType::HIL || !e.serial || !e.serial->isOpen()) return;
    if (!e.hil_handshake_ok || !e.hil_cap_raw || !e.hil_raw_mode) return;

    char c[64];
    snprintf(c, sizeof(c), "MCA:INTENSITY=%.4f", e.config.intensity / 100.0f);
    e.hil_cmd_queue.push_back(c);
    for (int i = 0; i < 6; i++) {
        snprintf(c, sizeof(c), "MCA:GAIN=%d,%.4f", i, e.config.axis_gain[i] / 100.0f);
        e.hil_cmd_queue.push_back(c);
        snprintf(c, sizeof(c), "MCA:INVERT=%d,%d", i, e.config.axis_invert[i] ? 1 : 0);
        e.hil_cmd_queue.push_back(c);
        snprintf(c, sizeof(c), "MCA:CHGAIN=%d,%.4f", i, e.config.mca.channels[i].gain);
        e.hil_cmd_queue.push_back(c);
        snprintf(c, sizeof(c), "MCA:HPFC=%d,%.4f", i,
                 e.config.mca.channels[i].hp_enabled ? e.config.mca.channels[i].hp.fc : 0.0f);
        e.hil_cmd_queue.push_back(c);
        snprintf(c, sizeof(c), "MCA:LPFC=%d,%.4f", i,
                 e.config.mca.channels[i].lp_enabled ? e.config.mca.channels[i].lp.fc : 0.0f);
        e.hil_cmd_queue.push_back(c);
    }
    snprintf(c, sizeof(c), "MCA:TILT=%.4f,%.4f",
             e.config.mca.tilt.enabled ? e.config.mca.tilt.surge_gain : 0.0f,
             e.config.mca.tilt.enabled ? e.config.mca.tilt.sway_gain  : 0.0f);
    e.hil_cmd_queue.push_back(c);
    cueSnapshot(e, e.cue_pushed);
    memcpy(e.cue_prev, e.cue_pushed, sizeof(e.cue_prev));
    e.cue_sync_valid = true;
    e.cue_push_time = frame_time;
    e.cue_persisted = false;             // arm the auto-persist timer
    log(e.id, "hil", "Cue settings pushed to device (%d cmds queued)", 32);
}

// Per-frame cue auto-sync: detect ANY cue-parameter change (UI slider, API,
// preset load) on a raw-HIL entity and push it once the value settles for
// 0.3s (debounce, so slider drags don't spam 32-command bursts).
void App::syncCueSettings(Entity& e) {
    if (e.type != EntityType::HIL || !e.serial || !e.serial->isOpen()) return;
    if (!e.hil_handshake_ok || !e.hil_cap_raw || !e.hil_raw_mode) return;

    float snap[46];
    cueSnapshot(e, snap);
    if (!e.cue_sync_valid) {
        // First sight of a connected device: push so device == app from the start.
        pushCueSettingsToDevice(e);
        return;
    }
    if (memcmp(snap, e.cue_prev, sizeof(snap)) != 0) {
        e.cue_change_time = frame_time;               // still moving
        memcpy(e.cue_prev, snap, sizeof(e.cue_prev));
        return;
    }
    if (memcmp(snap, e.cue_pushed, sizeof(snap)) != 0 &&
        frame_time - e.cue_change_time > 0.3) {
        for (int i = 0; i < 46; i++) {
            if (snap[i] != e.cue_pushed[i]) {
                DEV_LOG("hil", "cue-sync diff [%d]: pushed=%.6f now=%.6f",
                        i, e.cue_pushed[i], snap[i]);
                break;
            }
        }
        pushCueSettingsToDevice(e);
        return;
    }

    // Auto-persist: once tuning has settled for 5s after a push, save to the
    // device's NVS so a power-cycle boots with EXACTLY the feel that was last
    // heard/felt. Without this, boot reverts to the last explicit save — the
    // "cue resets on boot" surprise (dangerous if that save was stronger).
    if (!e.cue_persisted && frame_time - e.cue_push_time > 5.0) {
        e.hil_cmd_queue.push_back("MCA:SAVE");
        e.cue_persisted = true;
        saveSettings();
        log(e.id, "hil", "Cue settings auto-persisted (device NVS + app settings)");
    }
}

// ── MCA Dynamics Presets ─────────────────────────────────────────────

static const char* MCA_PRESETS_FILE = "mca_dynamics_presets.json";

// Helper: serialize a BiquadFilter's tuning params (fc, Q) to JSON
static void biquadToJSON(cJSON* obj, const char* prefix, const BiquadFilter& f) {
    char key[32];
    snprintf(key, sizeof(key), "%s_fc", prefix);  cJSON_AddNumberToObject(obj, key, f.fc);
    snprintf(key, sizeof(key), "%s_Q", prefix);   cJSON_AddNumberToObject(obj, key, f.Q);
}

static void biquadFromJSON(cJSON* obj, const char* prefix, BiquadFilter& f) {
    char key[32]; cJSON* val;
    snprintf(key, sizeof(key), "%s_fc", prefix);
    if ((val = cJSON_GetObjectItem(obj, key))) f.fc = (float)val->valuedouble;
    snprintf(key, sizeof(key), "%s_Q", prefix);
    if ((val = cJSON_GetObjectItem(obj, key))) f.Q = (float)val->valuedouble;
}

static cJSON* mcaConfigToJSON(const MotionCueingConfig& mca, float intensity, const float axis_gain[6]) {
    cJSON* obj = cJSON_CreateObject();
    cJSON_AddNumberToObject(obj, "enabled", mca.enabled);
    cJSON_AddNumberToObject(obj, "preset", mca.preset);
    cJSON_AddNumberToObject(obj, "intensity", intensity);

    cJSON* gains = cJSON_AddArrayToObject(obj, "axis_gain");
    for (int i = 0; i < 6; i++) cJSON_AddItemToArray(gains, cJSON_CreateNumber(axis_gain[i]));

    // Per-axis channel filters
    cJSON* channels = cJSON_AddArrayToObject(obj, "channels");
    for (int i = 0; i < 6; i++) {
        const AxisChannelFilter& ch = mca.channels[i];
        cJSON* cj = cJSON_CreateObject();
        cJSON_AddNumberToObject(cj, "hp_enabled", ch.hp_enabled);
        biquadToJSON(cj, "hp", ch.hp);
        cJSON_AddNumberToObject(cj, "lp_enabled", ch.lp_enabled);
        biquadToJSON(cj, "lp", ch.lp);
        cJSON_AddNumberToObject(cj, "gain", ch.gain);
        cJSON_AddNumberToObject(cj, "rate_limit", ch.rate_limit);
        cJSON_AddItemToArray(channels, cj);
    }

    // Tilt coordination
    cJSON* tilt = cJSON_AddObjectToObject(obj, "tilt");
    cJSON_AddNumberToObject(tilt, "enabled", mca.tilt.enabled);
    cJSON_AddNumberToObject(tilt, "surge_gain", mca.tilt.surge_gain);
    cJSON_AddNumberToObject(tilt, "sway_gain", mca.tilt.sway_gain);
    cJSON_AddNumberToObject(tilt, "fc", mca.tilt.fc);
    cJSON_AddNumberToObject(tilt, "Q", mca.tilt.Q);
    cJSON_AddNumberToObject(tilt, "hp_enabled", mca.tilt.hp_enabled);
    cJSON_AddNumberToObject(tilt, "hp_fc", mca.tilt.hp_fc);
    cJSON_AddNumberToObject(tilt, "hp_Q", mca.tilt.hp_Q);
    cJSON_AddNumberToObject(tilt, "surge_hp_enabled", mca.tilt.surge_hp_enabled);
    cJSON_AddNumberToObject(tilt, "sway_hp_enabled", mca.tilt.sway_hp_enabled);
    cJSON_AddNumberToObject(tilt, "sway_hp_fc", mca.tilt.sway_hp_fc);
    cJSON_AddNumberToObject(tilt, "sway_hp_Q", mca.tilt.sway_hp_Q);
    cJSON_AddNumberToObject(tilt, "hp_linked", mca.tilt.hp_linked);

    return obj;
}

static void mcaConfigFromJSON(cJSON* obj, MotionCueingConfig& mca, float& intensity, float axis_gain[6]) {
    cJSON* val;
    if ((val = cJSON_GetObjectItem(obj, "enabled")))   mca.enabled = val->valueint;
    if ((val = cJSON_GetObjectItem(obj, "preset")))     mca.preset = val->valueint;
    if ((val = cJSON_GetObjectItem(obj, "intensity")))  intensity = (float)val->valuedouble;

    cJSON* gains = cJSON_GetObjectItem(obj, "axis_gain");
    if (gains && cJSON_IsArray(gains)) {
        for (int i = 0; i < 6 && i < cJSON_GetArraySize(gains); i++)
            axis_gain[i] = (float)cJSON_GetArrayItem(gains, i)->valuedouble;
    }

    cJSON* channels = cJSON_GetObjectItem(obj, "channels");
    if (channels && cJSON_IsArray(channels)) {
        for (int i = 0; i < 6 && i < cJSON_GetArraySize(channels); i++) {
            cJSON* cj = cJSON_GetArrayItem(channels, i);
            AxisChannelFilter& ch = mca.channels[i];
            if ((val = cJSON_GetObjectItem(cj, "hp_enabled"))) ch.hp_enabled = val->valueint;
            biquadFromJSON(cj, "hp", ch.hp);
            if ((val = cJSON_GetObjectItem(cj, "lp_enabled"))) ch.lp_enabled = val->valueint;
            biquadFromJSON(cj, "lp", ch.lp);
            if ((val = cJSON_GetObjectItem(cj, "gain")))       ch.gain = (float)val->valuedouble;
            if ((val = cJSON_GetObjectItem(cj, "rate_limit"))) ch.rate_limit = (float)val->valuedouble;
        }
    }

    cJSON* tilt = cJSON_GetObjectItem(obj, "tilt");
    if (tilt && cJSON_IsObject(tilt)) {
        if ((val = cJSON_GetObjectItem(tilt, "enabled")))    mca.tilt.enabled = val->valueint;
        if ((val = cJSON_GetObjectItem(tilt, "surge_gain"))) mca.tilt.surge_gain = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "sway_gain")))  mca.tilt.sway_gain = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "fc")))         mca.tilt.fc = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "Q")))          mca.tilt.Q = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "hp_enabled"))) mca.tilt.hp_enabled = val->valueint;
        if ((val = cJSON_GetObjectItem(tilt, "hp_fc")))      mca.tilt.hp_fc = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "hp_Q")))       mca.tilt.hp_Q = (float)val->valuedouble;

        // v5 independent surge/sway HP fields
        if ((val = cJSON_GetObjectItem(tilt, "surge_hp_enabled"))) mca.tilt.surge_hp_enabled = val->valueint;
        if ((val = cJSON_GetObjectItem(tilt, "sway_hp_enabled")))  mca.tilt.sway_hp_enabled = val->valueint;
        if ((val = cJSON_GetObjectItem(tilt, "sway_hp_fc")))       mca.tilt.sway_hp_fc = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "sway_hp_Q")))        mca.tilt.sway_hp_Q = (float)val->valuedouble;
        if ((val = cJSON_GetObjectItem(tilt, "hp_linked")))        mca.tilt.hp_linked = val->valueint;

        // Backward compat: old configs without per-channel fields → copy from shared
        if (!cJSON_GetObjectItem(tilt, "surge_hp_enabled")) {
            mca.tilt.surge_hp_enabled = mca.tilt.hp_enabled;
            mca.tilt.sway_hp_enabled  = mca.tilt.hp_enabled;
            mca.tilt.sway_hp_fc = mca.tilt.hp_fc;
            mca.tilt.sway_hp_Q  = mca.tilt.hp_Q;
            mca.tilt.hp_linked = 1;
        }
    }
}

void App::saveMcaPreset(const char* name, const MotionCueingConfig& mca, float intensity, const float axis_gain[6]) {
    // Overwrite if same name exists
    for (auto& p : mca_presets) {
        if (strcmp(p.name, name) == 0) {
            p.mca = mca;
            p.intensity = intensity;
            memcpy(p.axis_gain, axis_gain, sizeof(p.axis_gain));
            saveMcaPresetsToDisk();
            log(-1, "dynamics", "Preset '%s' updated", name);
            return;
        }
    }
    McaDynamicsPreset p;
    memset(&p, 0, sizeof(p));
    snprintf(p.name, sizeof(p.name), "%s", name);
    p.is_builtin = false;
    p.mca = mca;
    p.intensity = intensity;
    memcpy(p.axis_gain, axis_gain, sizeof(p.axis_gain));
    mca_presets.push_back(p);
    saveMcaPresetsToDisk();
    log(-1, "dynamics", "Preset '%s' saved", name);
}

void App::deleteMcaPreset(int idx) {
    if (idx >= 0 && idx < (int)mca_presets.size() && !mca_presets[idx].is_builtin) {
        log(-1, "dynamics", "Preset '%s' deleted", mca_presets[idx].name);
        mca_presets.erase(mca_presets.begin() + idx);
        saveMcaPresetsToDisk();
    }
}

void App::loadMcaPreset(int idx, MotionCueingConfig& mca, float& intensity, float axis_gain[6]) {
    if (idx < 0 || idx >= (int)mca_presets.size()) return;
    const McaDynamicsPreset& p = mca_presets[idx];
    float sr = mca.sample_rate;  // preserve current sample rate
    mca = p.mca;
    mca.sample_rate = sr;
    intensity = p.intensity;
    memcpy(axis_gain, p.axis_gain, sizeof(float) * 6);
    // Recalculate biquad coefficients at current sample rate
    for (int i = 0; i < 6; i++) {
        if (mca.channels[i].hp_enabled && mca.channels[i].hp.fc > 0)
            biquadSetHighpass(&mca.channels[i].hp, mca.channels[i].hp.fc, sr, mca.channels[i].hp.Q);
        if (mca.channels[i].lp_enabled && mca.channels[i].lp.fc > 0)
            biquadSetLowpass(&mca.channels[i].lp, mca.channels[i].lp.fc, sr, mca.channels[i].lp.Q);
    }
    if (mca.tilt.enabled && mca.tilt.fc > 0) {
        biquadSetLowpass(&mca.tilt.surge_lp, mca.tilt.fc, sr, mca.tilt.Q);
        biquadSetLowpass(&mca.tilt.sway_lp,  mca.tilt.fc, sr, mca.tilt.Q);
    }
    resetMotionCueing(&mca);
    log(-1, "dynamics", "Loaded preset '%s'", p.name);
}

void App::saveMcaPresetsToDisk() {
    if (IsDocumentationMode()) return;
    cJSON* root = cJSON_CreateArray();
    for (auto& p : mca_presets) {
        cJSON* pj = mcaConfigToJSON(p.mca, p.intensity, p.axis_gain);
        cJSON_AddStringToObject(pj, "name", p.name);
        cJSON_AddBoolToObject(pj, "is_builtin", p.is_builtin);
        cJSON_AddItemToArray(root, pj);
    }
    char* str = cJSON_Print(root);
    if (str) {
        FILE* f = fopen(MCA_PRESETS_FILE, "w");
        if (f) { fputs(str, f); fclose(f); }
        cJSON_free(str);
    }
    cJSON_Delete(root);
}

void App::loadMcaPresetsFromDisk() {
    mca_presets.clear();

    // Always seed with built-in presets
    const char* builtin_names[] = {"Off", "Gentle", "Moderate", "Aggressive", "Race Pro"};
    for (int i = 0; i < MCA_PRESET_COUNT; i++) {
        McaDynamicsPreset p;
        memset(&p, 0, sizeof(p));
        snprintf(p.name, sizeof(p.name), "%s", builtin_names[i]);
        p.is_builtin = true;
        initMotionCueing(&p.mca, 60.0f);
        setMotionCueingPreset(&p.mca, i);
        p.intensity = 100.0f;
        for (int j = 0; j < 6; j++) p.axis_gain[j] = 100.0f;
        mca_presets.push_back(p);
    }

    if (IsDocumentationMode()) return;  // built-ins only; no user preset file access

    // Load user presets from file (may also override built-in presets if user saved over them)
    FILE* f = fopen(MCA_PRESETS_FILE, "r");
    if (!f) return;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) { fclose(f); return; }
    char* buf = (char*)malloc(sz + 1);
    fread(buf, 1, sz, f);
    buf[sz] = 0;
    fclose(f);

    cJSON* root = cJSON_Parse(buf);
    free(buf);
    if (!root || !cJSON_IsArray(root)) { cJSON_Delete(root); return; }

    cJSON* pj;
    int user_count = 0;
    cJSON_ArrayForEach(pj, root) {
        cJSON* name_val = cJSON_GetObjectItem(pj, "name");
        cJSON* builtin_val = cJSON_GetObjectItem(pj, "is_builtin");
        if (!name_val || !name_val->valuestring) continue;

        bool is_builtin = builtin_val && cJSON_IsTrue(builtin_val);

        if (is_builtin) {
            // Override the matching built-in preset with saved values
            for (auto& bp : mca_presets) {
                if (bp.is_builtin && strcmp(bp.name, name_val->valuestring) == 0) {
                    mcaConfigFromJSON(pj, bp.mca, bp.intensity, bp.axis_gain);
                    break;
                }
            }
        } else {
            // Add user preset
            McaDynamicsPreset p;
            memset(&p, 0, sizeof(p));
            snprintf(p.name, sizeof(p.name), "%s", name_val->valuestring);
            p.is_builtin = false;
            initMotionCueing(&p.mca, 60.0f);
            p.intensity = 100.0f;
            for (int j = 0; j < 6; j++) p.axis_gain[j] = 100.0f;
            mcaConfigFromJSON(pj, p.mca, p.intensity, p.axis_gain);
            mca_presets.push_back(p);
            user_count++;
        }
    }
    cJSON_Delete(root);
    if (user_count > 0)
        log(-1, "dynamics", "Loaded %d user preset(s)", user_count);
}

// ── UDP Listener ────────────────────────────────────────────────────

static double GetTimeSeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}


// ── Source Switch Ramp-to-Home ───────────────────────────────────────

void App::requestSourceSwitch(InputSource target) {
    if (target == input_source && !source_switch_active) return;  // already there
    if (source_switch_active && target == source_switch_target) return;  // already ramping to this

    // Snapshot current input values for smooth blend
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        memcpy(source_switch_from, shared_input, sizeof(source_switch_from));
    }
    source_switch_target = target;
    source_switch_start = frame_time;
    source_switch_active = true;
    log(-1, "input", "Ramping to home before switching to %s...",
        target == InputSource::CapturePlayback ? "Capture" :
        target == InputSource::Plugin ? "Plugin" : "?");
}

// ── Update ──────────────────────────────────────────────────────────

void App::update() {
    // R14 bench output gate (review M2): motion on and, if one is bound, its entity enabled.
    {
        const int ei = r14_entity.load();
        bool g = motion_started;
        if (ei >= 0) g = g && ei < (int)entities.size() && entities[ei].enabled;
        r14.setGate(g);
    }
    profileSync();   // build 43: the active plugin's profile (a switch, a deactivation, an edit) to the R14 link
    // ── Source-switch ramp-to-home ──
    if (source_switch_active) {
        double elapsed = frame_time - source_switch_start;
        float t = (SOURCE_RAMP_OUT_S > 0.0f) ? (float)(elapsed / SOURCE_RAMP_OUT_S) : 1.0f;
        if (t >= 1.0f) t = 1.0f;
        // Smoothstep ease-out
        float alpha = 1.0f - t * t * (3.0f - 2.0f * t);

        // Blend from snapshot toward zero
        float ramped[6];
        for (int i = 0; i < 6; i++)
            ramped[i] = source_switch_from[i] * alpha;

        // Write to all entities and shared_input
        for (auto& e : entities)
            memcpy(e.state.input_pct, ramped, sizeof(ramped));
        {
            std::lock_guard<std::mutex> lock(input_mutex);
            memcpy(shared_input, ramped, sizeof(ramped));
        }

        if (t >= 1.0f) {
            // Ramp complete — stop old source, switch to new
            if (capture_playing)        stopCapturePlayback();
            if (plugin_mgr.activeIndex() >= 0) {
                plugin_mgr.deactivateActive();
                active_plugin_idx = -1;
            }

            input_source = source_switch_target;
            source_switch_active = false;

            // Zero everything
            memset(shared_input, 0, sizeof(shared_input));
            for (auto& e : entities)
                memset(e.state.input_pct, 0, sizeof(e.state.input_pct));

            // Activate plugin if switching to Plugin source AND motion is started
            if (motion_started && input_source == InputSource::Plugin && active_plugin_idx >= 0) {
                float sr = (fps > 1.0) ? (float)fps : 60.0f;
                if (!plugin_mgr.activatePlugin(active_plugin_idx, sr)) {
                    log(-1, "plugin", "Failed to activate plugin");
                    active_plugin_idx = -1;
                }
            }

            log(-1, "input", "Source switched, rig at home");
        }
        // Skip normal input processing during ramp
        goto skip_input_processing;
    }

    // ── Motion gate: when stopped, force everything to zero ──
    if (!motion_started) {
        if (capture_playing) {
            capture_playing = false;
            log(-1, "capture", "Playback stopped (motion off)");
        }
        for (auto& e : entities)
            memset(e.state.input_pct, 0, sizeof(e.state.input_pct));
        {
            std::lock_guard<std::mutex> lock(input_mutex);
            memset(shared_input, 0, sizeof(shared_input));
        }
        goto skip_input_processing;
    }

    // ── S-curve ramp from home to current input on START ──
    if (start_ramp_active) {
        float t = (float)(frame_time - start_ramp_begin) / START_RAMP_S;
        if (t >= 1.0f) {
            t = 1.0f;
            start_ramp_active = false;
        }
        // Smoothstep S-curve: 3t² - 2t³
        float s = t * t * (3.0f - 2.0f * t);
        for (auto& e : entities) {
            for (int i = 0; i < 6; i++)
                e.state.input_pct[i] = start_ramp_target[i] * s;
        }
        {
            std::lock_guard<std::mutex> lock(input_mutex);
            for (int i = 0; i < 6; i++)
                shared_input[i] = start_ramp_target[i] * s;
        }
    }

    // Handle capture playback — writes directly to entity input_pct
    if (capture_playing) {
        updateCapturePlayback();
    }

    // ── Plugin input processing ─────────────────────────────────────
    if (input_source == InputSource::Plugin && plugin_mgr.activeIndex() >= 0) {
        float plugin_out[6] = {};
        static double last_plugin_time = 0.0;
        double dt = (last_plugin_time > 0.0) ? (frame_time - last_plugin_time) : 0.0;
        if (dt < 0.0 || dt > 0.1) dt = 0.0;
        last_plugin_time = frame_time;
        float sr = (fps > 1.0) ? (float)fps : 60.0f;
        if (plugin_mgr.processActive(frame_time, dt, frame_count, sr, plugin_out)) {
            std::lock_guard<std::mutex> lock(input_mutex);
            memcpy(shared_input, plugin_out, sizeof(shared_input));
        }
    }

    // ── Input bus sync ────────────────────────────────────────────────
    // Ensure shared_input and entity.input_pct are always consistent.
    // Plugin writes to shared_input → push to entities.
    // Capture writes to entity.input_pct → push to shared_input.
    if (input_source == InputSource::Plugin && plugin_mgr.activeIndex() >= 0) {
        // External source → entities
        float snap[6];
        {
            std::lock_guard<std::mutex> lock(input_mutex);
            memcpy(snap, shared_input, sizeof(snap));
        }
        for (auto& e : entities) {
            memcpy(e.state.input_pct, snap, sizeof(snap));
        }
    } else {
        // Manual / Capture → shared_input
        if (!entities.empty()) {
            std::lock_guard<std::mutex> lock(input_mutex);
            memcpy(shared_input, entities[0].state.input_pct, sizeof(shared_input));
        }
    }

    // Record at exact configured sample rate via oversampling (audio-style).
    // Each frame, fill ALL samples that should exist up to wall-clock time.
    // First-order hold: linearly interpolate between previous and current frame
    // input values for smooth waveforms (eliminates staircase artifacts).
    // Result: exactly rate × duration samples with perfectly spaced timestamps.
    if (recording.mode == RecordMode::Recording) {
        // Advance first-order hold: prev ← old curr, curr ← new input
        memcpy(recording.prev_input, recording.curr_input, sizeof(recording.prev_input));
        recording.prev_time = recording.curr_time;
        {
            std::lock_guard<std::mutex> lock(input_mutex);
            memcpy(recording.curr_input, shared_input, sizeof(recording.curr_input));
        }
        recording.curr_time = frame_time;

        double elapsed = frame_time - recording.start_time;
        int target_count = (int)(elapsed * (double)record_rate_hz) + 1;
        if (target_count > (int)recording.samples.size()) {
            double frame_dt = recording.curr_time - recording.prev_time;
            while ((int)recording.samples.size() < target_count) {
                RecordSample s;
                s.time = (double)recording.samples.size() / (double)record_rate_hz;
                // Interpolate: where does this sample fall between prev and curr frame?
                double sample_wall = recording.start_time + s.time;
                float alpha = (frame_dt > 1e-9)
                    ? (float)((sample_wall - recording.prev_time) / frame_dt)
                    : 1.0f;
                if (alpha < 0.0f) alpha = 0.0f;
                if (alpha > 1.0f) alpha = 1.0f;
                for (int i = 0; i < 6; i++) {
                    s.input[i] = recording.prev_input[i] * (1.0f - alpha)
                               + recording.curr_input[i] * alpha;
                }
                recording.samples.push_back(s);
            }
        }
    }

    // Grab shared input (thread-safe)
    float current_input[6];
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        memcpy(current_input, shared_input, sizeof(current_input));
    }

    // Block scope: everything here can be safely skipped by goto skip_input_processing
    {
    // Console input logging (user-controlled rate via console_log_rate)
    // Only log when the selected source is actually active/connected
    bool source_active = true;
    if (input_source == InputSource::Plugin && plugin_mgr.activeIndex() < 0) source_active = false;

    if (console_log_rate > 0 && source_active) {
        static const double rate_intervals[] = {0.0, 1.0, 0.1, 1.0/30.0, 1.0/60.0, 0.0};
        double interval = rate_intervals[console_log_rate];
        bool should_log = (interval <= 0.0) || (frame_time - last_input_log_time >= interval);
        if (should_log) {
            last_input_log_time = frame_time;
            const char* src_str = "plugin";
            if (input_source == InputSource::CapturePlayback) src_str = "capture";
            log(-1, src_str, "IN: %+.0f %+.0f %+.0f %+.0f %+.0f %+.0f",
                current_input[0], current_input[1], current_input[2],
                current_input[3], current_input[4], current_input[5]);
        }
    }

    // Push to global input history ring buffer (at record_rate_hz)
    {
        double hist_interval = 1.0 / (double)record_rate_hz;
        if (frame_time - input_history_last_push >= hist_interval) {
            input_history_last_push = frame_time;
            int idx = input_history_head;

            // shared_input is always current (bus sync above keeps it in sync)
            float vals[6];
            {
                std::lock_guard<std::mutex> lock(input_mutex);
                memcpy(vals, shared_input, sizeof(vals));
            }

            input_history_time[idx] = (float)frame_time;
            for (int i = 0; i < 6; i++)
                input_history[i][idx] = vals[i];
            input_history_head = (input_history_head + 1) % INPUT_HISTORY_LEN;
            if (input_history_count < INPUT_HISTORY_LEN) input_history_count++;
        }
    }

    // Compute the input spectrum (DFT, every ~100 ms), only while a panel shows it (markInputSpectrumRead()
    // within the last 0.5 s: the Data Streams Spectrogram tab, the Dynamics spectrum overlays).
    // Bin k is the frequency k / SPECTRUM_BINS * Nyquist, where the Nyquist comes from the real spacing of the
    // history timestamps (the history is pushed at most once per update(), not at record_rate_hz). The angle of
    // sample n in bin k is then -pi * k * n / SPECTRUM_BINS whatever the spacing, so a fixed table of
    // 2 * SPECTRUM_BINS twiddles replaces the sin / cos per sample (the magnitudes are the same as before).
    {
        static double last_dft_time = 0.0;
        if (frame_time - input_spectrum_read_time < 0.5 &&
            frame_time - last_dft_time >= 0.1 && input_history_count >= 64) {
            last_dft_time = frame_time;

            // Window: record_rate_hz samples (as before), at most the history.
            int N = input_history_count;
            if (N > record_rate_hz) N = record_rate_hz;
            if (N > INPUT_HISTORY_LEN) N = INPUT_HISTORY_LEN;
            const int start = (input_history_head - N + INPUT_HISTORY_LEN) % INPUT_HISTORY_LEN;
            const int newest = (input_history_head - 1 + INPUT_HISTORY_LEN) % INPUT_HISTORY_LEN;
            const double span = (double)input_history_time[newest] - (double)input_history_time[start];
            const double dt = (N > 1 && span > 1e-6) ? span / (double)(N - 1) : 1.0 / (double)record_rate_hz;
            input_spectrum_freq_max = (float)(0.5 / dt);   // Nyquist of the real sample spacing

            static double tw_cos[2 * SPECTRUM_BINS], tw_sin[2 * SPECTRUM_BINS];
            static bool tw_ready = false;
            if (!tw_ready) {
                for (int m = 0; m < 2 * SPECTRUM_BINS; m++) {
                    const double angle = -M_PI * (double)m / (double)SPECTRUM_BINS;
                    tw_cos[m] = cos(angle); tw_sin[m] = sin(angle);
                }
                tw_ready = true;
            }
            static float x[INPUT_HISTORY_LEN];
            for (int axis = 0; axis < 6; axis++) {
                for (int n = 0; n < N; n++) x[n] = input_history[axis][(start + n) % INPUT_HISTORY_LEN];
                for (int k = 0; k < SPECTRUM_BINS; k++) {
                    double re = 0.0, im = 0.0;
                    int m = 0;   // (k * n) mod 2 * SPECTRUM_BINS
                    for (int n = 0; n < N; n++) {
                        re += x[n] * tw_cos[m];
                        im += x[n] * tw_sin[m];
                        m += k; if (m >= 2 * SPECTRUM_BINS) m -= 2 * SPECTRUM_BINS;
                    }
                    input_spectrum[axis][k] = (float)(sqrt(re * re + im * im) / (double)N);
                }
            }
        }
    }
    } // end block scope (skippable by goto)

skip_input_processing:
    // Run pipeline for each enabled entity
    for (auto& e : entities) {
        if (!e.enabled) continue;

        // HIL entities: block the entire pipeline until handshake completes.
        // Before Ready, we don't know geometry/bit-depth/scales — all output
        // would be garbage. Zero everything so the UI shows idle/home state.
        bool hil_blocked = (e.type == EntityType::HIL && !e.hil_handshake_ok);

        float scaled_pct[6] = {};

        if (!hil_blocked) {
            // Common: read input, apply input filter, MCA dynamics, then intensity/gain
            float pct[6];
            memcpy(pct, e.state.input_pct, sizeof(pct));

            // Pre-MCA input filtering (signal conditioning)
            if (e.config.input_filter.enabled) {
                float sr = (fps > 1.0) ? (float)fps : 60.0f;
                if (fabsf(e.config.input_filter.sample_rate - sr) > 5.0f)
                    inputFilterUpdateSampleRate(&e.config.input_filter, sr);
                float filt_out[6];
                processInputFilter(&e.config.input_filter, pct, filt_out);
                memcpy(pct, filt_out, sizeof(pct));
            }

            // MCA: HP washout + LP smoothing (if enabled via Dynamics panel)
            if (e.config.mca.enabled) {
                // Keep MCA sample rate in sync with actual frame rate
                float sr = (fps > 1.0) ? (float)fps : 60.0f;
                if (fabsf(e.config.mca.sample_rate - sr) > 5.0f)
                    mcaUpdateSampleRate(&e.config.mca, sr);
                float mca_out[6];
                processMotionCueing(&e.config.mca, pct, mca_out);
                memcpy(pct, mca_out, sizeof(pct));
            }

            for (int i = 0; i < 6; i++) {
                float inv = e.config.axis_invert[i] ? -1.0f : 1.0f;
                scaled_pct[i] = pct[i] * (e.config.intensity / 100.0f) * (e.config.axis_gain[i] / 100.0f) * inv;
            }

            // Dynamics apply S-curve transition: blend from old output to new
            if (e.dyn_transition_active) {
                float elapsed = (float)(frame_time - e.dyn_transition_start);
                float dur = e.dyn_transition_duration;
                if (elapsed >= dur) {
                    e.dyn_transition_active = false;
                } else {
                    float t = elapsed / dur;
                    t = t * t * (3.0f - 2.0f * t); // smoothstep
                    for (int i = 0; i < 6; i++)
                        scaled_pct[i] = e.dyn_transition_from[i] + (scaled_pct[i] - e.dyn_transition_from[i]) * t;
                }
            }
        } else {
            // HIL blocked: zero pipeline INPUT state only.
            // Do NOT zero output_angles / servo_util / max_util here —
            // those are owned by the telemetry update section and only
            // change when a new TEL line arrives.  Zeroing them every
            // frame causes flicker (zeroed on non-TEL frames, restored
            // on TEL frames → constant oscillation).
            memset(e.state.input_physical, 0, sizeof(e.state.input_physical));
        }
        memcpy(e.last_scaled_pct, scaled_pct, sizeof(scaled_pct));

        if (e.type == EntityType::SIL) {
            // ── SIL Pipeline: local IK computation ──
            float physical[6];
            for (int i = 0; i < 6; i++) {
                physical[i] = (scaled_pct[i] / 100.0f) * e.config.axis_scales.scale[i];
                if (e.config.axis_scales.is_angle[i]) {
                    physical[i] *= (float)(M_PI / 180.0);
                }
            }
            // IK X-axis = platform lateral, Y-axis = platform longitudinal
            { float tmp = physical[0]; physical[0] = physical[1]; physical[1] = tmp; }
            float angles[6];
            calcAllActuatorAngles(physical, &e.config.platform, angles);
            int valid_mask = validatePositionV2(physical, &e.config.platform);
            // Swap back so input_physical stays in app order for display
            { float tmp = physical[0]; physical[0] = physical[1]; physical[1] = tmp; }
            memcpy(e.state.input_physical, physical, sizeof(physical));
            memcpy(e.state.output_angles, angles, sizeof(angles));

            float max_util = 0.0f;
            float range = e.config.platform.servo_max_rad - e.config.platform.servo_min_rad;
            for (int i = 0; i < 6; i++) {
                e.state.output_angles_deg[i] = angles[i] * (180.0f / (float)M_PI);
                e.state.output_steps[i] = e.state.output_angles_deg[i] * e.config.platform.steps_per_degree;
                float util = fabsf(angles[i]) / (range * 0.5f) * 100.0f;
                if (util > 100.0f) util = 100.0f;
                e.state.servo_util[i] = util;
                if (util > max_util) max_util = util;
            }
            e.state.max_util = max_util;
            e.state.valid_mask = valid_mask;
            e.state.ik_seq++;
            e.rate_ik_hz = (float)fps;

        } else if (e.type == EntityType::HIL) {
            // ── HIL auto-reconnect ──
            // Detect lost connection
            if (e.serial && !e.serial->isOpen()) {
                log(e.id, "hil", "Connection lost on %s", e.hil_port);
                { std::lock_guard<std::mutex> hg(g_hil_entities_lock); e.serial->close(); e.serial.reset(); }
                e.transport.usb_connected = false;
            }
            // Auto-reconnect: retry every 3 seconds if auto_connect is enabled.
            // Serial-only — the network transport is (re)built from the device
            // card's Network Connect button, not auto-enumerated here.
            if (!e.hil_network && !e.serial && e.hil_auto_connect
                && frame_time - e.hil_last_reconnect >= 3.0) {
                e.hil_last_reconnect = frame_time;

                // If no port configured, try to auto-detect first available
                if (e.hil_port[0] == '\0') {
                    auto ports = SerialPort::enumerate();
                    if (!ports.empty()) {
                        snprintf(e.hil_port, sizeof(e.hil_port), "%s", ports[0].port.c_str());
                        log(e.id, "hil", "Auto-detected port: %s", e.hil_port);
                    }
                }

                if (e.hil_port[0] != '\0') {
                    auto sp = std::make_shared<SerialPort>();
                    DEV_LOG("hil", "Opening serial port %s at %d baud", e.hil_port, e.hil_baud);
                    if (sp->open(e.hil_port, e.hil_baud)) {
                        sp->setCobsMode(true);
                        { std::lock_guard<std::mutex> hg(g_hil_entities_lock); e.serial = sp; }
                        e.transport.usb_connected = true;
                        snprintf(e.transport.usb_port, sizeof(e.transport.usb_port), "%s", e.hil_port);
                        e.hil_tel_seq = 0;
                        e.hil_handshake_ok = false;
                        e.cue_sync_valid = false;   // re-push cue settings after handshake
                        e.hil_handshake_pending = true;
                        e.hil_handshake_phase = HandshakePhase::WaitFingerprint;
                        e.hil_device_params.clear();
                        e.hil_handshake_start = frame_time;
                        e.hil_hs_attempts = 1;
                        e.hil_hs_last_send = frame_time;
                        snprintf(e.hil_handshake_msg, sizeof(e.hil_handshake_msg),
                                 "Requesting fingerprint...");
                        log(e.id, "hil", "Connected to %s — handshaking...", e.hil_port);
                        DEV_LOG("hil", "Connected to %s, sending FINGERPRINT? immediately", e.hil_port);
                        // Flush decoder state with COBS delimiters so the next
                        // command frame starts cleanly.
                        sp->write((const uint8_t*)"\0\0\0\0", 4);
                        sp->sendCommand("FINGERPRINT?");
                    } else {
                        DEV_WARN("hil", "Failed to open %s", e.hil_port);
                        log(e.id, "hil", "Auto-connect failed: %s (retrying...)", e.hil_port);
                    }
                }
            }

            // ── Drain serial line queue on main thread (thread-safe) ──
            if (e.serial && e.serial->isOpen()) {
                auto lines = e.serial->drainLines();
                for (const auto& line : lines) {
                    DEV_LOG("serial", "[E%d] RX: %s", e.id, line.c_str());
                    handleHilLine(e.id, line.c_str());
                }
            }

            pollHilHandshake(e);

            // ── HIL Pipeline: only active when ESP32 is connected ──
            // When offline, no work — no IK, no animation, no TX.
            if (e.serial && e.serial->isOpen()) {
                // Compute physical input for TX and history
                float physical[6];
                for (int i = 0; i < 6; i++) {
                    physical[i] = (scaled_pct[i] / 100.0f) * e.config.axis_scales.scale[i];
                    if (e.config.axis_scales.is_angle[i])
                        physical[i] *= (float)(M_PI / 180.0);
                }
                memcpy(e.state.input_physical, physical, sizeof(physical));

                // Drain command queue — one per frame, COBS framing handles interleaving
                if (!e.hil_cmd_queue.empty()) {
                    e.serial->sendCommand(e.hil_cmd_queue.front().c_str());
                    e.hil_cmd_queue.erase(e.hil_cmd_queue.begin());
                }

                // Prepare raw TX packet (only after handshake)
                if (e.hil_handshake_ok) {
                    float max_raw = txMaxRawForBitDepth(e.config.bit_depth);
                    float home = max_raw * 0.5f;
                    uint32_t raw[6];
                    for (int i = 0; i < 6; i++) {
                        float r = (scaled_pct[i] / 100.0f) * home + home;
                        if (r < 0.0f) r = 0.0f;
                        if (r > max_raw) r = max_raw;
                        raw[i] = (uint32_t)(r + 0.5f);
                    }
                    { uint32_t tmp = raw[0]; raw[0] = raw[1]; raw[1] = tmp; }
                    memcpy(e.hil_tx_raw, raw, sizeof(raw));

                    // RAW-HIL snapshot: pre-cueing input_pct in app axis order
                    // (surge=0, sway=1), NO swap — the ESP cues then swaps.
                    // Baked applies MCA/intensity/gain here; raw ships the input
                    // untouched so the device's single cue engine owns the feel.
                    memcpy(e.hil_tx_raw_f, e.state.input_pct, sizeof(e.hil_tx_raw_f));
                }

                // Cue auto-sync: any cue-param change (UI/API/preset) → device
                if (e.hil_handshake_ok) syncCueSettings(e);

                // Retry TELRATE if telemetry isn't flowing after handshake
                if (e.hil_handshake_ok && !e.hil_tel_active && e.hil_cmd_queue.empty()) {
                    double now_t = std::chrono::duration<double>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();
                    if (now_t - e.hil_tel_curr_time > 2.0) {
                        e.hil_tel_curr_time = now_t;
                        char cmd[32];
                        snprintf(cmd, sizeof(cmd), "TELRATE:%d", e.hil_tel_target_hz);
                        e.hil_cmd_queue.push_back(cmd);
                    }
                }

                // Telemetry: ESP32 owns output angles when active
                ESP32Telemetry tel = e.serial->getLatestTelemetry();
                e.hil_tel_active = (tel.seq != 0 && e.rate_tel_hz > 0.0f);
                if (tel.seq != e.hil_tel_seq) {
                    e.hil_tel_seq = tel.seq;

                    // NOTE: Spike rejection removed — COBS framing (fail=0) structurally
                    // prevents the stray-transport corruption this was guarding against.
                    // The old 15° threshold was rejecting valid high-intensity telemetry.

                    memcpy(e.state.output_angles, tel.angles, sizeof(tel.angles));

                    float max_util = 0.0f;
                    float range = e.config.platform.servo_max_rad - e.config.platform.servo_min_rad;
                    for (int i = 0; i < 6; i++) {
                        e.state.output_angles_deg[i] = tel.angles[i] * (180.0f / (float)M_PI);
                        e.state.output_steps[i] = e.state.output_angles_deg[i] * e.config.platform.steps_per_degree;
                        float util = fabsf(tel.angles[i]) / (range * 0.5f) * 100.0f;
                        if (util > 100.0f) util = 100.0f;
                        e.state.servo_util[i] = util;
                        if (util > max_util) max_util = util;
                    }
                    e.state.max_util = max_util;
                    e.state.ik_seq++;
                }

                e.rate_ik_hz = (float)fps;
                e.rate_tx_hz = (float)e.hil_tx_hz;
                e.rate_tel_hz = e.serial->telemetryRate();
            } else {
                // Offline — zero everything
                e.rate_ik_hz = 0.0f;
                e.rate_tx_hz = 0.0f;
                e.rate_tel_hz = 0.0f;
                e.hil_tel_active = false;
            }
        }

        // Record history
        e.pushHistory(frame_time);
    }

    // Auto-save: compare settings against last-saved snapshot each frame
    {
        static int    s_lograte = -1, s_max = -1, s_rec_rate = -1;
        static int    s_input_source = -1;
        static bool   s_autoscroll = false;
        static float  s_intensity[8] = {};  // up to 8 entities
        static float  s_gain[8][6] = {};
        static bool   s_invert[8][6] = {};
        static int    s_bit_depth[8] = {};
        static int    s_entity_count = 0;
        static char   s_hil_port[8][32] = {};
        static int    s_hil_baud[8] = {};
        static int    s_hil_tx_hz[8] = {};
        static bool   s_hil_auto[8] = {};
        static bool   s_hil_net[8] = {};
        static char   s_hil_host[8][64] = {};
        static int    s_hil_udp[8] = {};
        static bool   s_hil_raw[8] = {};
        static int    s_dyn_id = -1;
        static bool   s_inited = false;

        auto snapshot_matches = [&]() -> bool {
            if (s_lograte != console_log_rate) return false;
            if (s_max != console_max) return false;
            if (s_autoscroll != console_auto_scroll) return false;
            if (s_rec_rate != record_rate_hz) return false;
            if (s_input_source != (int)input_source) return false;
            if (s_dyn_id != selected_dynamics_id) return false;
            if (s_entity_count != (int)entities.size()) return false;
            for (int ei = 0; ei < (int)entities.size() && ei < 8; ei++) {
                if (s_intensity[ei] != entities[ei].config.intensity) return false;
                if (s_bit_depth[ei] != entities[ei].config.bit_depth) return false;
                for (int a = 0; a < 6; a++) {
                    if (s_gain[ei][a] != entities[ei].config.axis_gain[a]) return false;
                    if (s_invert[ei][a] != entities[ei].config.axis_invert[a]) return false;
                }
                if (entities[ei].type == EntityType::HIL) {
                    if (strcmp(s_hil_port[ei], entities[ei].hil_port) != 0) return false;
                    if (s_hil_baud[ei] != entities[ei].hil_baud) return false;
                    if (s_hil_tx_hz[ei] != entities[ei].hil_tx_hz) return false;
                    if (s_hil_auto[ei] != entities[ei].hil_auto_connect) return false;
                    if (s_hil_net[ei] != entities[ei].hil_network) return false;
                    if (strcmp(s_hil_host[ei], entities[ei].hil_host) != 0) return false;
                    if (s_hil_udp[ei] != entities[ei].hil_udp_port) return false;
                    if (s_hil_raw[ei] != entities[ei].hil_raw_mode) return false;
                }
            }
            return true;
        };

        auto take_snapshot = [&]() {
            s_lograte = console_log_rate;
            s_max = console_max;
            s_autoscroll = console_auto_scroll;
            s_rec_rate = record_rate_hz;
            s_input_source = (int)input_source;
            s_dyn_id = selected_dynamics_id;
            s_entity_count = (int)entities.size();
            for (int ei = 0; ei < (int)entities.size() && ei < 8; ei++) {
                s_intensity[ei] = entities[ei].config.intensity;
                s_bit_depth[ei] = entities[ei].config.bit_depth;
                for (int a = 0; a < 6; a++) {
                    s_gain[ei][a] = entities[ei].config.axis_gain[a];
                    s_invert[ei][a] = entities[ei].config.axis_invert[a];
                }
                if (entities[ei].type == EntityType::HIL) {
                    snprintf(s_hil_port[ei], sizeof(s_hil_port[ei]), "%s", entities[ei].hil_port);
                    s_hil_baud[ei] = entities[ei].hil_baud;
                    s_hil_tx_hz[ei] = entities[ei].hil_tx_hz;
                    s_hil_auto[ei] = entities[ei].hil_auto_connect;
                    s_hil_net[ei] = entities[ei].hil_network;
                    snprintf(s_hil_host[ei], sizeof(s_hil_host[ei]), "%s", entities[ei].hil_host);
                    s_hil_udp[ei] = entities[ei].hil_udp_port;
                    s_hil_raw[ei] = entities[ei].hil_raw_mode;
                }
            }
        };

        // Debounced: a change is written 0.75 s after the last change (a slider drag changes a value every frame;
        // it was written every frame), and at exit (flushSettings in main.cpp).
        if (!s_inited) { take_snapshot(); s_inited = true; }
        else if (!snapshot_matches()) {
            take_snapshot();
            settings_save_due = frame_time + 0.75;
        }
        if (settings_save_due > 0.0 && frame_time >= settings_save_due) flushSettings();
    }
}

void Entity::pushHistory(double t) {
    int idx = history_head;
    history_time[idx] = (float)t;
    for (int i = 0; i < 6; i++) {
        history_angles[i][idx] = state.output_angles_deg[i];
        history_input[i][idx] = state.input_physical[i];
    }
    history_head = (history_head + 1) % HISTORY_LEN;
    if (history_count < HISTORY_LEN) history_count++;
}
