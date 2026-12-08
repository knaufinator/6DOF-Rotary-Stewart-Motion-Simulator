/*
 * UI2 rounds 1-6 + APP48: the rig model of the engine API (engine_rig.h; docs/UI2_DESIGN.md sections 5, 12-17). EngineCore methods
 * live here so the M0 / M1 code in engine_core.cpp stays as it was apart from a few hook lines.
 *
 * APP48: no MOCK left on a build-47 board. Every board fact is read from the board through the link (BoardView below); the engine
 * keeps only PC-side facts (what the driver asked, why the rig stopped, undo, the plot ring) and its own four settings.
 *
 * Safety (docs/ENGINE_ARCHITECTURE.md section 6): the engine never homes, arms or moves by itself. It arms only on Start (follow),
 * on the continuation of the driver's Start (retry, re-arm after a settings change, Send settings again) and after a completed
 * homing while automatic follow is on (announced before it happens): a homing the driver started with "Home the rig" or the
 * board's own homing (auto-home on power-on / at boot, from the board's stored switches). The run then ramps in as soon as game
 * data arrives. Exceptions, where it waits for Start: bare arms (bench test), the homing after a motor driver alarm, automatic
 * follow off, and the state found after a restart of the engine, a lost port or a board fault.
 *
 * Words: the engine composes the sentences every client shows. "rig controller" = the board, "rig software" = this engine, "motor
 * driver alarm" = a drive alarm, motors are numbered 0..5 (owner rule). Board reason codes become plain words (engine_reasons.h).
 */
#include "engine_core.h"
#include "engine_rig.h"
#include "engine_reasons.h"
#include "ui2_return_cue.h"   // round 5: one definition of the return-to-the-middle time
#include "r14_config_json.h"  // motion presets: the session recipe's lane rules
#include "R14CueStage.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shlobj.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;

namespace eng {

namespace {
std::string pfree(cJSON* o) { char* t = cJSON_PrintUnformatted(o); std::string s = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(o); return s; }
Reply rok(cJSON* o) { Reply r; r.ok = true; r.result = o ? pfree(o) : "{}"; return r; }
Reply rerr(const char* code, const std::string& msg) { Reply r; r.ok = false; r.code = code; r.error = msg; return r; }
Reply refuse(const std::string& why, const std::string& fix) { return rerr("REFUSED", why + (fix.empty() ? "" : " " + fix)); }
// A refusal with its board code kept for Technical details (the words on top, the code after " [code: ...]").
Reply refuse_code(const std::string& code) { return rerr("REFUSED", reason_text(code) + " " + reason_todo(code) + " [code: " + code + "]"); }
bool jbool(cJSON* a, const char* k, bool def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsBool(v)) ? cJSON_IsTrue(v) : def; }
double jnum(cJSON* a, const char* k, double def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsNumber(v)) ? v->valuedouble : def; }
const char* jstr(cJSON* a, const char* k, const char* def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsString(v)) ? v->valuestring : def; }
const char* kLoadChoice = "Save \"platform mounted on the arms\" or \"arms bare (bench test)\"";
std::string motor(int i) { return "Motor " + std::to_string(i); }   // 0-based, as on the rig
std::string fieldv(const std::string& line, const char* k) { std::string v; r14wire::field(line, k, v); return v; }
int popcount6(int m) { int n = 0; for (int i = 0; i < 6; ++i) n += (m >> i) & 1; return n; }

// ── a minimal ZIP writer (stored, no compression): one file to send for support ──
uint32_t crc32(const std::string& d) {
    static uint32_t t[256]; static bool init = false;
    if (!init) { for (uint32_t i = 0; i < 256; ++i) { uint32_t c = i; for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; } init = true; }
    uint32_t c = 0xFFFFFFFFu; for (unsigned char ch : d) c = t[(c ^ ch) & 0xFF] ^ (c >> 8); return c ^ 0xFFFFFFFFu;
}
void put16(std::string& s, uint32_t v) { s.push_back(char(v & 0xFF)); s.push_back(char((v >> 8) & 0xFF)); }
void put32(std::string& s, uint32_t v) { put16(s, v & 0xFFFF); put16(s, v >> 16); }
bool write_zip(const fs::path& zip, const fs::path& root, int& files) {
    std::ofstream o(zip, std::ios::binary | std::ios::trunc); if (!o) return false;
    std::string central; uint32_t off = 0; files = 0; std::error_code ec;
    for (auto& e : fs::recursive_directory_iterator(root, ec)) {
        if (!e.is_regular_file()) continue;
        std::ifstream f(e.path(), std::ios::binary); std::stringstream ss; ss << f.rdbuf(); const std::string d = ss.str();
        std::string name = narrow(fs::relative(e.path(), root, ec).wstring()); std::replace(name.begin(), name.end(), '\\', '/');
        const uint32_t c = crc32(d), n = uint32_t(d.size());
        std::string h; put32(h, 0x04034b50); put16(h, 20); put16(h, 0x0800); put16(h, 0); put16(h, 0); put16(h, 0x21);
        put32(h, c); put32(h, n); put32(h, n); put16(h, uint32_t(name.size())); put16(h, 0); h += name;
        o.write(h.data(), h.size()); o.write(d.data(), d.size());
        std::string cd; put32(cd, 0x02014b50); put16(cd, 20); put16(cd, 20); put16(cd, 0x0800); put16(cd, 0); put16(cd, 0); put16(cd, 0x21);
        put32(cd, c); put32(cd, n); put32(cd, n); put16(cd, uint32_t(name.size())); put16(cd, 0); put16(cd, 0); put16(cd, 0); put16(cd, 0);
        put32(cd, 0); put32(cd, off); cd += name; central += cd;
        off += uint32_t(h.size() + d.size()); ++files;
    }
    std::string end; put32(end, 0x06054b50); put16(end, 0); put16(end, 0); put16(end, uint32_t(files)); put16(end, uint32_t(files));
    put32(end, uint32_t(central.size())); put32(end, off); put16(end, 0);
    o.write(central.data(), central.size()); o.write(end.data(), end.size());
    return bool(o);
}
}  // namespace

// ── the board as the link sees it (APP48: every fact read from the board) ──
struct BoardView {
    bool open = false, connected = false, lost = false, simulated = false, dry = false;
    int level = 0;                    // firmware build level from COM:BUILD?'s tokens (47 ... 41; 0 not known yet)
    bool full = false;                // level >= 47: everything the engine uses is there
    bool status_ok = false; int alarms = -1, alarm_mask = 0, alarm_axis = -1, field_good = -1; bool power_off = false;
    bool home_ok = false; int homed = 0; bool homed_all = false; std::string home_lost;
    bool homing_pc = false, homing_board = false; int seek_done = 0; std::string drop_state, home_step;
    bool ah_known = false, ah_power = false, ah_boot = false, ah_params = false; std::string rig_load; int gear_cf = -1;
    std::string ah_state, ah_trig, ah_action, ah_result;
    long long home_after_ms = -1; std::string silence_phase;
    std::string es_state, es_mode, es_label; bool paused = false, resuming = false, reref = false, es_stopping = false;
    bool es_fast_caps = false; std::string es_way, es_fr_phase;   // build 47c: the fast re-reference after a pause
    int gear = 0, gear_confirmed = 0; bool gear_known = false;
    std::string state, why, build_line, port;
    bool profile_caps = false, fixtick = false, playout = false;
};
static int level_of(const std::string& b) {
    if (b.empty()) return 0;
    auto has = [&](const char* t) { return b.find(t) != std::string::npos; };
    if (has(" estop_pause=1")) return 47;
    if (has(" silence=1")) return 46;
    if (has(" run_cap=0")) return 45;
    if (has(" fixtick=1")) return 44;
    if (has(" profile=1")) return 43;
    if (has(" hint=1")) return 42;
    const int h = r14wire::homing_tag_num(r14wire::build_homing_tag(b));
    return h >= 37 ? h : 37;
}
static BoardView view_of(const R14LinkStatus& s) {
    BoardView v;
    v.open = s.open; v.lost = s.port_lost; v.connected = s.open && !s.port_lost; v.simulated = s.simulated; v.dry = s.dry;
    v.state = s.state; v.why = s.why; v.build_line = s.build_line; v.port = s.port;
    v.level = level_of(s.build_line); v.full = v.level >= 47;
    v.profile_caps = s.profile_caps; v.fixtick = s.fixtick_caps; v.playout = s.playout_caps;
    v.status_ok = s.hall.ok;
    if (v.status_ok) {
        v.alarms = s.hall.alarms & 63; v.field_good = s.hall.field_good;
        v.power_off = v.alarms == 63;
        if (!v.power_off && v.alarms) { v.alarm_mask = v.alarms; for (int i = 0; i < 6; ++i) if ((v.alarms >> i) & 1) { v.alarm_axis = i; break; } }
    }
    v.home_ok = s.home_state.ok; v.homed = v.home_ok ? (s.home_state.homed & 63) : 0; v.homed_all = s.home_state.homed_all(); v.home_lost = s.home_state.lost;
    v.homing_pc = s.state == "HOMING";   // the link's own homing action (a settings read is a "home_op" too: not homing)
    v.home_step = s.home_step;
    if (!s.autohome_line.empty()) {
        v.ah_known = true;
        v.ah_power = fieldv(s.autohome_line, "on_power") == "1"; v.ah_boot = fieldv(s.autohome_line, "at_boot") == "1";
        v.ah_params = fieldv(s.autohome_line, "params") == "1"; v.rig_load = fieldv(s.autohome_line, "rig_load");
        const std::string g = fieldv(s.autohome_line, "gear_cf"); v.gear_cf = g.empty() ? -1 : atoi(g.c_str());
    }
    if (!s.autohomea_line.empty()) {
        v.ah_state = fieldv(s.autohomea_line, "state"); v.ah_trig = fieldv(s.autohomea_line, "trig");
        v.ah_action = fieldv(s.autohomea_line, "action"); v.ah_result = fieldv(s.autohomea_line, "result");
        // The real board keeps its last attempt's end state (DONE / FAIL) until the next trigger; only FIELD / ARMING / SEEK
        // are an attempt under way (the simulated board says SEEKING). Seen on the rig board 2026-12-05: FAIL result=SETTING_OFF
        // after a power-on read as "the rig is homing" for ever.
        v.homing_board = v.ah_state == "FIELD" || v.ah_state == "ARMING" || v.ah_state == "SEEK" || v.ah_state == "SEEKING";
    }
    if (v.homing_board || v.homing_pc) v.seek_done = s.seek6.ok ? (s.seek6.done & 63) : 0;
    v.drop_state = s.drop.ok ? s.drop.state : std::string();
    v.home_after_ms = s.home_after_ms; v.silence_phase = s.silence_phase;
    v.es_state = s.estop_state; v.es_mode = s.estop_mode; v.es_label = s.estop_label;
    const std::string& e = s.estop_state;
    v.paused = e == "HELD" || e == "DEBOUNCE" || e == "SETTLE" || e == "WAIT";
    v.resuming = e == "REARM" || e == "REOPEN";
    v.reref = e == "REREF" || e == "REREF_WALK" || e == "REREF_SEEK" || e == "FASTREF";
    v.es_fast_caps = s.estop_fast_caps; v.es_way = s.estop_way; v.es_fr_phase = s.estop_fr_phase;
    v.es_stopping = e == "END_WALK";
    v.gear = s.gear; v.gear_confirmed = s.gear_confirmed; v.gear_known = s.gear_known;
    return v;
}

// The arm travel a run may use (setting run_window_deg) in counts at the board's gear (COM:GEAR? ppd_milli), and the largest value
// allowed: the board's travel limit (COM:LIMIT? / COM:GEAR? live_max counts), the link's LIVE ceiling, at most 60 degrees.
struct RunWindow { bool known = false; long counts = 0, cap_counts = 0; double max_deg = kRunWindowDegMax; };
static RunWindow run_window(const R14LinkStatus& s, double deg) {
    RunWindow w;
    if (s.ppd_milli != 1388889 && s.ppd_milli != 694444) return w;
    const long board = s.limit_counts > 0 ? long(s.limit_counts) : s.live_max > 0 ? long(s.live_max) : 0;
    if (board <= 0) return w;
    w.known = true;
    w.cap_counts = std::min(board, kRunWindowMaxCounts);
    w.max_deg = std::min(kRunWindowDegMax, std::floor(double(w.cap_counts) * 1000.0 / double(s.ppd_milli) * 100.0) / 100.0);
    w.counts = std::min(w.cap_counts, long(std::lround(deg * double(s.ppd_milli) / 1000.0)));
    return w;
}

// ── RigModel ────────────────────────────────────────────────────────
void RigModel::load(const std::string& file) {
    m_file = file;
    std::ifstream f(fs::path(widen(file)), std::ios::binary);
    if (!f) return;
    std::stringstream ss; ss << f.rdbuf();
    cJSON* r = cJSON_Parse(ss.str().c_str());
    if (!r) return;
    std::lock_guard<std::mutex> g(lock);
    if (cJSON* s = cJSON_GetObjectItem(r, "settings")) {
        settings.auto_start = jbool(s, "auto_start", settings.auto_start);
        settings.auto_follow = jbool(s, "auto_follow", settings.auto_follow);
        settings.notify = jbool(s, "notify", settings.notify);
        settings.keep_awake = jbool(s, "keep_awake", settings.keep_awake);
    }
    if (cJSON* ml = cJSON_GetObjectItem(r, "motor_layout")) {
        int i = 0;
        MotorPos in[6]; for (int k = 0; k < 6; ++k) in[k] = motors[k];
        for (cJSON* m = ml->child; m && i < 6; m = m->next, ++i) { in[i].name = jstr(m, "name", motors[i].name.c_str()); in[i].angle_deg = (float)jnum(m, "angle_deg", motors[i].angle_deg); }
        for (auto& x : in) { if (x.name == "left, toward the back") x.name = "left"; if (x.name == "right, toward the back") x.name = "right"; }
        bool uniq = true; for (int a = 0; a < 6; ++a) for (int b = a + 1; b < 6; ++b) if (in[a].name == in[b].name) uniq = false;
        if (uniq) for (int k = 0; k < 6; ++k) motors[k] = in[k];
    }
    last_game = jstr(r, "last_game", "");
    offer = jstr(r, "autohome_offer", "");
    cJSON_Delete(r);
}

void RigModel::save() {
    if (m_file.empty()) return;
    cJSON* r = cJSON_CreateObject();
    {
        std::lock_guard<std::mutex> g(lock);
        cJSON_AddStringToObject(r, "format", "stewart-engine-rig");
        cJSON_AddNumberToObject(r, "version", 3);   // APP48: no board facts here any more (they live on the board)
        cJSON* s = cJSON_AddObjectToObject(r, "settings");
        cJSON_AddBoolToObject(s, "auto_start", settings.auto_start); cJSON_AddBoolToObject(s, "auto_follow", settings.auto_follow);
        cJSON_AddBoolToObject(s, "notify", settings.notify); cJSON_AddBoolToObject(s, "keep_awake", settings.keep_awake);
        cJSON_AddStringToObject(r, "last_game", last_game.c_str());
        cJSON_AddStringToObject(r, "autohome_offer", offer.c_str());
        cJSON* ml = cJSON_AddArrayToObject(r, "motor_layout");   // ONE table: correct names / angles here
        for (int i = 0; i < 6; ++i) { cJSON* m = cJSON_CreateObject(); cJSON_AddNumberToObject(m, "motor", i); cJSON_AddStringToObject(m, "name", motors[i].name.c_str());
                                      cJSON_AddNumberToObject(m, "angle_deg", motors[i].angle_deg); cJSON_AddItemToArray(ml, m); }
    }
    char* t = cJSON_Print(r); cJSON_Delete(r);
    const std::string tmp = m_file + ".tmp";
    { std::ofstream f(fs::path(widen(tmp)), std::ios::binary | std::ios::trunc); if (f) f << (t ? t : "{}"); }
    if (t) cJSON_free(t);
    MoveFileExW(widen(tmp).c_str(), widen(m_file).c_str(), MOVEFILE_REPLACE_EXISTING);
}

void RigModel::push(double t, const float v[6], const float c[6]) {
    std::lock_guard<std::mutex> g(m_plot_lock);
    PlotRow& r = m_ring[m_head % kRing];
    r.t = t; for (int i = 0; i < 6; ++i) { r.v[i] = v[i]; r.c[i] = c[i]; }
    ++m_head;
}
void RigModel::since(uint64_t& cursor, std::vector<PlotRow>& out, size_t max) const {
    out.clear();
    std::lock_guard<std::mutex> g(m_plot_lock);
    if (cursor > m_head) cursor = m_head;
    if (m_head - cursor > kRing) cursor = m_head - kRing;
    if (m_head - cursor > max) cursor = m_head - max;
    for (; cursor < m_head; ++cursor) out.push_back(m_ring[cursor % kRing]);
}
uint64_t RigModel::rowsTotal() const { std::lock_guard<std::mutex> g(m_plot_lock); return m_head; }
void RigModel::rate(double now, double window_s, double& hz, double& age, double* peak, double* peak_rig) const {
    std::lock_guard<std::mutex> g(m_plot_lock);
    hz = 0; age = 1e9; if (peak) *peak = 0; if (peak_rig) *peak_rig = 0;
    if (!m_head) return;
    age = now - m_ring[(m_head - 1) % kRing].t;
    size_t n = 0;
    for (uint64_t i = m_head; i > 0 && n < kRing; --i, ++n) {
        const PlotRow& r = m_ring[(i - 1) % kRing];
        if (now - r.t > window_s) break;
        if (peak) for (int k = 0; k < 6; ++k) *peak = std::max(*peak, double(std::fabs(r.v[k])));
        if (peak_rig) for (int k = 0; k < 6; ++k) *peak_rig = std::max(*peak_rig, double(std::fabs(r.c[k])));
    }
    hz = double(n) / window_s;
}

bool guard_reason_like(const std::string& r);
// ── the episodes (APP48): what the board's status transitions mean for the PC side. Caller holds R.lock. ──
// A drive alarm (one or more lines, not all six) starts an alarm episode; the rig waits for Start once after it is homed again
// A homing (the engine's or the board's own) that ends: its result code; homed with automatic follow on follows the game, ramping in
// when game data arrives (never bare arms, never after an alarm); the board's own homing (motor power on, boot) counts the same.
static bool observe(RigModel& R, const BoardView& b, const R14LinkStatus& s, EngineLog& log) {
    bool changed = false;
    if (b.alarm_mask && !R.alarm_episode) { R.alarm_episode = true; R.last_alarm_axis = b.alarm_axis; R.want_follow = false; changed = true; log.write("rig", "motor driver alarm on motor %d (alarm lines 0x%02x)", b.alarm_axis, b.alarm_mask); }
    const bool homing = b.homing_pc || b.homing_board;
    if (homing && !R.homing_seen) { R.homing_seen = true; if (b.homing_board && !b.homing_pc) R.home_by_pc = false; R.home_code.clear(); changed = true; }
    // A homing whose end was not taken yet (every look since it ended fell on a busy board read: home_op "busy"), and the board
    // restarted after it had homed all six (home lost = BOOT): that homing succeeded; the restart is said as a restart below.
    // Before, its "end" was taken after the reopen with nothing homed, and the newest home_op message (not a reason) won the card:
    // "The rig controller refused this" (a48_homing, about 1 run in 11).
    if (!homing && R.homing_seen && b.home_ok && b.homed == 0 && R.last_homed == 63 && b.home_lost == "BOOT") {
        R.homing_seen = false; R.home_code = "OK"; R.home_raw.clear(); changed = true;
        log.write("rig", "a homing end seen only after the rig controller restarted: the homing had homed all six (not a failed homing)");
    }
    if (!homing && R.homing_seen && s.home_op != "busy" && !R.test_home_busy) {
        R.homing_seen = false; changed = true;
        if (b.homed_all) {
            R.home_code = "OK"; R.home_raw.clear();
            if (R.alarm_episode) { R.alarm_episode = false; R.want_follow = false; R.stop_reason = "alarm"; }
            else if (b.rig_load == "unloaded") { R.want_follow = false; R.stop_reason = "bench"; }
            else if (R.settings.auto_follow) { R.want_follow = true; R.stop_reason.clear(); R.last_stop_source.clear(); R.last_arm_try = 0; }
            else R.stop_reason = "auto_off";
            log.write("rig", "homed (all six) by %s", R.home_by_pc ? "the rig software (Home the rig)" : "the rig controller itself");
        } else {
            std::string code, raw;
            if (R.home_by_pc) {
                raw = s.home_op_msg;
                code = (!s.guard_reason.empty() && s.home_op == "refused" && guard_reason_like(s.guard_reason)) ? s.guard_reason : reason_code_in(s.home_op_msg);
            } else {
                raw = s.autohome_end_line.empty() ? s.autohomea_line : s.autohome_end_line;
                code = fieldv(raw, "result");
            }
            if (code.empty()) code = "STATE";
            R.home_code = code; R.home_raw = raw;
            log.write("rig", "homing ended without all six homed: %s (%s)", code.c_str(), raw.c_str());
        }
        R.home_ask.clear();
    }
    // A board restart (reset, power dip, a crash) while this engine runs: it was homed, now it reports nothing homed with the
    // reason BOOT. Said as such on the card (before: "The rig has not been homed since the motor power came on", which is not
    // what happened when the motor power stayed on; seen on the rig 2026-12-06).
    if (b.home_ok && b.homed == 0 && R.last_homed == 63 && b.home_lost == "BOOT" && !R.board_restarted) {
        R.board_restarted = true; changed = true; log.write("rig", "the rig controller restarted: it was homed, now home lost = BOOT");
    }
    if (b.home_ok && b.homed_all && R.board_restarted) { R.board_restarted = false; changed = true; }
    if (b.home_ok && b.homed != R.last_homed) { R.last_homed = b.homed; changed = true; }
    if (changed) ++R.change;
    return changed;
}
bool guard_reason_like(const std::string& r) { return r14wire::guard_reason(r) || r == "RIG_LOAD_UNSET"; }

// ── EngineCore: hooks ───────────────────────────────────────────────
namespace {
std::mutex g_cue_lock;
r14::CueStage g_cue;
uint32_t g_cue_game = 0; uint64_t g_cue_rev = ~0ull; bool g_cue_ok = false;
struct CueTraceRow { uint32_t seq; int64_t t_us; float v[6]; float c[6]; };
std::vector<CueTraceRow> g_trace; std::string g_trace_profile;
}
void EngineCore::onStreamSample(const HostSample& h) {
    float c[6] = {0, 0, 0, 0, 0, 0};
    uint32_t game; { std::lock_guard<std::mutex> g(m_info_lock); game = m_active_game; }
    {
        std::lock_guard<std::mutex> g(g_cue_lock);
        const uint64_t rev = game ? m_profiles.rev(uint16_t(game)) : 0;
        if (game != g_cue_game || rev != g_cue_rev) {
            gp::GameProfile p; g_cue_ok = game && m_profiles.get(uint16_t(game), p);
            if (g_cue_ok) { float scale[6]; ui2::rig_scales(scale); g_cue.start(gp::cue_tune(p), scale, 100); g_trace.clear(); g_trace_profile = pfree(cJSON_Parse(gp::to_json(p).c_str())); }
            g_cue_game = game; g_cue_rev = rev;
        }
        if (g_cue_ok) {
            float pose[6];
            const int64_t t_us = int64_t(h.t_host_s * 1e6);
            if (g_cue.feed(uint32_t(h.s.seq), h.s.output, t_us, pose)) for (int i = 0; i < 6; ++i) c[i] = g_cue.out_pct[i];
            if (g_trace.size() < 40000) { CueTraceRow tr; tr.seq = uint32_t(h.s.seq); tr.t_us = t_us; for (int i = 0; i < 6; ++i) { tr.v[i] = h.s.output[i]; tr.c[i] = c[i]; } g_trace.push_back(tr); }
        }
    }
    m_rig.push(h.t_host_s, h.s.output, c);
}

void EngineCore::rigStart() {
    { float sc[6]; ui2::rig_scales(sc); }   // round 6: the axis scales once, here (never on the stream thread at a session start)
    m_rig.load(m_opt.paths.data_dir + "\\ui2_rig.json");
    { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.stop_reason = "restart"; }   // never moves by itself after a restart
    m_rig.save();
    // Motion presets: the lane rules of the preset in force (engine_settings.json "lane"; vmax 0: the session recipe's)
    const Settings& st = m_opt.settings;
    m_link.setLaneRates(st.lane_vmax, st.lane_w20, st.lane_w100);
    if (!st.motion_preset.empty() || st.lane_vmax)
        m_log.write("rig", "motion preset in force: %s (lane vmax %d w20 %d w100 %d%s)", st.motion_preset.empty() ? "(none)" : st.motion_preset.c_str(),
                    st.lane_vmax, st.lane_w20, st.lane_w100, st.motion_preset_bench ? "; bench only" : "");
}

// ── motion presets (engine_presets.h) ───────────────────────────────
LaneBounds EngineCore::sessionLaneBounds() const {
    LaneBounds b;
    fs::path sp(widen(m_opt.settings.session_file));
    if (sp.is_relative()) sp = fs::path(widen(m_opt.paths.exe_dir)) / sp;
    std::ifstream f(sp, std::ios::binary); if (!f) return b;
    std::stringstream ss; ss << f.rdbuf();
    cJSON* r = cJSON_Parse(ss.str().c_str()); if (!r) return b;
    cJSON* ro = cJSON_GetObjectItem(r, "r14_open");
    R14LinkConfig c; std::string err;
    if (cJSON_IsObject(ro) && r14_config_from_json(ro, c, err)) { b.ok = true; b.live = c.live; b.livecfg = c.livecfg; }
    cJSON_Delete(r);
    return b;
}
PresetSet EngineCore::loadPresets() const {
    return load_presets(narrow((fs::path(widen(m_opt.paths.exe_dir)) / L"config" / L"motion_presets.json").wstring()),
                        m_opt.paths.data_dir + "\\motion_presets.json", sessionLaneBounds());
}
// The bench-only preset rule at Start: "" allowed, else the refusal in words. Caller: no lock needed (settings + board view).
static std::string bench_preset_refusal(const Settings& st, const BoardView& b) {
    if (!st.motion_preset_bench || b.rig_load == "unloaded") return std::string();
    return "The motion preset in force (\"" + st.motion_preset + "\") is for bare arms on the bench only, and the rig setup is " +
           (b.rig_load == "loaded" ? std::string("\"platform mounted\"") : std::string("not \"arms bare (bench test)\"")) + ".";
}
// The game profile a preset goes to: {key}, else the active game's, else the last game's, else Assetto Corsa's (as rig_state).
bool EngineCore::presetProfile(cJSON* a, gp::GameProfile& p) const {
    const char* key = jstr(a, "key", nullptr);
    if (key && *key) return m_profiles.getByKey(key, p);
    uint32_t game; { std::lock_guard<std::mutex> g(m_info_lock); game = m_active_game; }
    if (game && m_profiles.get(uint16_t(game), p)) return true;
    std::string last = chosenGameKey();   // the driver's choice (the game of the next Start)
    if (last.empty()) { RigModel& R = const_cast<RigModel&>(m_rig); std::lock_guard<std::mutex> g(R.lock); last = R.last_game; }
    return m_profiles.getByKey(last.empty() ? std::string("assetto_corsa") : last, p);
}
// One preset for clients: its words, its values in the driver's units, the offline figures, and whether it can be chosen now.
static cJSON* presetJson(const MotionPreset& p, const R14LinkStatus& s, const BoardView& bv, bool moving) {
    const bool gear_known = s.ppd_milli == 1388889 || s.ppd_milli == 694444;
    const double ppd = gear_known ? double(s.ppd_milli) / 1000.0 : 1388.889;   // pulses per degree (gear 1 until read)
    const RunWindow w = run_window(s, p.run_window_deg);
    cJSON* x = cJSON_CreateObject();
    cJSON_AddStringToObject(x, "name", p.name.c_str()); cJSON_AddStringToObject(x, "title", p.title.c_str());
    cJSON_AddStringToObject(x, "description", p.description.c_str()); cJSON_AddStringToObject(x, "source", p.source.c_str());
    cJSON_AddBoolToObject(x, "bench_only", p.bench_only); cJSON_AddStringToObject(x, "bench_why", p.bench_why.c_str());
    cJSON_AddNumberToObject(x, "speed_cap_dps", std::round(double(p.vmax) / ppd * 10.0) / 10.0);
    cJSON_AddNumberToObject(x, "vmax", p.vmax); cJSON_AddNumberToObject(x, "w20", p.w20); cJSON_AddNumberToObject(x, "w100", p.w100);
    cJSON_AddNumberToObject(x, "pose_lp_mhz", p.pose_lp_mhz); cJSON_AddNumberToObject(x, "pose_filter_hz", p.pose_lp_mhz / 1000.0);
    cJSON_AddNumberToObject(x, "run_window_deg", p.run_window_deg);
    cJSON_AddNumberToObject(x, "gain_milli", p.gain_milli); cJSON_AddNumberToObject(x, "strength_pct", p.gain_milli / 10.0);
    if (p.peak_dps >= 0 || p.peak_g >= 0 || p.travel_used_pct >= 0) {
        cJSON* of = cJSON_AddObjectToObject(x, "offline");
        if (p.peak_dps >= 0) cJSON_AddNumberToObject(of, "peak_dps", p.peak_dps);
        if (p.peak_g >= 0) cJSON_AddNumberToObject(of, "peak_g", p.peak_g);
        if (p.travel_used_pct >= 0) cJSON_AddNumberToObject(of, "travel_used_pct", p.travel_used_pct);
        cJSON_AddStringToObject(of, "note", p.offline_note.empty() ? "simulated board, recorded 206 s lap (Elise, Magione), no layering" : p.offline_note.c_str());
    } else cJSON_AddNullToObject(x, "offline");
    std::string why;
    if (moving) why = "The rig is following the game: press STOP first.";
    else if (p.bench_only && bv.rig_load != "unloaded") why = "Bench only: needs the rig setup \"arms bare (bench test)\".";
    else if (w.known && p.run_window_deg > w.max_deg) { char b[120]; snprintf(b, sizeof(b), "Its arm travel (%g deg) is over the rig controller's limit (%g deg).", p.run_window_deg, w.max_deg); why = b; }
    cJSON_AddBoolToObject(x, "allowed_now", why.empty()); cJSON_AddStringToObject(x, "why_not", why.c_str());
    return x;
}

void EngineCore::rigNoteStop(const char* source) {
    std::lock_guard<std::mutex> g(m_rig.lock);
    m_rig.want_follow = false;
    m_rig.last_stop_source = source ? source : "";
    const std::string s = m_rig.last_stop_source;
    if (s.rfind("api:", 0) == 0 || s.rfind("tray", 0) == 0) { m_rig.stop_reason = "you"; m_rig.stop_t = qpc_seconds(); }
    else if (s.find("fault") != std::string::npos) m_rig.stop_reason = "fault";
    ++m_rig.change;
}

// APP48: arm on the board the engine keeps open (no new open: the board keeps its homed state). The game's plugin is the active
// one, else the session's (AC). The profile handshake runs inside the link's arm on a profile=1 board.
Reply EngineCore::rigArm() {
    std::string err;
    {   // motion presets: a bench-only preset in force never arms unless the board's rig setup is "arms bare (bench test)"
        const std::string why = bench_preset_refusal(m_opt.settings, view_of(m_link.status()));
        if (!why.empty()) {
            Reply x = rerr("REFUSED", why + " Choose a preset made for the mounted platform on the Feel page, then press Start. [code: BENCH_PRESET_ON_LOADED_RIG]");
            std::lock_guard<std::mutex> g(m_rig.lock); m_rig.follow_error = x.error; m_rig.last_arm_try = qpc_seconds(); m_rig.want_follow = false; ++m_rig.change;
            m_log.write("rig", "arm refused: bench-only motion preset %s on rig setup %s", m_opt.settings.motion_preset.c_str(), view_of(m_link.status()).rig_load.c_str());
            return x;
        }
    }
    if (m_plugins.activeIndex() < 0) {
        // Game plugin packages: the default game (the session recipe's "game", engine_games.cpp); an older recipe without one
        // names its plugin and rate.
        int idx = -1; std::string why;
        const std::string dg = defaultGameKey();   // the driver's choice (tray / chooser), else the session recipe's game
        if (!dg.empty()) { if (!activateGame(dg, err, &idx)) why = err; }
        else {
            fs::path sp(widen(m_opt.settings.session_file));
            if (sp.is_relative()) sp = fs::path(widen(m_opt.paths.exe_dir)) / sp;
            std::string plug; float rate = 100;
            { std::ifstream f(sp, std::ios::binary); std::stringstream ss; ss << f.rdbuf(); cJSON* r = cJSON_Parse(ss.str().c_str());
              if (r) { plug = jstr(r, "plugin", ""); rate = (float)jnum(r, "plugin_rate", 100); cJSON_Delete(r); } }
            if (plug.empty()) why = "no game is installed";
            else {
                for (int i = 0; i < m_plugins.pluginCount(); i++) { const char* pn = m_plugins.pluginName(i); if (pn && strstr(pn, plug.c_str())) { idx = i; break; } }
                if (idx < 0) why = plug + " not found";
                else if (!activatePlugin(idx, rate, err)) why = err;
            }
        }
        if (!why.empty()) { Reply x = rerr("REFUSED", "the game's plugin could not be started: " + why); std::lock_guard<std::mutex> g(m_rig.lock); m_rig.follow_error = x.error; m_rig.last_arm_try = qpc_seconds(); ++m_rig.change; return x; }
    }
    {   // the link out of FAULT first (one open for the engine's life); the board refuses whatever it cannot do
        const R14LinkStatus s0 = m_link.status();
        if (s0.open && s0.state == "FAULT" && !s0.port_lost) { m_link.faultClear(err); for (int i = 0; i < 100 && m_link.status().state == "FAULT"; ++i) Sleep(10); }
    }
    { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.arming = true; }
    m_motion.store(true); m_link.setGate(true); tickWake();
    setThrottling(true);
    const uint32_t ag = m_plugins.activeGame();
    if (ag) { syncPluginTiming(ag); m_link.setProfile(profileArm(uint16_t(ag))); }
    for (int i = 0; i < 300 && m_link.status().home_op == "busy"; ++i) Sleep(10);   // a board read in hand ends first (else ARM_REFUSED_HOMING_BUSY)
    {   // the arm travel of this run (setting run_window_deg) at the board's gear; not known yet: the session recipe's values
        const R14LinkStatus s1 = m_link.status();
        const RunWindow w = run_window(s1, m_opt.settings.run_window_deg);
        m_link.setRunWindow(w.known ? int32_t(w.counts) : 0);
        m_log.write("rig", "run window: %.2f deg -> %ld counts (gear scale %lld, board limit %lld counts, cap %ld)%s", m_opt.settings.run_window_deg, w.counts,
                    (long long)s1.ppd_milli, (long long)s1.limit_counts, w.cap_counts, w.known ? "" : ": the board's scale not read yet, the session recipe's values");
    }
    Reply r;
    if (!m_link.arm(err)) { r = rerr("REFUSED", err); m_motion.store(false); m_link.setGate(false); housekeeping(); }
    else { r = rok(nullptr); m_log.write("rig", "armed on the open board (%s)", m_link.status().port.c_str()); }
    { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.arming = false; }
    gp::GameProfile p; const bool hp = ag && m_profiles.get(uint16_t(ag), p);
    std::lock_guard<std::mutex> g(m_rig.lock);
    m_rig.last_arm_try = qpc_seconds();
    if (r.ok) { m_rig.follow_error.clear(); m_rig.samples_at_arm = m_link.status().samples_in; m_rig.stop_reason.clear(); m_rig.arm_ok_t = m_rig.last_arm_try; m_rig.board_lost = false; if (hp) m_rig.last_game = p.key; }
    else m_rig.follow_error = r.error;
    ++m_rig.change;
    return r;
}

void EngineCore::rigHousekeeping() {
    boardWatch();   // APP48: port loss, reopen for status, the board's settings read back
    const double now = qpc_seconds();
    const R14LinkStatus s = m_link.status();
    const BoardView b = view_of(s);
    bool arm = false, problem = false, clear = false; std::string phase_now;
    {
        std::lock_guard<std::mutex> g(m_rig.lock);
        observe(m_rig, b, s, m_log);
        // APP48: one open for the engine's life: a run's FAULT is noted (its reason stays in the board's "home lost" and the log) and
        // the link is made ready again for the next deliberate act; the board itself decides what it still allows (NEEDS_HOME ...).
        if (s.open && !s.port_lost && s.state == "FAULT") {
            clear = true;
            const bool own = s.why.find("ESTOP_SENT") != std::string::npos || s.why.find("GATE_CLOSED") != std::string::npos;
            if (!own && m_rig.stop_reason != "alarm") m_rig.stop_reason = b.alarm_mask ? "alarm" : "fault";
            if (!own) { m_rig.fault_why = s.why; m_rig.fault_line = s.refused; }
            m_rig.want_follow = false; ++m_rig.change;
            m_log.write("rig", "the run ended with a fault (%s): link ready again, nothing armed", s.why.c_str());
        }
        // A run the rig controller ended by itself (CUE_CLIP, LIVE_DIVERGENCE, ...: the board names a stop from this PC
        // CONSOLE_STOP). Seen once per run, here, before the arm decision below. One end: armed again as before (the board eased
        // back to the middle and kept its reference); two within a minute: no blind re-arming, the driver decides (Start).
        if (s.state == "ENDED" && s.runs != m_rig.run_end_seen) {
            m_rig.run_end_seen = s.runs;
            const std::string& be = s.board_end;
            if (!be.empty() && be != "CONSOLE_STOP" && be != "PATTERN_DONE") {
                auto& v = m_rig.board_end_t;
                v.erase(std::remove_if(v.begin(), v.end(), [&](double x) { return now - x > RigModel::kRunEndWindowS; }), v.end());
                v.push_back(now);
                m_rig.run_end_code = be; m_rig.run_end_raw = s.last_end6.empty() ? s.last_end : s.last_end6; m_rig.run_end_t = now;
                const bool give_up = int(v.size()) >= RigModel::kRunEndsMax && m_rig.want_follow;
                m_log.write("rig", "the rig controller ended the run itself: %s (%d in the last %.0f s)%s | %s", be.c_str(), int(v.size()), RigModel::kRunEndWindowS,
                            give_up ? "; no more automatic starts until Start" : m_rig.want_follow ? "; starting again" : "", m_rig.run_end_raw.c_str());
                if (give_up) { m_rig.want_follow = false; m_rig.stop_reason = "run_ended"; m_rig.stop_t = now; }
                ++m_rig.change;
            }
        }
        if (b.open && !b.simulated && b.rig_load.size()) m_link.setRigLoad(r14wire::rig_load_of(b.rig_load), 3000);
        if (b.simulated && b.rig_load.size()) m_link.setRigLoad(r14wire::rig_load_of(b.rig_load), 3000);
        const TrayState t = tray_state_of(s);
        const bool moving = (t == TrayState::Streaming || t == TrayState::Holding);
        const bool ready_board = b.connected && b.full && (b.dry || (b.homed_all && !b.power_off && !b.alarm_mask && b.rig_load.size() && !b.homing_board && !b.homing_pc));
        const bool can = m_rig.want_follow && ready_board && !(s.profile_state == "MISMATCH" || s.profile_state == "REFUSED");
        if (can && !moving && now - m_rig.last_arm_try > (m_rig.applying_until > now ? 0.5 : 3.0)) arm = true;
        problem = !b.connected || b.alarm_mask || (s.state == "FAULT" && s.why.find("ESTOP_SENT") == std::string::npos && s.why.find("GATE_CLOSED") == std::string::npos) || s.profile_state == "MISMATCH";
        phase_now = !b.connected ? "no_board" : b.alarm_mask ? "alarm" : s.profile_state == "MISMATCH" ? "refused" : "fault";
        // keep the PC awake while a run is in hand; the core thread holds the request (ES_CONTINUOUS is per thread)
        static bool awake = false;
        const bool want_awake = m_rig.settings.keep_awake && moving;
        if (want_awake != awake) { awake = want_awake; SetThreadExecutionState(awake ? (ES_CONTINUOUS | ES_SYSTEM_REQUIRED) : ES_CONTINUOUS); }
        // a notification when a problem starts, once per problem
        if (problem && m_rig.settings.notify && (!m_rig.notified || m_rig.notified_phase != phase_now)) {
            m_rig.notified = true; m_rig.notified_phase = phase_now;
            std::lock_guard<std::mutex> gi(m_info_lock);
            m_notify_text = phase_now == "no_board" ? "The rig controller is not connected." : phase_now == "alarm" ? "Motor driver alarm: the rig stopped." :
                            phase_now == "refused" ? "The rig controller refused the game's settings." : "The rig controller stopped with a fault.";
        } else if (!problem) m_rig.notified = false;
    }
    { bool pending; { std::lock_guard<std::mutex> gi(m_info_lock); pending = !m_notify_text.empty(); } if (pending && m_on_state) m_on_state(trayState()); }
    if (clear) { std::string e; m_link.faultClear(e); }
    if (arm) {
        Reply r = rigArm();
        m_log.write("rig", "follow arm: %s", r.ok ? "armed" : r.error.c_str());
    }
    // APP48: the file is written only when something changed (before: every second on the core thread, ahead of queued verbs)
    static uint64_t saved_change = 0;
    uint64_t ch; { std::lock_guard<std::mutex> g(m_rig.lock); ch = m_rig.change; }
    if (ch != saved_change) { saved_change = ch; m_rig.save(); }
}

// ── round 4 + APP48: the ONE rule for "will it move by itself?" ─────
// Every banner, card, hint, toast and Rig-page line that says what happens next shows one of these sentences (rig_state.next);
// docs/UI2_DESIGN.md sections 14.1 and 17.2 have the table. Caller holds R.lock.
struct NextUp { std::string after_home, power_on, summary, exceptions; bool home_then_follow = false; };
static NextUp next_up(const RigModel& R, const BoardView& b, bool mismatch = false) {
    NextUp n;
    const bool alarm = b.alarm_mask || R.alarm_episode;
    if (b.rig_load == "unloaded") n.after_home = "After homing it waits for Start: with bare arms it never follows the game by itself.";
    else if (alarm) n.after_home = "After homing it waits for Start: after a motor alarm it always waits for you once.";
    else if (!R.settings.auto_follow) n.after_home = "After homing it waits for Start: automatic follow is off.";
    else { n.after_home = "After homing (yours or the rig controller's own) it eases in to the game by itself (automatic follow is on)."; n.home_then_follow = true; }
    if (b.rig_load.empty() || b.rig_load == "unset") n.power_on = "When the motor power comes on, nothing moves until the rig setup is chosen.";
    else if (b.ah_power) n.power_on = std::string("When the motor power comes on, the rig controller homes by itself (\"Home by itself when I switch the motor power on\" is on), then ") +
                                      (n.home_then_follow ? "eases in to the game by itself." : "waits for Start.");
    else n.power_on = "When the motor power comes on, it waits for you to press \"Home the rig\" (homing by itself is off on the rig controller).";
    std::string hp, fp, sl;
    if (!b.ah_known) hp = "homing by itself: not read from the rig controller yet";
    else if (!b.ah_power) hp = "does not home by itself (you press \"Home the rig\")";
    else if (b.alarm_mask) hp = "homes by itself once you switch the motor power off and on";
    else hp = "the rig controller homes by itself when the motor power comes on";
    if (b.rig_load == "unloaded") fp = "never follows the game by itself with bare arms (bench test)";
    else if (alarm) fp = "after this alarm it waits for Start once";
    else if (mismatch) fp = "follows again once the rig controller accepts the settings (Send settings again)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "alarm") fp = "waits for Start now (once, after the motor alarm)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "refused") fp = "waits for Start now (the settings were refused)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "fault") fp = "waits for Start now (the rig controller stopped with a fault)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "you") fp = "waits for Start now (you stopped it)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "restart") fp = "waits for Start now (the rig software restarted)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "board_home") fp = "waits for Start now (the rig controller homed by itself)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "lost") fp = "waits for Start now (the connection was lost)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "axis_test") fp = "waits for Start now (the motion test finished)";
    else if (b.homed_all && !R.want_follow && R.stop_reason == "run_ended") fp = "waits for Start now (the rig controller ended the run twice within a minute)";
    else if (b.homed_all && !R.want_follow) fp = R.settings.auto_follow ? "waits for Start now" : "waits for Start now (automatic follow is off)";
    else if (!R.settings.auto_follow) fp = "waits for Start after homing";
    else fp = "follows the game after homing";
    if (b.home_after_ms == 0) sl = "holds still while the game sends nothing (no walk back to the middle)";
    else if (b.home_after_ms > 0) { char x[64]; snprintf(x, sizeof(x), "back to the middle after %g s without game data", double(b.home_after_ms) / 1000.0); sl = x; }
    else sl = "back to the middle after the rig controller's silence time without game data";
    n.summary = "Automatic: " + hp + "; " + fp + "; " + sl + ".";
    n.exceptions = "It always waits for Start with bare arms (bench test), after a motor alarm, after a restart of the rig software and after a lost connection.";
    return n;
}
// Round 5: what changed between two versions of a game's settings, in the app's words ("Bumps smoothing Off -> Medium").
static const char* kAxShort[6] = {"Accel/brake", "Cornering", "Bumps", "Lean", "Nose", "Turning"};
static std::string smooth_name(int lp) { return lp <= 0 ? "Off" : lp == 12000 ? "Light" : lp == 6000 ? "Medium" : lp == 3000 ? "Strong" : "custom"; }
static std::string ret_words(const gp::GameProfile& p, int axis) {
    const double s = ui2::cue_return_s(p, axis);
    if (s <= 0) return "never";
    char b[32]; snprintf(b, sizeof(b), "%.1f s", s); return b;
}
struct ProfChange { std::string name, from, to; };
static std::vector<ProfChange> profile_changes(const gp::GameProfile& a, const gp::GameProfile& b) {
    std::vector<ProfChange> v;
    auto pct = [](int milli) { return std::to_string((int)std::lround(milli / 10.0)) + " %"; };
    auto tl = [](int t) { return t ? std::to_string(t) : std::string("off"); };
    if (a.gain_milli != b.gain_milli) v.push_back({"Motion strength", pct(a.gain_milli), pct(b.gain_milli)});
    if (a.tilt_level != b.tilt_level) v.push_back({"Seat tilt", tl(a.tilt_level), tl(b.tilt_level)});
    {   // the seat tilt's own settings (profile_set tilt_*)
        auto dps = [](int m) { char x[32]; snprintf(x, sizeof(x), "%g deg/s", m / 1000.0); return std::string(x); };
        auto hz = [](int m) { char x[32]; snprintf(x, sizeof(x), "%g Hz", m / 1000.0); return std::string(x); };
        auto sh = [](int k) { return std::to_string(k) + " milli"; };
        if (a.tilt_rate_mdps != b.tilt_rate_mdps) v.push_back({"Tilt speed", dps(a.tilt_rate_mdps), dps(b.tilt_rate_mdps)});
        if (a.tilt_k_surge != b.tilt_k_surge) v.push_back({"Tilt share of braking", sh(a.tilt_k_surge), sh(b.tilt_k_surge)});
        if (a.tilt_k_sway != b.tilt_k_sway) v.push_back({"Tilt share of corners", sh(a.tilt_k_sway), sh(b.tilt_k_sway)});
        if (a.tilt_lp_mhz != b.tilt_lp_mhz) v.push_back({"Tilt: what counts as sustained", hz(a.tilt_lp_mhz), hz(b.tilt_lp_mhz)});
    }
    const r14::CueWash wa = gp::wash_in_force(a), wb = gp::wash_in_force(b);
    for (int i = 0; i < 6; ++i) {
        if (a.cueax_gain[i] != b.cueax_gain[i]) v.push_back({std::string(kAxShort[i]) + " strength", pct(a.cueax_gain[i]), pct(b.cueax_gain[i])});
        if (a.cueax_lp[i] != b.cueax_lp[i]) v.push_back({std::string(kAxShort[i]) + " smoothing", smooth_name(a.cueax_lp[i]), smooth_name(b.cueax_lp[i])});
        if (wa.hp_mhz[i] != wb.hp_mhz[i] || wa.hp_q_milli[i] != wb.hp_q_milli[i])
            v.push_back({std::string(kAxShort[i]) + " return to the middle", ret_words(a, i), ret_words(b, i)});
    }
    if (a.cue_mode != b.cue_mode || a.tick_hz != b.tick_hz || a.playout != b.playout)   // APP48: the per-profile timing mode
        v.push_back({"How the rig controller steps the motion", a.cue_mode ? ("fixed " + std::to_string(a.tick_hz) + "/s" + (a.playout ? " play-out" : "")) : std::string("per game frame"),
                     b.cue_mode ? ("fixed " + std::to_string(b.tick_hz) + "/s" + (b.playout ? " play-out" : "")) : std::string("per game frame")});
    for (const auto& kv : b.plugin_params) {   // APP48: plugin parameters (iRacing rate / gravity)
        auto it = a.plugin_params.find(kv.first);
        if ((kv.first == "rate_mode" || kv.first == "grav_mode") && (it == a.plugin_params.end() || it->second != kv.second))
            v.push_back({kv.first == "rate_mode" ? "Game data rate" : "Gravity handling", it == a.plugin_params.end() ? "-" : std::to_string((int)it->second), std::to_string((int)kv.second)});
    }
    if (a.verified != b.verified) v.push_back({"\"Tested\" label", a.verified ? "tested" : "not tested", b.verified ? "tested" : "not tested"});
    const bool other = a.preset != b.preset || a.lim_mpct != b.lim_mpct || a.in_lp_mhz != b.in_lp_mhz || memcmp(a.tune, b.tune, sizeof(a.tune)) != 0 ||
                       memcmp(wa.lp_mhz, wb.lp_mhz, sizeof(wa.lp_mhz)) != 0 || memcmp(wa.gain_milli, wb.gain_milli, sizeof(wa.gain_milli)) != 0 ||
                       memcmp(wa.tilt, wb.tilt, sizeof(wa.tilt)) != 0 || a.tilt_levels != b.tilt_levels;
    if (other) v.push_back({"other motion settings", "", ""});
    return v;
}
static std::string profile_summary(const std::string& json) {
    cJSON* r = cJSON_Parse(json.c_str()); cJSON* c = r ? cJSON_GetObjectItem(r, "cue") : nullptr;
    const int g = (int)std::lround(jnum(c, "gain_milli", 0) / 10.0), t = (int)jnum(c ? cJSON_GetObjectItem(c, "tilt") : nullptr, "level", 0);
    if (r) cJSON_Delete(r);
    return "strength " + std::to_string(g) + " %, seat tilt " + (t ? std::to_string(t) : std::string("off"));
}
// The start guard's refusals that ask the driver to look at the arms (above or below home): the card offers the two confirmations.
static bool ask_arms(const std::string& c) {
    return c == "CLOSED_NO_HINT" || c == "CLOSED_HINT_STALE" || c == "CLOSED_HINT_GEAR" || c == "HINT_LEFT_MAGNET" || c == "ABOVE_NEEDS_CONFIRM";
}
static const char* level_words(int level) {
    switch (level) { case 47: return "build 47"; case 46: return "build 46"; case 45: return "build 45"; case 44: return "build 44"; case 43: return "build 43";
                     case 42: return "build 42"; case 41: return "build 41"; default: return "an older build"; }
}

// ── the motion test (docs/AXIS_TEST.md; the plan and the run thread: engine_axistest.cpp) ──
// "" when the test may start now; else why not (words) and what to do. Caller holds R.lock. Only from a stopped, homed rig: never
// while following or about to (Start in hand), homing, paused, with an alarm, the motor power off, or a run of the board's own.
static std::string axis_test_why_not(const R14LinkStatus& s, const BoardView& b, const RigModel& R, const Settings& st, bool motion, std::string& fix) {
    const TrayState t = tray_state_of(s);
    const bool moving = t == TrayState::Streaming || t == TrayState::Holding;
    auto no = [&](const std::string& w, const std::string& f) { fix = f; return w; };
    fix.clear();
    if (!b.connected) return no("The rig controller is not connected.", "Check its USB cable and power.");
    if (!b.full || !b.profile_caps) return no(reason_text("FIRMWARE_TOO_OLD"), reason_todo("FIRMWARE_TOO_OLD"));
    if (b.dry) return no("The rig controller runs in dry test mode (no motors), so there is no motion to test.", "");
    if (b.power_off) return no("The motor power is off.", "Switch on the motor power supply, then home the rig.");
    if (b.alarm_mask) return no(motor(b.alarm_axis) + " reports a motor driver alarm.", "Switch the motor power off and back on, then home the rig.");
    if (b.rig_load != "loaded" && b.rig_load != "unloaded") return no(reason_text("RIG_LOAD_UNSET"), reason_todo("RIG_LOAD_UNSET"));
    if (b.homing_pc || b.homing_board) return no("The rig is homing.", "Wait for it to finish.");
    if (!b.homed_all) return no("The rig is not homed.", "Press \"Home the rig\" first: the test starts from the homed middle.");
    if (b.gear_known && b.gear_confirmed == 0) return no(reason_text("GEAR_NEVER_CONFIRMED"), reason_todo("GEAR_NEVER_CONFIRMED"));
    if (moving || motion || R.arming) return no("The rig is following the game.", "Press STOP first: the test starts only from a stopped, homed rig.");
    if (R.want_follow) return no("The rig is about to follow the game (Start is in hand).", "Press STOP first.");
    if (b.paused || b.resuming || b.reref || b.es_stopping || (!b.es_state.empty() && b.es_state != "NONE"))
        return no("The Pause (E-stop) button is in use.", "Release it and wait until the rig is ready.");
    if (s.board_state == 11) return no("An earlier run is still on the rig controller.", "Press STOP to end it.");
    if (s.state != "READY" && s.state != "ENDED" && s.state != "FAULT") return no("The rig controller is busy (" + s.state + ").", "Try again in a moment.");
    const std::string bw = bench_preset_refusal(st, b);
    if (!bw.empty()) return no(bw, "Feel page: choose a motion preset made for the mounted platform.");
    return std::string();
}

// The limits in force for the test: the board's gear, the travel window of game runs (run_window_deg at the board's gear, at most its
// travel limit), the speed cap of game runs (the motion preset's lane vmax, else the session recipe's) and the board's ease-in.
// Callers hold m_axt_lock (the recipe's vmax is cached in two members).
bool EngineCore::axisTestLimits(const R14LinkStatus& s, axt::Limits& l, std::string& why) const {
    const bool gk = s.ppd_milli == 1388889 || s.ppd_milli == 694444;
    const RunWindow w = run_window(s, m_opt.settings.run_window_deg);
    if (!gk || !w.known) { why = "The rig controller's gear and travel limit have not been read yet."; return false; }
    l.gear = s.ppd_milli == 694444 ? 2 : 1;
    l.window_counts = w.counts;
    int32_t vmax = m_opt.settings.lane_vmax;
    if (vmax <= 0) {
        const double now = qpc_seconds();
        if (now - m_lane_vmax_t > 5.0) { const LaneBounds b = sessionLaneBounds(); m_lane_vmax_recipe = b.ok ? b.live.vmax : 0; m_lane_vmax_t = now; }
        vmax = m_lane_vmax_recipe;
    }
    if (vmax <= 0) { why = "The speed cap of game runs is not known (the session recipe could not be read)."; return false; }
    l.cap_dps = double(vmax) / (double(s.ppd_milli) / 1000.0);
    l.in_ms = axisTestProfile().tune[10];
    return true;
}

// axis_test_start {confirm_clear: true, axes?: [heave roll pitch yaw surge sway], amplitude_pct?, slow_dps?, fast_dps? (this test only)}
Reply EngineCore::axisTestStart(cJSON* a) {
    if (!jbool(a, "confirm_clear", false))
        return rerr("REFUSED", "First confirm that nobody is in the seat and the area around the rig is clear. Tick the confirmation, then start the test. [code: AXIS_TEST_NOT_CONFIRMED]");
    axt::Want w = axisTestWant();
    if (cJSON* ax = a ? cJSON_GetObjectItem(a, "axes") : nullptr) {
        if (!cJSON_IsArray(ax)) return rerr("BAD_ARGS", "axes: an array of heave, roll, pitch, yaw, surge, sway");
        for (cJSON* x = ax->child; x; x = x->next) {
            const std::string k = cJSON_IsString(x) ? x->valuestring : "";
            if (k != "heave" && k != "roll" && k != "pitch" && k != "yaw" && k != "surge" && k != "sway") return rerr("BAD_ARGS", "axes: heave, roll, pitch, yaw, surge, sway (\"" + k + "\" is none of them)");
            w.axes.push_back(k);
        }
        if (w.axes.empty()) return rerr("BAD_ARGS", "axes: at least one");
    }
    if (cJSON* v = a ? cJSON_GetObjectItem(a, "amplitude_pct") : nullptr) {
        if (!cJSON_IsNumber(v) || !(v->valuedouble >= kAxisTestAmplitudeMin && v->valuedouble <= kAxisTestAmplitudeMax)) return rerr("BAD_ARGS", "amplitude_pct: 10..100");
        w.amplitude_pct = int(v->valuedouble);
    }
    for (const char* k : {"slow_dps", "fast_dps"}) if (cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr) {
        if (!cJSON_IsNumber(v) || !(v->valuedouble >= kAxisTestDpsMin && v->valuedouble <= kAxisTestDpsMax)) return rerr("BAD_ARGS", std::string(k) + ": 1..120 degrees per second");
        (!strcmp(k, "slow_dps") ? w.slow_dps : w.fast_dps) = v->valuedouble;
    }
    const R14LinkStatus s0 = m_link.status();
    const BoardView b = view_of(s0);
    std::string why, fix;
    { std::lock_guard<std::mutex> g(m_rig.lock); why = axis_test_why_not(s0, b, m_rig, m_opt.settings, m_motion.load(), fix); }
    if (why.empty() && m_axt_on.load()) why = "The motion test is already running.";
    if (!why.empty()) return refuse(why, fix);
    axt::Limits l; std::string lw; bool lk;
    { std::lock_guard<std::mutex> g(m_axt_lock); lk = axisTestLimits(s0, l, lw); }
    if (!lk) return refuse(lw, "Try again in a moment.");
    const axt::Plan p = axt::make_plan(w, l);
    if (!p.ok) return refuse("The motion test cannot be planned: " + p.why, "");
    const R14ProfileArm arm = axisTestArm(axisTestProfile());
    if (!arm.refusal.empty()) return rerr("REFUSED", "The rig controller would not take the test's settings (" + arm.refusal + ").");
    if (m_axt_thread.joinable()) m_axt_thread.join();   // the previous test's thread has ended (m_axt_on was false)
    // The link's samples come from the test from now on (R14Link::push has one producer): the game stream's are held back.
    m_axt_abort.store(false); m_axt_on.store(true); m_axt_owns.store(true);
    for (int i = 0; i < 5000 && m_sink_busy.load(); ++i) SwitchToThread();
    {
        std::lock_guard<std::mutex> g(m_axt_lock);
        m_axt_plan = p; m_axt_abort_src.clear();
        const uint64_t runs = m_axt.runs + 1;
        m_axt = AxtState(); m_axt.runs = runs; m_axt.stage = "arming";
        m_axt.step_state.assign(p.steps.size(), 0); m_axt.meas.assign(p.steps.size(), AxtMeas());
    }
    { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.arming = true; m_rig.want_follow = false; ++m_rig.change; }
    std::string err;
    if (s0.open && s0.state == "FAULT" && !s0.port_lost) { m_link.faultClear(err); for (int i = 0; i < 100 && m_link.status().state == "FAULT"; ++i) Sleep(10); }
    m_motion.store(true); m_link.setGate(true); tickWake();
    setThrottling(true);
    m_link.setProfile(arm);
    for (int i = 0; i < 300 && m_link.status().home_op == "busy"; ++i) Sleep(10);   // a board read in hand ends first
    m_link.setRunWindow(int32_t(l.window_counts));
    m_link.setRawNextRun(true);
    m_log.write("axis_test", "start: %d steps (%s), %.1f s; amplitude %d %%; slow %.1f / fast %.1f deg/s (set %.1f / %.1f, cap %.1f); travel %ld counts (usable %.0f); "
                "profile %s digest %08x", int(p.steps.size()), w.axes.empty() ? "all six" : "chosen axes", p.total_s, w.amplitude_pct, p.slow_dps, p.fast_dps,
                w.slow_dps, w.fast_dps, l.cap_dps, l.window_counts, p.usable_counts, arm.key.c_str(), unsigned(arm.digest));
    for (int ax = 0; ax < 6; ++ax)
        m_log.write("axis_test", "  %s: +%.2f %% (%.1f %s, arms %.2f deg) / -%.2f %% (%.1f %s, arms %.2f deg)", axt::kAxisKey[ax], p.pos[ax].pct, p.pos[ax].value, ax < 3 ? "mm" : "deg",
                    p.pos[ax].arm_deg, p.neg[ax].pct, p.neg[ax].value, ax < 3 ? "mm" : "deg", p.neg[ax].arm_deg);
    if (!m_link.arm(err)) {
        m_link.setRawNextRun(false); m_motion.store(false); m_link.setGate(false);
        m_link.setProfile(profileArm(uint16_t(m_plugins.activeGame())));
        m_axt_owns.store(false);
        { std::lock_guard<std::mutex> g(m_axt_lock); m_axt.stage.clear(); m_axt.result = "failed"; m_axt.result_text = "The motion test could not start: " + err + "."; m_axt.step_state.assign(p.steps.size(), 3); }
        m_axt_on.store(false);
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.arming = false; ++m_rig.change; }
        housekeeping();
        const std::string c = reason_code_in(err);
        m_log.write("axis_test", "start refused by the link: %s", err.c_str());
        return refuse("The motion test could not start: " + (c.empty() || !reason_find(c) ? err : reason_text(c)), "");
    }
    {
        std::lock_guard<std::mutex> g(m_rig.lock);
        const double now = qpc_seconds();
        m_rig.arming = false; m_rig.last_arm_try = now; m_rig.samples_at_arm = m_link.status().samples_in; m_rig.stop_reason.clear();
        m_rig.last_stop_source.clear(); m_rig.arm_ok_t = now; m_rig.follow_error.clear(); m_rig.board_lost = false; ++m_rig.change;
    }
    m_axt_thread = std::thread([this] { axisTestThread(); });
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "started", true);
    cJSON_AddNumberToObject(o, "steps", double(p.steps.size()));
    cJSON_AddNumberToObject(o, "total_s", std::round(p.total_s));
    cJSON_AddItemToObject(o, "plan", axt::plan_json(p));
    return rok(o);
}

// ── rig_state ───────────────────────────────────────────────────────
cJSON* EngineCore::rigStateJson() const {
    const double now = qpc_seconds();
    const R14LinkStatus s = m_link.status();
    const BoardView bv = view_of(s);
    const TrayState t = tray_state_of(s);
    double hz = 0, age = 1e9, peak = 0; m_rig.rate(now, 1.0, hz, age);
    double peak_rig = 0;
    { double h2, a2; m_rig.rate(now, 2.0, h2, a2, &peak, &peak_rig); }
    std::string plugin; uint32_t game = 0;
    { std::lock_guard<std::mutex> g(m_info_lock); plugin = m_active_plugin_name; game = m_active_game; }
    const bool usb_mode = m_opt.settings.board_mode == "usb" && m_opt.test_board_tcp.empty();
    bool identity_ok = true;
    if (usb_mode) { identity_ok = false; for (const auto& b : m_opt.settings.boards) if (b.name == m_opt.settings.board_use) identity_ok = true; }
    RigModel& R = const_cast<RigModel&>(m_rig);
    std::lock_guard<std::mutex> g(R.lock);
    observe(R, bv, s, const_cast<EngineLog&>(m_log));
    gp::GameProfile prof; bool have_prof = game && m_profiles.get(uint16_t(game), prof);
    const bool game_active = have_prof;
    // no game active: the game the next Start activates (the driver's choice), else the newest one followed, else the default
    if (!have_prof) { const std::string ch = chosenGameKey(); have_prof = m_profiles.getByKey(!ch.empty() ? ch : R.last_game.empty() ? defaultGameKey() : R.last_game, prof); }
    const std::string gname = have_prof ? prof.name : std::string("the game");

    const bool moving = (t == TrayState::Streaming || t == TrayState::Holding);
    const uint64_t run_samples = s.samples_in >= R.samples_at_arm ? s.samples_in - R.samples_at_arm : 0;
    const bool flowing = age < 0.5;
    // a FAULT the driver caused (E-STOP, or STOP while the arm was in hand) is not shown as the board's fault
    const bool own_estop = s.state == "FAULT" && (s.why.find("ESTOP_SENT") != std::string::npos || s.why.find("GATE_CLOSED") != std::string::npos);
    const bool mismatch = s.profile_state == "MISMATCH" || s.profile_state == "REFUSED";
    const bool applying = R.applying_until > now && R.want_follow;
    if (applying && R.last_arm_try > R.applying_until - 10.0 && moving && run_samples > 0 && flowing && s.state == "STREAMING") R.applying_until = 0;
    const bool dry = bv.connected && bv.dry;
    const bool homing = bv.homing_pc || bv.homing_board;
    const bool load_set = bv.rig_load == "loaded" || bv.rig_load == "unloaded";
    // Runs the rig controller ended by itself (rigHousekeeping counts them): the newest one's words, the count in the window.
    { auto& v = R.board_end_t; v.erase(std::remove_if(v.begin(), v.end(), [&](double x) { return now - x > RigModel::kRunEndWindowS; }), v.end()); }
    const int run_ends = int(R.board_end_t.size());
    const bool run_ended = R.stop_reason == "run_ended" && !R.want_follow;
    const bool recent_end = !R.run_end_code.empty() && R.run_end_t > 0 && now - R.run_end_t < RigModel::kRunEndWindowS;
    const std::string end_text = R.run_end_code.empty() ? std::string() : reason_find(R.run_end_code) ? reason_text(R.run_end_code)
                               : std::string("The rig controller ended the run by itself (the reason is under Technical details) and eased back to the middle.");
    const std::string end_fix = reason_find(R.run_end_code) ? reason_todo(R.run_end_code) : std::string("Lower Motion strength or add smoothing on the Feel page, then press Start.");

    std::string phase, level, head, detail, fix; std::vector<std::string> actions;
    cJSON* blockers = cJSON_CreateArray();
    auto block = [&](const char* code, const std::string& text, const std::string& f) {
        cJSON* b = cJSON_CreateObject(); cJSON_AddStringToObject(b, "code", code); cJSON_AddStringToObject(b, "text", text.c_str());
        cJSON_AddStringToObject(b, "fix", f.c_str()); cJSON_AddItemToArray(blockers, b);
    };
    const NextUp nx = next_up(R, bv, s.profile_state == "MISMATCH" || s.profile_state == "REFUSED");
    const bool axt_on = m_axt_on.load();
    std::string axt_title, axt_move; int axt_step = 0, axt_n = 0;
    if (axt_on) {
        std::lock_guard<std::mutex> ga(m_axt_lock);
        axt_n = int(m_axt_plan.steps.size()); axt_move = m_axt.move;
        if (m_axt.step >= 0 && m_axt.step < axt_n) { axt_step = m_axt.step + 1; axt_title = m_axt_plan.steps[size_t(m_axt.step)].title; }
    }
    std::string ah_code;   // the board's own homing attempt that did not home, when it is the reason on the card
    static const std::string kRestarted = "The rig controller restarted (a reset or a dip in its power), so it no longer knows where the arms are.";
    const std::string seat = bv.rig_load == "loaded" ? " Keep out of the seat while it homes: the platform first settles to the bottom, then lifts." : "";
    const int al = bv.alarm_axis;
    const std::string mname = al >= 0 ? motor(al) + " (" + R.motors[al].name + ")" : "";
    // The order is the order of what must happen first (one rule: the first blocker is the card).
    if (usb_mode && !identity_ok) block("choose_board", "No rig controller is approved on this PC yet.", "Rig page: check the serial number of the rig controller shown there and approve it.");
    else if (!bv.connected && !moving && !R.arming) {
        const std::string why = (R.board_lost || s.port_lost) ? "The connection to the rig controller was lost." : "The rig software cannot reach the rig controller.";
        block("no_board", why, "Check the controller's USB cable and power. The rig software reconnects by itself, then shows the status only; press Start again to move.");
    } else if (bv.connected && bv.level > 0 && !bv.full) {
        block("firmware_old", std::string("The rig controller runs firmware ") + level_words(bv.level) + ". The rig software needs build 47 (rig setup and homing by itself stored on the rig controller, the Pause button, the check of each game's settings), so it only shows the status here; nothing moves from this app.",
              "Update the rig controller to build 47, or drive with the previous app.");
    }
    if (bv.connected && !moving && s.board_state == 11 && (s.state == "READY" || s.state == "ENDED"))
        block("board_run", "The rig controller is still running a game run from before (the rig software was stopped while it ran); it holds or waits in the middle.",
              "Press STOP to end that run; then Start follows the game again.");
    if (bv.connected && bv.full) {
        if (moving && (bv.paused || bv.resuming || bv.reref || bv.es_stopping)) { /* the pause states below: never a blocker, never a fault */ }
        else if (!dry && bv.power_off) block("motors_off", R.alarm_episode && R.last_alarm_axis >= 0 ? "Motor power is off. The alarm on " + motor(R.last_alarm_axis) + " clears when the power comes back on." : std::string("Motor power is off."),
                                             "Switch on the motor power supply. " + nx.power_on + seat);
        else if (!dry && bv.alarm_mask) block("drive_alarm", "The motor driver of " + mname + " reported an alarm (for example too much current or a blocked arm), so all motion stopped. The arms' position is no longer known: the rig needs homing after the alarm.",
                                              "Check arm " + std::to_string(al) + " (" + R.motors[al].name + ") for anything blocking it, then switch the motor power off and back on at the power supply. " + nx.power_on);
        else if (s.state == "FAULT" && !own_estop && !mismatch) {
            const std::string code = s.why.empty() ? std::string("STATE") : reason_code_in(s.why).empty() ? s.why : reason_code_in(s.why);
            block("board_fault", "The rig controller stopped: " + reason_text(code), reason_todo(code));
        }
        if (!dry && !load_set) block("choose_load", bv.ah_known ? "The rig controller has no rig setup stored yet (a new or reset controller), so it does not know what is on the arms."
                                                                : "The rig setup is being read from the rig controller...",
                                     std::string(kLoadChoice) + ". It is stored on the rig controller and asked only once.");
        // Also on a dry board: the link refuses every arm for an unconfirmed gear (ARM_REFUSED_GEAR_UNCONFIRMED), dry or not, so
        // without this blocker Start loops in "Starting..." with no reason (seen on the rig board, 2026-12-05).
        if (bv.gear_known && bv.gear_confirmed == 0) block("gear_unconfirmed", reason_text("GEAR_NEVER_CONFIRMED"), std::string("Rig page: confirm the drive gear (") + std::to_string(bv.gear) + ").");
        if (!dry && load_set && bv.ah_known && !bv.ah_power && R.offer.empty() && !moving && !homing)
            block("autohome_question", "Home by itself when the motor power is switched on: turn on?",
                  "Yes: the rig controller homes all six by itself each time you switch the motor power on (it works without the PC). Not now: you press \"Home the rig\" each time; you can switch it on later in Settings.");
        if (!dry && homing) {
            const bool by_board = bv.homing_board && !bv.homing_pc;
            std::string how = by_board ? "The rig controller is homing by itself (" + std::string(bv.ah_trig == "BOOT" ? "it started with the motor power on" : "the motor power came on") + "): all six arms move slowly to their sensors."
                                       : "The rig is homing: all six arms move slowly to their sensors.";
            if (!bv.drop_state.empty() && bv.drop_state != "IDLE" && bv.drop_state != "DONE" && bv.drop_state != "FAIL") how += " First the motors let go so the platform settles to the bottom, then it lifts to home.";
            block("homing", how, nx.after_home + seat);
        } else if (!dry && !bv.homed_all && bv.home_ok) {
            std::string why = "The rig has not been homed since the motor power came on.", f = std::string("Press \"Home the rig\": all six arms move slowly to their sensors. ") + nx.after_home + seat;
            if (!R.home_code.empty() && R.home_code != "OK") { why = reason_text(R.home_code); f = reason_todo(R.home_code) + " " + nx.after_home; }
            else if (bv.ah_power && !bv.ah_result.empty() && bv.ah_result != "NONE" && bv.ah_result != "HOMED" && bv.ah_result != "ALREADY_HOMED") {
                // Two sentences: what did not happen and when, then the board's reason in its own words (before: "...did not home by
                // itself: The rig controller was busy, so it did not home by itself." - the same clause twice, seen on the rig).
                ah_code = bv.ah_trig == "BOOT" && bv.ah_result == "SETTING_OFF" ? std::string("BOOT_SETTING_OFF") : bv.ah_result;
                why = std::string("The rig controller did not home by itself ") + (bv.ah_trig == "BOOT" ? "when it started. " : "when the motor power came on. ") + reason_text(ah_code);
                // The board's start guard did not know where an arm is: the driver's look at the arms is the next step (the same
                // words and the same two confirmations as after a refused "Home the rig"; before, a plain "Home the rig" was offered
                // first and was refused by the same guard, and only then did the two choices appear).
                if (ask_arms(ah_code)) f = reason_todo(ah_code) + " " + nx.after_home + seat;
                if (R.board_restarted && bv.ah_trig == "BOOT") why = kRestarted + " " + why;
            }
            else if (R.board_restarted) why = kRestarted;
            else if (R.alarm_episode) why = "The rig needs homing after the motor alarm.";
            else if (!bv.home_lost.empty() && bv.home_lost != "BOOT" && bv.home_lost != "NONE") { why = "The rig needs homing: " + reason_text(bv.home_lost); }
            block("needs_home", why, f);
        }
        if (mismatch) block("settings_not_accepted", "The rig controller checked the motion settings for " + gname + " and refused them: " +
                                                     (s.profile_why.empty() ? std::string("they differ from what the rig software sent") : s.profile_why) + ". It will not move for this game until they match.",
                            "Press \"Send settings again\": the rig then eases in to the game right away. If it repeats, reset this game's settings in Games.");
        // Motion presets: a bench-only preset in force on a rig that is not "arms bare" (Start is refused in rigArm too)
        if (load_set && !moving) {
            const std::string bw = bench_preset_refusal(m_opt.settings, bv);
            if (!bw.empty()) block("bench_preset", bw, "Feel page: choose a motion preset made for the mounted platform, then press Start.");
        }
    }

    const int nb = cJSON_GetArraySize(blockers);
    const std::string first = nb ? cJSON_GetObjectItem(cJSON_GetArrayItem(blockers, 0), "code")->valuestring : "";
    std::string shrt, now_next;
    if (first == "choose_board") { phase = "choose_board"; level = "warn"; head = "Approve the rig controller"; shrt = "Rig controller not approved"; actions.push_back("approve_board"); now_next = "Nothing moves; the rig software opens no port until you approve one."; }
    else if (first == "no_board") { phase = "no_board"; level = "error"; head = (R.board_lost || s.port_lost) ? "Connection to the rig controller lost" : "Rig controller not connected"; shrt = "Controller not connected"; now_next = "Nothing moves from here; the rig controller keeps its own safety rules (it walks back to the middle when the game data stops)."; }
    else if (first == "firmware_old") { phase = "firmware_old"; level = "warn"; head = "Rig controller firmware too old"; shrt = std::string("Firmware ") + level_words(bv.level); now_next = "Nothing moves from this app."; }
    else if (first == "motors_off") { phase = "motors_off"; level = "warn"; head = R.alarm_episode ? "Motor power is off: switch it back on" : "Motor power off"; shrt = "Motor power off"; actions.push_back("power_wait"); now_next = nx.power_on; }
    else if (first == "drive_alarm") { phase = "fault"; level = "error"; head = mname + ": motor driver alarm"; shrt = motor(al) + " alarm"; actions.push_back("power_cycle_wait"); now_next = "Nothing moves until the motor power is switched off and on. " + nx.power_on; }
    else if (first == "board_fault") { phase = "fault"; level = "error"; head = "The rig controller stopped"; shrt = "Controller stopped"; actions.push_back(bv.homed_all ? "follow" : "home"); now_next = bv.homed_all ? "It waits for Start." : "It waits for \"Home the rig\"."; }
    else if (first == "board_run") { phase = "board_run"; level = "warn"; head = "An earlier run is still on the rig controller"; shrt = "Earlier run"; actions.push_back("stop"); now_next = "STOP ends it; then the rig waits for Start."; }
    else if (first == "choose_load") { phase = "choose_load"; level = "warn"; head = "Rig setup: what is on the arms?"; shrt = "Rig setup needed"; actions.push_back("load"); now_next = "Nothing moves until the rig setup is chosen."; }
    else if (first == "gear_unconfirmed") { phase = "gear_unconfirmed"; level = "warn"; head = "Confirm the drive gear"; shrt = "Gear not confirmed"; actions.push_back("gear_confirm"); now_next = "Nothing moves until the drive gear is confirmed."; }
    else if (first == "autohome_question") { phase = "autohome_question"; level = "info"; head = "Home by itself when the motor power is switched on?"; shrt = "One question"; actions.push_back("autohome_yes"); actions.push_back("autohome_later"); now_next = "Nothing moves now. Your answer is stored on the rig controller."; }
    else if (first == "homing") { phase = "homing"; level = "info"; head = bv.homing_board && !bv.homing_pc ? "Homing by itself..." : "Homing..."; shrt = "Homing..."; actions.push_back("stop"); now_next = nx.after_home; }
    else if (first == "needs_home") {
        phase = "needs_home"; level = "warn"; head = "The rig needs homing"; shrt = "Needs homing"; actions.push_back("home");
        // the newest refusal: the driver's own homing, else the board's own attempt (shown in the card's text above)
        const std::string& hc = (!R.home_code.empty() && R.home_code != "OK") ? R.home_code : ah_code;
        if (hc == "CLOSED_NO_HINT" || hc == "CLOSED_HINT_STALE" || hc == "CLOSED_HINT_GEAR" || hc == "HINT_LEFT_MAGNET") { actions.push_back("home_below"); if (bv.full) actions.push_back("home_above"); }
        if (hc == "ABOVE_NEEDS_CONFIRM" || hc == "SEEK_DOWN_CAP") actions.push_back("home_above");
        now_next = "Nothing moves until you press \"Home the rig\". " + nx.after_home;
    }
    else if (first == "bench_preset") { phase = "bench_preset"; level = "error"; head = "Bench-only motion preset on this rig"; shrt = "Bench preset"; actions.push_back("open_feel"); now_next = "Nothing moves until a motion preset for the mounted platform is chosen."; }
    else if (first == "settings_not_accepted") { phase = "settings_not_accepted"; level = "error"; head = "Game settings refused"; shrt = "Settings refused"; actions.push_back("profile_resend"); now_next = "After \"Send settings again\" it eases in to the game right away."; }
    const bool easing = moving && R.arm_ok_t > 0 && now - R.arm_ok_t < 3.5 && flowing;   // timed: the board reports no ramp state
    const std::string bench = bv.rig_load == "unloaded" ? " (bench test)" : dry ? " (dry test)" : "";
    char sl[32]; if (bv.home_after_ms > 0) snprintf(sl, sizeof(sl), "%g", double(bv.home_after_ms) / 1000.0); else snprintf(sl, sizeof(sl), "?");
    const std::string sp = moving ? bv.silence_phase : std::string();
    if (nb) {
        cJSON* b0 = cJSON_GetArrayItem(blockers, 0);
        detail = cJSON_GetObjectItem(b0, "text")->valuestring; fix = cJSON_GetObjectItem(b0, "fix")->valuestring;
    } else if (moving && (bv.paused || bv.resuming || bv.reref || bv.es_stopping)) {
        // Build 47: the Pause (E-stop) button. A state, never a fault; the run, its reference and its settings stay.
        level = "info"; actions.push_back("stop");
        if (bv.paused && bv.es_state == "WAIT") { phase = "paused"; head = "Paused (Pause button): press Resume"; shrt = "Paused"; detail = "The Pause (E-stop) button stopped the motion; it is released now. The rig holds where it stopped."; fix = "Press Resume when you are ready (or STOP)."; actions.insert(actions.begin(), "pause_resume"); now_next = "It waits for Resume, then eases back in."; }
        else if (bv.paused) { phase = "paused"; head = "Paused (Pause button)"; shrt = "Paused"; detail = "The Pause (E-stop) button stopped the motion at once. The rig holds where it stopped; the run and its settings stay."; fix = "Release the Pause button.";
            now_next = bv.es_mode == "rehome" ? (bv.es_fast_caps && bv.es_way != "full" ? std::string("After the release it re-finds its home by itself, the fast way (about 5 s; nobody in the seat), then eases back in to the game.")
                                                                                       : bv.es_fast_caps ? std::string("After the release it re-finds its home by itself, the full way (about 21 s; nobody in the seat), then eases back in to the game.")
                                                                                       : std::string("After the release it re-finds its home by itself, a full re-homing (about 20 s on this rig controller; nobody in the seat), then eases back in to the game."))
                     : bv.es_mode == "wait" ? std::string("After the release it waits for Resume.") : bv.es_mode == "stop" ? std::string("This pause setting ends the run: then press \"Home the rig\".") : std::string("After the release it eases back in to the game by itself."); }
        else if (bv.resuming) { phase = "resuming"; head = "Resuming after the pause..."; shrt = "Resuming"; detail = "The Pause button is released; the rig controller is switching the motion back on."; fix = "Nothing to do."; now_next = "It eases back in to the game."; }
        else if (bv.reref && bv.es_state == "FASTREF") {
            // Build 47c: the fast re-reference: each arm briskly to just below its home sensor's lower edge, then slowly up across it.
            const std::string& fp = bv.es_fr_phase;
            const char* step = fp == "MOVE" || fp == "PLAN" ? "each arm moves briskly to just below its home sensor" : fp == "CHECK" ? "checking every arm is below its home sensor"
                             : fp == "APPROACH" ? "each arm moves slowly up to its home sensor's lower edge, where its count is set again" : fp == "STOPPING" ? "stopping (an arm is not where it should be: the full re-homing follows)" : "finishing";
            phase = "re_referencing"; head = "Re-finding home after the pause (fast)..."; shrt = "Re-finding home";
            detail = std::string("After the pause the rig controller re-finds the exact home of all six arms by itself, the fast way: ") + step + ". Keep out of the seat.";
            fix = "Nothing to do."; now_next = "Then it eases back in to the game (about 5 s from the release)."; }
        else if (bv.reref) { phase = "re_referencing"; head = "Re-finding home after the pause..."; shrt = "Re-finding home"; detail = "After the pause the rig controller re-finds the exact home of all six arms by itself (pause setting \"re-home\"), so the position stays exact. Keep out of the seat."; fix = "Nothing to do."; now_next = "Then it eases back in to the game."; }
        else { phase = "stopping"; head = "Stopping: back to the middle..."; shrt = "Stopping..."; detail = "You stopped during the pause; the rig walks back to the middle."; fix = "Nothing to do."; now_next = "Then it holds in the middle and waits for Start."; }
    } else if (axt_on) {
        // The motion test (docs/AXIS_TEST.md): its own card; STOP ends it at once (the rig eases back to the middle).
        phase = "axis_test"; level = "info"; actions.push_back("stop");
        head = axt_title.empty() ? std::string("Motion test: starting...") : "Motion test: " + axt_title;
        shrt = axt_title.empty() ? std::string("Motion test: starting") : "Motion test " + std::to_string(axt_step) + " of " + std::to_string(axt_n);
        detail = (axt_move.empty() ? std::string("Starting") : axt_move) + (axt_step > 0 ? " (step " + std::to_string(axt_step) + " of " + std::to_string(axt_n) + ")." : ".") +
                 " The rig walks through its motions one at a time, each from the middle and back.";
        fix = "Keep out of the seat and clear of the rig. Press STOP to end the test.";
        now_next = "After the last step the rig is back in the middle and waits for Start. STOP ends the test at once: the rig eases back to the middle.";
    } else if (moving && (s.state == "SETUP" || s.state == "ARMING" || s.state == "STARTING") && !applying) {
        // APP48: the arm in hand (settings sent, the handshake, the arm): "Starting", never "following" before the run streams
        phase = "starting"; level = "info"; head = "Starting..."; shrt = "Starting..."; actions.push_back("stop");
        detail = "Sending this game's settings to the rig controller and switching the motion on."; fix = "Wait a moment.";
        now_next = "It eases in as soon as the game sends motion.";
    } else if (applying) {
        phase = "following"; level = "ok"; head = "Following " + gname + bench + ": applying your change"; shrt = "Applying your change";
        detail = "The rig eases out and back in (about 2 s) to load the new settings."; fix = "Nothing to do."; actions.push_back("stop");
        now_next = "It eases back in to the game in about 2 s.";
    } else if (moving && (sp == "WALKING_HOME")) {
        phase = "walking_home"; level = "info"; head = "No game data: moving back to the middle"; shrt = "Back to the middle";
        detail = gname + " has sent nothing for " + std::string(sl) + " s (the rig controller's silence time), so the rig moves slowly back to the middle (mid-height, seat level: the homed position).";
        fix = "Nothing: un-pause the game (or start driving); the rig eases back in by itself."; actions.push_back("stop");
        now_next = "When the game sends again it eases back in.";
    } else if (moving && sp == "WAITING_HOME") {
        phase = "waiting_home"; level = "info"; head = "Waiting in the middle for the game"; shrt = "Waiting in the middle";
        detail = gname + " is not sending motion (paused, in a menu, or closed). The rig controller moved the rig back to the middle after " + std::string(sl) + " s and rests there for as long as the game is silent. It stays homed.";
        fix = "Nothing: un-pause the game (or start driving); the rig eases back in by itself."; actions.push_back("stop");
        now_next = "When the game sends again it eases back in.";
    } else if (moving && sp == "HOLD" && run_samples > 0) {
        phase = "holding"; level = "info"; head = "Holding: no game data"; shrt = "Holding (no game data)";
        detail = gname + " stopped sending motion (paused, in a menu, or closed). The rig holds still for now.";
        fix = "Nothing: un-pause the game (or start driving); the rig eases back in by itself."; actions.push_back("stop");
        now_next = bv.home_after_ms == 0 ? std::string("It holds until the game sends again, then eases back in.") : "If the game stays silent, after " + std::string(sl) + " s the rig controller moves it slowly back to the middle; when the game sends again it eases back in.";
    } else if (easing) {
        phase = "easing_in"; level = "ok"; head = "Easing in to " + gname + bench + "..."; shrt = "Easing in...";
        detail = "The rig starts to move with the game, gently for the first seconds."; fix = "Press STOP to stop following; the rig eases back to the middle and holds there."; actions.push_back("stop");
        now_next = "It eases in gently for a few seconds, then follows the game fully. STOP eases it back to the middle.";
    } else if (moving && run_samples > 0 && flowing) {
        phase = "following"; level = "ok"; head = "Following " + gname + bench; shrt = "Following " + gname;
        detail = "The rig moves with the game."; fix = "Press STOP to stop following; the rig eases back to the middle and holds there."; actions.push_back("stop");
        now_next = "It follows the game now. STOP eases it back to the middle.";
    } else if (moving && run_samples > 0) {
        phase = "holding"; level = "info"; head = "Holding: no game data"; shrt = "Holding (no game data)";
        detail = gname + " stopped sending motion (paused, in a menu, or closed). The rig holds still for now.";
        fix = "Nothing: un-pause the game (or start driving); the rig eases back in by itself."; actions.push_back("stop");
        now_next = "If the game stays silent, the rig controller moves it slowly back to the middle after " + std::string(sl) + " s; when the game sends again it eases back in.";
    } else if (moving) {
        phase = "waiting_game"; level = "ok"; head = "Ready: start driving"; shrt = "Ready";
        detail = std::string(bv.rig_load == "loaded" ? "Homed. You can get in. " : "Homed. ") + "Waiting for " + gname + " to send motion.";
        fix = "Start the game and drive."; actions.push_back("stop");
        now_next = "It eases in as soon as the game sends motion.";
    } else if (R.want_follow) {
        phase = "starting"; level = "info"; head = "Starting..."; shrt = "Starting...";
        detail = R.follow_error.empty() ? std::string("Connecting the rig to the game.") : "Could not start: " + reason_text(reason_code_in(R.follow_error));
        fix = R.follow_error.empty() ? std::string("Wait a moment.") : std::string("The rig software tries again every few seconds."); actions.push_back("stop");
        // The link's own check refused the arm after the request was taken (its reason in the link status, e.g.
        // ARM_REFUSED_LANE_RATES): said in words from the reason table, never "Connecting" while every try is refused.
        if (R.follow_error.empty() && s.why.rfind("ARM_REFUSED_", 0) == 0 && reason_find(s.why)) {
            detail = "Could not start: " + reason_text(s.why);
            fix = reason_todo(s.why);
        }
        now_next = "It connects, then eases in as soon as the game sends motion.";
    } else if (run_ended) {
        // The rig controller ended the run by itself twice within a minute: no blind re-arming; the driver changes the feel and
        // presses Start (which also clears the count). Homed, in the middle.
        // The headline names the cause (the most read line; before: "The rig controller ended the run twice", an event only).
        phase = "run_ended"; level = "warn"; shrt = "Run ended: press Start";
        head = R.run_end_code == "CUE_CLIP" ? "Run ended twice: an arm reached its travel limit" : R.run_end_code == "LIVE_DIVERGENCE" ? "Run ended twice: too fast for the motors"
                                                                                                 : "The rig controller ended the run twice";
        detail = end_text + " It happened twice within a minute, so the rig software stopped starting again by itself. The rig is in the middle and stays homed.";
        fix = end_fix; actions.push_back("follow"); actions.push_back("open_feel");
        now_next = "It waits for Start (the rig controller ended the run twice within a minute); after Start it eases in to the game.";
    } else {
        phase = "stopped"; level = "info"; actions.push_back("follow"); fix = "Press Start to follow the game.";
        const std::string in = bv.rig_load == "loaded" ? " You can get in." : "";
        std::string why;
        const bool easing_back = now - R.stop_t < 3.0;
        if (R.stop_reason == "you" && easing_back) { head = "Stopping: easing back to the middle..."; shrt = "Stopping..."; detail = "You stopped the motion. The rig is easing back to the middle (the homed position)."; why = "you stopped it"; }
        else if (R.stop_reason == "you") { head = "Stopped by you"; shrt = "Stopped by you"; detail = "You stopped the motion. The rig is in the middle (the homed position) and holds there; it stays homed." + in; why = "you stopped it"; }
        else if (R.stop_reason == "alarm") { head = "Homed after the alarm: press Start"; shrt = "Homed: press Start"; detail = "Homed again." + in; why = "after a motor alarm it always waits for you once"; }
        else if (R.stop_reason == "refused") { head = "Settings accepted again: press Start"; shrt = "Homed: press Start"; detail = "Homed." + in; why = "the settings were refused before"; }
        else if (R.stop_reason == "fault") { head = "Homed: press Start"; shrt = "Homed: press Start"; why = "after a fault it waits for you";
            const std::string fc = reason_code_in(R.fault_why);
            detail = (reason_find(fc) ? reason_text(fc) : std::string("The rig controller stopped with a fault earlier.")) + in;
            if (reason_find(fc)) fix = reason_todo(fc); }
        else if (R.stop_reason == "axis_test") { head = "Motion test done: press Start"; shrt = "Test done: press Start"; detail = "The motion test finished all its steps. The rig is back in the middle (the homed position) and stays homed." + in; why = "the motion test finished"; }
        else if (R.stop_reason == "board_home") { head = "Homed by itself: press Start"; shrt = "Homed: press Start"; detail = "The rig controller homed all six by itself when the motor power came on." + in; why = "after the rig controller homes by itself it waits for you"; }
        else if (R.stop_reason == "lost") { head = "Connected again: press Start"; shrt = "Homed: press Start"; detail = "The connection was lost and is back; the rig controller kept its state." + in; why = "after a lost connection it always waits for you"; }
        else if (R.stop_reason == "restart") { head = "Homed: press Start"; shrt = "Homed: press Start";
            detail = "The rig software restarted. Your rig setup (" + std::string(bv.rig_load == "unloaded" ? "arms bare, bench test" : "platform mounted") + ") is kept on the rig controller; it stays homed."; why = "after a restart of the rig software it always waits for you"; }
        else if (R.stop_reason == "bench") { head = "Homed (bench test): press Start"; shrt = "Homed: press Start"; detail = "Homed."; why = "with bare arms it never follows the game by itself"; }
        else if (!R.settings.auto_follow) { head = "Homed: press Start"; shrt = "Homed: press Start"; detail = "Homed." + in; why = "automatic follow is off"; }
        else { head = "Homed: press Start"; shrt = "Homed: press Start"; detail = "Homed." + in; why = "it is not following the game"; }
        if (dry && R.stop_reason == "fault" && R.fault_why == "LIVE6_REFUSED") {
            // Seen on the rig board (47c): a dry stream is refused unless the Pause (E-stop) input is held (the firmware's dry rule).
            head = "Dry test refused: press Start again"; shrt = "Dry test refused";
            detail = "The rig controller refused to start the dry test run. In dry test mode it starts a run only while its Pause (E-stop) input is held, so that the motors cannot move.";
            fix = "Hold the Pause (E-stop) input (press the button, or connect the input as on the rig), then press Start."; why = "the rig controller refused the dry test run";
        }
        else if (dry) { head = "Dry test: press Start"; detail = "This rig controller runs in dry test mode (no motors): Start streams the game data without motion."; why = "dry test"; }
        now_next = (R.stop_reason == "you" && easing_back ? std::string("Then it holds in the middle and waits for Start (") : std::string("It waits for Start (")) + why + "); after Start it eases in to the game.";
    }

    // One run ended by the rig controller and started again by itself: the reason stays visible for a minute while it runs again.
    if (recent_end && !run_ended && !nb && (phase == "starting" || phase == "waiting_game" || phase == "easing_in" || (phase == "following" && !applying)))
        detail += " The last run ended early: " + end_text + " It started again by itself.";

    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "api", 5);
    {   // the newest run the rig controller ended by itself (CUE_CLIP, LIVE_DIVERGENCE, ...): words on top, the code and line for details
        cJSON* re = cJSON_AddObjectToObject(o, "run_end");
        cJSON_AddStringToObject(re, "code", R.run_end_code.c_str());
        cJSON_AddStringToObject(re, "text", end_text.c_str());
        cJSON_AddStringToObject(re, "todo", R.run_end_code.empty() ? "" : run_ended ? end_fix.c_str()
                                : "Nothing now: it started again by itself. If the rig controller ends the run again within a minute, the rig waits for Start; then lower Motion strength or add smoothing on the Feel page.");
        cJSON_AddStringToObject(re, "raw", R.run_end_raw.c_str());
        cJSON_AddNumberToObject(re, "ago_s", R.run_end_t > 0 ? std::floor(now - R.run_end_t) : -1.0);
        cJSON_AddNumberToObject(re, "count_60s", run_ends);
        cJSON_AddBoolToObject(re, "recent", recent_end);
        cJSON_AddBoolToObject(re, "stopped_starting", run_ended);
    }
    cJSON_AddStringToObject(o, "phase", phase.c_str());
    cJSON_AddStringToObject(o, "level", level.c_str());
    cJSON_AddStringToObject(o, "headline", head.c_str());
    cJSON_AddStringToObject(o, "short", shrt.c_str());
    cJSON* ms = cJSON_AddArrayToObject(o, "motors");
    for (int i = 0; i < 6; ++i) { cJSON* x = cJSON_CreateObject(); cJSON_AddNumberToObject(x, "motor", i); cJSON_AddStringToObject(x, "name", R.motors[i].name.c_str());
                                  cJSON_AddNumberToObject(x, "angle_deg", R.motors[i].angle_deg); cJSON_AddItemToArray(ms, x); }
    cJSON_AddStringToObject(o, "detail", detail.c_str());
    cJSON_AddStringToObject(o, "fix", fix.c_str());
    cJSON* ac = cJSON_AddArrayToObject(o, "actions"); for (auto& x : actions) cJSON_AddItemToArray(ac, cJSON_CreateString(x.c_str()));
    cJSON_AddBoolToObject(o, "can_follow", nb == 0);
    cJSON_AddItemToObject(o, "blockers", blockers);
    cJSON_AddStringToObject(o, "stop_reason", R.stop_reason.c_str());
    cJSON_AddBoolToObject(o, "stopped_by_you", phase == "stopped" && R.stop_reason == "you");
    cJSON* b = cJSON_AddObjectToObject(o, "board");
    cJSON_AddBoolToObject(b, "connected", bv.connected || moving); cJSON_AddBoolToObject(b, "simulated", s.simulated);
    cJSON_AddBoolToObject(b, "dry", bv.dry); cJSON_AddBoolToObject(b, "lost", R.board_lost);
    cJSON_AddStringToObject(b, "engine_state", tray_state_name(t)); cJSON_AddStringToObject(b, "link_state", s.state.c_str());
    cJSON_AddStringToObject(b, "why", s.why.c_str()); cJSON_AddStringToObject(b, "build", s.build_line.c_str());
    cJSON_AddNumberToObject(b, "level", bv.level); cJSON_AddBoolToObject(b, "full", bv.full);
    cJSON_AddStringToObject(b, "port", s.port.c_str()); cJSON_AddStringToObject(b, "port_resolved", s.port_resolved.c_str());
    cJSON_AddNumberToObject(b, "gear", bv.gear); cJSON_AddNumberToObject(b, "gear_confirmed", bv.gear_confirmed);
    cJSON_AddStringToObject(b, "identity", m_opt.settings.board_mode == "usb" ? m_opt.settings.board_use.c_str() : (m_opt.test_board_tcp.empty() ? "simulated" : "test relay"));
    cJSON* d = cJSON_AddObjectToObject(o, "drives");
    cJSON_AddBoolToObject(d, "known", bv.status_ok); cJSON_AddBoolToObject(d, "power", bv.status_ok && !bv.power_off);
    cJSON_AddNumberToObject(d, "alarm_drive", bv.alarm_axis); cJSON_AddNumberToObject(d, "alarm_lines", bv.alarms);
    cJSON_AddStringToObject(d, "power_label", bv.power_off ? "Motor power off" : "");
    cJSON_AddBoolToObject(d, "alarm_episode", R.alarm_episode);
    cJSON* h = cJSON_AddObjectToObject(o, "home");
    cJSON_AddNumberToObject(h, "homed_mask", bv.homed); cJSON_AddBoolToObject(h, "homing", homing);
    cJSON_AddStringToObject(h, "by", homing ? (bv.homing_board && !bv.homing_pc ? "rig controller" : "rig software") : "");
    double prog = bv.homed_all ? 1.0 : 0.0;
    if (homing) { const std::string ds = bv.drop_state; const int dn = popcount6(bv.seek_done);
        prog = (ds == "DROP" || ds == "DWELL") ? 0.1 : ds == "CHECK" ? 0.2 : (ds == "ENERGISE" || ds == "SETTLE") ? 0.25 : 0.3 + 0.7 * dn / 6.0; if (prog > 0.95) prog = 0.95; }
    cJSON_AddNumberToObject(h, "progress_pct", std::floor(prog * 20.0) * 5.0);
    cJSON_AddStringToObject(h, "result", R.home_code == "OK" ? "all six arms found home" : R.home_code.empty() ? "" : reason_text(R.home_code).c_str());
    cJSON_AddStringToObject(h, "result_code", R.home_code.c_str());
    cJSON_AddStringToObject(h, "result_todo", R.home_code.empty() || R.home_code == "OK" ? "" : reason_todo(R.home_code).c_str());
    cJSON_AddStringToObject(h, "result_raw", R.home_raw.c_str());
    cJSON_AddStringToObject(h, "drop_phase", bv.drop_state.c_str());
    cJSON_AddStringToObject(h, "lost", bv.home_lost.c_str());
    cJSON_AddStringToObject(h, "board_attempt", bv.ah_result.c_str());
    cJSON_AddStringToObject(o, "rig_load", load_set ? bv.rig_load.c_str() : "");
    cJSON* gm = cJSON_AddObjectToObject(o, "game");
    cJSON_AddStringToObject(gm, "plugin", plugin.c_str()); cJSON_AddNumberToObject(gm, "game_id", have_prof ? prof.game_id : 0);
    cJSON_AddStringToObject(gm, "name", have_prof ? prof.name.c_str() : ""); cJSON_AddStringToObject(gm, "key", have_prof ? prof.key.c_str() : "");
    cJSON_AddBoolToObject(gm, "active", game_active);
    cJSON_AddNumberToObject(gm, "data_hz", std::round(hz / 10.0) * 10.0);
    cJSON_AddBoolToObject(gm, "data_flowing", flowing);
    cJSON_AddNumberToObject(gm, "peak_pct", flowing ? std::round(peak / 5.0) * 5.0 : 0.0);
    cJSON_AddNumberToObject(gm, "rig_peak_pct", flowing ? std::round(peak_rig / 5.0) * 5.0 : 0.0);
    cJSON_AddNumberToObject(gm, "peak_window_s", 2);
    cJSON_AddBoolToObject(gm, "rig_following", phase == "following" || phase == "easing_in");
    cJSON* p = cJSON_AddObjectToObject(o, "profile");
    if (have_prof) {
        cJSON_AddStringToObject(p, "key", prof.key.c_str()); cJSON_AddStringToObject(p, "name", prof.name.c_str());
        cJSON_AddBoolToObject(p, "tested", prof.verified);
        const uint64_t prev = m_profiles.rev(prof.game_id);
        if (game_active && s.profile_state == "VERIFIED" && !mismatch) { R.confirmed_key = prof.key; R.confirmed_rev = prev; }
        const bool kept = R.confirmed_key == prof.key && R.confirmed_rev == prev;
        const char* conf = mismatch ? "not_accepted" : applying ? "applying" : (game_active && s.profile_state == "VERIFIED") ? "confirmed"
                         : (!moving && kept) ? "confirmed_kept" : (game_active && moving) ? "pending" : "ready";
        cJSON_AddStringToObject(p, "board", conf);
        cJSON_AddStringToObject(p, "board_raw", s.profile_state.c_str());
        cJSON_AddStringToObject(p, "digest_app", s.profile_digest_app.c_str()); cJSON_AddStringToObject(p, "digest_board", s.profile_digest_board.c_str());
        cJSON_AddNumberToObject(p, "strength_pct", prof.gain_milli / 10.0);
        cJSON_AddNumberToObject(p, "rev", (double)m_profiles.rev(prof.game_id));
        cJSON_AddBoolToObject(p, "undo", R.undo.count(prof.key) > 0);
        cJSON_AddStringToObject(p, "cue_mode", prof.cue_mode ? "fixed_tick" : "per_frame");
        cJSON_AddNumberToObject(p, "tick_hz", prof.tick_hz); cJSON_AddBoolToObject(p, "playout", prof.playout);
        cJSON_AddNumberToObject(p, "dropped_other_game", (double)s.profile_dropped);
    }
    cJSON* m = cJSON_AddObjectToObject(o, "motion");
    cJSON_AddBoolToObject(m, "want_follow", R.want_follow); cJSON_AddBoolToObject(m, "moving", moving); cJSON_AddBoolToObject(m, "applying", applying);
    cJSON_AddStringToObject(m, "silence_phase", sp.c_str());
    cJSON_AddStringToObject(m, "last_stop", R.last_stop_source.c_str()); cJSON_AddStringToObject(m, "follow_error", R.follow_error.c_str());
    cJSON_AddBoolToObject(m, "fixed_tick", s.tick_run);
    cJSON* ps = cJSON_AddObjectToObject(o, "pause");   // build 47: the Pause (E-stop) button
    cJSON_AddStringToObject(ps, "state", bv.es_state.c_str()); cJSON_AddStringToObject(ps, "label", bv.es_label.c_str());
    cJSON_AddBoolToObject(ps, "paused", bv.paused || bv.resuming || bv.reref);
    cJSON_AddStringToObject(ps, "mode", bv.es_mode.c_str());
    cJSON_AddBoolToObject(ps, "fast_caps", bv.es_fast_caps);                        // build 47c: estop_fastref=1
    cJSON_AddStringToObject(ps, "way", bv.es_way.c_str());                           // fast (default) | full
    cJSON_AddStringToObject(ps, "fr_phase", bv.es_fr_phase.c_str());                 // PLAN / MOVE / CHECK / APPROACH / END / STOPPING / NONE
    cJSON* st = cJSON_AddObjectToObject(o, "settings");
    cJSON_AddBoolToObject(st, "auto_start", R.settings.auto_start); cJSON_AddBoolToObject(st, "auto_follow", R.settings.auto_follow);
    cJSON_AddBoolToObject(st, "notify", R.settings.notify); cJSON_AddBoolToObject(st, "keep_awake", R.settings.keep_awake);
    // auto_start writes the Windows startup entry only where settings.autostart_real is on (engine_core.cpp autostartSet); the app
    // says "stored only" otherwise instead of promising a start with Windows.
    cJSON_AddBoolToObject(st, "auto_start_entry", m_opt.settings.autostart_real && !m_opt.test_seams);
    // BOARD settings, read back from the board (COM:AUTOHOME?, COM:SILENCE?, COM:ESTOP?); "known" false until the first reply.
    cJSON_AddBoolToObject(st, "board_known", bv.ah_known);
    cJSON_AddBoolToObject(st, "auto_home_power", bv.ah_power); cJSON_AddBoolToObject(st, "auto_home_boot", bv.ah_boot);
    cJSON_AddNumberToObject(st, "silence_s", bv.home_after_ms >= 0 ? double(bv.home_after_ms) / 1000.0 : -1.0);
    cJSON_AddStringToObject(st, "pause_mode", bv.es_mode.c_str());
    cJSON_AddStringToObject(st, "pause_way", bv.es_fast_caps ? bv.es_way.c_str() : "");   // build 47c only
    cJSON_AddStringToObject(st, "autohome_offer", R.offer.c_str());
    {   // the engine's arm travel setting for game runs, with its counts at the board's gear and the largest value allowed now
        const RunWindow w = run_window(s, m_opt.settings.run_window_deg);
        cJSON_AddNumberToObject(st, "run_window_deg", m_opt.settings.run_window_deg);
        cJSON_AddNumberToObject(st, "run_window_max_deg", w.max_deg);
        cJSON_AddNumberToObject(st, "run_window_counts", w.known ? double(w.counts) : -1.0);
        // motion presets: the one in force (the name applied last; its lane rules; bench only); motion_presets has the details
        const Settings& es = m_opt.settings;
        cJSON_AddStringToObject(st, "motion_preset", es.motion_preset.c_str());
        cJSON_AddBoolToObject(st, "motion_preset_bench", es.motion_preset_bench);
        cJSON_AddNumberToObject(st, "lane_vmax", es.lane_vmax);
    }
    {   // the motion test (docs/AXIS_TEST.md): may it start now, its steps, its progress, the newest one's end, its settings
        std::string tfix; const std::string twhy = axis_test_why_not(s, bv, R, m_opt.settings, m_motion.load(), tfix);
        cJSON_AddItemToObject(o, "axis_test", axisTestJson(s, twhy, tfix));
    }
    cJSON* undo = cJSON_AddArrayToObject(o, "undo");
    for (auto& kv : R.undo) { cJSON* u = cJSON_CreateObject(); cJSON_AddStringToObject(u, "key", kv.first.c_str()); cJSON_AddStringToObject(u, "what", R.undo_what[kv.first].c_str());
                              cJSON_AddStringToObject(u, "label", R.undo_what[kv.first].c_str()); cJSON_AddStringToObject(u, "kind", R.undo_kind[kv.first].c_str());
                              cJSON_AddStringToObject(u, "restore", profile_summary(kv.second).c_str());
                              cJSON_AddNumberToObject(u, "depth", (double)R.undoDepth(kv.first)); cJSON_AddItemToArray(undo, u); }   // steps that can be undone in turn
    {
        cJSON* nj = cJSON_AddObjectToObject(o, "next");
        cJSON_AddStringToObject(nj, "now", now_next.c_str()); cJSON_AddStringToObject(nj, "after_home", nx.after_home.c_str());
        cJSON_AddStringToObject(nj, "power_on", nx.power_on.c_str()); cJSON_AddStringToObject(nj, "summary", nx.summary.c_str());
        cJSON_AddStringToObject(nj, "exceptions", nx.exceptions.c_str()); cJSON_AddBoolToObject(nj, "home_then_follow", nx.home_then_follow);
        cJSON_AddBoolToObject(o, "attached", moving);
        fs::path ui(widen(m_opt.settings.ui_exe)); if (ui.is_relative()) ui = fs::path(widen(m_opt.paths.exe_dir)) / ui;
        std::error_code ec;
        cJSON* pa = cJSON_AddObjectToObject(o, "previous_app");
        cJSON_AddStringToObject(pa, "path", narrow(ui.wstring()).c_str()); cJSON_AddBoolToObject(pa, "exists", fs::exists(ui, ec));
    }
    // APP48: nothing is MOCK on a build-47 board. What is not real yet (and why) is listed apart, honestly.
    cJSON* mock = cJSON_AddArrayToObject(o, "mock");
    if (bv.connected && !bv.full) cJSON_AddItemToArray(mock, cJSON_CreateString("firmware older than build 47: status only"));
    cJSON* later = cJSON_AddArrayToObject(o, "not_yet");
    cJSON_AddItemToArray(later, cJSON_CreateString("settings.auto_start: stored; the Windows startup entry is written at install (M5)"));
    cJSON_AddItemToArray(later, cJSON_CreateString("easing_in: timed 3.5 s (the board reports no ramp-in state)"));
    cJSON_AddItemToArray(later, cJSON_CreateString("rig line: calculated with the controller's motion code, not read back"));
    return o;
}

// ── read verbs ──────────────────────────────────────────────────────
bool EngineCore::rigRead(const std::string& cmd, cJSON* a, Reply& r) {
    if (cmd == "rig_state") { r = rok(rigStateJson()); return true; }
    if (cmd == "axis_test_plan") {   // the motion test with today's settings and limits (nothing moves)
        const R14LinkStatus s = m_link.status();
        axt::Limits l; std::string why; bool lk;
        { std::lock_guard<std::mutex> g(m_axt_lock); lk = axisTestLimits(s, l, why); }
        axt::Plan p; if (lk) p = axt::make_plan(axisTestWant(), l); else { p.why = why; p.want = axisTestWant(); }
        r = rok(axt::plan_json(p)); return true;
    }
    if (cmd == "cue_compare") {
        const std::string key = jstr(a, "key", "");
        const int ax = (int)jnum(a, "axis", 1); const double secs = std::min(20.0, std::max(2.0, jnum(a, "secs", 10)));
        if (ax < 0 || ax > 5) { r = rerr("BAD_ARGS", "axis 0..5"); return true; }
        gp::GameProfile now_p; if (!m_profiles.getByKey(key, now_p)) { r = rerr("BAD_ARGS", "no such profile"); return true; }
        std::string before;
        { RigModel& R = const_cast<RigModel&>(m_rig); std::lock_guard<std::mutex> g(R.lock); auto it = R.undo.find(key); if (it != R.undo.end()) before = it->second; }
        if (before.empty()) { r = refuse("No change of these settings to compare yet.", "Change a setting first."); return true; }
        gp::GameProfile b; std::string err; if (!gp::from_json(before, b, err)) { r = rerr("INTERNAL", err); return true; }
        std::vector<PlotRow> rows; uint64_t cur = 0; m_rig.since(cur, rows, 4096);
        if (rows.size() < 300) { r = refuse("Not enough game samples stored yet.", "Drive for a few seconds first."); return true; }
        float scale[6]; ui2::rig_scales(scale);
        r14::CueStage cb, ca; cb.start(gp::cue_tune(b), scale, 100); ca.start(gp::cue_tune(now_p), scale, 100);
        const size_t n = rows.size(), keep = std::min(n, size_t(secs * 100.0));
        std::string tt, gg, bb, aa; char x[32]; float pose[6];
        for (size_t k = 0; k < n; ++k) {
            const int64_t t_us = int64_t(k) * 10000;
            const float vb = cb.feed(uint32_t(k + 1), rows[k].v, t_us, pose) ? cb.out_pct[ax] : 0.0f;
            const float va = ca.feed(uint32_t(k + 1), rows[k].v, t_us, pose) ? ca.out_pct[ax] : 0.0f;
            if (k + keep < n) continue;
            const char* sep = (k + keep == n) ? "" : ",";
            snprintf(x, sizeof(x), "%s%.2f", sep, rows[k].t - rows[n - 1].t); tt += x;
            snprintf(x, sizeof(x), "%s%.3f", sep, rows[k].v[ax]); gg += x;
            snprintf(x, sizeof(x), "%s%.3f", sep, vb); bb += x;
            snprintf(x, sizeof(x), "%s%.3f", sep, va); aa += x;
        }
        // The change in its own direction, FROM the before version TO the current one ("Cornering smoothing Off -> Light"): the same
        // words the marker on the plot and the caption use (APP48: one direction everywhere).
        std::string label;
        for (auto& c : profile_changes(b, now_p)) label += (label.empty() ? "" : "; ") + c.name + (c.from.empty() ? std::string() : " " + c.from + " -> " + c.to);
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "axis", ax); cJSON_AddStringToObject(o, "change", label.c_str());
        cJSON_AddItemToObject(o, "t", cJSON_Parse(("[" + tt + "]").c_str())); cJSON_AddItemToObject(o, "game", cJSON_Parse(("[" + gg + "]").c_str()));
        cJSON_AddItemToObject(o, "before", cJSON_Parse(("[" + bb + "]").c_str())); cJSON_AddItemToObject(o, "after", cJSON_Parse(("[" + aa + "]").c_str()));
        r = rok(o); return true;
    }
    if (cmd == "motion_presets") {
        const PresetSet ps = loadPresets();
        const R14LinkStatus s = m_link.status(); const BoardView bv = view_of(s);
        const TrayState t = tray_state_of(s); const bool moving = (t == TrayState::Streaming || t == TrayState::Holding);
        gp::GameProfile prof; const bool hp = presetProfile(a, prof);
        const Settings& st = m_opt.settings;
        cJSON* o = cJSON_CreateObject();
        cJSON* l = cJSON_AddArrayToObject(o, "presets");
        const MotionPreset* act = find_preset(ps, st.motion_preset);
        for (const auto& p : ps.list) {
            cJSON* x = presetJson(p, s, bv, moving);
            cJSON_AddBoolToObject(x, "active", act == &p);
            cJSON_AddItemToArray(l, x);
        }
        cJSON* ac = cJSON_AddObjectToObject(o, "active");
        cJSON_AddStringToObject(ac, "name", st.motion_preset.c_str());
        cJSON_AddStringToObject(ac, "title", act ? act->title.c_str() : st.motion_preset.c_str());
        cJSON_AddBoolToObject(ac, "bench_only", st.motion_preset_bench);
        cJSON_AddBoolToObject(ac, "known", act != nullptr);
        {   // still as the preset left them? (a later change of strength, travel or the pose filter: "changed since")
            cJSON* d = cJSON_AddArrayToObject(ac, "changed_since");
            if (act) {
                char b[160];
                if (hp && prof.gain_milli != act->gain_milli) { snprintf(b, sizeof(b), "Motion strength %g %% (preset %g %%)", prof.gain_milli / 10.0, act->gain_milli / 10.0); cJSON_AddItemToArray(d, cJSON_CreateString(b)); }
                if (hp && prof.tune[2] != act->pose_lp_mhz) { snprintf(b, sizeof(b), "Pose filter %g Hz (preset %g Hz)", prof.tune[2] / 1000.0, act->pose_lp_mhz / 1000.0); cJSON_AddItemToArray(d, cJSON_CreateString(b)); }
                if (std::fabs(st.run_window_deg - act->run_window_deg) > 0.005) { snprintf(b, sizeof(b), "Arm travel %g deg (preset %g deg)", st.run_window_deg, act->run_window_deg); cJSON_AddItemToArray(d, cJSON_CreateString(b)); }
                if (st.lane_vmax != act->vmax || st.lane_w20 != act->w20 || st.lane_w100 != act->w100) cJSON_AddItemToArray(d, cJSON_CreateString("Speed cap (the preset file changed since it was applied)"));
            }
            cJSON_AddBoolToObject(ac, "matches", act && cJSON_GetArraySize(d) == 0);
        }
        cJSON_AddNumberToObject(ac, "lane_vmax", st.lane_vmax); cJSON_AddNumberToObject(ac, "lane_w20", st.lane_w20); cJSON_AddNumberToObject(ac, "lane_w100", st.lane_w100);
        cJSON_AddStringToObject(o, "profile_key", hp ? prof.key.c_str() : "");
        cJSON_AddStringToObject(o, "rig_load", bv.rig_load.c_str());
        cJSON_AddBoolToObject(o, "moving", moving);
        cJSON* pr = cJSON_AddArrayToObject(o, "problems"); for (const auto& x : ps.problems) cJSON_AddItemToArray(pr, cJSON_CreateString(x.c_str()));
        cJSON_AddStringToObject(o, "user_file", (m_opt.paths.data_dir + "\\motion_presets.json").c_str());
        cJSON_AddStringToObject(o, "note", "A preset is taken at the next Start: speed cap, pose filter, arm travel and motion strength of the game's settings.");
        r = rok(o); return true;
    }
    if (cmd == "boards_list") {
        const R14LinkStatus s = m_link.status();
        cJSON* o = cJSON_CreateObject(); cJSON* l = cJSON_AddArrayToObject(o, "boards");
        cJSON* b = cJSON_CreateObject(); cJSON_AddStringToObject(b, "kind", "r14"); cJSON_AddStringToObject(b, "name", "Rig controller (R14)");
        cJSON_AddBoolToObject(b, "supported", true); cJSON_AddBoolToObject(b, "connected", s.open && !s.port_lost); cJSON_AddBoolToObject(b, "simulated", s.simulated);
        cJSON_AddStringToObject(b, "port", s.port.c_str());
        cJSON_AddItemToArray(l, b);
        cJSON* mi = cJSON_CreateObject(); cJSON_AddStringToObject(mi, "kind", "mini"); cJSON_AddStringToObject(mi, "name", "Mini 6DOF");
        cJSON_AddBoolToObject(mi, "supported", false); cJSON_AddBoolToObject(mi, "connected", false);
        cJSON_AddStringToObject(mi, "note", "planned: not driven by this rig software yet; until then the Mini runs with the previous app (low priority)");
        cJSON_AddItemToArray(l, mi);
        // APP48: the approved identities and the R14s present (by USB identity; read-only, nothing opened)
        cJSON* ap = cJSON_AddArrayToObject(o, "approved");
        for (const auto& x : m_opt.settings.boards) { cJSON* y = cJSON_CreateObject(); cJSON_AddStringToObject(y, "name", x.name.c_str()); cJSON_AddStringToObject(y, "vid", x.vid.c_str());
                                                      cJSON_AddStringToObject(y, "pid", x.pid.c_str()); cJSON_AddStringToObject(y, "serial", x.serial.c_str()); cJSON_AddBoolToObject(y, "in_use", x.name == m_opt.settings.board_use);
                                                      cJSON_AddItemToArray(ap, y); }
        cJSON* pr = cJSON_AddArrayToObject(o, "present");
        std::vector<R14UsbPort> listed;
        if (jbool(a, "scan", true)) listed = r14_usb_list();
        { std::lock_guard<std::mutex> g(m_test_usb_lock); listed.insert(listed.end(), m_test_usb.begin(), m_test_usb.end()); }   // empty without test seams
        for (const auto& d : listed) {
            if (_stricmp(d.vid.c_str(), "303A") != 0) continue;   // ESP32-S3 USB-Serial-JTAG only (the R14); other serial devices are not listed
            cJSON* y = cJSON_CreateObject(); cJSON_AddStringToObject(y, "vid", d.vid.c_str()); cJSON_AddStringToObject(y, "pid", d.pid.c_str());
            cJSON_AddStringToObject(y, "serial", d.serial.c_str()); bool appr = false; for (const auto& x : m_opt.settings.boards) if (_stricmp(x.serial.c_str(), d.serial.c_str()) == 0) appr = true;
            cJSON_AddBoolToObject(y, "approved", appr); cJSON_AddItemToArray(pr, y);
        }
        cJSON_AddStringToObject(o, "mode", m_opt.settings.board_mode.c_str()); cJSON_AddStringToObject(o, "use", m_opt.settings.board_use.c_str());
        r = rok(o); return true;
    }
    return false;
}

// ── state verbs (core thread) ───────────────────────────────────────
bool EngineCore::rigHandle(const std::string& cmd, cJSON* a, Reply& r) {
    auto add_next = [this](cJSON* o) { cJSON* st = rigStateJson(); cJSON* nj = cJSON_GetObjectItem(st, "next");
                                       cJSON_AddStringToObject(o, "next", jstr(nj, "now", "")); cJSON_AddStringToObject(o, "after_home", jstr(nj, "after_home", ""));
                                       cJSON_AddStringToObject(o, "power_on", jstr(nj, "power_on", "")); cJSON_Delete(st); };
    const R14LinkStatus s0 = m_link.status();
    const BoardView bv = view_of(s0);
    const TrayState t = tray_state_of(s0);
    const bool moving = (t == TrayState::Streaming || t == TrayState::Holding);
    auto wait_op = [&](int ms) { for (int i = 0; i < ms / 10; ++i) { if (m_link.status().home_op != "busy") break; Sleep(10); } return m_link.status(); };
    auto board_gate = [&]() -> Reply {   // what every board-setting write needs
        if (!bv.connected) return refuse("The rig controller is not connected.", "Check its USB cable and power.");
        if (!bv.full) return refuse_code("FIRMWARE_TOO_OLD");
        if (moving) return refuse("The rig is following the game.", "Press STOP first: the rig controller takes its settings between runs.");
        if (bv.homing_pc || bv.homing_board) return refuse("The rig is homing.", "Wait for it to finish.");
        if (s0.state == "FAULT") { std::string e; m_link.faultClear(e); for (int i = 0; i < 100 && m_link.status().state == "FAULT"; ++i) Sleep(10); }
        wait_op(2000);   // a board settings read (COM:AUTOHOME? / COM:ESTOP?, housekeeping) still in hand: let it finish first
        Reply ok; ok.ok = true; return ok;
    };
    if (cmd == "rig_load_set") {
        const std::string v = jstr(a, "load", "");
        if (v != "loaded" && v != "unloaded") { r = rerr("BAD_ARGS", "load: \"loaded\" or \"unloaded\""); return true; }
        { Reply gte = board_gate(); if (!gte.ok) { r = gte; return true; } }
        std::string err;
        if (!m_link.autohomeSet({"LOAD " + v}, err)) { r = refuse("The rig controller did not take the rig setup: " + err + ".", "Try again."); return true; }
        const R14LinkStatus s = wait_op(3000);
        const std::string back = fieldv(s.autohome_line, "rig_load");
        if (back != v) { r = refuse("The rig controller did not confirm the rig setup (it reads back \"" + back + "\").", "Try again."); return true; }
        m_link.setRigLoad(r14wire::rig_load_of(v), 3000);
        m_log.write("rig", "rig setup stored on the board: %s (read back)", v.c_str());
        { std::lock_guard<std::mutex> g(m_rig.lock); ++m_rig.change; }
        cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "rig_load", v.c_str()); cJSON_AddBoolToObject(o, "on_board", true); r = rok(o); return true;
    }
    if (cmd == "home") {
        // {confirm: "below" | "above"} = the driver checked the arms by eye (the board's 42b BELOW / ABOVE); {stop_first: true} = stop following first.
        const std::string confirm = jstr(a, "confirm", "");
        if (!confirm.empty() && confirm != "below" && confirm != "above") { r = rerr("BAD_ARGS", "confirm: below or above"); return true; }
        bool mv = moving;
        if (mv && jbool(a, "stop_first", false)) {
            stopAll(StopKind::Stop, "api:home");
            const double wait_s = s0.stop_wait_live6_s > 0 ? s0.stop_wait_live6_s : 40.0;
            for (int i = 0; i < int(wait_s * 50) && mv; ++i) { Sleep(20); const TrayState t2 = tray_state_of(m_link.status()); mv = (t2 == TrayState::Streaming || t2 == TrayState::Holding); }
        }
        const R14LinkStatus s = m_link.status(); const BoardView b = view_of(s);
        if (!b.connected) { r = refuse("The rig controller is not connected.", "Check its USB cable and power."); return true; }
        if (!b.full) { r = refuse_code("FIRMWARE_TOO_OLD"); return true; }
        if (b.dry) { r = refuse_code("DRY_TEST_MODE"); return true; }
        if (b.power_off) { r = refuse("The motor power is off.", "Switch on the motor power supply first."); return true; }
        if (b.alarm_mask) { r = refuse(motor(b.alarm_axis) + " reports a motor driver alarm.", "Switch the motor power off and back on first."); return true; }
        if (b.rig_load != "loaded" && b.rig_load != "unloaded") { r = refuse_code("RIG_LOAD_UNSET"); return true; }
        if (mv) { r = refuse("The rig is following the game.", "Press STOP first."); return true; }
        if (b.homing_pc || b.homing_board) { r = refuse("The rig is already homing.", "Wait for it to finish."); return true; }
        if (b.gear_known && b.gear_confirmed == 0) { r = refuse_code("GEAR_NEVER_CONFIRMED"); return true; }
        std::string err;
        if (s.state == "FAULT") { m_link.faultClear(err); for (int i = 0; i < 100 && m_link.status().state == "FAULT"; ++i) Sleep(10); }
        // The sensor power as the builds require: homing needs it on (the board's own auto-home switches it on itself).
        if (b.field_good == 0) {
            if (!m_link.setField(true, err)) { r = refuse_code("FIELD_OFF"); return true; }
            for (int i = 0; i < 400; ++i) { const R14LinkStatus f = m_link.status(); if (f.field_op != "busy") break; Sleep(10); }
            if (m_link.status().field_op != "ok") { r = refuse_code("FIELD_OFF"); return true; }
        }
        m_link.setRigLoad(r14wire::rig_load_of(b.rig_load), 3000);
        const Settings& st = m_opt.settings;
        r14wire::Seek6Req q = r14wire::seek6_req_deg(63, 1, st.home_speed_dps, st.home_approach_dps, st.home_travel_deg, st.home_reps, st.home_timeout_s, st.home_far, 0);
        bool explicit_args = false;
        if (confirm == "below") { q.below_mask = 63; explicit_args = true; }
        if (confirm == "above") { q.above_mask = 63; explicit_args = true; }
        // Per motor (bit i = motor i), for a mixed start (some arms above their zone, some below): the arms not named are planned
        // by the board. Not with confirm.
        const int below_m = (int)jnum(a, "below_mask", 0), above_m = (int)jnum(a, "above_mask", 0);
        if (below_m || above_m) {
            if (!confirm.empty() || below_m < 0 || above_m < 0 || below_m > 63 || above_m > 63 || (below_m & above_m)) { r = rerr("BAD_ARGS", "below_mask / above_mask: 0..63, no motor in both, not with confirm"); return true; }
            q.below_mask = uint8_t(below_m); q.above_mask = uint8_t(above_m); explicit_args = true;
        }
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.home_by_pc = true; m_rig.homing_seen = true; m_rig.home_code.clear(); m_rig.home_raw.clear(); m_rig.home_ask = confirm;
          m_rig.want_follow = false; m_rig.board_lost = false; ++m_rig.change; }
        if (!m_link.homeAll(q, explicit_args, err)) {
            { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.homing_seen = false; }
            const std::string code = reason_code_in(err);
            r = code.empty() ? refuse("The rig controller could not start homing: " + err + ".", "Try again.") : refuse_code(code); return true;
        }
        m_log.write("rig", "homing started by the driver (rig %s%s): %s", b.rig_load.c_str(), confirm.empty() ? "" : (", confirmed " + confirm).c_str(), r14wire::seek6_req_text(q).c_str());
        // The board's (or the link's) first answer: refused (nothing moved) or running. Wait for it so the reply can say which.
        std::string op, msg, step; bool running = false;
        for (int i = 0; i < 400; ++i) {
            const R14LinkStatus x = m_link.status(); op = x.home_op; msg = x.home_op_msg; step = x.home_step;
            if (op != "busy") break;
            if (x.state == "HOMING" && (x.seek6.running() || x.drop.running() || step.find("run") != std::string::npos || step.find("RUN") != std::string::npos)) { running = true; break; }
            Sleep(10);
        }
        if (!running && op == "refused") {
            const R14LinkStatus x = m_link.status();
            const std::string code = (!x.guard_reason.empty() && guard_reason_like(x.guard_reason)) ? x.guard_reason : reason_code_in(msg);
            { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.homing_seen = false; m_rig.home_code = code.empty() ? "STATE" : code; m_rig.home_raw = msg; ++m_rig.change; }
            r = refuse_code(code.empty() ? "STATE" : code); return true;
        }
        bool then_follow; { std::lock_guard<std::mutex> g(m_rig.lock); then_follow = m_rig.settings.auto_follow && !m_rig.alarm_episode && b.rig_load != "unloaded"; }
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "homing", true); cJSON_AddBoolToObject(o, "then_follow", then_follow);
        cJSON_AddStringToObject(o, "confirm", confirm.c_str()); cJSON_AddStringToObject(o, "how", s.below_source.c_str());
        add_next(o); r = rok(o); return true;
    }
    if (cmd == "axis_test_start") { r = axisTestStart(a); return true; }
    if (cmd == "follow") {
        std::string why, fix, code;
        if (!bv.connected && !moving) { why = "The rig controller is not connected."; fix = "Check its USB cable and power."; }
        else if (!bv.full) code = "FIRMWARE_TOO_OLD";
        else if (!bv.dry && bv.power_off) { why = "The motor power is off."; fix = "Switch on the motor power supply."; }
        else if (!bv.dry && bv.alarm_mask) { why = motor(bv.alarm_axis) + " reports a motor driver alarm."; fix = "Switch the motor power off and back on first."; }
        else if (!bv.dry && bv.rig_load != "loaded" && bv.rig_load != "unloaded") code = "RIG_LOAD_UNSET";
        else if (bv.homing_pc || bv.homing_board) { why = "The rig is still homing."; fix = "Wait for it to finish."; }
        else if (!bv.dry && !bv.homed_all) code = "NEEDS_HOME";
        if (!code.empty()) { r = refuse_code(code); return true; }
        if (!why.empty()) { r = refuse(why, fix); return true; }
        if (!moving) {
            // A blocker the arm would be refused for (seen on the rig board: gear not confirmed -> Start looped in "Starting..."):
            // refused now with the blocker's own words, and nothing is wanted. Not refused, as before: board_fault (Start is its
            // designed way out: the arm clears the link's fault first), settings_not_accepted (Start re-sends the settings like
            // "Send settings again"), autohome_question (a question; the arm does not depend on the answer).
            cJSON* st = rigStateJson(); cJSON* bl = cJSON_GetObjectItem(st, "blockers");
            std::string bc, bt, bf;
            for (cJSON* x = bl ? bl->child : nullptr; x; x = x->next) {
                const std::string c = jstr(x, "code", "");
                if (c == "board_fault" || c == "settings_not_accepted" || c == "autohome_question") continue;
                bc = c; bt = jstr(x, "text", ""); bf = jstr(x, "fix", ""); break;
            }
            cJSON_Delete(st);
            if (!bc.empty()) { r = rerr("REFUSED", bt + (bf.empty() ? "" : " " + bf) + " [code: " + bc + "]"); return true; }
        }
        if (moving) { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = true; cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "following", true); add_next(o); r = rok(o); return true; }
        // Start also clears the count of runs the rig controller ended by itself (the driver decided to try again).
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = true; m_rig.last_stop_source.clear(); m_rig.stop_reason.clear(); m_rig.board_end_t.clear(); ++m_rig.change; }
        Reply x = rigArm();
        if (!x.ok) { const std::string c2 = reason_code_in(x.error); r = refuse("Could not start following: " + (c2.empty() ? x.error : reason_text(c2)), "The rig software tries again every few seconds; STOP cancels."); return true; }
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "following", true); add_next(o); r = rok(o); return true;
    }
    if (cmd == "drives_recheck") {
        // APP48: no MOCK: the board's drive lines are read again now (R14:STATUS) and its auto-home state; nothing is changed.
        std::string err; const bool ok = m_link.readHall(err);
        if (ok) Sleep(300);
        if (bv.full && !moving) { std::string e2; m_link.autohomeRead(e2); }
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "read", ok); cJSON_AddStringToObject(o, "error", ok ? "" : err.c_str());
        const R14LinkStatus s = m_link.status(); cJSON_AddNumberToObject(o, "alarm_lines", s.hall.ok ? s.hall.alarms : -1);
        add_next(o); r = rok(o); return true;
    }
    if (cmd == "profile_resend") {
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = true; ++m_rig.change; }
        if (moving) { stopAll(StopKind::Stop, "profile resend"); std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = true; m_rig.stop_reason.clear(); m_rig.last_arm_try = 0; }
        for (int i = 0; i < 400; ++i) { const TrayState t2 = tray_state_of(m_link.status()); if (t2 != TrayState::Streaming && t2 != TrayState::Holding) break; Sleep(20); }
        Reply x = rigArm();
        if (!x.ok) { r = refuse("Could not send the settings: " + x.error + ".", "The rig software tries again every few seconds."); return true; }
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "sent", true); r = rok(o); return true;
    }
    if (cmd == "autohome_offer") {
        // APP48: the first-run question "Home by itself when the motor power is switched on: turn on?" (ON from the app side, but
        // a blank board never moves: docs/R14_FIRMWARE_BEHAVIOUR.md). yes: the board's PARAMS (the rig's homing values) + POWER 1, read back; later: asked no more.
        const std::string ans = jstr(a, "answer", "");
        if (ans != "yes" && ans != "later") { r = rerr("BAD_ARGS", "answer: yes or later"); return true; }
        if (ans == "later") { { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.offer = "later"; ++m_rig.change; } m_rig.save(); cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "answer", "later"); add_next(o); r = rok(o); return true; }
        { Reply gte = board_gate(); if (!gte.ok) { r = gte; return true; } }
        const Settings& st = m_opt.settings; std::string err;
        char params[160]; snprintf(params, sizeof(params), "PARAMS %ld %ld %ld %d %d%s", lround(st.home_speed_dps * 1000), lround(st.home_approach_dps * 1000), lround(st.home_travel_deg * 1000),
                                   st.home_reps, st.home_timeout_s, st.home_far ? " FAR" : "");
        if (!m_link.autohomeSet({params, "POWER 1"}, err)) { r = refuse("The rig controller did not take the setting: " + err + ".", "Try again."); return true; }
        const R14LinkStatus s = wait_op(3000);
        if (fieldv(s.autohome_line, "on_power") != "1") { r = refuse("The rig controller did not confirm \"home by itself\" (read back off).", "Try again."); return true; }
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.offer = "yes"; ++m_rig.change; }
        m_rig.save();
        m_log.write("rig", "auto-home on motor power-on switched ON on the board (the driver's answer to the first-run question; read back)");
        cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "answer", "yes"); cJSON_AddBoolToObject(o, "auto_home_power", true); add_next(o); r = rok(o); return true;
    }
    if (cmd == "gear_confirm") {
        const int gear = (int)jnum(a, "gear", 0);
        if (gear != 1 && gear != 2) { r = rerr("BAD_ARGS", "gear: 1 or 2"); return true; }
        { Reply gte = board_gate(); if (!gte.ok) { r = gte; return true; } }
        std::string err;
        if (bv.gear != gear) { r = refuse("The drives' gear on the rig controller is " + std::to_string(bv.gear) + ", not " + std::to_string(gear) + ".", "Confirm the gear the rig controller reports (it is set with the full app)."); return true; }
        if (!m_link.setGear(gear, true, err)) { r = refuse("The rig controller did not take the confirmation: " + err + ".", "Try again."); return true; }
        for (int i = 0; i < 300; ++i) { const R14LinkStatus x = m_link.status(); if (x.gear_confirmed == gear) break; Sleep(10); }
        const bool ok = m_link.status().gear_confirmed == gear;
        cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "gear_confirmed", m_link.status().gear_confirmed); cJSON_AddBoolToObject(o, "ok", ok); r = ok ? rok(o) : (cJSON_Delete(o), refuse("The confirmation was not read back.", "Try again.")); return true;
    }
    if (cmd == "pause_resume") {
        std::string err;
        if (!m_link.estopResume(err)) { r = refuse("Nothing to resume: " + err + ".", ""); return true; }
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "requested", true); r = rok(o); return true;
    }
    if (cmd == "pause_calibrate") {
        { Reply gte = board_gate(); if (!gte.ok) { r = gte; return true; } }
        std::string err;
        if (!m_link.estopCal(err)) { r = refuse("The rig controller did not take the calibration request: " + err + ".", ""); return true; }
        wait_op(3000);
        cJSON* o = cJSON_CreateObject(); cJSON_AddBoolToObject(o, "requested", true);
        cJSON_AddStringToObject(o, "next", "Pause about 20 times while the rig follows a game, then press and release the Pause button once more: the rig controller re-finds home and measures its gate delay (ESTOP:CAL in the logs).");
        r = rok(o); return true;
    }
    if (cmd == "board_approve" || cmd == "board_forget") {
        const std::string serial = jstr(a, "serial", ""), name = jstr(a, "name", "rig");
        if (serial.empty() || serial.size() > 64) { r = rerr("BAD_ARGS", "serial: the USB serial number shown in boards_list"); return true; }
        Settings& st = const_cast<Settings&>(m_opt.settings);
        if (cmd == "board_forget") {
            const size_t n0 = st.boards.size();
            st.boards.erase(std::remove_if(st.boards.begin(), st.boards.end(), [&](const Settings::BoardId& b) { return _stricmp(b.serial.c_str(), serial.c_str()) == 0; }), st.boards.end());
            std::string e; save_settings(m_opt.paths.settings_file, st, e);
            if (s0.port.find(serial) != std::string::npos) { m_board_wanted.store(false); m_link.close(); }
            cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "removed", double(n0 - st.boards.size())); r = rok(o); return true;
        }
        if (name != "rig" && name != "spare") { r = rerr("BAD_ARGS", "name: rig or spare"); return true; }
        R14UsbPort found; bool have = false;
        for (const auto& d : r14_usb_list()) if (_stricmp(d.serial.c_str(), serial.c_str()) == 0 && _stricmp(d.vid.c_str(), "303A") == 0) { found = d; have = true; }
        if (!have) { r = refuse_code("BOARD_NOT_PRESENT"); return true; }
        Settings::BoardId id; id.name = name; id.vid = found.vid; id.pid = found.pid; id.serial = found.serial;
        st.boards.erase(std::remove_if(st.boards.begin(), st.boards.end(), [&](const Settings::BoardId& b) { return b.name == name; }), st.boards.end());
        st.boards.push_back(id);
        std::string e; if (!save_settings(m_opt.paths.settings_file, st, e)) { r = rerr("INTERNAL", "settings: " + e); return true; }
        m_log.write("board", "approved by the owner: %s = USB %s:%s serial %s", name.c_str(), id.vid.c_str(), id.pid.c_str(), id.serial.c_str());
        cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "name", name.c_str()); cJSON_AddStringToObject(o, "serial", id.serial.c_str()); r = rok(o); return true;
    }
    if (cmd == "rig_settings_set") {
        if (!a) { r = rerr("BAD_ARGS", "rig_settings_set {auto_start, auto_follow, notify, keep_awake: bool; BOARD: auto_home_power, auto_home_boot: bool, silence_s: 0 | 0.5..600, pause_way: fast|full (build 47c), pause_mode: rehome|ramp|wait|stop; ENGINE: run_window_deg: 1..the board's travel limit}"); return true; }
        bool auto_start_changed = false, as = false; int n = 0;
        std::vector<std::string> board_tails; long home_after_ms = -1; std::string pause_mode, pause_way;
        if (cJSON* v = cJSON_GetObjectItem(a, "run_window_deg")) {
            // The arm travel a game run may use: an engine setting (engine_settings.json), taken at the next Start, so between runs
            // only like the board's settings.
            if (!cJSON_IsNumber(v)) { r = rerr("BAD_ARGS", "run_window_deg: a number of degrees"); return true; }
            if (moving) { r = refuse("The rig is following the game.", "Press STOP first: the arm travel is taken at the next Start."); return true; }
            const RunWindow w = run_window(s0, v->valuedouble);
            char lim[200];
            snprintf(lim, sizeof(lim), "The arm travel allowed while following must be between 1 and %g degrees%s.", w.max_deg,
                     w.known ? " (the rig controller's travel limit at its gear)" : "");
            if (!(v->valuedouble >= kRunWindowDegMin && v->valuedouble <= w.max_deg)) { r = refuse(lim, "Choose a value in that range."); return true; }
            Settings& st = const_cast<Settings&>(m_opt.settings);
            const double old = st.run_window_deg;
            st.run_window_deg = std::round(v->valuedouble * 100.0) / 100.0;
            std::string e; if (!save_settings(m_opt.paths.settings_file, st, e)) { st.run_window_deg = old; r = rerr("INTERNAL", "settings: " + e); return true; }
            m_log.write("rig", "arm travel while following: %.2f -> %.2f deg (taken at the next Start)", old, st.run_window_deg);
            ++n;
        }
        {
            std::lock_guard<std::mutex> g(m_rig.lock);
            RigSettings& S = m_rig.settings;
            struct K { const char* k; bool* v; } ks[] = {{"auto_start", &S.auto_start}, {"auto_follow", &S.auto_follow}, {"notify", &S.notify}, {"keep_awake", &S.keep_awake}};
            for (cJSON* it = a->child; it; it = it->next) {
                bool known = !strcmp(it->string, "run_window_deg");   // taken above
                if (!strcmp(it->string, "silence_s")) {
                    known = true;
                    if (!cJSON_IsNumber(it) || !(it->valuedouble == 0 || (it->valuedouble >= 0.5 && it->valuedouble <= 600))) { r = rerr("BAD_ARGS", "silence_s: 0 (never) or 0.5..600 seconds"); return true; }
                    home_after_ms = lround(it->valuedouble * 1000.0);
                }
                if (!strcmp(it->string, "auto_home_power") || !strcmp(it->string, "auto_home_boot")) {
                    known = true;
                    if (!cJSON_IsBool(it)) { r = rerr("BAD_ARGS", std::string(it->string) + ": true or false"); return true; }
                    board_tails.push_back(std::string(!strcmp(it->string, "auto_home_power") ? "POWER " : "BOOT ") + (cJSON_IsTrue(it) ? "1" : "0"));
                }
                if (!strcmp(it->string, "pause_mode")) {
                    known = true;
                    const std::string pm = cJSON_IsString(it) ? it->valuestring : "";
                    if (pm != "rehome" && pm != "ramp" && pm != "wait" && pm != "stop") { r = rerr("BAD_ARGS", "pause_mode: rehome, ramp, wait or stop"); return true; }
                    pause_mode = pm;
                }
                if (!strcmp(it->string, "pause_way")) {   // build 47c: the re-reference after a pause: fast (default) or full (build 47's)
                    known = true;
                    const std::string pw = cJSON_IsString(it) ? it->valuestring : "";
                    if (pw != "fast" && pw != "full") { r = rerr("BAD_ARGS", "pause_way: fast or full"); return true; }
                    pause_way = pw;
                }
                for (auto& k : ks) if (!strcmp(it->string, k.k)) {
                    known = true;
                    if (!cJSON_IsBool(it)) { r = rerr("BAD_ARGS", std::string(k.k) + ": true or false"); return true; }
                    *k.v = cJSON_IsTrue(it); ++n;
                    if (!strcmp(k.k, "auto_start")) { auto_start_changed = true; as = *k.v; }
                }
                if (!known) { r = rerr("BAD_ARGS", std::string("unknown setting ") + it->string); return true; }
            }
            ++m_rig.change;
        }
        if (!board_tails.empty() || home_after_ms >= 0 || !pause_mode.empty() || !pause_way.empty()) {
            Reply gte = board_gate(); if (!gte.ok) { r = gte; return true; }
            std::string err;
            if (!board_tails.empty()) {
                // switching auto-home on also stores the homing values it uses (else the board refuses PARAMS_UNSET at the trigger)
                for (const auto& t2 : board_tails) if (t2 == "POWER 1" || t2 == "BOOT 1") {
                    const Settings& st = m_opt.settings; char p2[160];
                    snprintf(p2, sizeof(p2), "PARAMS %ld %ld %ld %d %d%s", lround(st.home_speed_dps * 1000), lround(st.home_approach_dps * 1000), lround(st.home_travel_deg * 1000), st.home_reps, st.home_timeout_s, st.home_far ? " FAR" : "");
                    board_tails.insert(board_tails.begin(), p2); break;
                }
                if (!m_link.autohomeSet(board_tails, err)) { r = refuse("The rig controller did not take the setting: " + err + ".", "Try again."); return true; }
                wait_op(3000); ++n;
            }
            if (home_after_ms >= 0) { if (!m_link.homeAfterSet(home_after_ms, err)) { r = refuse("The rig controller did not take the silence time: " + err + ".", "Try again."); return true; } wait_op(3000); ++n; }
            if (!pause_mode.empty()) { if (!m_link.estopSet(pause_mode, -1, -1, err)) { r = refuse("The rig controller did not take the pause setting: " + err + ".", "Try again."); return true; } wait_op(3000); ++n; }
            if (!pause_way.empty()) {
                if (!m_link.estopFast(pause_way, err)) { r = refuse("The rig controller did not take the re-reference setting: " + err + ".", "Try again."); return true; }
                wait_op(3000); m_link.estopRead(err); wait_op(3000); ++n;
            }
            { std::lock_guard<std::mutex> g(m_rig.lock); if (std::find(board_tails.begin(), board_tails.end(), "POWER 1") != board_tails.end()) m_rig.offer = "yes"; }
        }
        if (auto_start_changed) autostartSet(as);   // a dry-run record until the install writes the startup entry (M5)
        m_rig.save();
        m_log.write("rig", "settings changed (%d)", n);
        r = rok(rigStateJson()); return true;
    }
    if (cmd == "motion_preset_apply" || cmd == "motion_preset_clear") {
        // A motion preset (engine_presets.h): taken at the next Start, never while following; no restart of the rig software. The
        // values go through the checks they get one by one today: the lane rules through the session recipe's LIVE bounds (and again
        // in the link at every arm), the arm travel through the board's travel limit (as rig_settings_set), the strength and pose
        // filter through the game profile's check (gp::refusal, as profile_set) and the profile digest handshake at the next arm.
        if (moving || m_rig.arming) { r = refuse("The rig is following the game.", "Press STOP first: a motion preset is taken at the next Start."); return true; }
        Settings& st = const_cast<Settings&>(m_opt.settings);
        if (cmd == "motion_preset_clear") {
            const Settings old = st;
            st.motion_preset.clear(); st.motion_preset_bench = false; st.lane_vmax = st.lane_w20 = st.lane_w100 = 0;
            std::string e; if (!save_settings(m_opt.paths.settings_file, st, e)) { st = old; r = rerr("INTERNAL", "settings: " + e); return true; }
            m_link.setLaneRates(0, 0, 0);
            m_log.write("rig", "motion preset cleared (was %s): the session recipe's lane rules at the next Start; strength, pose filter and arm travel stay as they are",
                        old.motion_preset.empty() ? "(none)" : old.motion_preset.c_str());
            { std::lock_guard<std::mutex> g(m_rig.lock); ++m_rig.change; }
            cJSON* o = cJSON_CreateObject(); cJSON_AddStringToObject(o, "cleared", old.motion_preset.c_str()); r = rok(o); return true;
        }
        const std::string name = jstr(a, "name", "");
        const PresetSet ps = loadPresets();
        const MotionPreset* pp = find_preset(ps, name);
        if (!pp) { r = rerr("BAD_ARGS", "no motion preset named \"" + name + "\" (motion_presets lists them)"); return true; }
        const MotionPreset p = *pp;
        if (p.bench_only && bv.rig_load != "unloaded") {
            r = refuse("\"" + p.title + "\" is for bare arms on the bench only (" + p.bench_why + "), and the rig setup is " +
                       (bv.rig_load == "loaded" ? std::string("\"platform mounted\"") : std::string("not known as \"arms bare (bench test)\"")) + ".",
                       "It can be chosen only while the rig setup is \"arms bare (bench test)\" (Rig page).");
            return true;
        }
        const RunWindow w = run_window(s0, p.run_window_deg);
        if (p.run_window_deg > w.max_deg) { char b[200]; snprintf(b, sizeof(b), "Its arm travel (%g degrees) is over the rig controller's travel limit at its gear (%g degrees).", p.run_window_deg, w.max_deg); r = refuse(b, "Choose another preset."); return true; }
        {   // the session recipe's lane bounds again (the file may have changed since the list was read)
            std::string why; MotionPreset q = p; q.bench_only = false;
            if (preset_check(q, sessionLaneBounds(), why)) { r = refuse("The preset's values are outside today's bounds: " + why + ".", ""); return true; }
        }
        gp::GameProfile prof;
        if (!presetProfile(a, prof)) { r = rerr("BAD_ARGS", "no such game profile ({key}; none active)"); return true; }
        gp::GameProfile q = prof; q.gain_milli = p.gain_milli; q.tune[2] = p.pose_lp_mhz;
        { std::string d; if (const char* no = gp::refusal(q, &d)) { r = refuse(std::string("The rig controller would not take these values (") + no + ": " + d + ").", "Choose another preset."); return true; } }
        const std::string before = gp::to_json(prof);
        std::string err;
        if (!m_profiles.put(q, err)) { r = rerr("REFUSED", "the rig controller would not take these values: " + err); return true; }
        const Settings old = st;
        st.run_window_deg = p.run_window_deg; st.motion_preset = p.name; st.motion_preset_bench = p.bench_only;
        st.lane_vmax = p.vmax; st.lane_w20 = p.w20; st.lane_w100 = p.w100;
        if (!save_settings(m_opt.paths.settings_file, st, err)) {   // nothing half-applied: the profile back as it was
            st = old; std::string e2; m_profiles.put(prof, e2);
            r = rerr("INTERNAL", "settings: " + err); return true;
        }
        if (!m_profiles.save(q.game_id, err)) m_log.write("profile", "save %s: %s", q.key.c_str(), err.c_str());
        m_link.setLaneRates(p.vmax, p.w20, p.w100);
        // the words of what changed (as the Feel page names them)
        const LaneBounds lb = sessionLaneBounds();
        const bool gk = s0.ppd_milli == 1388889 || s0.ppd_milli == 694444; const double ppd = gk ? double(s0.ppd_milli) / 1000.0 : 1388.889;
        const int old_vmax = old.lane_vmax ? old.lane_vmax : (lb.ok ? lb.live.vmax : 0);
        std::vector<std::string> chg; char b[160];
        if (old_vmax != p.vmax) { snprintf(b, sizeof(b), "Speed cap %.0f -> %.0f deg/s", old_vmax / ppd, p.vmax / ppd); chg.push_back(b); }
        if (prof.tune[2] != p.pose_lp_mhz) { snprintf(b, sizeof(b), "Pose filter %g -> %g Hz", prof.tune[2] / 1000.0, p.pose_lp_mhz / 1000.0); chg.push_back(b); }
        if (std::fabs(old.run_window_deg - p.run_window_deg) > 0.005) { snprintf(b, sizeof(b), "Arm travel %g -> %g deg", old.run_window_deg, p.run_window_deg); chg.push_back(b); }
        if (prof.gain_milli != p.gain_milli) { snprintf(b, sizeof(b), "Motion strength %g -> %g %%", prof.gain_milli / 10.0, p.gain_milli / 10.0); chg.push_back(b); }
        {   // the profile part is a step of the game's undo (strength, pose filter); the speed cap and arm travel come with the next preset
            std::lock_guard<std::mutex> gg(m_rig.lock);
            m_rig.undoPush(q.key, before, "Undo the motion preset " + p.title + ": put back the strength and pose filter (" + profile_summary(before) + ")", "preset");
            ++m_rig.change;
        }
        uint32_t ag; { std::lock_guard<std::mutex> gg(m_info_lock); ag = m_active_game; }
        if (ag == q.game_id) { syncPluginTiming(q.game_id); m_link.setProfile(profileArm(q.game_id)); }   // the digest handshake at the next arm
        std::string cl; for (auto& c : chg) cl += (cl.empty() ? "" : "; ") + c;
        m_log.write("rig", "motion preset %s applied to %s (taken at the next Start): lane vmax %d w20 %d w100 %d, pose filter %d mHz, arm travel %.2f deg, strength %d per mille%s | %s",
                    p.name.c_str(), q.key.c_str(), p.vmax, p.w20, p.w100, p.pose_lp_mhz, p.run_window_deg, p.gain_milli, p.bench_only ? " (BENCH ONLY)" : "", cl.empty() ? "nothing changed" : cl.c_str());
        cJSON* o = cJSON_CreateObject();
        cJSON_AddItemToObject(o, "preset", presetJson(p, m_link.status(), view_of(m_link.status()), false));
        cJSON_AddStringToObject(o, "profile_key", q.key.c_str());
        cJSON_AddStringToObject(o, "digest", r14wire::hex8(gp::digest(q)).c_str());
        cJSON* ca = cJSON_AddArrayToObject(o, "changes"); for (auto& c : chg) cJSON_AddItemToArray(ca, cJSON_CreateString(c.c_str()));
        cJSON_AddStringToObject(o, "next", "Taken at the next Start.");
        r = rok(o); return true;
    }
    if (cmd == "profile_set" || cmd == "profile_reset" || cmd == "profile_undo") {
        gp::GameProfile p; bool found = false;
        cJSON* g = a ? cJSON_GetObjectItem(a, "game") : nullptr; const char* key = jstr(a, "key", nullptr);
        if (cJSON_IsNumber(g)) found = m_profiles.get(uint16_t(g->valueint), p);
        else if (key) found = m_profiles.getByKey(key, p);
        else { uint32_t ag; { std::lock_guard<std::mutex> gg(m_info_lock); ag = m_active_game; } found = ag && m_profiles.get(uint16_t(ag), p); }
        if (!found) { r = rerr("BAD_ARGS", "no such profile ({game} or {key}; none active)"); return true; }
        const std::string before = gp::to_json(p);
        std::string what = jstr(a, "what", "");
        if (cmd == "profile_undo") {
            std::string prev, pw;
            { std::lock_guard<std::mutex> gg(m_rig.lock); RigModel::UndoStep u; if (m_rig.undoPop(p.key, u)) { prev = u.json; pw = u.what; } }   // the newest step; the one before it becomes the top
            if (prev.empty()) { r = refuse("There is nothing to undo for " + p.name + ".", ""); return true; }
            std::string err; gp::GameProfile q;
            if (!gp::from_json(prev, q, err)) { r = rerr("INTERNAL", "undo: " + err); return true; }
            p = q; what = "undo: " + pw;
        } else if (cmd == "profile_reset") {
            gp::GameProfile d; gameDefaultProfile(p.game_id, p.key, p.name, d);   // its game package's default (engine_games.cpp)
            d.plugin_params = p.plugin_params; p = d;
            if (what.empty()) what = "reset to the defaults";
        } else {
            if (const char* from = jstr(a, "copy_from", nullptr)) {
                gp::GameProfile src;
                if (!m_profiles.getByKey(from, src)) { r = rerr("BAD_ARGS", std::string("copy_from: no profile ") + from); return true; }
                p.preset = src.preset; p.gain_milli = src.gain_milli; p.lim_mpct = src.lim_mpct; p.in_lp_mhz = src.in_lp_mhz;
                memcpy(p.tune, src.tune, sizeof(p.tune)); p.tilt_level = src.tilt_level; p.tilt_levels = src.tilt_levels;
                memcpy(p.cueax_gain, src.cueax_gain, sizeof(p.cueax_gain)); memcpy(p.cueax_lp, src.cueax_lp, sizeof(p.cueax_lp));
                p.wash_custom = src.wash_custom; p.wash = src.wash; p.verified = false;
                p.note = "settings copied from " + src.name + " (not tested on the rig yet)";
                if (what.empty()) what = "settings copied from " + src.name;
            }
            if (cJSON* v = cJSON_GetObjectItem(a, "gain_milli")) { if (!cJSON_IsNumber(v)) { r = rerr("BAD_ARGS", "gain_milli: number"); return true; } p.gain_milli = (int32_t)std::lround(v->valuedouble); }
            if (cJSON* v = cJSON_GetObjectItem(a, "tilt_level")) { if (!cJSON_IsNumber(v)) { r = rerr("BAD_ARGS", "tilt_level: number"); return true; } p.tilt_level = v->valueint; }
            // Seat tilt (tilt coordination, COM:TILT; reports/tilt-coordination-20261206.md): its speed, its share of braking / cornering
            // and the split, within the app's tilt caps (r14wire SixBounds: k <= 150, rate <= 6000 mdeg/s; the firmware allows more).
            {
                struct T { const char* k; int32_t* v; int lo, hi; const char* words; } ts[] = {
                    {"tilt_rate_mdps", &p.tilt_rate_mdps, 500, 6000, "tilt_rate_mdps: 500..6000 (milli-degrees a second)"},
                    {"tilt_k_surge_milli", &p.tilt_k_surge, 0, 150, "tilt_k_surge_milli: 0..150 (share of braking / accelerating)"},
                    {"tilt_k_sway_milli", &p.tilt_k_sway, 0, 150, "tilt_k_sway_milli: 0..150 (share of cornering)"},
                    {"tilt_lp_mhz", &p.tilt_lp_mhz, 100, 5000, "tilt_lp_mhz: 100..5000 (what counts as sustained)"}};
                for (auto& t2 : ts) if (cJSON* v = cJSON_GetObjectItem(a, t2.k)) {
                    if (!cJSON_IsNumber(v) || v->valuedouble != std::floor(v->valuedouble) || v->valueint < t2.lo || v->valueint > t2.hi) { r = rerr("BAD_ARGS", t2.words); return true; }
                    *t2.v = v->valueint;
                }
            }
            if (cJSON* v = cJSON_GetObjectItem(a, "verified")) { if (!cJSON_IsBool(v)) { r = rerr("BAD_ARGS", "verified: bool"); return true; } p.verified = cJSON_IsTrue(v); }
            // APP48 (builds 44 / 46): the per-profile timing: per game frame or a fixed tick (250 / 500 per second), play-out, send cap.
            if (cJSON* v = cJSON_GetObjectItem(a, "cue_mode")) {
                const std::string m = cJSON_IsString(v) ? v->valuestring : "";
                if (m != "per_frame" && m != "fixed_tick") { r = rerr("BAD_ARGS", "cue_mode: per_frame or fixed_tick"); return true; }
                p.cue_mode = m == "fixed_tick" ? gp::CUE_FIXED_TICK : gp::CUE_PER_FRAME;
            }
            if (cJSON* v = cJSON_GetObjectItem(a, "tick_hz")) { if (!cJSON_IsNumber(v) || (v->valueint != 250 && v->valueint != 500)) { r = rerr("BAD_ARGS", "tick_hz: 250 or 500"); return true; } p.tick_hz = v->valueint; }
            if (cJSON* v = cJSON_GetObjectItem(a, "playout")) { if (!cJSON_IsBool(v)) { r = rerr("BAD_ARGS", "playout: bool"); return true; } p.playout = cJSON_IsTrue(v); }
            if (cJSON* v = cJSON_GetObjectItem(a, "send_cap")) { if (!cJSON_IsNumber(v) || v->valueint < 50 || v->valueint > 1000) { r = rerr("BAD_ARGS", "send_cap: 50..1000"); return true; } p.send_cap = v->valueint; }
            if (p.playout && p.cue_mode != gp::CUE_FIXED_TICK) { r = rerr("BAD_ARGS", "playout needs cue_mode fixed_tick"); return true; }
            if (cJSON* pp = cJSON_GetObjectItem(a, "plugin_param")) {   // {name, value}: iRacing rate_mode / grav_mode, the AC full scales ...
                const char* nm = jstr(pp, "name", nullptr); cJSON* vv = cJSON_GetObjectItem(pp, "value");
                if (!nm || !cJSON_IsNumber(vv) || !p.plugin_params.count(nm)) { r = rerr("BAD_ARGS", "plugin_param: {name (an existing parameter of this game), value}"); return true; }
                p.plugin_params[nm] = float(vv->valuedouble);
            }
            const int ax = (int)jnum(a, "axis", -1);
            const bool per_axis = cJSON_GetObjectItem(a, "axis_gain_milli") || cJSON_GetObjectItem(a, "axis_lp_mhz") || cJSON_GetObjectItem(a, "axis_wash_hp_mhz") || jbool(a, "axis_reset", false);
            if (per_axis) {
                if (ax < 0 || ax > 5) { r = rerr("BAD_ARGS", "axis: 0..5 (surge sway heave roll pitch yaw)"); return true; }
                if (jbool(a, "axis_reset", false)) {
                    p.cueax_gain[ax] = 1000; p.cueax_lp[ax] = -1;
                    if (p.wash_custom) { const r14::CueWash pre = r14::cuewash::of_preset(p.preset); p.wash.hp_mhz[ax] = pre.hp_mhz[ax]; p.wash.lp_mhz[ax] = pre.lp_mhz[ax]; }
                }
                if (cJSON* v = cJSON_GetObjectItem(a, "axis_gain_milli")) p.cueax_gain[ax] = (int32_t)std::lround(v->valuedouble);
                if (cJSON* v = cJSON_GetObjectItem(a, "axis_lp_mhz")) p.cueax_lp[ax] = (int32_t)std::lround(v->valuedouble);
                if (cJSON* v = cJSON_GetObjectItem(a, "axis_wash_hp_mhz")) {
                    if (!p.wash_custom) { p.wash = gp::wash_in_force(p); p.wash.set = true; p.wash_custom = true; }
                    p.wash.hp_mhz[ax] = (int32_t)std::lround(v->valuedouble);
                }
            }
            if (what.empty()) what = "your change";
        }
        std::string err;
        if (!m_profiles.put(p, err)) { r = rerr("REFUSED", "the rig controller would not take these values: " + err); return true; }
        if (!m_profiles.save(p.game_id, err)) m_log.write("profile", "save %s: %s", p.key.c_str(), err.c_str());
        // A plugin parameter reaches the active plugin at once (the activation hook restores them all at the next activation).
        if (cJSON* pp = a ? cJSON_GetObjectItem(a, "plugin_param") : nullptr) if (m_plugins.activeGame() == p.game_id) m_plugins.setParam(jstr(pp, "name", ""), float(jnum(pp, "value", 0)));
        std::vector<ProfChange> chg;
        { gp::GameProfile b0; std::string e2; if (gp::from_json(before, b0, e2)) chg = profile_changes(b0, p); }
        if (cmd != "profile_undo") {
            const bool copy = jstr(a, "copy_from", nullptr) != nullptr, reset = cmd == "profile_reset";
            std::string label;
            if (copy) label = "Undo the copy: put back all of " + p.name + "'s settings";
            else if (reset) label = "Undo the reset: put back all of " + p.name + "'s settings";
            else {
                label = "Undo: ";
                for (size_t k = 0; k < chg.size() && k < 3; ++k) label += (k ? "; " : "") + chg[k].name + (chg[k].from.empty() ? std::string() : " " + chg[k].to + " -> " + chg[k].from);
                if (chg.empty()) label += "your change";
            }
            std::lock_guard<std::mutex> gg(m_rig.lock); m_rig.undoPush(p.key, before, label, copy ? "copy" : reset ? "reset" : "one");
        }
        uint32_t ag; { std::lock_guard<std::mutex> gg(m_info_lock); ag = m_active_game; }
        bool restarted = false;
        if (ag == p.game_id) {
            syncPluginTiming(p.game_id);
            m_link.setProfile(profileArm(p.game_id));
            if (moving) {
                stopAll(StopKind::Stop, "profile change");
                std::lock_guard<std::mutex> gg(m_rig.lock);
                m_rig.want_follow = true; m_rig.last_stop_source.clear(); m_rig.stop_reason.clear(); m_rig.last_arm_try = 0; m_rig.applying_until = qpc_seconds() + 10.0; restarted = true;
            }
        }
        { std::lock_guard<std::mutex> gg(m_rig.lock); ++m_rig.change; }
        m_log.write("profile", "%s %s (rev %llu)%s", cmd.c_str(), p.key.c_str(), (unsigned long long)m_profiles.rev(p.game_id), restarted ? ", run re-armed" : "");
        cJSON* o = cJSON_CreateObject();
        cJSON_AddItemToObject(o, "profile", cJSON_Parse(gp::to_json(p).c_str()));
        cJSON_AddBoolToObject(o, "rearmed", restarted);
        cJSON_AddStringToObject(o, "what", what.c_str());
        cJSON_AddStringToObject(o, "digest", r14wire::hex8(gp::digest(p)).c_str());
        {
            cJSON* cl = cJSON_AddArrayToObject(o, "changes");
            for (auto& c : chg) cJSON_AddItemToArray(cl, cJSON_CreateString(c.from.empty() ? c.name.c_str() : (c.name + " " + c.from + " -> " + c.to).c_str()));
            cJSON_AddNumberToObject(o, "changed", (double)chg.size());
        }
        {
            cJSON* bj = cJSON_Parse(before.c_str()); cJSON* bc = bj ? cJSON_GetObjectItem(bj, "cue") : nullptr;
            cJSON* bo = cJSON_AddObjectToObject(o, "before");
            cJSON_AddNumberToObject(bo, "gain_milli", jnum(bc, "gain_milli", 0));
            cJSON_AddNumberToObject(bo, "tilt_level", jnum(bc ? cJSON_GetObjectItem(bc, "tilt") : nullptr, "level", 0));
            if (bj) cJSON_Delete(bj);
        }
        r = rok(o); return true;
    }
    if (cmd == "logs_export") {
        SYSTEMTIME st; GetLocalTime(&st);
        char nm[64]; snprintf(nm, sizeof(nm), "support-%04d%02d%02d-%02d%02d%02d", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
        fs::path base;
        { const std::string ov = getenv_str("STEWART_EXPORT_DIR"); if (!ov.empty()) base = fs::path(widen(ov)); }
        if (base.empty()) {
            PWSTR docs = nullptr;
            if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &docs)) && docs) base = fs::path(docs) / L"6DOF Rig support";
            CoTaskMemFree(docs);
        }
        if (base.empty()) base = fs::path(widen(m_opt.paths.data_dir)) / L"exports";
        const fs::path dir = base / widen(nm);
        std::error_code ec; fs::create_directories(dir / L"logs", ec); fs::create_directories(dir / L"profiles", ec);
        m_log.flush(); m_link.flushLog();
        std::vector<fs::directory_entry> logs;
        for (auto& e : fs::directory_iterator(fs::path(widen(m_opt.paths.log_dir)), ec)) if (e.is_regular_file()) logs.push_back(e);
        std::sort(logs.begin(), logs.end(), [](const fs::directory_entry& x, const fs::directory_entry& y) { return x.last_write_time() > y.last_write_time(); });
        uintmax_t bytes = 0;
        for (size_t i = 0; i < logs.size() && i < 12; ++i) { fs::copy_file(logs[i].path(), dir / L"logs" / logs[i].path().filename(), fs::copy_options::overwrite_existing, ec); if (!ec) bytes += logs[i].file_size(); }
        for (auto& e : fs::directory_iterator(fs::path(widen(m_opt.paths.profile_dir)), ec)) if (e.is_regular_file()) fs::copy_file(e.path(), dir / L"profiles" / e.path().filename(), fs::copy_options::overwrite_existing, ec);
        for (const char* f : {"engine_settings.json", "ui2_rig.json"}) fs::copy_file(fs::path(widen(m_opt.paths.data_dir)) / f, dir / f, fs::copy_options::overwrite_existing, ec);
        { std::ofstream f(dir / L"state.json", std::ios::binary); f << pfree(rigStateJson()); }
        const fs::path zip = base / (widen(nm) + L".zip");
        int files = 0; const bool zok = write_zip(zip, dir, files);
        if (zok) fs::remove_all(dir, ec);
        m_log.write("rig", "logs exported: %s (%d files)", narrow((zok ? zip : dir).wstring()).c_str(), files);
        cJSON* o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "file", zok ? narrow(zip.wstring()).c_str() : "");
        cJSON_AddStringToObject(o, "folder", narrow(zok ? base.wstring() : dir.wstring()).c_str());
        cJSON_AddNumberToObject(o, "files", files); cJSON_AddNumberToObject(o, "log_bytes", (double)bytes);
        cJSON_AddNumberToObject(o, "zip_bytes", zok ? (double)fs::file_size(zip, ec) : 0.0);
        r = rok(o); return true;
    }
    if (cmd == "board_command") {
        r = rerr("NOT_IN_ENGINE", "Raw commands to the rig controller are not carried by the rig software yet (milestone M4). Nothing was sent.");
        return true;
    }
    if (cmd == "debug_feed") {
        // TEST ONLY (--test-seams): a synthetic game source for a rate test: rows_hz rows a second, per_row samples in each row
        // (iRacing: 60 rows x 6 = 360 samples a second, each sub-sample 1/360 s apart on the source clock), tagged with `game`,
        // handed to the link and the plot exactly as the stream thread hands a plugin's samples over. secs seconds, own thread.
        const int game = (int)jnum(a, "game", 2), rows_hz = (int)jnum(a, "rows_hz", 60), per_row = (int)jnum(a, "per_row", 6);
        const double secs = std::min(120.0, jnum(a, "secs", 10));
        if (game < 1 || rows_hz < 1 || rows_hz > 1000 || per_row < 1 || per_row > 20) { r = rerr("BAD_ARGS", "game, rows_hz 1..1000, per_row 1..20, secs"); return true; }
        { double hz = 0, age = 1e9; m_rig.rate(qpc_seconds(), 1.0, hz, age);   // the link's sample ring has ONE producer: never beside a plugin's stream
          if (age < 0.5) { r = refuse("A game plugin is sending samples now.", "Pause it first (the link takes samples from one source)."); return true; } }
        std::thread([this, game, rows_hz, per_row, secs] {
            static uint64_t seq = 1000000;
            const double t0 = qpc_seconds(), dt_row = 1.0 / rows_hz, dt_sub = dt_row / per_row;
            for (int k = 0; qpc_seconds() - t0 < secs && !m_quit.load(); ++k) {
                const double due = t0 + k * dt_row;
                while (qpc_seconds() < due) Sleep(1);
                for (int j = 0; j < per_row; ++j) {
                    const double ts = k * dt_row + j * dt_sub;
                    R14Sample x; x.seq = ++seq; x.has_src = true; x.src_us = uint64_t(ts * 1e6); x.t_host_s = qpc_seconds(); x.game = uint16_t(game);
                    for (int i = 0; i < 6; ++i) x.pct[i] = float(20.0 * std::sin(2 * 3.14159265 * (0.3 + 0.1 * i) * ts));
                    m_link.push(x);
                    float c[6] = {0, 0, 0, 0, 0, 0}; m_rig.push(x.t_host_s, x.pct, c);
                }
            }
        }).detach();
        cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "samples_per_s", rows_hz * per_row); r = rok(o); return true;
    }
    if (cmd == "debug_cue_trace") {
        std::lock_guard<std::mutex> g(g_cue_lock);
        std::string out = "{\"profile\":" + (g_trace_profile.empty() ? std::string("null") : g_trace_profile) + ",\"rows\":[";
        char b[400];
        for (size_t i = 0; i < g_trace.size(); ++i) {
            const CueTraceRow& x = g_trace[i];
            snprintf(b, sizeof(b), "%s[%u,%lld,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g]", i ? "," : "", x.seq, (long long)x.t_us,
                     x.v[0], x.v[1], x.v[2], x.v[3], x.v[4], x.v[5], x.c[0], x.c[1], x.c[2], x.c[3], x.c[4], x.c[5]);
            out += b;
        }
        out += "]}";
        r.ok = true; r.result = out; return true;
    }
    if (cmd == "debug_scenario") {
        // TEST ONLY (--test-seams): APP48: the SIMULATED BOARD's hardware (its process-wide hooks), never a rig fact the engine makes
        // up: the drives' power lines, an alarm, the Pause button, the sensor power, an arm moved by hand, the plant (an arm falls
        // when the torque is off), a lying board (profile corrupt), a mute board, a reboot (close + open: a power-up of the board).
        if (!s0.simulated && s0.open) { r = refuse("debug_scenario drives the simulated board only.", ""); return true; }
        if (cJSON* v = cJSON_GetObjectItem(a, "motors_on")) r14_sim_alarm(cJSON_IsTrue(v) ? 0 : 63);
        if (cJSON* v = cJSON_GetObjectItem(a, "alarm_drive")) { const int ax = v->valueint; r14_sim_alarm(ax >= 0 && ax <= 5 ? (1 << ax) : 0); }
        if (cJSON* v = cJSON_GetObjectItem(a, "alarm_lines")) r14_sim_alarm(v->valueint & 63);
        if (cJSON* v = cJSON_GetObjectItem(a, "estop")) r14_sim_estop(cJSON_IsTrue(v));
        if (cJSON* v = cJSON_GetObjectItem(a, "field")) r14_sim_field(cJSON_IsTrue(v));
        if (cJSON* v = cJSON_GetObjectItem(a, "plant")) r14_sim_plant(v->valueint);
        if (cJSON* v = cJSON_GetObjectItem(a, "mute")) r14_sim_mute(cJSON_IsTrue(v));
        if (jbool(a, "gear_unconfirm", false)) {   // the simulated board's gear confirmation cleared (COM:GEAR n: as a new or re-geared board)
            std::string e; if (!m_link.setGear(s0.gear == 2 ? 2 : 1, false, e)) { r = rerr("REFUSED", "gear_unconfirm: " + e); return true; }
            for (int i = 0; i < 300 && m_link.status().gear_confirmed != 0; ++i) Sleep(10);
        }
        if (jbool(a, "refuse_start", false)) r14_sim_refuse_live();   // the next COM:STREAM LIVE is refused by the board (STREAM:REFUSED)
        if (const char* re = jstr(a, "run_end", nullptr)) {   // the run in hand (or the next) ends by the board: CUE_CLIP | LIVE_DIVERGENCE
            if (!r14_sim_run_end(re)) { r = rerr("BAD_ARGS", "run_end: CUE_CLIP or LIVE_DIVERGENCE"); return true; }
        }
        if (cJSON* v = cJSON_GetObjectItem(a, "port_fail")) r14_sim_port_fail(cJSON_IsTrue(v));   // APP48: an unplugged port (reads fail)
        if (cJSON* v = cJSON_GetObjectItem(a, "mismatch")) r14_sim_profile_corrupt(cJSON_IsTrue(v) ? 3 : -1);
        if (cJSON* v = cJSON_GetObjectItem(a, "move_deg")) { const double d = v->valuedouble; const int ax = (int)jnum(a, "axis", -1); for (int i = 0; i < 6; ++i) if (ax < 0 || ax == i) r14_sim_move(i, d); }
        if (cJSON* v = cJSON_GetObjectItem(a, "start_deg")) {   // where the arms stand at the board's next boot (degrees above 0; the magnets at 53..98)
            static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
            const double rel = v->valuedouble; const bool from_edge = jbool(a, "from_edge", true);
            for (int i = 0; i < 6; ++i) { R14SimHall h; h.center_deg = kEdges[i] + 5; h.width_deg = 10; h.start_deg = from_edge ? kEdges[i] + rel : rel; r14_sim_hall_set(i, h); }
        }
        if (cJSON* v = cJSON_GetObjectItem(a, "usb_present")) {   // UI2 layout check: made-up R14s in the boards_list (listed only, never opened)
            std::lock_guard<std::mutex> g(m_test_usb_lock); m_test_usb.clear();
            if (cJSON_IsArray(v)) for (cJSON* x = v->child; x; x = x->next) {
                R14UsbPort p; p.vid = "303A"; p.pid = jstr(x, "pid", "1001"); p.serial = jstr(x, "serial", "");
                if (!p.serial.empty()) m_test_usb.push_back(p);
            }
        }
        if (jbool(a, "nvs_clear", false)) r14_sim_nvs_clear();
        if (cJSON* v = cJSON_GetObjectItem(a, "home_walk_ms")) r14_sim_home_walk_ms(v->valueint);
        if (jbool(a, "reboot", false)) {   // the board powers up again: close + open (the simulated NVS stays, RAM is new)
            m_link.close(); openBoardStatus();
        }
        if (cJSON* v = cJSON_GetObjectItem(a, "home_busy")) { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.test_home_busy = cJSON_IsTrue(v); }
        if (cJSON* v = cJSON_GetObjectItem(a, "want_follow")) { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.want_follow = cJSON_IsTrue(v); }
        if (const char* sr = jstr(a, "stop_reason", nullptr)) { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.stop_reason = sr; }
        if (cJSON* s = cJSON_GetObjectItem(a, "settings")) {   // engine settings only (the board's are written through rig_settings_set)
            std::lock_guard<std::mutex> g(m_rig.lock); RigSettings& S = m_rig.settings;
            S.auto_start = jbool(s, "auto_start", S.auto_start); S.auto_follow = jbool(s, "auto_follow", S.auto_follow);
            S.notify = jbool(s, "notify", S.notify); S.keep_awake = jbool(s, "keep_awake", S.keep_awake);
        }
        if (const char* of = jstr(a, "offer", nullptr)) { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.offer = of; }
        { std::lock_guard<std::mutex> g(m_rig.lock); m_rig.last_arm_try = 0; ++m_rig.change; }
        m_rig.save();
        r = rok(rigStateJson()); return true;
    }
    return false;
}

}  // namespace eng
