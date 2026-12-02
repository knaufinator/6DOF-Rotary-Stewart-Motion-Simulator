/*
 * Control Server implementation — see control_server.h.
 */
#ifdef _WIN32
#  define WIN32_LEAN_AND_MEAN
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  pragma comment(lib, "ws2_32.lib")
#endif

#include "r14_pcb.h"   // APP39 PCB status
#include "control_server.h"
#include "app.h"
#include "automation.h"
#include "ui_panels.h"
#include "serial_port.h"
#include "udp_transport.h"
#include "plugin_stats.h"
#include "cJSON.h"
bool profile_api(const char* cmd, cJSON* a, cJSON** r, std::string& err);   // build 43 (profile_api.cpp)

#include <string>
#include <vector>
#include <deque>
#include <mutex>
#include <future>
#include <thread>
#include <cstring>
#include <cstdio>
#include <cstdint>
#include <ctime>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <filesystem>
#include <cctype>
#include <cstdlib>

ControlServer g_ctrl;

// ── Cross-thread request queue ──────────────────────────────────────
namespace {

struct Req {
    std::string                 line;
    std::promise<std::string>   resp;
    int                         kind = 1;   // 0 read-only query, 1 other, 2 needs a drawn frame (cmd_kind)
};

// Draw on demand: read-only queries do not raise the draw rate; screenshot needs a drawn frame.
int cmd_kind(const std::string& line) {
    cJSON* root = cJSON_Parse(line.c_str());
    const cJSON* c = root ? cJSON_GetObjectItem(root, "cmd") : nullptr;
    const char* cmd = cJSON_IsString(c) ? c->valuestring : "";
    static const char* kReadOnly[] = {"ping", "status", "perf", "perf_reset", "capabilities", "log_tail", "playback_status",
                                      "r14_status", "r14_pcb_status", "r14_metrics", "plugin_stats", "hil_status",
                                      "r14_perf"};   // perf41: the thread-wake probe no longer raises the draw rate it measures
    int kind = !strcmp(cmd, "screenshot") ? 2 : 1;
    for (const char* k : kReadOnly) if (!strcmp(cmd, k)) kind = 0;
    cJSON_Delete(root);
    return kind;
}

std::mutex                 g_qmtx;
std::deque<Req>            g_queue;
std::atomic<bool>          g_stop{false};
std::thread                g_accept_thread;
std::vector<std::thread>   g_conn_threads;
std::mutex                 g_conn_mtx;
#ifdef _WIN32
SOCKET                     g_listen = INVALID_SOCKET;
#endif

// ── JSON response helpers ───────────────────────────────────────────
std::string print_and_free(cJSON* root) {
    char* s = cJSON_PrintUnformatted(root);
    std::string out = s ? s : "{}";
    if (s) cJSON_free(s);
    cJSON_Delete(root);
    return out;
}
std::string ok_resp(int id, cJSON* result) {
    cJSON* r = cJSON_CreateObject();
    cJSON_AddNumberToObject(r, "id", id);
    cJSON_AddBoolToObject(r, "ok", true);
    cJSON_AddItemToObject(r, "result", result ? result : cJSON_CreateObject());
    return print_and_free(r);
}
std::string err_resp(int id, const char* msg) {
    cJSON* r = cJSON_CreateObject();
    cJSON_AddNumberToObject(r, "id", id);
    cJSON_AddBoolToObject(r, "ok", false);
    cJSON_AddStringToObject(r, "error", msg ? msg : "error");
    return print_and_free(r);
}

// ── arg helpers ─────────────────────────────────────────────────────
double num(cJSON* a, const char* k, double def) {
    cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr;
    return (v && cJSON_IsNumber(v)) ? v->valuedouble : def;
}
// APP35: six integers of a COM:CUEAX array (absent: left as given, i.e. unset); false on anything else.
bool cueax6(cJSON* v, int32_t out[6]) {
    if (!v) return true;
    if (!cJSON_IsArray(v) || cJSON_GetArraySize(v) != 6) return false;
    for (int i = 0; i < 6; i++) {
        cJSON* x = cJSON_GetArrayItem(v, i);
        if (!cJSON_IsNumber(x) || x->valuedouble != (double)(int32_t)x->valuedouble) return false;
        out[i] = (int32_t)x->valuedouble;
    }
    return true;
}
// APP36: an envelope from JSON {off, gain [lo,hi], lim [lo,hi], ax_gain_max [6], ax_lp_min [6], ax_lp_max [6], tilt_k_max}.
// Fields absent stay closed (0), as the firmware's first-field rule leaves them. off true (or nothing at all): no envelope.
bool int2(cJSON* v, int32_t& a, int32_t& b) {
    if (!v) return true;
    if (!cJSON_IsArray(v) || cJSON_GetArraySize(v) != 2) return false;
    cJSON* x = cJSON_GetArrayItem(v, 0); cJSON* y = cJSON_GetArrayItem(v, 1);
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || x->valuedouble != (double)(int32_t)x->valuedouble || y->valuedouble != (double)(int32_t)y->valuedouble) return false;
    a = (int32_t)x->valuedouble; b = (int32_t)y->valuedouble; return true;
}
bool env_of(cJSON* o, r14wire::CueEnv& e, std::string& err) {
    e = r14wire::CueEnv();
    if (!o) return true;
    if (!cJSON_IsObject(o)) { err = "envelope: an object"; return false; }
    cJSON* off = cJSON_GetObjectItem(o, "off");
    const char* keys[] = {"gain", "lim", "ax_gain_max", "ax_lp_min", "ax_lp_max", "tilt_k_max"};
    bool any = false; for (const char* k : keys) any = any || cJSON_GetObjectItem(o, k) != nullptr;
    if (off && cJSON_IsTrue(off)) { if (any) { err = "envelope: off with fields"; return false; } return true; }
    if (!any) return true;
    e.set = true;
    if (!int2(cJSON_GetObjectItem(o, "gain"), e.gain_min, e.gain_max) || !int2(cJSON_GetObjectItem(o, "lim"), e.lim_min, e.lim_max)) { err = "envelope gain / lim: [lo, hi] integers"; return false; }
    if (!cueax6(cJSON_GetObjectItem(o, "ax_gain_max"), e.ax_gain_max) || !cueax6(cJSON_GetObjectItem(o, "ax_lp_min"), e.ax_lp_min) || !cueax6(cJSON_GetObjectItem(o, "ax_lp_max"), e.ax_lp_max)) {
        err = "envelope ax_gain_max / ax_lp_min / ax_lp_max: 6 integers"; return false;
    }
    if (cJSON* t = cJSON_GetObjectItem(o, "tilt_k_max")) { if (!cJSON_IsNumber(t) || t->valuedouble != (double)(int32_t)t->valuedouble) { err = "envelope tilt_k_max: integer"; return false; } e.tilt_k_max = (int32_t)t->valuedouble; }
    if (!e.valid()) { err = "envelope out of the firmware's bounds (gain 0..2000 lo<=hi, lim 0,0 or 10000..100000, lp 0,0 or 500..20000, tilt 0..1000)"; return false; }
    return true;
}
cJSON* env_json(const r14wire::CueEnv& e) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "set", e.set);
    auto pair = [&](const char* k, int32_t a, int32_t b) { cJSON* x = cJSON_CreateArray(); cJSON_AddItemToArray(x, cJSON_CreateNumber(a)); cJSON_AddItemToArray(x, cJSON_CreateNumber(b)); cJSON_AddItemToObject(o, k, x); };
    auto six = [&](const char* k, const int32_t* v) { cJSON* x = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(x, cJSON_CreateNumber(v[i])); cJSON_AddItemToObject(o, k, x); };
    pair("gain", e.gain_min, e.gain_max); pair("lim", e.lim_min, e.lim_max);
    six("ax_gain_max", e.ax_gain_max); six("ax_lp_min", e.ax_lp_min); six("ax_lp_max", e.ax_lp_max);
    cJSON_AddNumberToObject(o, "tilt_k_max", e.tilt_k_max);
    return o;
}
// APP37, build 37: the homing state of the link (r14_hall / r14_seek_status / r14_homecal_* / r14_status "home").
cJSON* seek_end_json(const r14wire::SeekEnd& e, long long ppd) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", e.ok);
    if (!e.ok) return o;
    cJSON_AddNumberToObject(o, "seq", (double)e.seq); cJSON_AddStringToObject(o, "result", e.result.c_str()); cJSON_AddNumberToObject(o, "axis", e.axis);
    cJSON_AddNumberToObject(o, "edge", (double)e.edge); cJSON_AddNumberToObject(o, "edge_deg", r14wire::counts_deg(e.edge, ppd));
    cJSON_AddNumberToObject(o, "spread", (double)e.spread); cJSON_AddNumberToObject(o, "spread_deg", r14wire::counts_deg(e.spread, ppd));
    cJSON* ed = cJSON_CreateArray(); for (long long x : e.edges) cJSON_AddItemToArray(ed, cJSON_CreateNumber((double)x)); cJSON_AddItemToObject(o, "edges", ed);
    cJSON_AddNumberToObject(o, "home", (double)e.home); cJSON_AddNumberToObject(o, "home_deg", r14wire::counts_deg(e.home, ppd));
    cJSON_AddBoolToObject(o, "rebased", e.rebased == 1); cJSON_AddStringToObject(o, "reason", e.reason.c_str());
    cJSON_AddNumberToObject(o, "peak", (double)e.peak); cJSON_AddNumberToObject(o, "peak_deg", r14wire::counts_deg(e.peak, ppd));
    cJSON_AddBoolToObject(o, "faulted", e.faulted());   // stopped in place, the board FAULT, the reference dropped
    cJSON_AddNumberToObject(o, "offset_from_edge", r14wire::offset_from_edge(e.edge));   // the home offset for a hand-set home at the start
    return o;
}
// APP39, build 39 (homing=39): the six-at-once seek (r14_home_all / r14_home_all_status): the newest COM:SEEK6? (both lines) and
// SEEK6:END, per axis.
// APP39 needs-home: the board's COM:HOME? (homing required after a drive power-off and at boot).
cJSON* needs_home_json(const R14LinkStatus& s) {
    cJSON* o = cJSON_CreateObject();
    const r14wire::HomeState& h = s.home_state;
    cJSON_AddBoolToObject(o, "known", s.home6_caps && h.ok);
    if (s.home6_caps && h.ok) {
        cJSON_AddNumberToObject(o, "homed", h.homed); cJSON_AddBoolToObject(o, "needs_home", s.needs_home());
        cJSON_AddStringToObject(o, "lost", h.lost.c_str()); cJSON_AddNumberToObject(o, "power_events", (double)h.power_events);
        cJSON_AddNumberToObject(o, "refused", (double)h.refused); cJSON_AddBoolToObject(o, "gate", h.gate == 1);
        cJSON_AddNumberToObject(o, "age_ms", (R14Link::qpcSeconds() - s.home_qpc) * 1000.0);
    }
    cJSON_AddStringToObject(o, "line", s.home_line.c_str()); cJSON_AddStringToObject(o, "refused_line", s.home_refused.c_str());
    return o;
}
static void add_home_top(cJSON* o, const R14LinkStatus& s) {   // the flat fields of r14_status / r14_hall / r14_home_all_status
    const bool k = s.home6_caps && s.home_state.ok;
    if (k) cJSON_AddNumberToObject(o, "homed", s.home_state.homed); else cJSON_AddNullToObject(o, "homed");
    if (k) cJSON_AddBoolToObject(o, "needs_home", s.needs_home()); else cJSON_AddNullToObject(o, "needs_home");
    cJSON_AddStringToObject(o, "home_lost", k ? s.home_state.lost.c_str() : "");
    cJSON_AddNumberToObject(o, "power_events", k ? (double)s.home_state.power_events : 0.0);
}
// APP39b: documentation mode keeps every port shut; the R14 verbs work there only on the simulated board (r14_open port
// capture:<file>: no port is opened), so the PCB Status panel can be rendered in its states without hardware.
static bool r14_docs_blocked() {
    return IsDocumentationMode() && !(g_app.r14.isOpen() && g_app.r14.status().simulated);
}
// APP39 PCB status (r14_pcb_status, the main window's PCB Status panel): link, power / safety, homing, sensor lines, the active
// warnings and the event log, each code with its severity, meaning and action from r14_pcb.h's one table.
cJSON* guard_json(const R14LinkStatus& s);   // APP42 (below)
cJSON* pcb_json(const R14LinkStatus& s) {
    const double now = R14Link::qpcSeconds();
    cJSON* o = cJSON_CreateObject();
    cJSON* l = cJSON_CreateObject();
    cJSON_AddStringToObject(l, "port", s.port.c_str()); cJSON_AddBoolToObject(l, "open", s.open); cJSON_AddBoolToObject(l, "simulated", s.simulated);
    cJSON_AddStringToObject(l, "state", s.state.c_str()); cJSON_AddStringToObject(l, "why", s.why.c_str());
    cJSON_AddNumberToObject(l, "board_build", (double)s.board_build); cJSON_AddStringToObject(l, "homing_tag", s.homing_tag.c_str());
    cJSON_AddStringToObject(l, "build_line", s.build_line.c_str());
    cJSON_AddNumberToObject(l, "gear", s.gear); cJSON_AddNumberToObject(l, "gear_confirmed", s.gear_confirmed); cJSON_AddStringToObject(l, "gear_why", s.gear_why.c_str());
    cJSON_AddNumberToObject(l, "limit_deg", (double)s.limit_md / 1000.0);
    cJSON_AddNumberToObject(l, "status_age_ms", s.status_qpc > 0 ? (now - s.status_qpc) * 1000.0 : -1.0);
    cJSON_AddStringToObject(l, "expect_build", s.expect_builds.c_str()); cJSON_AddStringToObject(l, "build_why", s.build_why.c_str());   // APP39b
    cJSON_AddBoolToObject(l, "token_auto", s.token_auto); cJSON_AddNumberToObject(l, "token", s.token);
    cJSON_AddItemToObject(o, "link", l);
    cJSON* p = cJSON_CreateObject();
    const r14wire::HallStatus& h = s.hall;
    cJSON_AddBoolToObject(p, "read", h.ok);
    cJSON_AddNumberToObject(p, "field_good", h.field_good); cJSON_AddNumberToObject(p, "field_fault", h.field_fault);
    cJSON_AddNumberToObject(p, "estop", (double)r14wire::field_num(s.last_status, "raw_estop", -1));
    cJSON_AddNumberToObject(p, "alarms", h.alarms);
    cJSON* al = cJSON_CreateArray(); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(al, h.ok ? cJSON_CreateBool((h.alarms >> i) & 1) : cJSON_CreateNull()); cJSON_AddItemToObject(p, "alarm", al);
    cJSON_AddNumberToObject(p, "torque_q_all", h.torque_q_all); cJSON_AddNumberToObject(p, "pulse_enable", h.pulse_enable); cJSON_AddNumberToObject(p, "vcc5_mv", h.vcc5_mv);
    cJSON_AddNumberToObject(p, "iox", h.iox); cJSON_AddNumberToObject(p, "adc", h.adc); cJSON_AddNumberToObject(p, "fresh", h.fresh);
    cJSON_AddNumberToObject(p, "phase", (double)s.board_state);
    { std::string rs; r14wire::field(s.last_status, "reason", rs); cJSON_AddStringToObject(p, "reason", rs.c_str()); }
    cJSON_AddNumberToObject(p, "age_ms", s.hall_qpc > 0 ? (now - s.hall_qpc) * 1000.0 : -1.0);
    // APP39b: whether pulse enable / torque should be on in this phase (1; 0: off is the normal state; -1 unknown), the field switch.
    cJSON_AddNumberToObject(p, "pulse_expected", r14pcb::pulse_expected(s.board_state)); cJSON_AddNumberToObject(p, "torque_expected", r14pcb::torque_expected(s.board_state));
    cJSON_AddStringToObject(p, "field_op", s.field_op.c_str()); cJSON_AddStringToObject(p, "field_op_msg", s.field_op_msg.c_str());
    cJSON_AddItemToObject(o, "power", p);
    cJSON_AddItemToObject(o, "homing", needs_home_json(s));
    cJSON_AddItemToObject(o, "home_guard", guard_json(s));   // APP42: the homing start guard (homing=42 boards; caps false otherwise)
    cJSON* se = cJSON_CreateObject();
    bool fg = false; const int hall = r14pcb::hall_now(s, &fg);
    cJSON_AddNumberToObject(se, "hall_nc", hall); cJSON_AddBoolToObject(se, "powered", fg);
    cJSON_AddStringToObject(se, "source", s.state == "HOMING" ? "seek" : "R14:STATUS");
    cJSON* le = cJSON_CreateArray();
    for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(le, hall < 0 || !fg ? cJSON_CreateNull() : cJSON_CreateString((hall >> i) & 1 ? "closed" : "OPEN"));
    cJSON_AddItemToObject(se, "lines", le);   // closed = no magnet; OPEN = magnet (or an open line)
    cJSON_AddItemToObject(o, "sensors", se);
    cJSON* wa = cJSON_CreateArray();
    for (const r14pcb::Warning& w : r14pcb::warnings(s, now)) {
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "code", w.code.c_str()); cJSON_AddStringToObject(x, "severity", r14pcb::sev_name(w.sev));
        cJSON_AddNumberToObject(x, "axis", w.axis); cJSON_AddStringToObject(x, "message", w.meaning); cJSON_AddStringToObject(x, "action", w.action);
        cJSON_AddStringToObject(x, "detail", w.detail.c_str());
        cJSON_AddItemToArray(wa, x);
    }
    cJSON_AddItemToObject(o, "warnings", wa);
    cJSON* ev = cJSON_CreateArray();
    for (const auto& e : s.events) {
        const r14pcb::Reason& r = r14pcb::lookup(e.code);
        cJSON* x = cJSON_CreateObject();
        cJSON_AddNumberToObject(x, "age_s", now - e.t); cJSON_AddStringToObject(x, "code", e.code.c_str()); cJSON_AddStringToObject(x, "severity", r14pcb::sev_name(r.sev));
        cJSON_AddStringToObject(x, "message", r.meaning); cJSON_AddStringToObject(x, "action", r.action); cJSON_AddStringToObject(x, "line", e.line.c_str());
        cJSON_AddItemToArray(ev, x);
    }
    cJSON_AddItemToObject(o, "events", ev); cJSON_AddNumberToObject(o, "events_total", (double)s.events_total);
    return o;
}
cJSON* home6_json(const R14LinkStatus& s) {
    cJSON* o = cJSON_CreateObject();
    const long long ppd = s.ppd_milli;
    const r14wire::Seek6Status& k = s.seek6;
    const r14wire::Seek6End& e = s.seek6_end;
    cJSON_AddBoolToObject(o, "caps", s.home6_caps);
    cJSON_AddStringToObject(o, "homing_tag", s.homing_tag.c_str());
    cJSON_AddBoolToObject(o, "seek_no_lease", s.seek_no_lease);   // APP40: homing=40 seek_keep_ms=0: no heartbeat in a seek
    cJSON_AddNumberToObject(o, "seek_keep_ms", s.seek_keep_ms);
    cJSON_AddNumberToObject(o, "seek_keeps_in_run", (double)s.seek_keeps_in_run);
    cJSON_AddBoolToObject(o, "no_lease", s.no_lease);   // APP41: homing=41 keep_ms=0: no heartbeat anywhere
    // Build 43: the per-game profile handshake (docs/GAME_PROFILES.md).
    cJSON_AddBoolToObject(o, "profile_caps", s.profile_caps);
    cJSON_AddBoolToObject(o, "no_run_cap", s.no_run_cap);   // build 45: COM:BUILD? run_cap=0 (no run time limit)
    cJSON_AddStringToObject(o, "profile_state", s.profile_state.c_str());
    cJSON_AddStringToObject(o, "profile_why", s.profile_why.c_str());
    cJSON_AddNumberToObject(o, "profile_game", s.profile_game);
    cJSON_AddStringToObject(o, "profile_key", s.profile_key.c_str());
    cJSON_AddStringToObject(o, "profile_digest_app", s.profile_digest_app.c_str());
    cJSON_AddStringToObject(o, "profile_digest_board", s.profile_digest_board.c_str());
    cJSON_AddNumberToObject(o, "profile_dropped", double(s.profile_dropped));
    // Build 44: the fixed-tick cue (docs/FIXED_TICK_CUE.md).
    cJSON_AddBoolToObject(o, "fixtick_caps", s.fixtick_caps);
    cJSON_AddBoolToObject(o, "tick_run", s.tick_run);
    cJSON_AddNumberToObject(o, "tick_tx", double(s.tick_tx));
    cJSON_AddNumberToObject(o, "tick_capped", double(s.tick_capped));
    cJSON_AddNumberToObject(o, "tick_in", double(s.tick_in)); cJSON_AddNumberToObject(o, "tick_order_err", double(s.tick_order_err));   // build 44b
    cJSON_AddStringToObject(o, "tick_line", s.tick_line.c_str());
    // Build 46 (docs/R14_FIRMWARE_BEHAVIOUR.md): walk home on silence, auto-home, play-out; the app's stop waits above the board's budgets.
    {
        cJSON* b = cJSON_CreateObject();
        cJSON_AddBoolToObject(b, "silence_caps", s.silence_caps); cJSON_AddBoolToObject(b, "autohome_caps", s.autohome_caps); cJSON_AddBoolToObject(b, "playout_caps", s.playout_caps);
        cJSON_AddStringToObject(b, "silence_phase", s.silence_phase.c_str()); cJSON_AddNumberToObject(b, "silence_walks_total", (double)s.silence_walks);
        cJSON_AddNumberToObject(b, "silence_phase_changes", (double)s.silence_phase_changes);
        cJSON_AddNumberToObject(b, "home_after_ms", (double)s.home_after_ms);
        cJSON_AddNumberToObject(b, "board_park_budget_ms", (double)s.board_park_budget_ms); cJSON_AddNumberToObject(b, "board_home_budget_ms", (double)s.board_home_budget_ms);
        cJSON_AddNumberToObject(b, "stop_wait_park_s", s.stop_wait_park_s); cJSON_AddNumberToObject(b, "stop_wait_live6_s", s.stop_wait_live6_s); cJSON_AddNumberToObject(b, "stop_wait_m0_s", s.stop_wait_m0_s);
        cJSON_AddStringToObject(b, "silence_line", s.silence_line.c_str());
        cJSON_AddStringToObject(b, "autohome_line", s.autohome_line.c_str()); cJSON_AddStringToObject(b, "autohomea_line", s.autohomea_line.c_str());
        cJSON_AddStringToObject(b, "autohome_end_line", s.autohome_end_line.c_str());
        cJSON_AddItemToObject(o, "b46", b);
    }
    // Build 47 (docs/R14_FIRMWARE_BEHAVIOUR.md): "Pause (E-stop button)": the board's E-stop input pauses a run (not a fault) and the board ramps back
    // in by itself after the reset; "Motor power off" (the real emergency stop) is seen only as all six drives off.
    {
        cJSON* b = cJSON_CreateObject();
        cJSON_AddBoolToObject(b, "estop_caps", s.estop_caps);
        cJSON_AddStringToObject(b, "state", s.estop_state.c_str()); cJSON_AddStringToObject(b, "label", s.estop_label.c_str());
        cJSON_AddBoolToObject(b, "paused", !s.estop_label.empty());
        cJSON_AddStringToObject(b, "mode", s.estop_mode.c_str()); cJSON_AddNumberToObject(b, "unc_md", (double)s.estop_unc_md); cJSON_AddNumberToObject(b, "npause", (double)s.estop_npause);
        cJSON_AddNumberToObject(b, "pauses", (double)s.estop_pauses); cJSON_AddNumberToObject(b, "resumes", (double)s.estop_resumes); cJSON_AddNumberToObject(b, "rerefs", (double)s.estop_rerefs);
        cJSON_AddNumberToObject(b, "frames_ignored", (double)s.estop_frames); cJSON_AddNumberToObject(b, "acc_md", (double)s.estop_acc_md);
        cJSON_AddNumberToObject(b, "state_changes", (double)s.estop_state_changes); cJSON_AddNumberToObject(b, "pause_events", (double)s.estop_pause_events);
        cJSON_AddNumberToObject(b, "resume_events", (double)s.estop_resume_events);
        cJSON_AddStringToObject(b, "line", s.estop_line.c_str()); cJSON_AddStringToObject(b, "last_line", s.estop_last_line.c_str()); cJSON_AddStringToObject(b, "last_event", s.estop_last_event.c_str());
        cJSON_AddStringToObject(b, "power_label", (s.hall.ok && s.hall.alarms == 0x3f) ? "Motor power off" : "");
        // Build 47c (docs/R14_FIRMWARE_BEHAVIOUR.md): the fast re-reference after a pause.
        cJSON_AddBoolToObject(b, "fast_caps", s.estop_fast_caps); cJSON_AddStringToObject(b, "way", s.estop_way.c_str());
        cJSON_AddStringToObject(b, "fr_phase", s.estop_fr_phase.c_str()); cJSON_AddNumberToObject(b, "fastrefs", (double)s.estop_fastrefs);
        cJSON_AddNumberToObject(b, "fast_falls", (double)s.estop_fast_falls); cJSON_AddNumberToObject(b, "fr_ms", (double)s.estop_fr_ms);
        cJSON_AddNumberToObject(b, "rel_ms", (double)s.estop_rel_ms); cJSON_AddStringToObject(b, "fast_line", s.estop_fast_line.c_str());
        cJSON_AddStringToObject(b, "fast_event", s.estop_fast_event.c_str());
        cJSON_AddItemToObject(o, "pause", b);
    }
    cJSON_AddNumberToObject(o, "keep_ms", s.keep_ms);
    cJSON_AddStringToObject(o, "state", s.state.c_str());
    cJSON_AddStringToObject(o, "op", s.home_op.c_str()); cJSON_AddStringToObject(o, "op_what", s.home_op_what.c_str());
    cJSON_AddStringToObject(o, "op_msg", s.home_op_msg.c_str()); cJSON_AddStringToObject(o, "step", s.home_step.c_str());
    cJSON_AddNumberToObject(o, "gear", s.gear); cJSON_AddNumberToObject(o, "ppd_milli", (double)ppd);
    cJSON_AddNumberToObject(o, "keep_gap_max_ms", s.keep_gap_max_ms); cJSON_AddNumberToObject(o, "keeps", (double)s.keep_thread_sent);
    cJSON_AddNumberToObject(o, "keep_stall_stops", (double)s.keep_stall_stops); cJSON_AddNumberToObject(o, "keep_stall_ms", s.keep_stall_ms);   // APP39 gap monitor
    cJSON_AddNumberToObject(o, "polls", (double)s.seek6_polls);
    cJSON* q = cJSON_CreateObject();
    cJSON_AddBoolToObject(q, "ok", k.ok);
    if (k.ok) {
        cJSON_AddNumberToObject(q, "seq", (double)k.seq); cJSON_AddStringToObject(q, "state", k.state.c_str()); cJSON_AddStringToObject(q, "result", k.result.c_str());
        cJSON_AddNumberToObject(q, "mask", k.mask); cJSON_AddNumberToObject(q, "mode", k.mode); cJSON_AddBoolToObject(q, "far", k.far_flag == 1);
        cJSON_AddNumberToObject(q, "down", k.down); cJSON_AddNumberToObject(q, "done", k.done); cJSON_AddNumberToObject(q, "hall", k.hall);
        cJSON_AddNumberToObject(q, "homed", k.homed); cJSON_AddNumberToObject(q, "fault_axis", k.fault_axis);
        cJSON_AddNumberToObject(q, "speed", (double)k.speed); cJSON_AddNumberToObject(q, "approach", (double)k.approach); cJSON_AddNumberToObject(q, "reps", k.reps);
        cJSON_AddStringToObject(q, "reason", k.reason.c_str());
    }
    cJSON_AddStringToObject(q, "line", s.seek6_board.c_str()); cJSON_AddStringToObject(q, "ax_line", s.seek6_ax_board.c_str());
    cJSON_AddItemToObject(o, "seek6", q);
    cJSON* en = cJSON_CreateObject();
    cJSON_AddBoolToObject(en, "ok", e.ok);
    if (e.ok) {
        cJSON_AddNumberToObject(en, "seq", (double)e.seq); cJSON_AddStringToObject(en, "result", e.result.c_str()); cJSON_AddNumberToObject(en, "mask", e.mask);
        cJSON_AddNumberToObject(en, "mode", e.mode); cJSON_AddNumberToObject(en, "rebased", e.rebased); cJSON_AddNumberToObject(en, "open", e.open);
        cJSON_AddNumberToObject(en, "fault_axis", e.fault_axis); cJSON_AddStringToObject(en, "reason", e.reason.c_str());
    }
    cJSON_AddStringToObject(en, "line", s.seek6_end_line.c_str());
    cJSON_AddItemToObject(o, "end", en);
    cJSON* ax = cJSON_CreateArray();
    for (int i = 0; i < 6; ++i) {
        cJSON* x = cJSON_CreateObject();
        const bool in = k.ok && ((k.mask >> i) & 1);
        cJSON_AddNumberToObject(x, "axis", i); cJSON_AddBoolToObject(x, "in_mask", in);
        cJSON_AddStringToObject(x, "stage", k.st[i] >= 0 ? r14home::stage_name(k.st[i]) : "-");
        cJSON_AddStringToObject(x, "result", k.rs[i] >= 0 ? r14home::result_name(k.rs[i]) : "-");
        cJSON_AddNumberToObject(x, "n", (double)k.n[i]);
        cJSON_AddNumberToObject(x, "edge", (double)k.edge[i]); cJSON_AddNumberToObject(x, "edge_deg", r14wire::counts_deg(k.edge[i], ppd));
        cJSON_AddNumberToObject(x, "spread", (double)k.spread[i]);
        cJSON_AddNumberToObject(x, "home", (double)k.home[i]); cJSON_AddNumberToObject(x, "home_deg", r14wire::counts_deg(k.home[i], ppd));
        cJSON_AddNumberToObject(x, "pos", (double)k.pos[i]); cJSON_AddNumberToObject(x, "pos_deg", r14wire::counts_deg(k.pos[i], ppd));
        cJSON_AddNumberToObject(x, "bound", (double)k.bound[i]);
        if (k.ok && k.hall >= 0) cJSON_AddBoolToObject(x, "hall_closed", (k.hall >> i) & 1); else cJSON_AddNullToObject(x, "hall_closed");
        if (k.ok && k.homed >= 0) cJSON_AddBoolToObject(x, "homed", (k.homed >> i) & 1);
        if (e.ok && ((e.mask >> i) & 1)) {
            cJSON_AddStringToObject(x, "end_result", e.rs[i] >= 0 ? r14home::result_name(e.rs[i]) : "-");
            cJSON_AddNumberToObject(x, "end_edge", (double)e.edge[i]); cJSON_AddNumberToObject(x, "end_edge_deg", r14wire::counts_deg(e.edge[i], ppd));
            cJSON_AddNumberToObject(x, "end_home", (double)e.home[i]); cJSON_AddNumberToObject(x, "end_peak", (double)e.peak[i]);
            cJSON_AddBoolToObject(x, "rebased", (e.rebased >> i) & 1); cJSON_AddBoolToObject(x, "start_open", (e.open >> i) & 1);
        }
        cJSON_AddItemToArray(ax, x);
    }
    cJSON_AddItemToObject(o, "axes", ax);
    cJSON_AddStringToObject(o, "refused", s.seek6_refused.c_str()); cJSON_AddNumberToObject(o, "refused_axis", s.seek6_refused_axis);
    cJSON_AddItemToObject(o, "home_required", needs_home_json(s)); add_home_top(o, s);   // APP39 needs-home
    cJSON_AddItemToObject(o, "guard", guard_json(s));                                     // APP42
    cJSON_AddStringToObject(o, "confirmation", s.below_source.c_str());
    return o;
}
cJSON* home_json(const R14LinkStatus& s) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "home_required", needs_home_json(s)); add_home_top(o, s);   // APP39 needs-home (r14_hall, r14_seek_status, r14_status "home")
    const long long ppd = s.ppd_milli;
    cJSON_AddBoolToObject(o, "caps", s.home_caps);
    cJSON_AddNumberToObject(o, "board_build", (double)s.board_build);
    cJSON_AddStringToObject(o, "state", s.state.c_str());
    cJSON_AddNumberToObject(o, "gear", s.gear); cJSON_AddNumberToObject(o, "ppd_milli", (double)ppd);
    cJSON_AddNumberToObject(o, "limit_deg", (double)s.limit_md / 1000.0); cJSON_AddNumberToObject(o, "limit_counts", (double)s.limit_counts);
    cJSON_AddStringToObject(o, "op", s.home_op.c_str()); cJSON_AddStringToObject(o, "op_what", s.home_op_what.c_str());
    cJSON_AddStringToObject(o, "op_msg", s.home_op_msg.c_str()); cJSON_AddNumberToObject(o, "op_id", (double)s.home_op_id);
    cJSON_AddStringToObject(o, "step", s.home_step.c_str()); cJSON_AddBoolToObject(o, "seek_active", s.seek_active);
    cJSON* h = cJSON_CreateObject();
    cJSON_AddBoolToObject(h, "ok", s.hall.ok);
    cJSON_AddNumberToObject(h, "hall_nc", s.hall.hall_nc); cJSON_AddNumberToObject(h, "alarms", s.hall.alarms);
    cJSON_AddNumberToObject(h, "field_good_local", s.hall.field_good);
    cJSON* cl = cJSON_CreateArray(); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(cl, s.hall.ok ? cJSON_CreateBool(s.hall.closed(i)) : cJSON_CreateNull());
    cJSON_AddItemToObject(h, "closed", cl);   // true: away from the magnet (NC output closed); false: at the magnet (or the field off)
    cJSON_AddNumberToObject(h, "age_ms", s.hall_qpc > 0 ? (R14Link::qpcSeconds() - s.hall_qpc) * 1000.0 : -1.0);
    cJSON_AddNumberToObject(h, "reads", (double)s.hall_reads);
    cJSON_AddStringToObject(h, "line", s.hall_line.c_str());
    cJSON_AddItemToObject(o, "hall", h);
    cJSON* k = cJSON_CreateObject();
    cJSON_AddBoolToObject(k, "ok", s.seek.ok);
    if (s.seek.ok) {
        cJSON_AddNumberToObject(k, "seq", (double)s.seek.seq); cJSON_AddStringToObject(k, "state", s.seek.state.c_str()); cJSON_AddStringToObject(k, "result", s.seek.result.c_str());
        cJSON_AddNumberToObject(k, "axis", s.seek.axis); cJSON_AddNumberToObject(k, "dir", s.seek.dir); cJSON_AddNumberToObject(k, "mode", s.seek.mode);
        cJSON_AddNumberToObject(k, "reps", s.seek.reps); cJSON_AddNumberToObject(k, "n", s.seek.n);
        cJSON_AddBoolToObject(k, "far", s.seek.far_flag == 1); cJSON_AddBoolToObject(k, "down", s.seek.down == 1);
        cJSON_AddNumberToObject(k, "travel", (double)s.seek.travel); cJSON_AddNumberToObject(k, "max_steps", (double)s.seek.max_steps); cJSON_AddNumberToObject(k, "bound", (double)s.seek.bound);
        cJSON_AddNumberToObject(k, "pos", (double)s.seek.pos); cJSON_AddNumberToObject(k, "pos_deg", r14wire::counts_deg(s.seek.pos, ppd));
        cJSON_AddNumberToObject(k, "target", (double)s.seek.target); cJSON_AddNumberToObject(k, "peak", (double)s.seek.peak);
        cJSON_AddNumberToObject(k, "coarse", (double)s.seek.coarse); cJSON_AddNumberToObject(k, "edge", (double)s.seek.edge); cJSON_AddNumberToObject(k, "spread", (double)s.seek.spread);
        cJSON_AddNumberToObject(k, "hall", s.seek.hall); cJSON_AddNumberToObject(k, "homed", s.seek.homed); cJSON_AddStringToObject(k, "reason", s.seek.reason.c_str());
    }
    cJSON_AddStringToObject(k, "line", s.seek_board.c_str());
    cJSON_AddItemToObject(o, "seek", k);
    cJSON_AddItemToObject(o, "seek_end", seek_end_json(s.seek_end, ppd));
    cJSON* pa = cJSON_CreateArray(); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(pa, seek_end_json(s.seek_end_axis[i], ppd));
    cJSON_AddItemToObject(o, "seek_end_axis", pa);
    cJSON_AddStringToObject(o, "seek_refused", s.seek_refused.c_str());
    cJSON* c = cJSON_CreateObject();
    cJSON_AddBoolToObject(c, "ok", s.homecal.ok);
    if (s.homecal.ok) {
        cJSON_AddStringToObject(c, "stored", r14wire::stored_name(s.homecal.stored)); cJSON_AddBoolToObject(c, "saved_equal", s.homecal.saved_equal == 1);
        cJSON_AddNumberToObject(c, "gear", s.homecal.gear); cJSON_AddNumberToObject(c, "set", s.homecal.set); cJSON_AddNumberToObject(c, "max_set", s.homecal.max_set);
        cJSON* ax = cJSON_CreateArray();
        for (int i = 0; i < 6; ++i) {
            cJSON* x = cJSON_CreateObject();
            const bool on = (s.homecal.set >> i) & 1;
            cJSON_AddBoolToObject(x, "set", on);
            cJSON_AddNumberToObject(x, "max_steps", s.homecal.max[i]); cJSON_AddNumberToObject(x, "max_deg", r14wire::counts_deg(s.homecal.max[i], ppd));
            if (on) {
                cJSON_AddNumberToObject(x, "offset", s.homecal.off[i]); cJSON_AddNumberToObject(x, "offset_deg", r14wire::counts_deg(s.homecal.off[i], ppd));
                cJSON_AddNumberToObject(x, "dir", s.homecal.dir[i]); cJSON_AddNumberToObject(x, "clock", s.homecal.clk[i]);
                cJSON_AddBoolToObject(x, "at_sensor", s.homecal.off[i] == 0);
            }
            cJSON_AddItemToArray(ax, x);
        }
        cJSON_AddItemToObject(c, "axes", ax);
    }
    cJSON_AddStringToObject(c, "line", s.homecal_board.c_str()); cJSON_AddStringToObject(c, "answer", s.homecal_answer.c_str());
    cJSON_AddItemToObject(o, "homecal", c);
    cJSON_AddNumberToObject(o, "seeks", (double)s.seeks); cJSON_AddNumberToObject(o, "keeps", (double)s.seek_keeps); cJSON_AddNumberToObject(o, "polls", (double)s.seek_polls);
    cJSON_AddItemToObject(o, "guard", guard_json(s));   // APP42
    cJSON_AddStringToObject(o, "confirmation", s.below_source.c_str());
    return o;
}
// APP37: one seek request from the verb's args (degrees: speed_dps, approach_dps, travel_deg; reps, timeout_s, far, dir +1|-1).
bool seek_args(cJSON* a, int mode, r14wire::SeekReq& q, std::string& err) {
    if (!a || !cJSON_GetObjectItem(a, "axis")) { err = "axis 0..5 required"; return false; }
    const int axis = (int)num(a, "axis", -1), dir = (int)num(a, "dir", 1);
    auto flag = [&](const char* k) { cJSON* x = cJSON_GetObjectItem(a, k); return x && (cJSON_IsTrue(x) || (cJSON_IsNumber(x) && x->valuedouble != 0.0)); };
    q = r14wire::seek_req_deg(axis, dir, mode, num(a, "speed_dps", 10.0), num(a, "approach_dps", 1.0), num(a, "travel_deg", 60.0),
                              (int)num(a, "reps", 1), (int)num(a, "timeout_s", 120), flag("far"), flag("down"));
    // APP42 (homing=42 boards; never sent to 39-41): the owner confirms the arm is below home: below_confirmed: true, or below_mask
    // with the axis' bit. Not with down (the firmware's parse_tail: DOWN and BELOW together are malformed).
    q.below = flag("below_confirmed") || (axis >= 0 && axis <= 5 && ((int)num(a, "below_mask", 0) >> axis) & 1);
    if (q.below && q.down) { err = "below_confirmed and down together: the arm cannot be both below and above home"; return false; }
    // APP42b (drop=1 boards only; dropped elsewhere): the owner confirms the arm is ABOVE home (it may be driven down past the 10 deg cap).
    q.above = flag("above_confirmed") || (axis >= 0 && axis <= 5 && ((int)num(a, "above_mask", 0) >> axis) & 1);
    if (q.above && q.below) { err = "below_confirmed and above_confirmed together: choose one"; return false; }
    return true;
}
// APP42b: the request carries the caller's own choice (any of below / above / down / drop given): it wins over rig_load.
static bool home_explicit(cJSON* a) {
    for (const char* k : {"below_confirmed", "below_mask", "above_confirmed", "above_mask", "down", "drop"}) if (a && cJSON_GetObjectItem(a, k)) return true;
    return false;
}
// APP42: the guard-board fields (homing=42 ... hint=1) of r14_seek_status / r14_home_all_status / r14_pcb_status: the board's hints
// (COM:HINT?), the newest guard refusal (SEEK:GUARD / SEEK6:GUARD), the BELOW of the newest homing request and which rule supplied
// it ("owner" / "loaded-rig rule" / "none"), the app's predicted plan, the torque-off dwell and the loaded-rig setting.
cJSON* guard_json(const R14LinkStatus& s) {
    cJSON* o = cJSON_CreateObject();
    const long long ppd = s.ppd_milli;
    cJSON_AddBoolToObject(o, "caps", s.guard42);
    cJSON_AddBoolToObject(o, "drop_caps", s.drop42);   // APP42b: drop=1 (ABOVE, the down caps, the torque-drop homing)
    cJSON_AddStringToObject(o, "rig_load", r14wire::rig_load_name(s.rig_load)); cJSON_AddNumberToObject(o, "dwell_ms", (double)s.rig_dwell_ms);
    // owner | rig_load=loaded (drop) | rig_load=loaded (fell, torque off) | rig_load=loaded (hints below) | none
    cJSON_AddStringToObject(o, "confirmation", s.below_source.c_str()); cJSON_AddStringToObject(o, "rule", s.below_source.c_str());
    cJSON_AddNumberToObject(o, "above_mask", s.above_mask); cJSON_AddNumberToObject(o, "drop_ms", s.drop_ms);
    cJSON_AddNumberToObject(o, "below_mask", s.below_mask); cJSON_AddNumberToObject(o, "below_owner_mask", s.below_owner_mask);
    cJSON_AddStringToObject(o, "below_note", s.below_note.c_str()); cJSON_AddNumberToObject(o, "torque_off_used_ms", (double)s.below_off_ms);
    cJSON_AddStringToObject(o, "plan_predicted", s.plan_predicted.c_str()); cJSON_AddStringToObject(o, "plan_refusal", s.plan_refusal.c_str());
    cJSON* g = cJSON_AddObjectToObject(o, "guard");
    cJSON_AddStringToObject(g, "reason", s.guard_reason.c_str());
    cJSON_AddStringToObject(g, "words", r14wire::guard_words(s.guard_reason));
    cJSON_AddStringToObject(g, "line", s.guard_line.c_str());
    if (s.guard.ok) { cJSON_AddNumberToObject(g, "refused", s.guard.refused); cJSON_AddNumberToObject(g, "hall", s.guard.hall); cJSON_AddNumberToObject(g, "axis", s.guard.axis);
                      cJSON_AddStringToObject(g, "hint", s.guard.hint.c_str());
                      cJSON* nd = cJSON_CreateArray(); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(nd, cJSON_CreateNumber((double)s.guard.need[i]));
                      cJSON_AddItemToObject(g, "need", nd);   // APP42b: the down travel each refused axis would need (counts; -1 not given)
                      cJSON* nd2 = cJSON_CreateArray(); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(nd2, cJSON_CreateNumber(s.guard.need[i] < 0 ? -1.0 : r14wire::counts_deg(s.guard.need[i], ppd)));
                      cJSON_AddItemToObject(g, "need_deg", nd2); }
    {   // APP42b: the torque-drop homing (COM:DROP?, DROP:PHASE, DROP:END, DROP:BUSY)
        cJSON* d = cJSON_AddObjectToObject(o, "drop");
        cJSON_AddBoolToObject(d, "ok", s.drop.ok);
        if (s.drop.ok) {
            cJSON_AddNumberToObject(d, "seq", (double)s.drop.seq); cJSON_AddStringToObject(d, "state", s.drop.state.c_str()); cJSON_AddStringToObject(d, "result", s.drop.result.c_str());
            cJSON_AddNumberToObject(d, "dwell_ms", (double)s.drop.dwell_ms); cJSON_AddNumberToObject(d, "off_ms", (double)s.drop.off_ms);
            cJSON_AddNumberToObject(d, "closed", s.drop.closed); cJSON_AddNumberToObject(d, "open", s.drop.open); cJSON_AddBoolToObject(d, "torque", s.drop.torque == 1);
            cJSON_AddStringToObject(d, "reason", s.drop.reason.c_str());
        }
        cJSON_AddStringToObject(d, "phases", s.drop_phases.c_str());
        cJSON_AddBoolToObject(d, "end_ok", s.drop_end.ok);
        if (s.drop_end.ok) { cJSON_AddStringToObject(d, "end_result", s.drop_end.result.c_str()); cJSON_AddStringToObject(d, "end_reason", s.drop_end.reason.c_str());
                             cJSON_AddNumberToObject(d, "end_closed", s.drop_end.closed); cJSON_AddNumberToObject(d, "end_open", s.drop_end.open); }
        cJSON_AddStringToObject(d, "line", s.drop_line.c_str()); cJSON_AddStringToObject(d, "end_line", s.drop_end_line.c_str()); cJSON_AddStringToObject(d, "busy_line", s.drop_busy.c_str());
    }
    const r14wire::HintState& h = s.hint;
    cJSON* hi = cJSON_AddObjectToObject(o, "hint");
    cJSON_AddBoolToObject(hi, "ok", h.ok);
    if (h.ok) {
        cJSON* ax = cJSON_CreateArray();
        for (int i = 0; i < 6; ++i) {
            cJSON* x = cJSON_CreateObject();
            cJSON_AddNumberToObject(x, "axis", i); cJSON_AddStringToObject(x, "class", r14home::hint_class_name(h.cls[i]));
            cJSON_AddNumberToObject(x, "e", (double)h.e[i]); cJSON_AddNumberToObject(x, "e_deg", r14wire::counts_deg(h.e[i], ppd));
            cJSON_AddNumberToObject(x, "h", (double)h.h[i]); cJSON_AddNumberToObject(x, "h_deg", r14wire::counts_deg(h.h[i], ppd));
            cJSON_AddBoolToObject(x, "closed_at_take", (h.closed >> i) & 1);
            cJSON_AddStringToObject(x, "plan", std::string(1, h.plan[size_t(i)]).c_str());
            cJSON_AddItemToArray(ax, x);
        }
        cJSON_AddItemToObject(hi, "axes", ax);
        cJSON_AddNumberToObject(hi, "gear", h.gear); cJSON_AddStringToObject(hi, "store", h.store.c_str()); cJSON_AddBoolToObject(hi, "moving", h.moving == 1);
        cJSON_AddNumberToObject(hi, "nvs", h.nvs); cJSON_AddNumberToObject(hi, "writes", (double)h.writes); cJSON_AddNumberToObject(hi, "fails", (double)h.fails);
        cJSON_AddNumberToObject(hi, "saves", (double)h.saves); cJSON_AddNumberToObject(hi, "marks", (double)h.marks);
        cJSON_AddStringToObject(hi, "plan", h.plan.c_str()); cJSON_AddNumberToObject(hi, "refused", h.refused); cJSON_AddStringToObject(hi, "refusal", h.refusal.c_str());
        cJSON_AddNumberToObject(hi, "age_ms", s.hint_qpc > 0 ? (R14Link::qpcSeconds() - s.hint_qpc) * 1000.0 : -1.0);
    }
    cJSON_AddStringToObject(hi, "line", s.hint_line.c_str()); cJSON_AddNumberToObject(hi, "reads", (double)s.hint_reads);
    const r14wire::HomeState& hs = s.home_state;
    cJSON* t = cJSON_AddObjectToObject(o, "torque");
    cJSON_AddBoolToObject(t, "known", hs.torque_known());
    if (hs.torque_known()) { cJSON_AddBoolToObject(t, "off", hs.torque_off == 1); cJSON_AddNumberToObject(t, "off_ms", (double)hs.off_ms);
                             cJSON_AddNumberToObject(t, "last_off_ms", (double)hs.last_off_ms); cJSON_AddBoolToObject(t, "ever_on", hs.ever_on == 1); }
    return o;
}
int axis_index(const char* k) {
    static const char* n[] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
    for (int i = 0; i < 6; i++) if (!strcmp(k, n[i])) return i;
    if (k[0] >= '0' && k[0] <= '5' && k[1] == 0) return k[0] - '0';
    return -1;
}
bool has(cJSON* a, const char* k) {
    return a && cJSON_GetObjectItem(a, k) != nullptr;
}
bool boolarg(cJSON* a, const char* k, bool def) {
    cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr;
    if (!v) return def;
    if (cJSON_IsBool(v)) return cJSON_IsTrue(v);
    if (cJSON_IsNumber(v)) return v->valuedouble != 0.0;
    return def;
}
const char* strarg(cJSON* a, const char* k, const char* def) {
    cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr;
    return (v && cJSON_IsString(v)) ? v->valuestring : def;
}

Entity* pick_entity(cJSON* a) {
    if (g_app.entities.empty()) return nullptr;
    cJSON* e = a ? cJSON_GetObjectItem(a, "entity") : nullptr;
    if (e && cJSON_IsNumber(e)) {
        Entity* p = g_app.findEntity(e->valueint);
        if (p) return p;
    }
    return &g_app.entities[0];
}

const char* source_str(InputSource s) {
    switch (s) {
        case InputSource::CapturePlayback: return "capture";
        case InputSource::Plugin:          return "plugin";
    }
    return "?";
}

cJSON* farr(const float* v, int n) {
    cJSON* a = cJSON_CreateArray();
    for (int i = 0; i < n; i++) cJSON_AddItemToArray(a, cJSON_CreateNumber(v[i]));
    return a;
}

// Resolve a recording index from {index} or {name}. Returns -1 if not found.
int resolve_recording(cJSON* a) {
    if (has(a, "index")) {
        int idx = (int)num(a, "index", -1);
        if (idx >= 0 && idx < (int)g_app.saved_recordings.size()) return idx;
        return -1;
    }
    const char* name = strarg(a, "name", nullptr);
    if (name) {
        for (int i = 0; i < (int)g_app.saved_recordings.size(); i++)
            if (strcmp(g_app.saved_recordings[i].name, name) == 0) return i;
    }
    return -1;
}

bool valid_keys(const cJSON* args, const char* const* keys, size_t count) {
    if (!args) return true;
    if (!cJSON_IsObject(args)) return false;
    for (const cJSON* item = args->child; item; item = item->next) {
        bool found = false;
        for (size_t i = 0; i < count; ++i)
            if (item->string && !strcmp(item->string, keys[i])) found = true;
        if (!found) return false;
    }
    return true;
}

bool valid_png_target(const char* path) {
    const std::filesystem::path target(path);
    std::string extension = target.extension().string();
    for (char& c : extension) c = char(std::tolower(static_cast<unsigned char>(c)));
    if (extension != ".png") return false;
    std::error_code error;
    const bool exists = std::filesystem::exists(target, error);
    if (error) return false;
    if (!exists) return true;
    // A screenshot may refresh an existing PNG, but must not overwrite an
    // unrelated file merely renamed with a .png suffix.
    FILE* file = fopen(path, "rb");
    if (!file) return false;
    unsigned char signature[8]{};
    const size_t count = fread(signature, 1, sizeof(signature), file);
    fclose(file);
    const unsigned char png[] = {137, 80, 78, 71, 13, 10, 26, 10};
    return count == sizeof(signature) && !memcmp(signature, png, sizeof(png));
}

// Synthetic documentation inputs, never a hardware capture or a test result.
// Normal capture playback performs filtering, cueing and IK on these samples.
void add_documentation_fixture() {
    if (g_app.entities.empty()) g_app.addEntity("Documentation SIL", EntityType::SIL);
    const char* names[] = {"SYNTHETIC - Six-axis demo", "SYNTHETIC - Step response",
                          "SYNTHETIC - Frequency sweep"};
    for (int fixture = 0; fixture < 3; ++fixture) {
        bool exists = false;
        for (const auto& recording : g_app.saved_recordings)
            if (!strcmp(recording.name, names[fixture])) exists = true;
        if (exists) continue;
        SavedRecording recording{};
        snprintf(recording.name, sizeof(recording.name), "%s", names[fixture]);
        snprintf(recording.source, sizeof(recording.source), "synthetic-docs");
        recording.sample_rate_hz = 100.0;
        recording.created_time = 0.0;
        for (int i = 0; i <= 3000; ++i) {
            RecordSample sample{};
            sample.time = i / recording.sample_rate_hz;
            for (int axis = 0; axis < 6; ++axis) {
                const double frequency = 0.08 + axis * 0.025;
                if (fixture == 0)
                    sample.input[axis] = float((16.0 - axis) * sin(6.283185307179586 * frequency * sample.time));
                else if (fixture == 1)
                    sample.input[axis] = float((sample.time >= 3.0 && sample.time < 15.0) ? (12.0 - axis) : 0.0);
                else {
                    // A 0.5 -> 8 Hz linear chirp on Heave only; illustrative
                    // spectrum content, not measured bandwidth or validation.
                    const double t = sample.time;
                    sample.input[axis] = axis == 2 ? float(5.0 * sin(6.283185307179586 * (0.5 * t + 0.125 * t * t))) : 0.0f;
                }
            }
            recording.samples.push_back(sample);
        }
        g_app.saved_recordings.push_back(std::move(recording));
    }
    g_app.log(-1, "docs", "Loaded synthetic documentation recordings (not hardware measurements)");
}

// ── Offline sequence bake (Phase 3 freeze) ─────────────────────────
// Runs the entity's CURRENT pipeline (input filter + MCA + intensity/gain)
// over a recording at `rate` Hz and encodes each sample to device raw exactly
// as the HIL TX path does (app.cpp:2334-2341): r = scaled/100*home + home,
// clamp, round, swap surge<->sway. Result is byte-identical to live HIL, so
// on-device playback == what the app streams with the same tuning.
struct BakeStats { float mn[6], mx[6]; double sat[6]; int n; };

void interp_recording(const SavedRecording& sr, double t, float out[6]) {
    if (sr.samples.empty()) { for (int i = 0; i < 6; i++) out[i] = 0; return; }
    double dur = sr.samples.back().time;
    if (t < 0) t = 0; if (t > dur) t = dur;
    double fidx = t * sr.sample_rate_hz;
    int idx = (int)fidx;
    if (idx >= (int)sr.samples.size() - 1) {
        memcpy(out, sr.samples.back().input, 6 * sizeof(float)); return;
    }
    float a = (float)(fidx - idx);
    for (int i = 0; i < 6; i++)
        out[i] = sr.samples[idx].input[i] * (1.0f - a) + sr.samples[idx + 1].input[i] * a;
}

bool bake_sequence(int rec_idx, Entity& e, int rate, int bits, double preroll_s,
                   std::vector<uint16_t>& out, BakeStats& st) {
    if (rec_idx < 0 || rec_idx >= (int)g_app.saved_recordings.size()) return false;
    const SavedRecording& sr = g_app.saved_recordings[rec_idx];
    double dur = sr.samples.empty() ? 0.0 : sr.samples.back().time;
    int n = (int)(dur * rate) + 1;

    MotionCueingConfig mca = e.config.mca;            // copy live config (incl. tuning)
    resetMotionCueing(&mca);
    mcaUpdateSampleRate(&mca, (float)rate);
    InputFilterConfig flt = e.config.input_filter;
    resetInputFilter(&flt);
    inputFilterUpdateSampleRate(&flt, (float)rate);
    bool use_flt = flt.enabled != 0;
    bool use_mca = mca.enabled != 0;

    float intensity = e.config.intensity;
    float max_raw = (float)((1u << bits) - 1u);
    float home = max_raw * 0.5f;
    for (int i = 0; i < 6; i++) { st.mn[i] = 1e9f; st.mx[i] = -1e9f; st.sat[i] = 0; }

    // Pre-roll on sample 0 so washout IIRs are settled at output sample 0.
    float s0[6]; interp_recording(sr, 0.0, s0);
    int pre = (int)(preroll_s * rate);
    for (int k = 0; k < pre; k++) {
        float pct[6], t1[6]; memcpy(pct, s0, sizeof(pct));
        if (use_flt) { processInputFilter(&flt, pct, t1); memcpy(pct, t1, sizeof(pct)); }
        if (use_mca) { processMotionCueing(&mca, pct, t1); memcpy(pct, t1, sizeof(pct)); }
    }

    out.clear(); out.reserve((size_t)n * 6);
    for (int k = 0; k < n; k++) {
        float pct[6], t1[6]; interp_recording(sr, (double)k / rate, pct);
        if (use_flt) { processInputFilter(&flt, pct, t1); memcpy(pct, t1, sizeof(pct)); }
        if (use_mca) { processMotionCueing(&mca, pct, t1); memcpy(pct, t1, sizeof(pct)); }
        uint16_t raw[6];
        for (int i = 0; i < 6; i++) {
            float inv = e.config.axis_invert[i] ? -1.0f : 1.0f;
            float sc = pct[i] * (intensity / 100.0f) * (e.config.axis_gain[i] / 100.0f) * inv;
            if (sc < st.mn[i]) st.mn[i] = sc;
            if (sc > st.mx[i]) st.mx[i] = sc;
            if (sc > 100.0f || sc < -100.0f) st.sat[i] += 1.0;
            float r = (sc / 100.0f) * home + home;
            if (r < 0.0f) r = 0.0f; if (r > max_raw) r = max_raw;
            raw[i] = (uint16_t)(r + 0.5f);
        }
        uint16_t tmp = raw[0]; raw[0] = raw[1]; raw[1] = tmp;   // surge<->sway (app->wire)
        for (int i = 0; i < 6; i++) out.push_back(raw[i]);
    }
    st.n = n;
    for (int i = 0; i < 6; i++) st.sat[i] = n ? st.sat[i] / n * 100.0 : 0.0;
    return true;
}

uint32_t crc32_buf(const uint8_t* d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int)(c & 1)));
    }
    return ~c;
}

cJSON* stats_json(const BakeStats& st, int rate) {
    static const char* AX[6] = {"surge","sway","heave","roll","pitch","yaw"};
    cJSON* r = cJSON_CreateObject();
    cJSON_AddNumberToObject(r, "samples", st.n);
    cJSON_AddNumberToObject(r, "rate_hz", rate);
    cJSON_AddNumberToObject(r, "duration_s", rate ? (double)(st.n - 1) / rate : 0.0);
    cJSON* ax = cJSON_CreateObject();
    for (int i = 0; i < 6; i++) {
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "min_pct", st.mn[i]);
        cJSON_AddNumberToObject(o, "max_pct", st.mx[i]);
        cJSON_AddNumberToObject(o, "saturated_pct", st.sat[i]);   // % of samples clipped at rails
        cJSON_AddItemToObject(ax, AX[i], o);
    }
    cJSON_AddItemToObject(r, "axes", ax);
    return r;
}

// ── Command dispatch (runs on the render thread via drain) ──────────
std::string handle(const std::string& line) {
    cJSON* root = cJSON_Parse(line.c_str());
    if (!root) return err_resp(0, "invalid JSON");
    int id = (int)num(root, "id", 0);
    const char* cmd = strarg(root, "cmd", "");
    cJSON* a = cJSON_GetObjectItem(root, "args");   // may be null
    std::string out;

    auto RESULT = [&](cJSON* r){ out = ok_resp(id, r); };
    auto ERR    = [&](const char* m){ out = err_resp(id, m); };

    // Defense in depth: the transport layer also refuses hardware I/O in this
    // mode. Reject before creating a transport, queueing or changing state.
    const bool hardware_command = !strcmp(cmd, "hil_connect") ||
        !strcmp(cmd, "hil_command") ||
        !strcmp(cmd, "geometry_push") || !strcmp(cmd, "mca_push") ||
        !strcmp(cmd, "mca_save") ||
        (!strcmp(cmd, "plugin") && !strcmp(strarg(a, "action", "list"), "activate"));
    if (IsDocumentationMode() && hardware_command) {
        cJSON_Delete(root);
        return err_resp(id, "hardware and live plugin activation are disabled in documentation mode");
    }
    if (IsDocumentationMode() && !strcmp(cmd, "export_sequence")) {
        cJSON_Delete(root);
        return err_resp(id, "sequence file export is disabled in documentation mode");
    }

    if (!strcmp(cmd, "ping")) {
        cJSON* r = cJSON_CreateObject();
        cJSON_AddStringToObject(r, "app", "stewart-platform");
        cJSON_AddNumberToObject(r, "api", 2);
        cJSON_AddBoolToObject(r, "documentation_mode", IsDocumentationMode());
        cJSON_AddNumberToObject(r, "frame_count", g_app.frame_count);
        cJSON_AddNumberToObject(r, "fps", g_app.fps);
        cJSON_AddBoolToObject(r, "running", g_app.running);
        RESULT(r);
    }
    else if (!strcmp(cmd, "capabilities")) {
        static const char* commands[] = {
            "ping", "status", "capabilities", "ui_get", "ui_set", "window_get", "window_set",
            "docs_fixture", "screenshot", "log_tail", "recordings_list", "recordings_reload",
            "play", "stop", "playback_status", "playback_seek", "playback_speed", "playback_loop",
            "mca_presets", "mca_apply_preset", "mca_get", "mca_set", "mca_tilt", "intensity",
            "axis_set", "state", "entities_list", "entity_add", "entity_remove", "hil_connect",
            "plugin", "plugin_params", "plugin_param_set", "serial_ports",
            "settings_save", "motion", "analyze", "export_sequence", "hil_command", "hil_status",
            "hil_raw_mode", "hil_tx_rate", "estop", "entity_enable", "record", "recording_delete",
            "recording_rename", "recordings_save", "geometry_get", "geometry_set", "geometry_push",
            "mca_push", "mca_save", "console_rate", "plugin_stats", "plugin_stream_dump",
            "r14_open", "r14_arm", "r14_stop", "r14_estop", "r14_close", "r14_status", "r14_tilt", "r14_gear", "r14_limit", "r14_css", "r14_cueax",
            "r14_live_tune", "r14_live_get", "r14_metrics", "r14_env",
            "r14_hall", "r14_seek", "r14_seek_status", "r14_home_ref", "r14_homecal_set", "r14_homecal_max", "r14_homecal_off", "r14_homecal_save",
            "r14_homecal_load", "r14_homecal_read", "r14_home_stop", "r14_home_finetune", "r14_home_all", "r14_home_all_status", "r14_pcb_status", "r14_field",
            "r14_rig_load", "r14_home_after", "r14_autohome", "r14_pause_set", "r14_pause_resume", "r14_pause_read",
            "profile_list", "profile_get", "profile_set", "profile_save", "profile_state",   // build 43: per-game cue profiles
            "debug_stall", "perf", "perf_reset", "quit"
        };
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "api", 2);
        cJSON_AddBoolToObject(r, "documentation_mode", IsDocumentationMode());
        cJSON_AddBoolToObject(r, "hardware_io_allowed", !IsDocumentationMode());
        cJSON_AddNumberToObject(r, "frame_count", g_app.frame_count);
        cJSON_AddItemToObject(r, "commands", cJSON_CreateStringArray(commands, int(sizeof(commands) / sizeof(commands[0]))));
        cJSON_AddItemToObject(r, "ui", UIAutomationState());
        RESULT(r);
    }
    else if (!strcmp(cmd, "ui_get")) {
        RESULT(UIAutomationState());
    }
    else if (!strcmp(cmd, "ui_set")) {
        std::string error;
        cJSON* r = UIAutomationConfigure(a, error);
        if (r) RESULT(r); else ERR(error.c_str());
    }
    else if (!strcmp(cmd, "window_get") || !strcmp(cmd, "window_set")) {
        const char* keys[] = {"width", "height"};
        int width = 0, height = 0;
        GetAppWindowSize(&width, &height);
        if (!strcmp(cmd, "window_set")) {
            cJSON* w = a ? cJSON_GetObjectItem(a, "width") : nullptr;
            cJSON* h = a ? cJSON_GetObjectItem(a, "height") : nullptr;
            if (!valid_keys(a, keys, 2) || !cJSON_IsNumber(w) || !cJSON_IsNumber(h) ||
                !std::isfinite(w->valuedouble) || !std::isfinite(h->valuedouble) ||
                w->valuedouble != w->valueint || h->valuedouble != h->valueint ||
                w->valueint < 960 || w->valueint > 3840 || h->valueint < 640 || h->valueint > 2160) {
                ERR("window_set requires integer width 960..3840 and height 640..2160 only");
            } else if (!SetAppWindowSize(w->valueint, h->valueint)) {
                ERR("window resize unavailable");
            } else GetAppWindowSize(&width, &height);
        }
        if (out.empty()) {
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "width", width);
            cJSON_AddNumberToObject(r, "height", height);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "docs_fixture")) {
        if (!IsDocumentationMode()) ERR("docs_fixture requires an isolated documentation-mode launch");
        else if (a && (!cJSON_IsObject(a) || a->child)) ERR("docs_fixture takes no arguments");
        else {
            add_documentation_fixture();
            cJSON* r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "source", "synthetic-docs");
            cJSON_AddBoolToObject(r, "hardware_data", false);
            cJSON_AddNumberToObject(r, "recordings", double(g_app.saved_recordings.size()));
            cJSON_AddStringToObject(r, "note", "In-memory synthetic inputs; use play for the real playback/MCA/IK pipeline");
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "status")) {
        cJSON* r = cJSON_CreateObject();
        cJSON_AddBoolToObject(r, "documentation_mode", IsDocumentationMode());
        cJSON_AddBoolToObject(r, "running", g_app.running);
        cJSON_AddNumberToObject(r, "fps", g_app.fps);
        cJSON_AddNumberToObject(r, "frame_count", g_app.frame_count);
        cJSON_AddBoolToObject(r, "motion_started", g_app.motion_started);
        cJSON_AddStringToObject(r, "input_source", source_str(g_app.input_source));
        cJSON_AddNumberToObject(r, "recordings", (double)g_app.saved_recordings.size());
        cJSON* ents = cJSON_CreateArray();
        for (auto& e : g_app.entities) {
            cJSON* o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "id", e.id);
            cJSON_AddStringToObject(o, "name", e.name);
            cJSON_AddStringToObject(o, "type", e.type == EntityType::HIL ? "HIL" : "SIL");
            cJSON_AddBoolToObject(o, "enabled", e.enabled);
            cJSON_AddItemToArray(ents, o);
        }
        cJSON_AddItemToObject(r, "entities", ents);
        cJSON* cap = cJSON_CreateObject();
        cJSON_AddBoolToObject(cap, "playing", g_app.capture_playing);
        cJSON_AddNumberToObject(cap, "index", g_app.capture_playback_idx);
        cJSON_AddBoolToObject(cap, "loop", g_app.capture_loop);
        cJSON_AddNumberToObject(cap, "speed", g_app.capture_speed);
        if (g_app.capture_playback_idx >= 0 &&
            g_app.capture_playback_idx < (int)g_app.saved_recordings.size())
            cJSON_AddStringToObject(cap, "name",
                g_app.saved_recordings[g_app.capture_playback_idx].name);
        cJSON_AddItemToObject(r, "capture", cap);
        RESULT(r);
    }
    else if (!strcmp(cmd, "screenshot")) {
        std::error_code path_error;
        std::filesystem::path temporary = std::filesystem::temp_directory_path(path_error);
        const std::string default_path = path_error ? "stewart_shot.png" :
            (temporary / "stewart_shot.png").string();
        const char* path = strarg(a, "path", default_path.c_str());
        int w = 0, h = 0;
        if (!valid_png_target(path)) {
            ERR("screenshot target must be a .png path; existing non-PNG files cannot be overwritten");
        } else if (CaptureWindowPNG(path, &w, &h)) {
            cJSON* r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "path", path);
            cJSON_AddNumberToObject(r, "width", w);
            cJSON_AddNumberToObject(r, "height", h);
            cJSON_AddNumberToObject(r, "frame_count", g_app.frame_count);
            cJSON_AddBoolToObject(r, "documentation_mode", IsDocumentationMode());
            RESULT(r);
        } else ERR("capture failed");
    }
    else if (!strcmp(cmd, "log_tail")) {
        int n = (int)num(a, "n", 30);
        if (n < 1) n = 1; if (n > 500) n = 500;
        const char* src_filter = strarg(a, "source", nullptr);
        int total = (int)g_app.console_log.size();
        // Walk backwards collecting up to n (filtered) lines, then emit in order.
        std::vector<int> keep;
        for (int i = total - 1; i >= 0 && (int)keep.size() < n; i--) {
            if (src_filter && strcmp(g_app.console_log[i].source, src_filter) != 0)
                continue;
            keep.push_back(i);
        }
        cJSON* arr = cJSON_CreateArray();
        for (int k = (int)keep.size() - 1; k >= 0; k--) {
            auto& L = g_app.console_log[keep[k]];
            cJSON* o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "t", L.timestamp);
            cJSON_AddStringToObject(o, "source", L.source);
            cJSON_AddStringToObject(o, "msg", L.message);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* r = cJSON_CreateObject();
        cJSON_AddItemToObject(r, "lines", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "recordings_list")) {
        cJSON* arr = cJSON_CreateArray();
        for (int i = 0; i < (int)g_app.saved_recordings.size(); i++) {
            auto& s = g_app.saved_recordings[i];
            cJSON* o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "index", i);
            cJSON_AddStringToObject(o, "name", s.name);
            cJSON_AddNumberToObject(o, "rate_hz", s.sample_rate_hz);
            cJSON_AddNumberToObject(o, "duration_s", s.duration());
            cJSON_AddNumberToObject(o, "samples", (double)s.samples.size());
            cJSON_AddStringToObject(o, "source", s.source);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* r = cJSON_CreateObject();
        cJSON_AddItemToObject(r, "recordings", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "recordings_reload")) {
        g_app.loadRecordingsFromDisk();
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "count", (double)g_app.saved_recordings.size());
        RESULT(r);
    }
    else if (!strcmp(cmd, "play")) {
        int idx = resolve_recording(a);
        if (idx < 0) { ERR("recording not found"); }
        else {
            if (has(a, "loop"))  g_app.capture_loop  = boolarg(a, "loop", true);
            if (has(a, "speed")) g_app.capture_speed = (float)num(a, "speed", 1.0);
            g_app.motion_started = true;               // required: update() gates on this
            g_app.start_ramp_active = false;
            g_app.startCapturePlayback(idx);
            cJSON* r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "playing", true);
            cJSON_AddNumberToObject(r, "index", idx);
            cJSON_AddStringToObject(r, "name", g_app.saved_recordings[idx].name);
            cJSON_AddBoolToObject(r, "loop", g_app.capture_loop);
            cJSON_AddNumberToObject(r, "speed", g_app.capture_speed);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "stop")) {
        g_app.stopCapturePlayback();
        RESULT(nullptr);
    }
    else if (!strcmp(cmd, "playback_status")) {
        cJSON* r = cJSON_CreateObject();
        cJSON_AddBoolToObject(r, "playing", g_app.capture_playing);
        cJSON_AddNumberToObject(r, "index", g_app.capture_playback_idx);
        cJSON_AddNumberToObject(r, "cursor", g_app.capture_play_cursor);
        cJSON_AddBoolToObject(r, "loop", g_app.capture_loop);
        cJSON_AddNumberToObject(r, "speed", g_app.capture_speed);
        if (g_app.capture_playing)
            cJSON_AddNumberToObject(r, "elapsed_s",
                (g_app.frame_time - g_app.capture_start_time) * g_app.capture_speed);
        if (g_app.capture_playback_idx >= 0 &&
            g_app.capture_playback_idx < (int)g_app.saved_recordings.size()) {
            auto& s = g_app.saved_recordings[g_app.capture_playback_idx];
            cJSON_AddNumberToObject(r, "duration_s", s.duration());
            cJSON_AddStringToObject(r, "name", s.name);
        }
        RESULT(r);
    }
    else if (!strcmp(cmd, "playback_seek")) {
        if (!g_app.capture_playing) { ERR("not playing"); }
        else {
            double t = num(a, "t", 0.0);
            double sp = g_app.capture_speed > 0 ? g_app.capture_speed : 1.0;
            g_app.capture_start_time = g_app.frame_time - t / sp;
            RESULT(nullptr);
        }
    }
    else if (!strcmp(cmd, "playback_speed")) {
        float v = (float)num(a, "value", 1.0);
        if (v < 0.05f) v = 0.05f; if (v > 5.0f) v = 5.0f;
        g_app.capture_speed = v;
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "speed", v);
        RESULT(r);
    }
    else if (!strcmp(cmd, "playback_loop")) {
        g_app.capture_loop = boolarg(a, "value", true);
        cJSON* r = cJSON_CreateObject();
        cJSON_AddBoolToObject(r, "loop", g_app.capture_loop);
        RESULT(r);
    }
    else if (!strcmp(cmd, "mca_presets")) {
        cJSON* arr = cJSON_CreateArray();
        for (int i = 0; i < (int)g_app.mca_presets.size(); i++) {
            auto& p = g_app.mca_presets[i];
            cJSON* o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "index", i);
            cJSON_AddStringToObject(o, "name", p.name);
            cJSON_AddBoolToObject(o, "builtin", p.is_builtin);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* r = cJSON_CreateObject();
        cJSON_AddItemToObject(r, "presets", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "mca_apply_preset")) {
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else {
            int idx = -1;
            if (has(a, "index")) idx = (int)num(a, "index", -1);
            else {
                const char* nm = strarg(a, "preset", strarg(a, "name", nullptr));
                if (nm) for (int i = 0; i < (int)g_app.mca_presets.size(); i++)
                    if (strcmp(g_app.mca_presets[i].name, nm) == 0) { idx = i; break; }
            }
            if (idx < 0 || idx >= (int)g_app.mca_presets.size()) ERR("preset not found");
            else {
                g_app.loadMcaPreset(idx, e->config.mca, e->config.intensity,
                                    e->config.axis_gain);
                g_app.settings_dirty = true;
                g_app.pushCueSettingsToDevice(*e);
                cJSON* r = cJSON_CreateObject();
                cJSON_AddStringToObject(r, "applied", g_app.mca_presets[idx].name);
                cJSON_AddNumberToObject(r, "entity", e->id);
                cJSON_AddNumberToObject(r, "intensity", e->config.intensity);
                RESULT(r);
            }
        }
    }
    else if (!strcmp(cmd, "mca_get")) {
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else {
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "entity", e->id);
            cJSON_AddBoolToObject(r, "mca_enabled", e->config.mca.enabled);
            cJSON_AddNumberToObject(r, "intensity", e->config.intensity);
            cJSON_AddItemToObject(r, "axis_gain", farr(e->config.axis_gain, 6));
            float inv[6]; for (int i = 0; i < 6; i++) inv[i] = e->config.axis_invert[i] ? 1.f : 0.f;
            cJSON_AddItemToObject(r, "axis_invert", farr(inv, 6));
            cJSON_AddBoolToObject(r, "input_filter_enabled", e->config.input_filter.enabled);
            cJSON* tilt = cJSON_CreateObject();
            cJSON_AddBoolToObject(tilt, "enabled",    e->config.mca.tilt.enabled);
            cJSON_AddNumberToObject(tilt, "surge_gain", e->config.mca.tilt.surge_gain); // surge->pitch
            cJSON_AddNumberToObject(tilt, "sway_gain",  e->config.mca.tilt.sway_gain);  // sway->roll
            cJSON_AddNumberToObject(tilt, "fc",         e->config.mca.tilt.fc);
            cJSON_AddNumberToObject(tilt, "Q",          e->config.mca.tilt.Q);
            cJSON_AddItemToObject(r, "tilt", tilt);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "mca_set")) {
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else {
            if (has(a, "mca_enabled")) e->config.mca.enabled = boolarg(a, "mca_enabled", true);
            if (has(a, "intensity"))   e->config.intensity   = (float)num(a, "intensity", 100.0);
            cJSON* g = a ? cJSON_GetObjectItem(a, "axis_gain") : nullptr;
            if (g && cJSON_IsArray(g))
                for (int i = 0; i < 6 && i < cJSON_GetArraySize(g); i++)
                    e->config.axis_gain[i] = (float)cJSON_GetArrayItem(g, i)->valuedouble;
            cJSON* iv = a ? cJSON_GetObjectItem(a, "axis_invert") : nullptr;
            if (iv && cJSON_IsArray(iv))
                for (int i = 0; i < 6 && i < cJSON_GetArraySize(iv); i++)
                    e->config.axis_invert[i] = cJSON_IsTrue(cJSON_GetArrayItem(iv, i)) ||
                                               cJSON_GetArrayItem(iv, i)->valuedouble != 0.0;
            g_app.settings_dirty = true;
            g_app.pushCueSettingsToDevice(*e);
            RESULT(nullptr);
        }
    }
    else if (!strcmp(cmd, "mca_tilt")) {
        // Tilt coordination: route sustained surge->pitch and sway->roll so
        // gravity simulates sustained accel (and it reads visually).
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else {
            MotionCueingConfig* m = &e->config.mca;
            if (has(a, "enabled"))    mcaSetTiltEnabled(m, boolarg(a, "enabled", true) ? 1 : 0);
            if (has(a, "surge_gain")) mcaSetTiltSurgeGain(m, (float)num(a, "surge_gain", 0));
            if (has(a, "sway_gain"))  mcaSetTiltSwayGain(m, (float)num(a, "sway_gain", 0));
            if (has(a, "fc"))         mcaSetTiltFc(m, (float)num(a, "fc", 0));
            if (has(a, "Q"))          mcaSetTiltQ(m, (float)num(a, "Q", 0));
            g_app.settings_dirty = true;
            g_app.pushCueSettingsToDevice(*e);
            cJSON* r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "enabled", m->tilt.enabled);
            cJSON_AddNumberToObject(r, "surge_gain", m->tilt.surge_gain);
            cJSON_AddNumberToObject(r, "sway_gain", m->tilt.sway_gain);
            cJSON_AddNumberToObject(r, "fc", m->tilt.fc);
            cJSON_AddNumberToObject(r, "Q", m->tilt.Q);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "intensity")) {
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else { e->config.intensity = (float)num(a, "value", 100.0);
               g_app.settings_dirty = true;
               g_app.pushCueSettingsToDevice(*e);
               cJSON* r = cJSON_CreateObject();
               cJSON_AddNumberToObject(r, "intensity", e->config.intensity);
               RESULT(r); }
    }
    else if (!strcmp(cmd, "axis_set")) {
        Entity* e = pick_entity(a);
        int ax = (int)num(a, "axis", -1);
        if (!e) ERR("no entity");
        else if (ax < 0 || ax > 5) ERR("axis must be 0..5");
        else {
            if (has(a, "gain"))   e->config.axis_gain[ax]   = (float)num(a, "gain", 100.0);
            if (has(a, "invert")) e->config.axis_invert[ax] = boolarg(a, "invert", false);
            g_app.settings_dirty = true;
            g_app.pushCueSettingsToDevice(*e);
            RESULT(nullptr);
        }
    }
    else if (!strcmp(cmd, "state")) {
        Entity* e = pick_entity(a);
        if (!e) { ERR("no entity"); }
        else {
            auto& st = e->state;
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "entity", e->id);
            cJSON_AddItemToObject(r, "input_pct",       farr(st.input_pct, 6));
            cJSON_AddItemToObject(r, "input_physical",  farr(st.input_physical, 6));
            cJSON_AddItemToObject(r, "output_angles_deg", farr(st.output_angles_deg, 6));
            cJSON_AddItemToObject(r, "servo_util",      farr(st.servo_util, 6));
            cJSON_AddNumberToObject(r, "max_util", st.max_util);
            cJSON_AddNumberToObject(r, "valid_mask", st.valid_mask);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "entities_list")) {
        cJSON* arr = cJSON_CreateArray();
        for (auto& e : g_app.entities) {
            cJSON* o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "id", e.id);
            cJSON_AddStringToObject(o, "name", e.name);
            cJSON_AddStringToObject(o, "type", e.type == EntityType::HIL ? "HIL" : "SIL");
            cJSON_AddBoolToObject(o, "enabled", e.enabled);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* r = cJSON_CreateObject();
        cJSON_AddItemToObject(r, "entities", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "entity_add")) {
        const char* nm = strarg(a, "name", "Entity");
        EntityType t = (strarg(a, "type", "SIL")[0] == 'H') ? EntityType::HIL : EntityType::SIL;
        Entity& e = g_app.addEntity(nm, t);
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "id", e.id);
        RESULT(r);
    }
    else if (!strcmp(cmd, "entity_remove")) {
        g_app.removeEntity((int)num(a, "id", -1));
        RESULT(nullptr);
    }
    else if (!strcmp(cmd, "hil_connect")) {
        // Headless equivalent of the GUI "Connect (Network)" button: attach a
        // UdpTransport to a HIL entity so it talks straight to the controller's
        // own Ethernet and runs the normal FINGERPRINT handshake. Runs on the
        // render thread (queued) exactly like the GUI, so it's thread-safe.
        // There is no default host: "host" is required unless the picked HIL entity already has one set.
        Entity* e = pick_entity(a);
        const bool have_hil = e && e->type == EntityType::HIL;
        std::string host = strarg(a, "host", have_hil ? e->hil_host : "");
        if (host.empty()) {
            ERR("hil_connect needs \"host\" (the controller's IP or hostname): there is no default host");
        } else {
            if (!have_hil)
                e = &g_app.addEntity(strarg(a, "name", "Network HIL"), EntityType::HIL);
            snprintf(e->hil_host, sizeof(e->hil_host), "%s", host.c_str());
            e->hil_udp_port = (int)num(a, "udp_port", 4210);   // ETH_UDP_PORT in the firmware
            auto up = std::make_shared<UdpTransport>(e->hil_host, e->hil_udp_port);
            g_app.beginNetworkHil(*e, up);   // direct ESP32 mode with handshake
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "id", e->id);
            cJSON_AddStringToObject(r, "host", e->hil_host);
            cJSON_AddNumberToObject(r, "udp_port", e->hil_udp_port);
            cJSON_AddBoolToObject(r, "open", up->isOpen());
            cJSON_AddBoolToObject(r, "direct", true);   // always: kept for callers that read it
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "plugin")) {
        // List input plugins, or activate one as the live motion source. The GUI
        // only activates a plugin on a source *switch*; if the source is already
        // Plugin at Start, activation never fires -> zero motion. This forces it.
        const char* action = strarg(a, "action", "list");
        if (!strcmp(action, "activate")) {
            int idx = has(a, "index") ? (int)num(a, "index", -1) : -1;
            if (idx < 0) {
                const char* nm = strarg(a, "name", nullptr);
                if (nm) for (int i = 0; i < g_app.plugin_mgr.pluginCount(); i++) {
                    const char* pn = g_app.plugin_mgr.pluginName(i);
                    if (pn && strstr(pn, nm)) { idx = i; break; }
                }
            }
            if (idx < 0 || idx >= g_app.plugin_mgr.pluginCount()) { ERR("plugin not found"); }
            else {
                float sr = (float)num(a, "rate", 50.0);
                g_app.active_plugin_idx = idx;
                g_app.input_source = InputSource::Plugin;
                g_app.motion_started = true;
                bool ok = g_app.plugin_mgr.activatePlugin(idx, sr);
                const char* pn = g_app.plugin_mgr.pluginName(idx);
                cJSON* r = cJSON_CreateObject();
                cJSON_AddNumberToObject(r, "active", idx);
                cJSON_AddStringToObject(r, "name", pn ? pn : "");
                cJSON_AddBoolToObject(r, "activated", ok);
                RESULT(r);
            }
        } else {
            cJSON* arr = cJSON_CreateArray();
            for (int i = 0; i < g_app.plugin_mgr.pluginCount(); i++) {
                cJSON* o = cJSON_CreateObject();
                cJSON_AddNumberToObject(o, "index", i);
                const char* pn = g_app.plugin_mgr.pluginName(i);
                cJSON_AddStringToObject(o, "name", pn ? pn : "?");
                cJSON_AddItemToArray(arr, o);
            }
            cJSON* r = cJSON_CreateObject();
            cJSON_AddItemToObject(r, "plugins", arr);
            cJSON_AddNumberToObject(r, "active", g_app.active_plugin_idx);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "plugin_params") || !strcmp(cmd, "plugin_param_set")) {
        const char* keys[] = {"index", "name", "value"};
        const bool setting = !strcmp(cmd, "plugin_param_set");
        const int active = g_app.plugin_mgr.activeIndex();
        cJSON* index_arg = a ? cJSON_GetObjectItem(a, "index") : nullptr;
        const int index = index_arg && cJSON_IsNumber(index_arg) ? index_arg->valueint : active;
        if (!valid_keys(a, keys, setting ? 3 : 1) ||
            (index_arg && (!cJSON_IsNumber(index_arg) || index_arg->valuedouble != index_arg->valueint))) {
            ERR("invalid plugin parameter arguments");
        } else if (index < 0 || index >= g_app.plugin_mgr.pluginCount()) {
            ERR("plugin index not found (specify index or activate a plugin)");
        } else {
            const auto& plugin = g_app.plugin_mgr.plugins()[index];
            const StewartPluginInfo* info = plugin.info;
            if (!info) ERR("plugin metadata unavailable");
            else if (setting) {
                const char* name = strarg(a, "name", "");
                cJSON* value = a ? cJSON_GetObjectItem(a, "value") : nullptr;
                const StewartParamDef* param = nullptr;
                for (int i = 0; i < info->param_count; ++i)
                    if (!strcmp(info->params[i].name, name)) param = &info->params[i];
                if (IsDocumentationMode()) ERR("live plugin parameters cannot be changed in documentation mode");
                else if (index != active || !plugin.fn_set_param) ERR("plugin must be active and support parameter changes");
                else if (!param) ERR("unknown plugin parameter");
                else if (!cJSON_IsNumber(value) || !std::isfinite(value->valuedouble) ||
                         value->valuedouble < param->min_val || value->valuedouble > param->max_val ||
                         (param->type != STEWART_PARAM_FLOAT && floor(value->valuedouble) != value->valuedouble)) {
                    ERR("parameter value is outside its declared range or type");
                } else {
                    g_app.plugin_mgr.setParam(name, float(value->valuedouble));
                    g_app.settings_dirty = true;
                    cJSON* r = cJSON_CreateObject();
                    cJSON_AddNumberToObject(r, "index", index);
                    cJSON_AddStringToObject(r, "name", name);
                    cJSON_AddNumberToObject(r, "value", value->valuedouble);
                    RESULT(r);
                }
            } else {
                cJSON* r = cJSON_CreateObject();
                cJSON_AddNumberToObject(r, "index", index);
                cJSON_AddStringToObject(r, "name", info->name);
                cJSON* params = cJSON_CreateArray();
                for (int i = 0; i < info->param_count; ++i) {
                    const auto& param = info->params[i];
                    float value = param.default_val;
                    for (const auto& current : plugin.param_values)
                        if (current.name == param.name) value = current.value;
                    cJSON* p = cJSON_CreateObject();
                    cJSON_AddStringToObject(p, "name", param.name);
                    cJSON_AddStringToObject(p, "label", param.display_name ? param.display_name : param.name);
                    cJSON_AddNumberToObject(p, "type", param.type);
                    cJSON_AddNumberToObject(p, "min", param.min_val);
                    cJSON_AddNumberToObject(p, "max", param.max_val);
                    cJSON_AddNumberToObject(p, "value", value);
                    cJSON_AddItemToArray(params, p);
                }
                cJSON_AddItemToObject(r, "parameters", params);
                RESULT(r);
            }
        }
    }
    else if (!strncmp(cmd, "profile_", 8)) {   // build 43: per-game cue profiles (profile_api.cpp)
        cJSON* pr = nullptr; std::string perr;
        if (!profile_api(cmd, a, &pr, perr)) ERR("unknown command");
        else if (!perr.empty()) { if (pr) cJSON_Delete(pr); ERR(perr.c_str()); }
        else RESULT(pr);
    }
    else if (!strcmp(cmd, "plugin_stats")) {
        // State and counters of the ACTIVE input plugin plus what the host
        // itself counted. Read only.
        const char* keys[] = {"index"};
        const int active = g_app.plugin_mgr.activeIndex();
        cJSON* index_arg = a ? cJSON_GetObjectItem(a, "index") : nullptr;
        if (!valid_keys(a, keys, 1) || (index_arg && !cJSON_IsNumber(index_arg))) {
            ERR("invalid plugin_stats arguments");
        } else if (active < 0 || active >= g_app.plugin_mgr.pluginCount()) {
            ERR("no active plugin");
        } else if (index_arg && index_arg->valueint != active) {
            // A plugin that is not active is not initialised: its numbers
            // would be those of an earlier session.
            ERR("plugin is not active");
        } else {
            const auto& plugin = g_app.plugin_mgr.plugins()[active];
            std::vector<PluginStatRow> rows;
            const char* source = CollectPluginStats(plugin, rows);
            const double now = PluginManager::steadySeconds();
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "index", active);
            cJSON_AddStringToObject(r, "name", plugin.info && plugin.info->name ? plugin.info->name : "");
            cJSON_AddStringToObject(r, "version", plugin.info && plugin.info->version ? plugin.info->version : "");
            cJSON_AddStringToObject(r, "source", source);
            cJSON_AddBoolToObject(r, "stream_export", plugin.fn_stream_read != nullptr);

            cJSON* pl = cJSON_CreateObject();
            for (const auto& row : rows) {
                cJSON_AddNumberToObject(pl, row.name.c_str(), row.value);
                if (row.has_text)
                    cJSON_AddStringToObject(pl, (row.name + "_text").c_str(), row.text.c_str());
            }
            cJSON_AddItemToObject(r, "plugin", pl);

            // Host view of the per-frame path. The plugin block above is
            // refreshed by process(); if process() has not run lately (motion
            // stopped, other source selected) it is old, and "stale" says so.
            cJSON* h = cJSON_CreateObject();
            const double age_ms = plugin.last_process_s > 0.0 ? (now - plugin.last_process_s) * 1000.0 : -1.0;
            const double span = plugin.last_process_s - plugin.first_process_s;
            cJSON_AddNumberToObject(h, "process_calls", (double)plugin.process_calls);
            cJSON_AddNumberToObject(h, "process_fail", (double)plugin.process_fail);
            cJSON_AddNumberToObject(h, "process_changed", (double)plugin.process_changed);
            cJSON_AddNumberToObject(h, "process_span_s", span > 0.0 ? span : 0.0);
            cJSON_AddNumberToObject(h, "process_calls_hz", span > 0.0 ? (double)(plugin.process_calls - 1) / span : 0.0);
            cJSON_AddNumberToObject(h, "process_changed_hz", span > 0.0 ? (double)plugin.process_changed / span : 0.0);
            cJSON_AddNumberToObject(h, "last_process_age_ms", age_ms);
            cJSON_AddBoolToObject(h, "stale", age_ms < 0.0 || age_ms > 500.0);
            cJSON_AddBoolToObject(h, "motion_started", g_app.motion_started);
            cJSON_AddBoolToObject(h, "source_is_plugin", g_app.input_source == InputSource::Plugin);
            cJSON_AddNumberToObject(h, "fps", g_app.fps);
            cJSON_AddItemToObject(r, "host", h);

            // Stream thread (independent of rendering). Only for a plugin
            // with the stream export; otherwise active = false, all zero.
            const InputStreamCounters c = g_app.input_stream.counters();
            cJSON* st = cJSON_CreateObject();
            cJSON_AddBoolToObject(st, "active", c.active);
            cJSON_AddNumberToObject(st, "epoch", c.epoch);
            cJSON_AddNumberToObject(st, "pumps", (double)c.pumps);
            cJSON_AddNumberToObject(st, "busy", (double)c.busy);
            cJSON_AddNumberToObject(st, "errors", (double)c.errors);
            cJSON_AddNumberToObject(st, "drained", (double)c.drained);
            cJSON_AddNumberToObject(st, "first_seq", (double)c.first_seq);
            cJSON_AddNumberToObject(st, "last_seq", (double)c.last_seq);
            cJSON_AddNumberToObject(st, "seq_breaks", (double)c.seq_breaks);
            cJSON_AddNumberToObject(st, "seq_missing", (double)c.seq_missing);
            cJSON_AddNumberToObject(st, "overruns", (double)c.overruns);
            cJSON_AddNumberToObject(st, "pending", (double)c.pending);
            cJSON_AddNumberToObject(st, "settled", (double)c.settled);
            cJSON_AddNumberToObject(st, "resync", (double)c.resync);
            cJSON_AddNumberToObject(st, "src_time_back", (double)c.src_time_back);
            cJSON_AddNumberToObject(st, "max_batch", c.max_batch);
            cJSON_AddNumberToObject(st, "rate_hz", c.rate_hz);
            cJSON_AddNumberToObject(st, "delay_ms_mean", c.delay_ms_mean);
            cJSON_AddNumberToObject(st, "delay_ms_max", c.delay_ms_max);
            cJSON_AddNumberToObject(st, "excess_gap_ms_max", c.excess_gap_ms_max);
            cJSON_AddNumberToObject(st, "pump_gap_ms_max", c.pump_gap_ms_max);
            cJSON_AddNumberToObject(st, "clock_uncert_ms", c.clock_uncert_ms);
            cJSON* hist = cJSON_CreateArray();
            for (int i = 0; i < 8; i++) cJSON_AddItemToArray(hist, cJSON_CreateNumber((double)c.delay_hist[i]));
            cJSON_AddItemToObject(st, "delay_hist_lt_1_2_5_10_20_50_100_ms_more", hist);
            cJSON_AddNumberToObject(st, "tap_total", (double)c.tap_total);
            cJSON_AddItemToObject(r, "stream", st);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "plugin_stream_dump") || !strcmp(cmd, "debug_stall")) {
        // Measurement helpers. Both hold up the render thread (a file write,
        // a deliberate sleep), so neither runs while a controller link is open.
        bool link_open = false;
        for (auto& e : g_app.entities)
            if (e.type == EntityType::HIL && e.serial && e.serial->isOpen()) link_open = true;
        if (IsDocumentationMode()) ERR("not available in documentation mode");
        else if (link_open) ERR("refused: a HIL transport is open");
        else if (!strcmp(cmd, "plugin_stream_dump")) {
            const char* keys[] = {"path"};
            const char* path = strarg(a, "path", "");
            if (!valid_keys(a, keys, 1) || !path[0]) ERR("plugin_stream_dump needs {path}");
            else {
                std::vector<HostSample> rows;
                g_app.input_stream.snapshot(rows);
                if (!InputStreamStage::writeCsv(path, rows)) ERR("cannot write file");
                else {
                    cJSON* r = cJSON_CreateObject();
                    cJSON_AddStringToObject(r, "path", path);
                    cJSON_AddNumberToObject(r, "rows", (double)rows.size());
                    cJSON_AddNumberToObject(r, "first_seq", rows.empty() ? 0.0 : (double)rows.front().s.seq);
                    cJSON_AddNumberToObject(r, "last_seq", rows.empty() ? 0.0 : (double)rows.back().s.seq);
                    cJSON_AddNumberToObject(r, "tap_size", InputStreamStage::TAP_SIZE);
                    RESULT(r);
                }
            }
        } else {
            // Test hook: block the render thread for {ms} to imitate a frame
            // stall. Exists only when the app was started with
            // STEWART_TEST_HOOKS=1.
            const char* keys[] = {"ms"};
            const char* hooks = getenv("STEWART_TEST_HOOKS");
            const double ms = num(a, "ms", -1.0);
            if (!hooks || strcmp(hooks, "1")) ERR("debug_stall needs STEWART_TEST_HOOKS=1");
            else if (!valid_keys(a, keys, 1) || !(ms >= 1.0 && ms <= 5000.0)) ERR("debug_stall needs {ms: 1..5000}");
            else {
                const double t0 = PluginManager::steadySeconds();
                std::this_thread::sleep_for(std::chrono::microseconds((long long)(ms * 1000.0)));
                cJSON* r = cJSON_CreateObject();
                cJSON_AddNumberToObject(r, "requested_ms", ms);
                cJSON_AddNumberToObject(r, "stalled_ms", (PluginManager::steadySeconds() - t0) * 1000.0);
                RESULT(r);
            }
        }
    }
    else if (!strcmp(cmd, "serial_ports")) {
        cJSON* arr = cJSON_CreateArray();
        for (auto& p : SerialPort::enumerate()) {
            cJSON* o = cJSON_CreateObject();
            cJSON_AddStringToObject(o, "port", p.port.c_str());
            cJSON_AddStringToObject(o, "desc", p.desc.c_str());
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* r = cJSON_CreateObject();
        cJSON_AddItemToObject(r, "ports", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "settings_save")) {
        g_app.saveSettings();
        RESULT(nullptr);
    }
    else if (!strcmp(cmd, "motion")) {
        g_app.motion_started = boolarg(a, "on", true);
        if (!g_app.motion_started) g_app.r14.bumpStop();   // review M3: the R14 run ends at once, not a frame later
        cJSON* r = cJSON_CreateObject();
        cJSON_AddBoolToObject(r, "motion_started", g_app.motion_started);
        RESULT(r);
    }
    else if (!strcmp(cmd, "r14_open")) {
        // APP35, build 35: "cueax": {"mode": "none"|"set"|"verify", "save": bool, "gain_milli": [6], "lp_mhz": [6]} (r14_cueax.h
        // CueAxPlan; app axis order surge sway heave roll pitch yaw; gain 0..2000, lp -1 follow COM:CUE, 0 off, 500..20000).
        // Absent: mode none. Arrays absent: unset (1000 / -1); nothing is filled in by the app.
        // R14 bench output (r14_link.h). args: port ("COM10" or "capture:<log>"), token, dry,
        // limit vmax w20 acc w100 stale_ms max_s, setup [lines], sign [6], gain [6],
        // hold_after_ms, stop_after_ms, log, entity, expect_build.
        R14LinkConfig c;
        c.port = strarg(a, "port", "");
        c.token = (uint32_t)num(a, "token", 0);
        c.dry = boolarg(a, "dry", false);
        c.live.limit = (int32_t)num(a, "limit", c.live.limit);
        c.live.vmax = (int32_t)num(a, "vmax", c.live.vmax);
        c.live.w20 = (int32_t)num(a, "w20", c.live.w20);
        c.live.acc = (int32_t)num(a, "acc", c.live.acc);
        c.live.w100 = (int32_t)num(a, "w100", c.live.w100);
        c.live.stale_ms = (int32_t)num(a, "stale_ms", c.live.stale_ms);
        c.live.max_s = (int32_t)num(a, "max_s", c.live.max_s);
        // Build 33: the board's LIVE ceilings (COM:LIVECFG before the arm); 0 / absent: nothing sent.
        c.livecfg.w20 = (int32_t)num(a, "livecfg_w20", 0);
        c.livecfg.acc = (int32_t)num(a, "livecfg_acc", 0);
        c.livecfg.w100 = (int32_t)num(a, "livecfg_w100", 0);
        c.hold_after_ms = (int)num(a, "hold_after_ms", c.hold_after_ms);
        c.stop_after_ms = (int)num(a, "stop_after_ms", c.stop_after_ms);
        bool builds_ok = true;
        if (cJSON* eb = a ? cJSON_GetObjectItem(a, "expect_build") : nullptr) {
            // One build number, or a list of them (the builds the link arms on).
            c.expect_build.clear();
            auto take = [&](cJSON* v) {
                if (!cJSON_IsNumber(v) || v->valuedouble != (double)(int)v->valuedouble) builds_ok = false;
                else c.expect_build.push_back((int)v->valuedouble);
            };
            if (cJSON_IsArray(eb)) { cJSON* it; cJSON_ArrayForEach(it, eb) take(it); }
            else take(eb);
        }
        c.log_path = strarg(a, "log", "");
        if (cJSON* su = a ? cJSON_GetObjectItem(a, "setup") : nullptr) {
            if (cJSON_IsArray(su)) { cJSON* it; cJSON_ArrayForEach(it, su) if (cJSON_IsString(it)) c.setup.push_back(it->valuestring); }
        }
        bool arrays_ok = true;
        if (cJSON* sg = a ? cJSON_GetObjectItem(a, "sign") : nullptr) {
            if (!cJSON_IsArray(sg) || cJSON_GetArraySize(sg) != 6) arrays_ok = false;
            else for (int i = 0; i < 6; i++) c.sign[i] = (float)cJSON_GetArrayItem(sg, i)->valuedouble;
        }
        if (cJSON* gn = a ? cJSON_GetObjectItem(a, "gain") : nullptr) {
            if (!cJSON_IsArray(gn) || cJSON_GetArraySize(gn) != 6) arrays_ok = false;
            else for (int i = 0; i < 6; i++) c.gain[i] = (float)cJSON_GetArrayItem(gn, i)->valuedouble;
        }
        // Six-axis engine-0 RAW mode (explicit, r14_link.h): six true, caps rate_cap window_cap
        // tilt_k_cap tilt_max_cap tilt_rate_cap six_max_s; expect_commit pins the image (26/26c/26d all say 26).
        c.six = boolarg(a, "six", false);
        c.six_bounds.rate_cap = (int32_t)num(a, "rate_cap", c.six_bounds.rate_cap);
        c.six_bounds.window_cap = (int32_t)num(a, "window_cap", c.six_bounds.window_cap);
        c.six_bounds.tilt_k_cap = (int32_t)num(a, "tilt_k_cap", c.six_bounds.tilt_k_cap);
        c.six_bounds.tilt_max_cap = (int32_t)num(a, "tilt_max_cap", c.six_bounds.tilt_max_cap);
        c.six_bounds.tilt_rate_cap = (int32_t)num(a, "tilt_rate_cap", c.six_bounds.tilt_rate_cap);
        c.six_bounds.max_s = (int32_t)num(a, "six_max_s", c.six_bounds.max_s);
        c.expect_commit = strarg(a, "expect_commit", "");
        // Six-axis LIVE (explicit, r14_link.h): live6 true, div_max, padsel (0/1/3), padsel_alternate,
        // window_cap, tilt_level (0 off .. tilt_levels), the full tilt profile tilt_k_surge tilt_k_sway
        // tilt_lp_mhz tilt_rate_mdps tilt_max_mdeg tilt_hp_mhz tilt_fs [fwd, back, side] tilt_levels.
        // expect_build defaults to {26, 28, 29, 30, 31, 32, 37} in this mode (the arm needs a build with LIVE6: 28 on; APP39b: 37, the
        // board's firmware now). The motor-0 default is R14LinkConfig's {25, 26, 37}.
        c.live6 = boolarg(a, "live6", false);
        if (c.live6 && !(a && cJSON_GetObjectItem(a, "expect_build"))) c.expect_build = R14LinkConfig::live6DefaultBuilds();
        // The six option (engine-0 RAW, build 26d) keeps {25, 26}: it was never run on a build 37 board.
        if (c.six && !(a && cJSON_GetObjectItem(a, "expect_build"))) c.expect_build = {25, 26};
        // APP39b: token_auto (a status / homing open: the board's token; never arms a stream); sim_build / sim_homing for the
        // simulated board only (capture:<file>).
        c.token_auto = boolarg(a, "token_auto", false);
        c.sim_build = (int)num(a, "sim_build", 0);
        c.sim_homing = strarg(a, "sim_homing", "");
        c.sim_profile = boolarg(a, "sim_profile", false);     // build 43 (simulated board only)
        c.sim_run_cap0 = boolarg(a, "sim_run_cap0", false);   // build 45 (simulated board only): COM:BUILD? run_cap=0
        c.sim_fixtick = boolarg(a, "sim_fixtick", false);   // build 44 (simulated board only, with sim_profile): fixtick=1
        c.sim_b46 = boolarg(a, "sim_b46", false);           // build 46 (simulated board only, with sim_profile + sim_fixtick): silence=1 autohome=1 playout=1
        c.sim_b47 = boolarg(a, "sim_b47", false);           // build 47 (simulated board only, with sim_b46): estop_pause=1
        c.sim_b47c = boolarg(a, "sim_b47c", false);         // build 47c (simulated board only, with sim_b47): estop_fastref=1
        // Build 30/31: the drive gear the operator expects (0 any, 1 or 2; an arm at another gear is refused).
        c.expect_gear = (int)num(a, "expect_gear", c.expect_gear);
        c.div_max = (int32_t)num(a, "div_max", c.div_max);
        c.padsel = (int)num(a, "padsel", c.padsel);
        c.padsel_alternate = boolarg(a, "padsel_alternate", false);
        c.window_cap = (int32_t)num(a, "window_cap", c.window_cap);
        c.live_win = (int32_t)num(a, "live_win", c.live_win);
        c.tilt_level = (int)num(a, "tilt_level", c.tilt_level);
        // Build 31css: css -1 (default: the board's own setting, nothing sent), 0 off, 1 the shared speed scale.
        c.css = (int)num(a, "css", c.css);
        c.tilt.k_surge = (int32_t)num(a, "tilt_k_surge", c.tilt.k_surge);
        c.tilt.k_sway = (int32_t)num(a, "tilt_k_sway", c.tilt.k_sway);
        c.tilt.lp_mhz = (int32_t)num(a, "tilt_lp_mhz", c.tilt.lp_mhz);
        c.tilt.rate_mdps = (int32_t)num(a, "tilt_rate_mdps", c.tilt.rate_mdps);
        c.tilt.max_mdeg = (int32_t)num(a, "tilt_max_mdeg", c.tilt.max_mdeg);
        c.tilt.hp_mhz = (int32_t)num(a, "tilt_hp_mhz", c.tilt.hp_mhz);
        c.tilt.levels = (int32_t)num(a, "tilt_levels", c.tilt.levels);
        if (cJSON* fs = a ? cJSON_GetObjectItem(a, "tilt_fs") : nullptr) {
            if (!cJSON_IsArray(fs) || cJSON_GetArraySize(fs) != 3) arrays_ok = false;
            else { c.tilt.fs_fwd_mg = (int32_t)cJSON_GetArrayItem(fs, 0)->valuedouble; c.tilt.fs_back_mg = (int32_t)cJSON_GetArrayItem(fs, 1)->valuedouble;
                   c.tilt.fs_side_mg = (int32_t)cJSON_GetArrayItem(fs, 2)->valuedouble; }
        }
        bool cueax_ok = true;
        if (cJSON* cx = a ? cJSON_GetObjectItem(a, "cueax") : nullptr) {
            if (!cJSON_IsObject(cx)) cueax_ok = false;
            else {
                const char* m = nullptr; cJSON* mv = cJSON_GetObjectItem(cx, "mode");
                if (mv && cJSON_IsString(mv)) m = mv->valuestring;
                if (!m || !strcmp(m, "none")) c.cueax.mode = r14wire::CUEAX_NONE;
                else if (!strcmp(m, "set")) c.cueax.mode = r14wire::CUEAX_SET;
                else if (!strcmp(m, "verify")) c.cueax.mode = r14wire::CUEAX_VERIFY;
                else cueax_ok = false;
                cJSON* sv = cJSON_GetObjectItem(cx, "save");
                c.cueax.save = sv && cJSON_IsTrue(sv);
                if (!cueax6(cJSON_GetObjectItem(cx, "gain_milli"), c.cueax.want.gain_milli)) cueax_ok = false;
                if (!cueax6(cJSON_GetObjectItem(cx, "lp_mhz"), c.cueax.want.lp_mhz)) cueax_ok = false;
            }
        }
        // APP36, build 36: "cueenv": {"mode": "none"|"verify", the envelope fields (r14_env)}; "metrics_hz": 0..10 (COM:LIVEM?).
        bool cueenv_ok = true; std::string cueenv_err;
        if (cJSON* ce = a ? cJSON_GetObjectItem(a, "cueenv") : nullptr) {
            const char* m = strarg(ce, "mode", "none");
            if (!strcmp(m, "none")) c.cueenv.mode = r14wire::CUEENV_NONE;
            else if (!strcmp(m, "verify")) c.cueenv.mode = r14wire::CUEENV_VERIFY;
            else { cueenv_ok = false; cueenv_err = "cueenv mode: none or verify"; }
            if (cueenv_ok && !env_of(ce, c.cueenv.want, cueenv_err)) cueenv_ok = false;
        }
        c.metrics_hz = (int)num(a, "metrics_hz", 0);
        g_app.r14_entity.store((int)num(a, "entity", -1));
        std::string err;
        if (IsDocumentationMode() && c.port.compare(0, 8, "capture:") != 0) ERR("hardware is disabled in documentation mode (the simulated board, port capture:<file>, only)");
        else if (!cueenv_ok) ERR(cueenv_err.c_str());
        else if (!arrays_ok) ERR("sign and gain take 6 numbers");
        else if (!cueax_ok) ERR("cueax: {mode none|set|verify, save bool, gain_milli [6 integers], lp_mhz [6 integers]}");
        else if (!builds_ok) ERR("expect_build takes a build number or a list of them");
        else if (!g_app.r14.open(c, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "open", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_arm")) {
        std::string err;
        if (!g_app.r14.arm(err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_tilt")) {
        // Six-axis LIVE: the operator's tilt step for the next arm (between runs only). args: level.
        std::string err;
        const int level = (int)num(a, "level", -1);
        if (!g_app.r14.setTiltLevel(level, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddNumberToObject(r, "tilt_level", level); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_gear")) {
        // Build 30+: the drive gear on the board, between runs only. args: gear (1|2), confirm (bool: COM:GEAR CONFIRM n,
        // the owner's word for this boot; without it COM:GEAR n, stored on the board, which clears the confirmation).
        std::string err;
        const int gear = (int)num(a, "gear", 0);
        const bool confirm = boolarg(a, "confirm", false);
        if (!g_app.r14.setGear(gear, confirm, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddNumberToObject(r, "gear", gear); cJSON_AddBoolToObject(r, "confirm", confirm);
               cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_limit")) {
        // Build 31+: the arm travel limit on the board in degrees from home (1..60, 3 decimals), between runs only.
        // args: deg. The board stores it and bounds every run by it at its gear (41666 / 83333 pulses at 60).
        std::string err;
        const double deg = num(a, "deg", -1);
        if (!g_app.r14.setLimit(deg, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddNumberToObject(r, "deg", deg); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_cueax")) {
        // APP35, build 35: the ESP's per-axis cue settings between runs (R14Link::cueaxWrite / cueaxRead). args: op "read" |
        // "write"; for write gain_milli [6], lp_mhz [6] (absent: unset), save (bool: COM:CUEAX SAVE, kept over a reboot).
        // The outcome comes in r14_status (cueax_op ok|failed, cueax_op_msg, cueax_board: the board's own readback).
        std::string err;
        const std::string op = strarg(a, "op", "read");
        bool ok = true;
        if (op == "write") {
            r14wire::CueAxes want;
            if (!cueax6(a ? cJSON_GetObjectItem(a, "gain_milli") : nullptr, want.gain_milli) || !cueax6(a ? cJSON_GetObjectItem(a, "lp_mhz") : nullptr, want.lp_mhz)) { ok = false; err = "gain_milli / lp_mhz: 6 integers"; }
            else ok = g_app.r14.cueaxWrite(want, boolarg(a, "save", false), err);
        } else if (op == "read") ok = g_app.r14.cueaxRead(err);
        else { ok = false; err = "op: read or write"; }
        if (!ok) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddStringToObject(r, "op", op.c_str()); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_live_tune")) {
        // APP36, build 36: live cue tuning while a run streams (R14Link::liveTune; the board glides every value and refuses
        // anything outside its stored envelope). args: any of gain_milli, lim_mpct, in_lp_mhz, ax {axis: [gain_milli, lp_mhz]}
        // (axis surge..yaw or 0..5; lp -1 keeps the corner), tilt_level (the open's profile) or tilt_k [surge, sway] (milli),
        // revert (bool); src (ui|api|mcp|script|policy, default api) and note (the reason). The outcome is in r14_status
        // (cuelive_op, cuelive_op_id) and in r14_live_get / live_tune.jsonl.
        r14wire::LiveTune t; std::string err; bool ok = true;
        auto intarg = [&](const char* k, bool& has_, int32_t& v) {
            cJSON* x = a ? cJSON_GetObjectItem(a, k) : nullptr; if (!x) return;
            if (!cJSON_IsNumber(x) || x->valuedouble != (double)(int32_t)x->valuedouble) { ok = false; err = std::string(k) + ": integer"; return; }
            has_ = true; v = (int32_t)x->valuedouble;
        };
        intarg("gain_milli", t.has_gain, t.gain_milli); intarg("lim_mpct", t.has_lim, t.lim_mpct); intarg("in_lp_mhz", t.has_lp, t.in_lp_mhz);
        t.revert = boolarg(a, "revert", false);
        if (cJSON* ax = a ? cJSON_GetObjectItem(a, "ax") : nullptr) {
            if (!cJSON_IsObject(ax)) { ok = false; err = "ax: {axis: [gain_milli, lp_mhz]}"; }
            else { cJSON* it; cJSON_ArrayForEach(it, ax) {
                const int i = axis_index(it->string); int32_t g = 0, lp = 0;
                if (i < 0 || !int2(it, g, lp) || !cJSON_IsArray(it)) { ok = false; err = std::string("ax ") + (it->string ? it->string : "?") + ": [gain_milli, lp_mhz] on surge..yaw"; break; }
                t.has_ax[i] = true; t.ax_gain_milli[i] = g; t.ax_lp_mhz[i] = lp;
            } }
        }
        if (cJSON* tl = a ? cJSON_GetObjectItem(a, "tilt_level") : nullptr) {
            if (!cJSON_IsNumber(tl)) { ok = false; err = "tilt_level: integer"; }
            else if (ok && !g_app.r14.tiltLevelK((int)tl->valuedouble, t.k_surge_milli, t.k_sway_milli, err)) ok = false;
            else t.has_tilt = true;
        }
        if (cJSON* tk = a ? cJSON_GetObjectItem(a, "tilt_k") : nullptr) {
            if (t.has_tilt || !int2(tk, t.k_surge_milli, t.k_sway_milli) || !cJSON_IsArray(tk)) { ok = false; err = "tilt_k: [surge, sway] integers (not with tilt_level)"; }
            else t.has_tilt = true;
        }
        const std::string src = strarg(a, "src", "api"), note = strarg(a, "note", "");
        long long id = 0;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok) ERR(err.c_str());
        else if (!g_app.r14.liveTune(t, src, note, &id, err)) ERR(err.c_str());
        else {
            cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddNumberToObject(r, "id", (double)id);
            cJSON* ls = cJSON_CreateArray(); for (const auto& l : r14wire::cuelive_lines(t)) cJSON_AddItemToArray(ls, cJSON_CreateString(l.c_str()));
            cJSON_AddItemToObject(r, "lines", ls); RESULT(r);
        }
    }
    else if (!strcmp(cmd, "r14_live_get")) {
        // APP36: the board's live values (COM:CUELIVE?: now / target / arm), its envelope (COM:CUEENV?), the newest request and
        // the last n (default 20) entries of the live tune log. args: n, read (bool: ask COM:CUELIVE? again now).
        if (boolarg(a, "read", false)) { std::string e2; g_app.r14.cueliveRead(e2); }
        const R14LinkStatus s = g_app.r14.status();
        cJSON* r = cJSON_CreateObject();
        cJSON_AddStringToObject(r, "state", s.state.c_str());
        cJSON_AddNumberToObject(r, "board_build", (double)s.board_build);
        cJSON_AddBoolToObject(r, "live_capable", s.cuelive_caps);
        cJSON_AddNumberToObject(r, "run_s", s.run_s);
        const r14wire::CueLiveReply cl = r14wire::parse_cuelive(s.cuelive_board);
        if (cl.ok) {
            cJSON* o = cJSON_CreateObject();
            auto trio = [&](const char* k, const r14wire::Trio& t) { cJSON* x = cJSON_CreateObject(); cJSON_AddNumberToObject(x, "now", t.now); cJSON_AddNumberToObject(x, "target", t.target); cJSON_AddNumberToObject(x, "arm", t.arm); cJSON_AddItemToObject(o, k, x); };
            cJSON_AddBoolToObject(o, "run", cl.run == 1); cJSON_AddNumberToObject(o, "live_run", (double)cl.live_run); cJSON_AddNumberToObject(o, "seq", (double)cl.seq);
            cJSON_AddNumberToObject(o, "merged", (double)cl.merged); cJSON_AddNumberToObject(o, "applied_seq", (double)cl.applied_seq); cJSON_AddNumberToObject(o, "applied_n", (double)cl.applied_n);
            cJSON_AddBoolToObject(o, "slewing", cl.slewing == 1); cJSON_AddNumberToObject(o, "refused", (double)cl.refused); cJSON_AddStringToObject(o, "last", cl.last.c_str());
            trio("gain_milli", cl.gain); trio("lim_mpct", cl.lim); trio("in_lp_mhz", cl.in_lp);
            cJSON* k = cJSON_CreateObject();
            auto two = [&](const char* n, const int32_t* v) { cJSON* x = cJSON_CreateArray(); cJSON_AddItemToArray(x, cJSON_CreateNumber(v[0])); cJSON_AddItemToArray(x, cJSON_CreateNumber(v[1])); cJSON_AddItemToObject(k, n, x); };
            two("now", cl.k_now); two("target", cl.k_target); two("arm", cl.k_arm);
            cJSON_AddItemToObject(o, "tilt_k_milli", k);
            cJSON_AddItemToObject(r, "live", o);
        }
        const r14wire::CueLiveAxReply ax = r14wire::parse_cuelive_ax(s.cuelive_ax_board);
        if (ax.ok) {
            cJSON* o = cJSON_CreateObject();
            auto six = [&](const char* n, const int32_t* v) { cJSON* x = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(x, cJSON_CreateNumber(v[i])); cJSON_AddItemToObject(o, n, x); };
            six("gain_now", ax.gain_now); six("gain_target", ax.gain_target); six("lp_now_mhz", ax.lp_now); six("lp_target_mhz", ax.lp_target);
            six("arm_gain", ax.arm_gain); six("arm_lp_mhz", ax.arm_lp);
            cJSON* f = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(f, cJSON_CreateBool(ax.follow[i])); cJSON_AddItemToObject(o, "follow", f);
            cJSON_AddItemToObject(r, "axes", o);
        }
        const r14wire::CueEnvReply er = r14wire::parse_cueenv(s.cueenv_board);
        if (er.ok) { cJSON* e = env_json(er.env); cJSON_AddStringToObject(e, "stored", r14::cueax::stored_name(er.stored)); cJSON_AddBoolToObject(e, "saved_equal", er.saved_equal == 1); cJSON_AddItemToObject(r, "envelope", e); }
        cJSON_AddStringToObject(r, "cuelive_board", s.cuelive_board.c_str());
        cJSON_AddStringToObject(r, "cuelive_ax_board", s.cuelive_ax_board.c_str());
        cJSON_AddStringToObject(r, "cueenv_board", s.cueenv_board.c_str());
        cJSON_AddStringToObject(r, "cuelive_op", s.cuelive_op.c_str());
        cJSON_AddNumberToObject(r, "cuelive_op_id", (double)s.cuelive_op_id);
        cJSON_AddStringToObject(r, "cuelive_op_msg", s.cuelive_op_msg.c_str());
        cJSON_AddStringToObject(r, "tune_log_path", s.tune_log_path.c_str());
        cJSON* lg = cJSON_CreateArray();
        for (const auto& j : g_app.r14.tuneLog((size_t)(std::max)(0.0, (std::min)(200.0, num(a, "n", 20))))) { cJSON* x = cJSON_Parse(j.c_str()); cJSON_AddItemToArray(lg, x ? x : cJSON_CreateString(j.c_str())); }
        cJSON_AddItemToObject(r, "log", lg);
        RESULT(r);
    }
    else if (!strcmp(cmd, "r14_metrics")) {
        // APP36: the board's live metrics windows (COM:LIVEM?, parsed; lag in degrees with the board's own ppd). args: since_seq
        // (the app's sample number, 0: all kept), max_n (<= 600, default 100). SIMULATED samples say so.
        const uint64_t since = (uint64_t)(std::max)(0.0, num(a, "since_seq", 0));
        const size_t maxn = (size_t)(std::max)(1.0, (std::min)(600.0, num(a, "max_n", 100)));
        const R14LinkStatus s = g_app.r14.status();
        cJSON* r = cJSON_CreateObject();
        cJSON_AddStringToObject(r, "state", s.state.c_str());
        cJSON_AddNumberToObject(r, "metrics_seq", (double)s.metrics_seq);
        cJSON_AddNumberToObject(r, "metrics_hz", s.metrics_hz);
        cJSON_AddNumberToObject(r, "ppd_milli", (double)s.ppd_milli);
        cJSON_AddNumberToObject(r, "run_s", s.run_s);
        cJSON* arr = cJSON_CreateArray();
        for (const auto& m : g_app.r14.metrics(since, maxn)) {
            cJSON* o = cJSON_CreateObject();
            auto six = [&](const char* n, const int32_t* v) { cJSON* x = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(x, cJSON_CreateNumber(v[i])); cJSON_AddItemToObject(o, n, x); };
            auto sixd = [&](const char* n, const double* v) { cJSON* x = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(x, cJSON_CreateNumber(v[i])); cJSON_AddItemToObject(o, n, x); };
            cJSON_AddNumberToObject(o, "seq", (double)m.seq_app); cJSON_AddNumberToObject(o, "t_qpc", m.t_qpc);
            cJSON_AddBoolToObject(o, "run", m.run == 1); cJSON_AddNumberToObject(o, "live_run", (double)m.live_run); cJSON_AddNumberToObject(o, "board_seq", (double)m.seq);
            cJSON_AddNumberToObject(o, "run_ms", (double)m.run_ms); cJSON_AddNumberToObject(o, "win_ms", (double)m.win_ms); cJSON_AddNumberToObject(o, "n", (double)m.n);
            cJSON_AddNumberToObject(o, "frames", (double)m.frames); cJSON_AddNumberToObject(o, "frames_per_s", m.frames_per_s);
            six("err", m.err); sixd("lag_deg", m.lag_deg); cJSON_AddNumberToObject(o, "lag_max_deg", m.lag_max_deg);
            six("peak", m.peak); sixd("peak_deg", m.peak_deg);
            cJSON_AddNumberToObject(o, "div_w", (double)m.div_w); cJSON_AddNumberToObject(o, "div_peak", (double)m.div_peak); cJSON_AddNumberToObject(o, "div_max", (double)m.div_max);
            cJSON_AddNumberToObject(o, "div_pct", m.div_pct);
            cJSON_AddNumberToObject(o, "blocks", (double)m.blocks); cJSON_AddNumberToObject(o, "n500", (double)m.n500); cJSON_AddNumberToObject(o, "stale", (double)m.stale);
            cJSON_AddNumberToObject(o, "clip", (double)m.clip); cJSON_AddNumberToObject(o, "soft", (double)m.soft); cJSON_AddNumberToObject(o, "held", (double)m.held);
            cJSON_AddNumberToObject(o, "gen_max_us", (double)m.gen_max_us); cJSON_AddNumberToObject(o, "cue_us_max", (double)m.cue_us_max); cJSON_AddNumberToObject(o, "cue_us_avg", (double)m.cue_us_avg);
            cJSON_AddNumberToObject(o, "ik_max", (double)m.ik_max); cJSON_AddNumberToObject(o, "live_seq", (double)m.live_seq); cJSON_AddNumberToObject(o, "live_n", (double)m.live_n);
            cJSON_AddNumberToObject(o, "gain_milli", (double)m.gain_milli); cJSON_AddBoolToObject(o, "slewing", m.slewing == 1); cJSON_AddBoolToObject(o, "simulated", m.simulated);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON_AddItemToObject(r, "samples", arr);
        RESULT(r);
    }
    else if (!strcmp(cmd, "r14_env")) {
        // APP36, build 36: the envelope of live changes on the board, between runs only (R14Link::cueenvWrite / cueenvRead).
        // args: op "read" | "write"; for write the envelope fields (gain [lo,hi], lim [lo,hi], ax_gain_max [6], ax_lp_min [6],
        // ax_lp_max [6], tilt_k_max; off: true for none) and save (bool: COM:CUEENV SAVE, kept over a reboot). The owner's
        // setting: the outcome is in r14_status (cueenv_op, cueenv_op_msg, cueenv_board: the board's own readback).
        std::string err; const std::string op = strarg(a, "op", "read"); bool ok = true;
        if (op == "write") { r14wire::CueEnv e; if (!env_of(a, e, err)) ok = false; else ok = g_app.r14.cueenvWrite(e, boolarg(a, "save", false), err); }
        else if (op == "read") ok = g_app.r14.cueenvRead(err);
        else { ok = false; err = "op: read or write"; }
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddStringToObject(r, "op", op.c_str()); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    // ── APP37, build 37: homing (the admin Equipment window's actions; R14Link::readHall / seek / homecal* / homeStop). Every verb
    // queues one action and returns {requested}; the outcome is in r14_seek_status / r14_status "home" (op ok|failed|refused, op_msg,
    // seek, seek_end, seek_end_axis, homecal, hall). Nothing starts on its own: each verb is one explicit action.
    else if (!strcmp(cmd, "r14_hall")) {
        // One R14:STATUS (hall_nc: closed = away from the magnet; field_good_local). Returns the newest known hall too.
        std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!g_app.r14.readHall(err)) ERR(err.c_str());
        else { cJSON* r = home_json(g_app.r14.status()); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_seek") || !strcmp(cmd, "r14_home_ref")) {
        // r14_seek: mode 0 (measure: find the closed->open edge moving in dir, report it, return to the start count 0).
        // r14_home_ref: mode 1 (reference from the sensor: the seek, then to edge + the stored offset, the axis re-zeroed there);
        // it needs confirm: true (the panel's confirm dialog). args: axis, dir (+1|-1, default +1 = up), speed_dps (10),
        // approach_dps (1), travel_deg (60), reps (1), timeout_s (120), far (travel past the travel LIMIT; needs confirm: true too),
        // down (the first pass goes down, for an arm left ABOVE home; needs confirm: true too). Every seek needs the axis' max steps.
        const bool ref = !strcmp(cmd, "r14_home_ref");
        r14wire::SeekReq q; std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!seek_args(a, ref ? 1 : 0, q, err)) ERR(err.c_str());
        else if (ref && !boolarg(a, "confirm", false)) ERR("r14_home_ref: confirm: true required (the axis is re-zeroed at the sensor's home)");
        else if (r14wire::req_far(q) && !boolarg(a, "confirm", false)) ERR("far: confirm: true required (the travel goes past the 60 deg LIMIT)");
        else if (q.down && !boolarg(a, "confirm", false)) ERR("down: confirm: true required (the first pass goes DOWN: only for an arm left above home)");
        else if (q.below && !boolarg(a, "confirm", false)) ERR("below_confirmed: confirm: true required (the owner checked the arm is below home)");   // APP42
        else if (q.above && !boolarg(a, "confirm", false)) ERR("above_confirmed: confirm: true required (the owner checked the arm is above home)");   // APP42b
        else if (!g_app.r14.seek(q, home_explicit(a), err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddStringToObject(r, "request", r14wire::seek_req_text(q).c_str());
               cJSON_AddStringToObject(r, "tail", r14wire::seek_tail(q).c_str()); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_home_finetune")) {
        // APP37b (build 37b): the Equipment window's "Go to home (slow)": COM:HOMECAL <axis> <offset_counts> <dir> 0 (RAM), its readback
        // must hold exactly that, then Reference from sensor (mode 1): the edge found again, then the slow ramp (approach speed) to
        // edge + offset, the axis re-zeroed there. args: axis, offset_counts (or offset_deg; within +-5 deg), confirm: true (required),
        // and the seek args of r14_home_ref (dir, speed_dps, approach_dps, travel_deg, reps, timeout_s, far, down; far / down need
        // confirm too). r14_homecal_save then keeps it ("Save as home").
        r14wire::SeekReq q; std::string err; bool ok = true; int32_t off = 0;
        const R14LinkStatus s = g_app.r14.status();
        const int g = r14wire::gear_of_ppd(s.ppd_milli);
        if (has(a, "offset_counts")) {
            const double v = num(a, "offset_counts", 0);
            if (v != std::floor(v) || !r14wire::finetune_offset_ok((long long)v, g ? g : 1)) { ok = false; err = "offset_counts: a whole number of counts within +-5 deg (+-" + std::to_string(r14wire::finetune_max_counts(g ? g : 1)) + " counts at gear " + std::to_string(g ? g : 1) + ")"; }
            else off = (int32_t)v;
        } else if (has(a, "offset_deg")) {
            if (!g) { ok = false; err = "offset_deg: the board's gear is not known (COM:GEAR?)"; }
            else off = int32_t(r14wire::deg_counts(num(a, "offset_deg", 0), g));
        } else { ok = false; err = "offset_counts (or offset_deg) required"; }
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok) ERR(err.c_str());
        else if (!seek_args(a, 1, q, err)) ERR(err.c_str());
        else if (!boolarg(a, "confirm", false)) ERR("r14_home_finetune: confirm: true required (the axis moves to edge + offset and is re-zeroed there)");
        else if (r14wire::req_far(q) && !boolarg(a, "confirm", false)) ERR("far: confirm: true required");
        else if (!g_app.r14.homeFinetune(q.axis, off, q, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddNumberToObject(r, "offset_counts", off);
               cJSON_AddStringToObject(r, "homecal_line", r14wire::homecal_set_line(q.axis, off, q.dir, 0).c_str());
               cJSON_AddStringToObject(r, "request", r14wire::seek_req_text(q).c_str()); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_seek_status")) {
        // The homing state (the newest SEEK? / SEEK:END / HOMECAL? / R14:STATUS and the action's outcome). read: true asks
        // COM:SEEK? once (between seeks only; a seek in hand polls it at 5 Hz itself). APP39: "home6" carries the six-at-once state.
        std::string err;
        if (boolarg(a, "read", false) && !g_app.r14.seekRead(err)) ERR(err.c_str());
        else { const R14LinkStatus st = g_app.r14.status(); cJSON* r = home_json(st); cJSON_AddItemToObject(r, "home6", home6_json(st)); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_home_all")) {
        // APP39, build 39 (homing=39): "Home all six" at the same time (COM:REF <mask>, COM:ARM, COM:SEEK6; the heartbeat on its own
        // thread; COM:SEEK6? at 5 Hz until SEEK6:END). Each axis's up direction (and, mode 1, its home offset) is its stored HOMECAL;
        // every axis of the mask needs HOMECAL set and max steps. Any fault on any axis stops all. args: mask (1..63, default 63),
        // mode (0 measure | 1 reference from sensor, default 1), speed_dps (3), approach_dps (0.5), travel_deg (110), reps (1),
        // timeout_s (300), far (bool: travel past the LIMIT), down (bool: every axis of the mask goes down first, or a mask of axes),
        // confirm: true (required).
        std::string err; bool ok = true;
        const int mask = (int)num(a, "mask", 63), mode = (int)num(a, "mode", 1);
        int down = 0;
        if (cJSON* d = cJSON_GetObjectItem(a, "down")) {
            if (cJSON_IsBool(d)) down = cJSON_IsTrue(d) ? mask : 0;
            else if (cJSON_IsNumber(d)) down = (int)d->valuedouble;
            else { ok = false; err = "down: a bool or a mask"; }
        }
        r14wire::Seek6Req q = r14wire::seek6_req_deg(mask, mode, num(a, "speed_dps", 3), num(a, "approach_dps", 0.5), num(a, "travel_deg", 110), (int)num(a, "reps", 1),
                                                     (int)num(a, "timeout_s", 300), boolarg(a, "far", false), down);
        // APP42 (homing=42 boards only; the link drops it against 39 / 40 / 41): the owner's "arms are below home" confirmation.
        // below_confirmed: true = every axis of the mask outside the down mask; below_mask: <int> those axes (inside the mask, not in down).
        if (boolarg(a, "below_confirmed", false)) q.below_mask = mask & ~down & 63;
        if (has(a, "below_mask")) {
            const int bm = (int)num(a, "below_mask", 0);
            if (bm < 0 || bm > 63 || (bm & ~mask) || (bm & down)) { ok = false; err = "below_mask: axes 1..63 inside the mask and not in the down mask"; }
            else q.below_mask = bm;
        }
        // APP42b (drop=1 boards only): above_confirmed: true = every axis of the mask; above_mask: <int>. drop: true = the torque-drop
        // homing (mask 63; rig_load must be loaded), drop_ms 1000..10000 (default 3000); drop takes no down / above.
        if (boolarg(a, "above_confirmed", false)) q.above_mask = mask & 63;
        if (has(a, "above_mask")) {
            const int am = (int)num(a, "above_mask", 0);
            if (am < 0 || am > 63 || (am & ~mask)) { ok = false; err = "above_mask: axes 1..63 inside the mask"; }
            else q.above_mask = am;
        }
        if (q.above_mask && boolarg(a, "below_confirmed", false)) q.below_mask &= ~q.above_mask;
        if (q.above_mask & q.below_mask) { ok = false; err = "above and below on the same axis"; }
        if (boolarg(a, "drop", false)) {
            const double ms = num(a, "drop_ms", r14wire::kDropDefaultMs);
            if (mask != 63) { ok = false; err = "drop: the torque-drop homing needs all six (mask 63: the R14 has one torque latch)"; }
            else if (ms < r14home::kDropMinMs || ms > r14home::kDropMaxMs || ms != std::floor(ms)) { ok = false; err = "drop_ms: 1000..10000"; }
            else if (down || q.above_mask) { ok = false; err = "drop takes no down / above"; }
            else { q.drop_ms = int32_t(ms); q.below_mask = 0; }
        }
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok) ERR(err.c_str());
        else if (!boolarg(a, "confirm", false)) ERR("r14_home_all: confirm: true required (every axis of the mask moves at once to its sensor)");
        else if (!g_app.r14.homeAll(q, home_explicit(a), err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddStringToObject(r, "request", r14wire::seek6_req_text(q).c_str());
               cJSON_AddStringToObject(r, "tail", r14wire::seek6_tail(q).c_str()); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_pcb_status")) {
        // APP39: the PCB status (link, power / safety, homing, sensor lines, warnings, the event log). Read-only.
        RESULT(pcb_json(g_app.r14.status()));
    }
    else if (!strcmp(cmd, "r14_rig_load")) {
        // APP42b: the rig-load setting (required; no default; saved with the app settings). No args: read. args: value ("unset" |
        // "unloaded" | "loaded"), dwell_ms (0..600000, the torque-off cross-check of loaded; default 3000). Against a drop=1 board:
        //   unset    a homing whose axes read CLOSED is refused unless the request confirms BELOW / ABOVE (OPEN-only starts run, capped)
        //   unloaded never DROP, no automatic BELOW: exactly what the caller asked
        //   loaded   a plain r14_home_all (no below / above / down / drop) uses the torque-drop homing unless every axis reads CLOSED with
        //            a usable hint below its edge (the plain U start), or the torque was off >= dwell_ms with every axis CLOSED (BELOW)
        cJSON* v = a ? cJSON_GetObjectItem(a, "value") : nullptr;
        cJSON* dw = a ? cJSON_GetObjectItem(a, "dwell_ms") : nullptr;
        const int rl = cJSON_IsString(v) ? r14wire::rig_load_of(v->valuestring) : -2;
        if ((v && rl < 0) || (dw && (!cJSON_IsNumber(dw) || dw->valuedouble < 0 || dw->valuedouble > 600000))) ERR("r14_rig_load: value (unset | unloaded | loaded), dwell_ms (0..600000)");
        else {
            if (v || dw) {
                g_app.r14.setRigLoad(v ? rl : g_app.r14.rigLoad(), dw ? (long long)dw->valuedouble : g_app.r14.rigDwellMs());
                g_app.saveSettings();
            }
            cJSON* r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "value", r14wire::rig_load_name(g_app.r14.rigLoad())); cJSON_AddNumberToObject(r, "dwell_ms", (double)g_app.r14.rigDwellMs());
            cJSON_AddBoolToObject(r, "saved", (v || dw) && !IsDocumentationMode());
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "r14_pause_set")) {
        // Build 47b: mode "rehome" (the DEFAULT: after the reset the board re-references all six by itself, then ramps in) | "ramp" (resume
        // directly while the bound is not above unc_md; default 0: any pause with pulses in flight re-references) |
        // Build 47: the pause settings of the board (NVS, between runs): mode ("ramp" resume by itself | "wait" stay paused until
        // r14_pause_resume | "stop" build 46: the E-stop ends the run), unc_md (50..5000: the bound above which a resume re-references
        // first), npause (0..1000: pauses since the reference after which a resume re-references first; 0 = never by count).
        std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        // Build 47c: way ("fast", the default on an estop_fastref=1 board: the fast re-reference after a pause | "full": build 47's) alone,
        // or with the others (the way first, then the rest).
        else if (has(a, "way") && !g_app.r14.estopFast(strarg(a, "way", ""), err)) ERR(err.c_str());
        else if ((has(a, "mode") || has(a, "unc_md") || has(a, "npause") || !has(a, "way")) &&
                 !g_app.r14.estopSet(strarg(a, "mode", ""), has(a, "unc_md") ? (long)num(a, "unc_md", -1) : -1L, has(a, "npause") ? (long)num(a, "npause", -1) : -1L, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_pause_resume")) {
        // Build 47: resume the paused run now (mode wait, or after a resume that failed); the E-stop button must be released.
        std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!g_app.r14.estopResume(err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_pause_read")) {
        std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!g_app.r14.estopRead(err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_home_after")) {
        // Build 46: the board's silence walk time, NVS (COM:HOMEAFTER). args: ms (0 = never: hold forever; 500..600000).
        // Between runs only; then COM:SILENCE? is read back (status home6.b46).
        std::string err;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!has(a, "ms")) ERR("r14_home_after: ms (0 = never, 500..600000)");
        else if (!g_app.r14.homeAfterSet((long)num(a, "ms", -1), err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_autohome")) {
        // Build 46: the board's auto-home settings, NVS (COM:AUTOHOME). Every arg optional, applied in this order:
        //   clear (true: all off / unset, no parameters), on_power (bool), at_boot (bool), rig_load ("unset" | "unloaded" | "loaded"),
        //   params {speed_dps, approach_dps, travel_deg, reps, timeout_s, far} (the owner's 6 / 0.5 / 110 / 1 / 120 / true), dry (bool, RAM),
        //   simpower ("off" or a hex mask 00..3f, RAM: the power watch's test hook only). Then COM:AUTOHOME? is read back.
        // No args: COM:AUTOHOME? only. A factory-blank board has everything off; the board never moves by itself unless it is on here.
        std::vector<std::string> tails; std::string bad;
        auto flag = [&](const char* k, const char* word) { cJSON* x = a ? cJSON_GetObjectItem(a, k) : nullptr; if (!x) return; if (!cJSON_IsBool(x)) { bad = k; return; } tails.push_back(std::string(word) + (cJSON_IsTrue(x) ? " 1" : " 0")); };
        if (cJSON* x = a ? cJSON_GetObjectItem(a, "clear") : nullptr) { if (cJSON_IsTrue(x)) tails.push_back("CLEAR"); }
        flag("on_power", "POWER"); flag("at_boot", "BOOT");
        if (cJSON* x = a ? cJSON_GetObjectItem(a, "rig_load") : nullptr) { if (!cJSON_IsString(x) || r14wire::rig_load_of(x->valuestring) < 0) bad = "rig_load"; else tails.push_back(std::string("LOAD ") + x->valuestring); }
        if (cJSON* p = a ? cJSON_GetObjectItem(a, "params") : nullptr) {
            if (!cJSON_IsObject(p)) bad = "params";
            else {
                const long sp = lround(num(p, "speed_dps", 6.0) * 1000.0), ap = lround(num(p, "approach_dps", 0.5) * 1000.0), tr = lround(num(p, "travel_deg", 110.0) * 1000.0);
                const long rp = (long)num(p, "reps", 1), to = (long)num(p, "timeout_s", 120);
                cJSON* fr = cJSON_GetObjectItem(p, "far"); const bool far_on = fr ? cJSON_IsTrue(fr) : true;
                tails.push_back("PARAMS " + std::to_string(sp) + " " + std::to_string(ap) + " " + std::to_string(tr) + " " + std::to_string(rp) + " " + std::to_string(to) + (far_on ? " FAR" : ""));
            }
        }
        flag("dry", "DRY");
        if (cJSON* x = a ? cJSON_GetObjectItem(a, "simpower") : nullptr) { if (!cJSON_IsString(x)) bad = "simpower"; else tails.push_back(std::string("SIMPOWER ") + (std::string(x->valuestring) == "off" ? "OFF" : x->valuestring)); }
        std::string err;
        if (!bad.empty()) ERR(("r14_autohome: " + bad + " has the wrong type or value").c_str());
        else if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!(tails.empty() ? g_app.r14.autohomeRead(err) : g_app.r14.autohomeSet(tails, err))) ERR(err.c_str());
        else {
            cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true);
            cJSON* l = cJSON_CreateArray(); for (const std::string& t : tails) cJSON_AddItemToArray(l, cJSON_CreateString(("COM:AUTOHOME " + t).c_str()));
            cJSON_AddItemToObject(r, "lines", l); RESULT(r);
        }
    }
    else if (!strcmp(cmd, "r14_field")) {
        // APP39b: the sensor (field) supply. args: on (bool, required); confirm: true required for off (the board drops homed on all
        // six: lost FIELD_OR_POWER_LOST, Home all six again). R14:FIELD=1 / R14:FIELD=0 between runs only (READY, ENDED, FAULT), then
        // R14:STATUS until field_good_local says so; the outcome is in r14_pcb_status power.field_op / field_op_msg.
        std::string err;
        cJSON* on = a ? cJSON_GetObjectItem(a, "on") : nullptr;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!cJSON_IsBool(on)) ERR("r14_field: on: true or false required");
        else if (cJSON_IsFalse(on) && !boolarg(a, "confirm", false))
            ERR("r14_field off: confirm: true required (sensor power off makes the board drop homed on all six: lost FIELD_OR_POWER_LOST; Home all six again before any motion)");
        else if (!g_app.r14.setField(cJSON_IsTrue(on), err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddBoolToObject(r, "on", cJSON_IsTrue(on));
               cJSON_AddStringToObject(r, "line", cJSON_IsTrue(on) ? "R14:FIELD=1" : "R14:FIELD=0"); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_perf")) {
        // APP_PERFORMANCE_PLAN stage 1: the background threads' loop iterations per second since the previous r14_perf call (link,
        // heartbeat, plugin stream, legacy HIL TX), each thread's longest pause in that window, the heartbeat on/off and the worst
        // COM:KEEP gap of the current / last homing action. Read-only; no args.
        struct Snap { double t = 0; uint64_t link = 0, keep = 0, stream = 0, hil = 0, tx = 0, rx = 0; };
        static Snap last;
        const double t = InputStreamStage::steadySeconds();
        const R14ThreadPerf p = g_app.r14.perf(true);
        Snap now; now.t = t; now.link = p.link_wakes; now.keep = p.keep_wakes; now.tx = p.tx_frames; now.rx = p.rx_lines;
        now.stream = g_app.input_stream.wakeCounter().wakes(); now.hil = g_hil_tx_wakes.wakes();
        const double dt = last.t > 0 ? t - last.t : 0;
        auto rate = [&](uint64_t a, uint64_t b) { return dt > 0 && a >= b ? double(a - b) / dt : 0.0; };
        auto thread = [&](cJSON* r, const char* name, uint64_t n, uint64_t n0, long long gap_us) {
            cJSON* o = cJSON_AddObjectToObject(r, name);
            cJSON_AddNumberToObject(o, "per_s", rate(n, n0)); cJSON_AddNumberToObject(o, "total", (double)n);
            cJSON_AddNumberToObject(o, "gap_max_ms", double(gap_us) / 1000.0);
        };
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "window_s", dt);
        thread(r, "link", now.link, last.link, p.link_gap_max_us);
        thread(r, "heartbeat", now.keep, last.keep, p.keep_gap_max_us);
        thread(r, "stream", now.stream, last.stream, g_app.input_stream.wakeCounter().takeGapMaxUs());
        thread(r, "hil_tx", now.hil, last.hil, g_hil_tx_wakes.takeGapMaxUs());
        cJSON_AddBoolToObject(r, "link_open", p.open); cJSON_AddStringToObject(r, "link_state", p.state.c_str());
        cJSON_AddBoolToObject(r, "heartbeat_on", p.keep_on);
        cJSON_AddNumberToObject(r, "keep_gap_max_ms", p.keep_gap_max_ms); cJSON_AddNumberToObject(r, "keep_sent", (double)p.keep_sent);
        cJSON_AddNumberToObject(r, "tx_frames_per_s", rate(now.tx, last.tx)); cJSON_AddNumberToObject(r, "rx_lines_per_s", rate(now.rx, last.rx));
        cJSON_AddNumberToObject(r, "log_queued", (double)p.log_queued); cJSON_AddNumberToObject(r, "log_dropped", (double)p.log_dropped);
        last = now;
        RESULT(r);
    }
    else if (!strcmp(cmd, "r14_home_all_status")) {
        // APP39: the six-at-once state per axis (stage, result, edge, home, pos, hall) and the action's outcome.
        RESULT(home6_json(g_app.r14.status()));
    }
    else if (!strcmp(cmd, "r14_homecal_set")) {
        // COM:HOMECAL <axis> <offset_counts> <dir> <clock> (RAM; r14_homecal_save keeps it). args: axis, dir (+1|-1), clock (0 at the
        // sensor | 12 | 3 | 6; default 0 for offset 0, else 3), and one of: offset_counts; offset_deg (degrees from the edge to home: counts
        // at the board's gear); use_edge: true (offset = -edge of this axis' newest good measure seek); at_sensor: true (offset 0, clock 0,
        // the default plan).
        std::string err; bool ok = true; int32_t off = 0;
        const R14LinkStatus s = g_app.r14.status();
        const int axis = (int)num(a, "axis", -1), dir = (int)num(a, "dir", 1);
        int clock = (int)num(a, "clock", -1);
        if (boolarg(a, "at_sensor", false)) { off = 0; if (clock < 0) clock = 0; }
        else if (boolarg(a, "use_edge", false)) {
            if (axis < 0 || axis > 5 || !s.seek_end_axis[axis].good()) { ok = false; err = "use_edge: no good measure seek of this axis yet"; }
            else off = r14wire::offset_from_edge(s.seek_end_axis[axis].edge);
        } else if (has(a, "offset_counts")) off = (int32_t)num(a, "offset_counts", 0);
        else if (has(a, "offset_deg")) {
            const int g = r14wire::gear_of_ppd(s.ppd_milli);
            if (!g) { ok = false; err = "offset_deg: the board's gear is not known (COM:GEAR?)"; }
            else off = int32_t(r14wire::deg_counts(num(a, "offset_deg", 0), g));
        } else { ok = false; err = "one of offset_counts, offset_deg, use_edge, at_sensor"; }
        if (clock < 0) clock = off == 0 ? 0 : 3;
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok || !g_app.r14.homecalSet(axis, off, dir, clock, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddStringToObject(r, "line", r14wire::homecal_set_line(axis, off, dir, clock).c_str()); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_homecal_max")) {
        // COM:HOMECAL <axis> MAX <counts> (RAM; save keeps it): the axis' seek bound (the worst-case fall from home down
        // to the lowest mechanical position plus margin). args: axis and counts, or deg (counts at the board's gear); 0 clears.
        std::string err; bool ok = true; int32_t n = 0;
        const R14LinkStatus s = g_app.r14.status();
        if (has(a, "counts")) n = (int32_t)num(a, "counts", -1);
        else if (has(a, "deg")) { const int g = r14wire::gear_of_ppd(s.ppd_milli); if (!g) { ok = false; err = "deg: the board's gear is not known (COM:GEAR?)"; } else n = int32_t(r14wire::deg_counts(num(a, "deg", 0), g)); }
        else { ok = false; err = "counts or deg"; }
        if (r14_docs_blocked()) ERR("hardware is disabled in documentation mode");
        else if (!ok || !g_app.r14.homecalMax((int)num(a, "axis", -1), n, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); cJSON_AddStringToObject(r, "line", r14wire::homecal_max_line((int)num(a, "axis", -1), n).c_str()); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_homecal_off") || !strcmp(cmd, "r14_homecal_save") || !strcmp(cmd, "r14_homecal_load") || !strcmp(cmd, "r14_homecal_read")) {
        // off: COM:HOMECAL <axis> OFF (args: axis); save: COM:HOMECAL SAVE (NVS, disarmed only); load: COM:HOMECAL LOAD (RAM from NVS);
        // read: COM:HOMECAL?. Each followed by the COM:HOMECAL? readback.
        std::string err; bool ok;
        if (r14_docs_blocked() && strcmp(cmd, "r14_homecal_read")) { ok = false; err = "hardware is disabled in documentation mode"; }
        else if (!strcmp(cmd, "r14_homecal_off")) ok = g_app.r14.homecalOff((int)num(a, "axis", -1), err);
        else if (!strcmp(cmd, "r14_homecal_save")) ok = g_app.r14.homecalSave(err);
        else if (!strcmp(cmd, "r14_homecal_load")) ok = g_app.r14.homecalLoad(err);
        else ok = g_app.r14.homecalRead(err);
        if (!ok) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_home_stop")) {
        // The Equipment window's STOP: COM:STOP at once from any state (a seek ends FAULT on the board, the reference dropped).
        std::string err;
        if (!g_app.r14.homeStop(err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_css")) {
        // Build 31css: the coherent speed scale of the six-axis LIVE run for the next arm (between runs only).
        // args: css (-1 leave the board's setting, 0 off: build 31 per-lane shaping, 1 one speed scale for all six).
        std::string err;
        const int css = (int)num(a, "css", -2);
        if (!g_app.r14.setCss(css, err)) ERR(err.c_str());
        else { cJSON* r = cJSON_CreateObject(); cJSON_AddNumberToObject(r, "css", css); RESULT(r); }
    }
    else if (!strcmp(cmd, "r14_stop")) {
        g_app.r14.stop();
        cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r);
    }
    else if (!strcmp(cmd, "r14_estop")) {
        g_app.r14.estop();
        cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "requested", true); RESULT(r);
    }
    else if (!strcmp(cmd, "r14_close")) {
        g_app.r14.close();
        cJSON* r = cJSON_CreateObject(); cJSON_AddBoolToObject(r, "open", false); RESULT(r);
    }
    else if (!strcmp(cmd, "r14_status")) {
        const R14LinkStatus s = g_app.r14.status();
        cJSON* r = cJSON_CreateObject();
        add_home_top(r, s);   // APP39 needs-home: homed, needs_home, home_lost, power_events
        cJSON_AddStringToObject(r, "state", s.state.c_str());
        cJSON_AddStringToObject(r, "why", s.why.c_str());
        cJSON_AddStringToObject(r, "port", s.port.c_str());
        cJSON_AddBoolToObject(r, "open", s.open);
        cJSON_AddBoolToObject(r, "simulated", s.simulated);
        cJSON_AddBoolToObject(r, "dry", s.dry);
        cJSON_AddBoolToObject(r, "gate", s.gate);
        cJSON_AddBoolToObject(r, "mismatch", s.mismatch);
        cJSON_AddBoolToObject(r, "six", s.six);
        cJSON_AddNumberToObject(r, "board_state", (double)s.board_state);
        cJSON_AddStringToObject(r, "last_axes", s.last_axes.c_str());
        cJSON_AddStringToObject(r, "last_tilt", s.last_tilt.c_str());
        cJSON_AddBoolToObject(r, "live6", s.live6);
        if (s.live6) {
            cJSON_AddNumberToObject(r, "board_build", (double)s.board_build);
            cJSON_AddBoolToObject(r, "tilt_on_board", s.tilt_on_board);
            cJSON_AddNumberToObject(r, "tilt_level", s.tilt_level);
            cJSON_AddNumberToObject(r, "css_next", s.css_next);       // build 31css
            cJSON_AddNumberToObject(r, "css_board", s.css_board);
            cJSON_AddNumberToObject(r, "css_run", s.css_run);
            cJSON_AddStringToObject(r, "css_figures", s.css_figures.c_str());
            cJSON_AddStringToObject(r, "last_live6cfg", s.last_live6cfg.c_str());
            cJSON_AddStringToObject(r, "tilt_line", s.tilt_line.c_str());
            cJSON_AddNumberToObject(r, "window_max", s.window_max);
            cJSON_AddNumberToObject(r, "limit_max", s.limit_max);
            cJSON_AddNumberToObject(r, "win_max", s.win_max);
            cJSON_AddNumberToObject(r, "live_win", s.live_win);
            cJSON_AddNumberToObject(r, "padsel_set", (double)s.padsel_set);
            cJSON_AddNumberToObject(r, "padsel_next", s.padsel_next);
            cJSON_AddNumberToObject(r, "counted", (double)s.counted);
            cJSON_AddBoolToObject(r, "end6_exact", s.end6_exact);
            cJSON_AddNumberToObject(r, "end6_runs", (double)s.end6_runs);
            cJSON_AddNumberToObject(r, "end6_exact_runs", (double)s.end6_exact_runs);
            cJSON* b6 = cJSON_CreateArray(); cJSON* p6 = cJSON_CreateArray(); cJSON* d6 = cJSON_CreateArray();
            for (int i = 0; i < 6; i++) {
                cJSON_AddItemToArray(b6, cJSON_CreateNumber((double)s.booked6[i]));
                cJSON_AddItemToArray(p6, s.known6[i] ? cJSON_CreateNumber((double)s.pin6[i]) : cJSON_CreateNull());
                cJSON_AddItemToArray(d6, s.known6[i] ? cJSON_CreateNumber((double)s.diff6[i]) : cJSON_CreateNull());
            }
            cJSON_AddItemToObject(r, "booked6", b6); cJSON_AddItemToObject(r, "pin6", p6); cJSON_AddItemToObject(r, "diff6", d6);
            cJSON_AddStringToObject(r, "refused", s.refused.c_str());
            cJSON_AddStringToObject(r, "last_end6", s.last_end6.c_str());
            cJSON_AddStringToObject(r, "last_live6", s.last_live6.c_str());
            cJSON_AddStringToObject(r, "last_live6_axes", s.last_live6_axes.c_str());
            cJSON_AddStringToObject(r, "last_live6_pulses", s.last_live6_pulses.c_str());
        }
        // Build 30/31: what the board scales by and the bounds the app holds a run to.
        cJSON_AddBoolToObject(r, "gear_known", s.gear_known);
        cJSON_AddBoolToObject(r, "limit_known", s.limit_known);
        cJSON_AddNumberToObject(r, "gear", s.gear);
        cJSON_AddNumberToObject(r, "gear_confirmed", s.gear_confirmed);
        cJSON_AddNumberToObject(r, "gear_arm_ok", s.gear_arm_ok);
        cJSON_AddStringToObject(r, "gear_why", s.gear_why.c_str());
        cJSON_AddNumberToObject(r, "ppd_milli", (double)s.ppd_milli);
        cJSON_AddNumberToObject(r, "live_max", (double)s.live_max);
        cJSON_AddNumberToObject(r, "div_max_board", (double)s.div_max_board);
        cJSON_AddNumberToObject(r, "limit_md", (double)s.limit_md);
        cJSON_AddNumberToObject(r, "limit_deg", (double)s.limit_md / 1000.0);
        cJSON_AddNumberToObject(r, "limit_counts", (double)s.limit_counts);
        cJSON_AddNumberToObject(r, "limit_stored", (double)s.limit_stored);
        cJSON_AddNumberToObject(r, "owner_max", s.owner_max);
        cJSON_AddNumberToObject(r, "div_cap", s.div_cap);
        cJSON_AddNumberToObject(r, "div_run", s.div_run);       // build 32: what the last arm sent (div_max -1: the board's div_default)
        cJSON_AddNumberToObject(r, "limit_run", s.limit_run);   // build 32: the lane limit the last arm sent (limit -1: the board's)
        cJSON_AddNumberToObject(r, "limit_max_app", s.limit_max);
        cJSON_AddNumberToObject(r, "win_max_app", s.win_max);
        cJSON_AddNumberToObject(r, "board_build_seen", (double)s.board_build);
        cJSON_AddStringToObject(r, "last_gear", s.last_gear.c_str());
        cJSON_AddStringToObject(r, "last_limit", s.last_limit.c_str());
        cJSON_AddStringToObject(r, "last_setting", s.last_setting.c_str());
        cJSON_AddStringToObject(r, "gear_refused", s.gear_refused.c_str());
        cJSON_AddNumberToObject(r, "token", s.token);
        cJSON_AddNumberToObject(r, "arm_id", s.arm_id);
        cJSON_AddNumberToObject(r, "runs", (double)s.runs);
        cJSON_AddNumberToObject(r, "samples_in", (double)s.samples_in);
        cJSON_AddNumberToObject(r, "samples_dropped_ring", (double)s.samples_dropped_ring);
        cJSON_AddNumberToObject(r, "decimated", (double)s.decimated);
        cJSON_AddNumberToObject(r, "dup", (double)s.dup);
        cJSON_AddNumberToObject(r, "rebases", (double)s.rebases);
        cJSON_AddNumberToObject(r, "bad_values", (double)s.bad_values);
        cJSON_AddNumberToObject(r, "sent", (double)s.tx_frames);
        cJSON_AddNumberToObject(r, "sent_bytes", (double)s.tx_bytes);
        cJSON_AddNumberToObject(r, "sent_raw", (double)s.tx_raw);
        cJSON_AddNumberToObject(r, "sent_keep", (double)s.tx_keep);
        cJSON_AddNumberToObject(r, "sent_query", (double)s.tx_query);
        cJSON_AddNumberToObject(r, "refused_to_send", (double)s.tx_refused);
        cJSON_AddNumberToObject(r, "rx_lines", (double)s.rx_lines);
        cJSON_AddNumberToObject(r, "rx_bad", (double)s.rx_bad);
        cJSON_AddNumberToObject(r, "acked", (double)s.accepts);
        cJSON_AddNumberToObject(r, "rejected", (double)s.rejects);
        cJSON_AddNumberToObject(r, "raw_rejected", (double)s.raw_rejects);
        cJSON_AddNumberToObject(r, "errs", (double)s.errs);
        cJSON_AddNumberToObject(r, "queue_full", (double)s.queue_full);
        cJSON_AddNumberToObject(r, "holds", (double)s.holds);
        // APP41: the board has no host lease anywhere (homing=41 keep_ms=0): no COM:KEEP, no stop on stale game data (it holds).
        cJSON_AddBoolToObject(r, "no_lease", s.no_lease);
        cJSON_AddNumberToObject(r, "board_keep_ms", s.keep_ms);
        cJSON_AddNumberToObject(r, "board_feeds", (double)s.live_feeds);
        cJSON_AddNumberToObject(r, "board_pose_puts", (double)s.live_pose_puts);
        cJSON_AddNumberToObject(r, "board_n500", (double)s.live_n500);
        cJSON_AddNumberToObject(r, "booked", (double)s.booked);
        cJSON_AddNumberToObject(r, "pin", (double)s.pin);
        cJSON_AddNumberToObject(r, "diff", (double)s.diff);
        cJSON_AddNumberToObject(r, "pos", (double)s.pos);
        cJSON_AddNumberToObject(r, "pad", (double)s.pad);
        cJSON_AddNumberToObject(r, "last_n", s.last_n);
        cJSON_AddNumberToObject(r, "last_sample_age_ms", s.last_sample_age_ms);
        cJSON_AddNumberToObject(r, "run_s", s.run_s);
        cJSON_AddNumberToObject(r, "rx_gap_max_ms", s.rx_gap_max_ms);
        cJSON_AddNumberToObject(r, "tx_gap_max_ms", s.tx_gap_max_ms);
        cJSON_AddStringToObject(r, "build_line", s.build_line.c_str());
        cJSON_AddStringToObject(r, "last_status", s.last_status.c_str());
        cJSON_AddStringToObject(r, "last_live", s.last_live.c_str());
        cJSON_AddStringToObject(r, "last_end", s.last_end.c_str());
        // g31b (REVIEW8 R8-1): who ended the run and why, in every mode (was live6 only).
        cJSON_AddStringToObject(r, "board_end", s.board_end.c_str());
        cJSON_AddStringToObject(r, "end_reason", s.end_reason.c_str());
        cJSON_AddBoolToObject(r, "board_ended", s.board_ended);
        cJSON_AddNumberToObject(r, "end_rx_s", s.end_rx_s);
        cJSON_AddNumberToObject(r, "estop_tx_s", s.estop_tx_s);
        // APP35, build 35: the board's per-axis cue settings (cueax_board is the board's own COM:CUEAX? line: the truth).
        cJSON_AddStringToObject(r, "cueax_plan", s.cueax_plan.c_str());
        cJSON_AddStringToObject(r, "cueax_arm", s.cueax_arm.c_str());
        cJSON_AddStringToObject(r, "cueax_board", s.cueax_board.c_str());
        cJSON_AddStringToObject(r, "cueax_saved", s.cueax_saved.c_str());
        cJSON_AddStringToObject(r, "cue_board", s.cue_board.c_str());
        cJSON_AddBoolToObject(r, "cueax_match", s.cueax_match);
        cJSON_AddStringToObject(r, "cueax_why", s.cueax_why.c_str());
        cJSON_AddStringToObject(r, "cueax_op", s.cueax_op.c_str());
        cJSON_AddStringToObject(r, "cueax_op_msg", s.cueax_op_msg.c_str());
        cJSON_AddNumberToObject(r, "cueax_reads", (double)s.cueax_reads);
        // APP36, build 36: live tuning, the envelope and the metrics window (the board's own lines are the truth).
        cJSON_AddBoolToObject(r, "cuelive_caps", s.cuelive_caps);
        cJSON_AddStringToObject(r, "cuelive_board", s.cuelive_board.c_str());
        cJSON_AddStringToObject(r, "cuelive_ax_board", s.cuelive_ax_board.c_str());
        cJSON_AddStringToObject(r, "cuelive_answer", s.cuelive_answer.c_str());
        cJSON_AddStringToObject(r, "cuelive_op", s.cuelive_op.c_str());
        cJSON_AddNumberToObject(r, "cuelive_op_id", (double)s.cuelive_op_id);
        cJSON_AddStringToObject(r, "cuelive_op_msg", s.cuelive_op_msg.c_str());
        cJSON_AddNumberToObject(r, "cuelive_requests", (double)s.cuelive_requests);
        cJSON_AddNumberToObject(r, "cuelive_merged", (double)s.cuelive_merged);
        cJSON_AddNumberToObject(r, "cuelive_lines", (double)s.cuelive_lines);
        cJSON_AddNumberToObject(r, "cuelive_taken", (double)s.cuelive_taken);
        cJSON_AddNumberToObject(r, "cuelive_refused", (double)s.cuelive_refused);
        cJSON_AddStringToObject(r, "cueenv_board", s.cueenv_board.c_str());
        cJSON_AddStringToObject(r, "cueenv_saved", s.cueenv_saved.c_str());
        cJSON_AddStringToObject(r, "cueenv_plan", s.cueenv_plan.c_str());
        cJSON_AddStringToObject(r, "cueenv_arm", s.cueenv_arm.c_str());
        cJSON_AddBoolToObject(r, "cueenv_match", s.cueenv_match);
        cJSON_AddStringToObject(r, "cueenv_why", s.cueenv_why.c_str());
        cJSON_AddStringToObject(r, "cueenv_op", s.cueenv_op.c_str());
        cJSON_AddStringToObject(r, "cueenv_op_msg", s.cueenv_op_msg.c_str());
        cJSON_AddStringToObject(r, "livem_board", s.livem_board.c_str());
        cJSON_AddNumberToObject(r, "metrics_seq", (double)s.metrics_seq);
        cJSON_AddNumberToObject(r, "metrics_hz", s.metrics_hz);
        cJSON_AddNumberToObject(r, "livem_n", (double)s.livem_n);
        cJSON_AddNumberToObject(r, "livem_bad", (double)s.livem_bad);
        cJSON_AddStringToObject(r, "tune_log_path", s.tune_log_path.c_str());
        cJSON_AddItemToObject(r, "home", home_json(s));   // APP37, build 37: homing (r14_seek_status)
        {
            const r14wire::CueAxReply cr = r14wire::parse_cueax(s.cueax_board);
            if (cr.ok) {
                cJSON* o = cJSON_CreateObject();
                auto arr = [&](const char* k, const int32_t v[6]) { cJSON* x = cJSON_CreateArray(); for (int i = 0; i < 6; i++) cJSON_AddItemToArray(x, cJSON_CreateNumber(v[i])); cJSON_AddItemToObject(o, k, x); };
                arr("gain_milli", cr.ax.gain_milli); arr("lp_mhz", cr.ax.lp_mhz); arr("eff_lp_mhz", cr.eff);
                arr("saved_gain_milli", cr.saved.gain_milli); arr("saved_lp_mhz", cr.saved.lp_mhz);
                cJSON_AddNumberToObject(o, "in_lp_mhz", (double)cr.in_lp_mhz);
                cJSON_AddBoolToObject(o, "default", cr.is_default == 1);
                cJSON_AddStringToObject(o, "stored", r14::cueax::stored_name(cr.stored));
                cJSON_AddItemToObject(r, "cueax", o);
            }
        }
        RESULT(r);
    }
    else if (!strcmp(cmd, "analyze")) {
        // Offline-bake stats for the entity's current tuning over a recording,
        // WITHOUT writing a file. Fast envelope check for MCA/intensity sweeps.
        Entity* e = pick_entity(a);
        int idx = g_app.capture_playback_idx;
        cJSON* rec = a ? cJSON_GetObjectItem(a, "recording") : nullptr;
        if (rec) {
            if (cJSON_IsNumber(rec)) idx = rec->valueint;
            else if (cJSON_IsString(rec)) {
                idx = -1;
                for (int i = 0; i < (int)g_app.saved_recordings.size(); i++)
                    if (strcmp(g_app.saved_recordings[i].name, rec->valuestring) == 0) { idx = i; break; }
            }
        }
        int rate = (int)num(a, "rate", 50);
        int bits = (int)num(a, "bits", 12);
        double pre = num(a, "preroll_s", 5.0);
        if (!e) ERR("no entity");
        else {
            std::vector<uint16_t> seq; BakeStats st;
            if (!bake_sequence(idx, *e, rate, bits, pre, seq, st)) ERR("bake failed (bad recording?)");
            else RESULT(stats_json(st, rate));
        }
    }
    else if (!strcmp(cmd, "export_sequence")) {
        // Phase 3 freeze: bake the entity's current tuning to a .m6p device blob.
        Entity* e = pick_entity(a);
        int idx = resolve_recording(a);
        if (idx < 0 && has(a, "recording")) {
            if (cJSON_IsNumber(cJSON_GetObjectItem(a, "recording")))
                idx = (int)num(a, "recording", -1);
            else { const char* nm = strarg(a, "recording", nullptr);
                   if (nm) for (int i = 0; i < (int)g_app.saved_recordings.size(); i++)
                       if (strcmp(g_app.saved_recordings[i].name, nm) == 0) { idx = i; break; } }
        }
        if (idx < 0) idx = g_app.capture_playback_idx;
        int rate = (int)num(a, "rate", 50);
        int bits = (int)num(a, "bits", 12);
        double pre = num(a, "preroll_s", 5.0);
        int loop_point = (int)num(a, "loop_point", 0);
        const char* path = strarg(a, "path", "sequence.m6p");
        bool raw = boolarg(a, "raw", false);   // M6P2 float32 raw (pre-cueing) export
        if (!e) { ERR("no entity"); }
        else if (idx < 0) { ERR("no recording"); }
        else if (raw) {
            // ── M6P2 RAW export: 6x float32 LE, PRE-cueing, app axis order (no swap).
            // The device runs the single cue engine at playback, so this is the
            // lossless master (change-list (a) / DECISIONS round 3 float32 decision).
            const SavedRecording& sr = g_app.saved_recordings[idx];
            double dur = sr.samples.empty() ? 0.0 : sr.samples.back().time;
            int count = (int)(dur * rate) + 1;
            std::vector<uint8_t> data((size_t)count * 6 * 4);
            BakeStats st; for (int i = 0; i < 6; i++) { st.mn[i] = 1e9f; st.mx[i] = -1e9f; st.sat[i] = 0; }
            for (int k = 0; k < count; k++) {
                float pct[6]; interp_recording(sr, (double)k / rate, pct);
                for (int i = 0; i < 6; i++) {
                    if (pct[i] < st.mn[i]) st.mn[i] = pct[i];
                    if (pct[i] > st.mx[i]) st.mx[i] = pct[i];
                    if (pct[i] > 100.0f || pct[i] < -100.0f) st.sat[i] += 1.0;
                    uint32_t bitsLE; memcpy(&bitsLE, &pct[i], 4);   // host LE
                    uint8_t* d = &data[((size_t)k * 6 + i) * 4];
                    d[0] = (uint8_t)(bitsLE & 0xFF);       d[1] = (uint8_t)((bitsLE >> 8) & 0xFF);
                    d[2] = (uint8_t)((bitsLE >> 16) & 0xFF); d[3] = (uint8_t)((bitsLE >> 24) & 0xFF);
                }
            }
            st.n = count;
            for (int i = 0; i < 6; i++) st.sat[i] = count ? st.sat[i] / count * 100.0 : 0.0;
            uint32_t crc = crc32_buf(data.data(), data.size());
            uint8_t hdr[64] = {0};
            memcpy(hdr, "M6P2", 4);
            uint16_t ver = 2, r16 = (uint16_t)rate;
            memcpy(hdr + 4, &ver, 2);
            memcpy(hdr + 6, &r16, 2);
            uint32_t c32 = (uint32_t)count, lp = (uint32_t)loop_point;
            memcpy(hdr + 8,  &c32, 4);
            memcpy(hdr + 12, &lp, 4);
            const char* nm = g_app.saved_recordings[idx].name;
            strncpy((char*)hdr + 16, nm, 31);
            hdr[48] = 1;   // format: 1 = float32 (6 channels)
            hdr[49] = 6;   // channel count
            memcpy(hdr + 52, &crc, 4);
            FILE* f = fopen(path, "wb");
            if (!f) ERR("cannot open output path");
            else {
                fwrite(hdr, 1, 64, f);
                fwrite(data.data(), 1, data.size(), f);
                fclose(f);
                cJSON* r = stats_json(st, rate);
                cJSON_AddStringToObject(r, "path", path);
                cJSON_AddStringToObject(r, "format", "M6P2-float32");
                cJSON_AddNumberToObject(r, "bytes", (double)(64 + data.size()));
                cJSON_AddNumberToObject(r, "loop_point", loop_point);
                char crchex[16]; snprintf(crchex, sizeof(crchex), "%08X", crc);
                cJSON_AddStringToObject(r, "crc32", crchex);
                cJSON_AddStringToObject(r, "name", nm);
                g_app.log(-1, "system", "Exported RAW %s (%d samples @ %dHz float32, %u B)",
                          path, count, rate, (unsigned)(64 + data.size()));
                RESULT(r);
            }
        }
        else {
            std::vector<uint16_t> seq; BakeStats st;
            if (!bake_sequence(idx, *e, rate, bits, pre, seq, st)) ERR("bake failed");
            else {
                int count = st.n;
                std::vector<uint8_t> data(seq.size() * 2);
                for (size_t i = 0; i < seq.size(); i++) {   // little-endian u16
                    data[i*2]   = (uint8_t)(seq[i] & 0xFF);
                    data[i*2+1] = (uint8_t)(seq[i] >> 8);
                }
                uint32_t crc = crc32_buf(data.data(), data.size());
                // 64-byte header
                uint8_t hdr[64] = {0};
                memcpy(hdr, "M6P1", 4);
                uint16_t ver = 1, r16 = (uint16_t)rate;
                memcpy(hdr + 4, &ver, 2);
                memcpy(hdr + 6, &r16, 2);
                uint32_t c32 = (uint32_t)count, lp = (uint32_t)loop_point;
                memcpy(hdr + 8,  &c32, 4);
                memcpy(hdr + 12, &lp, 4);
                const char* nm = g_app.saved_recordings[idx].name;
                strncpy((char*)hdr + 16, nm, 31);
                uint16_t bd = (uint16_t)bits;
                memcpy(hdr + 48, &bd, 2);
                memcpy(hdr + 52, &crc, 4);
                FILE* f = fopen(path, "wb");
                if (!f) ERR("cannot open output path");
                else {
                    fwrite(hdr, 1, 64, f);
                    fwrite(data.data(), 1, data.size(), f);
                    fclose(f);
                    cJSON* r = stats_json(st, rate);
                    cJSON_AddStringToObject(r, "path", path);
                    cJSON_AddNumberToObject(r, "bytes", (double)(64 + data.size()));
                    cJSON_AddNumberToObject(r, "bits", bits);
                    cJSON_AddNumberToObject(r, "loop_point", loop_point);
                    char crchex[16]; snprintf(crchex, sizeof(crchex), "%08X", crc);
                    cJSON_AddStringToObject(r, "crc32", crchex);
                    cJSON_AddStringToObject(r, "name", nm);
                    g_app.log(-1, "system", "Exported %s (%d samples @ %dHz, %u B)",
                              path, count, rate, (unsigned)(64 + data.size()));
                    RESULT(r);
                }
            }
        }
    }
    else if (!strcmp(cmd, "hil_command")) {
        // Device command passthrough (UI I/O-tab equivalent): queue an ASCII
        // command (e.g. "SOURCE:LIVE", "VERSION?") to a HIL entity's device.
        // Responses arrive as esp32 log lines — read them via log_tail.
        Entity* e = pick_entity(a);
        const char* c = strarg(a, "command", nullptr);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else if (!e->serial || !e->serial->isOpen()) ERR("HIL not connected");
        else if (!c || !c[0]) ERR("missing command");
        else {
            bool direct = boolarg(a, "direct", false);
            if (direct) e->serial->sendCommand(c);
            else        e->hil_cmd_queue.push_back(c);
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "entity", e->id);
            cJSON_AddStringToObject(r, "command", c);
            cJSON_AddStringToObject(r, "mode", direct ? "sent" : "queued");
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "hil_status")) {
        // Rich HIL link state (nothing else exposes handshake/raw-mode/tel).
        Entity* e = pick_entity(a);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else {
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "entity", e->id);
            cJSON_AddStringToObject(r, "port", e->hil_port);
            cJSON_AddBoolToObject(r, "network", e->hil_network);
            cJSON_AddBoolToObject(r, "open", e->serial && e->serial->isOpen());
            cJSON_AddBoolToObject(r, "handshake_ok", e->hil_handshake_ok);
            cJSON_AddStringToObject(r, "handshake_msg", e->hil_handshake_msg);
            cJSON_AddBoolToObject(r, "cap_raw", e->hil_cap_raw);
            cJSON_AddBoolToObject(r, "raw_mode", e->hil_raw_mode);
            cJSON_AddNumberToObject(r, "tx_hz", e->hil_tx_hz);
            cJSON_AddBoolToObject(r, "tel_active", e->hil_tel_active);
            cJSON_AddNumberToObject(r, "tel_rate_hz", e->rate_tel_hz);
            cJSON_AddNumberToObject(r, "bit_depth", e->config.bit_depth);
            cJSON_AddStringToObject(r, "last_error", e->hil_last_error);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "hil_raw_mode")) {
        // Toggle RAW (ESP cues, CH_DATA_RAW float32) vs BAKED streaming.
        Entity* e = pick_entity(a);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else if (boolarg(a, "value", true) && !e->hil_cap_raw) ERR("device does not advertise raw-HIL");
        else {
            e->hil_raw_mode = boolarg(a, "value", true);
            g_app.settings_dirty = true;
            cJSON* r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "raw_mode", e->hil_raw_mode);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "hil_tx_rate")) {
        Entity* e = pick_entity(a);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else {
            int hz = (int)num(a, "hz", e->hil_tx_hz);
            if (hz < 10) hz = 10; if (hz > 1000) hz = 1000;
            e->hil_tx_hz = hz;
            g_app.settings_dirty = true;
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "tx_hz", e->hil_tx_hz);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "estop")) {
        // Mirror of the toolbar E-STOP: kill motion, playback, plugin, inputs.
        g_app.motion_started = false;
        g_app.r14.bumpStop();
        g_app.r14.estop();
        if (g_app.capture_playing) g_app.stopCapturePlayback();
        if (g_app.plugin_mgr.activeIndex() >= 0)
            g_app.plugin_mgr.deactivateActive();
        for (auto& e : g_app.entities)
            memset(e.state.input_pct, 0, sizeof(e.state.input_pct));
        {
            std::lock_guard<std::mutex> lock(g_app.input_mutex);
            memset(g_app.shared_input, 0, sizeof(g_app.shared_input));
        }
        g_app.log(-1, "system", "E-STOP via control API");
        RESULT(nullptr);
    }
    else if (!strcmp(cmd, "entity_enable")) {
        Entity* e = g_app.findEntity((int)num(a, "id", -1));
        if (!e) ERR("entity not found");
        else {
            e->enabled = boolarg(a, "enabled", true);
            g_app.settings_dirty = true;
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "id", e->id);
            cJSON_AddBoolToObject(r, "enabled", e->enabled);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "record")) {
        // {action:"start"|"stop", rate?}  — REC button equivalent.
        const char* action = strarg(a, "action", "");
        if (has(a, "rate")) {
            int rr = (int)num(a, "rate", g_app.record_rate_hz);
            if (rr < 10) rr = 10; if (rr > 1000) rr = 1000;
            g_app.record_rate_hz = rr;
        }
        bool is_rec = (g_app.recording.mode == RecordMode::Recording);
        if (!strcmp(action, "start")) {
            if (is_rec) ERR("already recording");
            else if (!g_app.motion_started) ERR("motion not started");
            else { g_app.startRecording(); RESULT(nullptr); }
        } else if (!strcmp(action, "stop")) {
            if (!is_rec) ERR("not recording");
            else { g_app.stopRecording(); RESULT(nullptr); }
        } else {
            cJSON* r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "recording", is_rec);
            cJSON_AddNumberToObject(r, "rate_hz", g_app.record_rate_hz);
            cJSON_AddNumberToObject(r, "samples", (double)g_app.recording.samples.size());
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "recording_delete")) {
        int idx = resolve_recording(a);
        if (idx < 0) ERR("recording not found");
        else { g_app.deleteRecordingFromLibrary(idx); RESULT(nullptr); }
    }
    else if (!strcmp(cmd, "recording_rename")) {
        int idx = resolve_recording(a);
        const char* nn = strarg(a, "new_name", nullptr);
        if (idx < 0) ERR("recording not found");
        else if (!nn || !nn[0]) ERR("missing new_name");
        else {
            snprintf(g_app.saved_recordings[idx].name,
                     sizeof(g_app.saved_recordings[idx].name), "%s", nn);
            g_app.saveRecordingsToDisk();
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "index", idx);
            cJSON_AddStringToObject(r, "name", nn);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "recordings_save")) {
        g_app.saveRecordingsToDisk();
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "count", (double)g_app.saved_recordings.size());
        RESULT(r);
    }
    else if (!strcmp(cmd, "geometry_get")) {
        Entity* e = pick_entity(a);
        if (!e) ERR("no entity");
        else {
            auto& g = e->config.geometry;
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "entity", e->id);
            cJSON_AddNumberToObject(r, "RD", g.RD);
            cJSON_AddNumberToObject(r, "PD", g.PD);
            cJSON_AddNumberToObject(r, "L1", g.ServoArmLengthL1);
            cJSON_AddNumberToObject(r, "L2", g.ConnectingArmLengthL2);
            cJSON_AddNumberToObject(r, "height", g.platformHeight);
            cJSON_AddNumberToObject(r, "theta_r", g.theta_r);
            cJSON_AddNumberToObject(r, "theta_p", g.theta_p);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "geometry_set")) {
        Entity* e = pick_entity(a);
        if (!e) ERR("no entity");
        else {
            auto& g = e->config.geometry;
            if (has(a, "RD"))      g.RD = (float)num(a, "RD", g.RD);
            if (has(a, "PD"))      g.PD = (float)num(a, "PD", g.PD);
            if (has(a, "L1"))      g.ServoArmLengthL1 = (float)num(a, "L1", g.ServoArmLengthL1);
            if (has(a, "L2"))      g.ConnectingArmLengthL2 = (float)num(a, "L2", g.ConnectingArmLengthL2);
            if (has(a, "height"))  g.platformHeight = (float)num(a, "height", g.platformHeight);
            if (has(a, "theta_r")) g.theta_r = (float)num(a, "theta_r", g.theta_r);
            if (has(a, "theta_p")) g.theta_p = (float)num(a, "theta_p", g.theta_p);
            g_app.settings_dirty = true;
            RESULT(nullptr);
        }
    }
    else if (!strcmp(cmd, "geometry_push")) {
        // "Push Settings to ESP32" button equivalent: queue CONFIG: commands.
        Entity* e = pick_entity(a);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else if (!e->serial || !e->serial->isOpen()) ERR("HIL not connected");
        else {
            auto& geo = e->config.geometry;
            char c[64];
            e->hil_cmd_queue.clear();
            snprintf(c, sizeof(c), "CONFIG:RD=%.4f", geo.RD);                    e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:PD=%.4f", geo.PD);                    e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:L1=%.4f", geo.ServoArmLengthL1);      e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:L2=%.4f", geo.ConnectingArmLengthL2); e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:height=%.4f", geo.platformHeight);    e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:theta_r=%.4f", geo.theta_r);          e->hil_cmd_queue.push_back(c);
            snprintf(c, sizeof(c), "CONFIG:theta_p=%.4f", geo.theta_p);          e->hil_cmd_queue.push_back(c);
            e->hil_cmd_queue.push_back("CONFIG?");
            g_app.log(e->id, "hil", "Queued geometry push via control API (8 commands)");
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "queued", 8);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "mca_push")) {
        // Explicitly forward the entity's cue settings to the raw-HIL device.
        Entity* e = pick_entity(a);
        if (!e) ERR("no entity");
        else {
            g_app.pushCueSettingsToDevice(*e);
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "queued", (double)e->hil_cmd_queue.size());
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "mca_save")) {
        // Push cue settings then persist them on the device (MCA:SAVE → NVS).
        Entity* e = pick_entity(a);
        if (!e || e->type != EntityType::HIL) ERR("no HIL entity");
        else if (!e->serial || !e->serial->isOpen()) ERR("HIL not connected");
        else {
            g_app.pushCueSettingsToDevice(*e);
            e->hil_cmd_queue.push_back("MCA:SAVE");
            g_app.saveSettings();
            cJSON* r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "queued", (double)e->hil_cmd_queue.size());
            cJSON_AddBoolToObject(r, "device_persist", true);
            RESULT(r);
        }
    }
    else if (!strcmp(cmd, "console_rate")) {
        // Console input-log rate: 0=off 1=1s 2=100ms 3=30Hz 4=60Hz 5=every frame.
        int rr = (int)num(a, "rate", g_app.console_log_rate);
        if (rr < 0) rr = 0; if (rr > 5) rr = 5;
        g_app.console_log_rate = rr;
        cJSON* r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "rate", g_app.console_log_rate);
        RESULT(r);
    }
    else if (!strcmp(cmd, "perf") || !strcmp(cmd, "perf_reset")) {   // the frame timer (main.cpp)
        RESULT(PerfJson(!strcmp(cmd, "perf_reset")));
    }
    else if (!strcmp(cmd, "quit")) {
        g_app.running = false;
        RESULT(nullptr);
    }
    else {
        ERR("unknown cmd");
    }

    cJSON_Delete(root);
    return out;
}

} // namespace

// ── drain: execute queued commands on the render thread ─────────────
bool ControlServer::needsFrame() const {
    std::lock_guard<std::mutex> lk(g_qmtx);
    for (const auto& r : g_queue) if (r.kind == 2) return true;
    return false;
}

void ControlServer::drain(bool frame_drawn) {
    for (;;) {
        Req r;
        {
            std::lock_guard<std::mutex> lk(g_qmtx);
            if (g_queue.empty()) break;
            if (!frame_drawn && g_queue.front().kind == 2) { m_boost.store(true); break; }   // next drawn tick
            r = std::move(g_queue.front());
            g_queue.pop_front();
        }
        std::string resp;
        try { resp = handle(r.line); }
        catch (...) { resp = err_resp(0, "handler exception"); }
        r.resp.set_value(resp);
    }
}

#ifdef _WIN32
// ── per-connection reader thread ────────────────────────────────────
static void connection_loop(SOCKET s) {
    std::string buf;
    char rx[2048];
    while (!g_stop.load()) {
        int n = recv(s, rx, sizeof(rx), 0);
        if (n <= 0) break;
        buf.append(rx, n);
        size_t nl;
        while ((nl = buf.find('\n')) != std::string::npos) {
            std::string line = buf.substr(0, nl);
            buf.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;

            std::future<std::string> fut;
            const int kind = cmd_kind(line);
            if (kind) g_ctrl.requestBoost();   // before the push: the tick that drains it also draws
            {
                std::lock_guard<std::mutex> lk(g_qmtx);
                g_queue.emplace_back();
                g_queue.back().line = line;
                g_queue.back().kind = kind;
                fut = g_queue.back().resp.get_future();
            }
            WakeMainLoop();
            std::string resp;
            if (fut.wait_for(std::chrono::seconds(10)) == std::future_status::ready)
                resp = fut.get();
            else
                resp = err_resp(0, "timeout");
            resp.push_back('\n');
            if (send(s, resp.data(), (int)resp.size(), 0) <= 0) { closesocket(s); return; }
        }
    }
    closesocket(s);
}

static void accept_loop() {
    while (!g_stop.load()) {
        sockaddr_in cli; int len = sizeof(cli);
        SOCKET c = accept(g_listen, (sockaddr*)&cli, &len);
        if (c == INVALID_SOCKET) {
            if (g_stop.load()) break;
            continue;
        }
        std::lock_guard<std::mutex> lk(g_conn_mtx);
        g_conn_threads.emplace_back(connection_loop, c);
    }
}
#endif

bool ControlServer::start(int port) {
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
    g_listen = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (g_listen == INVALID_SOCKET) return false;
    int yes = 1;
    setsockopt(g_listen, SOL_SOCKET, SO_REUSEADDR, (char*)&yes, sizeof(yes));
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u_short)port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (bind(g_listen, (sockaddr*)&addr, sizeof(addr)) != 0) {
        closesocket(g_listen); g_listen = INVALID_SOCKET; return false;
    }
    if (listen(g_listen, 4) != 0) {
        closesocket(g_listen); g_listen = INVALID_SOCKET; return false;
    }
    g_stop.store(false);
    m_port = port;
    m_running.store(true);
    g_accept_thread = std::thread(accept_loop);
    g_app.log(-1, "system", "Control API listening on 127.0.0.1:%d", port);
    return true;
#else
    (void)port; return false;
#endif
}

void ControlServer::stop() {
#ifdef _WIN32
    if (!m_running.load()) return;
    g_stop.store(true);
    if (g_listen != INVALID_SOCKET) { closesocket(g_listen); g_listen = INVALID_SOCKET; }
    if (g_accept_thread.joinable()) g_accept_thread.join();
    {
        std::lock_guard<std::mutex> lk(g_conn_mtx);
        for (auto& t : g_conn_threads) if (t.joinable()) t.detach();
        g_conn_threads.clear();
    }
    // Unblock any waiters still in the queue.
    {
        std::lock_guard<std::mutex> lk(g_qmtx);
        for (auto& r : g_queue) r.resp.set_value(err_resp(0, "shutdown"));
        g_queue.clear();
    }
    WSACleanup();
    m_running.store(false);
#endif
}
