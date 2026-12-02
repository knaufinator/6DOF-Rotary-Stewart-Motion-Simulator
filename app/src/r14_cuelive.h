#pragma once
/*
 * APP36: the app side of build 36's live cue tuning (COM:CUELIVE), its stored envelope (COM:CUEENV) and the live metrics
 * window (COM:LIVEM?). The ESP is the single cue engine: the app only asks it for new targets while a LIVE run streams,
 * inside the envelope the ESP holds; the ESP glides every value to its target, refuses anything outside the envelope and
 * resets every live value at the next run start. Nothing here filters or fills the board feed (COM:RAW stays raw).
 *
 * Grammar (READ-FROM-CODE t36 d58013f, R14CueLive.h vendored byte-exact in r14fw/, R14Commission.cpp:1996-2107):
 *   COM:CUELIVE GAIN <milli>                       0..2000 (the envelope narrows it)
 *   COM:CUELIVE LIM <mpct>                         10000..100000 (a run armed with a soft limit)
 *   COM:CUELIVE LP <mhz>                           500..20000: the axes that follow COM:CUE's corner
 *   COM:CUELIVE AX <axis> <gain_milli> <lp_mhz>    lp -1 keeps that axis's corner target
 *   COM:CUELIVE TILT <k_surge_milli> <k_sway_milli>
 *   COM:CUELIVE REVERT                             every target back to the arm's values (glided)
 *     reply: "CUELIVE:ok seq=N" | "CUELIVE:refused why=W seq=N" | "COM:ERR invalid command or bounds"
 *   COM:CUELIVE?   two lines: CUELIVE:run= ... gain_milli=now/target/arm ...  and  CUELIVE:AX gain_milli=6/6 eff_lp_mhz=6/6 ...
 *   COM:CUEENV GAIN lo hi | LIM lo hi | AX axis gmax lpmin lpmax | TILT kmax | OFF | SAVE   (kind 12, between runs)
 *   COM:CUEENV?    CUEENV:set= stored= gain=lo,hi lim=lo,hi ax_gain_max=6 ax_lp_min=6 ax_lp_max=6 tilt_k_max= saved_equal=
 *   COM:LIVEM?     LIVEM:run= live_run= seq= run_ms= win_ms= n= frames= err=6 div=w,peak,ceiling peak=6 blocks= n500= stale=
 *                  clip= soft= held= gen_max_us= cue_us=max,avg ik_max= live=seq@n gain_milli= slewing=   (read and clear)
 * The app sends one canonical form per line (axis by name), only lines the firmware's own parser takes.
 */
#include "R14CueLive.h"   // r14fw: the firmware's parser, envelope and refusal rules (byte copy of t36 d58013f)
#include "r14_cueax.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace r14wire {

using CueEnv = r14::cuelive::Env;

// The board builds whose COM:CUELIVE / COM:CUEENV / COM:LIVEM? grammar the app has read. Build 36 only.
inline bool cuelive_build(long long build) { return build == 36 || build == 37; }   // APP37: build 37 keeps 36 unchanged (caller, t37)

// What a caller asks for (fields not set are not sent: nothing is filled in).
struct LiveTune {
    bool revert = false;
    bool has_gain = false; int32_t gain_milli = 0;
    bool has_lim = false;  int32_t lim_mpct = 0;
    bool has_lp = false;   int32_t in_lp_mhz = 0;
    bool has_ax[6] = {};   int32_t ax_gain_milli[6] = {}; int32_t ax_lp_mhz[6] = {-1, -1, -1, -1, -1, -1};
    bool has_tilt = false; int32_t k_surge_milli = 0, k_sway_milli = 0;
    bool any() const { if (revert || has_gain || has_lim || has_lp || has_tilt) return true; for (bool b : has_ax) if (b) return true; return false; }
};

// One line each, in the firmware grammar; empty when the value is out of the grammar's bounds.
inline std::string cuelive_gain_line(int32_t g) { return g >= 0 && g <= r14::cuelive::kGainMax ? "COM:CUELIVE GAIN " + std::to_string(g) : ""; }
inline std::string cuelive_lim_line(int32_t m) { return m >= r14::cuelive::kLimMin && m <= r14::cuelive::kLimMax ? "COM:CUELIVE LIM " + std::to_string(m) : ""; }
inline std::string cuelive_lp_line(int32_t m) { return (m == 0 || r14::cuelive::lp_in(m)) ? "COM:CUELIVE LP " + std::to_string(m) : ""; }
inline std::string cuelive_ax_line(int axis, int32_t g, int32_t lp) {
    if (axis < 0 || axis > 5 || g < 0 || g > r14::cuelive::kGainMax || !(lp == r14::CueAxes::kLpUnset || lp == 0 || r14::cuelive::lp_in(lp))) return "";
    return "COM:CUELIVE AX " + std::string(cueax_axis_name(axis)) + " " + std::to_string(g) + " " + std::to_string(lp);
}
inline std::string cuelive_tilt_line(int32_t s, int32_t w) {
    const int32_t K = r14::cuelive::kKMax;
    return s >= -K && s <= K && w >= -K && w <= K ? "COM:CUELIVE TILT " + std::to_string(s) + " " + std::to_string(w) : "";
}
// The lines of one request: REVERT first (when asked), then gain, lim, lp, the axes, tilt. Empty: nothing valid to send
// (bad: set when a field was out of the grammar's bounds; then nothing at all is sent).
inline std::vector<std::string> cuelive_lines(const LiveTune& t, bool* bad = nullptr) {
    std::vector<std::string> v; bool b = false;
    auto add = [&](const std::string& l) { if (l.empty()) b = true; else v.push_back(l); };
    if (t.revert) v.push_back("COM:CUELIVE REVERT");
    if (t.has_gain) add(cuelive_gain_line(t.gain_milli));
    if (t.has_lim) add(cuelive_lim_line(t.lim_mpct));
    if (t.has_lp) add(cuelive_lp_line(t.in_lp_mhz));
    for (int i = 0; i < 6; ++i) if (t.has_ax[i]) add(cuelive_ax_line(i, t.ax_gain_milli[i], t.ax_lp_mhz[i]));
    if (t.has_tilt) add(cuelive_tilt_line(t.k_surge_milli, t.k_sway_milli));
    if (bad) *bad = b;
    if (b) v.clear();
    return v;
}
// The canonical form of a parsed request (what the app would send for it).
inline std::string cuelive_canon(const r14::cuelive::Req& r) {
    using namespace r14::cuelive;
    switch (r.op) {
        case GAIN: return cuelive_gain_line(r.a);
        case LIM: return cuelive_lim_line(r.a);
        case LP: return cuelive_lp_line(r.a);
        case AX: return cuelive_ax_line(r.axis, r.a, r.b);
        case TILT: return cuelive_tilt_line(r.a, r.b);
        case REVERT: return "COM:CUELIVE REVERT";
        default: return "";
    }
}
// The verb guard: COM:CUELIVE? or a request in exactly the app's form that the firmware parser takes.
inline bool cuelive_line_ok(const std::string& c) {
    if (c == "COM:CUELIVE?") return true;
    if (!starts(c, "COM:CUELIVE ")) return false;
    r14::cuelive::Req q;
    if (!r14::cuelive::parse(c.c_str() + 12, q)) return false;
    return c == cuelive_canon(q);
}

// ---- Envelope --------------------------------------------------------------------------------
// The lines that leave the board holding exactly e: OFF, then (when set) every field (the first field written opens the
// envelope with every other field closed, so all of them are written). Empty when e is not valid.
inline std::vector<std::string> cueenv_lines(const CueEnv& e) {
    std::vector<std::string> v;
    if (!e.valid()) return v;
    v.push_back("COM:CUEENV OFF");
    if (!e.set) return v;
    v.push_back("COM:CUEENV GAIN " + std::to_string(e.gain_min) + " " + std::to_string(e.gain_max));
    v.push_back("COM:CUEENV LIM " + std::to_string(e.lim_min) + " " + std::to_string(e.lim_max));
    for (int i = 0; i < 6; ++i)
        v.push_back("COM:CUEENV AX " + std::string(cueax_axis_name(i)) + " " + std::to_string(e.ax_gain_max[i]) + " " + std::to_string(e.ax_lp_min[i]) + " " + std::to_string(e.ax_lp_max[i]));
    v.push_back("COM:CUEENV TILT " + std::to_string(e.tilt_k_max));
    return v;
}
inline bool cueenv_line_ok(const std::string& c) {
    if (c == "COM:CUEENV?" || c == "COM:CUEENV OFF" || c == "COM:CUEENV SAVE") return true;
    if (!starts(c, "COM:CUEENV ")) return false;
    r14::cuelive::EnvReq q;
    if (!r14::cuelive::parse_env(c.c_str() + 11, q)) return false;
    using namespace r14::cuelive;
    std::string canon;
    switch (q.op) {
        case E_GAIN: canon = "COM:CUEENV GAIN " + std::to_string(q.v[0]) + " " + std::to_string(q.v[1]); break;
        case E_LIM: canon = "COM:CUEENV LIM " + std::to_string(q.v[0]) + " " + std::to_string(q.v[1]); break;
        case E_AX: canon = "COM:CUEENV AX " + std::string(cueax_axis_name(q.axis)) + " " + std::to_string(q.v[0]) + " " + std::to_string(q.v[1]) + " " + std::to_string(q.v[2]); break;
        case E_TILT: canon = "COM:CUEENV TILT " + std::to_string(q.v[0]); break;
        default: return false;
    }
    return c == canon;
}
inline bool csv2(const std::string& s, int32_t& a, int32_t& b) {
    char* e = nullptr; a = int32_t(strtol(s.c_str(), &e, 10)); if (!e || *e != ',') return false;
    const char* p = e + 1; b = int32_t(strtol(p, &e, 10)); return e != p && *e == 0;
}
// The board's COM:CUEENV? reply.
struct CueEnvReply { bool ok = false; CueEnv env; int stored = -1; int saved_equal = -1; };
inline CueEnvReply parse_cueenv(const std::string& line) {
    CueEnvReply r;
    if (!starts(line, "CUEENV:set=")) return r;
    std::string st, g, l, ag, al0, al1;
    if (!field(line, "stored", st) || !field(line, "gain", g) || !field(line, "lim", l) || !field(line, "ax_gain_max", ag) ||
        !field(line, "ax_lp_min", al0) || !field(line, "ax_lp_max", al1)) return r;
    const long long set = field_num(line, "set", -1), tk = field_num(line, "tilt_k_max", -1), se = field_num(line, "saved_equal", -1);
    if ((set != 0 && set != 1) || tk < 0 || (se != 0 && se != 1)) return r;
    r.env.set = set == 1;
    if (!csv2(g, r.env.gain_min, r.env.gain_max) || !csv2(l, r.env.lim_min, r.env.lim_max) || !csv6(ag, r.env.ax_gain_max) ||
        !csv6(al0, r.env.ax_lp_min) || !csv6(al1, r.env.ax_lp_max)) return r;
    r.env.tilt_k_max = int32_t(tk);
    r.stored = cueax_stored_of(st); r.saved_equal = int(se);
    if (r.stored < 0) return r;
    r.ok = true;
    return r;
}
// "CUEENV:saved=1 stored=ok" (the answer to COM:CUEENV SAVE).
inline CueAxSaved parse_cueenv_saved(const std::string& line) {
    CueAxSaved r;
    if (!starts(line, "CUEENV:saved=")) return r;
    std::string st;
    r.saved = int(field_num(line, "saved", -1));
    if (!field(line, "stored", st)) return r;
    r.stored = cueax_stored_of(st);
    r.ok = (r.saved == 0 || r.saved == 1) && r.stored >= 0;
    return r;
}
inline std::string cueenv_text(const CueEnv& e) {
    if (!e.set) return "none (every live change refused)";
    char b[400];
    snprintf(b, sizeof(b), "gain %d..%d milli, lim %d..%d mpct, tilt |k|<=%d, axes gain<=%d,%d,%d,%d,%d,%d lp %d..%d,%d..%d,%d..%d,%d..%d,%d..%d,%d..%d mHz",
             e.gain_min, e.gain_max, e.lim_min, e.lim_max, e.tilt_k_max, e.ax_gain_max[0], e.ax_gain_max[1], e.ax_gain_max[2], e.ax_gain_max[3],
             e.ax_gain_max[4], e.ax_gain_max[5], e.ax_lp_min[0], e.ax_lp_max[0], e.ax_lp_min[1], e.ax_lp_max[1], e.ax_lp_min[2], e.ax_lp_max[2],
             e.ax_lp_min[3], e.ax_lp_max[3], e.ax_lp_min[4], e.ax_lp_max[4], e.ax_lp_min[5], e.ax_lp_max[5]);
    return b;
}
// The judgement of a CUEENV: readback against what is wanted (in force; with need_saved the store too: stored ok and
// saved_equal 1, or for an empty envelope stored none).
inline bool cueenv_matches(const CueEnvReply& r, const CueEnv& want, bool need_saved, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (!r.ok) return no("no valid CUEENV: reply");
    if (!(r.env == want)) return no("board envelope " + cueenv_text(r.env) + ", wanted " + cueenv_text(want));
    if (need_saved) {
        if (want.set && (r.stored != r14::cueax::OK || r.saved_equal != 1)) return no(std::string("store ") + r14::cueax::stored_name(r.stored) + " saved_equal=" + std::to_string(r.saved_equal) + " (not saved)");
        if (!want.set && r.saved_equal != 1) return no("an empty envelope that is not the stored one");
    }
    if (why) why->clear();
    return true;
}
// r14_open "cueenv": none (default: on build 36 the arm asks COM:CUEENV? only, logged) or verify (the board must hold want
// in force and saved, else CUEENV_MISMATCH before COM:ARM: nothing streams).
enum CueEnvMode : int { CUEENV_NONE = 0, CUEENV_VERIFY = 2 };
struct CueEnvPlan { int mode = CUEENV_NONE; CueEnv want; };
inline const char* cueenv_mode_name(int m) { return m == CUEENV_VERIFY ? "verify" : "none"; }
inline const char* cueenv_plan_refusal(const CueEnvPlan& p) {
    if (p.mode != CUEENV_NONE && p.mode != CUEENV_VERIFY) return "mode: none or verify";
    if (!p.want.valid()) return "envelope out of the firmware's bounds";
    if (p.mode == CUEENV_NONE && p.want.set) return "an envelope given with mode none";
    return nullptr;
}

// ---- Readback of the live values (COM:CUELIVE?) ------------------------------------------------
struct Trio { int32_t now = 0, target = 0, arm = 0; };
inline bool trio_of(const std::string& s, Trio& t) {
    char* e = nullptr; const char* p = s.c_str();
    t.now = int32_t(strtol(p, &e, 10)); if (e == p || *e != '/') return false; p = e + 1;
    t.target = int32_t(strtol(p, &e, 10)); if (e == p || *e != '/') return false; p = e + 1;
    t.arm = int32_t(strtol(p, &e, 10)); return e != p && *e == 0;
}
struct CueLiveReply {
    bool ok = false;
    int run = -1; long long live_run = -1, seq = -1, merged = -1, applied_seq = -1, applied_n = -1, refused = -1;
    int slewing = -1;
    Trio gain, lim, in_lp;
    int32_t k_now[2] = {}, k_target[2] = {}, k_arm[2] = {};
    std::string last;
};
inline CueLiveReply parse_cuelive(const std::string& line) {
    CueLiveReply r;
    if (!starts(line, "CUELIVE:run=")) return r;
    std::string g, l, lp, tk, ap;
    if (!field(line, "gain_milli", g) || !field(line, "lim_mpct", l) || !field(line, "in_lp_mhz", lp) || !field(line, "tilt_k_milli", tk) || !field(line, "applied", ap)) return r;
    if (!trio_of(g, r.gain) || !trio_of(l, r.lim) || !trio_of(lp, r.in_lp)) return r;
    if (sscanf(tk.c_str(), "%d,%d/%d,%d/%d,%d", &r.k_now[0], &r.k_now[1], &r.k_target[0], &r.k_target[1], &r.k_arm[0], &r.k_arm[1]) != 6) return r;
    long long a = 0, n = 0; if (sscanf(ap.c_str(), "%lld@%lld", &a, &n) != 2) return r;
    r.applied_seq = a; r.applied_n = n;
    r.run = int(field_num(line, "run", -1)); r.live_run = field_num(line, "live_run", -1); r.seq = field_num(line, "seq", -1);
    r.merged = field_num(line, "merged", -1); r.slewing = int(field_num(line, "slewing", -1)); r.refused = field_num(line, "refused", -1);
    field(line, "last", r.last);
    r.ok = r.run >= 0 && r.slewing >= 0;
    return r;
}
struct CueLiveAxReply {
    bool ok = false;
    int32_t gain_now[6] = {}, gain_target[6] = {}, lp_now[6] = {}, lp_target[6] = {}, arm_gain[6] = {}, arm_lp[6] = {};
    bool follow[6] = {};
};
inline bool csv6x2(const std::string& s, int32_t a[6], int32_t b[6]) {
    const size_t k = s.find('/'); if (k == std::string::npos) return false;
    return csv6(s.substr(0, k), a) && csv6(s.substr(k + 1), b);
}
inline CueLiveAxReply parse_cuelive_ax(const std::string& line) {
    CueLiveAxReply r;
    if (!starts(line, "CUELIVE:AX ")) return r;
    std::string g, l, ag, al, fo;
    if (!field(line, "gain_milli", g) || !field(line, "eff_lp_mhz", l) || !field(line, "arm_gain_milli", ag) || !field(line, "arm_eff_lp_mhz", al) || !field(line, "follow", fo)) return r;
    if (!csv6x2(g, r.gain_now, r.gain_target) || !csv6x2(l, r.lp_now, r.lp_target) || !csv6(ag, r.arm_gain) || !csv6(al, r.arm_lp) || fo.size() != 6) return r;
    for (int i = 0; i < 6; ++i) { if (fo[size_t(i)] != '0' && fo[size_t(i)] != '1') return r; r.follow[i] = fo[size_t(i)] == '1'; }
    r.ok = true;
    return r;
}
// "CUELIVE:ok seq=N" / "CUELIVE:refused why=W seq=N".
struct CueLiveAnswer { bool ok = false; bool taken = false; long long seq = -1; std::string why; };
inline CueLiveAnswer parse_cuelive_answer(const std::string& line) {
    CueLiveAnswer a;
    if (starts(line, "CUELIVE:ok ")) { a.taken = true; a.seq = field_num(line, "seq", -1); a.ok = a.seq >= 0; }
    else if (starts(line, "CUELIVE:refused ")) { field(line, "why", a.why); a.seq = field_num(line, "seq", -1); a.ok = !a.why.empty(); }
    return a;
}

// The app's own check of a request against the board's envelope readback (defence in front of the board, which refuses
// anyway). nullptr: inside (or not checkable here: the board decides). follow: the board's CUELIVE:AX follow flags.
inline const char* live_tune_env_refusal(const LiveTune& t, const CueEnv& e, const bool follow[6]) {
    if (t.revert && !(t.has_gain || t.has_lim || t.has_lp || t.has_tilt)) { bool ax = false; for (bool b : t.has_ax) ax = ax || b; if (!ax) return nullptr; }
    if (!e.set) return "NO_ENVELOPE";
    if (t.has_gain && (t.gain_milli < e.gain_min || t.gain_milli > e.gain_max)) return "ENV_GAIN";
    if (t.has_lim && (e.lim_max == 0 || t.lim_mpct < e.lim_min || t.lim_mpct > e.lim_max)) return "ENV_LIM";
    if (t.has_lp && follow) for (int i = 0; i < 6; ++i) if (follow[i] && (e.ax_lp_max[i] == 0 || t.in_lp_mhz < e.ax_lp_min[i] || t.in_lp_mhz > e.ax_lp_max[i])) return "ENV_AX_LP";
    for (int i = 0; i < 6; ++i) {
        if (!t.has_ax[i]) continue;
        if (t.ax_gain_milli[i] > e.ax_gain_max[i]) return "ENV_AX_GAIN";
        if (t.ax_lp_mhz[i] != r14::CueAxes::kLpUnset && (e.ax_lp_max[i] == 0 || t.ax_lp_mhz[i] < e.ax_lp_min[i] || t.ax_lp_mhz[i] > e.ax_lp_max[i])) return "ENV_AX_LP";
    }
    if (t.has_tilt && (std::abs(t.k_surge_milli) > e.tilt_k_max || std::abs(t.k_sway_milli) > e.tilt_k_max)) return "ENV_TILT";
    return nullptr;
}

// ---- Live metrics (COM:LIVEM?) ----------------------------------------------------------------
struct LiveMetrics {
    bool ok = false;
    uint64_t seq_app = 0;            // the app's own sample number (ring index)
    double t_qpc = 0;                // when the app received the line
    int run = -1;
    long long live_run = -1, seq = -1, run_ms = -1, win_ms = -1, n = -1, frames = -1, blocks = -1, n500 = -1, stale = -1, clip = -1, soft = -1, held = -1;
    long long gen_max_us = -1, cue_us_max = -1, cue_us_avg = -1, ik_max = -1, live_seq = -1, live_n = -1, gain_milli = -1;
    int slewing = -1;
    int32_t err[6] = {}, peak[6] = {};
    long long div_w = -1, div_peak = -1, div_max = -1;
    bool simulated = false;          // the app's simulated board answered (SIMULATION)
    // Converted with the board's own scale (COM:GEAR? ppd_milli); -1 when the scale is not known.
    double lag_deg[6] = {-1, -1, -1, -1, -1, -1}, lag_max_deg = -1, peak_deg[6] = {-1, -1, -1, -1, -1, -1}, div_pct = -1, frames_per_s = -1;
};
inline LiveMetrics parse_livem(const std::string& line, long long ppd_milli) {
    LiveMetrics m;
    if (!starts(line, "LIVEM:run=")) return m;
    std::string e, d, p, lv, cu;
    if (!field(line, "err", e) || !field(line, "div", d) || !field(line, "peak", p) || !field(line, "live", lv) || !field(line, "cue_us", cu)) return m;
    if (!csv6(e, m.err) || !csv6(p, m.peak)) return m;
    long long a = 0, b = 0, c = 0;
    if (sscanf(d.c_str(), "%lld,%lld,%lld", &a, &b, &c) != 3) return m;
    m.div_w = a; m.div_peak = b; m.div_max = c;
    if (sscanf(lv.c_str(), "%lld@%lld", &a, &b) != 2) return m;
    m.live_seq = a; m.live_n = b;
    if (sscanf(cu.c_str(), "%lld,%lld", &a, &b) != 2) return m;
    m.cue_us_max = a; m.cue_us_avg = b;
    m.run = int(field_num(line, "run", -1)); m.live_run = field_num(line, "live_run", -1); m.seq = field_num(line, "seq", -1);
    m.run_ms = field_num(line, "run_ms", -1); m.win_ms = field_num(line, "win_ms", -1); m.n = field_num(line, "n", -1); m.frames = field_num(line, "frames", -1);
    m.blocks = field_num(line, "blocks", -1); m.n500 = field_num(line, "n500", -1); m.stale = field_num(line, "stale", -1); m.clip = field_num(line, "clip", -1);
    m.soft = field_num(line, "soft", -1); m.held = field_num(line, "held", -1); m.gen_max_us = field_num(line, "gen_max_us", -1);
    m.ik_max = field_num(line, "ik_max", -1); m.gain_milli = field_num(line, "gain_milli", -1); m.slewing = int(field_num(line, "slewing", -1));
    m.simulated = line.find("(SIMULATED)") != std::string::npos;
    if (m.run < 0 || m.seq < 0 || m.slewing < 0) return m;
    if (ppd_milli > 0) {
        const double ppd = double(ppd_milli) / 1000.0;
        m.lag_max_deg = 0;
        for (int i = 0; i < 6; ++i) { m.lag_deg[i] = double(m.err[i]) / ppd; m.peak_deg[i] = double(m.peak[i]) / ppd; if (m.lag_deg[i] > m.lag_max_deg) m.lag_max_deg = m.lag_deg[i]; }
    }
    if (m.div_max > 0) m.div_pct = 100.0 * double(m.div_w) / double(m.div_max);
    if (m.win_ms > 0 && m.frames >= 0) m.frames_per_s = 1000.0 * double(m.frames) / double(m.win_ms);
    m.ok = true;
    return m;
}

}  // namespace r14wire
