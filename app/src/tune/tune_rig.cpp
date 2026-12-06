// Tuning wizard: the rig model, its sources (defaults, app settings, board replies / run log, Pn file), laps and the
// per-axis shaper. See tune_rig.h. No port is opened here and nothing is sent anywhere.
#include "tune_rig.h"
#include "R14Gear.h"
#include "r14_wire.h"
#include "cJSON.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>

namespace tune {

const char* const kAxisName[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
const int kDevToApp[6] = {1, 0, 2, 3, 4, 5};

static const char* const kTagNames[] = {"READ-FROM-CODE", "APP-SETTINGS", "BOARD-REPLY", "RUN-LOG", "PN-FILE",
                                        "OWNER-STATED", "ASSUMED", "USER", "MEASURED"};
const char* tag_name(Tag t) { return kTagNames[int(t) < 9 ? int(t) : 0]; }
bool tag_parse(const std::string& s, Tag& t) {
    for (int i = 0; i < 9; ++i) if (s == kTagNames[i]) { t = Tag(i); return true; }
    return false;
}

// ── AxisShape ──────────────────────────────────────────────────────
bool AxisShape::any() const {
    for (int i = 0; i < 6; ++i) if (gain[i] != 1.0f || lp_hz[i] != 0.0f || rate_max[i] > 0.0f || (split_hz > 0.0f && detail[i] != 1.0f)) return true;
    return false;
}
std::string AxisShape::text() const {
    std::string s; char b[64];
    for (int i = 0; i < 6; ++i) {
        if (lp_hz[i] > 0) snprintf(b, sizeof(b), "%s%s g%.2f lp %.2f Hz", i ? ", " : "", kAxisName[i], gain[i], lp_hz[i]);
        else snprintf(b, sizeof(b), "%s%s g%.2f lp off", i ? ", " : "", kAxisName[i], gain[i]);
        s += b;
        if (split_hz > 0 && detail[i] != 1.0f) { snprintf(b, sizeof(b), " detail %.0f%%", detail[i] * 100.0f); s += b; }
        if (rate_max[i] > 0) { snprintf(b, sizeof(b), " rate %.0f%%/s", rate_max[i]); s += b; }
    }
    if (split_hz > 0) { snprintf(b, sizeof(b), "; layers split at %.1f Hz", split_hz); s += b; }
    return s;
}
bool AxisShape::valid(int hz, std::string* why) const {
    for (int i = 0; i < 6; ++i) {
        if (!(gain[i] >= 0.0f && gain[i] <= 1.5f)) { if (why) *why = std::string(kAxisName[i]) + " gain must be 0..1.5"; return false; }
        if (!(lp_hz[i] == 0.0f || (lp_hz[i] >= 0.3f && lp_hz[i] <= 0.4f * float(hz)))) {
            if (why) *why = std::string(kAxisName[i]) + " low-pass must be off (0) or 0.3 .. 0.4 x frame rate Hz"; return false;
        }
        if (!(detail[i] >= 0.0f && detail[i] <= 1.0f)) { if (why) *why = std::string(kAxisName[i]) + " detail must be 0..1"; return false; }
        if (!(rate_max[i] == 0.0f || (rate_max[i] >= 10.0f && rate_max[i] <= 100000.0f))) { if (why) *why = std::string(kAxisName[i]) + " rate limit must be off (0) or 10 .. 100000 percent per second"; return false; }
    }
    if (!(split_hz == 0.0f || (split_hz >= 0.5f && split_hz <= 0.2f * float(hz)))) { if (why) *why = "layer split must be off (0) or 0.5 .. 0.2 x frame rate Hz"; return false; }
    return true;
}

// ── RigModel ───────────────────────────────────────────────────────
RigModel::RigModel() {
    // 500k is the only target. Set A (build 32, the 190k rule; or the lap's own run line when its log is
    // taken) is kept only as an optional comparison and is off by default; set B is the 500k target.
    lanes[0].name = "as recorded / build 32 (190k rule)"; lanes[0].enabled = 0;
    lanes[0].vmax = 500000; lanes[0].w20 = 3800; lanes[0].acc = 3800; lanes[0].w100 = 3800; lanes[0].stale_ms = 50; lanes[0].css = 0;
    lanes[0].cap_w20 = 3900; lanes[0].cap_acc = 7800; lanes[0].cap_w100 = 3900;
    lanes[1].name = "build 33 (500k sustained)";
    lanes[1].vmax = 500000; lanes[1].w20 = 10000; lanes[1].acc = 5000; lanes[1].w100 = 50000; lanes[1].stale_ms = 50; lanes[1].css = 0;
    lanes[1].cap_w20 = 10000; lanes[1].cap_acc = 10000; lanes[1].cap_w100 = 50000;
}

std::vector<ParamRef> RigModel::params() {
    std::vector<ParamRef> v;
    auto F = [&](const char* k, const char* g, const char* l, const char* u, float* p, int n, Tag t, const char* note) {
        v.push_back({k, g, l, u, 'f', n, p, t, note}); };
    auto I = [&](const char* k, const char* g, const char* l, const char* u, int32_t* p, int n, Tag t, const char* note) {
        v.push_back({k, g, l, u, 'i', n, p, t, note}); };
    const Tag C = Tag::CODE, O = Tag::OWNER, A = Tag::ASSUMED, M = Tag::MEASURED;
    F("app.sign", "2 app", "r14_open sign", "+-1", sign, 6, C, "R14LinkConfig.sign (runner: 1 x6)");
    F("app.gain", "2 app", "r14_open gain", "x", gain, 6, C, "R14LinkConfig.gain (runner passes none: 1 x6)");
    I("app.hold_ms", "2 app", "hold after", "ms", &hold_ms, 1, C, "R14LinkConfig.hold_after_ms");
    I("app.stop_ms", "2 app", "stop after", "ms", &stop_ms, 1, C, "R14LinkConfig.stop_after_ms");
    F("shape.gain", "2 app", "wizard per-axis gain", "x", shape.gain, 6, Tag::USER, "MODEL WHAT-IF ONLY (APP35: never sent; the board feed stays raw). Per-axis gain on the board: cueax.gain_milli");
    F("shape.lp_hz", "2 app", "wizard per-axis low-pass", "Hz (0 off)", shape.lp_hz, 6, Tag::USER, "MODEL WHAT-IF ONLY (APP35: never sent). It stacks on cue.in_lp_hz; the board's per-axis corner (cueax.lp_mhz) replaces it");
    I("cue.preset", "3 board cue", "MCA preset", "0 off..4 race_pro", &preset, 1, C, "MCA:preset: (runner: moderate)");
    F("cue.gain", "3 board cue", "overall gain (intensity)", "x", &cue_gain, 1, C, "COM:CUE field 1 (runner 450 milli)");
    F("cue.lim_pct", "3 board cue", "soft limit", "% of axis scale (0 none)", &lim_pct, 1, C, "COM:CUE field 2; tanh knee at 0.8 x lim; build 33b: 0 = no soft limit");
    F("cue.in_lp_hz", "3 board cue", "input low-pass (all six)", "Hz (0 off)", &in_lp_hz, 1, C, "COM:CUE field 3");
    I("cue.hz", "3 board cue", "cue rate", "Hz", &hz, 1, C, "COM:CUE field 4; must equal the frame interval");
    I("cueax.gain_milli", "3 board cue", "per-axis input gain (ESP, build 35)", "milli (1000 = x1)", cueax_gain_milli, 6, C,
      "COM:CUEAX field 2 (R14CueStage.h CueAxes); 0..2000; before the input low-pass; saved on the board (COM:CUEAX SAVE)");
    I("cueax.lp_mhz", "3 board cue", "per-axis input low-pass (ESP, build 35)", "mHz (-1 = cue.in_lp_hz, 0 off)", cueax_lp_mhz, 6, C,
      "COM:CUEAX field 3; replaces cue.in_lp_hz on that axis (one Q 0.707 stage); 500..20000; saved on the board");
    I("tilt.on", "3 board cue", "COM:TILT on", "0/1", &tilt_on, 1, C, "0 = COM:TILT OFF: the preset's own tilt stays active (not zero tilt)");
    F("tilt.k_surge", "3 board cue", "tilt k surge", "share", &tilt_k_surge, 1, C, "COM:TILT (profile TILT_MIX.md)");
    F("tilt.k_sway", "3 board cue", "tilt k sway", "share", &tilt_k_sway, 1, C, "COM:TILT");
    F("tilt.lp_hz", "3 board cue", "tilt low-pass", "Hz", &tilt_lp_hz, 1, C, "COM:TILT");
    F("tilt.rate_dps", "3 board cue", "tilt rate limit", "deg/s", &tilt_rate_dps, 1, C, "COM:TILT");
    F("tilt.max_deg", "3 board cue", "tilt max", "deg", &tilt_max_deg, 1, C, "COM:TILT");
    F("tilt.hp_hz", "3 board cue", "tilt washout", "Hz (0 held)", &tilt_hp_hz, 1, C, "COM:TILT");
    F("tilt.fs_fwd", "3 board cue", "full scale +surge", "G", &tilt_fs_fwd, 1, C, "COM:TILT");
    F("tilt.fs_back", "3 board cue", "full scale -surge", "G", &tilt_fs_back, 1, C, "COM:TILT");
    F("tilt.fs_side", "3 board cue", "full scale sway", "G", &tilt_fs_side, 1, C, "COM:TILT");
    I("pose.rate", "4 board pose", "rate cap (not in LIVE)", "pps", &pose_rate, 1, C, "COM:TUNE field 1; not applied in LIVE");
    I("pose.window", "4 board pose", "COM:TUNE window", "pulses", &pose_window, 1, C, "replaced by the run's win in LIVE (FIX32)");
    F("pose.lp_hz", "4 board pose", "pose low-pass (all six)", "Hz", &pose_lp_hz, 1, C, "COM:TUNE field 3 (runner 40 Hz)");
    F("pose.lp_q", "4 board pose", "pose low-pass Q", "", &pose_lp_q, 1, C, "COM:TUNE field 4");
    I("pose.interp", "4 board pose", "interpolate", "0/1", &pose_interp, 1, C, "COM:TUNE field 5");
    I("pose.div", "4 board pose", "pose divider", "x 500 us", &pose_div, 1, C, "COM:TUNE field 6 (runner 8 = 4 ms)");
    F("pose.slew_lin", "4 board pose", "slew linear", "mm/s (0 off)", &slew_lin, 1, C, "COM:TUNE field 7 (x, y, z together)");
    F("pose.slew_ang", "4 board pose", "slew angular", "rad/s (0 off)", &slew_ang, 1, C, "COM:TUNE field 8");
    F("pose.lead", "4 board pose", "lead", "s", &lead, 1, C, "COM:TUNE field 9");
    F("pose.lead_tau", "4 board pose", "lead tau", "s", &lead_tau, 1, C, "COM:TUNE field 10");
    I("pose.in_ms", "4 board pose", "ease in", "ms", &in_ms, 1, C, "COM:TUNE field 11");
    I("pose.out_ms", "4 board pose", "ease out", "ms", &out_ms, 1, C, "COM:TUNE field 12");
    I("pose.gap_ms", "4 board pose", "stream gap", "ms", &gap_ms, 1, C, "COM:TUNE field 13");
    F("pose.jump_lin", "4 board pose", "jump linear", "mm", &jump_lin, 1, C, "COM:TUNE field 14");
    F("pose.jump_ang", "4 board pose", "jump angular", "rad", &jump_ang, 1, C, "COM:TUNE field 15");
    // 4b. Pose governor (build 34). Help text for each: docs/motion-guide.md section 7 and the wizard's Governor page.
    I("gov.on", "4b governor", "governor on", "0/1", &gov_on, 1, Tag::USER,
      "COM:GOV on: OFF by default (board boots off; owner turns it on). Does a portion of an over-limit pose instead of clipping each arm");
    I("gov.groups", "4b governor", "give-up order (x y z roll pitch yaw)", "0 first .. 2 last", gov_groups, 6, C,
      "default 1 1 0 2 2 2: heave first, then surge+sway, rotations last. Device order: x = app sway, y = app surge");
    I("gov.use_pm", "4b governor", "budget share (use)", "per mille", &gov_use_pm, 1, C,
      "950: plans to 0.95 x 500k per evaluation; 1000 brings lane misses back (IK curvature, DESIGN T4)");
    I("gov.rise", "4b governor", "fade-back rate (rise)", "1/s", &gov_rise, 1, C, "25: a fraction comes back 0 -> 1 in 40 ms at most; 100 is quicker, 8 smoother");
    I("gov.tau_ms", "4b governor", "return time constant", "ms", &gov_tau_ms, 1, C, "30: what was given up is returned this fast, never against the request's motion");
    I("gov.per_us", "4b governor", "budget period (per)", "us (0 = div x 500)", &gov_per_us, 1, Tag::MEASURED,
      "5500: the board's measured evaluation period with the governor on (median 6.01 ms, p05 5.58; FIX34). 5000 = conservative");
    I("gov.vmax", "4b governor", "speed it plans to", "pps (0 = lanes B vmax)", &gov_vmax, 1, C, "COM:GOV vmax; 0 ties it to the LIVE run's vmax (gov REVIEW F6)");
    I("gov.edge_md", "4b governor", "travel edge margin", "milli-deg", &gov_edge_md, 1, C, "plans travel to the run window minus this (500 = 59.5 deg at limit 60)");
    I("gov.sim_div", "4b governor", "replay evaluation divider (model only)", "x 500 us (0 = pose.div)", &gov_sim_div, 1, Tag::MEASURED,
      "12 = 6 ms: the board evaluates every ~6.0 ms with the governor on (MEASURED, FIX34 s.1); the FIX34 sims used the same");
    F("geo.rd", "5 geometry", "base radius RD", "mm", &geo_rd, 1, A, "initDefaultStewartConfig; rig geometry ASSUMED default (CONFIG? not read)");
    F("geo.pd", "5 geometry", "platform radius PD", "mm", &geo_pd, 1, A, "");
    F("geo.l1", "5 geometry", "arm L1", "mm", &geo_l1, 1, A, "");
    F("geo.l2", "5 geometry", "rod L2", "mm", &geo_l2, 1, A, "");
    F("geo.h", "5 geometry", "home height", "mm", &geo_h, 1, A, "");
    F("geo.theta_r", "5 geometry", "theta_r", "deg", &geo_theta_r, 1, A, "");
    F("geo.theta_p", "5 geometry", "theta_p", "deg", &geo_theta_p, 1, A, "");
    I("geo.enc_ppr", "5 geometry", "encoder lines", "lines", &enc_ppr, 1, A, "x4 counts");
    F("geo.planetary", "5 geometry", "planetary", ":1", &planetary, 1, A, "");
    F("geo.scale_margin", "5 geometry", "axis-scale margin", "", &scale_margin, 1, C, "computeAxisScalesFromGeometry(0.90): 177 mm / 16 deg MEASURED via COM:CUE?");
    I("board.gear", "6 board", "gear (COM:GEAR)", "1|2", &gear, 1, M, "bench-g31 COM:GEAR? gear=1 confirmed=1");
    F("board.limit_deg", "6 board", "travel limit", "deg", &limit_deg, 1, M, "COM:LIMIT? 60.000");
    I("board.win", "6 board", "run pose window", "pulses (0 = limit)", &win, 1, C, "COM:STREAM LIVE win (FIX32: = limit)");
    I("board.div_max", "6 board", "divergence ceiling", "pulses (-1 default)", &div_max, 1, C, "div_default at the gear: 4000 at gear 1");
    for (int s = 0; s < 2; ++s) {
        static const char* const K[2][10] = {
            {"lanes0.vmax", "lanes0.w20", "lanes0.acc", "lanes0.w100", "lanes0.stale_ms", "lanes0.css", "lanes0.cap_w20", "lanes0.cap_acc", "lanes0.cap_w100", "lanes0.enabled"},
            {"lanes1.vmax", "lanes1.w20", "lanes1.acc", "lanes1.w100", "lanes1.stale_ms", "lanes1.css", "lanes1.cap_w20", "lanes1.cap_acc", "lanes1.cap_w100", "lanes1.enabled"}};
        const char* g = s == 0 ? "7 lanes A (comparison)" : "7 lanes B (500k target)";
        LaneSet& L = lanes[s];
        I(K[s][9], g, s == 0 ? "replay set A" : "replay set B", "0/1", &L.enabled, 1, Tag::USER,
          s == 0 ? "off by default (500k is the only target); the as-recorded / build 32 comparison" : "the 500k target (build 33 rules)");
        I(K[s][0], g, "rate vmax", "pps", &L.vmax, 1, C, "COM:STREAM LIVE vmax");
        I(K[s][1], g, "window w20", "pulses / 20 ms", &L.w20, 1, C, "3800 = 190k pps sustained");
        I(K[s][2], g, "accel acc", "|S40 - S40(-10ms)|", &L.acc, 1, C, "soft rule");
        I(K[s][3], g, "dwell w100", "pulses / 100 ms (0 off)", &L.w100, 1, C, "runner default 3800 = 27.4 deg/s over 100 ms at gear 1");
        I(K[s][4], g, "stale", "ms", &L.stale_ms, 1, C, "");
        I(K[s][5], g, "css", "0/1", &L.css, 1, C, "COM:LIVE6CFG css (owner F3 ruling open)");
        I(K[s][6], g, "ceiling w20", "pulses", &L.cap_w20, 1, C, s == 0 ? "build 32 kLiveW20Max" : "build 33 COM:LIVECFG (hard 10000)");
        I(K[s][7], g, "ceiling acc", "", &L.cap_acc, 1, C, s == 0 ? "build 32 kLiveAccMax" : "build 33 COM:LIVECFG (hard 10000)");
        I(K[s][8], g, "ceiling w100", "pulses", &L.cap_w100, 1, C, s == 0 ? "build 32 kLiveW20Max" : "build 33 COM:LIVECFG (hard 50000)");
    }
    I("drive.pn098", "8 drive", "Pn098 gear numerator", "", &pn098, 1, O, "set on the drive; must equal board.gear");
    I("drive.pn102", "8 drive", "Pn102 gear denominator", "", &pn102, 1, A, "not confirmed");
    I("drive.pn051", "8 drive", "Pn051 top speed", "rpm", &pn051, 1, O, "3000 rpm = 500k pps at gear 1: zero headroom");
    I("drive.pn109", "8 drive", "Pn109 command filter", "0 1 2", &pn109, 1, O, "2 = S-curve (owner, all six)");
    F("drive.pn110", "8 drive", "Pn110 1st-order time", "ms", &pn110, 1, C, "manual default; unused at Pn109=2");
    F("drive.pn111", "8 drive", "Pn111 S-curve Ta", "ms", &pn111, 1, O, "owner");
    F("drive.pn112", "8 drive", "Pn112 S-curve Ts", "ms", &pn112, 1, O, "owner; form (two moving averages) ASSUMED");
    I("drive.pn113", "8 drive", "Pn113 feed-forward", "%", &pn113, 1, O, "trial table, owner 'continue with those settings'");
    F("drive.pn114", "8 drive", "Pn114 FF filter", "ms", &pn114, 1, O, "");
    I("drive.pn115", "8 drive", "Pn115 position gain", "%", &pn115, 1, A, "unknown");
    I("drive.pn103", "8 drive", "Pn103 following-error alarm", "x1000 counts", &pn103, 1, A, "trial value 20; unit ASSUMED encoder counts");
    F("drive.kp", "8 drive", "position loop (model)", "1/s", &kp_assumed, 1, A, "sim-smooth RESULTS.md");
    F("ana.margin", "9 analysis", "margin", "fraction", &margin, 1, Tag::USER, "every budget must stay below 1 - margin");
    F("ana.band_lo", "9 analysis", "band edge low", "Hz", &band_lo, 1, Tag::USER, "bands <lo, lo..hi, >hi");
    F("ana.band_hi", "9 analysis", "band edge high", "Hz", &band_hi, 1, Tag::USER, "");
    F("ana.kerb", "9 analysis", "kerb/bump: heave >hi Hz rms", "%", &man_kerb, 1, A, "maneuver thresholds (ASSUMED)");
    F("ana.brake", "9 analysis", "braking: surge below -", "%", &man_brake, 1, A, "");
    F("ana.turnin", "9 analysis", "turn-in: |sway| rising faster than", "%/s", &man_turnin, 1, A, "");
    F("ana.corner", "9 analysis", "cornering: |sway| above", "%", &man_corner, 1, A, "");
    F("ana.accel", "9 analysis", "acceleration: surge above", "%", &man_accel, 1, A, "");
    I("ana.gap_frames", "9 analysis", "stream gap: index skip of at least", "frames", &gap_frames, 1, Tag::USER,
      "R5: with a repeat or a 30 ms stall; events on a gap are not blamed on an axis (1 counts every skipped frame)");
    return v;
}

Tag RigModel::tag(const std::string& key) const {
    auto it = tags.find(key);
    if (it != tags.end()) return it->second;
    for (const ParamRef& r : const_cast<RigModel*>(this)->params()) if (r.key == key) return r.def_tag;
    return Tag::CODE;
}

std::string RigModel::get(const std::string& key) {
    for (const ParamRef& r : params()) {
        if (r.key != key) continue;
        std::string s; char b[48];
        for (int i = 0; i < r.count; ++i) {
            if (r.type == 'f') snprintf(b, sizeof(b), "%s%g", i ? "," : "", double(static_cast<float*>(r.p)[i]));
            else snprintf(b, sizeof(b), "%s%ld", i ? "," : "", long(static_cast<int32_t*>(r.p)[i]));
            s += b;
        }
        return s;
    }
    return "";
}

bool RigModel::set(const std::string& assign, Tag t, std::string& err) {
    const size_t eq = assign.find('=');
    if (eq == std::string::npos) { err = "expected key=value: " + assign; return false; }
    std::string key = assign.substr(0, eq), val = assign.substr(eq + 1);
    int idx = -1;
    const size_t br = key.find('[');
    if (br != std::string::npos) { idx = atoi(key.c_str() + br + 1); key = key.substr(0, br); }
    if (key == "lanes0.name" || key == "lanes1.name") { lanes[key[5] - '0'].name = val; return true; }
    for (const ParamRef& r : params()) {
        if (r.key != key) continue;
        if (idx >= r.count || (idx >= 0 && r.count == 1)) { err = "index out of range: " + assign; return false; }
        std::vector<double> vals; std::stringstream ss(val); std::string tok;
        while (std::getline(ss, tok, ',')) {
            char* end = nullptr; const double d = strtod(tok.c_str(), &end);
            if (!end || *end || !std::isfinite(d)) { err = "bad number in " + assign; return false; }
            vals.push_back(d);
        }
        if (vals.empty()) { err = "no value: " + assign; return false; }
        for (int i = 0; i < r.count; ++i) {
            if (idx >= 0 && i != idx) continue;
            const double d = vals.size() == 1 ? vals[0] : (size_t(i) < vals.size() ? vals[size_t(i)] : vals.back());
            if (r.type == 'f') static_cast<float*>(r.p)[i] = float(d); else static_cast<int32_t*>(r.p)[i] = int32_t(llround(d));
        }
        tags[key] = t;
        return true;
    }
    err = "unknown parameter: " + key;
    return false;
}

double RigModel::ppd() const { return r14gear::pulses_per_deg(gear == 1 ? 1 : 2); }
int32_t RigModel::limit_counts() const {
    const int32_t md = r14limit::clamp(int32_t(llround(double(limit_deg) * 1000.0)));
    return r14limit::counts(md, gear == 1 ? 1 : 2);
}
int32_t RigModel::win_counts() const { return win > 0 ? std::min(win, limit_counts()) : limit_counts(); }
int32_t RigModel::div_counts() const { return div_max >= 0 ? div_max : r14gear::at(2000, gear == 1 ? 1 : 2); }
double RigModel::motor_rpm_per_pps() const {
    const double counts_per_pulse = double(pn098) / double(pn102 > 0 ? pn102 : 1);
    return counts_per_pulse * 60.0 / (double(enc_ppr) * 4.0);
}

// Governor bounds: the board's COM:GOV parser (t34 52b540a R14Commission.cpp: on 0|1, use 100..1000, rise 1..1000, tau 20..10000,
// groups six digits 0..2, edge 0..5000, vmax 2000..500000, per 0 | 4000..8000) and GovTune::valid().
bool RigModel::gov_valid(std::string* why) const {
    auto no = [&](const char* w) { if (why) *why = w; return false; };
    if (gov_on != 0 && gov_on != 1) return no("governor on: 0 or 1");
    if (gov_use_pm < 100 || gov_use_pm > 1000) return no("governor use: 100..1000 per mille");
    if (gov_rise < 1 || gov_rise > 1000) return no("governor rise: 1..1000 per second");
    if (gov_tau_ms < 20 || gov_tau_ms > 10000) return no("governor return tau: 20..10000 ms");
    for (int i = 0; i < 6; ++i) if (gov_groups[i] < 0 || gov_groups[i] > 2) return no("governor groups: each 0, 1 or 2");
    if (gov_edge_md < 0 || gov_edge_md > 5000) return no("governor edge: 0..5000 milli-degrees");
    const int32_t v = gov_vmax_eff();
    if (v < 2000 || v > 500000) return no("governor vmax: 2000..500000 pps (0 = lane set B's vmax)");
    if (!(gov_per_us == 0 || (gov_per_us >= 4000 && gov_per_us <= 8000))) return no("governor per: 0 or 4000..8000 us");
    if (gov_sim_div < 0 || gov_sim_div > 32) return no("governor replay divider: 0 (pose.div) or 1..32");
    return true;
}
std::string RigModel::gov_groups_text() const {
    std::string s; for (int i = 0; i < 6; ++i) s += char('0' + (gov_groups[i] >= 0 && gov_groups[i] <= 9 ? gov_groups[i] : 0));
    return s;
}
std::string RigModel::gov_text() const {
    // The give-up order in words, app axis names (device x = app sway, y = app surge).
    std::string order;
    for (int g = 0; g < 3; ++g) {
        std::string names;
        for (int d = 0; d < 6; ++d) if (gov_groups[d] == g) names += std::string(names.empty() ? "" : "+") + kAxisName[kDevToApp[d]];
        if (names.empty()) continue;
        order += std::string(order.empty() ? "" : " then ") + names;
    }
    const std::string per = gov_per_us ? std::to_string(gov_per_us) + " us" : std::string("nominal");
    char b[400];
    snprintf(b, sizeof(b), "%s; gives up %s; use %.3f, fade-back %d/s, return %d ms, budget period %s, vmax %ld, edge %.3f deg (groups %s)",
             gov_on ? "ON" : "off", order.c_str(), gov_use_pm / 1000.0, (int)gov_rise, (int)gov_tau_ms,
             per.c_str(), (long)gov_vmax_eff(), gov_edge_md / 1000.0, gov_groups_text().c_str());
    return b;
}

// ── Board replies and the run log ──────────────────────────────────
static bool kv(const std::string& line, const char* key, long& out) {
    std::string s;
    if (!r14wire::field(line, key, s) || s.empty()) return false;
    char* end = nullptr; const long v = strtol(s.c_str(), &end, 10);
    if (end == s.c_str()) return false;
    out = v; return true;
}
static bool kvs(const std::string& line, const char* key, std::string& out) { return r14wire::field(line, key, out) && !out.empty(); }
static std::vector<long> nums(const std::string& s) {
    std::vector<long> v; std::stringstream ss(s); std::string t;
    while (ss >> t) { char* e = nullptr; const long x = strtol(t.c_str(), &e, 10); if (e == t.c_str() || *e) break; v.push_back(x); }
    return v;
}
static int preset_of(const std::string& name) {
    static const char* const P[5] = {"off", "gentle", "moderate", "aggressive", "race_pro"};
    for (int i = 0; i < 5; ++i) if (name == P[i]) return i;
    return -1;
}

bool RigModel::apply_line(const std::string& raw, Tag t) {
    // Strip "<time> RX ", "<time> TX <hex> ", "<time> EV " prefixes.
    std::string line = raw, ev;
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
    {
        std::stringstream ss(line); std::string a, b;
        ss >> a >> b;
        const bool timed = !a.empty() && (isdigit((unsigned char)a[0]) != 0);
        if (timed && b == "RX") line = line.substr(line.find(" RX ") + 4);
        else if (timed && b == "TX") { std::string hex; ss >> hex; std::string rest; std::getline(ss, rest); line = rest.size() > 1 ? rest.substr(1) : ""; }
        else if (timed && b == "EV") { std::string rest; std::getline(ss, rest); ev = rest.size() > 1 ? rest.substr(1) : ""; line.clear(); }
    }
    if (!ev.empty()) {
        if (ev.rfind("setup ", 0) == 0) return apply_line(ev.substr(6), t);
        if (ev.rfind("open ", 0) == 0) {
            long v; bool any = false; LaneSet& L = lanes[0];
            if (kv(ev, "vmax", v)) { L.vmax = int32_t(v); tags["lanes0.vmax"] = t; any = true; }
            if (kv(ev, "w20", v)) { L.w20 = int32_t(v); tags["lanes0.w20"] = t; any = true; }
            if (kv(ev, "acc", v)) { L.acc = int32_t(v); tags["lanes0.acc"] = t; any = true; }
            if (kv(ev, "w100", v)) { L.w100 = int32_t(v); tags["lanes0.w100"] = t; any = true; }
            if (kv(ev, "stale", v)) { L.stale_ms = int32_t(v); tags["lanes0.stale_ms"] = t; any = true; }
            if (kv(ev, "hold", v)) { hold_ms = int32_t(v); tags["app.hold_ms"] = t; }
            if (kv(ev, "stop", v)) { stop_ms = int32_t(v); tags["app.stop_ms"] = t; }
            if (any) L.name = "as run (r14.log)";
            return any;
        }
        if (ev.rfind("shape ", 0) == 0) {   // REVIEW R1: the link's per-axis shaping of the run that follows
            const std::string sh = ev.substr(6);
            log_shape = sh == "identity" ? std::string() : sh;
            return false;                      // not a setting of the model: the lap's COM:RAW carries it (Lap::shaped)
        }
        if (ev.rfind("live6 ", 0) == 0) {
            long v; if (kv(ev, "div_max", v) && v > 0) { div_max = int32_t(v); tags["board.div_max"] = t; return true; }
        }
        return false;
    }
    if (line.empty()) return false;
    long v;
    std::string s;
    if (line.rfind("MCA:preset:", 0) == 0 || line.rfind("MCA:preset=", 0) == 0) {
        const int p = preset_of(line.substr(11));
        if (p >= 0) { preset = p; tags["cue.preset"] = t; return true; }
        return false;
    }
    // APP35, build 35: COM:CUEAX lines the link sent (RESET, <axis> g lp) and the board's own CUEAX: readback (the truth).
    if (line == "COM:CUEAX RESET") {
        for (int i = 0; i < 6; ++i) { cueax_gain_milli[i] = 1000; cueax_lp_mhz[i] = -1; }
        tags["cueax.gain_milli"] = tags["cueax.lp_mhz"] = t;
        return true;
    }
    if (line.rfind("COM:CUEAX ", 0) == 0) {
        int a = -1; int32_t g = 0, lp = 0;
        if (!r14::cueax::parse_set(line.c_str() + 10, a, g, lp)) return false;   // SAVE and anything else: no setting
        cueax_gain_milli[a] = g; cueax_lp_mhz[a] = lp;
        tags["cueax.gain_milli"] = tags["cueax.lp_mhz"] = t;
        return true;
    }
    if (line.rfind("CUEAX:gain_milli=", 0) == 0) {
        const r14wire::CueAxReply r = r14wire::parse_cueax(line);
        if (!r.ok) return false;
        for (int i = 0; i < 6; ++i) { cueax_gain_milli[i] = r.ax.gain_milli[i]; cueax_lp_mhz[i] = r.ax.lp_mhz[i]; }
        tags["cueax.gain_milli"] = tags["cueax.lp_mhz"] = t;
        return true;
    }
    // Build 44: COM:CUEMODE FRAME | TICK <hz> (the profile's mode line).
    if (line == "COM:CUEMODE FRAME") { cue_mode = 0; return true; }
    if (line == "COM:CUEMODE TICK 500" || line == "COM:CUEMODE TICK 250") { cue_mode = 1; tick_hz = line.back() == '0' && line[line.size() - 3] == '5' ? 500 : 250; return true; }
    if (line.rfind("COM:CUE ", 0) == 0) {
        const std::vector<long> n = nums(line.substr(8));
        if (n.size() < 3) return false;
        cue_gain = float(n[0]) / 1000.0f; lim_pct = n[1] >= 100000 ? 100.0f : float(n[1]) / 1000.0f; in_lp_hz = float(n[2]) / 1000.0f;
        if (n.size() > 3) hz = int32_t(n[3]);
        tags["cue.gain"] = tags["cue.lim_pct"] = tags["cue.in_lp_hz"] = tags["cue.hz"] = t;
        return true;
    }
    if (line.rfind("COM:TUNE ", 0) == 0) {
        const std::vector<long> n = nums(line.substr(9));
        if (n.size() < 8) return false;
        pose_rate = int32_t(n[0]); pose_window = int32_t(n[1]); pose_lp_hz = float(n[2]) * 1e-3f; pose_lp_q = float(n[3]) * 1e-3f;
        pose_interp = n[4] != 0; pose_div = int32_t(n[5]); slew_lin = float(n[6]) * 1e-3f; slew_ang = float(n[7]) * 1e-6f;
        if (n.size() > 9) { lead = float(n[8]) * 1e-6f; lead_tau = float(n[9]) * 1e-6f; }
        if (n.size() > 10) in_ms = int32_t(n[10]);
        if (n.size() > 11) out_ms = int32_t(n[11]);
        if (n.size() > 12) gap_ms = int32_t(n[12]);
        if (n.size() > 13) jump_lin = n[13] == 50000 ? 50.0f : float(n[13]) / 1000.0f;
        if (n.size() > 14) jump_ang = n[14] == 500000 ? 0.5f : float(n[14]) / 1000000.0f;
        if (n[2] == 200000) pose_lp_hz = 200.0f;
        if (n[3] == 2000) pose_lp_q = 2.0f;
        for (const char* k : {"pose.rate", "pose.window", "pose.lp_hz", "pose.lp_q", "pose.interp", "pose.div", "pose.slew_lin", "pose.slew_ang",
                              "pose.lead", "pose.lead_tau", "pose.in_ms", "pose.out_ms", "pose.gap_ms", "pose.jump_lin", "pose.jump_ang"}) tags[k] = t;
        return true;
    }
    if (line.rfind("COM:TILT ", 0) == 0) {
        if (line.substr(9).rfind("OFF", 0) == 0) { tilt_on = 0; tags["tilt.on"] = t; return true; }
        const std::vector<long> n = nums(line.substr(9));
        if (n.size() < 6) return false;
        tilt_on = 1; tilt_k_surge = float(n[0]) / 1000.0f; tilt_k_sway = float(n[1]) / 1000.0f; tilt_lp_hz = float(n[2]) / 1000.0f;
        tilt_rate_dps = float(n[3]) / 1000.0f; tilt_max_deg = float(n[4]) / 1000.0f; tilt_hp_hz = float(n[5]) / 1000.0f;
        if (n.size() >= 9) { tilt_fs_fwd = float(n[6]) / 1000.0f; tilt_fs_back = float(n[7]) / 1000.0f; tilt_fs_side = float(n[8]) / 1000.0f; }
        if (n[0] == 1000) tilt_k_surge = 1.0f;
        if (n[0] == -1000) tilt_k_surge = -1.0f;
        if (n[1] == 1000) tilt_k_sway = 1.0f;
        if (n[1] == -1000) tilt_k_sway = -1.0f;
        if (n[2] == 5000) tilt_lp_hz = 5.0f;
        for (const char* k : {"tilt.on", "tilt.k_surge", "tilt.k_sway", "tilt.lp_hz", "tilt.rate_dps", "tilt.max_deg", "tilt.hp_hz", "tilt.fs_fwd", "tilt.fs_back", "tilt.fs_side"}) tags[k] = t;
        return true;
    }
    if (line.rfind("COM:STREAM LIVE ", 0) == 0) {
        // token arm src limit vmax w20 acc w100 stale_ms max_s [axes [div_max [canary [win]]]]
        const std::vector<long> n = nums(line.substr(16));
        if (n.size() < 10) return false;
        LaneSet& L = lanes[0];
        L.vmax = int32_t(n[4]); L.w20 = int32_t(n[5]); L.acc = int32_t(n[6]); L.w100 = int32_t(n[7]); L.stale_ms = int32_t(n[8]);
        L.name = "as run (r14.log)";
        for (const char* k : {"lanes0.vmax", "lanes0.w20", "lanes0.acc", "lanes0.w100", "lanes0.stale_ms"}) tags[k] = t;
        if (n.size() > 11 && n[11] > 0) { div_max = int32_t(n[11]); tags["board.div_max"] = t; }
        if (n.size() > 13) { win = int32_t(n[13]); tags["board.win"] = t; }
        return true;
    }
    if (line.rfind("COM:GOV on ", 0) == 0) {   // build 34 (t34 52b540a): on use rise tau groups edge vmax [per]
        std::stringstream ss(line.substr(8)); std::string k, val; std::map<std::string, std::string> m;
        while (ss >> k >> val) m[k] = val;
        if (!m.count("on") || !m.count("use") || !m.count("rise") || !m.count("tau") || !m.count("groups") || !m.count("edge") || !m.count("vmax")) return false;
        const std::string gs = m["groups"]; if (gs.size() != 6) return false;
        for (char ch : gs) if (ch < '0' || ch > '2') return false;
        gov_on = atoi(m["on"].c_str()) ? 1 : 0; gov_use_pm = atoi(m["use"].c_str()); gov_rise = atoi(m["rise"].c_str()); gov_tau_ms = atoi(m["tau"].c_str());
        for (int i = 0; i < 6; ++i) gov_groups[i] = gs[size_t(i)] - '0';
        gov_edge_md = atoi(m["edge"].c_str()); gov_vmax = atoi(m["vmax"].c_str());
        gov_per_us = m.count("per") ? atoi(m["per"].c_str()) : 5500;   // per left off: the board's kGovPerDefaultUs
        for (const char* key : {"gov.on", "gov.use_pm", "gov.rise", "gov.tau_ms", "gov.groups", "gov.edge_md", "gov.vmax", "gov.per_us"}) tags[key] = t;
        return true;
    }
    if (line.rfind("COM:LIVE6CFG css ", 0) == 0) {   // board-wide: the css of whatever run follows (both sets)
        lanes[0].css = lanes[1].css = atoi(line.c_str() + 17) ? 1 : 0; tags["lanes0.css"] = tags["lanes1.css"] = t; return true;
    }
    if (line.rfind("COM:GEAR ", 0) == 0) {
        std::string r = line.substr(9); if (r.rfind("CONFIRM ", 0) == 0) r = r.substr(8);
        const int g = atoi(r.c_str()); if (g == 1 || g == 2) { gear = g; tags["board.gear"] = t; return true; }
        return false;
    }
    if (line.rfind("COM:LIMIT ", 0) == 0) { limit_deg = float(atof(line.c_str() + 10)); tags["board.limit_deg"] = t; return true; }
    // Replies.
    if (line.rfind("GEAR:", 0) == 0 && line.rfind("GEAR:REFUSED", 0) != 0) {
        if (kv(line, "gear", v) && (v == 1 || v == 2)) { gear = int32_t(v); tags["board.gear"] = t; return true; }
        return false;
    }
    if (line.rfind("LIMIT:", 0) == 0) {
        if (kv(line, "milli", v)) { limit_deg = float(v) / 1000.0f; tags["board.limit_deg"] = t; return true; }
        return false;
    }
    if (line.rfind("CUE:", 0) == 0) {
        bool any = false;
        if (kvs(line, "preset", s)) { const int p = preset_of(s); if (p >= 0) { preset = p; tags["cue.preset"] = t; any = true; } }
        if (kv(line, "gain_milli", v)) { cue_gain = float(v) / 1000.0f; tags["cue.gain"] = t; any = true; }
        if (kv(line, "lim_mpct", v)) { lim_pct = v >= 100000 ? 100.0f : float(v) / 1000.0f; tags["cue.lim_pct"] = t; any = true; }
        if (kv(line, "in_lp_mhz", v)) { in_lp_hz = float(v) / 1000.0f; tags["cue.in_lp_hz"] = t; any = true; }
        if (kv(line, "hz", v)) { hz = int32_t(v); tags["cue.hz"] = t; any = true; }
        if (kv(line, "lin_um", v)) meas_scale_lin = float(v) / 1000.0f;
        if (kv(line, "ang_urad", v)) meas_scale_ang = float(double(v) * 1e-6 * 57.29577951308232);
        return any;
    }
    if (line.rfind("TUNE:", 0) == 0) {
        bool any = false;
        if (kv(line, "rate", v)) { pose_rate = int32_t(v); any = true; }
        if (kv(line, "window", v)) { pose_window = int32_t(v); any = true; }
        if (kv(line, "lp_mhz", v)) { pose_lp_hz = float(v) * 1e-3f; any = true; }
        if (kv(line, "q_milli", v)) { pose_lp_q = float(v) * 1e-3f; any = true; }
        if (kv(line, "interp", v)) { pose_interp = v != 0; any = true; }
        if (kv(line, "div", v)) { pose_div = int32_t(v); any = true; }
        if (kv(line, "slew_um_s", v)) { slew_lin = float(v) * 1e-3f; any = true; }
        if (kv(line, "slew_urad_s", v)) { slew_ang = float(v) * 1e-6f; any = true; }
        if (kv(line, "lead_us", v)) { lead = float(v) * 1e-6f; any = true; }
        if (kv(line, "lead_tau_us", v)) { lead_tau = float(v) * 1e-6f; any = true; }
        if (kv(line, "in_ms", v)) { in_ms = int32_t(v); any = true; }
        if (kv(line, "out_ms", v)) { out_ms = int32_t(v); any = true; }
        if (kv(line, "gap_ms", v)) { gap_ms = int32_t(v); any = true; }
        if (kv(line, "jump_um", v)) { jump_lin = float(v) / 1000.0f; any = true; }
        if (kv(line, "jump_urad", v)) { jump_ang = float(v) / 1000000.0f; any = true; }
        if (any) for (const char* k : {"pose.rate", "pose.window", "pose.lp_hz", "pose.lp_q", "pose.interp", "pose.div", "pose.slew_lin", "pose.slew_ang",
                                       "pose.lead", "pose.lead_tau", "pose.in_ms", "pose.out_ms", "pose.gap_ms", "pose.jump_lin", "pose.jump_ang"}) tags[k] = t;
        return any;
    }
    if (line.rfind("TILT:", 0) == 0) {
        if (!kv(line, "on", v)) return false;
        tilt_on = v ? 1 : 0; tags["tilt.on"] = t;
        if (tilt_on) {
            if (kv(line, "k_surge_milli", v)) tilt_k_surge = float(v) / 1000.0f;
            if (kv(line, "k_sway_milli", v)) tilt_k_sway = float(v) / 1000.0f;
            if (kv(line, "lp_mhz", v)) tilt_lp_hz = float(v) / 1000.0f;
            if (kv(line, "rate_mdps", v)) tilt_rate_dps = float(v) / 1000.0f;
            if (kv(line, "max_mdeg", v)) tilt_max_deg = float(v) / 1000.0f;
            if (kv(line, "hp_mhz", v)) tilt_hp_hz = float(v) / 1000.0f;
            if (kv(line, "fs_fwd_mg", v)) tilt_fs_fwd = float(v) / 1000.0f;
            if (kv(line, "fs_back_mg", v)) tilt_fs_back = float(v) / 1000.0f;
            if (kv(line, "fs_side_mg", v)) tilt_fs_side = float(v) / 1000.0f;
            for (const char* k : {"tilt.k_surge", "tilt.k_sway", "tilt.lp_hz", "tilt.rate_dps", "tilt.max_deg", "tilt.hp_hz", "tilt.fs_fwd", "tilt.fs_back", "tilt.fs_side"}) tags[k] = t;
        }
        return true;
    }
    if (line.rfind("LIVECFG:", 0) == 0) {
        bool any = false; LaneSet& L = lanes[1];
        if (kv(line, "w20", v)) { L.cap_w20 = int32_t(v); tags["lanes1.cap_w20"] = t; any = true; }
        if (kv(line, "acc", v)) { L.cap_acc = int32_t(v); tags["lanes1.cap_acc"] = t; any = true; }
        if (kv(line, "w100", v)) { L.cap_w100 = int32_t(v); tags["lanes1.cap_w100"] = t; any = true; }
        return any;
    }
    if (line.rfind("GOV:on=", 0) == 0) {   // build 34: the COM:GOV? / COM:GOV reply (the setting in force on the board)
        long on, use, rise, tau, edge, vmax, per; std::string gs;
        if (!kv(line, "on", on) || !kv(line, "use_pm", use) || !kv(line, "rise", rise) || !kv(line, "tau_ms", tau) || !kvs(line, "groups", gs) ||
            !kv(line, "edge_md", edge) || !kv(line, "vmax", vmax) || gs.size() != 6) return false;
        for (char ch : gs) if (ch < '0' || ch > '2') return false;
        gov_on = on ? 1 : 0; gov_use_pm = int32_t(use); gov_rise = int32_t(rise); gov_tau_ms = int32_t(tau);
        for (int i = 0; i < 6; ++i) gov_groups[i] = gs[size_t(i)] - '0';
        gov_edge_md = int32_t(edge); gov_vmax = int32_t(vmax);
        if (kv(line, "per_us", per)) gov_per_us = int32_t(per);
        for (const char* key : {"gov.on", "gov.use_pm", "gov.rise", "gov.tau_ms", "gov.groups", "gov.edge_md", "gov.vmax", "gov.per_us"}) tags[key] = t;
        return true;
    }
    if (line.rfind("LIVE6CFG:", 0) == 0) {
        if (kv(line, "css", v)) { lanes[0].css = lanes[1].css = v ? 1 : 0; tags["lanes0.css"] = tags["lanes1.css"] = t; return true; }
        return false;
    }
    return false;
}

int RigModel::apply_log(const std::string& path) {
    FILE* f = fopen(path.c_str(), "r");
    if (!f) return 0;
    char buf[4096]; int n = 0;
    std::string shaped;
    log_shape.clear();
    while (fgets(buf, sizeof(buf), f)) {
        if (strstr(buf, "COM:RAW ") || strstr(buf, "COM:KEEP") || strstr(buf, "COM:STATUS")) continue;
        if (apply_line(buf, Tag::LOG)) ++n;
        if (!log_shape.empty() && shaped.empty()) shaped = log_shape;
    }
    fclose(f);
    log_shape = shaped;
    char b[512]; snprintf(b, sizeof(b), "run log %s: %d settings lines applied (the values in force for that run)", path.c_str(), n);
    notes.push_back(b);
    if (!log_shape.empty())
        notes.push_back("WARNING: this run was recorded with the link's per-axis shaping (EV shape " + log_shape +
                        "): its COM:RAW is already shaped, so the model's shaping is not applied to it again");
    return n;
}

// ── Owner-confirmed drive Pn file ──────────────────────────────────
// {"confirmed": true, "date": "2026-..", "source": "..", "drives": {"M0": {"Pn098": 1, ...}, ... "M5": {...}}}
bool RigModel::load_pn_file(const std::string& path, std::string& err) {
    std::ifstream in(path, std::ios::binary);
    if (!in) { err = "cannot read " + path; return false; }
    std::stringstream ss; ss << in.rdbuf();
    cJSON* root = cJSON_Parse(ss.str().c_str());
    if (!root) { err = "not JSON: " + path; return false; }
    struct Guard { cJSON* r; ~Guard() { cJSON_Delete(r); } } g{root};
    const cJSON* c = cJSON_GetObjectItem(root, "confirmed");
    if (!cJSON_IsTrue(c)) { err = "not owner-confirmed (\"confirmed\": true missing): refused"; return false; }
    const cJSON* drives = cJSON_GetObjectItem(root, "drives");
    if (!cJSON_IsObject(drives)) { err = "no \"drives\" object"; return false; }
    struct K { const char* pn; const char* key; bool f; void* p; };
    const K keys[] = {{"Pn098", "drive.pn098", false, &pn098}, {"Pn102", "drive.pn102", false, &pn102}, {"Pn051", "drive.pn051", false, &pn051},
                      {"Pn109", "drive.pn109", false, &pn109}, {"Pn110", "drive.pn110", true, &pn110}, {"Pn111", "drive.pn111", true, &pn111},
                      {"Pn112", "drive.pn112", true, &pn112}, {"Pn113", "drive.pn113", false, &pn113}, {"Pn114", "drive.pn114", true, &pn114},
                      {"Pn115", "drive.pn115", false, &pn115}, {"Pn103", "drive.pn103", false, &pn103}};
    // REVIEW R9: every value is read and checked first; the model changes only when the whole file is taken.
    struct Got { const K* k; double v; int drives; };
    std::vector<Got> got;
    std::string partial;
    for (const K& k : keys) {
        double val = 0; int seen = 0; bool differ = false; std::string which;
        for (int m = 0; m < 6; ++m) {
            char mk[4]; snprintf(mk, sizeof(mk), "M%d", m);
            const cJSON* d = cJSON_GetObjectItem(drives, mk);
            const cJSON* x = d ? cJSON_GetObjectItem(d, k.pn) : nullptr;
            if (!cJSON_IsNumber(x)) continue;
            if (seen && x->valuedouble != val) differ = true;
            val = x->valuedouble; ++seen; which += mk;
        }
        if (!seen) continue;
        if (differ) { err = std::string(k.pn) + " differs between drives: the model has one drive model, refused (nothing taken)"; return false; }
        got.push_back({&k, val, seen});
        if (seen < 6) partial += std::string(partial.empty() ? "" : ", ") + k.pn + " (" + which + " only)";
    }
    if (got.empty()) { err = "no drive Pn values under \"drives\" M0-M5: refused"; return false; }
    for (const Got& g : got) {
        if (g.k->f) *static_cast<float*>(g.k->p) = float(g.v); else *static_cast<int32_t*>(g.k->p) = int32_t(llround(g.v));
        tags[g.k->key] = Tag::PNFILE;
    }
    const cJSON* d = cJSON_GetObjectItem(root, "date");
    const cJSON* s = cJSON_GetObjectItem(root, "source");
    pn_file = path; pn_file_date = cJSON_IsString(d) ? d->valuestring : "(no date)"; pn_file_source = cJSON_IsString(s) ? s->valuestring : "(no source)";
    pn_file_warn = partial.empty() ? std::string() : "listed for fewer than the six drives, applied to all six: " + partial;
    char b[600]; snprintf(b, sizeof(b), "drive Pn file %s (%s, %s): %zu values", path.c_str(), pn_file_date.c_str(), pn_file_source.c_str(), got.size());
    notes.push_back(b);
    if (!pn_file_warn.empty()) notes.push_back("WARNING: Pn file " + pn_file_warn);
    if (pn098 != gear) notes.push_back("WARNING: Pn098 in the Pn file differs from the board gear");
    return true;
}

// ── JSON ───────────────────────────────────────────────────────────
std::string RigModel::to_json() const {
    RigModel& self = const_cast<RigModel&>(*this);
    cJSON* root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "version", 1);
    cJSON* ps = cJSON_AddObjectToObject(root, "params");
    cJSON* ts = cJSON_AddObjectToObject(root, "tags");
    for (const ParamRef& r : self.params()) {
        if (r.count == 1) cJSON_AddNumberToObject(ps, r.key.c_str(), r.type == 'f' ? double(*static_cast<float*>(r.p)) : double(*static_cast<int32_t*>(r.p)));
        else {
            cJSON* a = cJSON_AddArrayToObject(ps, r.key.c_str());
            for (int i = 0; i < r.count; ++i)
                cJSON_AddItemToArray(a, cJSON_CreateNumber(r.type == 'f' ? double(static_cast<float*>(r.p)[i]) : double(static_cast<int32_t*>(r.p)[i])));
        }
        cJSON_AddStringToObject(ts, r.key.c_str(), tag_name(tag(r.key)));
    }
    cJSON_AddStringToObject(root, "lanes0.name", lanes[0].name.c_str());
    cJSON_AddStringToObject(root, "lanes1.name", lanes[1].name.c_str());
    if (!pn_file.empty()) { cJSON_AddStringToObject(root, "pn_file", pn_file.c_str()); cJSON_AddStringToObject(root, "pn_file_date", pn_file_date.c_str()); }
    char* txt = cJSON_Print(root);
    std::string out = txt ? txt : "{}";
    cJSON_free(txt); cJSON_Delete(root);
    return out;
}

bool RigModel::from_json(const std::string& text, std::string& err) {
    cJSON* root = cJSON_Parse(text.c_str());
    if (!root) { err = "not JSON"; return false; }
    struct Guard { cJSON* r; ~Guard() { cJSON_Delete(r); } } g{root};
    const cJSON* rig = cJSON_GetObjectItem(root, "tune_rig");
    if (!rig) rig = root;
    const cJSON* ps = cJSON_GetObjectItem(rig, "params");
    const cJSON* ts = cJSON_GetObjectItem(rig, "tags");
    if (!ps) { err = "no params"; return false; }
    for (const ParamRef& r : params()) {
        const cJSON* x = cJSON_GetObjectItem(ps, r.key.c_str());
        if (!x) continue;
        for (int i = 0; i < r.count; ++i) {
            const cJSON* e = r.count == 1 ? x : cJSON_GetArrayItem(x, i);
            if (!cJSON_IsNumber(e)) continue;
            if (r.type == 'f') static_cast<float*>(r.p)[i] = float(e->valuedouble); else static_cast<int32_t*>(r.p)[i] = int32_t(llround(e->valuedouble));
        }
        Tag t = Tag::APP;
        const cJSON* tg = ts ? cJSON_GetObjectItem(ts, r.key.c_str()) : nullptr;
        if (cJSON_IsString(tg)) tag_parse(tg->valuestring, t);
        tags[r.key] = t;
    }
    const cJSON* n0 = cJSON_GetObjectItem(rig, "lanes0.name");
    const cJSON* n1 = cJSON_GetObjectItem(rig, "lanes1.name");
    if (cJSON_IsString(n0)) lanes[0].name = n0->valuestring;
    if (cJSON_IsString(n1)) lanes[1].name = n1->valuestring;
    return true;
}

bool RigModel::save_file(const std::string& path, std::string& err) const {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { err = "cannot write " + path; return false; }
    const std::string s = to_json();
    fwrite(s.data(), 1, s.size(), f); fclose(f);
    return true;
}
bool RigModel::load_file(const std::string& path, std::string& err) {
    std::ifstream in(path, std::ios::binary);
    if (!in) { err = "cannot read " + path; return false; }
    std::stringstream ss; ss << in.rdbuf();
    if (!from_json(ss.str(), err)) return false;
    notes.push_back("rig file " + path);
    return true;
}

// ── Laps ───────────────────────────────────────────────────────────
// REVIEW R8: one arm's COM:RAW lines (want_arm < 0: the first arm id in the file). Every arm id seen goes in lap.arms.
// REVIEW R1: an "EV shape <text>" line before that arm's first COM:RAW says the run's values are already shaped.
static bool load_raw(const std::string& path, Lap& lap, long from, long to, long want_arm) {
    FILE* f = fopen(path.c_str(), "r"); if (!f) return false;
    char line[4096]; double t0 = -1; long idx = -1; bool capture = false;
    long arm = want_arm; std::string pending_shape; bool shape_taken = false;
    while (fgets(line, sizeof(line), f)) {
        if (strstr(line, " EV capture ") && strstr(line, "app_applied=0")) capture = true;
        if (const char* e = strstr(line, " EV shape ")) {
            std::string t = e + 10;
            while (!t.empty() && (t.back() == '\n' || t.back() == '\r')) t.pop_back();
            pending_shape = t == "identity" ? std::string() : t;
            continue;
        }
        if (!strstr(line, " TX ")) continue;
        const char* r = strstr(line, "COM:RAW "); if (!r) continue;
        const double ts = atof(line); long tok, id, iv, n; long s[6];
        if (sscanf(r + 8, "%ld %ld %ld %ld %ld %ld %ld %ld %ld %ld", &tok, &id, &iv, &n, &s[0], &s[1], &s[2], &s[3], &s[4], &s[5]) != 10) continue;
        if (std::find(lap.arms.begin(), lap.arms.end(), uint32_t(id)) == lap.arms.end()) lap.arms.push_back(uint32_t(id));
        if (arm < 0) arm = id;
        if (id != arm) continue;
        if (!shape_taken) { lap.shaped = pending_shape; shape_taken = true; }
        ++idx; if (idx < from || (to >= 0 && idx > to)) continue;
        if (t0 < 0) t0 = ts;
        Frame fr; fr.n = uint32_t(n); fr.t_us = int64_t(llround((ts - t0) * 1e6));
        for (int i = 0; i < 6; ++i) fr.pct[i] = float(s[i]) * 1e-3f;
        lap.fr.push_back(fr);
    }
    fclose(f);
    lap.kind = capture ? "capture" : "raw"; lap.app_applied = !capture;
    lap.arm = arm < 0 ? 0 : uint32_t(arm);
    return true;
}
bool load_lap(const std::string& path, const RigModel& rig, Lap& lap, std::string& err, long from, long to, long arm) {
    lap = Lap(); lap.path = path;
    const size_t sl = path.find_last_of("/\\");
    lap.name = sl == std::string::npos ? path : path.substr(sl + 1);
    if (lap.name == "r14.log" && sl != std::string::npos) {
        const size_t s2 = path.find_last_of("/\\", sl - 1);
        lap.name = path.substr(s2 == std::string::npos ? 0 : s2 + 1, sl - (s2 == std::string::npos ? 0 : s2 + 1));
    }
    (void)rig;
    if (!load_raw(path, lap, from, to, arm)) { err = "cannot read " + path; return false; }
    if (lap.fr.size() < 10) {
        err = "no frames in " + path;
        if (arm >= 0) err += " for arm " + std::to_string(arm);
        return false;
    }
    if (lap.arms.size() > 1) {
        char b[64]; snprintf(b, sizeof(b), " [arm %u of %zu in the log]", lap.arm, lap.arms.size());
        lap.name += b;
    }
    return true;
}

// -- Lap settings (REVIEW R2) -----------------------------------------
const char* lap_settings_name(LapSettings m) { return m == LapSettings::RECORDED ? "as recorded" : "model"; }
bool lap_settings_parse(const std::string& s, LapSettings& m) {
    if (s == "model") { m = LapSettings::MODEL; return true; }
    if (s == "recorded" || s == "as-recorded" || s == "as recorded") { m = LapSettings::RECORDED; return true; }
    return false;
}
RigModel rig_for_lap(const RigModel& base, const Lap& lap, LapSettings m) {
    RigModel r = base;
    if (m == LapSettings::MODEL) { r.settings_src = "model (today's rig; the lap's own settings not taken)"; return r; }
    const int n = r.apply_log(lap.path);
    // Values set by hand (USER) stay: the log replaces defaults, app settings and earlier log values only.
    RigModel& b = const_cast<RigModel&>(base);
    std::vector<ParamRef> pb = b.params(), pr = r.params();
    int kept = 0;
    for (size_t i = 0; i < pb.size() && i < pr.size(); ++i) {
        auto it = base.tags.find(pb[i].key);
        if (it == base.tags.end() || it->second != Tag::USER) continue;
        const size_t sz = (pb[i].type == 'f' ? sizeof(float) : sizeof(int32_t)) * size_t(pb[i].count);
        if (memcmp(pr[i].p, pb[i].p, sz) != 0) ++kept;
        memcpy(pr[i].p, pb[i].p, sz);
        r.tags[pb[i].key] = Tag::USER;
    }
    char t[400];
    snprintf(t, sizeof(t), "as recorded: %d settings lines from %s's r14.log%s", n, lap.name.c_str(),
             kept ? (", " + std::to_string(kept) + " hand-set (USER) values kept").c_str() : "");
    r.settings_src = t;
    return r;
}

// ── AxisShaper ─────────────────────────────────────────────────────
void AxisShaper::start(const AxisShape& s, int hz) {
    m_s = s; m_have = false; m_last = 0; m_on = true;
    for (int i = 0; i < 6; ++i) {
        memset(&m_f[i], 0, sizeof(m_f[i]));
        if (s.lp_hz[i] > 0) biquadSetLowpass(&m_f[i], s.lp_hz[i], float(hz), 0.707f);
        biquadReset(&m_f[i]);
        memset(&m_split[i], 0, sizeof(m_split[i]));
        if (s.split_hz > 0 && s.detail[i] != 1.0f) biquadSetLowpass(&m_split[i], s.split_hz, float(hz), 0.707f);
        biquadReset(&m_split[i]);
        m_prev[i] = 0; m_out[i] = 0; m_lim[i] = 0;
    }
    m_dt = 1.0f / float(hz > 0 ? hz : 100); m_lim_have = false;
}
// One step of motion i: the two layers (slow + detail[i] of the rest), then the smoothing low-pass, then the rate limit.
float AxisShaper::one(int i, float x) {
    if (m_s.split_hz > 0 && m_s.detail[i] != 1.0f) { const float lo = biquadProcess(&m_split[i], x); x = lo + m_s.detail[i] * (x - lo); }
    float y = m_s.lp_hz[i] > 0 ? biquadProcess(&m_f[i], x) : x;
    if (m_s.rate_max[i] > 0) {
        if (m_lim_have) { const float d = m_s.rate_max[i] * m_dt; if (y > m_lim[i] + d) y = m_lim[i] + d; else if (y < m_lim[i] - d) y = m_lim[i] - d; }
        m_lim[i] = y;
    }
    return y;
}
void AxisShaper::prime(const float x[6]) {
    for (int i = 0; i < 6; ++i) {
        if (m_s.lp_hz[i] > 0) { BiquadFilter& f = m_f[i]; f.z1 = x[i] - f.b0 * x[i]; f.z2 = f.b2 * x[i] - f.a2 * x[i]; }   // R14CueStage settle(): steady at the input
        if (m_s.split_hz > 0 && m_s.detail[i] != 1.0f) { BiquadFilter& f = m_split[i]; f.z1 = x[i] - f.b0 * x[i]; f.z2 = f.b2 * x[i] - f.a2 * x[i]; }
        m_lim[i] = x[i];
    }
    m_lim_have = true;
}
void AxisShaper::feed(uint32_t n, const float in[6], float out[6]) {
    if (!m_on) { for (int i = 0; i < 6; ++i) out[i] = in[i]; return; }
    float y[6];
    if (m_have && n <= m_last) {   // an index that does not advance: no filter step (as the cue stage's DUP)
        for (int i = 0; i < 6; ++i) out[i] = m_out[i];
        return;
    }
    const uint32_t k = n - m_last;
    if (!m_have || k > 10u) {
        prime(in);
        for (int i = 0; i < 6; ++i) y[i] = one(i, in[i]);
    } else {
        for (uint32_t j = 1; j <= k; ++j)
            for (int i = 0; i < 6; ++i) {
                const float x = j == k ? in[i] : m_prev[i] + (in[i] - m_prev[i]) * (float(j) / float(k));
                y[i] = one(i, x);
            }
    }
    for (int i = 0; i < 6; ++i) { m_prev[i] = in[i]; out[i] = m_out[i] = y[i] * m_s.gain[i]; }
    m_last = n;
    m_have = true;
}

// ── Live capture ───────────────────────────────────────────────────
// APP_PERFORMANCE_PLAN stage 1: capture_push runs on the 1 kHz stream thread. The samples are kept in fixed chunks (never one
// growing vector, whose reallocation copied the whole capture under the lock); a new chunk is allocated outside the lock.
namespace {
enum : size_t { kCapChunk = 16384, kCapMax = 2000000 };   // ~1 MB chunks; at most ~5.5 h at 100 Hz (as before)
struct CapStore {
    std::vector<std::unique_ptr<CaptureSample[]>> chunks;
    size_t n = 0;
    void clear() { chunks.clear(); chunks.reserve(kCapMax / kCapChunk + 2); n = 0; }
};
}  // namespace
static std::atomic<bool> g_cap_on{false};
static std::mutex g_cap_lock;
static CapStore g_cap;
void capture_push(const CaptureSample& s) {
    if (!g_cap_on.load(std::memory_order_relaxed)) return;
    std::unique_ptr<CaptureSample[]> fresh;
    for (;;) {
        {
            std::lock_guard<std::mutex> g(g_cap_lock);
            if (g_cap.n >= kCapMax) return;
            if (g_cap.n >= g_cap.chunks.size() * kCapChunk && fresh) g_cap.chunks.push_back(std::move(fresh));   // capacity reserved
            if (g_cap.n < g_cap.chunks.size() * kCapChunk) { g_cap.chunks[g_cap.n / kCapChunk][g_cap.n % kCapChunk] = s; ++g_cap.n; return; }
        }
        fresh.reset(new CaptureSample[kCapChunk]);   // outside the lock
    }
}
void capture_start() {
    std::unique_ptr<CaptureSample[]> first(new CaptureSample[kCapChunk]);
    std::lock_guard<std::mutex> g(g_cap_lock); g_cap.clear(); g_cap.chunks.push_back(std::move(first)); g_cap_on.store(true);
}
void capture_stop() { g_cap_on.store(false); }
bool capture_active() { return g_cap_on.load(); }
size_t capture_count() { std::lock_guard<std::mutex> g(g_cap_lock); return g_cap.n; }
bool capture_save(const std::string& path, std::string& err) {
    CapStore st;
    { std::lock_guard<std::mutex> g(g_cap_lock); std::swap(st, g_cap); }
    std::vector<CaptureSample> v;
    v.reserve(st.n);
    for (size_t i = 0; i < st.n; ++i) v.push_back(st.chunks[i / kCapChunk][i % kCapChunk]);
    if (v.size() < 10) { err = "nothing captured"; return false; }
    FILE* f = fopen(path.c_str(), "w");
    if (!f) { err = "cannot write " + path; std::lock_guard<std::mutex> g(g_cap_lock); if (g_cap.n == 0) std::swap(st, g_cap); return false; }
    const time_t now = time(nullptr);
    fprintf(f, "%.6f EV capture app_applied=0 samples=%zu unix=%lld (tuning wizard: plugin output before the app's sign/gain)\n",
            v.front().t_host_s, v.size(), (long long)now);
    r14wire::FrameIndex idx; uint64_t last_seq = 0;
    const float one[6] = {1, 1, 1, 1, 1, 1};
    for (const CaptureSample& s : v) {
        if (last_seq && s.seq <= last_seq) continue;
        last_seq = s.seq;
        const uint32_t n = idx.next(s.has_src && !s.resync ? true : s.has_src, s.src_us);
        if (!n) continue;
        int32_t q[6]; r14wire::normalize(s.pct, one, one, q);
        fprintf(f, "%.6f TX 00 %s\n", s.t_host_s, r14wire::raw_line(0, 0, n, q).c_str());
    }
    fclose(f);
    return true;
}

}  // namespace tune
