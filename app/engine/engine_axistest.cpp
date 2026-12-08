// The motion test (engine_axistest.h, docs/AXIS_TEST.md): the plan, and the engine's run thread that feeds it to the board.
#include "engine_axistest.h"
#include "engine_core.h"
#include "engine_reasons.h"
#include "motion_tick.h"    // TickClock: the frames' 10 ms grid
#include "ui2_return_cue.h"   // ui2::rig_scales: the cue's full scale per axis, as the board computes it
#include "InverseKinematics.h"
#include "R14CueStage.h"      // CueTune::kLinMax / kAngMax: the board's pose bounds
#include "tune_rig.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace eng {
namespace axt {

const char* const kAxisKey[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
const char* const kStepKeys[7] = {"heave_slow", "heave_fast", "roll", "pitch", "yaw", "surge", "sway"};

namespace {
constexpr double kPi = 3.14159265358979323846;
struct Geo { StewartConfig g; float home[6]; double ppd; float scale[6]; };
// The board's geometry at its gear (as tune_chain.cpp builds it for the simulated board: tune::RigModel's commissioning values).
const Geo& geo(int gear) {
    static Geo G[2]; static bool have[2] = {false, false};
    const int k = gear == 2 ? 1 : 0;
    if (!have[k]) {
        const tune::RigModel rig;
        Geo& x = G[k];
        initDefaultStewartConfig(&x.g);
        x.g.RD = rig.geo_rd; x.g.PD = rig.geo_pd; x.g.ServoArmLengthL1 = rig.geo_l1; x.g.ConnectingArmLengthL2 = rig.geo_l2;
        x.g.platformHeight = rig.geo_h; x.g.theta_r = rig.geo_theta_r; x.g.theta_p = rig.geo_theta_p;
        x.g.encoder_ppr = rig.enc_ppr; x.g.planetary_ratio = rig.planetary; x.g.virtual_gear = float(k + 1);
        computeStepsPerDegree(&x.g);
        const float z[6] = {0, 0, 0, 0, 0, 0}; calculateAllServoAngles(z, &x.g, x.home);
        x.ppd = x.g.steps_per_degree;
        ui2::rig_scales(x.scale);
        have[k] = true;
    }
    return G[k];
}
// The arm counts for app-order percent values, the way the board makes them (R14CueStage.h step(): surge <-> sway, percent of the
// axis scale, degrees to radians; the pose bounds; tune_chain.cpp ik_cb2: (angle - home) x steps per degree).
bool counts_geo(const Geo& G, const double pct[6], double counts[6]) {
    float o[6]; for (int i = 0; i < 6; ++i) o[i] = float(pct[i]);
    std::swap(o[0], o[1]);   // app order -> device order
    float pose[6];
    for (int i = 0; i < 6; ++i) {
        pose[i] = o[i] * 0.01f * G.scale[i];
        if (i >= 3) pose[i] *= float(kPi / 180.0);
        const float lim = i < 3 ? r14::CueTune::kLinMax : r14::CueTune::kAngMax;
        if (pose[i] > lim || pose[i] < -lim) return false;
    }
    float a[6]; calculateAllServoAngles(pose, &G.g, a);
    for (int i = 0; i < 6; ++i) {
        if (!(a[i] > IK_SERVO_MIN_RAD && a[i] < IK_SERVO_MAX_RAD)) return false;
        counts[i] = double(a[i] - G.home[i]) * (180.0 / kPi) * double(G.g.steps_per_degree);
    }
    return true;
}
double max_abs(const double c[6]) { double m = 0; for (int i = 0; i < 6; ++i) m = std::max(m, std::fabs(c[i])); return m; }
// The largest percent (0..100) of one axis in one direction whose arms all stay within usable counts.
Reach reach(const Geo& G, int axis, int sign, double usable) {
    auto ok = [&](double p, double* used) {
        double v[6] = {0, 0, 0, 0, 0, 0}, c[6]; v[axis] = sign * p;
        if (!counts_geo(G, v, c)) return false;
        const double m = max_abs(c); if (used) *used = m;
        return m <= usable;
    };
    Reach r;
    double lo = 0, hi = 100, used = 0;
    if (ok(100, &used)) { lo = 100; r.cue_full = true; }
    else for (int it = 0; it < 50; ++it) { const double mid = 0.5 * (lo + hi); if (ok(mid, nullptr)) lo = mid; else hi = mid; }
    lo = std::floor(lo * 100.0) / 100.0;   // the link sends milli-percent: two decimals keep it inside
    r.pct = lo;
    ok(lo, &used);
    const int dev = axis == 0 ? 1 : axis == 1 ? 0 : axis;
    r.value = lo * 0.01 * G.scale[dev];
    r.arm_deg = used / G.ppd;
    return r;
}
// A move from a to b (app percent) on the raised cosine s = (1 - cos(pi u)) / 2, u = t / T: the arm speed is |dtheta/ds| x ds/dt with
// ds/dt = (pi / T) sqrt(s (1 - s)). M = the largest |dtheta/ds| sqrt(s (1 - s)) over the arms (degrees): the peak arm speed is pi M / T.
double speed_factor(const Geo& G, const float a[6], const float b[6]) {
    const int N = 400; double prev[6] = {}, m = 0;
    for (int k = 0; k <= N; ++k) {
        const double s = double(k) / N; double v[6], c[6];
        for (int i = 0; i < 6; ++i) v[i] = a[i] + (b[i] - a[i]) * s;
        if (!counts_geo(G, v, c)) return -1;
        if (k > 0) {
            const double sm = (double(k) - 0.5) / N, w = std::sqrt(sm * (1.0 - sm));
            for (int i = 0; i < 6; ++i) m = std::max(m, std::fabs(c[i] - prev[i]) * N / G.ppd * w);
        }
        std::memcpy(prev, c, sizeof(prev));
    }
    return m;
}
struct Dir { int sign; const char* words; };
struct StepDef { const char* key; const char* title; int axis; bool fast; Dir first, second; const char* name; };
// The owner's order: heave slow, heave fast, then roll, pitch, yaw, surge, sway. Signs: the plugins' contract (ui2_app.cpp kSign):
// heave + up, roll + right side down, pitch + nose up, yaw + nose turns left, surge + forward, sway + to the right.
const StepDef kSteps[7] = {
    {"heave_slow", "Heave: up and down, slow", 2, false, {+1, "up"}, {-1, "down"}, "Heave"},
    {"heave_fast", "Heave: up and down, fast", 2, true, {+1, "up"}, {-1, "down"}, "Heave"},
    {"roll", "Roll: tilt left and right", 3, false, {-1, "tilt left"}, {+1, "tilt right"}, "Roll"},
    {"pitch", "Pitch: tilt forward and back", 4, false, {-1, "tilt forward"}, {+1, "tilt back"}, "Pitch"},
    {"yaw", "Yaw: turn left and right", 5, false, {+1, "turn left"}, {-1, "turn right"}, "Yaw"},
    {"surge", "Surge: forward and back", 0, false, {+1, "forward"}, {-1, "back"}, "Surge"},
    {"sway", "Sway: left and right", 1, false, {-1, "left"}, {+1, "right"}, "Sway"},
};
}  // namespace

bool counts_of(int gear, const double pct[6], double counts[6]) { return counts_geo(geo(gear), pct, counts); }

void pose_to_app(const float dev[6], double app[6]) {
    double d[6]; for (int i = 0; i < 6; ++i) d[i] = i < 3 ? double(dev[i]) : double(dev[i]) * 180.0 / kPi;
    app[0] = d[1]; app[1] = d[0]; for (int i = 2; i < 6; ++i) app[i] = d[i];
}

Plan make_plan(const Want& w, const Limits& l) {
    Plan p; p.lim = l; p.want = w;
    const Geo& G = geo(l.gear);
    p.ppd = G.ppd;
    for (int i = 0; i < 6; ++i) p.scale[i] = G.scale[i == 0 ? 1 : i == 1 ? 0 : i];
    if (l.window_counts <= 0) { p.why = "The rig controller's travel limit has not been read yet."; return p; }
    if (!(l.cap_dps > 0)) { p.why = "The speed cap in force is not known."; return p; }
    if (w.amplitude_pct < 1 || w.amplitude_pct > 100) { p.why = "The amplitude must be 1..100 %."; return p; }
    p.usable_counts = std::min(double(l.window_counts) * kEdgeShare, double(l.window_counts) - kEdgeDeg * G.ppd);
    if (p.usable_counts < 0.5 * G.ppd) { p.why = "The arm travel allowed is too small for a motion test (under 1 degree)."; return p; }
    for (int a = 0; a < 6; ++a) { p.pos[a] = reach(G, a, +1, p.usable_counts); p.neg[a] = reach(G, a, -1, p.usable_counts); }
    p.slow_dps = std::min(w.slow_dps, kCapShare * l.cap_dps);
    p.fast_dps = std::min(w.fast_dps, kCapShare * l.cap_dps);
    if (!(p.slow_dps > 0) || !(p.fast_dps > 0)) { p.why = "The speeds must be above 0."; return p; }
    auto picked = [&](const char* axis_name) {
        if (w.axes.empty()) return true;
        for (const auto& s : w.axes) if (s == axis_name) return true;
        return false;
    };
    double t = l.in_ms / 1000.0 + kLeadS;
    p.lead_s = t;
    const float zero[6] = {0, 0, 0, 0, 0, 0};
    for (int k = 0; k < 7; ++k) {
        const StepDef& d = kSteps[k];
        if (!picked(kAxisKey[d.axis])) continue;
        Step st; st.key = d.key; st.title = d.title; st.axis = d.axis; st.fast = d.fast; st.t0 = t;
        const int si = int(p.steps.size());
        const double v = d.fast ? p.fast_dps : p.slow_dps;
        for (const Dir* dir : {&d.first, &d.second}) {
            const Reach& r = dir->sign > 0 ? p.pos[d.axis] : p.neg[d.axis];
            float ext[6] = {0, 0, 0, 0, 0, 0}; ext[d.axis] = float(dir->sign * r.pct * w.amplitude_pct / 100.0);
            auto add = [&](const float* from, const float* to, const std::string& words, bool move, double hold) {
                Seg s; s.t0 = t; s.step = si; s.words = words; s.move = move;
                std::memcpy(s.from, from, sizeof(s.from)); std::memcpy(s.to, to, sizeof(s.to));
                if (move) {
                    const double m = speed_factor(G, from, to);
                    s.dur = std::max(kMinMoveS, m > 0 ? kPi * m / v : kMinMoveS);
                    s.peak_dps = m > 0 ? kPi * m / s.dur : 0;
                } else s.dur = hold;
                p.segs.push_back(s); t += s.dur;
            };
            const std::string nm = std::string(d.name) + ": " + dir->words;
            add(zero, ext, nm, true, 0);
            add(ext, ext, nm + " (holding)", false, kHoldOutS);
            add(ext, zero, std::string(d.name) + ": back to the middle", true, 0);
            add(zero, zero, std::string(d.name) + ": in the middle", false, kHoldHomeS);
        }
        st.t1 = t;
        p.steps.push_back(st);
    }
    if (p.steps.empty()) { p.why = "No axis chosen."; return p; }
    p.total_s = t + kTailS;
    p.ok = true;
    return p;
}

void eval(const Plan& p, double t, float out[6], int& seg, int& step) {
    for (int i = 0; i < 6; ++i) out[i] = 0;
    seg = -1; step = -1;
    if (p.segs.empty() || t < p.segs.front().t0) return;
    // the segment holding t (the program is short: a scan from the last one found would do; a plain search is clearer)
    size_t lo = 0, hi = p.segs.size();
    while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; if (p.segs[mid].t0 <= t) lo = mid; else hi = mid; }
    const Seg& s = p.segs[lo];
    if (t > s.t0 + s.dur) { if (lo + 1 >= p.segs.size()) return; }   // after the last segment: the middle
    const double u = s.dur > 0 ? std::min(1.0, std::max(0.0, (t - s.t0) / s.dur)) : 1.0;
    const double k = s.move ? 0.5 * (1.0 - std::cos(kPi * u)) : 1.0;
    for (int i = 0; i < 6; ++i) out[i] = float(s.from[i] + (s.to[i] - s.from[i]) * k);
    seg = int(lo); step = s.step;
}

cJSON* plan_json(const Plan& p) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", p.ok);
    cJSON_AddStringToObject(o, "why", p.why.c_str());
    auto r1 = [](double v) { return std::round(v * 10.0) / 10.0; };
    auto r2 = [](double v) { return std::round(v * 100.0) / 100.0; };
    cJSON_AddNumberToObject(o, "amplitude_pct", p.want.amplitude_pct);
    cJSON_AddNumberToObject(o, "slow_set_dps", p.want.slow_dps); cJSON_AddNumberToObject(o, "fast_set_dps", p.want.fast_dps);
    cJSON_AddNumberToObject(o, "slow_dps", r1(p.slow_dps)); cJSON_AddNumberToObject(o, "fast_dps", r1(p.fast_dps));
    cJSON_AddNumberToObject(o, "speed_cap_dps", r1(p.lim.cap_dps));
    cJSON_AddNumberToObject(o, "speed_limit_dps", r1(kCapShare * p.lim.cap_dps));
    cJSON_AddNumberToObject(o, "travel_deg", p.ppd > 0 ? r2(double(p.lim.window_counts) / p.ppd) : 0.0);
    cJSON_AddNumberToObject(o, "usable_deg", p.ppd > 0 ? r2(p.usable_counts / p.ppd) : 0.0);
    cJSON_AddNumberToObject(o, "gear", p.lim.gear);
    cJSON_AddNumberToObject(o, "total_s", r1(p.total_s)); cJSON_AddNumberToObject(o, "lead_s", r1(p.lead_s));
    cJSON* ax = cJSON_AddObjectToObject(o, "axes");
    for (int a = 0; a < 6; ++a) {
        cJSON* x = cJSON_AddObjectToObject(ax, kAxisKey[a]);
        cJSON_AddStringToObject(x, "unit", a < 3 ? "mm" : "deg");
        cJSON_AddNumberToObject(x, "scale", p.scale[a]);
        for (int d = 0; d < 2; ++d) {
            const Reach& r = d == 0 ? p.pos[a] : p.neg[a];
            cJSON* y = cJSON_AddObjectToObject(x, d == 0 ? "pos" : "neg");
            cJSON_AddNumberToObject(y, "pct", r2(r.pct));
            cJSON_AddNumberToObject(y, "value", r2(r.value));
            cJSON_AddNumberToObject(y, "test_value", r2(r.value * p.want.amplitude_pct / 100.0));
            cJSON_AddNumberToObject(y, "arm_deg", r2(r.arm_deg));
            cJSON_AddBoolToObject(y, "cue_full", r.cue_full);
        }
    }
    cJSON* st = cJSON_AddArrayToObject(o, "steps");
    for (const Step& s : p.steps) {
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "key", s.key.c_str()); cJSON_AddStringToObject(x, "title", s.title.c_str());
        cJSON_AddStringToObject(x, "axis", kAxisKey[s.axis]); cJSON_AddBoolToObject(x, "fast", s.fast);
        cJSON_AddNumberToObject(x, "t0", r2(s.t0)); cJSON_AddNumberToObject(x, "t1", r2(s.t1));
        double pk = 0; for (const Seg& g : p.segs) if (&p.steps[size_t(g.step)] == &s) pk = std::max(pk, g.peak_dps);
        cJSON_AddNumberToObject(x, "peak_arm_dps", r1(pk));
        cJSON_AddItemToArray(st, x);
    }
    cJSON_AddNumberToObject(o, "moves", double(std::count_if(p.segs.begin(), p.segs.end(), [](const Seg& s) { return s.move; })));
    return o;
}

}  // namespace axt
}  // namespace eng

// ── the engine side ─────────────────────────────────────────────────
namespace eng {

namespace {
std::string pfree_axt(cJSON* o) { char* t = cJSON_PrintUnformatted(o); std::string s = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(o); return s; }
Reply ok_axt(cJSON* o) { Reply r; r.ok = true; r.result = o ? pfree_axt(o) : "{}"; return r; }
Reply err_axt(const char* code, const std::string& m) { Reply r; r.ok = false; r.code = code; r.error = m; return r; }
void name_thread(const wchar_t* n) {
    typedef HRESULT(WINAPI * SetDesc)(HANDLE, PCWSTR);
    static SetDesc f = (SetDesc)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription");
    if (f) f(GetCurrentThread(), n);
}
}  // namespace

axt::Want EngineCore::axisTestWant() const {
    axt::Want w; const Settings& st = m_opt.settings;
    w.amplitude_pct = st.axis_test_amplitude_pct; w.slow_dps = st.axis_test_slow_dps; w.fast_dps = st.axis_test_fast_dps;
    return w;
}

// The test's own profile (game id 65000, never a plugin's): the board's cue stage made a straight line (MCA preset off: no washout and
// no preset tilt; gain 1.0; no soft limit, so the percent sent is the pose asked; no input low-pass; per-axis settings unset; seat tilt
// off) and the pose stage of the game the rig follows (its rate, window, interpolation, divider, slews, lead, ease in / out, gap and
// jump guards), except its pose filter: 10 Hz (axt::kPoseLpMhz). The board checks it by digest as any game's (PROFILE handshake).
gp::GameProfile EngineCore::axisTestProfile() const {
    // The game the rig follows: the active one, else the driver's choice, else the session recipe's, else Assetto Corsa's defaults.
    // (Not presetProfile: rig_state calls this under the rig model's lock, which presetProfile takes for the last game.)
    gp::GameProfile base; uint32_t ag; { std::lock_guard<std::mutex> g(m_info_lock); ag = m_active_game; }
    bool have = ag && m_profiles.get(uint16_t(ag), base);
    if (!have) { const std::string ch = chosenGameKey(); have = !ch.empty() && m_profiles.getByKey(ch, base); }
    if (!have) { const std::string dg = defaultGameKey(); have = !dg.empty() && m_profiles.getByKey(dg, base); }
    if (!have) base = gp::defaults_ac();
    gp::GameProfile t = base;
    t.game_id = axt::kGame; t.key = "axis_test"; t.name = "Motion test"; t.verified = true;
    t.note = "the rig software's motion test (docs/AXIS_TEST.md); the pose stage of " + base.key;
    t.plugin_params.clear();
    t.preset = 0; t.gain_milli = 1000; t.lim_mpct = 0; t.in_lp_mhz = 0; t.hz = 100;
    t.tune[2] = axt::kPoseLpMhz;
    t.tilt_level = 0;
    for (int i = 0; i < 6; ++i) { t.cueax_gain[i] = 1000; t.cueax_lp[i] = -1; }
    t.wash_custom = false; t.wash = r14::CueWash();
    t.cue_mode = gp::CUE_PER_FRAME; t.playout = false; t.send_cap = 500;
    return t;
}
R14ProfileArm EngineCore::axisTestArm(const gp::GameProfile& p) const {
    R14ProfileArm a;
    a.set = true; a.game = p.game_id; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = 0; a.hz = p.hz;
    a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p); a.playout = p.playout;
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = std::string(no) + ": " + d;
    return a;
}

// The run thread: from the arm to the end. 100 frames a second (the profile's per-frame rate, the board's 10 ms frame grid), each one
// sample through R14Link::push exactly as a game plugin's (the link's gate, profile tag, silence rules and stops all apply).
void EngineCore::axisTestThread() {
    name_thread(L"engine-axis-test");
    axt::Plan p; { std::lock_guard<std::mutex> g(m_axt_lock); p = m_axt_plan; }
    const R14LinkStatus s0 = m_link.status();
    const bool measure = s0.simulated && m_opt.test_seams;   // the simulated board's chain read-out (tests)
    const double t0 = qpc_seconds();
    double t_stream = -1, t_arm = t0;
    uint64_t k_stream = 0;   // the frame at which the run streamed: the program's clock is the frames' own (10 ms each), never this PC's jitter
    int arms = 0;
    uint64_t k = 0, seq = 0;
    std::string result, text;
    uint64_t pr_frames = 0; long long pr_counts[6] = {}; double pr_t = -1;
    const double ppd = p.ppd > 0 ? p.ppd : 1388.889;
    m_log.write("axis_test", "run thread: %d steps, %.1f s, slow %.1f / fast %.1f deg/s (cap %.1f), travel %ld counts, usable %.0f",
                int(p.steps.size()), p.total_s, p.slow_dps, p.fast_dps, p.lim.cap_dps, p.lim.window_counts, p.usable_counts);
    // 100 frames a second on a high-resolution waitable timer (the motion tick's clock, motion_tick.h): a late frame skips grid
    // points (the frame index skips; the board interpolates up to 10), never a burst.
    TickClock clk; TickConfig tc; tc.hz = 100; tc.priority = THREAD_PRIORITY_ABOVE_NORMAL; clk.begin(tc);
    for (;;) {
        TickResult tr; clk.next(tr);
        k = tr.n;
        const double now = qpc_seconds();
        if (m_quit.load()) { result = "failed"; text = "The rig software is closing."; break; }
        if (m_axt_abort.load()) {
            std::string src; { std::lock_guard<std::mutex> g(m_axt_lock); src = m_axt_abort_src; }
            result = "stopped";
            text = (src.rfind("api:", 0) == 0 || src.rfind("tray", 0) == 0) ? std::string("Stopped by you.") : "Stopped (" + src + ").";
            break;
        }
        const R14LinkStatus s = m_link.status();
        const bool live = s.state == "STREAMING" || s.state == "HOLDING";
        if (t_stream < 0) {
            if (live) { t_stream = now; k_stream = k; m_log.write("axis_test", "the run streams: the program starts (ease-in %.1f s first)", p.lead_s); }
            else if ((s.state == "READY" || s.state == "ENDED") && now - t_arm > 1.0 && arms < 8 && now - t0 < 12.0) {
                // The link did not take the arm (it refuses one while a board read is in hand or the home state is older than 3 s, as
                // the game's Start is retried by the housekeeping): asked again, at most every second, for up to 12 s.
                std::string e2;
                m_log.write("axis_test", "the arm was not taken (%s): asked again", s.why.c_str());
                m_link.arm(e2); t_arm = now; ++arms;
            }
            else if (s.state == "FAULT" || ((s.state == "READY" || s.state == "ENDED") && now - t0 > 13.0) || now - t0 > 20.0) {
                result = "failed";
                const std::string why = !s.profile_why.empty() && (s.profile_state == "REFUSED" || s.profile_state == "MISMATCH") ? s.profile_why : s.why;
                const std::string c = reason_code_in(why);
                text = "The rig controller did not start the test run: " + (!c.empty() && reason_find(c) ? reason_text(c) : why.empty() ? std::string("no answer.") : why + ".") + " Nothing moved.";
                break;
            }
        } else if (!live) {
            result = "failed";
            text = "The rig controller ended the test run by itself" + (s.board_end.empty() || s.board_end == "CONSOLE_STOP" ? std::string(".") : " (" + s.board_end + ").") +
                   " It eases back to the middle and stays homed.";
            break;
        } else if (!s.estop_state.empty() && s.estop_state != "NONE") {
            result = "stopped"; text = "The Pause button was pressed: the test ended; the rig eases back to the middle.";
            stopAll(StopKind::Stop, "axis test: the Pause button");
            break;
        }
        const double pt = t_stream < 0 ? -1.0 : double(k - k_stream) * 0.01;
        if (t_stream >= 0 && pt >= p.total_s) { result = "done"; text = "All steps done."; break; }
        float v[6] = {0, 0, 0, 0, 0, 0}; int seg = -1, step = -1;
        if (pt >= 0) axt::eval(p, pt, v, seg, step);
        R14Sample x;
        x.seq = ++seq; x.has_src = true; x.src_us = k * 10000; x.t_host_s = now; x.game = axt::kGame;
        for (int i = 0; i < 6; ++i) x.pct[i] = v[i];
        m_link.push(x);
        m_rig.push(now, v, v);   // the live graph: what the test asks (the cue stage is a straight line for it)
        {
            std::lock_guard<std::mutex> g(m_axt_lock);
            AxtState& A = m_axt;
            A.stage = t_stream < 0 ? "arming" : (seg < 0 ? (pt < p.lead_s ? "lead_in" : "ending") : "running");
            A.t = pt < 0 ? 0 : pt;
            A.move = seg >= 0 ? p.segs[size_t(seg)].words : (t_stream < 0 ? std::string("Starting: sending the test's settings to the rig controller")
                                                                         : pt < p.lead_s ? std::string("Easing in, in the middle") : std::string("In the middle"));
            if (step >= 0 && step != A.step) {
                if (A.step >= 0 && size_t(A.step) < A.step_state.size()) A.step_state[size_t(A.step)] = 2;
                A.step = step; if (size_t(step) < A.step_state.size()) A.step_state[size_t(step)] = 1;
                m_log.write("axis_test", "step %d of %d: %s", step + 1, int(p.steps.size()), p.steps[size_t(step)].title.c_str());
            }
            if (measure && step >= 0 && size_t(step) < A.meas.size()) {
                R14SimProbe pr;
                if (r14_sim_chain_probe(pr) && pr.frames != pr_frames) {
                    AxtMeas& m = A.meas[size_t(step)];
                    double app[6]; axt::pose_to_app(pr.pose, app);
                    for (int i = 0; i < 6; ++i) { if (!m.seen || app[i] < m.lo[i]) m.lo[i] = app[i]; if (!m.seen || app[i] > m.hi[i]) m.hi[i] = app[i]; }
                    m.seen = true; m.window = pr.window;
                    for (int i = 0; i < 6; ++i) m.counts = std::max(m.counts, double(std::llabs(pr.counts[i])));
                    // the arm speed over at least 100 ms of the board's own clock (its pose stage steps every 4 ms: a 20 ms window reads up to 20 % high) (the chain's time, not this PC's)
                    const double tc = double(pr.t_us) * 1e-6;
                    if (pr_t >= 0 && tc - pr_t >= 0.0995) {
                        for (int i = 0; i < 6; ++i) m.dps = std::max(m.dps, double(std::llabs(pr.counts[i] - pr_counts[i])) / ppd / (tc - pr_t));
                    }
                    if (pr_t < 0 || tc < pr_t || tc - pr_t >= 0.0995) { for (int i = 0; i < 6; ++i) pr_counts[i] = pr.counts[i]; pr_t = tc; }
                    pr_frames = pr.frames;
                }
            }
        }
    }
    clk.end();
    // The end: an ordered stop when the run is still in hand (the board eases back to the middle and keeps its reference). Then the
    // link goes back to the game's samples and profile.
    {
        const R14LinkStatus s = m_link.status();
        const TrayState t = tray_state_of(s);
        // Also after a STOP: one that came while the arm was still being set up (before the run streamed) is followed by this one.
        if ((t == TrayState::Streaming || t == TrayState::Holding) && s.state != "STOPPING")
            stopAll(StopKind::Stop, result == "done" ? "axis test: finished" : result == "stopped" ? "axis test: stopped" : "axis test: ended");
    }
    { std::lock_guard<std::mutex> g(m_axt_lock); m_axt.stage = "ending"; m_axt.move = "Back to the middle"; }
    const double t_end = qpc_seconds();
    double wait_s = std::max(10.0, m_link.status().stop_wait_live6_s);
    while (!m_quit.load() && qpc_seconds() - t_end < wait_s) {
        const TrayState t = tray_state_of(m_link.status());
        if (t != TrayState::Streaming && t != TrayState::Holding) break;
        Sleep(20);
    }
    m_motion.store(false); m_link.setGate(false);   // as after any stop (also when the run never streamed: a refused start)
    m_axt_owns.store(false);   // the game's samples reach the link again
    m_link.setProfile(profileArm(uint16_t(m_plugins.activeGame())));   // the next arm is the game's again
    const R14LinkStatus se = m_link.status();
    const bool homed = se.home_state.ok && se.home_state.homed_all();
    if (result == "done" && !homed) { result = "failed"; text = "The steps ran, but the rig controller does not report all six arms homed afterwards."; }
    {
        std::lock_guard<std::mutex> g(m_rig.lock);
        if (result == "done") { m_rig.stop_reason = "axis_test"; m_rig.stop_t = qpc_seconds(); }
        m_rig.want_follow = false; ++m_rig.change;
    }
    {
        std::lock_guard<std::mutex> g(m_axt_lock);
        AxtState& A = m_axt;
        for (size_t i = 0; i < A.step_state.size(); ++i) {
            if (result == "done") A.step_state[i] = 2;
            else if (A.step_state[i] == 1) A.step_state[i] = 3;
            else if (A.step_state[i] == 0) A.step_state[i] = 3;
        }
        if (result != "done" && A.step >= 0) A.result_text = text + " At: " + p.steps[size_t(A.step)].title + " (step " + std::to_string(A.step + 1) + " of " + std::to_string(p.steps.size()) + ").";
        else A.result_text = text;
        A.result = result; A.stage.clear(); A.move.clear(); A.end_t = qpc_seconds();
    }
    m_log.write("axis_test", "ended: %s: %s (homed 0x%02x)", result.c_str(), text.c_str(), se.home_state.ok ? se.home_state.homed : 0);
    m_axt_on.store(false);
}

cJSON* EngineCore::axisTestJson(const R14LinkStatus& s, const std::string& why_not, const std::string& fix) const {
    cJSON* o = cJSON_CreateObject();
    std::lock_guard<std::mutex> g(m_axt_lock);
    const bool running = m_axt_on.load();
    // The plan shown: the test in hand, else today's settings and limits (cached; rebuilt when one of them changes).
    axt::Plan shown;
    if (running) shown = m_axt_plan;
    else {
        axt::Limits l; std::string why;
        const bool lk = axisTestLimits(s, l, why);
        const axt::Want w = axisTestWant();
        char key[200];
        snprintf(key, sizeof(key), "%d|%d|%ld|%.3f|%d|%d|%.3f|%.3f", lk ? 1 : 0, l.gear, l.window_counts, l.cap_dps, l.in_ms, w.amplitude_pct, w.slow_dps, w.fast_dps);
        if (m_axt_preview_key != key) { m_axt_preview = lk ? axt::make_plan(w, l) : axt::Plan(); if (!lk) { m_axt_preview.why = why; m_axt_preview.want = w; } m_axt_preview_key = key; }
        shown = m_axt_preview;
    }
    const AxtState& A = m_axt;
    cJSON_AddBoolToObject(o, "running", running);
    cJSON_AddStringToObject(o, "stage", running ? A.stage.c_str() : "");
    cJSON_AddBoolToObject(o, "allowed", !running && why_not.empty() && shown.ok);
    cJSON_AddStringToObject(o, "why_not", running ? "The motion test is running." : !why_not.empty() ? why_not.c_str() : shown.ok ? "" : shown.why.c_str());
    cJSON_AddStringToObject(o, "fix", running ? "Press STOP to end it." : fix.c_str());
    const int n = int(shown.steps.size());
    cJSON_AddNumberToObject(o, "steps_total", n);
    cJSON_AddNumberToObject(o, "step_index", running && A.step >= 0 ? A.step + 1 : 0);
    cJSON_AddStringToObject(o, "step_title", running && A.step >= 0 && A.step < n ? shown.steps[size_t(A.step)].title.c_str() : "");
    cJSON_AddStringToObject(o, "move", running ? A.move.c_str() : "");
    const double tot = shown.total_s;
    cJSON_AddNumberToObject(o, "elapsed_s", running ? std::floor(A.t * 10.0) / 10.0 : 0.0);
    cJSON_AddNumberToObject(o, "total_s", std::round(tot));
    cJSON_AddNumberToObject(o, "progress_pct", running && tot > 0 ? std::min(100.0, std::floor(A.t / tot * 100.0)) : 0.0);
    cJSON* st = cJSON_AddArrayToObject(o, "steps");
    // the newest test's step states stay shown after it ended, until the next start (its steps, as planned then)
    const bool last = !running && !A.result.empty() && A.step_state.size() == m_axt_plan.steps.size();
    const axt::Plan& sp = running || last ? m_axt_plan : shown;
    for (size_t i = 0; i < sp.steps.size(); ++i) {
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "key", sp.steps[i].key.c_str()); cJSON_AddStringToObject(x, "title", sp.steps[i].title.c_str());
        const int ss = (running || last) && i < A.step_state.size() ? A.step_state[i] : 0;
        cJSON_AddStringToObject(x, "state", ss == 1 ? "now" : ss == 2 ? "done" : ss == 3 ? "not_done" : "next");
        cJSON_AddItemToArray(st, x);
    }
    cJSON_AddStringToObject(o, "result", running ? "" : A.result.c_str());
    cJSON_AddStringToObject(o, "result_text", running ? "" : A.result_text.c_str());
    cJSON_AddNumberToObject(o, "runs", double(A.runs));
    cJSON* se = cJSON_AddObjectToObject(o, "settings");
    const axt::Want w = axisTestWant();
    cJSON_AddNumberToObject(se, "amplitude_pct", w.amplitude_pct);
    cJSON_AddNumberToObject(se, "slow_dps", w.slow_dps); cJSON_AddNumberToObject(se, "fast_dps", w.fast_dps);
    cJSON* pj = cJSON_AddObjectToObject(o, "plan");
    cJSON_AddBoolToObject(pj, "ok", shown.ok);
    cJSON_AddNumberToObject(pj, "total_s", std::round(shown.total_s));
    cJSON_AddNumberToObject(pj, "slow_dps", std::round(shown.slow_dps * 10.0) / 10.0);
    cJSON_AddNumberToObject(pj, "fast_dps", std::round(shown.fast_dps * 10.0) / 10.0);
    cJSON_AddNumberToObject(pj, "speed_cap_dps", std::round(shown.lim.cap_dps * 10.0) / 10.0);
    cJSON_AddNumberToObject(pj, "speed_limit_dps", std::round(axt::kCapShare * shown.lim.cap_dps * 10.0) / 10.0);
    cJSON_AddNumberToObject(pj, "travel_deg", shown.ppd > 0 ? std::round(double(shown.lim.window_counts) / shown.ppd * 100.0) / 100.0 : 0.0);
    return o;
}

Reply EngineCore::axisTestSettings(cJSON* a) {
    // axis_test_settings_set {amplitude_pct 10..100, slow_dps, fast_dps 1..120}: stored in engine_settings.json, taken at the next test
    Settings& st = const_cast<Settings&>(m_opt.settings);
    const Settings old = st;
    int n = 0;
    for (cJSON* it = a ? a->child : nullptr; it; it = it->next) {
        if (!cJSON_IsNumber(it)) return err_axt("BAD_ARGS", std::string(it->string ? it->string : "?") + ": a number");
        const double v = it->valuedouble;
        if (!strcmp(it->string, "amplitude_pct")) {
            if (!(v >= kAxisTestAmplitudeMin && v <= kAxisTestAmplitudeMax) || v != std::floor(v)) { st = old; return err_axt("BAD_ARGS", "amplitude_pct: a whole number 10..100"); }
            st.axis_test_amplitude_pct = int(v); ++n;
        } else if (!strcmp(it->string, "slow_dps") || !strcmp(it->string, "fast_dps")) {
            if (!(v >= kAxisTestDpsMin && v <= kAxisTestDpsMax)) { st = old; return err_axt("BAD_ARGS", std::string(it->string) + ": 1..120 degrees per second"); }
            (!strcmp(it->string, "slow_dps") ? st.axis_test_slow_dps : st.axis_test_fast_dps) = std::round(v * 10.0) / 10.0; ++n;
        } else { st = old; return err_axt("BAD_ARGS", std::string("unknown setting ") + it->string + " (amplitude_pct, slow_dps, fast_dps)"); }
    }
    if (!n) return err_axt("BAD_ARGS", "axis_test_settings_set {amplitude_pct 10..100, slow_dps 1..120, fast_dps 1..120}");
    std::string e;
    if (!save_settings(m_opt.paths.settings_file, st, e)) { st = old; return err_axt("INTERNAL", "settings: " + e); }
    m_log.write("axis_test", "settings: amplitude %d %% (was %d), slow %.1f deg/s (was %.1f), fast %.1f deg/s (was %.1f); taken at the next test",
                st.axis_test_amplitude_pct, old.axis_test_amplitude_pct, st.axis_test_slow_dps, old.axis_test_slow_dps, st.axis_test_fast_dps, old.axis_test_fast_dps);
    { std::lock_guard<std::mutex> g(m_rig.lock); ++m_rig.change; }
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "amplitude_pct", st.axis_test_amplitude_pct);
    cJSON_AddNumberToObject(o, "slow_dps", st.axis_test_slow_dps); cJSON_AddNumberToObject(o, "fast_dps", st.axis_test_fast_dps);
    cJSON_AddStringToObject(o, "next", "Taken at the next motion test.");
    return ok_axt(o);
}

Reply EngineCore::axisTestDebug() const {
    // TEST ONLY: the plan of the newest test and, on the simulated board, what its motion chain did in each step
    cJSON* o = cJSON_CreateObject();
    std::lock_guard<std::mutex> g(m_axt_lock);
    cJSON_AddItemToObject(o, "plan", axt::plan_json(m_axt_plan));
    cJSON* ms = cJSON_AddArrayToObject(o, "measured");
    for (size_t i = 0; i < m_axt.meas.size(); ++i) {
        const AxtMeas& m = m_axt.meas[i];
        cJSON* x = cJSON_CreateObject();
        cJSON_AddStringToObject(x, "step", i < m_axt_plan.steps.size() ? m_axt_plan.steps[i].key.c_str() : "?");
        cJSON_AddBoolToObject(x, "seen", m.seen);
        cJSON* lo = cJSON_AddObjectToObject(x, "min"); cJSON* hi = cJSON_AddObjectToObject(x, "max");
        for (int a = 0; a < 6; ++a) { cJSON_AddNumberToObject(lo, axt::kAxisKey[a], std::round(m.lo[a] * 100.0) / 100.0); cJSON_AddNumberToObject(hi, axt::kAxisKey[a], std::round(m.hi[a] * 100.0) / 100.0); }
        cJSON_AddNumberToObject(x, "peak_counts", m.counts); cJSON_AddNumberToObject(x, "window_counts", double(m.window));
        cJSON_AddNumberToObject(x, "peak_arm_dps", std::round(m.dps * 10.0) / 10.0);
        cJSON_AddItemToArray(ms, x);
    }
    cJSON_AddStringToObject(o, "result", m_axt.result.c_str());
    cJSON_AddStringToObject(o, "result_text", m_axt.result_text.c_str());
    return ok_axt(o);
}

}  // namespace eng
