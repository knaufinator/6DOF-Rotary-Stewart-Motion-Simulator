// Tuning wizard: per-axis gain / low-pass suggestion (SIMULATION). See tune_engine.h.
//
// Each step is a full replay of the lap with the candidate shaping, analysed against the target lane set:
//   1. the weighted blame (events plus budgets over 1 - margin, attributed to app axis x band) picks the axis and
//      band that cause the most limit demand;
//   2. that axis is changed one rung: above the band edge or inside the 1..5 Hz band -> its low-pass one rung lower
//      ("slow heave on those dynamics"); below the low band edge, or with the low-pass at its floor -> its gain x 0.9;
//   3. until no hard event remains and every budget is below 1 - margin (or nothing is left to change).
// Then every changed axis is backed off one rung at a time while the result stays inside (the most cue kept), and the
// final shaping is replayed again for both lane sets to confirm. Only axes that were blamed are ever touched.
// FIX1: "inside" is the target set's ok_ex_gap (stream gaps left out, REVIEW R5); the drive speed counts only when it is
// judged (R3); suggest_laps() runs every step on every selected lap and aims at the worst (R7).
#include "tune_engine.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tune {

namespace {
const float kLadder[] = {0.0f, 8.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.5f, 2.0f, 1.5f, 1.2f, 1.0f, 0.8f, 0.6f};
const int kRungs = int(sizeof(kLadder) / sizeof(kLadder[0]));
int rung_of(float hz) {
    if (hz <= 0) return 0;
    int best = 1; for (int i = 1; i < kRungs; ++i) if (std::fabs(kLadder[i] - hz) < std::fabs(kLadder[best] - hz)) best = i;
    return best;
}
bool lower(AxisShape& s, int axis, int band, const RigModel& rig, std::string& what) {
    char b[160];
    const int r = rung_of(s.lp_hz[axis]);
    const bool lp_ok = r + 1 < kRungs && kLadder[r + 1] >= rig.band_lo * 0.6f;
    if (band >= 1 && lp_ok) {
        int nr = r + 1;
        // Above the band edge: start the low-pass just above it.
        if (r == 0) { nr = 1; while (nr + 1 < kRungs && kLadder[nr] > (band == 2 ? rig.band_hi * 1.6f : rig.band_hi)) ++nr; }
        snprintf(b, sizeof(b), "%s low-pass %s -> %.1f Hz", kAxisName[axis], s.lp_hz[axis] > 0 ? (std::to_string(s.lp_hz[axis]).substr(0, 4) + " Hz").c_str() : "off", kLadder[nr]);
        s.lp_hz[axis] = kLadder[nr]; what = b; return true;
    }
    if (s.gain[axis] > 0.21f) {
        const float g = std::max(0.2f, std::round(s.gain[axis] * 0.9f * 100.0f) / 100.0f);
        snprintf(b, sizeof(b), "%s gain %.2f -> %.2f", kAxisName[axis], s.gain[axis], g);
        s.gain[axis] = g; what = b; return true;
    }
    return false;
}
// One rung back toward the identity on one axis (gain up first, then the low-pass up).
bool raise(AxisShape& s, int axis, const AxisShape& start) {
    if (s.gain[axis] < start.gain[axis] - 1e-4f) { s.gain[axis] = std::min(start.gain[axis], std::round(s.gain[axis] / 0.9f * 100.0f) / 100.0f); return true; }
    const int r = rung_of(s.lp_hz[axis]), r0 = rung_of(start.lp_hz[axis]);
    if (r > r0) { s.lp_hz[axis] = kLadder[r - 1]; if (r - 1 == 0) s.lp_hz[axis] = start.lp_hz[axis]; return true; }
    return false;
}
// One candidate shaping over every lap: each lap replayed with its own rig and analysed against the target set.
// ok: every lap inside with the stream gaps left out (ok_ex_gap, REVIEW R5); worst: the worst lap (worst_ex_gap);
// blame: summed over the laps; kept: frame-weighted means.
struct Eval {
    bool ok = false; double worst = 0; int hard = 0; double blame[6][3] = {};
    double kept[6] = {}, amp[6] = {}, lag[6] = {};
    std::vector<SuggestLap> laps;
};
struct Job { const RigModel* rig; const Lap* lap; Replay ref; };
bool run_one(const Job& j, const AxisShape& sh, int set, Eval& e, double wN, std::string& err, const std::atomic<bool>* cancel) {
    RigModel rig = *j.rig; rig.shape = sh;
    Replay r; ReplayOpts o; o.lane_mask = 1 << set;
    if (!replay(rig, *j.lap, r, err, o, cancel)) return false;
    if (!r.lane[set].ran) {
        err = r.lane[set].refused.empty() ? "lane set " + std::to_string(set) + " is off (lanes" + std::to_string(set) + ".enabled = 0)"
                                          : "lane set refused by the board's rules: " + r.lane[set].refused;
        return false;
    }
    Analysis a; analyze(r, a, &j.ref);
    SuggestLap sl; sl.name = j.lap->name; sl.settings_src = j.rig->settings_src;
    sl.ok = a.ok_ex_gap[set]; sl.ok_all = a.ok[set]; sl.worst = a.worst_ex_gap[set]; sl.worst_all = a.worst[set];
    sl.hard = a.hard[set] - a.hard_on_gap[set]; sl.events_on_gap = a.events_on_gap[set];
    for (int i = 0; i < 6; ++i) { sl.kept[i] = a.kept[i]; sl.amp_kept[i] = a.amp_kept[i]; sl.lag_ms[i] = a.lag_ms[i]; }
    e.laps.push_back(sl);
    e.ok = e.ok && sl.ok; e.worst = std::max(e.worst, sl.worst); e.hard += sl.hard;
    for (int i = 0; i < 6; ++i) {
        e.kept[i] += wN * a.kept[i]; e.amp[i] += wN * a.amp_kept[i]; e.lag[i] += wN * a.lag_ms[i];
        for (int b = 0; b < 3; ++b) e.blame[i][b] += a.blame[set][i][b];
    }
    // Budgets over the margin add their attribution (an arm close to its limit with no rule hit yet). The stream-gap free
    // figures (R5); the drive speed only where it is judged (R3: at or below Pn051 it is the rate rule again).
    const double lim = 1.0 - double(rig.margin);
    for (int arm = 0; arm < 6; ++arm) {
        const Budget& b = a.bud[set][arm];
        const double sp = std::max({b.ng_speed, b.ng_w20, b.ng_w100, b.drv_speed_judged ? b.drv_speed : 0.0, b.drv_fe});
        if (sp > lim) for (int i = 0; i < 6; ++i) e.blame[i][1] += (sp - lim) * b.share_speed[i];   // speed: band from events; mid by default
        if (b.travel > lim || b.window > lim) for (int i = 0; i < 6; ++i) e.blame[i][0] += (std::max(b.travel, b.window) - lim) * b.share_travel[i];
    }
    return true;
}
bool run(std::vector<Job>& jobs, const AxisShape& sh, int set, Eval& e, std::string& err, const std::atomic<bool>* cancel) {
    e = Eval(); e.ok = true;
    double tot = 0; for (const Job& j : jobs) tot += double(j.lap->fr.size());
    for (const Job& j : jobs) if (!run_one(j, sh, set, e, tot > 0 ? double(j.lap->fr.size()) / tot : 0.0, err, cancel)) return false;
    return true;
}
}  // namespace

bool suggest_laps(const std::vector<RigModel>& rigs, const std::vector<const Lap*>& laps, int set, Suggestion& out, std::string& err,
                  const Progress& progress, const std::atomic<bool>* cancel, int max_iter) {
    out = Suggestion(); out.lane_set = set;
    if (set < 0 || set > 1) { err = "lane set 0 or 1"; return false; }
    if (laps.empty() || rigs.size() != laps.size()) { err = "one rig per lap, at least one lap"; return false; }
    for (const Lap* l : laps) {
        if (!l) { err = "no lap"; return false; }
        // REVIEW R1: a lap recorded with the link's shaping on is already shaped; a suggestion on top of it would be wrong.
        if (!l->shaped.empty()) { err = l->name + " was recorded with the link's shaping on (EV shape " + l->shaped + "): refused for a suggestion"; return false; }
    }
    const RigModel& rig = rigs[0];
    out.start = rig.shape;
    auto say = [&](const std::string& m, float f) { if (progress) progress(m, f); };
    // Reference for the cue kept: each lap with the identity shaping.
    std::vector<Job> jobs(laps.size());
    for (size_t i = 0; i < laps.size(); ++i) {
        jobs[i].rig = &rigs[i]; jobs[i].lap = laps[i];
        RigModel r0 = rigs[i]; r0.shape = AxisShape();
        ReplayOpts o; o.lane_mask = 1 << set;
        say("reference replay (no shaping): " + laps[i]->name, 0.0f);
        if (!replay(r0, *laps[i], jobs[i].ref, err, o, cancel)) return false;
    }
    if (laps.size() == 1) out.scope = "for this lap (" + laps[0]->name + ")";
    else {
        out.scope = "one setting for " + std::to_string(laps.size()) + " laps:";
        for (size_t i = 0; i < laps.size(); ++i) out.scope += (i ? ", " : " ") + laps[i]->name;
    }
    AxisShape cur = rig.shape;
    Eval e;
    if (!run(jobs, cur, set, e, err, cancel)) return false;
    char b[640];
    snprintf(b, sizeof(b), "start: %s; worst budget %.0f %% (worst lap, stream gaps left out), %d hard events%s", cur.text().c_str(), e.worst * 100.0, e.hard,
             e.ok ? " (inside the margin)" : "");
    out.steps.push_back({b, cur, e.ok, e.worst, e.hard});
    bool stuck[6][3] = {};
    for (int it = 0; it < max_iter && !e.ok; ++it) {
        if (cancel && cancel->load()) { err = "cancelled"; return false; }
        int ax = -1, bd = -1; double best = 0;
        for (int i = 0; i < 6; ++i) for (int k = 0; k < 3; ++k) if (!stuck[i][k] && e.blame[i][k] > best) { best = e.blame[i][k]; ax = i; bd = k; }
        if (ax < 0) break;
        AxisShape nx = cur; std::string what;
        if (!lower(nx, ax, bd, rig, what)) { stuck[ax][bd] = true; continue; }
        say("step " + std::to_string(it + 1) + ": " + what, float(it + 1) / float(max_iter + 6));
        Eval ne;
        if (!run(jobs, nx, set, ne, err, cancel)) return false;
        char bb[32];
        snprintf(b, sizeof(b), "%s (blame %s %s): worst budget %.0f %% -> %.0f %%, hard events %d -> %d", what.c_str(), kAxisName[ax],
                 band_name(bd, rig, bb, sizeof(bb)), e.worst * 100.0, ne.worst * 100.0, e.hard, ne.hard);
        out.steps.push_back({b, nx, ne.ok, ne.worst, ne.hard});
        cur = nx; e = ne;
    }
    // Back-off: keep the most cue that still fits (on every lap).
    if (e.ok) {
        for (int pass = 0; pass < 2; ++pass) {
            bool any = false;
            for (int i = 0; i < 6; ++i) {
                AxisShape nx = cur;
                if (!raise(nx, i, rig.shape)) continue;
                Eval ne;
                if (!run(jobs, nx, set, ne, err, cancel)) return false;
                if (ne.ok) {
                    snprintf(b, sizeof(b), "back-off %s: still inside (worst %.0f %%), kept", kAxisName[i], ne.worst * 100.0);
                    out.steps.push_back({b, nx, true, ne.worst, ne.hard});
                    cur = nx; e = ne; any = true;
                }
            }
            say("back-off pass " + std::to_string(pass + 1), 0.9f);
            if (!any) break;
        }
    }
    out.best = cur; out.feasible = e.ok;
    for (int i = 0; i < 6; ++i) { out.kept[i] = e.kept[i]; out.amp_kept[i] = e.amp[i]; out.lag_ms[i] = e.lag[i]; }
    out.laps = e.laps;   // R7: the final setting as replayed on each lap
    int gap_ev = 0; bool all_in = true;
    for (const SuggestLap& l : out.laps) { gap_ev += l.events_on_gap; all_in = all_in && l.ok_all; }
    snprintf(b, sizeof(b), "%s, %s for %s: %s; worst budget %.0f %% (aim at most %.0f %%: the margin covers model error), %d hard events%s",
             out.scope.c_str(), e.ok ? "inside every limit with the margin" : "NOT inside every limit (nothing left to change on the blamed axes)",
             rig.lanes[set].name.c_str(), cur.text().c_str(), e.worst * 100.0, (1.0 - rig.margin) * 100.0, e.hard,
             gap_ev ? (std::string("; ") + std::to_string(gap_ev) + " events on stream gaps left out (not an axis)" + (all_in ? "" : ", so counting them it is OUTSIDE")).c_str() : "");
    out.summary = b;
    out.valid = true;
    say("done", 1.0f);
    return true;
}

bool suggest(const RigModel& rig, const Lap& lap, int set, Suggestion& out, std::string& err, const Progress& progress,
             const std::atomic<bool>* cancel, int max_iter) {
    return suggest_laps(std::vector<RigModel>{rig}, std::vector<const Lap*>{&lap}, set, out, err, progress, cancel, max_iter);
}

}  // namespace tune
