// Governor build (owner msgs 111/113/115): PC tests of the pose governor (R14PoseGovernor.h) and its hook in
// the pose stage (R14PoseStage.h PoseStage::gov). Design: C:\6dof-soak\six-motor\gov\DESIGN.md.
//  1. The closed-form Jacobian equals central differences of stewart-core's IK (the IK the board runs) on
//     random reachable poses, every leg and axis (1 % of the larger of the value and a floor).
//  2. Off and null are the stage as it was: a stage with no governor, one with a governor that is off, and
//     one whose governor is on but never cuts (a slow pose) give the same counts, bit for bit... except the
//     last, which may differ only by the float path (same IK input: checked equal too, since out == req when
//     nothing is cut and the return is 0).
//  3. Random fast six-axis requests (gear 1 and 2, div 2 and 8): every evaluation
//       never the wrong way    (out - q_prev)_j has the sign of the request's increment, or is 0, whenever
//                              the request moves faster than the still threshold;
//       the lane budget        |IK(out) - IK(q_prev)| <= vmax * dt (+2 pulses) for every leg (use 0.95 leaves
//                              the rest for the IK's curvature; this checks that it is enough);
//       travel                 |counts| <= travel (+2) once inside, and a leg outside is never driven further out;
//       the fade               a fraction rises at most rise * dt per evaluation;
//       the order              a group is cut only when every group before it in the give-up order is at 0
//                              or itself cut in the same evaluation (group 0 first).
//  4. Heaved to the top and asked to sway: the governor holds the legs inside travel and gives a portion
//     of the sway; the stage window is never reached (no CUE_CLIP).
//  5. A request within the budget is followed exactly (the governor gives up nothing).
// Exit 0 when every check holds.
#include "R14PoseGovernor.h"
#include "R14PoseStage.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>
using r14::GovTune;
using r14::PoseGovernor;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;
static long long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static StewartConfig cfg;
static float home[6];
static int ik(const float* pose, int32_t* counts) {
    float a[6]; int limited = 0; calculateAllServoAngles(pose, &cfg, a);
    for (int i = 0; i < 6; ++i) {
        if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) limited |= 1 << i;
        counts[i] = (int32_t)lroundf((a[i] - home[i]) * (float)IK_RAD_TO_DEG * cfg.steps_per_degree);
    }
    return limited;
}
static void set_gear(int g) {
    initDefaultStewartConfig(&cfg); cfg.virtual_gear = float(g); computeStepsPerDegree(&cfg);
    const float z[6] = {}; calculateAllServoAngles(z, &cfg, home);
}

static void test_jacobian() {
    for (int gear = 1; gear <= 2; ++gear) {
        set_gear(gear); PoseGovernor g; g.init(&cfg, cfg.steps_per_degree);
        std::mt19937 rng(11 + gear); std::uniform_real_distribution<float> L(-110, 110), A(-0.22f, 0.22f);
        int n = 0;
        while (n < 3000) {
            float p[6] = {L(rng), L(rng), L(rng), A(rng), A(rng), A(rng)};
            float a0[6]; calculateAllServoAngles(p, &cfg, a0); bool ok = true;
            for (int i = 0; i < 6; ++i) if (std::fabs(a0[i]) > 0.95f) ok = false;
            if (!ok) continue;
            ++n; g.jac(p);
            for (int j = 0; j < 6; ++j) {
                const double h = j < 3 ? 0.2 : 1e-3; float qp[6], qm[6];
                for (int i = 0; i < 6; ++i) { qp[i] = qm[i] = p[i]; } qp[j] += float(h); qm[j] -= float(h);
                float ap[6], am[6]; calculateAllServoAngles(qp, &cfg, ap); calculateAllServoAngles(qm, &cfg, am);
                for (int i = 0; i < 6; ++i) {
                    const double num = (double(ap[i]) - double(am[i])) / (2 * h) * IK_RAD_TO_DEG * cfg.steps_per_degree;
                    const double floor = (j < 3 ? 50.0 : 5000.0) * (cfg.steps_per_degree / 1388.889);
                    require(std::fabs(num - g.J[i][j]) <= 0.01 * std::max(std::fabs(num), floor), "jacobian leg " + std::to_string(i) + " axis " + std::to_string(j));
                }
            }
        }
    }
}

// A stage run on a pose stream: counts of every evaluation.
static void stage_counts(PoseGovernor* gov, const GovTune& gt, const float (*poses)[6], int n, int32_t (*out)[6], int gap_from = -1, int gap_to = -1, float* bmax = nullptr) {
    PoseTune t; t.rate = 250000; t.window = 10500; t.lp_hz = 40; t.interp = true; t.div = 2;
    PoseStage st; const int32_t zero[6] = {}; st.start(t, zero, 63); st.live = true;
    if (gov) { gov->start(gt); st.gov = gov; }
    PoseInput in; int64_t now = 0;
    for (int k = 0; k < n; ++k) {
        if (k < gap_from || k >= gap_to) { for (int i = 0; i < 6; ++i) { in.from[i] = st.u[i]; in.in[i] = poses[k][i]; } in.t0 = now; in.dur = 10000; ++in.seq; }
        for (int e = 0; e < 5; ++e) { st.evaluate(in, now, ik, 63); now += 2 * PoseTune::kTickUs; if (bmax && st.b.x > *bmax) *bmax = st.b.x; }
        std::memcpy(out[k], st.want, sizeof(out[k]));
    }
}

static void test_transparent() {
    set_gear(2);
    const int n = 900; static float poses[n][6]; static int32_t a[n][6], b[n][6], c[n][6];
    for (int k = 0; k < n; ++k) { const float x = float(k) * 0.01f;
        poses[k][0] = 8 * sinf(x * 0.7f); poses[k][1] = 6 * sinf(x * 0.5f); poses[k][2] = 10 * sinf(x);
        poses[k][3] = 0.02f * sinf(x * 0.9f); poses[k][4] = 0.015f * sinf(x * 1.1f); poses[k][5] = 0.01f * sinf(x * 0.3f); }
    stage_counts(nullptr, GovTune(), poses, n, a);
    PoseGovernor g; g.init(&cfg, cfg.steps_per_degree); GovTune off; off.on = false;
    stage_counts(&g, off, poses, n, b);
    GovTune on; on.on = true; on.vmax = 500000; on.travel = 10000;
    stage_counts(&g, on, poses, n, c);
    for (int k = 0; k < n; ++k) for (int i = 0; i < 6; ++i) {
        require(a[k][i] == b[k][i], "off is the stage as it was");
        require(std::abs(a[k][i] - c[k][i]) <= 1, "on and never cutting: the same counts (float path)");
    }
    require(g.cut[0] == 0 && g.cut[1] == 0 && g.cut[2] == 0, "a slow pose is never cut");
    // A stream gap (300 ms) and the rejoin: the stage re-engages with held counts (b > 0) and the governor stands
    // aside; the counts stay those of the stage without a governor through the gap, the rejoin and after it.
    float b1 = 0, b2 = 0;
    stage_counts(nullptr, GovTune(), poses, n, a, 400, 430, &b1);
    stage_counts(&g, on, poses, n, c, 400, 430, &b2);
    require(b1 > 0.5f && b2 > 0.5f, "the gap made a re-engagement with held counts");
    for (int k = 0; k < n; ++k) for (int i = 0; i < 6; ++i) require(std::abs(a[k][i] - c[k][i]) <= 1, "gap and rejoin: the counts of the stage as it was");
}

static void test_random() {
    for (int gear = 1; gear <= 2; ++gear) for (int div : {2, 8}) {
        set_gear(gear);
        PoseGovernor g; g.init(&cfg, cfg.steps_per_degree);
        GovTune t; t.on = true; t.vmax = 500000; t.travel = int32_t(lroundf(55.0f * cfg.steps_per_degree));
        g.start(t);
        const float dt = float(PoseTune::kTickUs * div) * 1e-6f;
        std::mt19937 rng(100 + gear * 10 + div); std::uniform_real_distribution<float> U(-1, 1);
        float req[6] = {}, f[6], ph[6], amp[6];
        for (int i = 0; i < 6; ++i) { f[i] = 0.5f + 12.0f * std::fabs(U(rng)); ph[i] = 3.0f * U(rng); amp[i] = i < 3 ? 40.0f : 0.08f; }
        float qprev[6] = {}; int32_t cprev[6] = {}; float sprev[3] = {1, 1, 1}; bool first = true;
        long long cuts = 0, rev_checked = 0;
        for (int k = 0; k < 60000; ++k) {
            if (k % 4000 == 0) for (int i = 0; i < 6; ++i) { f[i] = 0.5f + 14.0f * std::fabs(U(rng)); amp[i] = (i < 3 ? 60.0f : 0.12f) * std::fabs(U(rng)); }
            float rq_prev[6]; std::memcpy(rq_prev, req, sizeof(req));
            const float tt = float(k) * dt;
            for (int i = 0; i < 6; ++i) req[i] = amp[i] * sinf(6.2831853f * f[i] * tt + ph[i]) + (i == 2 ? 30.0f * sinf(0.3f * tt) : 0.0f);
            float out[6]; g.run(req, dt, out); int32_t cc[6]; ik(out, cc); g.commit(cc);
            if (!first) {
                for (int j = 0; j < 6; ++j) {
                    const float dr = req[j] - rq_prev[j], still = (j < 3 ? t.still_lin : t.still_ang) * dt, mv = out[j] - qprev[j];
                    if (dr > still || dr < -still) { ++rev_checked; require(mv * dr >= 0.0f, "never the wrong way"); }
                }
                for (int i = 0; i < 6; ++i) {
                    require(std::abs(cc[i] - cprev[i]) <= int32_t(t.vmax * dt) + 2, "leg budget gear " + std::to_string(gear) + " div " + std::to_string(div));
                    if (std::abs(cprev[i]) <= t.travel) require(std::abs(cc[i]) <= t.travel + 2, "travel");
                    else require(std::abs(cc[i]) <= std::abs(cprev[i]) + 2, "a leg outside is not driven further out");
                }
                for (int h = 0; h < 3; ++h) require(g.s[h] <= sprev[h] + t.rise * dt + 1e-5f, "fraction rise");
                bool cut[3]; for (int h = 0; h < 3; ++h) { const float cap = std::min(1.0f, sprev[h] + t.rise * dt); cut[h] = g.s[h] < cap - 1e-6f; if (cut[h]) ++cuts; }
                for (int h = 1; h < 3; ++h) if (cut[h]) for (int e = 0; e < h; ++e) require(g.s[e] == 0.0f, "give-up order");
            }
            first = false; std::memcpy(qprev, out, sizeof(out)); std::memcpy(cprev, cc, sizeof(cc)); std::memcpy(sprev, g.s, sizeof(sprev));
        }
        require(cuts > 1000, "the random requests make the governor work");
        require(rev_checked > 100000, "the wrong-way check ran");
        printf("random gear %d div %d: evals %u cuts %lld/%u/%u/%u held %u edge %u\n", gear, div, g.evals, cuts, g.cut[0], g.cut[1], g.cut[2], g.held, g.edge);
    }
}

static void test_edge() {
    set_gear(1);
    PoseGovernor g; g.init(&cfg, cfg.steps_per_degree);
    GovTune t; t.on = true; t.vmax = 500000; t.travel = int32_t(lroundf(59.5f * cfg.steps_per_degree)); g.start(t);
    const float dt = 0.004f; float req[6] = {}, out[6]; int32_t cc[6] = {};
    // heave up to the top of travel (more than it can), then sway to the right (more than it can)
    float max_abs = 0, sway_end = 0, heave_end = 0;
    for (int k = 0; k < 2500; ++k) {
        const float tt = float(k) * dt;
        req[2] = std::min(200.0f, 40.0f * tt);
        req[1] = tt > 6.0f ? std::min(150.0f, 40.0f * (tt - 6.0f)) : 0.0f;
        g.run(req, dt, out); ik(out, cc); g.commit(cc);
        for (int i = 0; i < 6; ++i) max_abs = std::max(max_abs, float(std::abs(cc[i])));
        sway_end = out[1]; heave_end = out[2];
    }
    require(max_abs <= float(t.travel) + 2, "travel held at the top");
    require(sway_end > 1.0f && sway_end < 150.0f, "a portion of the sway");
    require(heave_end > 20.0f, "heave kept at the top it reached");
    printf("edge: legs max %.0f of travel %ld; heave %.1f mm (asked 200), sway %.1f mm (asked 150); edge evals %u\n", max_abs, (long)t.travel, heave_end, sway_end, g.edge);
}

static void test_exact() {
    set_gear(1);
    PoseGovernor g; g.init(&cfg, cfg.steps_per_degree);
    GovTune t; t.on = true; t.vmax = 500000; t.travel = 80000; g.start(t);
    const float dt = 0.004f;
    for (int k = 0; k < 5000; ++k) {
        const float tt = float(k) * dt; float req[6], out[6];
        req[0] = 20 * sinf(1.3f * tt); req[1] = 25 * sinf(0.9f * tt); req[2] = 15 * sinf(2.1f * tt); req[3] = 0.05f * sinf(1.7f * tt); req[4] = 0.04f * sinf(1.1f * tt); req[5] = 0.06f * sinf(0.7f * tt);
        g.run(req, dt, out); int32_t cc[6]; ik(out, cc); g.commit(cc);
        for (int i = 0; i < 6; ++i) require(std::fabs(out[i] - req[i]) <= 1e-4f + 1e-5f * std::fabs(req[i]), "within budget: followed (float rounding only)");
    }
    require(g.cut[0] == 0 && g.cut[1] == 0 && g.cut[2] == 0 && g.held == 0, "nothing given up");
}

int main() {
    try {
        test_jacobian();
        test_transparent();
        test_random();
        test_edge();
        test_exact();
    } catch (const std::exception& e) {
        printf("FAIL: %s (after %lld checks)\n", e.what(), checks);
        return 1;
    }
    printf("pose governor: all %lld checks passed\n", checks);
    return 0;
}
