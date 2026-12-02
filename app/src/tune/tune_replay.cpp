// Tuning wizard: replay of a lap through the board's own chain (SIMULATION). See tune_engine.h.
// The loop is the a1 / css sims' (the a1 bench simulation), with traces kept for the analysis.
#include "tune_engine.h"
#include "R14CueStage.h"
#include "R14FixTick.h"   // build 44
#include "R14PoseStage.h"
#include "R14PoseGovernor.h"
#include "R14StreamM0Model.h"
#include "R14Gear.h"
#include "InverseKinematics.h"
#include "AxisScaling.h"
#include "r14_wire.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>

namespace tune {

namespace {
// The IK callback of the pose stage is a plain function pointer: its context is per thread.
struct IkCtx {
    StewartConfig geo;
    float home[6];
    int32_t window = 0;
    float last_ang[6] = {};
    uint8_t last_win = 0;
};
thread_local IkCtx* t_ik = nullptr;
// The firmware's R14 IK callback (as a1_sim): stewart-core angles, limited where the servo limit is met, counts about home.
int ik_cb(const float* pose, int32_t* counts) {
    IkCtx& c = *t_ik;
    float a[6]; int limited = 0;
    calculateAllServoAngles(pose, &c.geo, a);
    uint8_t w = 0;
    for (int i = 0; i < 6; ++i) {
        if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) limited |= 1 << i;
        counts[i] = (int32_t)lroundf((a[i] - c.home[i]) * (float)IK_RAD_TO_DEG * c.geo.steps_per_degree);
        c.last_ang[i] = (a[i] - c.home[i]) * (float)IK_RAD_TO_DEG;
        if (counts[i] > c.window || counts[i] < -c.window) w |= uint8_t(1 << i);
    }
    c.last_win = w;
    return limited;
}
std::mutex g_replay_lock;   // r14gear / r14limit slots are process globals (the firmware's), one replay at a time
}  // namespace

bool replay(const RigModel& rig_in, const Lap& lap, Replay& out, std::string& err, const ReplayOpts& o, const std::atomic<bool>* cancel) {
    std::lock_guard<std::mutex> lock(g_replay_lock);
    const auto wall0 = std::chrono::steady_clock::now();
    out = Replay();
    out.rig = rig_in;
    // REVIEW R1: a lap recorded with the link's shaping on is already shaped: the model's shaping is not applied again.
    out.lap_shaped = lap.shaped;
    if (!lap.shaped.empty()) { out.shape_skipped = out.rig.shape.any(); out.rig.shape = AxisShape(); }
    const RigModel& rig = out.rig;
    out.lap_name = lap.name; out.lap_kind = lap.kind; out.lap_app_applied = lap.app_applied; out.lap_s = lap.seconds();
    if (lap.fr.size() < 10) { err = "lap has no frames"; return false; }
    const int gear = rig.gear == 1 ? 1 : 2;
    r14gear::slot().store(gear);
    r14limit::slot().store(r14limit::clamp(int32_t(llround(double(rig.limit_deg) * 1000.0))));
    std::string why;
    if (!rig.shape.valid(rig.hz, &why)) { err = "shaping: " + why; return false; }

    r14::CueTune ct;
    ct.preset = rig.preset; ct.gain = rig.cue_gain; ct.lim_pct = rig.lim_pct; ct.in_lp_hz = rig.in_lp_hz; ct.hz = rig.hz;
    // APP35, build 35: the board's per-axis input gain / low-pass (COM:CUEAX) into the board's own CueStage (r14fw t35).
    for (int i = 0; i < 6; ++i) { ct.ax.gain_milli[i] = rig.cueax_gain_milli[i]; ct.ax.lp_mhz[i] = rig.cueax_lp_mhz[i]; }
    ct.tilt.on = rig.tilt_on != 0;
    ct.tilt.k_surge = rig.tilt_k_surge; ct.tilt.k_sway = rig.tilt_k_sway; ct.tilt.lp_hz = rig.tilt_lp_hz; ct.tilt.rate_dps = rig.tilt_rate_dps;
    ct.tilt.max_deg = rig.tilt_max_deg; ct.tilt.hp_hz = rig.tilt_hp_hz;
    ct.tilt.fs_fwd_g = rig.tilt_fs_fwd; ct.tilt.fs_back_g = rig.tilt_fs_back; ct.tilt.fs_side_g = rig.tilt_fs_side;
    ct.wo = rig.wash;   // build 43: the board's COM:CUEWASH override (unset: the preset's table, the replay as before)
    ct.mode = rig.cue_mode == 1 ? r14::CueTune::kModeTick : r14::CueTune::kModeFrame;   // build 44: COM:CUEMODE
    if (rig.cue_mode == 1) ct.tick_hz = int(rig.tick_hz);
    if (!ct.valid()) { err = "cue settings refused by the board's bounds (CueTune::valid)"; return false; }
    r14::PoseTune pt;
    pt.rate = rig.pose_rate; pt.window = rig.pose_window; pt.lp_hz = rig.pose_lp_hz; pt.lp_q = rig.pose_lp_q; pt.interp = rig.pose_interp != 0;
    pt.div = uint32_t(rig.pose_div); pt.slew_lin = rig.slew_lin; pt.slew_ang = rig.slew_ang; pt.lead = rig.lead; pt.lead_tau = rig.lead_tau;
    pt.in_ms = rig.in_ms; pt.out_ms = rig.out_ms; pt.gap_ms = rig.gap_ms; pt.jump_lin = rig.jump_lin; pt.jump_ang = rig.jump_ang;
    if (!pt.valid()) { err = "pose settings refused by the board's bounds (PoseTune::valid)"; return false; }
    const int32_t limit = rig.limit_counts(), wnd = rig.win_counts();
    pt.window = wnd;   // build 29+: the run's own window replaces COM:TUNE's (FIX32: win = limit)
    // Build 34 governor: while it is on, the board evaluates every ~6.0 ms, not div x 500 us (MEASURED, FIX34 section 1: the
    // pose task folds the 500 us notifications that come during an evaluation). The replay emulates that period with the
    // divider, as FIX34's sims did (div 12 = 6 ms); PoseTune::valid() is the COM:TUNE bound (div <= 8) and is not the point
    // here, but its low-pass rule is kept: lp x 4 x 500 us x div <= 1.
    if (rig.gov_on) {
        std::string gw;
        if (!rig.gov_valid(&gw)) { err = gw; return false; }
        if (rig.gov_sim_div > 0) {
            pt.div = uint32_t(rig.gov_sim_div);
            if (pt.lp_hz > 0 && double(pt.lp_hz) * 4.0 * double(r14::PoseTune::kTickUs) * double(pt.div) > 1e6) {
                err = "governor replay divider: the pose low-pass is too high for its period (lp x 4 x 500 us x div <= 1)"; return false;
            }
        }
    }
    out.eval_div = int(pt.div);

    // Geometry and scale (the board's: stewart-core).
    std::unique_ptr<IkCtx> ctx(new IkCtx());
    initDefaultStewartConfig(&ctx->geo);
    ctx->geo.RD = rig.geo_rd; ctx->geo.PD = rig.geo_pd; ctx->geo.ServoArmLengthL1 = rig.geo_l1; ctx->geo.ConnectingArmLengthL2 = rig.geo_l2;
    ctx->geo.platformHeight = rig.geo_h; ctx->geo.theta_r = rig.geo_theta_r; ctx->geo.theta_p = rig.geo_theta_p;
    ctx->geo.encoder_ppr = rig.enc_ppr; ctx->geo.planetary_ratio = rig.planetary; ctx->geo.virtual_gear = float(gear);
    computeStepsPerDegree(&ctx->geo);
    out.ppd = ctx->geo.steps_per_degree;
    { const float z[6] = {0, 0, 0, 0, 0, 0}; calculateAllServoAngles(z, &ctx->geo, ctx->home); }
    ctx->window = wnd;
    AxisScaleConfig sc; computeAxisScalesFromGeometry(&sc, &ctx->geo, rig.scale_margin);
    float scale[6]; for (int i = 0; i < 6; ++i) { scale[i] = sc.scale[i]; out.scale[i] = sc.scale[i]; }
    t_ik = ctx.get();
    struct Unset { ~Unset() { t_ik = nullptr; } } unset;

    // Build 44: a fixed-tick replay (rig.cue_mode 1) as the board's TICK run: the frames into the ring at their time, the ticker
    // on its grid, the pose stage every 4 ms with interpolation off (R14FixTick.h; R14Commission.cpp live_raw / cue_task).
    const bool tickmode = ct.mode == r14::CueTune::kModeTick;
    r14::fixtick::Ticker tk; r14::fixtick::Ring ring; const int64_t tick_us = tickmode ? 1000000 / ct.tick_hz : 0;
    if (tickmode) { pt.interp = false; pt.div = r14::fixtick::kPoseDiv; out.eval_div = int(pt.div); tk.start(ct, scale, pt.gap_ms, 0); }
    r14::CueStage cue_frame; if (!tickmode) cue_frame.start(ct, scale, pt.gap_ms);
    r14::CueStage& cue = tickmode ? tk.cue : cue_frame;
    r14::PoseStage st; r14::PoseInput in; const int32_t zero[6] = {}; st.start(pt, zero, 63); st.live = true;
    // Build 34: armed as the board's pose_tick arms it at a run's start (READ-FROM-CODE t34 52b540a R14Commission.cpp): init with
    // the IK's geometry and pulses per degree, travel = the run's window - edge, then start; the stage calls it before the IK.
    r14::PoseGovernor gov;
    if (rig.gov_on) {
        r14::GovTune gt;
        gt.on = true; gt.use = float(rig.gov_use_pm) * 1e-3f; gt.rise = float(rig.gov_rise); gt.ret_tau = float(rig.gov_tau_ms) * 1e-3f;
        gt.vmax = float(rig.gov_vmax_eff()); gt.per = float(rig.gov_per_us) * 1e-6f;
        for (int i = 0; i < 6; ++i) gt.group[i] = uint8_t(rig.gov_groups[i]);
        gov.init(&ctx->geo, ctx->geo.steps_per_degree);
        gt.travel = pt.window - int32_t(lroundf(float(rig.gov_edge_md) * 1e-3f * ctx->geo.steps_per_degree));
        if (gt.travel < 1) gt.travel = 1;
        if (!gt.valid()) { err = "governor settings refused by the board's bounds (GovTune::valid)"; return false; }
        gov.start(gt); st.gov = &gov;
        out.gov_on = true; out.gov_travel = gt.travel;
    }

    // Lane sets.
    std::unique_ptr<r14m0::LiveGen6> gen[2];
    for (int s = 0; s < 2; ++s) {
        LaneRun& L = out.lane[s];
        L.ls = rig.lanes[s];
        if (!((o.lane_mask >> s) & 1) || !rig.lanes[s].enabled) continue;
        r14m0::LiveParams lp; lp.limit = limit; lp.vmax = L.ls.vmax; lp.w20 = L.ls.w20; lp.acc = L.ls.acc; lp.w100 = L.ls.w100;
        lp.stale_ms = L.ls.stale_ms; lp.max_s = 240; lp.src = 1; lp.axes = 63; lp.div_max = rig.div_counts(); lp.win = wnd; lp.css = L.ls.css;
        r14m0::LiveCaps caps; caps.w20 = L.ls.cap_w20; caps.acc = L.ls.cap_acc; caps.w100 = L.ls.cap_w100;
        if (const char* c = r14m0::live_caps_refusal(caps)) { L.refused = std::string("ceilings ") + c; }
        else if (const char* w = r14m0::live_refusal(lp, caps)) { L.refused = w; }
        L.div_judge = lp.div_max;
        lp.div_max = 0;   // the lanes keep running; div_judge marks where a board run would have ended
        if (!L.refused.empty()) continue;
        gen[s].reset(new r14m0::LiveGen6());
        gen[s]->start(lp, 0);
        L.ran = true;
        L.blk.reserve(size_t(lap.seconds() * 2000.0) + 4000);
    }

    // The lap with the pre-roll of a1_sim: the first frame held for in_ms + 500 ms (the engagement ease).
    const int pre = (pt.in_ms + 500) / 10;
    std::vector<Frame> seq; seq.reserve(lap.fr.size() + size_t(pre));
    const int64_t T0 = lap.fr[0].t_us;
    for (int k = 0; k < pre; ++k) { Frame f = lap.fr[0]; f.n = uint32_t(k + 1); f.t_us = int64_t(k) * 10000; seq.push_back(f); }
    const uint32_t n0 = lap.fr[0].n;
    for (const Frame& f0 : lap.fr) { Frame f = f0; f.n = uint32_t(pre) + (f0.n - n0) + 1; f.t_us = int64_t(pre) * 10000 + (f0.t_us - T0); seq.push_back(f); }
    const int64_t t_run0 = int64_t(pre) * 10000;
    out.t_run0 = t_run0;
    out.eval_dt = double(pt.div) * 500e-6;
    out.fr.reserve(lap.fr.size());
    out.ev.reserve(size_t(lap.seconds() / out.eval_dt) + 100);

    AxisShaper shaper; shaper.start(rig.shape, rig.hz);
    const float one[6] = {1, 1, 1, 1, 1, 1};
    const float* sgn = lap.app_applied ? one : rig.sign;
    const float* gn = lap.app_applied ? one : rig.gain;
    // Build 33b: lim 0 = no soft limit (the cue counts no knee then).
    const float knee = ct.lim_pct != 0.0f ? r14::CueTune::kKnee * ct.lim_pct : 1e30f;

    int64_t P[2][6] = {};
    int32_t want[6] = {};
    bool have = false;
    size_t k = 0;
    uint32_t tick = 0;
    const int64_t t_end = seq.back().t_us + 200000;
    bool over[2] = {false, false};
    uint32_t prev_bound = 0;
    for (int64_t now = 0; now < t_end; now += r14::PoseTune::kTickUs, ++tick) {
        if (cancel && (tick & 0xFFFF) == 0 && cancel->load()) { err = "cancelled"; return false; }
        while (k < seq.size() && seq[k].t_us <= now) {
            const Frame& f = seq[k];
            float sh[6]; shaper.feed(f.n, f.pct, sh);
            int32_t m[6]; r14wire::normalize(sh, sgn, gn, m);
            float x[6]; for (int i = 0; i < 6; ++i) x[i] = float(m[i]) * 1e-3f;
            float pose[6];
            if (tickmode) ring.put(f.t_us, x);   // build 44: stepped by the ticker below, on its grid
            const bool okf = tickmode ? false : cue.feed(f.n, x, f.t_us, pose);
            if (okf && cue.got == r14::CueStage::FORWARD) {
                for (int i = 0; i < 6; ++i) { in.from[i] = st.u[i]; in.in[i] = pose[i]; }
                in.t0 = f.t_us; in.dur = 10000; ++in.seq; cue.forwarded(f.t_us);
            }
            if (f.t_us >= t_run0) {
                FrameRec r; r.t_us = f.t_us - t_run0; r.soft = r.srcclip = r.bound = 0; r.got = uint8_t(cue.got);
                if (k > 0) {   // REVIEW R5: the stream in front of this frame
                    const Frame& p = seq[k - 1];
                    if (f.n <= p.n) r.dup = 1;
                    else r.skip = uint8_t(std::min<uint32_t>(255u, f.n - p.n - 1u));
                    const int64_t g = (f.t_us - p.t_us) / 1000;
                    r.gap_ms = uint16_t(std::max<int64_t>(0, std::min<int64_t>(65535, g)));
                }
                for (int i = 0; i < 6; ++i) {
                    r.src[i] = f.pct[i]; r.in[i] = x[i]; r.cue[i] = cue.out_pct[i];
                    if (std::fabs(cue.out_pct[i]) > knee) r.soft |= uint8_t(1 << i);
                    if (m[i] >= 100000 || m[i] <= -100000) r.srcclip |= uint8_t(1 << i);
                }
                if (cue.bound != prev_bound) r.bound = 1;
                out.fr.push_back(r);
            }
            prev_bound = cue.bound;
            ++k;
        }
        if (tickmode && now % tick_us == 0) {   // build 44: the cue task's wake, before the evaluation of the same instant
            tk.wake(now, ring);
            if (tk.out_set) {
                for (int i = 0; i < 6; ++i) { in.from[i] = in.in[i]; in.in[i] = tk.out[i]; }
                if (tk.out_new) { in.t0 = tk.out_rx; in.dur = 1; if (!++in.seq) ++in.seq; }
            }
        }
        if (tick % pt.div == 0) {
            st.evaluate(in, now, ik_cb, 63);
            for (int i = 0; i < 6; ++i) want[i] = st.want[i];
            for (int s = 0; s < 2; ++s) if (gen[s]) gen[s]->put6(want, now);
            have = true;
            if (now >= t_run0) {
                EvalRec e; e.t_us = now - t_run0;
                for (int i = 0; i < 6; ++i) { e.pose[i] = st.l[i]; e.gpose[i] = st.gov ? gov.q[i] : st.l[i]; e.ang[i] = ctx->last_ang[i]; e.want[i] = want[i]; }
                for (int g = 0; g < 3; ++g) e.gs[g] = st.gov ? gov.s[g] : 1.0f;
                e.limited = uint8_t(st.limited); e.win_hit = ctx->last_win; e.eng = uint8_t(st.eng);
                if (e.limited) ++out.evals_limited;
                if (e.win_hit) ++out.evals_win;
                out.ev.push_back(e);
            }
        }
        const bool inrun = now >= t_run0;
        for (int s = 0; s < 2; ++s) {
            if (!gen[s]) continue;
            r14m0::LiveGen6& g = *gen[s];
            LaneRun& L = out.lane[s];
            uint32_t h0[6][5];
            for (int a = 0; a < 6; ++a) { const r14m0::LiveShaper& q = g.sh[a]; h0[a][0] = q.hit_rate; h0[a][1] = q.hit_acc; h0[a][2] = q.hit_win; h0[a][3] = q.hit_w100; h0[a][4] = q.hit_clamp; }
            int64_t tg[6]; g.step(tg, P[s], now);
            const bool fresh = g.have && !g.was_stale && !g.quit && !g.done;
            BlockRec b; b.fresh = fresh ? 1 : 0;
            int64_t emx = -1, emn = -1;
            bool fast = false;
            for (int a = 0; a < 6; ++a) {
                const int64_t stp = tg[a] - P[s][a];
                b.step[a] = int16_t(stp);
                if (stp >= 250 || stp <= -250) fast = true;
                const r14m0::LiveShaper& q = g.sh[a];
                const uint32_t h1[5] = {q.hit_rate, q.hit_acc, q.hit_win, q.hit_w100, q.hit_clamp};
                uint8_t hb = 0;
                for (int r = 0; r < 5; ++r) if (h1[r] != h0[a][r]) { hb |= uint8_t(1 << r); if (inrun) ++L.hits[a][r]; }
                b.hit[a] = hb;
                P[s][a] = tg[a];
                int64_t e = int64_t(g.T[a]) - P[s][a]; if (e < 0) e = -e;
                if (emx < 0 || e > emx) emx = e;
                if (emn < 0 || e < emn) emn = e;
                if (inrun && fresh && e > L.err_max[a]) L.err_max[a] = int32_t(e);
            }
            b.spread = fresh && have && emx >= 0 ? int32_t(emx - emn) : 0;
            if (!inrun) continue;
            if (fast) ++L.n500_any;
            if (b.spread > L.spread_max) L.spread_max = b.spread;
            if (fresh && b.spread > L.div_judge) {
                if (!over[s]) { ++L.div_events; if (L.div_first_s < 0) L.div_first_s = double(now - t_run0) * 1e-6; }
                over[s] = true;
            } else if (b.spread <= L.div_judge / 2) over[s] = false;
            L.blk.push_back(b);
        }
    }
    for (int s = 0; s < 2; ++s) if (gen[s]) {
        LaneRun& L = out.lane[s]; const r14m0::LiveGen6& g = *gen[s];
        L.css_blocks = g.css_blocks; L.css_scaled = g.css_scaled; L.css_hold = g.css_hold; L.css_forced = g.css_forced; L.css_min_pm = g.css_min_pm();
    }
    out.cue_frames = cue.frames; out.cue_primes = cue.primes; out.cue_skips = cue.skips; out.cue_soft = cue.soft; out.cue_bound = cue.bound;
    out.cue_held = cue.held; out.cue_dups = cue.dups;
    out.pose_gaps = st.gaps; out.pose_jumps = st.jumps; out.pose_rejoins = st.rejoins;
    if (out.gov_on) {
        out.gov_dt_used = gov.dt_used; out.gov_evals = gov.evals; out.gov_held = gov.held; out.gov_edge = gov.edge; out.gov_yielded = gov.yielded;
        for (int g = 0; g < 3; ++g) { out.gov_cut[g] = gov.cut[g]; out.gov_s_min[g] = gov.s_min[g]; }
    }
    out.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    return true;
}

}  // namespace tune
