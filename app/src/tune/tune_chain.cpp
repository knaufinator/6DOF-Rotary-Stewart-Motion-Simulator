// APP36: the board's chain online, one COM:RAW frame at a time (SIMULATION). See tune_chain.h. The loop is tune_replay.cpp's
// (itself the a1 / css sims'), cut into frames: the blocks (500 us) up to a frame's time run first, then the frame is fed.
#include "tune_chain.h"
#include "R14CueStage.h"
#include "R14FixTick.h"   // build 44: the fixed-tick cue (COM:CUEMODE TICK)
#include "R14PoseStage.h"
#include "R14PoseGovernor.h"
#include "R14StreamM0Model.h"
#include "R14Gear.h"
#include "InverseKinematics.h"
#include "AxisScaling.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace tune {

namespace {
struct IkCtx2 {
    StewartConfig geo;
    float home[6];
};
thread_local IkCtx2* t_ik2 = nullptr;
int ik_cb2(const float* pose, int32_t* counts) {
    IkCtx2& c = *t_ik2;
    float a[6]; int limited = 0;
    calculateAllServoAngles(pose, &c.geo, a);
    for (int i = 0; i < 6; ++i) {
        if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) limited |= 1 << i;
        counts[i] = (int32_t)lroundf((a[i] - c.home[i]) * (float)IK_RAD_TO_DEG * c.geo.steps_per_degree);
    }
    return limited;
}
}  // namespace

bool cue_tune_of(const RigModel& rig, r14::CueTune& ct) {
    ct.preset = rig.preset; ct.gain = rig.cue_gain; ct.lim_pct = rig.lim_pct; ct.in_lp_hz = rig.in_lp_hz; ct.hz = rig.hz;
    for (int i = 0; i < 6; ++i) { ct.ax.gain_milli[i] = rig.cueax_gain_milli[i]; ct.ax.lp_mhz[i] = rig.cueax_lp_mhz[i]; }
    ct.tilt.on = rig.tilt_on != 0;
    ct.tilt.k_surge = rig.tilt_k_surge; ct.tilt.k_sway = rig.tilt_k_sway; ct.tilt.lp_hz = rig.tilt_lp_hz; ct.tilt.rate_dps = rig.tilt_rate_dps;
    ct.tilt.max_deg = rig.tilt_max_deg; ct.tilt.hp_hz = rig.tilt_hp_hz;
    ct.tilt.fs_fwd_g = rig.tilt_fs_fwd; ct.tilt.fs_back_g = rig.tilt_fs_back; ct.tilt.fs_side_g = rig.tilt_fs_side;
    ct.wo = rig.wash;   // build 43: the washout override (unset: the preset's compiled table, as before)
    ct.mode = rig.cue_mode == 1 ? r14::CueTune::kModeTick : r14::CueTune::kModeFrame;   // build 44: COM:CUEMODE
    if (rig.cue_mode == 1) ct.tick_hz = int(rig.tick_hz);
    return ct.valid();
}

struct LiveChain::Impl {
    IkCtx2 ik;
    r14::CueStage cue;
    r14::PoseStage st;
    r14::PoseGovernor gov;      // 48-gov
    int32_t hist[6][80] = {}; int hi = 0; int64_t sa[6] = {}, sb[6] = {}; LiveChain::RunStats rs;
    r14::PoseInput in;
    r14::PoseTune pt;
    r14m0::LiveGen6 gen;
    int64_t P[6] = {};
    int64_t now = 0;            // the next block's time, us
    uint32_t tick = 0;
    uint32_t n0 = 0;            // the first frame's index (time 0)
    bool have_n0 = false;
    ChainWindow w;
    r14::CueTune ct;
    // Build 44 (COM:CUEMODE TICK, R14FixTick.h): the board's fixed tick. The frames go into the ring at their time (frame_at);
    // the ticker wakes on its grid in the blocks, the pose stage evaluates every 4 ms (div 8), interpolation off.
    bool tickmode = false;
    r14::fixtick::Ticker tk;
    r14::fixtick::Ring ring;
    int64_t tick_us = 2000, t0 = 0;
    bool have_t0 = false;
    r14::CueStage& cs() { return tickmode ? tk.cue : cue; }
    const r14::CueStage& cs() const { return tickmode ? tk.cue : cue; }
};

LiveChain::LiveChain() : m(new Impl()) {}
LiveChain::~LiveChain() {}

bool LiveChain::start(const RigModel& rig, const ChainLane& lane, std::string& err) {
    m.reset(new Impl());
    m_on = false;
    Impl& c = *m;
    const int gear = rig.gear == 1 ? 1 : 2;
    r14gear::slot().store(gear);
    r14limit::slot().store(r14limit::clamp(int32_t(llround(double(rig.limit_deg) * 1000.0))));
    r14::CueTune ct;
    cue_tune_of(rig, ct);
    if (!ct.valid()) { err = "cue settings refused by the board's bounds (CueTune::valid)"; return false; }
    r14::PoseTune& pt = c.pt;
    pt.rate = rig.pose_rate; pt.window = rig.pose_window; pt.lp_hz = rig.pose_lp_hz; pt.lp_q = rig.pose_lp_q; pt.interp = rig.pose_interp != 0;
    pt.div = uint32_t(rig.pose_div); pt.slew_lin = rig.slew_lin; pt.slew_ang = rig.slew_ang; pt.lead = rig.lead; pt.lead_tau = rig.lead_tau;
    pt.in_ms = rig.in_ms; pt.out_ms = rig.out_ms; pt.gap_ms = rig.gap_ms; pt.jump_lin = rig.jump_lin; pt.jump_ang = rig.jump_ang;
    if (!pt.valid()) { err = "pose settings refused by the board's bounds (PoseTune::valid)"; return false; }
    if (lane.win > 0) pt.window = lane.win;   // build 29+: the run's own window replaces COM:TUNE's
    initDefaultStewartConfig(&c.ik.geo);
    c.ik.geo.RD = rig.geo_rd; c.ik.geo.PD = rig.geo_pd; c.ik.geo.ServoArmLengthL1 = rig.geo_l1; c.ik.geo.ConnectingArmLengthL2 = rig.geo_l2;
    c.ik.geo.platformHeight = rig.geo_h; c.ik.geo.theta_r = rig.geo_theta_r; c.ik.geo.theta_p = rig.geo_theta_p;
    c.ik.geo.encoder_ppr = rig.enc_ppr; c.ik.geo.planetary_ratio = rig.planetary; c.ik.geo.virtual_gear = float(gear);
    computeStepsPerDegree(&c.ik.geo);
    { const float z[6] = {0, 0, 0, 0, 0, 0}; calculateAllServoAngles(z, &c.ik.geo, c.ik.home); }
    AxisScaleConfig sc; computeAxisScalesFromGeometry(&sc, &c.ik.geo, rig.scale_margin);
    float scale[6]; for (int i = 0; i < 6; ++i) scale[i] = sc.scale[i];
    c.ct = ct;
    c.tickmode = ct.mode == r14::CueTune::kModeTick;
    if (c.tickmode) {   // build 44: as the board's TICK run (R14Commission.cpp live_raw / cue_task / pose timer)
        pt.interp = false; pt.div = r14::fixtick::kPoseDiv;
        c.tk.start(ct, scale, pt.gap_ms, 0); c.tick_us = 1000000 / ct.tick_hz;
    } else c.cue.start(ct, scale, pt.gap_ms);
    const int32_t zero[6] = {};
    // 48-gov: with the governor on the board evaluates every ~6 ms (MEASURED, FIX34): the replay divider, as tune_replay.cpp.
    if (rig.gov_on && !c.tickmode && rig.gov_sim_div > 0 && !(pt.lp_hz > 0 && double(pt.lp_hz) * 4.0 * double(r14::PoseTune::kTickUs) * double(rig.gov_sim_div) > 1e6)) pt.div = uint32_t(rig.gov_sim_div);
    c.st.start(pt, zero, 63); c.st.live = true;
    if (rig.gov_on) {
        r14::GovTune gt;
        gt.on = true; gt.use = float(rig.gov_use_pm) * 1e-3f; gt.rise = float(rig.gov_rise); gt.ret_tau = float(rig.gov_tau_ms) * 1e-3f;
        gt.vmax = float(rig.gov_vmax > 0 ? rig.gov_vmax : lane.vmax); gt.per = float(rig.gov_per_us) * 1e-6f;
        for (int i = 0; i < 6; ++i) gt.group[i] = uint8_t(rig.gov_groups[i]);
        gt.acc = float(lane.acc);   // build 34b: the accel budget plans to this run's LIVE acc (ause: the board's default 0.95)
        c.gov.init(&c.ik.geo, c.ik.geo.steps_per_degree);
        gt.travel = pt.window - int32_t(lroundf(float(rig.gov_edge_md) * 1e-3f * c.ik.geo.steps_per_degree));
        if (gt.travel < 1) gt.travel = 1;
        if (!gt.valid()) { err = "governor settings refused by the board's bounds (GovTune::valid)"; return false; }
        c.gov.start(gt); c.st.gov = &c.gov;
    }
    r14m0::LiveParams lp; lp.limit = lane.limit; lp.vmax = lane.vmax; lp.w20 = lane.w20; lp.acc = lane.acc; lp.w100 = lane.w100;
    lp.stale_ms = lane.stale_ms; lp.max_s = 240; lp.src = 1; lp.axes = 63; lp.div_max = lane.div_max; lp.win = pt.window; lp.css = lane.css;
    r14m0::LiveCaps caps; caps.w20 = lane.cap_w20; caps.acc = lane.cap_acc; caps.w100 = lane.cap_w100;
    if (const char* w = r14m0::live_caps_refusal(caps)) { err = std::string("ceilings ") + w; return false; }
    if (const char* w = r14m0::live_refusal(lp, caps)) { err = std::string("lane rules ") + w; return false; }
    c.gen.start(lp, 0);
    m_on = true;
    return true;
}

void LiveChain::frame(uint32_t n, const int32_t raw[6]) {
    if (!m_on) return;
    Impl& c = *m;
    t_ik2 = &c.ik;
    if (!c.have_n0) { c.n0 = n; c.have_n0 = true; }
    const int64_t T = n >= c.n0 ? int64_t(n - c.n0) * 10000 : c.now;   // the frame's time on the index (10 ms a frame)
    blocks_to(T);
    float x[6]; for (int i = 0; i < 6; ++i) x[i] = float(raw[i]) * 1e-3f;
    if (c.tickmode) { c.ring.put(T, x); return; }   // build 44: a TICK chain takes frames by time (frame_at); this keeps it safe
    float pose[6];
    const bool okf = c.cue.feed(n, x, T, pose);
    if (okf && c.cue.got == r14::CueStage::FORWARD) {
        for (int i = 0; i < 6; ++i) { c.in.from[i] = c.st.u[i]; c.in.in[i] = pose[i]; }
        c.in.t0 = T; c.in.dur = 10000; ++c.in.seq; c.cue.forwarded(T);
    }
}
// Build 44: one COM:RAWT frame of a TICK run at its time t_us (any clock; the first frame is time 0): the blocks up to it run
// (ticks and evaluations on their grids), then the frame goes into the ring with that time as its arrival.
void LiveChain::frame_at(int64_t t_us, const int32_t raw[6]) {
    if (!m_on) return;
    Impl& c = *m;
    t_ik2 = &c.ik;
    if (!c.have_t0) { c.t0 = t_us; c.have_t0 = true; }
    const int64_t T = t_us - c.t0 > c.now ? t_us - c.t0 : c.now;
    blocks_to(T);
    float x[6]; for (int i = 0; i < 6; ++i) x[i] = float(raw[i]) * 1e-3f;
    c.ring.put(T, x);
}
void LiveChain::blocks_to(int64_t T) {
    Impl& c = *m;
    // The blocks up to this frame's time (at most 60 s of them at once: a long gap is the board's stale path anyway).
    int guard = 0;
    while (c.now < T && guard++ < 120000) {
        if (c.tickmode && c.now % c.tick_us == 0) {
            // Build 44: the cue task's wake (priority above the pose task: before the evaluation of the same instant).
            c.tk.wake(c.now, c.ring);
            if (c.tk.out_set) {
                for (int i = 0; i < 6; ++i) { c.in.from[i] = c.in.in[i]; c.in.in[i] = c.tk.out[i]; }
                if (c.tk.out_new) { c.in.t0 = c.tk.out_rx; c.in.dur = 1; if (!++c.in.seq) ++c.in.seq; }
            }
        }
        if (c.tick % c.pt.div == 0) {
            c.st.evaluate(c.in, c.now, ik_cb2, 63);
            int32_t want[6]; for (int i = 0; i < 6; ++i) want[i] = c.st.want[i];
            c.gen.put6(want, c.now);
        }
        int64_t tg[6]; c.gen.step(tg, c.P, c.now);
        const bool fresh = c.gen.have && !c.gen.was_stale && !c.gen.quit && !c.gen.done;
        int64_t emx = -1, emn = -1; bool fast = false;
        for (int a = 0; a < 6; ++a) {
            const int64_t stp = tg[a] - c.P[a];
            if (stp >= 250 || stp <= -250) fast = true;
            {   // run statistics: S20 now (sa) and S20 of the 20 ms before (sb), in pulses per 40 blocks
                const int32_t o40 = c.hist[a][(c.hi + 40) % 80], o80 = c.hist[a][c.hi];
                c.sa[a] += stp - o40; c.sb[a] += o40 - o80; c.hist[a][c.hi] = int32_t(stp);
                const double v = double(c.sa[a] < 0 ? -c.sa[a] : c.sa[a]) * 50.0, ac = double(c.sa[a] - c.sb[a] < 0 ? c.sb[a] - c.sa[a] : c.sa[a] - c.sb[a]) * 2500.0;
                if (v > c.rs.v_peak[a]) c.rs.v_peak[a] = v;
                if (ac > c.rs.a_peak[a]) c.rs.a_peak[a] = ac;
            }
            // The lag as the board's err_max measures it (LiveShaper, before the block's step): the target in force less the
            // count the block started from.
            int64_t lag = int64_t(c.gen.T[a]) - c.P[a]; if (lag < 0) lag = -lag;
            if (fresh && lag > c.w.err[a]) c.w.err[a] = int32_t(std::min<int64_t>(lag, INT32_MAX));
            c.P[a] = tg[a];
            int64_t e = int64_t(c.gen.T[a]) - c.P[a]; if (e < 0) e = -e;   // after the step: the divergence spread (LiveGen6)
            if (emx < 0 || e > emx) emx = e;
            if (emn < 0 || e < emn) emn = e;
            const int64_t p = c.P[a] < 0 ? -c.P[a] : c.P[a];
            if (p > c.w.peak[a]) c.w.peak[a] = int32_t(std::min<int64_t>(p, INT32_MAX));
        }
        const int32_t spread = fresh && emx >= 0 ? int32_t(std::min<int64_t>(emx - emn, INT32_MAX)) : 0;
        if (spread > c.w.div) c.w.div = spread;
        ++c.w.blocks;
        if (fast) ++c.w.n500;
        if (c.gen.was_stale) ++c.w.stale;
        c.hi = (c.hi + 1) % 80;
        c.now += r14::PoseTune::kTickUs; ++c.tick;
    }
}

LiveChain::RunStats LiveChain::run_stats() const { RunStats r = m->rs; r.ppd = m->ik.geo.steps_per_degree; return r; }
void LiveChain::probe(float pose[6], int64_t counts[6], int32_t& window, int64_t& t_us) const {
    for (int i = 0; i < 6; ++i) { pose[i] = m->st.l[i]; counts[i] = m->P[i]; }
    window = m->pt.window; t_us = m->now;
}
void LiveChain::live_set(const r14::CueLiveValues& v) { if (m_on) m->cs().live_set(v); }
r14::CueLiveValues LiveChain::live_now() const { return m->cs().live_now(); }
r14::CueLiveValues LiveChain::live_arm() const { return m->cs().live_arm; }
bool LiveChain::live_on() const { return m->cs().live_on; }
bool LiveChain::live_slewing() const { return m->cs().live_slewing(); }
uint32_t LiveChain::cue_frames() const { return m->cs().frames; }
uint32_t LiveChain::cue_soft() const { return m->cs().soft; }
uint32_t LiveChain::cue_held() const { return m->cs().held; }
bool LiveChain::tick_mode() const { return m && m->tickmode; }
uint32_t LiveChain::tick_ticks() const { return m->tk.st.ticks; }
bool LiveChain::div_end() const { return m_on && m->gen.div_end; }
int32_t LiveChain::div_peak() const { return m->gen.div_peak; }
const r14::CueTune& LiveChain::cue_tune() const { return m->ct; }
ChainWindow LiveChain::take_window() { ChainWindow w = m->w; m->w = ChainWindow(); return w; }

}  // namespace tune
