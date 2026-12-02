// Tuning wizard: analysis of a replay (SIMULATION). See tune_engine.h.
#include "tune_engine.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>

namespace tune {

static const char* const kEvName[EV_COUNT] = {"SOURCE_CLIP", "SOFT_KNEE", "POSE_BOUND", "IK_LIMIT", "WINDOW", "RATE", "ACCEL", "W20", "W100",
                                              "LANE_CLAMP", "DIVERGENCE", "DRIVE_SPEED", "DRIVE_FOLLOWING", "STREAM_GAP"};
static const char* const kEvMeaning[EV_COUNT] = {
    "telemetry flat-topped at +-100 % (plugin min/max x app gain)",
    "cue output compressed by the soft limit (above 0.8 x lim)",
    "pose clamped at 200 mm / 0.7 rad",
    "arm at the IK servo limit +-60 deg: the board run would end CUE_CLIP",
    "arm count past the run's pose window: the board run would end CUE_CLIP",
    "lane rate rule (vmax) bound: the arm lags",
    "lane accel rule (acc) bound: the arm lags",
    "lane 20 ms window rule (w20) bound: the arm lags",
    "lane 100 ms dwell rule (w100) bound: the arm lags",
    "lane clamp at the travel limit",
    "lane spread over the divergence ceiling: the board run would end LIVE_DIVERGENCE",
    "drive speed over Pn051 after the S-curve (model)",
    "drive following error over Pn103 (model, ASSUMED loop)",
    "the stream's frame index skipped, repeated or stalled (the game / USB, not an axis): the board's cue stage jumps there"};
const char* ev_name(int t) { return t >= 0 && t < EV_COUNT ? kEvName[t] : "?"; }
const char* ev_meaning(int t) { return t >= 0 && t < EV_COUNT ? kEvMeaning[t] : "?"; }
bool ev_hard(int t) { return t == EV_IK_LIMIT || t == EV_WINDOW || t == EV_DIVERGE || t == EV_DRIVE_FE; }
const char* band_name(int b, const RigModel& rig, char* buf, size_t n) {
    if (b == 0) snprintf(buf, n, "<%g Hz", double(rig.band_lo));
    else if (b == 1) snprintf(buf, n, "%g-%g Hz", double(rig.band_lo), double(rig.band_hi));
    else snprintf(buf, n, ">%g Hz", double(rig.band_hi));
    return buf;
}
static const char* const kManName[MAN_COUNT] = {"straight", "kerb/bump", "braking", "trail braking", "turn-in", "mid-corner", "corner exit", "acceleration"};
const char* man_name(int m) { return m >= 0 && m < MAN_COUNT ? kManName[m] : "?"; }

namespace {
// Zero-phase 2nd-order Butterworth low-pass (forward and backward), double precision, steady-state start.
void lp_zero_phase(const std::vector<double>& x, double fc, double fs, std::vector<double>& y) {
    const size_t n = x.size(); y = x;
    if (n < 4 || fc <= 0 || fc >= 0.45 * fs) return;
    const double w = std::tan(M_PI * fc / fs), q = 0.7071067811865476;
    const double nrm = 1.0 / (1.0 + w / q + w * w);
    const double b0 = w * w * nrm, b1 = 2 * b0, b2 = b0, a1 = 2 * (w * w - 1) * nrm, a2 = (1 - w / q + w * w) * nrm;
    auto pass = [&](std::vector<double>& v, bool fwd) {
        double x1 = fwd ? v.front() : v.back(), x2 = x1, y1 = x1, y2 = x1;
        for (size_t i = 0; i < n; ++i) {
            const size_t j = fwd ? i : n - 1 - i;
            const double xi = v[j];
            const double yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1; x1 = xi; y2 = y1; y1 = yi; v[j] = yi;
        }
    };
    pass(y, true); pass(y, false);
}
// The arm-angle Jacobian (deg per mm / per rad) at a pose; backed off along the pose toward home while any arm is at
// the servo limit (the IK clamps there and its slope is 0).
void jacobian(const StewartConfig& geo, const float home[6], const float pose_in[6], double J[6][6]) {
    float pose[6]; memcpy(pose, pose_in, sizeof(pose));
    auto maxang = [&](const float* p) { float a[6]; calculateAllServoAngles(p, &geo, a); float m = 0; for (int i = 0; i < 6; ++i) m = std::max(m, std::fabs(a[i] - home[i])); return m * float(IK_RAD_TO_DEG); };
    if (maxang(pose) > 59.0f) {
        double lo = 0, hi = 1;
        for (int it = 0; it < 14; ++it) {
            const double mid = 0.5 * (lo + hi); float q[6]; for (int i = 0; i < 6; ++i) q[i] = float(pose_in[i] * mid);
            if (maxang(q) > 59.0f) hi = mid; else lo = mid;
        }
        for (int i = 0; i < 6; ++i) pose[i] = float(pose_in[i] * lo);
    }
    for (int j = 0; j < 6; ++j) {
        const float h = j < 3 ? 0.2f : 0.002f;
        float p1[6], p2[6]; memcpy(p1, pose, sizeof(p1)); memcpy(p2, pose, sizeof(p2)); p1[j] += h; p2[j] -= h;
        float a1[6], a2[6]; calculateAllServoAngles(p1, &geo, a1); calculateAllServoAngles(p2, &geo, a2);
        for (int a = 0; a < 6; ++a) J[a][j] = double(a1[a] - a2[a]) * IK_RAD_TO_DEG / (2.0 * h);
    }
}
void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) { size_t bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit; if (i < j) std::swap(a[i], a[j]); }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2 * M_PI / double(len); const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) { std::complex<double> w(1); for (size_t j = 0; j < len / 2; ++j) { auto u = a[i + j], v = a[i + j + len / 2] * w; a[i + j] = u + v; a[i + j + len / 2] = u - v; w *= wl; } }
    }
}
struct Ctx {
    const Replay& r;
    const RigModel& rig;
    StewartConfig geo;
    float home[6];
    size_t N = 0;                       // evals
    double fs = 0;
    std::vector<double> xb[3][6];       // pose band parts, device order (mm, rad)
    explicit Ctx(const Replay& rr) : r(rr), rig(rr.rig) {}
};
// The arm's demand split per app axis and band: kind 0 position, 1 change over W evals, 2 change of the W-eval change
// over H evals (the accel rule's figure). Shares of the components that push the same way as the total.
void attribute(Ctx& c, int arm, size_t k, int kind, size_t W, size_t H, float blame[6][3]) {
    for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) blame[i][b] = 0;
    if (c.N == 0) return;
    if (k >= c.N) k = c.N - 1;
    // The pose the IK was given (the governor's when it is on; = the request when it is off): the arms follow it.
    double J[6][6]; jacobian(c.geo, c.home, c.r.ev[k].gpose, J);
    double comp[6][3]; double tot = 0;
    auto at = [&](int b, int d, size_t i) { return c.xb[b][d][i]; };
    for (int d = 0; d < 6; ++d) for (int b = 0; b < 3; ++b) {
        double v;
        if (kind == 0) v = at(b, d, k);
        else if (kind == 1) { const size_t k0 = k >= W ? k - W : 0; v = at(b, d, k) - at(b, d, k0); }
        else {
            const size_t k0 = k >= W ? k - W : 0, k1 = k >= H ? k - H : 0, k2 = k1 >= W ? k1 - W : 0;
            v = (at(b, d, k) - at(b, d, k0)) - (at(b, d, k1) - at(b, d, k2));
        }
        comp[d][b] = J[arm][d] * v; tot += comp[d][b];
    }
    const double sg = tot >= 0 ? 1.0 : -1.0;
    double sum = 0;
    for (int d = 0; d < 6; ++d) for (int b = 0; b < 3; ++b) sum += std::max(0.0, comp[d][b] * sg);
    for (int d = 0; d < 6; ++d) for (int b = 0; b < 3; ++b) {
        const double v = sum > 1e-12 ? std::max(0.0, comp[d][b] * sg) / sum : 1.0 / 18.0;
        blame[kDevToApp[d]][b] += float(v);
    }
}
void top_of(const float bl[6][3], int& dof, int& band, float& share) {
    dof = 0; band = 0; share = -1;
    for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) if (bl[i][b] > share) { share = bl[i][b]; dof = i; band = b; }
}
float axis_share(const float bl[6][3], int i) { return bl[i][0] + bl[i][1] + bl[i][2]; }
}  // namespace

void welch(const std::vector<float>& x, double fs, int nfft, std::vector<float>& f, std::vector<float>& p) {
    f.clear(); p.clear();
    const size_t n = size_t(nfft);
    if (x.size() < n) return;
    std::vector<double> win(n); double wss = 0;
    for (size_t i = 0; i < n; ++i) { win[i] = 0.5 - 0.5 * std::cos(2 * M_PI * double(i) / double(n)); wss += win[i] * win[i]; }
    std::vector<double> acc(n / 2 + 1, 0.0); int segs = 0;
    for (size_t s = 0; s + n <= x.size(); s += n / 2) {
        double mean = 0; for (size_t i = 0; i < n; ++i) mean += x[s + i]; mean /= double(n);
        std::vector<std::complex<double>> a(n);
        for (size_t i = 0; i < n; ++i) a[i] = (double(x[s + i]) - mean) * win[i];
        fft(a);
        for (size_t i = 0; i <= n / 2; ++i) acc[i] += std::norm(a[i]) * (i == 0 || i == n / 2 ? 1.0 : 2.0) / (fs * wss);
        ++segs;
    }
    for (size_t i = 0; i <= n / 2; ++i) { f.push_back(float(double(i) * fs / double(n))); p.push_back(float(acc[i] / std::max(1, segs))); }
}

KeptStats cue_kept(const float* x, const float* ref, size_t n, size_t stride, double fs, double max_lag_s) {
    KeptStats k;
    if (n < 2 || fs <= 0) return k;
    auto X = [&](size_t i) { return double(x[i * stride]); };
    auto R = [&](size_t i) { return double(ref[i * stride]); };
    double x2 = 0, r2 = 0, d2 = 0;
    for (size_t i = 0; i < n; ++i) { const double d = X(i) - R(i); x2 += X(i) * X(i); r2 += R(i) * R(i); d2 += d * d; }
    if (r2 <= 1e-12) return k;   // nothing to keep: 100 %
    k.amp = std::sqrt(x2 / r2);
    k.match = std::max(0.0, 1.0 - std::sqrt(d2 / r2));
    const size_t L = std::min(n / 2, size_t(std::max(0.0, max_lag_s) * fs + 0.5));
    double best = -2; size_t bl = 0;
    for (size_t lag = 0; lag <= L; ++lag) {   // x lags the reference: x[i] ~ ref[i - lag]
        double xy = 0, xx = 0, rr = 0;
        for (size_t i = lag; i < n; ++i) { xy += X(i) * R(i - lag); xx += X(i) * X(i); rr += R(i - lag) * R(i - lag); }
        const double c = xx > 0 && rr > 0 ? xy / std::sqrt(xx * rr) : 0.0;
        if (c > best + 1e-12) { best = c; bl = lag; }
    }
    k.lag_ms = double(bl) * 1000.0 / fs;
    double e2 = 0, q2 = 0;
    for (size_t i = bl; i < n; ++i) { const double d = X(i) - R(i - bl); e2 += d * d; q2 += R(i - bl) * R(i - bl); }
    k.match_lag = q2 > 0 ? std::max(0.0, 1.0 - std::sqrt(e2 / q2)) : 1.0;
    return k;
}

void analyze(const Replay& r, Analysis& a, const Replay* ref) {
    a = Analysis();
    const RigModel& rig = r.rig;
    Ctx c(r);
    initDefaultStewartConfig(&c.geo);
    c.geo.RD = rig.geo_rd; c.geo.PD = rig.geo_pd; c.geo.ServoArmLengthL1 = rig.geo_l1; c.geo.ConnectingArmLengthL2 = rig.geo_l2;
    c.geo.platformHeight = rig.geo_h; c.geo.theta_r = rig.geo_theta_r; c.geo.theta_p = rig.geo_theta_p;
    c.geo.encoder_ppr = rig.enc_ppr; c.geo.planetary_ratio = rig.planetary; c.geo.virtual_gear = float(rig.gear == 1 ? 1 : 2);
    computeStepsPerDegree(&c.geo);
    { const float z[6] = {0, 0, 0, 0, 0, 0}; calculateAllServoAngles(z, &c.geo, c.home); }
    c.N = r.ev.size(); c.fs = r.eval_dt > 0 ? 1.0 / r.eval_dt : 250.0;
    if (c.N < 10 || r.fr.size() < 10) return;

    // Band split of the pose (device order) at the evaluation rate.
    for (int d = 0; d < 6; ++d) {
        std::vector<double> x(c.N), l1, l2;
        for (size_t k = 0; k < c.N; ++k) x[k] = r.ev[k].gpose[d];   // the IK's pose (build 34: the governed one)
        lp_zero_phase(x, rig.band_lo, c.fs, l1); lp_zero_phase(x, rig.band_hi, c.fs, l2);
        c.xb[0][d] = l1; c.xb[1][d].resize(c.N); c.xb[2][d].resize(c.N);
        for (size_t k = 0; k < c.N; ++k) { c.xb[1][d][k] = l2[k] - l1[k]; c.xb[2][d][k] = x[k] - l2[k]; }
    }
    const double fsf = 100.0;   // frames
    const size_t NF = r.fr.size();
    auto eval_of = [&](double t_s) { long k = long(t_s / r.eval_dt); if (k < 0) k = 0; if (size_t(k) >= c.N) k = long(c.N) - 1; return size_t(k); };
    auto frame_of = [&](double t_s) { long k = long(t_s * fsf); if (k < 0) k = 0; if (size_t(k) >= NF) k = long(NF) - 1; return size_t(k); };

    // Maneuvers from the telemetry (the lap's own values before shaping, app order).
    {
        std::vector<double> sg(NF), sw(NF), hv(NF), sgl, swl, hvl;
        for (size_t i = 0; i < NF; ++i) { sg[i] = r.fr[i].src[0]; sw[i] = r.fr[i].src[1]; hv[i] = r.fr[i].src[2]; }
        lp_zero_phase(sg, 2.0, fsf, sgl); lp_zero_phase(sw, 2.0, fsf, swl); lp_zero_phase(hv, rig.band_hi, fsf, hvl);
        std::vector<double> hf2(NF); for (size_t i = 0; i < NF; ++i) { const double d = hv[i] - hvl[i]; hf2[i] = d * d; }
        a.man.resize(NF);
        double run = 0; const size_t W = 20;
        for (size_t i = 0; i < NF; ++i) {
            run += hf2[i]; if (i >= W) run -= hf2[i - W];
            const double hrms = std::sqrt(std::max(0.0, run) / double(std::min(i + 1, W)));
            const double asw = std::fabs(swl[i]);
            const double rate = i > 0 && i + 1 < NF ? (std::fabs(swl[i + 1]) - std::fabs(swl[i - 1])) * fsf / 2.0 : 0.0;
            int m = MAN_STRAIGHT;
            if (hrms > rig.man_kerb) m = MAN_KERB;
            else if (sgl[i] < -rig.man_brake) m = asw > 0.8 * rig.man_corner ? MAN_TRAIL : MAN_BRAKE;
            else if (rate > rig.man_turnin && asw > 10.0) m = MAN_TURNIN;
            else if (sgl[i] > rig.man_accel && asw > 0.5 * rig.man_corner) m = MAN_EXIT;
            else if (asw > rig.man_corner) m = MAN_CORNER;
            else if (sgl[i] > rig.man_accel) m = MAN_ACCEL;
            a.man[i] = uint8_t(m);
        }
        for (size_t i = 0; i < NF;) {
            size_t j = i; while (j < NF && a.man[j] == a.man[i]) ++j;
            a.segs.push_back({double(i) / fsf, double(j) / fsf, a.man[i]});
            i = j;
        }
    }
    auto man_at = [&](double t) { return int(a.man[frame_of(t)]); };

    // REVIEW R5: stream gaps. A frame whose index skipped rig.gap_frames or more (default 2), did not advance (dup) or came
    // 30 ms or more after the previous one (a stall) is a stream event: the game / USB, not an axis. Grouped into
    // EV_STREAM_GAP events. Single skips (the cadence of a game under 100 Hz) are counted in stream_small_skips.
    std::vector<double> gap_t; std::vector<int> gap_n;
    {
        Event e; bool open = false; size_t last = 0;
        for (size_t k = 1; k < NF; ++k) {
            const FrameRec& f = r.fr[k];
            const bool stall = !f.skip && !f.dup && f.gap_ms >= 30;
            const bool big = f.skip >= std::max<int32_t>(1, rig.gap_frames);
            if (f.skip && !big) ++a.stream_small_skips;
            if (!big && !f.dup && !stall) continue;
            const double t = double(f.t_us) * 1e-6;
            const int n = f.skip ? int(f.skip) : 1;
            gap_t.push_back(t); gap_n.push_back(n);
            ++a.stream_gaps; a.stream_frames_skipped += f.skip; if (f.dup) ++a.stream_dups; if (stall) ++a.stream_stalls;
            if (open && k - last > 10) { a.cue_ev.push_back(e); open = false; }
            if (!open) { e = Event(); e.type = EV_STREAM_GAP; e.t0 = t; e.tp = t; e.peak = 0; e.maneuver = man_at(t); e.gap_t = t; open = true; }
            e.t1 = t; ++e.count; last = k;
            e.stream_gap += n;
            if (double(n) > e.peak) { e.peak = double(n); e.tp = t; }   // peak: the most frames skipped at one step
        }
        if (open) a.cue_ev.push_back(e);
    }
    // The stream gap next to a demand figure at t: a gap at tg counts from one evaluation before it until W + one frame
    // + one evaluation after it. W: one evaluation for the rate, w20 and w100 figures (a skip the cue stage interpolates
    // leaves the net change over 20 / 100 ms as it was: only the step next to the gap is off), the accel rule's 30 ms
    // (a second difference: the spike stays in it for its window), 100 ms for divergence (the lanes catch up after the
    // spike) and 50 ms for the drive model (its S-curve). Returns the frames skipped there (0: none).
    auto gap_near = [&](double t, double W) -> int {
        if (gap_t.empty()) return 0;
        auto it = std::lower_bound(gap_t.begin(), gap_t.end(), t - W - 0.010 - r.eval_dt);
        int n = 0;
        for (; it != gap_t.end() && *it <= t + r.eval_dt; ++it) n = std::max(n, gap_n[size_t(it - gap_t.begin())]);
        return n;
    };
    auto gap_at = [&](double t, double W) -> double {
        auto it = std::lower_bound(gap_t.begin(), gap_t.end(), t - W - 0.010 - r.eval_dt);
        return it != gap_t.end() && *it <= t + r.eval_dt ? *it : -1.0;
    };

    // Band of a cue-side axis event from the frame-rate cue output of that axis.
    std::vector<double> cb[3][6];
    for (int i = 0; i < 6; ++i) {
        std::vector<double> x(NF), l1, l2;
        for (size_t k = 0; k < NF; ++k) x[k] = r.fr[k].cue[i];
        lp_zero_phase(x, rig.band_lo, fsf, l1); lp_zero_phase(x, rig.band_hi, fsf, l2);
        cb[0][i] = l1; cb[1][i].resize(NF); cb[2][i].resize(NF);
        for (size_t k = 0; k < NF; ++k) { cb[1][i][k] = l2[k] - l1[k]; cb[2][i][k] = x[k] - l2[k]; }
        double s2 = 0; for (size_t k = 0; k < NF; ++k) s2 += x[k] * x[k]; a.rms_cue[i] = std::sqrt(s2 / double(NF));
    }
    auto axis_blame = [&](int axis, size_t fk, float bl[6][3]) {
        for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) bl[i][b] = 0;
        double t = 0, v[3]; for (int b = 0; b < 3; ++b) { v[b] = std::fabs(cb[b][axis][fk]); t += v[b]; }
        for (int b = 0; b < 3; ++b) bl[axis][b] = float(t > 0 ? v[b] / t : 1.0 / 3.0);
    };
    auto finish = [&](Event& e) {
        top_of(e.blame, e.dof, e.band, e.share);
        e.maneuver = man_at(e.tp);
    };

    // Cue-side events: per app axis (source clip, soft knee), pose bound, per arm (IK limit, window).
    {
        auto group_axis = [&](int type, int axis, auto test, auto value) {
            Event e; bool open = false; size_t last = 0; double best = -1;
            for (size_t k = 0; k < NF; ++k) {
                if (!test(k)) continue;
                if (open && k - last > 10) { finish(e); a.cue_ev.push_back(e); open = false; }
                const double t = double(r.fr[k].t_us) * 1e-6;
                if (!open) { e = Event(); e.type = type; e.axis = axis; e.t0 = t; best = -1; open = true; }
                e.t1 = t; ++e.count; last = k;
                const double v = value(k);
                if (v > best) { best = v; e.tp = t; e.peak = v; axis_blame(axis, k, e.blame); }
            }
            if (open) { finish(e); a.cue_ev.push_back(e); }
        };
        for (int i = 0; i < 6; ++i) {
            group_axis(EV_SRC_CLIP, i, [&](size_t k) { return (r.fr[k].srcclip >> i) & 1; }, [&](size_t k) { return std::fabs(double(r.fr[k].src[i]) * rig.gain[i] * rig.shape.gain[i]) / 100.0; });
            group_axis(EV_SOFT_KNEE, i, [&](size_t k) { return (r.fr[k].soft >> i) & 1; }, [&](size_t k) { return std::fabs(double(r.fr[k].cue[i])) / (0.8 * rig.lim_pct); });
        }
        {
            Event e; bool open = false; size_t last = 0;
            for (size_t k = 0; k < NF; ++k) {
                if (!r.fr[k].bound) continue;
                const double t = double(r.fr[k].t_us) * 1e-6;
                if (open && k - last > 10) { finish(e); a.cue_ev.push_back(e); open = false; }
                if (!open) {
                    e = Event(); e.type = EV_POSE_BOUND; e.t0 = t; e.tp = t; e.peak = 1.0; open = true;
                    int ax = 0; double m = 0; for (int i = 0; i < 6; ++i) if (std::fabs(r.fr[k].cue[i]) > m) { m = std::fabs(r.fr[k].cue[i]); ax = i; }
                    e.axis = ax; axis_blame(ax, k, e.blame);
                }
                e.t1 = t; ++e.count; last = k;
            }
            if (open) { finish(e); a.cue_ev.push_back(e); }
        }
        for (int arm = 0; arm < 6; ++arm) for (int type : {EV_IK_LIMIT, EV_WINDOW}) {
            Event e; bool open = false; size_t last = 0; double best = -1; size_t kb = 0;
            const double lim = type == EV_IK_LIMIT ? 60.0 : double(rig.win_counts()) / r.ppd;
            for (size_t k = 0; k < c.N; ++k) {
                const uint8_t m = type == EV_IK_LIMIT ? r.ev[k].limited : r.ev[k].win_hit;
                if (!((m >> arm) & 1)) continue;
                const double t = double(r.ev[k].t_us) * 1e-6;
                if (open && k - last > size_t(0.05 / r.eval_dt) + 1) { attribute(c, arm, kb, 0, 0, 0, e.blame); finish(e); a.cue_ev.push_back(e); open = false; }
                if (!open) { e = Event(); e.type = type; e.arm = arm; e.t0 = t; best = -1; open = true; }
                e.t1 = t; ++e.count; last = k;
                const double v = std::fabs(double(r.ev[k].ang[arm])) / lim;
                if (v > best) { best = v; e.tp = t; e.peak = v; kb = k; }
            }
            if (open) { attribute(c, arm, kb, 0, 0, 0, e.blame); finish(e); a.cue_ev.push_back(e); }
        }
    }

    // Demand budgets and lane events per set.
    const size_t n20 = std::max<size_t>(1, size_t(llround(0.020 / r.eval_dt))), n10 = std::max<size_t>(1, n20 / 2), n100 = std::max<size_t>(1, size_t(llround(0.100 / r.eval_dt)));
    if (!gap_t.empty()) {   // R5: how much of the lap the stream-gap free budgets leave out (reported, so it is not hidden)
        const double W[4] = {r.eval_dt, r.eval_dt, 0.030, r.eval_dt}; size_t n[4] = {};
        for (size_t k = 0; k < c.N; ++k) { const double t = double(r.ev[k].t_us) * 1e-6; for (int q = 0; q < 4; ++q) if (gap_near(t, W[q])) ++n[q]; }
        for (int q = 0; q < 4; ++q) a.gap_ex_frac[q] = double(n[q]) / double(c.N);
    }
    int32_t spread_ng_set[2] = {0, 0};
    for (int s = 0; s < 2; ++s) {
        const LaneRun& L = r.lane[s];
        if (!L.ran) continue;
        a.lane_mask |= 1 << s;
        int32_t spread_ng = 0;
        const LaneSet& ls = L.ls;
        const double vb = double(ls.vmax) / 2000.0;
        for (int arm = 0; arm < 6; ++arm) {
            Budget& b = a.bud[s][arm];
            for (size_t k = 0; k < c.N; ++k) {
                const EvalRec& e = r.ev[k];
                const double t = double(e.t_us) * 1e-6;
                const double tr = std::fabs(double(e.ang[arm])) / 60.0;
                if (tr > b.travel) { b.travel = tr; b.t_travel = t; }
                b.window = std::max(b.window, std::fabs(double(e.ang[arm])) * r.ppd / double(rig.win_counts()));
                if (k >= 1) {
                    const double v = std::fabs(double(e.want[arm] - r.ev[k - 1].want[arm])) / r.eval_dt / double(ls.vmax); if (v > b.speed) { b.speed = v; b.t_speed = t; }
                    if (!gap_near(t, r.eval_dt)) b.ng_speed = std::max(b.ng_speed, v);
                }
                if (k >= n20) {
                    const double v = std::fabs(double(e.want[arm] - r.ev[k - n20].want[arm])) / double(ls.w20); if (v > b.w20) { b.w20 = v; b.t_w20 = t; }
                    if (!gap_near(t, r.eval_dt)) b.ng_w20 = std::max(b.ng_w20, v);
                }
                if (k >= n20 + n10) {
                    const double d0 = double(e.want[arm] - r.ev[k - n20].want[arm]), d1 = double(r.ev[k - n10].want[arm] - r.ev[k - n10 - n20].want[arm]);
                    const double v = std::fabs(d0 - d1) / double(ls.acc); if (v > b.acc) { b.acc = v; b.t_acc = t; }
                    if (!gap_near(t, 0.030)) b.ng_acc = std::max(b.ng_acc, v);
                }
                if (ls.w100 > 0 && k >= n100) {
                    const double v = std::fabs(double(e.want[arm] - r.ev[k - n100].want[arm])) / double(ls.w100); if (v > b.w100) { b.w100 = v; b.t_w100 = t; }
                    if (!gap_near(t, r.eval_dt)) b.ng_w100 = std::max(b.ng_w100, v);
                }
            }
            b.gap_speed = gap_near(b.t_speed, r.eval_dt) > 0;
            float bl[6][3];
            attribute(c, arm, eval_of(b.t_speed), 1, 1, 0, bl); for (int i = 0; i < 6; ++i) b.share_speed[i] = axis_share(bl, i);
            attribute(c, arm, eval_of(b.t_travel), 0, 0, 0, bl); for (int i = 0; i < 6; ++i) b.share_travel[i] = axis_share(bl, i);
            // Delivered: the steps, and the drive model (S-curve as two moving averages Ta, Ts; ASSUMED form).
            const size_t NB = L.blk.size();
            const size_t ta = std::max<size_t>(1, size_t(llround(rig.pn111 * 2.0))), ts = std::max<size_t>(1, size_t(llround(rig.pn112 * 2.0)));
            std::vector<double> m1(NB, 0.0);
            double s40 = 0, s200 = 0, sa = 0, sb = 0, peak_rate = 0;
            for (size_t k = 0; k < NB; ++k) {
                const double st = L.blk[k].step[arm];
                b.d_speed = std::max(b.d_speed, std::fabs(st) / vb);
                s40 += st; if (k >= 40) s40 -= L.blk[k - 40].step[arm];
                s200 += st; if (k >= 200) s200 -= L.blk[k - 200].step[arm];
                b.d_w20 = std::max(b.d_w20, std::fabs(s40) / double(ls.w20));
                if (ls.w100 > 0) b.d_w100 = std::max(b.d_w100, std::fabs(s200) / double(ls.w100));
                sa += st; if (k >= ta) sa -= L.blk[k - ta].step[arm];
                m1[k] = sa / double(ta);
                sb += m1[k]; if (k >= ts) sb -= m1[k - ts];
                peak_rate = std::max(peak_rate, std::fabs(sb / double(ts)) * 2000.0);
            }
            b.drv_speed = peak_rate * rig.motor_rpm_per_pps() / double(rig.pn051 > 0 ? rig.pn051 : 3000);
            // REVIEW R3: the delivered drive speed cannot pass the lane rate cap. When vmax in rpm is at or below Pn051
            // (gear 1: 500k pps = 3000 rpm), drv_speed is the rate rule seen again: shown, not judged.
            b.drv_speed_judged = double(ls.vmax) * rig.motor_rpm_per_pps() > double(rig.pn051 > 0 ? rig.pn051 : 3000) * 1.0001;
            const double counts_per_pulse = double(rig.pn098) / double(rig.pn102 > 0 ? rig.pn102 : 1);
            b.drv_fe = peak_rate * counts_per_pulse / double(rig.kp_assumed > 0 ? rig.kp_assumed : 60.0) / (double(rig.pn103) * 1000.0);
        }
        // Lane rule events from the block hits.
        const size_t NB = L.blk.size();
        const int types[5] = {EV_RATE, EV_ACC, EV_W20, EV_W100, EV_CLAMP};
        // A rule hit whose demand over its own window stays below 1 - margin is the lane chasing the target the pose
        // stage moves once per evaluation (div x 500 us): it catches up inside that window. Kept in the hit counts,
        // not an event (chase_events).
        auto keep = [&](Event& e, int kind, size_t W, size_t kb) {
            if (e.type != EV_CLAMP && e.peak < 1.0 - double(rig.margin)) { ++a.chase_events[s]; return; }
            attribute(c, e.arm, kb, kind, W, n10, e.blame); finish(e);
            if (e.type != EV_CLAMP) {   // REVIEW R5: a rule hit whose peak demand window holds a stream gap
                const double Wt = e.type == EV_ACC ? 0.030 : r.eval_dt;
                e.stream_gap = gap_near(e.tp, Wt); if (e.stream_gap) e.gap_t = gap_at(e.tp, Wt);
            }
            a.ev[s].push_back(e);
        };
        for (int arm = 0; arm < 6; ++arm) for (int rb = 0; rb < 5; ++rb) {
            Event e; bool open = false; size_t last = 0; double best = -1; size_t kb = 0;
            for (size_t k = 0; k < NB; ++k) {
                if (!((L.blk[k].hit[arm] >> rb) & 1)) continue;
                const double t = double(k) * 0.0005;
                if (open && k - last > 100) {
                    const int kind = rb == 4 ? 0 : rb == 1 ? 2 : 1; const size_t W = rb == 0 ? 1 : rb == 3 ? n100 : n20;
                    keep(e, kind, W, kb); open = false;
                }
                if (!open) { e = Event(); e.type = types[rb]; e.lane_set = s; e.arm = arm; e.t0 = t; best = -1; open = true; }
                e.t1 = t; ++e.count; last = k;
                // The demand ratio at this time (from the evaluations).
                const size_t ke = eval_of(t);
                double v = 0;
                if (rb == 0 && ke >= 1) v = std::fabs(double(r.ev[ke].want[arm] - r.ev[ke - 1].want[arm])) / r.eval_dt / double(ls.vmax);
                else if (rb == 2 && ke >= n20) v = std::fabs(double(r.ev[ke].want[arm] - r.ev[ke - n20].want[arm])) / double(ls.w20);
                else if (rb == 3 && ke >= n100 && ls.w100 > 0) v = std::fabs(double(r.ev[ke].want[arm] - r.ev[ke - n100].want[arm])) / double(ls.w100);
                else if (rb == 1 && ke >= n20 + n10) v = std::fabs(double(r.ev[ke].want[arm] - r.ev[ke - n20].want[arm]) - double(r.ev[ke - n10].want[arm] - r.ev[ke - n10 - n20].want[arm])) / double(ls.acc);
                else if (rb == 4) v = std::fabs(double(r.ev[ke].ang[arm])) * r.ppd / double(rig.limit_counts());
                if (v > best) { best = v; e.tp = t; e.peak = v; kb = ke; }
            }
            if (open) {
                const int kind = rb == 4 ? 0 : rb == 1 ? 2 : 1; const size_t W = rb == 0 ? 1 : rb == 3 ? n100 : n20;
                keep(e, kind, W, kb);
            }
        }
        // Divergence: spread over the ceiling (fresh blocks), an event until it falls under half.
        {
            Event e; bool open = false; int32_t best = -1; size_t kbk = 0;
            for (size_t k = 0; k < NB; ++k) {
                const BlockRec& bk = L.blk[k];
                const double t = double(k) * 0.0005;
                if (bk.fresh && bk.spread > L.div_judge) {
                    if (!open) { e = Event(); e.type = EV_DIVERGE; e.lane_set = s; e.t0 = t; best = -1; open = true; }
                    e.t1 = t; ++e.count;
                    if (bk.spread > best) { best = bk.spread; e.tp = t; e.peak = double(bk.spread) / double(L.div_judge); kbk = k; }
                } else if (open && bk.spread <= L.div_judge / 2) {
                    // The lane that lags most at the peak: its 100 ms change.
                    const size_t ke = eval_of(double(kbk) * 0.0005);
                    int arm = 0; double m = -1;
                    for (int q = 0; q < 6; ++q) { const double v = ke >= n100 ? std::fabs(double(r.ev[ke].want[q] - r.ev[ke - n100].want[q])) : 0; if (v > m) { m = v; arm = q; } }
                    e.arm = arm; attribute(c, arm, ke, 1, n100, 0, e.blame); finish(e);
                    e.stream_gap = gap_near(e.tp, 0.100); if (e.stream_gap) e.gap_t = gap_at(e.tp, 0.100);
                    a.ev[s].push_back(e); open = false;
                }
                if (bk.fresh && !gap_near(t, 0.100)) spread_ng = std::max(spread_ng, bk.spread);
            }
            if (open) {
                const size_t ke = eval_of(double(kbk) * 0.0005); int arm = 0; double m = -1;
                for (int q = 0; q < 6; ++q) { const double v = ke >= n100 ? std::fabs(double(r.ev[ke].want[q] - r.ev[ke - n100].want[q])) : 0; if (v > m) { m = v; arm = q; } }
                e.arm = arm; attribute(c, arm, ke, 1, n100, 0, e.blame); finish(e);
                e.stream_gap = gap_near(e.tp, 0.100); if (e.stream_gap) e.gap_t = gap_at(e.tp, 0.100);
                a.ev[s].push_back(e);
            }
        }
        // Drive model events (one per arm at most: its peak) when over; drive speed only when judged (R3).
        for (int arm = 0; arm < 6; ++arm) {
            const Budget& b = a.bud[s][arm];
            for (int type : {EV_DRIVE_SPEED, EV_DRIVE_FE}) {
                const double v = type == EV_DRIVE_SPEED ? b.drv_speed : b.drv_fe;
                if (v <= 1.0 || (type == EV_DRIVE_SPEED && !b.drv_speed_judged)) continue;
                Event e; e.type = type; e.lane_set = s; e.arm = arm; e.t0 = e.t1 = e.tp = b.t_speed; e.count = 1; e.peak = v;
                attribute(c, arm, eval_of(b.t_speed), 1, n20, 0, e.blame); finish(e);
                e.stream_gap = gap_near(e.tp, 0.050); if (e.stream_gap) e.gap_t = gap_at(e.tp, 0.050);
                a.ev[s].push_back(e);
            }
        }
        spread_ng_set[s] = spread_ng;
    }

    // Weighted blame, verdicts and sentences.
    const double lim = 1.0 - double(rig.margin);
    for (int s = 0; s < 2; ++s) {
        if (!((a.lane_mask >> s) & 1)) continue;
        std::vector<const Event*> all;
        for (const Event& e : a.cue_ev) all.push_back(&e);
        for (const Event& e : a.ev[s]) all.push_back(&e);
        for (const Event* e : all) {
            ++a.ev_count[s][e->type];
            if (ev_hard(e->type)) ++a.hard[s];
            if (e->type == EV_STREAM_GAP) continue;   // R5: the stream, not an axis (shown, never blamed)
            if (e->stream_gap) { ++a.events_on_gap[s]; if (ev_hard(e->type)) ++a.hard_on_gap[s]; continue; }
            const double w = (ev_hard(e->type) ? 3.0 : 1.0) * std::max(0.05, e->peak - lim) * std::log2(2.0 + double(e->count));
            if (e->type == EV_SRC_CLIP) continue;   // the source flat-top is shown, but it is not the rig's limit
            for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) a.blame[s][i][b] += w * e->blame[i][b];
        }
        double worst = 0, worst_ng = 0;
        for (int arm = 0; arm < 6; ++arm) {
            const Budget& b = a.bud[s][arm];
            const double ds = b.drv_speed_judged ? b.drv_speed : 0.0;   // R3
            for (double v : {b.travel, b.window, b.speed, b.w20, b.acc, b.w100, ds, b.drv_fe}) worst = std::max(worst, v);
            for (double v : {b.travel, b.window, b.ng_speed, b.ng_w20, b.ng_acc, b.ng_w100, ds, b.drv_fe}) worst_ng = std::max(worst_ng, v);
        }
        const LaneRun& L = r.lane[s];
        worst = std::max(worst, L.div_judge > 0 ? double(L.spread_max) / double(L.div_judge) : 0.0);
        worst_ng = std::max(worst_ng, L.div_judge > 0 ? double(spread_ng_set[s]) / double(L.div_judge) : 0.0);
        a.worst[s] = worst;
        a.ok[s] = a.hard[s] == 0 && worst <= lim;
        a.worst_ex_gap[s] = worst_ng;
        a.ok_ex_gap[s] = a.hard[s] - a.hard_on_gap[s] == 0 && worst_ng <= lim;

        // Sentences: the hard events first, then the most severe.
        std::vector<const Event*> ord;
        for (const Event* e : all) if (e->type != EV_SRC_CLIP && e->type != EV_STREAM_GAP) ord.push_back(e);
        std::sort(ord.begin(), ord.end(), [](const Event* x, const Event* y) {
            const bool hx = ev_hard(x->type), hy = ev_hard(y->type);
            if (hx != hy) return hx;
            return x->peak > y->peak;
        });
        char bb[32];
        if (a.stream_gaps) {   // R5: the stream first, so its events are not read as an axis's
            char t[400];
            snprintf(t, sizeof(t), "Stream: %u gaps in the lap's frame index (%u frames skipped, %u repeated, %u stalls of 30 ms or more): the game / USB, not an axis. "
                     "%d limit events sit on a gap (%d of them hard) and are not blamed on an axis. (%u single skips besides, interpolated by the cue stage, not gaps.)",
                     a.stream_gaps, a.stream_frames_skipped, a.stream_dups, a.stream_stalls, a.events_on_gap[s], a.hard_on_gap[s], a.stream_small_skips);
            a.lines[s].push_back(t);
        }
        for (size_t i = 0; i < ord.size() && i < 25; ++i) {
            const Event& e = *ord[i];
            char t[640];
            char who[32]; if (e.arm >= 0) snprintf(who, sizeof(who), "arm %d", e.arm); else snprintf(who, sizeof(who), "%s", kAxisName[e.axis < 0 ? 0 : e.axis]);
            if (e.stream_gap) {
                snprintf(t, sizeof(t), "%.2f s (%s): %s %s at %.0f %% of its limit%s, on a stream gap (%d frame%s skipped or stalled at %.3f s): the game / USB stream, "
                         "not an axis; not blamed. A setting cannot fix this one; a steadier stream (or the cue stage's interpolation) can.",
                         e.tp, man_name(e.maneuver), who, ev_name(e.type), e.peak * 100.0, ev_hard(e.type) ? " [a board run would end here]" : "",
                         e.stream_gap, e.stream_gap == 1 ? "" : "s", e.gap_t);
                a.lines[s].push_back(t);
                continue;
            }
            snprintf(t, sizeof(t), "%.2f s (%s): %s %s at %.0f %% of its limit%s. You are clipping here because this %s was too hard on %s (%s, %.0f %% of the demand). Detune or filter %s.",
                     e.tp, man_name(e.maneuver), who, ev_name(e.type), e.peak * 100.0, ev_hard(e.type) ? " [a board run would end here]" : "",
                     man_name(e.maneuver), kAxisName[e.dof], band_name(e.band, rig, bb, sizeof(bb)), e.share * 100.0, kAxisName[e.dof]);
            a.lines[s].push_back(t);
        }
        double tot = 0; for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) tot += a.blame[s][i][b];
        for (int i = 0; i < 6; ++i) {
            const double sh = tot > 0 ? (a.blame[s][i][0] + a.blame[s][i][1] + a.blame[s][i][2]) / tot : 0;
            int bmax = 0; for (int b = 1; b < 3; ++b) if (a.blame[s][i][b] > a.blame[s][i][bmax]) bmax = b;
            // The maneuver that most often goes with this axis's events.
            int mc[MAN_COUNT] = {};
            for (const Event* e : all) if (e->dof == i && e->type != EV_SRC_CLIP && e->type != EV_STREAM_GAP && !e->stream_gap) ++mc[e->maneuver];
            int mm = 0; for (int m = 1; m < MAN_COUNT; ++m) if (mc[m] > mc[mm]) mm = m;
            char t[400];
            snprintf(t, sizeof(t), "%s: %.0f %% of the weighted limit demand, mostly %s, most often in %s", kAxisName[i], sh * 100.0,
                     band_name(bmax, rig, bb, sizeof(bb)), mc[mm] ? man_name(mm) : "(no events)");
            a.axis_lines[s].push_back(t);
        }
    }

    // Spectra.
    {
        std::vector<float> x(NF);
        for (int i = 0; i < 6; ++i) {
            for (size_t k = 0; k < NF; ++k) x[k] = r.fr[k].cue[i];
            std::vector<float> f; welch(x, fsf, NF >= 1024 ? 512 : 128, f, a.spec_cue[i]);
            if (i == 0) a.spec_f = f;
        }
        std::vector<float> y(c.N);
        const int nfa = c.N >= 4096 ? 1024 : 256;
        for (int arm = 0; arm < 6; ++arm) {
            for (size_t k = 0; k < c.N; ++k) y[k] = r.ev[k].ang[arm];
            std::vector<float> f; welch(y, c.fs, nfa, f, a.spec_arm[arm]);
            if (arm == 0) a.spec_fa = f;
        }
    }
    // Cue kept against the reference replay (identity shaping), per app axis (REVIEW R4): amplitude kept, the lag, the
    // shape match (1 - nrmse as it is: lag counts as loss) and the match with the lag taken out.
    if (ref && ref->fr.size() == NF) {
        a.have_ref = true;
        std::vector<float> xs(NF), rs(NF);
        for (int i = 0; i < 6; ++i) {
            for (size_t k = 0; k < NF; ++k) { xs[k] = r.fr[k].cue[i]; rs[k] = ref->fr[k].cue[i]; }
            const KeptStats k = cue_kept(xs.data(), rs.data(), NF, 1, fsf);
            a.kept[i] = k.match; a.amp_kept[i] = k.amp; a.lag_ms[i] = k.lag_ms; a.match_lag[i] = k.match_lag;
        }
    }
    // Build 34 pose governor: what it gave up (SIMULATION; the gov_sim definitions of DESIGN.md / FIX34): per app axis the
    // governed pose against the request (mean, p99, max), the share of the requested motion delivered, how often each group's
    // fraction is below 1, the episodes (merged within 200 ms) with their maneuver, and where the heave was given up.
    if (r.gov_on && c.N > 1) {
        GovAnalysis& G = a.gov; G.on = true;
        std::vector<float> gu[6];
        double mr[6] = {}, mg[6] = {}, sum_gu[6] = {};
        uint64_t lt1[3] = {};
        double man_sum[MAN_COUNT] = {}, man_tot = 0;
        const double dt = r.eval_dt > 0 ? r.eval_dt : 0.006;
        std::vector<char> act(c.N, 0);
        for (size_t k = 0; k < c.N; ++k) {
            const EvalRec& e = r.ev[k];
            for (int d = 0; d < 6; ++d) {
                const int ax = kDevToApp[d];
                const double sc = d < 3 ? 1.0 : double(IK_RAD_TO_DEG);
                const double x = std::fabs(double(e.pose[d]) - double(e.gpose[d])) * sc;
                gu[ax].push_back(float(x)); sum_gu[ax] += x;
                if (x > G.ax[ax].max) { G.ax[ax].max = x; G.ax[ax].t_max = double(e.t_us) * 1e-6; }
                if (k) {
                    mr[ax] += std::fabs(double(e.pose[d]) - double(r.ev[k - 1].pose[d])) * sc;
                    mg[ax] += std::fabs(double(e.gpose[d]) - double(r.ev[k - 1].gpose[d])) * sc;
                }
            }
            for (int g = 0; g < 3; ++g) {
                if (e.gs[g] < 1.0f) { ++lt1[g]; act[k] = 1; }
                if (e.gs[g] < G.s_min[g]) G.s_min[g] = e.gs[g];
            }
            const double hv = std::fabs(double(e.pose[2]) - double(e.gpose[2])) * dt;   // heave (device z = app heave) mm x s
            man_sum[man_at(double(e.t_us) * 1e-6)] += hv; man_tot += hv;
        }
        for (int i = 0; i < 6; ++i) {
            GovAxis& A = G.ax[i];
            A.mean = gu[i].empty() ? 0 : sum_gu[i] / double(gu[i].size());
            if (!gu[i].empty()) {
                std::vector<float> v = gu[i];
                const size_t q = std::min(v.size() - 1, size_t(0.99 * double(v.size())));
                std::nth_element(v.begin(), v.begin() + long(q), v.end());
                A.p99 = v[q];
            }
            A.delivered = mr[i] > 1e-9 ? mg[i] / mr[i] : 1.0;
        }
        for (int g = 0; g < 3; ++g) G.below1_pct[g] = 100.0 * double(lt1[g]) / double(c.N);
        for (int m = 0; m < MAN_COUNT; ++m) G.man_share[m] = man_tot > 0 ? 100.0 * man_sum[m] / man_tot : 0.0;
        // Episodes: evaluations with a fraction below 1, merged when less than 200 ms apart.
        const size_t merge = size_t(std::max(1.0, 0.2 / dt));
        for (size_t k = 0; k < c.N;) {
            if (!act[k]) { ++k; continue; }
            size_t j = k, last = k;
            while (j < c.N && (act[j] || j - last <= merge)) { if (act[j]) last = j; ++j; }
            GovEpisode ep; ep.t0 = double(r.ev[k].t_us) * 1e-6; ep.t1 = double(r.ev[last].t_us) * 1e-6 + dt;
            int mc[MAN_COUNT] = {};
            double best = -1;
            for (size_t i = k; i <= last; ++i) {
                const EvalRec& e = r.ev[i];
                for (int g = 0; g < 3; ++g) ep.s_min[g] = std::min(ep.s_min[g], e.gs[g]);
                ep.heave_max = std::max(ep.heave_max, std::fabs(double(e.pose[2]) - double(e.gpose[2])));
                for (int d = 0; d < 6; ++d) {   // the axis with the most given up (mm, or deg x 10 so 1 deg weighs as 10 mm)
                    const double w = std::fabs(double(e.pose[d]) - double(e.gpose[d])) * (d < 3 ? 1.0 : 10.0 * double(IK_RAD_TO_DEG));
                    if (w > best) { best = w; ep.axis = kDevToApp[d]; ep.giveup_max = std::fabs(double(e.pose[d]) - double(e.gpose[d])) * (d < 3 ? 1.0 : double(IK_RAD_TO_DEG)); }
                }
                ++mc[man_at(double(e.t_us) * 1e-6)];
            }
            int mm = 0; for (int m = 1; m < MAN_COUNT; ++m) if (mc[m] > mc[mm]) mm = m;
            ep.maneuver = mm;
            if (ep.t1 - ep.t0 <= 0.150 + 1e-9) ++G.short_eps; else ++G.long_eps;
            G.episodes.push_back(ep);
            k = j;
        }
        // The owner's sentences.
        char t[600];
        static const char* const kGrp[3] = {"first", "second", "last"};
        snprintf(t, sizeof(t), "Governor ON (SIMULATION, replayed at %.1f ms evaluations, budget period %s): it trimmed the %s group %.2f %% of the time "
                 "(smallest fraction %.2f), the second %.2f %% (%.2f) and the last %.2f %% (%.2f). Every arm still got one real pose (the governor never moves an axis against the request: firmware host test).",
                 dt * 1e3, r.gov_dt_used > 0 ? (std::to_string(int(std::lround(r.gov_dt_used * 1e6))) + " us").c_str() : "nominal", kGrp[0],
                 G.below1_pct[0], G.s_min[0], G.below1_pct[1], G.s_min[1], G.below1_pct[2], G.s_min[2]);
        G.lines.push_back(t);
        for (int i = 0; i < 6; ++i) {
            const GovAxis& A = G.ax[i];
            const char* u = i < 3 ? "mm" : "deg";
            if (A.max < (i < 3 ? 0.05 : 0.005)) { snprintf(t, sizeof(t), "%s: nothing given up (100 %% of its requested motion delivered).", kAxisName[i]); G.lines.push_back(t); continue; }
            snprintf(t, sizeof(t), "%s: %.1f %% of the requested motion delivered; given up mean %.2f %s, p99 %.2f %s, most %.1f %s at %.2f s (%s).",
                     kAxisName[i], A.delivered * 100.0, A.mean, u, A.p99, u, A.max, u, A.t_max, man_name(man_at(A.t_max)));
            G.lines.push_back(t);
        }
        if (man_tot > 0) {
            std::vector<int> order; for (int m = 0; m < MAN_COUNT; ++m) order.push_back(m);
            std::sort(order.begin(), order.end(), [&](int x, int y) { return G.man_share[x] > G.man_share[y]; });
            std::string w;
            for (int i = 0; i < 3; ++i) if (G.man_share[order[size_t(i)]] >= 1.0) {
                char b[64]; snprintf(b, sizeof(b), "%s%s %.0f %%", w.empty() ? "" : ", ", man_name(order[size_t(i)]), G.man_share[order[size_t(i)]]);
                w += b;
            }
            snprintf(t, sizeof(t), "Where the heave was given up (mm x s): %s. %u episodes: %u short (150 ms or less: bump / kerb texture), %u longer (swell, crest, long braking zone).",
                     w.c_str(), unsigned(G.episodes.size()), G.short_eps, G.long_eps);
            G.lines.push_back(t);
        }
        snprintf(t, sizeof(t), "Board-style counters: %u evaluations, cuts %u / %u / %u, all held %u, near the travel edge %u, travel yields %u, travel planned to %d pulses.",
                 r.gov_evals, r.gov_cut[0], r.gov_cut[1], r.gov_cut[2], r.gov_held, r.gov_edge, r.gov_yielded, int(r.gov_travel));
        G.lines.push_back(t);
        for (int s = 0; s < 2; ++s) {
            if (!r.lane[s].ran) continue;
            uint32_t n = a.ev_count[s][EV_DIVERGE];
            snprintf(t, sizeof(t), "Set %c with the governor in front: %u divergence event%s, spread max %d pulses (judge %d). With the defaults the PC sims show 0 lane misses and 0 ended laps on 12 laps (FIX34); "
                     "anything over the line here is worth a look.", 'A' + s, n, n == 1 ? "" : "s", r.lane[s].spread_max, r.lane[s].div_judge);
            G.lines.push_back(t);
        }
    }
    a.valid = true;
}

}  // namespace tune
