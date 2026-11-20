// Baked runs as a motion source for the Test Sequences. See baked_run.h.
#include "baked_run.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace baked {
namespace {

const double kPi = 3.14159265358979323846;

uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t rd32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

std::string text(const char* f, double a = 0, double b = 0, double c = 0) {
    char buf[256];
    snprintf(buf, sizeof(buf), f, a, b, c);
    return buf;
}

}  // namespace

uint32_t crc32(const uint8_t* d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) {
        c ^= d[i];
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(c & 1)));
    }
    return ~c;
}

bool parseM6p(const uint8_t* data, size_t size, M6pFile& out, std::string& why) {
    out = M6pFile{};
    if (!data || size < 64) { why = "file is shorter than the 64-byte header"; return false; }
    const bool v1 = memcmp(data, "M6P1", 4) == 0, v2 = memcmp(data, "M6P2", 4) == 0;
    if (!v1 && !v2) { why = "not an .m6p file (magic is neither M6P1 nor M6P2)"; return false; }
    out.version = v1 ? 1 : 2;
    out.rate_hz = rd16(data + 6);
    out.count = rd32(data + 8);
    out.loop_point = rd32(data + 12);
    char name[33];
    memcpy(name, data + 16, 32);
    name[32] = 0;
    out.name = name;
    out.crc_stored = rd32(data + 52);
    size_t stride = 12;
    if (v2) {
        if (data[48] != 1 || data[49] != 6) { why = "M6P2 file is not 6 x float32"; return false; }
        stride = 24;
    } else {
        out.bits = rd16(data + 48);
        if (out.bits < 8 || out.bits > 16) { why = "M6P1 bit depth must be 8..16"; return false; }
    }
    if (out.rate_hz <= 0 || out.count == 0) { why = "file has no frames or no sample rate"; return false; }
    if (out.count > 20000000u) { why = "frame count is not plausible"; return false; }
    const size_t bytes = (size_t)out.count * stride;
    if (64 + bytes > size) { why = "file is truncated: the header promises more frames than the file holds"; return false; }
    const uint8_t* p = data + 64;
    out.crc_actual = crc32(p, bytes);
    out.pct.resize((size_t)out.count * 6);
    if (v2) {
        for (size_t i = 0; i < out.pct.size(); ++i) {
            const uint32_t u = rd32(p + i * 4);
            float f;
            memcpy(&f, &u, 4);
            if (!std::isfinite(f)) { why = "file holds a value that is not a number"; out.pct.clear(); return false; }
            out.pct[i] = f;
        }
    } else {
        const double home = ((1u << out.bits) - 1u) * 0.5;
        for (size_t k = 0; k < out.count; ++k) {
            float v[6];
            for (int i = 0; i < 6; ++i) v[i] = (float)((rd16(p + (k * 6 + i) * 2) - home) / home * 100.0);
            std::swap(v[0], v[1]);   // wire order -> app order
            for (int i = 0; i < 6; ++i) out.pct[k * 6 + i] = v[i];
        }
    }
    return true;
}

bool loadM6p(const std::string& path, M6pFile& out, std::string& why) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { why = "cannot open " + path; return false; }
    std::vector<uint8_t> data;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        data.insert(data.end(), buf, buf + n);
        if (data.size() > 600u * 1024u * 1024u) break;
    }
    fclose(f);
    return parseM6p(data.data(), data.size(), out, why);
}

double mostActiveStart(const std::vector<float>& pct, double rate_hz, double window_s) {
    const size_t n = pct.size() / 6;
    if (n < 2 || rate_hz <= 0) return 0.0;
    const size_t w = (size_t)std::llround(window_s * rate_hz);
    if (w < 1 || w >= n - 1) return 0.0;
    // activity[k] = sum over axes of |pct[k + 1] - pct[k]|
    std::vector<double> prefix(n, 0.0);
    for (size_t k = 0; k + 1 < n; ++k) {
        double a = 0.0;
        for (int i = 0; i < 6; ++i) a += std::fabs((double)pct[(k + 1) * 6 + i] - (double)pct[k * 6 + i]);
        prefix[k + 1] = prefix[k] + a;
    }
    size_t best = 0;
    double best_sum = -1.0;
    for (size_t k = 0; k + w < n; ++k) {
        const double s = prefix[k + w] - prefix[k];
        if (s > best_sum) { best_sum = s; best = k; }
    }
    return (double)best / rate_hz;
}

std::vector<float> resampleSlice(const std::vector<float>& pct, double rate_hz, double start_s,
                                 double duration_s, double speed, double out_rate_hz) {
    std::vector<float> out;
    const size_t n = pct.size() / 6;
    if (n == 0 || rate_hz <= 0 || out_rate_hz <= 0 || duration_s <= 0 || speed <= 0) return out;
    const size_t m = (size_t)std::floor(duration_s * out_rate_hz + 1e-9) + 1;
    out.resize(m * 6);
    for (size_t k = 0; k < m; ++k) {
        double x = (start_s + (double)k * speed / out_rate_hz) * rate_hz;
        if (x < 0) x = 0;
        if (x > (double)(n - 1)) x = (double)(n - 1);
        const size_t i0 = (size_t)x, i1 = std::min(i0 + 1, n - 1);
        const float f = (float)(x - (double)i0);
        for (int a = 0; a < 6; ++a) out[k * 6 + a] = pct[i0 * 6 + a] * (1.0f - f) + pct[i1 * 6 + a] * f;
    }
    return out;
}

void percentToPose(const float pct[6], const AxisRange& r, double pose[6]) {
    double phys[6];
    for (int i = 0; i < 6; ++i) {
        phys[i] = (double)pct[i] / 100.0 * r.scale[i];
        if (r.is_angle[i]) phys[i] *= kPi / 180.0;
    }
    pose[0] = phys[1];   // x = lateral = sway
    pose[1] = phys[0];   // y = longitudinal = surge
    for (int i = 2; i < 6; ++i) pose[i] = phys[i];
}

const char* limiterName(Limiter l) {
    switch (l) {
    case Limiter::Angle: return "arm angle limit";
    case Limiter::Window: return "firmware window";
    case Limiter::Rate: return "pulse rate";
    case Limiter::PoseRange: return "pose range of COM:POSE";
    case Limiter::ServoLimit: return "servo limit of the IK";
    default: return "nothing (source used at full scale)";
    }
}

ScaleResult buildTrack(const std::vector<double>& pose, double rate_hz, const ScaleRequest& rq,
                       const IkFn& ik, const std::string& label) {
    using tseq::kPulsesPerDeg;
    ScaleResult r;
    const size_t n = pose.size() / 6;
    if (!ik) { r.why = "no IK available"; return r; }
    if (rq.mask < 1 || rq.mask > 63) { r.why = "select at least one motor"; return r; }
    if (!(rq.limit_deg > 0.0) || rq.limit_deg > tseq::kAmpMaxDeg + 1e-9) {
        r.why = text("the arm angle limit must be above 0 and at most %.0f deg", tseq::kAmpMaxDeg);
        return r;
    }
    if (!(rate_hz > 0) || n < 2) { r.why = "the slice is empty"; return r; }
    if (!(rq.fade_s >= 0.2) || rq.fade_s > 10.0) { r.why = "fade must be 0.2..10 s"; return r; }
    if (!(rq.max_scale > 0.0) || rq.max_scale > 4.0) { r.why = "largest scale must be above 0 and at most 4"; return r; }
    const double dur = (double)(n - 1) / rate_hz;
    if (dur < 2.0 * rq.fade_s + 0.5) { r.why = text("the slice is %.1f s long; it must be at least %.1f s (two fades and some motion)", dur, 2.0 * rq.fade_s + 0.5); return r; }
    if (dur > tseq::kBakedMaxS + 1e-6) { r.why = text("the slice is %.0f s long, limit %.0f s", dur, tseq::kBakedMaxS); return r; }
    for (double v : pose) if (!std::isfinite(v)) { r.why = "the slice holds a value that is not a number"; return r; }

    // Fade window: exactly 0 on the first and last frame.
    std::vector<double> win(n, 1.0);
    for (size_t k = 0; k < n; ++k) {
        const double t = (double)k / rate_hz, te = dur - t;
        if (t < rq.fade_s) win[k] = 0.5 * (1.0 - std::cos(kPi * t / rq.fade_s));
        if (te < rq.fade_s) win[k] = std::min(win[k], 0.5 * (1.0 - std::cos(kPi * te / rq.fade_s)));
    }
    win[0] = 0.0;
    win[n - 1] = 0.0;

    auto track = std::make_shared<tseq::PoseTrack>();
    track->rate_hz = rate_hz;
    track->fade_s = rq.fade_s;
    track->lead_s = rq.lead ? rq.lead_s : 0.0;
    track->label = label;
    track->pose.resize(n * 6);
    track->counts.resize(n * 6);

    const double limit_counts = rq.limit_deg * kPulsesPerDeg;
    // int(x * 1.05) + 56 <= window_max  <=>  x * 1.05 < window_max - 55
    const double led_max = ((double)rq.window_max - 55.0) / 1.05 - 0.5;
    const double plain_max = (double)rq.window_max - 55.0 - 0.5;

    struct Eval {
        double peak[6], pps[6], led[6];
        size_t peak_at[6];
        double lin_max, rot_max;
        int lim;
    };
    auto evaluate = [&](double s, Eval& e) {
        for (int i = 0; i < 6; ++i) { e.peak[i] = e.pps[i] = e.led[i] = 0.0; e.peak_at[i] = 0; }
        e.lin_max = e.rot_max = 0.0;
        e.lim = 0;
        double prev_pose[6] = {0, 0, 0, 0, 0, 0}, prev_counts[6] = {0, 0, 0, 0, 0, 0};
        for (size_t k = 0; k < n; ++k) {
            double p[6], c[6];
            for (int i = 0; i < 6; ++i) {
                const double v = s * win[k] * pose[k * 6 + i];
                // Quantised as it is sent: um and urad.
                const double q = std::round(v * (i < 3 ? 1e3 : 1e6));
                (i < 3 ? e.lin_max : e.rot_max) = std::max(i < 3 ? e.lin_max : e.rot_max, std::fabs(q));
                track->pose[k * 6 + i] = (int32_t)std::max(-2.0e9, std::min(2.0e9, q));
                p[i] = q * (i < 3 ? 1e-3 : 1e-6);
            }
            e.lim |= ik(p, c);
            for (int i = 0; i < 6; ++i) {
                track->counts[k * 6 + i] = (float)c[i];
                if (std::fabs(c[i]) > e.peak[i]) { e.peak[i] = std::fabs(c[i]); e.peak_at[i] = k; }
                if (k) e.pps[i] = std::max(e.pps[i], std::fabs(c[i] - prev_counts[i]) * rate_hz);
            }
            if (rq.lead && rq.lead_s > 0) {
                // The firmware leads the pose (pose + lead * velocity) before its IK.
                double pl[6], cl[6];
                for (int i = 0; i < 6; ++i) pl[i] = p[i] + (k ? rq.lead_s * (p[i] - prev_pose[i]) * rate_hz : 0.0);
                e.lim |= ik(pl, cl);
                for (int i = 0; i < 6; ++i) e.led[i] = std::max(e.led[i], std::fabs(cl[i]));
            } else {
                for (int i = 0; i < 6; ++i) e.led[i] = e.peak[i];
            }
            for (int i = 0; i < 6; ++i) { prev_pose[i] = p[i]; prev_counts[i] = c[i]; }
        }
    };

    // Room left to the tightest limit: >= 1 when every limit holds at this scale.
    auto headroom = [&](const Eval& e, Limiter& which) {
        double room = 1e9;
        which = Limiter::None;
        auto need = [&](double value, double limit, Limiter l) {
            if (value > 0.0 && limit / value < room) { room = limit / value; which = l; }
        };
        for (int i = 0; i < 6; ++i) if ((rq.mask >> i) & 1) {
            need(e.peak[i], limit_counts, Limiter::Angle);
            need(rq.lead ? e.led[i] : e.peak[i], rq.lead ? led_max : plain_max, Limiter::Window);
            need(e.pps[i], rq.rate_max_pps, Limiter::Rate);
        }
        need(e.lin_max, (double)tseq::kPoseLinMaxUm, Limiter::PoseRange);
        need(e.rot_max, (double)tseq::kPoseRotMaxUrad, Limiter::PoseRange);
        if (e.lim && room > 0.8) { room = 0.8; which = Limiter::ServoLimit; }
        return room;
    };

    double s = rq.max_scale;
    Eval e{};
    bool done = false;
    Limiter limiter = Limiter::None;
    for (int it = 0; it < 24 && !done; ++it) {
        evaluate(s, e);
        r.iterations = it + 1;
        if (it == 0)
            for (int i = 0; i < 6; ++i) { r.unscaled_peak_deg[i] = e.peak[i] / kPulsesPerDeg; r.unscaled_peak_pps[i] = e.pps[i]; }
        Limiter why = Limiter::None;
        const double room = headroom(e, why);
        if (room >= 1.0) { done = true; break; }
        limiter = why;
        s *= room * 0.999;
        if (s < 1e-4) break;
    }
    // The IK is not linear, so the reduction can overshoot when the first try was far outside.
    // Grow back towards the tightest limit and keep the largest factor that still passes.
    if (done && limiter != Limiter::None) {
        Limiter why = Limiter::None;
        double from = s, room = headroom(e, why);     // last factor tried and its room
        bool buffer_is_best = true;                   // the track buffers hold the factor `s`
        for (int g = 0; g < 8; ++g) {
            const double cand = std::min(rq.max_scale, from * room * 0.999);
            if (cand <= s * 1.002) break;
            Eval e2{};
            evaluate(cand, e2);
            ++r.iterations;
            from = cand;
            room = headroom(e2, why);
            buffer_is_best = room >= 1.0;
            if (buffer_is_best) { s = cand; e = e2; }
        }
        if (!buffer_is_best) { evaluate(s, e); ++r.iterations; }
        if (s >= rq.max_scale) limiter = Limiter::None;
        else headroom(e, limiter);
    }
    if (!done) { r.why = "no scale factor brings this slice inside the limits"; return r; }

    r.scale = s;
    r.limited_by = limiter;
    r.duration_s = dur;
    double peak_all = 0, led_all = 0;
    for (int i = 0; i < 6; ++i) {
        r.peak_deg[i] = e.peak[i] / kPulsesPerDeg;
        r.peak_pps[i] = e.pps[i];
        r.led_peak_counts[i] = e.led[i];
        track->peak_counts[i] = e.peak[i];
        track->peak_pps[i] = e.pps[i];
        track->led_peak[i] = e.led[i];
        if ((rq.mask >> i) & 1) { peak_all = std::max(peak_all, e.peak[i]); led_all = std::max(led_all, e.led[i]); }
    }
    r.window = rq.lead ? (int)(led_all * 1.05) + 56 : (int)peak_all + 56;
    track->scale = s;

    // Poses for the cross-check against the firmware IK: the peak of every driven motor
    // and a few frames spread over the run.
    std::vector<size_t> at;
    for (int i = 0; i < 6; ++i) if ((rq.mask >> i) & 1) at.push_back(e.peak_at[i]);
    for (int j = 1; j <= 4; ++j) at.push_back(n * (size_t)j / 5);
    std::sort(at.begin(), at.end());
    at.erase(std::unique(at.begin(), at.end()), at.end());
    for (size_t k : at) {
        tseq::PoseTrack::Probe p;
        for (int i = 0; i < 6; ++i) {
            p.pose[i] = track->pose[k * 6 + i];
            p.counts[i] = (int32_t)std::lround(track->counts[k * 6 + i]);
        }
        track->probes.push_back(p);
    }
    r.track = track;
    r.ok = true;
    return r;
}

std::vector<double> lapLadderDeg() { return {2.0, 4.0, 6.0, 8.0}; }

ScaleRequest lapAsProvenRequest(int mask, double limit_deg) {
    ScaleRequest rq;
    rq.mask = mask; rq.limit_deg = limit_deg;
    rq.lead = false; rq.lead_s = 0.0;
    return rq;
}

LadderResult bakedLadder(const std::vector<double>& pose, double rate_hz, const ScaleRequest& rq,
                         const std::vector<double>& limits_deg, const IkFn& ik, const std::string& label) {
    LadderResult out;
    if (limits_deg.empty()) { out.why = "the ladder has no steps"; return out; }
    for (size_t i = 0; i < limits_deg.size(); ++i) {
        if (!(limits_deg[i] > 0.0) || limits_deg[i] > tseq::kAmpMaxDeg + 1e-9) {
            out.why = text("ladder step %.0f: the arm angle limit must be above 0 and at most %.0f deg", (double)(i + 1), tseq::kAmpMaxDeg);
            return out;
        }
        if (i && !(limits_deg[i] > limits_deg[i - 1])) { out.why = text("ladder step %.0f is not above the step before it", (double)(i + 1)); return out; }
    }
    LadderResult work;
    for (size_t i = 0; i < limits_deg.size(); ++i) {
        ScaleRequest q = rq;
        q.limit_deg = limits_deg[i];
        const std::string name = label + text(" %.4g deg", limits_deg[i]);
        ScaleResult r = buildTrack(pose, rate_hz, q, ik, name);
        if (!r.ok || !r.track) { out.why = text("ladder step %.0f (%.4g deg): ", (double)(i + 1), limits_deg[i]) + (r.why.empty() ? "no track" : r.why); return out; }
        tseq::Step s;
        s.source = tseq::Source::Baked; s.track = r.track; s.lead = q.lead; s.label = name;
        work.steps.push_back(s);
        work.results.push_back(std::move(r));
    }
    work.ok = true;
    return work;
}

}  // namespace baked
