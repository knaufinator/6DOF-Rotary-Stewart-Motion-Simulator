// Build 46b: the shipped Assetto Corsa profile on REAL recorded laps, through the plugin's own code (plugins/ac_shm.h, the
// functions the AC Raw SHM plugin compiles), the profile's plugin parameters, and the R14 link to the simulated board.
// The gap this closes: build 43 claimed "the AC default equals the runner's values exactly" from the COM: lines alone; the
// plugin channels were never checked against a lap, and builds 43-46 shipped surge_ch..yaw_ch = 0..5 (axis index).
//   ref   <acraw> <r14.log> of a PRE-PROFILE rig run (ACAP-nurb-ai1-s0, 2026-11-25: plugin defaults + ac_axes.json signs): every
//         FRAME record the plugin handed over is recomputed from its RAW physics sample with defaults_ac()'s parameters and must
//         equal the plugin's own pct (|d| <= 0.001 %); then the frames go through R14Link (simulated build-36 profile board,
//         the AC default bound) and every COM:RAW the link sends must equal, field for field, a COM:RAW line of that run, in order.
//         The builds 43-46 parameters (channels 0..5) fail both, and surge is 0 on every frame.
//   study <acraw> <fr_lap_100_clean.txt> the cue1k study's lap (AC-20261125-1238, the offline study input built by ac_scale.py,
//         inversion 0,1,0,1,0,0): the plugin's newest-sample decimation at 10 ms with defaults_ac() per axis: RMS within 2 % of
//         the study's, sample by sample rms|d| <= 1 % of the axis RMS on the shared grid; surge RMS ~25 % (non-zero).
#include "game_profile.h"
#include "r14_link.h"
extern "C" {
#include "../plugins/ac_shm.h"
}
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <timeapi.h>
#endif

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static const char* const kAx[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};

struct Params { int ch[6]; float mn[6], mx[6], inv[6]; };
static Params params_of(const gp::GameProfile& p) {
    Params q{};
    for (int i = 0; i < 6; i++) {
        const std::string a = kAx[i];
        q.ch[i] = int(p.plugin_params.at(a + "_ch")); q.mn[i] = p.plugin_params.at(a + "_min"); q.mx[i] = p.plugin_params.at(a + "_max"); q.inv[i] = p.plugin_params.at(a + "_inv");
    }
    return q;
}
static void pct_of(const AcPhysics& ph, const Params& q, float out[6]) {
    AcMotion m; ac_to_motion(&ph, nullptr, &m); float raw[6]; ac_scale_axes(&m, q.ch, q.mn, q.mx, q.inv, out, raw);
}
struct Raw { double t; AcPhysics ph; };
struct Frame { uint64_t k; float pct[6]; double t_raw; };
static void read_acraw(const std::string& path, std::vector<Raw>& raws, std::vector<Frame>& frames) {
    std::ifstream f(path, std::ios::binary); require(bool(f), "open " + path);
    std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    require(b.size() > AC_REC_HEADER && !memcmp(b.data(), AC_REC_MAGIC, 8), "ACRAW1 header: " + path);
    uint32_t recb = 0; memcpy(&recb, b.data() + 12, 4); require(recb == AC_REC_BYTES, "record size");
    for (size_t off = AC_REC_HEADER; off + recb <= b.size(); off += recb) {
        AcRecord r; memcpy(&r, b.data() + off, sizeof(r));
        if (r.type == AC_REC_RAW) { Raw w; w.t = r.t; memcpy(&w.ph, r.payload, sizeof(AcPhysics)); raws.push_back(w); }
        else if (r.type == AC_REC_FRAME) { Frame fr; fr.k = r.n; memcpy(fr.pct, r.payload, 24); memcpy(&fr.t_raw, r.payload + 48, 8); frames.push_back(fr); }
    }
}
static gp::GameProfile buggy() {   // the builds 43-46 shipped parameters
    gp::GameProfile p = gp::defaults_ac();
    for (int i = 0; i < 6; i++) p.plugin_params[std::string(kAx[i]) + "_ch"] = float(i);
    return p;
}

// ── ref: the pre-profile rig run ──
static void ref(const std::string& acraw, const std::string& log) {
    std::vector<Raw> raws; std::vector<Frame> frames; read_acraw(acraw, raws, frames);
    require(frames.size() > 1000 && raws.size() > frames.size(), "records: " + std::to_string(raws.size()) + " raw, " + std::to_string(frames.size()) + " frames");
    std::map<double, size_t> by_t; for (size_t i = 0; i < raws.size(); i++) by_t[raws[i].t] = i;
    const Params good = params_of(gp::defaults_ac()), bad = params_of(buggy());
    double dmax[6] = {}, dbad[6] = {}; size_t used = 0; double surge_bad = 0;
    std::vector<std::vector<float>> seq;
    for (const Frame& fr : frames) {
        auto it = by_t.find(fr.t_raw); if (it == by_t.end()) continue;
        float g[6], b[6]; pct_of(raws[it->second].ph, good, g); pct_of(raws[it->second].ph, bad, b);
        for (int i = 0; i < 6; i++) { dmax[i] = std::max(dmax[i], double(std::fabs(g[i] - fr.pct[i]))); dbad[i] = std::max(dbad[i], double(std::fabs(b[i] - fr.pct[i]))); }
        surge_bad = std::max(surge_bad, double(std::fabs(b[0])));
        seq.push_back(std::vector<float>(g, g + 6)); ++used;
    }
    require(used == frames.size(), "every FRAME found its RAW sample: " + std::to_string(used) + " of " + std::to_string(frames.size()));
    std::printf("ref: %zu frames recomputed from their RAW samples with defaults_ac():\n", used);
    for (int i = 0; i < 6; i++) std::printf("  %-6s max |46b - plugin frame| %.6f %%   (builds 43-46 parameters: %.3f %%)\n", kAx[i], dmax[i], dbad[i]);
    for (int i = 0; i < 6; i++) require(dmax[i] <= 0.001, std::string("46b profile = the pre-profile plugin on ") + kAx[i]);
    require(surge_bad == 0.0, "with the builds 43-46 channels surge is 0 on every frame (the bug reproduced)");
    for (int i = 1; i < 6; i++) require(dbad[i] > 1.0, std::string("the builds 43-46 channels differ on ") + kAx[i]);
    // through the link: the 9001 frames as plugin samples (src = k x 10 ms), the AC default profile bound on the simulated board
    std::vector<std::vector<long>> want;
    {
        std::ifstream f(log); std::string l;
        while (std::getline(f, l)) {
            const size_t k = l.find(" COM:RAW "); if (k == std::string::npos || l.find(" TX ") == std::string::npos) continue;
            std::istringstream ss(l.substr(k + 9)); long tok, arm, iv, n; std::vector<long> v(7); ss >> tok >> arm >> iv >> n; v[0] = n;
            for (int i = 0; i < 6; i++) ss >> v[size_t(i + 1)];
            want.push_back(v);
        }
    }
    require(want.size() == frames.size(), "COM:RAW lines of the run = its frames: " + std::to_string(want.size()));
    const std::string out = "r14-lap46-ref.log";
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + out; c.expect_build = {36}; c.sim_build = 36; c.sim_profile = true; c.sim_run_cap0 = true;
    c.setup = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100", "COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000"};
    c.hold_after_ms = 1000; c.stop_after_ms = 10000;
    std::string err; R14Link link; require(link.open(c, err), "open: " + err);
    for (int i = 0; i < 400 && link.status().state != "READY"; i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    {
        const gp::GameProfile p = gp::defaults_ac();
        R14ProfileArm a; a.set = true; a.game = p.game_id; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p); a.canon = gp::canon_text(p); a.rev = 1; a.hz = p.hz;
        a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p);
        link.setProfile(a); link.setGate(true);
    }
    std::atomic<bool> run{true};
    std::thread feeder([&] {
        uint64_t s = 1; const uint64_t k0 = frames[0].k;
        auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < seq.size() && run.load(); i++) {
            R14Sample x; x.seq = s++; x.has_src = true; x.src_us = (frames[i].k - k0) * 10000 + 1000000; x.t_host_s = R14Link::qpcSeconds(); x.game = 1;
            for (int a = 0; a < 6; a++) x.pct[a] = seq[i][size_t(a)];
            link.push(x);
            std::this_thread::sleep_until(t0 + std::chrono::microseconds(int64_t((frames[i].k - k0 + 1) * 10000)));
        }
    });
    require(link.arm(err), "arm: " + err);
    feeder.join(); std::this_thread::sleep_for(std::chrono::milliseconds(300));
    link.stop(); for (int i = 0; i < 2000 && link.status().state != "ENDED"; i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const R14LinkStatus st = link.status(); link.close();
    std::vector<std::vector<long>> got;
    {
        std::ifstream f(out); std::string l;
        while (std::getline(f, l)) {
            const size_t k = l.find(" COM:RAW "); if (k == std::string::npos || l.find(" TX ") == std::string::npos) continue;
            std::istringstream ss(l.substr(k + 9)); long tok, arm, iv, n; std::vector<long> v(7); ss >> tok >> arm >> iv >> n; v[0] = n;
            for (int i = 0; i < 6; i++) ss >> v[size_t(i + 1)];
            got.push_back(v);
        }
    }
    // Match by content: each COM:RAW the 46b link sent must be, field for field, a COM:RAW line of the pre-profile run, and in
    // the run's order (the link's frame index follows its own start and the source clock's empty ticks: not compared).
    std::map<std::vector<long>, size_t> wv; for (size_t i = 0; i < want.size(); i++) wv.emplace(std::vector<long>(want[i].begin() + 1, want[i].end()), i);
    size_t matched = 0, order_err = 0, last = 0; bool have = false; double rms[6] = {};
    for (const auto& v : got) {
        auto it = wv.find(std::vector<long>(v.begin() + 1, v.end())); if (it == wv.end()) continue;
        ++matched; if (have && it->second <= last) ++order_err; last = it->second; have = true;
        for (int i = 0; i < 6; i++) rms[i] += double(v[size_t(i + 1)]) * double(v[size_t(i + 1)]);
    }
    std::printf("ref: %zu COM:RAW sent by the 46b link (state %s) over the %zu-frame run; %zu (%.2f %%) equal a line of the pre-profile run field for field, %zu out of order:\n",
                got.size(), st.state.c_str(), want.size(), matched, got.empty() ? 0.0 : 100.0 * double(matched) / double(got.size()), order_err);
    for (int i = 0; i < 6; i++) std::printf("  %-6s RMS %.2f %%\n", kAx[i], matched ? std::sqrt(rms[i] / double(matched)) / 1000.0 : 0.0);
    require(got.size() >= want.size() / 2, "the link streamed most of the lap: " + std::to_string(got.size()));
    require(matched >= got.size() * 99 / 100 && order_err == 0, "every COM:RAW of the 46b link is one of the pre-profile run's, in order");
    require(std::sqrt(rms[0] / double(matched)) > 5000.0, "surge RMS non-zero on the link");
}
// ── study: the cue1k lap ──
static void study(const std::string& acraw, const std::string& txt) {
    std::vector<Raw> raws; std::vector<Frame> frames; read_acraw(acraw, raws, frames);
    require(raws.size() > 10000, "raw samples: " + std::to_string(raws.size()));
    std::vector<std::vector<double>> ref;   // src_us, six pct
    {
        std::ifstream f(txt); std::string l;
        while (std::getline(f, l)) { if (l.empty() || l[0] == '#') continue; std::istringstream ss(l); double arr, src, n; std::vector<double> v(7); ss >> arr >> src >> n; v[0] = src; for (int i = 0; i < 6; i++) ss >> v[size_t(i + 1)]; ref.push_back(v); }
    }
    require(ref.size() > 10000, "study rows: " + std::to_string(ref.size()));
    // The study's grid: src_us from its first sample; the plugin's frame clock: the newest sample at or before each 10 ms tick.
    const Params good = params_of(gp::defaults_ac()), bad = params_of(buggy());
    const double t0 = raws[0].t;
    size_t j = 0, n = 0; double sg[6] = {}, sb[6] = {}, ss_[6] = {}, dmax[6] = {}, sd[6] = {};
    for (const auto& r : ref) {
        const double t = t0 + r[0] * 1e-6;
        while (j + 1 < raws.size() && raws[j + 1].t <= t + 1e-9) ++j;
        float g[6], b[6]; pct_of(raws[j].ph, good, g); pct_of(raws[j].ph, bad, b);
        for (int i = 0; i < 6; i++) { sg[i] += double(g[i]) * g[i]; sb[i] += double(b[i]) * b[i]; ss_[i] += r[size_t(i + 1)] * r[size_t(i + 1)]; dmax[i] = std::max(dmax[i], std::fabs(double(g[i]) - r[size_t(i + 1)])); sd[i] += (double(g[i]) - r[size_t(i + 1)]) * (double(g[i]) - r[size_t(i + 1)]); }
        ++n;
    }
    std::printf("study: %zu rows of fr_lap_100_clean.txt (cue1k input, inversion 0,1,0,1,0,0):\n  %-6s %9s %9s %9s %12s\n", n, "axis", "study", "46b", "43-46", "max|d| 46b");   // + rms|d| / study RMS
    for (int i = 0; i < 6; i++) {
        const double a = std::sqrt(ss_[i] / n), g = std::sqrt(sg[i] / n), b = std::sqrt(sb[i] / n);
        std::printf("  %-6s %9.2f %9.2f %9.2f %12.4f  rms|d|/rms %.5f\n", kAx[i], a, g, b, dmax[i], std::sqrt(sd[i] / n) / a);
        require(std::fabs(g / a - 1.0) <= 0.02, std::string("46b RMS within 2 % of the study on ") + kAx[i]);
    }
    // Sample by sample: the study's grid and this decimation can pick a neighbouring raw sample at a tick edge (~3 ms apart):
    // the difference RMS must stay under 1 % of the axis RMS (an axis on the wrong channel is off by 50-300 %).
    for (int i = 0; i < 6; i++) require(std::sqrt(sd[i] / n) <= 0.01 * std::sqrt(ss_[i] / n), std::string("46b sample by sample = the study (rms|d| <= 1 % of RMS) on ") + kAx[i]);
    require(std::sqrt(sg[0] / n) > 20.0 && std::sqrt(sb[0] / n) == 0.0, "surge RMS ~25 % with 46b, exactly 0 with the builds 43-46 channels");
}

int main(int argc, char** argv) {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    // args: <ref.acraw> <ref r14.log> <study.acraw> <fr_lap_100_clean.txt>; a missing file: skipped (77)
    if (argc < 5) { std::printf("usage: test_r14_lap46 ref.acraw ref.r14.log study.acraw study.txt\n"); return 2; }
    for (int i = 1; i < 5; i++) { std::ifstream f(argv[i]); if (!f) { std::printf("SKIP: %s not found\n", argv[i]); return 77; } }
    try {
        study(argv[3], argv[4]); std::printf("study ok (%ld)\n", checks); std::fflush(stdout);
        ref(argv[1], argv[2]); std::printf("ref ok (%ld)\n", checks);
    } catch (const std::exception& e) { std::printf("FAIL: %s\n", e.what()); return 1; }
    std::printf("r14 lap46: %ld checks passed\n", checks);
    return 0;
}
