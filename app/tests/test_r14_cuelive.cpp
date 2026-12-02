// APP36: unit tests of the app side of build 36's live cue tuning (COM:CUELIVE), its stored envelope (COM:CUEENV) and the live
// metrics window (COM:LIVEM?): r14_cuelive.h, R14Link, the simulated build-36 board. No serial port is opened: the link runs
// against its simulated board ("capture:<file>"), which answers through the firmware's own parser, envelope rules, store and
// refusal (r14fw/R14CueLive.h, byte copy of t36 d58013f) and runs the board's own CueStage (with the live glide), PoseStage,
// IK and LiveGen6 on the COM:RAW frames (tune::LiveChain). SIMULATION / READ-FROM-CODE.
//   wire     every line the app makes is one the firmware parser takes (and back); the guard takes exactly those; the envelope
//            lines rebuild the envelope through the firmware's apply_env; the reply parsers on lines in the firmware's format;
//            the app's envelope check names the firmware's refusal; build caps
//   env      the envelope between runs: read at open, write + save, a reboot loads it, a save cut short boots none, refused
//            while streaming; r14_open cueenv verify: CUEENV_MISMATCH before COM:ARM (nothing streams), else streams
//   live     live tuning while streaming: refused out of a run (nothing sent); a gain change glides on the board and is read
//            back; outside the envelope the app sends nothing; the board's refusal is reported; the rate limit (<= 5 a second)
//            and the merge of a request not started; heave lp, REVERT, tilt; the metrics window at 10 Hz (lag in degrees);
//            every request in live_tune.jsonl with before and after; the next run starts at its arm values
//   b35      build 35 with nothing new asked: no COM:LIVEM?, no COM:CUEENV?, no COM:CUELIVE (its lines as before); metrics
//            asked on build 35 refuse the arm
//   div      the board's divergence ceiling still ends the run (LIVE_DIVERGENCE) after a live gain change: safety unchanged
#include "r14_link.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static bool wait_env(R14Link& l, int ms) {
    for (int i = 0; i < ms; i += 5) { const std::string o = l.status().cueenv_op; if (o == "ok" || o == "failed") return true; sleep_ms(5); }
    return false;
}
static bool wait_live(R14Link& l, long long id, int ms) {
    for (int i = 0; i < ms; i += 5) { const R14LinkStatus s = l.status(); if (s.cuelive_op_id == id && s.cuelive_op != "busy" && !s.cuelive_op.empty()) return true; sleep_ms(5); }
    return false;
}
static void read_log(const std::string& path, std::vector<std::string>& rows) {
    rows.clear(); FILE* f = fopen(path.c_str(), "r"); require(f != nullptr, "log " + path);
    char line[4096]; while (fgets(line, sizeof(line), f)) { std::string s(line); while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); rows.push_back(s); }
    fclose(f);
}
struct Tx { double t; std::string cmd; };
static std::vector<Tx> tx_lines(const std::string& path, const char* containing) {
    std::vector<std::string> rows; std::vector<Tx> out; read_log(path, rows);
    for (const auto& r : rows) {
        const size_t k = r.find(" TX ");
        if (k == std::string::npos) continue;
        const size_t c = r.find(' ', k + 4);
        const std::string cmd = c == std::string::npos ? "" : r.substr(c + 1);
        if (!containing || cmd.find(containing) != std::string::npos) out.push_back({atof(r.c_str()), cmd});
    }
    return out;
}
static int index_of(const std::vector<Tx>& v, const std::string& prefix) {
    for (int i = 0; i < int(v.size()); ++i) if (v[size_t(i)].cmd.compare(0, prefix.size(), prefix) == 0) return i;
    return -1;
}

static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 86 100000 4000 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
static R14LinkConfig cfg36(const std::string& log, int build = 36) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {build}; c.sim_build = build;
    c.live.max_s = 60; c.tilt_level = 3; c.metrics_hz = build == 36 ? 10 : 0; return c;
}
// The A2 envelope of DESIGN36 section 9 call 3 (the owner's call): gain 0..656, lim 60..100 %, heave lp 1.5..4 Hz, the others
// 3..6 Hz, per-axis gain <= 1200, tilt |k| <= 70.
static r14wire::CueEnv envA2() {
    r14wire::CueEnv e; e.set = true; e.gain_min = 0; e.gain_max = 656; e.lim_min = 60000; e.lim_max = 100000; e.tilt_k_max = 70;
    for (int i = 0; i < 6; ++i) { e.ax_gain_max[i] = 1200; e.ax_lp_min[i] = i == 2 ? 1500 : 3000; e.ax_lp_max[i] = i == 2 ? 4000 : 6000; }
    return e;
}

// ── wire ───────────────────────────────────────────────────────────
static void wire() {
    using namespace r14wire;
    for (int32_t g = -3; g <= 2003; ++g) {
        const std::string l = cuelive_gain_line(g); const bool in = g >= 0 && g <= 2000;
        require(l.empty() != in, "gain line iff in bounds " + std::to_string(g));
        const std::string raw = "COM:CUELIVE GAIN " + std::to_string(g);
        r14::cuelive::Req q; const bool fw = r14::cuelive::parse(raw.c_str() + 12, q);
        require(fw == in && cuelive_line_ok(raw) == in, "guard = firmware, gain " + std::to_string(g));
        if (in) require(q.op == r14::cuelive::GAIN && q.a == g && cuelive_canon(q) == l, "round trip gain");
    }
    for (int32_t m = 9990; m <= 100010; m += 1) {
        const std::string l = cuelive_lim_line(m); const bool in = m >= 10000 && m <= 100000;
        require(l.empty() != in && (!in || cuelive_line_ok(l)), "lim " + std::to_string(m));
    }
    for (int32_t m = -5; m <= 20010; ++m) {
        const bool in = m == 0 || (m >= 500 && m <= 20000);
        const std::string raw = "COM:CUELIVE LP " + std::to_string(m);
        r14::cuelive::Req q;
        require(r14::cuelive::parse(raw.c_str() + 12, q) == in && cuelive_line_ok(raw) == in && cuelive_lp_line(m).empty() != in, "lp " + std::to_string(m));
    }
    for (int a = -1; a <= 6; ++a)
        for (int32_t g : {-1, 0, 1000, 2000, 2001})
            for (int32_t lp = -3; lp <= 20003; lp += (lp > 600 && lp < 19990 ? 97 : 1)) {
                const std::string l = cuelive_ax_line(a, g, lp);
                const bool in = a >= 0 && a <= 5 && g >= 0 && g <= 2000 && (lp == -1 || lp == 0 || (lp >= 500 && lp <= 20000));
                require(l.empty() != in, "ax line iff in bounds");
                if (!in) continue;
                r14::cuelive::Req q;
                require(r14::cuelive::parse(l.c_str() + 12, q) && q.op == r14::cuelive::AX && q.axis == a && q.a == g && q.b == lp && cuelive_line_ok(l), "firmware takes " + l);
            }
    for (int32_t k = -1003; k <= 1003; ++k) {
        const std::string l = cuelive_tilt_line(k, -k); const bool in = k >= -1000 && k <= 1000;
        require(l.empty() != in && (!in || cuelive_line_ok(l)), "tilt " + std::to_string(k));
    }
    require(cuelive_line_ok("COM:CUELIVE REVERT") && cuelive_line_ok("COM:CUELIVE?") && cuelive_line_ok("COM:CUELIVE AX heave 1000 2000"), "revert, query, ax by name");
    for (const char* bad : {"COM:CUELIVE GAIN 0487", "COM:CUELIVE GAIN 487 ", "COM:CUELIVE  GAIN 487", "COM:CUELIVE gain 487", "COM:CUELIVE AX 2 1000 2000",
                            "COM:CUELIVE AX HEAVE 1000 2000", "COM:CUELIVE AX heave 1000", "COM:CUELIVE REVERT 1", "COM:CUELIVE? ", "COM:CUELIVE",
                            "COM:CUELIVE TILT 10", "COM:CUELIVE LIM 9999", "COM:CUELIVE GAIN -0", "COM:CUELIVE GAIN +5"})
        require(!cuelive_line_ok(bad) && !verb_allowed_live6(bad), std::string("guard refuses ") + bad);
    require(verb_allowed_live6("COM:LIVEM?") && verb_allowed_live6("COM:CUELIVE GAIN 487") && verb_allowed_live6("COM:CUEENV?") && verb_allowed_live6("COM:CUEENV SAVE"), "live6 guard takes the new verbs");
    require(!verb_allowed("COM:CUELIVE GAIN 487") && !verb_allowed("COM:LIVEM?") && !verb_allowed("COM:CUELIVE GAIN 487", true), "motor-0 and six never send them");
    // The request lines: REVERT first, nothing filled in, one bad field sends nothing.
    {
        LiveTune t; require(cuelive_lines(t).empty(), "nothing asked: nothing");
        t.has_gain = true; t.gain_milli = 487; t.has_ax[2] = true; t.ax_gain_milli[2] = 1000; t.ax_lp_mhz[2] = 2000; t.revert = true;
        std::vector<std::string> v = cuelive_lines(t);
        require(v.size() == 3 && v[0] == "COM:CUELIVE REVERT" && v[1] == "COM:CUELIVE GAIN 487" && v[2] == "COM:CUELIVE AX heave 1000 2000", "lines in order");
        t.has_lim = true; t.lim_mpct = 5; bool bad = false; v = cuelive_lines(t, &bad); require(bad && v.empty(), "one bad field: nothing sent");
    }
    // The envelope lines rebuild the envelope through the firmware's own apply_env, from any start; the guard takes each.
    std::mt19937 rng(36);
    for (int k = 0; k < 2000; ++k) {
        CueEnv e; e.set = (k % 13) != 0;
        auto rnd = [&](int lo, int hi) { return int32_t(lo + int(rng() % uint32_t(hi - lo + 1))); };
        if (e.set) {
            e.gain_min = rnd(0, 1000); e.gain_max = rnd(e.gain_min, 2000);
            if (k % 3) { e.lim_min = rnd(10000, 100000); e.lim_max = rnd(e.lim_min, 100000); }
            e.tilt_k_max = rnd(0, 1000);
            for (int i = 0; i < 6; ++i) { e.ax_gain_max[i] = rnd(0, 2000); if ((k + i) % 4) { e.ax_lp_min[i] = rnd(500, 20000); e.ax_lp_max[i] = rnd(e.ax_lp_min[i], 20000); } }
        }
        require(e.valid(), "random envelope valid");
        CueEnv b; b.set = true; b.gain_max = 5; b.tilt_k_max = 9;   // anything on the board before
        for (const auto& l : cueenv_lines(e)) {
            require(cueenv_line_ok(l) && verb_allowed_live6(l), "guard takes " + l);
            r14::cuelive::EnvReq q; require(r14::cuelive::parse_env(l.c_str() + 11, q) && r14::cuelive::apply_env(b, q), "firmware applies " + l);
        }
        require(b == e, "envelope lines rebuild it");
    }
    for (const char* bad : {"COM:CUEENV GAIN 0 700 ", "COM:CUEENV AX 2 1200 1500 4000", "COM:CUEENV GAIN 700 0", "COM:CUEENV LIM 5 100000", "COM:CUEENV off", "COM:CUEENV TILT -1"})
        require(!cueenv_line_ok(bad), std::string("env guard refuses ") + bad);
    // Replies in the firmware's formats (R14Commission.cpp:2021-2035, 2055, 2088).
    {
        const std::string env = "CUEENV:set=1 stored=ok gain=0,656 lim=60000,100000 ax_gain_max=1200,1200,1200,1200,1200,1200 ax_lp_min=3000,3000,1500,3000,3000,3000 "
                                "ax_lp_max=6000,6000,4000,6000,6000,6000 tilt_k_max=70 saved_equal=1";
        const CueEnvReply r = parse_cueenv(env);
        require(r.ok && r.env == envA2() && r.stored == r14::cueax::OK && r.saved_equal == 1, "parse CUEENV");
        std::string why; require(cueenv_matches(r, envA2(), true, &why), "matches A2 saved: " + why);
        CueEnv o = envA2(); o.gain_max = 600; require(!cueenv_matches(r, o, false, &why) && why.find("board envelope") == 0, "differs: " + why);
        CueEnvReply n = r; n.saved_equal = 0; require(cueenv_matches(n, envA2(), false, &why) && !cueenv_matches(n, envA2(), true, &why), "not saved: " + why);
        const CueEnvReply none = parse_cueenv("CUEENV:set=0 stored=none gain=0,0 lim=0,0 ax_gain_max=0,0,0,0,0,0 ax_lp_min=0,0,0,0,0,0 ax_lp_max=0,0,0,0,0,0 tilt_k_max=0 saved_equal=1");
        require(none.ok && !none.env.set && none.stored == r14::cueax::NONE, "parse empty envelope");
        const std::string cl = "CUELIVE:run=1 live_run=4 seq=3 merged=1 applied=3@1234 slewing=1 gain_milli=300/487/86 lim_mpct=100000/100000/100000 in_lp_mhz=4000/4000/4000 "
                               "tilt_k_milli=53,53/53,53/53,53 refused=2 last=ENV_GAIN";
        const CueLiveReply c = parse_cuelive(cl);
        require(c.ok && c.run == 1 && c.live_run == 4 && c.seq == 3 && c.merged == 1 && c.applied_seq == 3 && c.applied_n == 1234 && c.slewing == 1 &&
                c.gain.now == 300 && c.gain.target == 487 && c.gain.arm == 86 && c.k_target[1] == 53 && c.refused == 2 && c.last == "ENV_GAIN", "parse CUELIVE");
        const std::string ax = "CUELIVE:AX gain_milli=1000,1000,1000,1000,1000,1000/1000,1000,1000,1000,1000,1000 eff_lp_mhz=4000,4000,2800,4000,4000,4000/4000,4000,2000,4000,4000,4000 "
                               "arm_gain_milli=1000,1000,1000,1000,1000,1000 arm_eff_lp_mhz=4000,4000,4000,4000,4000,4000 follow=110111";
        const CueLiveAxReply a = parse_cuelive_ax(ax);
        require(a.ok && a.lp_now[2] == 2800 && a.lp_target[2] == 2000 && a.arm_lp[2] == 4000 && a.follow[0] && !a.follow[2], "parse CUELIVE:AX");
        require(parse_cuelive_answer("CUELIVE:ok seq=7").taken && parse_cuelive_answer("CUELIVE:refused why=ENV_GAIN seq=7").why == "ENV_GAIN", "answers");
        const std::string lm = "LIVEM:run=1 live_run=4 seq=12 run_ms=5000 win_ms=100 n=500 frames=10 err=1389,0,2778,0,0,0 div=1200,3000,24000 peak=100,0,0,0,0,0 blocks=200 "
                               "n500=3 stale=0 clip=0 soft=0 held=0 gen_max_us=40 cue_us=60,30 ik_max=120 live=3@1234 gain_milli=487 slewing=0";
        const LiveMetrics m = parse_livem(lm, 1388889);
        require(m.ok && std::fabs(m.lag_deg[0] - 1.0) < 1e-3 && std::fabs(m.lag_max_deg - 2.0) < 1e-3 && std::fabs(m.div_pct - 5.0) < 1e-9 && m.frames_per_s == 100.0 &&
                m.live_seq == 3 && m.cue_us_avg == 30 && m.gain_milli == 487 && !m.simulated, "parse LIVEM and degrees");
        require(parse_livem(lm, 0).ok && parse_livem(lm, 0).lag_max_deg < 0, "no scale: no degrees");
        require(!parse_livem("LIVEM:run=1 err=1,2", 0).ok, "short LIVEM refused");
    }
    // The app's envelope check names the firmware's own refusal (arm: everything live), on random requests.
    {
        r14::CueTune t; t.gain = 0.086f; t.in_lp_hz = 4.0f; t.lim_pct = 100.0f; t.tilt.on = true; t.tilt.rate_dps = 3.0f; t.tilt.k_surge = t.tilt.k_sway = 0.053f; t.hz = 100;
        const r14::cuelive::Arm arm = r14::cuelive::arm_of(t);
        const r14::cuelive::Want now = r14::cuelive::want_of(arm);
        const CueEnv e = envA2();
        bool follow[6]; for (int i = 0; i < 6; ++i) follow[i] = now.follow[i];
        int agree = 0;
        for (int k = 0; k < 20000; ++k) {
            LiveTune lt; r14::cuelive::Req q;
            const int op = int(rng() % 5);
            if (op == 0) { lt.has_gain = true; lt.gain_milli = int32_t(rng() % 900); q.op = r14::cuelive::GAIN; q.a = lt.gain_milli; }
            else if (op == 1) { lt.has_lim = true; lt.lim_mpct = 10000 + int32_t(rng() % 90001); q.op = r14::cuelive::LIM; q.a = lt.lim_mpct; }
            else if (op == 2) { lt.has_lp = true; lt.in_lp_mhz = 500 + int32_t(rng() % 7000); q.op = r14::cuelive::LP; q.a = lt.in_lp_mhz; }
            else if (op == 3) { const int i = int(rng() % 6); lt.has_ax[i] = true; lt.ax_gain_milli[i] = int32_t(rng() % 1500); lt.ax_lp_mhz[i] = (rng() % 3) ? 500 + int32_t(rng() % 7000) : -1;
                                q.op = r14::cuelive::AX; q.axis = i; q.a = lt.ax_gain_milli[i]; q.b = lt.ax_lp_mhz[i]; }
            else { lt.has_tilt = true; lt.k_surge_milli = int32_t(rng() % 200) - 100; lt.k_sway_milli = int32_t(rng() % 200) - 100; q.op = r14::cuelive::TILT; q.a = lt.k_surge_milli; q.b = lt.k_sway_milli; }
            r14::cuelive::Want out;
            const char* fw = r14::cuelive::refusal(e, arm, now, q, out);
            const char* app = live_tune_env_refusal(lt, e, follow);
            require((fw == nullptr) == (app == nullptr) && (!fw || std::string(fw) == app), std::string("app check = firmware: ") + (fw ? fw : "ok") + " / " + (app ? app : "ok"));
            ++agree;
        }
        require(agree == 20000, "agreements");
        LiveTune lt; lt.has_gain = true; lt.gain_milli = 100; CueEnv none; require(std::string(live_tune_env_refusal(lt, none, follow)) == "NO_ENVELOPE", "no envelope");
        LiveTune rv; rv.revert = true; require(live_tune_env_refusal(rv, none, follow) == nullptr, "REVERT needs no envelope");
    }
    // Build caps: 36 has COM:CUEAX (35's, unchanged) and the live verbs; 35 has no live verbs.
    require(build_caps(36).cueax && build_caps(36).cuelive && cueax_build(36) && cuelive_build(36), "build 36 caps");
    require(build_caps(35).cueax && !build_caps(35).cuelive && !cuelive_build(35), "build 35 caps");
    for (int b : {26, 28, 31, 33, 34, 38, 99}) require(!build_caps(b).cuelive && !cuelive_build(b), "no live verbs on build " + std::to_string(b));
    require(build_caps(37).cuelive && cuelive_build(37), "APP37: build 37 keeps the live verbs (caller, t37)");
}

// A feeder: plugin samples at 100 Hz (a 0.5 Hz sway / heave motion with a jump), until stopped.
struct Feeder {
    std::atomic<bool> run{true};
    std::thread th;
    explicit Feeder(R14Link& l, float amp = 60.0f) {
        th = std::thread([&l, this, amp] {
            uint64_t seq = 1, src = 1000000; int k = 0;
            while (run.load()) {
                const double t = k * 0.01;
                const float hv = float(amp * std::sin(2 * M_PI * 0.7 * t) + ((k / 150) % 2 ? 0.4f * amp : 0.0f));
                const float p[6] = {float(0.5 * amp * std::sin(2 * M_PI * 0.4 * t)), float(0.4 * amp * std::cos(2 * M_PI * 0.3 * t)), hv, 5.0f, -5.0f, 0.0f};
                R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = src; for (int i = 0; i < 6; ++i) s.pct[i] = p[i]; s.t_host_s = R14Link::qpcSeconds();
                l.push(s); src += 10000; ++k; sleep_ms(10);
            }
        });
    }
    ~Feeder() { run.store(false); if (th.joinable()) th.join(); }
};

static void write_env(const std::string& log, const r14wire::CueEnv& e, bool save) {
    std::string err;
    R14Link l; require(l.open(cfg36(log), err) && wait_state(l, "READY", 3000), "open env write: " + err);
    require(l.cueenvWrite(e, save, err), "env write: " + err);
    require(wait_env(l, 4000) && l.status().cueenv_op == "ok", "env write ok: " + l.status().cueenv_op + " " + l.status().cueenv_op_msg);
    l.close();
}

// ── env ────────────────────────────────────────────────────────────
static void env() {
    std::string err;
    r14_sim_nvs_clear();
    {   // A fresh board: the open reads COM:CUEENV? (none); a write + save; the readback holds it, saved.
        const std::string log = "r14-cuelive-env.log";
        R14Link l; require(!l.cueenvRead(err) && err == "not open", "not open");
        require(l.open(cfg36(log), err) && wait_state(l, "READY", 3000), "open: " + err);
        for (int i = 0; i < 100 && l.status().cueenv_board.empty(); ++i) sleep_ms(5);
        R14LinkStatus st = l.status();
        require(st.cueenv_board.find("CUEENV:set=0 stored=none") == 0, "read at open: " + st.cueenv_board);
        require(st.cuelive_board.find("CUELIVE:run=0 ") == 0, "live values read at open (the next arm's): " + st.cuelive_board);
        r14wire::CueEnv bad = envA2(); bad.gain_max = 2001; require(!l.cueenvWrite(bad, true, err), "invalid envelope refused");
        require(l.cueenvWrite(envA2(), true, err), "write: " + err);
        require(!l.cueenvRead(err) && err.find("in hand") != std::string::npos, "one at a time: " + err);
        require(wait_env(l, 4000), "write done");
        st = l.status();
        require(st.cueenv_op == "ok" && st.cueenv_match, "write ok: " + st.cueenv_op + " " + st.cueenv_op_msg);
        const r14wire::CueEnvReply r = r14wire::parse_cueenv(st.cueenv_board);
        require(r.ok && r.env == envA2() && r.stored == r14::cueax::OK && r.saved_equal == 1, "board holds A2 saved: " + st.cueenv_board);
        require(st.cueenv_saved == "CUEENV:saved=1 stored=ok", "saved line: " + st.cueenv_saved);
        l.close();
        const std::vector<Tx> tx = tx_lines(log, "COM:CUEENV");
        const int off = index_of(tx, "COM:CUEENV OFF");
        require(off >= 0 && tx.size() >= size_t(off + 12) && tx[size_t(off + 1)].cmd == "COM:CUEENV GAIN 0 656" && tx[size_t(off + 3)].cmd == "COM:CUEENV AX surge 1200 3000 6000" &&
                tx[size_t(off + 5)].cmd == "COM:CUEENV AX heave 1200 1500 4000" && tx[size_t(off + 9)].cmd == "COM:CUEENV TILT 70" && tx[size_t(off + 10)].cmd == "COM:CUEENV SAVE" &&
                tx[size_t(off + 11)].cmd == "COM:CUEENV?", "envelope lines in order");
    }
    {   // A reboot loads it; verify streams; a RAM-only change then fails verify on the store.
        const std::string log = "r14-cuelive-verify.log";
        R14Link l; R14LinkConfig c = cfg36(log); c.cueenv.mode = r14wire::CUEENV_VERIFY; c.cueenv.want = envA2();
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open verify: " + err);
        for (int i = 0; i < 100 && l.status().cueenv_board.empty(); ++i) sleep_ms(5);
        require(r14wire::parse_cueenv(l.status().cueenv_board).env == envA2(), "boot loads the store: " + l.status().cueenv_board);
        l.setGate(true);
        { Feeder f(l); require(l.arm(err), "arm"); require(wait_state(l, "STREAMING", 4000), "verify streams: " + l.status().state + " " + l.status().why);
          require(l.status().cueenv_arm.find("verify ok") == 0, "judged: " + l.status().cueenv_arm);
          require(!l.cueenvWrite(envA2(), false, err) && err.find("between runs") != std::string::npos, "envelope refused while streaming: " + err);
          sleep_ms(300); l.stop(); require(wait_state(l, "ENDED", 6000), "ended: " + l.status().why); }
        r14wire::CueEnv ram = envA2(); ram.gain_max = 500;
        require(l.cueenvWrite(ram, false, err) && wait_env(l, 4000) && l.status().cueenv_op == "ok", "RAM write: " + l.status().cueenv_op_msg);
        require(l.arm(err), "arm 2");
        require(wait_state(l, "FAULT", 4000) && l.status().why == "CUEENV_MISMATCH", "verify on a RAM change: " + l.status().why);
        require(l.status().cueenv_arm.find("verify MISMATCH") == 0, "says why: " + l.status().cueenv_arm);
        l.close();
        const std::vector<Tx> tx = tx_lines(log, nullptr);
        int arms = 0; for (const auto& t : tx) if (t.cmd.compare(0, 8, "COM:ARM ") == 0) ++arms;
        require(arms == 1, "the mismatched arm sent no COM:ARM: " + std::to_string(arms));
        const int q = index_of(tx, "COM:CUEENV?"), ax = index_of(tx, "COM:CUEAX?"), a = index_of(tx, "COM:ARM ");
        require(q >= 0 && ax >= 0 && a > ax, "COM:CUEENV? read in the setup before COM:ARM");
    }
    {   // A save cut short boots no envelope (stored bad, set 0); an empty envelope saved boots none.
        R14Link l; require(l.open(cfg36("r14-cuelive-cut.log"), err) && wait_state(l, "READY", 3000), "open cut");
        r14_sim_nvs_fail_at(4);
        require(l.cueenvWrite(envA2(), true, err) && wait_env(l, 4000) && l.status().cueenv_op == "failed", "cut save fails: " + l.status().cueenv_op_msg);
        l.close(); r14_sim_nvs_fail_at(-1);
        R14Link l2; require(l2.open(cfg36("r14-cuelive-cut2.log"), err) && wait_state(l2, "READY", 3000), "open after cut");
        for (int i = 0; i < 100 && l2.status().cueenv_board.empty(); ++i) sleep_ms(5);
        require(l2.status().cueenv_board.find("CUEENV:set=0 stored=bad") == 0, "cut store boots none, bad: " + l2.status().cueenv_board);
        l2.close();
        write_env("r14-cuelive-env-a2.log", envA2(), true);   // the A2 store again for the tests after
    }
    {   // A verify plan on build 35 refuses the arm (it has no COM:CUEENV).
        R14Link l; R14LinkConfig c = cfg36("r14-cuelive-plan35.log", 35); c.cueenv.mode = r14wire::CUEENV_VERIFY; c.cueenv.want = envA2();
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open plan 35");
        l.setGate(true); require(l.arm(err), "arm 35"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_CUEENV_NEEDS_BUILD_36", "plan on 35: " + l.status().why);
        l.close();
    }
}

// ── live ───────────────────────────────────────────────────────────
static r14wire::LiveTune gain(int32_t g) { r14wire::LiveTune t; t.has_gain = true; t.gain_milli = g; return t; }
static void live() {
    std::string err;
    const std::string log = "r14-cuelive-live.log";
    remove("live_tune.jsonl");
    R14Link l; R14LinkConfig c = cfg36(log); c.cueenv.mode = r14wire::CUEENV_VERIFY; c.cueenv.want = envA2();
    require(l.open(c, err) && wait_state(l, "READY", 3000), "open live: " + err);
    long long id = 0;
    require(!l.liveTune(gain(300), "test", "out of a run", &id, err) && err.find("only while a run streams") != std::string::npos, "refused out of a run: " + err);
    l.setGate(true);
    Feeder f(l);
    require(l.arm(err) && wait_state(l, "STREAMING", 4000), "streaming: " + l.status().why);
    for (int i = 0; i < 200 && l.status().cuelive_board.find("CUELIVE:run=1") != 0; ++i) sleep_ms(5);
    R14LinkStatus st = l.status();
    r14wire::CueLiveReply cl = r14wire::parse_cuelive(st.cuelive_board);
    require(cl.ok && cl.run == 1 && cl.gain.arm == 86 && cl.gain.now == 86 && cl.k_arm[0] == 53, "run in hand at its arm values: " + st.cuelive_board);
    // A gain change: taken, read back, glides on the board (250 milli/s: 86 -> 487 in 1.6 s).
    require(l.liveTune(gain(487), "test", "A1 gain", &id, err), "gain 487: " + err);
    require(wait_live(l, id, 2000) && l.status().cuelive_op == "ok", "taken: " + l.status().cuelive_op + " " + l.status().cuelive_op_msg);
    cl = r14wire::parse_cuelive(l.status().cuelive_board);
    require(cl.gain.target == 487 && cl.gain.arm == 86 && cl.gain.now >= 86 && cl.gain.now < 487, "read back gliding: " + l.status().cuelive_board);
    bool mid = false; int32_t prev = cl.gain.now;
    for (int i = 0; i < 40; ++i) {
        sleep_ms(100);
        const std::vector<r14wire::LiveMetrics> m = l.metrics(0, 600);
        if (!m.empty()) { const long long g = m.back().gain_milli; if (g > 86 && g < 487) mid = true; require(g >= prev - 1, "gain never steps back"); prev = int32_t(g); if (g == 487) break; }
    }
    require(mid && prev == 487, "the board glided to 487: " + std::to_string(prev));
    // Metrics at 10 Hz: the lag in degrees with the board's scale; frames ~10 a window.
    {
        const std::vector<r14wire::LiveMetrics> m = l.metrics(0, 600);
        require(m.size() >= 15, "metrics samples: " + std::to_string(m.size()));
        double lag = 0; long long fr = 0; int ok = 0;
        for (const auto& x : m) { if (x.run == 1) { lag = (std::max)(lag, x.lag_max_deg); fr += x.frames; ++ok; require(x.simulated && x.div_max > 0 && x.lag_max_deg >= 0, "sample"); } }
        require(ok >= 10 && lag > 0.0 && fr > 100, "lag seen " + std::to_string(lag) + " frames " + std::to_string(fr));
        const uint64_t last = m.back().seq_app;
        sleep_ms(350); require(l.metrics(last, 600).size() >= 2 && l.metrics(last, 600).front().seq_app == last + 1, "since_seq");
    }
    // Outside the envelope: the app sends nothing; the log says why.
    require(!l.liveTune(gain(700), "test", "too much", &id, err) && err.find("ENV_GAIN") != std::string::npos, "outside the envelope: " + err);
    { r14wire::LiveTune t; t.has_ax[2] = true; t.ax_gain_milli[2] = 1000; t.ax_lp_mhz[2] = 1000; require(!l.liveTune(t, "test", "heave too low", &id, err) && err.find("ENV_AX_LP") != std::string::npos, "lp outside: " + err); }
    // Heave lp 4 -> 2 Hz (1 octave/s): its own corner, the others keep following COM:CUE.
    { r14wire::LiveTune t; t.has_ax[2] = true; t.ax_gain_milli[2] = 1000; t.ax_lp_mhz[2] = 2000;
      require(l.liveTune(t, "test", "heave 2 Hz", &id, err) && wait_live(l, id, 2000) && l.status().cuelive_op == "ok", "heave lp: " + l.status().cuelive_op_msg);
      r14wire::CueLiveAxReply a; for (int i = 0; i < 40; ++i) { sleep_ms(100); require(l.cueliveRead(err), "read"); sleep_ms(30); a = r14wire::parse_cuelive_ax(l.status().cuelive_ax_board); if (a.ok && a.lp_now[2] == 2000) break; }
      require(a.ok && a.lp_now[2] == 2000 && a.lp_target[2] == 2000 && a.lp_now[0] == 4000 && !a.follow[2] && a.follow[0], "heave glided to 2 Hz: " + l.status().cuelive_ax_board); }
    // The board's own refusal is reported (forced here: the simulated board answers CUELIVE:refused).
    r14_sim_cuelive_force_refusal("ENV_GAIN");
    require(l.liveTune(gain(400), "test", "board refuses", &id, err) && wait_live(l, id, 2000), "sent: " + err);
    require(l.status().cuelive_op == "refused ENV_GAIN", "board refusal: " + l.status().cuelive_op);
    r14_sim_cuelive_force_refusal(nullptr);
    // Rate and merge: three at once; the first starts, the third replaces the second (merged); none start within 0.2 s.
    { long long a = 0, b = 0, d = 0;
      require(l.liveTune(gain(450), "test", "r1", &a, err) && l.liveTune(gain(460), "test", "r2", &b, err) && l.liveTune(gain(470), "test", "r3", &d, err), "three: " + err);
      require(wait_live(l, d, 3000) && l.status().cuelive_op == "ok", "the newest taken: " + l.status().cuelive_op);
      require(l.status().cuelive_merged >= 1, "merged counted"); }
    // Tilt live (level 3 at the arm -> level 4) and REVERT (every target back to the arm's).
    { int32_t ks = 0, kw = 0; require(l.tiltLevelK(4, ks, kw, err) && ks == 70 && kw == 70, "level 4 k");
      r14wire::LiveTune t; t.has_tilt = true; t.k_surge_milli = ks; t.k_sway_milli = kw;
      require(l.liveTune(t, "test", "tilt 4", &id, err) && wait_live(l, id, 2000) && l.status().cuelive_op == "ok", "tilt: " + l.status().cuelive_op_msg);
      sleep_ms(100); require(l.cueliveRead(err), "read"); sleep_ms(60);   // the board takes the slot at its next frame
      require(r14wire::parse_cuelive(l.status().cuelive_board).k_now[0] == 70, "tilt k in force: " + l.status().cuelive_board); }
    { r14wire::LiveTune t; t.revert = true;
      require(l.liveTune(t, "test", "revert", &id, err) && wait_live(l, id, 2000) && l.status().cuelive_op == "ok", "revert: " + l.status().cuelive_op_msg);
      cl = r14wire::parse_cuelive(l.status().cuelive_board);
      require(cl.gain.target == 86 && cl.k_target[0] == 53, "targets back to the arm's: " + l.status().cuelive_board); }
    sleep_ms(300);
    l.stop();
    require(wait_state(l, "ENDED", 8000), "ended: " + l.status().why);
    st = l.status();
    require(st.end6_exact && !st.mismatch, "the run ended exact");
    require(!l.liveTune(gain(300), "test", "after the run", &id, err), "refused after the run");
    // The next run starts at its arm values (the board's rule), in the same open: no app restart.
    require(l.arm(err) && wait_state(l, "STREAMING", 4000), "second run: " + l.status().why);
    for (int i = 0; i < 200; ++i) { cl = r14wire::parse_cuelive(l.status().cuelive_board); if (cl.ok && cl.run == 1 && cl.live_run >= 2) break; sleep_ms(5); }
    require(cl.ok && cl.gain.now == 86 && cl.gain.target == 86 && cl.seq >= 0, "second run at its arm values: " + l.status().cuelive_board);
    require(l.liveTune(gain(656), "test", "A2 in run 2", &id, err) && wait_live(l, id, 2000) && l.status().cuelive_op == "ok", "run 2 change");
    sleep_ms(200); l.stop(); require(wait_state(l, "ENDED", 8000), "ended 2");
    const std::string jsonl = l.status().tune_log_path;
    const std::vector<std::string> tl = l.tuneLog(100);
    l.close();
    // Every request in the log (taken, refused by the app, refused by the board), with the board's values before and after.
    require(!jsonl.empty(), "jsonl path");
    std::vector<std::string> rows; read_log(jsonl, rows);
    int taken = 0, app = 0, board = 0, settled = 0;
    for (const auto& r : rows) {
        if (r.find("\"event\":\"settled\"") != std::string::npos) {   // the board's values once a glide ended
            ++settled; require(r.find("slewing=0") != std::string::npos && r.find("\"cuelive\":\"CUELIVE:run=1") != std::string::npos, "settled entry: " + r); continue;
        }
        require(r.front() == '{' && r.back() == '}' && r.find("\"before\":{\"cuelive\":\"CUELIVE:") != std::string::npos, "entry has before: " + r);
        if (r.find("\"outcome\":\"ok\"") != std::string::npos) require(r.find("\"before\":{\"cuelive\":\"CUELIVE:run=1") != std::string::npos, "a taken request's before is read fresh in the run: " + r);
        if (r.find("\"outcome\":\"ok\"") != std::string::npos) { ++taken; require(r.find("\"after\":{\"cuelive\":\"CUELIVE:run=1") != std::string::npos && r.find("\"replies\":[\"CUELIVE:ok") != std::string::npos, "taken entry has after: " + r); }
        if (r.find("\"outcome\":\"refused_app\"") != std::string::npos) ++app;
        if (r.find("\"outcome\":\"refused\"") != std::string::npos) { ++board; require(r.find("CUELIVE:refused why=ENV_GAIN") != std::string::npos, "board refusal entry"); }
    }
    require(taken >= 6 && app >= 4 && board == 1 && settled >= 2, "log: taken " + std::to_string(taken) + " app " + std::to_string(app) + " board " + std::to_string(board) +
            " settled " + std::to_string(settled));
    require(tl.size() == rows.size(), "in-memory log = file");
    // The wire: no COM:CUELIVE request out of a run; at most one request start in 0.2 s; never an out-of-envelope line.
    std::vector<std::string> lg; read_log(log, lg);
    bool streaming = false; double last_start = -1;
    for (const auto& r : lg) {
        if (r.find("EV state ") != std::string::npos) streaming = r.find("-> STREAMING") != std::string::npos || r.find("-> HOLDING") != std::string::npos || (streaming && r.find("STREAMING -> HOLDING") != std::string::npos);
        if (r.find(" TX ") == std::string::npos) continue;
        const size_t k = r.find(" TX "); const size_t cc = r.find(' ', k + 4); const std::string cmd = r.substr(cc + 1);
        if (cmd.compare(0, 12, "COM:CUELIVE ") == 0) {
            require(streaming, "a COM:CUELIVE request only while streaming: " + r);
            require(cmd != "COM:CUELIVE GAIN 700" && cmd != "COM:CUELIVE AX heave 1000 1000", "never an out-of-envelope line");
        }
    }
    for (const auto& r : lg) if (r.find("EV live id=") != std::string::npos && r.find(" start lines=") != std::string::npos) {
        const double t = atof(r.c_str()); require(last_start < 0 || t - last_start >= 0.199, "two requests within 0.2 s"); last_start = t;
    }
    int livem = 0; for (const auto& t : tx_lines(log, "COM:LIVEM?")) { (void)t; ++livem; }
    require(livem >= 30, "COM:LIVEM? polled: " + std::to_string(livem));
}

// ── b35: nothing new without asking ───────────────────────────────
static void b35() {
    std::string err;
    const std::string log = "r14-cuelive-b35.log";
    R14Link l; R14LinkConfig c = cfg36(log, 35);
    require(l.open(c, err) && wait_state(l, "READY", 3000), "open 35");
    l.setGate(true);
    { Feeder f(l); require(l.arm(err) && wait_state(l, "STREAMING", 4000), "35 streams");
      long long id = 0; require(!l.liveTune(gain(300), "test", "35", &id, err) && err.find("not build 36") != std::string::npos, "35 refuses live: " + err);
      sleep_ms(400); l.stop(); require(wait_state(l, "ENDED", 6000), "35 ended"); }
    l.close();
    for (const char* v : {"COM:LIVEM?", "COM:CUEENV", "COM:CUELIVE", "COM:LIVE6CFG"}) require(tx_lines(log, v).empty(), std::string("build 35 sends no ") + v);
    std::vector<std::string> rows; read_log(log, rows);
    for (const auto& r : rows) require(r.find("EV cueenv") == std::string::npos && (r.find("EV live id") == std::string::npos || r.find("refused_app") != std::string::npos) && r.find("EV live run") == std::string::npos, "no new log lines on 35: " + r);
    R14Link m; R14LinkConfig c2 = cfg36("r14-cuelive-b35m.log", 35); c2.metrics_hz = 10;
    require(m.open(c2, err) && wait_state(m, "READY", 3000), "open 35 metrics");
    m.setGate(true); require(m.arm(err), "arm"); sleep_ms(150);
    require(m.status().why == "ARM_REFUSED_METRICS_NEED_BUILD_36", "metrics on 35 refuse the arm: " + m.status().why);
    m.close();
    R14LinkConfig c3 = cfg36("x.log"); c3.metrics_hz = 11; R14Link n; require(!n.open(c3, err) && err.find("metrics_hz") == 0, "metrics_hz bound: " + err);
}

// ── div: the board's divergence ceiling still ends the run after a live change ─────
static void div() {
    std::string err;
    R14Link l; R14LinkConfig c = cfg36("r14-cuelive-div.log"); c.div_max = 300; c.live.limit = 10500;
    c.live.w20 = 200; c.live.acc = 200;   // slow lanes (10k pps): a gain step makes them fall behind each other
    require(l.open(c, err) && wait_state(l, "READY", 3000), "open div");
    l.setGate(true);
    Feeder f(l, 90.0f);
    require(l.arm(err) && wait_state(l, "STREAMING", 4000), "div streams: " + l.status().why);
    long long id = 0;
    require(l.liveTune(gain(656), "test", "to the top", &id, err) && wait_live(l, id, 2000), "gain 656: " + err);
    for (int i = 0; i < 1500 && l.status().state != "ENDED" && l.status().state != "FAULT"; ++i) sleep_ms(10);
    const R14LinkStatus st = l.status();
    require(st.state == "ENDED" && st.board_end == "LIVE_DIVERGENCE" && st.last_end.find("after=BOARD_ENDED") != std::string::npos && st.end6_exact,
            "the board ended the run on divergence (the live6 end the runner reads as rc 5): " + st.state + " " + st.why + " " + st.board_end + " " + st.last_end);
    l.close();
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        wire(); printf("wire ok (%ld)\n", checks);
        env(); printf("env ok (%ld)\n", checks);
        live(); printf("live ok (%ld)\n", checks);
        b35(); printf("b35 ok (%ld)\n", checks);
        div(); printf("div ok (%ld)\n", checks);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 cuelive: %ld checks passed\n", checks);
    return 0;
}
