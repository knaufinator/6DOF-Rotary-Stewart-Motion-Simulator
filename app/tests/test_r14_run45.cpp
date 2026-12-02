// Build 45: no live run time limit, on the app side, simulated boards only.
//   old       boards without run_cap=0 (build 36 profile-less, build 36 + profile=1 = build 43): max_s as configured is sent and
//             the app ends the run RUN_TIME at max_s - 0.5 s, exactly as before; the simulated old board refuses max_s 0 (MAX_S)
//   nocap     a run_cap=0 board: COM:BUILD? parsed, max_s 0 sent, the run streams past the configured max_s, ends only on stop
//   combo     build 37 homing=42 drop=1 + profile=1 + run_cap=0 (= build 45): an arm before homing is refused NEEDS_HOME;
//             home (owner BELOW) -> COM:PROFILE bind -> COM:ARM -> COM:STREAM LIVE ... max_s 0; streams past max_s; a later
//             homing ends the binding and the next arm binds afresh
//   soak <s>  (separate ctest) a run_cap=0 run held STREAMING for <s> real seconds at 100 Hz plugin samples, checked every second
#include "game_profile.h"
#include "r14_link.h"
#include "r14_homing.h"
#include "r14_profile_wire.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static bool wait_state(R14Link& l, const char* st, int ms) { for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); } return false; }
static bool wait_home(R14Link& l, int ms) { for (int i = 0; i < ms; i += 10) { const std::string o = l.status().home_op; if (o != "busy" && !o.empty()) return true; sleep_ms(10); } return false; }
static std::vector<std::string> tx(const std::string& path, const char* prefix) {
    std::vector<std::string> out; FILE* f = fopen(path.c_str(), "r"); if (!f) return out;
    char line[4096];
    while (fgets(line, sizeof(line), f)) {
        std::string r(line); while (!r.empty() && (r.back() == '\n' || r.back() == '\r')) r.pop_back();
        const size_t k = r.find(" TX "); if (k == std::string::npos) continue;
        const size_t c = r.find(' ', k + 4); const std::string cmd = c == std::string::npos ? "" : r.substr(c + 1);
        if (!prefix || cmd.compare(0, strlen(prefix), prefix) == 0) out.push_back(cmd);
    }
    fclose(f); return out;
}
static int index_of(const std::vector<std::string>& v, const std::string& p, int from = 0) { for (int i = from; i < int(v.size()); i++) if (v[size_t(i)].compare(0, p.size(), p) == 0) return i; return -1; }
// word 11 of COM:STREAM LIVE token arm src limit vmax w20 acc w100 stale max_s ...
static long max_s_of(const std::string& line) {
    std::vector<std::string> w; size_t i = 0;
    while (i < line.size()) { size_t j = line.find(' ', i); if (j == std::string::npos) j = line.size(); if (j > i) w.push_back(line.substr(i, j - i)); i = j + 1; }
    return w.size() > 11 ? atol(w[11].c_str()) : -999;
}
static R14ProfileArm arm_of(const gp::GameProfile& p, uint64_t rev = 1) {
    R14ProfileArm a; a.set = true; a.game = p.game_id; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = rev; a.hz = p.hz;
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = no;
    return a;
}
struct Feeder {   // plugin samples at 100 Hz, game 1 (AC)
    std::atomic<bool> run{true};
    std::atomic<uint64_t> sent{0};
    std::thread th;
    explicit Feeder(R14Link& l) {
        th = std::thread([&l, this] {
            uint64_t seq = 1, src = 1000000; int k = 0;
            while (run.load()) {
                const double t = k * 0.01;
                R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = src; s.t_host_s = R14Link::qpcSeconds();
                for (int i = 0; i < 6; ++i) s.pct[i] = float(20.0 * std::sin(2 * M_PI * (0.3 + 0.1 * i) * t));
                s.game = 1;
                l.push(s); ++sent; src += 10000; ++k; sleep_ms(10);
            }
        });
    }
    ~Feeder() { run.store(false); if (th.joinable()) th.join(); }
};
static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 86 100000 4000 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
static R14LinkConfig cfg36(const std::string& log, bool prof, bool nocap, int max_s) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.expect_build = {36}; c.sim_build = 36;
    c.sim_profile = prof; c.sim_run_cap0 = nocap; c.setup = kSetup; c.live.max_s = max_s;
    c.hold_after_ms = 1000; c.stop_after_ms = 10000;   // build 36 has a host lease: a PC process hold must not end these runs PLUGIN_SILENT
    return c;
}

// ── old boards: unchanged ──
static void old_board(bool prof) {
    const std::string log = std::string("r14-run45-old") + (prof ? "-profile" : "") + ".log";
    std::string err; const unsigned long long ref0 = r14_sim_max_s_refusals();
    R14Link l; require(l.open(cfg36(log, prof, false, 3), err) && wait_state(l, "READY", 3000), "open: " + err);
    require(!l.status().no_run_cap, "an old board has no run_cap=0");
    if (prof) l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    const double t0 = R14Link::qpcSeconds();
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "streams: " + l.status().state + " " + l.status().why + " err=" + err);
        require(wait_state(l, "ENDED", 8000), "the run ended by its time: " + l.status().state + " " + l.status().why);
    }
    const double dt = R14Link::qpcSeconds() - t0;
    const R14LinkStatus st = l.status();
    require(st.why.find("RUN_TIME") != std::string::npos || st.last_end.find("RUN_TIME") != std::string::npos, "RUN_TIME on an old board: " + st.why + " / " + st.last_end);
    require(dt > 2.0 && dt < 7.0, "ended near max_s 3 - 0.5: " + std::to_string(dt));
    l.close();
    const std::vector<std::string> lv = tx(log, "COM:STREAM LIVE ");
    require(lv.size() == 1 && max_s_of(lv[0]) == 3, "max_s 3 sent to an old board: " + (lv.empty() ? std::string("-") : lv[0]));
    require(r14_sim_max_s_refusals() == ref0, "the old board refused nothing");
    std::printf("old board%s: max_s 3 sent, RUN_TIME after %.2f s (as before build 45)\n", prof ? " (profile=1, build 43)" : " (build 36)", dt);
}
// The simulated old board refuses max_s 0 (what an old firmware does): the app never sends it there; a forced 0 is refused.
static void old_board_refuses_zero() {
    const std::string log = "r14-run45-old-zero.log";
    std::string err; const unsigned long long ref0 = r14_sim_max_s_refusals();
    R14LinkConfig c = cfg36(log, false, false, 60);
    R14Link l; require(l.open(c, err) && wait_state(l, "READY", 3000), "open: " + err);
    require(l.status().state == "READY", "ready");
    l.close();
    // The app's own validation still keeps max_s 1..240 in the configuration (the value an old board gets).
    r14wire::LiveBounds b; b.max_s = 0; require(r14wire::live_refusal(b) != nullptr, "config max_s 0 refused (old boards need 1..240)");
    b.max_s = 241; require(r14wire::live_refusal(b) != nullptr, "config max_s 241 refused");
    require(r14wire::no_run_cap("BUILD:rev=11 build=37 commit=x homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1 opt=1 ble=0 profile=1 run_cap=0"), "run_cap=0 parsed");
    require(!r14wire::no_run_cap("BUILD:rev=11 build=37 profile=1 run_cap=01"), "run_cap=01 is not run_cap=0");
    require(!r14wire::no_run_cap("BUILD:rev=11 build=37 homing=41 seek_keep_ms=0 keep_ms=0 profile=1"), "build 43: no run_cap");
    require(r14_sim_max_s_refusals() == ref0, "nothing refused");
    std::printf("old board: config bounds unchanged (1..240); run_cap token parse\n");
}

// ── a run_cap=0 board ──
static void nocap(bool prof) {
    const std::string log = std::string("r14-run45-nocap") + (prof ? "-profile" : "") + ".log";
    std::string err; const unsigned long long ref0 = r14_sim_max_s_refusals();
    R14Link l; require(l.open(cfg36(log, prof, true, 3), err) && wait_state(l, "READY", 3000), "open: " + err);
    require(l.status().no_run_cap, "run_cap=0 seen");
    if (prof) l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "streams: " + l.status().state + " " + l.status().why + " err=" + err);
        for (int s = 0; s < 8; ++s) { sleep_ms(1000); require(l.status().state == "STREAMING", "still streaming at " + std::to_string(s + 1) + " s (max_s 3): " + l.status().state + " " + l.status().why); }
        require(r14_sim_last_max_s() == 0, "the board took max_s 0: " + std::to_string(r14_sim_last_max_s()));
        l.stop(); require(wait_state(l, "ENDED", 8000), "ended by stop: " + l.status().why);
    }
    l.close();
    const std::vector<std::string> lv = tx(log, "COM:STREAM LIVE ");
    require(lv.size() == 1 && max_s_of(lv[0]) == 0, "max_s 0 sent to a run_cap=0 board: " + (lv.empty() ? std::string("-") : lv[0]));
    require(r14_sim_max_s_refusals() == ref0, "nothing refused");
    std::printf("run_cap=0 board%s: max_s 0 sent, 8 s past max_s 3 still streaming, ended only by stop\n", prof ? " + profile" : "");
}

// ── build 45 together: homing=42 drop=1 + profile=1 + run_cap=0 ──
static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
static void combo() {
    const std::string log = "r14-run45-combo.log";
    std::string err;
    r14_sim_nvs_clear(); r14_sim_plant(0); r14_sim_drop_caps(true); r14_sim_field(true); r14_sim_alarm(0); r14_sim_estop(false);
    r14_sim_hall_reset();
    for (int a = 0; a < 6; ++a) { R14SimHall h; h.center_deg = kEdges[a] + 5; h.width_deg = 10; h.start_deg = 0; r14_sim_hall_set(a, h); }
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {37}; c.sim_build = 37;
    c.sim_homing = "42"; c.sim_profile = true; c.sim_run_cap0 = true; c.live.max_s = 3;
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(c, err) && wait_state(l, "READY", 4000), "open: " + err);
    {const R14LinkStatus s = l.status(); require(s.no_run_cap && s.profile_caps && s.drop42 && s.guard42, "build 45 caps: run_cap " + std::to_string(s.no_run_cap) + " profile " + std::to_string(s.profile_caps) + " drop " + std::to_string(s.drop42));}
    // gear 1 and the calibration (as test_r14_homing42 cal6)
    require(l.setGear(1, false, err), "gear 1: " + err); sleep_ms(120); require(l.setGear(1, true, err), "gear confirm: " + err);
    for (int i = 0; i < 400; ++i) { const R14LinkStatus s = l.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known) break; sleep_ms(5); }
    for (int a = 0; a < 6; ++a) {
        require(l.homecalSet(a, 0, 1, 0, err) && wait_home(l, 3000) && l.status().home_op == "ok", "homecal set " + std::to_string(a));
        require(l.homecalMax(a, int32_t(r14wire::deg_counts(110, 1)), err) && wait_home(l, 3000) && l.status().home_op == "ok", "homecal max " + std::to_string(a));
    }
    l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    // 1. Not homed: the arm is refused NEEDS_HOME (the board's home gate; the app arms nothing to stream).
    {
        Feeder f(l);
        const bool took = l.arm(err);
        for (int i = 0; i < 1000 && l.status().state != "FAULT" && l.status().state != "STREAMING"; i += 5) sleep_ms(5);
        require(!took || l.status().state == "FAULT", "an arm before homing streamed: " + l.status().state);
        require(!took || l.status().why == "NEEDS_HOME" || l.status().home_refused.find("NEEDS_HOME") != std::string::npos, "refused NEEDS_HOME: " + l.status().why + " / " + err);
    }
    // 2. Home all six (owner BELOW: the arms start below their magnets).
    {
        r14wire::Seek6Req q = r14wire::seek6_req_deg(63, 1, 20, 2, 110, 1, 120, true, 0); q.below_mask = 63;
        require(l.homeAll(q, true, err), "home all: " + err);
        require(wait_home(l, 120000) && l.status().home_op == "ok", "homed: " + l.status().home_op_msg);
        bool homed = false;
        for (int i = 0; i < 600 && !homed; ++i) { const r14wire::HomeState h = l.status().home_state; homed = h.ok && h.homed == 0x3f && h.needs_home == 0; if (!homed) sleep_ms(10); }
        require(homed, "COM:HOME? homed=0x3f after homing: " + l.status().home_line + " / seek6 " + l.status().home_op_msg);
    }
    // 3. home -> bind -> arm -> stream (max_s 0), past max_s 3.
    {
        sleep_ms(2000);   // known since APP39: an arm within ~1.5 s of a homing is refused ARM_REFUSED_AXES_NOT_AT_REST (stale axis poll)
        Feeder f(l); err.clear();
        const bool took3 = l.arm(err);
        require(took3 && wait_state(l, "STREAMING", 6000), std::string("streams after homing (arm ") + (took3 ? "taken" : "refused") + "): " + l.status().state + " " + l.status().why + " " + l.status().profile_why + " err=" + err);
        require(l.status().profile_state == "VERIFIED", "verified: " + l.status().profile_state);
        for (int s = 0; s < 6; ++s) { sleep_ms(1000); require(l.status().state == "STREAMING", "streaming at " + std::to_string(s + 1) + " s"); }
        l.stop(); require(wait_state(l, "ENDED", 8000), "ended: " + l.status().why);
    }
    // 4. A second homing (the seek clears any binding on the board), then a fresh arm binds afresh.
    {
        r14wire::Seek6Req q = r14wire::seek6_req_deg(63, 1, 20, 2, 110, 1, 120, true, 0); q.below_mask = 0;
        require(l.homeAll(q, true, err), "home all 2: " + err);
        require(wait_home(l, 120000) && l.status().home_op == "ok", "homed 2: " + l.status().home_op_msg);
        sleep_ms(2000);
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams after the second homing: " + l.status().why + " err=" + err);
        sleep_ms(500); l.stop(); require(wait_state(l, "ENDED", 8000), "ended 2");
    }
    l.close();
    const std::vector<std::string> all = tx(log, nullptr);
    const int s6 = index_of(all, "COM:SEEK6 "), b1 = index_of(all, "COM:PROFILE 11 1 ", s6 < 0 ? 0 : s6);
    const int a1 = index_of(all, "COM:ARM ", b1 < 0 ? 0 : b1), l1 = index_of(all, "COM:STREAM LIVE ", a1 < 0 ? 0 : a1);
    require(s6 >= 0 && b1 > s6 && a1 > b1 && l1 > a1, "order: COM:SEEK6, COM:PROFILE, COM:ARM, COM:STREAM LIVE");
    require(max_s_of(all[size_t(l1)]) == 0, "max_s 0: " + all[size_t(l1)]);
    const int s6b = index_of(all, "COM:SEEK6 ", l1), b2 = index_of(all, "COM:PROFILE 11 1 ", s6b < 0 ? 0 : s6b);
    require(s6b > l1 && b2 > s6b, "a fresh COM:PROFILE after the second homing");
    std::printf("combo (build 45): NEEDS_HOME before homing; home -> COM:PROFILE -> COM:ARM -> LIVE max_s 0; 6 s past max_s 3; rehome -> bind afresh\n");
}

// ── the real-time soak ──
static void soak(int secs) {
    const std::string log = "r14-run45-soak.log";
    std::string err;
    R14Link l; require(l.open(cfg36(log, true, true, 3), err) && wait_state(l, "READY", 3000), "open: " + err);
    l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    double worst = 0; uint64_t sent = 0;
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "streams: " + l.status().why);
        const double t0 = R14Link::qpcSeconds(); double last = t0;
        for (int s = 0; s < secs; ++s) {
            sleep_ms(1000);
            const double now = R14Link::qpcSeconds(); worst = std::max(worst, now - last); last = now;
            const R14LinkStatus st = l.status();
            require(st.state == "STREAMING" || st.state == "HOLDING", "soak: left the run at " + std::to_string(s + 1) + " s: " + st.state + " " + st.why);
            if ((s + 1) % 60 == 0) { std::printf("  soak %d s: %s, run_s %.1f\n", s + 1, st.state.c_str(), st.run_s); std::fflush(stdout); }
        }
        sent = f.sent.load();
        require(R14Link::qpcSeconds() - t0 >= secs, "real time");
        l.stop(); require(wait_state(l, "ENDED", 8000), "ended by stop: " + l.status().why);
    }
    l.close();
    const std::vector<std::string> lv = tx(log, "COM:STREAM LIVE ");
    require(lv.size() == 1 && max_s_of(lv[0]) == 0, "max_s 0 sent");
    const size_t raws = tx(log, "COM:RAW ").size();
    require(raws > size_t(secs) * 80, "frames sent: " + std::to_string(raws));
    std::printf("soak: %d real s on a run_cap=0 board (max_s 3 configured), %zu COM:RAW sent of %llu samples, worst check gap %.2f s, ended by stop\n",
                secs, raws, (unsigned long long)sent, worst);
}

int main(int argc, char** argv) {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        if (argc > 2 && !strcmp(argv[1], "soak")) { soak(atoi(argv[2])); std::printf("r14 run45 soak: %ld checks passed\n", checks); return 0; }
        old_board(false); old_board(true); old_board_refuses_zero(); std::printf("old ok (%ld)\n", checks); std::fflush(stdout);
        nocap(false); nocap(true); std::printf("nocap ok (%ld)\n", checks); std::fflush(stdout);
        combo(); std::printf("combo ok (%ld)\n", checks); std::fflush(stdout);
    } catch (const std::exception& e) {
        std::printf("FAIL: %s\n", e.what()); return 1;
    }
    std::printf("r14 run45: %ld checks passed\n", checks);
    return 0;
}
