// Build 47c, the app side, simulated boards only (docs/R14_FIRMWARE_BEHAVIOUR.md: a pause is not an error;
// the count cannot be kept exact, so every reset re-references; the reference only at the LOWER Hall edge crossed moving UP):
//   fast     a build-47c board (estop_fastref=1): after a pause the board re-references by its fast path: the app shows
//            "Re-referencing (fast)" (state FASTREF, its phase MOVE / CHECK / APPROACH), never a fault, keeps streaming, and the run goes
//            on by itself: release -> resumed under 6 s (the simulated board takes the plant's figures); COM:ESTOP FAST? read back.
//   press    the Pause button in the fast re-reference: shown as paused (no fault), the release starts it again.
//   full     r14_pause_set way "full": the build-47 re-reference ("Re-referencing", REREF_SEEK) instead.
//   old      a build-47 board without estop_fastref=1: estopFast refused, its re-reference as before.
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
static R14ProfileArm arm_of(const gp::GameProfile& p, uint64_t rev = 1) {
    R14ProfileArm a; a.set = true; a.game = p.game_id; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = rev; a.hz = p.hz;
    a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p); a.playout = p.playout;
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = no;
    return a;
}
struct Feeder {   // plugin samples at 100 Hz (game 1, AC)
    std::atomic<bool> run{true};
    std::thread th;
    explicit Feeder(R14Link& l) {
        th = std::thread([&l, this] {
            static uint64_t seq = 1, src = 1000000; int k = 0;
            while (run.load()) {
                const double t = k * 0.01;
                R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = src; s.t_host_s = R14Link::qpcSeconds();
                for (int i = 0; i < 6; ++i) s.pct[i] = float(20.0 * std::sin(2 * M_PI * (0.3 + 0.1 * i) * t));
                s.game = 1;
                l.push(s); src += 10000; ++k; sleep_ms(10);
            }
        });
    }
    ~Feeder() { run.store(false); if (th.joinable()) th.join(); }
};
static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 86 100000 4000 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
static R14LinkConfig cfg47(const std::string& log, bool b47, bool b47c = true) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {37}; c.sim_build = 37;
    c.sim_homing = "42"; c.sim_profile = true; c.sim_run_cap0 = true; c.sim_fixtick = true; c.sim_b46 = true; c.sim_b47 = b47; c.sim_b47c = b47c; c.live.max_s = 3;
    return c;
}
static void home6(R14Link& l) {
    std::string err;
    r14_sim_nvs_clear(); r14_sim_plant(0); r14_sim_drop_caps(true); r14_sim_field(true); r14_sim_alarm(0); r14_sim_estop(false);
    require(l.setGear(1, false, err), "gear 1: " + err); sleep_ms(120); require(l.setGear(1, true, err), "gear confirm: " + err);
    for (int i = 0; i < 400; ++i) { const R14LinkStatus s = l.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known) break; sleep_ms(5); }
    for (int a = 0; a < 6; ++a) {
        require(l.homecalSet(a, 0, 1, 0, err) && wait_home(l, 3000) && l.status().home_op == "ok", "homecal set " + std::to_string(a));
        require(l.homecalMax(a, int32_t(r14wire::deg_counts(110, 1)), err) && wait_home(l, 3000) && l.status().home_op == "ok", "homecal max " + std::to_string(a));
    }
    r14wire::Seek6Req q = r14wire::seek6_req_deg(63, 1, 20, 2, 110, 1, 120, true, 0); q.below_mask = 63;
    require(l.homeAll(q, true, err), "home all: " + err);
    require(wait_home(l, 120000) && l.status().home_op == "ok", "homed: " + l.status().home_op_msg);
    sleep_ms(2000);
}
static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
static void hall_setup() {
    r14_sim_hall_reset();
    for (int a = 0; a < 6; ++a) { R14SimHall h; h.center_deg = kEdges[a] + 5; h.width_deg = 10; h.start_deg = 0; r14_sim_hall_set(a, h); }
}
// The app stays in the run the whole time (STREAMING / HOLDING), never FAULT, for ms; true when the label became `want`.
static bool wait_label(R14Link& l, const std::string& want, int ms) {
    for (int i = 0; i < ms; i += 20) {
        const R14LinkStatus s = l.status();
        require(s.state == "STREAMING" || s.state == "HOLDING", "the app left the run in a pause: " + s.state + " " + s.why);
        if (s.estop_label == want) return true;
        sleep_ms(20);
    }
    return false;
}
static long long tx_count(R14Link& l) { return (long long)l.status().tx_frames; }   // COM:RAW and COM:RAWT


static double now_s() { return R14Link::qpcSeconds(); }
static R14Link* open47c(R14Link& l, const char* log, bool b47c) {
    std::string err; hall_setup(); l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg47(log, true, b47c), err) && wait_state(l, "READY", 4000), "open: " + err);
    home6(l); return &l;
}
static void fast() {
    std::string err; R14Link l; open47c(l, "r14-b47c-fast.log", true);
    require(l.status().estop_caps && l.status().estop_fast_caps, "build 47c caps (estop_pause=1 estop_fastref=1)");
    require(l.estopFastRead(err) && wait_home(l, 3000) && l.status().home_op == "ok" && l.status().estop_way == "fast", "COM:ESTOP FAST? default fast: " + l.status().estop_way);
    gp::GameProfile p = gp::defaults_ac(); l.setProfile(arm_of(p)); l.setGate(true);
    Feeder f(l);
    require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams: " + l.status().state + " " + l.status().why);
    sleep_ms(1500);
    double worst = 0;
    for (int i = 0; i < 3; ++i) {
        r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "no pause shown");
        sleep_ms(400); r14_sim_estop(false); const double t0 = now_s();
        require(wait_label(l, "Re-referencing (fast)", 4000), "no fast re-reference shown: " + l.status().estop_state);
        bool phase_seen = false; for (int t = 0; t < 3000 && !phase_seen; t += 20) { const std::string ph = l.status().estop_fr_phase; phase_seen = ph == "MOVE" || ph == "CHECK" || ph == "APPROACH"; sleep_ms(20); }
        require(phase_seen, "no fast re-reference phase shown: " + l.status().estop_fr_phase);
        require(wait_label(l, "", 8000), "no resume after the fast re-reference: " + l.status().estop_state);
        const double dt = now_s() - t0; worst = (std::max)(worst, dt);
        require(dt < 6.0, "release -> resumed " + std::to_string(dt) + " s (target under 6 s)");
        sleep_ms(1000);
        const R14LinkStatus s = l.status();
        require(s.state == "STREAMING" && s.profile_state == "VERIFIED", "after the fast re-reference: " + s.state);
        std::printf("  pause %d: Re-referencing (fast) shown, phase seen, resumed %.2f s after the release (app clock)\n", i, dt);
    }
    // The Pause button again in the fast re-reference: paused (no fault), the release starts it again.
    r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "pause 4"); sleep_ms(300); r14_sim_estop(false);
    require(wait_label(l, "Re-referencing (fast)", 4000), "fast 4");
    sleep_ms(1200); r14_sim_estop(true);
    require(wait_label(l, "Paused (E-stop button)", 1500), "a press in the fast re-reference not shown as a pause: " + l.status().estop_state);
    sleep_ms(1500); require(l.status().state == "STREAMING" || l.status().state == "HOLDING", "a press in the fast re-reference faulted: " + l.status().state);
    r14_sim_estop(false);
    require(wait_label(l, "Re-referencing (fast)", 4000), "no restart after the release");
    require(wait_label(l, "", 8000), "no resume after the restart");
    // The link asks COM:ESTOP FAST? once after each resume (the last fast re-reference: error vs bound, ms, release -> resumed).
    for (int t = 0; t < 3000 && l.status().estop_fast_line.find(" presses=1") == std::string::npos; t += 50) sleep_ms(50);
    {const R14LinkStatus s = l.status(); require(s.estop_fastrefs >= 5 && s.estop_rel_ms > 0 && s.estop_fast_line.find(" presses=1") != std::string::npos, "FAST? counters: " + s.estop_fast_line);}
    l.stop(); require(wait_state(l, "ENDED", 40000), "ended");
    require(l.estopFastRead(err) && wait_home(l, 3000) && l.status().home_op == "ok", "FAST? read between runs: " + err);
    l.close();
    std::printf("fast: Re-referencing (fast) with its phases, no fault, resumed by the board (worst %.2f s from the release); a press in it = a pause, restarted\n", worst);
}
static void full() {
    std::string err; R14Link l; open47c(l, "r14-b47c-full.log", true);
    require(!l.estopFast("sometimes", err), "a bad way taken");
    require(l.estopFast("full", err) && wait_home(l, 3000) && l.status().home_op == "ok" && l.status().estop_way == "full", "way full: " + err + " " + l.status().estop_way);
    gp::GameProfile p = gp::defaults_ac(); l.setProfile(arm_of(p)); l.setGate(true);
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams (full)");
        sleep_ms(1500); r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "pause (full)");
        sleep_ms(300); r14_sim_estop(false);
        require(wait_label(l, "Re-referencing", 5000), "full: no Re-referencing shown: " + l.status().estop_state);
        require(l.status().estop_state == "REREF_SEEK", "full: not the build-47 re-reference: " + l.status().estop_state);
        require(wait_label(l, "", 12000), "full: no resume");
        l.stop(); require(wait_state(l, "ENDED", 40000), "ended (full)");
    }
    l.close();
    std::printf("full: way full = the build-47 re-reference (Re-referencing, REREF_SEEK)\n");
}
static void old_board() {
    std::string err; R14Link l; open47c(l, "r14-b47c-old.log", false);
    require(l.status().estop_caps && !l.status().estop_fast_caps, "a build-47 board said estop_fastref=1");
    require(!l.estopFast("full", err) && !l.estopFastRead(err), "the fast settings taken by a build-47 board");
    l.close();
    std::printf("old: a build-47 board (no estop_fastref=1): the fast settings refused, nothing else changed\n");
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        fast();
        full();
        old_board();
    } catch (const std::exception& e) {
        std::printf("FAILED: %s (after %ld checks)\n", e.what(), checks);
        return 1;
    }
    std::printf("PASS r14_b47c_unit (%ld checks)\n", checks);
    return 0;
}