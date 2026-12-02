// Build 47, the app side, simulated boards only (docs/R14_FIRMWARE_BEHAVIOUR.md: the E-stop
// button pauses, the board ramps back in after the reset; a pause is not an error):
//   pause     a build-47 board (estop_pause=1): the Pause (E-stop) button in a game run: the app shows "Paused (E-stop button)",
//             never faults, never sends a stop, keeps streaming (the board ignores and counts the frames); the reset: the board
//             resumes by itself, the app shows it and streams on. 5 s and 0.3 s pauses, both cue modes.
//   stop      a stop asked while paused waits for the reset (the app's stop wait does not run in a pause) and ends ENDED.
//   settings  r14_pause_set (mode / unc_md / npause; between runs) and r14_pause_resume (mode wait); refused on a board without
//             estop_pause=1; mode stop = build 46 (the run ends, FAULT).
//   old       a build-46 board (no estop_pause=1): the E-stop in a run is a FAULT as before (unchanged).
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
static R14LinkConfig cfg47(const std::string& log, bool b47) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {37}; c.sim_build = 37;
    c.sim_homing = "42"; c.sim_profile = true; c.sim_run_cap0 = true; c.sim_fixtick = true; c.sim_b46 = true; c.sim_b47 = b47; c.live.max_s = 3;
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

static void pause(bool tick) {
    const std::string log = std::string("r14-b47-pause") + (tick ? "-tick" : "") + ".log";
    std::string err; hall_setup();
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg47(log, true), err) && wait_state(l, "READY", 4000), "open: " + err);
    require(l.status().estop_caps, "build 47 caps (estop_pause=1)");
    home6(l);
    require(l.estopSet("ramp", 5000, -1, err) && wait_home(l, 3000) && l.status().home_op == "ok", "ramp for this test: " + err);
    gp::GameProfile p = gp::defaults_ac(); if (tick) { p.cue_mode = gp::CUE_FIXED_TICK; p.tick_hz = 500; }
    l.setProfile(arm_of(p)); l.setGate(true);
    Feeder f(l);
    require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams: " + l.status().state + " " + l.status().why + " err=" + err);
    sleep_ms(2000);
    for (int hold : {5000, 300}) {
        const long long tx0 = tx_count(l);
        r14_sim_estop(true);
        require(wait_label(l, "Paused (E-stop button)", 1500), "no pause shown: " + l.status().estop_state);
        for (int t = 0; t < hold; t += 100) { sleep_ms(100); require(wait_label(l, "Paused (E-stop button)", 200), "the pause did not hold"); }
        require(tx_count(l) > tx0, "the app stopped sending frames in the pause");
        r14_sim_estop(false);
        require(wait_label(l, "", 4000), "no resume shown after the reset: " + l.status().estop_state);
        sleep_ms(1000);
        const R14LinkStatus s = l.status();
        require(s.state == "STREAMING" && s.profile_state == "VERIFIED" && s.estop_resume_events >= 1, "after the resume: " + s.state + " " + s.profile_state);
        std::printf("  pause %d ms (%s): paused, resumed by the board, streaming on (pauses %llu resumes %llu)\n", hold, tick ? "tick" : "frame",
                    (unsigned long long)s.estop_pause_events, (unsigned long long)s.estop_resume_events);
    }
    // A stop asked in the pause waits for the reset (the app's own stop wait does not run while paused).
    r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "second pause");
    l.stop();
    for (int t = 0; t < 30000; t += 100) { sleep_ms(100); const R14LinkStatus s = l.status(); require(s.state == "STOPPING", "the stop in the pause: " + s.state + " " + s.why); if (t > 25000) break; }
    r14_sim_estop(false);
    require(wait_state(l, "ENDED", 40000), "ended after the reset: " + l.status().state + " " + l.status().why);
    l.close();
    std::printf("pause_%s: no fault, no stop sent, streaming kept; a stop in a 26 s pause waited for the reset (ENDED)\n", tick ? "tick" : "frame");
}
static void settings() {
    std::string err; hall_setup();
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg47("r14-b47-settings.log", true), err) && wait_state(l, "READY", 4000), "open: " + err);
    home6(l);
    require(!l.estopSet("sometimes", -1, -1, err), "a bad mode taken"); require(!l.estopSet("", 5001, -1, err), "unc 5001 taken"); require(!l.estopSet("", -1, 1001, err), "npause 1001 taken");
    require(l.estopSet("wait", 700, 0, err) && wait_home(l, 3000) && l.status().home_op == "ok", "pause set: " + err + " " + l.status().home_op_msg);
    {const R14LinkStatus s = l.status(); require(s.estop_mode == "wait" && s.estop_unc_md == 700 && s.estop_npause == 0, "read back: " + s.estop_line);}
    require(l.estopSet("rehome", -1, -1, err) && wait_home(l, 3000) && l.status().home_op == "ok", "rehome");
    {   // build 47b, the default mode: the reset re-references (shown as Re-referencing, not a fault), then the board ramps in
        gp::GameProfile p0 = gp::defaults_ac(); l.setProfile(arm_of(p0)); l.setGate(true);
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams (rehome)");
        sleep_ms(1500); r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "pause (rehome)");
        sleep_ms(300); r14_sim_estop(false);
        require(wait_label(l, "Re-referencing", 5000), "rehome: no Re-referencing shown: " + l.status().estop_state);
        require(wait_label(l, "", 12000), "rehome: no resume after the re-reference: " + l.status().estop_state);
        l.stop(); require(wait_state(l, "ENDED", 40000), "ended (rehome)");
    }
    require(l.estopSet("wait", -1, -1, err) && wait_home(l, 3000) && l.status().home_op == "ok", "wait again");
    gp::GameProfile p = gp::defaults_ac(); l.setProfile(arm_of(p)); l.setGate(true);
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams");
        sleep_ms(1500);
        require(!l.estopResume(err), "resume taken with nothing paused");
        r14_sim_estop(true); require(wait_label(l, "Paused (E-stop button)", 1500), "pause (wait)");
        sleep_ms(500); r14_sim_estop(false);
        require(wait_label(l, "Paused (E-stop button): waiting for Resume", 4000), "wait mode not shown: " + l.status().estop_state);
        sleep_ms(2000); require(l.status().estop_state == "WAIT", "resumed by itself in mode wait");
        require(l.estopResume(err), "resume: " + err);
        require(wait_label(l, "", 3000), "resume after r14_pause_resume: " + l.status().estop_state);
        sleep_ms(500);
        l.stop(); require(wait_state(l, "ENDED", 40000), "ended");
    }
    require(l.estopSet("stop", -1, -1, err) && wait_home(l, 3000) && l.status().home_op == "ok", "mode stop");
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams (stop mode)");
        sleep_ms(1500); r14_sim_estop(true);
        require(wait_state(l, "FAULT", 3000), "mode stop: the E-stop did not end the run: " + l.status().state);
        r14_sim_estop(false);
    }
    l.close();
    std::printf("settings: mode / unc_md / npause set and read back; wait needs r14_pause_resume; stop = build 46 (FAULT)\n");
}
static void old_board() {
    std::string err; hall_setup();
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg47("r14-b47-old.log", false), err) && wait_state(l, "READY", 4000), "open: " + err);
    require(!l.status().estop_caps, "a build-46 board said estop_pause=1");
    require(!l.estopSet("wait", -1, -1, err), "pause settings taken by a build-46 board");
    home6(l);
    gp::GameProfile p = gp::defaults_ac(); l.setProfile(arm_of(p)); l.setGate(true);
    Feeder f(l);
    require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams (old)");
    sleep_ms(1500); r14_sim_estop(true);
    require(wait_state(l, "FAULT", 3000), "old board: the E-stop is a FAULT as before: " + l.status().state);
    r14_sim_estop(false); l.close();
    std::printf("old board: unchanged (E-stop = FAULT, no pause settings)\n");
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        pause(false);
        pause(true);
        settings();
        old_board();
    } catch (const std::exception& e) {
        std::printf("FAILED: %s (after %ld checks)\n", e.what(), checks);
        return 1;
    }
    std::printf("PASS r14_b47_unit (%ld checks)\n", checks);
    return 0;
}
