// Build 46, the app side, simulated boards only (docs/R14_FIRMWARE_BEHAVIOUR.md):
//   silence   (A) a build-46 board (homing=42 drop=1 profile=1 run_cap=0 fixtick=1 silence=1 ...): the plugin stops
//             in a run: the board HOLDs, WALKS HOME at home_after_ms, WAITS at home; the app shows the phase, never stops the run,
//             never faults (no app timer fires), the binding stays; data back: the board ramps in, the app streams on.
//             COM:HOMEAFTER 0 = never (hold forever). Both cue modes (per frame COM:RAW, fixed tick COM:RAWT).
//   autohome  (B) the board's auto-home settings through the API (COM:AUTOHOME ... / COM:AUTOHOME?), refused on a
//             board without autohome=1
//   timers    (C) the app's stop waits are above the board's own budgets (COM:SILENCE? park_budget_ms / home_budget_ms; unknown:
//             the documented maxima); a LIVE6 walk home of 20 s (build 45 faulted HOME_NOT_SEEN at 15 s) ends ENDED
//   playout   (D) a fixed-tick profile with "play out every sub-sample": digest m=2, COM:CUEMODE PLAY 500 sent, VERIFIED and
//             streams on a playout=1 board; a board without playout=1 refuses the arm (ARM_REFUSED_PROFILE_NEEDS_PLAYOUT)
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
static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
// A build-46 board: homing=42 drop=1 + profile=1 + run_cap=0 + fixtick=1 (+ silence=1 autohome=1 playout=1 with b46).
static R14LinkConfig cfg46(const std::string& log, bool b46) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {37}; c.sim_build = 37;
    c.sim_homing = "42"; c.sim_profile = true; c.sim_run_cap0 = true; c.sim_fixtick = true; c.sim_b46 = b46; c.live.max_s = 3;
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
    sleep_ms(2000);   // known since APP39: an arm within ~1.5 s of a homing is refused (stale axis poll)
}
static void hall_setup() {
    r14_sim_hall_reset();
    for (int a = 0; a < 6; ++a) { R14SimHall h; h.center_deg = kEdges[a] + 5; h.width_deg = 10; h.start_deg = 0; r14_sim_hall_set(a, h); }
}
static std::string phase_of(R14Link& l) { return l.status().silence_phase; }
// Wait (polling the app's status, which reads COM:SILENCE? once a second in a run) for a silence phase; the app must stay in the
// run (STREAMING / HOLDING) the whole time.
static bool wait_phase(R14Link& l, const char* ph, int ms) {
    for (int i = 0; i < ms; i += 50) {
        const R14LinkStatus s = l.status();
        require(s.state == "STREAMING" || s.state == "HOLDING", "the app left the run in a silence: " + s.state + " " + s.why);
        if (s.silence_phase == ph) return true;
        sleep_ms(50);
    }
    return false;
}

// ── A: walk home on silence ──
static void silence(bool tick) {
    const std::string log = std::string("r14-b46-silence") + (tick ? "-tick" : "") + ".log";
    std::string err; hall_setup();
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg46(log, true), err) && wait_state(l, "READY", 4000), "open: " + err);
    {const R14LinkStatus s = l.status(); require(s.silence_caps && s.autohome_caps && s.playout_caps && s.no_lease && s.no_run_cap, "build 46 caps");}
    home6(l);
    require(l.homeAfterSet(3000, err) && wait_home(l, 3000) && l.status().home_op == "ok", "COM:HOMEAFTER 3000: err=" + err + " op=" + l.status().home_op + " msg=" + l.status().home_op_msg + " what=" + l.status().home_op_what);
    require(l.status().home_after_ms == 3000, "home_after_ms read back: " + std::to_string(l.status().home_after_ms));
    gp::GameProfile p = gp::defaults_ac(); if (tick) { p.cue_mode = gp::CUE_FIXED_TICK; p.tick_hz = 500; }
    l.setProfile(arm_of(p)); l.setGate(true);
    {
        Feeder* f = new Feeder(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams: " + l.status().state + " " + l.status().why + " " + l.status().profile_why + " err=" + err);
        sleep_ms(4000);
        delete f;   // the plugin stops (a paused game, a dead engine: the board sees no frames)
        require(wait_phase(l, "HOLD", 2500), "HOLD not shown: " + phase_of(l));
        require(wait_phase(l, "WALKING_HOME", 4500), "WALKING_HOME not shown: " + phase_of(l));
        require(wait_phase(l, "WAITING_HOME", 8000), "WAITING_HOME not shown: " + phase_of(l));
        for (int s = 0; s < 10; ++s) { sleep_ms(1000); require(wait_phase(l, "WAITING_HOME", 1500), "waiting at home " + std::to_string(s)); }
        require(l.status().profile_state == "VERIFIED", "the binding in the wait: " + l.status().profile_state);
        // data back at home
        f = new Feeder(l);
        require(wait_phase(l, "NONE", 4000), "phase after the data came back: " + phase_of(l));
        sleep_ms(2000); require(l.status().state == "STREAMING", "streaming after the walk: " + l.status().state);
        // data back during the walk
        delete f; require(wait_phase(l, "WALKING_HOME", 6000), "second walk");
        f = new Feeder(l); require(wait_phase(l, "NONE", 5000), "back during the walk: " + phase_of(l));
        sleep_ms(1500); delete f;
        l.stop(); require(wait_state(l, "ENDED", 40000), "ended by stop: " + l.status().why);
    }
    {const R14LinkStatus s = l.status(); require(s.silence_phase_changes >= 5 && s.silence_walks >= 2, "phase changes " + std::to_string(s.silence_phase_changes) + " walks " + std::to_string(s.silence_walks));}
    // COM:HOMEAFTER 0 = never: 8 s of silence stay HOLD
    require(l.homeAfterSet(0, err) && wait_home(l, 3000) && l.status().home_op == "ok", "COM:HOMEAFTER 0");
    {
        sleep_ms(2000);
        Feeder* f = new Feeder(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams 2: " + l.status().why + " err=" + err);
        sleep_ms(4000); delete f;
        require(wait_phase(l, "HOLD", 2500), "HOLD (never)");
        for (int s = 0; s < 8; ++s) { sleep_ms(1000); require(wait_phase(l, "HOLD", 1500), "HOMEAFTER 0: left HOLD at " + std::to_string(s)); }
        l.stop(); require(wait_state(l, "ENDED", 40000), "ended 2: " + l.status().why);
    }
    l.close();
    const std::vector<std::string> all = tx(log, nullptr);
    int stops = 0; for (const std::string& c : all) if (c == "COM:STOP") ++stops;
    require(stops == 0, "the app sent COM:STOP on a silence");
    std::printf("silence (%s): HOLD -> WALKING_HOME -> WAITING_HOME shown, the run kept (no app timer, no COM:STOP), back at home and during the walk, 0 = never\n", tick ? "fixed tick" : "per frame");
}

// ── B: the auto-home settings through the API ──
static void autohome() {
    std::string err; hall_setup();
    {
        R14Link l; require(l.open(cfg46("r14-b46-autohome.log", true), err) && wait_state(l, "READY", 4000), "open: " + err);
        sleep_ms(500);
        require(l.status().autohome_line.find("on_power=0 at_boot=0 rig_load=unset") != std::string::npos, "blank: " + l.status().autohome_line);
        require(l.autohomeSet({"POWER 1", "LOAD loaded", "PARAMS 6000 500 110000 1 120 FAR"}, err) && wait_home(l, 3000) && l.status().home_op == "ok", "set: " + err + " " + l.status().home_op_msg);
        const std::string a = l.status().autohome_line;
        require(a.find("on_power=1") != std::string::npos && a.find("rig_load=loaded") != std::string::npos && a.find("speed_mdps=6000") != std::string::npos && a.find("far=1") != std::string::npos, "read back: " + a);
        require(!l.autohomeSet({"POWER 2"}, err) || (wait_home(l, 3000) && l.status().home_op != "ok"), "a malformed line taken");
        l.close();
    }
    {
        R14Link l; require(l.open(cfg46("r14-b46-autohome-old.log", false), err) && wait_state(l, "READY", 4000), "open old: " + err);
        require(!l.autohomeSet({"POWER 1"}, err) && err.find("autohome=1") != std::string::npos, "refused on a build-45 board: " + err);
        require(!l.homeAfterSet(3000, err) && err.find("silence=1") != std::string::npos, "COM:HOMEAFTER refused on a build-45 board: " + err);
        l.close();
    }
    std::printf("autohome: settings set and read back through COM:AUTOHOME; a build-45 board: refused by the app\n");
}

// ── C: the app's stop waits above the board's ──
static void timers() {
    std::string err; hall_setup();
    R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
    require(l.open(cfg46("r14-b46-timers.log", true), err) && wait_state(l, "READY", 4000), "open: " + err);
    sleep_ms(500);
    {
        const R14LinkStatus s = l.status();
        require(s.board_park_budget_ms > 0 && s.board_home_budget_ms == 27000, "the board's budgets read: park " + std::to_string(s.board_park_budget_ms) + " home " + std::to_string(s.board_home_budget_ms));
        require(s.stop_wait_park_s >= double(s.board_park_budget_ms) / 1000.0 + 10.0 - 1e-9 && s.stop_wait_park_s >= 20.0, "park wait " + std::to_string(s.stop_wait_park_s));
        require(s.stop_wait_live6_s >= 37.0 - 1e-9 && s.stop_wait_m0_s >= 37.0 - 1e-9, "walk-home wait " + std::to_string(s.stop_wait_live6_s));
        std::printf("timers: board park %lld ms -> app %.1f s (was 20); board walk home %lld ms -> app LIVE6 %.1f s (was 15), motor 0 %.1f s (was 30)\n",
                    s.board_park_budget_ms, s.stop_wait_park_s, s.board_home_budget_ms, s.stop_wait_live6_s, s.stop_wait_m0_s);
    }
    home6(l);
    l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    r14_sim_home_walk_ms(20000);   // the board walks home for 20 s (inside its 27 s budget)
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "streams: " + l.status().why + " err=" + err);
        sleep_ms(1500);
        l.stop();
        const double t0 = R14Link::qpcSeconds();
        require(wait_state(l, "ENDED", 45000), "a 20 s walk home: " + l.status().state + " " + l.status().why);
        const double dt = R14Link::qpcSeconds() - t0;
        require(dt > 19.0, "ended before the walk: " + std::to_string(dt));
        std::printf("timers: a 20 s board walk home ended ENDED after %.1f s (build 45: HOME_NOT_SEEN at 15 s)\n", dt);
    }
    r14_sim_home_walk_ms(-1);
    l.close();
    // a board that does not report its budgets: the documented maxima + the margin
    R14Link o; require(o.open(cfg46("r14-b46-timers-old.log", false), err) && wait_state(o, "READY", 4000), "open old");
    {const R14LinkStatus s = o.status(); require(s.stop_wait_park_s >= 42.0 - 1e-9 && s.stop_wait_live6_s >= 37.0 - 1e-9, "unreported: park " + std::to_string(s.stop_wait_park_s) + " home " + std::to_string(s.stop_wait_live6_s));}
    o.close();
}

// ── D: the play-out profile ──
static void playout() {
    std::string err; hall_setup();
    gp::GameProfile p = gp::defaults_ac(); p.cue_mode = gp::CUE_FIXED_TICK; p.tick_hz = 500; p.playout = true;
    {
        r14::profile::Canon c = gp::canon(p); require(c.mode[0] == 2 && c.mode[1] == 500, "canon m=2,500");
        require(gp::canon_text(p).find(" m=2,500") != std::string::npos && gp::mode_line(p) == "COM:CUEMODE PLAY 500", "text / mode line");
        gp::GameProfile q = p; q.playout = false; require(gp::digest(q) != gp::digest(p), "PLAY and TICK digests differ");
        gp::GameProfile f = gp::defaults_ac(); f.playout = true; std::string d; require(gp::refusal(f, &d) != nullptr, "play-out on a per-frame profile refused");
        std::printf("playout: digest %08x (TICK 500 %08x)\n", gp::digest(p), gp::digest(q));
    }
    {
        R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
        require(l.open(cfg46("r14-b46-playout.log", true), err) && wait_state(l, "READY", 4000), "open: " + err);
        home6(l);
        l.setProfile(arm_of(p)); l.setGate(true);
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 6000), "PLAY streams: " + l.status().why + " " + l.status().profile_why + " err=" + err);
        require(l.status().profile_state == "VERIFIED", "verified: " + l.status().profile_state);
        sleep_ms(1500); l.stop(); require(wait_state(l, "ENDED", 40000), "ended");
        l.close();
        const std::vector<std::string> m = tx("r14-b46-playout.log", "COM:CUEMODE ");
        require(!m.empty() && m.back() == "COM:CUEMODE PLAY 500", "COM:CUEMODE PLAY 500 sent: " + (m.empty() ? std::string("-") : m.back()));
    }
    {
        R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000);
        require(l.open(cfg46("r14-b46-playout-old.log", false), err) && wait_state(l, "READY", 4000), "open old: " + err);
        home6(l);
        l.setProfile(arm_of(p)); l.setGate(true);
        Feeder f(l);
        const bool took = l.arm(err);
        for (int i = 0; i < 2000 && l.status().state != "FAULT" && l.status().state != "STREAMING"; i += 5) sleep_ms(5);
        require(!took || l.status().why == "ARM_REFUSED_PROFILE_NEEDS_PLAYOUT", "a build-45 board with a PLAY profile: " + l.status().state + " " + l.status().why + " err=" + err);
        require(l.status().state != "STREAMING", "streamed without playout=1");
        l.close();
    }
    std::printf("playout: PLAY profile verified and streamed on a playout=1 board (COM:CUEMODE PLAY 500); refused on a build-45 board\n");
}

int main(int argc, char** argv) {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    const std::string only = argc > 1 ? argv[1] : "";
    try {
        if (only.empty() || only == "silence") { silence(false); silence(true); std::printf("silence ok (%ld)\n", checks); std::fflush(stdout); }
        if (only.empty() || only == "autohome") { autohome(); std::printf("autohome ok (%ld)\n", checks); std::fflush(stdout); }
        if (only.empty() || only == "timers") { timers(); std::printf("timers ok (%ld)\n", checks); std::fflush(stdout); }
        if (only.empty() || only == "playout") { playout(); std::printf("playout ok (%ld)\n", checks); std::fflush(stdout); }
    } catch (const std::exception& e) {
        std::printf("FAIL: %s\n", e.what()); return 1;
    }
    std::printf("r14 b46: %ld checks passed\n", checks);
    return 0;
}
