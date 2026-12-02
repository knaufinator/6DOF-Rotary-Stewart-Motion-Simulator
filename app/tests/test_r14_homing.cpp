// APP37: unit tests of the app side of build 37's homing seek (COM:SEEK / COM:SEEK? / SEEK:END), the per-axis home calibration
// (COM:HOMECAL) and the Hall read (R14:STATUS hall_nc): r14_homing.h, R14Link, the simulated build-37 board. No serial port is
// opened: the link runs against its simulated board ("capture:<file>"), which runs the firmware's own seek (r14home::Seeker),
// request parser (parse_tail), refusals (make_params), calibration parser / rules / store (parse_cal, apply_cal, load, save) from
// r14fw/R14Homing.h (byte copy of t37), with a Hall model per arm (R14SimHall) and each arm following the seek's target at 1 ms.
// SIMULATION / READ-FROM-CODE.
//   wire     every COM:SEEK / COM:HOMECAL line the app makes is one the firmware parser takes, and back (bounds, every field);
//            malformed and non-canonical lines refused; the homing guard takes exactly those lines; the stream guards are unchanged
//            (no COM:REF / COM:SEEK / COM:HOMECAL / R14:STATUS); the reply parsers on lines in the firmware's / protocol's format;
//            the app's refusal is the firmware's make_params; units
//   board    the simulated board straight (no link): FAR_REQUIRED, NO_CALIBRATION, STATE refusals with SEEK:REFUSED + REJECT kind 29;
//            a bad line COM:ERR; COM:DISARM
//   seek     against the link: NO_MAX_STEPS refused (nothing moved); edge found inside max steps (counts vs the magnet, spread);
//            reps 3 at gear 1 with jitter and hysteresis; NO_EDGE and MAX_STEPS stop in place at the bound and fault (no return);
//            START_OPEN (in the magnet, stuck open): no motion; DOWN from above home; up from above ends MAX_STEPS without
//            reversing; FAR refused without the flag (nothing sent) and run with it; mode 1 without a calibration; KEEP <= 200 ms
//   cal      homecal set / read / save / a reboot loads it / load reverts RAM / off / save empty; offset 0 (home at the sensor);
//            OFFSET_RANGE at gear 2 and CAL_GEAR_DIFFERS refused by the board
//   ref      mode 1 ends rebased at home (offset = -edge from a measure from the hand-set home: the next measure finds the same
//            edge); offset 0: home at the sensor (the next measure finds the edge at ~0)
//   faults   field off mid-seek (FAULT FIELD_LOST, the reference dropped; then a seek with the field off is refused by the app);
//            heartbeat lost mid-seek (HOST_HEARTBEAT_LOST); STOP mid-seek (FAULT STOP; the link stays usable)
//   b36      nothing is sent on a build-36 board or a build the open did not expect: every homing call refused
//   six_wire APP39 (build 39 homing=39): every COM:SEEK6 line the app makes is one parse_tail6 takes and back; non-canonical refused;
//            the SEEK6 reply parsers; make_params6 refusals naming the axis
//   six      APP39 home all six at once on the simulated board 39 (its six Seekers mirror t39 seek6_tick): refusals with nothing
//            moved; homing=37b / 37 boards refused with nothing sent; six edges 53..88 deg all homed, rebased 0x3f, all moving at
//            once; START_OPEN on one axis (no motion, open=bit); MAX_STEPS on one axis stops all; E-stop / field / alarm /
//            heartbeat / COM:STOP / timeout stop all (no motion after); the heartbeat thread keeps KEEP < 150 ms apart while every
//            poll reply stalls the link thread 400 ms holding the status lock
//   six40    APP40 (homing=40): home all with the heartbeat thread held 2 s; stop / E-stop / field / alarm; link lost
//   six41    APP41 (homing=41 keep_ms=0, no lease anywhere): home all with the heartbeat thread held 2 s and no COM:KEEP at all; a seek
//            ended at once by stop / E-stop / field / alarm; a game stream with a 2 s data hole: no KEEP, no stop, the board holds
//            (eng 5) and ramps in within the Ease bounds; the same hole on homing=40 still ends PLUGIN_SILENT; a game stream ended at once
//            by r14_stop / r14_estop / the E-stop chain / a drive alarm / a field loss
#include "r14_link.h"
#include "r14_pcb.h"   // APP39 PCB status
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#endif

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static bool wait_home(R14Link& l, int ms) {
    for (int i = 0; i < ms; i += 5) { const std::string o = l.status().home_op; if (o == "ok" || o == "failed" || o == "refused") return true; sleep_ms(5); }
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
static R14LinkConfig cfg37(const std::string& log, int build = 37) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {build}; c.sim_build = build;
    c.live.max_s = 60; return c;
}
static void open37(R14Link& l, const std::string& log, int build = 37) {
    std::string err;
    require(l.open(cfg37(log, build), err), "open: " + err);
    require(wait_state(l, "READY", 4000), "READY: " + l.status().state + " " + l.status().why);
}
// Gear 1 on the simulated board (stored, then confirmed for this boot), read back.
static void gear1(R14Link& l) {
    std::string err;
    require(l.setGear(1, false, err), "gear 1: " + err); sleep_ms(120);
    require(l.setGear(1, true, err), "gear confirm 1: " + err);
    for (int i = 0; i < 400; ++i) { const R14LinkStatus s = l.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known && s.ppd_milli == 1388889) return; sleep_ms(5); }
    require(false, "gear 1 read back");
}
static R14SimHall magnet(double center, double width, double start = 0, double hyst = 0, int jitter = 0, int fault = 0) {
    R14SimHall h; h.center_deg = center; h.width_deg = width; h.start_deg = start; h.hyst_deg = hyst; h.jitter_counts = jitter; h.fault = fault; return h;
}
static r14wire::SeekReq req(int axis, int mode, double travel, int reps = 1, bool far_ = false, int dir = 1, double speed = 20, double approach = 2) {
    return r14wire::seek_req_deg(axis, dir, mode, speed, approach, travel, reps, 60, far_);
}
static R14LinkStatus do_seek(R14Link& l, const r14wire::SeekReq& q, int ms = 40000) {
    std::string err;
    require(l.seek(q, err), "seek call: " + err);
    require(wait_home(l, ms), "the seek ends: " + l.status().home_op + " " + l.status().home_step + " " + l.status().home_op_msg);
    sleep_ms(30);
    return l.status();
}
static R14LinkStatus do_cal(R14Link& l, bool ok, const std::string& what) {
    require(ok, what + " call");
    require(wait_home(l, 3000), what + " ends");
    return l.status();
}
static bool tx_none(const std::string& log, const char* containing) { return tx_lines(log, containing).empty(); }

// Max steps of one axis (degrees at the board's gear), stored on the board (RAM).
static void set_max(R14Link& l, int axis, double deg) {
    std::string err;
    const int g = r14wire::gear_of_ppd(l.status().ppd_milli);
    require(g == 1 || g == 2, "gear known");
    const int32_t n = int32_t(r14wire::deg_counts(deg, g));
    require(l.homecalMax(axis, n, err), "homecal max: " + err);
    require(wait_home(l, 3000), "max ends");
    const R14LinkStatus st = l.status();
    require(st.home_op == "ok" && st.homecal.ok && ((st.homecal.max_set >> axis) & 1) && st.homecal.max[axis] == n, "max stored: " + st.homecal_board + " " + st.home_op_msg);
}

// ── wire ─────────────────────────────────────────────────────────────
static void wire() {
    using namespace r14wire;
    require(kSeekKind == 31 && kHomecalKind == 32 && kSeekPhase == 12, "kinds 31 / 32, phase 12");
    // Every field around its bounds: the app makes a line iff the firmware's parse_tail takes the tail, and it parses back equal.
    const int64_t speeds[] = {99, 100, 101, 1999, 2000, 2001, 19999, 20000, 20001};
    const int64_t approaches[] = {49, 50, 51, 1999, 2000, 2001};
    const int64_t travels[] = {999, 1000, 1001, 60000, 60001, 269999, 270000, 270001};
    const int repss[] = {0, 1, 3, 5, 6}, timeouts[] = {4, 5, 120, 900, 901}, axes[] = {-1, 0, 3, 5, 6}, dirs[] = {-2, -1, 0, 1, 2}, modes[] = {-1, 0, 1, 2};
    long made = 0, refused = 0;
    for (int ax : axes) for (int d : dirs) for (int m : modes) for (int64_t sp : speeds) for (int64_t ap : approaches) for (int64_t tr : travels)
        for (int rp : repss) for (int to : timeouts) for (int fl = 0; fl < 4; ++fl) {
            SeekReq r; r.axis = ax; r.dir = d; r.mode = m; r.speed = int32_t(sp); r.approach = int32_t(ap); r.travel = int32_t(tr); r.reps = rp; r.timeout_s = to;
            req_set_far(r, (fl & 1) != 0); r.down = (fl & 2) != 0;
            const std::string l = seek_line(11, 3, r);
            const std::string tail = seek_tail(r);
            SeekReq b; const bool fw = (d == 1 || d == -1) && r14home::parse_tail(tail.c_str(), b);
            require(l.empty() != fw, "seek line iff the firmware parses: " + tail);
            if (!fw) { ++refused; continue; }
            ++made;
            require(b.axis == r.axis && b.dir == r.dir && b.mode == r.mode && b.speed == r.speed && b.approach == r.approach && b.travel == r.travel &&
                    b.reps == r.reps && b.timeout_s == r.timeout_s && req_far(b) == req_far(r) && b.down == r.down, "parses back equal: " + l);
            require(seek_line_ok(l) && homing_line_ok(l), "the homing guard takes " + l);
            require(!verb_allowed(l) && !verb_allowed_live6(l) && !verb_allowed(l, true), "the stream guards never take " + l);
        }
    require(made > 1000 && refused > 1000, "both sides covered");
    // Malformed / non-canonical lines.
    const char* bad[] = {"COM:SEEK 11 3 0 1 0 10000 1000 40000 1 60", "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60  ", "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60 far",
                         "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60 FAR FAR", "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60 DOWN FAR", "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60 down",
                         "COM:SEEK 0 3 0 +1 0 10000 1000 40000 1 60", "COM:SEEK 11 0 0 +1 0 10000 1000 40000 1",
                         "COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60 1", "COM:SEEK 11 3 0 +1 0 1000 2000 40000 1 60", "COM:SEEK  11 3 0 +1 0 10000 1000 40000 1 60",
                         "COM:SEEK 11 3 00 +1 0 10000 1000 40000 1 60", "COM:SEEK 11 3 0 +1 0 1e4 1000 40000 1 60", "COM:SEEK? ", "COM:HOMECAL 0 100 1 3",
                         "COM:HOMECAL 0 100 +1 9", "COM:HOMECAL 6 OFF", "COM:HOMECAL 0 off", "COM:HOMECAL save", "COM:HOMECAL 0 375001 +1 3", "COM:HOMECAL 0  100 +1 3",
                         "COM:HOMECAL 0 MAX -1", "COM:HOMECAL 0 MAX 375001", "COM:HOMECAL 0 MAX", "COM:HOMECAL 0 max 100", "COM:HOMECAL 0 MAX 0100",
                         "COM:REF 11 64", "COM:REF 11 063", "COM:REF 11 0", "COM:REF 0 1", "COM:REF 11 1 ", "COM:DISARM 11", "COM:DISARM 11 0", "R14:FIELD=1", "R14:STATUS ",
                         "COM:ARM 11 2", "COM:KEEP 11", "COM:MOVE 11 1 100", "COM:SEEK"};
    for (const char* b : bad) require(!homing_line_ok(b), std::string("refused: ") + b);
    const char* good[] = {"COM:SEEK 11 3 0 +1 0 10000 1000 40000 1 60", "COM:SEEK 11 3 5 -1 1 20000 2000 270000 5 900 FAR", "COM:SEEK 11 3 5 -1 0 20000 2000 270000 5 900 FAR DOWN",
                          "COM:SEEK 11 3 5 +1 0 20000 2000 45000 1 60 DOWN", "COM:SEEK?", "COM:HOMECAL?",
                          "COM:HOMECAL SAVE", "COM:HOMECAL LOAD", "COM:HOMECAL 0 OFF", "COM:HOMECAL 5 -375000 -1 6", "COM:HOMECAL 2 0 +1 12", "COM:HOMECAL 2 0 +1 0",
                          "COM:HOMECAL 4 MAX 0", "COM:HOMECAL 4 MAX 375000", "COM:REF 11 1",
                          "COM:REF 11 32", "COM:REF 11 63", "COM:REF 11 3", "COM:DISARM 11 4", "R14:STATUS", "COM:ARM 11", "COM:KEEP 11 4", "COM:STATUS", "COM:GEAR?", "COM:LIMIT?", "COM:STOP"};
    for (const char* g : good) require(homing_line_ok(g), std::string("taken: ") + g);
    // The stream guards stay as they were: no COM:REF, COM:SEEK, COM:HOMECAL, COM:DISARM, R14:STATUS.
    const char* never[] = {"COM:REF 11 1", "COM:REF 11 63", "COM:SEEK?", "COM:HOMECAL?", "COM:HOMECAL SAVE", "COM:HOMECAL 0 MAX 100", "COM:DISARM 11 4", "R14:STATUS"};
    for (const char* n : never) require(!verb_allowed(n) && !verb_allowed(n, true) && !verb_allowed_live6(n), std::string("stream guards refuse ") + n);
    // HOMECAL set lines: every offset around the bounds, dir, clock (0 = at the sensor); iff parse_cal takes it, and back.
    const int32_t offs[] = {-375001, -375000, -187501, -187500, -13889, -1, 0, 1, 27778, 187500, 187501, 375000, 375001};
    const int clocks[] = {-1, 0, 1, 3, 6, 9, 12, 13};
    for (int ax : axes) for (int32_t o : offs) for (int d : dirs) for (int k : clocks) {
        const std::string l = homecal_set_line(ax, o, d, k);
        const bool fw_ok = ax >= 0 && ax <= 5 && (d == 1 || d == -1) && (k == 0 || k == 3 || k == 6 || k == 12) && o >= -375000 && o <= 375000;
        require(l.empty() != fw_ok, "homecal line iff the firmware parses: " + std::to_string(o) + " clock " + std::to_string(k));
        if (l.empty()) continue;
        r14home::CalCmd c; require(r14home::parse_cal(l.c_str() + 12, c) && c.op == 0 && c.axis == ax && c.offset == o && c.dir == d && c.clock == k, "homecal back " + l);
        require(homecal_line_ok(l) && homing_line_ok(l), "guard takes " + l);
    }
    const int32_t maxes[] = {-1, 0, 1, 31250, 187500, 375000, 375001};
    for (int ax : axes) for (int32_t m : maxes) {
        const std::string l = homecal_max_line(ax, m);
        const bool fw_ok = ax >= 0 && ax <= 5 && m >= 0 && m <= 375000;
        require(l.empty() != fw_ok, "max line iff the firmware parses: " + std::to_string(m));
        if (l.empty()) continue;
        r14home::CalCmd c; require(r14home::parse_cal(l.c_str() + 12, c) && c.op == 4 && c.axis == ax && c.max == m && homing_line_ok(l), "max back " + l);
    }
    for (int i = 0; i < 6; ++i) { r14home::CalCmd c; const std::string l = homecal_off_line(i); require(r14home::parse_cal(l.c_str() + 12, c) && c.op == 1 && c.axis == i && homing_line_ok(l), l); }
    { r14home::CalCmd c; require(r14home::parse_cal("SAVE", c) && c.op == 2 && r14home::parse_cal("LOAD", c) && c.op == 3, "save / load"); }
    for (int i = 0; i < 6; ++i) require(ref_line_ok(ref_line(11, i)) && ref_line(11, i) == "COM:REF 11 " + std::to_string(1 << i), "ref line axis " + std::to_string(i));
    // Replies. R14:STATUS in the firmware's own printf format (t37 R14Hardware.cpp:122).
    {
        char b[300];
        snprintf(b, sizeof(b), "R14:iox=%d adc=%d fresh=%d hall_nc=0x%02x alarms=0x%02x field_good_local=%d field_fault=%d pulse_enable=%d torque_q_all=%d vcc5_mv=%u motion_qualified=0",
                 1, 1, 1, 0x3e, 0x00, 1, 0, 0, 0, 5010u);
        const HallStatus h = parse_r14_status(b);
        require(h.ok && h.hall_nc == 0x3e && h.alarms == 0 && h.field_good == 1 && !h.closed(0) && h.closed(1) && h.closed(5), "R14:STATUS parsed (bit 0 open: magnet)");
        snprintf(b, sizeof(b), "R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x04 field_good_local=0 field_fault=0 pulse_enable=0 torque_q_all=0 vcc5_mv=0 motion_qualified=0");
        const HallStatus f = parse_r14_status(b);
        require(f.ok && f.hall_nc == 0 && f.alarms == 4 && f.field_good == 0, "field off parsed");
        require(!parse_r14_status("R14:iox=1 hall_nc=3f").ok && !parse_r14_status("R14:ERR monitor unavailable").ok, "bad R14 lines");
    }
    {
        // In the firmware's own printf formats (t37 R14Commission.cpp COM:SEEK?, SEEK:END, COM:HOMECAL?).
        char b[600];
        snprintf(b, sizeof(b), "SEEK:seq=%lu state=%s result=%s axis=%d dir=%d mode=%d far=%d down=%d reps=%d n=%d coarse=%ld edges=%s edge=%ld spread=%ld"
                 " home=%ld pos=%ld target=%ld peak=%ld hall=0x%02x homed=0x%02x travel=%ld max_steps=%ld bound=%ld speed=%ld approach=%ld reason=%s",
                 3UL, "APPROACH", "RUNNING", 2, -1, 1, 1, 1, 3, 2, -41000L, "-41010,-41012", 0L, 0L, 0L, -40000L, -40001L, 45000L, 0x3bu, 0x01u, 125000L, 90000L, 90000L, 13888L, 1388L, "SEEKING");
        const SeekStatus s = parse_seek_status(b);
        require(s.ok && s.seq == 3 && s.stage == r14home::APPROACH && s.running() && s.axis == 2 && s.dir == -1 && s.mode == 1 && s.far_flag == 1 && s.down == 1 && s.reps == 3 &&
                s.n == 2 && s.edges.size() == 2 && s.edges[1] == -41012 && s.pos == -40000 && s.hall == 0x3b && s.homed == 1 && s.travel == 125000 && s.max_steps == 90000 &&
                s.bound == 90000 && s.reason == "SEEKING", std::string("SEEK: parsed: ") + b);
        const SeekStatus z = parse_seek_status("SEEK:seq=0 state=IDLE result=NONE axis=-1 dir=0 mode=0 far=0 down=0 reps=0 n=0 coarse=0 edges=- edge=0 spread=0 home=0 pos=0 target=0 peak=0 hall=0x3f homed=0x00 travel=0 max_steps=0 bound=0 speed=0 approach=0 reason=NONE");
        require(z.ok && z.edges.empty() && !z.running(), "SEEK: idle parsed");
        require(parse_seek_status("SEEK:seq=1 state=DFAST result=RUNNING").ok && parse_seek_status("SEEK:seq=1 state=STOPF result=MAX_STEPS").ok, "new stage / result names");
        require(!parse_seek_status("SEEK:seq=1 state=CLEAR result=OK").ok && !parse_seek_status("SEEK:seq=1 state=DONE result=STUCK_OPEN").ok, "old names refused");
        snprintf(b, sizeof(b), "SEEK:END seq=%lu result=%s axis=%d edge=%ld spread=%ld edges=%s home=%ld rebased=%d peak=%ld reason=%s", 3UL, "OK", 2, -41011L, 2L, "-41010,-41012,-41011", 0L, 1, 45000L,
                 "SEEK_SENSOR_REFERENCE_SET");
        const SeekEnd e = parse_seek_end(b);
        require(e.good() && !e.faulted() && e.axis == 2 && e.edge == -41011 && e.spread == 2 && e.edges.size() == 3 && e.rebased == 1 && e.peak == 45000, "SEEK:END parsed");
        const SeekEnd f = parse_seek_end("SEEK:END seq=4 result=MAX_STEPS axis=0 edge=0 spread=0 edges=- home=0 rebased=0 peak=20833 reason=SEEK_MAX_STEPS");
        require(f.ok && f.faulted() && f.res == r14home::R_MAX_STEPS && f.reason == "SEEK_MAX_STEPS" && f.peak == 20833, "SEEK:END max steps parsed");
        const SeekEnd o = parse_seek_end("SEEK:END seq=5 result=START_OPEN axis=0 edge=0 spread=0 edges=- home=0 rebased=0 peak=0 reason=SEEK_START_OPEN_NO_MOTION");
        require(o.ok && !o.faulted() && !o.good() && o.res == r14home::R_START_OPEN, "START_OPEN does not fault");
        require(parse_seek_refused("SEEK:REFUSED reason=NO_MAX_STEPS") == "NO_MAX_STEPS" && parse_seek_refused("SEEK:END seq=1").empty(), "SEEK:REFUSED parsed");
        snprintf(b, sizeof(b), "HOMECAL:stored=%s saved_equal=%d gear=%ld set=0x%02x max_set=0x%02x off=%s dir=%s clk=%s max=%s", "ok", 1, 1L, 0x05u, 0x07u, "-27778,0,0,0,0,0",
                 "1,0,-1,0,0,0", "3,0,0,0,0,0", "62500,62500,90000,0,0,0");
        const HomeCalReply c = parse_homecal(b);
        require(c.ok && c.stored == r14home::OK && c.saved_equal == 1 && c.gear == 1 && c.set == 5 && c.max_set == 7 && c.off[0] == -27778 && c.dir[2] == -1 && c.clk[2] == 0 &&
                c.max[2] == 90000, std::string("HOMECAL: parsed: ") + b);
        const HomeCal k = c.cal();
        require(k.valid() && k.mask() == 5 && k.max_mask() == 7 && k.ax[0].offset == -27778 && k.ax[2].dir == -1 && !k.ax[1].set && k.max_steps[1] == 62500, "HOMECAL: as the firmware's Cal");
        require(!parse_homecal("HOMECAL:stored=ok saved_equal=1 gear=1 set=0x01 max_set=0x00 off=0,0,0,0,0,0 dir=0,0,0,0,0,0 clk=3,0,0,0,0,0 max=0,0,0,0,0,0").ok, "a set axis needs dir +-1");
        require(!parse_homecal("HOMECAL:stored=ok saved_equal=1 gear=1 set=0x00 max_set=0x01 off=0,0,0,0,0,0 dir=0,0,0,0,0,0 clk=0,0,0,0,0,0 max=0,0,0,0,0,0").ok, "max_set agrees with max");
        const HomeCalOp op = parse_homecal_op("HOMECAL:op=max ok=0 why=MAX_RANGE");
        require(op.ok && op.op == "max" && op.taken == 0 && op.why == "MAX_RANGE", "HOMECAL:op max parsed");
    }
    // The app's refusal is the firmware's make_params: FAR exactly past the LIMIT at the gear; max steps; calibration rules.
    {
        HomeCal none;
        const int32_t lim1 = limit_counts(60000, 1), lim2 = limit_counts(60000, 2);
        SeekReq r = seek_req_deg(0, 1, 0, 10, 1, 60.0, 1, 60, false);
        require(!strcmp(seek_refusal(r, 1, lim1, none), "NO_MAX_STEPS"), "no max steps: refused");
        HomeCal mx1; { r14home::CalCmd m; m.op = 4; m.axis = 0; m.max = 90000; require(r14home::apply_cal(mx1, m, 1) == nullptr, "max at gear 1"); }
        require(seek_refusal(r, 1, lim1, mx1) == nullptr, "60 deg inside the LIMIT with max steps");
        require(!strcmp(seek_refusal(r, 2, lim2, mx1), "CAL_GEAR_MISMATCH"), "max steps at another gear");
        r.travel = 60001; require(seek_refusal(r, 1, lim1, mx1) && !strcmp(seek_refusal(r, 1, lim1, mx1), "FAR_REQUIRED"), "60.001 deg needs FAR at gear 1");
        req_set_far(r, true); require(seek_refusal(r, 1, lim1, mx1) == nullptr, "FAR takes it");
        r14home::Params pp; require(r14home::make_params(r, 1, lim1, mx1, pp) == nullptr && pp.bound == 83334 && pp.max_steps == 90000, "bound = min(travel, max steps)");
        r.travel = 100000; require(r14home::make_params(r, 1, lim1, mx1, pp) == nullptr && pp.bound == 90000, "bound = max steps");
        r.mode = 1; require(!strcmp(seek_refusal(r, 1, lim1, mx1), "NO_CALIBRATION"), "mode 1 needs a calibration");
        HomeCal c = mx1; r14home::CalCmd s; s.op = 0; s.axis = 0; s.offset = -1000; s.dir = 1; s.clock = 3;
        require(r14home::apply_cal(c, s, 1) == nullptr, "cal at gear 1");
        require(seek_refusal(r, 1, lim1, c) == nullptr, "mode 1 with cal and max");
        r.dir = -1; require(!strcmp(seek_refusal(r, 1, lim1, c), "CAL_DIR_MISMATCH"), "cal dir");
        r.dir = 1; r.approach = r.speed + 1; require(!strcmp(seek_refusal(r, 1, lim1, c), "SPEED_RANGE"), "approach over speed");
    }
    require(!strcmp(seek_fault_reason(r14home::R_MAX_STEPS), "SEEK_MAX_STEPS") && !strcmp(seek_fault_reason(r14home::R_NO_EDGE), "SEEK_NO_EDGE"), "fault reasons");
    // Units: the board's own scale.
    require(gear_of_ppd(1388889) == 1 && gear_of_ppd(694444) == 2 && gear_of_ppd(1000000) == 0, "gear of ppd");
    require(std::fabs(counts_deg(1388889, 1388889) - 1000.0) < 1e-9 && std::fabs(counts_deg(13889, 694444) - 20.0) < 0.002, "counts to deg");
    require(deg_counts(60.0, 1) == 83333 && deg_counts(60.0, 2) == 41666 && deg_counts(-3.0, 1) == -4166, "deg to counts (firmware truncation)");
    require(offset_from_edge(27778) == -27778 && offset_from_edge(-5) == 5, "offset = -edge");
}

// ── board: the simulated board straight ───────────────────────────────
struct SimIo {
    std::unique_ptr<R14Port> p; r14wire::Deframer d; std::vector<std::string> got;
    explicit SimIo(int build) : p(r14_open_sim(false, 11, build, false, true)) {}
    void tx(const std::string& c) { std::vector<uint8_t> f; require(r14wire::frame_command(c, f), "frame " + c); p->write(f.data(), f.size()); }
    void pump(int ms) {
        for (int i = 0; i < ms; ++i) { uint8_t b[4096]; for (;;) { const int n = p->read(b, sizeof(b)); if (n <= 0) break; d.feed(b, size_t(n), got); } sleep_ms(1); }
    }
    bool has(const std::string& prefix) const { for (const auto& g : got) if (g.compare(0, prefix.size(), prefix) == 0) return true; return false; }
    std::string last(const std::string& prefix) const { for (auto it = got.rbegin(); it != got.rend(); ++it) if (it->compare(0, prefix.size(), prefix) == 0) return *it; return ""; }
};
static void board() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    SimIo s(37);
    s.tx("COM:SEEK 11 1 0 +1 0 10000 1000 40000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=NO_MAX_STEPS") && s.has("COM:REJECT kind=31 "), "no max steps: NO_MAX_STEPS, REJECT kind 31 (make_params first)");
    s.got.clear();
    s.tx("COM:SEEK 11 1 0 +1 0 10000 1000 40000"); s.pump(5);
    require(s.has("COM:ERR"), "a short line: COM:ERR");
    s.got.clear(); s.tx("COM:HOMECAL 0 MAX 31250"); s.pump(5);
    require(s.has("HOMECAL:op=max ok=1 why=NONE") && s.has("COM:ACCEPT kind=32 "), "max steps between runs");
    s.got.clear(); s.tx("COM:SEEK 11 1 0 +1 0 10000 1000 40000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=STATE"), "max set, not armed: STATE");
    s.got.clear();
    s.tx("COM:REF 11 1"); s.pump(5); require(s.has("COM:ACCEPT kind=1 "), "COM:REF 11 1");
    s.tx("COM:ARM 11"); s.pump(5); require(s.has("COM:ACCEPT kind=2 "), "COM:ARM");
    for (int i = 0; i < 80; ++i) { s.tx("COM:KEEP 11 1"); s.pump(10); }
    s.got.clear(); s.tx("COM:STATUS"); s.pump(5);
    require(r14wire::field_num(s.last("COM:state="), "state") == 4 && r14wire::field_num(s.last("COM:state="), "mask") == 1, "ARMED, mask 1: " + s.last("COM:state="));
    s.got.clear(); s.tx("COM:SEEK 11 1 0 +1 0 10000 1000 90000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=FAR_REQUIRED") && s.has("COM:REJECT kind=31 "), "90 deg without FAR: FAR_REQUIRED (the board's own make_params)");
    s.got.clear(); s.tx("COM:SEEK 11 1 0 +1 1 10000 1000 40000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=NO_CALIBRATION"), "mode 1 without a calibration: NO_CALIBRATION");
    s.got.clear(); s.tx("COM:SEEK 11 1 1 +1 0 10000 1000 40000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=NO_MAX_STEPS"), "axis 1 has no max steps");
    s.got.clear(); s.tx("COM:SEEK 11 9 0 +1 0 10000 1000 40000 1 60"); s.pump(5);
    require(s.has("SEEK:REFUSED reason=STATE"), "another arm id: STATE");
    s.got.clear(); s.tx("COM:SEEK 11 1 0 +1 0 10000 12000 40000 1 60"); s.pump(5);
    require(s.has("COM:ERR"), "approach over 2000: the parser refuses (COM:ERR)");
    s.got.clear(); s.tx("COM:HOMECAL 0 1000 +1 3"); s.pump(5);
    require(s.has("HOMECAL:op=set ok=0 why=STATE") && s.has("COM:REJECT kind=32 "), "homecal set while armed: STATE");
    s.got.clear(); s.tx("COM:HOMECAL 0 MAX 0"); s.pump(5);
    require(s.has("HOMECAL:op=max ok=0 why=STATE"), "homecal max while armed: STATE");
    s.got.clear(); s.tx("COM:HOMECAL SAVE"); s.pump(5);
    require(s.has("HOMECAL:op=save ok=0 why=STATE") && s.has("COM:REJECT kind=32 "), "SAVE armed: STATE");
    s.got.clear(); s.tx("COM:DISARM 11 1"); s.pump(5);
    require(s.has("COM:ACCEPT kind=6 "), "COM:DISARM out of ARMED");
    s.got.clear(); s.tx("COM:STATUS"); s.pump(5);
    require(r14wire::field_num(s.last("COM:state="), "state") == 0 && r14wire::field_num(s.last("COM:state="), "ref") == 1, "disarmed, the reference kept");
    s.got.clear(); s.tx("COM:HOMECAL?"); s.tx("COM:SEEK?"); s.pump(5);
    const r14wire::HomeCalReply hc = r14wire::parse_homecal(s.last("HOMECAL:stored="));
    require(hc.ok && hc.set == 0 && hc.max_set == 1 && hc.max[0] == 31250 && hc.gear == 2, "HOMECAL? max: " + s.last("HOMECAL:stored="));
    require(r14wire::parse_seek_status(s.last("SEEK:seq=")).ok, "SEEK? before any seek: " + s.last("SEEK:seq="));
    s.got.clear(); s.tx("R14:STATUS"); s.pump(5);
    const r14wire::HallStatus h = r14wire::parse_r14_status(s.last("R14:iox="));
    require(h.ok && h.hall_nc == 0x3f && h.field_good == 1, "every arm away from its magnet: hall_nc 0x3f (closed, no magnet)");
    r14_sim_field(false); s.got.clear(); s.tx("R14:STATUS"); s.pump(5);
    require(r14wire::parse_r14_status(s.last("R14:iox=")).hall_nc == 0 && r14wire::parse_r14_status(s.last("R14:iox=")).field_good == 0, "field off: hall 0x00");
    s.got.clear(); s.tx("COM:ARM 11"); s.pump(5); require(s.has("COM:REJECT kind=2 "), "field off: no arm");
    r14_sim_field(true);
    SimIo old(36);
    old.tx("COM:SEEK?"); old.tx("COM:HOMECAL?"); old.pump(5);
    require(old.has("COM:ERR") && !old.has("SEEK:") && !old.has("HOMECAL:"), "build 36 has no COM:SEEK / COM:HOMECAL");
}

// ── seek: against the link ───────────────────────────────────────────
// APP39: the heartbeat gap a test accepts. KEEP every 50 ms; measured on the bench PC (2026-11-29, 16 runs at BelowNormal and
// under a full-core CPU + disk hog): typically 51 ms, worst 127.5 ms, from rare whole-process blackouts (~60-80 ms in which
// TIME_CRITICAL threads, the waitable timer and its timeout all wake late together; also in a standalone probe). The real
// guards: the heartbeat's own stop at R14Link::kKeepStallStopMs (180) and the board's 250 ms lease.
static const double kKeepGapLimitMs = 150;
static double keep_gap_max(const std::string& log) {
    const std::vector<Tx> k = tx_lines(log, "COM:KEEP ");
    double m = 0; for (size_t i = 1; i < k.size(); ++i) m = (std::max)(m, k[i].t - k[i - 1].t);
    return m;
}
static const double kCpd2 = 500000.0 / 720.0;   // counts / deg at gear 2
static void seek() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    std::string err;
    // 1. The edge found and reported (inside max steps): magnet zone 20..30 deg, the arm at 0 (fallen below), gear 2.
    r14_sim_hall_set(0, magnet(25, 10));
    {
        const std::string log = "r14-home-edge.log";
        R14Link l; open37(l, log);
        require(l.readHall(err), "hall: " + err); sleep_ms(80);
        require(l.status().hall.ok && l.status().hall.hall_nc == 0x3f, "hall read before: 0x3f");
        R14LinkStatus st = do_seek(l, req(0, 0, 40));
        require(st.home_op == "refused" && st.home_op_msg.find("NO_MAX_STEPS") == 0, "no max steps: refused by the app: " + st.home_op_msg);
        set_max(l, 0, 45);
        st = do_seek(l, req(0, 0, 40));
        require(st.home_op == "ok" && st.seek_end.good() && st.seek_end.axis == 0, "edge seek ok: " + st.home_op + " " + st.home_op_msg);
        require(std::fabs(double(st.seek_end.edge) - 20.0 * kCpd2) <= 3.0, "edge " + std::to_string(st.seek_end.edge) + " vs the magnet 13888.9 counts");
        require(st.seek_end.spread == 0 && st.seek_end.edges.size() == 1 && st.seek_end.rebased == 0 && st.seek_end.reason == "SEEK_DONE_REFERENCE_KEPT", "one approach, spread 0: " + st.seek_end_line);
        require(st.seek.ok && st.seek.stage == r14home::DONE && st.seek.pos == 0 && st.seek.coarse > 13880 && st.seek.max_steps == 31250 && st.seek.bound == 27777, "SEEK? after: " + st.seek_board);
        require(st.state == "READY" && st.board_state == 0 && st.pos == 0 && st.last_status.find("ref=1") != std::string::npos, "phase OFF at count 0: " + st.last_status);
        require(st.home_op_msg.find("20.00") != std::string::npos, "the message in degrees: " + st.home_op_msg);
        require(st.seek_polls > 10, "SEEK? polls");
        require(!l.arm(err), "no arm from here: " + err);
        l.close();
        const std::vector<Tx> all = tx_lines(log, nullptr);
        const int i_ref = index_of(all, "COM:REF 11 1"), i_arm = index_of(all, "COM:ARM 11"), i_seek = index_of(all, "COM:SEEK 11 ");
        require(i_ref >= 0 && i_arm > i_ref && i_seek > i_arm, "COM:REF, COM:ARM, COM:SEEK in that order");
        require(index_of(all, "COM:HOMECAL 0 MAX 31250") >= 0 && index_of(all, "COM:HOMECAL 0 MAX") < i_ref, "max stored before; the refused seek sent no COM:REF");
        require(all[size_t(i_seek)].cmd == "COM:SEEK 11 1 0 +1 0 20000 2000 40000 1 60", "the seek line: " + all[size_t(i_seek)].cmd);
        require(keep_gap_max(log) <= 0.2, "COM:KEEP at least every 200 ms: " + std::to_string(keep_gap_max(log)));
        require(tx_lines(log, "COM:KEEP ").size() > 20, "heartbeat");
        require(tx_none(log, "COM:STREAM") && tx_none(log, "COM:RAW"), "no stream verb");
        std::vector<std::string> rows; read_log(log, rows);
        bool ev = false; for (const auto& r : rows) if (r.find("EV home seek ok: OK axis 0") != std::string::npos) ev = true;
        require(ev, "the outcome in r14.log (EV home ...)");
    }
    // 2. Repeatability with reps 3 at gear 1 (1388.889 counts / deg): jitter +-3 counts per edge, hysteresis 0.5 deg.
    r14_sim_hall_set(1, magnet(25, 10, 0, 0.5, 3));
    {
        R14Link l; open37(l, "r14-home-reps.log"); gear1(l); set_max(l, 1, 45);
        const R14LinkStatus st = do_seek(l, req(1, 0, 40, 3));
        require(st.home_op == "ok" && st.seek_end.good() && st.seek_end.axis == 1 && st.seek_end.edges.size() == 3, "reps 3: " + st.home_op_msg);
        long long lo = st.seek_end.edges[0], hi = lo, sum = 0;
        for (long long e : st.seek_end.edges) { lo = (std::min)(lo, e); hi = (std::max)(hi, e); sum += e; require(std::fabs(double(e) - 27777.8) <= 6.0, "fine edge " + std::to_string(e)); }
        require(st.seek_end.spread == hi - lo && st.seek_end.spread <= 9, "spread = max - min within the jitter: " + std::to_string(st.seek_end.spread));
        require(std::llabs(st.seek_end.edge - (sum + 1) / 3) <= 1, "edge = mean of the fine edges");
        require(std::fabs(r14wire::counts_deg(st.seek_end.edge, st.ppd_milli) - 20.0) < 0.01, "20.00 deg at gear 1");
        require(st.last_status.find("mask=2") != std::string::npos, "the seek's reference mask 1<<1: " + st.last_status);
        l.close();
    }
    // 3. The edge never found within the travel (no magnet, travel 15 < max 45): NO_EDGE, stopped in place at the bound, FAULT.
    r14_sim_hall_set(2, magnet(25, 10, 0, 0, 0, R14_SIM_HALL_NO_MAGNET));
    {
        R14Link l; open37(l, "r14-home-noedge.log"); set_max(l, 2, 45);
        const R14LinkStatus st = do_seek(l, req(2, 0, 15));
        const long long b = r14wire::deg_counts(15, 2);
        require(st.home_op == "failed" && st.seek_end.ok && st.seek_end.res == r14home::R_NO_EDGE && st.seek_end.reason == "SEEK_NO_EDGE", "NO_EDGE: " + st.home_op_msg);
        require(st.seek.pos == b && st.seek_end.peak == b, "stopped in place at the travel bound, no return: pos " + std::to_string(st.seek.pos));
        require(st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, "FAULT, the reference dropped: " + st.last_status);
        require(st.home_op_msg.find("NO_EDGE") == 0 && st.home_op_msg.find("no reversal") != std::string::npos, "named: " + st.home_op_msg);
        l.close();
    }
    // 4. MAX_STEPS: the edge (20 deg) beyond the max steps (15 deg): stops exactly at the bound and faults.
    r14_sim_hall_set(3, magnet(25, 10));
    {
        R14Link l; open37(l, "r14-home-max.log"); set_max(l, 3, 15);
        const R14LinkStatus st = do_seek(l, req(3, 0, 40));
        const long long b = r14wire::deg_counts(15, 2);
        require(st.home_op == "failed" && st.seek_end.ok && st.seek_end.res == r14home::R_MAX_STEPS && st.seek_end.reason == "SEEK_MAX_STEPS", "MAX_STEPS: " + st.home_op_msg);
        require(st.seek.pos == b && st.seek_end.peak == b && st.seek.bound == b, "exactly at the bound " + std::to_string(b) + ": pos " + std::to_string(st.seek.pos) + " peak " + std::to_string(st.seek_end.peak));
        require(st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, "FAULT, the reference dropped");
        l.close();
    }
    // 5. Started with the sensor open (the arm in the magnet), and a stuck-open sensor: START_OPEN, no motion, OFF, the reference kept.
    r14_sim_hall_set(4, magnet(25, 10, 25));
    r14_sim_hall_set(5, magnet(25, 10, 0, 0, 0, R14_SIM_HALL_STUCK_OPEN));
    {
        R14Link l; open37(l, "r14-home-open.log"); set_max(l, 4, 45); set_max(l, 5, 45);
        for (int a = 4; a <= 5; ++a) {
            const R14LinkStatus st = do_seek(l, req(a, 0, 40));
            require(st.home_op == "failed" && st.seek_end.ok && st.seek_end.res == r14home::R_START_OPEN && st.seek_end.reason == "SEEK_START_OPEN_NO_MOTION" && !st.seek_end.faulted(),
                    "START_OPEN: " + st.home_op_msg);
            require(st.seek_end.peak == 0 && st.seek.pos == 0 && st.board_state == 0 && st.last_status.find("ref=1") != std::string::npos, "no motion, OFF, the reference kept: " + st.last_status);
            require(st.home_op_msg.find("START_OPEN") == 0, "named: " + st.home_op_msg);
        }
        l.close();
    }
    // 6. DOWN from above home (arm at 40 deg, magnet 20..30 below it): down through the magnet, then up: the edge at -20 deg.
    r14_sim_hall_set(0, magnet(25, 10, 40));
    {
        const std::string log = "r14-home-down.log";
        R14Link l; open37(l, log); set_max(l, 0, 45);
        R14LinkStatus st = do_seek(l, req(0, 0, 45, 1, false, 1, 20, 2));
        require(st.home_op == "failed" && st.seek_end.res == r14home::R_MAX_STEPS && st.seek.pos == r14wire::deg_counts(45, 2) && st.seek_end.peak == st.seek.pos,
                "UP from above home: MAX_STEPS at the bound, never reversed: " + st.home_op_msg);
        l.close();
        R14Link k; open37(k, "r14-home-down2.log"); set_max(k, 0, 45);
        r14wire::SeekReq q = req(0, 0, 45); q.down = true;
        st = do_seek(k, q);
        require(st.home_op == "ok" && st.seek_end.good() && std::fabs(double(st.seek_end.edge) + 20.0 * kCpd2) <= 3.0, "DOWN: the edge at -20 deg (taken moving up): " + st.home_op_msg);
        require(st.seek.pos == 0 && st.seek.down == 1 && st.board_state == 0, "back at the start, OFF");
        k.close();
        require(index_of(tx_lines("r14-home-down2.log", "COM:SEEK "), "COM:SEEK 11 1 0 +1 0 20000 2000 45000 1 60 DOWN") >= 0, "the DOWN line");
    }
    // 7. FAR: the magnet at 75..85 deg (12 o'clock above the LIMIT). Without the flag the app refuses, nothing is sent;
    // with it the seek finds the edge at 75 deg.
    r14_sim_hall_set(4, magnet(80, 10));
    {
        const std::string log0 = "r14-home-far0.log", log = "r14-home-far.log";
        R14Link k; open37(k, log0); set_max(k, 4, 100);
        R14LinkStatus st = do_seek(k, req(4, 0, 90, 1, false));
        require(st.home_op == "refused" && st.home_op_msg.find("FAR_REQUIRED") == 0, "FAR refused without the flag: " + st.home_op_msg);
        require(st.state == "READY", "the link READY again");
        k.close();
        require(tx_none(log0, "COM:REF") && tx_none(log0, "COM:ARM") && tx_none(log0, "COM:SEEK "), "nothing moved: no COM:REF, COM:ARM or COM:SEEK");
        R14Link l; open37(l, log); set_max(l, 4, 100);
        st = do_seek(l, req(4, 0, 90, 1, true));
        require(st.home_op == "ok" && std::fabs(double(st.seek_end.edge) - 75.0 * kCpd2) <= 3.0, "FAR seek: edge at 75 deg: " + st.home_op_msg);
        require(st.seek.peak > r14wire::deg_counts(75, 2) && st.seek.pos == 0, "past the LIMIT and back");
        l.close();
        require(index_of(tx_lines(log, "COM:SEEK "), "COM:SEEK 11 1 4 +1 0 20000 2000 90000 1 60 FAR") >= 0, "the FAR line");
    }
    // 8. Mode 1 (reference from the sensor) with no calibration: the app refuses, nothing is sent.
    {
        const std::string log = "r14-home-nocal.log";
        R14Link l; open37(l, log); set_max(l, 0, 45);
        const R14LinkStatus st = do_seek(l, req(0, 1, 40));
        require(st.home_op == "refused" && st.home_op_msg.find("NO_CALIBRATION") == 0, "mode 1 without a calibration: " + st.home_op_msg);
        r14wire::SeekReq q = req(0, 0, 40); q.approach = q.speed + 1;
        require(!l.seek(q, err) && err.find("bounds") != std::string::npos, "out of the firmware's bounds refused at the call: " + err);
        l.close();
        require(tx_none(log, "COM:REF") && tx_none(log, "COM:SEEK "), "nothing moved");
    }
}

// ── cal: the home calibration and max steps on the board ─────────────
static void cal() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    std::string err;
    {
        R14Link l; open37(l, "r14-home-cal.log");
        R14LinkStatus st = do_cal(l, l.homecalRead(err), "read");
        require(st.home_op == "ok" && st.homecal.ok && st.homecal.stored == r14home::NONE && st.homecal.set == 0 && st.homecal.max_set == 0, "nothing stored at first: " + st.homecal_board);
        st = do_cal(l, l.homecalSet(0, -13889, 1, 3, err), "set 0");
        require(st.home_op == "ok" && st.homecal.set == 1 && st.homecal.off[0] == -13889 && st.homecal.dir[0] == 1 && st.homecal.clk[0] == 3 && st.homecal.gear == 2, "set axis 0: " + st.homecal_board);
        require(st.homecal.saved_equal == 0, "RAM only: not saved yet");
        st = do_cal(l, l.homecalSet(5, 0, -1, 0, err), "set 5 (home at the sensor, clock 0)");
        require(st.home_op == "ok" && st.homecal.set == 0x21 && st.homecal.off[5] == 0 && st.homecal.dir[5] == -1 && st.homecal.clk[5] == 0, "offset 0, clock 0: " + st.homecal_board);
        st = do_cal(l, l.homecalMax(0, 31250, err), "max 0");
        st = do_cal(l, l.homecalMax(5, 62500, err), "max 5");
        require(st.home_op == "ok" && st.homecal.max_set == 0x21 && st.homecal.max[0] == 31250 && st.homecal.max[5] == 62500, "max steps: " + st.homecal_board);
        st = do_cal(l, l.homecalMax(3, 200000, err), "max past 270 deg at gear 2");
        require(st.home_op == "refused" && st.homecal_answer.find("op=max ok=0 why=MAX_RANGE") != std::string::npos, "MAX_RANGE by the board: " + st.homecal_answer);
        st = do_cal(l, l.homecalSave(err), "save");
        require(st.home_op == "ok" && st.homecal.stored == r14home::OK && st.homecal.saved_equal == 1, "saved: " + st.homecal_board);
        st = do_cal(l, l.homecalSet(2, 200000, 1, 6, err), "offset past 270 deg at gear 2");
        require(st.home_op == "refused" && st.homecal_answer.find("why=OFFSET_RANGE") != std::string::npos && st.homecal.set == 0x21, "OFFSET_RANGE by the board: " + st.home_op_msg);
        l.close();
    }
    {   // A reboot (a new simulated board) loads the store, max steps included.
        R14Link l; open37(l, "r14-home-cal2.log");
        R14LinkStatus st = do_cal(l, l.homecalRead(err), "read after reboot");
        require(st.homecal.ok && st.homecal.stored == r14home::OK && st.homecal.set == 0x21 && st.homecal.off[0] == -13889 && st.homecal.max[5] == 62500 && st.homecal.saved_equal == 1,
                "loaded at boot: " + st.homecal_board);
        st = do_cal(l, l.homecalOff(0, err), "off 0");
        require(st.home_op == "ok" && st.homecal.set == 0x20 && st.homecal.max_set == 0x21 && st.homecal.max[0] == 31250 && st.homecal.saved_equal == 0, "OFF clears the home, keeps max steps");
        st = do_cal(l, l.homecalLoad(err), "load");
        require(st.home_op == "ok" && st.homecal.set == 0x21 && st.homecal.saved_equal == 1, "LOAD: RAM back to the store: " + st.homecal_board);
        st = do_cal(l, l.homecalMax(0, 0, err), "max 0 clears");
        require(st.home_op == "ok" && st.homecal.max_set == 0x20 && st.homecal.max[0] == 0, "MAX 0 clears");
        gear1(l);
        st = do_cal(l, l.homecalMax(1, 1000, err), "max of another axis at another gear");
        require(st.home_op == "refused" && st.homecal_answer.find("why=CAL_GEAR_DIFFERS") != std::string::npos, "CAL_GEAR_DIFFERS: " + st.home_op_msg);
        do_cal(l, l.homecalOff(0, err), "off 0"); do_cal(l, l.homecalOff(5, err), "off 5");
        st = do_cal(l, l.homecalMax(5, 0, err), "max 5 clears");
        require(st.homecal.set == 0 && st.homecal.max_set == 0 && st.homecal.gear == 0, "nothing set: gear 0: " + st.homecal_board);
        st = do_cal(l, l.homecalSave(err), "save empty");
        require(st.home_op == "ok" && st.homecal.stored == r14home::NONE && st.homecal.saved_equal == 1, "saved empty: stored none");
        l.close();
    }
}

// ── ref: mode 1 ends rebased at home ─────────────────────────────────
static void ref() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    std::string err;
    // Home at 3 o'clock: the arm hand-set there (start 0), the edge 20 deg above. Measure, store offset -edge, reference from the
    // sensor, then measure again from the new zero: the same edge (the zero is the hand-set home again).
    r14_sim_hall_set(0, magnet(25, 10));
    {
        R14Link l; open37(l, "r14-home-ref.log"); set_max(l, 0, 45);
        R14LinkStatus st = do_seek(l, req(0, 0, 40));
        require(st.home_op == "ok", "measure: " + st.home_op_msg);
        const long long e = st.seek_end.edge;
        st = do_cal(l, l.homecalSet(0, r14wire::offset_from_edge(e), 1, 3, err), "store offset -edge");
        require(st.home_op == "ok" && st.homecal.off[0] == -e, "offset -edge on the board");
        st = do_seek(l, req(0, 1, 40));
        require(st.home_op == "ok" && st.seek_end.good() && st.seek_end.rebased == 1 && st.seek_end.reason == "SEEK_SENSOR_REFERENCE_SET", "reference from the sensor: rebased: " + st.home_op_msg);
        require(std::llabs(st.seek_end.home) <= 4 && std::llabs(st.seek_end.edge - e) <= 3, "home = edge + offset ~ 0: home " + std::to_string(st.seek_end.home));
        require(st.seek.homed == 1 && st.seek.pos == 0 && st.board_state == 0 && st.last_status.find("ref=1") != std::string::npos, "re-zeroed at home, OFF, referenced");
        require(st.home_op_msg.find("re-zeroed") != std::string::npos, "the message says so: " + st.home_op_msg);
        st = do_seek(l, req(0, 0, 40));
        require(st.home_op == "ok" && std::llabs(st.seek_end.edge - e) <= 6, "the next measure from the new zero: the same edge " + std::to_string(st.seek_end.edge) + " vs " + std::to_string(e));
        l.close();
    }
    // The default plan, home at the sensor (offset 0, clock 0): the arm fallen 30 deg below the edge; reference from the sensor
    // puts the zero at the edge itself. A plain upward measure from there starts in the magnet: START_OPEN, no motion. A DOWN
    // measure goes out of the magnet below and finds the edge at ~0.
    r14_sim_nvs_clear();
    r14_sim_hall_set(1, magnet(25, 10, -10));
    {
        R14Link l; open37(l, "r14-home-sensor.log"); set_max(l, 1, 45);
        R14LinkStatus st = do_cal(l, l.homecalSet(1, 0, 1, 0, err), "home at the sensor");
        require(st.home_op == "ok" && st.homecal.off[1] == 0 && st.homecal.clk[1] == 0, "offset 0 stored");
        st = do_seek(l, req(1, 1, 45));
        require(st.home_op == "ok" && st.seek_end.rebased == 1 && std::fabs(double(st.seek_end.edge) - 30.0 * kCpd2) <= 3.0 && st.seek_end.home == st.seek_end.edge,
                "home at the edge: " + st.home_op_msg);
        st = do_seek(l, req(1, 0, 40));
        require(st.home_op == "failed" && st.seek_end.res == r14home::R_START_OPEN && st.seek_end.peak == 0, "up from home at the sensor: START_OPEN, no motion: " + st.home_op_msg);
        r14wire::SeekReq q = req(1, 0, 40); q.down = true;
        st = do_seek(l, q);
        require(st.home_op == "ok" && std::llabs(st.seek_end.edge) <= 4, "DOWN measure from home at the sensor: edge ~0: " + std::to_string(st.seek_end.edge) + " " + st.home_op_msg);
        l.close();
    }
}

// ── APP37b: fine-tune home (build 37b: the last move to edge + offset at the approach speed) ──
static R14LinkStatus do_ft(R14Link& l, int axis, int32_t off, const r14wire::SeekReq& q, int ms = 60000) {
    std::string err;
    require(l.homeFinetune(axis, off, q, err), "fine-tune call: " + err);
    require(wait_home(l, ms), "the fine-tune ends: " + l.status().home_op + " " + l.status().home_step + " " + l.status().home_op_msg);
    sleep_ms(30);
    return l.status();
}
static void finetune() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    std::string err;
    // The default plan: the arm fallen 30 deg below the edge (magnet 20..30 deg above the start), home at the sensor + a few counts.
    r14_sim_hall_set(1, magnet(25, 10, -10));
    const std::string log = "r14-home-finetune.log";
    {
        R14Link l; open37(l, log); set_max(l, 1, 45);
        const int g = r14wire::gear_of_ppd(l.status().ppd_milli);
        require(g == 2 && r14wire::finetune_max_counts(2) == int32_t(r14wire::deg_counts(5.0, 2)) && r14wire::finetune_max_counts(1) == int32_t(r14wire::deg_counts(5.0, 1)), "the +-5 deg range in counts");
        require(r14wire::finetune_clamp(100000, 2) == r14wire::finetune_max_counts(2) && r14wire::finetune_clamp(-100000, 1) == -r14wire::finetune_max_counts(1) && r14wire::finetune_clamp(7, 2) == 7, "clamp");
        // Refused before anything is sent: outside +-5 deg, mode 0, another axis.
        l.flushLog();   // APP39: r14.log is buffered while the link is open (the cause of the APP37b failure: these reads saw an empty log)
        const size_t tx0 = tx_lines(log, "COM:").size();
        require(tx0 > 0, "the log holds the lines sent so far (flushed)");
        r14wire::SeekReq q = req(1, 1, 45, 2, false, 1, 10, 0.5);
        require(!l.homeFinetune(1, r14wire::finetune_max_counts(g) + 1, q, err) && err.find("+-5 deg") != std::string::npos, "outside +5 deg refused: " + err);
        require(!l.homeFinetune(1, -r14wire::finetune_max_counts(g) - 1, q, err), "outside -5 deg refused");
        require(!l.homeFinetune(1, 5, req(1, 0, 45), err), "mode 0 refused");
        require(!l.homeFinetune(0, 5, q, err), "axis mismatch refused");
        sleep_ms(100); l.flushLog();
        require(tx_lines(log, "COM:").size() == tx0, "nothing sent for the refusals");
        // Go to home (slow), offset +7 counts: the HOMECAL set first, its readback, then REF / ARM / SEEK mode 1.
        R14LinkStatus st = do_ft(l, 1, 7, q);
        require(st.home_op == "ok" && st.seek_end.good() && st.seek_end.rebased == 1 && st.seek_end.home == st.seek_end.edge + 7, "fine-tune +7: home = edge + 7: " + st.home_op_msg);
        require(std::fabs(double(st.seek_end.edge) - 30.0 * kCpd2) <= 3.0, "the edge at 30 deg: " + std::to_string(st.seek_end.edge));
        require(st.homecal.ok && ((st.homecal.set >> 1) & 1) && st.homecal.off[1] == 7 && st.homecal.dir[1] == 1 && st.homecal.clk[1] == 0, "the board holds offset 7 dir +1 clock 0");
        require(st.seek.homed == 2 && st.seek.pos == 0 && st.board_state == 0, "re-zeroed at edge + 7, OFF");
        {
            l.flushLog();
            const std::vector<Tx> t = tx_lines(log, "COM:");
            const int ih = index_of(t, "COM:HOMECAL 1 7 +1 0"), ir = index_of(t, "COM:REF 11 2"), is = index_of(t, "COM:SEEK 11 ");
            require(ih >= 0 && ir > ih && is > ir, "order: HOMECAL set, REF, SEEK (" + std::to_string(ih) + " " + std::to_string(ir) + " " + std::to_string(is) + ")");
            require(t[is].cmd.find(" 1 +1 1 10000 500 ") != std::string::npos, "the seek line is mode 1 at approach 0.5 deg/s: " + t[is].cmd);
        }
        // From there the sensor reads OPEN (7 counts into the magnet): an upward go-to-home is START_OPEN, no motion.
        st = do_ft(l, 1, 7, q);
        require(st.home_op == "failed" && st.seek_end.res == r14home::R_START_OPEN && st.seek_end.peak == 0 && st.board_state == 0, "up from inside the magnet: START_OPEN, no motion: " + st.home_op_msg);
        // "... from in the magnet" (DOWN), offset -10: out of the magnet below, the upward passes, the slow ramp to edge - 10.
        r14wire::SeekReq qd = q; qd.down = true;
        st = do_ft(l, 1, -10, qd);
        require(st.home_op == "ok" && st.seek_end.rebased == 1 && st.seek_end.home == st.seek_end.edge - 10 && std::llabs(st.seek_end.edge + 7) <= 4, "DOWN fine-tune -10: the edge at ~-7 counts (the old zero was edge + 7): " + st.home_op_msg);
        require(st.homecal.off[1] == -10, "the board holds -10");
        // Now 10 counts below the edge (closed): the upward go-to-home works; +3.
        st = do_ft(l, 1, 3, q);
        require(st.home_op == "ok" && st.seek_end.rebased == 1 && st.seek_end.home == st.seek_end.edge + 3 && std::llabs(st.seek_end.edge - 10) <= 4, "up fine-tune +3 from edge - 10: " + st.home_op_msg);
        // Save as home: HOMECAL SAVE, the readback stored ok, saved_equal 1, offset 3.
        st = do_cal(l, l.homecalSave(err), "save as home");
        require(st.home_op == "ok" && st.homecal.stored == 1 && st.homecal.saved_equal == 1 && st.homecal.off[1] == 3, "saved: " + st.homecal_board);
        // The slow ramp at the link level: +5 deg at approach 0.5 deg/s, one rep, from 5 deg below the edge after a drop.
        // The last move alone is 10 s (build 37's GOHOME at 10 deg/s took 0.5 s); the approach pass is at least 3 deg / 0.5 = 6 s.
        l.close();
    }
    // A new boot (the store holds +3): the arm fallen again 30 deg below. +5 deg offset, approach 0.5 deg/s, reps 1: time it.
    r14_sim_hall_set(1, magnet(25, 10, -10));
    {
        R14Link l; open37(l, "r14-home-finetune2.log");
        R14LinkStatus st = do_cal(l, l.homecalRead(err), "read back after the boot");
        require(st.homecal.stored == 1 && st.homecal.off[1] == 3 && ((st.homecal.max_set >> 1) & 1), "the boot loads offset 3 and the max: " + st.homecal_board);
        const int32_t m = r14wire::finetune_max_counts(2);
        const auto t0 = std::chrono::steady_clock::now();
        st = do_ft(l, 1, m, req(1, 1, 45, 1, false, 1, 10, 0.5), 90000);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        require(st.home_op == "ok" && st.seek_end.home == st.seek_end.edge + m && st.seek_end.rebased == 1, "+5 deg: home = edge + max: " + st.home_op_msg);
        require(secs >= 15.0, "the slow ramp: the +5 deg fine-tune took " + std::to_string(secs) + " s (>= 6 s approach + 10 s ramp - margin)");
        printf("  fine-tune +5 deg at 0.5 deg/s took %.1f s\n", secs);
        l.close();
    }
    // Build 36: refused, nothing sent.
    {
        R14Link l; const std::string lg = "r14-home-finetune-b36.log"; open37(l, lg, 36);
        require(!l.homeFinetune(0, 5, req(0, 1, 45), err), "build 36: fine-tune refused");
        sleep_ms(100);
        require(tx_none(lg, "COM:HOMECAL") && tx_none(lg, "COM:REF") && tx_none(lg, "COM:SEEK"), "build 36: nothing sent");
        l.close();
    }
}

// ── faults mid-seek ──────────────────────────────────────────────────
static R14LinkStatus seek_then(R14Link& l, const r14wire::SeekReq& q, int after_ms, void (*hit)(R14Link&)) {
    std::string err;
    require(l.seek(q, err), "seek: " + err);
    for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
    require(l.status().home_step == "seeking", "the seek runs");
    sleep_ms(after_ms);
    hit(l);
    require(wait_home(l, 5000), "ends after the fault");
    sleep_ms(30);
    return l.status();
}
static void faults() {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    std::string err;
    r14_sim_hall_set(0, magnet(25, 10));
    {
        const std::string log = "r14-home-field.log";
        R14Link l; open37(l, log); set_max(l, 0, 45);
        const R14LinkStatus st = seek_then(l, req(0, 0, 40), 400, [](R14Link&) { r14_sim_field(false); });
        require(st.home_op == "failed" && st.seek_end.ok && st.seek_end.res == r14home::R_FAULT && st.seek_end.reason == "SEEK_FIELD_OR_POWER_LOST", "field lost: " + st.home_op_msg);
        require(st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, "phase FAULT, the reference dropped: " + st.last_status);
        require(st.seek.pos > 0 && st.seek.stage == r14home::DONE, "stopped at once where it was: " + st.seek_board);
        require(st.state == "READY", "the link stays usable");
        require(l.readHall(err), "hall"); sleep_ms(100);
        require(l.status().hall.ok && l.status().hall.hall_nc == 0 && l.status().hall.field_good == 0, "hall 0x00 with the field off");
        const R14LinkStatus s2 = do_seek(l, req(0, 0, 40));
        require(s2.home_op == "refused" && s2.home_op_msg.find("FIELD_OFF") == 0, "field off: refused: " + s2.home_op_msg);
        const R14LinkStatus s3 = do_cal(l, l.homecalSave(err), "save in FAULT");
        require(s3.home_op == "refused" && s3.homecal_answer.find("op=save ok=0 why=STATE") != std::string::npos, "SAVE in FAULT: STATE (phase OFF only): " + s3.homecal_answer);
        r14_sim_field(true);
        l.close();
        require(tx_lines(log, "COM:REF").size() == 1 && tx_lines(log, "COM:SEEK ").size() == 1, "the second seek sent no COM:REF / COM:SEEK");
    }
    {
        R14Link l; open37(l, "r14-home-keep.log"); set_max(l, 0, 45);
        const R14LinkStatus st = seek_then(l, req(0, 0, 40), 300, [](R14Link&) { r14_sim_keep_ignore(true); });
        r14_sim_keep_ignore(false);
        require(st.home_op == "failed" && st.seek_end.ok && st.seek_end.res == r14home::R_FAULT && st.seek_end.reason == "HOST_HEARTBEAT_LOST", "heartbeat lost: " + st.home_op_msg);
        require(st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, "FAULT, the reference dropped");
        l.close();
    }
    {
        const std::string log = "r14-home-stop.log";
        R14Link l; open37(l, log); set_max(l, 0, 45);
        const R14LinkStatus st = seek_then(l, req(0, 0, 40), 300, [](R14Link& k) { std::string e; require(k.homeStop(e), "stop: " + e); });
        require(st.home_op == "failed" && st.home_op_msg.find("STOP") == 0, "STOP: " + st.home_op_msg);
        sleep_ms(1300);   // the READY poll asks COM:STATUS once a second (live6: STATUS and AXES? in turn)
        const R14LinkStatus s2 = l.status();
        require(s2.seek_end.ok && s2.seek_end.res == r14home::R_FAULT && s2.seek_end.reason == "STOP_OR_EXTERNAL_FAULT" && s2.board_state == 6, "the board: FAULT: " + s2.seek_end_line + " / " + s2.last_status);
        // Usable again: a new seek references again from where the arm stopped.
        const R14LinkStatus s3 = do_seek(l, req(0, 0, 40));
        require(s3.home_op == "ok" && s3.seek_end.good(), "a new seek after the STOP: " + s3.home_op_msg);
        l.close();
        require(index_of(tx_lines(log, nullptr), "COM:STOP") > index_of(tx_lines(log, nullptr), "COM:SEEK 11 "), "COM:STOP after the seek line");
    }
}

// ── b36: nothing is sent on a board that is not build 37 ─────────────
static void b36() {
    r14_sim_hall_reset();
    std::string err;
    {
        const std::string log = "r14-home-b36.log";
        R14Link l; open37(l, log, 36);
        require(!l.seek(req(0, 0, 40), err) && err.find("not build 37") != std::string::npos, "seek refused on 36: " + err);
        require(!l.seek(req(0, 1, 40), err), "reference refused on 36");
        require(!l.homecalSet(0, 0, 1, 0, err) && !l.homecalOff(0, err) && !l.homecalMax(0, 100, err) && !l.homecalSave(err) && !l.homecalLoad(err) && !l.homecalRead(err), "homecal refused on 36");
        require(!l.readHall(err), "hall refused on 36");
        sleep_ms(700);
        l.close();
        const char* none[] = {"R14:", "COM:REF", "COM:SEEK", "COM:HOMECAL", "COM:DISARM", "COM:ARM", "COM:KEEP"};
        for (const char* n : none) require(tx_none(log, n), std::string("nothing sent on 36: ") + n);
    }
    {   // Build 37 but the open expected another build: BUILD_NOT_EXPECTED, refused.
        const std::string log = "r14-home-unexp.log";
        R14LinkConfig c = cfg37(log); c.expect_build = {38}; c.sim_build = 37;
        R14Link l; require(l.open(c, err) && wait_state(l, "READY", 4000), "open");
        require(l.status().why == "BOARD_BUILD_NOT_EXPECTED", l.status().why);
        require(!l.seek(req(0, 0, 40), err) && err.find("expected") != std::string::npos, "refused: " + err);
        l.close();
        require(tx_none(log, "COM:REF") && tx_none(log, "COM:SEEK") && tx_none(log, "R14:"), "nothing sent");
    }
    {   // Build 37 keeps 36's cue verbs (caps).
        require(r14wire::build_caps(37).cueax && r14wire::build_caps(37).cuelive && r14wire::cueax_build(37) && r14wire::cuelive_build(37), "build 37 keeps COM:CUEAX / CUELIVE / CUEENV");
    }
}

// ── APP39, build 39 (homing=39): home all six at the same time (COM:SEEK6) ──
// The rig of 2026-11-29 in the simulation: gear 1, up = dir +1 on all six, HOMECAL offset 0 clock 0 (home at the sensor), max 110
// deg each, the sensor edges 53..88 deg above the fallen arms (start 0), the travel LIMIT 60 deg: a 110 deg travel needs FAR.
static const double kCpd1 = 500000.0 / 360.0;   // counts / deg at gear 1
static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
static R14LinkConfig cfg39(const std::string& log, const char* tag = "39") { R14LinkConfig c = cfg37(log); c.sim_homing = tag; return c; }
static void open39(R14Link& l, const std::string& log, const char* tag = "39") {
    std::string err;
    require(l.open(cfg39(log, tag), err), "open: " + err);
    require(wait_state(l, "READY", 4000), "READY: " + l.status().state + " " + l.status().why);
}
static void halls6(int open_axis = -1) {
    r14_sim_hall_reset();
    for (int a = 0; a < 6; ++a) r14_sim_hall_set(a, magnet(kEdges[a] + 5, 10, a == open_axis ? kEdges[a] + 2 : 0));
}
// Gear 1, then every axis: HOMECAL offset 0 dir +1 clock 0 and max steps (RAM), except skip_cal / skip_max.
static void cal6(R14Link& l, double max_deg = 110, int skip_cal = -1, int skip_max = -1, int small_max_axis = -1, double small_max = 0) {
    std::string err;
    gear1(l);
    for (int a = 0; a < 6; ++a) {
        if (a != skip_cal) { const R14LinkStatus st = do_cal(l, l.homecalSet(a, 0, 1, 0, err), "homecal set " + std::to_string(a)); require(st.home_op == "ok", "homecal set: " + st.home_op_msg); }
        if (a != skip_max) set_max(l, a, a == small_max_axis ? small_max : max_deg);
    }
}
static r14wire::Seek6Req req6(int mode = 1, double travel = 110, bool far_ = true, int mask = 63, int down = 0, double speed = 20, double approach = 2, int timeout = 120) {
    return r14wire::seek6_req_deg(mask, mode, speed, approach, travel, 1, timeout, far_, down);
}
static R14LinkStatus do_all(R14Link& l, const r14wire::Seek6Req& q, int* max_moving = nullptr, int ms = 90000) {
    std::string err;
    require(l.homeAll(q, err), "home all call: " + err);
    int mm = 0;
    for (int i = 0; i < ms; i += 10) {
        const R14LinkStatus s = l.status();
        const std::string o = s.home_op;
        if (o == "ok" || o == "failed" || o == "refused") break;
        if (s.seek6.ok && s.seek6.ax_ok && s.seek6.state == "RUN") {
            int n = 0; for (int a = 0; a < 6; ++a) if (s.seek6.st[a] > r14home::IDLE && s.seek6.st[a] < r14home::DONE) ++n;
            mm = (std::max)(mm, n);
        }
        sleep_ms(10);
    }
    require(wait_home(l, 100), "home all ends: " + l.status().home_op + " " + l.status().home_step + " " + l.status().home_op_msg);
    if (max_moving) *max_moving = mm;
    sleep_ms(30);
    return l.status();
}
static R14LinkStatus read6(R14Link& l) {
    std::string err;
    require(l.seek6Read(err), "seek6 read: " + err);
    require(wait_home(l, 3000), "seek6 read ends");
    return l.status();
}
static void six_wire() {
    // Every line the app makes is one parse_tail6 takes and reads back equal (bounds, FAR, DOWN, DOWN <mask>).
    long n = 0;
    for (int mask : {1, 2, 9, 32, 63}) for (int mode : {0, 1}) for (int32_t sp : {100, 3000, 20000}) for (int32_t ap : {50, 500, 2000, 2001})
    for (int32_t tr : {999, 1000, 110000, 270000, 270001}) for (int reps : {0, 1, 5, 6}) for (int to : {4, 5, 300, 900, 901}) for (int far_ : {0, 1}) for (int dn : {0, 1, 63, 64}) {
        r14wire::Seek6Req q; q.mask = mask; q.mode = mode; q.speed = sp; q.approach = ap; q.travel = tr; q.reps = reps; q.timeout_s = to; q.beyond = far_ != 0;
        q.down_mask = dn == 63 ? mask : dn == 64 ? (mask | 2) : dn == 1 ? (mask & 1) : 0;
        const std::string l = r14wire::seek6_line(11, 3, q);
        const std::string tail = r14wire::seek6_tail(q);
        r14wire::Seek6Req back;
        const bool fw = r14home::parse_tail6(tail.c_str(), back) && r14wire::seek6_req_equal(back, q);
        require(fw == !l.empty(), "seek6 line exactly when the firmware takes it: " + tail);
        if (!l.empty()) require(r14wire::seek6_line_ok(l) && r14wire::homing_line_ok(l) && !r14wire::verb_allowed_live6(l) && !r14wire::verb_allowed(l, false), "guard: " + l);
        ++n;
    }
    require(n > 1000, "combinations");
    r14wire::Seek6Req q = req6();
    require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR", "the canonical line: " + r14wire::seek6_line(11, 3, q));
    q.down_mask = 63; require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DOWN", "DOWN alone = every axis of the mask");
    q.down_mask = 5; require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DOWN 5", "DOWN <mask>");
    q.mask = 3; q.down_mask = 5; require(r14wire::seek6_line(11, 3, q).empty(), "a DOWN mask outside the mask: no line");
    const char* bad[] = {"COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 DOWN FAR", "COM:SEEK6 11 3 64 1 20000 2000 110000 1 120", "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DOWN 63",
                         "COM:SEEK6 11 3 063 1 20000 2000 110000 1 120", "COM:SEEK6 0 3 63 1 20000 2000 110000 1 120", "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 ", "COM:SEEK6  11 3 63 1 20000 2000 110000 1 120"};
    for (const char* b : bad) require(!r14wire::seek6_line_ok(b), std::string("non-canonical refused: ") + b);
    require(r14wire::ref_line_ok("COM:REF 11 63") && r14wire::ref_line_ok("COM:REF 11 1") && !r14wire::ref_line_ok("COM:REF 11 64") && !r14wire::ref_line_ok("COM:REF 11 0") && !r14wire::ref_line_ok("COM:REF 11 063"), "COM:REF masks");
    require(!r14wire::verb_allowed_live6("COM:REF 11 63") && !r14wire::verb_allowed_live6("COM:SEEK6?"), "the stream guard still refuses COM:REF / COM:SEEK6?");
    // Replies in the protocol's format.
    r14wire::Seek6Status s;
    require(r14wire::parse_seek6_status("SEEK6:seq=4 state=RUN result=RUNNING mask=0x3f mode=1 far=1 down=0x00 done=0x05 hall=0x3a homed=0x00 fault_axis=-1 bound=152777,152777,152777,152777,152777,152777 speed=27777 approach=2777 reps=1 reason=SEEKING", s) &&
            s.seq == 4 && s.state == "RUN" && s.res == r14home::R_RUNNING && s.mask == 63 && s.done == 5 && s.hall == 0x3a && s.fault_axis == -1 && s.bound[5] == 152777 && s.speed == 27777 && !s.ax_ok, "SEEK6:seq= parsed");
    require(r14wire::parse_seek6_ax("SEEK6:AX st=FAST,DONE,-,APPROACH,FAST,FAST res=RUNNING,OK,-,RUNNING,RUNNING,RUNNING n=0,1,0,0,0,0 edge=0,73611,0,0,0,0 spread=0,0,0,0,0,0 home=0,73611,0,0,0,0 pos=1000,0,0,-5,7,8", s) &&
            s.ax_ok && s.st[0] == r14home::FAST && s.st[1] == r14home::DONE && s.st[2] == -1 && s.rs[1] == r14home::R_OK && s.rs[2] == -1 && s.edge[1] == 73611 && s.pos[3] == -5, "SEEK6:AX parsed");
    require(!r14wire::parse_seek6_ax("SEEK6:AX st=FAST,DONE,-,APPROACH,FAST res=RUNNING,OK,-,RUNNING,RUNNING,RUNNING n=0,1,0,0,0,0 edge=0,0,0,0,0,0 spread=0,0,0,0,0,0 home=0,0,0,0,0,0 pos=0,0,0,0,0,0", s), "five stages refused");
    const r14wire::Seek6End e = r14wire::parse_seek6_end("SEEK6:END seq=4 result=FAULT mask=0x3f mode=1 rebased=0x00 open=0x04 fault_axis=4 res=FAULT,FAULT,START_OPEN,FAULT,MAX_STEPS,FAULT edge=0,0,0,0,0,0 spread=0,0,0,0,0,0 home=0,0,0,0,0,0 peak=1,2,0,4,55555,6 reason=SEEK_MAX_STEPS");
    require(e.ok && e.res == r14home::R_FAULT && e.fault_axis == 4 && e.rs[4] == r14home::R_MAX_STEPS && e.rs[2] == r14home::R_START_OPEN && e.open == 4 && e.peak[4] == 55555 && e.reason == "SEEK_MAX_STEPS", "SEEK6:END parsed");
    int ax = 9;
    require(r14wire::parse_seek6_refused("SEEK6:REFUSED reason=NO_CALIBRATION axis=3", &ax) == "NO_CALIBRATION" && ax == 3, "SEEK6:REFUSED parsed");
    require(r14wire::build_homing_tag("BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=39 opt=1 ble=0") == "39" &&
            r14wire::build_homing_tag("BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=37b opt=1") == "37b" &&
            r14wire::build_homing_tag("BUILD:rev=11 build=37 commit=abc net=0 opt=1").empty(), "the homing= token");
    // make_params6 on the app side: NO_CALIBRATION / NO_MAX_STEPS / FAR_REQUIRED name the axis.
    r14wire::HomeCal c; c.gear = 1;
    for (int a = 0; a < 6; ++a) { c.ax[a].set = a != 3; c.ax[a].dir = 1; c.max_steps[a] = int32_t(r14wire::deg_counts(110, 1)); }
    int b = -9;
    require(!strcmp(r14wire::seek6_refusal(req6(), 1, int32_t(r14wire::deg_counts(60, 1)), c, &b), "NO_CALIBRATION") && b == 3, "NO_CALIBRATION axis 3");
    c.ax[3].set = true; c.max_steps[2] = 0;
    require(!strcmp(r14wire::seek6_refusal(req6(), 1, int32_t(r14wire::deg_counts(60, 1)), c, &b), "NO_MAX_STEPS") && b == 2, "NO_MAX_STEPS axis 2");
    c.max_steps[2] = c.max_steps[1];
    require(!strcmp(r14wire::seek6_refusal(req6(1, 110, false), 1, int32_t(r14wire::deg_counts(60, 1)), c, &b), "FAR_REQUIRED") && b == 0, "FAR_REQUIRED");
    require(r14wire::seek6_refusal(req6(), 1, int32_t(r14wire::deg_counts(60, 1)), c, &b) == nullptr && b == -1, "taken");
}
static void six() {
    std::string err;
    r14_sim_nvs_clear();
    // 1. Refusals before anything moves (no COM:REF / COM:ARM / COM:SEEK6 sent): a HOMECAL missing, max steps missing, FAR missing.
    halls6();
    {
        const std::string log = "r14-home6-refuse.log";
        R14Link l; open39(l, log); cal6(l, 110, 3, -1);
        require(l.status().home6_caps && l.status().homing_tag == "39", "homing=39 caps");
        R14LinkStatus st = do_all(l, req6());
        require(st.home_op == "refused" && st.home_op_msg.find("NO_CALIBRATION") == 0 && st.home_op_msg.find("axis=3") != std::string::npos, "no HOMECAL on axis 3: " + st.home_op_msg);
        require(do_cal(l, l.homecalSet(3, 0, 1, 0, err), "set 3").home_op == "ok", "set 3");
        require(do_cal(l, l.homecalMax(2, 0, err), "clear max 2").home_op == "ok", "clear max 2");
        st = do_all(l, req6());
        require(st.home_op == "refused" && st.home_op_msg.find("NO_MAX_STEPS") == 0 && st.home_op_msg.find("axis=2") != std::string::npos, "no max steps on axis 2: " + st.home_op_msg);
        set_max(l, 2, 110);
        st = do_all(l, req6(1, 110, false));
        require(st.home_op == "refused" && st.home_op_msg.find("FAR_REQUIRED") == 0, "travel 110 > LIMIT 60 without FAR: " + st.home_op_msg);
        r14wire::Seek6Req q = req6(); q.approach = q.speed + 1;
        require(!l.homeAll(q, err) && err.find("bounds") != std::string::npos, "out of bounds at the call: " + err);
        q = req6(); q.mask = 3; q.down_mask = 4;
        require(!l.homeAll(q, err), "a DOWN mask outside the mask refused at the call");
        require(l.status().state == "READY", "READY");
        l.close();
        require(tx_none(log, "COM:REF") && tx_none(log, "COM:ARM") && tx_none(log, "COM:SEEK6 ") && tx_none(log, "COM:KEEP"), "nothing moved: no COM:REF / ARM / SEEK6 / KEEP");
    }
    // 2. The build-37b board (homing=37b, no homing=39) and build 37: refused at the call, nothing sent.
    for (const char* tag : {"37b", ""}) {
        const std::string log = std::string("r14-home6-b37") + tag + ".log";
        R14Link l; open39(l, log, tag);
        require(!l.status().home6_caps && l.status().home_caps, "single-axis homing caps only");
        require(!l.homeAll(req6(), err) && err.find("homing=39") != std::string::npos, "home all refused: " + err);
        require(!l.seek6Read(err), "seek6 read refused");
        sleep_ms(300);
        l.close();
        // (R14:STATUS goes out at 2 Hz between runs for the PCB status panel: a read, not a homing line.)
        const char* none[] = {"COM:REF", "COM:SEEK", "COM:HOMECAL", "COM:ARM", "COM:KEEP", "COM:HOME?"};
        for (const char* n : none) require(tx_none(log, n), std::string("nothing sent on homing=") + tag + ": " + n);
    }
    // 3. Six at once: edges 53..88 deg, mode 1 FAR: every axis found its edge, all re-zeroed at the same time (rebased 0x3f).
    halls6();
    {
        const std::string log = "r14-home6-all.log";
        R14Link l; open39(l, log); cal6(l);
        int moving = 0;
        const auto t0 = std::chrono::steady_clock::now();
        const R14LinkStatus st = do_all(l, req6(), &moving);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const r14wire::Seek6End& e = st.seek6_end;
        require(st.home_op == "ok" && e.ok && e.good() && e.mask == 63 && e.rebased == 0x3f && e.open == 0 && e.fault_axis == -1 && e.reason == "SEEK6_SENSOR_REFERENCE_SET", "six homed: " + st.home_op_msg);
        for (int a = 0; a < 6; ++a) {
            require(e.rs[a] == r14home::R_OK && std::fabs(double(e.edge[a]) - kEdges[a] * kCpd1) <= 3.0 && e.home[a] == e.edge[a], "axis " + std::to_string(a) + " edge " + std::to_string(e.edge[a]));
        }
        require(moving == 6, "all six moving at the same time (max simultaneously moving " + std::to_string(moving) + ")");
        require(secs < 0.75 * 6.0 * 88.0 / 20.0 + 15, "one run, not six in turn: " + std::to_string(secs) + " s");
        const R14LinkStatus s2 = read6(l);
        for (int a = 0; a < 6; ++a) require(s2.seek6.pos[a] == 0 && s2.seek6.rs[a] == r14home::R_OK, "re-zeroed at the edge: pos 0 axis " + std::to_string(a));
        require(s2.seek6.homed == 0x3f && s2.seek6.state == "DONE" && s2.board_state == 0 && s2.last_status.find("ref=1") != std::string::npos, "OFF, the reference kept: " + s2.last_status);
        // APP39: COM:KEEP every 50 ms (R14Link::kKeepPeriodMs), worst gap < kKeepGapLimitMs, no stall stop.
        require(st.keep_gap_max_ms > 30 && st.keep_gap_max_ms < kKeepGapLimitMs, "heartbeat gap " + std::to_string(st.keep_gap_max_ms) + " ms");
        require(st.keep_stall_stops == 0, "no heartbeat stall stop");
        l.close();
        const std::vector<Tx> all = tx_lines(log, nullptr);
        const int ir = index_of(all, "COM:REF 11 63"), ia = index_of(all, "COM:ARM 11"), is = index_of(all, "COM:SEEK6 11 ");
        require(ir >= 0 && ia > ir && is > ia, "COM:REF 63, COM:ARM, COM:SEEK6 in that order");
        require(all[size_t(is)].cmd.find("COM:SEEK6 11 1 63 1 20000 2000 110000 1 120 FAR") == 0, "the seek6 line: " + all[size_t(is)].cmd);
        require(keep_gap_max(log) * 1000 < kKeepGapLimitMs && tx_lines(log, "COM:KEEP ").size() > 60, "COM:KEEP < kKeepGapLimitMs apart: " + std::to_string(keep_gap_max(log)));
        require(tx_lines(log, "COM:SEEK6?").size() > 20, "SEEK6? polls");
        printf("  heartbeat in the six-at-once run: KEEP gap max %.1f ms (%zu KEEPs)\n", st.keep_gap_max_ms, tx_lines(log, "COM:KEEP ").size());
        require(tx_none(log, "COM:SEEK ") && tx_none(log, "COM:STREAM") && tx_none(log, "COM:RAW"), "no single-axis seek, no stream verb");
        printf("  six at once (mode 1, 20 deg/s): %.1f s\n", secs);
    }
    // 4. One axis starts with its sensor open (in the magnet): it does not move; the other five home; open=0x04, rebased=0x3b.
    halls6(2);
    {
        R14Link l; open39(l, "r14-home6-open.log"); cal6(l);
        const R14LinkStatus st = do_all(l, req6());
        const r14wire::Seek6End& e = st.seek6_end;
        require(e.good() && e.open == 0x04 && e.rebased == 0x3b && e.rs[2] == r14home::R_START_OPEN && e.peak[2] == 0, "START_OPEN on axis 2: " + st.seek6_end_line);
        for (int a = 0; a < 6; ++a) if (a != 2) require(e.rs[a] == r14home::R_OK && std::fabs(double(e.edge[a]) - kEdges[a] * kCpd1) <= 3.0, "axis " + std::to_string(a) + " homed");
        require(st.home_op == "ok" && st.home_op_msg.find("START_OPEN") != std::string::npos, "named: " + st.home_op_msg);
        const R14LinkStatus s2 = read6(l);
        require(s2.seek6.pos[2] == 0 && ((s2.seek6.homed >> 2) & 1) == 0 && s2.board_state == 0, "axis 2 did not move, not homed");
        l.close();
    }
    // 5. MAX_STEPS on axis 4 (max 40 deg, its edge at 81): the whole run FAULTs at once; no axis moves after it.
    halls6();
    {
        R14Link l; open39(l, "r14-home6-max.log"); cal6(l, 110, -1, -1, 4, 40);
        const R14LinkStatus st = do_all(l, req6());
        const r14wire::Seek6End& e = st.seek6_end;
        const long long b = r14wire::deg_counts(40, 1);
        require(st.home_op == "failed" && e.ok && e.res == r14home::R_FAULT && e.fault_axis == 4 && e.rs[4] == r14home::R_MAX_STEPS && e.reason == "SEEK_MAX_STEPS", "MAX_STEPS on 4 stops all: " + st.seek6_end_line);
        for (int a = 0; a < 6; ++a) if (a != 4) require(e.rs[a] == r14home::R_FAULT, "axis " + std::to_string(a) + " stopped FAULT");
        require(e.rebased == 0 && st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, "FAULT, the reference dropped, nothing rebased");
        const R14LinkStatus s1 = read6(l); sleep_ms(400); const R14LinkStatus s2 = read6(l);
        require(s1.seek6.pos[4] == b && e.peak[4] == b, "axis 4 at its bound exactly: " + std::to_string(s1.seek6.pos[4]));
        for (int a = 0; a < 6; ++a) {
            require(s1.seek6.pos[a] == s2.seek6.pos[a], "no motion after the fault, axis " + std::to_string(a));
            if (a != 4) require(s1.seek6.pos[a] > 0 && s1.seek6.pos[a] < r14wire::deg_counts(kEdges[a], 1), "axis " + std::to_string(a) + " stopped where it was, below its edge (" + std::to_string(s1.seek6.pos[a]) + ")");
        }
        l.close();
    }
    // 6. Injected faults stop all at once: E-stop, field, drive alarm, heartbeat, COM:STOP, timeout.
    struct Hit { const char* name; const char* reason; int after_ms; void (*hit)(R14Link&); void (*undo)(); int timeout; };
    const Hit hits[] = {
        {"estop", "SEEK_ESTOP", 800, [](R14Link&) { r14_sim_estop(true); }, [] { r14_sim_estop(false); }, 120},
        {"field", "SEEK_FIELD_OR_POWER_LOST", 800, [](R14Link&) { r14_sim_field(false); }, [] { r14_sim_field(true); }, 120},
        {"alarm", "SEEK_DRIVE_ALARM", 800, [](R14Link&) { r14_sim_alarm(0x08); }, [] { r14_sim_alarm(0); }, 120},
        {"heartbeat", "HOST_HEARTBEAT_LOST", 800, [](R14Link&) { r14_sim_keep_ignore(true); }, [] { r14_sim_keep_ignore(false); }, 120},
        {"stop", "STOP_OR_EXTERNAL_FAULT", 800, [](R14Link& k) { std::string e; require(k.homeStop(e), "stop: " + e); }, [] {}, 120},
        {"timeout", "SEEK_TIMEOUT", 0, [](R14Link&) {}, [] {}, 5},
    };
    for (const Hit& h : hits) {
        halls6();
        const std::string log = std::string("r14-home6-") + h.name + ".log";
        R14Link l; open39(l, log); cal6(l);
        require(l.homeAll(req6(1, 110, true, 63, 0, 20, 2, h.timeout), err), std::string(h.name) + ": " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        require(l.status().home_step == "seeking", "the run runs");
        sleep_ms(h.after_ms);
        h.hit(l);
        require(wait_home(l, 15000), std::string(h.name) + ": ends");
        sleep_ms(150);
        h.undo();
        R14LinkStatus st = l.status();
        const r14wire::Seek6End& e = st.seek6_end;
        require(st.home_op == "failed" && e.ok && e.res == r14home::R_FAULT && e.reason == h.reason && e.fault_axis == -1 && e.rebased == 0,
                std::string(h.name) + ": " + st.seek6_end_line + " / " + st.home_op_msg);
        for (int a = 0; a < 6; ++a) require(e.rs[a] == r14home::R_FAULT, std::string(h.name) + ": every axis FAULT");
        sleep_ms(1100);   // the READY poll's COM:STATUS
        st = l.status();
        require(st.board_state == 6 && st.last_status.find("ref=0") != std::string::npos, std::string(h.name) + ": phase FAULT, the reference dropped: " + st.last_status);
        const R14LinkStatus s1 = read6(l); sleep_ms(300); const R14LinkStatus s2 = read6(l);
        for (int a = 0; a < 6; ++a) require(s1.seek6.pos[a] == s2.seek6.pos[a] && s1.seek6.pos[a] > 0, std::string(h.name) + ": stopped, no motion after, axis " + std::to_string(a));
        require(st.keep_thread_sent > 0, "heartbeat was sent");
        l.close();
        if (!strcmp(h.name, "stop")) require(index_of(tx_lines(log, nullptr), "COM:STOP") > index_of(tx_lines(log, nullptr), "COM:SEEK6 11 "), "COM:STOP after the seek6 line");
    }
    // 7. The heartbeat is independent of the polls and of the status lock: every COM:SEEK6? reply stalls the link thread 400 ms
    // while it holds the status lock (status() blocks), and the KEEP still goes out every 50 ms (gap < kKeepGapLimitMs); the run ends OK.
    halls6();
    {
        const std::string log = "r14-home6-stall.log";
        R14Link l; open39(l, log); cal6(l);
        require(l.homeAll(req6(0), err), "measure: " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        r14_test_link_stall_ms(400);
        double worst = 0;
        for (int i = 0; i < 4000; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const R14LinkStatus s = l.status();
            worst = (std::max)(worst, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            if (s.home_op == "ok" || s.home_op == "failed" || s.home_op == "refused") break;
            sleep_ms(10);
        }
        r14_test_link_stall_ms(0);
        require(wait_home(l, 5000), "ends");
        const R14LinkStatus st = l.status();
        require(worst > 0.3, "the status lock was really held (worst status() " + std::to_string(worst) + " s)");
        require(st.home_op == "ok" && st.seek6_end.good() && st.seek6_end.rebased == 0 && st.seek6_end.reason == "SEEK6_DONE_REFERENCE_KEPT", "measure ends OK with stalled polls: " + st.home_op_msg);
        require(st.keep_gap_max_ms < kKeepGapLimitMs && st.keep_stall_stops == 0, "KEEP gap with stalled polls " + std::to_string(st.keep_gap_max_ms) + " ms");
        l.close();
        require(keep_gap_max(log) * 1000 < kKeepGapLimitMs, "KEEP gap from r14.log " + std::to_string(keep_gap_max(log)));
        printf("  heartbeat with polls stalled 400 ms: KEEP gap max %.1f ms, status() blocked up to %.0f ms\n", st.keep_gap_max_ms, worst * 1000);
    }
    // 8. A UI thread that stalls 1 s holding the status and settings locks (three times in the run): the heartbeat does not notice.
    halls6();
    {
        const std::string log = "r14-home6-uistall.log";
        R14Link l; open39(l, log); cal6(l);
        require(l.homeAll(req6(0), err), "measure: " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        for (int k = 0; k < 3; ++k) { l.testHoldLocks(1000); sleep_ms(200); }
        require(wait_home(l, 60000), "ends");
        const R14LinkStatus st = l.status();
        require(st.home_op == "ok" && st.seek6_end.good() && st.seek6_end.reason == "SEEK6_DONE_REFERENCE_KEPT", "measure ends OK with a stalled UI: " + st.home_op_msg);
        require(st.keep_gap_max_ms < kKeepGapLimitMs && st.keep_stall_stops == 0, "KEEP gap with a stalled UI " + std::to_string(st.keep_gap_max_ms) + " ms");
        l.close();
        require(keep_gap_max(log) * 1000 < kKeepGapLimitMs, "KEEP gap from r14.log " + std::to_string(keep_gap_max(log)));
        printf("  heartbeat with the UI stalled 1 s (x3) holding the locks: KEEP gap max %.1f ms\n", st.keep_gap_max_ms);
    }
    // 9. The heartbeat's own gap monitor: the keep thread held ~155 ms past its deadline (a gap of ~205 ms, > 180 ms, inside the
    // board's 250 ms lease): it sends COM:STOP once instead of the KEEP, sends no KEEP after it, and the action ends failed
    // HEARTBEAT_STALL; the board's end is the COM:STOP's (STOP_OR_EXTERNAL_FAULT), not HOST_HEARTBEAT_LOST.
    halls6();
    {
        const std::string log = "r14-home6-keepstall.log";
        R14Link l; open39(l, log); cal6(l);
        require(l.homeAll(req6(), err), "home all: " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        sleep_ms(500);
        r14_test_keep_stall_ms(155);
        require(wait_home(l, 5000), "keep stall: ends");
        sleep_ms(400);
        const R14LinkStatus st = l.status();
        require(st.home_op == "failed" && st.home_op_msg.find("HEARTBEAT_STALL") == 0, "keep stall: failed HEARTBEAT_STALL: " + st.home_op + " " + st.home_op_msg);
        require(st.keep_stall_stops == 1 && st.keep_stall_ms > 180 && st.keep_stall_ms < 250, "one stall stop at " + std::to_string(st.keep_stall_ms) + " ms");
        require(st.seek6_end.ok && st.seek6_end.res == r14home::R_FAULT && st.seek6_end.reason == "STOP_OR_EXTERNAL_FAULT", "the board stopped on the COM:STOP: " + st.seek6_end_line);
        l.close();
        const std::vector<Tx> stops = tx_lines(log, "COM:STOP"), keeps = tx_lines(log, "COM:KEEP ");
        require(stops.size() == 1 && !keeps.empty(), "COM:STOP once");
        for (const Tx& k : keeps) require(k.t < stops[0].t, "no COM:KEEP after the stall COM:STOP");
        require(stops[0].t - keeps.back().t > 0.18, "the STOP went out > 180 ms after the last KEEP");
        printf("  heartbeat stall monitor: held %.1f ms -> COM:STOP, %s\n", st.keep_stall_ms, st.seek6_end.reason.c_str());
    }
}

// ── APP39 needs-home : homing required after a drive power-off and at boot ──
static r14wire::HomeState wait_home_state(R14Link& l, int homed, int needs, const char* lost, int ms = 3000) {
    for (int i = 0; i < ms; i += 10) {
        const r14wire::HomeState h = l.status().home_state;
        if (h.ok && h.homed == homed && h.needs_home == needs && (!lost || h.lost == lost)) return h;
        sleep_ms(10);
    }
    const R14LinkStatus s = l.status();
    require(false, "COM:HOME? homed=" + std::to_string(homed) + " needs_home=" + std::to_string(needs) + (lost ? std::string(" lost=") + lost : "") + ": got " + s.home_line);
    return r14wire::HomeState();
}
static std::vector<std::string> board_lines(R14Port* p, const std::vector<std::string>& cmds, int settle_ms) {
    std::vector<std::string> out; r14wire::Deframer d;
    for (const auto& c : cmds) {
        std::vector<uint8_t> f; require(r14wire::frame_command(c, f), "frame " + c); p->write(f.data(), f.size());
        for (int t = 0; t < settle_ms; t += 5) { uint8_t b[4096]; const int n = p->read(b, sizeof(b)); if (n > 0) d.feed(b, size_t(n), out); sleep_ms(5); }
    }
    return out;
}
static bool has_line(const std::vector<std::string>& v, const std::string& pre) { for (const auto& s : v) if (s.compare(0, pre.size(), pre) == 0) return true; return false; }
static void needs_home() {
    std::string err;
    r14_sim_nvs_clear();
    // Parsers.
    const r14wire::HomeState h = r14wire::parse_home_state("HOME:homed=0x00 needs_home=1 gate=1 lost=BOOT power_events=0 refused=2");
    require(h.ok && h.homed == 0 && h.needs_home == 1 && h.lost == "BOOT" && h.refused == 2 && !h.homed_all(), "HOME: parsed");
    require(r14wire::parse_home_state("HOME:homed=0x3f needs_home=0 gate=1 lost=DRIVE_POWER_LOST_ALARMS_3F power_events=1 refused=0").homed_all(), "homed 0x3f");
    const r14wire::HomeRefused hr = r14wire::parse_home_refused("HOME:REFUSED reason=NEEDS_HOME homed=0x05 kind=23 lost=DRIVE_ALARM");
    require(hr.ok && hr.reason == "NEEDS_HOME" && hr.homed == 5 && hr.kind == 23 && hr.lost == "DRIVE_ALARM", "HOME:REFUSED parsed");
    require(r14wire::homing_line_ok("COM:HOME?") && !r14wire::verb_allowed_live6("COM:HOME?"), "COM:HOME? in the homing guard only");
    // The board itself (six-axis RAW engine 0, homing=39): the first RAW of an arm refused NEEDS_HOME + COM:REJECT kind 11.
    {
        r14_sim_hall_reset();
        std::unique_ptr<R14Port> p(r14_open_sim(false, 11, 37, true, false, "39"));
        std::vector<std::string> v = board_lines(p.get(), {"COM:HOME?", "COM:ARM 11"}, 60);
        require(has_line(v, "HOME:homed=0x00 needs_home=1 gate=1 lost=BOOT"), "boot: needs home");
        sleep_ms(400);
        v = board_lines(p.get(), {"COM:STATUS", "COM:STATUS"}, 60);   // the simulated board steps on a read: ARMED (state 4) now
        require(has_line(v, "COM:state=4 "), "ARMED");
        v = board_lines(p.get(), {"COM:RAW 11 1 1 0 0 0 0 0 0 0"}, 60);
        require(has_line(v, "HOME:REFUSED reason=NEEDS_HOME homed=0x00 kind=11 lost=BOOT") && has_line(v, "COM:REJECT kind=11"), "the first RAW refused NEEDS_HOME");
        v = board_lines(p.get(), {"COM:STATUS"}, 60);
        require(has_line(v, "COM:state=4 "), "still ARMED, nothing moved");
    }
    // Through the link: boot -> needs home; a game start refused NEEDS_HOME with nothing sent; home all six -> the start is taken;
    // drive power off (alarms 0x3f) at idle -> homed cleared, refused again; power back -> still needs home until homed again.
    halls6();
    const int32_t off = -int32_t(r14wire::deg_counts(5, 1));   // home 5 deg below the edge: a re-home from home finds the edge again
    const std::string log = "r14-home6-needs.log";
    R14Link l; open39(l, log);
    wait_home_state(l, 0, 1, "BOOT");
    require(l.status().needs_home(), "needs_home");
    gear1(l);
    for (int a = 0; a < 6; ++a) { require(do_cal(l, l.homecalSet(a, off, 1, 3, err), "set").home_op == "ok", "homecal set"); set_max(l, a, 110); }
    l.setGate(true);
    require(!l.arm(err) && err.find("NEEDS_HOME") == 0, "game start refused: " + err);
    require(l.status().why == "ARM_REFUSED_NEEDS_HOME", "why: " + l.status().why);
    sleep_ms(200);
    l.flushLog();
    require(tx_none(log, "COM:ARM") && tx_none(log, "COM:STREAM") && tx_none(log, "COM:RAW"), "nothing sent for the refused start");
    R14LinkStatus st = do_all(l, req6());
    require(st.home_op == "ok" && st.seek6_end.rebased == 0x3f, "home all six: " + st.home_op_msg);
    wait_home_state(l, 0x3f, 0, nullptr);
    require(!l.status().needs_home(), "homed");
    require(l.arm(err), "game start taken after homing: " + err);
    require(wait_state(l, "STREAMING", 5000), "streams: " + l.status().state + " " + l.status().why);
    l.stop();
    for (int i = 0; i < 600 && l.status().state != "READY" && l.status().state != "ENDED"; ++i) sleep_ms(10);
    require(l.status().state == "READY" || l.status().state == "ENDED", "ended: " + l.status().state);
    wait_home_state(l, 0x3f, 0, nullptr);   // a run ended in order keeps the homed bits
    // Drive power off at idle: every alarm up.
    r14_sim_alarm(0x3f);
    const r14wire::HomeState h1 = wait_home_state(l, 0, 1, "DRIVE_POWER_LOST_ALARMS_3F");
    require(h1.power_events == 1, "one power event");
    require(!l.arm(err) && err.find("NEEDS_HOME") == 0, "refused again after the power-off: " + err);
    // Power back: the alarms clear, still not homed.
    r14_sim_alarm(0);
    sleep_ms(1300);
    wait_home_state(l, 0, 1, "DRIVE_POWER_LOST_ALARMS_3F");
    require(!l.arm(err) && err.find("NEEDS_HOME") == 0, "power back: still needs home: " + err);
    st = do_all(l, req6());
    require(st.home_op == "ok" && st.seek6_end.rebased == 0x3f, "home again: " + st.home_op_msg);
    wait_home_state(l, 0x3f, 0, nullptr);
    sleep_ms(1200);   // the READY poll's COM:AXES? (an arm needs one newer than 1.5 s; none is asked while homing)
    require(l.arm(err), "taken again: " + err);
    require(wait_state(l, "STREAMING", 5000), "streams again: " + l.status().state + " " + l.status().why + " / " + l.status().last_status + " / " + l.status().refused);
    l.stop();
    for (int i = 0; i < 600 && l.status().state != "READY" && l.status().state != "ENDED"; ++i) sleep_ms(10);
    // The field off at idle is a power event too.
    r14_sim_field(false);
    wait_home_state(l, 0, 1, "FIELD_OR_POWER_LOST");
    r14_sim_field(true);
    l.close();
}

// ── APP39 PCB status: the one error table covers every firmware code; the issue detection on the simulated board ──
static bool has_warn(const std::vector<r14pcb::Warning>& w, const char* code, int axis = -2) {
    for (const auto& x : w) if (x.code == code && (axis == -2 || x.axis == axis)) return true;
    return false;
}
static std::string warn_text(const std::vector<r14pcb::Warning>& w) { std::string o; for (const auto& x : w) o += x.code + "(" + std::to_string(x.axis) + ") "; return o; }
static std::vector<r14pcb::Warning> warn_after(R14Link& l, int ms) { sleep_ms(ms); return r14pcb::warnings(l.status(), R14Link::qpcSeconds()); }
// ── APP_PERFORMANCE_PLAN stage 1, item 4: a stalled link write does not hold the heartbeat back ──────────────────────────────
// A port in front of the simulated board whose every link frame (not COM:KEEP / COM:STOP) waits g_stall_ms after it was handed
// over, as an overlapped WriteFile waits for the device while the USB link is slow. concurrent: the port keeps frames whole with
// its own short lock (the stage 1 port); not concurrent: the link holds its port lock across the call (before stage 1).
// Records every write call (one whole frame each) and the hand-over time of every KEEP.
static std::atomic<int> g_stall_ms{0};
struct StallPort : R14Port {
    std::unique_ptr<R14Port> sim; bool conc;
    std::mutex m; std::vector<double> keep_t; int stalled = 0, frames = 0, bad = 0;
    StallPort(R14Port* s, bool c) : sim(s), conc(c) {}
    bool write(const uint8_t* p, size_t n) override {
        const bool keep = n > 10 && !memcmp(p + 2, "COM:KEEP ", 9), stop = n > 10 && !memcmp(p + 2, "COM:STOP", 8);
        const bool whole = n >= 4 && p[0] == uint8_t(n - 1) && p[1] == 0x02 && p[n - 1] == 0;   // one frame (r14wire::frame_command)
        const bool ok = sim->write(p, n);   // the hand-over: the simulated board's own lock keeps it whole
        const double t = R14Link::qpcSeconds();
        int st = 0;
        { std::lock_guard<std::mutex> g(m); ++frames; if (!whole) ++bad; if (keep) keep_t.push_back(t); else if (!stop && (st = g_stall_ms.load()) > 0) ++stalled; }
        if (st > 0) sleep_ms(st);   // the wait for the device, after the hand-over
        return ok;
    }
    int read(uint8_t* p, size_t n) override { return sim->read(p, n); }
    void close() override { sim->close(); }
    bool simulated() const override { return true; }
    bool concurrent() const override { return conc; }
    void* rxEvent() override { return sim->rxEvent(); }
    double pollHintS() const override { return sim->pollHintS(); }
};
static void stall_write() {
    std::string err;
    double gap_conc = 0, gap_legacy = 0;
    for (int conc = 1; conc >= 0; --conc) {
        r14_sim_hall_reset(); r14_sim_nvs_clear();
        r14_sim_hall_set(0, magnet(25, 10));
        StallPort* port = nullptr;
        const std::string log = conc ? "r14-stall-write.log" : "r14-stall-write-legacy.log";
        R14Link l;
        R14LinkConfig c; c.token_auto = true; c.port = "fake"; c.allow_any_port = true; c.log_path = log; c.expect_build = {37};
        c.port_factory = [&port, conc]() -> R14Port* { port = new StallPort(r14_open_sim(false, 0, 37, false, false, "39"), conc != 0); return port; };
        require(l.open(c, err), "stall: open " + err);
        require(wait_state(l, "READY", 4000), "stall: READY " + l.status().why);
        set_max(l, 0, 45);
        g_stall_ms.store(45);
        const R14LinkStatus st = do_seek(l, req(0, 0, 40, 1, false, 1, 5, 2));   // the edge at 20 deg, 5 deg/s: ~4 s of heartbeat
        g_stall_ms.store(0);
        double gap = 0; size_t keeps = 0; int stalled = 0, bad = 0, frames = 0;
        {
            std::lock_guard<std::mutex> g(port->m);
            for (size_t i = 1; i < port->keep_t.size(); ++i) gap = (std::max)(gap, port->keep_t[i] - port->keep_t[i - 1]);
            keeps = port->keep_t.size(); stalled = port->stalled; bad = port->bad; frames = port->frames;
        }
        l.close();
        require(bad == 0 && frames > 50, "stall: every write one whole frame (" + std::to_string(bad) + " of " + std::to_string(frames) + ")");
        require(st.home_op == "ok", std::string("stall: the seek ends ok: ") + st.home_op_msg);
        printf("  link writes stalled 45 ms each (%d stalled, %s port): KEEP hand-over gap max %.1f ms over %zu KEEPs, link-side KEEP gap max %.1f ms\n",
               stalled, conc ? "concurrent (stage 1)" : "locked (before stage 1)", gap * 1000, keeps, st.keep_gap_max_ms);
        if (conc) {
            gap_conc = gap * 1000;
            require(stalled > 15 && keeps > 60, "stall: the link really stalled during the heartbeat");
            // KEEP every 50 ms: a KEEP is never queued behind a stalled link write (a gap of 50 ms + timer jitter, never + 45 ms).
            require(gap_conc < 60 && st.keep_gap_max_ms < 60 && st.keep_stall_stops == 0, "stall: KEEP gap " + std::to_string(gap_conc) + " ms with stalled link writes");
        } else gap_legacy = gap * 1000;
    }
    printf("  stalled-write heartbeat: worst KEEP gap %.1f ms with the stage 1 port, %.1f ms with the port lock held across the write\n", gap_conc, gap_legacy);
}

static void pcb() {
    // 1. Coverage: every code in r14fw/reasons.txt (extracted from the t39 sources) has a table entry with words and an action.
    {
        FILE* f = fopen(R14_REASONS_TXT, "r"); require(f != nullptr, std::string("open ") + R14_REASONS_TXT);
        char line[4096]; int n = 0; std::string missing;
        while (fgets(line, sizeof(line), f)) {
            std::string c(line); while (!c.empty() && (c.back() == '\n' || c.back() == '\r' || c.back() == ' ')) c.pop_back();
            if (c.empty() || c[0] == '#') continue;
            ++n;
            const r14pcb::Reason* r = r14pcb::find(c);
            if (!r || !*r->meaning || !*r->action) missing += c + " ";
        }
        fclose(f);
        require(n > 150, "reasons.txt holds the firmware codes (" + std::to_string(n) + ")");
        require(missing.empty(), "codes with no table entry: " + missing);
        // The app's own codes too.
        const char* app[] = {"ARM_REFUSED_NEEDS_HOME", "ARM_REFUSED_AXES_NOT_AT_REST", "NEEDS_HOME", "SETUP_REJECTED", "LIVE6_REFUSED", "NO_REPLY", "COM_ERR", "COM_REJECT",
                             "SENSOR_CABLE", "SENSOR_LINE_OPEN", "FIELD_OFF", "DRIVE_POWER_OFF", "STATUS_STALE", "HOMECAL_UNSAVED", "STREAM_LIMIT_EXCEEDED_AXIS3", "PARK_PAD_RESIDUAL_AXIS5"};
        for (const char* c : app) require(r14pcb::find(c) != nullptr, std::string("table entry ") + c);
        require(r14pcb::find("NOT_A_CODE_AT_ALL") == nullptr && std::string(r14pcb::lookup("NOT_A_CODE_AT_ALL").code) == "UNKNOWN", "unknown codes are shown as UNKNOWN");
    }
    // 2. A homed motor far from home whose line reads OPEN (synthetic status: the simulated arms move only in seeks).
    {
        R14LinkStatus s; s.open = true; s.state = "READY"; s.home6_caps = true; s.ppd_milli = 1388889;
        s.home_state = r14wire::parse_home_state("HOME:homed=0x3f needs_home=0 gate=1 lost=BOOT power_events=0 refused=0");
        s.hall = r14wire::parse_r14_status("R14:iox=1 adc=1 fresh=1 hall_nc=0x3b alarms=0x00 field_good_local=1 field_fault=0 pulse_enable=0 torque_q_all=0 vcc5_mv=5012 motion_qualified=0");
        s.last_axes = "AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,27778,0,0,0 tgt=0,0,27778,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0";
        std::vector<r14pcb::Warning> w = r14pcb::warnings(s, 0);
        require(has_warn(w, "SENSOR_LINE_OPEN", 2) && !has_warn(w, "SENSOR_CABLE"), "M2 homed 20 deg from home reads OPEN: line open: " + warn_text(w));
        s.last_axes = "AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,1000,0,0,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0";
        w = r14pcb::warnings(s, 0);
        require(!has_warn(w, "SENSOR_LINE_OPEN"), "near home (in the magnet): no warning: " + warn_text(w));
        s.home_state = r14wire::parse_home_state("HOME:homed=0x00 needs_home=1 gate=1 lost=BOOT power_events=0 refused=0");
        w = r14pcb::warnings(s, 0);
        require(has_warn(w, "MAGNET_OR_OPEN_LINE", 2) && r14pcb::lookup("MAGNET_OR_OPEN_LINE").sev == r14pcb::INFO && has_warn(w, "NEEDS_HOME"), "not homed + OPEN: magnet or open line (info): " + warn_text(w));
        // All six OPEN, all homed and at home: no cable warning; one far: the cable warning.
        s.home_state = r14wire::parse_home_state("HOME:homed=0x3f needs_home=0 gate=1 lost=BOOT power_events=0 refused=0");
        s.hall = r14wire::parse_r14_status("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x00 field_good_local=1 field_fault=0 pulse_enable=0 torque_q_all=0 vcc5_mv=5012 motion_qualified=0");
        s.last_axes = "AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0";
        w = r14pcb::warnings(s, 0);
        require(!has_warn(w, "SENSOR_CABLE"), "all homed at home in the magnets: no cable warning: " + warn_text(w));
        s.last_axes = "AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,0,0,0,40000 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0";
        require(has_warn(r14pcb::warnings(s, 0), "SENSOR_CABLE"), "all six OPEN with one far from home: the cable");
    }
    // 3. The simulated board through the link: all six lines open (cable), field off, alarms 0x3f (drive power off).
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    {
        const std::string log = "r14-pcb.log";
        R14Link l; open39(l, log);
        { std::string e0; require(l.homecalRead(e0), "homecal read"); require(wait_home(l, 3000), "read ends"); }
        std::vector<r14pcb::Warning> w = warn_after(l, 1200);
        require(l.status().hall.ok && l.status().hall.hall_nc == 0x3f && l.status().status_qpc > 0, "R14:STATUS polled between runs");
        require(!has_warn(w, "SENSOR_CABLE") && !has_warn(w, "FIELD_OFF") && has_warn(w, "NEEDS_HOME") && has_warn(w, "HOMECAL_NONE"), "a fresh board: needs home, no store: " + warn_text(w));
        for (int a = 0; a < 6; ++a) { R14SimHall h; h.fault = R14_SIM_HALL_STUCK_OPEN; r14_sim_hall_set(a, h); }
        w = warn_after(l, 800);
        require(l.status().hall.hall_nc == 0 && has_warn(w, "SENSOR_CABLE"), "all six open with the field on: the cable warning: " + warn_text(w));
        require(std::string(r14pcb::lookup("SENSOR_CABLE").meaning).find("Sensor cable unplugged") == 0, "the words");
        r14_sim_hall_reset();
        r14_sim_field(false);
        w = warn_after(l, 1200);
        require(has_warn(w, "FIELD_OFF") && !has_warn(w, "SENSOR_CABLE"), "field off: sensors unpowered (no cable warning): " + warn_text(w));
        r14_sim_field(true);
        r14_sim_alarm(0x3f);
        w = warn_after(l, 1200);
        require(has_warn(w, "DRIVE_POWER_OFF") && !has_warn(w, "DRIVE_ALARM"), "alarms 0x3f: drive power off: " + warn_text(w));
        r14_sim_alarm(0x04);
        w = warn_after(l, 800);
        require(has_warn(w, "DRIVE_ALARM", 2) && !has_warn(w, "DRIVE_POWER_OFF"), "one alarm: M2: " + warn_text(w));
        r14_sim_alarm(0);
        // The event log: a COM:REJECT / refusal shows with its code; a board FAULT with its reason.
        std::string err;
        l.setGate(true);
        require(!l.arm(err), "start refused (needs home)");
        const R14LinkStatus s = l.status();
        bool ev = false; for (const auto& e : s.events) if (e.code == "ARM_REFUSED_NEEDS_HOME") ev = true;
        require(ev && s.events.size() <= 20 && r14pcb::lookup("ARM_REFUSED_NEEDS_HOME").sev == r14pcb::ERR, "the refused start in the event log");
        l.close();
    }
}

// ── APP40, build 40 (homing=40 seek_keep_ms=0): homing does not depend on a PC heartbeat ──
// The board has no host lease in SEEK / SEEK6; the app sends COM:KEEP only through the arm (that lease stands) and none once the board
// took the seek, and never stops on a heartbeat gap. Against homing=39 everything stays as six() proves (KEEP 50 ms, stall stop 180 ms).
static size_t keeps_after(const std::string& log, const char* seek_prefix, double slack_s) {
    const std::vector<Tx> all = tx_lines(log, nullptr);
    const int is = index_of(all, seek_prefix);
    require(is >= 0, std::string("no ") + seek_prefix + " in " + log);
    size_t n = 0;
    for (const Tx& k : tx_lines(log, "COM:KEEP ")) if (k.t > all[size_t(is)].t + slack_s) ++n;
    return n;
}
static void six40() {
    std::string err;
    r14_sim_nvs_clear();
    // Wire: the tag as a number, homing=40 wherever homing=39 is taken, the no-lease line.
    const std::string b40 = "BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=40 seek_keep_ms=0 opt=1 ble=0";
    const std::string b39 = "BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=39 opt=1 ble=0";
    require(r14wire::build_homing_tag(b40) == "40" && r14wire::homing_tag_num("40") == 40 && r14wire::homing_tag_num("39") == 39 &&
            r14wire::homing_tag_num("37b") == 0 && r14wire::homing_tag_num("") == 0, "homing tag numbers");
    require(r14wire::homing6_tag("39") && r14wire::homing6_tag("40") && !r14wire::homing6_tag("37b") && !r14wire::homing6_tag(""), "homing=40 has COM:SEEK6");
    require(r14wire::seek_no_lease(b40) && !r14wire::seek_no_lease(b39) && !r14wire::seek_no_lease("BUILD:rev=11 build=37 homing=37b"), "no seek lease on 40 only");
    {r14wire::Seek6Status s;
     require(r14wire::parse_seek6_status("SEEK6:seq=1 state=RUN result=RUNNING mask=0x3f mode=1 far=1 down=0x00 done=0x00 hall=0x3f homed=0x00 fault_axis=-1 bound=1,1,1,1,1,1 speed=1 approach=1 reps=1 reason=SEEKING keep_ms=0", s) &&
             s.keep_ms == 0 && s.reason == "SEEKING", "SEEK6: keep_ms=0 after reason=");}
    // A homing=39 board: today's heartbeat (KEEP 50 ms, stall stop 180 ms), no-lease off.
    {R14Link l; open39(l, "r14-home40-b39caps.log", "39");
     const R14LinkStatus s = l.status();
     require(s.home6_caps && !s.seek_no_lease && s.seek_keep_ms == -1 && R14Link::kKeepPeriodMs == 50 && R14Link::kKeepStallStopMs == 180, "homing=39: the 250 ms lease case");
     l.close();}
    // 1. Home all six with the heartbeat thread held 2 s once the seek runs and the board taking no KEEP at all: it completes, no
    //    COM:KEEP after the board took COM:SEEK6, no COM:STOP, no HEARTBEAT_STALL.
    halls6();
    {
        const std::string log = "r14-home40-all.log";
        R14Link l; open39(l, log, "40"); cal6(l);
        const R14LinkStatus s0 = l.status();
        require(s0.home6_caps && s0.homing_tag == "40" && s0.seek_no_lease && s0.seek_keep_ms == 0, "homing=40 caps, no seek lease");
        require(l.homeAll(req6(), err), "home all: " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        require(l.status().home_step == "seeking", "the run runs");
        r14_sim_keep_ignore(true);       // the board takes no KEEP from here on
        r14_test_keep_stall_ms(2000);    // the heartbeat thread held 2 s
        const auto t0 = std::chrono::steady_clock::now();
        require(wait_home(l, 90000), "ends");
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        r14_sim_keep_ignore(false);
        sleep_ms(30);
        const R14LinkStatus st = l.status();
        const r14wire::Seek6End& e = st.seek6_end;
        require(st.home_op == "ok" && e.ok && e.good() && e.rebased == 0x3f && e.reason == "SEEK6_SENSOR_REFERENCE_SET", "six homed with the heartbeat held 2 s: " + st.home_op_msg);
        require(secs > 2.0, "the run outlasted the 2 s hold (" + std::to_string(secs) + " s)");
        require(st.keep_stall_stops == 0 && st.home_op_msg.find("HEARTBEAT_STALL") == std::string::npos, "no stall stop");
        require(st.seek_keeps_in_run <= 1, "KEEPs after the seek was taken: " + std::to_string(st.seek_keeps_in_run));
        require(st.seek6.ok && st.seek6.keep_ms == 0, "COM:SEEK6? keep_ms=0: " + st.seek6_board);
        l.close();
        require(!tx_lines(log, "COM:KEEP ").empty(), "KEEP through the arm (the arm's lease stands)");
        const size_t late = keeps_after(log, "COM:SEEK6 11 ", 0.1);
        require(late == 0, "no COM:KEEP in the seek: " + std::to_string(late));
        require(tx_none(log, "COM:STOP"), "no COM:STOP");
        printf("  homing=40: home all six in %.1f s with the heartbeat thread held 2 s and the board taking no KEEP; KEEPs in the seek %zu\n", secs, late);
    }
    // 2. r14_home_stop (and the board's own stops) still end it at once, with no COM:KEEP in the seek.
    struct Hit40 { const char* name; const char* reason; void (*hit)(R14Link&); void (*undo)(); };
    const Hit40 hits[] = {
        {"stop", "STOP_OR_EXTERNAL_FAULT", [](R14Link& k) { std::string e; require(k.homeStop(e), "stop: " + e); }, [] {}},
        {"estop", "SEEK_ESTOP", [](R14Link&) { r14_sim_estop(true); }, [] { r14_sim_estop(false); }},
        {"field", "SEEK_FIELD_OR_POWER_LOST", [](R14Link&) { r14_sim_field(false); }, [] { r14_sim_field(true); }},
        {"alarm", "SEEK_DRIVE_ALARM", [](R14Link&) { r14_sim_alarm(0x08); }, [] { r14_sim_alarm(0); }},
    };
    for (const Hit40& h : hits) {
        halls6();
        const std::string log = std::string("r14-home40-") + h.name + ".log";
        R14Link l; open39(l, log, "40"); cal6(l);
        require(l.homeAll(req6(), err), std::string(h.name) + ": " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        require(l.status().home_step == "seeking", "the run runs");
        sleep_ms(800);
        const auto t0 = std::chrono::steady_clock::now();
        h.hit(l);
        require(wait_home(l, 15000), std::string(h.name) + ": ends");
        const double ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 1000.0;
        sleep_ms(150);
        h.undo();
        const R14LinkStatus st = l.status();
        const r14wire::Seek6End& e = st.seek6_end;
        require(st.home_op == "failed" && e.ok && e.res == r14home::R_FAULT && e.reason == h.reason && e.rebased == 0, std::string(h.name) + ": " + st.seek6_end_line + " / " + st.home_op_msg);
        for (int a = 0; a < 6; ++a) require(e.rs[a] == r14home::R_FAULT, std::string(h.name) + ": every axis FAULT");
        require(ms < 1000, std::string(h.name) + ": ended at once (" + std::to_string(ms) + " ms)");
        l.close();
        require(keeps_after(log, "COM:SEEK6 11 ", 0.1) == 0, std::string(h.name) + ": no COM:KEEP in the seek");
        if (!strcmp(h.name, "stop")) require(index_of(tx_lines(log, nullptr), "COM:STOP") > index_of(tx_lines(log, nullptr), "COM:SEEK6 11 "), "COM:STOP after the seek6 line");
        printf("  homing=40 %s: %s, the action ended in %.0f ms, no KEEP in the seek\n", h.name, e.reason.c_str(), ms);
    }
    // 3. The link lost mid-seek (the board says nothing): the action ends failed LINK_LOST, plainly, and nothing more is sent (no COM:STOP);
    //    the board finishes the seek by itself: once it answers again, COM:SEEK6? says DONE OK, all six homed.
    halls6();
    {
        const std::string log = "r14-home40-linklost.log";
        R14Link l; open39(l, log, "40"); cal6(l);
        require(l.homeAll(req6(), err), "home all: " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        sleep_ms(300);
        r14_sim_mute(true);
        const auto t0 = std::chrono::steady_clock::now();
        require(wait_home(l, 10000), "link lost: ends");
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const R14LinkStatus st = l.status();
        require(st.home_op == "failed" && st.home_op_msg.find("LINK_LOST") == 0 && st.home_op_msg.find("finishes it by itself") != std::string::npos, "LINK_LOST said plainly: " + st.home_op_msg);
        require(secs > R14Link::kSeekLinkLostMs / 1000.0 - 0.3 && secs < R14Link::kSeekLinkLostMs / 1000.0 + 2.0, "after " + std::to_string(secs) + " s");
        l.flushLog();
        require(tx_none(log, "COM:STOP"), "no COM:STOP on a lost link");
        sleep_ms(3000);   // the simulated board runs on, unheard (it steps on every read of the link thread)
        r14_sim_mute(false);
        R14LinkStatus s2 = read6(l);
        for (int i = 0; i < 60 && s2.seek6.state != "DONE"; ++i) { sleep_ms(1000); s2 = read6(l); }
        require(s2.seek6.state == "DONE" && s2.seek6.res == r14home::R_OK && s2.seek6.homed == 0x3f, "the board finished by itself: " + s2.seek6_board);
        l.close();
        require(keeps_after(log, "COM:SEEK6 11 ", 0.1) == 0, "no COM:KEEP in the seek");
        printf("  homing=40 link lost: LINK_LOST after %.1f s, no COM:STOP; the board finished by itself (homed 0x%02x)\n", secs, s2.seek6.homed);
    }
}

// ── APP41, build 41 (homing=41 seek_keep_ms=0 keep_ms=0): no heartbeat at all ──
// No heartbeat, also in a game; no game data, no movement; when data returns the board ramps in without a jerk. Against a homing=41 board the app sends no COM:KEEP in any phase and never stops a run on a data gap;
// the simulated board holds the last pose on RAW silence (eng 5 HOLD) and rejoins with the engagement cross-fade (r14::Ease over
// in_ms: speed <= 2/T, acceleration <= 4/T^2 of the blend). Stops: r14_stop, r14_estop, the E-stop chain, a drive alarm, a field loss.
// A game feed at 100 Hz (the plugin's 10 ms clock runs on through a hole: a hole in the delivery, not a game restart).
struct Feeder41 {
    R14Link& l; std::atomic<int> mode{0}; std::atomic<bool> quit{false}; std::atomic<float> pct{0}; std::thread th; uint64_t seq = 0, src = 0;
    explicit Feeder41(R14Link& k) : l(k) { th = std::thread([this] { run(); }); }
    ~Feeder41() { quit.store(true); if (th.joinable()) th.join(); }
    void run() {
        auto next = std::chrono::steady_clock::now();
        while (!quit.load()) {
            next += std::chrono::milliseconds(10); src += 10000;
            if (mode.load()) {
                R14Sample s; s.seq = ++seq; s.has_src = true; s.src_us = src; s.t_host_s = R14Link::qpcSeconds();
                const float v = pct.load(); for (int i = 0; i < 6; ++i) s.pct[i] = v;
                l.push(s);
            }
            std::this_thread::sleep_until(next);
        }
    }
};
// Open a simulated homing=<tag> board, calibrate, home all six, and start a six-axis LIVE game stream.
static void stream41_start(R14Link& l, const std::string& log, const char* tag) {
    std::string err;
    open39(l, log, tag); cal6(l);
    const R14LinkStatus st = do_all(l, req6());
    require(st.home_op == "ok" && st.seek6_end.rebased == 0x3f, std::string("home all (") + tag + "): " + st.home_op_msg);
    wait_home_state(l, 0x3f, 0, nullptr);
    sleep_ms(1200);   // a COM:AXES? newer than 1.5 s (the live6 arm needs one; none is asked while homing)
    l.setGate(true);
    require(l.arm(err), std::string("game start (") + tag + "): " + err);
    require(wait_state(l, "STREAMING", 5000), std::string("streams (") + tag + "): " + l.status().state + " " + l.status().why);
}
// Watch the link for ms: every state seen goes into seen.
static void watch(R14Link& l, int ms, std::vector<std::string>& seen) {
    for (int i = 0; i < ms; i += 10) {
        const std::string s = l.status().state;
        if (std::find(seen.begin(), seen.end(), s) == seen.end()) seen.push_back(s);
        sleep_ms(10);
    }
}
static std::string join(const std::vector<std::string>& v) { std::string o; for (const auto& s : v) o += (o.empty() ? "" : ",") + s; return o; }
static void six41() {
    std::string err;
    r14_sim_nvs_clear();
    // Wire: keep_ms=0 / homing=41 is no lease anywhere; homing=41 is taken wherever 39 / 40 are; 39 / 40 lines unchanged.
    const std::string b41 = "BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=41 seek_keep_ms=0 keep_ms=0 opt=1 ble=0";
    const std::string b40 = "BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=40 seek_keep_ms=0 opt=1 ble=0";
    const std::string b39 = "BUILD:rev=11 build=37 commit=abc mark=b gear=1 limit_md=60000 net=0 homing=39 opt=1 ble=0";
    require(r14wire::build_homing_tag(b41) == "41" && r14wire::homing_tag_num("41") == 41 && r14wire::homing6_tag("41"), "homing=41 has COM:SEEK6");
    require(r14wire::seek_no_lease(b41) && r14wire::no_host_lease(b41) && !r14wire::no_host_lease(b40) && !r14wire::no_host_lease(b39), "no lease anywhere on 41 only");
    require(r14wire::no_host_lease("BUILD:rev=11 build=37 homing=41") && r14wire::no_host_lease("BUILD:rev=11 build=37 homing=42 keep_ms=0") &&
            !r14wire::no_host_lease("BUILD:rev=11 build=37 homing=41 keep_ms=250") && r14wire::field_num(b41, "keep_ms", -1) == 0 &&
            r14wire::field_num(b40, "keep_ms", -1) == -1, "keep_ms= decides, seek_keep_ms= is not keep_ms=");
    {R14Link l; open39(l, "r14-home41-caps.log", "41");
     const R14LinkStatus s = l.status();
     require(s.home6_caps && s.homing_tag == "41" && s.no_lease && s.keep_ms == 0 && s.seek_no_lease && s.seek_keep_ms == 0, "homing=41 caps, no lease: " + s.build_line);
     l.close();}
    {R14Link l; open39(l, "r14-home41-caps40.log", "40");
     const R14LinkStatus s = l.status();
     require(s.home6_caps && !s.no_lease && s.keep_ms == -1 && s.seek_no_lease, "homing=40: lease outside a seek as before");
     l.close();}

    // b. Home all six with the heartbeat thread held 2 s and the board taking no KEEP: it completes, no COM:KEEP at all (not in the arm).
    halls6();
    {
        const std::string log = "r14-home41-all.log";
        R14Link l; open39(l, log, "41"); cal6(l);
        r14_sim_keep_ignore(true);
        require(l.homeAll(req6(), err), "home all: " + err);
        r14_test_keep_stall_ms(2000);
        const auto t0 = std::chrono::steady_clock::now();
        require(wait_home(l, 90000), "ends");
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        r14_sim_keep_ignore(false); r14_test_keep_stall_ms(0);
        sleep_ms(30);
        const R14LinkStatus st = l.status();
        require(st.home_op == "ok" && st.seek6_end.ok && st.seek6_end.good() && st.seek6_end.rebased == 0x3f, "six homed: " + st.home_op_msg);
        require(st.keep_stall_stops == 0 && st.keep_thread_sent == 0 && st.tx_keep == 0, "no heartbeat thread KEEP, no stall stop");
        l.close();
        require(tx_none(log, "COM:KEEP"), "no COM:KEEP at all (arm included)");
        require(tx_none(log, "COM:STOP"), "no COM:STOP");
        printf("  homing=41: home all six in %.1f s with the heartbeat thread held 2 s; COM:KEEP sent 0\n", secs);
    }
    // c (seek). r14_home_stop, the E-stop chain, a field loss, a drive alarm end a seek at once; no COM:KEEP.
    struct Hit41 { const char* name; const char* reason; void (*hit)(R14Link&); void (*undo)(); };
    const Hit41 seek_hits[] = {
        {"stop", "STOP_OR_EXTERNAL_FAULT", [](R14Link& k) { std::string e; require(k.homeStop(e), "stop: " + e); }, [] {}},
        {"estop", "SEEK_ESTOP", [](R14Link&) { r14_sim_estop(true); }, [] { r14_sim_estop(false); }},
        {"field", "SEEK_FIELD_OR_POWER_LOST", [](R14Link&) { r14_sim_field(false); }, [] { r14_sim_field(true); }},
        {"alarm", "SEEK_DRIVE_ALARM", [](R14Link&) { r14_sim_alarm(0x08); }, [] { r14_sim_alarm(0); }},
    };
    for (const Hit41& h : seek_hits) {
        halls6();
        const std::string log = std::string("r14-home41-seek-") + h.name + ".log";
        R14Link l; open39(l, log, "41"); cal6(l);
        require(l.homeAll(req6(), err), std::string(h.name) + ": " + err);
        for (int i = 0; i < 3000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
        require(l.status().home_step == "seeking", "the run runs");
        sleep_ms(800);
        const auto t0 = std::chrono::steady_clock::now();
        h.hit(l);
        require(wait_home(l, 15000), std::string(h.name) + ": ends");
        const double ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 1000.0;
        sleep_ms(150);
        h.undo();
        const R14LinkStatus st = l.status();
        const r14wire::Seek6End& e = st.seek6_end;
        require(st.home_op == "failed" && e.ok && e.res == r14home::R_FAULT && e.reason == h.reason && e.rebased == 0, std::string(h.name) + ": " + st.seek6_end_line + " / " + st.home_op_msg);
        require(ms < 1000, std::string(h.name) + ": ended at once (" + std::to_string(ms) + " ms)");
        l.close();
        require(tx_none(log, "COM:KEEP"), std::string(h.name) + ": no COM:KEEP at all");
        printf("  homing=41 seek %s: %s, the action ended in %.0f ms, no KEEP\n", h.name, e.reason.c_str(), ms);
    }

    // a. A game stream with a 2 s hole in the data: no COM:KEEP in the whole run; the board holds (eng 5, no fault, no end), the app
    //    sends no COM:STREAM STOP; when data comes back the board ramps in: no position step, speed and acceleration inside the Ease
    //    bounds (2/T and 4/T^2 times the distance from the held counts to the new pose).
    halls6();
    {
        const std::string log = "r14-live41-hole.log";
        R14Link l; stream41_start(l, log, "41");
        Feeder41 f(l);
        const float pa = 10.0f, pc = -30.0f;           // pct: counts P = pct * 1000 / 10 (the sim's identity IK): 1000 and -3000
        const double A = pa * 100.0, C = pc * 100.0;
        f.pct.store(pa); f.mode.store(1);
        std::vector<std::string> seen1, seen2, seen3;
        watch(l, 4000, seen1);                         // the start's ramp-in (in_ms 3000) and running
        const double t_hole = R14Link::qpcSeconds();
        f.mode.store(0);
        watch(l, 2000, seen2);
        const double t_back = R14Link::qpcSeconds();
        f.pct.store(pc); f.mode.store(1);
        watch(l, 4000, seen3);
        const R14LinkStatus st = l.status();
        l.flushLog();
        require(seen1.size() == 1 && seen1[0] == "STREAMING", "streams before the hole: " + join(seen1));
        for (const auto& s : seen2) require(s == "STREAMING" || s == "HOLDING", "only STREAMING / HOLDING in the hole: " + join(seen2));
        require(std::find(seen2.begin(), seen2.end(), "HOLDING") != seen2.end(), "HOLDING in the hole: " + join(seen2));
        for (const auto& s : seen3) require(s == "STREAMING" || s == "HOLDING", "streams after the hole: " + join(seen3));
        require(st.state == "STREAMING" && st.holds >= 1 && !st.board_ended, "still streaming after the hole: " + st.state + " " + st.why);
        require(tx_none(log, "COM:KEEP"), "no COM:KEEP in the run");
        require(tx_none(log, "COM:STREAM STOP") && tx_none(log, "COM:STOP"), "the app sent no stop for the hole");
        std::vector<R14SimPoseRow> rows; R14SimPoseStats ps; r14_sim_pose_trace(rows, &ps);
        require(rows.size() > 9000 && ps.in_ms == 3000 && ps.gap_ms == 100, "the board's pose stage ran: " + std::to_string(rows.size()) + " rows");
        require(ps.gaps >= 1 && ps.rejoins >= 1, "a gap and a rejoin: gaps " + std::to_string(ps.gaps) + " rejoins " + std::to_string(ps.rejoins));
        // The hold: from gap_ms + a margin after the hole began to the moment data came back, eng 5 and the counts unchanged at A.
        size_t n_hold = 0;
        for (const auto& r : rows) if (r.t > t_hole + 0.25 && r.t < t_back - 0.005) {
            ++n_hold;
            require(r.eng == 5, "eng 5 HOLD in the hole (eng " + std::to_string(r.eng) + ")");
            for (int a = 0; a < 6; ++a) require(std::fabs(r.c[a] - A) < 1e-6, "the last pose held: " + std::to_string(r.c[a]));
        }
        require(n_hold > 1500, "hold rows " + std::to_string(n_hold));
        // The ramp-in: every 1 ms step from just before the data came back to the end.
        const double T = ps.in_ms / 1000.0, D = std::fabs(C - A), vlim = 2.0 / T * D, alim = 4.0 / (T * T) * D, dt = 0.001;
        // Speed and step per 1 ms period. Acceleration over 10 ms windows: g and b are float32 on the board (and here), so a 1 ms second
        // difference carries their rounding (about 1e-7 of D = 2e-4 counts -> some 300 counts/s^2 of noise); over 10 ms that is 100x
        // smaller. r14::Ease lands on its end by dropping the speed left (at most 2 * a * dt) within one period: a window holding a
        // landing may read up to 2 x the bound (a velocity step under 4 counts/s here, a position effect under 0.004 counts); every
        // other window stays inside 4/T^2 * D (5 % for rounding).
        std::vector<double> cs; std::vector<char> land;
        double vmax = 0, stepmax = 0; int eng_end = -1; double c_end = 0;
        for (size_t k = 1; k < rows.size(); ++k) {
            if (rows[k].t < t_back - 0.05) continue;
            const double d = rows[k].c[0] - rows[k - 1].c[0];
            for (int a = 1; a < 6; ++a) require(std::fabs(rows[k].c[a] - rows[k].c[0]) < 1e-6, "every axis the same");
            stepmax = (std::max)(stepmax, std::fabs(d)); vmax = (std::max)(vmax, std::fabs(d) / dt);
            cs.push_back(rows[k].c[0]);
            land.push_back(char((rows[k].g == 1.0 && rows[k - 1].g < 1.0) || (rows[k].b == 0.0 && rows[k - 1].b > 0.0)));
            eng_end = rows[k].eng; c_end = rows[k].c[0];
        }
        const size_t n_ramp = cs.size(), W = 10; const double wt = W * dt;
        double amax = 0, amax_in = 0; size_t n_land = 0;
        for (size_t k = 0; k < n_ramp; ++k) n_land += land[k] ? 1 : 0;
        for (size_t k = 2 * W; k < n_ramp; ++k) {
            const double acc = std::fabs((cs[k] - cs[k - W]) / wt - (cs[k - W] - cs[k - 2 * W]) / wt) / wt;
            bool has_land = false; for (size_t j = k - 2 * W; j <= k; ++j) if (land[j]) has_land = true;
            amax = (std::max)(amax, acc);
            if (!has_land) amax_in = (std::max)(amax_in, acc);
        }
        require(n_ramp > 3000, "ramp rows " + std::to_string(n_ramp));
        require(vmax <= vlim * 1.001 + 1e-6, "speed " + std::to_string(vmax) + " counts/s <= 2/T*D " + std::to_string(vlim));
        require(amax_in <= alim * 1.05 + 1e-6, "acceleration (10 ms windows, no landing) " + std::to_string(amax_in) + " counts/s^2 <= 4/T^2*D " + std::to_string(alim));
        require(amax <= 2.0 * alim * 1.05 + 1e-6, "acceleration (10 ms windows with the landing) " + std::to_string(amax) + " counts/s^2 <= 2 x 4/T^2*D " + std::to_string(2 * alim));
        require(stepmax <= vlim * dt * 1.001 + 1e-6, "no position step: the largest 1 ms change " + std::to_string(stepmax) + " counts");
        require(eng_end == 2 && std::fabs(c_end - C) < 1e-3, "followed the new pose after in_ms: eng " + std::to_string(eng_end) + " counts " + std::to_string(c_end));
        printf("  homing=41 game hole 2 s: no KEEP, no stop, eng 5 held at %.0f counts (%zu ms); ramp-in to %.0f: max step %.3f counts/ms, speed %.0f <= %.0f, "
               "accel %.0f <= %.0f counts/s^2 (landing period%s %.0f, %zu landing(s)) (gaps %u rejoins %u)\n",
               A, n_hold, C, stepmax, vmax, vlim, amax_in, alim, n_land == 1 ? "" : "s", amax, n_land, ps.gaps, ps.rejoins);
        f.mode.store(0);
        l.stop();
        require(wait_state(l, "ENDED", 8000), "ordered end on r14_stop: " + l.status().state + " " + l.status().why);
        l.close();
        require(tx_none(log, "COM:KEEP") && tx_none(log, "COM:STOP"), "no COM:KEEP, no COM:STOP in the whole run");
        require(!tx_lines(log, "COM:STREAM STOP").empty(), "the ordered stop was r14_stop's");
    }
    // d (contrast, unchanged): the same 2 s hole against a homing=40 board: KEEP every 100 ms in the run and the app's ordered stop
    //    PLUGIN_SILENT after stop_after_ms (1500 ms), as before.
    halls6();
    {
        const std::string log = "r14-live40-hole.log";
        R14Link l; stream41_start(l, log, "40");
        Feeder41 f(l);
        f.pct.store(10.0f); f.mode.store(1);
        sleep_ms(1000);
        f.mode.store(0);
        require(wait_state(l, "ENDED", 6000), "homing=40: ordered end on the hole: " + l.status().state + " " + l.status().why);
        require(l.status().last_end.find("after=PLUGIN_SILENT") != std::string::npos, "PLUGIN_SILENT: " + l.status().last_end);
        l.close();
        require(tx_lines(log, "COM:KEEP ").size() >= 8, "homing=40: KEEP in the run");
        printf("  homing=40 game hole: KEEP %zu, ordered end PLUGIN_SILENT (unchanged)\n", tx_lines(log, "COM:KEEP ").size());
    }
    // c (stream). r14_stop, r14_estop (COM:STOP), the E-stop chain, a drive alarm and a field loss each end a 41 game stream at once.
    struct Stop41 { const char* name; void (*hit)(R14Link&); void (*undo)(); const char* state; };
    const Stop41 stops[] = {
        {"stop", [](R14Link& k) { k.stop(); }, [] {}, "ENDED"},
        {"estop", [](R14Link& k) { k.estop(); }, [] {}, "FAULT"},
        {"chain", [](R14Link&) { r14_sim_estop(true); }, [] { r14_sim_estop(false); }, "FAULT"},
        {"alarm", [](R14Link&) { r14_sim_alarm(0x08); }, [] { r14_sim_alarm(0); }, "FAULT"},
        {"field", [](R14Link&) { r14_sim_field(false); }, [] { r14_sim_field(true); }, "FAULT"},
    };
    for (const Stop41& h : stops) {
        halls6();
        const std::string log = std::string("r14-live41-") + h.name + ".log";
        R14Link l; stream41_start(l, log, "41");
        Feeder41 f(l);
        f.pct.store(10.0f); f.mode.store(1);
        sleep_ms(1500);
        const auto t0 = std::chrono::steady_clock::now();
        h.hit(l);
        // "At once": the link leaves STREAMING within 1 s (an ordered stop: STOPPING, then ENDED after the board's walk home).
        bool left = false;
        for (int i = 0; i < 1000 && !left; i += 2) { const std::string s = l.status().state; left = s != "STREAMING" && s != "HOLDING"; if (!left) sleep_ms(2); }
        const double ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 1000.0;
        require(left, std::string(h.name) + ": the stream ended (" + l.status().state + ")");
        require(wait_state(l, h.state, 8000), std::string(h.name) + ": " + h.state + ": " + l.status().state + " " + l.status().why);
        f.mode.store(0);
        const R14LinkStatus st = l.status();
        sleep_ms(100);
        h.undo();
        l.close();
        require(ms < 1000, std::string(h.name) + ": ended at once (" + std::to_string(ms) + " ms)");
        require(tx_none(log, "COM:KEEP"), std::string(h.name) + ": no COM:KEEP at all");
        if (!strcmp(h.name, "estop")) require(!tx_lines(log, "COM:STOP").empty(), "estop: COM:STOP sent");
        else require(tx_none(log, "COM:STOP"), std::string(h.name) + ": no COM:STOP from the app");
        printf("  homing=41 stream %s: left STREAMING in %.0f ms, %s %s\n", h.name, ms, st.state.c_str(), st.why.c_str());
    }
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    if (const char* only = getenv("R14_HOMING_ONLY")) {   // a quick rerun of one part (not used by ctest)
        try {
            if (!strcmp(only, "needs_home")) needs_home();
            else if (!strcmp(only, "six")) six();
            else if (!strcmp(only, "pcb")) pcb();
            else if (!strcmp(only, "six40")) six40();
            else if (!strcmp(only, "six41")) six41();
            else if (!strcmp(only, "stall")) stall_write();
        } catch (const std::exception& e) { printf("FAIL: %s\n", e.what()); return 1; }
        printf("%s: %ld checks passed\n", only, checks); return 0;
    }
    try {
        wire(); printf("wire ok (%ld)\n", checks); fflush(stdout);
        board(); printf("board ok (%ld)\n", checks); fflush(stdout);
        seek(); printf("seek ok (%ld)\n", checks); fflush(stdout);
        cal(); printf("cal ok (%ld)\n", checks); fflush(stdout);
        ref(); printf("ref ok (%ld)\n", checks); fflush(stdout);
        finetune(); printf("finetune ok (%ld)\n", checks); fflush(stdout);
        faults(); printf("faults ok (%ld)\n", checks); fflush(stdout);
        b36(); printf("b36 ok (%ld)\n", checks); fflush(stdout);
        six_wire(); printf("six_wire ok (%ld)\n", checks); fflush(stdout);
        six(); printf("six ok (%ld)\n", checks); fflush(stdout);
        needs_home(); printf("needs_home ok (%ld)\n", checks); fflush(stdout);
        pcb(); printf("pcb ok (%ld)\n", checks); fflush(stdout);
        six40(); printf("six40 ok (%ld)\n", checks); fflush(stdout);   // APP40
        six41(); printf("six41 ok (%ld)\n", checks); fflush(stdout);   // APP41
        stall_write(); printf("stall_write ok (%ld)\n", checks); fflush(stdout);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 homing: %ld checks passed\n", checks);
    return 0;
}
