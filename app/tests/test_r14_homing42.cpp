// APP42 / APP42b: unit tests of the app side of build 42b's homing start guard (COM:BUILD? homing=42 seek_keep_ms=0 keep_ms=0 hint=1
// drop=1), against the simulated board only (no serial port is opened). The simulated board runs the firmware's own header
// (r14fw/R14Homing.h, byte copy of the t42 working tree): parse_tail / parse_tail6 (BELOW, ABOVE, DROP), make_params(6), plan_start /
// plan_start6 with the 10 deg down caps on the simulated Hall bits, the Seeker with the plan's up / down bounds, HintKeeper (track,
// power_event, before_motion, maybe_save, boot from the simulated NVS), the torque latch, the torque-drop homing (DROP, DWELL, CHECK,
// ENERGISE with its own COM:REF + COM:ARM, SETTLE, SEEK as BELOW), COM:HINT?, COM:DROP?, the COM:HOME? torque fields. Plants: unloaded
// (arms stay), loaded (arms fall to 0 deg with the torque off), drive ignores the release, release fails. SIMULATION / READ-FROM-CODE.
//   wire     BELOW / ABOVE / DROP tokens as the firmware parsers read them; guard need=; COM:DROP? / DROP:END / DROP:PHASE; drop42; decide42
//   unset    rig_load unset: CLOSED refused by the app (nothing sent); the owner's BELOW homes (plan B, "owner")
//   unloaded in the magnet: plan M, capped, homes; above 20 deg with a RAM hint: ABOVE_NEEDS_CONFIRM with need= (nothing moved), then
//            the owner's ABOVE: plan A, homes
//   loaded   torque off >= dwell, all CLOSED: BELOW supplied ("fell, torque off"); paused high: DROP, falls, homes; in the magnet: DROP;
//            a STALE above hint after a reboot: DROP; no app REF / ARM / KEEP inside the drop; every unconfirmed driven down move <= 10 deg
//   hazard   loaded chosen on an unloaded rig: an arm in its magnet DROP_AXIS_STILL_OPEN; arms above their magnets pass CHECK and seek
//            UP to their max steps (SEEK_MAX_STEPS, bounded); the drive ignores the release (same); the release fails (NOT_RELEASED)
//   refuse   DROP with rig_load unset / unloaded / mask 31: refused by the app, nothing sent
//   b42      a hint=1-only build 42 board never gets ABOVE / DROP / COM:DROP?
//   b41      a homing=41 board never gets BELOW / ABOVE / DROP / COM:HINT?, homes as before
#include "r14_link.h"
#include "r14_pcb.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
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
static std::vector<std::string> tx_lines(const std::string& path, const char* containing) {
    std::vector<std::string> rows, out; read_log(path, rows);
    for (const auto& r : rows) {
        const size_t k = r.find(" TX ");
        if (k == std::string::npos) continue;
        const size_t c = r.find(' ', k + 4);
        const std::string cmd = c == std::string::npos ? "" : r.substr(c + 1);
        if (!containing || cmd.find(containing) != std::string::npos) out.push_back(cmd);
    }
    return out;
}
static std::vector<std::string> rx_lines(const std::string& path, const char* containing) {
    std::vector<std::string> rows, out; read_log(path, rows);
    for (const auto& r : rows) if (r.find(" RX ") != std::string::npos && r.find(containing) != std::string::npos) out.push_back(r);
    return out;
}

static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 86 100000 4000 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
static const double kCpd1 = 500000.0 / 360.0;   // counts / deg at gear 1
static const double kEdges[6] = {53, 60, 67, 74, 81, 88};
static R14LinkConfig cfg(const std::string& log, const char* tag) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {37}; c.sim_build = 37; c.sim_homing = tag;
    c.live.max_s = 60; return c;
}
static void open_board(R14Link& l, const std::string& log, const char* tag = "42") {
    std::string err;
    require(l.open(cfg(log, tag), err), "open: " + err);
    require(wait_state(l, "READY", 4000), "READY: " + l.status().state + " " + l.status().why);
}
static void gear1(R14Link& l) {
    std::string err;
    require(l.setGear(1, false, err), "gear 1: " + err); sleep_ms(120);
    require(l.setGear(1, true, err), "gear confirm 1: " + err);
    for (int i = 0; i < 400; ++i) { const R14LinkStatus s = l.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known && s.ppd_milli == 1388889) return; sleep_ms(5); }
    require(false, "gear 1 read back");
}
static R14SimHall magnet(double center, double width, double start) { R14SimHall h; h.center_deg = center; h.width_deg = width; h.start_deg = start; return h; }
// The magnet of axis a spans [edge, edge + 10] deg; start: where the arm is at boot (0 below; a loaded plant falls to 0 anyway).
static void halls(double above_edge = -1e9) {
    r14_sim_hall_reset();
    for (int a = 0; a < 6; ++a) r14_sim_hall_set(a, magnet(kEdges[a] + 5, 10, above_edge < -1e8 ? 0 : kEdges[a] + above_edge));
}
static R14LinkStatus do_cal(R14Link& l, bool ok, const std::string& what) {
    require(ok, what + " call");
    require(wait_home(l, 3000), what + " ends");
    return l.status();
}
// Gear 1, every axis HOMECAL offset 0 dir +1 clock 0 (home at the sensor edge), max steps 110 deg (RAM).
static void cal6(R14Link& l) {
    std::string err;
    gear1(l);
    for (int a = 0; a < 6; ++a) {
        require(do_cal(l, l.homecalSet(a, 0, 1, 0, err), "homecal set").home_op == "ok", "homecal set " + std::to_string(a));
        const int32_t n = int32_t(r14wire::deg_counts(110, 1));
        require(do_cal(l, l.homecalMax(a, n, err), "homecal max").home_op == "ok", "homecal max " + std::to_string(a));
    }
}
static r14wire::Seek6Req req6(int below_mask = 0, int above_mask = 0, int drop_ms = 0, int mask = 63) {
    r14wire::Seek6Req q = r14wire::seek6_req_deg(mask, 1, 20, 2, 110, 1, 120, true, 0);
    q.below_mask = below_mask; q.above_mask = above_mask; q.drop_ms = drop_ms; return q;
}
static R14LinkStatus do_all(R14Link& l, const r14wire::Seek6Req& q, bool explicit_args, int ms = 120000) {
    std::string err;
    require(l.homeAll(q, explicit_args, err), "home all call: " + err);
    require(wait_home(l, ms), "home all ends: " + l.status().home_op + " " + l.status().home_step + " " + l.status().home_op_msg);
    sleep_ms(30);
    return l.status();
}
static R14LinkStatus wait_hint(R14Link& l, double t, int ms = 12000) {
    for (int i = 0; i < ms; i += 20) { const R14LinkStatus s = l.status(); if (s.hint.ok && s.hint_qpc > t) return s; sleep_ms(20); }
    require(false, "a fresh COM:HINT? reply"); return l.status();
}
static R14LinkStatus wait_hall(R14Link& l, int hall_nc, int ms = 4000) {
    for (int i = 0; i < ms; i += 20) { const R14LinkStatus s = l.status(); if (s.hall.ok && s.hall.hall_nc == hall_nc) return s; sleep_ms(20); }
    require(false, "hall_nc " + std::to_string(hall_nc) + ": " + l.status().hall_line); return l.status();
}
static void good6(const R14LinkStatus& st, const std::string& what) {
    const r14wire::Seek6End& e = st.seek6_end;
    require(st.home_op == "ok" && e.ok && e.good() && e.mask == 63 && e.rebased == 0x3f && e.open == 0, what + ": " + st.home_op_msg);
    for (int a = 0; a < 6; ++a) require(e.rs[a] == r14home::R_OK, what + ": axis " + std::to_string(a));
}
// The largest DRIVEN downward travel of any seek since the last reset (deg, over the six axes).
static double driven_down_deg(bool reset) { long long d[6]; r14_sim_driven_down(d, reset); long long m = 0; for (long long x : d) if (x > m) m = x; return double(m) / kCpd1; }
static void sim_defaults() { r14_sim_plant(0); r14_sim_drop_caps(true); r14_sim_field(true); r14_sim_alarm(0); r14_sim_estop(false); driven_down_deg(true); }
// From each "COM:SEEK6 ... DROP" line to its DROP:END the app sends nothing that changes state (no REF / ARM / KEEP / SEEK6 / STOP).
static void quiet_in_drop(const std::string& log) {
    std::vector<std::string> rows; read_log(log, rows);
    bool inside = false; int drops = 0;
    for (const auto& r : rows) {
        const size_t k = r.find(" TX ");
        if (k != std::string::npos) {
            const size_t c0 = r.find(' ', k + 4);
            const std::string c = c0 == std::string::npos ? "" : r.substr(c0 + 1);
            if (c.compare(0, 10, "COM:SEEK6 ") == 0 && c.find(" DROP ") != std::string::npos) { inside = true; ++drops; continue; }
            if (inside) require(c.compare(0, 8, "COM:REF ") != 0 && c.compare(0, 8, "COM:ARM ") != 0 && c.compare(0, 9, "COM:KEEP ") != 0 && c.compare(0, 10, "COM:SEEK6 ") != 0 && c != "COM:STOP",
                                "nothing but reads inside the drop: " + c);
        } else if (r.find(" RX ") != std::string::npos && r.find("DROP:END ") != std::string::npos) inside = false;
    }
    require(drops > 0, "a DROP line was sent");
}

// ── wire ─────────────────────────────────────────────────────────────
static void wire() {
    r14wire::Seek6Req q = req6();
    require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR", "no tokens: the build-39..41 line, byte for byte");
    q.below_mask = 63; require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR BELOW", "BELOW alone");
    q.below_mask = 5; require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR BELOW 5", "BELOW <mask>");
    q = req6(0, 63); require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR ABOVE", "ABOVE alone: " + r14wire::seek6_line(11, 3, q));
    q = req6(0x3c, 3); require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR ABOVE 3 BELOW", "ABOVE 3 BELOW (the rest): " + r14wire::seek6_line(11, 3, q));
    q = req6(4, 3); require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR ABOVE 3 BELOW 4", "ABOVE 3 BELOW 4");
    q = req6(1, 3); require(r14wire::seek6_line(11, 3, q).empty(), "ABOVE and BELOW on one axis: no line");
    q = req6(0, 0, 3000); require(r14wire::seek6_line(11, 3, q) == "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DROP 3000", "DROP: " + r14wire::seek6_line(11, 3, q));
    q = req6(0, 0, 999); require(r14wire::seek6_line(11, 3, q).empty(), "DROP 999: no line");
    q = req6(0, 1, 3000); require(r14wire::seek6_line(11, 3, q).empty(), "DROP with ABOVE: no line");
    for (const char* l : {"COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR ABOVE", "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DROP 3000", "COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR BELOW DROP 10000"})
        require(r14wire::seek6_line_ok(l), std::string("taken: ") + l);
    require(r14wire::homing_line_ok("COM:SEEK6 11 3 63 1 20000 2000 110000 1 120 FAR DROP 3000") && r14wire::homing_line_ok("COM:DROP?") && !r14wire::verb_allowed_live6("COM:DROP?"), "the guard takes DROP / COM:DROP?");
    r14wire::SeekReq s = r14wire::seek_req_deg(2, 1, 1, 20, 2, 110, 1, 60, true);
    s.above = true; require(r14wire::seek_line(11, 3, s) == "COM:SEEK 11 3 2 +1 1 20000 2000 110000 1 60 FAR ABOVE", "SEEK ABOVE: " + r14wire::seek_line(11, 3, s));
    s.down = true; require(r14wire::seek_line(11, 3, s) == "COM:SEEK 11 3 2 +1 1 20000 2000 110000 1 60 FAR DOWN ABOVE", "SEEK DOWN ABOVE");
    s.down = false; s.below = true; require(r14wire::seek_line(11, 3, s).empty(), "ABOVE and BELOW: no line");
    // COM:BUILD?
    const std::string b42b = "BUILD:rev=11 build=37 commit=a mark=b gear=1 limit_md=60000 net=0 homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1";
    require(r14wire::guard42(b42b) && r14wire::drop42(b42b), "drop=1 board");
    require(r14wire::guard42("BUILD:rev=11 build=37 commit=a net=0 homing=42 seek_keep_ms=0 keep_ms=0 hint=1") && !r14wire::drop42("BUILD:rev=11 build=37 commit=a net=0 homing=42 seek_keep_ms=0 keep_ms=0 hint=1"), "hint-only 42");
    require(!r14wire::drop42("BUILD:rev=11 build=37 commit=a net=0 homing=41 seek_keep_ms=0 keep_ms=0 drop=1"), "no drop on 41 even with the token");
    // Guard lines with need=; the drop lines.
    const r14wire::GuardLine g1 = r14wire::parse_seek_guard("SEEK:GUARD axis=3 hall=0x3f hint=RAM need=38888");
    require(g1.ok && g1.need[3] == 38888 && g1.need[0] == 0, "SEEK:GUARD need");
    const r14wire::GuardLine g6 = r14wire::parse_seek6_guard("SEEK6:GUARD refused=0x05 hall=0x3f need=38888,0,40000,0,0,0");
    require(g6.ok && g6.refused == 5 && g6.need[0] == 38888 && g6.need[2] == 40000, "SEEK6:GUARD need");
    require(r14wire::parse_seek6_guard("SEEK6:GUARD refused=0x05 hall=0x3f").ok && r14wire::parse_seek6_guard("SEEK6:GUARD refused=0x05 hall=0x3f").need[0] == -1, "build 42 guard line: need not given");
    r14wire::DropStatus ds;
    require(r14wire::parse_drop_status("DROP:seq=2 state=DWELL result=RUNNING dwell_ms=3000 off_ms=1200 closed=0x00 open=0x00 torque=0 reason=HOMING_DROP_TORQUE_RELEASED", ds) &&
            ds.seq == 2 && ds.state == "DWELL" && ds.busy() && ds.running() && ds.off_ms == 1200 && ds.torque == 0, "COM:DROP?");
    require(!r14wire::parse_drop_status("DROP:seq=2 state=NAP result=RUNNING dwell_ms=3000 off_ms=0 closed=0x00 open=0x00 torque=0 reason=X", ds), "an unknown state refused");
    const r14wire::DropEnd de = r14wire::parse_drop_end("DROP:END seq=2 result=FAIL reason=DROP_AXIS_STILL_OPEN closed=0x3b open=0x04");
    require(de.ok && !de.homed && de.reason == "DROP_AXIS_STILL_OPEN" && de.open == 4, "DROP:END FAIL");
    require(r14wire::parse_drop_end("DROP:END seq=3 result=HOMED closed=0x3f open=0x00").homed, "DROP:END HOMED");
    require(r14wire::parse_drop_phase("DROP:PHASE seq=3 state=ENERGISE") == "ENERGISE", "DROP:PHASE");
    require(r14wire::result_of("OPEN_NOT_CLEARED") == r14home::R_OPEN_NOT_CLEARED && !strcmp(r14wire::seek_fault_reason(r14home::R_DOWN_CAP), "SEEK_DOWN_CAP"), "42b results");
    // decide42: the rig_load table.
    r14wire::HomeState on = r14wire::parse_home_state("HOME:homed=0x00 needs_home=1 gate=1 lost=BOOT power_events=0 refused=0 torque_off=0 off_ms=0 last_off_ms=9000 ever_on=1");
    r14wire::HomeState off = r14wire::parse_home_state("HOME:homed=0x00 needs_home=1 gate=1 lost=BOOT power_events=0 refused=0 torque_off=1 off_ms=5000 last_off_ms=0 ever_on=0");
    r14wire::HomeAsk plain; plain.explicit_args = false;
    using r14wire::decide42;
    r14wire::HomeDecision d = decide42(plain, r14wire::RL_UNSET, true, 3000, off, true, 0x3f, true, false);
    require(d.refuse && d.why == "RIG_LOAD_UNSET", "unset + CLOSED: refused");
    d = decide42(plain, r14wire::RL_UNSET, true, 3000, off, true, 0x00, true, false);
    require(!d.refuse && d.source == "none" && !d.below_mask && !d.drop_ms, "unset + all OPEN: runs (capped)");
    r14wire::HomeAsk own = plain; own.explicit_args = true; own.below_mask = 63;
    d = decide42(own, r14wire::RL_UNSET, true, 3000, off, true, 0x3f, true, false);
    require(!d.refuse && d.source == "owner" && d.below_mask == 63, "unset + owner BELOW");
    own.below_mask = 0x3c; own.above_mask = 0;
    d = decide42(own, r14wire::RL_UNSET, true, 3000, off, true, 0x3f, true, false);
    require(d.refuse && d.why == "RIG_LOAD_UNSET", "unset + BELOW on part of the CLOSED axes: refused");
    d = decide42(plain, r14wire::RL_UNLOADED, true, 3000, off, true, 0x3f, true, false);
    require(!d.refuse && d.source == "none" && !d.below_mask && !d.drop_ms, "unloaded: no automatic BELOW, never DROP");
    d = decide42(plain, r14wire::RL_LOADED, true, 3000, on, true, 0x3f, true, true);
    require(!d.refuse && d.source == "rig_load=loaded (hints below)" && !d.below_mask && !d.drop_ms, "loaded (a): hints below");
    d = decide42(plain, r14wire::RL_LOADED, true, 3000, off, true, 0x3f, true, false);
    require(!d.refuse && d.source == "rig_load=loaded (fell, torque off)" && d.below_mask == 63 && !d.drop_ms, "loaded (b): fell");
    d = decide42(plain, r14wire::RL_LOADED, true, 6000, off, true, 0x3f, true, false);
    require(!d.refuse && d.source == "rig_load=loaded (drop)" && d.drop_ms == 3000, "loaded (c): dwell not met: DROP");
    d = decide42(plain, r14wire::RL_LOADED, true, 3000, on, true, 0x3b, true, false);
    require(d.source == "rig_load=loaded (drop)" && d.drop_ms == 3000, "loaded (c): one OPEN: DROP");
    r14wire::HomeAsk p31 = plain; p31.mask = 31;
    d = decide42(p31, r14wire::RL_LOADED, true, 3000, on, true, 0x1f, true, false);
    require(!d.refuse && !d.drop_ms && d.source == "none", "loaded, mask 31: no drop possible: as asked");
    d = decide42(plain, r14wire::RL_LOADED, false, 3000, on, true, 0x3f, true, false);
    require(!d.refuse && !d.drop_ms, "loaded on a board without drop=1: no DROP");
    r14wire::HomeAsk dr = plain; dr.explicit_args = true; dr.drop_ms = 3000;
    require(decide42(dr, r14wire::RL_UNLOADED, true, 3000, on, true, 0x3f, true, false).why == "DROP_NEEDS_LOADED", "explicit DROP on unloaded refused");
    require(decide42(dr, r14wire::RL_UNSET, true, 3000, on, true, 0x3f, true, false).why == "DROP_NEEDS_LOADED", "explicit DROP on unset refused");
    require(decide42(dr, r14wire::RL_LOADED, false, 3000, on, true, 0x3f, true, false).why == "DROP_NOT_SUPPORTED", "DROP to a board without drop=1 refused");
    dr.mask = 31; require(decide42(dr, r14wire::RL_LOADED, true, 3000, on, true, 0x3f, true, false).why == "DROP_NEEDS_ALL_SIX", "DROP mask 31 refused");
    dr.mask = 63; d = decide42(dr, r14wire::RL_LOADED, true, 3000, on, true, 0x3f, true, true);
    require(!d.refuse && d.source == "owner" && d.drop_ms == 3000, "explicit DROP on loaded: owner");
    r14wire::HomeAsk ab = plain; ab.explicit_args = true; ab.above_mask = 63;
    d = decide42(ab, r14wire::RL_UNLOADED, false, 3000, on, true, 0x3f, true, false);
    require(!d.refuse && d.above_mask == 0, "ABOVE not sent to a board without drop=1");
    for (const char* c : {"ABOVE_NEEDS_CONFIRM", "DROP_NEEDS_ALL_SIX", "SEEK_OPEN_NOT_CLEARED", "SEEK_DOWN_CAP", "HOMING_DROP_TORQUE_RELEASED", "DROP_TORQUE_NOT_RELEASED", "DROP_ESTOP",
                          "DROP_FIELD_OR_POWER_LOST", "DROP_DRIVE_ALARM", "DROP_INPUT_FAULT", "DROP_STOPPED", "DROP_AXIS_STILL_OPEN", "DROP_ENERGISE_FAILED", "DROP_AXIS_OPEN_AFTER_ENERGISE",
                          "DROP_SEEK_REFUSED", "RIG_LOAD_UNSET", "DROP_NEEDS_LOADED"})
        require(r14pcb::find(c) != nullptr, std::string("reason table: ") + c);
}

// ── the simulated board 42b ──────────────────────────────────────────
static const double kCapDeg = 10.0;   // no unconfirmed driven down move past this
static void unset_and_unloaded() {
    std::string err;
    r14_sim_nvs_clear(); halls(); sim_defaults();
    {   // unset: CLOSED refused by the app before COM:REF; the owner's BELOW homes.
        const std::string log = "r14-h42b-unset.log";
        R14Link l; l.setRigLoad(r14wire::RL_UNSET, 3000); open_board(l, log); cal6(l);
        require(l.status().drop42 && l.status().guard42, "drop=1 caps");
        R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "refused" && st.home_op_msg.find("RIG_LOAD_UNSET") == 0 && st.home_op_msg.find("Choose rig_load") != std::string::npos, "unset refused: " + st.home_op_msg);
        st = do_all(l, req6(63), true);
        good6(st, "unset + owner BELOW");
        require(st.below_source == "owner" && st.plan_predicted == "BBBBBB", "owner BELOW: " + st.below_source + " " + st.plan_predicted);
        require(driven_down_deg(false) <= kCapDeg, "BELOW: no driven down move past 10 deg");
        l.close();
        const std::vector<std::string> refs = tx_lines(log, "COM:REF ");
        require(refs.size() == 1, "the refused request sent no COM:REF (one COM:REF: the owner's run)");
    }
    {   // unloaded: from the magnet (plan M, capped), above 20 deg with a RAM hint (ABOVE_NEEDS_CONFIRM, then ABOVE).
        const std::string log = "r14-h42b-unloaded.log";
        R14Link l; l.setRigLoad(r14wire::RL_UNLOADED, 3000); open_board(l, log); cal6(l);
        good6(do_all(l, req6(63), true), "unloaded: first home (owner BELOW)");
        wait_hall(l, 0x00);
        driven_down_deg(true);
        R14LinkStatus st = do_all(l, req6(), false);
        good6(st, "unloaded: from the magnet");
        require(st.below_source == "none" && st.plan_predicted == "MMMMMM" && st.seek6_end.open == 0, "plan M: " + st.plan_predicted);
        const double dn = driven_down_deg(true);
        require(dn > 0.5 && dn <= 8.0 + 0.1, "the capped pass down out of the magnet: " + std::to_string(dn) + " deg (cap 8 deg)");
        for (int a = 0; a < 6; ++a) r14_sim_move(a, 20.0);
        wait_hall(l, 0x3f);
        st = do_all(l, req6(), false);
        require(st.home_op == "refused" && st.guard_reason == "ABOVE_NEEDS_CONFIRM" && st.guard.ok && st.guard.refused == 0x3f, "above unconfirmed refused: " + st.home_op_msg);
        for (int a = 0; a < 6; ++a) require(std::fabs(double(st.guard.need[a]) - 28 * kCpd1) <= 4, "need = hint 20 + backoff 3 + margin 5 deg: " + st.guard_line);
        require(driven_down_deg(false) == 0, "nothing moved");
        st = do_all(l, req6(0, 63), true);
        good6(st, "owner ABOVE");
        require(st.below_source == "owner" && st.above_mask == 63 && st.plan_predicted == "AAAAAA", "plan A with ABOVE: " + st.plan_predicted);
        for (int a = 0; a < 6; ++a) require(std::fabs(double(st.seek6_end.edge[a]) + 20 * kCpd1) <= 3.0, "down 20 deg to the edge (confirmed)");
        l.close();
        require(tx_lines(log, " ABOVE").size() == 1 && tx_lines(log, "DROP").empty() && tx_lines(log, "COM:DROP?").empty(), "ABOVE once, never DROP on unloaded");
    }
}
static void loaded() {
    r14_sim_nvs_clear(); halls(); sim_defaults(); r14_sim_plant(1);
    {   // (b) torque off since boot >= dwell, all CLOSED (fallen): BELOW supplied; then paused high: DROP; then in the magnet: DROP.
        const std::string log = "r14-h42b-loaded.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 300); open_board(l, log); cal6(l);
        sleep_ms(400);
        R14LinkStatus st = do_all(l, req6(), false);
        good6(st, "loaded (b)");
        require(st.below_source == "rig_load=loaded (fell, torque off)" && st.below_mask == 63, "fell, torque off: " + st.below_source + " / " + st.below_note);
        require(driven_down_deg(true) <= kCapDeg, "(b): no driven down move past 10 deg");
        sleep_ms(1600);   // the rest save
        for (int a = 0; a < 6; ++a) r14_sim_move(a, 20.0);   // paused high (torque latched on: the arms stay)
        wait_hall(l, 0x3f);
        st = do_all(l, req6(), false);
        good6(st, "loaded: paused high -> DROP");
        require(st.below_source == "rig_load=loaded (drop)" && st.drop_ms == 3000 && st.drop_end.ok && st.drop_end.homed, "DROP homed: " + st.home_op_msg);
        require(st.drop_phases == "DROP,DWELL,CHECK,ENERGISE,SETTLE,SEEK", "the phases: " + st.drop_phases);
        require(driven_down_deg(true) <= 3.0 + 0.5, "after the fall only the seek's BACK / GOHOME below its start: " + std::to_string(driven_down_deg(false)));
        for (int a = 0; a < 6; ++a) require(std::fabs(double(st.seek6_end.edge[a]) - kEdges[a] * kCpd1) <= 3.0, "the fall to 0 deg, then up to the edge");
        wait_hall(l, 0x00);   // at home: in the magnet
        st = do_all(l, req6(), false);
        good6(st, "loaded: in the magnet -> DROP");
        require(st.below_source == "rig_load=loaded (drop)" && st.drop_end.homed, "in the magnet: DROP: " + st.below_source);
        require(driven_down_deg(true) <= 3.5, "in the magnet: no driven down move but the seek's BACK");
        l.close();   // at once: no rest save after the drop's arm (hn_mv = 1): STALE at the next boot
        quiet_in_drop(log);
        require(rx_lines(log, "DROP:BUSY").empty(), "the app sent nothing the board had to refuse");
    }
    {   // a STALE hint after a reboot (the loaded arms fell at boot): DROP, homes.
        const std::string log = "r14-h42b-stale.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log);
        const R14LinkStatus h = wait_hint(l, 0);
        for (int a = 0; a < 6; ++a) require(h.hint.cls[a] == r14home::H_STALE, "STALE at boot: " + h.hint_line);
        cal6(l);
        const R14LinkStatus st = do_all(l, req6(), false);
        good6(st, "loaded: STALE -> DROP");
        require(st.below_source == "rig_load=loaded (drop)" && st.drop_end.homed, "STALE: DROP: " + st.below_source);
        require(driven_down_deg(true) <= 3.5, "STALE: no driven down move but the seek's BACK");
        l.close();
        quiet_in_drop(log);
    }
}
static void hazard() {
    std::string err;
    r14_sim_nvs_clear(); halls(); sim_defaults();   // unloaded plant, rig_load chosen loaded (wrong)
    {   // an arm in its magnet does not fall: DROP_AXIS_STILL_OPEN, torque stays off, nothing driven.
        const std::string log = "r14-h42b-haz-open.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log); cal6(l);
        good6(do_all(l, req6(63), true), "hazard: first home");
        wait_hall(l, 0x00);
        driven_down_deg(true);
        const R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "failed" && st.drop_end.ok && st.drop_end.reason == "DROP_AXIS_STILL_OPEN" && st.drop_end.open == 0x3f, "still open: " + st.home_op_msg);
        require(st.drop_phases == "DROP,DWELL,CHECK", "stopped at CHECK: " + st.drop_phases);
        require(driven_down_deg(false) == 0, "nothing driven");
        l.close();
    }
    {   // arms above their magnets (CLOSED) pass CHECK and seek UP: bounded by the max steps (110 deg) -> SEEK_MAX_STEPS. The hazard of
        // choosing loaded on an unloaded rig: bounded, but the arms go up to 110 deg further.
        const std::string log = "r14-h42b-haz-above.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log); cal6(l);
        good6(do_all(l, req6(63), true), "hazard: first home");
        for (int a = 0; a < 6; ++a) r14_sim_move(a, 20.0);
        wait_hall(l, 0x3f);
        const R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "failed" && st.drop_end.ok && st.drop_end.reason == "SEEK_MAX_STEPS" && st.seek6_end.ok, "up to the max steps: " + st.home_op_msg);
        for (int a = 0; a < 6; ++a) require(st.seek6_end.peak[a] <= int(r14wire::deg_counts(110, 1)) + 16, "bounded by max steps: peak " + std::to_string(st.seek6_end.peak[a]));
        require(driven_down_deg(true) <= 0.1, "never driven down");
        printf("  hazard (loaded on an unloaded rig, arms 20 deg above): DROP passed CHECK, the arms went up to their max steps (110 deg) and faulted SEEK_MAX_STEPS\n");
        l.close();
    }
    {   // the drive ignores the release (readback off, no fall): as unloaded: an arm in its magnet -> DROP_AXIS_STILL_OPEN.
        r14_sim_plant(2);
        const std::string log = "r14-h42b-haz-ignore.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log); cal6(l);
        good6(do_all(l, req6(63), true), "ignore: first home");
        wait_hall(l, 0x00);
        const R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "failed" && st.drop_end.reason == "DROP_AXIS_STILL_OPEN", "drive ignores the release: " + st.home_op_msg);
        l.close();
    }
    {   // the release fails (the readback stays on): DROP_TORQUE_NOT_RELEASED within 0.5 s.
        r14_sim_plant(3);
        const std::string log = "r14-h42b-haz-latch.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log); cal6(l);
        good6(do_all(l, req6(63), true), "release fails: first home");
        wait_hall(l, 0x00);
        const R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "failed" && st.drop_end.reason == "DROP_TORQUE_NOT_RELEASED" && st.drop_phases == "DROP,DWELL", "release fails: " + st.home_op_msg + " " + st.drop_phases);
        l.close();
    }
    r14_sim_plant(0);
    {   // explicit DROP refused by the app: rig_load unset / unloaded, mask 31 (nothing sent).
        const std::string log = "r14-h42b-refuse.log";
        R14Link l; l.setRigLoad(r14wire::RL_UNSET, 3000); open_board(l, log); cal6(l);
        R14LinkStatus st = do_all(l, req6(0, 0, 3000), true);
        require(st.home_op == "refused" && st.home_op_msg.find("DROP_NEEDS_LOADED") == 0, "unset DROP: " + st.home_op_msg);
        l.setRigLoad(r14wire::RL_UNLOADED, 3000);
        st = do_all(l, req6(0, 0, 3000), true);
        require(st.home_op == "refused" && st.home_op_msg.find("DROP_NEEDS_LOADED") == 0, "unloaded DROP: " + st.home_op_msg);
        l.setRigLoad(r14wire::RL_LOADED, 3000);
        st = do_all(l, req6(0, 0, 3000, 31), true);
        require(st.home_op == "refused" && st.home_op_msg.find("DROP_NEEDS_ALL_SIX") == 0, "mask 31 DROP: " + st.home_op_msg);
        l.close();
        require(tx_lines(log, "COM:REF ").empty() && tx_lines(log, "DROP").empty(), "nothing sent");
    }
}
static void older_boards() {
    r14_sim_nvs_clear(); halls(); sim_defaults();
    {   // a hint=1-only build 42 board: no ABOVE / DROP / COM:DROP?; the owner's ABOVE dropped; loaded plain Home: as asked (the guard refuses).
        r14_sim_drop_caps(false);
        const std::string log = "r14-h42b-b42.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 600000); open_board(l, log); cal6(l);
        require(l.status().guard42 && !l.status().drop42, "hint-only caps");
        R14LinkStatus st = do_all(l, req6(), false);
        require(st.home_op == "refused" && st.guard_reason == "CLOSED_NO_HINT", "plain Home on a hint-only board: the board's guard: " + st.home_op_msg);
        st = do_all(l, req6(0, 63), true);
        require(st.home_op == "refused" && st.above_mask == 0, "ABOVE not sent: " + st.home_op_msg);
        good6(do_all(l, req6(63), true), "hint-only: owner BELOW");
        l.close();
        require(tx_lines(log, "ABOVE").empty() && tx_lines(log, "DROP").empty(), "no ABOVE / DROP to a hint-only 42 board");
        r14_sim_drop_caps(true);
    }
    {   // a homing=41 board: no BELOW / ABOVE / DROP / COM:HINT?, homes up as before.
        const std::string log = "r14-h42b-b41.log";
        R14Link l; l.setRigLoad(r14wire::RL_LOADED, 0); open_board(l, log, "41"); cal6(l);
        require(!l.status().guard42 && !l.status().drop42 && l.status().home6_caps, "no guard on homing=41");
        R14LinkStatus st = do_all(l, req6(63, 0), true);
        good6(st, "homing=41");
        require(st.below_note.find("not sent") != std::string::npos && st.home_op_msg.find("confirmation") == std::string::npos, "dropped: " + st.below_note);
        r14wire::Seek6Req q = req6(0, 0, 3000);
        st = do_all(l, q, true);
        require(st.home_op == "refused" && st.home_op_msg.find("DROP_NOT_SUPPORTED") == 0, "DROP refused on 41: " + st.home_op_msg);
        l.close();
        const std::vector<std::string> s6 = tx_lines(log, "COM:SEEK6 11 ");
        require(s6.size() == 1 && s6[0] == "COM:SEEK6 11 1 63 1 20000 2000 110000 1 120 FAR", "the build-41 line byte for byte: " + (s6.empty() ? std::string("-") : s6[0]));
        require(tx_lines(log, "BELOW").empty() && tx_lines(log, "ABOVE").empty() && tx_lines(log, "DROP").empty() && tx_lines(log, "COM:HINT?").empty(), "nothing new to a 41 board");
    }
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        wire(); printf("wire ok (%ld)\n", checks); fflush(stdout);
        unset_and_unloaded(); printf("unset / unloaded ok (%ld)\n", checks); fflush(stdout);
        loaded(); printf("loaded ok (%ld)\n", checks); fflush(stdout);
        hazard(); printf("hazard ok (%ld)\n", checks); fflush(stdout);
        older_boards(); printf("older boards ok (%ld)\n", checks); fflush(stdout);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 homing42: %ld checks passed\n", checks);
    return 0;
}
