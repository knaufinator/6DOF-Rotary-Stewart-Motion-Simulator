#pragma once
/*
 * APP37: the app side of build 37's per-axis homing seek to the Hall sensor (COM:SEEK) and the per-axis home calibration
 * (COM:HOMECAL). Pure, header-only, included by r14_wire.h; unit tested in tests/test_r14_homing.cpp. No thread, no port.
 *
 * Homing test plan: a homing test with all six motors, first one at a time to calibrate each. The sensor (NJK-5002D,
 * NPN normally closed) is at 12 o'clock, ABOVE the normal travel on purpose: homing seeks upward toward it from wherever the
 * arm is, past the 60 degree soft LIMIT (FAR). Home is per motor at the sensor itself (offset 0) or at 3 or 6 o'clock (offset
 * N counts from the sensor edge). In the app's admin Equipment window only; every action an explicit click.
 *
 * Grammar (READ-FROM-CODE t37 working tree 2026-11-27: R14Homing.h, R14CommissionModel.h seek_start / seek_tick,
 * R14Commission.cpp kinds 31 / 32, COM:SEEK? / COM:HOMECAL? / SEEK:END printers):
 *   R14:STATUS                 -> R14:iox=.. hall_nc=0xHH alarms=0xHH field_good_local=.. (R14Hardware.cpp:122). Measured on the rig:
 *                                 no magnet = CLOSED = bit 1 (LED on), magnet = OPEN = bit 0 (LED off); the sensors are
 *                                 powered only while the field is on (R14:FIELD=1): field off reads 0x00.
 *   COM:REF <token> <mask>     the seek's reference, mask exactly 1<<axis (kind 1). The app sends COM:REF in the homing
 *                                 transaction only (nowhere else: the stream's reference stays the bench tool's).
 *   COM:ARM <token>            (kind 2) -> phase ARMED (4); COM:KEEP <token> <arm_id> at >= 4 Hz for the whole seek (the app: 10 Hz).
 *   COM:SEEK <token> <arm_id> <axis> <dir +1|-1> <mode 0|1> <speed_mdps> <approach_mdps> <travel_md> <reps> <timeout_s> [FAR] [DOWN]
 *                              (kind 31, phase SEEK 12). dir is the motor's "up" (the fine edge is always taken moving up). Refusals
 *                              print SEEK:REFUSED reason=WHY (make_params: FAR_REQUIRED, NO_MAX_STEPS, CAL_GEAR_MISMATCH, NO_CALIBRATION,
 *                              CAL_DIR_MISMATCH, SPEED_RANGE, TRAVEL_RANGE, ...; then BOOKS, STATE). Every seek is bounded by the axis'
 *                              stored max steps: bound = min(travel, max_steps) about the start.
 *   Ends (never reverse on its own): measure OK back at the start 0, phase OFF (SEEK_DONE_REFERENCE_KEPT);
 *   mode 1 OK at edge + offset, re-zeroed, phase OFF (SEEK_SENSOR_REFERENCE_SET); started open: no motion, phase OFF, reference
 *   kept (START_OPEN, SEEK_START_OPEN_NO_MOTION); every other failure decelerates, stops in place and FAULTS (phase 6, reference
 *   dropped: SEEK_NO_EDGE / SEEK_MAX_STEPS / SEEK_NO_RECLOSE / SEEK_EDGE_LOST / SEEK_HOME_RANGE, and the board's own fault reasons).
 *   COM:SEEK?                  -> SEEK:seq= state= result= axis= dir= mode= far= down= reps= n= coarse= edges= edge= spread= home= pos=
 *                                 target= peak= hall=0xHH homed=0xHH travel= max_steps= bound= speed= approach= reason=
 *   SEEK:END seq= result= axis= edge= spread= edges=..|- home= rebased=0|1 peak= reason=   (unsolicited, at the end)
 *   COM:HOMECAL <axis> <offset_counts> <dir +1|-1> <clock 0|12|3|6> | <axis> OFF | <axis> MAX <counts> | SAVE | LOAD   (kind 32)
 *                              -> HOMECAL:op=set|off|save|load|max ok=0|1 why=NONE|STATE|NVS_WRITE|STORE_BAD|CAL_GEAR_DIFFERS|...
 *                              set / off / max not while the board is active (ARMED included); SAVE / LOAD in phase OFF only.
 *   COM:HOMECAL?               -> HOMECAL:stored= saved_equal= gear= set=0xHH max_set=0xHH off=.. dir=.. clk=.. max=..
 *   COM:DISARM <token> <arm_id> (kind 6): out of ARMED with the reference kept, after a seek the board refused.
 * Counts are at the gear in force: gear 1 1388.889 counts/deg, gear 2 694.444 (COM:GEAR? ppd_milli). The offset is relative to
 * the fine edge: home at the sensor (default plan, clock 0) is 0; a measure from a hand-set home that gave edge E is offset -E.
 *
 * The app sends only lines in one canonical form that the firmware's own parsers take (r14home::parse_tail / parse_cal), and
 * refuses a seek before anything moves by the firmware's own make_params (FAR_REQUIRED, NO_CALIBRATION, ...).
 */
#include "r14_b46_wire.h"   // build 46
#include "R14Homing.h"   // r14fw: the firmware's seek, request parser, calibration and store (byte copy of t37)
#include "r14_wire.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace r14wire {

using SeekReq = r14home::Request;
using HomeCal = r14home::Cal;
// FAR is Request::beyond in the header (renamed from `far`, which <windows.h> defines empty).
inline bool req_far(const SeekReq& r) { return r.beyond; }
inline void req_set_far(SeekReq& r, bool v) { r.beyond = v; }
inline bool params_far(const r14home::Params& p) { return p.beyond; }

// Request kinds and the seek phase (t37: kinds 31 / 32, Model::SEEK = 12 after STREAM = 11).
constexpr int kSeekKind = 31;
constexpr int kHomecalKind = 32;
constexpr int kSeekPhase = 12;
constexpr int kPhaseArmed = 4, kPhaseFault = 6, kPhaseOff = 0;

// The board builds that have COM:SEEK / COM:HOMECAL (owner's rule for build 37: build 37 and later).
inline bool homing_build(long long build) { return build >= 37 && build <= 99; }
// The board-side end rule (t37 Model::seek_tick): these results end in a latched FAULT in place; START_OPEN moved nothing.
// APP42: the header's own table (r14home::fault_reason, build 42); the same names as before for every result of builds 37-41, and
// SEEK_HINT_BOUND / SEEK_REFIND_LOST / SEEK_START_CHANGED for the three results build 42 appends.
inline const char* seek_fault_reason(int result) { return r14home::fault_reason(result); }

inline bool single_axis_mask(long long m) { return m == 1 || m == 2 || m == 4 || m == 8 || m == 16 || m == 32; }
inline int axis_of_mask(long long m) { for (int i = 0; i < 6; ++i) if (m == (1LL << i)) return i; return -1; }

// ── Lines the app makes (one canonical form each) ──────────────────
inline std::string ref_line(uint32_t token, int axis) {
    if (!token || axis < 0 || axis > 5) return "";
    return "COM:REF " + std::to_string((unsigned long)token) + " " + std::to_string(1 << axis);
}
inline std::string disarm_line(uint32_t token, uint32_t arm) {
    if (!token || !arm) return "";
    return "COM:DISARM " + std::to_string((unsigned long)token) + " " + std::to_string((unsigned long)arm);
}
inline std::string sdir(int d) { return d > 0 ? "+1" : "-1"; }
// The tail after token and arm id, exactly as parse_tail reads it.
inline std::string seek_tail(const SeekReq& r) {
    char b[160];
    snprintf(b, sizeof(b), "%d %s %d %ld %ld %ld %d %d%s%s%s%s", (int)r.axis, sdir(r.dir).c_str(), (int)r.mode, (long)r.speed, (long)r.approach, (long)r.travel,
             (int)r.reps, (int)r.timeout_s, r.beyond ? " FAR" : "", r.down ? " DOWN" : "", r.above ? " ABOVE" : "", r.below ? " BELOW" : "");   // APP42: BELOW last (homing=42 only); APP42b: ABOVE before it (drop=1 boards only)
    return b;
}
// "COM:SEEK 11 3 0 +1 0 10000 1000 90000 3 120 FAR DOWN" (FAR before DOWN). Empty when the firmware's parser would not take it.
inline std::string seek_line(uint32_t token, uint32_t arm, const SeekReq& r) {
    if (!token || !arm || (r.dir != 1 && r.dir != -1)) return "";
    const std::string tail = seek_tail(r);
    SeekReq back;
    if (!r14home::parse_tail(tail.c_str(), back)) return "";
    return "COM:SEEK " + std::to_string((unsigned long)token) + " " + std::to_string((unsigned long)arm) + " " + tail;
}
inline std::string homecal_set_line(int axis, int32_t offset, int dir, int clock) {
    char b[96];
    snprintf(b, sizeof(b), "%d %ld %s %d", axis, (long)offset, sdir(dir).c_str(), clock);
    r14home::CalCmd c;
    if ((dir != 1 && dir != -1) || !r14home::parse_cal(b, c) || c.op != 0) return "";
    return std::string("COM:HOMECAL ") + b;
}
inline std::string homecal_off_line(int axis) { return axis >= 0 && axis <= 5 ? "COM:HOMECAL " + std::to_string(axis) + " OFF" : ""; }
// "COM:HOMECAL 2 MAX 125000" (the axis' seek bound in counts; 0 clears). Empty when parse_cal would not take it.
inline std::string homecal_max_line(int axis, int32_t counts) {
    if (axis < 0 || axis > 5) return "";
    const std::string t = std::to_string(axis) + " MAX " + std::to_string((long)counts);
    r14home::CalCmd c;
    if (!r14home::parse_cal(t.c_str(), c) || c.op != 4) return "";
    return "COM:HOMECAL " + t;
}

// Strict decimal fields "a b" (unsigned, no sign) at p; p moves past them.
inline bool u32_tok(const char*& p, uint32_t& v) {
    while (*p == ' ') ++p;
    if (*p < '0' || *p > '9') return false;
    char* e = nullptr; const unsigned long long n = strtoull(p, &e, 10);
    if (!e || (*e && *e != ' ') || n == 0 || n > 0xffffffffULL) return false;
    v = uint32_t(n); p = e; return true;
}
// The verb guard of the homing transaction: exactly the lines above (each one the firmware's parser takes, in the app's form).
inline bool seek_line_ok(const std::string& c) {
    if (!starts(c, "COM:SEEK ")) return false;
    const char* p = c.c_str() + 9; uint32_t tok = 0, arm = 0; SeekReq r;
    if (!u32_tok(p, tok) || !u32_tok(p, arm) || *p != ' ' || !r14home::parse_tail(p + 1, r)) return false;
    return c == seek_line(tok, arm, r);
}
inline bool homecal_line_ok(const std::string& c) {
    if (c == "COM:HOMECAL?" || c == "COM:HOMECAL SAVE" || c == "COM:HOMECAL LOAD") return true;
    if (!starts(c, "COM:HOMECAL ")) return false;
    r14home::CalCmd q;
    if (!r14home::parse_cal(c.c_str() + 12, q)) return false;
    if (q.op == 1) return c == homecal_off_line(q.axis);
    if (q.op == 0) return c == homecal_set_line(q.axis, q.offset, q.dir, q.clock);
    if (q.op == 4) return c == homecal_max_line(q.axis, q.max);
    return false;
}
// APP39: COM:REF <token> <mask 1..63> (the six-at-once seek's reference: every axis of the mask).
inline std::string ref_mask_line(uint32_t token, int mask) {
    if (!token || mask < 1 || mask > 63) return "";
    return "COM:REF " + std::to_string((unsigned long)token) + " " + std::to_string(mask);
}
inline bool ref_line_ok(const std::string& c) {
    if (!starts(c, "COM:REF ")) return false;
    const char* p = c.c_str() + 8; uint32_t tok = 0, mask = 0;
    if (!u32_tok(p, tok) || !u32_tok(p, mask) || *p || mask < 1 || mask > 63) return false;
    return c == ref_mask_line(tok, int(mask));
}
// ── APP39, build 39: the six-at-once seek (COM:SEEK6, kind 33, phase SEEK6 13) ──
using Seek6Req = r14home::Request6;
constexpr int kSeek6Kind = 33;
constexpr int kSeek6Phase = 13;
// The tail after token and arm id, exactly as parse_tail6 reads it: "<mask> <mode> <speed> <approach> <travel> <reps> <timeout>
// [FAR] [DOWN [<down_mask>]]" (DOWN alone when every axis of the mask goes down first).
inline std::string seek6_tail(const Seek6Req& r) {
    char b[200];
    std::string down;
    if (r.down_mask) down = r.down_mask == r.mask ? " DOWN" : " DOWN " + std::to_string((int)r.down_mask);
    // APP42 (homing=42 only): BELOW last; alone when it is every axis of the mask outside the down mask, else BELOW <mask>.
    // APP42b (drop=1 boards only): ABOVE [<mask>] before BELOW (alone = every axis of the mask), DROP <ms> last.
    std::string above, below, drop;
    if (r.above_mask) above = r.above_mask == r.mask ? " ABOVE" : " ABOVE " + std::to_string((int)r.above_mask);
    if (r.below_mask) below = r.below_mask == (r.mask & ~r.down_mask & ~r.above_mask) ? " BELOW" : " BELOW " + std::to_string((int)r.below_mask);
    if (r.drop_ms) drop = " DROP " + std::to_string((long)r.drop_ms);
    snprintf(b, sizeof(b), "%d %d %ld %ld %ld %d %d%s%s%s%s%s", (int)r.mask, (int)r.mode, (long)r.speed, (long)r.approach, (long)r.travel, (int)r.reps, (int)r.timeout_s,
             r.beyond ? " FAR" : "", down.c_str(), above.c_str(), below.c_str(), drop.c_str());
    return b;
}
inline bool seek6_req_equal(const Seek6Req& a, const Seek6Req& b) {
    return a.mask == b.mask && a.mode == b.mode && a.speed == b.speed && a.approach == b.approach && a.travel == b.travel && a.reps == b.reps &&
           a.timeout_s == b.timeout_s && a.down_mask == b.down_mask && a.beyond == b.beyond && a.below_mask == b.below_mask &&
           a.above_mask == b.above_mask && a.drop_ms == b.drop_ms;
}
// "COM:SEEK6 11 3 63 1 3000 500 110000 1 300 FAR". Empty when the firmware's parser would not take it (or reads it differently).
inline std::string seek6_line(uint32_t token, uint32_t arm, const Seek6Req& r) {
    if (!token || !arm) return "";
    const std::string tail = seek6_tail(r);
    Seek6Req back;
    if (!r14home::parse_tail6(tail.c_str(), back) || !seek6_req_equal(back, r)) return "";
    return "COM:SEEK6 " + std::to_string((unsigned long)token) + " " + std::to_string((unsigned long)arm) + " " + tail;
}
inline bool seek6_line_ok(const std::string& c) {
    if (!starts(c, "COM:SEEK6 ")) return false;
    const char* p = c.c_str() + 10; uint32_t tok = 0, arm = 0; Seek6Req r;
    if (!u32_tok(p, tok) || !u32_tok(p, arm) || *p != ' ' || !r14home::parse_tail6(p + 1, r)) return false;
    return c == seek6_line(tok, arm, r);
}

inline bool disarm_line_ok(const std::string& c) {
    if (!starts(c, "COM:DISARM ")) return false;
    const char* p = c.c_str() + 11; uint32_t tok = 0, arm = 0;
    if (!u32_tok(p, tok) || !u32_tok(p, arm) || *p) return false;
    return c == disarm_line(tok, arm);
}
// Every line the homing transaction may send (the link adds these to its guard only while a homing step sends).
inline bool homing_line_ok(const std::string& c) {
    static const char* exact[] = {"R14:STATUS", "COM:SEEK?", "COM:SEEK6?", "COM:HOME?", "COM:STATUS", "COM:GEAR?", "COM:LIMIT?", "COM:STOP",
                                  "COM:HINT?",    // APP42: the position hints (homing=42 boards only; read-only)
                                  "COM:DROP?"};  // APP42b: the torque-drop homing state (drop=1 boards only; read-only)
    for (const char* e : exact) if (c == e) return true;
    if (starts(c, "COM:ARM ") || starts(c, "COM:KEEP ")) {
        std::vector<long long> v;
        return int_fields(c, starts(c, "COM:ARM ") ? 8 : 9, v) && v.size() == (starts(c, "COM:ARM ") ? 1u : 2u) && v[0] > 0 && v.back() > 0;
    }
    return seek_line_ok(c) || seek6_line_ok(c) || homecal_line_ok(c) || ref_line_ok(c) || disarm_line_ok(c) || b46_line_ok(c);   // build 46: the board settings
}

// ── Replies ─────────────────────────────────────────────────────────
inline bool hex_field(const std::string& line, const char* key, int& out) {
    std::string v;
    if (!field(line, key, v) || v.size() < 3 || v.compare(0, 2, "0x")) return false;
    char* e = nullptr; const long n = strtol(v.c_str() + 2, &e, 16);
    if (!e || *e || n < 0 || n > 255) return false;
    out = int(n); return true;
}
// R14:STATUS (READ-FROM-CODE t37 R14Hardware.cpp:122).
struct HallStatus {
    bool ok = false;
    int hall_nc = -1, alarms = -1, field_good = -1, field_fault = -1, fresh = -1, iox = -1, adc = -1;
    int pulse_enable = -1, torque_q_all = -1, vcc5_mv = -1, motion_qualified = -1;   // APP39 PCB status
    bool closed(int axis) const { return ok && ((hall_nc >> axis) & 1); }
};
inline HallStatus parse_r14_status(const std::string& line) {
    HallStatus h;
    if (!starts(line, "R14:iox=")) return h;
    if (!hex_field(line, "hall_nc", h.hall_nc) || !hex_field(line, "alarms", h.alarms)) return h;
    h.iox = int(field_num(line, "iox", -1)); h.adc = int(field_num(line, "adc", -1)); h.fresh = int(field_num(line, "fresh", -1));
    h.field_good = int(field_num(line, "field_good_local", -1)); h.field_fault = int(field_num(line, "field_fault", -1));
    h.pulse_enable = int(field_num(line, "pulse_enable", -1)); h.torque_q_all = int(field_num(line, "torque_q_all", -1));
    h.vcc5_mv = int(field_num(line, "vcc5_mv", -1)); h.motion_qualified = int(field_num(line, "motion_qualified", -1));
    h.ok = h.field_good == 0 || h.field_good == 1;
    return h;
}
// "e1,e2,e3" ("-" or empty: none).
inline bool csv_list(const std::string& s, std::vector<long long>& out) {
    out.clear();
    if (s.empty() || s == "-") return true;
    const char* p = s.c_str();
    while (*p) {
        char* e = nullptr; const long long n = strtoll(p, &e, 10);
        if (e == p) return false;
        out.push_back(n); p = e;
        if (*p == ',') { ++p; if (!*p) return false; } else if (*p) return false;
    }
    return out.size() <= size_t(r14home::kRepsMax);
}
inline int stage_of(const std::string& s) { for (int i = r14home::IDLE; i <= r14home::DONE; ++i) if (s == r14home::stage_name(i)) return i; return -1; }
// APP42: every result name of the header (build 42 appends HINT_BOUND, REFIND_LOST, START_CHANGED after FAULT).
inline int result_of(const std::string& s) { for (int i = r14home::R_NONE; i < r14home::R_COUNT; ++i) if (s == r14home::result_name(i)) return i; return -1; }
struct SeekStatus {
    bool ok = false;
    long long seq = -1;
    std::string state, result, reason;
    int stage = -1, res = -1, axis = -1, dir = 0, mode = -1, far_flag = -1, down = -1, reps = 0, n = 0, hall = -1, homed = -1;
    long long coarse = 0, edge = 0, spread = 0, home = 0, pos = 0, target = 0, peak = 0, travel = 0, max_steps = 0, bound = 0, speed = 0, approach = 0;
    std::vector<long long> edges;
    bool running() const { return ok && res == r14home::R_RUNNING; }
};
inline SeekStatus parse_seek_status(const std::string& line) {
    SeekStatus s;
    if (!starts(line, "SEEK:seq=")) return s;
    std::string ed;
    s.seq = field_num(line, "seq", -1);
    if (!field(line, "state", s.state) || !field(line, "result", s.result)) return s;
    field(line, "reason", s.reason);
    s.stage = stage_of(s.state); s.res = result_of(s.result);
    s.axis = int(field_num(line, "axis", -1)); s.dir = int(field_num(line, "dir", 0)); s.mode = int(field_num(line, "mode", -1));
    s.far_flag = int(field_num(line, "far", -1)); s.down = int(field_num(line, "down", -1)); s.reps = int(field_num(line, "reps", 0)); s.n = int(field_num(line, "n", 0));
    s.coarse = field_num(line, "coarse", 0); s.edge = field_num(line, "edge", 0); s.spread = field_num(line, "spread", 0);
    s.home = field_num(line, "home", 0); s.pos = field_num(line, "pos", 0); s.target = field_num(line, "target", 0); s.peak = field_num(line, "peak", 0);
    s.travel = field_num(line, "travel", 0); s.max_steps = field_num(line, "max_steps", 0); s.bound = field_num(line, "bound", 0); s.speed = field_num(line, "speed", 0); s.approach = field_num(line, "approach", 0);
    if (!hex_field(line, "hall", s.hall)) s.hall = -1;
    if (!hex_field(line, "homed", s.homed)) s.homed = -1;
    if (field(line, "edges", ed) && !csv_list(ed, s.edges)) return s;
    s.ok = s.seq >= 0 && s.stage >= 0 && s.res >= 0;
    return s;
}
struct SeekEnd {
    bool ok = false;
    long long seq = -1, edge = 0, spread = 0, home = 0, peak = 0;
    int axis = -1, res = -1, rebased = -1;
    std::string result, reason;
    std::vector<long long> edges;
    bool good() const { return ok && res == r14home::R_OK; }
    bool faulted() const { return ok && r14home::result_faults(res); }   // stopped in place, the board FAULT, the reference dropped
};
inline SeekEnd parse_seek_end(const std::string& line) {
    SeekEnd e;
    if (!starts(line, "SEEK:END ")) return e;
    std::string ed;
    e.seq = field_num(line, "seq", -1);
    if (!field(line, "result", e.result)) return e;
    field(line, "reason", e.reason);
    e.res = result_of(e.result);
    e.axis = int(field_num(line, "axis", -1)); e.edge = field_num(line, "edge", 0); e.spread = field_num(line, "spread", 0);
    e.home = field_num(line, "home", 0); e.rebased = int(field_num(line, "rebased", -1)); e.peak = field_num(line, "peak", 0);
    if (field(line, "edges", ed) && !csv_list(ed, e.edges)) return e;
    e.ok = e.seq >= 0 && e.res >= r14home::R_OK && e.axis >= 0 && e.axis < 6 && (e.rebased == 0 || e.rebased == 1);
    return e;
}
// "SEEK:REFUSED reason=FAR_REQUIRED": the reason ("" when not that line).
inline std::string parse_seek_refused(const std::string& line) {
    std::string r;
    if (!starts(line, "SEEK:REFUSED ") || !field(line, "reason", r)) return "";
    return r;
}
inline int stored_of(const std::string& s) { return s == "ok" ? r14home::OK : s == "bad" ? r14home::BAD : s == "none" ? r14home::NONE : -1; }
inline const char* stored_name(int s) { return s == r14home::OK ? "ok" : s == r14home::BAD ? "bad" : s == r14home::NONE ? "none" : "?"; }
// HOMECAL:stored=.. (COM:HOMECAL?).
struct HomeCalReply {
    bool ok = false;
    int stored = -1, saved_equal = -1, gear = -1, set = -1, max_set = -1;
    int32_t off[6] = {}, dir[6] = {}, clk[6] = {}, max[6] = {};
    // The calibration the board holds in RAM, as the firmware's Cal (for make_params on the app side).
    HomeCal cal() const {
        HomeCal c; c.gear = gear < 0 ? 0 : gear;
        for (int i = 0; i < 6; ++i) {
            if ((set >> i) & 1) { c.ax[i].set = true; c.ax[i].offset = off[i]; c.ax[i].dir = dir[i]; c.ax[i].clock = clk[i]; }
            c.max_steps[i] = max[i];
        }
        return c;
    }
};
inline HomeCalReply parse_homecal(const std::string& line) {
    HomeCalReply r;
    if (!starts(line, "HOMECAL:stored=")) return r;
    std::string st, o, d, k, m;
    if (!field(line, "stored", st) || !field(line, "off", o) || !field(line, "dir", d) || !field(line, "clk", k) || !field(line, "max", m)) return r;
    if (!hex_field(line, "set", r.set) || r.set > 63 || !hex_field(line, "max_set", r.max_set) || r.max_set > 63) return r;
    r.stored = stored_of(st); r.saved_equal = int(field_num(line, "saved_equal", -1)); r.gear = int(field_num(line, "gear", -1));
    if (!csv6(o, r.off) || !csv6(d, r.dir) || !csv6(k, r.clk) || !csv6(m, r.max)) return r;
    for (int i = 0; i < 6; ++i) if ((r.max[i] != 0) != (((r.max_set >> i) & 1) != 0) || r.max[i] < 0) return r;
    if (r.stored < 0 || (r.saved_equal != 0 && r.saved_equal != 1) || r.gear < 0 || r.gear > 2) return r;
    for (int i = 0; i < 6; ++i) if ((r.set >> i) & 1) {
        if ((r.dir[i] != 1 && r.dir[i] != -1) || !HomeCal::clock_ok(r.clk[i])) return r;
    }
    r.ok = true;
    return r;
}
// HOMECAL:op=set ok=1 why=NONE (the answer to every COM:HOMECAL command).
struct HomeCalOp { bool ok = false; std::string op, why; int taken = -1; };
inline HomeCalOp parse_homecal_op(const std::string& line) {
    HomeCalOp r;
    if (!starts(line, "HOMECAL:op=")) return r;
    if (!field(line, "op", r.op) || !field(line, "why", r.why)) return r;
    r.taken = int(field_num(line, "ok", -1));
    r.ok = (r.op == "set" || r.op == "off" || r.op == "save" || r.op == "load" || r.op == "max") && (r.taken == 0 || r.taken == 1);
    return r;
}

// ── Units ───────────────────────────────────────────────────────────
// The board's scale (COM:GEAR? ppd_milli: 1388889 at gear 1, 694444 at gear 2).
inline int gear_of_ppd(long long ppd_milli) { return ppd_milli == 1388889 ? 1 : ppd_milli == 694444 ? 2 : 0; }
inline double counts_deg(long long counts, long long ppd_milli) { return ppd_milli > 0 ? double(counts) * 1000.0 / double(ppd_milli) : 0.0; }
// Degrees to counts at the board's gear, as the firmware converts (r14home::md_counts, truncating toward 0).
inline long long deg_counts(double deg, int gear) { return (long long)r14home::md_counts((int64_t)llround(deg * 1000.0), gear); }
inline int32_t deg_milli(double deg) { return int32_t(llround(deg * 1000.0)); }
// The home offset from a measure seek's edge (counts from the start at the hand-set home): -edge; home at the sensor: 0.
inline int32_t offset_from_edge(long long edge) { return int32_t(-edge); }

// The app's check before anything moves: the firmware's own make_params at the board's gear, travel LIMIT (counts) and the
// calibration it holds (COM:HOMECAL?). nullptr: the board would take it; else the firmware's refusal name.
inline const char* seek_refusal(const SeekReq& r, int gear, int32_t limit_counts, const HomeCal& cal) {
    r14home::Params p;
    return r14home::make_params(r, gear, limit_counts, cal, p);
}
// A set / off on a copy of the board's calibration (the firmware's apply_cal): nullptr taken, else the refusal.
inline const char* homecal_refusal(const HomeCal& cal, const r14home::CalCmd& c, int gear) {
    HomeCal n = cal;
    return r14home::apply_cal(n, c, gear);
}

// APP37b (build 37b): the Equipment window's "Fine-tune home" offset range, +-5 deg from the fine edge (counts
// at the gear). Go to home (slow) stores the offset (COM:HOMECAL n off dir 0) and runs Reference from sensor; build 37b's last
// move (edge -> edge + offset) is at the approach speed.
constexpr int32_t kFinetuneMaxMd = 5000;
inline int32_t finetune_max_counts(int gear) { return (gear == 1 || gear == 2) ? int32_t(r14home::md_counts(kFinetuneMaxMd, gear)) : 0; }
inline bool finetune_offset_ok(long long off, int gear) { const int32_t m = finetune_max_counts(gear); return m > 0 && off >= -m && off <= m; }
inline int32_t finetune_clamp(long long off, int gear) { const int32_t m = finetune_max_counts(gear); return int32_t(off > m ? m : off < -m ? -m : off); }
// One seek request in the operator's units (degrees, degrees per second): the firmware's Request in command units.
inline SeekReq seek_req_deg(int axis, int dir, int mode, double speed_dps, double approach_dps, double travel_deg, int reps, int timeout_s, bool far_, bool down = false) {
    SeekReq r; r.axis = axis; r.dir = dir; r.mode = mode; r.speed = deg_milli(speed_dps); r.approach = deg_milli(approach_dps);
    r.travel = deg_milli(travel_deg); r.reps = reps; r.timeout_s = timeout_s; r.beyond = far_; r.down = down;
    return r;
}
inline std::string seek_req_text(const SeekReq& r) {
    char b[200];
    snprintf(b, sizeof(b), "axis %d dir %s mode %d (%s) speed %.3f deg/s approach %.3f deg/s travel %.3f deg reps %d timeout %d s%s%s", (int)r.axis,
             sdir(r.dir).c_str(), (int)r.mode, r.mode == 1 ? "sensor reference" : "measure", r.speed / 1000.0, r.approach / 1000.0, r.travel / 1000.0,
             (int)r.reps, (int)r.timeout_s, r.beyond ? " FAR" : "", r.down ? " DOWN (arm above home)" : "");
    std::string t = b;
    if (r.above) t += " ABOVE (arm above home)";   // APP42b
    if (r.below) t += " BELOW (arm below home)";   // APP42
    return t;
}

// The app's check before anything moves: the firmware's own make_params6 (nullptr: the board would take it; *axis the axis named).
inline const char* seek6_refusal(const Seek6Req& r, int gear, int32_t limit_counts, const HomeCal& cal, int* axis) {
    r14home::Params p[6];
    return r14home::make_params6(r, gear, limit_counts, cal, p, axis);
}
inline Seek6Req seek6_req_deg(int mask, int mode, double speed_dps, double approach_dps, double travel_deg, int reps, int timeout_s, bool far_, int down_mask) {
    Seek6Req r; r.mask = mask; r.mode = mode; r.speed = deg_milli(speed_dps); r.approach = deg_milli(approach_dps); r.travel = deg_milli(travel_deg);
    r.reps = reps; r.timeout_s = timeout_s; r.beyond = far_; r.down_mask = down_mask;
    return r;
}
inline std::string seek6_req_text(const Seek6Req& r) {
    char b[240];
    snprintf(b, sizeof(b), "mask 0x%02x mode %d (%s) speed %.3f deg/s approach %.3f deg/s travel %.3f deg reps %d timeout %d s%s down 0x%02x", (int)r.mask, (int)r.mode,
             r.mode == 1 ? "reference from sensor" : "measure", r.speed / 1000.0, r.approach / 1000.0, r.travel / 1000.0, (int)r.reps, (int)r.timeout_s,
             r.beyond ? " FAR" : "", (int)r.down_mask);
    std::string t = b;
    if (r.below_mask) { char m[32]; snprintf(m, sizeof(m), " below 0x%02x", (int)r.below_mask); t += m; }   // APP42
    if (r.above_mask) { char m[32]; snprintf(m, sizeof(m), " above 0x%02x", (int)r.above_mask); t += m; }   // APP42b
    if (r.drop_ms) t += " DROP " + std::to_string((long)r.drop_ms) + " ms (torque-drop homing)";
    return t;
}
// "a,b,c,d,e,f": six names (stage / result names or "-") or six numbers.
inline bool csv6_words(const std::string& s, std::string out[6]) {
    size_t i = 0;
    for (int k = 0; k < 6; ++k) {
        const size_t j = s.find(',', i);
        if ((k < 5) != (j != std::string::npos)) return false;
        out[k] = s.substr(i, j == std::string::npos ? std::string::npos : j - i);
        if (out[k].empty()) return false;
        i = j + 1;
    }
    return true;
}
inline bool csv6_ll(const std::string& s, long long out[6]) {
    std::string w[6];
    if (!csv6_words(s, w)) return false;
    for (int k = 0; k < 6; ++k) {
        if (w[k] == "-") { out[k] = 0; continue; }
        char* e = nullptr; out[k] = strtoll(w[k].c_str(), &e, 10);
        if (!e || *e) return false;
    }
    return true;
}
// COM:SEEK6? first line: SEEK6:seq= state=NONE|RUN|DONE result= mask= mode= far= down= done= hall= homed= fault_axis= bound= speed=
// approach= reps= reason=; second line SEEK6:AX st= res= n= edge= spread= home= pos=.
struct Seek6Status {
    bool ok = false, ax_ok = false;
    long long seq = -1, speed = 0, approach = 0;
    std::string state, result, reason;
    int res = -1, mask = -1, mode = -1, far_flag = -1, down = -1, done = -1, hall = -1, homed = -1, fault_axis = -2, reps = 0;
    int keep_ms = -1;   // APP40 (build 40): keep_ms= after reason=, the seek's host lease in ms (0: none); -1 not given (build 39)
    long long bound[6] = {};
    // Per axis (SEEK6:AX): stage / result (-1 for "-", outside the mask), approaches, edge, spread, home, count.
    int st[6] = {-1, -1, -1, -1, -1, -1}, rs[6] = {-1, -1, -1, -1, -1, -1};
    long long n[6] = {}, edge[6] = {}, spread[6] = {}, home[6] = {}, pos[6] = {};
    double ax_qpc = 0;
    bool running() const { return ok && state == "RUN"; }
};
inline int result6_of(const std::string& s) { return s == "NONE" ? r14home::R_NONE : s == "RUNNING" ? r14home::R_RUNNING : s == "OK" ? r14home::R_OK : s == "FAULT" ? r14home::R_FAULT : -1; }
inline bool parse_seek6_status(const std::string& line, Seek6Status& s) {
    if (!starts(line, "SEEK6:seq=")) return false;
    Seek6Status o;
    std::string b;
    o.seq = field_num(line, "seq", -1);
    if (!field(line, "state", o.state) || !field(line, "result", o.result) || !field(line, "bound", b)) return false;
    if (o.state != "NONE" && o.state != "RUN" && o.state != "DONE") return false;
    o.res = result6_of(o.result); if (o.res < 0) return false;
    field(line, "reason", o.reason);
    o.keep_ms = int(field_num(line, "keep_ms", -1));   // APP40
    if (!hex_field(line, "mask", o.mask) || !hex_field(line, "down", o.down) || !hex_field(line, "done", o.done) || !hex_field(line, "hall", o.hall) || !hex_field(line, "homed", o.homed)) return false;
    o.mode = int(field_num(line, "mode", -1)); o.far_flag = int(field_num(line, "far", -1)); o.fault_axis = int(field_num(line, "fault_axis", -2));
    o.speed = field_num(line, "speed", 0); o.approach = field_num(line, "approach", 0); o.reps = int(field_num(line, "reps", 0));
    if (!csv6_ll(b, o.bound) || o.seq < 0 || o.fault_axis < -1 || o.fault_axis > 5) return false;
    // The per-axis line of the previous reply stays until a new one comes.
    for (int i = 0; i < 6; ++i) { o.st[i] = s.st[i]; o.rs[i] = s.rs[i]; o.n[i] = s.n[i]; o.edge[i] = s.edge[i]; o.spread[i] = s.spread[i]; o.home[i] = s.home[i]; o.pos[i] = s.pos[i]; }
    o.ax_ok = false; o.ok = true; s = o;
    return true;
}
inline bool parse_seek6_ax(const std::string& line, Seek6Status& s) {
    if (!starts(line, "SEEK6:AX ")) return false;
    std::string st, rs, n, e, sp, h, p, w[6], v[6];
    if (!field(line, "st", st) || !field(line, "res", rs) || !field(line, "n", n) || !field(line, "edge", e) || !field(line, "spread", sp) || !field(line, "home", h) || !field(line, "pos", p)) return false;
    if (!csv6_words(st, w) || !csv6_words(rs, v)) return false;
    int a[6], b[6];
    for (int i = 0; i < 6; ++i) {
        a[i] = w[i] == "-" ? -1 : stage_of(w[i]); b[i] = v[i] == "-" ? -1 : result_of(v[i]);
        if ((w[i] != "-" && a[i] < 0) || (v[i] != "-" && b[i] < 0)) return false;
    }
    long long N[6], E[6], SP[6], H[6], P[6];
    if (!csv6_ll(n, N) || !csv6_ll(e, E) || !csv6_ll(sp, SP) || !csv6_ll(h, H) || !csv6_ll(p, P)) return false;
    for (int i = 0; i < 6; ++i) { s.st[i] = a[i]; s.rs[i] = b[i]; s.n[i] = N[i]; s.edge[i] = E[i]; s.spread[i] = SP[i]; s.home[i] = H[i]; s.pos[i] = P[i]; }
    s.ax_ok = true;
    return true;
}
// SEEK6:END seq= result=OK|FAULT mask= mode= rebased= open= fault_axis= res=.. edge=.. spread=.. home=.. peak=.. reason= (once, at the end).
struct Seek6End {
    bool ok = false;
    long long seq = -1;
    int res = -1, mask = -1, mode = -1, rebased = -1, open = -1, fault_axis = -2;
    std::string result, reason;
    int rs[6] = {-1, -1, -1, -1, -1, -1};
    long long edge[6] = {}, spread[6] = {}, home[6] = {}, peak[6] = {};
    bool good() const { return ok && res == r14home::R_OK; }
};
inline Seek6End parse_seek6_end(const std::string& line) {
    Seek6End e;
    if (!starts(line, "SEEK6:END ")) return e;
    std::string rs, ed, sp, h, pk, w[6];
    e.seq = field_num(line, "seq", -1);
    if (!field(line, "result", e.result) || !field(line, "res", rs) || !field(line, "edge", ed) || !field(line, "spread", sp) || !field(line, "home", h) || !field(line, "peak", pk)) return e;
    field(line, "reason", e.reason);
    e.res = result6_of(e.result);
    if ((e.res != r14home::R_OK && e.res != r14home::R_FAULT) || !hex_field(line, "mask", e.mask) || !hex_field(line, "rebased", e.rebased) || !hex_field(line, "open", e.open)) return e;
    e.mode = int(field_num(line, "mode", -1)); e.fault_axis = int(field_num(line, "fault_axis", -2));
    if (!csv6_words(rs, w)) return e;
    for (int i = 0; i < 6; ++i) { e.rs[i] = w[i] == "-" ? -1 : result_of(w[i]); if (w[i] != "-" && e.rs[i] < 0) return e; }
    if (!csv6_ll(ed, e.edge) || !csv6_ll(sp, e.spread) || !csv6_ll(h, e.home) || !csv6_ll(pk, e.peak)) return e;
    e.ok = e.seq >= 0 && e.mask >= 1 && e.mask <= 63 && (e.mode == 0 || e.mode == 1) && e.fault_axis >= -1 && e.fault_axis <= 5;
    return e;
}
// "SEEK6:REFUSED reason=NO_CALIBRATION axis=3": the reason ("" when not that line) and the axis (-1 the request as a whole).
inline std::string parse_seek6_refused(const std::string& line, int* axis) {
    std::string r;
    if (!starts(line, "SEEK6:REFUSED ") || !field(line, "reason", r)) return "";
    if (axis) *axis = int(field_num(line, "axis", -1));
    return r;
}
// The token of COM:BUILD? that names the homing feature set ("" none: build 37; "37b"; "39": COM:SEEK6; "40": COM:SEEK6 with no
// host lease in a seek; "41": no host lease anywhere).
inline std::string build_homing_tag(const std::string& line) { std::string v; return field(line, "homing", v) ? v : std::string(); }
// APP40: the tag as a number when it is digits only ("39" 39, "40" 40); 0 for none or a lettered tag ("37b").
inline int homing_tag_num(const std::string& tag) {
    if (tag.empty() || tag.size() > 6) return 0;
    int n = 0;
    for (char c : tag) { if (c < '0' || c > '9') return 0; n = n * 10 + (c - '0'); }
    return n;
}
// COM:SEEK6 (build 39) and every later homing build (APP40: homing=40 is taken wherever homing=39 is).
inline bool homing6_tag(const std::string& tag) { return homing_tag_num(tag) >= 39; }
// APP40: build 40 needs no host heartbeat in a seek (SEEK / SEEK6): COM:BUILD? homing=40 seek_keep_ms=0. The seek
// ends by itself (done, its travel bound, its timeout, a sensor / drive alarm / field fault, the E-stop, COM:STOP). Build 39: 250 ms.
inline bool seek_no_lease(const std::string& build_line) {
    const std::string tag = build_homing_tag(build_line);
    if (!homing6_tag(tag)) return false;
    std::string k;
    if (field(build_line, "seek_keep_ms", k)) return k == "0";
    return homing_tag_num(tag) >= 40;
}
// APP41 (build 41: no heartbeat at all, also in a game; no game data, no movement): COM:BUILD? homing=41
// seek_keep_ms=0 keep_ms=0: the board has no host lease in any phase (arming, ARMED, tracking, parking, streams pattern and LIVE,
// seeks). COM:KEEP is still taken and does nothing. keep_ms= when given decides (0: none); else homing=41 or later.
inline bool no_host_lease(const std::string& build_line) {
    std::string k;
    if (field(build_line, "keep_ms", k)) return k == "0";
    return homing_tag_num(build_homing_tag(build_line)) >= 41;
}
// APP39 needs-home (homing is required after a drive power-off and at boot; READ-FROM-CODE t39
// R14Commission.cpp): COM:HOME? -> HOME:homed=0x.. needs_home=0|1 gate=0|1 lost=<REASON> power_events=<n> refused=<n>. homed bits are
// set only by a completed sensor-reference seek; every fault that drops the reference and every power event (field / power not good,
// any drive alarm) clears them. Motion other than homing (COM:MOVE 4, REARM 10, BURST 18, STREAM 20, STREAM LIVE / LIVE6 23, the first
// TRACK / POSE / RAW of an arm 5 / 8 / 11) is refused unless homed == 0x3f: HOME:REFUSED reason=NEEDS_HOME homed=0x.. kind=<k> lost=<R>.
struct HomeState {
    bool ok = false;
    int homed = -1, needs_home = -1, gate = -1;
    std::string lost;
    long long power_events = 0, refused = 0;
    // APP42 (homing=42): torque enable continuously off now (1/0), the current off span (ms), the off span that ended at the last
    // torque-on (ms; boot counts as off), torque seen on since boot. -1: not in the line (builds 39-41).
    int torque_off = -1, ever_on = -1;
    long long off_ms = -1, last_off_ms = -1;
    bool torque_known() const { return ok && (torque_off == 0 || torque_off == 1) && off_ms >= 0 && last_off_ms >= 0 && (ever_on == 0 || ever_on == 1); }
    bool homed_all() const { return ok && needs_home == 0 && (homed & 63) == 63; }
};
inline HomeState parse_home_state(const std::string& line) {
    HomeState h;
    if (!starts(line, "HOME:homed=")) return h;
    if (!hex_field(line, "homed", h.homed) || h.homed > 63 || !field(line, "lost", h.lost)) return h;
    h.needs_home = int(field_num(line, "needs_home", -1)); h.gate = int(field_num(line, "gate", -1));
    h.power_events = field_num(line, "power_events", 0); h.refused = field_num(line, "refused", 0);
    h.torque_off = int(field_num(line, "torque_off", -1)); h.ever_on = int(field_num(line, "ever_on", -1));   // APP42
    h.off_ms = field_num(line, "off_ms", -1); h.last_off_ms = field_num(line, "last_off_ms", -1);
    h.ok = (h.needs_home == 0 || h.needs_home == 1) && (h.gate == 0 || h.gate == 1);
    return h;
}
struct HomeRefused { bool ok = false; std::string reason, lost; int homed = -1, kind = -1; };
inline HomeRefused parse_home_refused(const std::string& line) {
    HomeRefused r;
    if (!starts(line, "HOME:REFUSED ") || !field(line, "reason", r.reason)) return r;
    field(line, "lost", r.lost); hex_field(line, "homed", r.homed); r.kind = int(field_num(line, "kind", -1));
    r.ok = true;
    return r;
}

// ── APP42, build 42 (COM:BUILD? homing=42 ... hint=1): the homing start guard (READ-FROM-CODE t42 working tree 2026-12-01:
// R14Homing.h plan_start / plan_start6 / HintKeeper, R14Commission.cpp COM:HINT? / COM:HOME? / SEEK:GUARD / SEEK6:GUARD) ──
// The board decides every seek start from the Hall bit, the axis' position hint and the owner's BELOW confirmation; the app only
// passes BELOW through (an explicit owner confirmation, or the app's loaded-rig rule) and shows what the board said.
// homing=42 or later, or the hint=1 token (the guard and COM:HINT?). Builds 39-41 never get BELOW nor COM:HINT?.
inline bool guard42(const std::string& build_line) {
    std::string h;
    if (field(build_line, "hint", h) && h == "1") return homing6_tag(build_homing_tag(build_line));
    return homing_tag_num(build_homing_tag(build_line)) >= 42;
}
// COM:HINT? -> HINT:cls=<6 names> e=<6> h=<6> closed=0x.. gear=g store=none|ok|bad moving=0|1 nvs=0x.. writes=N fails=N saves=N marks=N
// plan=<6 chars TDMBUA or -> refused=0x.. refusal=<R|NONE> torque_off=0|1 off_ms=N last_off_ms=N ever_on=0|1
struct HintState {
    bool ok = false;
    int cls[6] = {};                 // r14home::HintClass (H_NONE .. H_STALE)
    long long e[6] = {}, h[6] = {};  // counts from the fine edge / from home (at gear)
    int closed = -1, gear = -1, moving = -1, nvs = -1, refused = -1, torque_off = -1, ever_on = -1;
    std::string store, plan, refusal;
    long long writes = 0, fails = 0, saves = 0, marks = 0, off_ms = -1, last_off_ms = -1;
    // The hints as the board's r14home::Hint (valid = a class other than NONE).
    void hints(r14home::Hint out[6]) const {
        for (int i = 0; i < 6; ++i) {
            out[i] = r14home::Hint{};
            if (!ok || cls[i] == r14home::H_NONE) continue;
            out[i].valid = true; out[i].cls = cls[i]; out[i].gear = gear; out[i].e = int32_t(e[i]); out[i].closed = ((closed >> i) & 1) != 0;
        }
    }
};
inline int hint_class_of(const std::string& s) { for (int c = r14home::H_NONE; c <= r14home::H_STALE; ++c) if (s == r14home::hint_class_name(c)) return c; return -1; }
inline bool parse_hint(const std::string& line, HintState& out) {
    if (!starts(line, "HINT:cls=")) return false;
    HintState s;
    std::string c, e, h, w[6];
    if (!field(line, "cls", c) || !field(line, "e", e) || !field(line, "h", h) || !csv6_words(c, w)) return false;
    for (int i = 0; i < 6; ++i) { s.cls[i] = hint_class_of(w[i]); if (s.cls[i] < 0) return false; }
    if (!csv6_ll(e, s.e) || !csv6_ll(h, s.h)) return false;
    if (!hex_field(line, "closed", s.closed) || s.closed > 63 || !hex_field(line, "nvs", s.nvs) || s.nvs > 63 || !hex_field(line, "refused", s.refused) || s.refused > 63) return false;
    s.gear = int(field_num(line, "gear", -1)); s.moving = int(field_num(line, "moving", -1));
    if (!field(line, "store", s.store) || !field(line, "plan", s.plan) || !field(line, "refusal", s.refusal) || s.plan.size() != 6) return false;
    if (s.store != "none" && s.store != "ok" && s.store != "bad") return false;
    s.writes = field_num(line, "writes", 0); s.fails = field_num(line, "fails", 0); s.saves = field_num(line, "saves", 0); s.marks = field_num(line, "marks", 0);
    s.torque_off = int(field_num(line, "torque_off", -1)); s.ever_on = int(field_num(line, "ever_on", -1));
    s.off_ms = field_num(line, "off_ms", -1); s.last_off_ms = field_num(line, "last_off_ms", -1);
    if (s.gear < 0 || s.gear > 2 || (s.moving != 0 && s.moving != 1)) return false;
    s.ok = true; out = s;
    return true;
}
// SEEK:GUARD axis=n hall=0x.. hint=<cls> [need=<counts>]   (after SEEK:REFUSED reason=<R> of a start the guard refused; nothing moved)
// APP42b: need= the down travel the refused start would have needed (ABOVE_NEEDS_CONFIRM; 0 otherwise). -1: not given (build 42).
struct GuardLine { bool ok = false; int axis = -1, hall = -1, refused = -1; std::string hint; long long need[6] = {-1, -1, -1, -1, -1, -1}; };
inline GuardLine parse_seek_guard(const std::string& line) {
    GuardLine g;
    if (!starts(line, "SEEK:GUARD ")) return g;
    g.axis = int(field_num(line, "axis", -1));
    if (!hex_field(line, "hall", g.hall) || !field(line, "hint", g.hint) || g.axis < 0 || g.axis > 5) return g;
    const long long n = field_num(line, "need", -1);
    if (n >= 0) { for (auto& x : g.need) x = 0; g.need[g.axis] = n; }
    g.refused = 1 << g.axis; g.ok = true;
    return g;
}
// SEEK6:GUARD refused=0x.. hall=0x.. [need=<6 counts>]   (after SEEK6:REFUSED reason=<R> axis=<first>)
inline GuardLine parse_seek6_guard(const std::string& line) {
    GuardLine g;
    if (!starts(line, "SEEK6:GUARD ")) return g;
    if (!hex_field(line, "refused", g.refused) || !hex_field(line, "hall", g.hall) || g.refused < 1 || g.refused > 63) return g;
    std::string n;
    if (field(line, "need", n) && !csv6_ll(n, g.need)) return g;
    for (int i = 0; i < 6; ++i) if ((g.refused >> i) & 1) { g.axis = i; break; }
    g.ok = true;
    return g;
}
// The guard's refusal names (plan_start): the app words for each.
inline bool guard_reason(const std::string& r) {
    return r == "HINT_BELOW_BUT_OPEN" || r == "CLOSED_NO_HINT" || r == "CLOSED_HINT_STALE" || r == "CLOSED_HINT_GEAR" || r == "HINT_LEFT_MAGNET" ||
           r == "ABOVE_NEEDS_CONFIRM";
}
inline const char* guard_words(const std::string& r) {
    if (r == "CLOSED_NO_HINT") return "the sensor reads CLOSED (not in the magnet) and the board has no position hint: the arm may be below or above home. "
                                      "Check the arms by eye and confirm \"arms are below home\" (BELOW) or \"arms are above home\" (ABOVE), or use the torque-drop homing on a loaded rig";
    if (r == "CLOSED_HINT_STALE") return "the sensor reads CLOSED and the saved hint is stale (the axes moved after the last rest save): check the arms, confirm BELOW or ABOVE (or torque-drop on a loaded rig)";
    if (r == "CLOSED_HINT_GEAR") return "the sensor reads CLOSED and the hint was taken at another gear: check the arms, confirm BELOW or ABOVE";
    if (r == "HINT_LEFT_MAGNET") return "the hint was taken in the magnet but the sensor reads CLOSED now: the arm moved, which way is unknown; check it, confirm BELOW or ABOVE";
    if (r == "HINT_BELOW_BUT_OPEN") return "the hint says below the sensor edge but the sensor reads OPEN: hint and sensor disagree (a moved arm or a sensor fault); check the arm and the line";
    if (r == "ABOVE_NEEDS_CONFIRM") return "the hint says the arm is above home by more than the 10 deg the board drives down without a confirmation (need= the down travel): "
                                           "check the arm and confirm \"arms are above home\" (ABOVE), or use the torque-drop homing on a loaded rig";
    return "";
}
// The board's start plan for the request, predicted by the app with the firmware's own make_params6 + plan_start6 over the hall bits
// and hints it read just before (display only: the board decides). plan: six letters (T D M B U A, '-' outside the mask); "" and
// *why when the board would refuse (*bad its first axis, *refused every one).
inline std::string predict_plan6(const Seek6Req& r, int gear, int32_t limit_counts, const HomeCal& cal, int hall_closed, const r14home::Hint h[6],
                                 std::string* why, int* bad = nullptr, int* refused = nullptr) {
    r14home::Params p[6]; int b = -1; uint8_t rf = 0;
    if (why) why->clear();
    if (refused) *refused = 0;
    if (const char* w = r14home::make_params6(r, gear, limit_counts, cal, p, &b)) { if (why) *why = w; if (bad) *bad = b; return ""; }
    if (const char* w = r14home::plan_start6(p, uint8_t(r.mask), uint8_t(hall_closed), h, gear, cal, &b, &rf)) {
        if (why) *why = w; if (bad) *bad = b; if (refused) *refused = rf; return "";
    }
    std::string o(6, '-');
    for (int a = 0; a < 6; ++a) if ((r.mask >> a) & 1) o[size_t(a)] = r14home::plan_code(p[a].plan);
    if (bad) *bad = -1;
    return o;
}
inline std::string predict_plan(const SeekReq& r, int gear, int32_t limit_counts, const HomeCal& cal, int hall_closed, const r14home::Hint h[6], std::string* why) {
    r14home::Params p;
    if (why) why->clear();
    if (const char* w = r14home::make_params(r, gear, limit_counts, cal, p)) { if (why) *why = w; return ""; }
    const int a = r.axis;
    if (const char* w = r14home::plan_start(p, ((hall_closed >> a) & 1) != 0, h[a], gear, cal.ax[a].set ? cal.ax[a].offset : 0)) { if (why) *why = w; return ""; }
    std::string o(6, '-'); o[size_t(a)] = r14home::plan_code(p.plan);
    return o;
}

// ── APP42b, build 42b (COM:BUILD? ... hint=1 drop=1: an unconfirmed start never moves an arm down more than 5-10 degrees; with the torque released the
// arms drop to the bottom, then the torque comes back and the seek homes upward). READ-FROM-CODE t42 working tree: R14Homing.h down_cap / ABOVE /
// DROP, R14Commission.cpp drop_begin / drop_pass / COM:DROP?. ──
// The torque-drop homing and ABOVE: only to a guard board that says drop=1. A hint=1-only build 42 board never gets ABOVE nor DROP.
inline bool drop42(const std::string& build_line) {
    std::string d;
    return guard42(build_line) && field(build_line, "drop", d) && d == "1";
}
constexpr int kDropDefaultMs = 3000;
// DROP:PHASE seq=n state=<S>  /  DROP:END seq=n result=HOMED|FAIL [reason=<R>] closed=0x.. open=0x..  /
// COM:DROP? -> DROP:seq=n state=IDLE|DROP|DWELL|CHECK|ENERGISE|SETTLE|SEEK|DONE|FAIL result=<R|RUNNING|HOMED|NONE> dwell_ms=n off_ms=n
//              closed=0x.. open=0x.. torque=0|1 reason=<model reason>
inline bool drop_state_ok(const std::string& s) {
    static const char* const n[] = {"IDLE", "DROP", "DWELL", "CHECK", "ENERGISE", "SETTLE", "SEEK", "DONE", "FAIL"};
    for (const char* x : n) if (s == x) return true;
    return false;
}
struct DropStatus {
    bool ok = false;
    long long seq = -1, dwell_ms = 0, off_ms = 0;
    std::string state, result, reason;
    int closed = -1, open = -1, torque = -1;
    bool busy() const { return ok && (state == "DROP" || state == "DWELL" || state == "CHECK" || state == "ENERGISE" || state == "SETTLE"); }
    bool running() const { return ok && (busy() || state == "SEEK"); }
};
inline bool parse_drop_status(const std::string& line, DropStatus& out) {
    if (!starts(line, "DROP:seq=")) return false;
    DropStatus s;
    s.seq = field_num(line, "seq", -1);
    if (!field(line, "state", s.state) || !drop_state_ok(s.state) || !field(line, "result", s.result)) return false;
    field(line, "reason", s.reason);
    s.dwell_ms = field_num(line, "dwell_ms", 0); s.off_ms = field_num(line, "off_ms", 0); s.torque = int(field_num(line, "torque", -1));
    if (!hex_field(line, "closed", s.closed) || !hex_field(line, "open", s.open) || s.seq < 0) return false;
    s.ok = true; out = s;
    return true;
}
struct DropEnd { bool ok = false, homed = false; long long seq = -1; std::string result, reason; int closed = -1, open = -1; };
inline DropEnd parse_drop_end(const std::string& line) {
    DropEnd e;
    if (!starts(line, "DROP:END ")) return e;
    e.seq = field_num(line, "seq", -1);
    if (!field(line, "result", e.result) || (e.result != "HOMED" && e.result != "FAIL")) return e;
    field(line, "reason", e.reason);
    hex_field(line, "closed", e.closed); hex_field(line, "open", e.open);
    e.homed = e.result == "HOMED"; e.ok = e.seq >= 0;
    return e;
}
inline std::string parse_drop_phase(const std::string& line) {
    std::string s;
    if (!starts(line, "DROP:PHASE ") || !field(line, "state", s) || !drop_state_ok(s)) return "";
    return s;
}

// The rig-load setting (APP42b: required, no default). unset: a CLOSED start needs an explicit BELOW / ABOVE;
// unloaded: never DROP, no automatic BELOW; loaded: "Home" uses the torque-drop homing unless the plain start is safe (see decide42).
enum RigLoad { RL_UNSET = 0, RL_UNLOADED = 1, RL_LOADED = 2 };
inline const char* rig_load_name(int v) { return v == RL_UNLOADED ? "unloaded" : v == RL_LOADED ? "loaded" : "unset"; }
inline int rig_load_of(const std::string& s) { return s == "unloaded" ? RL_UNLOADED : s == "loaded" ? RL_LOADED : s == "unset" ? RL_UNSET : -1; }
// What the caller asked (the control API / UI). explicit_args: any of below / above / down / drop was given (they always win).
struct HomeAsk {
    int mask = 63, down_mask = 0, below_mask = 0, above_mask = 0, drop_ms = 0;
    bool explicit_args = false, six = true;
};
// The app's decision for one homing request on a guard board, from the pre-reads (R14:STATUS hall, COM:HOME? torque, the plain
// start's predicted plan: plain_all_u = the board's plan for the request without any confirmation is U on every axis of the mask).
struct HomeDecision {
    bool refuse = false; std::string why, words;   // the app refuses before COM:REF (nothing sent that moves)
    int below_mask = 0, above_mask = 0, drop_ms = 0;
    std::string source = "none";   // owner | rig_load=loaded (drop) | rig_load=loaded (fell, torque off) | rig_load=loaded (hints below) | none
    std::string note;
    long long off_used_ms = -1;
};
inline HomeDecision decide42(const HomeAsk& a, int rig_load, bool drop_caps, long long dwell_ms, const HomeState& hs, bool home_fresh,
                             int hall_closed, bool hall_ok, bool plain_all_u) {
    HomeDecision d;
    char b[260];
    const int m = a.mask & 63;
    const bool all_closed = hall_ok && (hall_closed & m) == m, any_closed = hall_ok && (hall_closed & m) != 0;
    int above = a.above_mask & m, below = a.below_mask & m & ~a.down_mask & ~above, drop = a.drop_ms;
    if (!drop_caps && (above || drop)) {
        if (drop) { d.refuse = true; d.why = "DROP_NOT_SUPPORTED"; d.words = "the board's COM:BUILD? has no drop=1 (torque-drop homing needs build 42b); nothing sent"; return d; }
        d.note = "ABOVE not sent: the board has no drop=1 (build 42 hint=1 only); ";
        above = 0;
    }
    if (drop) {
        if (!a.six || m != 63) { d.refuse = true; d.why = "DROP_NEEDS_ALL_SIX"; d.words = "the R14 has one torque latch for all six: the torque-drop homing needs mask 63"; return d; }
        if (rig_load != RL_LOADED) {
            d.refuse = true; d.why = "DROP_NEEDS_LOADED";
            d.words = std::string("the torque-drop homing only with rig_load=loaded (an unloaded arm does not fall; rig_load is ") + rig_load_name(rig_load) + ")"; return d;
        }
        if (drop < r14home::kDropMinMs || drop > r14home::kDropMaxMs) { d.refuse = true; d.why = "DROP_MS_RANGE"; d.words = "drop_ms 1000..10000"; return d; }
        d.drop_ms = drop; d.source = "owner";
        snprintf(b, sizeof(b), "torque-drop homing asked (DROP %d ms)", drop); d.note += b; return d;
    }
    if (below || above) {
        d.below_mask = below; d.above_mask = above; d.source = "owner";
        snprintf(b, sizeof(b), "owner confirmed: BELOW 0x%02x ABOVE 0x%02x", below, above); d.note += b;
        if (rig_load == RL_UNSET && (hall_closed & m & ~below & ~above & ~a.down_mask) && hall_ok) {
            d.refuse = true; d.why = "RIG_LOAD_UNSET";
            snprintf(b, sizeof(b), "rig_load is not set and axes 0x%02x read CLOSED without a BELOW / ABOVE confirmation: choose rig_load (unloaded / loaded) or confirm every CLOSED axis",
                     hall_closed & m & ~below & ~above & ~a.down_mask);
            d.words = b;
        }
        return d;
    }
    if (rig_load == RL_UNSET) {
        if (!hall_ok) { d.refuse = true; d.why = "HALL_NOT_READ"; d.words = "no valid R14:STATUS: the start cannot be judged"; return d; }
        if (any_closed && (hall_closed & m & ~a.down_mask)) {
            d.refuse = true; d.why = "RIG_LOAD_UNSET";
            snprintf(b, sizeof(b), "rig_load is not set (unloaded / loaded) and axes 0x%02x read CLOSED: the start is ambiguous (below or above home). "
                     "Choose rig_load, or confirm BELOW / ABOVE for this homing", hall_closed & m & ~a.down_mask);
            d.words = b; return d;
        }
        d.note += "rig_load unset: every axis to home reads OPEN (or DOWN): the board's capped start"; return d;
    }
    if (rig_load == RL_UNLOADED || a.explicit_args) {
        d.note += std::string("rig_load=") + rig_load_name(rig_load) + (a.explicit_args ? ": the caller's own arguments" : ": no automatic confirmation"); return d;
    }
    // rig_load=loaded, a plain "Home".
    if (all_closed && plain_all_u) { d.source = "rig_load=loaded (hints below)"; d.note += "every axis CLOSED with a usable hint below its edge: the plain upward start (U)"; return d; }
    const bool tq = home_fresh && hs.torque_known() && hs.torque_off == 1;
    d.off_used_ms = tq ? hs.off_ms : -1;
    if (tq && hs.off_ms >= dwell_ms && all_closed) {
        d.below_mask = m & ~a.down_mask; d.source = "rig_load=loaded (fell, torque off)";
        snprintf(b, sizeof(b), "torque off %lld ms >= %lld ms and every axis CLOSED: the arms already fell: BELOW 0x%02x, no drop", hs.off_ms, dwell_ms, d.below_mask);
        d.note += b; return d;
    }
    if (drop_caps && a.six && m == 63) {
        d.drop_ms = kDropDefaultMs; d.source = "rig_load=loaded (drop)";
        snprintf(b, sizeof(b), "rig_load=loaded and the plain start is not safe (hall 0x%02x, torque %s): torque-drop homing DROP %d ms", hall_ok ? hall_closed : -1,
                 tq ? "off" : "on", kDropDefaultMs);
        d.note += b; return d;
    }
    d.note += !drop_caps ? "rig_load=loaded but the board has no drop=1: sent as asked (the board's guard decides)"
                         : "rig_load=loaded but the torque-drop homing needs all six (mask 63): sent as asked (the board's guard decides)";
    return d;
}

}  // namespace r14wire
