// APP39b: unit tests of the app side of
//   defaults  r14_open's default builds include 37 (motor 0 and live6); pulse enable / torque expected on only while the board drives
//             the motors (phases 4, 5, 7, 8, 10..13; torque in HELD 9), off (neutral) idle / FAULT / arming, unknown -1
//   warnings  the field off is ONE condition (FIELD_OFF; the board's field_fault=1 with the field off is not a second); FIELD_FAULT only
//             with the field on
//   build     BOARD_BUILD_NOT_EXPECTED says which builds were expected and which the board said; the field switch refused there
//   token     token 0 refused unless token_auto; token_auto takes the board's token (else 11), never arms a stream
//             (ARM_REFUSED_NO_TOKEN, nothing sent), and is refused with six / live6 / dry
//   field     setField on the simulated board through the link (what the PCB Status panel's buttons and r14_field do): R14:FIELD=0 /
//             =1 sent, the board's reply taken, R14:STATUS read until field_good_local says so; off drops homed (lost
//             FIELD_OR_POWER_LOST); home all refused FIELD_OFF with nothing moved while off; on again, home all six homes; refused
//             while HOMING, while closed, on a build not expected. R14:FIELD never passes the stream guards.
// No serial port is opened: the link runs against its simulated board ("capture:<file>"). SIMULATION / READ-FROM-CODE (t39
// R14Hardware.cpp:125, R14BoardIo.h:76, R14Commission.cpp:1711, R14CommissionModel.h Phase).
#include "r14_link.h"
#include "r14_pcb.h"
#include <algorithm>
#include <chrono>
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
static bool wait_field(R14Link& l, int ms) {
    for (int i = 0; i < ms; i += 5) { const std::string o = l.status().field_op; if (!o.empty() && o != "busy") return true; sleep_ms(5); }
    return false;
}
static std::vector<std::string> log_rows(R14Link& l, const std::string& path) {
    l.flushLog();
    std::vector<std::string> rows; FILE* f = fopen(path.c_str(), "r"); require(f != nullptr, "log " + path);
    char line[4096]; while (fgets(line, sizeof(line), f)) { std::string s(line); while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); rows.push_back(s); }
    fclose(f);
    return rows;
}
static int count_rows(const std::vector<std::string>& rows, const char* dir, const char* containing) {
    int n = 0;
    for (const auto& r : rows) if (r.find(dir) != std::string::npos && r.find(containing) != std::string::npos) ++n;
    return n;
}
static bool has_warn(const std::vector<r14pcb::Warning>& w, const char* code) {
    for (const auto& x : w) if (x.code == code) return true;
    return false;
}
static std::string warn_text(const std::vector<r14pcb::Warning>& w) { std::string o; for (const auto& x : w) o += x.code + " "; return o; }
static r14wire::HomeState wait_home_state(R14Link& l, int homed, int needs, const char* lost, int ms = 3000) {
    for (int i = 0; i < ms; i += 10) {
        const r14wire::HomeState h = l.status().home_state;
        if (h.ok && h.homed == homed && h.needs_home == needs && (!lost || h.lost == lost)) return h;
        sleep_ms(10);
    }
    require(false, "COM:HOME? homed=" + std::to_string(homed) + " needs_home=" + std::to_string(needs) + ": got " + l.status().home_line);
    return r14wire::HomeState();
}

// The PCB Status panel's own open: a status / homing open of the simulated build-37 homing=39 board.
static R14LinkConfig panel_cfg(const std::string& log) {
    R14LinkConfig c; c.token_auto = true; c.port = "capture:" + log; c.sim_build = 37; c.sim_homing = "39"; return c;
}

static void defaults() {
    R14LinkConfig d;
    require(d.expect_build == std::vector<int>({25, 26, 37}), "motor-0 default builds 25, 26, 37");
    const std::vector<int> l6 = R14LinkConfig::live6DefaultBuilds();
    require(std::find(l6.begin(), l6.end(), 37) != l6.end() && std::find(l6.begin(), l6.end(), 32) != l6.end() && l6.size() <= 8, "live6 default builds hold 32 and 37");
    require(!d.token_auto && d.token == 0, "no token by default");
    // Pulse enable / torque expected on only while the board drives the motors.
    for (long long p : {0LL, 1LL, 2LL, 3LL, 6LL}) require(r14pcb::pulse_expected(p) == 0 && r14pcb::torque_expected(p) == 0, "off is normal in phase " + std::to_string(p));
    for (long long p : {4LL, 5LL, 7LL, 8LL, 10LL, 11LL, 12LL, 13LL}) require(r14pcb::pulse_expected(p) == 1 && r14pcb::torque_expected(p) == 1, "on expected in phase " + std::to_string(p));
    require(r14pcb::torque_expected(9) == 1 && r14pcb::pulse_expected(9) == 0, "HELD: torque on, pulse not known (neutral)");
    require(r14pcb::pulse_expected(-1) == -1 && r14pcb::torque_expected(-1) == -1, "phase unknown");
}

static void warnings() {
    R14LinkStatus s; s.open = true; s.state = "READY";
    s.hall = r14wire::parse_r14_status("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x00 field_good_local=0 field_fault=1 pulse_enable=0 torque_q_all=0 vcc5_mv=5004 motion_qualified=0");
    std::vector<r14pcb::Warning> w = r14pcb::warnings(s, 0);
    require(has_warn(w, "FIELD_OFF") && !has_warn(w, "FIELD_FAULT"), "field off: one condition (the fault flag reads 1 with the field off): " + warn_text(w));
    require(r14pcb::lookup("FIELD_OFF").sev == r14pcb::WARN && std::string(r14pcb::lookup("FIELD_OFF").meaning).find("sensor power") != std::string::npos, "FIELD_OFF in words");
    s.hall = r14wire::parse_r14_status("R14:iox=1 adc=1 fresh=1 hall_nc=0x3f alarms=0x00 field_good_local=1 field_fault=1 pulse_enable=0 torque_q_all=0 vcc5_mv=5004 motion_qualified=0");
    w = r14pcb::warnings(s, 0);
    require(has_warn(w, "FIELD_FAULT") && !has_warn(w, "FIELD_OFF"), "a fault with the field on: FIELD_FAULT: " + warn_text(w));
    s.hall = r14wire::parse_r14_status("R14:iox=1 adc=1 fresh=1 hall_nc=0x3f alarms=0x00 field_good_local=1 field_fault=0 pulse_enable=0 torque_q_all=0 vcc5_mv=5004 motion_qualified=0");
    w = r14pcb::warnings(s, 0);
    require(!has_warn(w, "FIELD_FAULT") && !has_warn(w, "FIELD_OFF"), "field on, no fault: neither: " + warn_text(w));
    for (const char* c : {"ARM_REFUSED_NO_TOKEN", "ARM_REFUSED_FIELD_BUSY"}) require(r14pcb::find(c) != nullptr, std::string("table entry ") + c);
    // The stream guards never take the field lines (only the link's own switch sends them).
    for (const char* c : {"R14:FIELD=1", "R14:FIELD=0"})
        require(!r14wire::verb_allowed(c) && !r14wire::verb_allowed(c, true) && !r14wire::verb_allowed_live6(c) && !r14wire::homing_line_ok(c), std::string("guards refuse ") + c);
}

static void build_and_token() {
    std::string err;
    r14_sim_hall_reset();
    // BOARD_BUILD_NOT_EXPECTED in words: what was expected, what the board said.
    {
        const std::string log = "r14-panel-build.log";
        R14Link l; R14LinkConfig c = panel_cfg(log); c.expect_build = {38, 39};
        require(l.open(c, err), "open: " + err);
        require(wait_state(l, "READY", 4000), "READY: " + l.status().state);
        const R14LinkStatus s = l.status();
        require(s.why == "BOARD_BUILD_NOT_EXPECTED" && s.build_why.find("build 37") != std::string::npos && s.build_why.find("38,39") != std::string::npos,
                "expected vs seen: " + s.build_why);
        const std::vector<r14pcb::Warning> w = r14pcb::warnings(s, R14Link::qpcSeconds());
        bool said = false; for (const auto& x : w) if (x.code == "BOARD_BUILD_NOT_EXPECTED" && x.detail.find("build 37") != std::string::npos && x.detail.find("38,39") != std::string::npos) said = true;
        require(said, "the warning says both: " + warn_text(w));
        require(!l.setField(true, err) && err.find("expected") != std::string::npos, "field switch refused on a build not expected: " + err);
        sleep_ms(100);
        require(count_rows(log_rows(l, log), " TX ", "R14:FIELD") == 0, "nothing sent");
        l.close();
    }
    // The default builds read the current board.
    {
        R14Link l; R14LinkConfig c = panel_cfg("r14-panel-default.log");
        require(l.open(c, err), "open: " + err);
        require(wait_state(l, "READY", 4000), "READY");
        const R14LinkStatus s = l.status();
        require(s.why == "BOARD_ANSWERED" && s.build_why.empty() && s.home_caps && s.home6_caps && s.expect_builds == "25,26,37", "build 37 expected by default: " + s.why + " " + s.expect_builds);
        l.close();
    }
    // Token rules.
    {
        R14Link l; R14LinkConfig c; c.port = "capture:r14-panel-tok.log";
        require(!l.open(c, err) && err.find("token") != std::string::npos, "token 0 without token_auto refused: " + err);
        c.token_auto = true; c.token = 11;
        require(!l.open(c, err) && err.find("token_auto") != std::string::npos, "token_auto with a token refused");
        c.token = 0; c.live6 = true;
        require(!l.open(c, err) && err.find("token_auto") != std::string::npos, "token_auto with live6 refused");
        c.live6 = false; c.six = true;
        require(!l.open(c, err), "token_auto with six refused");
    }
    // token_auto: the board holds none -> 11; it never arms a stream.
    {
        const std::string log = "r14-panel-auto.log";
        R14Link l;
        require(l.open(panel_cfg(log), err), "open: " + err);
        require(wait_state(l, "READY", 4000), "READY");
        require(l.status().token == R14LinkConfig::kAutoToken && l.status().token_auto, "token 11 (the board held none): " + std::to_string(l.status().token));
        l.setGate(true);
        require(!l.arm(err), "a status open never arms");
        require(l.status().why == "ARM_REFUSED_NO_TOKEN", "why: " + l.status().why);
        sleep_ms(100);
        const std::vector<std::string> rows = log_rows(l, log);
        require(count_rows(rows, " TX ", "COM:ARM") == 0 && count_rows(rows, " TX ", "COM:STREAM") == 0, "nothing armed or streamed");
        l.close();
    }
    // token_auto takes the board's own token.
    {
        R14Link l; R14LinkConfig c = panel_cfg("r14-panel-auto7.log"); c.port = "fake"; c.allow_any_port = true; c.log_path = "r14-panel-auto7.log";
        c.port_factory = []() { return r14_open_sim(false, 7, 37, false, false, "39"); };
        require(l.open(c, err), "open: " + err);
        require(wait_state(l, "READY", 4000), "READY");
        require(l.status().token == 7, "the board's token 7: " + std::to_string(l.status().token));
        l.close();
    }
}

static void gear1(R14Link& l) {
    std::string err;
    require(l.setGear(1, false, err), "gear 1: " + err); sleep_ms(120);
    require(l.setGear(1, true, err), "gear confirm 1: " + err);
    for (int i = 0; i < 400; ++i) { const R14LinkStatus s = l.status(); if (s.gear == 1 && s.gear_confirmed == 1 && s.gear_known && s.ppd_milli == 1388889) return; sleep_ms(5); }
    require(false, "gear 1 read back");
}
static void cal6(R14Link& l) {
    std::string err;
    gear1(l);
    for (int a = 0; a < 6; ++a) {
        require(l.homecalSet(a, 0, 1, 0, err), "homecal set: " + err); require(wait_home(l, 3000) && l.status().home_op == "ok", "homecal set ends ok");
        require(l.homecalMax(a, int32_t(r14wire::deg_counts(110, 1)), err), "homecal max: " + err); require(wait_home(l, 3000) && l.status().home_op == "ok", "max ends ok");
    }
}
static r14wire::Seek6Req req6() { return r14wire::seek6_req_deg(63, 1, 20, 2, 110, 1, 120, true, 0); }

static void field() {
    std::string err;
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    const std::string log = "r14-panel-field.log";
    R14Link l;
    require(!l.setField(true, err) && err.find("not open") != std::string::npos, "closed: refused");
    require(l.open(panel_cfg(log), err), "open: " + err);
    require(wait_state(l, "READY", 4000), "READY");
    wait_home_state(l, 0, 1, "BOOT");
    cal6(l);
    // OFF: R14:FIELD=0, the reply, R14:STATUS until field_good_local=0; one warning; the board dropped homed (FIELD_OR_POWER_LOST).
    require(l.setField(false, err), "field off: " + err);
    require(l.status().field_op == "busy" && l.status().field_want == 0, "busy at once");
    require(!l.setField(true, err) && err.find("in hand") != std::string::npos, "a second switch while one is in hand refused: " + err);
    require(wait_field(l, 4000), "field off ends");
    R14LinkStatus s = l.status();
    require(s.field_op == "ok" && s.hall.field_good == 0 && s.hall.field_fault == 1, "field off: ok, field_good_local=0: " + s.field_op + " " + s.field_op_msg);
    require(s.field_op_msg.find("dropped homed") != std::string::npos, "the outcome says homed is dropped: " + s.field_op_msg);
    std::vector<r14pcb::Warning> w = r14pcb::warnings(s, R14Link::qpcSeconds());
    require(has_warn(w, "FIELD_OFF") && !has_warn(w, "FIELD_FAULT"), "one warning: " + warn_text(w));
    wait_home_state(l, 0, 1, "FIELD_OR_POWER_LOST");
    std::vector<std::string> rows = log_rows(l, log);
    require(count_rows(rows, " TX ", "R14:FIELD=0") == 1 && count_rows(rows, " RX ", "R14:FIELD request queued") == 1, "R14:FIELD=0 sent once, answered");
    // Home all while the field is off: refused by the app, nothing moves.
    require(l.homeAll(req6(), err), "home all call: " + err);
    require(wait_home(l, 5000) && l.status().home_op == "refused" && l.status().home_op_msg.find("FIELD_OFF") == 0, "home all refused FIELD_OFF: " + l.status().home_op_msg);
    rows = log_rows(l, log);
    require(count_rows(rows, " TX ", "COM:SEEK6 ") == 0 && count_rows(rows, " TX ", "COM:REF ") == 0, "nothing moved");
    // ON: field_good_local=1, no field warning; home all six homes (the token the link took).
    require(l.setField(true, err), "field on: " + err);
    require(wait_field(l, 4000), "field on ends");
    s = l.status();
    require(s.field_op == "ok" && s.hall.field_good == 1 && s.hall.field_fault == 0, "field on: ok: " + s.field_op + " " + s.field_op_msg);
    w = r14pcb::warnings(s, R14Link::qpcSeconds());
    require(!has_warn(w, "FIELD_OFF") && !has_warn(w, "FIELD_FAULT"), "no field warning: " + warn_text(w));
    require(l.homeAll(req6(), err), "home all: " + err);
    bool refused_homing = false;
    for (int i = 0; i < 2000 && !refused_homing; ++i) {
        if (l.status().state == "HOMING") { refused_homing = !l.setField(false, err) && err.find("between runs") != std::string::npos; break; }
        sleep_ms(5);
    }
    require(refused_homing, "the switch refused while HOMING: " + err);
    for (int i = 0; i < 9000 && !wait_home(l, 10); ++i) {}
    require(l.status().home_op == "ok", "home all six: " + l.status().home_op_msg);
    wait_home_state(l, 0x3f, 0, nullptr);
    require(!l.status().needs_home(), "homed");
    // OFF after homing: homed dropped again.
    require(l.setField(false, err) && wait_field(l, 4000) && l.status().field_op == "ok", "off again: " + l.status().field_op_msg);
    wait_home_state(l, 0, 1, "FIELD_OR_POWER_LOST");
    require(l.status().needs_home(), "needs home after the field off");
    l.close();
    r14_sim_hall_reset();
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        defaults(); printf("defaults ok (%ld)\n", checks); fflush(stdout);
        warnings(); printf("warnings ok (%ld)\n", checks); fflush(stdout);
        build_and_token(); printf("build_and_token ok (%ld)\n", checks); fflush(stdout);
        field(); printf("field ok (%ld)\n", checks); fflush(stdout);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 panel: %ld checks passed\n", checks);
    return 0;
}
