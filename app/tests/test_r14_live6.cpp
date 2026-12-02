// Unit tests of the six-axis LIVE output (r14_wire6.h, the live6 option of r14_link.h). No serial
// port is opened: the link runs against its simulated board ("capture:<file>") or against the
// strict fake board below (port_factory, unit tests only).
//   framing    the exact bytes of the live6 verbs (COBS 0x02 + ASCII + 0x00), the tilt lines per level
//   guard      verb_allowed_live6: what the live6 option may send and what it never sends
//   end6       STREAM:END6 parse and the count-exact judgement (x lanes, malformed lines)
//   bounds     live6_refusal, tilt_refusal, live6_setup_refusal, build_caps
//   sim        the state machine against the simulated board: builds 26/28/29, tilt on 28 and 29,
//              PADSEL alternation, a lane mismatch, polls <= 4 Hz, tilt level between runs only
//   fake       a strict fake board (the firmware grammar and order, READ-FROM-CODE build 28):
//              every frame decoded and checked, the exact COM:RAW byte stream of a fixed sample
//              sequence, KEEP gaps, refusals, the board's own end (CUE_CLIP), a lost ARM reply
#include "r14_link.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static std::string hex(const std::vector<uint8_t>& v) { std::string s; char b[4]; for (uint8_t x : v) { snprintf(b, 4, "%02x", x); s += b; } return s; }
static std::string hexs(const std::string& t) { std::string s; char b[4]; for (unsigned char x : t) { snprintf(b, 4, "%02x", x); s += b; } return s; }
static bool is(const char* r, const char* want) { return r && !strcmp(r, want); }

static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 250 100000 0 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};

static void framing() {
    r14wire::LiveBounds b;   // 10500 500000 3800 3800 0 50 60
    const std::string l = r14wire::live6_line(7, 3, false, b, 2000);
    require(l == "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000", "live6 line: " + l);
    require(r14wire::live6_line(7, 0, true, b, 2000) == "COM:STREAM LIVE DRY 7 1 10500 500000 3800 3800 0 50 60 63 2000", "live6 dry line");
    std::vector<uint8_t> f;
    require(r14wire::live6_line(7, 3, false, b, 2000, 9000) == "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000 0 9000", "live6 line with win");
    require(r14wire::frame_command(l, f), "frame live6");
    require(f.size() == l.size() + 3 && f[0] == l.size() + 2 && f[1] == 0x02 && f.back() == 0, "live6 frame shape");
    require(hex(f) == "3e02" + hexs(l) + "00", "live6 frame bytes: " + hex(f));
    // Exact bytes of one COM:RAW and of the six-axis queries.
    require(r14wire::frame_command("COM:LIVE6?", f) && hex(f) == "0c02434f4d3a4c495645363f00", "COM:LIVE6? bytes " + hex(f));
    require(r14wire::frame_command("COM:PADSEL 3", f) && hex(f) == "0e02434f4d3a50414453454c203300", "COM:PADSEL 3 bytes " + hex(f));
    const int32_t v[6] = {16641, -5803, 0, 1200, -350, 100000};
    const std::string raw = r14wire::raw_line(7, 3, 12, v);
    require(raw == "COM:RAW 7 3 10 12 16641 -5803 0 1200 -350 100000", "raw: " + raw);
    require(r14wire::frame_command(raw, f) && hex(f) == "3202" + hexs(raw) + "00", "raw bytes");
    // The tilt line per level (4 levels of the recommended profile); 0 is OFF.
    r14wire::TiltProfile t;
    require(r14wire::tilt_line(t, 0) == "COM:TILT OFF", "level 0");
    require(r14wire::tilt_line(t, 1) == "COM:TILT 18 18 500 3000 4000 0 1000 1500 1500", "level 1: " + r14wire::tilt_line(t, 1));
    require(r14wire::tilt_line(t, 2) == "COM:TILT 35 35 500 3000 4000 0 1000 1500 1500", "level 2: " + r14wire::tilt_line(t, 2));
    require(r14wire::tilt_line(t, 3) == "COM:TILT 53 53 500 3000 4000 0 1000 1500 1500", "level 3: " + r14wire::tilt_line(t, 3));
    require(r14wire::tilt_line(t, 4) == "COM:TILT 70 70 500 3000 4000 0 1000 1500 1500", "level 4: " + r14wire::tilt_line(t, 4));
    t.k_surge = -70; t.k_sway = 70;   // a seat turned round on surge
    require(r14wire::tilt_line(t, 1) == "COM:TILT -18 18 500 3000 4000 0 1000 1500 1500", "negative k rounds away from 0: " + r14wire::tilt_line(t, 1));
    std::vector<long long> nums;
    require(r14wire::int_fields(r14wire::tilt_line(r14wire::TiltProfile(), 4), 9, nums) && nums.size() == 9, "tilt line: nine numbers (the firmware's long form)");
}

static void guard() {
    const char* yes[] = {"COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000", "COM:STREAM LIVE DRY 7 1 10500 500000 3800 3800 0 50 60 63 2000",
                         "COM:STREAM LIVE 7 3 1 30000 500000 3800 3800 0 50 60 63 2000 0 30000", "COM:STREAM LIVE DRY 7 1 10500 500000 3800 3800 0 50 60 63 2000 0 5000",
                         "COM:STREAM STOP 7 3", "COM:RAW 7 3 10 1 0 0 0 0 0 0", "COM:KEEP 7 3", "COM:ARM 7", "COM:LIVE6?", "COM:LIVE?",
                         "COM:AXES?", "COM:TILT?", "COM:TILT OFF", "COM:TILT 70 70 500 3000 4000 0", "COM:PADSEL 1", "COM:PADSEL 3",
                         "COM:STATUS", "COM:BUILD?", "COM:STOP", "MCA:preset:moderate", "COM:CUE 250 100000 0 100", kSetup[2].c_str()};
    for (const char* c : yes) require(r14wire::verb_allowed_live6(c), std::string("live6 refused: ") + c);
    const char* no[] = {"COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60",            // axes absent: the 26c path, not this mode
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 1 2000",     // axes 1
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 0",       // no divergence ceiling (dry only)
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 42001",   // build 31: the guard takes up to 42000 (gear 1), the arm the board's own div_max
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000 3",  // a canary
                        "COM:STREAM LIVE 7 3 0 10500 500000 3800 3800 0 50 60 63 2000",    // src 0 (COM:LT6)
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 63 2000",       // a field short
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000 0 10501",  // win past the limit
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000 0 0",      // win 0 given (send none)
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000 1 5000",   // a canary with win
                        "COM:STREAM LIVE 7 0 1 10500 500000 3800 3800 0 50 60 63 2000",    // arm 0
                        "COM:STREAM LIVE 7 3 1 -10500 500000 3800 3800 0 50 60 63 2000",
                        "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000x",
                        "COM:LT6 7 3 1 0 0 0 0 0 0", "COM:LT 7 3 1 100", "COM:REF 7 63", "COM:PADSEL 0", "COM:PADSEL 2", "COM:PARK 7 3",
                        "COM:ENGMODE 1 20", "COM:DISARM 7 3", "COM:REARM 7", "COM:PRB ENTER", "R14:FIELD=1", "COM:STREAM 7 3 500000 2000 1", ""};
    for (const char* c : no) require(!r14wire::verb_allowed_live6(c), std::string("live6 allowed: ") + c);
    // The old modes are unchanged: the motor-0 guard never sends the six-axis queries or PADSEL; six never a COM:STREAM.
    require(!r14wire::verb_allowed("COM:LIVE6?") && !r14wire::verb_allowed("COM:PADSEL 1") && !r14wire::verb_allowed("COM:TILT OFF"), "motor-0 guard");
    require(!r14wire::verb_allowed("COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60 63 2000", true), "six guard");
}

static void end6() {
    const std::string ok1 = "STREAM:END6 seq=4 axes=63 counted=0x0f booked=12,-40,0,7,99,-3 pin=12,-40,0,7,x,x diff=0,0,0,0,x,x end=CONSOLE_STOP "
                            "reason=STREAMING open=0,0 fault_axis=-1 div=1937,0,0,0 gen_max_us=11 hold_max_us=81 canary=0,0,0,0,0";
    r14wire::End6 e = r14wire::parse_end6(ok1);
    require(e.ok && e.seq == 4 && e.axes == 63 && e.counted == 0x0f && e.booked[4] == 99 && e.known[3] && !e.known[4] && e.end == "CONSOLE_STOP", "end6 parse");
    require(r14wire::end6_exact(e), "end6 exact");
    const std::string set3 = "STREAM:END6 seq=5 axes=63 counted=0x39 booked=1,2,3,4,5,6 pin=1,x,x,4,5,6 diff=0,x,x,0,0,0 end=HOST_SILENT reason=STREAMING";
    e = r14wire::parse_end6(set3);
    require(e.ok && r14wire::end6_exact(e) && r14wire::popcount6(e.counted) == 4, "set 3 exact");
    e = r14wire::parse_end6("STREAM:END6 seq=5 axes=63 counted=0x39 booked=1,2,3,4,5,6 pin=1,x,x,4,4,6 diff=0,x,x,0,1,0 end=CONSOLE_STOP reason=x");
    require(e.ok && !r14wire::end6_exact(e), "a lane 4 diff of 1 is not exact");
    e = r14wire::parse_end6("STREAM:END6 seq=5 axes=63 counted=0x39 booked=1,2,3,4,5,6 pin=1,x,x,4,5,6 diff=0,x,x,0,0,1 end=CONSOLE_STOP reason=x");
    require(e.ok && !r14wire::end6_exact(e), "diff says 1 although booked == pin: not exact");
    e = r14wire::parse_end6("STREAM:END6 seq=5 axes=1 counted=0x01 booked=1,0,0,0,0,0 pin=1,x,x,x,x,x diff=0,x,x,x,x,x end=CONSOLE_STOP reason=x");
    require(e.ok && !r14wire::end6_exact(e), "axes 1 is not a six-axis run");
    e = r14wire::parse_end6("STREAM:END6 seq=5 axes=63 counted=0x3e booked=1,2,3,4,5,6 pin=x,2,3,4,5,6 diff=x,0,0,0,0,0 end=CONSOLE_STOP reason=x");
    require(e.ok && !r14wire::end6_exact(e), "lane 0 not counted: not exact");
    const char* bad[] = {"STREAM:END6 seq=5 axes=63 counted=0x0f booked=1,2,3,4,5 pin=1,2,3,4,x,x diff=0,0,0,0,x,x",        // five booked
                         "STREAM:END6 seq=5 axes=63 counted=0x0f booked=1,2,3,4,5,6 pin=1,2,3,4,5,x diff=0,0,0,0,0,x",      // pin on an uncounted lane
                         "STREAM:END6 seq=5 axes=63 counted=0x0f booked=1,2,3,4,5,6 pin=1,2,x,4,x,x diff=0,0,x,0,x,x",      // x on a counted lane
                         "STREAM:END6 seq=5 axes=63 counted=0x0f booked=1,2,3,4,5,6 pin=1,2,3,4,x,x diff=0,0,0,x,x,x",      // pin and diff differ
                         "STREAM:END6 seq=5 axes=63 counted=15 booked=1,2,3,4,5,6 pin=1,2,3,4,x,x diff=0,0,0,0,x,x",        // not hex
                         "STREAM:END6 seq=5 axes=63 counted=0x0f booked=1,2,3,4,5,6,7 pin=1,2,3,4,x,x diff=0,0,0,0,x,x",    // seven
                         "STREAM:END seq=5 dry=0"};
    for (const char* b : bad) require(!r14wire::parse_end6(b).ok, std::string("malformed END6 parsed: ") + b);
    require(r14wire::axes_at_rest("AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0"), "axes at rest");
    require(!r14wire::axes_at_rest("AXES:phase=0 ref=1 away=0 exact=1 pos=0,0,0,0,1,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0"), "axis 4 off home");
    require(!r14wire::axes_at_rest("AXES:phase=0 ref=1 away=1 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0"), "away");
    require(!r14wire::axes_at_rest("AXES:phase=4 ref=1 away=0 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0"), "armed");
}

static void bounds() {
    r14wire::LiveBounds b;
    const r14wire::BuildCaps c28 = r14wire::build_caps(28), c29 = r14wire::build_caps(29), c26 = r14wire::build_caps(26), c25 = r14wire::build_caps(25);
    require(c28.live6 && !c28.tilt && c28.window_max == 10500 && c28.limit_max == 29000, "build 28 caps");
    require(c29.live6 && c29.tilt && c29.window_max == 10500 && c29.limit_max == 41000 && c29.win_max == 41000, "build 29 caps (045cc4c)");
    require(c28.win_max == 0, "28: no win field");
    require(is(r14wire::live6_refusal(b, 2000, c28, 5000), "WIN"), "win on 28");
    require(!r14wire::live6_refusal(b, 2000, c29, 10500) && is(r14wire::live6_refusal(b, 2000, c29, 10501), "WIN"), "win up to the limit on 29");
    require(!c26.live6 && !c25.live6, "26 and 25 have no LIVE6");
    require(!r14wire::live6_refusal(b, 2000, c28), "defaults on 28");
    require(is(r14wire::live6_refusal(b, 0, c28), "DIV_MAX"), "div 0 refused (dry only)");
    require(is(r14wire::live6_refusal(b, 21001, c28), "DIV_MAX"), "div over 21000");
    b.limit = 29001; require(is(r14wire::live6_refusal(b, 2000, c28), "LIMIT"), "limit over 28's counter");
    require(!r14wire::live6_refusal(b, 2000, c29), "29001 on 29");
    b.limit = 39667; require(is(r14wire::live6_refusal(b, 2000, c29), "LIMIT"), "the owner's 60 deg minus 2000"); b.limit = 10500;
    b.w20 = 3801; require(is(r14wire::live6_refusal(b, 2000, c28), "W20"), "w20 over proven"); b.w20 = 3800;
    b.acc = 3801; require(is(r14wire::live6_refusal(b, 2000, c28), "ACC"), "acc over proven"); b.acc = 3800;
    b.vmax = 500002; require(is(r14wire::live6_refusal(b, 2000, c28), "VMAX"), "vmax"); b.vmax = 500000;
    b.max_s = 241; require(is(r14wire::live6_refusal(b, 2000, c28), "MAX_S"), "max_s"); b.max_s = 60;
    // Tilt.
    r14wire::TiltProfile t; r14wire::SixBounds caps;
    for (int l = 0; l <= 4; l++) require(!r14wire::tilt_refusal(t, l, caps), "tilt level " + std::to_string(l));
    require(is(r14wire::tilt_refusal(t, 5, caps), "TILT_LEVEL") && is(r14wire::tilt_refusal(t, -1, caps), "TILT_LEVEL"), "level out of range");
    t.k_sway = 151; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_K_OVER_CAP"), "k over cap"); t.k_sway = 70;
    t.rate_mdps = 0; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_RATE"), "a rate limit is required"); t.rate_mdps = 3000;
    t.max_mdeg = 4001; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_MAX_OVER_CAP"), "max over cap"); t.max_mdeg = 4000;
    t.lp_mhz = 50; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_LP"), "lp under 0.1 Hz"); t.lp_mhz = 500;
    t.hp_mhz = 5; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_HP"), "hp under 0.01 Hz"); t.hp_mhz = 0;
    t.fs_back_mg = 50; require(is(r14wire::tilt_refusal(t, 1, caps), "TILT_FULL_SCALE"), "full scale"); t.fs_back_mg = 1500;
    t.levels = 0; require(is(r14wire::tilt_refusal(t, 0, caps), "TILT_LEVELS"), "levels"); t.levels = 4;
    // Setup.
    require(!r14wire::live6_setup_refusal(kSetup, 10500), "setup");
    auto with = [&](int i, const std::string& l) { std::vector<std::string> v = kSetup; v[i] = l; return v; };
    require(is(r14wire::live6_setup_refusal(with(2, "COM:TUNE 250000 10600 0 707 1 2 0 0"), 10500), "TUNE_WINDOW_OVER_CAP"), "window over cap");
    require(!r14wire::live6_setup_refusal(with(2, "COM:TUNE 250000 20000 0 707 1 2 0 0"), 41000), "window under a wider cap");
    require(is(r14wire::live6_setup_refusal(with(2, "COM:TUNE 250001 10500 0 707 1 2 0 0"), 10500), "TUNE_RATE"), "tune rate over 250000");
    std::vector<std::string> v = kSetup; v.push_back("COM:TILT 70 70 500 3000 4000 0");
    require(is(r14wire::live6_setup_refusal(v, 10500), "SETUP_TILT_IS_THE_APPS"), "the app owns COM:TILT");
    v = kSetup; v.pop_back(); require(is(r14wire::live6_setup_refusal(v, 10500), "SETUP_NOT_ONE_EACH"), "no tune");
    v = kSetup; v.push_back("COM:ARM 7"); require(is(r14wire::live6_setup_refusal(v, 10500), "SETUP_LINE"), "arm in the setup");
    require(r14wire::tune_window(kSetup) == 10500, "tune window");
}

static R14Sample sample(uint64_t seq, uint64_t src_us, const float pct[6]) {
    R14Sample s; s.seq = seq; s.has_src = true; s.src_us = src_us; for (int i = 0; i < 6; i++) s.pct[i] = pct[i]; s.t_host_s = R14Link::qpcSeconds(); return s;
}
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static R14LinkConfig cfg6(const char* port, int build) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = port; c.setup = kSetup; c.expect_build = {26, 28, 29}; c.sim_build = build;
    c.live.max_s = 60; return c;
}
static void stream(R14Link& l, uint64_t& seq, uint64_t& src, int n) {
    for (int i = 0; i < n; i++) {
        const float p[6] = {10.0f * float(i % 7), -5.0f, 1.0f, 0, 0, 2.0f};
        l.push(sample(seq++, src, p)); src += 10000; sleep_ms(10);
    }
}
static void read_log(const char* path, std::vector<std::string>& rows) {
    rows.clear(); FILE* f = fopen(path, "r"); require(f != nullptr, std::string("log ") + path);
    char line[2048]; while (fgets(line, sizeof(line), f)) { std::string s(line); while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); rows.push_back(s); }
    fclose(f);
}

static void sim() {
    std::string err;
    {   // Open refusals.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-sim.log", 28);
        c.six = true; require(!l.open(c, err) && err.find("not with six") != std::string::npos, "live6 with six: " + err); c.six = false;
        c.div_max = 0; require(!l.open(c, err) && err.find("DIV_MAX") != std::string::npos, "div 0 on open: " + err); c.div_max = 2000;
        c.setup.push_back("COM:TILT OFF"); require(!l.open(c, err) && err.find("SETUP_TILT_IS_THE_APPS") != std::string::npos, "tilt in the setup: " + err); c.setup = kSetup;
        c.tilt_level = 5; require(!l.open(c, err) && err.find("TILT_LEVEL") != std::string::npos, "tilt level 5: " + err); c.tilt_level = 0;
        c.padsel = 2; require(!l.open(c, err), "padsel 2 refused"); c.padsel = 0;
        c.padsel_alternate = true; require(!l.open(c, err), "alternate without a set"); c.padsel_alternate = false;
        // COM:TUNE's window stays <= 10500 on 28 and 29 (PoseTune::kWindowMax); a wider window is the run's win (29).
        c.window_cap = 20000; c.setup[2] = "COM:TUNE 250000 20000 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000";
        require(!l.open(c, err) && err.find("TUNE_WINDOW_OVER_CAP") != std::string::npos, "COM:TUNE window 20000 refused: " + err);
        c.setup = kSetup; c.live.limit = 20000; c.live_win = 20001;
        require(!l.open(c, err) && err.find("WIN") != std::string::npos, "win past the limit: " + err);
        c.live_win = 20000;
        require(l.open(c, err), "win 20000 opens: " + err);
        require(wait_state(l, "READY", 2000), "ready win");
        l.setGate(true); require(l.arm(err), "arm req");
        sleep_ms(100);
        require(l.status().why == "ARM_REFUSED_WIN_NEEDS_BUILD_29" && l.status().state == "READY", "win on build 28: " + l.status().why);
        l.close();
    }
    {   // Build 26: no LIVE6.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-sim.log", 26);
        require(l.open(c, err), "open 26: " + err);
        require(wait_state(l, "READY", 2000) && l.status().why == "BOARD_ANSWERED", "26 answers (in the set)");
        l.setGate(true); l.arm(err); sleep_ms(100);
        require(l.status().why == "ARM_REFUSED_BUILD_HAS_NO_LIVE6", "26 has no LIVE6: " + l.status().why);
        l.close();
    }
    {   // Build 28: no COM:TILT. Level 0 runs (no COM:TILT sent); level 2 is refused at the arm.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-28.log", 28); c.padsel = 1; c.padsel_alternate = true;
        require(l.open(c, err), "open 28: " + err);
        require(wait_state(l, "READY", 2000), "ready 28: " + l.status().why);
        R14LinkStatus s = l.status();
        require(!s.tilt_on_board && s.board_build == 28 && s.window_max == 10500 && s.limit_max == 29000, "28 caps in status");
        require(l.setTiltLevel(2, err), "tilt level 2 between runs: " + err);
        l.setGate(true); require(l.arm(err), "arm 28");
        sleep_ms(100);
        require(l.status().why == "ARM_REFUSED_TILT_NOT_ON_BOARD", "tilt on 28: " + l.status().why);
        require(l.setTiltLevel(0, err), "tilt off");
        uint64_t seq = 1, src = 1000000;
        for (int run = 0; run < 3; run++) {
            const std::string tag = "28 run " + std::to_string(run) + ": ";
            require(l.arm(err), tag + "arm: " + err);
            require(wait_state(l, "STREAMING", 3000), tag + "streaming: " + l.status().state + " " + l.status().why);
            require(l.status().why == "LIVE6_ACCEPTED", tag + l.status().why);
            require(!l.setTiltLevel(1, err) && err.find("between runs") != std::string::npos, tag + "tilt level during a run refused");
            stream(l, seq, src, 120);
            s = l.status();
            require(s.tx_raw >= 110 && s.raw_rejects == 0 && s.tx_refused == 0, tag + "frames " + std::to_string(s.tx_raw));
            l.stop();
            require(wait_state(l, "ENDED", 5000), tag + "ended: " + l.status().state + " " + l.status().why);
            s = l.status();
            require(s.end6_exact && !s.mismatch && s.end_reason == "STREAM_DONE_DISARMED_REFERENCE_KEPT", tag + "end6 " + s.last_end6 + " / " + s.end_reason);
            const long long want = run % 2 == 0 ? 0x0f : 0x39;
            require(s.counted == want && s.padsel_set == (run % 2 == 0 ? 1 : 3), tag + "counted " + std::to_string(s.counted));
            require(s.last_live6_pulses.find("LIVE6:PULSES") == 0 && s.last_axes.find("AXES:") == 0, tag + "LIVE6? and AXES? after the end");
            require(s.tilt_line.empty(), tag + "no COM:TILT on 28");
        }
        l.close();
        std::vector<std::string> rows; read_log("r14-live6-28.log", rows);
        int padsel1 = 0, padsel3 = 0, live = 0, tilt = 0, stop = 0; bool run = false; std::vector<double> polls;
        for (const auto& r : rows) {
            const bool tx = r.find(" TX ") != std::string::npos;
            if (r.find("-> STREAMING") != std::string::npos) run = true;
            if (r.find("-> STOPPING") != std::string::npos) run = false;
            if (tx && r.find("COM:PADSEL 1") != std::string::npos) padsel1++;
            if (tx && r.find("COM:PADSEL 3") != std::string::npos) padsel3++;
            if (tx && r.find("COM:STREAM LIVE 11 ") != std::string::npos) { live++; require(r.find(" 63 2000") != std::string::npos, "live line axes 63 div 2000: " + r); }
            if (tx && r.find("COM:TILT ") != std::string::npos) tilt++;
            if (tx && r.find("COM:STREAM STOP") != std::string::npos) stop++;
            if (run && tx && (r.find("COM:STATUS") != std::string::npos || r.find("?") != std::string::npos)) polls.push_back(atof(r.c_str()));
            require(!(run && tx && r.find("COM:LIVE6?") != std::string::npos), "no COM:LIVE6? while streaming");
        }
        require(padsel1 == 2 && padsel3 == 1 && live == 3 && tilt == 0 && stop == 3, "28 log: padsel " + std::to_string(padsel1) + "/" + std::to_string(padsel3) +
                " live " + std::to_string(live) + " tilt " + std::to_string(tilt) + " stop " + std::to_string(stop));
        require(polls.size() >= 12, "polls while streaming");
        for (size_t i = 4; i < polls.size(); i++) require(polls[i] - polls[i - 4] >= 1.0, "more than 4 polls in 1 s while streaming");
    }
    {   // Build 29: COM:TILT at the operator's level; level 0 sends COM:TILT OFF.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-29.log", 29); c.tilt_level = 4; c.live.limit = 30000; c.live_win = 30000; c.window_cap = 30000;   // build 29: the run's own window
        require(l.open(c, err), "open 29: " + err);
        require(wait_state(l, "READY", 2000), "ready 29");
        require(l.status().tilt_on_board && l.status().window_max == 10500 && l.status().win_max == 41000 && l.status().limit_max == 41000, "29: tilt on board, caps");
        l.setGate(true);
        uint64_t seq = 1, src = 1000000;
        const int levels[3] = {4, 2, 0};
        const char* lines[3] = {"COM:TILT 70 70 500 3000 4000 0 1000 1500 1500", "COM:TILT 35 35 500 3000 4000 0 1000 1500 1500", "COM:TILT OFF"};
        for (int run = 0; run < 3; run++) {
            const std::string tag = "29 level " + std::to_string(levels[run]) + ": ";
            require(l.setTiltLevel(levels[run], err), tag + err);
            require(l.arm(err), tag + "arm: " + err);
            require(wait_state(l, "STREAMING", 3000), tag + "streaming: " + l.status().why);
            require(l.status().tilt_line == lines[run], tag + "tilt line " + l.status().tilt_line);
            stream(l, seq, src, 30);
            l.stop();
            require(wait_state(l, "ENDED", 5000) && l.status().end6_exact, tag + "ended exact: " + l.status().why);
            require(l.status().counted == 0x01, tag + "padsel 0: lane 0 only counted");
        }
        l.close();
        std::vector<std::string> rows; read_log("r14-live6-29.log", rows);
        {   // g32b (REVIEW32b R3): after every run the link asks COM:STREAM? once; the board's answer names the window it used.
            int asked = 0, told = 0;
            for (const auto& r : rows) {
                if (r.find(" TX ") != std::string::npos && r.find("COM:STREAM?") != std::string::npos) ++asked;
                if (r.find(" RX ") != std::string::npos && r.find("STREAM:state=") != std::string::npos && r.find(" win=30000 ") != std::string::npos) ++told;
            }
            require(asked == 3 && told == 3, "COM:STREAM? after each run with win=30000: asked " + std::to_string(asked) + " told " + std::to_string(told));
        }
        // The tilt line comes after COM:TUNE and before COM:ARM in every arm.
        int order = 0;
        for (const auto& r : rows) {
            if (r.find(" TX ") == std::string::npos) continue;
            if (r.find("COM:TUNE ") != std::string::npos) order = 1;
            else if (r.find("COM:TILT ") != std::string::npos) { require(order == 1, "tilt after tune"); order = 2; }
            else if (r.find("COM:ARM ") != std::string::npos) { require(order == 2, "arm after tilt"); order = 0; }
            else if (r.find("COM:STREAM LIVE ") != std::string::npos) require(r.find(" 30000 500000 3800 3800 0 50 60 63 2000 0 30000") != std::string::npos, "29 live line with win: " + r);
        }
    }
}

// ── The strict fake board ──────────────────────────────────────────
// It holds the firmware's grammar and order (READ-FROM-CODE, build 28 c5eec37 and 26d): it decodes
// every frame, checks it, answers as the board does, and records a violation for anything the
// board would refuse or that the app must never do. Scripted faults by flag.
class FakeBoard {
public:
    int build = 29;
    bool lose_arm_reply = false, refuse_lane = false, clip_after_raw = false, window_err = true;
    int clip_at = -1;                        // the board ends the run CUE_CLIP after this many COM:RAW
    int counted_override = -1;               // review: END6 reports this counted mask (not the PADSEL set's)
    bool fault_on_stop = false;              // review: COM:STREAM STOP accepted, then the board faults with no END lines
    bool css_verb = false;                   // build 31css: the board has COM:LIVE6CFG (else COM:ERR, as build 29/31 answer)
    int css = 0, css_run = -1;               // its setting; the css of the run in hand (taken at the open)
    long long live_win = 0; int stream_q = 0;   // g32b (REVIEW32b R3): the run's window (LIVE field 12, 0 none); COM:STREAM? asked
    std::vector<std::string> violations, rx, raw;   // raw: the COM:RAW lines in order
    std::vector<std::string> frames_hex;     // every frame as written
    std::vector<double> keep_t, poll_t;      // KEEP/RAW (lease) times and query times while a run is in hand
    std::vector<double> arm_poll_t;          // g31: COM:STATUS times while arming (phase 1)
    int phase = 0, padsel = 0; uint32_t arm = 0; bool tilt_on = false, streaming = false; double t_end = 0; int seq = 0;
    std::mutex mu;
    bool write(const uint8_t* p, size_t n) {
        std::lock_guard<std::mutex> g(mu);
        std::string hx; char b[4]; for (size_t i = 0; i < n; i++) { snprintf(b, 4, "%02x", p[i]); hx += b; }
        frames_hex.push_back(hx);
        for (size_t i = 0; i < n; i++) {
            if (p[i] != 0) { in.push_back(p[i]); continue; }
            std::vector<uint8_t> dec;
            if (!r14wire::Deframer::decode(in, dec) || dec.size() < 2 || dec[0] != 0x02) violations.push_back("bad frame");
            else {
                const std::string c(dec.begin() + 1, dec.end());
                std::vector<uint8_t> again; r14wire::frame_command(c, again);
                std::vector<uint8_t> orig(in); orig.push_back(0);
                if (again != orig) violations.push_back("frame not canonical: " + c);
                on(c);
            }
            in.clear();
        }
        return true;
    }
    int read(uint8_t* p, size_t n) {
        std::lock_guard<std::mutex> g(mu);
        tick();
        size_t k = 0; while (k < n && !out.empty()) { p[k++] = out.front(); out.pop_front(); }
        return int(k);
    }
private:
    std::vector<uint8_t> in; std::deque<uint8_t> out;
    double t_keep = 0, t_arm = 0;
    void say(const std::string& s) {
        const std::string t = s + "\r\n";
        out.push_back(uint8_t(t.size() + 2)); out.push_back(0x05); for (char c : t) out.push_back(uint8_t(c)); out.push_back(0);
    }
    void accept(int k) { say("COM:ACCEPT kind=" + std::to_string(k) + " token=11 arm_id=" + std::to_string(arm)); }
    void reject(int k) { say("COM:REJECT kind=" + std::to_string(k) + " token=11 arm_id=" + std::to_string(arm)); }
    void bad(const std::string& c) { violations.push_back(c); say("COM:ERR invalid command or bounds"); }
    void end(const char* why) {
        const int counted = counted_override >= 0 ? counted_override : padsel == 1 ? 0x0f : padsel == 3 ? 0x39 : 0x01;
        say(std::string("STREAM:END seq=") + std::to_string(++seq) + " dry=0 open_step=0 detail=0 end=" + why + " phase=11 booked=5 pin=5 diff=0 fault=0");
        std::string pin, diff;
        for (int i = 0; i < 6; i++) { const bool c = (counted >> i) & 1; pin += std::string(i ? "," : "") + (c ? "5" : "x"); diff += std::string(i ? "," : "") + (c ? "0" : "x"); }
        char b[256]; snprintf(b, sizeof(b), "STREAM:END6 seq=%d axes=63 counted=0x%02x booked=5,5,5,5,5,5 pin=%s diff=%s end=%s reason=STREAMING open=0,0 fault_axis=-1", seq, counted, pin.c_str(), diff.c_str(), why);
        say(std::string(b) + (css_verb ? " css=" + std::to_string(css_run) + ",40,12,0,0,512" : std::string()));
        streaming = false; phase = 11; t_end = R14Link::qpcSeconds();
    }
    void tick() {
        const double now = R14Link::qpcSeconds();
        if (phase == 1 && now - t_arm > 0.33) phase = 4;
        if (streaming && now - t_keep > 0.25) { violations.push_back("lease lapsed (HOST_SILENT)"); end("HOST_SILENT"); }
        if (!streaming && phase == 11 && t_end > 0 && now - t_end > 0.2) { phase = 0; t_end = 0; }
    }
    void status() {
        const char* reason = phase == 0 ? (seq ? "STREAM_DONE_DISARMED_REFERENCE_KEPT" : "MANUAL_RELATIVE_REFERENCE") : phase == 4 ? "ARMED_AXIS_MASK" : phase == 1 ? "ARMING_ALL_SIX_TORQUE" : "STREAMING";
        say("COM:state=" + std::to_string(phase) + " ready=1 ref=1 token=11 arm_id=" + std::to_string(arm) + " pos=0 target=0 pad=0 mask=63 goal=0 span=0 perr=0 raw_estop=0 reason=" + reason + " exact=1");
    }
    void on(const std::string& c) {
        const double now = R14Link::qpcSeconds();
        rx.push_back(c);
        if (!r14wire::verb_allowed_live6(c)) violations.push_back("a verb outside the live6 set: " + c);
        const bool run = streaming;
        if (run && (c == "COM:STATUS" || c.back() == '?')) poll_t.push_back(now);
        if (phase == 1 && c == "COM:STATUS") arm_poll_t.push_back(now);
        if (c == "COM:BUILD?") { say("BUILD:rev=11 build=" + std::to_string(build) + " commit=fake"); return; }
        if (c == "COM:STATUS") { status(); return; }
        if (c == "COM:AXES?") { say("AXES:phase=" + std::to_string(phase) + " ref=1 away=0 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0"); return; }
        if (c == "COM:LIVE?") { say("LIVE:state=" + std::to_string(streaming ? 2 : 0) + " live=1 running=" + std::to_string(streaming ? 1 : 0) + " feeds=" + std::to_string(raw.size())); return; }
        if (c == "COM:STREAM?") { if (run) violations.push_back("STREAM? while streaming"); ++stream_q; say("STREAM:state=0 phase=0 live_max=83333 win=" + std::to_string(live_win) + " css=0 css_cfg=0"); return; }   // g32b (REVIEW32b R3)
        if (c == "COM:LIVE6?") { if (run) violations.push_back("LIVE6? while streaming"); say("LIVE6:have=1 running=0"); say("LIVE6:AXES peak_hi=0,0,0,0,0,0"); say("LIVE6:PULSES pulses=5,5,5,5,5,5"); return; }
        if (c == "COM:TILT?") { if (build == 29) say("TILT:on=" + std::to_string(tilt_on ? 1 : 0)); else say("COM:ERR invalid command or bounds"); return; }
        if (r14wire::starts(c, "COM:TILT ")) {
            if (build != 29) { bad("COM:TILT on a build without it: " + c); return; }
            if (phase != 0) violations.push_back("COM:TILT while armed");
            if (c != "COM:TILT OFF") {
                std::vector<long long> v;
                if (!r14wire::int_fields(c, 9, v) || (v.size() != 6 && v.size() != 9)) { bad("tilt fields " + c); return; }
                if (v[0] < -1000 || v[0] > 1000 || v[1] < -1000 || v[1] > 1000 || v[2] < 0 || v[2] > 5000 || v[3] < 0 || v[3] > 30000 || v[4] < 500 || v[4] > 15000 || v[5] < 0 || v[5] > 1000) { bad("tilt bounds " + c); return; }
            }
            tilt_on = c != "COM:TILT OFF"; accept(12); return;
        }
        if (c == "COM:LIVE6CFG?") { if (css_verb) say("LIVE6CFG:css=" + std::to_string(css) + " default=0 open=" + std::to_string(streaming ? 1 : 0)); else say("COM:ERR invalid command or bounds"); return; }
        if (r14wire::starts(c, "COM:LIVE6CFG ")) {
            // Build 31css: COM:LIVE6CFG css 0|1, taken only with no stream open (the app sends it disarmed, before the arm).
            if (!css_verb) { say("COM:ERR invalid command or bounds"); return; }
            if (c != "COM:LIVE6CFG css 0" && c != "COM:LIVE6CFG css 1") { bad("live6cfg " + c); return; }
            if (phase != 0 || streaming) { violations.push_back("COM:LIVE6CFG with the board armed or streaming"); say("LIVE6CFG:css=" + std::to_string(css) + " default=0 open=1"); reject(29); return; }
            css = c.back() - '0'; say("LIVE6CFG:css=" + std::to_string(css) + " default=0 open=0"); accept(29); return;
        }
        if (r14wire::starts(c, "COM:PADSEL ")) {
            const int n = atoi(c.c_str() + 11);
            if (phase != 0) { violations.push_back("PADSEL armed"); say("PADSEL:set=" + std::to_string(padsel) + " axes=1"); reject(19); return; }
            padsel = n; say("PADSEL:set=" + std::to_string(n) + " axes=" + std::to_string(n == 1 ? 15 : 57)); accept(19); return;
        }
        if (r14wire::starts(c, "MCA:preset:")) { if (phase != 0) violations.push_back("preset armed"); say("MCA:preset=" + c.substr(11)); return; }
        if (r14wire::starts(c, "COM:CUE ")) { if (phase != 0) violations.push_back("cue armed"); accept(12); return; }
        if (r14wire::starts(c, "COM:TUNE ")) {
            if (phase != 0) violations.push_back("tune armed");
            std::vector<long long> v; r14wire::int_fields(c, 9, v);
            if (window_err && build == 28 && v.size() > 1 && v[1] > 10500) { say("COM:ERR invalid command or bounds"); return; }
            accept(7); return;
        }
        if (r14wire::starts(c, "COM:ARM ")) {
            if (phase != 0) { reject(2); return; }
            ++arm; phase = 1; t_arm = now;
            if (!lose_arm_reply) accept(2);
            return;
        }
        if (r14wire::starts(c, "COM:KEEP ")) { if (phase == 1 || phase == 4 || streaming) { t_keep = now; if (streaming) keep_t.push_back(now); } accept(3); return; }
        if (r14wire::starts(c, "COM:STREAM LIVE ")) {
            if (!r14wire::live6_line_ok(c)) { bad("live line " + c); return; }
            std::vector<long long> v; r14wire::int_fields(c, 16, v);
            if (v[0] != 11 || v[1] != (long long)arm) violations.push_back("live line token/arm " + c);
            if (v[3] > 29000 && build == 28) { say("STREAM:REFUSED reason=LIMIT_OVER_PIN_COUNTER live=1"); say("COM:ERR invalid command or bounds"); return; }
            if (phase != 4) { violations.push_back("LIVE before state 4"); reject(23); return; }
            if (refuse_lane) { say("STREAM:REFUSED reason=LANE_NOT_COUNTED axes=63 padsel=0"); reject(23); return; }
            phase = 11; streaming = true; t_keep = now; css_run = css; live_win = v.size() > 12 ? v[12] : 0; accept(23); return;
        }
        if (r14wire::starts(c, "COM:RAW ")) {
            if (!streaming) { violations.push_back("RAW outside a run"); reject(11); return; }
            std::vector<long long> v; r14wire::int_fields(c, 8, v);
            if (v.size() != 10 || v[0] != 11 || v[1] != (long long)arm || v[2] != 10) violations.push_back("raw fields " + c);
            for (int i = 4; i < 10 && i < (int)v.size(); i++) if (v[i] < -100000 || v[i] > 100000) violations.push_back("raw value " + c);
            raw.push_back(c); t_keep = now; keep_t.push_back(now);
            if (clip_at >= 0 && (int)raw.size() == clip_at) end("CUE_CLIP");
            return;
        }
        if (r14wire::starts(c, "COM:STREAM STOP ")) {
            if (streaming && fault_on_stop) { accept(22); streaming = false; phase = 6; return; }
            if (streaming) { accept(22); end("CONSOLE_STOP"); } else reject(22); return;
        }
        if (c == "COM:STOP") { streaming = false; phase = 6; say("COM:STOP requested; pulse inhibit asserted"); return; }
        bad("unknown " + c);
    }
};

// The link owns (and deletes) its port: a forwarder to the test's board, which outlives the link.
struct FwdPort : R14Port {
    FakeBoard* b;
    explicit FwdPort(FakeBoard* x) : b(x) {}
    bool write(const uint8_t* p, size_t n) override { return b->write(p, n); }
    int read(uint8_t* p, size_t n) override { return b->read(p, n); }
    void close() override {}
};
static void fake() {
    std::string err;
    // 1. A clean run on build 29 with tilt level 3; the exact COM:RAW byte stream of a fixed sequence.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        c.tilt_level = 3; c.padsel = 3; c.log_path = "r14-live6-fake.log";
        c.sign[1] = -1.0f; c.gain[0] = 0.5f;
        require(l.open(c, err), "fake open: " + err);
        require(wait_state(l, "READY", 2000), "fake ready: " + l.status().why);
        l.setGate(true); require(l.arm(err), "fake arm");
        require(wait_state(l, "STREAMING", 3000), "fake streaming: " + l.status().why);
        // 300 samples at 100 Hz from a fixed table; frame index from the source clock.
        std::vector<std::string> want; std::vector<uint32_t> want_n;
        r14wire::FrameIndex fi; uint64_t seq = 1, src = 5000000;
        for (int i = 0; i < 300; i++) {
            float p[6];
            for (int a = 0; a < 6; a++) p[a] = float(40.0 * std::sin(0.02 * i + a) + (a == 2 ? 120.0 : 0.0));   // axis 2 over 100 %: the clamp
            l.push(sample(seq++, src, p));
            const uint32_t n = fi.next(true, src);
            int32_t v[6]; r14wire::normalize(p, c.sign, c.gain, v);
            want.push_back(r14wire::raw_line(11, 1, n, v)); want_n.push_back(n);
            src += 10000; sleep_ms(10);
        }
        sleep_ms(30);
        l.stop();
        require(wait_state(l, "ENDED", 5000), "fake ended: " + l.status().state + " " + l.status().why);
        const R14LinkStatus s = l.status();
        require(s.end6_exact && s.counted == 0x39 && s.tilt_line == "COM:TILT 53 53 500 3000 4000 0 1000 1500 1500", "fake end: " + s.last_end6 + " " + s.tilt_line);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& v : fb->violations) printf("  violation: %s\n", v.c_str());
        require(fb->violations.empty(), "fake board violations: " + std::to_string(fb->violations.size()));
        // Every sample sent, in order, exactly. A link pass that finds two samples sends the newest only
        // (review M5, counted in decimated): then that frame index is skipped, never an older value sent.
        require(fb->raw.size() + s.decimated == want.size() && fb->raw.size() >= want.size() - 10,
                "raw count " + std::to_string(fb->raw.size()) + " + decimated " + std::to_string(s.decimated) + " of " + std::to_string(want.size()));
        size_t w = 0, k = 0;
        for (const auto& hx : fb->frames_hex) {
            if (hx.compare(4, 16, hexs("COM:RAW ")) != 0) continue;
            const std::string& got = fb->raw[k++];
            while (w < want.size() && want[w] != got) w++;
            require(w < want.size(), "raw " + std::to_string(k) + " is no expected line (or out of order): " + got);
            std::vector<uint8_t> f; r14wire::frame_command(want[w], f);
            require(hx == hex(f), "raw frame bytes " + std::to_string(k));
            w++;
        }
        require(k == fb->raw.size(), "raw frames on the wire");
        printf("  exact byte stream: %zu COM:RAW frames, %llu decimated\n", k, (unsigned long long)s.decimated);
        // The lease: never 250 ms without KEEP or RAW; polls at most 4 in any 1 s.
        for (size_t i = 1; i < fb->keep_t.size(); i++) require(fb->keep_t[i] - fb->keep_t[i - 1] < 0.15, "a lease gap over 150 ms");
        for (size_t i = 4; i < fb->poll_t.size(); i++) require(fb->poll_t[i] - fb->poll_t[i - 4] >= 1.0, "more than 4 polls in 1 s");
        // g31: the arming wait (0.33 s on this board) polls COM:STATUS at 4 Hz at most too (it was every 50 ms).
        require(!fb->arm_poll_t.empty(), "no status poll while arming");
        for (size_t i = 1; i < fb->arm_poll_t.size(); i++) require(fb->arm_poll_t[i] - fb->arm_poll_t[i - 1] >= 0.245, "status polls while arming faster than 4 Hz");
        // Order of the arm: PADSEL 3, preset, CUE, TUNE, TILT, ARM, STREAM LIVE.
        std::vector<std::string> head;
        for (const auto& r : fb->rx) if (!(r == "COM:STATUS" || r.back() == '?' || r14wire::starts(r, "COM:KEEP"))) head.push_back(r);
        require(head.size() > 7 && head[0] == "COM:PADSEL 3" && head[1] == kSetup[0] && head[2] == kSetup[1] && head[3] == kSetup[2] &&
                r14wire::starts(head[4], "COM:TILT 53 ") && head[5] == "COM:ARM 11" && head[6] == "COM:STREAM LIVE 11 1 1 10500 500000 3800 3800 0 50 60 63 2000",
                "arm order: " + (head.size() > 6 ? head[6] : std::string("?")));
    }
    // 2. The board ends the run itself (CUE_CLIP after 50 frames): the link takes it as an end, judges END6, ENDED.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 28; fb->clip_at = 50;
        R14Link l; R14LinkConfig c = cfg6("fake", 28); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(l.open(c, err), "clip open: " + err);
        require(wait_state(l, "READY", 2000), "clip ready");
        l.setGate(true); require(l.arm(err), "clip arm");
        require(wait_state(l, "STREAMING", 3000), "clip streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 80);
        require(wait_state(l, "ENDED", 5000), "clip ended: " + l.status().state + " " + l.status().why);
        const R14LinkStatus s = l.status();
        require(s.board_end == "CUE_CLIP" && s.end6_exact && s.last_end.find("after=BOARD_ENDED") != std::string::npos, "clip: " + s.last_end);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        // After the board's end the link sent no COM:RAW that the board had to refuse? It may send some before the END line
        // arrives (one link pass); count them: the board refuses RAW outside a run (kind 11), never a fault.
        int after = 0; for (const auto& v : fb->violations) { if (v == "RAW outside a run") after++; else printf("  violation: %s\n", v.c_str()); }
        require(int(fb->violations.size()) == after && after <= 2, "clip violations " + std::to_string(fb->violations.size()));
    }
    // 3. The board refuses the run (LANE_NOT_COUNTED): FAULT LIVE6_REFUSED with the reason, no COM:RAW.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 28; fb->refuse_lane = true;
        R14Link l; R14LinkConfig c = cfg6("fake", 28); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(l.open(c, err), "refuse open");
        require(wait_state(l, "READY", 2000), "refuse ready");
        l.setGate(true); require(l.arm(err), "refuse arm");
        require(wait_state(l, "FAULT", 3000) && l.status().why == "LIVE6_REFUSED" && l.status().refused.find("LANE_NOT_COUNTED") != std::string::npos,
                "refused: " + l.status().why + " " + l.status().refused);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        require(fb->raw.empty(), "no RAW after a refusal");
    }
    // 4. The ARM reply is lost: FAULT ARM_NO_REPLY, no LIVE line.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29; fb->lose_arm_reply = true;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(l.open(c, err), "lost open");
        require(wait_state(l, "READY", 2000), "lost ready");
        l.setGate(true); require(l.arm(err), "lost arm");
        require(wait_state(l, "FAULT", 3000) && l.status().why == "ARM_NO_REPLY", "lost arm reply: " + l.status().why);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& r : fb->rx) require(!r14wire::starts(r, "COM:STREAM LIVE"), "LIVE after a lost ARM reply");
    }
    // 5. Stale plugin data: HOLDING (KEEP only, the lease kept), then data again, then silent -> ordered stop.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        c.stop_after_ms = 800;
        require(l.open(c, err), "stale open");
        require(wait_state(l, "READY", 2000), "stale ready");
        l.setGate(true); require(l.arm(err), "stale arm");
        require(wait_state(l, "STREAMING", 3000), "stale streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 20);
        sleep_ms(400);
        require(l.status().state == "HOLDING", "stale: holding");
        stream(l, seq, src, 10);
        require(l.status().state == "STREAMING", "stale: data again");
        require(wait_state(l, "ENDED", 4000) && l.status().last_end.find("after=PLUGIN_SILENT") != std::string::npos, "silent: " + l.status().last_end);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& v : fb->violations) printf("  violation: %s\n", v.c_str());
        require(fb->violations.empty(), "stale: no lease lapse");
    }
    // 6. Gate closes (motion off): an ordered end at once.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(l.open(c, err), "gate open");
        require(wait_state(l, "READY", 2000), "gate ready");
        l.setGate(true); require(l.arm(err), "gate arm");
        require(wait_state(l, "STREAMING", 3000), "gate streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 10);
        l.bumpStop();
        require(wait_state(l, "ENDED", 3000) && l.status().last_end.find("after=GATE_CLOSED") != std::string::npos, "gate end: " + l.status().last_end);
        l.close();
    }
    // 7. Review: END6 exact on its lanes, but not the lanes COM:PADSEL 3 asked for (0x0f, not 0x39): FAULT.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29; fb->counted_override = 0x0f;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        c.padsel = 3;
        require(l.open(c, err), "counted open");
        require(wait_state(l, "READY", 2000), "counted ready");
        l.setGate(true); require(l.arm(err), "counted arm");
        require(wait_state(l, "STREAMING", 3000), "counted streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 10);
        l.stop();
        require(wait_state(l, "FAULT", 3000) && l.status().why == "BOOKED_PIN_DISAGREE" && !l.status().end6_exact && l.status().mismatch,
                "counted not the PADSEL set: " + l.status().state + " " + l.status().why);
        l.close();
    }
    // 9. Build 31css: the shared speed scale. (a) css 1 asked on a board with COM:LIVE6CFG: sent first in the arm's
    //    lines (before the cue setup and COM:ARM), taken, the run reports it in END6; setCss between runs only;
    //    the next arm sends css 0. (b) css -1 (default): no COM:LIVE6CFG at all (the lines of the build before).
    //    (c) css 1 on a board without the verb: COM:ERR -> FAULT SETUP_REJECTED, no COM:ARM sent.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29; fb->css_verb = true;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        c.css = 1;
        require(l.open(c, err), "css open");
        require(l.status().css_next == 1, "css next 1");
        require(wait_state(l, "READY", 2000), "css ready");
        l.setGate(true); require(l.arm(err), "css arm");
        require(wait_state(l, "STREAMING", 3000), "css streaming");
        require(!l.setCss(0, err), "setCss taken while streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 10);
        l.stop();
        require(wait_state(l, "ENDED", 3000), "css ended: " + l.status().state + " " + l.status().why);
        R14LinkStatus s = l.status();
        require(s.css_board == 1 && s.css_run == 1 && s.css_figures == "1,40,12,0,0,512", "css status: board " + std::to_string(s.css_board) + " run " + std::to_string(s.css_run) + " " + s.css_figures);
        require(l.setCss(0, err), "setCss between runs: " + err);
        // The board is back at rest about 0.2 s after the end; the link's arm checks want a fresh status and axes.
        bool streaming2 = false;
        for (int tries = 0; tries < 5 && !streaming2; ++tries) { sleep_ms(700); require(l.arm(err), "css arm 2: " + err); streaming2 = wait_state(l, "STREAMING", 1500); }
        require(streaming2, "css streaming 2: " + l.status().state + " " + l.status().why);
        stream(l, seq, src, 10);
        l.stop();
        require(wait_state(l, "ENDED", 3000), "css ended 2");
        s = l.status();
        require(s.css_board == 0 && s.css_run == 0, "css 0 run");
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& v : fb->violations) printf("  violation: %s\n", v.c_str());
        require(fb->violations.empty(), "css: violations");
        // Order: COM:LIVE6CFG css n before the setup lines and COM:ARM of each arm.
        int k = 0; bool before_arm[2] = {false, false};
        for (const auto& r : fb->rx) {
            if (r == "COM:LIVE6CFG css 1" && k == 0) before_arm[0] = true;
            if (r == "COM:LIVE6CFG css 0" && k == 1) before_arm[1] = true;
            if (r14wire::starts(r, "COM:ARM ")) ++k;
        }
        require(before_arm[0] && before_arm[1], "css line before each arm");
    }
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29; fb->css_verb = true;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(c.css == -1, "css default -1");
        require(l.open(c, err), "css-1 open");
        require(wait_state(l, "READY", 2000), "css-1 ready");
        l.setGate(true); require(l.arm(err), "css-1 arm");
        require(wait_state(l, "STREAMING", 3000), "css-1 streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 10);
        l.stop();
        require(wait_state(l, "ENDED", 3000), "css-1 ended");
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& r : fb->rx) require(!r14wire::starts(r, "COM:LIVE6CFG"), "css -1 sent " + r);
        require(fb->violations.empty(), "css -1: violations");
    }
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29;   // no COM:LIVE6CFG on this board
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        c.css = 1;
        require(l.open(c, err), "css-old open");
        require(wait_state(l, "READY", 2000), "css-old ready");
        l.setGate(true); require(l.arm(err), "css-old arm");
        require(wait_state(l, "FAULT", 3000) && l.status().why == "SETUP_REJECTED", "css on an old board: " + l.status().state + " " + l.status().why);
        l.close();
        std::lock_guard<std::mutex> g(fb->mu);
        for (const auto& r : fb->rx) require(!r14wire::starts(r, "COM:ARM "), "css-old: armed anyway");
    }
    {
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.css = 2;
        FakeBoard fbo; FakeBoard* fb = &fbo; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(!l.open(c, err) && err.find("css") != std::string::npos, "css 2 opened");
        R14LinkConfig m; m.css = 1; m.port = "fake"; m.allow_any_port = true; m.port_factory = c.port_factory;
        require(!l.open(m, err), "css 1 without live6 opened");
        require(r14wire::verb_allowed_live6("COM:LIVE6CFG css 1") && r14wire::verb_allowed_live6("COM:LIVE6CFG css 0") && !r14wire::verb_allowed_live6("COM:LIVE6CFG css 2"), "live6 verbs");
    }
    printf("css ok (%ld)\n", checks);
    // 8. Review: the board faults after COM:STREAM STOP with no END lines: FAULT at the next status, not after 15 s.
    {
        FakeBoard fbo; FakeBoard* fb = &fbo; fb->build = 29; fb->fault_on_stop = true;
        R14Link l; R14LinkConfig c = cfg6("fake", 29); c.allow_any_port = true; c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
        require(l.open(c, err), "stopfault open");
        require(wait_state(l, "READY", 2000), "stopfault ready");
        l.setGate(true); require(l.arm(err), "stopfault arm");
        require(wait_state(l, "STREAMING", 3000), "stopfault streaming");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 10);
        l.stop();
        require(wait_state(l, "FAULT", 2000) && l.status().why == "BOARD_FAULT_WHILE_STOPPING", "fault while stopping: " + l.status().state + " " + l.status().why);
        l.close();
    }
}

// Build 30/31 boards: the drive gear (COM:GEAR?) and the arm travel limit in degrees (COM:LIMIT?) read before
// every arm and bounding the run; the gear and the limit set from the app (setGear / setLimit) between runs.
static void gear31() {
    std::string err;
    // Wire: the two answers, the setting lines, the guard.
    {
        r14wire::BoardScale s;
        require(r14wire::parse_gear("GEAR:gear=1 confirmed=1 arm_ok=1 why=NONE ppd_milli=1388889 live_max=83333 ceiling=83333 default=27776 m0_window=83333 div_default=4000 div_max=42000 limit_md=60000", s) &&
                s.have && s.gear == 1 && s.live_max == 83333 && s.div_max == 42000 && s.limit_md == 60000, "parse GEAR? at gear 1");
        r14wire::BoardScale t;
        require(r14wire::parse_gear("GEAR:gear=1 confirmed=0 arm_ok=0 why=GEAR_UNCONFIRMED", t) && !t.have && t.arm_ok == 0 && t.why == "GEAR_UNCONFIRMED", "parse GEAR: short form");
        require(!r14wire::parse_gear("GEAR:REFUSED reason=GEAR_UNCONFIRMED gear=1 confirmed=0 kind=2", t), "GEAR:REFUSED is not a GEAR: answer");
        require(r14wire::parse_limit("LIMIT:deg=60.000 milli=60000 min_milli=1000 max_milli=60000 default_milli=60000 stored=0 nvs=1 gear=1 counts=83333 counts_g1=83333 counts_g2=41666", s) &&
                s.have_limit && s.limit_counts == 83333 && s.limit_stored == 0, "parse LIMIT?");
        r14wire::BoardScale u;
        require(!r14wire::parse_limit("LIMIT:deg=60.000 milli=60000 gear=1 counts=83332", u), "LIMIT: counts that do not fit the gear");
        require(r14wire::limit_counts(60000, 2) == 41666 && r14wire::limit_counts(60000, 1) == 83333 && r14wire::limit_counts(59040, 2) == 41000, "limit counts");
        require(r14wire::limit_line(45500) == "COM:LIMIT 45.500" && r14wire::limit_line(60000) == "COM:LIMIT 60.000" && r14wire::limit_line(1000) == "COM:LIMIT 1.000", "limit lines");
        for (const char* ok : {"COM:LIMIT 60.000", "COM:LIMIT 1.000", "COM:LIMIT 45.505", "COM:GEAR 1", "COM:GEAR 2", "COM:GEAR CONFIRM 1", "COM:GEAR CONFIRM 2", "COM:GEAR?", "COM:LIMIT?"}) {
            require(r14wire::verb_allowed_live6(ok) && r14wire::verb_allowed(ok), std::string("allowed: ") + ok);
            require(!r14wire::verb_allowed(ok, true), std::string("six mode never: ") + ok);
        }
        for (const char* bad : {"COM:LIMIT 60.001", "COM:LIMIT 0.999", "COM:LIMIT 60", "COM:LIMIT 61.000", "COM:LIMIT -5.000", "COM:LIMIT 45.5", "COM:GEAR 3", "COM:GEAR 0",
                                "COM:GEAR CONFIRM 0", "COM:GEAR", "COM:GEAR 1 1", "COM:LIMIT 100.000"})
            require(!r14wire::verb_allowed_live6(bad) && !r14wire::verb_allowed(bad), std::string("refused: ") + bad);
        // Caps: build 31 at the board's figures; a board answer that does not fit leaves the smallest caps.
        r14wire::BuildCaps c = r14wire::build_caps(31);
        require(c.live6 && c.tilt && c.gear_cmd && c.limit_cmd && c.limit_max == 41666 && c.owner_max == 41666, "build 31 caps before the board is read");
        r14wire::apply_scale(c, s, 31);
        require(c.limit_max == 83333 && c.win_max == 83333 && c.owner_max == 83333 && c.div_cap == 42000, "build 31 caps at gear 1 / 60");
        r14wire::BoardScale bad = s; bad.limit_counts = 41666;
        r14wire::BuildCaps c2 = r14wire::build_caps(31); r14wire::apply_scale(c2, bad, 31);
        require(c2.limit_max == 1 && c2.div_cap == 1, "a GEAR?/LIMIT? pair that disagrees: no run of any size");
        r14wire::BuildCaps c30 = r14wire::build_caps(30);
        require(c30.gear_cmd && !c30.limit_cmd && c30.owner_max == 41666 - 2000, "build 30 caps");
        r14wire::BuildCaps c29 = r14wire::build_caps(29); r14wire::apply_scale(c29, s, 29);
        require(c29.limit_max == 41000 && !c29.gear_cmd, "build 29: no gear, caps of 29");
        r14wire::LiveBounds b; b.limit = 83333;
        require(!r14wire::live6_refusal(b, 42000, c, 83333), "a gear 1 / 60 run within the board's caps");
        b.limit = 83334; require(is(r14wire::live6_refusal(b, 2000, c), "LIMIT"), "83334 refused");
        b.limit = 41666; require(is(r14wire::live6_refusal(b, 42001, c), "DIV_MAX"), "div past the board's");
        require(r14wire::live6_line_ok("COM:STREAM LIVE 7 3 1 83333 500000 3800 3800 0 50 60 63 42000 0 83333"), "the gear 1 / 60 line passes the guard");
        require(!r14wire::live6_line_ok("COM:STREAM LIVE 7 3 1 83334 500000 3800 3800 0 50 60 63 4000"), "a limit past every board's");
        b.limit = 83333; require(!r14wire::live_refusal(b, 83333, 83333) && is(r14wire::live_refusal(b), "LIMIT"), "motor-0 bounds: the board's, else 29000");
    }
    // The simulated board of build 31, six-axis LIVE.
    {
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g31.log", 31); c.expect_build = {31};
        c.live.limit = 83333; c.window_cap = 83333; c.live_win = 0; c.div_max = 4000;
        require(l.open(c, err), "open 31 at limit 83333: " + err);
        require(wait_state(l, "READY", 2000), "ready 31: " + l.status().state + " " + l.status().why);
        R14LinkStatus s = l.status();
        require(s.gear_known && s.limit_known && s.gear == 2 && s.limit_md == 60000 && s.limit_counts == 41666 && s.limit_max == 41666 && s.owner_max == 41666 &&
                s.ppd_milli == 694444 && s.div_cap == 21000, "31 at boot: gear 2, 60 deg (" + std::to_string(s.limit_max) + ")");
        l.setGate(true); require(l.arm(err), "arm req 31");
        sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_LIMIT_OVER_BUILD" && l.status().state == "READY", "83333 at gear 2: " + l.status().why);
        require(!l.setGear(3, false, err) && !l.setLimit(61, err) && !l.setLimit(0.5, err), "settings out of range refused here");
        require(l.setLimit(45, err), "limit 45: " + err);
        for (int i = 0; i < 100 && l.status().limit_md != 45000; i++) sleep_ms(10);
        sleep_ms(400);
        s = l.status();
        require(s.limit_md == 45000 && s.limit_max == 31250 && s.last_setting == "COM:LIMIT 45.000", "limit 45 on the board: " + std::to_string(s.limit_md) + " " + std::to_string(s.limit_max));
        require(l.setGear(1, false, err), "gear 1: " + err);
        for (int i = 0; i < 100 && l.status().gear != 1; i++) sleep_ms(10);
        sleep_ms(400);
        s = l.status();
        require(s.gear == 1 && s.gear_arm_ok == 0 && s.gear_why == "GEAR_UNCONFIRMED" && s.limit_max == 62500, "gear 1 unconfirmed: " + s.gear_why + " " + std::to_string(s.limit_max));
        require(l.arm(err), "arm req unconfirmed"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_GEAR_UNCONFIRMED", "arm at gear 1 unconfirmed: " + l.status().why);
        require(l.setGear(1, true, err) && l.setLimit(60, err), "confirm 1, limit 60: " + err);
        for (int i = 0; i < 200 && !(l.status().gear_arm_ok == 1 && l.status().limit_max == 83333); i++) sleep_ms(10);
        sleep_ms(400);
        s = l.status();
        require(s.gear == 1 && s.gear_confirmed == 1 && s.gear_arm_ok == 1 && s.limit_max == 83333 && s.owner_max == 83333 && s.ppd_milli == 1388889 && s.div_cap == 42000,
                "gear 1 confirmed at 60: " + std::to_string(s.limit_max));
        require(l.arm(err), "arm 31 gear 1: " + err);
        require(wait_state(l, "STREAMING", 3000), "streaming at gear 1 / 60: " + l.status().state + " " + l.status().why);
        require(!l.setGear(2, false, err) && err.find("between runs") != std::string::npos, "gear refused during a run");
        require(!l.setLimit(30, err) && err.find("between runs") != std::string::npos, "limit refused during a run");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 60);
        l.stop();
        require(wait_state(l, "ENDED", 5000), "ended 31: " + l.status().state + " " + l.status().why);
        require(l.status().end6_exact, "end6 exact at gear 1");
        l.close();
    }
    {   // expect_gear: the operator's word against the board's.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g31b.log", 31); c.expect_build = {31}; c.expect_gear = 1;
        require(l.open(c, err) && wait_state(l, "READY", 2000), "open 31 expect_gear 1");
        l.setGate(true); require(l.arm(err), "arm req"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_GEAR_NOT_EXPECTED", "expect gear 1 on a gear-2 board: " + l.status().why);
        l.close();
        c.expect_gear = 3; require(!l.open(c, err), "expect_gear 3 refused");
    }
    {   // Motor-0 LIVE (the default mode) on build 31: the board's limit at its gear.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-m0-g31.log", 31); c.live6 = false; c.expect_build = {31}; c.live.limit = 60000;
        c.setup = {"MCA:preset:moderate", "COM:CUE 250 100000 0 100"};
        require(l.open(c, err), "open motor-0 31: " + err);
        require(wait_state(l, "READY", 2000), "ready motor-0 31: " + l.status().why);
        l.setGate(true); require(l.arm(err), "arm req m0"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_LIMIT_OVER_BOARD", "motor-0 60000 at gear 2: " + l.status().why);
        require(l.setGear(1, false, err) && l.setGear(1, true, err), "gear 1 confirmed (motor-0)");
        for (int i = 0; i < 200 && !(l.status().gear_arm_ok == 1 && l.status().gear == 1 && l.status().limit_max == 83333); i++) sleep_ms(10);
        sleep_ms(400);
        require(l.arm(err), "arm m0 at gear 1: " + err);
        require(wait_state(l, "STREAMING", 3000), "motor-0 streaming at gear 1: " + l.status().state + " " + l.status().why);
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 40);
        l.stop();
        require(wait_state(l, "ENDED", 5000), "motor-0 ended: " + l.status().state + " " + l.status().why);
        l.close();
    }
    {   // Build 29: no gear setting; a live6 limit past 29's own is refused at the arm (it opens: 31 may take it).
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-29w.log", 29); c.live.limit = 41001;
        require(l.open(c, err), "open 29 at 41001: " + err);
        require(wait_state(l, "READY", 2000), "ready 29");
        require(!l.setGear(1, false, err) && err.find("build 30") != std::string::npos, "no gear on 29: " + err);
        require(!l.setLimit(45, err) && err.find("build 31") != std::string::npos, "no limit on 29: " + err);
        l.setGate(true); require(l.arm(err), "arm req 29"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_LIMIT_OVER_BUILD", "41001 on 29: " + l.status().why);
        l.close();
    }
}

#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")
#endif
// Build 32 (diverge REVIEW R1): the divergence ceiling and the lane limit from the board (kFromBoard), never a
// fixed 2000: div_default of COM:GEAR? (2000 at gear 2, 4000 at gear 1), the travel limit at the gear.
static void g32() {
    std::string err;
    {
        r14wire::BoardScale s; r14wire::BuildCaps c = r14wire::build_caps(32);
        require(c.live6 && c.gear_cmd && c.limit_cmd, "build 32 caps as 31");
        require(r14wire::resolve_div(r14wire::kFromBoard, c, s) == 0 && r14wire::resolve_limit(r14wire::kFromBoard, c) == 41666, "before GEAR? is read: no div");
        require(r14wire::parse_gear("GEAR:gear=1 confirmed=1 arm_ok=1 why=NONE ppd_milli=1388889 live_max=83333 ceiling=83333 default=27776 m0_window=83333 div_default=4000 div_max=42000 limit_md=60000", s), "gear 1 answer");
        require(r14wire::parse_limit("LIMIT:deg=60.000 milli=60000 min_milli=1000 max_milli=60000 default_milli=60000 stored=0 nvs=1 gear=1 counts=83333 counts_g1=83333 counts_g2=41666", s), "limit answer");
        r14wire::apply_scale(c, s, 32);
        require(r14wire::resolve_div(r14wire::kFromBoard, c, s) == 4000 && r14wire::resolve_limit(r14wire::kFromBoard, c) == 83333, "gear 1: div 4000, limit 83333 from the board");
        require(r14wire::resolve_div(6000, c, s) == 6000 && r14wire::resolve_limit(50000, c) == 50000, "a number is sent as given");
        r14wire::BoardScale bad = s; bad.div_default = 50000;
        require(r14wire::resolve_div(r14wire::kFromBoard, c, bad) == 0, "a div_default past the board's div_max: not resolvable");
        r14wire::BuildCaps c29 = r14wire::build_caps(29);
        require(r14wire::resolve_div(r14wire::kFromBoard, c29, s) == 2000 && r14wire::resolve_limit(r14wire::kFromBoard, c29) == 0, "build 29: div 2000, no limit from the board");
        R14LinkConfig d; require(d.div_max == r14wire::kFromBoard, "the link's default div_max is the board's");
    }
    {   // The simulated board of build 32: gear 2 then gear 1, both from the board.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g32.log", 32); c.expect_build = {32};
        c.live.limit = r14wire::kFromBoard; c.window_cap = 83333; c.live_win = 0; c.div_max = r14wire::kFromBoard;   // css -1: the simulated board has no COM:LIVE6CFG (FakeBoard tests css)
        require(l.open(c, err), "open 32 from the board: " + err);
        require(wait_state(l, "READY", 2000), "ready 32: " + l.status().state + " " + l.status().why);
        l.setGate(true); require(l.arm(err), "arm 32 gear 2: " + err);
        require(wait_state(l, "STREAMING", 3000), "streaming 32 gear 2: " + l.status().state + " " + l.status().why);
        require(l.status().div_run == 2000 && l.status().limit_run == 41666, "gear 2 run: div 2000 limit 41666 (" + std::to_string(l.status().div_run) + ")");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 30);
        l.stop(); require(wait_state(l, "ENDED", 5000), "ended 32 gear 2: " + l.status().why);
        require(l.setGear(1, false, err) && l.setGear(1, true, err), "gear 1 confirmed: " + err);
        for (int i = 0; i < 200 && !(l.status().gear_arm_ok == 1 && l.status().gear == 1 && l.status().limit_max == 83333); i++) sleep_ms(10);
        sleep_ms(400);
        require(l.arm(err), "arm 32 gear 1: " + err);
        require(wait_state(l, "STREAMING", 3000), "streaming 32 gear 1: " + l.status().state + " " + l.status().why);
        require(l.status().div_run == 4000 && l.status().limit_run == 83333, "gear 1 run: div 4000 limit 83333 (" + std::to_string(l.status().div_run) + ")");
        stream(l, seq, src, 30);
        l.stop(); require(wait_state(l, "ENDED", 5000), "ended 32 gear 1: " + l.status().why);
        require(l.status().end6_exact, "end6 exact at gear 1 (32)");
        l.close();
        std::vector<std::string> rows; read_log("r14-live6-g32.log", rows);
        int g2 = 0, g1 = 0, css0 = 0;
        for (const auto& r : rows) {
            if (r.find(" TX ") == std::string::npos) continue;
            if (r.find("COM:STREAM LIVE 11 ") != std::string::npos && r.find(" 41666 500000 ") != std::string::npos && r.find(" 63 2000") != std::string::npos) g2++;
            if (r.find("COM:STREAM LIVE 11 ") != std::string::npos && r.find(" 83333 500000 ") != std::string::npos && r.find(" 63 4000") != std::string::npos) g1++;
            if (r.find("COM:LIVE6CFG css 0") != std::string::npos) css0++;
        }
        require(g2 == 1 && g1 == 1 && css0 == 0, "lines: gear 2 " + std::to_string(g2) + " gear 1 " + std::to_string(g1) + " css " + std::to_string(css0));
    }
    {   // live_win needs a numeric limit; a limit from the board on a build-29 board is refused at the arm.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g32b.log", 32); c.expect_build = {32};
        c.live.limit = r14wire::kFromBoard; c.live_win = 1000;
        require(!l.open(c, err) && err.find("live_win") != std::string::npos, "live_win with limit from board refused: " + err);
        R14Link l2; R14LinkConfig c2 = cfg6("capture:r14-live6-29fb.log", 29); c2.live.limit = r14wire::kFromBoard;
        require(l2.open(c2, err) && wait_state(l2, "READY", 2000), "open 29 limit from board: " + err);
        l2.setGate(true); require(l2.arm(err), "arm req 29fb"); sleep_ms(150);
        require(l2.status().why == "ARM_REFUSED_LIMIT_NOT_FROM_BOARD", "29 limit from board: " + l2.status().why);
        l2.close();
    }
}

// Build 34: the pose governor (COM:GOV). The wire (grammar, bounds, the reply) and the link against the simulated board:
// every arm on build 34 sends COM:GOV (the one-shot setting, else OFF); on any other build a governor that is on refuses the arm.
static void g34() {
    std::string err;
    {   // The wire (READ-FROM-CODE t34 52b540a R14Commission.cpp).
        r14wire::GovSetting g; g.on = 1;
        const std::string l = r14wire::gov_line(g);
        require(l == "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500", "gov line: " + l);
        require(r14wire::gov_off_line() == "COM:GOV on 0 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500", "gov off line");
        r14wire::GovSetting back; require(r14wire::parse_gov_line(l, back) && back.on == 1 && back.groups[2] == 0 && back.groups[5] == 2 && back.per_us == 5500, "gov round trip");
        require(r14wire::verb_allowed_live6(l) && r14wire::verb_allowed_live6("COM:GOV?") && r14wire::verb_allowed_live6(r14wire::gov_off_line()), "gov verbs allowed (live6)");
        require(!r14wire::verb_allowed(l) && !r14wire::verb_allowed(l, true), "gov not a motor-0 / six verb");
        const char* no[] = {"COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000",            // per left off: the app always sends it
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 3999",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 8001",
                            "COM:GOV on 1 use 99 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 0 tau 30 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 19 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110322 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 11022 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 5001 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500001 per 5500",
                            "COM:GOV on 2 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 0950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1  use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge -1 vmax 500000 per 5500",
                            "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 vmax 500000 edge 500 per 5500"};
        for (const char* c : no) require(!r14wire::gov_line_ok(c) && !r14wire::verb_allowed_live6(c), std::string("gov line allowed: ") + c);
        r14wire::GovSetting z; z.per_us = 0; require(r14wire::gov_line_ok(r14wire::gov_line(z)), "per 0 (the nominal period) allowed");
        require(r14wire::build_caps(34).gov && !r14wire::build_caps(33).gov && !r14wire::build_caps(35).gov && !r14wire::build_caps(32).gov, "gov caps: build 34 only");
        // The firmware's reply (gov_reply format, t34 52b540a).
        const std::string rep = "GOV:on=1 use_pm=950 rise=25 tau_ms=30 groups=110222 edge_md=500 vmax=500000 per_us=5500 dt_us=5500 armed=1 travel=82639 evals=10718 "
                                "cut=1294,101,0 held=0 edge_n=0 s_min_pm=0,187,1000 us_last=980 us_max=1691 us_mean=1015 iv_min=5070 iv_max=6930 iv_short=12 iv_n=10717 open=0";
        const r14wire::GovReply r = r14wire::parse_gov(rep);
        require(r.ok && r.set.on == 1 && r.travel == 82639 && r.cut[0] == 1294 && r.cut[1] == 101 && r.s_min_pm[1] == 187 && r.iv_short == 12 && r.iv_n == 10717, "gov reply parsed");
        require(r14wire::gov_reply_matches(r, g), "gov reply matches the setting sent");
        r14wire::GovSetting g2 = g; g2.rise = 100; require(!r14wire::gov_reply_matches(r, g2), "a different rise does not match");
        require(!r14wire::parse_gov("GOV:on=1 use_pm=950 rise=25 tau_ms=30 groups=11022 edge_md=500 vmax=500000 per_us=5500").ok, "a short groups field refused");
    }
    r14wire::GovSetting on; on.on = 1; on.vmax = 0;   // vmax 0: the run's LIVE vmax, filled in at the arm
    {   // Build 34 (simulated board): run 1 OFF (nothing set), run 2 the governor (one-shot), run 3 OFF again.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g34.log", 34); c.expect_build = {34};
        c.live.limit = r14wire::kFromBoard; c.window_cap = 83333; c.live_win = 0; c.div_max = r14wire::kFromBoard;
        require(!l.setGovernor(&on, err) && err == "not open", "gov refused while not open");
        require(l.open(c, err), "open 34: " + err);
        require(wait_state(l, "READY", 2000), "ready 34: " + l.status().state + " " + l.status().why);
        r14wire::GovSetting bad = on; bad.use_pm = 50; require(!l.setGovernor(&bad, err) && err.find("USE") != std::string::npos && l.status().gov_next.empty(), "a bad setting refused, nothing set");
        l.setGate(true);
        uint64_t seq = 1, src = 1000000;
        for (int run = 0; run < 3; ++run) {
            const std::string tag = "34 run " + std::to_string(run) + ": ";
            if (run == 1) {
                require(l.setGovernor(&on, err), tag + "set: " + err);
                require(l.status().gov_next.find("COM:GOV on 1 ") == 0 && l.status().gov_next.find("<the run's LIVE vmax>") != std::string::npos, tag + "next shown: " + l.status().gov_next);
            }
            require(l.arm(err), tag + "arm: " + err);
            require(wait_state(l, "STREAMING", 3000), tag + "streaming: " + l.status().state + " " + l.status().why);
            require(!l.setGovernor(&on, err) && err.find("between runs") != std::string::npos, tag + "refused during a run");
            const R14LinkStatus s = l.status();
            require(s.gov_next.empty(), tag + "one-shot: cleared at the run start");
            require(s.gov_arm == (run == 1 ? "COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500" : r14wire::gov_off_line()), tag + "sent " + s.gov_arm);
            require(s.gov_board.find(run == 1 ? "GOV:on=1 " : "GOV:on=0 ") == 0, tag + "board " + s.gov_board);
            stream(l, seq, src, 30);
            l.stop(); require(wait_state(l, "ENDED", 5000), tag + "ended: " + l.status().why);
        }
        l.setGovernor(&on, err); l.close();
        require(l.status().gov_next.empty(), "close clears the governor setting");
        std::vector<std::string> rows; read_log("r14-live6-g34.log", rows);
        int g_on = 0, g_off = 0, g_q = 0, ev_run = 0; int last_gov = -1, first_arm_after = -1;
        for (size_t i = 0; i < rows.size(); ++i) {
            const std::string& r = rows[i];
            if (r.find(" EV gov run COM:GOV on 1 ") != std::string::npos) ev_run++;
            if (r.find(" TX ") == std::string::npos) continue;
            if (r.find("COM:GOV on 1 ") != std::string::npos) { g_on++; last_gov = int(i); }
            if (r.find("COM:GOV on 0 ") != std::string::npos) { g_off++; last_gov = int(i); }
            if (r.find("COM:GOV?") != std::string::npos) g_q++;
            if (r.find("COM:ARM ") != std::string::npos && last_gov >= 0 && first_arm_after < 0) first_arm_after = int(i);
        }
        require(g_on == 1 && g_off == 2 && ev_run == 1, "34 log: on " + std::to_string(g_on) + " off " + std::to_string(g_off) + " ev " + std::to_string(ev_run));
        require(g_q == 3, "34 log: COM:GOV? after every run (" + std::to_string(g_q) + ")");
        require(first_arm_after > 0, "34 log: COM:GOV before COM:ARM");
    }
    {   // Build 33: nothing is sent; a governor that is on refuses the arm.
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g34-33.log", 33); c.expect_build = {33};
        c.live.limit = r14wire::kFromBoard; c.window_cap = 83333; c.live_win = 0; c.div_max = r14wire::kFromBoard;
        require(l.open(c, err) && wait_state(l, "READY", 2000), "open 33: " + err);
        require(l.setGovernor(&on, err), "set on 33 (refused at the arm): " + err);
        l.setGate(true); require(l.arm(err), "arm req 33"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_GOV_NEEDS_BUILD_34" && l.status().state == "READY", "33 with the governor on: " + l.status().why);
        require(l.setGovernor(nullptr, err) && l.status().gov_next.empty(), "clear");
        require(l.arm(err), "arm 33: " + err);
        require(wait_state(l, "STREAMING", 3000), "streaming 33: " + l.status().why);
        require(l.status().gov_arm.empty(), "33: no COM:GOV sent");
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 20);
        l.stop(); require(wait_state(l, "ENDED", 5000), "ended 33");
        l.close();
        std::vector<std::string> rows; read_log("r14-live6-g34-33.log", rows);
        for (const auto& r : rows) require(r.find(" TX ") == std::string::npos || r.find("COM:GOV") == std::string::npos, "33: a COM:GOV line was sent: " + r);
    }
    {   // Not live6: refused.
        R14Link l; R14LinkConfig c; c.token = 7; c.dry = true; c.port = "capture:r14-live6-g34-m0.log"; c.setup = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100"};
        require(l.open(c, err) && wait_state(l, "READY", 2000), "open motor-0: " + err);
        require(!l.setGovernor(&on, err) && err.find("live6") != std::string::npos, "motor-0 LIVE: governor refused");
        l.close();
    }
}

// g33 (build 33): the board's LIVE ceilings (COM:LIVECFG). Not set: the bounds and the lines as before.
// Set: the line before the arm on both modes, the run's w20 / acc / w100 up to it, a board older than 33 refused at the arm.
static void g33() {
    std::string err;
    {   // bounds
        r14wire::LiveCfg none; require(!none.set() && !r14wire::livecfg_refusal(none), "unset livecfg");
        r14wire::LiveBounds b; b.limit = 30000;
        for (int32_t w = 1; w <= 12000; w += 37) {   // unset: exactly the old 3800 / 3800 / 3800 bounds on both checks
            r14wire::LiveBounds q = b; q.w20 = w; q.acc = 3800; q.w100 = 0;
            require((r14wire::live_refusal(q, 83333, 83333) == nullptr) == (w <= 3800), "motor-0 w20 unset " + std::to_string(w));
            q.w20 = 3800; q.acc = w; require((r14wire::live_refusal(q, 83333, 83333) == nullptr) == (w <= 3800), "motor-0 acc unset");
            q.acc = 3800; q.w100 = w; require((r14wire::live_refusal(q, 83333, 83333) == nullptr) == (w <= 3800), "motor-0 w100 unset");
        }
        r14wire::BuildCaps w6; w6.live6 = true; w6.limit_max = w6.win_max = w6.owner_max = 83333; w6.div_cap = 42000;
        r14wire::LiveCfg lc; lc.w20 = 10000; lc.acc = 5000; lc.w100 = 50000;
        require(!r14wire::livecfg_refusal(lc), "10000 5000 50000 taken");
        r14wire::LiveBounds f = b; f.w20 = 10000; f.acc = 5000; f.w100 = 50000;
        require(is(r14wire::live6_refusal(f, 4000, w6), "W20"), "w20 10000 refused unset (live6)");
        require(!r14wire::live6_refusal(f, 4000, w6, 0, lc), "w20 10000 / acc 5000 / w100 50000 taken with the livecfg (live6)");
        require(!r14wire::live_refusal(f, 83333, 83333, lc), "taken with the livecfg (motor 0)");
        f.acc = 5001; require(is(r14wire::live6_refusal(f, 4000, w6, 0, lc), "ACC"), "acc over the livecfg refused");
        f.acc = 5000; f.w20 = 10001; require(is(r14wire::live_refusal(f, 83333, 83333, lc), "W20"), "w20 over the livecfg refused");
        r14wire::LiveCfg bad = lc; bad.w20 = 10001; require(is(r14wire::livecfg_refusal(bad), "LIVECFG_W20"), "livecfg w20 10001");
        bad = lc; bad.acc = 0; require(is(r14wire::livecfg_refusal(bad), "LIVECFG_ACC"), "livecfg acc 0 (with others set)");
        bad = lc; bad.w100 = 50001; require(is(r14wire::livecfg_refusal(bad), "LIVECFG_W100"), "livecfg w100 50001");
        require(r14wire::livecfg_line(lc) == "COM:LIVECFG w20 10000 acc 5000 w100 50000", "livecfg line");
        require(r14wire::livecfg_line_ok("COM:LIVECFG w20 10000 acc 5000 w100 50000") && r14wire::livecfg_line_ok("COM:LIVECFG?"), "livecfg grammar");
        require(!r14wire::livecfg_line_ok("COM:LIVECFG w20 10001 acc 5000 w100 50000") && !r14wire::livecfg_line_ok("COM:LIVECFG w20 10000 acc 5000 w100 50000 ") &&
                !r14wire::livecfg_line_ok("COM:LIVECFG w20 10000  acc 5000 w100 50000") && !r14wire::livecfg_line_ok("COM:LIVECFG w20 010000 acc 5000 w100 50000") &&
                !r14wire::livecfg_line_ok("COM:LIVECFG w20 10000 w100 50000 acc 5000") && !r14wire::livecfg_line_ok("COM:LIVECFG w20 -1 acc 5000 w100 50000"), "livecfg grammar refusals");
        require(r14wire::verb_allowed("COM:LIVECFG w20 10000 acc 5000 w100 50000") && r14wire::verb_allowed_live6("COM:LIVECFG w20 10000 acc 5000 w100 50000") &&
                !r14wire::verb_allowed("COM:LIVECFG w20 10000 acc 5000 w100 50000", true), "the whitelists take it (not engine-0 six)");
        require(r14wire::build_caps(33).livecfg && !r14wire::build_caps(32).livecfg && !r14wire::build_caps(29).livecfg, "build caps livecfg");
    }
    {   // open-time refusals
        R14Link l; R14LinkConfig c = cfg6("capture:r14-live6-g33x.log", 33); c.expect_build = {33};
        c.live.w20 = 10000; require(!l.open(c, err) && err.find("W20") != std::string::npos, "w20 10000 without livecfg refused at open: " + err);
        c.livecfg.w20 = 10000; c.livecfg.acc = 3800; c.livecfg.w100 = 0; require(!l.open(c, err) && err.find("LIVECFG_W100") != std::string::npos, "livecfg w100 0 refused: " + err);
    }
    for (int build : {33, 32}) {   // live6 on the simulated board: the line first; build 32 refused at the arm
        const std::string log = "r14-live6-g33-" + std::to_string(build) + ".log";
        R14Link l; R14LinkConfig c = cfg6(("capture:" + log).c_str(), build); c.expect_build = {build};
        c.live.limit = r14wire::kFromBoard; c.window_cap = 83333; c.live_win = 0; c.div_max = r14wire::kFromBoard;
        c.live.w20 = 10000; c.live.acc = 5000; c.live.w100 = 50000; c.livecfg.w20 = 10000; c.livecfg.acc = 5000; c.livecfg.w100 = 50000;
        require(l.open(c, err), "open live6 livecfg " + std::to_string(build) + ": " + err);
        require(wait_state(l, "READY", 2000), "ready g33: " + l.status().state + " " + l.status().why);
        l.setGate(true);
        if (build == 32) {
            require(l.arm(err), "arm req 32"); sleep_ms(150);
            require(l.status().why == "ARM_REFUSED_LIVECFG_NEEDS_BUILD_33", "livecfg on build 32: " + l.status().why);
            l.close(); continue;
        }
        require(l.arm(err), "arm 33: " + err);
        require(wait_state(l, "STREAMING", 3000), "streaming 33: " + l.status().state + " " + l.status().why);
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 30);
        l.stop(); require(wait_state(l, "ENDED", 5000), "ended 33: " + l.status().why);
        require(l.status().end6_exact, "end6 exact (33)");
        l.close();
        std::vector<std::string> rows; read_log(log.c_str(), rows);
        int cfg_tx = -1, live_tx = -1, cfg_ok = 0, i = 0;
        for (const auto& r : rows) {
            ++i;
            if (r.find(" TX ") != std::string::npos && r.find("COM:LIVECFG w20 10000 acc 5000 w100 50000") != std::string::npos && cfg_tx < 0) cfg_tx = i;
            if (r.find(" TX ") != std::string::npos && r.find("COM:STREAM LIVE 11 ") != std::string::npos && r.find(" 500000 10000 5000 50000 ") != std::string::npos && live_tx < 0) live_tx = i;
            if (r.find("LIVECFG:w20=10000 acc=5000 w100=50000") != std::string::npos) cfg_ok++;
        }
        require(cfg_tx > 0 && live_tx > cfg_tx && cfg_ok >= 1, "livecfg sent and taken before the run: " + std::to_string(cfg_tx) + " " + std::to_string(live_tx) + " " + std::to_string(cfg_ok));
    }
    {   // motor 0 (the default mode) on build 33: the line first among the setup lines
        R14Link l; R14LinkConfig c = cfg6("capture:r14-m0-g33.log", 33); c.live6 = false; c.expect_build = {33}; c.live.limit = 30000;
        c.setup = {"MCA:preset:moderate", "COM:CUE 250 100000 0 100"};
        c.live.w20 = 10000; c.live.acc = 10000; c.live.w100 = 50000; c.livecfg.w20 = 10000; c.livecfg.acc = 10000; c.livecfg.w100 = 50000;
        require(l.open(c, err), "open motor-0 33: " + err);
        require(wait_state(l, "READY", 2000), "ready motor-0 33: " + l.status().why);
        l.setGate(true); require(l.arm(err), "arm m0 33: " + err);
        require(wait_state(l, "STREAMING", 3000), "motor-0 streaming 33: " + l.status().state + " " + l.status().why);
        uint64_t seq = 1, src = 1000000; stream(l, seq, src, 30);
        l.stop(); require(wait_state(l, "ENDED", 5000), "motor-0 ended 33: " + l.status().why);
        l.close();
        std::vector<std::string> rows; read_log("r14-m0-g33.log", rows);
        int cfg_tx = -1, preset_tx = -1, live_tx = -1, i = 0;
        for (const auto& r : rows) {
            ++i;
            if (r.find(" TX ") == std::string::npos) continue;
            if (r.find("COM:LIVECFG w20 10000 acc 10000 w100 50000") != std::string::npos && cfg_tx < 0) cfg_tx = i;
            if (r.find("MCA:preset:moderate") != std::string::npos && preset_tx < 0) preset_tx = i;
            if (r.find("COM:STREAM LIVE 11 ") != std::string::npos && r.find(" 10000 10000 50000 ") != std::string::npos && live_tx < 0) live_tx = i;
        }
        require(cfg_tx > 0 && preset_tx > cfg_tx && live_tx > preset_tx, "motor-0 lines: livecfg " + std::to_string(cfg_tx) + " preset " + std::to_string(preset_tx) + " live " + std::to_string(live_tx));
    }
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        framing(); printf("framing ok (%ld)\n", checks);
        guard(); printf("guard ok (%ld)\n", checks);
        end6(); printf("end6 ok (%ld)\n", checks);
        bounds(); printf("bounds ok (%ld)\n", checks);
        sim(); printf("sim ok (%ld)\n", checks);
        fake(); printf("fake ok (%ld)\n", checks);
        gear31(); printf("gear31 ok (%ld)\n", checks);
        g32(); printf("g32 ok (%ld)\n", checks);
        g34(); printf("g34 ok (%ld)\n", checks);
        g33(); printf("g33 ok (%ld)\n", checks);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 live6: %ld checks passed\n", checks);
    return 0;
}
