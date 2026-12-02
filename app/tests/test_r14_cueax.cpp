// APP35: unit tests of the app side of build 35's per-axis cue settings (COM:CUEAX; r14_cueax.h, R14Link, the wizard model).
// No serial port is opened: the link runs against its simulated build-35 board ("capture:<file>"), which answers COM:CUEAX
// through the firmware's own parser and store (r14fw/R14CueAxes.h, byte copy of t35 063aab6). SIMULATION / READ-FROM-CODE.
//   wire     the app's lines against the firmware parser (every gain and lp around the bounds), the guard of each mode,
//            build caps, the readback parse and the judgement
//   page     cueaxWrite / cueaxRead between runs: the lines, the readback, SAVE, a reboot (a new simulated board loads the
//            store), a save cut short, a lying board (the readback differs: flagged), refusals (build 33, during a run, six)
//   plan     r14_open cueax: verify streams only when the board holds the values in force and saved, else CUEAX_MISMATCH
//            before COM:ARM (nothing streams); set sends RESET + the axes, SAVE once per open; none on build 33 sends no
//            COM:CUEAX at all; the board feed stays raw (COM:RAW = the normalised plugin values)
//   shaping  the link refuses the app-side shaping of the board feed (one cue engine) unless allow_app_shaping (tests only)
//   model    the wizard's rig model takes COM:CUEAX lines and CUEAX: replies; the replay with nothing set equals the replay
//            with every axis written out unset, bit for bit; a heave-only corner changes heave's cue output only
#include "r14_link.h"
#include "tune_engine.h"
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
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static R14Sample sample(uint64_t seq, uint64_t src_us, const float pct[6]) {
    R14Sample s; s.seq = seq; s.has_src = true; s.src_us = src_us; for (int i = 0; i < 6; i++) s.pct[i] = pct[i]; s.t_host_s = R14Link::qpcSeconds(); return s;
}
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static bool wait_op(R14Link& l, int ms) {
    for (int i = 0; i < ms; i += 5) { const std::string o = l.status().cueax_op; if (o == "ok" || o == "failed") return true; sleep_ms(5); }
    return false;
}
static void read_log(const std::string& path, std::vector<std::string>& rows) {
    rows.clear(); FILE* f = fopen(path.c_str(), "r"); require(f != nullptr, "log " + path);
    char line[2048]; while (fgets(line, sizeof(line), f)) { std::string s(line); while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); rows.push_back(s); }
    fclose(f);
}
static std::vector<std::string> tx_lines(const std::string& path, const char* containing) {
    std::vector<std::string> rows, out; read_log(path, rows);
    for (const auto& r : rows) {
        const size_t k = r.find(" TX ");
        if (k == std::string::npos) continue;
        const size_t c = r.find(' ', k + 4);   // past the hex
        const std::string cmd = c == std::string::npos ? "" : r.substr(c + 1);
        if (!containing || cmd.find(containing) != std::string::npos) out.push_back(cmd);
    }
    return out;
}
static int index_of(const std::vector<std::string>& v, const std::string& prefix, int from = 0) {
    for (int i = from; i < int(v.size()); ++i) if (v[size_t(i)].compare(0, prefix.size(), prefix) == 0) return i;
    return -1;
}

static const std::vector<std::string> kSetup = {"MCA:preset:moderate", "COM:CUE 656 100000 4000 100",
    "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
static R14LinkConfig cfg35(const std::string& log, int build = 35) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.setup = kSetup; c.expect_build = {build}; c.sim_build = build;
    c.live.max_s = 60; return c;
}
static r14wire::CueAxes heave(int32_t g, int32_t lp) { r14wire::CueAxes a; a.gain_milli[2] = g; a.lp_mhz[2] = lp; return a; }

// ── wire ───────────────────────────────────────────────────────────
static void wire() {
    using namespace r14wire;
    // Every line the app makes is one the firmware parser takes, with the same axis and values back; nothing else is made.
    const int32_t gains[] = {-3, -1, 0, 1, 500, 999, 1000, 1001, 1999, 2000, 2001, 2003};
    for (int a = -1; a <= 6; ++a)
        for (int32_t g : gains)
            for (int32_t lp = -5; lp <= 21000; ++lp) {
                const std::string l = cueax_set_line(a, g, lp);
                const bool in = a >= 0 && a <= 5 && g >= 0 && g <= 2000 && (lp == -1 || lp == 0 || (lp >= 500 && lp <= 20000));
                require(l.empty() != in, "set line made iff in bounds: " + std::to_string(a) + " " + std::to_string(g) + " " + std::to_string(lp));
                if (!in) continue;
                int fa = -1; int32_t fg = 0, fl = 0;
                require(r14::cueax::parse_set(l.c_str() + 10, fa, fg, fl) && fa == a && fg == g && fl == lp, "firmware parses the app's line: " + l);
                require(cueax_line_ok(l), "guard takes the app's line: " + l);
            }
    for (int32_t g = -3; g <= 2003; ++g) {
        int fa = -1; int32_t fg = 0, fl = 0;
        const std::string raw = "COM:CUEAX heave " + std::to_string(g) + " 2000";
        const bool fw = r14::cueax::parse_set(raw.c_str() + 10, fa, fg, fl);
        require(cueax_line_ok(raw) == fw && fw == (g >= 0 && g <= 2000), "guard = firmware on gain " + std::to_string(g));
    }
    require(cueax_set_line(2, 1000, 2000) == "COM:CUEAX heave 1000 2000", "canonical line");
    require(cueax_line_ok("COM:CUEAX?") && cueax_line_ok("COM:CUEAX RESET") && cueax_line_ok("COM:CUEAX SAVE"), "query, RESET, SAVE");
    for (const char* bad : {"COM:CUEAX 2 1000 2000", "COM:CUEAX heave 1000 2000 ", "COM:CUEAX  heave 1000 2000", "COM:CUEAX heave 1000 2000 1",
                            "COM:CUEAX heave 01000 2000", "COM:CUEAX HEAVE 1000 2000", "COM:CUEAX heave 1000", "COM:CUEAX reset", "COM:CUEAX SAVE ",
                            "COM:CUEAX heave 1000 499", "COM:CUEAX heave 1000 20001", "COM:CUEAX heave 1000 -2", "COM:CUEAX surge -0 -1", "COM:CUEAX? "})
        require(!cueax_line_ok(bad), std::string("guard refuses ") + bad);
    // The modes' guards: motor-0 and live6 send it; six never does.
    require(verb_allowed("COM:CUEAX heave 1000 2000") && verb_allowed_live6("COM:CUEAX heave 1000 2000") && !verb_allowed("COM:CUEAX heave 1000 2000", true),
            "guards per mode");
    require(verb_allowed_live6("COM:CUEAX?") && verb_allowed_live6("COM:CUEAX SAVE") && !verb_allowed_live6("COM:CUEAX 2 1000 2000"), "live6 guard");
    // Build caps: build 35 only (34 is the governor build and has no COM:CUEAX; a later build must be read first).
    for (int b : {26, 28, 31, 32, 33, 34, 38, 99}) require(!build_caps(b).cueax && !cueax_build(b), "no cueax on build " + std::to_string(b));
    require(build_caps(37).cueax && cueax_build(37), "APP37: build 37 keeps COM:CUEAX (caller, t37)");
    // APP36: build 36 = 35 + live tuning; its COM:CUEAX grammar and handler are 35's (t36 d58013f: R14CueAxes.h byte-identical).
    require(build_caps(36).cueax && cueax_build(36), "build 36 keeps COM:CUEAX");
    require(build_caps(35).cueax && cueax_build(35) && !build_caps(35).gov && build_caps(35).livecfg, "build 35 caps");
    // The lines: RESET then the set axes only; unset axes are not filled in.
    {
        CueAxes none; std::vector<std::string> v = cueax_lines(none);
        require(v.size() == 1 && v[0] == "COM:CUEAX RESET", "unset: RESET only");
        v = cueax_lines(heave(1000, 2000));
        require(v.size() == 2 && v[1] == "COM:CUEAX heave 1000 2000", "heave only");
        CueAxes all; for (int i = 0; i < 6; ++i) { all.gain_milli[i] = 1000 + i; all.lp_mhz[i] = i == 3 ? 0 : 4000; }
        v = cueax_lines(all); require(v.size() == 7, "six axes");
        // Applying the lines as the firmware does gives exactly the values.
        CueAxes b; b.gain_milli[0] = 5; b.lp_mhz[4] = 600;
        for (const auto& l : v) {
            if (l == "COM:CUEAX RESET") { b = CueAxes(); continue; }
            int a = -1; int32_t g = 0, lp = 0; require(r14::cueax::parse_set(l.c_str() + 10, a, g, lp), "parse " + l); b.gain_milli[a] = g; b.lp_mhz[a] = lp;
        }
        require(b == all, "lines rebuild the values");
        CueAxes bad = heave(2001, 2000); require(cueax_lines(bad).empty(), "invalid: no lines");
    }
    // The readback: a line in the firmware's format (R14Commission.cpp:1940) parsed; the judgement.
    {
        const std::string fw = "CUEAX:gain_milli=1000,1000,1000,1000,1000,1000 lp_mhz=-1,-1,2000,-1,-1,-1 eff_lp_mhz=4000,4000,2000,4000,4000,4000 in_lp_mhz=4000 default=0"
                               " stored=ok saved_gain_milli=1000,1000,1000,1000,1000,1000 saved_lp_mhz=-1,-1,2000,-1,-1,-1";
        const CueAxReply r = parse_cueax(fw);
        require(r.ok && r.in_lp_mhz == 4000 && r.is_default == 0 && r.stored == r14::cueax::OK && r.ax == heave(1000, 2000) && r.saved == heave(1000, 2000) && r.eff[2] == 2000 && r.eff[0] == 4000, "parse readback");
        std::string why;
        require(cueax_matches(r, heave(1000, 2000), true, &why) && why.empty(), "match in force and saved");
        require(!cueax_matches(r, heave(1000, 2500), false, &why) && why.find("heave") == 0, "lp differs: " + why);
        require(!cueax_matches(r, heave(900, 2000), false, &why) && why.find("heave") == 0, "gain differs: " + why);
        require(!cueax_matches(r, CueAxes(), false, &why), "unset wanted, board set");
        CueAxReply e = r; e.eff[2] = 4000; require(!cueax_matches(e, heave(1000, 2000), false, &why) && why.find("corner") != std::string::npos, "eff not the board's rule: " + why);
        CueAxReply n = r; n.stored = r14::cueax::NONE; require(cueax_matches(n, heave(1000, 2000), false, &why) && !cueax_matches(n, heave(1000, 2000), true, &why) && why.find("none") != std::string::npos, "not saved: " + why);
        CueAxReply s = r; s.saved = CueAxes(); require(!cueax_matches(s, heave(1000, 2000), true, &why) && why.find("saved") != std::string::npos, "saved differs: " + why);
        require(!parse_cueax("CUEAX:gain_milli=1000,1000 lp_mhz=-1").ok && !parse_cueax("CUE:set=1").ok, "malformed");
        require(!parse_cueax(fw.substr(0, fw.find(" stored="))).ok, "no stored field");
        const CueAxSaved sv = parse_cueax_saved("CUEAX:saved=1 stored=ok");
        require(sv.ok && sv.saved == 1 && sv.stored == r14::cueax::OK, "saved line");
        require(parse_cueax_saved("CUEAX:saved=0 stored=bad").stored == r14::cueax::BAD, "saved bad");
    }
    // The plan bounds.
    {
        CueAxPlan p; require(!cueax_plan_refusal(p), "none ok");
        p.want = heave(1000, 2000); require(cueax_plan_refusal(p) != nullptr, "values with none refused");
        p.mode = CUEAX_VERIFY; require(!cueax_plan_refusal(p), "verify ok");
        p.save = true; require(cueax_plan_refusal(p) != nullptr, "save with verify refused");
        p.mode = CUEAX_SET; require(!cueax_plan_refusal(p), "set + save ok");
        p.want.lp_mhz[0] = 300; require(cueax_plan_refusal(p) != nullptr, "out of bounds refused");
    }
}

// ── page ───────────────────────────────────────────────────────────
static void page() {
    std::string err;
    r14_sim_nvs_clear();
    {   // Fresh board (no store): the open reads it; a read; a write + save; the board's own readback carries it.
        const std::string log = "r14-cueax-page.log";
        R14Link l; R14LinkConfig c = cfg35(log);
        require(!l.cueaxRead(err) && err == "not open", "read: not open");
        require(l.open(c, err), "open 35: " + err);
        require(wait_state(l, "READY", 3000), "ready 35: " + l.status().state + " " + l.status().why);
        for (int i = 0; i < 100 && l.status().cueax_board.empty(); ++i) sleep_ms(5);
        R14LinkStatus st = l.status();
        require(st.cueax_board.find("default=1 stored=none") != std::string::npos, "read at open: " + st.cueax_board);
        require(l.cueaxRead(err) && wait_op(l, 2000) && l.status().cueax_op == "ok", "read: " + l.status().cueax_op_msg);
        require(!l.cueaxWrite(heave(2001, 2000), true, err), "invalid write refused");
        require(l.cueaxWrite(heave(1000, 2000), true, err), "write: " + err);
        require(!l.cueaxRead(err) && err.find("in hand") != std::string::npos, "one at a time: " + err);
        require(wait_op(l, 3000), "write done");
        st = l.status();
        require(st.cueax_op == "ok" && st.cueax_match, "write ok: " + st.cueax_op + " " + st.cueax_op_msg);
        const r14wire::CueAxReply r = r14wire::parse_cueax(st.cueax_board);
        require(r.ok && r.ax == heave(1000, 2000) && r.stored == r14::cueax::OK && r.saved == heave(1000, 2000), "board holds and saved: " + st.cueax_board);
        require(r.eff[2] == 2000 && r.eff[0] == 0 && r.in_lp_mhz == 0, "eff before any COM:CUE: heave 2000, others off (in_lp 0): " + st.cueax_board);
        require(st.cueax_saved == "CUEAX:saved=1 stored=ok", "saved line: " + st.cueax_saved);
        require(st.cue_board.find("CUE:") == 0, "CUE: read too: " + st.cue_board);
        l.close();
        const std::vector<std::string> tx = tx_lines(log, "COM:CUE");
        const int w = index_of(tx, "COM:CUEAX RESET");
        require(w >= 0 && tx.size() >= size_t(w + 5) && tx[size_t(w + 1)] == "COM:CUEAX heave 1000 2000" && tx[size_t(w + 2)] == "COM:CUEAX SAVE" &&
                tx[size_t(w + 3)] == "COM:CUE?" && tx[size_t(w + 4)] == "COM:CUEAX?", "write lines in order");
        for (const auto& t : tx) require(t.find("COM:CUEAX surge") == std::string::npos && t.find("COM:CUEAX sway") == std::string::npos, "unset axes not sent: " + t);
    }
    {   // A reboot: a new simulated board loads the store. A RAM-only write then differs from the store (shown).
        R14Link l; R14LinkConfig c = cfg35("r14-cueax-reboot.log");
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open reboot: " + err);
        for (int i = 0; i < 100 && l.status().cueax_board.empty(); ++i) sleep_ms(5);
        r14wire::CueAxReply r = r14wire::parse_cueax(l.status().cueax_board);
        require(r.ok && r.ax == heave(1000, 2000) && r.stored == r14::cueax::OK, "boot loads the store: " + l.status().cueax_board);
        require(l.cueaxWrite(heave(1000, 2500), false, err) && wait_op(l, 3000) && l.status().cueax_op == "ok", "RAM write: " + l.status().cueax_op_msg);
        r = r14wire::parse_cueax(l.status().cueax_board);
        require(r.ax == heave(1000, 2500) && r.saved == heave(1000, 2000), "in force 2500, store 2000");
        require(l.status().cueax_op_msg.find("not saved") != std::string::npos, "says not saved: " + l.status().cueax_op_msg);
        l.close();
    }
    {   // A save cut short (the 3rd of 8 writes fails): the write fails; the next boot runs unset (33b) and says bad.
        R14Link l; R14LinkConfig c = cfg35("r14-cueax-cut.log");
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open cut: " + err);
        r14_sim_nvs_fail_at(2);
        require(l.cueaxWrite(heave(1000, 2250), true, err) && wait_op(l, 3000), "cut write");
        require(l.status().cueax_op == "failed" && l.status().cueax_op_msg.find("SAVE not taken") == 0, "cut save fails: " + l.status().cueax_op_msg);
        l.close();
        r14_sim_nvs_fail_at(-1);
        R14Link l2; require(l2.open(cfg35("r14-cueax-cut2.log"), err) && wait_state(l2, "READY", 3000), "open after cut");
        for (int i = 0; i < 100 && l2.status().cueax_board.empty(); ++i) sleep_ms(5);
        const r14wire::CueAxReply r = r14wire::parse_cueax(l2.status().cueax_board);
        require(r.ok && r.ax.is_default() && r.stored == r14::cueax::BAD, "boot after a cut save: unset, bad: " + l2.status().cueax_board);
        // Write it properly again for the plan tests.
        require(l2.cueaxWrite(heave(1000, 2000), true, err) && wait_op(l2, 3000) && l2.status().cueax_op == "ok", "rewrite: " + l2.status().cueax_op_msg);
        l2.close();
    }
    {   // A lying board (it accepts heave but does not apply it): the readback differs and the write is flagged failed.
        r14_sim_cueax_ignore_axis(2);
        R14Link l; require(l.open(cfg35("r14-cueax-lie.log"), err) && wait_state(l, "READY", 3000), "open lie");
        require(l.cueaxWrite(heave(1000, 3000), false, err) && wait_op(l, 3000), "lie write");
        const R14LinkStatus st = l.status();
        require(st.cueax_op == "failed" && st.cueax_op_msg.find("readback differs: heave") == 0 && !st.cueax_match, "flagged: " + st.cueax_op_msg);
        l.close();
        r14_sim_cueax_ignore_axis(-1);
    }
    {   // Refusals: build 33 (no COM:CUEAX; nothing sent), six, during a run.
        const std::string log = "r14-cueax-b33.log";
        R14Link l; R14LinkConfig c = cfg35(log, 33);
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open 33");
        require(!l.cueaxWrite(heave(1000, 2000), true, err) && err.find("build 35") != std::string::npos, "33: write refused: " + err);
        require(!l.cueaxRead(err), "33: read refused");
        l.close();
        require(tx_lines(log, "CUEAX").empty(), "33: no COM:CUEAX line sent");
        R14Link l6; R14LinkConfig c6 = cfg35("r14-cueax-run.log");
        require(l6.open(c6, err) && wait_state(l6, "READY", 3000), "open run");
        l6.setGate(true); require(l6.arm(err), "arm");
        require(wait_state(l6, "STREAMING", 4000), "streaming: " + l6.status().state + " " + l6.status().why);
        require(!l6.cueaxWrite(heave(1000, 2000), true, err) && err.find("between runs") != std::string::npos, "during a run: " + err);
        l6.stop(); require(wait_state(l6, "ENDED", 5000), "ended");
        require(l6.cueaxRead(err) && wait_op(l6, 2000) && l6.status().cueax_op == "ok", "read after the run");
        l6.close();
    }
}

// ── plan (r14_open cueax) ─────────────────────────────────────────
static void run_once(R14Link& l, const char* tag, bool expect_stream, const char* fault = nullptr) {
    std::string err;
    l.setGate(true); require(l.arm(err), std::string(tag) + ": arm " + err);
    if (!expect_stream) {
        for (int i = 0; i < 800 && l.status().state != "FAULT"; ++i) sleep_ms(5);
        require(l.status().state == "FAULT" && (!fault || l.status().why == fault), std::string(tag) + ": " + l.status().state + " " + l.status().why);
        return;
    }
    require(wait_state(l, "STREAMING", 4000), std::string(tag) + ": streaming " + l.status().state + " " + l.status().why);
    uint64_t seq = 1, src = 1000000;
    for (int i = 0; i < 30; ++i) { const float p[6] = {10.0f * float(i % 7), -5.0f, 25.0f, 0, 0, 2.0f}; l.push(sample(seq++, src, p)); src += 10000; sleep_ms(10); }
    l.stop(); require(wait_state(l, "ENDED", 5000), std::string(tag) + ": ended " + l.status().why);
}
static void plan() {
    std::string err;
    // The store holds heave 1000/2000 (page()).
    {   // verify, the values the board holds: streams. The readback is in the setup before COM:ARM.
        const std::string log = "r14-cueax-verify.log";
        R14Link l; R14LinkConfig c = cfg35(log); c.cueax.mode = r14wire::CUEAX_VERIFY; c.cueax.want = heave(1000, 2000);
        require(l.open(c, err), "open verify: " + err);
        require(wait_state(l, "READY", 3000), "ready verify");
        run_once(l, "verify ok", true);
        require(l.status().cueax_arm.find("verify ok") == 0, "verify judged: " + l.status().cueax_arm);
        l.close();
        const std::vector<std::string> tx = tx_lines(log, nullptr);
        const int q = index_of(tx, "COM:CUEAX?", index_of(tx, "COM:CUE 656")), arm = index_of(tx, "COM:ARM ");
        require(q > 0 && arm > q, "COM:CUEAX? after COM:CUE and before COM:ARM: " + std::to_string(q) + " " + std::to_string(arm));
        for (const auto& t : tx) require(t.find("COM:CUEAX RESET") == std::string::npos && t.find("COM:CUEAX SAVE") == std::string::npos && t.find("COM:CUEAX heave") == std::string::npos, "verify writes nothing: " + t);
        // The board feed is raw: every COM:RAW value is the normalised plugin value (no app filter).
        int raws = 0;
        for (const auto& t : tx) if (t.compare(0, 8, "COM:RAW ") == 0) {
            ++raws;
            std::vector<long long> v; size_t i = 8; while (i < t.size()) { size_t j = t.find(' ', i); if (j == std::string::npos) j = t.size(); v.push_back(atoll(t.substr(i, j - i).c_str())); i = j + 1; }
            require(v.size() == 10 && v[5] == -5000 && v[6] == 25000 && v[7] == 0 && v[8] == 0 && v[9] == 2000 && v[4] % 10000 == 0, "COM:RAW raw: " + t);   // token arm 10 n v0..v5
        }
        require(raws >= 20, "raw frames sent: " + std::to_string(raws));
    }
    {   // verify, other values (2500): CUEAX_MISMATCH before COM:ARM; nothing streams.
        const std::string log = "r14-cueax-verify-bad.log";
        R14Link l; R14LinkConfig c = cfg35(log); c.cueax.mode = r14wire::CUEAX_VERIFY; c.cueax.want = heave(1000, 2500);
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open verify bad");
        run_once(l, "verify mismatch", false, "CUEAX_MISMATCH");
        require(l.status().cueax_arm.find("verify MISMATCH: heave") == 0, "says why: " + l.status().cueax_arm);
        l.close();
        const std::vector<std::string> tx = tx_lines(log, nullptr);
        require(index_of(tx, "COM:CUEAX?") > 0 && index_of(tx, "COM:ARM ") < 0 && index_of(tx, "COM:STREAM LIVE") < 0 && index_of(tx, "COM:RAW ") < 0, "nothing armed or streamed");
    }
    {   // set (no save): RESET + heave 2500, streams; the store keeps 2000; verify 2500 then fails on the store.
        const std::string log = "r14-cueax-set.log";
        R14Link l; R14LinkConfig c = cfg35(log); c.cueax.mode = r14wire::CUEAX_SET; c.cueax.want = heave(1000, 2500);
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open set");
        run_once(l, "set", true);
        const r14wire::CueAxReply r = r14wire::parse_cueax(l.status().cueax_board);
        require(r.ax == heave(1000, 2500) && r.saved == heave(1000, 2000) && r.eff[2] == 2500 && r.eff[0] == 4000, "set in force, store kept, eff after COM:CUE 4000: " + l.status().cueax_board);
        l.close();
        const std::vector<std::string> tx = tx_lines(log, nullptr);
        const int rs = index_of(tx, "COM:CUEAX RESET");
        require(rs > index_of(tx, "COM:CUE 656") && tx[size_t(rs + 1)] == "COM:CUEAX heave 1000 2500" && tx[size_t(rs + 2)] == "COM:CUEAX?" && index_of(tx, "COM:ARM ") > rs + 2, "set lines before the arm");
        require(index_of(tx, "COM:CUEAX SAVE") < 0, "no save asked: none sent");
        R14Link l2; R14LinkConfig c2 = cfg35("r14-cueax-set-verify.log"); c2.cueax.mode = r14wire::CUEAX_VERIFY; c2.cueax.want = heave(1000, 2500);
        require(l2.open(c2, err) && wait_state(l2, "READY", 3000), "open after set");   // a new board: boots the store (2000)
        run_once(l2, "verify after RAM set", false, "CUEAX_MISMATCH");
        l2.close();
    }
    {   // set + save: SAVE once per open (two arms, one SAVE), then verify streams on the next boot.
        const std::string log = "r14-cueax-setsave.log";
        R14Link l; R14LinkConfig c = cfg35(log); c.cueax.mode = r14wire::CUEAX_SET; c.cueax.save = true; c.cueax.want = heave(1000, 2000);
        c.cueax.want.gain_milli[0] = 900;
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open set+save");
        run_once(l, "set+save 1", true);
        run_once(l, "set+save 2", true);
        l.close();
        int saves = 0; for (const auto& t : tx_lines(log, "COM:CUEAX SAVE")) { (void)t; ++saves; }
        require(saves == 1, "SAVE once per open: " + std::to_string(saves));
        R14Link l2; R14LinkConfig c2 = cfg35("r14-cueax-setsave-verify.log"); c2.cueax.mode = r14wire::CUEAX_VERIFY; c2.cueax.want = c.cueax.want;
        require(l2.open(c2, err) && wait_state(l2, "READY", 3000), "open verify after save");
        run_once(l2, "verify after save", true);
        l2.close();
        // Back to the goal store (heave 2000 only) for anyone after.
        R14Link l3; R14LinkConfig c3 = cfg35("r14-cueax-restore.log"); c3.cueax.mode = r14wire::CUEAX_SET; c3.cueax.save = true; c3.cueax.want = heave(1000, 2000);
        require(l3.open(c3, err) && wait_state(l3, "READY", 3000), "open restore"); run_once(l3, "restore", true); l3.close();
    }
    {   // A plan on build 33 refuses the arm; none on build 33 sends no COM:CUEAX at all (the lines as before).
        R14Link l; R14LinkConfig c = cfg35("r14-cueax-plan33.log", 33); c.cueax.mode = r14wire::CUEAX_VERIFY; c.cueax.want = heave(1000, 2000);
        require(l.open(c, err) && wait_state(l, "READY", 3000), "open plan 33");
        l.setGate(true); require(l.arm(err), "arm 33"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_CUEAX_NEEDS_BUILD_35", "plan on 33: " + l.status().why);
        l.close();
        const std::string log = "r14-cueax-none33.log";
        R14Link n; require(n.open(cfg35(log, 33), err) && wait_state(n, "READY", 3000), "open none 33");
        run_once(n, "none 33", true); n.close();
        require(tx_lines(log, "CUEAX").empty(), "none on 33: no COM:CUEAX line");
        // none on 35: the arm asks COM:CUEAX? (logged), writes nothing, judges nothing.
        const std::string log35 = "r14-cueax-none35.log";
        R14Link m; require(m.open(cfg35(log35), err) && wait_state(m, "READY", 3000), "open none 35");
        run_once(m, "none 35", true); m.close();
        const std::vector<std::string> tx = tx_lines(log35, "CUEAX");
        for (const auto& t : tx) require(t == "COM:CUEAX?", "none 35 only asks: " + t);
        require(tx.size() >= 2, "none 35: asked at the open and at the arm");
    }
    {   // Open refusals.
        R14Link l; R14LinkConfig c = cfg35("r14-cueax-refuse.log");
        c.cueax.mode = r14wire::CUEAX_VERIFY; c.cueax.want = heave(1000, 30000); require(!l.open(c, err) && err.find("cueax refused") == 0, "bounds: " + err);
        c.cueax.want = heave(1000, 2000); c.cueax.save = true; require(!l.open(c, err) && err.find("save") != std::string::npos, "save with verify: " + err);
        c.cueax.save = false; c.live6 = false; c.setup = {"MCA:preset:moderate", "COM:CUE 656 100000 4000 100"}; c.live.limit = 30000;
        require(!l.open(c, err) && err.find("live6") != std::string::npos, "motor 0: " + err);
    }
}

// ── shaping ────────────────────────────────────────────────────────
static void shaping() {
    std::string err;
    R14Link l; R14LinkConfig c = cfg35("r14-cueax-shape.log");
    require(l.open(c, err) && wait_state(l, "READY", 3000), "open shape");
    tune::AxisShape half; half.gain[2] = 0.5f;
    require(!l.setAxisShaping(half, err) && err.find("one cue engine") != std::string::npos, "app shaping refused: " + err);
    require(!l.axisShaping().any(), "nothing set");
    require(l.setAxisShaping(tune::AxisShape(), err), "identity taken: " + err);
    l.close();
    R14Link t; c.allow_app_shaping = true; c.port = "capture:r14-cueax-shape2.log";
    require(t.open(c, err) && wait_state(t, "READY", 3000) && t.setAxisShaping(half, err), "tests only: allowed");
    t.close();
}

// ── model ──────────────────────────────────────────────────────────
static tune::Lap synth() {
    tune::Lap lap; lap.name = "synthetic"; lap.kind = "capture"; lap.app_applied = false;
    for (int k = 0; k < 1200; ++k) {
        tune::Frame f; f.n = uint32_t(k + 1); f.t_us = int64_t(k) * 10000;
        const double t = k * 0.01;
        for (int i = 0; i < 6; ++i) f.pct[i] = 0;
        f.pct[2] = float((t > 3.0 && t < 3.15 ? 60.0 : 0.0) + 20.0 * std::sin(2 * M_PI * 3.0 * t));   // a jump and texture
        f.pct[0] = float(30.0 * (std::fmod(t, 4.0) < 1.0 ? -1.0 : 0.3));
        f.pct[1] = float(25.0 * std::sin(2 * M_PI * 0.2 * t));
        f.pct[3] = float(10.0 * std::sin(2 * M_PI * 1.1 * t));
        lap.fr.push_back(f);
    }
    return lap;
}
static void model() {
    tune::RigModel m;
    require(m.apply_line("1.0 TX 00 COM:CUEAX heave 1000 2000", tune::Tag::LOG) && m.cueax_lp_mhz[2] == 2000 && m.cueax_gain_milli[2] == 1000, "TX line applied");
    require(m.apply_line("1.0 TX 00 COM:CUEAX RESET", tune::Tag::LOG) && m.cueax_lp_mhz[2] == -1, "RESET applied");
    require(!m.apply_line("1.0 TX 00 COM:CUEAX SAVE", tune::Tag::LOG), "SAVE sets nothing");
    require(m.apply_line("2.0 RX CUEAX:gain_milli=1000,1000,800,1000,1000,1000 lp_mhz=-1,-1,2500,-1,-1,-1 eff_lp_mhz=4000,4000,2500,4000,4000,4000 in_lp_mhz=4000 default=0 stored=ok "
                         "saved_gain_milli=1000,1000,800,1000,1000,1000 saved_lp_mhz=-1,-1,2500,-1,-1,-1", tune::Tag::BOARD) &&
            m.cueax_gain_milli[2] == 800 && m.cueax_lp_mhz[2] == 2500 && m.tag("cueax.lp_mhz") == tune::Tag::BOARD, "readback applied (board tag)");
    std::string err;
    require(m.set("cueax.lp_mhz[2]=2000", tune::Tag::USER, err) && m.cueax_lp_mhz[2] == 2000, "set by key: " + err);
    // JSON round trip keeps the values.
    tune::RigModel j; require(j.from_json(m.to_json(), err) && j.cueax_lp_mhz[2] == 2000 && j.cueax_gain_milli[2] == 800, "json: " + err);
    // Replay: nothing set == every axis written out unset (bit for bit); heave 2 Hz changes heave's cue only.
    tune::RigModel base; base.in_lp_hz = 4.0f; base.cue_gain = 0.656f;
    tune::RigModel expl = base; for (int i = 0; i < 6; ++i) { expl.cueax_gain_milli[i] = 1000; expl.cueax_lp_mhz[i] = -1; }
    tune::RigModel same4 = base; for (int i = 0; i < 6; ++i) same4.cueax_lp_mhz[i] = 4000;
    tune::RigModel hv = base; hv.cueax_lp_mhz[2] = 2000;
    const tune::Lap lap = synth();
    tune::Replay r0, r1, r4, rh;
    require(tune::replay(base, lap, r0, err) && tune::replay(expl, lap, r1, err) && tune::replay(same4, lap, r4, err) && tune::replay(hv, lap, rh, err), "replays: " + err);
    require(r0.fr.size() == lap.fr.size() && r1.fr.size() == r0.fr.size() && rh.fr.size() == r0.fr.size(), "frames");
    size_t heave_diff = 0;
    for (size_t k = 0; k < r0.fr.size(); ++k) {
        require(!memcmp(r0.fr[k].cue, r1.fr[k].cue, sizeof(r0.fr[k].cue)), "unset written out = default, frame " + std::to_string(k));
        require(!memcmp(r0.fr[k].cue, r4.fr[k].cue, sizeof(r0.fr[k].cue)), "all six at 4000 = COM:CUE 4000, frame " + std::to_string(k));
        for (int i : {0, 1, 3, 4, 5}) require(!memcmp(&r0.fr[k].cue[i], &rh.fr[k].cue[i], sizeof(float)), "heave-only: axis " + std::to_string(i) + " frame " + std::to_string(k));
        if (memcmp(&r0.fr[k].cue[2], &rh.fr[k].cue[2], sizeof(float))) ++heave_diff;
    }
    require(heave_diff > 100, "heave changes: " + std::to_string(heave_diff));
    tune::RigModel bad = base; bad.cueax_lp_mhz[2] = 300;
    tune::Replay rb; require(!tune::replay(bad, lap, rb, err) && err.find("CueTune::valid") != std::string::npos, "out of bounds refused: " + err);
}

int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        wire(); printf("wire ok (%ld)\n", checks);
        page(); printf("page ok (%ld)\n", checks);
        plan(); printf("plan ok (%ld)\n", checks);
        shaping(); printf("shaping ok (%ld)\n", checks);
        model(); printf("model ok (%ld)\n", checks);
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 cueax: %ld checks passed\n", checks);
    return 0;
}
