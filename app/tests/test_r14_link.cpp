// Unit tests of the R14 bench output (r14_wire.h, r14_link.h). No serial port is opened: the
// link runs against its simulated board ("capture:<file>").
#include "r14_link.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static std::string hex(const std::vector<uint8_t>& v) { std::string s; char b[4]; for (uint8_t x : v) { snprintf(b, 4, "%02x", x); s += b; } return s; }

static void framing() {
    std::vector<uint8_t> f;
    // FW_PATH.md section 6, computed there by cobs_example.py.
    require(r14wire::frame_command("COM:KEEP 304061644 11", f), "frame");
    require(hex(f) == "1702434f4d3a4b45455020333034303631363434203131" "00", "COM:KEEP frame: " + hex(f));
    require(f.size() == 24, "24 bytes");
    require(!r14wire::frame_command("", f) && !r14wire::frame_command(std::string(253, 'A'), f) && !r14wire::frame_command("A\nB", f), "bad commands");
    // Board -> host: a text line on channel 5, split over two reads, plus a frame of another channel.
    r14wire::Deframer d; std::vector<std::string> lines;
    const std::string t = "COM:ACCEPT kind=2 token=7 arm_id=3\r\n";
    std::vector<uint8_t> b; b.push_back(uint8_t(t.size() + 2)); b.push_back(5); for (char c : t) b.push_back(uint8_t(c)); b.push_back(0);
    d.feed(b.data(), 10, lines); require(lines.empty(), "partial");
    d.feed(b.data() + 10, b.size() - 10, lines);
    require(lines.size() == 1 && lines[0] == "COM:ACCEPT kind=2 token=7 arm_id=3", "line");
    const uint8_t other[] = {3, 6, 1, 0};
    d.feed(other, 4, lines); require(lines.size() == 1 && d.other == 1, "other channel");
    // A COBS block with an inner zero decodes to it.
    std::vector<uint8_t> dec; require(r14wire::Deframer::decode({3, 5, 'A', 2, 'B'}, dec) && dec.size() == 4 && dec[2] == 0, "inner zero");
    require(!r14wire::Deframer::decode({5, 1, 2}, dec), "short block");
}
static void guard() {
    const char* yes[] = {"COM:BUILD?", "COM:STATUS", "COM:LIVE?", "COM:STREAM?", "COM:STOP", "COM:RAW 7 3 10 1 0 0 0 0 0 0",
                         "COM:KEEP 7 3", "COM:ARM 7", "COM:STREAM STOP 7 3", "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60",
                         "COM:STREAM LIVE DRY 7 1 10500 500000 3800 3800 0 50 60", "COM:CUE 450 100000 0 100",
                         "COM:TUNE 20000 10500 0 707 0 2 0 0 0 0 3000 3000 100 50000 500000", "MCA:preset:moderate"};
    for (const char* c : yes) require(r14wire::verb_allowed(c), std::string("refused: ") + c);
    const char* no[] = {"COM:REF 7 1", "COM:TRACK 7 3 10 100", "COM:POSE 7 3 10 0 0 0 0 0 0", "COM:MOVE 7 3 5", "COM:PARK 7 3",
                        "COM:DISARM 7 3", "COM:REARM 7", "COM:RATEMAX 0 250000", "COM:WIDTH 1", "COM:BURST 7 3 200 1 10 10",
                        "COM:PRB ENTER", "COM:PADSEL 1", "COM:ENGMODE 1 20", "COM:LT 7 3 1 100", "COM:STREAM 7 3 500000 2000 1",
                        "COM:STREAM DRY 7 500000 2000 1", "COM:STREAM LIVE 7 3 0 10500 500000 3800 3800 0 50 60",
                        "COM:STREAM LIVE DRY 7 0 10500 500000 3800 3800 0 50 60", "R14:FIELD=1", "R14:FIELD=0", "SET:x", "MCA:TILT 1", ""};
    for (const char* c : no) require(!r14wire::verb_allowed(c), std::string("allowed: ") + c);
    require(r14wire::setup_allowed("COM:CUE 1 2 3") && !r14wire::setup_allowed("COM:ARM 7") && !r14wire::setup_allowed("COM:REF 7 1"), "setup lines");
}
static void values() {
    const float one[6] = {1, 1, 1, 1, 1, 1}, sg[6] = {1, -1, 1, 1, 1, -1};
    float in[6] = {16.641f, -5.803f, 120.0f, -150.0f, NAN, 0.0004f};
    int32_t v[6]; int bad = 0;
    r14wire::normalize(in, sg, one, v, &bad);
    require(v[0] == 16641 && v[1] == 5803 && v[2] == 100000 && v[3] == -100000 && v[4] == 0 && v[5] == 0 && bad == 1, "normalize");
    require(r14wire::raw_line(7, 3, 12, v) == "COM:RAW 7 3 10 12 16641 5803 100000 -100000 0 0", "raw line");
    // Frame index from the game clock.
    r14wire::FrameIndex fi;
    require(fi.next(true, 5000000) == 1 && fi.next(true, 5010000) == 2 && fi.next(true, 5030000) == 4, "steps and a skip");
    require(fi.next(true, 5030000) == 0 && fi.dup == 1, "same step again: not sent");
    require(fi.next(true, 1000) == 5, "clock went back: continue");
    require(fi.next(true, 11000) == 6, "after the rebase");
    require(fi.next(true, 11000 + 500000) == 7 && fi.rebases == 1, "a gap over 11 frames: rebase, +1");
    require(fi.next(false, 0) == 8, "no source time: +1");
    // Bounds.
    r14wire::LiveBounds b;
    require(!r14wire::live_refusal(b), "defaults");
    b.limit = 29001; require(r14wire::live_refusal(b), "limit over the pin counter"); b.limit = 10500;
    b.vmax = 502000; require(r14wire::live_refusal(b), "vmax"); b.vmax = 500000;
    b.w20 = 3801; require(r14wire::live_refusal(b), "w20 over proven"); b.w20 = 3800;
    b.acc = 3801; require(r14wire::live_refusal(b), "acc over proven"); b.acc = 3800;
    b.max_s = 241; require(r14wire::live_refusal(b), "max_s"); b.max_s = 60;
    require(r14wire::live_line(7, 3, false, b) == "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60", "live line");
    require(r14wire::live_line(7, 0, true, b) == "COM:STREAM LIVE DRY 7 1 10500 500000 3800 3800 0 50 60", "live dry line");
    require(r14wire::field_num("COM:state=4 ready=1 ref=1 token=7 arm_id=3 pos=-12", "pos") == -12 &&
            r14wire::field_num("COM:state=4 ready=1", "state") == 4, "fields");
}
static R14Sample sample(uint64_t seq, uint64_t src_us, float surge) {
    R14Sample s; s.seq = seq; s.has_src = true; s.src_us = src_us; s.pct[0] = surge; s.t_host_s = R14Link::qpcSeconds(); return s;
}
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static void link(bool dry) {
    const std::string tag = dry ? "dry: " : "motor: ";
    R14Link l;
    R14LinkConfig c; c.token = 7; c.dry = dry; c.port = "COM3";
    std::string err;
    require(!l.open(c, err) && err.find("COM10") != std::string::npos, tag + "a port other than COM10 refused");
    c.port = "capture:r14-link-test.log"; c.live.w20 = 3900;
    require(!l.open(c, err), tag + "w20 over the proven 3800 refused");
    c.live.w20 = 3800; c.setup = {"COM:ARM 7"};
    require(!l.open(c, err), tag + "a setup line that is not setup");
    c.setup = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100"};
    require(l.open(c, err), tag + "open: " + err);
    require(wait_state(l, "READY", 2000), tag + "not ready: " + l.status().state + " " + l.status().why);
    require(!l.arm(err) && err.find("gate") != std::string::npos, tag + "arm with the gate closed");
    l.setGate(true);
    require(l.arm(err), tag + "arm: " + err);
    require(wait_state(l, "STREAMING", 3000), tag + "not streaming: " + l.status().state + " " + l.status().why);
    // 1 s of samples at 100 Hz.
    uint64_t seq = 1, src = 1000000;
    for (int i = 0; i < 100; i++) { l.push(sample(seq++, src, 10.0f * float(i % 7))); src += 10000; sleep_ms(10); }
    sleep_ms(20);
    R14LinkStatus s = l.status();
    require(s.tx_raw >= 95 && s.tx_raw <= 100, tag + "frames sent " + std::to_string(s.tx_raw));
    require(s.tx_refused == 0 && s.raw_rejects == 0, tag + "refused or rejected frames");
    // A backlog of 5: a pass sends only the newest of what it finds and counts the rest (review M5). The link thread is woken by
    // each push (stage 1) and is time critical, so it may run between two pushes of this burst: then the burst goes out as 2 or 3
    // frames, each the newest at its pass. What must hold: fewer frames than samples, and every sample either sent or counted.
    const uint64_t before = l.status().tx_raw, dec0 = l.status().decimated;
    for (int i = 0; i < 5; i++) { l.push(sample(seq++, src, 1.0f)); src += 10000; }
    sleep_ms(30);
    s = l.status();
    require(s.tx_raw > before && s.tx_raw < before + 5 && (s.tx_raw - before) + (s.decimated - dec0) == 5,
            tag + "backlog: " + std::to_string(s.tx_raw - before) + " sent, " + std::to_string(s.decimated - dec0) + " decimated");
    // Stale: no sample for 300 ms -> HOLDING (KEEP only), then data again.
    sleep_ms(300);
    s = l.status();
    require(s.state == "HOLDING" && s.holds == 1, tag + "stale: " + s.state);
    const uint64_t raw_hold = s.tx_raw, keep_hold = s.tx_keep;
    sleep_ms(300);
    s = l.status();
    require(s.tx_raw == raw_hold && s.tx_keep > keep_hold, tag + "frames while holding, or no KEEP");
    l.push(sample(seq++, src, 2.0f)); src += 10000; sleep_ms(20);
    require(l.status().state == "STREAMING", tag + "data again");
    // The ordered end.
    l.stop();
    require(wait_state(l, "ENDED", 3000), tag + "not ended: " + l.status().state + " " + l.status().why);
    s = l.status();
    require(!s.mismatch && s.diff == 0 && s.last_end.find("STREAM:END") == 0, tag + "end line");
    // Again; this time the gate closes (motion off): an ordered end at once.
    require(l.arm(err), tag + "arm 2: " + err);
    require(wait_state(l, "STREAMING", 3000), tag + "streaming 2");
    l.push(sample(seq++, src, 2.0f)); src += 10000; sleep_ms(20);
    l.bumpStop();
    require(wait_state(l, "ENDED", 3000) && l.status().why == "STREAM_ENDED", tag + "gate: " + l.status().state);
    // Plugin silent past stop_after_ms: an ordered end.
    require(l.arm(err), tag + "arm 3: " + err);
    require(wait_state(l, "STREAMING", 3000), tag + "streaming 3");
    require(wait_state(l, "ENDED", 4000), tag + "silent plugin did not end the run: " + l.status().state);
    l.close();
    require(!l.isOpen(), tag + "close");
    // The log: every frame with its bytes.
    FILE* f = fopen("r14-link-test.log", "r"); require(f != nullptr, "log");
    char line[1024]; int tx = 0, rx = 0, raws = 0, raw_same = 0;
    while (fgets(line, sizeof(line), f)) {
        if (strstr(line, " TX ")) tx++;
        if (strstr(line, " RX ")) rx++;
        // APP_PERFORMANCE_PLAN stage 1: the link formats COM:RAW into a reused buffer; it must be r14wire::raw_line exactly, and
        // the log's hex dump (now written by the log thread) must be the frame of that line.
        if (const char* c = strstr(line, " COM:RAW ")) {
            raws++;
            unsigned long tok = 0, arm = 0, ten = 0, n = 0; long v[6] = {};
            std::string cmd(c + 1); while (!cmd.empty() && (cmd.back() == '\n' || cmd.back() == '\r')) cmd.pop_back();
            if (sscanf(cmd.c_str(), "COM:RAW %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld", &tok, &arm, &ten, &n, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 10) {
                const int32_t vi[6] = {int32_t(v[0]), int32_t(v[1]), int32_t(v[2]), int32_t(v[3]), int32_t(v[4]), int32_t(v[5])};
                std::vector<uint8_t> fr; r14wire::frame_command(cmd, fr);
                std::string hex; char hb[4]; for (uint8_t b : fr) { snprintf(hb, sizeof(hb), "%02x", b); hex += hb; }
                if (cmd == r14wire::raw_line(uint32_t(tok), uint32_t(arm), uint32_t(n), vi) && strstr(line, (" TX " + hex + " ").c_str())) raw_same++;
            }
        }
    }
    fclose(f);
    require(tx > 100 && rx > 5, tag + "log rows");
    require(raws > 95 && raw_same == raws, tag + "COM:RAW lines are r14wire::raw_line with their frame bytes: " + std::to_string(raw_same) + " of " + std::to_string(raws));
}
// REVIEW R10: R14Link::setAxisShaping (the tuning wizard's send). Refusals (not open, an invalid shape, during a run);
// applied from the next arm only and ONE-SHOT (REVIEW R1: the run after it is identity again, with "EV shape identity"
// in the log); the identity path sends the values unchanged; open() and close() clear it. Simulated board only.
static void shaping() {
    std::string err;
    R14Link l; R14LinkConfig c; c.token = 7; c.dry = true; c.port = "capture:r14-link-shape.log";
    c.setup = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100"};
    c.allow_app_shaping = true;   // APP35: the app-side shaping is refused outside unit tests (one cue engine: the ESP)
    tune::AxisShape half; half.gain[0] = 0.5f;
    require(!l.setAxisShaping(half, err) && err == "not open", "shape: refused while not open");
    require(l.open(c, err), "shape: open: " + err);
    require(wait_state(l, "READY", 2000), "shape: not ready: " + l.status().state);
    require(!l.axisShaping().any(), "shape: identity after open");
    tune::AxisShape bad; bad.gain[1] = 5.0f;
    require(!l.setAxisShaping(bad, err) && err.find("shaping") == 0 && !l.axisShaping().any(), "shape: an invalid shape refused, nothing changed");
    tune::AxisShape lp; lp.lp_hz[2] = 60.0f;   // over 0.4 x 100 Hz
    require(!l.setAxisShaping(lp, err) && !l.axisShaping().any(), "shape: a low-pass over 0.4 x the frame rate refused");
    require(l.setAxisShaping(half, err), "shape: set between runs: " + err);
    require(l.axisShaping().gain[0] == 0.5f && l.status().shape_next.find("surge") == 0, "shape: next shape shown");
    l.setGate(true);
    uint64_t seq = 1, src = 1000000;
    auto run = [&](const char* what) {
        require(l.arm(err), std::string("shape: arm ") + what + ": " + err);
        require(wait_state(l, "STREAMING", 3000), std::string("shape: streaming ") + what);
        for (int i = 0; i < 30; i++) { l.push(sample(seq++, src, 20.0f)); src += 10000; sleep_ms(10); }
        sleep_ms(20);
    };
    run("1");
    require(!l.setAxisShaping(half, err) && err.find("between runs") != std::string::npos, "shape: refused during a run");
    require(l.status().shape_run.find("surge g0.50") == 0, "shape: run 1 shaped: " + l.status().shape_run);
    require(!l.axisShaping().any() && l.status().shape_next == "identity", "shape: one-shot (cleared at the run start)");
    l.stop();
    require(wait_state(l, "ENDED", 3000), "shape: run 1 ended");
    run("2");
    require(l.status().shape_run == "identity", "shape: run 2 identity: " + l.status().shape_run);
    l.stop();
    require(wait_state(l, "ENDED", 3000), "shape: run 2 ended");
    // Set again, then close: the next open starts with identity.
    require(l.setAxisShaping(half, err) && l.axisShaping().any(), "shape: set again");
    l.close();
    require(!l.axisShaping().any() && l.status().shape_next == "identity", "shape: close clears it");
    {
        R14Link m; R14LinkConfig d = c; d.port = "capture:r14-link-shape2.log";
        require(m.open(d, err), "shape: reopen: " + err);
        require(wait_state(m, "READY", 2000) && !m.axisShaping().any(), "shape: identity after a new open");
        m.close();
    }
    // The log: run 1's surge is half of run 2's (20 % -> 10000 vs 20000 milli-%); EV shape lines say which applied.
    FILE* f = fopen("r14-link-shape.log", "r"); require(f != nullptr, "shape: log");
    char line[1024]; std::vector<long> ids; std::vector<std::vector<long>> surge; int ev_shaped = 0, ev_identity = 0;
    int order = 0, at_shaped = -1, at_identity = -1, first_raw[2] = {-1, -1};
    while (fgets(line, sizeof(line), f)) {
        ++order;
        if (strstr(line, " EV shape identity")) { ++ev_identity; at_identity = order; continue; }
        if (strstr(line, " EV shape surge g0.50")) { ++ev_shaped; at_shaped = order; continue; }
        const char* r = strstr(line, "COM:RAW "); if (!r || !strstr(line, " TX ")) continue;
        long tok, id, iv, n, v[6];
        if (sscanf(r + 8, "%ld %ld %ld %ld %ld %ld %ld %ld %ld %ld", &tok, &id, &iv, &n, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 10) continue;
        size_t k = 0; while (k < ids.size() && ids[k] != id) ++k;
        if (k == ids.size()) { ids.push_back(id); surge.emplace_back(); if (k < 2) first_raw[k] = order; }
        surge[k].push_back(v[0]);
    }
    fclose(f);
    require(ids.size() == 2 && surge[0].size() >= 20 && surge[1].size() >= 20, "shape: two runs in the log");
    bool r1 = true, r2 = true;
    for (long x : surge[0]) if (x != 10000) r1 = false;
    for (long x : surge[1]) if (x != 20000) r2 = false;
    require(r1, "shape: run 1 surge is 0.5 x 20 % (10000)");
    require(r2, "shape: run 2 surge unchanged (identity path, 20000)");
    require(ev_shaped == 1 && ev_identity == 1, "shape: one EV shape line each");
    require(at_shaped < first_raw[0] && at_identity > first_raw[0] && at_identity < first_raw[1], "shape: EV shape lines before each run's first COM:RAW");
}
// The builds the link arms on: 25, 26 and 37 by default; one build or a set by config; any other
// build answers BOARD_BUILD_NOT_EXPECTED and the arm is refused.
static void builds() {
    struct Case { std::vector<int> expect; int board; bool ok; };
    const Case cases[] = {{{25, 26}, 25, true}, {{25, 26}, 26, true}, {{25, 26}, 24, false}, {{25, 26}, 27, false},
                          {{26}, 26, true}, {{26}, 25, false}, {{25}, 26, false}, {{25}, 25, true}};
    for (const Case& k : cases) {
        std::string tag = "builds {";
        for (int b : k.expect) tag += std::to_string(b) + " ";
        tag += "} board " + std::to_string(k.board) + ": ";
        R14Link l; R14LinkConfig c; c.token = 7; c.dry = true; c.port = "capture:r14-link-builds.log";
        c.expect_build = k.expect; c.sim_build = k.board;
        std::string err;
        require(l.open(c, err), tag + "open: " + err);
        require(wait_state(l, "READY", 2000), tag + "not ready: " + l.status().state);
        const R14LinkStatus s = l.status();
        require(s.build_line.find("build=" + std::to_string(k.board) + " ") != std::string::npos, tag + "build line " + s.build_line);
        require(s.why == (k.ok ? "BOARD_ANSWERED" : "BOARD_BUILD_NOT_EXPECTED"), tag + s.why);
        l.setGate(true);
        if (k.ok) {
            require(l.arm(err), tag + "arm: " + err);
            require(wait_state(l, "STREAMING", 3000), tag + "not streaming: " + l.status().state);
            l.stop();
            require(wait_state(l, "ENDED", 3000), tag + "not ended");
        } else {
            l.arm(err);
            sleep_ms(100);
            require(l.status().state != "STREAMING" && l.status().state != "ARMING" && l.status().why == "ARM_REFUSED_BUILD",
                    tag + "armed on another build: " + l.status().state + " " + l.status().why);
        }
        l.close();
    }
    // The default is exactly {25, 26, 37} (APP39b: 37, the board's firmware now); an empty set or a build out of range is refused at open.
    R14LinkConfig d; require(d.expect_build == std::vector<int>({25, 26, 37}), "default builds");
    R14Link l; R14LinkConfig c; c.token = 7; c.dry = true; c.port = "capture:r14-link-builds.log"; std::string err;
    c.expect_build = {}; require(!l.open(c, err) && err.find("expect_build") != std::string::npos, "empty build set refused");
    c.expect_build = {0}; require(!l.open(c, err) && err.find("expect_build") != std::string::npos, "build 0 refused");
    c.expect_build = {25, 26, 27, 28, 29, 30, 31, 32, 33}; require(!l.open(c, err), "nine builds refused");
}

// Six-axis engine-0 RAW mode (explicit option, build 26d): verbs, caps, setup, and a run against the
// simulated board: ARM -> state 4 -> COM:RAW (no COM:STREAM) -> COM:PARK -> disarmed, reference kept.
static const std::vector<std::string> kSixSetup = {"MCA:preset:moderate", "COM:CUE 250 100000 0 100",
    "COM:TUNE 185000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000", "COM:TILT 70 70 500 3000 4000 0"};
static void six_wire() {
    const char* yes[] = {"COM:PARK 7 3", "COM:TILT 70 70 500 3000 4000 0", "COM:TILT OFF", "COM:TILT?", "COM:AXES?", "COM:POSE?",
                         "COM:RAW 7 3 10 1 0 0 0 0 0 0", "COM:KEEP 7 3", "COM:ARM 7", "COM:STATUS", "COM:BUILD?", "COM:STOP",
                         "COM:CUE 250 100000 0 100", "MCA:preset:moderate", "COM:TUNE 185000 10500 0 707 1 8 0 0"};
    for (const char* c : yes) require(r14wire::verb_allowed(c, true), std::string("six refused: ") + c);
    const char* no[] = {"COM:REF 7 63", "COM:STREAM LIVE 7 3 1 10500 500000 3800 3800 0 50 60", "COM:STREAM STOP 7 3", "COM:LIVE?",
                        "COM:STREAM?", "COM:DISARM 7 3", "COM:REARM 7", "COM:POSE 7 3 10 0 0 0 0 0 0", "COM:TRACK 7 3 10 100",
                        "COM:RATEMAX 0 250000", "COM:PADSEL 1", "COM:ENGMODE 1 20", "R14:FIELD=1", "COM:LT 7 3 1 100", ""};
    for (const char* c : no) require(!r14wire::verb_allowed(c, true), std::string("six allowed: ") + c);
    // The motor-0 LIVE output never parks or tilts.
    require(!r14wire::verb_allowed("COM:PARK 7 3") && !r14wire::verb_allowed("COM:TILT OFF") && !r14wire::verb_allowed("COM:AXES?"), "live: six verbs");
    require(r14wire::setup_allowed("COM:TILT OFF", true) && !r14wire::setup_allowed("COM:TILT OFF"), "tilt is a six setup line only");
    r14wire::SixBounds b;
    require(!r14wire::six_bounds_refusal(b), "six default caps");
    b.rate_cap = 250001; require(r14wire::six_bounds_refusal(b) != nullptr, "rate cap over the firmware"); b.rate_cap = 185000;
    b.window_cap = 10501; require(r14wire::six_bounds_refusal(b) != nullptr, "window cap over the firmware"); b.window_cap = 10500;
    b.tilt_max_cap = 15001; require(r14wire::six_bounds_refusal(b) != nullptr, "tilt cap over the firmware"); b.tilt_max_cap = 4000;
    require(!r14wire::six_setup_refusal(kSixSetup, b), "the recommended setup");
    auto with = [&](int i, const std::string& l) { std::vector<std::string> v = kSixSetup; v[i] = l; return v; };
    auto is = [](const char* r, const char* want) { return r && !strcmp(r, want); };
    require(is(r14wire::six_setup_refusal(with(2, "COM:TUNE 250000 10500 0 707 1 8 0 0"), b), "TUNE_RATE_OVER_CAP"), "rate over cap");
    require(is(r14wire::six_setup_refusal(with(2, "COM:TUNE 185000 10600 0 707 1 8 0 0"), b), "TUNE_WINDOW_OVER_CAP"), "window over cap");
    require(is(r14wire::six_setup_refusal(with(2, "COM:TUNE 185000 10500 0"), b), "TUNE_FIELDS"), "short tune");
    require(is(r14wire::six_setup_refusal(with(3, "COM:TILT 200 70 500 3000 4000 0"), b), "TILT_K_OVER_CAP"), "tilt k over cap");
    require(is(r14wire::six_setup_refusal(with(3, "COM:TILT 70 -200 500 3000 4000 0"), b), "TILT_K_OVER_CAP"), "tilt k negative over cap");
    require(is(r14wire::six_setup_refusal(with(3, "COM:TILT 70 70 500 3000 8000 0"), b), "TILT_MAX_OVER_CAP"), "tilt max over cap");
    require(is(r14wire::six_setup_refusal(with(3, "COM:TILT 70 70 500 0 4000 0"), b), "TILT_RATE"), "no tilt rate limit");
    require(is(r14wire::six_setup_refusal(with(3, "COM:TILT 70 70 500 3000 4000"), b), "TILT_FIELDS"), "tilt fields");
    require(!r14wire::six_setup_refusal(with(3, "COM:TILT OFF"), b), "tilt off is a setup");
    require(!r14wire::six_setup_refusal(with(3, "COM:TILT 70 -70 500 3000 4000 0 1000 1500 1500"), b), "tilt with full scale");
    std::vector<std::string> v = kSixSetup; v.pop_back();
    require(is(r14wire::six_setup_refusal(v, b), "SETUP_NOT_ONE_EACH"), "no tilt line");
    v = kSixSetup; v.push_back(kSixSetup[2]);
    require(is(r14wire::six_setup_refusal(v, b), "SETUP_NOT_ONE_EACH"), "two tunes");
}
static void six_link() {
    R14Link l; R14LinkConfig c; c.token = 9; c.six = true; c.port = "capture:r14-link-six.log"; c.setup = kSixSetup;
    std::string err;
    c.dry = true; require(!l.open(c, err) && err.find("dry") != std::string::npos, "six with dry refused"); c.dry = false;
    c.setup.pop_back(); require(!l.open(c, err) && err.find("SETUP_NOT_ONE_EACH") != std::string::npos, "six without COM:TILT refused: " + err);
    c.setup = kSixSetup; c.six_bounds.rate_cap = 150000;
    require(!l.open(c, err) && err.find("TUNE_RATE_OVER_CAP") != std::string::npos, "tune over the session cap: " + err);
    c.six_bounds.rate_cap = 185000;
    c.expect_commit = "XYZ"; require(!l.open(c, err), "expect_commit not hex"); c.expect_commit.clear();
    require(l.open(c, err), "six open: " + err);
    require(wait_state(l, "READY", 2000), "six ready: " + l.status().state + " " + l.status().why);
    l.setGate(true);
    require(l.arm(err), "six arm: " + err);
    require(wait_state(l, "STREAMING", 3000), "six streaming: " + l.status().state + " " + l.status().why);
    require(l.status().why == "ARMED_SIX", "six: straight to streaming at state 4, " + l.status().why);
    uint64_t seq = 1, src = 1000000;
    for (int i = 0; i < 150; i++) { l.push(sample(seq++, src, 5.0f * float(i % 9))); src += 10000; sleep_ms(10); }
    R14LinkStatus s = l.status();
    require(s.tx_raw >= 140 && s.raw_rejects == 0 && s.tx_refused == 0, "six frames " + std::to_string(s.tx_raw));
    l.stop();
    require(wait_state(l, "ENDED", 5000), "six park: " + l.status().state + " " + l.status().why);
    s = l.status();
    require(s.why == "PARKED" && s.last_end == "SIX:PARKED_REFERENCE_KEPT after=STOP_REQUESTED" && !s.mismatch, "six end: " + s.last_end);
    require(s.last_axes.find("AXES:") == 0, "six: AXES? after the park");
    // Again; the gate closes: a park at once.
    require(l.arm(err), "six arm 2: " + err);
    require(wait_state(l, "STREAMING", 3000), "six streaming 2");
    l.push(sample(seq++, src, 2.0f)); src += 10000; sleep_ms(30);
    l.bumpStop();
    require(wait_state(l, "ENDED", 5000) && l.status().last_end == "SIX:PARKED_REFERENCE_KEPT after=GATE_CLOSED", "six gate: " + l.status().last_end);
    // The plugin silent: a park after stop_after_ms.
    require(l.arm(err), "six arm 3: " + err);
    require(wait_state(l, "STREAMING", 3000), "six streaming 3");
    require(wait_state(l, "ENDED", 5000) && l.status().last_end == "SIX:PARKED_REFERENCE_KEPT after=PLUGIN_SILENT", "six silent: " + l.status().last_end);
    l.close();
    // The log: no COM:STREAM verb, no COM:LIVE?, COM:PARK sent, the setup (with COM:TILT) before every COM:ARM,
    // and never more than 4 status polls in any 1 s while a run is in hand.
    FILE* f = fopen("r14-link-six.log", "r"); require(f != nullptr, "six log");
    char line[1024]; int park = 0, arm = 0, tilt = 0; std::vector<double> polls; bool streaming = false;
    while (fgets(line, sizeof(line), f)) {
        const bool tx = strstr(line, " TX ") != nullptr;
        require(!tx || (!strstr(line, "COM:STREAM") && !strstr(line, "COM:LIVE?")), std::string("six sent a LIVE verb: ") + line);
        if (strstr(line, "EV state") && strstr(line, "-> STREAMING")) streaming = true;
        if (strstr(line, "EV state") && strstr(line, "-> STOPPING")) streaming = false;
        if (tx && strstr(line, "COM:PARK ")) park++;
        if (tx && strstr(line, "COM:ARM ")) arm++;
        if (tx && strstr(line, "COM:TILT 70 70 500 3000 4000 0")) tilt++;
        if (streaming && tx && strstr(line, "COM:STATUS")) polls.push_back(atof(line));
    }
    fclose(f);
    require(park == 3 && arm == 3 && tilt == 3, "six log: park " + std::to_string(park) + " arm " + std::to_string(arm) + " tilt " + std::to_string(tilt));
    require(polls.size() >= 4, "six: status polls while streaming");
    for (size_t i = 4; i < polls.size(); i++) require(polls[i] - polls[i - 4] >= 1.0, "six: more than 4 polls in 1 s");
    // expect_commit: the simulated board's commit is "simulated"; a pinned commit refuses the arm.
    R14Link m; R14LinkConfig d = c; d.expect_commit = "0519888"; d.port = "capture:r14-link-six2.log";
    require(m.open(d, err), "six open pinned: " + err);
    require(wait_state(m, "READY", 2000) && m.status().why == "BOARD_BUILD_NOT_EXPECTED", "six pinned commit: " + m.status().why);
    m.setGate(true); m.arm(err); sleep_ms(100);
    require(m.status().why == "ARM_REFUSED_BUILD", "six armed on another commit: " + m.status().why);
    m.close();
}
#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")
#endif
int main() {
#ifdef _WIN32
    timeBeginPeriod(1);   // the test's own 10 ms pushes (the app sets it too)
#endif
    try {
        framing();
        guard();
        values();
        link(true);
        link(false);
        builds();
        shaping();
        six_wire();
        six_link();
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 link: %ld checks passed\n", checks);
    return 0;
}
