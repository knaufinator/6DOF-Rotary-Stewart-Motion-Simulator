// g31b (REVIEW8 R8-1): the motor-0 LIVE output (the default mode of r14_link.h, not six, not live6) against a strict
// fake board of build 31 at gear 1 (READ-FROM-CODE t31k bd3ab31: R14Commission.cpp STREAM:END, the CUE_CLIP guard
// around line 1361, COM:STOP -> R14CommissionModel.h abort()/hold(): a stream run faults and drops the reference).
//   clean      COM:STREAM STOP from the host: ENDED STREAM_ENDED, end CONSOLE_STOP, board_ended false
//   own end    the board ends the run itself mid-stream (CUE_CLIP, HOST_SILENT, LIVE_DIVERGENCE, TIME_BUDGET): ENDED
//              BOARD_ENDED_<end>, the end kept, no COM:STREAM STOP into the ended run, at most 2 COM:RAW after it
//   late end   the board refuses frames first and prints its end 0.4 s later (after the link's 20-reject ordered
//              stop): the end that comes during STOPPING is taken (it was cleared before g31b: END_NOT_SEEN)
//   race       the host asks for the stop just as the board ends the run: ENDED, board_ended
//   mismatch   the board's own end with booked != pin: FAULT BOOKED_PIN_DISAGREE
//   fault end  the board ends the run by a fault (STREAM:END phase=6): FAULT BOARD_END_FAULT at once, the reason kept
//   estop      COM:STOP mid-stream: the reply, STREAM:END end=STOP_OR_EXTERNAL_FAULT phase=6 booked = pin, the
//              counts frozen at the stop in every COM:STATUS after it (FAULT ESTOP_SENT_REFERENCE_DROPPED, the link's
//              own state; not an error of the link)
//   polls      never more than 4 queries in any 1 s while a run is in hand, nor while stopping
#include "r14_link.h"
#include "r14_wire6.h"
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

class FakeM0 {
public:
    std::string end_name = "CUE_CLIP";
    int end_at = -1;                 // the board ends the run itself after this many COM:RAW (-1 never)
    int end_delay_ms = 0;            // ... and prints its STREAM:END this much later (frames refused meanwhile)
    long long booked = 379, pin = 379;
    int end_phase = 11;              // 11: an ordered end of the stream; 6: a fault
    std::vector<std::string> violations, rx;
    std::vector<double> poll_t;      // queries while a run is in hand or ending
    int raw = 0, raw_after_end = 0, stop_after_end = 0, stops = 0;
    double t_end_line = 0, t_estop_rx = 0;
    std::mutex mu;
    bool write(const uint8_t* p, size_t n) {
        std::lock_guard<std::mutex> g(mu);
        for (size_t i = 0; i < n; i++) {
            if (p[i] != 0) { in.push_back(p[i]); continue; }
            std::vector<uint8_t> dec;
            if (!r14wire::Deframer::decode(in, dec) || dec.size() < 2 || dec[0] != 0x02) violations.push_back("bad frame");
            else on(std::string(dec.begin() + 1, dec.end()));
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
    int phase = 0; uint32_t arm = 0; bool streaming = false, ended = false, ref = true; long long pos = 0;
    double t_arm = 0, t_keep = 0, t_ended = 0, t_home = 0; bool end_pending = false; int seq = 70;
    std::string reason = "MANUAL_RELATIVE_REFERENCE";
    void say(const std::string& s) {
        const std::string t = s + "\r\n";
        out.push_back(uint8_t(t.size() + 2)); out.push_back(0x05); for (char c : t) out.push_back(uint8_t(c)); out.push_back(0);
    }
    void accept(int k) { say("COM:ACCEPT kind=" + std::to_string(k) + " token=11 arm_id=" + std::to_string(arm)); }
    void reject(int k) { say("COM:REJECT kind=" + std::to_string(k) + " token=11 arm_id=" + std::to_string(arm)); }
    void end_line(const std::string& why, int ph, long long b, long long pn) {
        char s[300];
        snprintf(s, sizeof(s), "STREAM:END seq=%d dry=0 open_step=0 detail=0 end=%s phase=%d booked=%lld pin=%lld diff=%lld fault=0 dead=0 quiet=1 done=0 cycles=0 pulses=692873 underruns=0 refused=0 live=1 n500=2159",
                 ++seq, why.c_str(), ph, b, pn, b - pn);
        say(s); t_end_line = R14Link::qpcSeconds();
    }
    void board_end(double now) {           // the board's own end (stream_stop(..., end_name)): frames refused from now on
        streaming = false; ended = true; t_ended = now; end_pending = true; pos = booked;
    }
    void tick() {
        const double now = R14Link::qpcSeconds();
        if (phase == 1 && now - t_arm > 0.33) { phase = 4; reason = "ARMED_AXIS0_ONLY"; }
        if (streaming && now - t_keep > 0.25) { violations.push_back("lease lapsed"); end_name = "HOST_SILENT"; board_end(now); }
        if (end_pending && now - t_ended >= end_delay_ms / 1000.0) {
            end_pending = false; end_line(end_name, end_phase, booked, pin);
            if (end_phase == 6) { phase = 6; ref = false; reason = "SERVO_ALARM_FAULT"; }
            else { phase = 11; t_home = now; }   // engine 0 walks the booked count home
        }
        if (ended && phase == 11 && t_home > 0 && now - t_home > 0.13) { phase = 0; pos = 0; t_home = 0; reason = "STREAM_DONE_DISARMED_REFERENCE_KEPT"; }
    }
    void status() {
        say("COM:state=" + std::to_string(phase) + " ready=1 ref=" + (ref ? "1" : "0") + " token=11 arm_id=" + std::to_string(arm) + " pos=" + std::to_string(pos) +
            " target=" + std::to_string(pos) + " pad=" + std::to_string(pos) + " mask=1 goal=0 span=0 perr=0 raw_estop=0 reason=" + reason + " exact=1");
    }
    void on(const std::string& c) {
        const double now = R14Link::qpcSeconds();
        rx.push_back(c);
        if (!r14wire::verb_allowed(c)) violations.push_back("a verb outside the motor-0 set: " + c);
        if ((streaming || ended || phase == 6) && (c == "COM:STATUS" || c.back() == '?')) poll_t.push_back(now);
        if (c == "COM:BUILD?") { say("BUILD:rev=11 build=31 commit=fake mark=b gear=1 limit_md=60000 net=0"); return; }
        if (c == "COM:GEAR?") { say("GEAR:gear=1 confirmed=1 arm_ok=1 why=NONE ppd_milli=1388889 live_max=83333 ceiling=83333 default=27776 m0_window=83333 div_default=4000 div_max=42000 limit_md=60000"); return; }
        if (c == "COM:LIMIT?") { say("LIMIT:deg=60.000 milli=60000 min_milli=1000 max_milli=60000 default_milli=60000 stored=0 nvs=1 gear=1 counts=83333 counts_g1=83333 counts_g2=41666"); return; }
        if (c == "COM:STATUS") { status(); return; }
        if (c == "COM:LIVE?") { say("LIVE:state=" + std::to_string(streaming ? 2 : ended ? 4 : 0) + " live=1 running=" + (streaming ? "1" : "0") + " feeds=" + std::to_string(raw) + " pose=0,0 booked=0 pad=" + std::to_string(pos) + " n500=0 peak=0,0"); return; }
        if (r14wire::starts(c, "MCA:preset:")) { say("MCA:preset=" + c.substr(11)); return; }
        if (r14wire::starts(c, "COM:CUE ")) { accept(12); return; }
        if (r14wire::starts(c, "COM:TUNE ")) { accept(7); return; }
        if (r14wire::starts(c, "COM:ARM ")) { if (phase != 0) { reject(2); return; } ++arm; phase = 1; t_arm = now; reason = "ARMING_ALL_SIX_TORQUE"; accept(2); return; }
        if (r14wire::starts(c, "COM:KEEP ")) { if (streaming || phase == 1 || phase == 4) t_keep = now; accept(3); return; }
        if (r14wire::starts(c, "COM:STREAM LIVE ")) {
            std::vector<long long> v; r14wire::int_fields(c, 16, v);
            if (v.size() != 10 || v[0] != 11 || v[1] != (long long)arm || v[2] != 1) violations.push_back("live line " + c);
            if (phase != 4) { violations.push_back("LIVE before state 4"); reject(23); return; }
            phase = 11; streaming = true; ended = false; t_keep = now; raw = 0; reason = "STREAMING"; accept(23); return;
        }
        if (r14wire::starts(c, "COM:RAW ")) {
            if (!streaming) { if (ended) raw_after_end++; else violations.push_back("RAW outside a run"); reject(11); return; }
            ++raw; t_keep = now; pos = (raw * 7) % 300;
            if (end_at >= 0 && raw == end_at) board_end(now);
            return;
        }
        if (r14wire::starts(c, "COM:STREAM STOP ")) {
            ++stops;
            if (streaming) { accept(22); end_name = "CONSOLE_STOP"; end_phase = 11; booked = pin = -32; board_end(now); end_delay_ms = 27; return; }
            if (ended) stop_after_end++;
            reject(22); return;
        }
        if (c == "COM:STOP") {
            t_estop_rx = now;
            say("COM:STOP requested; pulse inhibit asserted");
            if (streaming) {
                // A stream run: the hard stop faults and drops the reference (hold(): phase STREAM -> fault); the
                // stream's books are printed with the counts frozen where the stop found them.
                streaming = false; ended = true; phase = 6; ref = false; reason = "STOP_OR_EXTERNAL_FAULT";
                end_line("STOP_OR_EXTERNAL_FAULT", 6, pos, pos);
            }
            return;
        }
        violations.push_back("unknown " + c); say("COM:ERR invalid command or bounds");
    }
};
struct FwdPort : R14Port {
    FakeM0* b;
    explicit FwdPort(FakeM0* x) : b(x) {}
    bool write(const uint8_t* p, size_t n) override { return b->write(p, n); }
    int read(uint8_t* p, size_t n) override { return b->read(p, n); }
    void close() override {}
};
static R14LinkConfig cfg(FakeM0* fb, const char* log) {
    R14LinkConfig c; c.token = 11; c.port = "fake"; c.allow_any_port = true; c.expect_build = {31}; c.expect_gear = 1;
    c.port_factory = [fb]() -> R14Port* { return new FwdPort(fb); };
    c.live.limit = 8000; c.live.vmax = 500000; c.live.w20 = 3800; c.live.acc = 3800; c.live.w100 = 3800; c.live.max_s = 130;
    c.setup = {"MCA:preset:moderate", "COM:CUE 112 100000 0 100", "COM:TUNE 20000 8000 0 707 0 8 0 0 0 0 3000 3000 100 50000 500000"};
    c.log_path = log; c.stop_after_ms = 5000;
    return c;
}
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static void push_n(R14Link& l, uint64_t& seq, uint64_t& src, int n) {
    for (int i = 0; i < n; i++) {
        R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = src; s.pct[0] = float(30.0 * std::sin(0.05 * double(seq))); s.t_host_s = R14Link::qpcSeconds();
        l.push(s); src += 10000; sleep_ms(10);
    }
}
static void armed(R14Link& l, R14LinkConfig& c, const std::string& tag) {
    std::string err;
    require(l.open(c, err), tag + "open: " + err);
    require(wait_state(l, "READY", 3000), tag + "ready: " + l.status().state + " " + l.status().why);
    l.setGate(true);
    require(l.arm(err), tag + "arm: " + err);
    require(wait_state(l, "STREAMING", 3000), tag + "streaming: " + l.status().state + " " + l.status().why);
}
static void polls_ok(FakeM0& fb, const std::string& tag) {
    for (size_t i = 4; i < fb.poll_t.size(); i++) require(fb.poll_t[i] - fb.poll_t[i - 4] >= 1.0, tag + "more than 4 queries in 1 s");
}
static void no_violations(FakeM0& fb, const std::string& tag) {
    for (const auto& v : fb.violations) printf("  violation: %s\n", v.c_str());
    require(fb.violations.empty(), tag + "fake board violations: " + std::to_string(fb.violations.size()));
}

static void clean() {
    const std::string tag = "clean: ";
    FakeM0 fb; R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-clean.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 100);
    l.stop();
    require(wait_state(l, "ENDED", 3000), tag + l.status().state + " " + l.status().why);
    const R14LinkStatus s = l.status();
    require(s.why == "STREAM_ENDED" && s.board_end == "CONSOLE_STOP" && !s.board_ended && s.booked == -32 && s.pin == -32 && !s.mismatch, tag + s.why + " " + s.last_end);
    l.close();
    std::lock_guard<std::mutex> g(fb.mu);
    require(fb.stops == 1 && fb.stop_after_end == 0, tag + "one COM:STREAM STOP");
    no_violations(fb, tag); polls_ok(fb, tag);
}
static void own_end(const char* name) {
    const std::string tag = std::string("own end ") + name + ": ";
    FakeM0 fb; fb.end_name = name; fb.end_at = 50;
    R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-own.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 80);
    require(wait_state(l, "ENDED", 3000), tag + l.status().state + " " + l.status().why);
    const R14LinkStatus s = l.status();
    require(s.why == std::string("BOARD_ENDED_") + name && s.board_end == name && s.end_reason == name && s.board_ended, tag + s.why + " " + s.end_reason);
    require(s.booked == 379 && s.pin == 379 && s.diff == 0 && !s.mismatch && s.end_rx_s > 0, tag + "books " + s.last_end);
    l.close();
    std::lock_guard<std::mutex> g(fb.mu);
    require(fb.stops == 0, tag + "a COM:STREAM STOP was sent into the ended run");
    require(fb.raw_after_end <= 2, tag + std::to_string(fb.raw_after_end) + " COM:RAW after the board's end");
    no_violations(fb, tag); polls_ok(fb, tag);
}
static void late_end() {
    const std::string tag = "late end: ";
    FakeM0 fb; fb.end_at = 30; fb.end_delay_ms = 400;
    R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-late.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 70);
    require(wait_state(l, "ENDED", 4000), tag + l.status().state + " " + l.status().why);
    const R14LinkStatus s = l.status();
    require(s.why == "BOARD_ENDED_CUE_CLIP" && s.board_ended && s.booked == 379 && !s.mismatch, tag + s.why + " " + s.last_end);
    require(s.raw_rejects >= 20, tag + "rejects " + std::to_string(s.raw_rejects));
    l.close();
    std::lock_guard<std::mutex> g(fb.mu);
    require(fb.stops == 1 && fb.stop_after_end == 1, tag + "the 20-reject ordered stop reached the ended run once");
    no_violations(fb, tag); polls_ok(fb, tag);
}
static void race() {
    for (int k = 0; k < 6; k++) {
        const std::string tag = "race " + std::to_string(k) + ": ";
        FakeM0 fb; fb.end_at = 40;
        R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-race.log");
        armed(l, c, tag);
        uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 40);
        if (k) sleep_ms(k - 1);
        l.stop();
        require(wait_state(l, "ENDED", 3000), tag + l.status().state + " " + l.status().why);
        const R14LinkStatus s = l.status();
        // The stop may reach the board before its 40th frame (then the host ended it: CONSOLE_STOP) or after (CUE_CLIP).
        const bool own = s.board_end == "CUE_CLIP";
        require((own || s.board_end == "CONSOLE_STOP") && s.board_ended == own && s.why == (own ? "BOARD_ENDED_CUE_CLIP" : "STREAM_ENDED") &&
                s.booked == (own ? 379 : -32) && !s.mismatch, tag + s.why + " " + s.last_end);
        printf("  race %d: %s\n", k, s.why.c_str());
        l.close();
        std::lock_guard<std::mutex> g(fb.mu);
        require(fb.stops <= 1, tag + "stops");
        no_violations(fb, tag);
    }
}
static void mismatch() {
    const std::string tag = "mismatch: ";
    FakeM0 fb; fb.end_at = 30; fb.pin = 378;
    R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-mis.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 50);
    require(wait_state(l, "FAULT", 3000) && l.status().why == "BOOKED_PIN_DISAGREE" && l.status().mismatch, tag + l.status().state + " " + l.status().why);
    l.close();
}
static void fault_end() {
    const std::string tag = "fault end: ";
    FakeM0 fb; fb.end_at = 30; fb.end_phase = 6; fb.end_name = "SERVO_ALARM_FAULT";
    R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-fault.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 50);
    require(wait_state(l, "FAULT", 2000) && l.status().why == "BOARD_END_FAULT" && l.status().end_reason == "SERVO_ALARM_FAULT", tag + l.status().state + " " + l.status().why);
    l.close();
}
static void estop() {
    const std::string tag = "estop: ";
    FakeM0 fb; R14Link l; R14LinkConfig c = cfg(&fb, "r14-m0-estop.log");
    armed(l, c, tag);
    uint64_t seq = 1, src = 1000000; push_n(l, seq, src, 77);
    l.estop();
    require(wait_state(l, "FAULT", 1000) && l.status().why == "ESTOP_SENT_REFERENCE_DROPPED", tag + l.status().state + " " + l.status().why);
    sleep_ms(2700);                         // the FAULT state polls COM:STATUS at 2 Hz: 5 polls
    const R14LinkStatus s = l.status();
    require(s.board_end == "STOP_OR_EXTERNAL_FAULT" && s.booked == s.pin && s.diff == 0 && !s.mismatch, tag + "books " + s.last_end);
    require(s.estop_tx_s > 0 && s.end_rx_s >= s.estop_tx_s, tag + "times");
    require(s.pos == s.booked && s.pad == s.booked && s.board_state == 6, tag + "frozen at the books: pos " + std::to_string(s.pos) + " pad " + std::to_string(s.pad));
    l.close();
    // The log: the COM:STOP, its reply, the end, then >= 5 COM:STATUS answers with the same pos and pad.
    FILE* f = fopen("r14-m0-estop.log", "r"); require(f != nullptr, tag + "log");
    char line[1024]; double t_tx = 0, t_reply = 0, t_end = 0; int after = 0; long long p0 = -999999; bool same = true;
    while (fgets(line, sizeof(line), f)) {
        const double t = atof(line);
        if (strstr(line, " TX ") && strstr(line, "COM:STOP") && !strstr(line, "COM:STOP ")) t_tx = t;
        else if (t_tx && strstr(line, " RX ") && strstr(line, "COM:STOP requested; pulse inhibit asserted")) t_reply = t;
        else if (t_tx && strstr(line, " RX ") && strstr(line, "STREAM:END ")) t_end = t;
        else if (t_end && strstr(line, " RX ") && strstr(line, "COM:state=")) {
            const long long p = r14wire::field_num(line, "pos"), d = r14wire::field_num(line, "pad");
            if (p0 == -999999) p0 = p;
            same = same && p == p0 && d == p0; after++;
        }
    }
    fclose(f);
    require(t_tx > 0 && t_reply >= t_tx && t_end >= t_tx, tag + "stop, reply and end in the log");
    require(after >= 5 && same && p0 == s.booked, tag + "frozen counts in " + std::to_string(after) + " statuses");
    printf("  estop: reply %.2f ms, end %.2f ms after the COM:STOP (fake board), %d statuses frozen at %lld\n", (t_reply - t_tx) * 1e3, (t_end - t_tx) * 1e3, after, p0);
    std::lock_guard<std::mutex> g(fb.mu);
    no_violations(fb, tag); polls_ok(fb, tag);
}
#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")
#endif
int main() {
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
    try {
        clean();
        for (const char* n : {"CUE_CLIP", "HOST_SILENT", "LIVE_DIVERGENCE", "TIME_BUDGET"}) own_end(n);
        late_end();
        race();
        mismatch();
        fault_end();
        estop();
    } catch (const std::exception& e) {
        printf("FAIL: %s\n", e.what()); return 1;
    }
    printf("r14 motor-0 end: %ld checks passed\n", checks);
    return 0;
}
