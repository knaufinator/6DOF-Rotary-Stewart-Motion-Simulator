// Tests for the simulated board transport (app/src/r14_sim_board.*) and the Test Sequences
// link driver (app/src/test_sequence_driver.*).
//
// The first group runs the Sequencer through r14sim::SimTransport on the test's own thread
// with an injected clock. The second group runs tseq::Driver: its real link thread on the
// wall clock against port "sim", so those cases take real time (about 2 minutes in all,
// most of it the 60 s lap step; TSEQ_SOAK_S shortens that one). No serial port, no hardware.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "automation.h"
#include "baked_run.h"
#include "cobs.h"
#include "r14_sim_board.h"
#include "test_sequence.h"
#include "test_sequence_driver.h"

using namespace tseq;

static int g_checks = 0, g_failed = 0;
static const char* g_test = "";
#define CHECK(cond) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, g_test, #cond); } } while (0)
#define CHECK_MSG(cond, ...) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s : ", __FILE__, __LINE__, g_test, #cond); printf(__VA_ARGS__); printf("\n"); } } while (0)
// TSEQ_ONLY=<part of a test name>: only the tests whose name holds it are run.
static bool wanted(const char* name) { const char* only = getenv("TSEQ_ONLY"); return !only || !*only || strstr(name, only); }
// These tests run on the real clock. When the PC holds the link thread up for more than
// 50 ms (Driver::hostStalls counts it) a rev 10 board rightly reports a stream gap and the
// step aborts: that run says nothing about the code under test, so the test is run again
// (at most three times in all). The stall is printed and counted in the last line; a
// failure with no stall measured is never repeated.
static int g_host_stall_repeats = 0;
static void runTest(const char* name, void (*fn)()) {
    if (!wanted(name)) return;
    g_test = name;
    for (int attempt = 1;; ++attempt) {
        const int failed_before = g_failed, checks_before = g_checks;
        const uint64_t stalls_before = tseq::Driver::hostStalls();
        fn();
        const uint64_t stalls = tseq::Driver::hostStalls() - stalls_before;
        if (g_failed != failed_before && stalls > 0 && attempt < 3) {
            printf("  HOST STALL: the link thread was held up for more than 50 ms %llu time(s) during %s; "
                   "the %d failed check(s) above do not count, the test is run again (attempt %d of 3)\n",
                   (unsigned long long)stalls, name, g_failed - failed_before, attempt + 1);
            g_failed = failed_before; g_checks = checks_before;
            ++g_host_stall_repeats;
            continue;
        }
        printf("%s %s\n", g_failed == failed_before ? "ok  " : "FAIL", name);
        return;
    }
}
#define RUN(fn) runTest(#fn, fn)

static bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

// A reply payload may hold several lines; Sequencer::onLine takes one.
static std::vector<std::string> splitLines(const std::string& payload) {
    std::vector<std::string> out;
    size_t a = 0;
    while (a <= payload.size()) {
        size_t b = payload.find('\n', a);
        if (b == std::string::npos) b = payload.size();
        std::string l = payload.substr(a, b - a);
        while (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty()) out.push_back(l);
        a = b + 1;
    }
    return out;
}

// Sequencer <-> SimTransport on one thread, virtual time in 1 ms steps.
struct Link {
    double now = 100.0;
    r14sim::SimTransport tr;
    Sequencer seq;
    uint32_t next_token = 1000;
    int payloads = 0, lines = 0, multi_line_payloads = 0, send_failures = 0;
    Link() : tr([this] { return now; }),
             seq([this](const std::string& c) { if (!tr.sendCommand(c.c_str())) ++send_failures; }) {
        seq.setTokenSource([this] { return next_token++; });
    }
    void step() {
        now += 0.001;
        seq.tick(now);
        for (const std::string& p : tr.drainLines()) {
            const std::vector<std::string> ls = splitLines(p);
            ++payloads;
            lines += (int)ls.size();
            if (ls.size() > 1) ++multi_line_payloads;
            for (const std::string& l : ls) seq.onLine(l, now);
        }
    }
    void run(double seconds) { const double end = now + seconds; while (now < end) step(); }
    bool runUntilIdle(double max_s) {
        const double end = now + max_s;
        while (seq.active() && now < end) step();
        return !seq.active();
    }
    bool runUntilPhase(Phase p, double max_s) {
        const double end = now + max_s;
        while (seq.phase() != p && seq.active() && now < end) step();
        return seq.phase() == p;
    }
};

static SequenceConfig oneSine(double amp_deg, double hold_s) {
    SequenceConfig c;
    Step s;
    s.amp_deg = amp_deg; s.hz = 0.5; s.hold_s = hold_s; s.lead = true;
    c.steps.push_back(s);
    c.mask = 1;
    c.pause_s = 0.5;
    return c;
}

static void sine_step_passes_over_the_transport() {
    Link k;
    std::string why;
    CHECK_MSG(k.seq.startSequence(oneSine(2.0, 2.0), k.now, &why), "%s", why.c_str());
    CHECK_MSG(k.runUntilIdle(60.0), "phase %s", phaseName(k.seq.phase()));
    const Snapshot s = k.seq.snapshot(k.now);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        CHECK_MSG(r.verdict == Verdict::Pass, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.residual_valid && r.pad_residual == 0 && r.final_pos == 0);
        CHECK(r.amp_pulses == 1389);
        CHECK_MSG(std::labs(r.peak_pos - r.amp_pulses) <= 3 && std::labs(r.peak_neg + r.amp_pulses) <= 3, "peaks %+ld %+ld", r.peak_pos, r.peak_neg);
        CHECK(r.poses_sent > 900 && r.status_samples > 300);
    }
    CHECK(k.send_failures == 0);
    CHECK(k.multi_line_payloads == 0 && k.payloads == k.lines);
    CHECK(k.tr.cobsResp() == k.payloads && k.tr.commandsReceived() > 1000);
    CHECK(k.tr.rxBytes() > 0 && k.tr.txBytes() > 0);
    CHECK(std::strcmp(k.tr.portName(), "sim") == 0 && k.tr.kind() == ITransport::Kind::Serial);
    // The board ended stopped, field off, at home.
    k.tr.withBoard([&](r14sim::SimBoard& b) {
        CHECK(!b.model.active() && !b.field && !b.pulse);
        CHECK(b.physical(0) == 0);
        CHECK(b.count("COM:POSE ") > 900 && b.count("COM:REF ") == 1 && b.count("COM:ARM ") == 1);
        return 0;
    });
}

static void multi_line_crlf_payloads() {
    Link k;
    k.tr.setReplyGrouping(3, true);
    std::string why;
    CHECK_MSG(k.seq.startSequence(oneSine(2.0, 2.0), k.now, &why), "%s", why.c_str());
    CHECK_MSG(k.runUntilIdle(60.0), "phase %s", phaseName(k.seq.phase()));
    const Snapshot s = k.seq.snapshot(k.now);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1)
        CHECK_MSG(s.results[0].verdict == Verdict::Pass, "%s %s", verdictName(s.results[0].verdict), s.results[0].reason.c_str());
    // FIXTURE? alone answers with two lines, so at least one payload carried more than one.
    CHECK_MSG(k.multi_line_payloads > 0 && k.lines > k.payloads, "payloads %d lines %d multi %d", k.payloads, k.lines, k.multi_line_payloads);

    // Payload text: every line ends with CRLF, at most three lines per payload.
    double t = 5.0;
    r14sim::SimTransport tr([&t] { return t; });
    tr.setReplyGrouping(3, true);
    CHECK(tr.sendCommand("FINGERPRINT?") && tr.sendCommand("FIXTURE?") && tr.sendCommand("VERSION?"));
    std::vector<std::string> p = tr.drainLines();
    CHECK(p.size() == 2);
    if (p.size() == 2) {
        CHECK(splitLines(p[0]).size() == 3 && splitLines(p[1]).size() == 1);
        CHECK(p[0].size() > 2 && p[0].compare(p[0].size() - 2, 2, "\r\n") == 0);
        CHECK(has(p[0], "FINGERPRINT:10BDA3538C0C") && has(p[0], "\r\nCOM_CONFIG:rev=") && has(p[0], "\r\nFIXTURE:rev=1,"));
        CHECK(p[1].compare(0, 8, "VERSION:") == 0 && p[1].compare(p[1].size() - 2, 2, "\r\n") == 0);
    }
    CHECK(tr.drainLines().empty());
    // LF only, two per payload.
    tr.setReplyGrouping(2, false);
    CHECK(tr.sendCommand("FIXTURE?"));
    p = tr.drainLines();
    CHECK(p.size() == 1 && p[0].find('\r') == std::string::npos && splitLines(p[0]).size() == 2);
    // Default again: bare lines.
    tr.setReplyGrouping(1, false);
    CHECK(tr.sendCommand("FIXTURE?"));
    p = tr.drainLines();
    CHECK(p.size() == 2 && p[0].find('\n') == std::string::npos);
}

static void cobs_byte_stream_reaches_the_board() {
    double t = 5.0;
    r14sim::SimTransport tr([&t] { return t; });
    tr.setCobsMode(true);
    CHECK(tr.isCobsMode());
    // The app's open sequence: four 0x00, then nothing until asked.
    const uint8_t zeros[4] = {0, 0, 0, 0};
    CHECK(tr.write(zeros, 4));
    CHECK(tr.cobsDelimiters() == 4 && tr.commandsReceived() == 0 && tr.drainLines().empty());
    // One CH_CMD frame as SerialPort::sendCobsCommand builds it, delivered in two pieces.
    const char* cmd = "FINGERPRINT?";
    uint8_t frame[64] = {0}, enc[80];
    frame[0] = COBS_CH_CMD;
    memcpy(frame + 1, cmd, strlen(cmd));
    int n = cobs_encode(frame, 1 + (int)strlen(cmd), enc);
    enc[n++] = 0x00;
    CHECK(tr.write(enc, 5) && tr.commandsReceived() == 0);
    CHECK(tr.write(enc + 5, n - 5) && tr.commandsReceived() == 1);
    std::vector<std::string> p = tr.drainLines();
    CHECK(p.size() == 1 && p[0].compare(0, 12, "FINGERPRINT:") == 0);
    CHECK(tr.cobsDecodeOk() == 1 && tr.cobsDecodeFail() == 0);
    // A motion frame is not a command; a broken frame is counted and dropped.
    memset(frame, 0x11, sizeof(frame));
    frame[0] = COBS_CH_DATA18;
    n = cobs_encode(frame, 19, enc);
    enc[n++] = 0x00;
    CHECK(tr.write(enc, n) && tr.commandsReceived() == 1);
    const uint8_t bad[3] = {0x09, 0x41, 0x00};   // code byte promises 8 bytes, 1 follows
    CHECK(tr.write(bad, 3) && tr.cobsDecodeFail() == 1 && tr.commandsReceived() == 1);
    // An unknown command is answered with the firmware's error line.
    CHECK(tr.sendCobsCommand("NOT_A_COMMAND"));
    p = tr.drainLines();
    CHECK(p.size() == 1 && p[0] == "COM:ERR invalid command or bounds");
    // Bounds of a command string.
    CHECK(!tr.sendCommand("") && !tr.sendCommand(std::string(255, 'A').c_str()));
}

static void short_stall_is_survived_long_stall_trips_the_heartbeat() {
    using Model = r14::CommissionModel;
    // 200 ms without a command during the hold: inside the 250 ms firmware heartbeat.
    {
        Link k;
        std::string why;
        CHECK_MSG(k.seq.startSequence(oneSine(2.0, 4.0), k.now, &why), "%s", why.c_str());
        CHECK(k.runUntilPhase(Phase::Hold, 20.0));
        k.run(0.5);
        k.now += 0.200;
        k.tr.advance();
        CHECK(k.tr.withBoard([](r14sim::SimBoard& b) { return b.model.phase == Model::TRACKING; }));
        CHECK(std::fabs(k.tr.boardTime() - k.now) < 0.0011);
    }
    // 300 ms: the board acts by itself on the lost host. The firmware model in the tree
    // decides how: a fault (HOST_HEARTBEAT_LOST) or, in a pose run, easing home
    // (HOST_LOST_PARKING). Either way the run is not a pass.
    {
        Link k;
        std::string why;
        CHECK_MSG(k.seq.startSequence(oneSine(2.0, 4.0), k.now, &why), "%s", why.c_str());
        CHECK(k.runUntilPhase(Phase::Hold, 20.0));
        k.run(0.5);
        k.now += 0.300;
        k.tr.advance();
        const std::string reason = k.tr.withBoard([](r14sim::SimBoard& b) { return std::string(b.model.reason); });
        CHECK_MSG(reason == "HOST_HEARTBEAT_LOST" || reason == "HOST_LOST_PARKING", "%s", reason.c_str());
        CHECK(k.tr.withBoard([](r14sim::SimBoard& b) { return b.model.phase != Model::TRACKING && (b.model.phase != Model::FAULT || !b.pulse); }));
        // The sequencer sees the fault on the next status and ends the run as not passed.
        CHECK_MSG(k.runUntilIdle(10.0), "phase %s", phaseName(k.seq.phase()));
        const Snapshot s = k.seq.snapshot(k.now);
        CHECK(s.results.size() == 1);
        if (s.results.size() == 1) {
            CHECK_MSG(!verdictPassed(s.results[0].verdict), "%s", verdictName(s.results[0].verdict));
            printf("     300 ms stall: verdict %s, reason \"%s\", last stop \"%s\", recover_needed %d\n",
                   verdictName(s.results[0].verdict), s.results[0].reason.c_str(), s.last_stop_reason.c_str(), s.recover_needed ? 1 : 0);
        }
    }
}

static void fault_injection_and_link_drop() {
    using Model = r14::CommissionModel;
    Link k;
    std::string why;
    CHECK_MSG(k.seq.startSequence(oneSine(2.0, 4.0), k.now, &why), "%s", why.c_str());
    CHECK(k.runUntilPhase(Phase::Hold, 20.0));
    k.tr.injectFault("SIM_INJECTED_FAULT");
    CHECK(k.tr.withBoard([](r14sim::SimBoard& b) { return b.model.phase == Model::FAULT && !b.pulse && !b.pose_on; }));
    CHECK_MSG(k.runUntilIdle(10.0), "phase %s", phaseName(k.seq.phase()));
    const Snapshot s = k.seq.snapshot(k.now);
    CHECK(s.results.size() == 1 && !verdictPassed(s.results[0].verdict));

    // Link drop: nothing goes out, nothing comes back, the board keeps its own time.
    Link d;
    CHECK(d.tr.isOpen() && d.tr.sendCommand("COM:STATUS"));
    CHECK(d.tr.drainLines().size() == 1);
    d.tr.dropLink();
    CHECK(!d.tr.isOpen());
    const int before = d.tr.commandsReceived();
    CHECK(!d.tr.sendCommand("COM:STATUS") && !d.tr.sendCobsCommand("COM:STATUS"));
    const uint8_t zero = 0;
    CHECK(!d.tr.write(&zero, 1));
    CHECK(d.tr.commandsReceived() == before && d.tr.drainLines().empty());
    d.now += 1.0;
    d.tr.advance();
    CHECK(std::fabs(d.tr.boardTime() - d.now) < 0.0011);
    d.tr.close();
    CHECK(!d.tr.isOpen());
}

static void default_clock_and_two_threads() {
    // Wall clock, no injection: commands from one thread while another drains.
    r14sim::SimTransport tr;
    CHECK(tr.boardTime() == 0.0);           // not started until first touched
    std::atomic<int> got{0};
    std::atomic<bool> done{false};
    std::thread reader([&] {
        while (!done.load()) {
            got.fetch_add((int)tr.drainLines().size());
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        got.fetch_add((int)tr.drainLines().size());
    });
    int sent = 0;
    for (int i = 0; i < 200; ++i) {
        if (tr.sendCommand("COM:STATUS")) ++sent;
        if (i % 20 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    done.store(true);
    reader.join();
    CHECK(sent == 200);
    CHECK_MSG(got.load() == 200, "%d", got.load());
    CHECK(tr.commandsReceived() == 200);
    tr.advance();
    CHECK(tr.boardTime() >= 100.0 && tr.boardTime() < 110.0);
}

// ---------------------------------------------------------------------------------
// tseq::Driver: the real link thread on the wall clock, port "sim"
// ---------------------------------------------------------------------------------

static const char* kSimFingerprint = "10BDA3538C0C";

static void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

template <class Pred> static bool waitFor(Pred&& pred, double max_s) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_s);
    while (std::chrono::steady_clock::now() < end) {
        if (pred()) return true;
        sleepMs(2);
    }
    return pred();
}
static bool waitIdle(Driver& d, double max_s) {
    return waitFor([&] { return d.snapshot(false).op == Op::None; }, max_s);
}
// False when the operation ended before the phase was reached.
static bool waitPhase(Driver& d, Phase p, double max_s) {
    waitFor([&] { const Snapshot s = d.snapshot(false); return s.phase == p || s.op == Op::None; }, max_s);
    return d.snapshot(false).phase == p;
}

// 1 degree at 2 Hz: 1 s ramp in, hold, 1 s ramp out, so a case takes a few seconds.
static SequenceConfig fastSine(double hold_s) {
    SequenceConfig c;
    Step s;
    s.amp_deg = 1.0; s.hz = 2.0; s.hold_s = hold_s; s.lead = true;
    c.steps.push_back(s);
    c.mask = 1;
    c.pause_s = 0.5;
    return c;
}
static Request rqSequence(const SequenceConfig& c) {
    Request r;
    r.kind = Request::Kind::Sequence;
    r.cfg = c;
    return r;
}
static uint64_t histSum(const GapStats& g) {
    uint64_t n = 0;
    for (int i = 0; i < kGapBuckets; ++i) n += g.hist[i];
    return n;
}
static void printGaps(const char* name, const GapStats& g) {
    printf("     %s gaps: n %llu, mean %.2f ms, p99 %.2f ms, max %.2f ms, late %llu; <=2:%u <=5:%u <=10:%u <=15:%u <=20:%u <=30:%u <=50:%u <=100:%u <=150:%u <=200:%u <=250:%u >250:%u\n",
           name, (unsigned long long)g.n, g.mean_ms, g.p99_ms, g.max_ms, (unsigned long long)g.late,
           g.hist[0], g.hist[1], g.hist[2], g.hist[3], g.hist[4], g.hist[5], g.hist[6], g.hist[7], g.hist[8], g.hist[9], g.hist[10], g.hist[11]);
}

static void driver_connect_rules() {
    CHECK(driverAvailable());
    Driver d;
    std::string why;
    CHECK(!d.connected() && d.state() == LinkState::Closed && !d.holdsPort("sim") && !d.isSim());
    // No link: a request is refused at once and a stop says it was not sent.
    Request pf;
    pf.kind = Request::Kind::Preflight;
    CHECK(!d.call(pf, &why));
    CHECK_MSG(has(why, "no link"), "%s", why.c_str());
    CHECK(!d.emergencyStop());
    Request st;
    st.kind = Request::Kind::Stop;
    CHECK(!d.call(st, &why) && has(why, "not sent"));
    CHECK(!d.connect("", "", &why) && !why.empty());
    if (IsDocumentationMode()) {
        why.clear();
        CHECK(!d.connect("COM10", "", &why));
        CHECK_MSG(has(why, "documentation mode"), "%s", why.c_str());
        CHECK(!d.connected());
    } else {
        printf("     not in documentation mode: the real-port refusal is not exercised (no port is opened)\n");
    }

    CHECK_MSG(d.connect("sim", kSimFingerprint, &why), "%s", why.c_str());
    CHECK(d.connected() && d.state() == LinkState::Open && d.isSim() && d.port() == "sim");
    CHECK(d.holdsPort("SIM") && d.holdsPort("sim") && !d.holdsPort("COM10") && !d.holdsPort(""));
    CHECK(!d.connect("sim", "", &why));
    CHECK_MSG(has(why, "already open"), "%s", why.c_str());
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    CHECK(sim != nullptr);
    if (!sim) return;
    // The open sequence of the app: COBS mode, four delimiters, then nothing until asked.
    sleepMs(200);
    CHECK(sim->isCobsMode());
    CHECK_MSG(sim->cobsDelimiters() == 4 && sim->commandsReceived() == 0, "delimiters %d, commands %d", sim->cobsDelimiters(), sim->commandsReceived());
    LinkStats ls = d.linkStats();
    CHECK(ls.state == LinkState::Open && ls.sim && ls.port == "sim" && ls.expected_fingerprint == kSimFingerprint);
    CHECK_MSG(ls.loops > 50 && ls.commands_tx == 0 && ls.send.n == 0, "loops %llu", (unsigned long long)ls.loops);
    CHECK(ls.connected_s > 0.15 && ls.connected_s < 5.0 && ls.publish_age_s < 0.2);
    printf("     link thread: time critical %d, MMCSS %d, high-resolution timer %d, direct write %d, %llu loops in %.3f s\n",
           ls.time_critical ? 1 : 0, ls.mmcss ? 1 : 0, ls.hires_timer ? 1 : 0, ls.direct_write ? 1 : 0,
           (unsigned long long)ls.loops, ls.connected_s);

    // A request for another board than the link was opened for is refused before the core.
    Request other = rqSequence(fastSine(1.0));
    other.cfg.expected_fingerprint = "FFFFFFFFFFFF";
    CHECK(!d.call(other, &why));
    CHECK_MSG(has(why, kSimFingerprint), "%s", why.c_str());
    // A refusal of the core comes back with its text.
    CHECK(!d.call(rqSequence(SequenceConfig()), &why));
    CHECK_MSG(has(why, "no steps"), "%s", why.c_str());
    Request bad;
    bad.kind = Request::Kind::Stall;
    CHECK(!d.call(bad, &why) && has(why, "stall_ms"));
    bad.kind = Request::Kind::None;
    CHECK(!d.call(bad, &why));
    bad.kind = Request::Kind::DirectionAnswer;
    bad.motor = 9;
    CHECK(!d.call(bad, &why));
    CHECK(sim->commandsReceived() == 0);

    // Preflight alone: every check passes, nothing is armed.
    CHECK_MSG(d.call(pf, &why), "%s", why.c_str());
    CHECK(d.snapshot().op == Op::Preflight);
    CHECK(waitIdle(d, 20.0));
    Snapshot s = d.snapshot();
    CHECK(s.preflight_done);
    CHECK_MSG(s.preflight_ok, "%s", s.message.c_str());
    for (const Check& c : s.checks) if (!c.ok) printf("     preflight check failed: %s: %s\n", c.name.c_str(), c.detail.c_str());
    CHECK(s.fingerprint == kSimFingerprint);
    CHECK(sim->withBoard([](r14sim::SimBoard& b) { return b.count("COM:ARM ") == 0 && !b.field; }));
    d.disconnect();
    CHECK(!d.connected() && d.state() == LinkState::Closed && d.simTransport() == nullptr && !sim->isOpen() && !d.holdsPort("sim"));
    d.disconnect();   // twice is harmless

    // Opened for another board: the preflight identity check fails and nothing is armed.
    CHECK(d.connect("sim", "AABBCCDDEEFF", &why));
    CHECK(d.call(pf, &why));
    CHECK(waitIdle(d, 20.0));
    s = d.snapshot();
    CHECK(s.preflight_done && !s.preflight_ok);
    bool identity_failed = false;
    for (const Check& c : s.checks) if (!c.ok && has(c.detail, "AABBCCDDEEFF")) identity_failed = true;
    CHECK(identity_failed);
    const std::shared_ptr<r14sim::SimTransport> sim2 = d.simTransport();
    CHECK(sim2 && sim2->withBoard([](r14sim::SimBoard& b) { return b.count("COM:ARM ") == 0 && b.count("COM:REF ") == 0; }));
    // The destructor disconnects.
}

static void driver_sine_step_on_the_link_thread() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    CHECK_MSG(d.call(rqSequence(fastSine(1.0)), &why), "%s", why.c_str());
    CHECK(d.snapshot(false).op == Op::Sequence);        // visible as soon as call() returns
    // A second start while one runs is refused by the core.
    CHECK(!d.call(rqSequence(fastSine(1.0)), &why) && has(why, "another operation"));
    CHECK_MSG(waitIdle(d, 40.0), "phase %s", phaseName(d.snapshot(false).phase));
    const Snapshot s = d.snapshot();
    CHECK(d.snapshot(false).results.empty());
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        CHECK_MSG(r.verdict == Verdict::Pass, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.residual_valid && r.pad_residual == 0 && r.final_pos == 0);
        CHECK(r.amp_pulses == 694);
        CHECK_MSG(std::labs(r.peak_pos - r.amp_pulses) <= 40 && std::labs(r.peak_neg + r.amp_pulses) <= 40, "peaks %+ld %+ld", r.peak_pos, r.peak_neg);
        CHECK_MSG(r.poses_sent > 200 && r.status_samples > 80, "poses %d, status %d", r.poses_sent, r.status_samples);
        CHECK_MSG(r.utc.size() == 20 && r.utc[10] == 'T' && r.utc.back() == 'Z', "utc \"%s\"", r.utc.c_str());
        printf("     step: %s, peaks %+ld %+ld, %d poses, %d status samples, largest status gap %.3f s, utc %s\n", verdictName(r.verdict),
               r.peak_pos, r.peak_neg, r.poses_sent, r.status_samples, r.status_gap_max_s, r.utc.c_str());
    }
    CHECK(s.fingerprint == kSimFingerprint && s.preflight_done && s.preflight_ok);
    // Samples and events reach the reader side.
    std::vector<Sample> sm, more;
    const uint64_t gen = d.copySamples(0, sm);
    CHECK_MSG(gen == s.generation && sm.size() == s.sample_count && sm.size() > 80, "gen %llu/%llu, %zu/%zu samples",
              (unsigned long long)gen, (unsigned long long)s.generation, sm.size(), s.sample_count);
    d.copySamples(sm.size(), more);
    CHECK(more.empty());
    std::vector<LogLine> ev, ev2;
    const uint64_t next = d.copyEvents(0, ev);
    CHECK(!ev.empty() && next == ev.back().seq + 1 && ev.front().seq == 1);
    bool start_seen = false, arm_seen = false;
    for (const LogLine& l : ev) { if (has(l.text, "sequence start")) start_seen = true; if (has(l.text, "TX COM:ARM")) arm_seen = true; }
    CHECK(start_seen && arm_seen);
    CHECK(d.copyEvents(next, ev2) == next && ev2.empty());
    // Link statistics.
    // The statistics are republished every 0.1 s.
    waitFor([&] { return d.linkStats().commands_tx == (uint64_t)sim->commandsReceived(); }, 1.0);
    const LinkStats ls = d.linkStats();
    CHECK(ls.send_failures == 0 && ls.stalls_injected == 0 && ls.direct_stops == 0);
    CHECK_MSG(ls.commands_tx == (uint64_t)sim->commandsReceived(), "tx %llu, board %d", (unsigned long long)ls.commands_tx, sim->commandsReceived());
    CHECK(ls.lines_rx > 300 && ls.payloads_rx == ls.lines_rx && ls.lines_consumed > 300 && ls.lines_consumed <= ls.lines_rx);
    CHECK_MSG(ls.send.n > 300 && histSum(ls.send) == ls.send.n && histSum(ls.loop) == ls.loop.n, "send n %llu", (unsigned long long)ls.send.n);
    CHECK_MSG(ls.send.max_ms < kHeartbeatLimitMs && ls.send.mean_ms > 0.5 && ls.send.mean_ms < 20.0 && ls.send.p99_ms <= ls.send.max_ms + 1e-9,
              "mean %.2f p99 %.2f max %.2f", ls.send.mean_ms, ls.send.p99_ms, ls.send.max_ms);
    CHECK_MSG(ls.loop.n > 1000 && ls.loop.mean_ms > 0.3 && ls.loop.mean_ms < 10.0, "loop n %llu mean %.2f", (unsigned long long)ls.loop.n, ls.loop.mean_ms);
    CHECK(ls.late_ms == 15.0 && ls.heartbeat_limit_ms == 250.0);
    CHECK(ls.rx_bytes > 0 && ls.tx_bytes > 0);
    printGaps("loop", ls.loop);
    printGaps("armed send", ls.send);
    // The board ended stopped, field off, at home.
    CHECK(sim->withBoard([](r14sim::SimBoard& b) {
        return !b.model.active() && !b.field && !b.pulse && b.physical(0) == 0 && b.count("COM:REF ") == 1 && b.count("COM:ARM ") == 1;
    }));
    // resetStats clears the gap figures.
    d.resetStats();
    sleepMs(150);
    const LinkStats z = d.linkStats();
    CHECK_MSG(z.send.n == 0 && z.loop.n < 400, "send %llu loop %llu", (unsigned long long)z.send.n, (unsigned long long)z.loop.n);
}

static void driver_multi_line_crlf_payloads() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    sim->setReplyGrouping(3, true);
    CHECK_MSG(d.call(rqSequence(fastSine(1.0)), &why), "%s", why.c_str());
    CHECK_MSG(waitIdle(d, 40.0), "phase %s", phaseName(d.snapshot(false).phase));
    const Snapshot s = d.snapshot();
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1)
        CHECK_MSG(s.results[0].verdict == Verdict::Pass, "%s %s", verdictName(s.results[0].verdict), s.results[0].reason.c_str());
    const LinkStats ls = d.linkStats();
    CHECK_MSG(ls.lines_rx > ls.payloads_rx && ls.payloads_rx > 100, "payloads %llu, lines %llu", (unsigned long long)ls.payloads_rx, (unsigned long long)ls.lines_rx);
    printf("     %llu payloads carried %llu lines\n", (unsigned long long)ls.payloads_rx, (unsigned long long)ls.lines_rx);
}

static void driver_unconsumed_lines_go_to_the_log() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", "", &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    // Replies nobody in the sequencer asked for (sent past the driver, straight to the board).
    CHECK(sim->sendCommand("VERSION?") && sim->sendCommand("NOT_A_COMMAND"));
    std::vector<LogLine> log;
    CHECK(waitFor([&] { d.copyLog(0, log); return log.size() >= 2; }, 2.0));
    CHECK(log.size() == 2);
    if (log.size() == 2) {
        CHECK_MSG(log[0].text.compare(0, 8, "VERSION:") == 0 && log[0].seq == 1 && log[0].t >= 100.0, "%s", log[0].text.c_str());
        CHECK_MSG(log[1].text == "COM:ERR invalid command or bounds" && log[1].seq == 2, "%s", log[1].text.c_str());
    }
    CHECK(waitFor([&] { return d.linkStats().lines_logged == 2; }, 1.0));
    // Idle monitor: the polled replies feed the live status and stay out of the log.
    CHECK(d.snapshot(false).status_age > 1e8);
    Request m;
    m.kind = Request::Kind::Monitor;
    m.on = true;
    CHECK(d.call(m, &why));
    CHECK(waitFor([&] { const Snapshot s = d.snapshot(false); return s.status.valid && s.board.valid && s.engine.valid; }, 3.0));
    sleepMs(600);
    Snapshot s = d.snapshot(false);
    CHECK_MSG(s.status_age < 0.4 && s.status.state == 0, "status age %.3f s, state %d", s.status_age, s.status.state);
    LinkStats ls = d.linkStats();
    CHECK_MSG(ls.status_age_s < 0.4 && ls.commands_tx >= 3 && ls.lines_logged == 2, "age %.3f, tx %llu, logged %llu", ls.status_age_s,
              (unsigned long long)ls.commands_tx, (unsigned long long)ls.lines_logged);
    CHECK(ls.send.n == 0);          // nothing was armed, so nothing counts against the heartbeat
    m.on = false;
    CHECK(d.call(m, &why));
    sleepMs(100);
    const int before = sim->commandsReceived();
    sleepMs(400);
    CHECK(sim->commandsReceived() == before);
    // A stop while idle still writes COM:STOP, inside the call and again from the sequencer.
    Request st;
    st.kind = Request::Kind::Stop;
    CHECK(d.call(st, &why));
    CHECK(sim->withBoard([](r14sim::SimBoard& b) { return b.count("COM:STOP") >= 1; }));
    CHECK(waitFor([&] { return sim->withBoard([](r14sim::SimBoard& b) { return b.count("COM:STOP") == 2; }); }, 1.0));
    CHECK(d.linkStats().direct_stops == 1);
}

static void driver_stop_from_another_thread_then_recover() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    SequenceConfig cfg = fastSine(6.0);
    cfg.steps[0].amp_deg = 5.0; cfg.steps[0].hz = 0.5;
    CHECK_MSG(d.call(rqSequence(cfg), &why), "%s", why.c_str());
    CHECK(waitPhase(d, Phase::Hold, 30.0));
    // Stop away from home.
    CHECK(waitFor([&] { return std::labs(d.snapshot(false).status.pos) > 2500; }, 5.0));
    const int stops_before = sim->withBoard([](r14sim::SimBoard& b) { return b.count("COM:STOP"); });
    const auto t0 = std::chrono::steady_clock::now();
    std::atomic<bool> sent{false};
    std::thread other([&] { sent.store(d.emergencyStop("TEST_STOP")); });
    other.join();
    const double call_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CHECK(sent.load());
    // COM:STOP reached the board inside the call: no link-loop turn was needed.
    const int stops_now = sim->withBoard([](r14sim::SimBoard& b) { return b.count("COM:STOP"); });
    CHECK_MSG(stops_now >= stops_before + 1, "%d -> %d", stops_before, stops_now);
    CHECK(sim->withBoard([](r14sim::SimBoard& b) { return !b.pulse; }));
    // The sequencer follows within a loop or two.
    CHECK(waitFor([&] { const Snapshot s = d.snapshot(false); return s.phase == Phase::AbortStop || s.op == Op::None; }, 1.0));
    const double seen_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CHECK_MSG(seen_ms < 100.0, "%.1f ms", seen_ms);
    printf("     stop from a second thread: call returned after %.2f ms with COM:STOP at the board; sequencer in its stop path %.1f ms after the call began\n", call_ms, seen_ms);
    CHECK(waitIdle(d, 5.0));
    Snapshot s = d.snapshot();
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        CHECK_MSG(s.results[0].verdict == Verdict::Stopped && s.results[0].reason == "TEST_STOP", "%s %s", verdictName(s.results[0].verdict), s.results[0].reason.c_str());
        CHECK(!s.results[0].utc.empty());
    }
    const long stopped = sim->withBoard([](r14sim::SimBoard& b) { return b.physical(0); });
    CHECK_MSG(s.recover_needed && s.recover_counts == stopped && std::labs(stopped) > 1000 && s.last_stop_reason == "TEST_STOP",
              "recover %d, counts %ld, board %ld, reason %s", s.recover_needed ? 1 : 0, s.recover_counts, stopped, s.last_stop_reason.c_str());
    CHECK(d.linkStats().direct_stops == 1);
    // A new run is refused until the arm is back and home is declared.
    CHECK(!d.call(rqSequence(fastSine(1.0)), &why) && has(why, "recover"));
    Request rec;
    rec.kind = Request::Kind::Recover;
    rec.mask = 0;
    rec.operator_present = true;
    CHECK_MSG(d.call(rec, &why), "%s", why.c_str());
    CHECK_MSG(waitIdle(d, 30.0), "phase %s", phaseName(d.snapshot(false).phase));
    s = d.snapshot();
    CHECK_MSG(!s.recover_needed && s.home_confirm_pending, "%s", s.message.c_str());
    CHECK(sim->withBoard([](r14sim::SimBoard& b) { return b.physical(0) == 0 && !b.model.active(); }));
    Request home;
    home.kind = Request::Kind::DeclareHome;
    home.mask = s.home_confirm_mask;
    home.confirm = false;
    CHECK(!d.call(home, &why));
    home.confirm = true;
    CHECK_MSG(d.call(home, &why), "%s", why.c_str());
    CHECK(waitIdle(d, 10.0));
    s = d.snapshot();
    CHECK_MSG(!s.home_confirm_pending && has(s.message, "Home declared"), "%s", s.message.c_str());
    // And the next run passes.
    CHECK_MSG(d.call(rqSequence(fastSine(1.0)), &why), "%s", why.c_str());
    CHECK(waitIdle(d, 40.0));
    s = d.snapshot();
    CHECK_MSG(s.results.size() == 2 && s.results.back().verdict == Verdict::Pass, "%s", s.results.empty() ? "no result" : s.results.back().reason.c_str());
    // Disconnect in the middle of a run: the driver stops the board before it closes.
    CHECK_MSG(d.call(rqSequence(fastSine(4.0)), &why), "%s", why.c_str());
    CHECK(waitPhase(d, Phase::Hold, 30.0));
    d.disconnect();
    CHECK(!sim->isOpen());
    s = d.snapshot();
    CHECK(s.op == Op::None && s.results.size() == 3);
    if (s.results.size() == 3)
        CHECK_MSG(s.results[2].verdict == Verdict::Stopped && s.results[2].reason == "DISCONNECT", "%s %s", verdictName(s.results[2].verdict), s.results[2].reason.c_str());
}

static void driver_link_drop() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    CHECK_MSG(d.call(rqSequence(fastSine(4.0)), &why), "%s", why.c_str());
    CHECK(waitPhase(d, Phase::Hold, 30.0));
    sleepMs(300);
    const auto t0 = std::chrono::steady_clock::now();
    sim->dropLink();
    CHECK(waitFor([&] { return d.state() == LinkState::Lost; }, 1.0));
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CHECK_MSG(ms < 100.0, "%.1f ms", ms);
    CHECK(waitIdle(d, 2.0));
    Snapshot s = d.snapshot();
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1)
        CHECK_MSG(s.results[0].verdict == Verdict::Aborted && s.results[0].reason == "LINK_LOST", "%s %s", verdictName(s.results[0].verdict), s.results[0].reason.c_str());
    CHECK(s.recover_needed && s.last_stop_reason == "LINK_LOST");
    printf("     link drop seen after %.1f ms: %s\n", ms, s.message.c_str());
    CHECK(d.connected() && d.linkStats().state == LinkState::Lost);
    // Nothing can be started or sent on a lost link.
    CHECK(!d.call(rqSequence(fastSine(1.0)), &why));
    CHECK_MSG(has(why, "lost"), "%s", why.c_str());
    CHECK(!d.emergencyStop());
    std::vector<LogLine> log;
    d.copyLog(0, log);
    bool noted = false;
    for (const LogLine& l : log) if (l.text == "link lost") noted = true;
    CHECK(noted);
    // The board is on its own: its heartbeat acts (a fault, or easing home in a pose run).
    sleepMs(400);
    sim->advance();
    const std::string reason = sim->withBoard([](r14sim::SimBoard& b) { return std::string(b.model.reason); });
    CHECK_MSG(reason == "HOST_HEARTBEAT_LOST" || reason.compare(0, 9, "HOST_LOST") == 0, "%s", reason.c_str());
    printf("     board after the drop: %s\n", reason.c_str());
    // Reconnect: the need to recover is still on record.
    d.disconnect();
    CHECK(d.state() == LinkState::Closed);
    CHECK_MSG(d.connect("sim", kSimFingerprint, &why), "%s", why.c_str());
    s = d.snapshot();
    CHECK(s.recover_needed && s.results.size() == 1);
    CHECK(!d.call(rqSequence(fastSine(1.0)), &why) && has(why, "recover"));
}

// Runs one step with a stall of the link thread injected 0.3 s into the hold.
static void runStalledStep(Driver& d, double stall_ms, int config_rev = 0) {
    std::string why;
    if (config_rev > 0) {
        const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
        if (!sim) { CHECK(false); return; }
        sim->withBoard([config_rev](r14sim::SimBoard& b) { b.config_rev = config_rev; return 0; });
    }
    CHECK_MSG(d.call(rqSequence(fastSine(3.0)), &why), "%s", why.c_str());
    CHECK(waitPhase(d, Phase::Hold, 30.0));
    sleepMs(300);
    Request st;
    st.kind = Request::Kind::Stall;
    st.stall_ms = stall_ms;
    CHECK_MSG(d.call(st, &why), "%s", why.c_str());
    // While the link thread sleeps the copies age, and the reader sees it.
    sleepMs((int)(stall_ms * 0.6));
    const LinkStats mid = d.linkStats();
    CHECK_MSG(mid.publish_age_s > stall_ms * 0.4e-3, "publish age %.3f s", mid.publish_age_s);
    CHECK_MSG(waitIdle(d, 40.0), "phase %s", phaseName(d.snapshot(false).phase));
}

static void driver_stall_200ms_is_recorded() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    // Firmware rev 9: a pause inside the 250 ms heartbeat is not seen by the board. (Rev 10
    // counts it as a stream gap, see driver_stall_200ms_rev10_is_a_stream_gap.)
    runStalledStep(d, 200.0, 9);
    const LinkStats ls = d.linkStats();
    const Snapshot s = d.snapshot();
    CHECK(ls.stalls_injected == 1);
    CHECK_MSG(ls.send.max_ms >= 195.0 && ls.loop.max_ms >= 195.0, "send max %.1f, loop max %.1f", ls.send.max_ms, ls.loop.max_ms);
    CHECK_MSG(ls.send.late >= 1 && ls.loop.late >= 1, "late %llu / %llu", (unsigned long long)ls.send.late, (unsigned long long)ls.loop.late);
    CHECK(ls.send.hist[9] + ls.send.hist[10] + ls.send.hist[11] >= 1);     // above 150 ms
    CHECK(histSum(ls.send) == ls.send.n);
    printGaps("armed send", ls.send);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        printf("     200 ms stall: worst armed gap %.1f ms against the 250 ms heartbeat, verdict %s %s\n", ls.send.max_ms, verdictName(r.verdict), r.reason.c_str());
        // Inside the heartbeat the run goes on. A loaded PC can stretch the sleep past
        // 250 ms; then the board is right to stop and the case says so instead of failing.
        if (ls.send.max_ms < 240.0) CHECK_MSG(r.verdict == Verdict::Pass && r.pad_residual == 0, "%s %s", verdictName(r.verdict), r.reason.c_str());
        else printf("     NOTE: the stall ran to %.1f ms on this PC, the pass is not asserted\n", ls.send.max_ms);
    }
    std::vector<LogLine> log;
    d.copyLog(0, log);
    bool noted = false;
    for (const LogLine& l : log) if (has(l.text, "injected stall of 200 ms")) noted = true;
    CHECK(noted);
}

// Rev 10: 200 ms without a pose is over gap_ms (100). The board holds the pose and counts a
// gap, and a run with a gap is not a pass: the app parks it.
static void driver_stall_200ms_rev10_is_a_stream_gap() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    runStalledStep(d, 200.0);
    const Snapshot s = d.snapshot();
    CHECK(d.linkStats().stalls_injected == 1);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        printf("     200 ms stall on rev 10: verdict %s %s\n", verdictName(r.verdict), r.reason.c_str());
        CHECK_MSG(r.verdict != Verdict::Pass && has(r.reason, "POSE_STREAM_LOST") && r.pose_gaps >= 1, "%s %s gaps %ld", verdictName(r.verdict), r.reason.c_str(), (long)r.pose_gaps);
    }
}

static void driver_stall_300ms_trips_the_heartbeat() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    runStalledStep(d, 300.0);
    const LinkStats ls = d.linkStats();
    const Snapshot s = d.snapshot();
    CHECK_MSG(ls.send.max_ms >= 295.0 && ls.send.hist[11] >= 1, "send max %.1f", ls.send.max_ms);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        // The firmware model in the tree names it: HOST_HEARTBEAT_LOST (fault) or HOST_LOST_PARKING.
        CHECK_MSG(!verdictPassed(r.verdict) && (has(r.reason, "HOST_HEARTBEAT_LOST") || has(r.reason, "HOST_LOST")), "%s %s", verdictName(r.verdict), r.reason.c_str());
        printf("     300 ms stall: worst armed gap %.1f ms, verdict %s, reason \"%s\"\n", ls.send.max_ms, verdictName(r.verdict), r.reason.c_str());
    }
    CHECK_MSG(has(s.last_stop_reason, "HOST_HEARTBEAT_LOST") || has(s.last_stop_reason, "HOST_LOST"), "%s", s.last_stop_reason.c_str());
    // Stopped away from home: the counts are on record for the recovery.
    const long board0 = sim->withBoard([](r14sim::SimBoard& b) { return b.physical(0); });
    CHECK_MSG(s.recover_needed ? s.recover_counts == board0 : board0 == 0, "recover %d, counts %ld, board %ld", s.recover_needed ? 1 : 0, s.recover_counts, board0);
    printf("     stop counts: status pos %ld; last commanded %.0f %.0f %.0f %.0f %.0f %.0f; recovery plan:", s.status.pos, s.cmd_axis_counts[0],
           s.cmd_axis_counts[1], s.cmd_axis_counts[2], s.cmd_axis_counts[3], s.cmd_axis_counts[4], s.cmd_axis_counts[5]);
    for (const RecoverMove& m : s.recover_plan) printf(" mask %d %+ld%s", m.mask, m.counts, m.estimated ? " (estimated)" : "");
    printf("\n");
    CHECK(sim->withBoard([](r14sim::SimBoard& b) { return !b.model.active(); }));
    if (s.recover_needed) CHECK(!d.call(rqSequence(fastSine(1.0)), &why) && has(why, "recover"));
}

#ifdef TSEQ_REPO_M6P
// A slice of the repo lap as a baked step: raw percentages, 177 mm / 16 deg at 100 %, lead
// off, limit 8 deg, scaled with the simulated board's own IK so the preflight comparison holds.
static Step lapStep(double start_s, double seconds, int mask, std::string& why) {
    Step s;
    baked::M6pFile f;
    if (!baked::loadM6p(TSEQ_REPO_M6P, f, why)) return s;
    baked::AxisRange range;
    for (int i = 0; i < 6; ++i) range.scale[i] = i < 3 ? 177.0 : 16.0;
    const std::vector<float> slice = baked::resampleSlice(f.pct, f.rate_hz, start_s, seconds, 1.0, 100.0);
    std::vector<double> pose(slice.size());
    for (size_t k = 0; k < slice.size() / 6; ++k) baked::percentToPose(&slice[k * 6], range, &pose[k * 6]);
    const baked::IkFn ik = [](const double p[6], double counts[6]) {
        double v[6];
        for (int i = 0; i < 6; ++i) v[i] = p[i] * (i < 3 ? 1e3 : 1e6);
        r14sim::fakeIkUm(v, 1.0, counts);
        int lim = 0;
        for (int i = 0; i < 6; ++i) if (std::fabs(counts[i]) >= 60.0 * kPulsesPerDeg) lim |= 1 << i;
        return lim;
    };
    baked::ScaleRequest rq;
    rq.mask = mask; rq.limit_deg = 8.0; rq.lead = false;
    const baked::ScaleResult r = baked::buildTrack(pose, 100.0, rq, ik, "lap slice");
    if (!r.ok) { why = r.why; return s; }
    double peak = 0.0, pps = 0.0;
    for (int i = 0; i < 6; ++i) { peak = std::max(peak, r.peak_deg[i]); pps = std::max(pps, r.peak_pps[i]); }
    printf("     lap slice %.0f..%.0f s, mask %d, limit 8 deg, lead off (sim IK): scale %.4f, limited by %s, peak %.2f deg, %.0f pulses/s, window %d\n",
           start_s, start_s + seconds, mask, r.scale, baked::limiterName(r.limited_by), peak, pps, r.window);
    s.source = Source::Baked; s.track = r.track; s.lead = false; s.label = "lap slice";
    return s;
}

static void driver_lap_step_soak() {
    double seconds = 60.0;
    if (const char* e = std::getenv("TSEQ_SOAK_S")) {
        const double v = std::atof(e);
        if (v >= 5.0 && v <= 300.0) seconds = v;
    }
    std::string why;
    const Step step = lapStep(0.0, seconds, 63, why);
    CHECK_MSG(step.track != nullptr, "%s", why.c_str());
    if (!step.track) return;
    SequenceConfig cfg;
    cfg.steps.push_back(step);
    cfg.mask = 63;
    cfg.operator_present = true;
    cfg.pause_s = 0.5;
    Driver d;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    CHECK_MSG(d.call(rqSequence(cfg), &why), "%s", why.c_str());
    // Readers at work during the run, as the UI and the status command will be.
    std::atomic<bool> done{false};
    std::atomic<int> reads{0};
    std::thread reader([&] {
        std::vector<Sample> sm;
        size_t from = 0;
        uint64_t gen = 0;
        while (!done.load()) {
            const Snapshot s = d.snapshot(true);
            const uint64_t g = d.copySamples(from, sm);
            if (g != gen) { gen = g; from = 0; } else from += sm.size();
            (void)d.linkStats();
            (void)s;
            reads.fetch_add(1);
            sleepMs(5);
        }
    });
    const bool idle = waitIdle(d, seconds + 60.0);
    done.store(true);
    reader.join();
    CHECK_MSG(idle, "phase %s", phaseName(d.snapshot(false).phase));
    if (!idle) d.emergencyStop("TEST_TIMEOUT");
    const Snapshot s = d.snapshot();
    const LinkStats ls = d.linkStats();
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        CHECK_MSG(verdictPassed(r.verdict), "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK_MSG(r.residual_valid && r.pad_residual == 0 && r.final_pos == 0, "residual %ld, final %ld", r.pad_residual, r.final_pos);
        CHECK_MSG(r.poses_sent > (int)(seconds * 90.0), "%d poses", r.poses_sent);
        printf("     lap step %.0f s on the link thread: %s %s, %d poses, %d status samples, largest status gap %.3f s, residual %ld, clamp %ld lim %ld sat %ld\n",
               seconds, verdictName(r.verdict), r.reason.c_str(), r.poses_sent, r.status_samples, r.status_gap_max_s, r.pad_residual,
               r.pose_clamp, r.pose_lim, r.pose_sat);
    }
    {
        std::vector<LogLine> log;
        d.copyLog(0, log);
        for (const LogLine& l : log) if (has(l.text, "slow loop")) printf("     t %.3f s: %s\n", l.t, l.text.c_str());
    }
    printGaps("loop", ls.loop);
    printGaps("armed send", ls.send);
    CHECK_MSG(ls.send.n > (uint64_t)(seconds * 100.0) && ls.send.max_ms < kHeartbeatLimitMs, "n %llu, max %.1f ms", (unsigned long long)ls.send.n, ls.send.max_ms);
    CHECK(ls.send_failures == 0);
    // Reported, not asserted: the bench target is a worst gap under 50 ms.
    printf("     soak: worst armed send gap %.2f ms (%s the 50 ms target), p99 %.2f ms, %llu late periods above %.0f ms, %d reader passes\n",
           ls.send.max_ms, ls.send.max_ms < 50.0 ? "under" : "ABOVE", ls.send.p99_ms, (unsigned long long)ls.send.late, ls.late_ms, reads.load());
    CHECK(sim->withBoard([](r14sim::SimBoard& b) {
        for (int i = 0; i < 6; ++i) if (b.physical(i) != 0) return false;
        return !b.model.active() && !b.field && !b.pulse;
    }));
}
#else
static void driver_lap_step_soak() { printf("     TSEQ_REPO_M6P is not defined: no lap step\n"); }
#endif

// ---------------------------------------------------------------------------------
// Review findings of 2026-11-19: stop and the request queue, link-bound state, the
// recovery state file, the port reservation, result tags
// ---------------------------------------------------------------------------------

static bool fileExists(const std::string& path) {
    FILE* f = fopen(path.c_str(), "rb");
    if (f) fclose(f);
    return f != nullptr;
}
static std::string fileText(const std::string& path) {
    std::string out;
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return out;
    char buf[1024];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) out.append(buf, n);
    fclose(f);
    return out;
}

// A motion request queued before a stop does not begin after it.
static void driver_stop_cancels_queued_motion() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    const std::shared_ptr<r14sim::SimTransport> sim = d.simTransport();
    if (!sim) { CHECK(false); return; }
    // The link thread is busy for 400 ms (as in a write time-out).
    Request stall;
    stall.kind = Request::Kind::Stall;
    stall.stall_ms = 400.0;
    CHECK_MSG(d.call(stall, &why), "%s", why.c_str());
    sleepMs(20);
    Request rec;
    rec.kind = Request::Kind::Recover;
    rec.mask = 1; rec.plan = {RecoverMove{1, 50, false}}; rec.operator_present = true;
    Request dir;
    dir.kind = Request::Kind::DirectionCheck;
    dir.dir.motor = 0;
    Request home;
    home.kind = Request::Kind::DeclareHome;
    home.mask = 1; home.confirm = true;
    Request mon;
    mon.kind = Request::Kind::Monitor;
    mon.on = false;
    const uint64_t id_seq = d.post(rqSequence(fastSine(1.0)));
    const uint64_t id_rec = d.post(rec);
    const uint64_t id_dir = d.post(dir);
    const uint64_t id_home = d.post(home);
    const uint64_t id_mon = d.post(mon);
    CHECK(!d.result(id_seq).done && !d.result(id_mon).done);      // all five wait behind the stall
    CHECK(d.emergencyStop("TEST_STOP"));
    // Answered inside the stop call, while the link thread still sleeps.
    for (uint64_t id : {id_seq, id_rec, id_dir, id_home}) {
        const RequestResult r = d.result(id);
        CHECK_MSG(r.done && !r.ok && has(r.why, "cancelled by stop"), "id %llu done %d ok %d: %s", (unsigned long long)id, r.done ? 1 : 0, r.ok ? 1 : 0, r.why.c_str());
    }
    CHECK(!d.result(id_mon).done);                                // not a motion request: left alone
    CHECK(waitFor([&] { return d.result(id_mon).done; }, 2.0) && d.result(id_mon).ok);
    sleepMs(300);
    CHECK(d.snapshot(false).op == Op::None);
    CHECK(sim->withBoard([](r14sim::SimBoard& b) {
        return b.count("COM:ARM ") == 0 && b.count("COM:REF ") == 0 && b.count("R14:FIELD=1") == 0 && b.count("COM:STOP") >= 1;
    }));
    CHECK(d.linkStats().cancelled_by_stop == 4);

    // A motion request that arrives right after a stop is refused for the hold-off; later it runs.
    CHECK(d.emergencyStop("TEST_STOP_2"));
    CHECK(!d.call(rqSequence(fastSine(1.0)), &why));
    CHECK_MSG(has(why, "cancelled by stop"), "%s", why.c_str());
    CHECK(!d.call(rec, &why) && has(why, "cancelled by stop"));
    Request pf;
    pf.kind = Request::Kind::Preflight;
    CHECK_MSG(d.call(pf, &why), "%s", why.c_str());               // a preflight arms nothing
    CHECK(waitIdle(d, 20.0));
    sleepMs((int)(kStopHoldOffS * 1000.0) + 50);
    CHECK_MSG(d.call(rqSequence(fastSine(1.0)), &why), "%s", why.c_str());
    CHECK(waitIdle(d, 40.0));
    const Snapshot s = d.snapshot();
    CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass, "%s", s.results.empty() ? "no result" : s.results[0].reason.c_str());
}

// What the sequencer learned on one link does not show on the next; each result says where it came from.
static void driver_new_link_starts_clean() {
    Driver d;
    std::string why;
    CHECK(d.connect("sim", kSimFingerprint, &why));
    CHECK(!d.reservesPort("sim") && d.reservedPort().empty());
    SequenceConfig cfg = fastSine(6.0);
    cfg.steps[0].amp_deg = 5.0; cfg.steps[0].hz = 0.5;
    CHECK_MSG(d.call(rqSequence(cfg), &why), "%s", why.c_str());
    CHECK(waitPhase(d, Phase::Hold, 30.0));
    CHECK(waitFor([&] { return std::labs(d.snapshot(false).status.pos) > 2500; }, 5.0));
    CHECK(d.emergencyStop("TEST_STOP"));
    CHECK(waitIdle(d, 5.0));
    Snapshot s = d.snapshot();
    CHECK(s.recover_needed && !s.recover_plan.empty() && s.preflight_done && s.preflight_ok && s.caps.valid && s.fingerprint == kSimFingerprint);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1)
        CHECK_MSG(s.results[0].port == "sim" && s.results[0].sim && s.results[0].fingerprint == kSimFingerprint && !s.results[0].utc.empty(),
                  "port '%s' sim %d board '%s'", s.results[0].port.c_str(), s.results[0].sim ? 1 : 0, s.results[0].fingerprint.c_str());
    d.disconnect();
    CHECK(d.snapshot().recover_needed);            // still on record for the simulated board

    // Another link that is not the simulated port (a transport of the test, named as a real port).
    auto tr = std::make_shared<r14sim::SimTransport>([&d] { return d.now(); });
    CHECK_MSG(d.connectTransport(tr, "COM77", kSimFingerprint, &why), "%s", why.c_str());
    CHECK(!d.isSim() && d.holdsPort("com77"));
    s = d.snapshot();
    CHECK(!s.preflight_done && !s.preflight_ok && s.checks.empty() && !s.caps.valid && s.fingerprint.empty());
    CHECK(!s.recover_needed && s.recover_plan.empty() && s.recover_note.empty() && !s.home_confirm_pending);
    CHECK(s.message.empty() && s.last_stop_reason.empty() && !s.status.valid);
    CHECK(s.results.size() == 1 && s.results[0].sim && s.results[0].port == "sim");   // the old row keeps its origin
    // A run is not refused with "recover to home first", and its row is tagged with this link.
    CHECK_MSG(d.call(rqSequence(fastSine(1.0)), &why), "%s", why.c_str());
    CHECK(waitIdle(d, 40.0));
    s = d.snapshot();
    CHECK(s.results.size() == 2);
    if (s.results.size() == 2)
        CHECK_MSG(s.results[1].verdict == Verdict::Pass && s.results[1].port == "COM77" && !s.results[1].sim && s.results[1].fingerprint == kSimFingerprint,
                  "%s (%s) port '%s' sim %d", verdictName(s.results[1].verdict), s.results[1].reason.c_str(), s.results[1].port.c_str(), s.results[1].sim ? 1 : 0);
    CHECK(s.preflight_done && s.preflight_ok);
    d.disconnect();
    // The same port again: what is known stays.
    auto tr2 = std::make_shared<r14sim::SimTransport>([&d] { return d.now(); });
    CHECK(d.connectTransport(tr2, "com77", kSimFingerprint, &why));
    CHECK(d.snapshot().preflight_done && d.snapshot().fingerprint == kSimFingerprint);
    d.disconnect();
    // Back to the simulated port: clean again.
    CHECK(d.connect("sim", kSimFingerprint, &why));
    s = d.snapshot();
    CHECK(!s.preflight_done && !s.recover_needed && s.fingerprint.empty() && s.results.size() == 2);
}

// The pending recovery of a real port is on disk and comes back in a new driver (an app restart).
static void driver_recovery_state_file_and_reservation() {
    const std::string path = "tseq_driver_test_state.txt";
    const std::string sim_path = "tseq_driver_test_state_sim.txt";
    std::remove(path.c_str());
    std::remove(sim_path.c_str());
    std::string why;
    std::vector<RecoverMove> plan;
    long counts = 0;
    {
        Driver d;
        d.setStateFile(path);
        CHECK(d.stateFile() == path && d.reservedPort().empty() && !d.reservesPort("COM77"));
        auto tr = std::make_shared<r14sim::SimTransport>([&d] { return d.now(); });
        CHECK_MSG(d.connectTransport(tr, "COM77", kSimFingerprint, &why), "%s", why.c_str());
        CHECK(d.reservesPort("com77") && d.reservedPort() == "COM77" && !d.reservesPort("COM10") && !d.reservesPort(""));
        CHECK(d.linkStats().reserved_port == "COM77");
        SequenceConfig cfg = fastSine(6.0);
        cfg.steps[0].amp_deg = 5.0; cfg.steps[0].hz = 0.5;
        CHECK_MSG(d.call(rqSequence(cfg), &why), "%s", why.c_str());
        CHECK(waitPhase(d, Phase::Hold, 30.0));
        CHECK(!fileExists(path));                                   // nothing pending yet
        CHECK(waitFor([&] { return std::labs(d.snapshot(false).status.pos) > 2500; }, 5.0));
        CHECK(d.emergencyStop("TEST_STOP"));
        CHECK(waitIdle(d, 5.0));
        const Snapshot s = d.snapshot();
        CHECK(s.recover_needed && !s.recover_plan.empty());
        plan = s.recover_plan;
        counts = s.recover_counts;
        CHECK(waitFor([&] { return fileExists(path); }, 1.0));
        const std::string text = fileText(path);
        CHECK_MSG(text.compare(0, 11, "port=COM77\t") == 0 && has(text, "needed=1") && !fileExists(path + ".tmp"), "%s", text.c_str());
        std::vector<LogLine> log;
        d.copyLog(0, log);
        bool noted = false;
        for (const LogLine& l : log) if (has(l.text, "recovery state stored for COM77")) noted = true;
        CHECK(noted);
        d.disconnect();
        // Closed, but the board still needs recovery: the port stays reserved.
        CHECK(!d.holdsPort("COM77") && d.reservesPort("COM77") && d.linkStats().reserved_port == "COM77");
    }
    {
        // "Restart": a new driver knows nothing but the file.
        Driver d;
        CHECK(!d.reservesPort("COM77"));
        d.setStateFile(path);
        CHECK(d.reservesPort("COM77") && d.reservedPort() == "COM77");
        d.disconnect();                                             // nothing open: the reservation stands
        CHECK(d.reservesPort("COM77"));
        CHECK(!d.snapshot().recover_needed);                        // not shown before the port is opened
        // The simulated board never gets the real port's state.
        CHECK(d.connect("sim", kSimFingerprint, &why));
        CHECK(!d.snapshot().recover_needed && d.reservesPort("COM77"));
        d.disconnect();
        CHECK(d.reservesPort("COM77"));
        // Another real port: not its state either.
        auto other = std::make_shared<r14sim::SimTransport>([&d] { return d.now(); });
        CHECK(d.connectTransport(other, "COM78", kSimFingerprint, &why));
        CHECK(!d.snapshot().recover_needed);
        d.disconnect();
        CHECK(has(fileText(path), "port=COM77\t"));
        // The port of the stop: the plan is back, a run is refused.
        auto tr = std::make_shared<r14sim::SimTransport>([&d] { return d.now(); });
        CHECK_MSG(d.connectTransport(tr, "com77", kSimFingerprint, &why), "%s", why.c_str());
        Snapshot s = d.snapshot();
        CHECK(s.recover_needed && s.recover_counts == counts && s.recover_plan.size() == plan.size());
        if (s.recover_plan.size() == plan.size())
            for (size_t i = 0; i < plan.size(); ++i)
                CHECK(s.recover_plan[i].mask == plan[i].mask && s.recover_plan[i].counts == plan[i].counts && s.recover_plan[i].estimated == plan[i].estimated);
        CHECK(!d.call(rqSequence(fastSine(1.0)), &why) && has(why, "recover"));
        // The owner levels the arms by hand and declares home: the record is cleared, on disk too.
        Request home;
        home.kind = Request::Kind::DeclareHome;
        home.mask = 1; home.confirm = true;
        CHECK_MSG(d.call(home, &why), "%s", why.c_str());
        CHECK(waitIdle(d, 10.0));
        s = d.snapshot();
        CHECK_MSG(!s.recover_needed && !s.home_confirm_pending, "%s", s.message.c_str());
        CHECK(waitFor([&] { return !fileExists(path); }, 1.0));
        d.disconnect();
        CHECK(!d.reservesPort("COM77") && d.reservedPort().empty());
    }
    {
        // A reservation by hand ends with releaseReservation; a simulated stop is never stored.
        Driver d;
        d.setStateFile(sim_path);
        CHECK(d.connect("sim", kSimFingerprint, &why));
        SequenceConfig cfg = fastSine(6.0);
        cfg.steps[0].amp_deg = 5.0; cfg.steps[0].hz = 0.5;
        CHECK(d.call(rqSequence(cfg), &why));
        CHECK_MSG(waitPhase(d, Phase::Hold, 30.0), "phase %s: %s", phaseName(d.snapshot(false).phase), d.snapshot().message.c_str());
        CHECK(waitFor([&] { return std::labs(d.snapshot(false).status.pos) > 2500; }, 5.0));
        CHECK(d.emergencyStop("TEST_STOP"));
        CHECK(waitIdle(d, 5.0));
        CHECK(d.snapshot().recover_needed);
        sleepMs(100);
        d.disconnect();
        CHECK(!fileExists(sim_path) && d.reservedPort().empty());
        if (IsDocumentationMode()) {
            // A real port is refused here before anything is reserved or opened.
            CHECK(!d.connect("COM10", "", &why) && d.reservedPort().empty());
        }
    }
    std::remove(path.c_str());
    std::remove(sim_path.c_str());
}

int main() {
    RUN(sine_step_passes_over_the_transport);
    RUN(multi_line_crlf_payloads);
    RUN(cobs_byte_stream_reaches_the_board);
    RUN(short_stall_is_survived_long_stall_trips_the_heartbeat);
    RUN(fault_injection_and_link_drop);
    RUN(default_clock_and_two_threads);
    RUN(driver_connect_rules);
    RUN(driver_sine_step_on_the_link_thread);
    RUN(driver_multi_line_crlf_payloads);
    RUN(driver_unconsumed_lines_go_to_the_log);
    RUN(driver_stop_from_another_thread_then_recover);
    RUN(driver_link_drop);
    RUN(driver_stop_cancels_queued_motion);
    RUN(driver_new_link_starts_clean);
    RUN(driver_recovery_state_file_and_reservation);
    RUN(driver_stall_200ms_is_recorded);
    RUN(driver_stall_200ms_rev10_is_a_stream_gap);
    RUN(driver_stall_300ms_trips_the_heartbeat);
    RUN(driver_lap_step_soak);
    printf("\n%d checks, %d failed, %d test run(s) repeated after a host stall (link thread held up > 50 ms: %llu in all)\n",
           g_checks, g_failed, g_host_stall_repeats, (unsigned long long)tseq::Driver::hostStalls());
    return g_failed ? 1 : 0;
}
