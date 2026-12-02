// APP_PERFORMANCE_PLAN stage 1: the wake-rate harness. A console program (no window, no port: the link runs against its
// simulated board "capture:<file>"). It prints, per state, how often each background thread woke (loop iterations per
// second), its longest pause, what went over the (simulated) wire per second and the process CPU in % of one core:
//   READY idle      the PCB Status panel's open (token_auto, build 37 homing=39): nothing asked, the between-run polls only
//   HOMING          a single-axis seek (COM:KEEP heartbeat on, COM:SEEK? 5 Hz) on the simulated board
//   STREAMING 1kHz  motor-0 LIVE (simulated build 25), a synthetic plugin at 1000 samples/s read by InputStreamStage::run
//                   (the app's stream thread) and pushed into the link as the app does
//   HIL pacing      the legacy HIL TX thread's pacing: motion on with no HIL board, and one board at 1 kHz
// Built outside CMake by perf-threads\build_harness.ps1 (links the CMake build's stewart_tune / stewart_math).
// Usage: perf_threads_harness.exe <out.txt> [window_s]
#include "r14_link.h"
#include "input_stream.h"
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <atomic>
#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#endif
#if __has_include("hil_tx_pacer.h")
#include "hil_tx_pacer.h"
#define HAVE_HIL_PACER 1
#endif

static FILE* g_out = nullptr;
static void say(const char* fmt, ...) {
    char b[1024]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    fputs(b, stdout); fflush(stdout);
    if (g_out) { fputs(b, g_out); fflush(g_out); }
}
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
static double cpu_s() {
#ifdef _WIN32
    FILETIME c, e, k, u; GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u);
    auto v = [](FILETIME f) { ULARGE_INTEGER x; x.LowPart = f.dwLowDateTime; x.HighPart = f.dwHighDateTime; return double(x.QuadPart) * 1e-7; };
    return v(k) + v(u);
#else
    return 0;
#endif
}
static bool wait_state(R14Link& l, const char* st, int ms) {
    for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); }
    return false;
}
static bool wait_home(R14Link& l, int ms) {
    for (int i = 0; i < ms; i += 5) { const std::string o = l.status().home_op; if (o == "ok" || o == "failed" || o == "refused") return true; sleep_ms(5); }
    return false;
}

// One measuring window over the link (and optionally a stream stage).
static void window(const char* label, R14Link& l, InputStreamStage* st, double secs) {
    const R14ThreadPerf p0 = l.perf(true);
    const uint64_t s0 = st ? st->wakeCounter().wakes() : 0;
    if (st) st->wakeCounter().takeGapMaxUs();
    const double t0 = now_s(), c0 = cpu_s();
    sleep_ms(int(secs * 1000));
    const double dt = now_s() - t0, cpu = cpu_s() - c0;
    const R14ThreadPerf p1 = l.perf(true);
    const uint64_t s1 = st ? st->wakeCounter().wakes() : 0;
    const long long sgap = st ? st->wakeCounter().takeGapMaxUs() : 0;
    auto r = [&](uint64_t a, uint64_t b) { return double(a - b) / dt; };
    say("%-16s state=%-9s link %7.1f/s (gap max %6.1f ms)  heartbeat %7.1f/s (gap max %6.1f ms, on=%d, KEEP gap max %.1f ms)",
        label, p1.state.c_str(), r(p1.link_wakes, p0.link_wakes), p1.link_gap_max_us / 1000.0, r(p1.keep_wakes, p0.keep_wakes), p1.keep_gap_max_us / 1000.0,
        p1.keep_on ? 1 : 0, p1.keep_gap_max_ms);
    if (st) say("  stream %7.1f/s (gap max %5.1f ms)", r(s1, s0), sgap / 1000.0);
    say("\n%-16s wire: tx %6.1f/s (query %.1f/s, keep %.1f/s, raw %.1f/s) rx %6.1f lines/s; log queued %llu dropped %llu; process CPU %.1f%% of one core\n",
        "", r(p1.tx_frames, p0.tx_frames), r(p1.tx_query, p0.tx_query), r(p1.tx_keep, p0.tx_keep), r(p1.tx_raw, p0.tx_raw), r(p1.rx_lines, p0.rx_lines),
        (unsigned long long)(p1.log_queued - p0.log_queued), (unsigned long long)(p1.log_dropped - p0.log_dropped), 100.0 * cpu / dt);
}

// A synthetic stream plugin: 1000 samples/s on the steady clock, every sample with a source time.
struct Synth {
    double t0 = 0; uint64_t seq = 0; double rate = 1000;
    int read(StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* epoch) {
        const double t = now_s();
        if (t0 == 0) t0 = t;
        const uint64_t due = uint64_t((t - t0) * rate);
        int n = 0;
        while (seq < due && n < max) {
            StewartStreamSample& s = out[n++]; memset(&s, 0, sizeof(s));
            ++seq; s.struct_size = sizeof(s); s.flags = STEWART_STREAM_SRC_TIME | (seq == 1 ? STEWART_STREAM_RESYNC : 0);
            s.seq = seq; s.t_arrival_s = t0 + double(seq) / rate; s.t_src_us = 1000000 + seq * 1000; s.output[0] = float(20.0 * sin(double(seq) * 0.01));
        }
        memset(info, 0, sizeof(*info)); info->struct_size = sizeof(*info); info->t_now_s = t; info->pending = due > seq ? due - seq : 0; info->last_seq = seq;
        *epoch = 1;
        return n;
    }
};

static void ready_and_homing(double secs) {
    r14_sim_hall_reset(); r14_sim_nvs_clear();
    R14SimHall h; h.center_deg = 25; h.width_deg = 10; r14_sim_hall_set(0, h);   // the edge at 20 deg: a 20 s seek at 1 deg/s
    R14Link l; std::string err;
    R14LinkConfig c; c.token_auto = true; c.port = "capture:perf-ready.log"; c.sim_build = 37; c.sim_homing = "39";
    if (!l.open(c, err)) { say("open failed: %s\n", err.c_str()); return; }
    if (!wait_state(l, "READY", 4000)) { say("not READY: %s\n", l.status().why.c_str()); return; }
    sleep_ms(1500);   // the open's reads settle
    window("READY idle", l, nullptr, secs);
    // Homing: max steps for axis 0 (45 deg at gear 2), then a measure seek at 1 deg/s.
    const int g = r14wire::gear_of_ppd(l.status().ppd_milli);
    if (!l.homecalMax(0, int32_t(r14wire::deg_counts(45, g ? g : 2)), err) || !wait_home(l, 3000)) { say("max: %s %s\n", err.c_str(), l.status().home_op_msg.c_str()); return; }
    const r14wire::SeekReq q = r14wire::seek_req_deg(0, 1, 0, 1.0, 0.5, 40, 1, 120, false);
    if (!l.seek(q, err)) { say("seek: %s\n", err.c_str()); return; }
    for (int i = 0; i < 2000 && l.status().home_step != "seeking"; ++i) sleep_ms(2);
    if (l.status().home_step != "seeking") { say("seek did not start: %s\n", l.status().home_op_msg.c_str()); return; }
    sleep_ms(300);
    window("HOMING (seek)", l, nullptr, secs);
#ifdef HAVE_HIL_PACER   // stage 1 code: the simulated board's seek model can stop asking for 1 ms reads (as a board that pushes)
    r14_test_sim_poll_hint(false);
    window("HOMING (no hint)", l, nullptr, secs);
    r14_test_sim_poll_hint(true);
#endif
    std::string e2; l.homeStop(e2); wait_home(l, 3000);
    sleep_ms(1500);
    window("READY after", l, nullptr, secs > 3 ? 3 : secs);
    l.close();
}

static void streaming(double secs) {
    R14Link l; std::string err;
    R14LinkConfig c; c.token = 7; c.port = "capture:perf-stream.log"; c.setup = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100"};
    if (!l.open(c, err)) { say("open failed: %s\n", err.c_str()); return; }
    if (!wait_state(l, "READY", 3000)) { say("not READY\n"); return; }
    InputStreamStage st;
    st.setSink([](void* ctx, const HostSample& h) {
        R14Sample s; s.seq = h.s.seq; s.has_src = (h.s.flags & STEWART_STREAM_SRC_TIME) != 0; s.resync = (h.s.flags & STEWART_STREAM_RESYNC) != 0;
        s.src_us = h.s.t_src_us; for (int i = 0; i < 6; i++) s.pct[i] = h.s.output[i]; s.t_host_s = h.t_host_s;
        static_cast<R14Link*>(ctx)->push(s);
    }, &l);
    Synth syn; std::atomic<bool> stop{false};
    std::thread t([&] { st.run([&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e) { return syn.read(o, m, i, e); }, stop); });
    sleep_ms(300);
    window("STREAM no run", l, &st, secs > 3 ? 3 : secs);   // plugin active, link READY (samples not kept)
    l.setGate(true);
    if (!l.arm(err) || !wait_state(l, "STREAMING", 3000)) { say("arm: %s %s\n", err.c_str(), l.status().why.c_str()); }
    sleep_ms(300);
    window("STREAMING 1kHz", l, &st, secs);
    const R14LinkStatus s = l.status();
    say("%-16s samples in %llu, decimated %llu, raw sent %llu, last sample age %.2f ms, tx gap max %.1f ms\n", "", (unsigned long long)s.samples_in,
        (unsigned long long)s.decimated, (unsigned long long)s.tx_raw, s.last_sample_age_ms, s.tx_gap_max_ms);
    stop.store(true); t.join();
    l.close();
}

// The legacy HIL TX loop's pacing (App::hilTxLoop before stage 1, copied): motion on; `boards` boards at hz.
static void hil_legacy(const char* label, int boards, int hz, double secs) {
    ThreadWakeCounter w; std::atomic<bool> stop{false}; std::atomic<uint64_t> sends{0};
    std::thread t([&] {
        double last_send[32] = {};
        while (!stop.load()) {
            w.tick();
            double next_due = 1e300;
            for (int ei = 0; ei < boards; ++ei) {
                const double interval = 1.0 / double(hz), now = now_s();
                if (now - last_send[ei] >= interval) { last_send[ei] = (now - last_send[ei] < 2.0 * interval) ? last_send[ei] + interval : now; sends++; }
                const double due = last_send[ei] + interval; if (due < next_due) next_due = due;
            }
            const double wait = (next_due < 1e299) ? next_due - now_s() : 0.002;
            if (wait > 0.0012) std::this_thread::sleep_for(std::chrono::duration<double>(wait - 0.0010));
            else if (wait > 0) { const double until = next_due; while (now_s() < until) std::this_thread::yield(); }
        }
    });
    const double t0 = now_s(), c0 = cpu_s(); const uint64_t n0 = w.wakes(), s0 = sends.load();
    sleep_ms(int(secs * 1000));
    const double dt = now_s() - t0, cpu = cpu_s() - c0;
    say("%-16s legacy pacing: %8.1f wakes/s, %7.1f sends/s, process CPU %.1f%% of one core\n", label, double(w.wakes() - n0) / dt, double(sends.load() - s0) / dt, 100.0 * cpu / dt);
    stop.store(true); t.join();
}
#ifdef HAVE_HIL_PACER
// The HIL TX loop's pacing as App::hilTxLoop runs it now (hil_tx_pacer.h).
static void hil_now(const char* label, int boards, int hz, double secs) {
    ThreadWakeCounter w; std::atomic<bool> stop{false}; std::atomic<uint64_t> sends{0};
    std::thread t([&] {
        HilTxPacer pacer;
        double last_send[32] = {};
        while (!stop.load()) {
            w.tick();
            double next_due = 1e300;
            for (int ei = 0; ei < boards; ++ei) {
                const double interval = 1.0 / double(hz), now = HilTxPacer::now();
                if (now - last_send[ei] >= interval) { last_send[ei] = (now - last_send[ei] < 2.0 * interval) ? last_send[ei] + interval : now; sends++; }
                const double due = last_send[ei] + interval; if (due < next_due) next_due = due;
            }
            pacer.waitUntil(next_due < 1e299 ? next_due : HilTxPacer::now() + HilTxPacer::kIdleWaitS, next_due < 1e299);
        }
    });
    const double t0 = now_s(), c0 = cpu_s(); const uint64_t n0 = w.wakes(), s0 = sends.load();
    sleep_ms(int(secs * 1000));
    const double dt = now_s() - t0, cpu = cpu_s() - c0;
    say("%-16s pacer now:     %8.1f wakes/s, %7.1f sends/s, process CPU %.1f%% of one core\n", label, double(w.wakes() - n0) / dt, double(sends.load() - s0) / dt, 100.0 * cpu / dt);
    stop.store(true); t.join();
}
#endif

int main(int argc, char** argv) {
    if (argc > 1) g_out = fopen(argv[1], "w");
    const double secs = argc > 2 ? atof(argv[2]) : 5.0;
    say("perf_threads_harness: simulated board only (no port), window %.1f s per state\n", secs);
    ready_and_homing(secs);
    streaming(secs);
#ifdef _WIN32
    timeBeginPeriod(1);   // the legacy HIL pacing ran under the app's process-wide timeBeginPeriod(1)
#endif
    hil_legacy("HIL no board", 0, 1000, secs > 3 ? 3 : secs);
    hil_legacy("HIL 1 board 1k", 1, 1000, secs > 3 ? 3 : secs);
#ifdef _WIN32
    timeEndPeriod(1);
#endif
#ifdef HAVE_HIL_PACER
    hil_now("HIL no board", 0, 1000, secs > 3 ? 3 : secs);
    hil_now("HIL 1 board 1k", 1, 1000, secs > 3 ? 3 : secs);
#endif
    if (g_out) fclose(g_out);
    return 0;
}
