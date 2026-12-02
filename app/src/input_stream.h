#pragma once
/*
 * InputStreamStage: host side of the plugin stream (plugin_stream.h).
 *
 * A plugin that exports stewart_plugin_stream_read hands over every sample it
 * accepted, in order. This stage reads them on its own thread about once per
 * millisecond, so the hand-over does not depend on the render thread: it
 * keeps going while the window is busy, stalled or covered.
 *
 * What the stage does with a sample: stamp it with the host clock, check the
 * counter, measure the delay the host added, and keep it in a tap ring that
 * the control API can dump. It does NOT send anything to a controller and
 * does not change, filter or resample a value. The transport thread and
 * every transport / safety check are untouched by this stage.
 *
 * No dependency on App, ImGui, a transport or a serial port: unit tested
 * alone (tests/test_input_stream.cpp).
 *
 * Threads:
 *   pump() / run()   exactly one thread (the stream thread)
 *   counters(), snapshot()   any thread, never block the stream thread
 */

#include "plugin_stream.h"
#include "thread_perf.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

// One sample as the host received it. 112 bytes (build 43: + game).
struct HostSample {
    StewartStreamSample s;        // as delivered by the plugin
    double   t_arrival_host_s;    // s.t_arrival_s moved onto the host clock
    double   t_host_s;            // host clock when the stream thread had the sample
    uint32_t epoch;               // plugin activation it belongs to
    uint32_t batch;               // samples returned by the same read (1 = alone)
    uint32_t game = 0;            // build 43: the game id of the plugin that produced it (plugin_game.h; 0 = none): its tag
};

// Plain copy of the counters. Everything is "since the last plugin
// activation" except activations and tap_total.
struct InputStreamCounters {
    bool     active = false;          // a stream plugin answered the last pump
    uint32_t epoch = 0;
    uint64_t activations = 0;
    uint64_t pumps = 0;               // read calls that reached the plugin
    uint64_t busy = 0;                // skipped: plugin was being switched
    uint64_t errors = 0;              // plugin refused the call
    uint64_t drained = 0;             // samples received from the plugin
    uint64_t first_seq = 0, last_seq = 0;
    uint64_t seq_breaks = 0;          // places where seq was not previous + 1
    uint64_t seq_missing = 0;         // samples that never reached the host
    uint64_t overruns = 0;            // as reported by the plugin
    uint64_t pending = 0;             // left in the plugin after the last read
    uint64_t settled = 0;             // samples flagged SETTLED
    uint64_t resync = 0;              // samples flagged RESYNC
    uint64_t src_time_back = 0;       // source time went back without RESYNC
    uint32_t max_batch = 0;
    double   rate_hz = 0.0;           // samples per second, last full second
    double   delay_ms_mean = 0.0;     // host-added delay: t_host - arrival
    double   delay_ms_max = 0.0;
    double   excess_gap_ms_max = 0.0; // (host gap) - (arrival gap), neighbours
    double   pump_gap_ms_max = 0.0;   // longest pause between two pumps
    double   clock_offset_s = 0.0;    // host clock - plugin clock
    double   clock_uncert_ms = 0.0;
    uint64_t delay_hist[8] = {};      // < 1, 2, 5, 10, 20, 50, 100 ms, and above
    uint64_t tap_total = 0;           // samples ever written to the tap
};

class InputStreamStage {
public:
    enum { TAP_SIZE = 65536, READ_MAX = 64, READS_PER_PUMP = 32 };
    enum { READ_NONE = -1, READ_BUSY = -2, READ_ERROR = -3 };   // same as PluginManager

    // Read up to `max` samples; returns the count or one of READ_*.
    typedef std::function<int(StewartStreamSample* out, int max, StewartStreamInfo* info,
                              uint32_t* epoch)> ReadFn;
    typedef std::function<double()> ClockFn;      // monotonic seconds
    // Build 43: a read that also names the game of the samples it returns (PluginManager::streamRead with game).
    typedef std::function<int(StewartStreamSample* out, int max, StewartStreamInfo* info,
                              uint32_t* epoch, uint32_t* game)> ReadGameFn;

    InputStreamStage() {}
    InputStreamStage(const InputStreamStage&) = delete;
    InputStreamStage& operator=(const InputStreamStage&) = delete;

    // Allocate the tap (about 6.8 MB). Call once before the stream thread starts.
    void allocate();

    // One pass: read everything the plugin has. Stream thread only.
    // Returns the number of samples taken, or READ_NONE / READ_BUSY / READ_ERROR
    // when nothing was taken for that reason.
    int pump(const ReadFn& read, const ClockFn& clock);
    int pump(const ReadGameFn& read, const ClockFn& clock);   // build 43: every sample tagged with the read's game

    // Thread body: pump about every millisecond until `stop` is set (20 ms naps
    // while no stream plugin is active). Uses the steady clock.
    // perf41: while *notify_armed (the active plugin signals notifyEvent() per queued sample, plugin_stream.h
    // stewart_plugin_stream_notify) it pumps when that event is set instead (at least every 20 ms).
    void run(const ReadFn& read, const std::atomic<bool>& stop, const std::atomic<bool>* notify_armed = nullptr);
    void run(const ReadGameFn& read, const std::atomic<bool>& stop, const std::atomic<bool>* notify_armed = nullptr);   // build 43
    // perf41: the wake-up event handed to a notifying plugin (Win32 auto-reset event, made by allocate(); kept for the
    // process's life, never closed, so a plugin can never signal a closed handle). nullptr elsewhere.
    void* notifyEvent() const { return m_notify_ev; }

    // Any thread.
    InputStreamCounters counters() const;
    // Copy the tap, oldest first. Rows the stream thread could have been
    // rewriting during the copy are left out, so a full tap gives at most
    // TAP_SIZE - 1 rows. Any thread.
    void snapshot(std::vector<HostSample>& out) const;

    // A receiver of every sample, called on the stream thread right after the sample is in the
    // tap (the R14 bench output, r14_link.h). Set it before the stream thread starts; it must
    // not block (the R14 link copies into its own lock-free ring).
    typedef void (*SinkFn)(void* ctx, const HostSample& s);
    void setSink(SinkFn fn, void* ctx) { m_sink_ctx = ctx; m_sink.store(fn, std::memory_order_release); }

    static double steadySeconds();
    // APP_PERFORMANCE_PLAN stage 1: loop iterations of run() and its longest pause (any thread reads).
    ThreadWakeCounter& wakeCounter() { return m_wakes; }
    // Write rows as CSV. Returns false if the file cannot be written.
    static bool writeCsv(const char* path, const std::vector<HostSample>& rows);

private:
    void resetRun(uint32_t epoch);

    // Tap: single writer (stream thread). m_tap_head = rows ever written; the
    // writer fills slot (head % TAP_SIZE) and then publishes head + 1.
    std::unique_ptr<HostSample[]> m_tap;
    std::atomic<uint64_t> m_tap_head{0};

    // Stream-thread private state.
    bool     m_have_last = false;
    uint64_t m_last_seq = 0;
    uint64_t m_last_src_us = 0;
    bool     m_last_has_src = false;
    double   m_last_t_host = 0.0, m_last_arr_host = 0.0;
    bool     m_have_offset = false;
    double   m_offset = 0.0, m_offset_unc = 0.0, m_offset_time = 0.0;
    double   m_last_pump_s = 0.0;
    bool     m_prev_active = false;
    double   m_rate_t0 = 0.0;
    uint64_t m_rate_n = 0;
    double   m_delay_sum = 0.0;
    uint64_t m_delay_n = 0;

    // Published counters (written by the stream thread, read by anyone).
    std::atomic<bool>     c_active{false};
    std::atomic<uint32_t> c_epoch{0};
    std::atomic<uint64_t> c_activations{0}, c_pumps{0}, c_busy{0}, c_errors{0}, c_drained{0};
    std::atomic<uint64_t> c_first_seq{0}, c_last_seq{0}, c_seq_breaks{0}, c_seq_missing{0};
    std::atomic<uint64_t> c_overruns{0}, c_pending{0}, c_settled{0}, c_resync{0}, c_src_back{0};
    std::atomic<uint32_t> c_max_batch{0};
    std::atomic<double>   c_rate_hz{0.0}, c_delay_mean{0.0}, c_delay_max{0.0};
    std::atomic<double>   c_excess_max{0.0}, c_pump_gap_max{0.0}, c_offset{0.0}, c_offset_unc{0.0};
    std::atomic<uint64_t> c_hist[8] = {};
    std::atomic<SinkFn> m_sink{nullptr};
    void* m_sink_ctx = nullptr;
    ThreadWakeCounter m_wakes;
    void* m_notify_ev = nullptr;
};
