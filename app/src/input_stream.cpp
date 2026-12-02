#include "input_stream.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

double InputStreamStage::steadySeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void InputStreamStage::allocate() {
    if (!m_tap) m_tap.reset(new HostSample[TAP_SIZE]());
#ifdef _WIN32
    if (!m_notify_ev) m_notify_ev = CreateEventW(NULL, FALSE, FALSE, NULL);   // perf41: auto-reset, never closed
#endif
}

void InputStreamStage::resetRun(uint32_t epoch) {
    m_have_last = false;
    m_last_seq = 0;
    m_last_src_us = 0;
    m_last_has_src = false;
    m_have_offset = false;
    m_rate_t0 = 0.0;
    m_rate_n = 0;
    m_delay_sum = 0.0;
    m_delay_n = 0;
    m_last_pump_s = 0.0;
    c_pumps = 0; c_busy = 0; c_errors = 0; c_drained = 0;
    c_first_seq = 0; c_last_seq = 0; c_seq_breaks = 0; c_seq_missing = 0;
    c_overruns = 0; c_pending = 0; c_settled = 0; c_resync = 0; c_src_back = 0;
    c_max_batch = 0;
    c_rate_hz = 0.0; c_delay_mean = 0.0; c_delay_max = 0.0;
    c_excess_max = 0.0; c_pump_gap_max = 0.0; c_offset = 0.0; c_offset_unc = 0.0;
    for (auto& h : c_hist) h = 0;
    c_epoch = epoch;
    c_activations.fetch_add(1);
}

int InputStreamStage::pump(const ReadFn& read, const ClockFn& clock) {
    // Build 43: a read without a game: every sample tag 0.
    return pump(ReadGameFn([&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e, uint32_t* g) { *g = 0; return read(o, m, i, e); }), clock);
}

int InputStreamStage::pump(const ReadGameFn& read, const ClockFn& clock) {
    StewartStreamSample buf[READ_MAX];
    int total = 0;
    int result = 0;
    bool reached = false;

    for (int pass = 0; pass < READS_PER_PUMP; pass++) {
        StewartStreamInfo info;
        memset(&info, 0, sizeof(info));
        uint32_t epoch = 0;
        const double t0 = clock();
        uint32_t game = 0;   // build 43: the game of this read's samples (the plugin that produced them)
        const int n = read(buf, READ_MAX, &info, &epoch, &game);
        const double t1 = clock();

        if (n == READ_NONE) { if (pass == 0) result = READ_NONE; break; }
        if (n == READ_BUSY) { c_busy.fetch_add(1); if (pass == 0) result = READ_BUSY; break; }
        if (n < 0 || n > READ_MAX) { c_errors.fetch_add(1); if (pass == 0) result = READ_ERROR; break; }

        if (!m_prev_active || epoch != c_epoch.load()) {
            resetRun(epoch);
            m_prev_active = true;
        }
        reached = true;
        c_pumps.fetch_add(1);

        // Longest pause between two pumps of the same run (first read of a pass only).
        if (pass == 0) {
            if (m_last_pump_s > 0.0) {
                const double gap_ms = (t0 - m_last_pump_s) * 1000.0;
                if (gap_ms > c_pump_gap_max.load()) c_pump_gap_max = gap_ms;
            }
            m_last_pump_s = t0;
        }

        // Clock mapping. The plugin read its clock somewhere between t0 and
        // t1, so the offset is known to +-(t1 - t0) / 2. Keep the tightest
        // one; replace it after a second so a slow drift is followed.
        if (info.struct_size >= 16) {
            const double cand = 0.5 * (t0 + t1) - info.t_now_s;
            const double unc = 0.5 * (t1 - t0);
            if (!m_have_offset || unc <= m_offset_unc || t1 - m_offset_time > 1.0) {
                m_offset = cand; m_offset_unc = unc; m_offset_time = t1; m_have_offset = true;
                c_offset = cand; c_offset_unc = unc * 1000.0;
            }
        }
        if (info.struct_size >= 32) { c_overruns = info.overruns; c_pending = info.pending; }
        if ((uint32_t)n > c_max_batch.load()) c_max_batch = (uint32_t)n;

        for (int i = 0; i < n; i++) {
            const StewartStreamSample& s = buf[i];
            HostSample hs;
            hs.s = s;
            hs.t_arrival_host_s = s.t_arrival_s + m_offset;
            hs.t_host_s = t1;
            hs.epoch = epoch;
            hs.batch = (uint32_t)n;
            hs.game = game;

            if (!m_have_last) {
                c_first_seq = s.seq;
            } else {
                if (s.seq != m_last_seq + 1) {
                    c_seq_breaks.fetch_add(1);
                    if (s.seq > m_last_seq + 1) c_seq_missing.fetch_add(s.seq - m_last_seq - 1);
                }
                const double excess_ms = ((hs.t_host_s - m_last_t_host) -
                                          (hs.t_arrival_host_s - m_last_arr_host)) * 1000.0;
                if (excess_ms > c_excess_max.load()) c_excess_max = excess_ms;
                if ((s.flags & STEWART_STREAM_SRC_TIME) && m_last_has_src &&
                    !(s.flags & STEWART_STREAM_RESYNC) && s.t_src_us < m_last_src_us)
                    c_src_back.fetch_add(1);
            }
            m_have_last = true;
            m_last_seq = s.seq;
            m_last_has_src = (s.flags & STEWART_STREAM_SRC_TIME) != 0;
            m_last_src_us = s.t_src_us;
            m_last_t_host = hs.t_host_s;
            m_last_arr_host = hs.t_arrival_host_s;
            c_last_seq = s.seq;
            if (s.flags & STEWART_STREAM_SETTLED) c_settled.fetch_add(1);
            if (s.flags & STEWART_STREAM_RESYNC)  c_resync.fetch_add(1);

            double delay_ms = (hs.t_host_s - hs.t_arrival_host_s) * 1000.0;
            if (delay_ms < 0.0) delay_ms = 0.0;      // inside the clock uncertainty
            m_delay_sum += delay_ms;
            m_delay_n++;
            c_delay_mean = m_delay_sum / (double)m_delay_n;
            if (delay_ms > c_delay_max.load()) c_delay_max = delay_ms;
            static const double edge[7] = { 1, 2, 5, 10, 20, 50, 100 };
            int b = 0;
            while (b < 7 && delay_ms >= edge[b]) b++;
            c_hist[b].fetch_add(1);

            if (m_tap) {
                const uint64_t head = m_tap_head.load(std::memory_order_relaxed);
                m_tap[head % TAP_SIZE] = hs;
                m_tap_head.store(head + 1, std::memory_order_release);
            }
            if (SinkFn sink = m_sink.load(std::memory_order_acquire)) sink(m_sink_ctx, hs);
        }
        c_drained.fetch_add((uint64_t)n);
        m_rate_n += (uint64_t)n;
        total += n;

        // Rate over full seconds.
        if (m_rate_t0 == 0.0) { m_rate_t0 = t1; m_rate_n = 0; }
        else if (t1 - m_rate_t0 >= 1.0) {
            c_rate_hz = (double)m_rate_n / (t1 - m_rate_t0);
            m_rate_t0 = t1;
            m_rate_n = 0;
        }
        if (n < READ_MAX) break;
    }

    if (result == READ_NONE) { m_prev_active = false; c_active = false; }
    else if (reached) c_active = true;
    return total > 0 ? total : result;
}

void InputStreamStage::run(const ReadFn& read, const std::atomic<bool>& stop, const std::atomic<bool>* notify_armed) {
    run(ReadGameFn([&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e, uint32_t* g) { *g = 0; return read(o, m, i, e); }), stop, notify_armed);
}

void InputStreamStage::run(const ReadGameFn& read, const std::atomic<bool>& stop, const std::atomic<bool>* notify_armed) {
    const ClockFn clock = &InputStreamStage::steadySeconds;
#ifdef _WIN32
    // A high-resolution waitable timer gives 1 ms waits without relying on
    // timeBeginPeriod, which Windows 11 stops honouring for a covered or
    // minimised window. Older Windows: fall back to Sleep(1).
    HANDLE timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                          TIMER_ALL_ACCESS);
#endif
    // APP_PERFORMANCE_PLAN stage 1: while a stream plugin answers, this thread carries every sample to the R14 link (TIME_CRITICAL)
    // at up to 1 kHz: it runs at HIGHEST (above the render thread, below the link and heartbeat threads), and back at NORMAL
    // while no plugin is active. A plugin without stewart_plugin_stream_notify is polled every 1 ms; perf41: one with it
    // signals m_notify_ev per sample and the thread waits for that.
    bool raised = false;
    auto priority = [&](bool up) {
        if (up == raised) return;
        raised = up;
#ifdef _WIN32
        SetThreadPriority(GetCurrentThread(), up ? THREAD_PRIORITY_HIGHEST : THREAD_PRIORITY_NORMAL);
#endif
    };
    while (!stop.load()) {
        m_wakes.tick();
        const int r = pump(read, clock);
        if (r == READ_NONE) {
            priority(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        if (r > 0 || c_active.load()) priority(true);
#ifdef _WIN32
        // perf41: the active plugin signals m_notify_ev after every sample it queues (plugin_stream.h): wait for that,
        // not a 1 ms poll. Samples left in the plugin after this pump (a full batch): read again at once. The 20 ms
        // timeout keeps the counters and a plugin that stops signalling going. A sample queued during the pump left the
        // event set, so the wait returns at once (nothing is missed; an extra pump reads 0).
        if (r != READ_BUSY && notify_armed && notify_armed->load() && m_notify_ev) {
            if (c_pending.load() > 0) continue;
            WaitForSingleObject((HANDLE)m_notify_ev, 20);
            continue;
        }
        if (timer) {
            LARGE_INTEGER due;
            due.QuadPart = -10000;                 // 1 ms, relative, 100 ns units
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) {
                WaitForSingleObject(timer, 50);
                continue;
            }
        }
#endif
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    priority(false);
#ifdef _WIN32
    if (timer) CloseHandle(timer);
#endif
}

InputStreamCounters InputStreamStage::counters() const {
    InputStreamCounters c;
    c.active = c_active.load();
    c.epoch = c_epoch.load();
    c.activations = c_activations.load();
    c.pumps = c_pumps.load();
    c.busy = c_busy.load();
    c.errors = c_errors.load();
    c.drained = c_drained.load();
    c.first_seq = c_first_seq.load();
    c.last_seq = c_last_seq.load();
    c.seq_breaks = c_seq_breaks.load();
    c.seq_missing = c_seq_missing.load();
    c.overruns = c_overruns.load();
    c.pending = c_pending.load();
    c.settled = c_settled.load();
    c.resync = c_resync.load();
    c.src_time_back = c_src_back.load();
    c.max_batch = c_max_batch.load();
    c.rate_hz = c_rate_hz.load();
    c.delay_ms_mean = c_delay_mean.load();
    c.delay_ms_max = c_delay_max.load();
    c.excess_gap_ms_max = c_excess_max.load();
    c.pump_gap_ms_max = c_pump_gap_max.load();
    c.clock_offset_s = c_offset.load();
    c.clock_uncert_ms = c_offset_unc.load();
    for (int i = 0; i < 8; i++) c.delay_hist[i] = c_hist[i].load();
    c.tap_total = m_tap_head.load();
    return c;
}

void InputStreamStage::snapshot(std::vector<HostSample>& out) const {
    out.clear();
    if (!m_tap) return;
    const uint64_t h1 = m_tap_head.load(std::memory_order_acquire);
    const uint64_t first = h1 > TAP_SIZE ? h1 - TAP_SIZE : 0;
    out.resize((size_t)(h1 - first));
    for (uint64_t i = first; i < h1; i++) out[(size_t)(i - first)] = m_tap[i % TAP_SIZE];
    // While we copied, the writer may have reused the oldest slots: row k of
    // the copy is only trustworthy if k > head_now - TAP_SIZE (the slot of
    // row head_now - TAP_SIZE is the one being written at this moment).
    const uint64_t h2 = m_tap_head.load(std::memory_order_acquire);
    if (h2 >= TAP_SIZE) {
        const uint64_t keep_from = h2 - TAP_SIZE + 1;
        if (keep_from > first) {
            const uint64_t drop = keep_from - first;
            if (drop >= out.size()) out.clear();
            else out.erase(out.begin(), out.begin() + (ptrdiff_t)drop);
        }
    }
}

bool InputStreamStage::writeCsv(const char* path, const std::vector<HostSample>& rows) {
    FILE* f = fopen(path, "w");
    if (!f) return false;
    fprintf(f, "epoch,seq,flags,batch,t_src_us,t_arrival_plugin_s,t_arrival_host_s,t_host_s,"
               "delay_ms,surge,sway,heave,roll,pitch,yaw\n");
    for (const HostSample& r : rows) {
        fprintf(f, "%u,%llu,%u,%u,%llu,%.6f,%.6f,%.6f,%.4f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                r.epoch, (unsigned long long)r.s.seq, r.s.flags, r.batch,
                (unsigned long long)r.s.t_src_us, r.s.t_arrival_s, r.t_arrival_host_s, r.t_host_s,
                (r.t_host_s - r.t_arrival_host_s) * 1000.0,
                r.s.output[0], r.s.output[1], r.s.output[2],
                r.s.output[3], r.s.output[4], r.s.output[5]);
    }
    const bool ok = ferror(f) == 0;
    return fclose(f) == 0 && ok;
}
