#pragma once
/*
 * ThreadWakeCounter: how often a background thread wakes and its longest pause between two wakes (APP_PERFORMANCE_PLAN
 * stage 1, section B). One writer (the thread itself, tick() once per loop iteration), any number of readers. Cheap: two
 * relaxed atomic stores and a compare in the common case, no lock, no allocation, no system call beyond the clock read.
 *
 * Readers: wakes() is a running count (take two readings to get a rate); takeGapMaxUs() returns the longest gap since the
 * previous take and starts a new window (the r14_perf control verb and the wake-rate harness use it).
 */
#include <atomic>
#include <chrono>
#include <cstdint>

struct ThreadWakeCounter {
    std::atomic<uint64_t> n{0};
    std::atomic<long long> last_us{0};
    std::atomic<long long> gap_max_us{0};

    static long long nowUs() {
        return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    // The owning thread, once per loop iteration.
    void tick() {
        const long long t = nowUs();
        const long long prev = last_us.load(std::memory_order_relaxed);
        if (prev > 0) {
            const long long gap = t - prev;
            long long cur = gap_max_us.load(std::memory_order_relaxed);
            while (gap > cur && !gap_max_us.compare_exchange_weak(cur, gap, std::memory_order_relaxed)) {}
        }
        last_us.store(t, std::memory_order_relaxed);
        n.fetch_add(1, std::memory_order_relaxed);
    }
    // The thread is parked on purpose (it will not tick until woken): the next gap is not a stall, do not count it.
    void park() { last_us.store(0, std::memory_order_relaxed); }
    uint64_t wakes() const { return n.load(std::memory_order_relaxed); }
    long long takeGapMaxUs() { return gap_max_us.exchange(0, std::memory_order_relaxed); }
    long long peekGapMaxUs() const { return gap_max_us.load(std::memory_order_relaxed); }
};

// The legacy HIL TX thread (App::hilTxLoop, app.cpp). Process-wide: App is a single global instance.
inline ThreadWakeCounter g_hil_tx_wakes;
