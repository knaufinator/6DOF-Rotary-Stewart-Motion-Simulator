#pragma once
/*
 * ENGINE M1: the motion tick's clock (+ follow-up 2026-12-01: "Setable rate and tested for reliability and timing
 * accuracy and tuned iteratively until as perfectly as can be"). Shared by the engine's tick thread (engine_core.cpp) and the
 * timing harness (tests/tick_bench.cpp), so the harness measures exactly the engine's code.
 *
 * Schedule: absolute, due(n) = t0 + n / hz on QueryPerformanceCounter. After a wait the tick is late by L = now - due.
 * Policy after a hold (an explicit, tested rule): when L reaches a whole period or more, the ticks that should have run in
 * the hold are SKIPPED (counted as missed) and the schedule continues on its original grid: the next tick is the first grid
 * point after now. Never a burst of catch-up ticks into motion; never a phase shift of the grid (no drift is introduced).
 *
 * Wait methods (the comparison of the iteration, docs/ENGINE_ARCHITECTURE.md 3.1):
 *   HiResTimer  CreateWaitableTimerEx(HIGH_RESOLUTION), one relative SetWaitableTimer per tick, WaitForSingleObject
 *   SpinAssist  HiResTimer to (due - spin_us), then a QPC spin (YieldProcessor) to due
 *   Sleep1      Sleep(ms) with a process-wide timeBeginPeriod(1) held while the clock runs (the "timer resolution" variant)
 *   TimerQueue  a timer-queue one-shot (whole milliseconds) signalling an event
 * Thread options: priority, MMCSS ("Pro Audio"), power throttling off for the thread, an affinity mask.
 */
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <avrt.h>
#include <timeapi.h>
#include <cstdint>
#include <cstring>

#pragma comment(lib, "avrt.lib")
#pragma comment(lib, "winmm.lib")

namespace eng {

enum class TickWait { HiResTimer = 0, SpinAssist = 1, Sleep1 = 2, TimerQueue = 3 };
inline const char* tick_wait_name(TickWait w) {
    switch (w) { case TickWait::HiResTimer: return "hires_timer"; case TickWait::SpinAssist: return "spin_assist";
                 case TickWait::Sleep1: return "sleep1_timeBeginPeriod"; case TickWait::TimerQueue: return "timer_queue"; }
    return "?";
}

struct TickConfig {
    int hz = 250;
    TickWait wait = TickWait::HiResTimer;
    int priority = THREAD_PRIORITY_HIGHEST;
    bool mmcss = false;
    bool no_throttle = true;
    DWORD_PTR affinity = 0;      // 0: any core
    double spin_us = 300;        // SpinAssist: the spin window before due
};

struct TickResult {
    double due = 0, now = 0;     // QPC seconds
    double late_ms = 0;          // now - due
    uint64_t skipped = 0;        // grid points skipped before this tick (the hold rule)
    uint64_t n = 0;              // grid index of this tick
};

inline double tick_qpc() {
    static LARGE_INTEGER f = [] { LARGE_INTEGER x; QueryPerformanceFrequency(&x); return x; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    return double(c.QuadPart) / double(f.QuadPart);
}

class TickClock {
public:
    ~TickClock() { end(); }
    // On the tick thread: thread options and the timer. Starts the grid now.
    void begin(const TickConfig& c) {
        end();
        m_c = c;
        if (m_c.hz < 1) m_c.hz = 1;
        m_period = 1.0 / double(m_c.hz);
        SetThreadPriority(GetCurrentThread(), m_c.priority);
        if (m_c.no_throttle) {
            THREAD_POWER_THROTTLING_STATE ts; memset(&ts, 0, sizeof(ts));
            ts.Version = THREAD_POWER_THROTTLING_CURRENT_VERSION; ts.ControlMask = THREAD_POWER_THROTTLING_EXECUTION_SPEED; ts.StateMask = 0;
            SetThreadInformation(GetCurrentThread(), ThreadPowerThrottling, &ts, sizeof(ts));
        }
        if (m_c.mmcss) { DWORD idx = 0; m_avrt = AvSetMmThreadCharacteristicsW(L"Pro Audio", &idx); }
        if (m_c.affinity) SetThreadAffinityMask(GetCurrentThread(), m_c.affinity);
        if (m_c.wait == TickWait::HiResTimer || m_c.wait == TickWait::SpinAssist)
            m_timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        if (m_c.wait == TickWait::Sleep1) { timeBeginPeriod(1); m_period1 = true; }
        if (m_c.wait == TickWait::TimerQueue) { m_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr); m_tq = CreateTimerQueue(); }
        m_t0 = tick_qpc(); m_n = 0;
    }
    void end() {
        if (m_timer) { CloseHandle(m_timer); m_timer = nullptr; }
        if (m_period1) { timeEndPeriod(1); m_period1 = false; }
        if (m_tq) { DeleteTimerQueueEx(m_tq, INVALID_HANDLE_VALUE); m_tq = nullptr; }
        if (m_ev) { CloseHandle(m_ev); m_ev = nullptr; }
        if (m_avrt) { AvRevertMmThreadCharacteristics(m_avrt); m_avrt = nullptr; }
    }
    // Wait for the next grid point; the hold rule applied. abort: an optional event that ends the wait early (returns false).
    bool next(TickResult& r, HANDLE abort = nullptr) {
        ++m_n;
        double due = m_t0 + double(m_n) * m_period;
        if (!waitUntil(due, abort)) return false;
        double now = tick_qpc();
        uint64_t skipped = 0;
        while (now - due >= m_period) {
            // A hold (late by a whole period or more): every grid point that passed is skipped, and the tick runs at the NEXT
            // grid point after now (the grid keeps its phase). So the interval to the previous tick is never shorter than a
            // period: no burst, no late half-tick squeezed in after the hold.
            const uint64_t k = uint64_t((now - m_t0) / m_period) + 1;
            skipped += k - m_n;
            m_n = k;
            due = m_t0 + double(m_n) * m_period;
            if (!waitUntil(due, abort)) return false;
            now = tick_qpc();
        }
        r.due = due; r.now = now; r.late_ms = (now - due) * 1000.0; r.skipped = skipped; r.n = m_n;
        return true;
    }
    double period() const { return m_period; }
    double t0() const { return m_t0; }
    const TickConfig& config() const { return m_c; }
private:
    static VOID CALLBACK tq_cb(PVOID p, BOOLEAN) { SetEvent((HANDLE)p); }
    bool waitUntil(double due, HANDLE abort) {
        double d = due - tick_qpc();
        if (d <= 0) return !(abort && WaitForSingleObject(abort, 0) == WAIT_OBJECT_0);
        HANDLE h[2]; DWORD nh = 0;
        switch (m_c.wait) {
            case TickWait::HiResTimer:
            case TickWait::SpinAssist: {
                double dw = d;
                if (m_c.wait == TickWait::SpinAssist) dw = d - m_c.spin_us * 1e-6;
                if (dw > 0 && m_timer) {
                    LARGE_INTEGER li; li.QuadPart = -(LONGLONG)(dw * 1e7); if (li.QuadPart == 0) li.QuadPart = -1;
                    SetWaitableTimer(m_timer, &li, 0, nullptr, nullptr, FALSE);
                    h[nh++] = m_timer; if (abort) h[nh++] = abort;
                    if (WaitForMultipleObjects(nh, h, FALSE, 2000) == WAIT_OBJECT_0 + 1) return false;
                }
                if (m_c.wait == TickWait::SpinAssist) while (tick_qpc() < due) YieldProcessor();
                break;
            }
            case TickWait::Sleep1: {
                const DWORD ms = DWORD(d * 1000.0);
                if (abort) { if (WaitForSingleObject(abort, ms) == WAIT_OBJECT_0) return false; }
                else Sleep(ms);
                break;
            }
            case TickWait::TimerQueue: {
                HANDLE t = nullptr;
                DWORD ms = DWORD(d * 1000.0 + 0.5); if (!ms) ms = 1;
                CreateTimerQueueTimer(&t, m_tq, &TickClock::tq_cb, m_ev, ms, 0, WT_EXECUTEINTIMERTHREAD | WT_EXECUTEONLYONCE);
                h[nh++] = m_ev; if (abort) h[nh++] = abort;
                const DWORD w = WaitForMultipleObjects(nh, h, FALSE, 2000);
                if (t) DeleteTimerQueueTimer(m_tq, t, nullptr);
                if (w == WAIT_OBJECT_0 + 1) return false;
                break;
            }
        }
        return !(abort && WaitForSingleObject(abort, 0) == WAIT_OBJECT_0);
    }
    TickConfig m_c;
    double m_period = 0.004, m_t0 = 0;
    uint64_t m_n = 0;
    HANDLE m_timer = nullptr, m_ev = nullptr, m_tq = nullptr, m_avrt = nullptr;
    bool m_period1 = false;
};

}  // namespace eng
