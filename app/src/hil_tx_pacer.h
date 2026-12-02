#pragma once
/*
 * HilTxPacer: how the legacy HIL TX thread (App::hilTxLoop) waits (APP_PERFORMANCE_PLAN stage 1, item 8).
 *   - streaming to at least one board: one high-resolution waitable timer wait to the absolute due time of the next send
 *     (CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, as input_stream.cpp and r14_link.cpp): no yield spin, no timeBeginPeriod needed.
 *     The loop schedules on its grid (last_send += interval), so a wake a fraction of a millisecond late does not change the rate.
 *   - nothing due (motion on but no HIL board open, or motion off): kIdleWaitS (50 ms) instead of a 1-2 ms nap.
 * Header only (the wake-rate harness uses it too).
 */
#include <chrono>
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

class HilTxPacer {
public:
    static constexpr double kIdleWaitS = 0.05;
    HilTxPacer() {
#ifdef _WIN32
        m_timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
#endif
    }
    ~HilTxPacer() {
#ifdef _WIN32
        if (m_timer) CloseHandle(m_timer);
#endif
    }
    HilTxPacer(const HilTxPacer&) = delete;
    HilTxPacer& operator=(const HilTxPacer&) = delete;
    static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
    // Wait until due (now() seconds). streaming: a send is due then (high-resolution timer); else an idle wait, at most kIdleWaitS.
    void waitUntil(double due, bool streaming) {
        double wait = due - now();
        if (!streaming && wait > kIdleWaitS) wait = kIdleWaitS;
        if (wait <= 0) return;
#ifdef _WIN32
        if (m_timer) {
            LARGE_INTEGER d; d.QuadPart = -(LONGLONG)(wait * 1e7);   // relative, 100 ns units
            if (d.QuadPart == 0) d.QuadPart = -1;
            if (SetWaitableTimer(m_timer, &d, 0, NULL, NULL, FALSE)) { WaitForSingleObject(m_timer, DWORD(wait * 1000) + 50); return; }
        }
#endif
        std::this_thread::sleep_for(std::chrono::duration<double>(wait));
    }
private:
#ifdef _WIN32
    HANDLE m_timer = NULL;
#endif
};
