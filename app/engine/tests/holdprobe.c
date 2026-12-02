/*
 * holdprobe.dll (TEST TOOL, ENGINE M1 evidence): counts the holds of the process that loads it, the same way in the engine
 * and in the app. Drop it into the plugins folder of a MEASUREMENT COPY of either program and set STEWART_HOLDPROBE_OUT to a
 * file: at load it pins itself (the plugin manager frees DLLs that are not plugins; a pinned DLL stays) and starts one
 * TIME_CRITICAL thread that waits 1 ms on a high-resolution waitable timer in a loop and appends one JSON line per gap over
 * STEWART_HOLDPROBE_MS (default 60) ms, plus a summary line every 10 s (wakes, the largest gap). Without the variable it does
 * nothing. It exports no plugin symbol, so the host lists it as an invalid plugin and never calls it.
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif

static wchar_t g_out[1024];
static double g_ms = 60.0;

static double qpc_s(void) {
    static LARGE_INTEGER f; LARGE_INTEGER c;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}

static void put(const char* line) {
    FILE* f = _wfopen(g_out, L"a");
    if (!f) return;
    fputs(line, f); fputc('\n', f); fclose(f);
}

static DWORD WINAPI watcher(LPVOID p) {
    (void)p;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    HANDLE t = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!t) return 1;
    char b[256];
    snprintf(b, sizeof(b), "{\"probe\":\"start\",\"pid\":%lu,\"t\":%.6f,\"threshold_ms\":%.1f}", (unsigned long)GetCurrentProcessId(), qpc_s(), g_ms);
    put(b);
    double last = qpc_s(), t_sum = last, max_gap = 0;
    unsigned long long wakes = 0, holds = 0;
    for (;;) {
        LARGE_INTEGER due; due.QuadPart = -10000;   /* 1 ms */
        SetWaitableTimer(t, &due, 0, NULL, NULL, FALSE);
        WaitForSingleObject(t, 1000);
        const double now = qpc_s(), g = (now - last) * 1000.0;
        last = now; ++wakes;
        if (g > max_gap) max_gap = g;
        if (g > g_ms) {
            SYSTEMTIME st; GetLocalTime(&st);
            ++holds;
            snprintf(b, sizeof(b), "{\"hold_ms\":%.1f,\"t\":%.6f,\"at\":\"%02d:%02d:%02d.%03d\"}", g, now, st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
            put(b);
        }
        if (now - t_sum >= 10.0) {
            snprintf(b, sizeof(b), "{\"probe\":\"summary\",\"t\":%.6f,\"wakes\":%llu,\"holds\":%llu,\"max_gap_ms\":%.1f}", now, wakes, holds, max_gap);
            put(b);
            t_sum = now; max_gap = 0;
        }
    }
}

BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID r) {
    (void)r;
    if (reason == DLL_PROCESS_ATTACH) {
        DWORD n = GetEnvironmentVariableW(L"STEWART_HOLDPROBE_OUT", g_out, 1024);
        if (n == 0 || n >= 1024) return TRUE;
        wchar_t ms[32];
        if (GetEnvironmentVariableW(L"STEWART_HOLDPROBE_MS", ms, 32)) g_ms = _wtof(ms);
        HMODULE self = NULL;
        GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN, (LPCWSTR)&watcher, &self);
        HANDLE th = CreateThread(NULL, 0, watcher, NULL, 0, NULL);
        if (th) CloseHandle(th);
        (void)h;
    }
    return TRUE;
}
