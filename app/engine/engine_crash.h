#pragma once
/*
 * ENGINE M0: the engine's crash handler (the app's crash_handler.h shows a message box and has no caller; a tray engine must
 * not wait for a click). On an unhandled exception: (1) the last gasp, EngineCore::lastGasp(): an ordered stop to the board
 * (R14Link::stop: an atomic and an event, taken by the link thread, which is still running) and the logs flushed, bounded
 * at ~0.5 s; (2) a text log and a minidump in <data_dir>\crash; (3) the process ends with the exception code.
 */
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <dbghelp.h>
#include <cstdio>
#include <atomic>
#include "engine_core.h"

#pragma comment(lib, "dbghelp.lib")

namespace eng {

inline wchar_t g_crash_dir[MAX_PATH] = {};
inline std::atomic<int> g_crash_entered{0};

inline LONG WINAPI engine_crash_filter(EXCEPTION_POINTERS* ep) {
    if (g_crash_entered.fetch_add(1) != 0) return EXCEPTION_EXECUTE_HANDLER;   // a second crash while handling: just end
    const DWORD code = ep && ep->ExceptionRecord ? ep->ExceptionRecord->ExceptionCode : 0;
    // 1. The board first.
    if (g_engine) {
        g_engine->log().write("crash", "unhandled exception 0x%08lX: last gasp (ordered stop to the board, logs flushed)", (unsigned long)code);
        g_engine->lastGasp();
    }
    // 2. The record.
    SYSTEMTIME st; GetLocalTime(&st);
    wchar_t base[MAX_PATH + 64];
    swprintf_s(base, L"%s\\crash-%04d%02d%02d-%02d%02d%02d-%lu", g_crash_dir, st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond,
               (unsigned long)GetCurrentProcessId());
    wchar_t p[MAX_PATH + 80];
    swprintf_s(p, L"%s.log", base);
    FILE* f = _wfopen(p, L"w");
    if (f) {
        fprintf(f, "stewart-engine crash\nexception 0x%08lX at %p\nthread %lu\nlast gasp: %s\n", (unsigned long)code,
                ep && ep->ExceptionRecord ? ep->ExceptionRecord->ExceptionAddress : nullptr, (unsigned long)GetCurrentThreadId(),
                g_engine ? "ordered stop requested, logs flushed" : "no engine");
        fclose(f);
    }
    swprintf_s(p, L"%s.dmp", base);
    HANDLE h = CreateFileW(p, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h != INVALID_HANDLE_VALUE) {
        MINIDUMP_EXCEPTION_INFORMATION mei; mei.ThreadId = GetCurrentThreadId(); mei.ExceptionPointers = ep; mei.ClientPointers = FALSE;
        MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), h, MiniDumpWithThreadInfo, ep ? &mei : nullptr, nullptr, nullptr);
        CloseHandle(h);
    }
    if (g_engine) g_engine->log().flush();
    return EXCEPTION_EXECUTE_HANDLER;
}

inline void install_engine_crash_handler(const std::wstring& crash_dir) {
    wcsncpy_s(g_crash_dir, crash_dir.c_str(), _TRUNCATE);
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);   // no Windows Error Reporting dialog: a tray process ends quietly
    SetUnhandledExceptionFilter(engine_crash_filter);
}

}  // namespace eng
