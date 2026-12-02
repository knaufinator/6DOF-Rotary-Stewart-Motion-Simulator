#include "engine_log.h"
#include "engine_paths.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <cstdarg>

namespace eng {

double qpc_seconds() {
    static LARGE_INTEGER f = [] { LARGE_INTEGER x; QueryPerformanceFrequency(&x); return x; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    return double(c.QuadPart) / double(f.QuadPart);
}

bool EngineLog::open(const std::string& path) {
    std::lock_guard<std::mutex> g(m_lock);
    m_path = path;
    m_f = _wfopen(widen(path).c_str(), L"ab");
    return m_f != nullptr;
}
void EngineLog::close() {
    std::lock_guard<std::mutex> g(m_lock);
    if (m_f) { fclose(m_f); m_f = nullptr; }
}
void EngineLog::flush() {
    std::lock_guard<std::mutex> g(m_lock);
    if (m_f) fflush(m_f);
}

void EngineLog::write(const char* src, const char* fmt, ...) {
    char b[2048];
    va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
    writeRaw(src, b);
}

void EngineLog::writeRaw(const char* src, const std::string& msg) {
    SYSTEMTIME st; GetLocalTime(&st);
    char w[32]; snprintf(w, sizeof(w), "%02d:%02d:%02d.%03d", st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    LogLine l; l.t = qpc_seconds(); l.wall = w; l.src = src ? src : ""; l.msg = msg;
    std::lock_guard<std::mutex> g(m_lock);
    l.seq = ++m_seq;
    if (m_f) {
        fprintf(m_f, "%04d-%02d-%02d %s %.6f [%s] %s\n", st.wYear, st.wMonth, st.wDay, w, l.t, l.src.c_str(), l.msg.c_str());
        fflush(m_f);
    }
    m_ring.push_back(std::move(l));
    while (m_ring.size() > kRing) m_ring.pop_front();
}

uint64_t EngineLog::since(uint64_t after, size_t max, std::vector<LogLine>& out) const {
    std::lock_guard<std::mutex> g(m_lock);
    for (const auto& l : m_ring) {
        if (l.seq <= after) continue;
        if (out.size() >= max) break;
        out.push_back(l);
    }
    return m_seq;
}
uint64_t EngineLog::newest() const { std::lock_guard<std::mutex> g(m_lock); return m_seq; }

}  // namespace eng
