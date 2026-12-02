#pragma once
/*
 * ENGINE M0: the engine log. One file per start (<log_dir>\engine-<yyyymmdd-hhmmss>-<pid>.log) and an in-memory ring of the
 * newest kRing lines with a running sequence number (log_tail, the "log" subscribe topic). Any thread; one short lock per line
 * (the file write happens under it: the engine logs a few lines a second at most, never per sample).
 */
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace eng {

struct LogLine {
    uint64_t seq = 0;
    double t = 0;            // QPC seconds (the clock of the board logs)
    std::string wall;        // local time hh:mm:ss.mmm
    std::string src, msg;
};

class EngineLog {
public:
    static constexpr size_t kRing = 2000;
    bool open(const std::string& path);
    void close();
    void write(const char* src, const char* fmt, ...);
    void writeRaw(const char* src, const std::string& msg);
    // Lines with seq > after (at most max, oldest first). Returns the newest seq.
    uint64_t since(uint64_t after, size_t max, std::vector<LogLine>& out) const;
    uint64_t newest() const;
    std::string path() const { return m_path; }
    void flush();
private:
    mutable std::mutex m_lock;
    std::deque<LogLine> m_ring;
    uint64_t m_seq = 0;
    FILE* m_f = nullptr;
    std::string m_path;
};

double qpc_seconds();

}  // namespace eng
