#pragma once
/*
 * ENGINE M0: the engine's control API server (docs/ENGINE_ARCHITECTURE.md, "IPC contract").
 *
 * The app's protocol (newline-delimited JSON on 127.0.0.1): {"id":n,"cmd":"...","args":{...},"token":"..."} ->
 * {"id":n,"ok":true,"result":{...}} or {"id":n,"ok":false,"error":"<words>","code":"<CODE>"}.
 *
 * Differences from the app's server (src/control_server.cpp), each a finding of docs/ENGINE_SERVICE_PLAN.md:
 *   - SO_EXCLUSIVEADDRUSE (no second program can bind the port; the app uses SO_REUSEADDR);
 *   - a first line that is not a JSON object (an HTTP request from a web page: "GET / HTTP/1.1", "POST ...") closes the
 *     connection with no reply;
 *   - the token: state-changing, motion and test verbs need the per-user token; read-only and stop verbs do not;
 *   - commands do not run on a drawing thread: read verbs and stops on the connection's thread, the rest on the core thread;
 *   - subscribe {topics, hz}: the connection also receives push lines {"topic":"status"|"log", ...} at the asked rate.
 * One thread per connection (at most kMaxConn), plus one push thread per subscribed connection.
 */
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "thread_perf.h"

namespace eng {

class EngineCore;
class EngineLog;

class EngineServer {
public:
    static constexpr int kMaxConn = 32;
    EngineServer(EngineCore& core, EngineLog& log, const std::string& token) : m_core(core), m_log(log), m_token(token) {}
    ~EngineServer() { stop(); }
    // False and err (bind_failed true when the port is taken).
    bool start(int port, std::string& err, bool& bind_failed);
    void stop();
    int port() const { return m_port; }
    uint64_t httpRejected() const { return m_http_rejected.load(); }
    uint64_t tokenRefused() const { return m_token_refused.load(); }
    int connections() const { return m_live.load(); }
    struct Conn;
private:
    void acceptLoop();
    void connLoop(std::shared_ptr<Conn> c);
    void pushLoop(std::shared_ptr<Conn> c);
    std::string dispatch(const std::string& line, std::shared_ptr<Conn>& c, bool& close_after);
    bool sendLine(Conn& c, const std::string& line);

    EngineCore& m_core;
    EngineLog& m_log;
    std::string m_token;
    int m_port = 0;
    uintptr_t m_listen = ~uintptr_t(0);
    std::atomic<bool> m_stop{false};
    std::thread m_accept;
    std::mutex m_conn_lock;
    std::vector<std::shared_ptr<Conn>> m_conns;
    std::atomic<int> m_live{0};
    std::atomic<uint64_t> m_http_rejected{0}, m_token_refused{0}, m_conn_total{0};
};

}  // namespace eng
