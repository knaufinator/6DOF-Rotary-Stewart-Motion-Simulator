#pragma once
/*
 * UI2: the TEST-ONLY automation channel (--automation-port N, 127.0.0.1 only, never on by default). An outside tester operates
 * the app as a user would: screenshot of the app window, click, move, drag, scroll, type, key, size. It reveals nothing about the
 * internals (no widget tree, no label lookup). One extra verb, "truth", is for the test JUDGE only (the harness): the app's
 * current page and its last message. Requests are JSON lines; the main thread executes them between frames.
 */
#include <atomic>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ui2 {

struct AutoCmd {
    std::string line;                    // the request (JSON object)
    std::promise<std::string> reply;     // the reply line (JSON object)
};

class AutoServer {
public:
    bool start(int port, std::function<void()> wake, std::string& err);
    void stop();
    // Main thread: the next queued command (nullptr none). The caller sets its reply.
    std::shared_ptr<AutoCmd> take();
    bool running() const { return m_listen != ~uintptr_t(0); }
private:
    void acceptLoop();
    void connLoop(uintptr_t s);
    std::function<void()> m_wake;
    uintptr_t m_listen = ~uintptr_t(0);
    std::atomic<bool> m_quit{false};
    std::thread m_accept;
    std::mutex m_lock;
    std::deque<std::shared_ptr<AutoCmd>> m_q;
    std::vector<std::thread> m_conns;
};

}  // namespace ui2
