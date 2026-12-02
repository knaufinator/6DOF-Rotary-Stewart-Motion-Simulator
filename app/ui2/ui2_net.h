#pragma once
/*
 * UI2: the app's only link to the world: the engine's control API (newline JSON over 127.0.0.1, docs/ENGINE_ARCHITECTURE.md
 * section 4, api 4 additions in docs/UI2_DESIGN.md). Three background threads, none of them touches the UI:
 *   state    connects, says hello (api 4), subscribes the "rig" topic (pushed on change), reconnects every second when the
 *            engine is gone. Each new rig_state is stored as text and the UI is woken (wake()).
 *   request  one persistent connection for verbs (the token read from the engine's data folder); replies are queued and the
 *            UI is woken. Verbs never block the UI (a session arm takes seconds).
 *   plot     only while a live plot is on screen: subscribes the "plot" topic at 12 Hz and keeps the newest 20 s.
 */
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ui2 {

struct NetConfig {
    int port = 8775;
    std::string token_file;          // <engine data dir>\token
};

struct Reply {
    int tag = 0;                     // the caller's tag
    std::string cmd;
    bool ok = false;
    std::string code, error;         // when !ok
    std::string result;              // JSON text when ok
};

struct PlotSample { double t; float v[6]; float r[6]; };   // v = what the game sends; r = what the rig does after the settings (round 3)

class EngineClient {
public:
    void start(const NetConfig& c, std::function<void()> wake);
    void stop();

    bool connected() const { return m_connected.load(); }
    // The newest rig_state (JSON text) and its version (bumped on every change; 0 = never).
    uint64_t rigVersion() const { return m_rig_ver.load(); }
    std::string rigText() const { std::lock_guard<std::mutex> g(m_lock); return m_rig; }
    std::string helloText() const { std::lock_guard<std::mutex> g(m_lock); return m_hello; }
    uint64_t connVersion() const { return m_conn_ver.load(); }   // bumped at every connect / disconnect

    // Queue a verb; the reply comes back through takeReplies(). token: send the per-user token.
    void request(int tag, const std::string& cmd, const std::string& args_json = "{}", bool token = true);
    void takeReplies(std::vector<Reply>& out);
    int pending() const { return m_pending.load(); }

    // Live plot: on while a plot is shown.
    void plotEnable(bool on);
    void plotCopy(std::vector<PlotSample>& out, double& newest_t) const;
    uint64_t plotVersion() const { return m_plot_ver.load(); }
    double plotRate() const { return m_plot_rate.load(); }

private:
    void stateLoop();
    void requestLoop();
    void plotLoop();
    std::string readToken();

    NetConfig m_cfg;
    std::function<void()> m_wake;
    std::atomic<bool> m_quit{false};
    std::thread m_state, m_req, m_plot;
    std::atomic<bool> m_connected{false};
    std::atomic<uint64_t> m_rig_ver{0}, m_conn_ver{0};
    mutable std::mutex m_lock;
    std::string m_rig, m_hello;
    uintptr_t m_state_sock = ~uintptr_t(0);

    struct Req { int tag; std::string cmd, args; bool token; };
    std::mutex m_qlock;
    std::condition_variable m_qcv;
    std::deque<Req> m_q;
    std::vector<Reply> m_replies;
    std::atomic<int> m_pending{0};
    uintptr_t m_req_sock = ~uintptr_t(0);

    std::atomic<bool> m_plot_on{false};
    std::mutex m_plot_cv_lock;
    std::condition_variable m_plot_cv;
    mutable std::mutex m_plot_lock;
    std::deque<PlotSample> m_plot_buf;
    std::atomic<uint64_t> m_plot_ver{0};
    std::atomic<double> m_plot_rate{0};
    uintptr_t m_plot_sock = ~uintptr_t(0);
};

}  // namespace ui2
