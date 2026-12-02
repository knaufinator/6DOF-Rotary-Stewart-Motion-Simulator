#include "ui2_net.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

namespace ui2 {

namespace {
constexpr uintptr_t kNoSock = ~uintptr_t(0);

void name_thread(const wchar_t* n) {
    typedef HRESULT(WINAPI * SetDesc)(HANDLE, PCWSTR);
    static SetDesc f = (SetDesc)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription");
    if (f) f(GetCurrentThread(), n);
}

double now_s() {
    static LARGE_INTEGER f = [] { LARGE_INTEGER x; QueryPerformanceFrequency(&x); return x; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c); return double(c.QuadPart) / double(f.QuadPart);
}

// Connect to 127.0.0.1:port within ms; INVALID_SOCKET when the engine is not there.
SOCKET connect_local(int port, int ms) {
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) return s;
    u_long nb = 1; ioctlsocket(s, FIONBIO, &nb);
    sockaddr_in a = {}; a.sin_family = AF_INET; a.sin_port = htons((u_short)port); inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    connect(s, (sockaddr*)&a, sizeof(a));
    fd_set w, e; FD_ZERO(&w); FD_ZERO(&e); FD_SET(s, &w); FD_SET(s, &e);
    timeval tv; tv.tv_sec = ms / 1000; tv.tv_usec = (ms % 1000) * 1000;
    if (select(0, nullptr, &w, &e, &tv) != 1 || FD_ISSET(s, &e)) { closesocket(s); return INVALID_SOCKET; }
    nb = 0; ioctlsocket(s, FIONBIO, &nb);
    BOOL nd = TRUE; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&nd, sizeof(nd));
    return s;
}

bool send_line(SOCKET s, const std::string& l) {
    std::string x = l + "\n"; size_t off = 0;
    while (off < x.size()) { int n = send(s, x.data() + off, int(x.size() - off), 0); if (n <= 0) return false; off += size_t(n); }
    return true;
}

// One line (without the newline); false on a closed socket or a timeout (ms; 0 = block).
bool recv_line(SOCKET s, std::string& buf, std::string& line, int ms) {
    for (;;) {
        size_t nl = buf.find('\n');
        if (nl != std::string::npos) { line = buf.substr(0, nl); buf.erase(0, nl + 1); if (!line.empty() && line.back() == '\r') line.pop_back(); return true; }
        if (ms > 0) {
            fd_set r; FD_ZERO(&r); FD_SET(s, &r); timeval tv; tv.tv_sec = ms / 1000; tv.tv_usec = (ms % 1000) * 1000;
            if (select(0, &r, nullptr, nullptr, &tv) != 1) return false;
        }
        char b[16384]; int n = recv(s, b, sizeof(b), 0);
        if (n <= 0) return false;
        buf.append(b, size_t(n));
    }
}

void close_sock(uintptr_t& s) { if (s != kNoSock) { shutdown(SOCKET(s), SD_BOTH); closesocket(SOCKET(s)); s = kNoSock; } }
}  // namespace

void EngineClient::start(const NetConfig& c, std::function<void()> wake) {
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
    m_cfg = c; m_wake = std::move(wake);
    m_quit.store(false);
    m_state = std::thread(&EngineClient::stateLoop, this);
    m_req = std::thread(&EngineClient::requestLoop, this);
    m_plot = std::thread(&EngineClient::plotLoop, this);
}

void EngineClient::stop() {
    m_quit.store(true);
    { std::lock_guard<std::mutex> g(m_lock); close_sock(m_state_sock); }
    { std::lock_guard<std::mutex> g(m_qlock); close_sock(m_req_sock); m_qcv.notify_all(); }
    { std::lock_guard<std::mutex> g(m_plot_cv_lock); close_sock(m_plot_sock); m_plot_cv.notify_all(); }
    if (m_state.joinable()) m_state.join();
    if (m_req.joinable()) m_req.join();
    if (m_plot.joinable()) m_plot.join();
    WSACleanup();
}

std::string EngineClient::readToken() {
    std::ifstream f(m_cfg.token_file, std::ios::binary);
    if (!f) return std::string();
    std::stringstream ss; ss << f.rdbuf(); std::string t = ss.str();
    while (!t.empty() && (t.back() == '\n' || t.back() == '\r' || t.back() == ' ')) t.pop_back();
    return t;
}

void EngineClient::stateLoop() {
    name_thread(L"ui2-net-state");
    while (!m_quit.load()) {
        SOCKET s = connect_local(m_cfg.port, 400);
        if (s == INVALID_SOCKET) {
            if (m_connected.exchange(false)) { m_conn_ver.fetch_add(1); if (m_wake) m_wake(); }
            for (int i = 0; i < 10 && !m_quit.load(); ++i) Sleep(100);   // retry every second
            continue;
        }
        { std::lock_guard<std::mutex> g(m_lock); m_state_sock = uintptr_t(s); }
        std::string buf, line;
        bool ok = send_line(s, "{\"id\":1,\"cmd\":\"hello\",\"args\":{\"client\":\"stewart-app\",\"api\":4}}") && recv_line(s, buf, line, 3000);
        if (ok) {
            cJSON* r = cJSON_Parse(line.c_str());
            ok = r && cJSON_IsTrue(cJSON_GetObjectItem(r, "ok"));
            if (ok) { cJSON* res = cJSON_GetObjectItem(r, "result"); char* t = cJSON_PrintUnformatted(res); std::lock_guard<std::mutex> g(m_lock); m_hello = t ? t : ""; if (t) cJSON_free(t); }
            if (r) cJSON_Delete(r);
        }
        // The rig topic is pushed on change (and every 2 s as a keep-alive); 10 Hz is the most it is checked.
        ok = ok && send_line(s, "{\"id\":2,\"cmd\":\"subscribe\",\"args\":{\"topics\":[\"rig\"],\"hz\":10}}");
        if (ok) { m_connected.store(true); m_conn_ver.fetch_add(1); if (m_wake) m_wake(); }
        while (ok && !m_quit.load()) {
            if (!recv_line(s, buf, line, 5000)) break;   // no keep-alive in 5 s: the engine hangs or is gone
            cJSON* m = cJSON_Parse(line.c_str());
            if (!m) continue;
            cJSON* tp = cJSON_GetObjectItem(m, "topic");
            if (cJSON_IsString(tp) && !strcmp(tp->valuestring, "rig")) {
                const bool changed = cJSON_IsTrue(cJSON_GetObjectItem(m, "changed"));
                if (changed || m_rig_ver.load() == 0) {
                    char* t = cJSON_PrintUnformatted(cJSON_GetObjectItem(m, "data"));
                    { std::lock_guard<std::mutex> g(m_lock); m_rig = t ? t : "{}"; }
                    if (t) cJSON_free(t);
                    m_rig_ver.fetch_add(1);
                    if (m_wake) m_wake();
                }
            }
            cJSON_Delete(m);
        }
        { std::lock_guard<std::mutex> g(m_lock); close_sock(m_state_sock); }
        if (m_connected.exchange(false)) { m_conn_ver.fetch_add(1); if (m_wake) m_wake(); }
    }
}

void EngineClient::request(int tag, const std::string& cmd, const std::string& args_json, bool token) {
    std::lock_guard<std::mutex> g(m_qlock);
    m_q.push_back(Req{tag, cmd, args_json.empty() ? "{}" : args_json, token});
    m_pending.fetch_add(1);
    m_qcv.notify_one();
}

void EngineClient::takeReplies(std::vector<Reply>& out) {
    std::lock_guard<std::mutex> g(m_qlock);
    out.swap(m_replies); m_replies.clear();
}

void EngineClient::requestLoop() {
    name_thread(L"ui2-net-request");
    SOCKET s = INVALID_SOCKET; std::string buf; int id = 100;
    while (!m_quit.load()) {
        Req q;
        {
            std::unique_lock<std::mutex> lk(m_qlock);
            m_qcv.wait(lk, [&] { return m_quit.load() || !m_q.empty(); });
            if (m_quit.load()) break;
            q = m_q.front(); m_q.pop_front();
        }
        Reply r; r.tag = q.tag; r.cmd = q.cmd;
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (s == INVALID_SOCKET) {
                s = connect_local(m_cfg.port, 500); buf.clear();
                std::lock_guard<std::mutex> g(m_qlock); m_req_sock = s == INVALID_SOCKET ? kNoSock : uintptr_t(s);
            }
            if (s == INVALID_SOCKET) { r.ok = false; r.code = "ENGINE_DOWN"; r.error = "The motion engine is not running."; break; }
            ++id;
            std::string req = "{\"id\":" + std::to_string(id) + ",\"cmd\":\"" + q.cmd + "\",\"args\":" + q.args;
            if (q.token) { const std::string t = readToken(); if (!t.empty()) req += ",\"token\":\"" + t + "\""; }
            req += "}";
            std::string line; bool got = false;
            if (send_line(s, req)) {
                // A session arm can take ~10 s; the engine answers TIMEOUT itself after 65 s.
                while (recv_line(s, buf, line, 70000)) {
                    cJSON* m = cJSON_Parse(line.c_str());
                    if (!m) continue;
                    cJSON* iv = cJSON_GetObjectItem(m, "id");
                    if (cJSON_IsNumber(iv) && iv->valueint == id) {
                        r.ok = cJSON_IsTrue(cJSON_GetObjectItem(m, "ok"));
                        if (r.ok) { char* t = cJSON_PrintUnformatted(cJSON_GetObjectItem(m, "result")); r.result = t ? t : "{}"; if (t) cJSON_free(t); }
                        else { cJSON* e = cJSON_GetObjectItem(m, "error"); cJSON* c = cJSON_GetObjectItem(m, "code");
                               r.error = cJSON_IsString(e) ? e->valuestring : "error"; r.code = cJSON_IsString(c) ? c->valuestring : ""; }
                        got = true;
                    }
                    cJSON_Delete(m);
                    if (got) break;
                }
            }
            if (got) break;
            { std::lock_guard<std::mutex> g(m_qlock); close_sock(m_req_sock); }
            s = INVALID_SOCKET;
            r.ok = false; r.code = "ENGINE_DOWN"; r.error = "The motion engine did not answer.";
        }
        {
            std::lock_guard<std::mutex> g(m_qlock);
            m_replies.push_back(r);
        }
        m_pending.fetch_sub(1);
        if (m_wake) m_wake();
    }
    std::lock_guard<std::mutex> g(m_qlock); close_sock(m_req_sock);
}

void EngineClient::plotEnable(bool on) {
    if (m_plot_on.exchange(on) == on) return;
    std::lock_guard<std::mutex> g(m_plot_cv_lock);
    if (!on) close_sock(m_plot_sock);
    m_plot_cv.notify_all();
}

void EngineClient::plotCopy(std::vector<PlotSample>& out, double& newest_t) const {
    std::lock_guard<std::mutex> g(m_plot_lock);
    out.assign(m_plot_buf.begin(), m_plot_buf.end());
    newest_t = m_plot_buf.empty() ? 0 : m_plot_buf.back().t;
}

void EngineClient::plotLoop() {
    name_thread(L"ui2-net-plot");
    while (!m_quit.load()) {
        {
            std::unique_lock<std::mutex> lk(m_plot_cv_lock);
            m_plot_cv.wait(lk, [&] { return m_quit.load() || m_plot_on.load(); });
        }
        if (m_quit.load()) break;
        SOCKET s = connect_local(m_cfg.port, 400);
        if (s == INVALID_SOCKET) { Sleep(500); continue; }
        { std::lock_guard<std::mutex> g(m_plot_cv_lock); m_plot_sock = uintptr_t(s); }
        { std::lock_guard<std::mutex> g(m_plot_lock); m_plot_buf.clear(); }   // round 2: the first push carries the newest ~12 s
        std::string buf, line;
        // 12 pushes a second: each carries every sample since the last one (the plugin's rate, up to 400 per push).
        bool ok = send_line(s, "{\"id\":1,\"cmd\":\"subscribe\",\"args\":{\"topics\":[\"plot\"],\"hz\":12}}");
        double rate_t0 = now_s(); size_t rate_n = 0; bool first_msg = true;
        while (ok && m_plot_on.load() && !m_quit.load()) {
            if (!recv_line(s, buf, line, 2000)) { if (!m_plot_on.load()) break; continue; }
            cJSON* m = cJSON_Parse(line.c_str());
            if (!m) continue;
            cJSON* rows = cJSON_GetObjectItem(m, "rows");
            const bool had_rows = cJSON_IsArray(rows);
            if (had_rows) {
                std::lock_guard<std::mutex> g(m_plot_lock);
                for (cJSON* r = rows->child; r; r = r->next) {
                    PlotSample p; cJSON* x = r->child; p.t = x ? x->valuedouble : 0; x = x ? x->next : nullptr;
                    for (int i = 0; i < 6; ++i) { p.v[i] = x ? (float)x->valuedouble : 0.f; x = x ? x->next : nullptr; }
                    for (int i = 0; i < 6; ++i) { p.r[i] = x ? (float)x->valuedouble : 0.f; x = x ? x->next : nullptr; }
                    m_plot_buf.push_back(p); ++rate_n;
                }
                while (!m_plot_buf.empty() && m_plot_buf.back().t - m_plot_buf.front().t > 20.0) m_plot_buf.pop_front();
                while (m_plot_buf.size() > 30000) m_plot_buf.pop_front();
            }
            cJSON_Delete(m);
            const double t = now_s();
            if (first_msg && had_rows) { first_msg = false; rate_n = 0; rate_t0 = t; }   // the history batch is not "arriving"
            if (t - rate_t0 >= 1.0) { m_plot_rate.store(double(rate_n) / (t - rate_t0)); rate_t0 = t; rate_n = 0; }
            m_plot_ver.fetch_add(1);
            if (m_wake) m_wake();
        }
        { std::lock_guard<std::mutex> g(m_plot_cv_lock); close_sock(m_plot_sock); }
    }
}

}  // namespace ui2
