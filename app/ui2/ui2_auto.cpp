#include "ui2_auto.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <chrono>

namespace ui2 {

bool AutoServer::start(int port, std::function<void()> wake, std::string& err) {
    m_wake = std::move(wake);
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
    SOCKET ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    BOOL yes = TRUE; setsockopt(ls, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char*)&yes, sizeof(yes));
    sockaddr_in a = {}; a.sin_family = AF_INET; a.sin_port = htons((u_short)port); inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);   // loopback only
    if (bind(ls, (sockaddr*)&a, sizeof(a)) != 0 || listen(ls, 4) != 0) { closesocket(ls); err = "automation port " + std::to_string(port) + " is taken"; return false; }
    m_listen = uintptr_t(ls);
    m_accept = std::thread(&AutoServer::acceptLoop, this);
    return true;
}

void AutoServer::stop() {
    m_quit.store(true);
    if (m_listen != ~uintptr_t(0)) { closesocket(SOCKET(m_listen)); m_listen = ~uintptr_t(0); }
    if (m_accept.joinable()) m_accept.join();
    for (auto& t : m_conns) if (t.joinable()) t.detach();   // a connection thread may wait on a reply that never comes at exit
    std::lock_guard<std::mutex> g(m_lock);
    for (auto& c : m_q) c->reply.set_value("{\"ok\":false,\"error\":\"app closing\"}");
    m_q.clear();
}

std::shared_ptr<AutoCmd> AutoServer::take() {
    std::lock_guard<std::mutex> g(m_lock);
    if (m_q.empty()) return nullptr;
    auto c = m_q.front(); m_q.pop_front(); return c;
}

void AutoServer::acceptLoop() {
    while (!m_quit.load()) {
        SOCKET s = accept(SOCKET(m_listen), nullptr, nullptr);
        if (s == INVALID_SOCKET) { if (m_quit.load()) break; Sleep(10); continue; }
        m_conns.emplace_back(&AutoServer::connLoop, this, uintptr_t(s));
    }
}

void AutoServer::connLoop(uintptr_t sock) {
    SOCKET s = SOCKET(sock);
    std::string buf; char b[8192];
    while (!m_quit.load()) {
        int n = recv(s, b, sizeof(b), 0);
        if (n <= 0) break;
        buf.append(b, size_t(n));
        size_t nl;
        while ((nl = buf.find('\n')) != std::string::npos) {
            std::string line = buf.substr(0, nl); buf.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            if (line[0] != '{') { closesocket(s); return; }   // JSON lines only (no browser)
            auto c = std::make_shared<AutoCmd>(); c->line = line;
            auto f = c->reply.get_future();
            { std::lock_guard<std::mutex> g(m_lock); m_q.push_back(c); }
            if (m_wake) m_wake();
            std::string r = f.wait_for(std::chrono::seconds(60)) == std::future_status::ready ? f.get() : "{\"ok\":false,\"error\":\"timeout\"}";
            r.push_back('\n');
            send(s, r.data(), int(r.size()), 0);
        }
    }
    closesocket(s);
}

}  // namespace ui2
