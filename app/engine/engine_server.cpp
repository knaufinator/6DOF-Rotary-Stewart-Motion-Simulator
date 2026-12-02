#include "engine_server.h"
#include "engine_core.h"
#include "engine_log.h"
#include "engine_verbs.h"
#include "engine_paths.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <cstring>

namespace eng {

struct EngineServer::Conn {
    SOCKET s = INVALID_SOCKET;
    int id = 0;
    std::mutex send_lock;
    std::thread th, push;
    std::atomic<bool> push_stop{false};
    std::atomic<bool> done{false};
    bool sub_status = false, sub_log = false;
    bool sub_rig = false, sub_plot = false;   // UI2 topics
    double hz = 10;
    ThreadWakeCounter push_wakes;
};

namespace {
std::string print_free(cJSON* o) { char* t = cJSON_PrintUnformatted(o); std::string s = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(o); return s; }
std::string reply_ok(int id, const std::string& result_json) {
    std::string s = "{\"id\":" + std::to_string(id) + ",\"ok\":true,\"result\":" + (result_json.empty() ? "{}" : result_json) + "}";
    return s;
}
std::string reply_err(int id, const char* code, const std::string& msg) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    cJSON_AddBoolToObject(o, "ok", false);
    cJSON_AddStringToObject(o, "error", msg.c_str());
    cJSON_AddStringToObject(o, "code", code);
    return print_free(o);
}
bool looks_like_http(const std::string& l) {
    static const char* m[] = {"GET ", "POST ", "PUT ", "HEAD ", "OPTIONS ", "DELETE ", "PATCH ", "CONNECT ", "TRACE ", "PRI "};
    for (const char* x : m) if (l.compare(0, strlen(x), x) == 0) return true;
    return false;   // (a first line that is not a JSON object is refused separately)
}
void set_thread_name(const wchar_t* n) {
    typedef HRESULT(WINAPI * SetDesc)(HANDLE, PCWSTR);
    static SetDesc f = (SetDesc)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription");
    if (f) f(GetCurrentThread(), n);
}
}  // namespace

bool EngineServer::start(int port, std::string& err, bool& bind_failed) {
    bind_failed = false;
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { err = "WSAStartup failed"; return false; }
    SOCKET ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (ls == INVALID_SOCKET) { err = "socket failed"; return false; }
    // Exclusive: no other program (or a second engine) can bind this address while we hold it (the app's SO_REUSEADDR allows that).
    BOOL yes = TRUE;
    if (setsockopt(ls, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char*)&yes, sizeof(yes)) != 0) { closesocket(ls); err = "SO_EXCLUSIVEADDRUSE failed"; return false; }
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u_short)port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);   // loopback only: no firewall prompt, nothing from the network
    if (bind(ls, (sockaddr*)&addr, sizeof(addr)) != 0) {
        const int e = WSAGetLastError(); closesocket(ls);
        bind_failed = true; err = "bind 127.0.0.1:" + std::to_string(port) + " failed (WSA " + std::to_string(e) + "): the port is taken"; return false;
    }
    if (listen(ls, 8) != 0) { closesocket(ls); err = "listen failed"; return false; }
    m_listen = uintptr_t(ls);
    m_port = port;
    m_stop.store(false);
    m_accept = std::thread(&EngineServer::acceptLoop, this);
    m_log.write("api", "listening on 127.0.0.1:%d (exclusive; token for state / motion verbs)", port);
    return true;
}

void EngineServer::stop() {
    if (m_listen == ~uintptr_t(0) && !m_accept.joinable()) return;
    m_stop.store(true);
    if (m_listen != ~uintptr_t(0)) { closesocket(SOCKET(m_listen)); m_listen = ~uintptr_t(0); }
    if (m_accept.joinable()) m_accept.join();
    std::vector<std::shared_ptr<Conn>> cs;
    { std::lock_guard<std::mutex> g(m_conn_lock); cs.swap(m_conns); }
    for (auto& c : cs) { c->push_stop.store(true); shutdown(c->s, SD_BOTH); closesocket(c->s); }
    for (auto& c : cs) { if (c->push.joinable()) c->push.join(); if (c->th.joinable()) c->th.join(); }
    WSACleanup();
    m_log.write("api", "server stopped");
}

void EngineServer::acceptLoop() {
    set_thread_name(L"engine-accept");
    while (!m_stop.load()) {
        sockaddr_in cli; int len = sizeof(cli);
        SOCKET s = accept(SOCKET(m_listen), (sockaddr*)&cli, &len);
        if (s == INVALID_SOCKET) { if (m_stop.load()) break; Sleep(10); continue; }
        std::lock_guard<std::mutex> g(m_conn_lock);
        // Reap finished connections.
        for (auto it = m_conns.begin(); it != m_conns.end();) {
            if ((*it)->done.load()) {
                (*it)->push_stop.store(true);
                if ((*it)->push.joinable()) (*it)->push.join();
                if ((*it)->th.joinable()) (*it)->th.join();
                it = m_conns.erase(it);
            } else ++it;
        }
        if (int(m_conns.size()) >= kMaxConn) { closesocket(s); m_log.write("api", "connection refused: %d open", kMaxConn); continue; }
        DWORD to = 2000; setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, (const char*)&to, sizeof(to));   // a client that stops reading is dropped
        BOOL nd = TRUE; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&nd, sizeof(nd));
        auto c = std::make_shared<Conn>();
        c->s = s; c->id = int(m_conn_total.fetch_add(1) + 1);
        m_conns.push_back(c);
        c->th = std::thread(&EngineServer::connLoop, this, c);
    }
}

bool EngineServer::sendLine(Conn& c, const std::string& line) {
    std::lock_guard<std::mutex> g(c.send_lock);
    std::string l = line; l.push_back('\n');
    size_t off = 0;
    while (off < l.size()) {
        const int n = send(c.s, l.data() + off, int(l.size() - off), 0);
        if (n <= 0) return false;
        off += size_t(n);
    }
    return true;
}

void EngineServer::connLoop(std::shared_ptr<Conn> c) {
    set_thread_name(L"engine-conn");
    m_live.fetch_add(1);
    std::string buf;
    char rx[4096];
    bool first = true, close_now = false;
    while (!m_stop.load() && !close_now) {
        const int n = recv(c->s, rx, sizeof(rx), 0);
        if (n <= 0) break;
        buf.append(rx, size_t(n));
        if (first && buf.size() >= 4 && looks_like_http(buf)) {   // before any newline: a browser's request line
            m_http_rejected.fetch_add(1); m_log.write("api", "connection %d closed: an HTTP request (no reply)", c->id); break;
        }
        if (buf.size() > (1u << 20)) { m_log.write("api", "connection %d closed: line over 1 MiB", c->id); break; }
        size_t nl;
        while ((nl = buf.find('\n')) != std::string::npos) {
            std::string line = buf.substr(0, nl);
            buf.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            if (first) {
                first = false;
                size_t k = 0; while (k < line.size() && (line[k] == ' ' || line[k] == '\t')) ++k;
                if (k >= line.size() || line[k] != '{' || looks_like_http(line)) {
                    m_http_rejected.fetch_add(1);
                    m_log.write("api", "connection %d closed: the first line is not a JSON object (an HTTP request?), no reply", c->id);
                    close_now = true; break;
                }
            }
            bool close_after = false;
            const std::string resp = dispatch(line, c, close_after);
            if (!resp.empty() && !sendLine(*c, resp)) { close_now = true; break; }
            if (close_after) { close_now = true; break; }
        }
    }
    c->push_stop.store(true);
    shutdown(c->s, SD_BOTH);
    m_live.fetch_sub(1);
    c->done.store(true);
}

void EngineServer::pushLoop(std::shared_ptr<Conn> c) {
    set_thread_name(L"engine-push");
    HANDLE t = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    if (!t) t = CreateWaitableTimerW(nullptr, TRUE, nullptr);
    const double period = 1.0 / c->hz;
    const double t0 = qpc_seconds();
    uint64_t n = 0, log_seq = m_log.newest();
    // UI2: rig = the rig_state JSON when it changed (and at least every 2 s as a keep-alive); plot = the samples since the last push.
    // Round 2: the first plot push carries the newest ~12 s (a graph opens with history, not an empty chart).
    std::string rig_last; double rig_last_t = 0; uint64_t plot_cursor = m_core.rigModel().rowsTotal(); std::vector<PlotRow> rows;
    plot_cursor = plot_cursor > 1200 ? plot_cursor - 1200 : 0; size_t plot_max = 1200;
    while (!c->push_stop.load() && !m_stop.load()) {
        ++n;
        const double due = t0 + double(n) * period;
        const double d = due - qpc_seconds();
        if (d > 0) {
            LARGE_INTEGER li; li.QuadPart = -(LONGLONG)(d * 1e7);
            if (t && SetWaitableTimer(t, &li, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(t, 2000);
            else Sleep(DWORD(d * 1000));
        } else if (d < -1.0) { n = uint64_t((qpc_seconds() - t0) / period); }   // fell far behind (a hold): no burst to catch up
        if (c->push_stop.load() || m_stop.load()) break;
        c->push_wakes.tick();
        if (c->sub_status) {
            cJSON* o = cJSON_CreateObject();
            cJSON_AddStringToObject(o, "topic", "status");
            cJSON_AddNumberToObject(o, "seq", double(n));
            cJSON_AddNumberToObject(o, "t", qpc_seconds());
            cJSON_AddItemToObject(o, "data", m_core.statusPushJson());
            if (!sendLine(*c, print_free(o))) break;
        }
        if (c->sub_rig) {
            char* tx = nullptr;
            { cJSON* st = m_core.rigStateJson(); tx = cJSON_PrintUnformatted(st); cJSON_Delete(st); }
            std::string s = tx ? tx : "{}"; if (tx) cJSON_free(tx);
            const double now = qpc_seconds();
            if (s != rig_last || now - rig_last_t >= 2.0) {
                const bool changed = s != rig_last;
                rig_last = s; rig_last_t = now;
                std::string line = "{\"topic\":\"rig\",\"seq\":" + std::to_string(n) + ",\"changed\":" + (changed ? "true" : "false") + ",\"data\":" + s + "}";
                if (!sendLine(*c, line)) break;
            }
        }
        if (c->sub_plot) {
            m_core.rigModel().since(plot_cursor, rows, plot_max); plot_max = 400;
            if (!rows.empty()) {
                // Round 3: + rig_* = what the rig does with the settings (the rig controller's cue code), % of its range.
                std::string line; line.reserve(64 + rows.size() * 110);
                line += "{\"topic\":\"plot\",\"seq\":" + std::to_string(plot_cursor) + ",\"cols\":[\"t\",\"surge\",\"sway\",\"heave\",\"roll\",\"pitch\",\"yaw\","
                        "\"rig_surge\",\"rig_sway\",\"rig_heave\",\"rig_roll\",\"rig_pitch\",\"rig_yaw\"],\"rows\":[";
                char b[320];
                for (size_t i = 0; i < rows.size(); ++i) {
                    const PlotRow& r = rows[i];
                    snprintf(b, sizeof(b), "%s[%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f]", i ? "," : "", r.t, r.v[0], r.v[1], r.v[2], r.v[3], r.v[4], r.v[5],
                             r.c[0], r.c[1], r.c[2], r.c[3], r.c[4], r.c[5]);
                    line += b;
                }
                line += "]}";
                if (!sendLine(*c, line)) break;
            }
        }
        if (c->sub_log) {
            std::vector<LogLine> v;
            m_log.since(log_seq, 200, v);
            if (!v.empty()) {
                log_seq = v.back().seq;
                cJSON* o = cJSON_CreateObject();
                cJSON_AddStringToObject(o, "topic", "log");
                cJSON_AddNumberToObject(o, "seq", double(log_seq));
                cJSON* arr = cJSON_CreateArray();
                for (const auto& l : v) {
                    cJSON* x = cJSON_CreateObject();
                    cJSON_AddNumberToObject(x, "seq", double(l.seq)); cJSON_AddNumberToObject(x, "t", l.t);
                    cJSON_AddStringToObject(x, "source", l.src.c_str()); cJSON_AddStringToObject(x, "msg", l.msg.c_str());
                    cJSON_AddItemToArray(arr, x);
                }
                cJSON_AddItemToObject(o, "lines", arr);
                if (!sendLine(*c, print_free(o))) break;
            }
        }
    }
    if (t) CloseHandle(t);
}

std::string EngineServer::dispatch(const std::string& line, std::shared_ptr<Conn>& c, bool& close_after) {
    cJSON* root = cJSON_Parse(line.c_str());
    if (!root || !cJSON_IsObject(root)) { if (root) cJSON_Delete(root); return reply_err(0, "BAD_JSON", "invalid JSON"); }
    struct Del { cJSON* r; ~Del() { cJSON_Delete(r); } } del{root};
    const cJSON* idv = cJSON_GetObjectItem(root, "id");
    const int id = cJSON_IsNumber(idv) ? idv->valueint : 0;
    const cJSON* cv = cJSON_GetObjectItem(root, "cmd");
    if (!cJSON_IsString(cv)) return reply_err(id, "BAD_ARGS", "cmd missing");
    const std::string cmd = cv->valuestring;
    cJSON* a = cJSON_GetObjectItem(root, "args");
    if (a && !cJSON_IsObject(a)) return reply_err(id, "BAD_ARGS", "args must be an object");
    VerbClass cls = classify(cmd.c_str());
    // motion {on:false} is a stop (always allowed); motion {on:true} opens the gate (token).
    if (cmd == "motion") { const cJSON* on = a ? cJSON_GetObjectItem(a, "on") : nullptr; if (on && cJSON_IsFalse(on)) cls = VerbClass::Stop; }
    switch (cls) {
        case VerbClass::Unknown: return reply_err(id, "UNKNOWN_VERB", "unknown command: " + cmd);
        case VerbClass::UiOnly: return reply_err(id, "UI_ONLY", cmd + " needs the full UI (stewart-platform); the engine draws nothing");
        case VerbClass::Later: return reply_err(id, "NOT_IN_ENGINE", cmd + " is not carried by the engine yet (docs/ENGINE_ARCHITECTURE.md, milestones)");
        case VerbClass::Test: if (!m_core.options().test_seams) return reply_err(id, "UNKNOWN_VERB", "unknown command: " + cmd); break;
        default: break;
    }
    if (cls == VerbClass::State || cls == VerbClass::Motion || cls == VerbClass::Test) {
        const cJSON* tk = cJSON_GetObjectItem(root, "token");
        if (!cJSON_IsString(tk) || !tk->valuestring[0]) {
            m_token_refused.fetch_add(1);
            m_log.write("api", "refused %s: no token (class %s)", cmd.c_str(), verb_class_name(cls));
            return reply_err(id, "TOKEN_REQUIRED", cmd + " changes state or moves: the per-user token is required (the token file in the engine's data folder)");
        }
        if (!token_equal(tk->valuestring, m_token)) {
            m_token_refused.fetch_add(1);
            m_log.write("api", "refused %s: wrong token", cmd.c_str());
            return reply_err(id, "TOKEN_BAD", "wrong token");
        }
    }
    if (cls == VerbClass::Stop) {
        const bool e = (cmd == "estop" || cmd == "r14_estop" || cmd == "home_stop");   // APP48: a homing stops at once (COM:STOP)
        const std::string r = m_core.stopAll(e ? StopKind::EStop : StopKind::Stop, ("api:" + cmd).c_str());
        return reply_ok(id, r);
    }
    if (cls == VerbClass::Read) {
        if (cmd == "subscribe") {
            if (c->push.joinable()) return reply_err(id, "REFUSED", "already subscribed on this connection (unsubscribe first)");
            const cJSON* tp = a ? cJSON_GetObjectItem(a, "topics") : nullptr;
            const cJSON* hz = a ? cJSON_GetObjectItem(a, "hz") : nullptr;
            bool st = false, lg = false, rg = false, pl = false, bad = false;
            if (cJSON_IsArray(tp)) { const cJSON* it; cJSON_ArrayForEach(it, tp) { if (!cJSON_IsString(it)) bad = true; else if (!strcmp(it->valuestring, "status")) st = true; else if (!strcmp(it->valuestring, "log")) lg = true;
                                                                                    else if (!strcmp(it->valuestring, "rig")) rg = true; else if (!strcmp(it->valuestring, "plot")) pl = true; else bad = true; } }
            else bad = true;
            const double h = cJSON_IsNumber(hz) ? hz->valuedouble : 10.0;
            if (bad || (!st && !lg && !rg && !pl)) return reply_err(id, "BAD_ARGS", "subscribe {topics: [\"status\", \"log\", \"rig\", \"plot\"], hz: 1..100}");
            if (!(h >= 1.0 && h <= 100.0)) return reply_err(id, "BAD_ARGS", "hz: 1..100");
            c->sub_status = st; c->sub_log = lg; c->sub_rig = rg; c->sub_plot = pl; c->hz = h; c->push_stop.store(false);
            cJSON* o = cJSON_CreateObject();
            cJSON* t = cJSON_CreateArray(); if (st) cJSON_AddItemToArray(t, cJSON_CreateString("status")); if (lg) cJSON_AddItemToArray(t, cJSON_CreateString("log"));
            if (rg) cJSON_AddItemToArray(t, cJSON_CreateString("rig")); if (pl) cJSON_AddItemToArray(t, cJSON_CreateString("plot"));
            cJSON_AddItemToObject(o, "topics", t); cJSON_AddNumberToObject(o, "hz", h);
            const std::string r = reply_ok(id, print_free(o));
            // The reply goes out before the first push line.
            if (!sendLine(*c, r)) { close_after = true; return std::string(); }
            c->push = std::thread(&EngineServer::pushLoop, this, c);
            m_log.write("api", "connection %d subscribed: %s%s at %.0f Hz", c->id, st ? "status " : "", lg ? "log" : "", h);
            return std::string();
        }
        if (cmd == "unsubscribe") {
            c->push_stop.store(true);
            if (c->push.joinable()) c->push.join();
            return reply_ok(id, "{\"subscribed\":false}");
        }
        Reply r = m_core.read(cmd, a);
        if (cmd == "engine_state" && r.ok) {   // the server's own counters
            cJSON* o = cJSON_Parse(r.result.c_str());
            if (o) {
                cJSON* s = cJSON_CreateObject();
                cJSON_AddNumberToObject(s, "connections", m_live.load());
                cJSON_AddNumberToObject(s, "http_rejected", double(m_http_rejected.load()));
                cJSON_AddNumberToObject(s, "token_refused", double(m_token_refused.load()));
                cJSON_AddNumberToObject(s, "connections_total", double(m_conn_total.load()));
                cJSON_AddItemToObject(o, "api", s);
                r.result = print_free(o);
            }
        }
        return r.ok ? reply_ok(id, r.result) : reply_err(id, r.code.c_str(), r.error);
    }
    // State / motion / test: the core thread. r14_close can take up to 20 s (a walk home), a session arm up to ~10 s.
    const int timeout = (cmd == "r14_close" || cmd == "session_arm" || cmd == "debug_sleep") ? 65000 : 10000;
    char* args_text = a ? cJSON_PrintUnformatted(a) : nullptr;
    const std::string args_s = args_text ? args_text : "";
    if (args_text) cJSON_free(args_text);
    Reply r = m_core.execute(cmd, args_s, timeout);
    return r.ok ? reply_ok(id, r.result) : reply_err(id, r.code.c_str(), r.error);
}

}  // namespace eng
