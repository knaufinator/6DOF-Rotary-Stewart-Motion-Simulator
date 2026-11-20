#pragma once
/*
 * Control Server — localhost TCP command API for programmatic / MCP driving.
 *
 * Protocol: newline-delimited JSON over TCP (127.0.0.1:<port>, default 8770).
 *   request : {"id":<int>,"cmd":"<name>","args":{...}}\n
 *   response: {"id":<int>,"ok":true,"result":{...}}\n
 *          or {"id":<int>,"ok":false,"error":"<msg>"}\n
 *
 * A background accept/reader thread parses requests and enqueues them; drain()
 * — called once per frame on the render thread — executes every queued command
 * against g_app and completes the caller's response. All g_app access therefore
 * stays single-threaded (same thread as update()), so no extra locking is needed
 * beyond the request queue itself.
 */
#include <atomic>

class ControlServer {
public:
    bool start(int port);   // spin up listener thread; false if bind fails
    void stop();            // stop threads, close sockets, unblock waiters
    void drain();           // execute queued commands (render thread only)
    bool running() const { return m_running.load(); }
    int  port()    const { return m_port; }
private:
    std::atomic<bool> m_running{false};
    int m_port = 0;
};

extern ControlServer g_ctrl;

// Implemented in main.cpp (needs the GL loader + GLFW window handle).
// Reads the just-rendered back buffer into a PNG. Must be called on the
// render thread with the GL context current (drain() satisfies this).
bool CaptureWindowPNG(const char* path, int* out_w, int* out_h);

// ── Test Sequences commands (testseq_*), implemented in test_sequence_api.cpp ──
// That file has no app.h and no ImGui: what it needs from the app comes through
// ApiHost, which control_server.cpp fills in ControlServer::start().
#include <functional>
#include <string>

struct cJSON;

namespace tseq {

class Driver;
struct Machine;

struct ApiHost {
    // Geometry and 100 % ranges of an entity (entity_id < 0: the first entity). False
    // with `why` when that entity does not exist. Called on the render thread only.
    std::function<bool(int entity_id, Machine& out, std::string& name, std::string& why)> machine;
    // True when an entity's HIL link has this port open (render thread only).
    std::function<bool(const std::string& port)> port_in_use;
    // One line for the app log (any thread).
    std::function<void(const std::string& text)> log;
};
void apiSetHost(const ApiHost& host);

// The link driver the commands act on. The app may hand in its own instance (the panel
// and the control server must share one link); until it does, the API owns one.
Driver& apiDriver();
void    apiSetDriver(Driver* driver);   // null: back to the API's own instance

int         apiCommandCount();
const char* apiCommandName(int index);
bool        apiIsCommand(const char* cmd);
// Answered on the connection thread, never waiting for the render loop:
// testseq_stop, testseq_estop, testseq_end, testseq_status.
bool        apiIsDirect(const char* cmd);
// Runs one command. Returns the result object (caller owns it), or null with `error`.
// Direct commands may be called from any thread; every other command from the render
// thread only.
cJSON*      apiHandle(const char* cmd, cJSON* args, std::string& error);
// Cancels a running pre-check and closes the API's own link (COM:STOP first when an
// operation runs). A driver handed in with apiSetDriver is left to its owner.
void        apiShutdown();

}  // namespace tseq
