#include "r14_link.h"
#include "tune_chain.h"   // APP36: the board's chain online for the simulated build-36 board (SIMULATION)
#include "R14PoseStage.h" // APP41: r14::Ease (the engagement cross-fade) for the simulated homing=41 board's hold / ramp-in

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <map>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

using r14wire::field_num;
using r14wire::starts;

// ── Clock ───────────────────────────────────────────────────────────
double R14Link::qpcSeconds() {
#ifdef _WIN32
    static LARGE_INTEGER f = [] { LARGE_INTEGER x; QueryPerformanceFrequency(&x); return x; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    return double(c.QuadPart) / double(f.QuadPart);
#else
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

// ── APP39: the homing heartbeat's hold on the CPU ───────────────────
// Root cause of the 290 ms KEEP gaps (2026-11-29, r14_homing_unit at BelowNormal; the rig while the laptop was busy): Windows power
// throttling (EcoQoS) of a process that is not in the foreground delays its timer wakes, even those of a TIME_CRITICAL thread on a
// high-resolution waitable timer: the keep thread AND the link thread woke at the same instant ~290 ms late (a probe with the same
// 2 ms timer polling at BelowNormal: 304 ms worst in 60 s; with throttling off: 102 ms). The heartbeat thread opts itself out for
// good (its thread state); while a homing heartbeat is on, the whole process opts out and runs ABOVE_NORMAL (restored after).
#ifdef _WIN32
namespace {
#ifndef PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
#define PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION 0x4
#endif
void thread_no_throttling() {
    THREAD_POWER_THROTTLING_STATE s; memset(&s, 0, sizeof(s));
    s.Version = THREAD_POWER_THROTTLING_CURRENT_VERSION; s.ControlMask = THREAD_POWER_THROTTLING_EXECUTION_SPEED; s.StateMask = 0;
    SetThreadInformation(GetCurrentThread(), ThreadPowerThrottling, &s, sizeof(s));
}
void process_throttling(bool off) {   // off: never throttled; else: the system decides again (the default)
    PROCESS_POWER_THROTTLING_STATE s; memset(&s, 0, sizeof(s));
    s.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
    s.ControlMask = off ? (PROCESS_POWER_THROTTLING_EXECUTION_SPEED | PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION) : 0; s.StateMask = 0;
    SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &s, sizeof(s));
}
// While a homing heartbeat is on (keep thread only): throttling off, the priority class raised to ABOVE_NORMAL if it is lower.
struct HomingBoost {
    bool on = false; DWORD prev = 0, set = 0;
    void begin() {
        if (on) return;
        on = true; process_throttling(true);
        prev = GetPriorityClass(GetCurrentProcess()); set = 0;
        if (prev == IDLE_PRIORITY_CLASS || prev == BELOW_NORMAL_PRIORITY_CLASS || prev == NORMAL_PRIORITY_CLASS)
            if (SetPriorityClass(GetCurrentProcess(), ABOVE_NORMAL_PRIORITY_CLASS)) set = ABOVE_NORMAL_PRIORITY_CLASS;
    }
    void end() {
        if (!on) return;
        on = false; process_throttling(false);
        if (set && GetPriorityClass(GetCurrentProcess()) == set) SetPriorityClass(GetCurrentProcess(), prev);   // unless someone else changed it
        set = 0;
    }
    ~HomingBoost() { end(); }
};
}  // namespace
#endif

// Build 45: the LIVE bounds as sent: max_s 0 (no limit) to a run_cap=0 board, the configured max_s to an older one.
static r14wire::LiveBounds wire_bounds(r14wire::LiveBounds b, bool no_run_cap) { if (no_run_cap) b.max_s = 0; return b; }

// ── Win32 serial port: one explicit name, no enumeration ────────────
#ifdef _WIN32
namespace {
// The port as before stage 1 (STEWART_R14_LEGACY_PORT=1): synchronous handle, the link polls it every 1 ms under its lock.
class ComPort : public R14Port {
public:
    explicit ComPort(HANDLE h) : m_h(h) {}
    ~ComPort() override { close(); }
    bool write(const uint8_t* p, size_t n) override {
        if (m_h == INVALID_HANDLE_VALUE) return false;
        DWORD done = 0;
        return WriteFile(m_h, p, DWORD(n), &done, nullptr) && done == n;
    }
    int read(uint8_t* p, size_t n) override {
        if (m_h == INVALID_HANDLE_VALUE) return -1;
        DWORD got = 0;
        if (!ReadFile(m_h, p, DWORD(n), &got, nullptr)) return -1;
        return int(got);
    }
    void close() override { if (m_h != INVALID_HANDLE_VALUE) { CloseHandle(m_h); m_h = INVALID_HANDLE_VALUE; } }
private:
    HANDLE m_h;
};

// APP_PERFORMANCE_PLAN stage 1: the overlapped port.
//   read: one overlapped ReadFile is kept pending (COMMTIMEOUTS MAXDWORD / MAXDWORD / kReadWaitMs: it completes as soon as a
//   byte is there, else after kReadWaitMs with none). Its event is rxEvent(): the link thread sleeps on it and wakes when bytes
//   arrive. read() takes a completed read's bytes (never waits) and starts the next one. Link thread only.
//   write: under m_wlock the frame is handed to the driver (WriteFile, overlapped: returns at once); the driver sends the
//   requests whole and in the order they were started (one IRP per frame: no two frames' bytes interleave). The wait for the
//   completion (bounded by the 50 ms write timeout, as before) is outside m_wlock, so the heartbeat thread's KEEP is handed to
//   the driver within microseconds even while a link frame waits; it then goes out right after that frame, as before.
class OverlappedComPort : public R14Port {
public:
    static constexpr DWORD kReadWaitMs = 1000;
    explicit OverlappedComPort(HANDLE h) : m_h(h) {
        m_rev = CreateEventW(nullptr, TRUE, TRUE, nullptr);   // set: the first read() starts the first ReadFile
        memset(&m_rov, 0, sizeof(m_rov)); m_rov.hEvent = m_rev;
    }
    ~OverlappedComPort() override { close(); if (m_rev) CloseHandle(m_rev); }
    bool concurrent() const override { return true; }
    void* rxEvent() override { return m_rev; }
    double pollHintS() const override { return 0; }
    bool write(const uint8_t* p, size_t n) override {
        static thread_local struct Ev { HANDLE h = CreateEventW(nullptr, TRUE, FALSE, nullptr); ~Ev() { if (h) CloseHandle(h); } } ev;
        if (!ev.h) return false;
        OVERLAPPED ov; memset(&ov, 0, sizeof(ov)); ov.hEvent = ev.h;
        HANDLE h = INVALID_HANDLE_VALUE;
        {
            std::lock_guard<std::mutex> g(m_wlock);   // the hand-over only: frames start whole and in order
            h = m_h;
            if (h == INVALID_HANDLE_VALUE) return false;
            if (!WriteFile(h, p, DWORD(n), nullptr, &ov) && GetLastError() != ERROR_IO_PENDING) return false;
        }
        DWORD done = 0;
        return GetOverlappedResult(h, &ov, &done, TRUE) && done == n;
    }
    int read(uint8_t* p, size_t n) override {
        if (m_h == INVALID_HANDLE_VALUE || !m_rev) return -1;
        if (m_have) return take(p, n);
        if (!m_pending) {
            ResetEvent(m_rev);
            if (!ReadFile(m_h, m_rbuf, DWORD(sizeof(m_rbuf)), nullptr, &m_rov) && GetLastError() != ERROR_IO_PENDING) return -1;
            m_pending = true;
        }
        DWORD got = 0;
        if (!GetOverlappedResult(m_h, &m_rov, &got, FALSE)) {
            const DWORD e = GetLastError();
            if (e == ERROR_IO_INCOMPLETE) return 0;   // nothing yet: the event wakes the link when bytes come
            m_pending = false;
            if (e == ERROR_TIMEOUT || e == ERROR_OPERATION_ABORTED) { SetEvent(m_rev); return 0; }   // start the next read at once
            return -1;
        }
        m_pending = false;
        if (!got) { SetEvent(m_rev); return 0; }      // kReadWaitMs without a byte: the next read() (woken now) starts a new one
        m_have = got; m_off = 0;
        return take(p, n);
    }
    void close() override {
        if (m_h == INVALID_HANDLE_VALUE) return;
        if (m_pending) { CancelIoEx(m_h, &m_rov); DWORD got = 0; GetOverlappedResult(m_h, &m_rov, &got, TRUE); m_pending = false; }
        std::lock_guard<std::mutex> g(m_wlock);
        CloseHandle(m_h); m_h = INVALID_HANDLE_VALUE;
    }
private:
    int take(uint8_t* p, size_t n) {
        const size_t k = std::min<size_t>(n, m_have - m_off);
        memcpy(p, m_rbuf + m_off, k); m_off += k;
        if (m_off >= m_have) { m_have = 0; m_off = 0; }   // the next read() starts the next ReadFile (the link reads until 0)
        return int(k);
    }
    HANDLE m_h;
    HANDLE m_rev = nullptr;
    OVERLAPPED m_rov;
    uint8_t m_rbuf[4096];
    bool m_pending = false;
    size_t m_have = 0, m_off = 0;
    std::mutex m_wlock;
};
}  // namespace

bool r14_legacy_port() { const char* v = getenv("STEWART_R14_LEGACY_PORT"); return v && !strcmp(v, "1"); }

R14Port* r14_open_com(const std::string& name, std::string& err) {
    if (name.size() < 4 || name.compare(0, 3, "COM") || name.find_first_not_of("0123456789", 3) != std::string::npos) {
        err = "not a COM port name"; return nullptr;
    }
    const std::string path = "\\\\.\\" + name;
    const bool legacy = r14_legacy_port();
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, legacy ? 0 : FILE_FLAG_OVERLAPPED, nullptr);
    if (h == INVALID_HANDLE_VALUE) { err = "cannot open " + name + " (error " + std::to_string(GetLastError()) + ")"; return nullptr; }
    DCB dcb; memset(&dcb, 0, sizeof(dcb)); dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) { CloseHandle(h); err = "GetCommState failed"; return nullptr; }
    dcb.BaudRate = 115200; dcb.ByteSize = 8; dcb.Parity = NOPARITY; dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE; dcb.fOutxCtsFlow = FALSE; dcb.fOutxDsrFlow = FALSE; dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE; dcb.fInX = FALSE; dcb.fNull = FALSE; dcb.fAbortOnError = FALSE;
    // As pyserial opens the bench board (r14_stream_m0.py) and the app's own port does: DTR on, RTS off.
    dcb.fDtrControl = DTR_CONTROL_ENABLE; dcb.fRtsControl = RTS_CONTROL_DISABLE;
    if (!SetCommState(h, &dcb)) { CloseHandle(h); err = "SetCommState failed"; return nullptr; }
    COMMTIMEOUTS to; memset(&to, 0, sizeof(to));
    to.ReadIntervalTimeout = MAXDWORD; to.ReadTotalTimeoutMultiplier = 0; to.ReadTotalTimeoutConstant = 0;   // return at once
    if (!legacy) { to.ReadTotalTimeoutMultiplier = MAXDWORD; to.ReadTotalTimeoutConstant = OverlappedComPort::kReadWaitMs; }   // stage 1: on the first byte
    to.WriteTotalTimeoutConstant = 50;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    if (legacy) return new ComPort(h);
    return new OverlappedComPort(h);
}
#else
R14Port* r14_open_com(const std::string&, std::string& err) { err = "serial ports: Windows only"; return nullptr; }
bool r14_legacy_port() { return true; }
#endif

// ── APP48: the board by its USB identity (read-only enumeration; nothing opened but the one port that matches) ──
bool r14_usb_spec(const std::string& port, std::string& vid, std::string& pid, std::string& serial) {
    if (port.compare(0, 4, "usb:")) return false;
    const size_t a = port.find(':', 4); if (a == std::string::npos) return false;
    const size_t b = port.find(':', a + 1); if (b == std::string::npos) return false;
    vid = port.substr(4, a - 4); pid = port.substr(a + 1, b - a - 1); serial = port.substr(b + 1);
    auto hex4 = [](const std::string& s) { return s.size() == 4 && s.find_first_not_of("0123456789abcdefABCDEF") == std::string::npos; };
    return hex4(vid) && hex4(pid) && !serial.empty() && serial.size() <= 64;
}
#ifdef _WIN32
#include <setupapi.h>
#include <cfgmgr32.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "setupapi.lib")
#pragma comment(lib, "cfgmgr32.lib")
#pragma comment(lib, "ws2_32.lib")
namespace {
std::string up(std::string s) { for (auto& c : s) c = char(toupper((unsigned char)c)); return s; }
std::string narrow_w(const wchar_t* w) {
    if (!w) return std::string();
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s(n > 0 ? size_t(n - 1) : 0, '\0');
    if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, &s[0], n, nullptr, nullptr);
    return s;
}
// "USB\VID_303A&PID_1001\AA:BB:CC:DD:EE:FF" -> vid, pid, serial (false: not a USB device id with a serial).
bool usb_ids(const std::string& id, std::string& vid, std::string& pid, std::string& serial) {
    const std::string u = up(id);
    if (u.compare(0, 4, "USB\\")) return false;
    const size_t v = u.find("VID_"), p = u.find("PID_"), s = u.find('\\', 4);
    if (v == std::string::npos || p == std::string::npos || s == std::string::npos) return false;
    vid = u.substr(v + 4, 4); pid = u.substr(p + 4, 4); serial = id.substr(s + 1);
    return !serial.empty();
}
// A TCP client socket to a serial relay (TEST ONLY): every byte is the board's.
class TcpPort : public R14Port {
public:
    explicit TcpPort(SOCKET s) : m_s(s) { m_ev = WSACreateEvent(); if (m_ev != WSA_INVALID_EVENT) WSAEventSelect(m_s, m_ev, FD_READ | FD_CLOSE); }
    ~TcpPort() override { close(); if (m_ev != WSA_INVALID_EVENT) WSACloseEvent(m_ev); }
    bool write(const uint8_t* p, size_t n) override {
        if (m_s == INVALID_SOCKET) return false;
        size_t off = 0; int spins = 0;
        while (off < n) {
            const int k = send(m_s, (const char*)p + off, int(n - off), 0);
            if (k > 0) { off += size_t(k); continue; }
            if (k < 0 && WSAGetLastError() == WSAEWOULDBLOCK && ++spins < 200) { Sleep(1); continue; }
            return false;
        }
        return true;
    }
    int read(uint8_t* p, size_t n) override {
        if (m_s == INVALID_SOCKET) return -1;
        if (m_ev != WSA_INVALID_EVENT) { WSANETWORKEVENTS ne; WSAEnumNetworkEvents(m_s, m_ev, &ne); if (ne.lNetworkEvents & FD_CLOSE) m_closed = true; }
        const int k = recv(m_s, (char*)p, int(n), 0);
        if (k > 0) return k;
        if (k == 0) return -1;                                   // the relay closed the connection
        if (WSAGetLastError() == WSAEWOULDBLOCK) return m_closed ? -1 : 0;
        return -1;
    }
    void close() override { if (m_s != INVALID_SOCKET) { closesocket(m_s); m_s = INVALID_SOCKET; } }
    void* rxEvent() override { return m_ev == WSA_INVALID_EVENT ? nullptr : (void*)m_ev; }
    double pollHintS() const override { return 0.05; }   // the event wakes the link; a slow look as well (a missed close)
private:
    SOCKET m_s; WSAEVENT m_ev = WSA_INVALID_EVENT; bool m_closed = false;
};
}  // namespace

std::vector<R14UsbPort> r14_usb_list() {
    std::vector<R14UsbPort> out;
    static const GUID kPorts = {0x4D36E978, 0xE325, 0x11CE, {0xBF, 0xC1, 0x08, 0x00, 0x2B, 0xE1, 0x03, 0x18}};   // the "Ports (COM & LPT)" class
    HDEVINFO set = SetupDiGetClassDevsW(&kPorts, nullptr, nullptr, DIGCF_PRESENT);
    if (set == INVALID_HANDLE_VALUE) return out;
    SP_DEVINFO_DATA d; d.cbSize = sizeof(d);
    for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &d); ++i) {
        wchar_t id[512] = {};
        if (CM_Get_Device_IDW(d.DevInst, id, 511, 0) != CR_SUCCESS) continue;
        R14UsbPort u; u.instance = narrow_w(id);
        std::string vid, pid, serial;
        if (!usb_ids(u.instance, vid, pid, serial)) continue;
        // A composite device's function (USB\VID_x&PID_y&MI_00\...) carries no serial: the parent device has it.
        if (up(u.instance).find("&MI_") != std::string::npos) {
            DEVINST parent = 0; wchar_t pidw[512] = {};
            if (CM_Get_Parent(&parent, d.DevInst, 0) != CR_SUCCESS || CM_Get_Device_IDW(parent, pidw, 511, 0) != CR_SUCCESS) continue;
            if (!usb_ids(narrow_w(pidw), vid, pid, serial)) continue;
        }
        u.vid = vid; u.pid = pid; u.serial = serial;
        HKEY k = SetupDiOpenDevRegKey(set, &d, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);   // read-only: PortName
        if (k != INVALID_HANDLE_VALUE) {
            wchar_t name[64] = {}; DWORD sz = sizeof(name) - sizeof(wchar_t), type = 0;
            if (RegQueryValueExW(k, L"PortName", nullptr, &type, (LPBYTE)name, &sz) == ERROR_SUCCESS && type == REG_SZ) u.com = narrow_w(name);
            RegCloseKey(k);
        }
        if (!u.com.empty()) out.push_back(u);
    }
    SetupDiDestroyDeviceInfoList(set);
    return out;
}

R14Port* r14_open_tcp(const std::string& host, int port, const std::string& expect_serial, std::string* identity, std::string& err) {
    static bool wsa = [] { WSADATA w; return WSAStartup(MAKEWORD(2, 2), &w) == 0; }();
    if (!wsa) { err = "winsock not available"; return nullptr; }
    if (port < 1 || port > 65535) { err = "tcp port 1..65535"; return nullptr; }
    addrinfo hints; memset(&hints, 0, sizeof(hints)); hints.ai_family = AF_INET; hints.ai_socktype = SOCK_STREAM; hints.ai_protocol = IPPROTO_TCP;
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &res) != 0 || !res) { err = "tcp: cannot resolve " + host; return nullptr; }
    SOCKET s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s == INVALID_SOCKET) { freeaddrinfo(res); err = "tcp: no socket"; return nullptr; }
    u_long nb = 1; ioctlsocket(s, FIONBIO, &nb);
    connect(s, res->ai_addr, int(res->ai_addrlen));
    freeaddrinfo(res);
    fd_set w; FD_ZERO(&w); FD_SET(s, &w); fd_set e; FD_ZERO(&e); FD_SET(s, &e);
    timeval tv; tv.tv_sec = 3; tv.tv_usec = 0;
    if (select(0, nullptr, &w, &e, &tv) != 1 || FD_ISSET(s, &e)) { closesocket(s); err = "tcp: cannot connect to " + host + ":" + std::to_string(port); return nullptr; }
    BOOL nd = TRUE; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&nd, sizeof(nd));
    // The relay's identity line (plain text, before any board byte): read byte by byte up to '\n' within 3 s.
    std::string line; const double t0 = GetTickCount64() / 1000.0;
    while (line.size() < 200 && GetTickCount64() / 1000.0 - t0 < 3.0) {
        char ch = 0; const int k = recv(s, &ch, 1, 0);
        if (k == 1) { if (ch == '\n') break; line.push_back(ch); continue; }
        if (k == 0 || WSAGetLastError() != WSAEWOULDBLOCK) break;
        Sleep(5);
    }
    auto fv = [&](const char* key) { const std::string k = std::string(key) + "="; const size_t p = line.find(k); if (p == std::string::npos) return std::string();
                                     const size_t e = line.find(' ', p); return line.substr(p + k.size(), e == std::string::npos ? std::string::npos : e - p - k.size()); };
    if (line.compare(0, 9, "R14RELAY ")) { closesocket(s); err = "tcp: the relay sent no identity line"; return nullptr; }
    const std::string ser = fv("serial");
    if (expect_serial.empty() || _stricmp(ser.c_str(), expect_serial.c_str()) != 0) { closesocket(s); err = "BOARD_NOT_APPROVED: the relay's board is " + ser + ", not the approved " + expect_serial; return nullptr; }
    if (identity) *identity = "relay usb " + fv("vid") + ":" + fv("pid") + ":" + ser;
    return new TcpPort(s);
}
#else
std::vector<R14UsbPort> r14_usb_list() { return {}; }
R14Port* r14_open_tcp(const std::string&, int, const std::string&, std::string*, std::string& err) { err = "tcp: Windows only"; return nullptr; }
#endif

// ── Simulated board (no port): answers so a capture run goes through every state. SIMULATION ──
namespace {
// APP35: the simulated board's NVS (namespace "stewart" keys cueax0..5, cueax_ok), kept for the process as the board keeps
// its flash over a reboot: a new SimBoard (a "boot") loads it with the firmware's own r14::cueax::load.
std::mutex g_sim_nvs_lock;
std::map<std::string, int32_t>& sim_nvs() { static std::map<std::string, int32_t> m; return m; }
bool sim_nvs_get(const char* k, int32_t* v) { auto& m = sim_nvs(); auto it = m.find(k); if (it == m.end()) return false; *v = it->second; return true; }
int g_sim_nvs_fail_at = -1;   // unit tests: the store write number that fails (a save cut short); -1 none
int g_sim_nvs_writes = 0;
int g_sim_cueax_ignore = -1;   // unit tests: an axis whose COM:CUEAX set line the simulated board accepts but does not apply (a lying board)
std::string g_sim_cuelive_force;   // APP36 unit tests: every COM:CUELIVE refused with this WHY (empty: the board's own rules)
// APP37 (SIMULATION): the arms and Hall sensors of the simulated build-37 board (r14_sim_hall_set and friends), process-wide.
std::mutex g_sim_hall_lock;
R14SimHall g_sim_hall[6];
std::atomic<bool> g_sim_field{true}, g_sim_keep_ignore{false};
std::atomic<int> g_sim_alarm{0};
std::atomic<bool> g_sim_estop{false};   // APP39
std::atomic<bool> g_sim_mute{false};    // APP40 unit tests: r14_sim_mute (the board says nothing: a lost link)
std::atomic<bool> g_sim_refuse_live{false};   // tests: r14_sim_refuse_live: the next COM:STREAM LIVE is refused (STREAM:REFUSED, kind 23/24)
std::atomic<int> g_sim_run_end{0};      // tests: r14_sim_run_end: the next LIVE6 run (or the one in hand) ends by the board: 1 CUE_CLIP, 2 LIVE_DIVERGENCE
std::mutex g_sim_move_lock;              // APP42 unit tests: r14_sim_move (an arm moved between runs, the reference kept)
std::vector<std::pair<int, double>> g_sim_moves;
// APP42b unit tests (SIMULATION of build 42b): the drop=1 caps (default on), the plant (0 unloaded: arms stay; 1 loaded: an arm falls
// to the bottom (0 deg) whenever the torque is off; 2 the drive ignores the release: readback off, no fall; 3 the release fails: the
// readback stays on), and the largest DRIVEN downward travel of any seek (counts from the seek start, per axis).
std::atomic<bool> g_sim_drop_caps{true};
std::atomic<int> g_sim_plant{0};
std::atomic<long> g_sim_last_max_s{-1};                 // build 45: max_s of the newest COM:STREAM LIVE a simulated board took
std::atomic<unsigned long long> g_sim_max_s_refusals{0};   // build 45: STREAM:REFUSED reason=MAX_S of the simulated boards
std::mutex g_sim_down_lock;
long long g_sim_down_max[6] = {};
std::mutex g_pose_lock;                  // APP41 unit tests: r14_sim_pose_trace (the homing=41 board's pose stage, 1 ms rows)
std::vector<R14SimPoseRow> g_pose_rows;
R14SimPoseStats g_pose_stats;
// APP41: the simulated homing=41 board's pose stage state (outside SimBoard: a nested class with member initializers cannot be
// default-constructed inside its enclosing class's definition).
enum { ENG_PARKED = 0, ENG_RAMP_IN = 1, ENG_RUN = 2, ENG_RAMP_OUT = 3, ENG_HOLD = 5 };
struct SimPose41 {
    bool on = false; int mask = 1, eng = ENG_PARKED, run = 0; bool first = true, frozen = false;
    r14::Ease g, b; double B[6] = {}, P[6] = {}, Pf[6] = {}, c[6] = {};
    double t_step = 0, prev_rx = -1e9; uint32_t gaps = 0, rejoins = 0; int in_ms = 3000, gap_ms = 100;
    // Build 46 (SIMULATION of t46 R14PoseStage.h home_after_ms): the walk home on silence (RAMP_OUT over out_ms) and the wait there.
    int out_ms = 3000; bool walking = false, waiting = false; uint32_t walks = 0, walks_home = 0, back_walk = 0, back_home = 0;
};
std::atomic<int> g_sim_home_walk_ms{300};   // build 46: how long the simulated LIVE6 walk home takes (unit tests: a slow walk)
std::atomic<int> g_link_stall_ms{0};    // APP39 unit tests: r14_test_link_stall_ms
std::atomic<int> g_keep_stall_ms{0};    // APP39 unit tests: r14_test_keep_stall_ms (one-shot)
std::atomic<bool> g_sim_poll_hint{true};   // stage 1: r14_test_sim_poll_hint
// Build 43 (SIMULATION of t43 R14Commission.cpp): the cued-frame log of the simulated profile boards and the lying-board field.
std::mutex g_sim_cued_lock;
std::vector<R14SimCued> g_sim_cued;
std::atomic<int> g_sim_prof_corrupt{-1};
// The engine's motion test (r14_sim_chain_probe): the newest frame's chain read-out of the simulated board.
std::mutex g_sim_probe_lock;
R14SimProbe g_sim_probe; bool g_sim_probe_on = false;
bool sim_nvs_set(const char* k, int32_t v) { if (g_sim_nvs_fail_at >= 0 && g_sim_nvs_writes++ == g_sim_nvs_fail_at) return false; sim_nvs()[k] = v; return true; }
// APP48: the simulated board's stored build 46 / 47 settings (its NVS keys ah_flags / ah_* / home_aft / es_*), process-wide.
struct SimAh { bool on_power = false, at_boot = false, params = false, far_ = true; std::string load = "unset"; long speed = 6000, appr = 500, travel = 110000, reps = 1, tmo = 120; bool stored = false, dry = false, sim = false; int sim_mask = 0x3f; };
struct SimStore { SimAh ah; long home_after = 3000; bool home_after_stored = false; std::string es_mode = "rehome"; long es_unc = 0, es_np = 20; bool es_stored = false; };
SimStore g_sim_store;
std::atomic<bool> g_sim_port_fail{false};   // APP48 (tests): the port fails (read -1, write false): a USB unplug
class SimBoard : public R14Port {
public:
    SimBoard(bool dry, uint32_t token, int build, bool six, bool live6, const std::string& homing) : m_dry(dry), m_six(six), m_live6(live6), m_token(token), m_build(build), m_homing_tag(homing) {
        // APP35, build 35 boot (READ-FROM-CODE t35 r14_commission_init): the store is read once; nothing or a cut-short store = unset.
        if (cx_build()) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_cx_stored = r14::cueax::load(sim_nvs_get, m_cx); m_cx_saved = m_cx; }
        // APP36, build 36 boot (READ-FROM-CODE t36 d58013f r14_commission_init): the envelope store read once; a cut-short or
        // missing store is no envelope (every live change refused).
        if (m_build == 36 || m_build == 37) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_env_stored = r14::cuelive::env_load(sim_nvs_get, m_env); m_env_saved = m_env; }
        // APP37, build 37 boot: the home calibration read once from the store (r14home::load); each arm where the sim puts it.
        if (hm_build()) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_hcal_stored = r14home::load(sim_nvs_get, m_hcal); m_hcal_saved = m_hcal; }
        // APP42, build 42 boot: the hints of the last rest save (NVS, or STALE when the store says the axes moved after it); torque off.
        if (h42()) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_hk.boot(sim_nvs_get); m_tq_since = R14Link::qpcSeconds(); }
        { std::lock_guard<std::mutex> g(g_sim_hall_lock); for (int i = 0; i < 6; ++i) m_ax_ref[i] = g_sim_hall[i].start_deg; }
        m_mask = (m_six || m_live6) ? 63 : 1;
        g_sim_store.ah.dry = false; g_sim_store.ah.sim = false;   // APP48: COM:AUTOHOME DRY / SIMPOWER are RAM only (lost at a boot)
#ifdef _WIN32
        m_rx_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);
#endif
    }
    ~SimBoard() override {
#ifdef _WIN32
        if (m_rx_ev) CloseHandle((HANDLE)m_rx_ev);
#endif
    }
    bool simulated() const override { return true; }
    // APP_PERFORMANCE_PLAN stage 1: as a real board on the overlapped port. Its own lock keeps each write whole (the link and
    // heartbeat threads write without an app lock); every reply sets rxEvent. Its seek model advances only when it is read, so
    // it asks to be read every 1 ms while a seek runs (r14_test_sim_poll_hint(false): not, as a board that pushes SEEK:END).
    bool concurrent() const override { return true; }
    void* rxEvent() override { return m_rx_ev; }
    double pollHintS() const override { std::lock_guard<std::mutex> g(m_io); return (g_sim_poll_hint.load() && (m_sk_on || m_s6_on)) ? 0.001 : 0; }
    bool write(const uint8_t* p, size_t n) override {
        if (g_sim_port_fail.load()) return false;   // APP48: unplugged
        std::lock_guard<std::mutex> g(m_io);
        for (size_t i = 0; i < n; i++) {
            if (p[i] != 0) { m_in.push_back(p[i]); continue; }
            std::vector<uint8_t> dec;
            if (r14wire::Deframer::decode(m_in, dec) && dec.size() > 1 && dec[0] == 0x02) on(std::string(dec.begin() + 1, dec.end()));
            m_in.clear();
        }
        return true;
    }
    int read(uint8_t* p, size_t n) override {
        if (g_sim_port_fail.load()) return -1;   // APP48: unplugged
        std::lock_guard<std::mutex> g(m_io);
        tick();
        size_t k = 0;
        while (k < n && !m_out.empty()) { p[k++] = m_out.front(); m_out.pop_front(); }
        return int(k);
    }
    void close() override {}
private:
    void say(const std::string& s) {
        // COBS of [0x05] + text + CRLF (a text line has no zero byte: one code byte per 254 bytes), then the frame's 0.
        // Build 34: replies run up to the firmware's wide_printf 448 bytes (GOV: is about 375), longer than one 254-byte block.
        if (g_sim_mute.load()) return;   // APP40: a lost link (the board still runs)
        const std::string t = "\x05" + s + "\r\n";
        size_t i = 0;
        do {
            const size_t n = std::min<size_t>(254, t.size() - i);
            m_out.push_back(uint8_t(n + 1));
            for (size_t k = 0; k < n; ++k) m_out.push_back(uint8_t(t[i + k]));
            i += n;
        } while (i < t.size());
        m_out.push_back(0);
#ifdef _WIN32
        if (m_rx_ev) SetEvent((HANDLE)m_rx_ev);
#endif
    }
    mutable std::mutex m_io;      // stage 1: write / read / pollHintS
    void* m_rx_ev = nullptr;
    void status() {
        char b[300];
        // APP37: the mask of the newest COM:REF (63 / 1 at boot as before) and axis 0's count (0 unless a homing seek moved it).
        snprintf(b, sizeof(b), "COM:state=%d ready=1 ref=%d token=%lu arm_id=%lu pos=%ld target=%ld pad=0 mask=%d goal=0 span=0 perr=0 raw_estop=0 reason=%s exact=1",
                 m_phase, (m_dry || m_ref_lost) ? 0 : 1, (unsigned long)m_token, (unsigned long)m_arm, (long)m_ax_pos[0], (long)m_ax_pos[0], m_mask, m_reason.c_str());
        say(b);
    }
    void tick() {
        const double now = R14Link::qpcSeconds();
        if (m_prof) prof_watch();   // build 43
        const bool es_paused = es_watch(now);   // build 47: the E-stop pauses a game run (before the build-41 fault watch)
        if (!es_paused) stream_watch(now);      // APP41 (homing=41): E-stop / field / alarm fault a stream at once
        if (!es_paused) pose_advance(now);      // APP41 (homing=41): the pose stage's hold and ramp-in, 1 ms steps (frozen in a pause)
        else if (m_ps.on) m_ps.t_step = now;
        if (m_sk_on) seek_tick(now);   // APP37: the homing seek, 1 ms steps
        if (m_s6_on) seek6_tick(now);  // APP39: the six-at-once seek, 1 ms steps
        home_watch();                  // APP39 needs-home
        hint_pass(now);                // APP42 (homing=42): moves, torque-off dwell, hints, rest saves
        drop_pass(now);                // APP42b (drop=1): the torque-drop homing's stages
        ah_pass(now);                  // APP48 (build 46): the drives' power watch and the board's own auto-home attempt
        if (m_phase == 1 && now - m_t_arm > 0.33) { m_phase = 4; m_reason = (m_six || m_live6) ? "ARMED_AXIS_MASK" : "ARMED_AXIS0_ONLY"; }
        // Six-axis engine-0 run (the pose path of COM:RAW): TRACKING (7), PARKING (8) after COM:PARK or a lost
        // lease (250 ms), then disarmed with the reference kept.
        // APP41: no lease in tracking on homing=41.
        if (m_six && m_phase == 7 && !h41() && now - m_t_keep > 0.25) { m_phase = 8; m_t_park = now; m_host_lost = true; m_reason = "HOST_LOST_PARKING"; }
        if (m_six && m_phase == 8 && now - m_t_park > 0.4) {
            m_phase = 0; m_reason = m_host_lost ? "HOST_LOST_PARKED_REFERENCE_KEPT" : "PARKED_REFERENCE_KEPT"; m_host_lost = false;
        }
        if (m_live6 && m_phase == 11 && !m_stopping && !m_homing && g_sim_run_end.load()) {
            // tests (r14_sim_run_end): the board ends the run in hand by itself, named as the firmware names it (its pose-window
            // guard: CUE_CLIP; the motion chain's divergence check: LIVE_DIVERGENCE), then walks home with the reference kept.
            const int c = g_sim_run_end.exchange(0);
            m_stopping = true; m_t_stop = now; m_end = c == 2 ? "LIVE_DIVERGENCE" : "CUE_CLIP";
        }
        if (m_live6 && m_phase == 11 && m_stopping && now - m_t_stop > 0.06 && !m_homing) {
            // Build 28: STREAM:END (axis 0) then STREAM:END6, then engine 0 walks every axis home (S_HOME).
            const int counted = m_padsel == 1 ? 0x0f : m_padsel == 3 ? 0x39 : m_padsel == 2 ? 0x31 : 0x01;
            ++m_seq;
            say("STREAM:END seq=" + std::to_string(m_seq) + " dry=" + std::string(m_dry ? "1" : "0") + " open_step=0 detail=0 end=" + m_end + " phase=11 booked=0 pin=0 diff=0 fault=0 dead=0 quiet=1 done=0 cycles=0 pulses=0 underruns=0 refused=0 live=1 n500=0 (SIMULATED)");
            std::string pin, diff;
            for (int i = 0; i < 6; i++) { const bool c = (counted >> i) & 1; pin += std::string(i ? "," : "") + (c ? "0" : "x"); diff += std::string(i ? "," : "") + (c ? (i == m_bad_lane ? "1" : "0") : "x"); }
            char b[200]; snprintf(b, sizeof(b), "STREAM:END6 seq=%d axes=63 counted=0x%02x booked=0,0,0,0,0,0 pin=%s diff=%s end=%s reason=%s",
                                  m_seq, counted, pin.c_str(), diff.c_str(), m_end.c_str(), m_bad_lane >= 0 ? "STREAM_COUNT_MISMATCH" : "STREAMING");
            say(std::string(b) + " open=0,0 fault_axis=-1 div=0,0,0,0 gen_max_us=0 hold_max_us=0 canary=0,0,0,0,0 (SIMULATED)");
            if (m_chain_on) {   // offline studies: what the lanes delivered in this run (deg/s, deg/s/s per arm)
                const tune::LiveChain::RunStats rs = m_chain.run_stats(); char sb2[360]; const double k = rs.ppd > 0 ? 1.0 / rs.ppd : 0;
                snprintf(sb2, sizeof(sb2), "SIM:lanes v_peak_dps=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f a_peak_dps2=%.0f,%.0f,%.0f,%.0f,%.0f,%.0f (SIMULATED)",
                         rs.v_peak[0] * k, rs.v_peak[1] * k, rs.v_peak[2] * k, rs.v_peak[3] * k, rs.v_peak[4] * k, rs.v_peak[5] * k,
                         rs.a_peak[0] * k, rs.a_peak[1] * k, rs.a_peak[2] * k, rs.a_peak[3] * k, rs.a_peak[4] * k, rs.a_peak[5] * k);
                say(sb2);
            }
            m_homing = true; m_t_home = now; m_stopping = false;
            if (m_bad_lane >= 0) { m_phase = 6; m_reason = "STREAM_COUNT_MISMATCH_AXIS" + std::to_string(m_bad_lane); m_homing = false; }
        }
        if (m_live6 && m_homing && now - m_t_home > g_sim_home_walk_ms.load() / 1000.0) {   // build 46: settable (default 0.3 s as before)
            m_homing = false; m_phase = 0; m_reason = m_dry ? "STREAM_DRY_DONE" : "STREAM_DONE_DISARMED_REFERENCE_KEPT";
            m_chain_on = false;   // APP36: the run is over (the next run starts at its arm values)
        }
        if (!m_live6 && m_phase == 11 && m_stopping && now - m_t_stop > 0.06) {
            // g31b: the end named as the board names it (CONSOLE_STOP, HOST_SILENT, CUE_CLIP), not always CONSOLE_STOP.
            say("STREAM:END seq=1 dry=" + std::string(m_dry ? "1" : "0") + " open_step=0 detail=0 end=" + m_end + " phase=11 booked=0 pin=0 diff=0 fault=0 dead=0 quiet=1 done=0 cycles=0 pulses=0 underruns=0 refused=0 live=1 n500=0 (SIMULATED)");
            m_phase = 0; m_reason = m_dry ? "STREAM_DRY_DONE" : "STREAM_DONE_DISARMED_REFERENCE_KEPT"; m_stopping = false;
        }
        if (m_phase == 11 && !m_stopping && !m_homing && !h41() && now - m_t_keep > 0.25) {   // APP41: homing=41 never ends HOST_SILENT
            m_stopping = true; m_t_stop = now; m_end = "HOST_SILENT";   // the board's lease: HOST_SILENT
        }
    }
    void accept(int kind) { char b[96]; snprintf(b, sizeof(b), "COM:ACCEPT kind=%d token=%lu arm_id=%lu", kind, (unsigned long)m_token, (unsigned long)m_arm); say(b); }
    void reject(int kind) { char b[96]; snprintf(b, sizeof(b), "COM:REJECT kind=%d token=%lu arm_id=%lu", kind, (unsigned long)m_token, (unsigned long)m_arm); say(b); }
    void on(const std::string& c) {
        const double now = R14Link::qpcSeconds();
        // APP42b: while the torque-drop homing runs DROP..SETTLE, every request but its own (and COM:STOP) is refused.
        if (d42() && drop_busy() && !m_drop_internal && starts(c, "COM:") && c.back() != '?' && c != "COM:STATUS" && c != "COM:STOP" && !starts(c, "COM:KEEP ")) {
            const int k = starts(c, "COM:REF ") ? 1 : starts(c, "COM:ARM ") ? 2 : starts(c, "COM:DISARM ") ? 6 : starts(c, "COM:SEEK6 ") ? 33 : starts(c, "COM:SEEK ") ? 31 : starts(c, "COM:HOMECAL ") ? 32 :
                          starts(c, "COM:PROFILE ") ? 43 : 0;   // build 45: COM:PROFILE is kind 43 (t45 R14Commission.cpp)
            say("DROP:BUSY kind=" + std::to_string(k) + " state=" + drop_name(m_dr_state)); reject(k); return;
        }
        // Build 45 (SIMULATION of t45 r14m0::live_refusal): max_s is checked at the console, before any queue. A run_cap=0 board takes
        // any max_s >= 0 (0 = no limit) and never ends a run for its time; an older board (builds 25..43) takes 1..240 only.
        if (starts(c, "COM:STREAM LIVE ") && live_max_s_of(c) != kNoMaxS) {
            const long ms = live_max_s_of(c);
            if (m_run_cap0 ? ms < 0 : (ms < 1 || ms > 240)) {
                ++m_max_s_refusals; ++g_sim_max_s_refusals; say("STREAM:REFUSED reason=MAX_S live=1 max_s=" + std::to_string(ms) + " (SIMULATED)"); say("COM:ERR invalid command or bounds"); return;
            }
            m_last_max_s = ms; g_sim_last_max_s.store(ms);
        }
        if (m_b47 && b47_on(c, now)) return;   // build 47: COM:ESTOP, frames and COM:STREAM STOP in a pause
        if (m_b46 && b46_on(c)) return;   // build 46: COM:HOMEAFTER / COM:SILENCE? / COM:AUTOHOME
        if (m_prof && !m_prof_inner && prof_on(c)) return;   // build 43: COM:PROFILE / COM:CUEWASH / the tag of COM:RAW / the stream gate
        if (c == "COM:BUILD?") {
            std::string b = "BUILD:rev=11 build=" + std::to_string(m_build) + " commit=simulated";
            if (m_build >= 29) b += " mark=b";
            if (m_build >= 30) b += " gear=" + std::to_string(m_gear);
            if (m_build >= 31) b += " limit_md=" + std::to_string(m_limit_md) + " net=0";
            if (!m_homing_tag.empty()) b += " homing=" + m_homing_tag;   // APP37b / APP39: after net= (t37b R14Commission.cpp)
            if (h40()) b += " seek_keep_ms=0";                              // APP40 (t40 R14Commission.h kR14HomingTag)
            if (h41()) b += " keep_ms=0";                                   // APP41: no host lease anywhere (build 41)
            if (h42()) b += " hint=1";                                      // APP42: the start guard (t42 kR14HomingTag)
            if (d42()) b += " drop=1";                                      // APP42b: ABOVE, the down caps, the torque-drop homing
            if (m_prof) b += " profile=1";                                  // build 43: the profile rule (t43 kR14ProfileTag)
            if (m_run_cap0) b += " run_cap=0";                              // build 45: no LIVE run time limit (t45 kLiveRunCapTag)
            if (m_prof && m_fix) b += " fixtick=1";                         // build 44: the fixed-tick cue (t44 kR14FixTickTag; t46: after run_cap=0)
            if (m_b46) b += " silence=1 autohome=1 playout=1";             // build 46 (t46 r14auto::kR14Build46Tag)
            if (m_b47) b += " estop_pause=1";                               // build 47 (t47 r14pause::kR14Build47Tag)
            if (m_b47 && m_b47c) b += " estop_fastref=1";                   // build 47c (t47c r14fast::kTag)
            if (m_sim_gov) b += " gov=1";                                   // 48-gov (STEWART_SIM_GOV=1: offline studies)
            say(b); return;
        }
        if (m_build >= 30) {
            // Builds 30/31 (SIMULATION, READ-FROM-CODE t31 R14Commission.cpp kinds 27/28): COM:GEAR?, COM:GEAR n,
            // COM:GEAR CONFIRM n (phase 0 only), COM:LIMIT? and COM:LIMIT <deg> (build 31, phase 0 only).
            auto why = [&]() { return m_gear == 2 && m_conf == 0 ? "NONE" : m_conf == 0 ? "GEAR_UNCONFIRMED" : m_conf == m_gear ? "NONE" : "GEAR_MISMATCH"; };
            auto counts = [&]() { return m_build >= 31 ? r14wire::limit_counts(m_limit_md, m_gear) : (m_gear == 1 ? 82000 : 41000); };
            auto gear_short = [&]() { const char* w = why(); say("GEAR:gear=" + std::to_string(m_gear) + " confirmed=" + std::to_string(m_conf) + " arm_ok=" + (strcmp(w, "NONE") ? "0" : "1") + " why=" + w); };
            if (c == "COM:GEAR?") {
                const char* w = why(); const int n = counts();
                char b[300]; snprintf(b, sizeof(b), "GEAR:gear=%d confirmed=%d arm_ok=%d why=%s ppd_milli=%d live_max=%d ceiling=%d default=%d m0_window=%d div_default=%d div_max=%d",
                                      m_gear, m_conf, strcmp(w, "NONE") ? 0 : 1, w, m_gear == 1 ? 1388889 : 694444, n, n, (std::min)(13888 * (3 - m_gear), n), n, 2000 * (3 - m_gear), 21000 * (3 - m_gear));
                std::string l = b; if (m_build >= 31) l += " limit_md=" + std::to_string(m_limit_md);
                say(l); return;
            }
            if (starts(c, "COM:GEAR ")) {
                const bool conf = starts(c, "COM:GEAR CONFIRM ");
                const int n = atoi(c.c_str() + (conf ? 17 : 9));
                const bool ok = m_phase == 0 && (n == 1 || n == 2);
                if (ok) { if (conf) m_conf = n; else { m_gear = n; m_conf = 0; } }
                gear_short(); if (ok) accept(27); else reject(27);
                return;
            }
            if (m_build >= 31 && (c == "COM:LIMIT?" || starts(c, "COM:LIMIT "))) {
                bool ok = true;
                if (c != "COM:LIMIT?") {
                    const long long md = (long long)llround(atof(c.c_str() + 10) * 1000.0);
                    ok = m_phase == 0 && md >= 1000 && md <= 60000;
                    if (ok) m_limit_md = md;
                }
                char b[240]; snprintf(b, sizeof(b), "LIMIT:deg=%lld.%03lld milli=%lld min_milli=1000 max_milli=60000 default_milli=60000 stored=1 nvs=1 gear=%d counts=%d counts_g1=%d counts_g2=%d",
                                      m_limit_md / 1000, m_limit_md % 1000, m_limit_md, m_gear, r14wire::limit_counts(m_limit_md, m_gear), r14wire::limit_counts(m_limit_md, 1), r14wire::limit_counts(m_limit_md, 2));
                say(b);
                if (c != "COM:LIMIT?") { if (ok) accept(28); else reject(28); }
                return;
            }
            if (starts(c, "COM:ARM ") && strcmp(why(), "NONE")) {
                say(std::string("GEAR:REFUSED reason=") + why() + " gear=" + std::to_string(m_gear) + " confirmed=" + std::to_string(m_conf) + " kind=2");
                reject(2); return;
            }
        }
        // APP37: R14:STATUS (every R14 firmware has it; READ-FROM-CODE t37 R14Hardware.cpp:122), then build 37's homing verbs.
        if (c == "R14:STATUS") { r14_status(); return; }
        // APP39b: R14:FIELD=0|1 (READ-FROM-CODE t39 R14Hardware.cpp:125; FIELD=0 aborts motion, StepDirRuntime.cpp:2757). The field is
        // process-wide in the simulation (r14_sim_field); an abort in a seek faults it as the field loss does.
        if (c == "R14:FIELD=1" || c == "R14:FIELD=0") {
            const bool on = c[10] == '1';
            g_sim_field.store(on);
            say("R14:FIELD request queued; verify R14:STATUS and remote voltage");
            if (!on && m_sk_on) seek_fault("STOP_OR_EXTERNAL_FAULT");
            if (!on && m_s6_on) seek6_fault("STOP_OR_EXTERNAL_FAULT", -1);
            return;
        }
        if (hm_build()) {
            if (c == "COM:SEEK?" || starts(c, "COM:SEEK ")) { seek_cmd(c, now); return; }
            if (h39() && (c == "COM:SEEK6?" || starts(c, "COM:SEEK6 "))) { seek6_cmd(c, now); return; }   // APP39 (APP40: and homing=40)
            if (h39() && c == "COM:HOME?") { home_watch(); home_say(); return; }   // APP39 needs-home
            if (h42() && c == "COM:HINT?") { hint_say(); return; }                  // APP42
            if (d42() && c == "COM:DROP?") { drop_say(); return; }                  // APP42b
            if (c == "COM:HOMECAL?" || starts(c, "COM:HOMECAL ")) { homecal(c); return; }
            if (starts(c, "COM:REF ")) { ref_cmd(c, now); return; }
            if (starts(c, "COM:DISARM ")) { disarm_cmd(c); return; }
            // The arm needs the field on (healthy), a reference and every count at rest (READ-FROM-CODE R14CommissionModel.h arm()).
            if (starts(c, "COM:ARM ") && (!g_sim_field.load() || m_ref_lost || !at_rest() || (g_sim_alarm.load() & 63))) { reject(2); return; }
        }
        if (c == "COM:STATUS") { status(); return; }
        if (c == "COM:LIVE?") {
            std::string e;   // APP41: the pose stage's engagement (5 HOLD), its gaps and rejoins
            if (h41()) e = " eng=" + std::to_string(m_ps.eng) + " gaps=" + std::to_string(m_ps.gaps) + " rejoins=" + std::to_string(m_ps.rejoins);
            say("LIVE:state=" + std::to_string(m_phase == 11 ? 2 : 0) + " live=1 running=" + std::to_string(m_phase == 11 ? 1 : 0) + " feeds=" + std::to_string(m_feeds) + " pose=0,0 booked=0 pad=0 n500=0" + e + " (SIMULATED)"); return;
        }
        if (c == "COM:STREAM?") { say("STREAM:state=0 live_max=83333 win=" + std::to_string(m_live_win) + " (SIMULATED)"); return; }   // g32b (REVIEW32b R3): the last LIVE run's window
        if (c == "COM:STOP") {
            // g31b (READ-FROM-CODE build 31 R14CommissionModel.h abort()/hold()): idle (state 0) the inhibit only, the
            // reference stands; in a stream run the hard stop faults and drops the reference, and the stream's books are
            // printed (STREAM:END end=STOP_OR_EXTERNAL_FAULT phase=6, booked = pin).
            say("COM:STOP requested; pulse inhibit asserted");
            if (d42() && drop_busy()) drop_fail("DROP_STOPPED");   // APP42b: COM:STOP ends a torque-drop homing (torque stays off)
            if (m_sk_on) { seek_fault("STOP_OR_EXTERNAL_FAULT"); return; }
            if (m_s6_on) { seek6_fault("STOP_OR_EXTERNAL_FAULT", -1); return; }   // APP39: every axis stops at once   // APP37: a seek stops at once, FAULT, the reference dropped (t37 abort())
            if (m_phase == 0) return;
            pose_end();   // APP41
            const bool run = m_phase == 11 && !m_live6 && !m_six;
            m_phase = 6; m_reason = "STOP_OR_EXTERNAL_FAULT"; m_ref_lost = true; m_stopping = false;
            if (run) say("STREAM:END seq=1 dry=" + std::string(m_dry ? "1" : "0") + " open_step=0 detail=0 end=STOP_OR_EXTERNAL_FAULT phase=6 booked=0 pin=0 diff=0 fault=0 dead=0 quiet=1 done=0 cycles=0 pulses=0 underruns=0 refused=0 live=1 n500=0 (SIMULATED)");
            return;
        }
        if (starts(c, "MCA:preset:")) { m_preset = c.substr(11); say("MCA:preset=" + c.substr(11)); return; }
        if ((m_build == 36 || m_build == 37) && (c == "COM:LIVE6CFG?" || starts(c, "COM:LIVE6CFG css "))) {   // APP36 sim: build 31css's verb (the rig sends css 1)
            if (c != "COM:LIVE6CFG?") { const int v = atoi(c.c_str() + 17); if (m_phase == 11 || (v != 0 && v != 1)) { reject(29); return; } m_css = v; }
            say("LIVE6CFG:css=" + std::to_string(m_css) + " (SIMULATED)");
            if (c != "COM:LIVE6CFG?") accept(29);
            return;
        }
        if (cx_build() && (c == "COM:CUEAX?" || starts(c, "COM:CUEAX "))) { cueax(c); return; }   // APP35 (APP36: and build 36)
        if ((m_build == 36 || m_build == 37) && (c == "COM:CUEENV?" || starts(c, "COM:CUEENV "))) { cueenv(c); return; }   // APP36
        if ((m_build == 36 || m_build == 37) && (c == "COM:CUELIVE?" || starts(c, "COM:CUELIVE") )) { cuelive(c); return; }   // APP36
        if ((m_build == 36 || m_build == 37) && c == "COM:LIVEM?") { livem(); return; }   // APP36
        if (cx_build() && c == "COM:CUE?") {
            char b[220]; snprintf(b, sizeof(b), "CUE:set=%d run=%d preset=%s id=0 gain_milli=%ld lim_mpct=%ld knee_milli=800 in_lp_mhz=%ld hz=%ld (SIMULATED)",
                                  m_cue_set ? 1 : 0, m_phase == 11 ? 1 : 0, m_preset.c_str(), m_cue_g, m_cue_lim, m_cue_lp, m_cue_hz);
            say(b); return;
        }
        if (starts(c, "COM:CUE ")) {
            if (cx_build()) {   // APP35: the all-axis fields as the board takes them (the readback's in_lp_mhz and eff follow them)
                long g = 0, lim = 0, lp = 0, hz = 100; const int n = sscanf(c.c_str(), "COM:CUE %ld %ld %ld %ld", &g, &lim, &lp, &hz);
                if (n < 3) { say("COM:ERR invalid command or bounds"); return; }
                if (m_phase != 0 && m_phase != 6) { reject(12); return; }
                m_cue_g = g; m_cue_lim = lim; m_cue_lp = lp; m_cue_hz = hz; m_cue_set = true; m_line_cue = c;
            }
            accept(12); return;
        }
        if (starts(c, "COM:TUNE ")) { m_line_tune = c; accept(7); return; }
        if (starts(c, "COM:ARM ")) { if (m_phase == 0 && !m_dry) { hint_before_motion(); if (d42()) m_latch = true; m_arm++; m_phase = 1; m_t_arm = now; m_reason = "ARMING_ALL_SIX_TORQUE"; accept(2); } else reject(2); return; }   // APP42: hn_mv before the engine resumes
        if (starts(c, "COM:KEEP ")) { if (g_sim_keep_ignore.load()) return; m_t_keep = now; accept(3); return; }   // APP37: a lost heartbeat (tests)
        if (starts(c, "COM:LIVECFG ")) {   // build 33 (SIMULATED): taken with no stream open, the build 33 bounds
            int w20 = 0, acc = 0, w100 = 0;
            const bool parsed = sscanf(c.c_str(), "COM:LIVECFG w20 %d acc %d w100 %d", &w20, &acc, &w100) == 3;
            const bool ok = parsed && m_build >= 33 && m_phase != 11 && w20 >= 1 && w20 <= 10000 && acc >= 1 && acc <= 10000 && w100 >= 1 && w100 <= 50000;
            if (!parsed || m_build < 33) { say("COM:ERR invalid command or bounds"); return; }
            if (ok) { m_lc_w20 = w20; m_lc_acc = acc; m_lc_w100 = w100; }
            say("LIVECFG:w20=" + std::to_string(m_lc_w20) + " acc=" + std::to_string(m_lc_acc) + " w100=" + std::to_string(m_lc_w100) + " (SIMULATED)");
            if (ok) accept(29); else reject(29);
            return;
        }
        if (m_live6) {
            // Build 28 / 29 six-axis LIVE (SIMULATION): COM:TILT only on build 29 (else COM:ERR, as 28 answers).
            const bool tilt = m_build >= 29;
            if (c == "COM:TILT?") { if (tilt) say("TILT:on=" + std::string(m_tilt_on ? "1" : "0") + " k_surge_milli=0 (SIMULATED)"); else say("COM:ERR invalid command or bounds"); return; }
            if (starts(c, "COM:TILT ")) { if (!tilt) { say("COM:ERR invalid command or bounds"); return; } if (m_phase == 0) { m_tilt_on = c != "COM:TILT OFF"; m_line_tilt = c; accept(12); } else reject(12); return; }
            if (c == "COM:AXES?") { say("AXES:phase=" + std::to_string(m_phase) + " ref=" + std::string(m_dry ? "0" : "1") + " away=0 exact=1 pos=" + pos_csv() + " tgt=" + pos_csv() + " stop=0,0,0,0,0,0 unc=0,0,0,0,0,0 (SIMULATED)"); return; }
            if (starts(c, "COM:PADSEL ")) {
                const int n = atoi(c.c_str() + 11);
                const bool ok = m_phase == 0 && n >= 0 && n <= 3;
                if (ok) m_padsel = n;
                const int ax = m_padsel == 1 ? 0x0f : m_padsel == 2 ? 0x31 : m_padsel == 3 ? 0x39 : 0x01;
                say("PADSEL:set=" + std::to_string(m_padsel) + " axes=" + std::to_string(ax));
                if (ok) accept(19); else reject(19);
                return;
            }
            // Build 34 (SIMULATION, READ-FROM-CODE t34 52b540a): COM:GOV? and COM:GOV on .. (no stream open), answered GOV:...
            if (m_build >= 34 && (c == "COM:GOV?" || starts(c, "COM:GOV on "))) {
                bool ok = true;
                if (c != "COM:GOV?") {
                    r14wire::GovSetting g;
                    if (!r14wire::parse_gov_line(c, g)) { say("COM:ERR invalid command or bounds"); return; }
                    ok = m_phase != 11;
                    if (ok) m_gov = g;
                }
                char b[460];
                snprintf(b, sizeof(b), "GOV:on=%d use_pm=%d rise=%d tau_ms=%d groups=%s edge_md=%d vmax=%d per_us=%d dt_us=0 armed=0 travel=0 evals=0 cut=0,0,0 held=0 edge_n=0 "
                         "s_min_pm=1000,1000,1000 us_last=0 us_max=0 us_mean=0 iv_min=0 iv_max=0 iv_short=0 iv_n=0 open=%d",
                         m_gov.on, m_gov.use_pm, m_gov.rise, m_gov.tau_ms, r14wire::gov_groups(m_gov).c_str(), m_gov.edge_md, m_gov.vmax, m_gov.per_us, m_phase == 11 ? 1 : 0);
                say(b);
                if (c != "COM:GOV?") { if (ok) accept(29); else reject(29); }
                return;
            }
            if (c == "COM:LIVE6?") {
                say("LIVE6:have=1 running=" + std::to_string(m_phase == 11 ? 1 : 0) + " open=0,0 axes=63 counted=0x0f booked=0,0,0,0,0,0 pin=0,0,0,0,0,0 upd=" + std::to_string(m_feeds) + " (SIMULATED)");
                say("LIVE6:AXES peak_hi=0,0,0,0,0,0 peak_lo=0,0,0,0,0,0 err_max=0,0,0,0,0,0 n500=0,0,0,0,0,0 (SIMULATED)");
                say("LIVE6:PULSES pulses=0,0,0,0,0,0 (SIMULATED)");
                return;
            }
            if (starts(c, "COM:STREAM LIVE ")) {
                const bool dry = starts(c, "COM:STREAM LIVE DRY ");
                if (!r14wire::live6_line_ok(c)) { say("STREAM:REFUSED reason=AXES live=1 (SIMULATED)"); say("COM:ERR invalid command or bounds"); return; }
                if (!dry && m_phase == 4 && home_gated(23)) return;   // APP39 needs-home (dry streams are not gated)
                if (g_sim_refuse_live.exchange(false)) {   // tests: one refused start; the board disarms (reference kept)
                    say("STREAM:REFUSED reason=SIM_REFUSED live=1 (SIMULATED)"); reject(dry ? 24 : 23);
                    if (m_phase == 4) { m_phase = 0; m_reason = "DISARMED_REFERENCE_KEPT"; }
                    return;
                }
                if (dry ? (m_phase == 0 && m_dry) : m_phase == 4) { if (dry) m_arm++; m_phase = 11; m_t_keep = now; m_end = "CONSOLE_STOP"; m_live_win = live_win_of(c); accept(dry ? 24 : 23); if (m_build == 36 || m_build == 37) chain_start(c, now); pose_start(now); }
                else reject(dry ? 24 : 23);
                return;
            }
            if (starts(c, "COM:STREAM STOP ")) { if (m_phase == 11 && !m_stopping && !m_homing) { m_stopping = true; m_t_stop = now; m_end = "CONSOLE_STOP"; pose_end(); accept(22); } else reject(22); return; }
            if (starts(c, "COM:RAW ")) {
                if (m_phase == 11 && !m_stopping && !m_homing) { m_t_keep = now; m_feeds++; if (m_build == 36 || m_build == 37) chain_frame(c, now); pose_frame(c, now); } else reject(11);
                return;
            }
        }
        if (m_six) {
            if (c == "COM:TILT?") { say("TILT:on=" + std::string(m_tilt_on ? "1" : "0") + " (SIMULATED)"); return; }
            if (c == "COM:AXES?") { say("AXES:phase=" + std::to_string(m_phase) + " ref=1 away=0 exact=1 pos=0,0,0,0,0,0 tgt=0,0,0,0,0,0 stop=0,0,0,0,0,0 unc=0,0,0,0,0,0 (SIMULATED)"); return; }
            if (c == "COM:POSE?") { say("POSE:on=" + std::string(m_phase == 7 ? "1" : "0") + " mask=63 (SIMULATED)"); return; }
            if (starts(c, "COM:TILT ")) { if (m_phase == 0) { m_tilt_on = c != "COM:TILT OFF"; accept(12); } else reject(12); return; }
            if (starts(c, "COM:RAW ")) { if (m_phase == 4 && home_gated(11)) return; if (m_phase == 4 || m_phase == 7) { m_phase = 7; m_reason = "TRACKING_POSE"; m_t_keep = now; m_feeds++; } else reject(11); return; }
            if (starts(c, "COM:PARK ")) { if (m_phase == 4 || m_phase == 7) { m_phase = 8; m_t_park = now; m_reason = "PARKING"; accept(9); } else reject(9); return; }
            if (starts(c, "COM:STREAM ")) { reject(23); return; }
        }
        if (starts(c, "COM:STREAM LIVE DRY ")) { if (m_phase == 0 && m_dry) { m_arm++; m_phase = 11; m_t_keep = now; accept(24); } else reject(24); return; }
        if (starts(c, "COM:STREAM LIVE ")) { if (m_phase == 4 && home_gated(23)) return; if (m_phase == 4) { m_phase = 11; m_t_keep = now; m_end = "CONSOLE_STOP"; m_run_raw = 0; accept(23); pose_start(now); } else reject(23); return; }
        if (starts(c, "COM:STREAM STOP ")) { if (m_phase == 11 && !m_stopping) { m_stopping = true; m_t_stop = now; m_end = "CONSOLE_STOP"; pose_end(); accept(22); } else reject(22); return; }
        if (starts(c, "COM:RAW ")) {
            if (m_phase == 11 && !m_stopping) {
                m_t_keep = now; m_feeds++; m_run_raw++; pose_frame(c, now);
                // g31b, SIMULATION for capture tests only: R14_SIM_CLIP_AFTER_RAW=N makes this board end the run CUE_CLIP
                // after N COM:RAW (as the firmware's pose-window guard does), then refuse the frames that follow (kind 11).
                if (m_clip_after > 0 && (long long)m_run_raw == m_clip_after) { m_stopping = true; m_t_stop = now; m_end = "CUE_CLIP"; }
            } else reject(11);
            return;
        }
        say("COM:ERR invalid command or bounds");
    }
    bool m_dry, m_six, m_live6; uint32_t m_token; int m_build;
public:
    bool m_prof = false;   // build 43: COM:BUILD? profile=1 and the profile rule (sim_profile)
    bool m_run_cap0 = false;   // build 45: COM:BUILD? run_cap=0 (sim_run_cap0): any max_s >= 0 taken, no run time limit
    long m_last_max_s = -1;    // build 45: the max_s of the newest COM:STREAM LIVE taken (test readback)
    uint64_t m_max_s_refusals = 0;
private:
    static constexpr long kNoMaxS = -999999;
    // COM:STREAM LIVE [DRY] token arm|src ...: max_s is word 11 in both forms (DRY adds a word, drops the arm). kNoMaxS: too short.
    static long live_max_s_of(const std::string& c) {
        std::vector<std::string> w; size_t i = 0;
        while (i < c.size()) { size_t j = c.find(' ', i); if (j == std::string::npos) j = c.size(); if (j > i) w.push_back(c.substr(i, j - i)); i = j + 1; }
        return w.size() > 11 ? atol(w[11].c_str()) : kNoMaxS;
    }
public:
    bool m_fix = false;    // build 44: COM:BUILD? fixtick=1, COM:CUEMODE, COM:RAWT, COM:TICK? (sim_fixtick; with m_prof only)
    bool m_b46 = false;    // build 46: COM:BUILD? silence=1 autohome=1 playout=1 (sim_b46)
    bool m_b47 = false;    // build 47: COM:BUILD? estop_pause=1 (sim_b47): the E-stop input pauses a game run
    bool m_b47c = false;   // build 47c: COM:BUILD? estop_fastref=1 (sim_b47c): the fast re-reference after a pause
private:
    // ---- Build 47 (SIMULATION, READ-FROM-CODE t47 R14Commission.cpp / R14CommissionModel.h pause_tick, COM:ESTOP) ----
    // 0 none, 1 HELD, 2 DEBOUNCE (200 ms), 3 SETTLE (1 s), 4 WAIT (mode wait), 5 REARM (350 ms: supervisor + arm edge + open).
    int m_es = 0; double m_es_t = 0;
    // APP48: the pause settings live in the simulated NVS (process-wide, as COM:ESTOP MODE / UNC / NPAUSE are stored on the board)
    std::string& m_es_mode = g_sim_store.es_mode; long& m_es_unc = g_sim_store.es_unc; long& m_es_np = g_sim_store.es_np;
    bool& m_es_stored = g_sim_store.es_stored; bool m_es_resume = false, m_es_end = false;
    unsigned long m_es_pauses = 0, m_es_resumes = 0, m_es_frames = 0, m_es_frames_run = 0; bool m_es_mode_done = false;
    // Build 47c (SIMULATION, READ-FROM-CODE t47c R14FastRef.h / R14Commission.cpp es_fast_*): 7 FASTREF: MOVE 0.8 s, CHECK 0.05 s, APPROACH
    // 2.0 s (the plant's es47c_fast at the owner's speeds), then the re-zero and the resume; a press in it: paused (no fault), restarted.
    std::string m_es_way = "fast", m_es_ef = "20000,60000,20000,1500,1"; bool m_es_fstored = false; unsigned long m_es_fastrefs = 0, m_es_falls = 0, m_es_presses = 0;
    double m_es_rel = 0; long m_es_fr_ms = -1, m_es_rel_ms = -1;
    const char* fr_phase(double now) const {
        if (m_es != 7) return "NONE";
        const double d = now - m_es_t; return d < 0.8 ? "MOVE" : d < 0.85 ? "CHECK" : d < 2.85 ? "APPROACH" : "END";
    }
    const char* es_name() const { static const char* const n[] = {"NONE", "HELD", "DEBOUNCE", "SETTLE", "WAIT", "REARM", "REREF_SEEK", "FASTREF"}; return m_es >= 0 && m_es <= 7 ? n[m_es] : "?"; }
    void es_reply() {
        char b[440];
        snprintf(b, sizeof(b), "ESTOP:state=%s raw=%d sim=-1 mode=%s unc_md=%ld npause=%ld stored=%s paused=%d booked=1 wait=%s next=RUN reason=%s pauses=%lu resumes=%lu rerefs=0"
                 " frames=%lu frames_run=%lu events=%lu pauses_ref=%lu acc_md=0 acc=0,0,0,0,0,0 est_sum=0,0,0,0,0,0 last_end=NONE retry=0 (SIMULATED)",
                 es_name(), g_sim_estop.load() ? 1 : 0, m_es_mode.c_str(), m_es_unc, m_es_np, m_es_stored ? "OK" : "NONE", m_es >= 1 && m_es <= 4 ? 1 : 0, m_es == 4 ? "WAIT_MODE" : "NONE",
                 m_reason.c_str(), m_es_pauses, m_es_resumes, m_es_frames, m_es_frames_run, m_es_pauses, m_es_pauses);
        std::string s = b;
        if (m_b47c) {   // build 47c: appended (t47c COM:ESTOP?: way fr_phase fastrefs falls)
            const size_t k = s.rfind(" (SIMULATED)"); if (k != std::string::npos) s.erase(k);
            s += " way=" + m_es_way + " fr_phase=" + fr_phase(R14Link::qpcSeconds()) + " fastrefs=" + std::to_string(m_es_fastrefs) + " falls=" + std::to_string(m_es_falls) + " (SIMULATED)";
        }
        say(s);
        say("ESTOP:LAST have=1 pad=1 lead_us=1200 t_ok=0 t_stop=0 amb_blocks=0 tail_blocks=0 est=0,0,0,0,0,0 half=0,0,0,0,0,0 base=0,0,0,0,0,0 shift=0,0,0,0,0,0 rr=NONE,0,-1 at_us=0 (SIMULATED)");
    }
    // true: taken (answered).
    bool b47_on(const std::string& c, double now) {
        if (c == "COM:ESTOP?") { es_reply(); return true; }
        if (m_b47c && c == "COM:ESTOP FAST?") {   // build 47c
            say("ESTOP:FAST way=" + m_es_way + " ef=" + m_es_ef + " stored=" + (m_es_fstored ? "OK" : "NONE") + " phase=" + fr_phase(now) + " reason=NONE axis=-1 result=" +
                (m_es_fastrefs ? "OK" : "NONE") + " fastrefs=" + std::to_string(m_es_fastrefs) + " falls=" + std::to_string(m_es_falls) + " presses=" + std::to_string(m_es_presses) +
                " seq=" + std::to_string(m_es_fastrefs) + " err=0,0,0,0,0,0 acc=0,0,0,0,0,0 margin=694,694,694,694,694,694 ms=" + std::to_string(m_es_fr_ms) + " rel_ms=" +
                std::to_string(m_es_rel_ms) + " last_rel_ms=" + std::to_string(m_es_rel_ms) + " (SIMULATED)");
            return true;
        }
        if (m_b47c && (starts(c, "COM:ESTOP FAST ") || starts(c, "COM:ESTOP FASTCFG "))) {   // build 47c: between runs, stored
            const bool between = m_phase == 0 || m_phase == 6; int op = 5; const char* why = "NONE";
            if (starts(c, "COM:ESTOP FASTCFG ")) { op = 6; if (!r14wire::b47_line_ok(c)) { say("COM:ERR invalid command or bounds"); return true; } if (between) m_es_ef = [&] { std::string v = c.substr(18); for (char& ch : v) if (ch == ' ') ch = ','; return v; }(); }
            else { const std::string w = c.substr(15); if (w != "fast" && w != "full") { say("COM:ERR invalid command or bounds"); return true; } if (between) m_es_way = w; }
            if (!between) why = "STATE"; else m_es_fstored = true;
            const bool acc = !strcmp(why, "NONE");
            say(std::string("ESTOP:set ok=") + (acc ? "1" : "0") + " op=" + std::to_string(op) + " why=" + why + " mode=" + m_es_mode + " way=" + m_es_way + " ef=" + m_es_ef + " (SIMULATED)");
            if (acc) accept(48); else reject(48);
            return true;
        }
        if (m_es > 0 && starts(c, "COM:RAW")) { ++m_es_frames; ++m_es_frames_run; return true; }   // ignored in the pause, counted, no reply
        if (m_es > 0 && starts(c, "COM:STREAM STOP ")) { m_es_end = true; accept(22); return true; }
        if (starts(c, "COM:ESTOP ")) {
            const std::string t = c.substr(10); bool ok = true; const char* why = "NONE"; int op = 0;
            const bool between = m_phase == 0 || m_phase == 6;
            if (starts(t, "MODE ")) { op = 0; const std::string m = t.substr(5); if (m != "ramp" && m != "wait" && m != "stop" && m != "rehome") ok = false; else if (between) m_es_mode = m; }
            else if (starts(t, "UNC ")) { op = 1; char* e = nullptr; const long v = strtol(t.c_str() + 4, &e, 10); if (!e || *e || v < 0 || v > 5000) ok = false; else if (between) m_es_unc = v; }
            else if (t == "CAL") { op = 4; }
            else if (starts(t, "NPAUSE ")) { op = 2; char* e = nullptr; const long v = strtol(t.c_str() + 7, &e, 10); if (!e || *e || v < 0 || v > 1000) ok = false; else if (between) m_es_np = v; }
            else if (starts(t, "RESUME ")) { op = 3; if (!(m_es >= 2 && m_es <= 4)) why = m_es == 1 ? "NOT_RELEASED" : "NOT_PAUSED"; else m_es_resume = true; }
            else ok = false;
            if (!ok) { say("COM:ERR invalid command or bounds"); return true; }
            if (op < 3 && !between) why = "STATE";
            if (op == 4) why = "NONE";
            if (op < 3 && !strcmp(why, "NONE")) m_es_stored = true;
            const bool acc = !strcmp(why, "NONE");
            say(std::string("ESTOP:set ok=") + (acc ? "1" : "0") + " op=" + std::to_string(op) + " why=" + why + " mode=" + m_es_mode + " unc_md=" + std::to_string(m_es_unc) +
                " npause=" + std::to_string(m_es_np) + " stored=" + (m_es_stored ? "1" : "0") + " (SIMULATED)");
            if (acc) accept(48); else reject(48);
            return true;
        }
        (void)now; return false;
    }
    // In a LIVE6 run on the motors: the E-stop pauses (mode ramp / wait), the reset resumes; drive power / field lost: a fault.
    bool es_watch(double now) {
        if (!m_b47 || m_dry || !m_live6 || m_phase != 11 || m_homing || (m_stopping && m_es == 0)) { m_es = 0; return false; }
        const int al = g_sim_alarm.load() & 63;
        if (m_es > 0 && (al || !g_sim_field.load())) {
            m_phase = 6; m_reason = al ? "ESTOP_PAUSE_DRIVE_ALARM" : "ESTOP_PAUSE_FIELD_OR_POWER_LOST"; m_ref_lost = true; m_es = 0; m_stopping = false; pose_end();
            say(std::string("ESTOP:PAUSE_END how=FAULT reason=") + m_reason + " phase=6 (SIMULATED)"); return true;
        }
        const bool e = g_sim_estop.load();
        if (m_es == 0) {
            if (!e || m_es_mode == "stop") return false;
            m_es = 1; m_es_t = now; ++m_es_pauses; m_reason = "ESTOP_PAUSED"; m_es_resume = false; m_es_end = false;
            say("ESTOP:PAUSE pauses=" + std::to_string(m_es_pauses) + " stage=4 wait=NONE engine=3 mode=" + m_es_mode + " (SIMULATED)");
            say("ESTOP:CUT pauses=" + std::to_string(m_es_pauses) + " have=1 pad=1 lead_us=1200 window_us=1470 amb_blocks=0 tail_blocks=0 est=0,0,0,0,0,0 half=0,0,0,0,0,0 pos=0,0,0,0,0,0 acc_md=0 pauses_ref=1 (SIMULATED)");
            say("STREAM:PAUSE_END seq=1 booked=0 pin=0 fault=6 dead=1 quiet=1 phase=11 stage=4 (SIMULATED)");
            return true;
        }
        if (e && m_es == 7) {   // build 47c: the Pause button in the fast re-reference: paused at once (no fault), restarted after the reset
            m_es = 1; m_es_t = now; ++m_es_pauses; ++m_es_presses; m_reason = "ESTOP_PAUSED";
            say("ESTOP:PAUSE pauses=" + std::to_string(m_es_pauses) + " stage=4 wait=NONE engine=0 mode=" + m_es_mode + " (SIMULATED)");
            say("ESTOP:FASTREF paused half=12,12,12,12,12,12 window_us=12200 pos=0,0,0,0,0,0 acc_md=18 (SIMULATED)"); return true;
        }
        if (e && m_es == 6) { m_phase = 6; m_reason = "ESTOP_DURING_REREFERENCE"; m_ref_lost = true; m_es = 0; pose_end(); say("ESTOP:PAUSE_END how=FAULT reason=ESTOP_DURING_REREFERENCE phase=6 (SIMULATED)"); return true; }
        if (e) { if (m_es != 1) { m_es = 1; m_reason = "ESTOP_PAUSED"; } m_es_t = now; return true; }
        if (m_es == 1) { m_es = 2; m_es_t = now; m_es_rel = now; }
        if (m_es == 2 && now - m_es_t >= 0.2) { m_es = 3; m_es_t = now; }
        if (m_es == 3 && now - m_es_t >= 1.0) { if (m_es_mode == "wait" && !m_es_resume && !m_es_end) m_es = 4; else { m_es = 5; m_es_t = now; m_reason = "ESTOP_RESUMING"; } }
        if (m_es == 4 && (m_es_resume || m_es_end)) { m_es = 5; m_es_t = now; m_reason = "ESTOP_RESUMING"; }
        if (m_es == 5 && now - m_es_t >= 0.35 && m_es_mode == "rehome" && !m_es_end && !m_es_mode_done && m_b47c && m_es_way == "fast") {   // build 47c: the fast re-reference
            m_es = 7; m_es_t = now; m_reason = "ESTOP_FASTREF"; ++m_es_fastrefs;
            say("ESTOP:FASTREF start ok=1 why=NONE axis=-1 acc=0,0,0,0,0,0 margin=694,694,694,694,694,694 start=0,0,0,0,0,0 dn_worst=0,0,0,0,0,0 hall=0x3f way=fast appr=500 (SIMULATED)");
        }
        if (m_es == 7 && now - m_es_t >= 2.85) {
            m_es_fr_ms = long((now - m_es_t) * 1000);
            say("ESTOP:FASTREF err=0,0,0,0,0,0 acc=0,0,0,0,0,0 margin=694,694,694,694,694,694 count=0,0,0,0,0,0 ms=" + std::to_string(m_es_fr_ms) + " pauses_ref=1 (SIMULATED)");
            say("ESTOP:FASTREF done homed=0x3f ms=" + std::to_string(m_es_fr_ms) + " (SIMULATED)"); m_es = 5; m_es_t = now - 1.0; m_es_mode_done = true;
        }
        if (m_es == 5 && now - m_es_t >= 0.35 && m_es_mode == "rehome" && !m_es_end && !m_es_mode_done) {   // build 47b: the re-reference (simulated: 6 s)
            m_es = 6; m_es_t = now; m_reason = "ESTOP_REREFERENCE"; say("ESTOP:REREF start ok=1 why=NONE axis=-1 plan=UUUUUU hall=0x3f acc_md=0 pauses_ref=1 (SIMULATED)");
        }
        if (m_es == 6 && now - m_es_t >= 6.0) { say("ESTOP:REREF err=0,0,0,0,0,0 acc=0,0,0,0,0,0 pauses_ref=1 edges=1 gate_us=-99999 (SIMULATED)"); say("ESTOP:REREF done homed=0x3f (SIMULATED)"); m_es = 5; m_es_t = now - 1.0; m_es_mode_done = true; }
        if (m_es == 5 && now - m_es_t >= 0.35 && (m_es_mode != "rehome" || m_es_end || m_es_mode_done)) {
            m_es = 0; m_es_mode_done = false;
            if (m_es_end) { m_stopping = true; m_t_stop = now; m_end = "CONSOLE_STOP"; m_reason = "ESTOP_END_WALK_HOME"; say("ESTOP:PAUSE_END how=END reason=ESTOP_END_WALK_HOME phase=11 (SIMULATED)"); return false; }
            ++m_es_resumes; m_reason = "STREAM_LIVE6";
            if (m_ps.on) { m_ps.eng = ENG_HOLD; m_ps.frozen = true; for (int i = 0; i < 6; ++i) m_ps.Pf[i] = m_ps.P[i]; m_ps.prev_rx = now; m_ps.run = 0; m_ps.t_step = now; }
            m_es_rel_ms = m_es_rel > 0 ? long((now - m_es_rel) * 1000) : -1;
            say("ESTOP:RESUMED pauses=" + std::to_string(m_es_pauses) + " resumes=" + std::to_string(m_es_resumes) + " acc_md=0 since_release_ms=" + std::to_string(m_es_rel_ms) + " (SIMULATED)");
            return false;
        }
        return true;
    }
public:
private:
    // ---- Build 46 (SIMULATION, READ-FROM-CODE t46 R14Commission.cpp COM:HOMEAFTER / COM:SILENCE? / COM:AUTOHOME) ----
    // APP48: COM:HOMEAFTER and COM:AUTOHOME are stored on the board (NVS): process-wide here, so a reboot (a new simulated board)
    // keeps them, as the real board does; r14_sim_nvs_clear() makes the store blank again.
    long& m_home_after = g_sim_store.home_after; bool& m_home_after_stored = g_sim_store.home_after_stored; uint32_t m_sil_total = 0;
    SimAh& m_ah = g_sim_store.ah;
    void silence_reply() {
        const bool on = m_ps.on && m_phase == 11;
        const char* ph = !on ? "NONE" : m_ps.eng == ENG_HOLD ? "HOLD" : m_ps.eng == ENG_RAMP_OUT && m_ps.walking ? "WALKING_HOME" : m_ps.eng == ENG_PARKED && m_ps.waiting ? "WAITING_HOME" : "NONE";
        const long silent = on ? long((R14Link::qpcSeconds() - m_ps.prev_rx) * 1000.0) : -1;
        char b[420];
        snprintf(b, sizeof(b), "SILENCE:phase=%s eng=%d silent_ms=%ld home_after_ms=%ld stored=%d run=%d walks=%lu home=%lu back_walk=%lu back_home=%lu total=%lu run_home_after_ms=%ld"
                 " park_budget_ms=%ld home_budget_ms=%ld (SIMULATED)", ph, m_ps.eng, silent, m_home_after, m_home_after_stored ? 1 : 0, on ? 1 : 0, (unsigned long)m_ps.walks,
                 (unsigned long)m_ps.walks_home, (unsigned long)m_ps.back_walk, (unsigned long)m_ps.back_home, (unsigned long)m_sil_total, m_home_after,
                 long(m_ps.out_ms) + long(m_ps.in_ms) / 2 + 2000L, m_sim_home_budget_ms);
        say(b);
    }
    void autohome_reply() {
        char b[420];
        snprintf(b, sizeof(b), "AUTOHOME:on_power=%d at_boot=%d rig_load=%s params=%d speed_mdps=%ld approach_mdps=%ld travel_md=%ld reps=%ld timeout_s=%ld far=%d stored=%s gear_cf=%d"
                 " power=%s lines=0x%02x alarms=0x%02x watch_armed=%d last_event=%s sim=%d dry=%d (SIMULATED)", m_ah.on_power ? 1 : 0, m_ah.at_boot ? 1 : 0, m_ah.load.c_str(), m_ah.params ? 1 : 0,
                 m_ah.speed, m_ah.appr, m_ah.travel, m_ah.reps, m_ah.tmo, m_ah.far_ ? 1 : 0, m_ah.stored ? "OK" : "NONE", m_conf, m_aw_state == 2 ? "ON" : m_aw_state == 1 ? "OFF" : m_aw_state == 3 ? "PARTIAL" : "UNKNOWN",
                 unsigned(ah_lines()), unsigned(g_sim_alarm.load() & 63), m_aw_armed ? 1 : 0, m_aw_event.c_str(), m_ah.sim ? 1 : 0, m_ah.dry ? 1 : 0);
        say(b);
        snprintf(b, sizeof(b), "AUTOHOMEA:state=%s seq=%lu trig=%s action=%s result=%s axis=%d attempts=%lu refusals=%lu homed_n=%lu skipped=%lu ignored=0 triggers=%lu partials=%lu guard=NONE"
                 " live_nvs=%d boot_nvs=0 poweron_reset=1 homed=0x%02x (SIMULATED)", aa_state_name(), (unsigned long)m_aa_seq, m_aa_trig.c_str(),
                 m_aa_action.c_str(), m_aa_result.c_str(), m_aa_axis, (unsigned long)m_aa_attempts, (unsigned long)m_aa_refusals, (unsigned long)m_aa_homed_n, (unsigned long)m_aa_skipped,
                 (unsigned long)m_aa_triggers, (unsigned long)m_aa_partials, (m_aa_state == 1 || m_aa_state == 2) ? 1 : 0, m_homed & 63);
        say(b);
    }
    // ---- APP48 (SIMULATION of t46 R14AutoHome.h PowerWatch + the board-initiated attempt, R14Commission.cpp ah_*; decision table
    // docs/R14_FIRMWARE_BEHAVIOUR.md, auto-home): the drives' power seen on the six alarm lines (g_sim_alarm, or SIMPOWER), OFF stable 500 ms, ON stable 2 s,
    // anything else PARTIAL after 10 s; boot = the first stable state; a power trigger once per OFF -> ON. The attempt: pre-checks,
    // the field on, the decision (unloaded: the plain start through the 42b guard; loaded: plain U / BELOW after 3 s torque off / DROP
    // 3000), then COM:REF 11 63 + COM:ARM 11 + COM:SEEK6 through the normal request path; AUTOHOME:END at the end. One attempt per trigger.
    int m_aw_state = 0;            // 0 unknown (boot), 1 OFF, 2 ON, 3 PARTIAL
    bool m_aw_armed = false, m_aw_booted = false; int m_aw_cand = -1; double m_aw_t = 0, m_aw_first_drop = 0; std::string m_aw_event = "NONE";
    // The attempt's state as the build-47c firmware reports it (AUTOHOMEA:state=): 0 IDLE (no attempt since the boot), 1 ARMING,
    // 2 SEEK (an attempt under way), 3 DONE / 4 FAIL: the last attempt's end, KEPT until the next trigger (seen on the rig board,
    // 2026-12-05: FAIL result=SETTING_OFF after a power-on with the switch off). Before: the simulated board fell back to IDLE.
    int m_aa_state = 0; uint32_t m_aa_seq = 0;
    const char* aa_state_name() const { return m_aa_state == 1 ? "ARMING" : m_aa_state == 2 ? "SEEK" : m_aa_state == 3 ? "DONE" : m_aa_state == 4 ? "FAIL" : "IDLE"; } double m_aa_t = 0; std::string m_aa_trig = "NONE", m_aa_action = "NONE", m_aa_result = "NONE"; int m_aa_axis = -1;
    uint32_t m_aa_s6_seq0 = 0, m_aa_dr_seq0 = 0; unsigned long m_aa_attempts = 0, m_aa_refusals = 0, m_aa_homed_n = 0, m_aa_skipped = 0, m_aa_triggers = 0, m_aa_partials = 0;
    int ah_lines() const { return m_ah.sim ? m_ah.sim_mask : (g_sim_alarm.load() & 63); }
    void ah_end(const std::string& result) {
        m_aa_state = result == "HOMED" ? 3 : 4; m_aa_result = result;
        if (result == "HOMED") ++m_aa_homed_n; else ++m_aa_refusals;
        char b[220]; snprintf(b, sizeof(b), "AUTOHOME:END seq=%lu trig=%s result=%s action=%s axis=%d homed=0x%02x needs_home=%d (SIMULATED)", (unsigned long)m_aa_seq, m_aa_trig.c_str(),
                              result.c_str(), m_aa_action.c_str(), m_aa_axis, m_homed & 63, (m_homed & 63) == 63 ? 0 : 1);
        say(b);
    }
    void ah_trigger(const char* trig, double now) {
        ++m_aa_triggers; m_aa_trig = trig; m_aa_action = "NONE"; m_aa_axis = -1;
        say(std::string("AUTOHOME:TRIGGER trig=") + trig + " (SIMULATED)");
        const bool sw = !strcmp(trig, "POWER") ? m_ah.on_power : m_ah.at_boot;
        if (!sw) { ++m_aa_skipped; m_aa_state = 4; m_aa_result = "SETTING_OFF"; return; }   // quiet (no END line): a blank board never moves
        ++m_aa_seq; ++m_aa_attempts;
        const int lines = ah_lines();
        const char* pre = m_ah.load == "unset" ? "RIG_LOAD_UNSET" : !m_ah.params ? "PARAMS_UNSET" : m_conf == 0 ? "GEAR_NEVER_CONFIRMED" : m_conf != m_gear ? "GEAR_MISMATCH"
                        : g_sim_estop.load() ? "ESTOP" : lines == 63 ? "DRIVES_OFF" : lines ? "DRIVE_ALARM" : !(m_phase == 0 || m_phase == 6) ? "BOARD_BUSY"
                        : (m_homed & 63) == 63 ? "ALREADY_HOMED" : nullptr;
        if (pre) { ah_end(pre); return; }
        if (!g_sim_field.load()) g_sim_field.store(true);   // the board switches its sensor field on (as R14:FIELD=1)
        // The decision (docs/R14_FIRMWARE_BEHAVIOUR.md, homing start table) with the firmware's own make_params6 / plan_start6.
        r14home::Request6 q; q.mask = 63; q.mode = 1; q.speed = int32_t(m_ah.speed); q.approach = int32_t(m_ah.appr); q.travel = int32_t(m_ah.travel);
        q.reps = int(m_ah.reps); q.timeout_s = int(m_ah.tmo); q.beyond = m_ah.far_;
        r14home::Params pp[6]; int bad = -1;
        if (const char* w = r14home::make_params6(q, m_gear, r14wire::limit_counts(m_limit_md, m_gear), m_hcal, pp, &bad)) { m_aa_axis = bad; ah_end(w); return; }
        const int hall = hall_mask(); uint8_t rf = 0; int32_t need[6] = {};
        const char* plain = r14home::plan_start6(pp, 63, uint8_t(hall), m_hk.ram, m_gear, m_hcal, &bad, &rf, need);
        std::string tail;
        if (m_ah.load == "unloaded") {
            if (plain) { m_aa_axis = bad; m_aa_action = "PLAIN"; ah_end(plain); return; }
            m_aa_action = "PLAIN";
        } else {
            bool all_u = !plain;
            if (all_u) for (int a = 0; a < 6; ++a) if (r14home::plan_code(pp[a].plan) != 'U') all_u = false;
            const double off_s = m_tq_off ? now - m_tq_since : 0.0;
            if ((hall & 63) == 63 && all_u) m_aa_action = "PLAIN";
            else if ((hall & 63) == 63 && m_tq_off && off_s >= 3.0) { m_aa_action = "BELOW"; tail = " BELOW"; }
            else { m_aa_action = "DROP"; tail = " DROP 3000"; }
        }
        { char d[160]; snprintf(d, sizeof(d), "AUTOHOME:DECIDE action=%s why=NONE hall=0x%02x torque_off=%d (SIMULATED)", m_aa_action.c_str(), hall, m_tq_off ? 1 : 0); say(d); }
        m_drop_internal = true;
        on("COM:REF 11 63");
        on("COM:ARM 11");
        m_drop_internal = false;
        if (m_phase != 1) { ah_end("ARM_FAILED"); return; }
        char b[200]; snprintf(b, sizeof(b), "COM:SEEK6 11 %lu 63 1 %ld %ld %ld %ld %ld%s%s", (unsigned long)m_arm, m_ah.speed, m_ah.appr, m_ah.travel, m_ah.reps, m_ah.tmo, m_ah.far_ ? " FAR" : "", tail.c_str());
        m_aa_cmd = b; m_aa_state = 1; m_aa_t = now; m_aa_s6_seq0 = m_s6_seq; m_aa_dr_seq0 = m_dr_seq;
    }
    std::string m_aa_cmd;
    void ah_pass(double now) {
        if (!m_b46 || !h42() || m_dry) return;
        // The power watch.
        const int lines = ah_lines();
        const int cand = lines == 63 ? 1 : lines == 0 ? 2 : 3;
        if (cand != m_aw_cand) { m_aw_cand = cand; m_aw_t = now; if (cand != 1 && m_aw_state == 1 && m_aw_first_drop <= 0) m_aw_first_drop = now; }
        const double need = cand == 1 ? 0.5 : 2.0;
        if (cand != m_aw_state && now - m_aw_t >= need) {
            if (cand == 3 && m_aw_state == 1 && now - m_aw_first_drop < 10.0) { /* staggered power-on: wait */ }
            else {
                const int prev = m_aw_state; m_aw_state = cand;
                if (!m_aw_booted) {
                    m_aw_booted = true; m_aw_event = cand == 2 ? "BOOT_ON" : cand == 1 ? "BOOT_OFF" : "BOOT_PARTIAL";
                    if (cand == 1) m_aw_armed = true;
                    if (cand == 2) ah_trigger("BOOT", now);
                } else if (cand == 1) { m_aw_armed = true; m_aw_first_drop = 0; m_aw_event = "OFF"; say("AUTOHOME:POWER event=OFF (SIMULATED)"); }
                else if (cand == 3) { ++m_aa_partials; m_aw_armed = false; m_aw_first_drop = 0; m_aw_event = "PARTIAL"; say("AUTOHOME:POWER event=PARTIAL (SIMULATED)"); }
                else if (cand == 2) {
                    m_aw_event = "ON"; say("AUTOHOME:POWER event=ON (SIMULATED)"); m_aw_first_drop = 0;
                    (void)prev;
                    if (m_aw_armed) { m_aw_armed = false; ah_trigger("POWER", now); }
                }
            }
        }
        // The attempt in hand.
        if (m_aa_state == 1) {
            if (m_phase == 6) { ah_end("ARM_FAILED"); return; }
            if (m_phase == 4) {
                m_drop_internal = true; const uint32_t s0 = m_s6_seq, d0 = m_dr_seq; on(m_aa_cmd); m_drop_internal = false;
                if (m_s6_seq == s0 && m_dr_seq == d0) { ah_end(m_last_refusal != "NONE" ? m_last_refusal : "SEEK_NOT_STARTED"); if (m_phase == 4) { m_phase = 0; m_reason = "DISARMED_REFERENCE_KEPT"; } return; }
                m_aa_state = 2; m_aa_t = now;
            } else if (now - m_aa_t > 3.0) ah_end("ARM_FAILED");
            return;
        }
        if (m_aa_state == 2) {
            if (m_dr_seq != m_aa_dr_seq0) {   // a drop: its own end
                if (m_dr_state == DR_DONE) ah_end("HOMED"); else if (m_dr_state == DR_FAIL) ah_end(m_dr_result);
                return;
            }
            if (!m_s6_on && m_s6_seq != m_aa_s6_seq0) ah_end(seek6_result() == r14home::R_OK ? "HOMED" : m_s6_reason);
        }
    }
public:
    long m_sim_home_budget_ms = 27000;   // build 46: the simulated board's walk-home budget (unit tests set it)
private:
    // true: taken (answered).
    bool b46_on(const std::string& c) {
        if (c == "COM:SILENCE?" || c == "COM:HOMEAFTER?") { silence_reply(); return true; }
        if (starts(c, "COM:HOMEAFTER ")) {
            char* e = nullptr; const long v = strtol(c.c_str() + 14, &e, 10);
            if (!e || *e || e == c.c_str() + 14 || !(v == 0 || (v >= 500 && v <= 600000))) { say("COM:ERR invalid command or bounds"); return true; }
            const bool ok = m_phase == 0 || m_phase == 6;
            if (ok) { m_home_after = v; m_home_after_stored = true; }
            say("HOMEAFTER:ok=" + std::string(ok ? "1" : "0") + " ms=" + std::to_string(m_home_after) + " stored=" + (m_home_after_stored ? "1" : "0"));
            if (ok) accept(46); else reject(46);
            return true;
        }
        if (c == "COM:AUTOHOME?") { autohome_reply(); return true; }
        if (starts(c, "COM:AUTOHOME ")) {
            const std::string t = c.substr(13);
            const bool ok_state = m_phase == 0 || m_phase == 6;
            bool ok = true, ram = false; const char* why = "NONE";
            auto bit = [&](const std::string& w, bool& out) { if (w == "0" || w == "1") { out = w == "1"; return true; } return false; };
            if (starts(t, "POWER ")) { bool v; if (!bit(t.substr(6), v)) ok = false; else if (ok_state) m_ah.on_power = v; }
            else if (starts(t, "BOOT ")) { bool v; if (!bit(t.substr(5), v)) ok = false; else if (ok_state) m_ah.at_boot = v; }
            else if (starts(t, "DRY ")) { bool v; if (!bit(t.substr(4), v)) ok = false; else m_ah.dry = v; ram = true; }
            else if (starts(t, "LOAD ")) { const std::string l = t.substr(5); if (l != "unset" && l != "unloaded" && l != "loaded") ok = false; else if (ok_state) m_ah.load = l; }
            else if (t == "CLEAR") { if (ok_state) { const bool d = m_ah.dry; m_ah = SimAh(); m_ah.dry = d; m_ah.far_ = false; m_ah.sim = false; } }
            else if (starts(t, "SIMPOWER ")) { const std::string w = t.substr(9); ram = true; if (w == "OFF") m_ah.sim = false; else { char* e = nullptr; const long m = strtol(w.c_str(), &e, 16); if (!e || *e || m < 0 || m > 63) ok = false; else { m_ah.sim = true; m_ah.sim_mask = int(m); } } }
            else if (starts(t, "PARAMS ")) {
                long v[5] = {}; char fw[8] = {}; const int k = sscanf(t.c_str() + 7, "%ld %ld %ld %ld %ld %7s", &v[0], &v[1], &v[2], &v[3], &v[4], fw);
                if (k < 5 || (k == 6 && strcmp(fw, "FAR"))) ok = false;
                else if (!(v[0] >= 100 && v[0] <= 20000 && v[1] >= 50 && v[1] <= 2000 && v[1] <= v[0] && v[2] >= 1000 && v[2] <= 270000 && v[3] >= 1 && v[3] <= 5 && v[4] >= 5 && v[4] <= 900)) why = "PARAMS_RANGE";
                else if (ok_state) { m_ah.params = true; m_ah.speed = v[0]; m_ah.appr = v[1]; m_ah.travel = v[2]; m_ah.reps = v[3]; m_ah.tmo = v[4]; m_ah.far_ = k == 6; }
            } else ok = false;
            if (!ok) { say("COM:ERR invalid command or bounds"); return true; }
            if (!ram && strcmp(why, "NONE") == 0 && !ok_state) why = "STATE";
            const bool acc = strcmp(why, "NONE") == 0;
            if (acc && !ram) m_ah.stored = true;
            say(std::string("AUTOHOME:set ok=") + (acc ? "1" : "0") + " why=" + why + " (SIMULATED)");
            if (acc) accept(47); else reject(47);
            return true;
        }
        return false;
    }
    // ---- Build 44 (SIMULATION, READ-FROM-CODE t44 R14Commission.cpp COM:CUEMODE / COM:RAWT / COM:TICK?) ----
    int m_mode = 0, m_tick = 500;          // the cue mode held (digested); the run's mode is fixed at the stream's open
    bool m_tick_run = false, m_tick_inner = false;
    int64_t m_rawt_t = 0;                  // the TICK run's frame time on the source clock (the sum of dt_us), for the chain
    uint32_t m_t_rx = 0, m_t_dups = 0, m_t_raw_refused = 0, m_t_last_n = 0; double m_t_first = 0, m_t_last = 0, m_t_gap = 0;
    void tick_reply() {
        const double span = m_t_last - m_t_first;
        char b[400];
        snprintf(b, sizeof(b), "TICK:mode=%d tick_hz=%d pose_hz=250 fixtick=1 run=%d on=%d frames_rx=%lu used=%lu over=0 dups=%lu raw_refused=%lu ticks=0 idle=0 late=0 overruns=0"
                 " lag_max_us=0 lag_mean_us=0 gap_max_us=%ld in_hz_milli=%ld (SIMULATED)", m_mode, m_tick, m_arm, m_tick_run && m_phase == 11 ? 1 : 0, (unsigned long)m_t_rx,
                 (unsigned long)m_t_rx, (unsigned long)m_t_dups, (unsigned long)m_t_raw_refused, long(m_t_gap * 1e6), m_t_rx > 1 && span > 0 ? long(double(m_t_rx - 1) * 1000.0 / span) : 0L);
        say(b);
        say("TICKP:cue_cyc_max=0 cue_cyc_mean=0 cue1_cyc_max=0 primes=0 held=0 bad=0 pose_evals=0 pose_hz_milli=250000 pose_dt_max_us=4000 pose_late=0 pose_lost=0 holds=0 rejoins=0 eng=0 cpu0_pm=-1 cpu1_pm=-1 (SIMULATED)");
    }
    // ---- Build 43 (SIMULATION, READ-FROM-CODE t43 R14Commission.cpp kind 43 / COM:PROFILE? / COM:CUEWASH / prof_frame) ----
    r14::profile::Binding m_pb;
    r14::CueWash m_wash;
    int m_pb_phase = 0;
    bool m_prof_inner = false;
    static int sim_preset(const std::string& n) { static const char* k[5] = {"off", "gentle", "moderate", "aggressive", "race_pro"}; for (int i = 0; i < 5; i++) if (n == k[i]) return i; return 0; }
    // What this board holds, as the canon (the simulation keeps the integers it took; the firmware reads its floats back).
    r14::profile::Canon prof_held() const {
        r14::profile::Canon k;
        k.preset = sim_preset(m_preset); k.gain_milli = int32_t(m_cue_g); k.lim_mpct = int32_t(m_cue_lim); k.in_lp_mhz = int32_t(m_cue_lp); k.hz = int32_t(m_cue_hz);
        for (int i = 0; i < 6; i++) { k.ax_gain_milli[i] = m_cx.gain_milli[i]; k.ax_lp_mhz[i] = m_cx.lp_mhz[i]; }
        if (!m_line_tilt.empty() && m_line_tilt != "COM:TILT OFF") {
            long v[9] = {0, 0, 0, 0, 0, 0, 1000, 1500, 1500};
            sscanf(m_line_tilt.c_str(), "COM:TILT %ld %ld %ld %ld %ld %ld %ld %ld %ld", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]);
            k.tilt[0] = 1; for (int i = 0; i < 9; i++) k.tilt[1 + i] = int32_t(v[i]);
        }
        long u[15] = {20000, 7000, 0, 707, 0, 2, 0, 0, 0, 0, 3000, 3000, 100, 2000, 20000};   // PoseTune defaults (a COM:TUNE left out)
        if (!m_line_tune.empty())
            sscanf(m_line_tune.c_str(), "COM:TUNE %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld", &u[0], &u[1], &u[2], &u[3], &u[4], &u[5], &u[6], &u[7], &u[8], &u[9], &u[10], &u[11], &u[12], &u[13], &u[14]);
        for (int i = 0; i < 15; i++) k.tune[i] = int32_t(u[i]);
        const r14::CueWash w = r14::cuewash::in_force(k.preset, m_wash);
        for (int i = 0; i < 6; i++) { k.wash[i] = w.hp_mhz[i]; k.wash[6 + i] = w.lp_mhz[i]; k.wash[12 + i] = w.gain_milli[i]; k.wash[18 + i] = w.hp_q_milli[i]; k.wash[24 + i] = w.lp_q_milli[i]; }
        for (int i = 0; i < 5; i++) k.wash_tilt[i] = w.tilt[i];
        k.mode[0] = m_mode; k.mode[1] = m_mode ? m_tick : 0;   // build 44 (R14ProfileBoard.h canon_of)
        const int bad = g_sim_prof_corrupt.load();
        if (bad >= 0 && bad < r14::profile::kFields) ++*r14::profile::field_ptr(k, bad);
        return k;
    }
    uint32_t prof_board(uint32_t game) const { return r14::profile::digest(game, prof_held()); }
    void prof_clear(const char* why) { if (m_pb.bound) { m_pb.clear(why); say(std::string("PROFILE:cleared why=") + why + " (SIMULATED)"); } }
    void prof_watch() {
        if (m_phase == m_pb_phase) return;
        const int was = m_pb_phase; m_pb_phase = m_phase;
        if (m_phase == 0) prof_clear(was == 11 ? "RUN_END" : "DISARM");
        else if (m_phase == 6) prof_clear("FAULT");
        else if (m_phase == 9) prof_clear("HELD");
    }
    void cued(uint32_t n, uint32_t tag, bool ok) {
        std::lock_guard<std::mutex> g(g_sim_cued_lock);
        if (g_sim_cued.size() < 200000) { R14SimCued e; e.n = n; e.tag = tag; e.bound = m_pb.bound ? m_pb.game : 0; e.cued = ok; g_sim_cued.push_back(e); }
    }
    // true: handled here (answered, or dropped); false: the board's usual handling follows.
    bool prof_on(const std::string& c) {
        if (c == "COM:PROFILE?") {
            const uint32_t g = m_pb.bound ? m_pb.game : 0; const r14::profile::Canon k = prof_held();
            char t[r14::profile::kTextMax + 64]; const int n = r14::profile::text(g, k, t, sizeof(t));
            const uint32_t b = n < 0 ? 0 : r14::profile::fnv1a32(t, size_t(n));
            char l[460];
            snprintf(l, sizeof(l), "PROFILE:bound=%d token=%lu game=%lu digest=%s board=%s match=%d at_bind=%s cleared=%s gate=1 binds=%lu clears=%lu frames=%lu rej=%lu untagged=%lu wrong=%lu unbound=%lu last_wrong=%lu refusals=%lu last_refusal=%s",
                     m_pb.bound ? 1 : 0, (unsigned long)m_pb.token, (unsigned long)m_pb.game, r14wire::hex8(m_pb.digest).c_str(), r14wire::hex8(b).c_str(), m_pb.bound && m_pb.digest == b ? 1 : 0,
                     r14wire::hex8(m_pb.board_at_bind).c_str(), m_pb.cleared, (unsigned long)m_pb.binds, (unsigned long)m_pb.clears, (unsigned long)m_pb.frames, (unsigned long)m_pb.rej,
                     (unsigned long)m_pb.rej_untagged, (unsigned long)m_pb.rej_wrong, (unsigned long)m_pb.rej_unbound, (unsigned long)m_pb.last_wrong_tag, (unsigned long)m_pb.refusals, m_pb.last_refusal);
            say(l);
            std::string text = n < 0 ? "TOO_LONG" : std::string(t); const size_t w = text.find(" w=");
            say("PROFILE:CANON " + (w == std::string::npos ? text : text.substr(0, w)));
            say("PROFILE:CANONW " + (w == std::string::npos ? std::string("NONE") : text.substr(w + 1)));
            return true;
        }
        if (c == "COM:PROFILE CLEAR") { prof_clear("CLEAR"); accept(43); return true; }
        // Build 44: the fixed-tick cue (a fixtick=1 board only; an older one answers COM:ERR as the real one does).
        if (m_fix && (c == "COM:TICK?" || c == "COM:CUEMODE?")) { tick_reply(); return true; }
        if (m_fix && starts(c, "COM:CUEMODE ")) {
            int mode = -1, hz = 500;
            if (c == "COM:CUEMODE FRAME") mode = 0; else if (c == "COM:CUEMODE TICK 500") { mode = 1; hz = 500; } else if (c == "COM:CUEMODE TICK 250") { mode = 1; hz = 250; }
            else if (m_b46 && c == "COM:CUEMODE PLAY 500") { mode = 2; hz = 500; } else if (m_b46 && c == "COM:CUEMODE PLAY 250") { mode = 2; hz = 250; }   // build 46
            if (mode < 0) { say("COM:ERR invalid command or bounds"); return true; }
            if (m_phase != 0 && m_phase != 6) { reject(12); return true; }
            m_mode = mode; m_tick = hz; prof_clear("CHANGED_AFTER_BIND"); accept(12);
            return true;
        }
        if (m_fix && starts(c, "COM:RAWT ")) {
            // COM:RAWT token arm dt_us n s0..s5 [tag]: a TICK run only; then as a tagged COM:RAW of that sample (time-based hold).
            unsigned long tk = 0, a = 0, dt = 0, n = 0, tag = 0; long v[6] = {};
            const int k = sscanf(c.c_str(), "COM:RAWT %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld %lu", &tk, &a, &dt, &n, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &tag);   // no %n: MSVC refuses it (invalid parameter)
            if (k < 10 || dt < 1000 || dt > 20000 || n == 0) { say("COM:ERR invalid command or bounds"); return true; }
            if (!(m_phase == 11 && m_tick_run)) { reject(11); return true; }
            if (m_t_rx && n <= m_t_last_n && R14Link::qpcSeconds() - m_t_last <= 0.1) { m_t_dups++; return true; }
            char raw[220]; snprintf(raw, sizeof(raw), "COM:RAW %lu %lu 10 %lu %ld %ld %ld %ld %ld %ld", tk, a, n, v[0], v[1], v[2], v[3], v[4], v[5]);
            std::string r = raw; if (k == 11) r += " " + std::to_string(tag);
            const double t = R14Link::qpcSeconds();
            if (m_t_rx) { if (t - m_t_last > m_t_gap) m_t_gap = t - m_t_last; } else m_t_first = t;
            m_t_last = t; m_t_last_n = uint32_t(n); m_t_rx++; m_rawt_t += int64_t(m_t_rx > 1 ? dt : 0);   // the source clock (dt_us)
            m_tick_inner = true; const bool h = prof_on(r); m_tick_inner = false;
            if (!h) on(r);
            return true;
        }
        if (m_fix && m_tick_run && !m_tick_inner && m_phase == 11 && starts(c, "COM:RAW ")) { m_t_raw_refused++; reject(11); return true; }
        if (starts(c, "COM:PROFILE ")) {
            uint32_t tk = 0, g = 0, d = 0;
            if (!r14::profile::parse_bind(c.c_str() + 12, tk, g, d)) { say("COM:ERR invalid command or bounds"); return true; }
            const bool ok = m_phase == 0;
            const uint32_t b = prof_board(g);
            if (ok) { m_pb.bind(tk, g, d, b); m_pb_phase = m_phase; }
            say("PROFILE:bind ok=" + std::string(ok ? "1" : "0") + " token=" + std::to_string(tk) + " game=" + std::to_string(g) + " digest=" + r14wire::hex8(d) +
                " board=" + r14wire::hex8(b) + " match=" + (ok && b == d ? "1" : "0") + " phase=" + std::to_string(m_phase));
            if (ok) accept(43); else reject(43);
            return true;
        }
        if (c == "COM:CUEWASH?") {
            const r14::CueWash w = r14::cuewash::in_force(sim_preset(m_preset), m_wash);
            auto l6 = [](const int32_t* v) { std::string s; for (int i = 0; i < 6; i++) s += (i ? "," : "") + std::to_string(v[i]); return s; };
            say("WASH:set=" + std::string(m_wash.set ? "1" : "0") + " preset=" + m_preset + " hp=" + l6(w.hp_mhz) + " lp=" + l6(w.lp_mhz) + " gain=" + l6(w.gain_milli) +
                " hpq=" + l6(w.hp_q_milli) + " lpq=" + l6(w.lp_q_milli) + " tilt=" + std::to_string(w.tilt[0]) + "," + std::to_string(w.tilt[1]) + "," + std::to_string(w.tilt[2]) + "," +
                std::to_string(w.tilt[3]) + "," + std::to_string(w.tilt[4]));
            return true;
        }
        if (starts(c, "COM:CUEWASH ")) {
            r14::cuewash::Req q;
            if (!r14::cuewash::parse(c.c_str() + 12, q)) { say("COM:ERR invalid command or bounds"); return true; }
            if (m_phase != 0 && m_phase != 6) { reject(12); return true; }
            r14::CueWash w = m_wash; r14::cuewash::take(sim_preset(m_preset), w, q);
            if (!w.valid(int(m_cue_hz))) { reject(12); return true; }
            m_wash = w; prof_clear("CHANGED_AFTER_BIND"); accept(12);
            return true;
        }
        if (starts(c, "MCA:preset:")) { m_wash = r14::CueWash(); prof_clear("CHANGED_AFTER_BIND"); return false; }   // a preset drops an override
        if (starts(c, "COM:CUE ") || starts(c, "COM:TUNE ") || starts(c, "COM:TILT ") || starts(c, "COM:CUEAX ")) { prof_clear("CHANGED_AFTER_BIND"); return false; }
        if (c == "COM:STOP") { prof_clear("STOP"); return false; }
        if (starts(c, "COM:STREAM LIVE ")) {
            const bool dry = starts(c, "COM:STREAM LIVE DRY ");
            unsigned long tk = 0, a = 0, src = 0;
            const int n = dry ? sscanf(c.c_str(), "COM:STREAM LIVE DRY %lu %lu", &tk, &src) : sscanf(c.c_str(), "COM:STREAM LIVE %lu %lu %lu", &tk, &a, &src);
            if (n != (dry ? 2 : 3) || src != 1) return false;
            if (const char* why = m_pb.stream_refusal(uint32_t(tk), m_pb.bound ? prof_board(m_pb.game) : 0)) {
                m_pb.refuse(why);
                say(std::string("PROFILE:REFUSED reason=") + why + " bound=" + (m_pb.bound ? "1" : "0") + " game=" + std::to_string(m_pb.game) + " cleared=" + m_pb.cleared + " (SIMULATED)");
                reject(dry ? 24 : 23);
                return true;
            }
            // Build 44: the run's cue mode is the one held at its open (a TICK run takes COM:RAWT only).
            m_tick_run = m_fix && m_mode >= 1;   /* build 46: TICK or PLAY */ m_t_rx = m_t_dups = m_t_raw_refused = m_t_last_n = 0; m_t_first = m_t_last = m_t_gap = 0; m_rawt_t = 0;
            return false;
        }
        if (starts(c, "COM:RAW ")) {
            std::vector<std::string> w; size_t i = 0;
            while (i < c.size()) { size_t j = c.find(' ', i); if (j == std::string::npos) j = c.size(); if (j > i) w.push_back(c.substr(i, j - i)); i = j + 1; }
            uint32_t tag = 0; std::string bare = c;
            if (w.size() == 12) {   // COM:RAW token arm interval n s0..s5 tag
                const long long t = atoll(w[11].c_str());
                if (!r14::profile::tag_ok(t < 0 || t > 0xffffffffLL ? 0u : uint32_t(t))) { say("COM:ERR invalid command or bounds"); return true; }
                tag = uint32_t(t); bare = c.substr(0, c.rfind(' '));
            } else if (w.size() != 11) { say("COM:ERR invalid command or bounds"); return true; }
            const uint32_t n = uint32_t(atol(w[4].c_str()));
            if (m_phase == 11) {
                const bool ok = m_pb.frame(tag);
                cued(n, tag, ok);
                if (!ok) return true;   // dropped silently (missing data, the board holds)
            }
            m_prof_inner = true; on(bare); m_prof_inner = false;   // the frame without its tag to the board's usual handling
            return true;
        }
        return false;
    }
    // APP35, build 35 (SIMULATION, READ-FROM-CODE t35 063aab6 R14Commission.cpp:1284-1300, 1935-1961): COM:CUEAX through the
    // firmware's own parser and store (R14CueAxes.h); set / RESET between runs (not in a run), SAVE at phase 0 only.
    r14::CueAxes m_cx, m_cx_saved; int m_cx_stored = r14::cueax::NONE;
    long m_cue_g = 1000, m_cue_lim = 100000, m_cue_lp = 0, m_cue_hz = 100; bool m_cue_set = false; std::string m_preset = "moderate";
    void cueax(const std::string& c) {
        if (c == "COM:CUEAX?") {
            long e[6]; for (int i = 0; i < 6; ++i) e[i] = lroundf(m_cx.lp_hz(i, float(m_cue_lp) / 1000.0f) * 1000);
            char b[460];
            snprintf(b, sizeof(b), "CUEAX:gain_milli=%ld,%ld,%ld,%ld,%ld,%ld lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld in_lp_mhz=%ld default=%d"
                     " stored=%s saved_gain_milli=%ld,%ld,%ld,%ld,%ld,%ld saved_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld",
                     (long)m_cx.gain_milli[0], (long)m_cx.gain_milli[1], (long)m_cx.gain_milli[2], (long)m_cx.gain_milli[3], (long)m_cx.gain_milli[4], (long)m_cx.gain_milli[5],
                     (long)m_cx.lp_mhz[0], (long)m_cx.lp_mhz[1], (long)m_cx.lp_mhz[2], (long)m_cx.lp_mhz[3], (long)m_cx.lp_mhz[4], (long)m_cx.lp_mhz[5],
                     e[0], e[1], e[2], e[3], e[4], e[5], m_cue_lp, m_cx.is_default() ? 1 : 0, r14::cueax::stored_name(m_cx_stored),
                     (long)m_cx_saved.gain_milli[0], (long)m_cx_saved.gain_milli[1], (long)m_cx_saved.gain_milli[2], (long)m_cx_saved.gain_milli[3], (long)m_cx_saved.gain_milli[4], (long)m_cx_saved.gain_milli[5],
                     (long)m_cx_saved.lp_mhz[0], (long)m_cx_saved.lp_mhz[1], (long)m_cx_saved.lp_mhz[2], (long)m_cx_saved.lp_mhz[3], (long)m_cx_saved.lp_mhz[4], (long)m_cx_saved.lp_mhz[5]);
            say(b); return;
        }
        const char* q = c.c_str() + 10;
        const bool active = m_phase != 0 && m_phase != 6;
        if (!strcmp(q, "SAVE")) {
            bool ok = m_phase == 0;
            if (ok) {
                std::lock_guard<std::mutex> g(g_sim_nvs_lock);
                ok = r14::cueax::save(sim_nvs_set, m_cx);
                if (ok) { m_cx_stored = r14::cueax::OK; m_cx_saved = m_cx; } else m_cx_stored = r14::cueax::BAD;   // a write was tried
            }
            say(std::string("CUEAX:saved=") + (ok ? "1" : "0") + " stored=" + r14::cueax::stored_name(m_cx_stored));
            if (ok) accept(12); else reject(12);
            return;
        }
        if (!strcmp(q, "RESET")) { if (active) { reject(12); return; } m_cx = r14::CueAxes(); accept(12); return; }
        int a = -1; int32_t g = 0, lp = 0;
        if (!r14::cueax::parse_set(q, a, g, lp)) { say("COM:ERR invalid command or bounds"); return; }
        if (active) { reject(12); return; }
        if (a != g_sim_cueax_ignore) { m_cx.gain_milli[a] = g; m_cx.lp_mhz[a] = lp; }
        accept(12);
    }
    bool cx_build() const { return m_build == 35 || m_build == 36 || m_build == 37; }   // APP37: 37 keeps 36
    // APP36, build 36 (SIMULATION, READ-FROM-CODE t36 d58013f R14Commission.cpp:1322-1340, 1996-2107 and R14CueLive.h): the
    // envelope through the firmware's own parser / apply / store; COM:CUELIVE through its refusal() into the board's own CueStage
    // (with its glide), run on the COM:RAW frames by tune::LiveChain together with the pose stage, the IK and LiveGen6, so the
    // LIVEM: window (lag, spread, peaks, n500) is the board's code on the real frames. The divergence ceiling ends the run
    // LIVE_DIVERGENCE as on the board. gen_max_us / cue_us / ik_max are timings of the ESP: 0 here.
    r14::cuelive::Env m_env, m_env_saved; int m_env_stored = r14::cueax::NONE;
    std::string m_line_cue, m_line_tune, m_line_tilt;
    int m_css = 0;
    tune::LiveChain m_chain; bool m_chain_on = false; std::string m_chain_err;
    r14::cuelive::Arm m_lv_arm; r14::cuelive::Want m_lv_want;
    uint32_t m_lv_seq = 0, m_lv_merged = 0, m_lv_refused = 0, m_lv_applied = 0, m_lv_at_n = 0, m_live_runs = 0, m_lv_slot_seq = 0;
    bool m_lv_slot = false; r14::CueLiveValues m_lv_slot_v; std::string m_lv_last = "-";
    uint32_t m_lm_seq = 0, m_lm_frames = 0, m_lm_soft = 0, m_lm_held = 0, m_last_n = 0; double m_lm_t = 0, m_t_run = 0;
    int32_t m_run_div = 0;
    tune::RigModel rig_now() const {
        tune::RigModel r;
        r.apply_line("MCA:preset:" + m_preset, tune::Tag::LOG);
        // The board's own all-axis fields (its boot values until a COM:CUE came), not the model's defaults.
        r.apply_line(!m_line_cue.empty() ? m_line_cue : "COM:CUE " + std::to_string(m_cue_g) + " " + std::to_string(m_cue_lim) + " " + std::to_string(m_cue_lp) + " " + std::to_string(m_cue_hz), tune::Tag::LOG);
        if (!m_line_tune.empty()) r.apply_line(m_line_tune, tune::Tag::LOG);
        if (!m_line_tilt.empty()) r.apply_line(m_line_tilt, tune::Tag::LOG);
        for (int i = 0; i < 6; ++i) { r.cueax_gain_milli[i] = m_cx.gain_milli[i]; r.cueax_lp_mhz[i] = m_cx.lp_mhz[i]; }
        r.wash = m_wash;   // build 43: COM:CUEWASH (unset: the preset's table)
        if (m_fix) { r.cue_mode = m_mode; r.tick_hz = m_tick; }   // build 44: COM:CUEMODE
        r.gear = m_gear; r.limit_deg = float(m_limit_md) / 1000.0f;
        // 48-gov: the governor setting the board holds (COM:GOV), for the chain model
        r.gov_on = m_gov.on; r.gov_use_pm = m_gov.use_pm; r.gov_rise = m_gov.rise; r.gov_tau_ms = m_gov.tau_ms; r.gov_edge_md = m_gov.edge_md;
        r.gov_vmax = m_gov.vmax; r.gov_per_us = m_gov.per_us; for (int i = 0; i < 6; ++i) r.gov_groups[i] = m_gov.groups[i];
        return r;
    }
    r14::CueTune arm_tune() const { r14::CueTune t; if (m_chain_on) return m_chain.cue_tune(); tune::cue_tune_of(rig_now(), t); return t; }
    bool streaming() const { return m_phase == 11 && !m_stopping && !m_homing && m_chain_on; }
    void chain_start(const std::string& c, double now) {
        std::vector<std::string> w; size_t i = 0;
        while (i < c.size()) { size_t j = c.find(' ', i); if (j == std::string::npos) j = c.size(); if (j > i) w.push_back(c.substr(i, j - i)); i = j + 1; }
        const size_t o = (w.size() > 2 && w[2] == "DRY") ? 1 : 0;   // COM:STREAM LIVE [DRY] token arm src limit vmax w20 acc w100 stale max_s axes div canary win
        auto at = [&](size_t k) { return w.size() > k + o ? atol(w[k + o].c_str()) : 0L; };
        tune::ChainLane L; L.limit = int32_t(at(5)); L.vmax = int32_t(at(6)); L.w20 = int32_t(at(7)); L.acc = int32_t(at(8)); L.w100 = int32_t(at(9));
        L.stale_ms = int32_t(at(10)); L.div_max = int32_t(at(13)); L.win = int32_t(at(15)); L.css = m_css;
        L.cap_w20 = m_lc_w20; L.cap_acc = m_lc_acc; L.cap_w100 = m_lc_w100;
        m_chain_err.clear();
        m_chain_on = m_chain.start(rig_now(), L, m_chain_err);
        m_lv_arm = r14::cuelive::arm_of(m_chain.cue_tune()); m_lv_want = r14::cuelive::want_of(m_lv_arm);
        m_lv_slot = false; m_lv_applied = m_lv_at_n = 0; ++m_live_runs; m_run_div = L.div_max;
        m_lm_frames = m_lm_soft = m_lm_held = 0; m_lm_t = 0; m_t_run = now; m_last_n = 0;
        if (!m_chain_on) say("SIM:chain refused " + m_chain_err + " (SIMULATED)");
    }
    void chain_frame(const std::string& c, double now) {
        if (!m_chain_on) return;
        unsigned long tok = 0, arm = 0, iv = 0, n = 0; long v[6] = {};
        if (sscanf(c.c_str(), "COM:RAW %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld", &tok, &arm, &iv, &n, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 10) return;
        // The pose task takes the console's slot once, before this frame's step (firmware live_cue()).
        if (m_lv_slot) { m_chain.live_set(m_lv_slot_v); m_lv_applied = m_lv_slot_seq; m_lv_at_n = uint32_t(n); m_lv_slot = false; }
        int32_t x[6]; for (int i = 0; i < 6; ++i) x[i] = int32_t(v[i]);
        if (m_chain.tick_mode()) m_chain.frame_at(m_rawt_t, x); else m_chain.frame(uint32_t(n), x);   // build 44: a TICK run by time
        m_last_n = uint32_t(n);
        {   // r14_sim_chain_probe (the engine's motion test): what the chain made of this frame
            float p[6]; int64_t c[6]; int32_t w = 0; int64_t tu = 0; m_chain.probe(p, c, w, tu);
            std::lock_guard<std::mutex> g(g_sim_probe_lock);
            g_sim_probe_on = true; ++g_sim_probe.frames; g_sim_probe.window = w; g_sim_probe.t_us = tu;
            for (int i = 0; i < 6; ++i) { g_sim_probe.pose[i] = p[i]; g_sim_probe.counts[i] = c[i]; }
        }
        if (m_chain.div_end() && !m_stopping) { m_stopping = true; m_t_stop = now; m_end = "LIVE_DIVERGENCE"; }
    }
    void cueenv(const std::string& c) {
        const r14::cuelive::Env& e = m_env;
        if (c == "COM:CUEENV?") {
            char b[460];
            snprintf(b, sizeof(b), "CUEENV:set=%d stored=%s gain=%ld,%ld lim=%ld,%ld ax_gain_max=%ld,%ld,%ld,%ld,%ld,%ld ax_lp_min=%ld,%ld,%ld,%ld,%ld,%ld ax_lp_max=%ld,%ld,%ld,%ld,%ld,%ld"
                     " tilt_k_max=%ld saved_equal=%d", e.set ? 1 : 0, r14::cueax::stored_name(m_env_stored), (long)e.gain_min, (long)e.gain_max, (long)e.lim_min, (long)e.lim_max,
                     (long)e.ax_gain_max[0], (long)e.ax_gain_max[1], (long)e.ax_gain_max[2], (long)e.ax_gain_max[3], (long)e.ax_gain_max[4], (long)e.ax_gain_max[5],
                     (long)e.ax_lp_min[0], (long)e.ax_lp_min[1], (long)e.ax_lp_min[2], (long)e.ax_lp_min[3], (long)e.ax_lp_min[4], (long)e.ax_lp_min[5],
                     (long)e.ax_lp_max[0], (long)e.ax_lp_max[1], (long)e.ax_lp_max[2], (long)e.ax_lp_max[3], (long)e.ax_lp_max[4], (long)e.ax_lp_max[5],
                     (long)e.tilt_k_max, m_env == m_env_saved ? 1 : 0);
            say(b); return;
        }
        r14::cuelive::EnvReq q;
        if (!r14::cuelive::parse_env(c.c_str() + 11, q)) { say("COM:ERR invalid command or bounds"); return; }
        const bool active = m_phase != 0 && m_phase != 6;
        if (q.op == r14::cuelive::E_SAVE) {
            bool ok = false;
            if (!active && m_phase == 0) {
                std::lock_guard<std::mutex> g(g_sim_nvs_lock);
                ok = r14::cuelive::env_save(sim_nvs_set, m_env);
                if (ok) { m_env_stored = m_env.set ? r14::cueax::OK : r14::cueax::NONE; m_env_saved = m_env; } else m_env_stored = r14::cueax::BAD;
            }
            say(std::string("CUEENV:saved=") + (ok ? "1" : "0") + " stored=" + r14::cueax::stored_name(m_env_stored));
            if (ok) accept(12); else reject(12);
            return;
        }
        r14::cuelive::Env n = m_env;
        if (active || !r14::cuelive::apply_env(n, q)) { reject(12); return; }
        m_env = n; accept(12);
    }
    void cuelive(const std::string& c) {
        const bool query = c == "COM:CUELIVE?";
        r14::cuelive::Req q;
        if (!query && (c.size() < 12 || c[11] != ' ' || !r14::cuelive::parse(c.c_str() + 12, q))) { say("COM:ERR invalid command or bounds"); return; }
        const bool on = streaming();
        const r14::cuelive::Arm arm = on ? m_lv_arm : r14::cuelive::arm_of(arm_tune());
        if (query) {
            const r14::cuelive::Want w = on ? m_lv_want : r14::cuelive::want_of(arm);
            const r14::CueLiveValues n = on && m_chain.live_on() ? m_chain.live_now() : arm.v;
            const bool sl = on && m_chain.live_slewing();
            char b[460];
            snprintf(b, sizeof(b), "CUELIVE:run=%d live_run=%lu seq=%lu merged=%lu applied=%lu@%lu slewing=%d gain_milli=%ld/%ld/%ld lim_mpct=%ld/%ld/%ld"
                     " in_lp_mhz=%ld/%ld/%ld tilt_k_milli=%ld,%ld/%ld,%ld/%ld,%ld refused=%lu last=%s",
                     on ? 1 : 0, (unsigned long)m_live_runs, (unsigned long)m_lv_seq, (unsigned long)m_lv_merged, (unsigned long)(on ? m_lv_applied : 0), (unsigned long)(on ? m_lv_at_n : 0), sl ? 1 : 0,
                     (long)n.gain_milli, (long)w.v.gain_milli, (long)arm.v.gain_milli, (long)n.lim_mpct, (long)w.v.lim_mpct, (long)arm.v.lim_mpct,
                     (long)n.in_lp_mhz, (long)w.v.in_lp_mhz, (long)arm.v.in_lp_mhz, (long)n.k_surge_milli, (long)n.k_sway_milli, (long)w.v.k_surge_milli, (long)w.v.k_sway_milli,
                     (long)arm.v.k_surge_milli, (long)arm.v.k_sway_milli, (unsigned long)m_lv_refused, m_lv_last.c_str());
            say(b);
            const int32_t* g0 = n.ax_gain_milli; const int32_t* g1 = w.v.ax_gain_milli; const int32_t* l0 = n.ax_lp_mhz; const int32_t* l1 = w.v.ax_lp_mhz;
            const int32_t* g2 = arm.v.ax_gain_milli; const int32_t* l2 = arm.v.ax_lp_mhz;
            snprintf(b, sizeof(b), "CUELIVE:AX gain_milli=%ld,%ld,%ld,%ld,%ld,%ld/%ld,%ld,%ld,%ld,%ld,%ld eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld/%ld,%ld,%ld,%ld,%ld,%ld"
                     " arm_gain_milli=%ld,%ld,%ld,%ld,%ld,%ld arm_eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld follow=%d%d%d%d%d%d",
                     (long)g0[0], (long)g0[1], (long)g0[2], (long)g0[3], (long)g0[4], (long)g0[5], (long)g1[0], (long)g1[1], (long)g1[2], (long)g1[3], (long)g1[4], (long)g1[5],
                     (long)l0[0], (long)l0[1], (long)l0[2], (long)l0[3], (long)l0[4], (long)l0[5], (long)l1[0], (long)l1[1], (long)l1[2], (long)l1[3], (long)l1[4], (long)l1[5],
                     (long)g2[0], (long)g2[1], (long)g2[2], (long)g2[3], (long)g2[4], (long)g2[5], (long)l2[0], (long)l2[1], (long)l2[2], (long)l2[3], (long)l2[4], (long)l2[5],
                     w.follow[0] ? 1 : 0, w.follow[1] ? 1 : 0, w.follow[2] ? 1 : 0, w.follow[3] ? 1 : 0, w.follow[4] ? 1 : 0, w.follow[5] ? 1 : 0);
            say(b);
            return;
        }
        const char* why = nullptr;
        r14::cuelive::Want nw;
        if (!on) why = "NOT_STREAMING";
        else if (!g_sim_cuelive_force.empty()) why = g_sim_cuelive_force.c_str();
        else why = r14::cuelive::refusal(m_env, m_lv_arm, m_lv_want, q, nw);
        if (why) { ++m_lv_refused; m_lv_last = why; say(std::string("CUELIVE:refused why=") + why + " seq=" + std::to_string(m_lv_seq)); return; }
        m_lv_want = nw;
        if (!++m_lv_seq) ++m_lv_seq;
        if (m_lv_slot) ++m_lv_merged;   // replaced before the pose task took it
        m_lv_slot = true; m_lv_slot_seq = m_lv_seq; m_lv_slot_v = nw.v;
        say("CUELIVE:ok seq=" + std::to_string(m_lv_seq));
    }
    void livem() {
        const bool on = m_phase == 11 && m_chain_on;
        const double now = R14Link::qpcSeconds();
        tune::ChainWindow w; if (m_chain_on) w = m_chain.take_window();
        const uint32_t fr = m_chain_on ? m_chain.cue_frames() : 0, so = m_chain_on ? m_chain.cue_soft() : 0, he = m_chain_on ? m_chain.cue_held() : 0;
        if (fr < m_lm_frames) m_lm_frames = m_lm_soft = m_lm_held = 0;
        const long win_ms = m_lm_t > 0 ? long((now - m_lm_t) * 1000.0) : 0;
        ++m_lm_seq;
        const int32_t g = m_chain_on ? (m_chain.live_on() ? m_chain.live_now().gain_milli : m_chain.live_arm().gain_milli) : int32_t(m_cue_g);
        char b[460];
        snprintf(b, sizeof(b), "LIVEM:run=%d live_run=%lu seq=%lu run_ms=%lu win_ms=%lu n=%lu frames=%lu err=%ld,%ld,%ld,%ld,%ld,%ld div=%ld,%ld,%ld peak=%ld,%ld,%ld,%ld,%ld,%ld"
                 " blocks=%lu n500=%lu stale=%lu clip=0 soft=%lu held=%lu gen_max_us=0 cue_us=0,0 ik_max=0 live=%lu@%lu gain_milli=%ld slewing=%d (SIMULATED)",
                 on ? 1 : 0, (unsigned long)m_live_runs, (unsigned long)m_lm_seq, (unsigned long)(on ? (now - m_t_run) * 1000.0 : 0), (unsigned long)win_ms, (unsigned long)m_last_n,
                 (unsigned long)(fr - m_lm_frames), (long)w.err[0], (long)w.err[1], (long)w.err[2], (long)w.err[3], (long)w.err[4], (long)w.err[5],
                 (long)w.div, (long)(m_chain_on ? m_chain.div_peak() : 0), (long)m_run_div, (long)w.peak[0], (long)w.peak[1], (long)w.peak[2], (long)w.peak[3], (long)w.peak[4], (long)w.peak[5],
                 (unsigned long)w.blocks, (unsigned long)w.n500, (unsigned long)w.stale, (unsigned long)(so - m_lm_soft), (unsigned long)(he - m_lm_held),
                 (unsigned long)m_lv_applied, (unsigned long)m_lv_at_n, (long)g, on && m_chain_on && m_chain.live_slewing() ? 1 : 0);
        say(b);
        m_lm_frames = fr; m_lm_soft = so; m_lm_held = he; m_lm_t = now;
    }
    // g32b (REVIEW32b R3): the window field (the 12th after LIVE, 0 = not given) of the last COM:STREAM LIVE taken.
    long long m_live_win = 0;
    int m_lc_w20 = 3900, m_lc_acc = 7800, m_lc_w100 = 3900;   // build 33 (SIMULATED): the board's COM:LIVECFG
    static long long live_win_of(const std::string& c) {
        std::vector<std::string> w; size_t i = 0;
        while (i < c.size()) { size_t j = c.find(' ', i); if (j == std::string::npos) j = c.size(); if (j > i) w.push_back(c.substr(i, j - i)); i = j + 1; }
        const size_t k = (w.size() > 2 && w[2] == "DRY") ? 16 : 15;   // COM:STREAM LIVE [DRY] token arm src limit vmax w20 acc w100 stale max_s axes div canary win
        return w.size() > k ? atoll(w[k].c_str()) : 0;
    }
    bool m_ref_lost = false; uint64_t m_run_raw = 0;   // g31b: COM:STOP in a run drops the reference; COM:RAW of this run
    // ── APP37, build 37 (SIMULATION): the homing seek and the home calibration through the firmware's own code (r14fw/R14Homing.h:
    // parse_tail, make_params, Seeker, parse_cal, apply_cal, load, save), with the board-side rules of t37 mirrored
    // (READ-FROM-CODE R14CommissionModel.h seek_start / seek_tick / fault, R14Commission.cpp kinds 31 / 32 and the COM:SEEK? /
    // COM:HOMECAL? / SEEK:END printers): make_params first, then the state (else STATE); a result that faults (result_faults) ends
    // in a latched FAULT in place (phase 6, the reference dropped, SEEK_<result>); START_OPEN moved nothing (phase OFF, the
    // reference kept); the hard search bound (bound + 16 counts) behind the seeker's own. Each arm follows the seek's target exactly
    // (pos = target at every 1 ms step); its Hall sensor is the R14SimHall model (r14_sim_hall_set). The store is the process NVS
    // of the cueax / cueenv sims (keys hm_*).
    int32_t m_ax_pos[6] = {};          // counts from the newest reference (at the gear in force)
    double m_ax_ref[6] = {};           // the arm's physical angle (deg, the R14SimHall frame) at count 0
    int m_mask = 1, m_homed = 0;       // the newest COM:REF mask; the axes re-zeroed at the sensor since
    r14home::Cal m_hcal, m_hcal_saved; int m_hcal_stored = r14home::NONE;
    r14home::Seeker m_sk; bool m_sk_on = false; uint64_t m_sk_us = 0; double m_sk_wall0 = 0; uint32_t m_sk_seq = 0;
    std::string m_sk_reason = "NONE"; int m_sk_axis = -1;
    bool m_hall_open[6] = {}; int32_t m_hall_jit[6] = {}; uint32_t m_lcg = 0x2545F491u;
    bool hm_build() const { return m_build >= 37; }
    bool hm_active() const { return (m_phase >= 1 && m_phase <= 5) || m_phase == 7 || m_phase == 8 || m_phase == 10 || m_phase == 11 || m_phase == r14wire::kSeekPhase || m_phase == r14wire::kSeek6Phase; }
    double cpd() const { return 500000.0 / 360.0 / (m_gear == 1 ? 1.0 : 2.0); }
    double phys(int i) const { return m_ax_ref[i] + double(m_ax_pos[i]) / cpd(); }
    bool at_rest() const { for (int i = 0; i < 6; ++i) if (m_ax_pos[i]) return false; return true; }
    std::string pos_csv() const { std::string o; for (int i = 0; i < 6; ++i) o += (i ? "," : "") + std::to_string((long)m_ax_pos[i]); return o; }
    static R14SimHall hall_cfg(int i) { std::lock_guard<std::mutex> g(g_sim_hall_lock); return g_sim_hall[i]; }
    // NPN normally closed: closed (1, LED on) away from the magnet, open (0) inside its zone; the zone widens by the hysteresis
    // while open; each new opening edge moves by the jitter (pseudo-random, -j..+j counts).
    bool hall_closed(int i, const R14SimHall& h) {
        if (h.fault == R14_SIM_HALL_STUCK_OPEN) return false;
        if (h.fault == R14_SIM_HALL_STUCK_CLOSED || h.fault == R14_SIM_HALL_NO_MAGNET) return true;
        const double d = std::fabs(phys(i) - h.center_deg), half = h.width_deg / 2.0;
        if (m_hall_open[i]) {
            if (d > half + h.hyst_deg) {
                m_hall_open[i] = false;
                m_lcg = m_lcg * 1103515245u + 12345u;
                m_hall_jit[i] = h.jitter_counts > 0 ? int32_t((m_lcg >> 8) % uint32_t(2 * h.jitter_counts + 1)) - h.jitter_counts : 0;
            }
        } else if (d <= half + double(m_hall_jit[i]) / cpd()) m_hall_open[i] = true;
        return !m_hall_open[i];
    }
    int hall_mask() {
        if (!g_sim_field.load()) return 0;   // the sensors are powered only while the field is on
        int m = 0;
        for (int i = 0; i < 6; ++i) if (hall_closed(i, hall_cfg(i))) m |= 1 << i;
        return m;
    }
    void r14_status() {
        char b[320];
        // APP39b: field_fault=1 whenever the field is off (the e-fuse flag, t39 R14BoardIo.h:76; the plant model: fault = !field);
        // pulse enable / torque on while the board drives the motors (armed and after), as the PCB reports them.
        const bool f = g_sim_field.load();
        const int drive = (m_phase == 4 || m_phase == 5 || m_phase == 7 || m_phase == 8 || m_phase == 10 || m_phase == 11 || m_sk_on || m_s6_on) ? 1 : 0;
        snprintf(b, sizeof(b), "R14:iox=1 adc=1 fresh=1 hall_nc=0x%02x alarms=0x%02x field_good_local=%d field_fault=%d pulse_enable=%d torque_q_all=%d vcc5_mv=5012 motion_qualified=0 (SIMULATED)",
                 hall_mask(), g_sim_alarm.load() & 63, f ? 1 : 0, f ? 0 : 1, drive, drive);
        say(b);
    }
    std::string edges_csv() const { std::string o; for (int i = 0; i < m_sk.n; ++i) o += (i ? "," : "") + std::to_string((long)m_sk.edges[i]); return o.empty() ? "-" : o; }
    void seek_end_say() {
        const int a = m_sk_axis;
        const int rebased = a >= 0 && ((m_homed >> a) & 1) && m_sk.p.mode == 1 && m_sk.result == r14home::R_OK ? 1 : 0;
        char b[400];
        snprintf(b, sizeof(b), "SEEK:END seq=%lu result=%s axis=%d edge=%ld spread=%ld edges=%s home=%ld rebased=%d peak=%ld reason=%s (SIMULATED)", (unsigned long)m_sk_seq,
                 r14home::result_name(m_sk.result), a, (long)m_sk.edge, (long)m_sk.spread, edges_csv().c_str(), (long)m_sk.home, rebased, (long)m_sk.peak, m_sk_reason.c_str());
        say(b);
    }
    void seek_status_say() {
        const r14home::Seeker& k = m_sk; const int a = m_sk_axis;
        char b[520];
        snprintf(b, sizeof(b), "SEEK:seq=%lu state=%s result=%s axis=%d dir=%d mode=%d far=%d down=%d reps=%d n=%d coarse=%ld edges=%s edge=%ld spread=%ld home=%ld pos=%ld target=%ld "
                 "peak=%ld hall=0x%02x homed=0x%02x travel=%ld max_steps=%ld bound=%ld speed=%ld approach=%ld reason=%s (SIMULATED)",
                 (unsigned long)m_sk_seq, r14home::stage_name(k.stage), r14home::result_name(k.result), a, k.p.dir, k.p.mode, k.p.beyond ? 1 : 0, k.p.down ? 1 : 0, k.p.reps, k.n,
                 (long)k.coarse, edges_csv().c_str(), (long)k.edge, (long)k.spread, (long)k.home, a >= 0 ? (long)m_ax_pos[a] : 0L, a >= 0 ? (long)m_ax_pos[a] : 0L, (long)k.peak,
                 hall_mask(), m_homed, (long)k.p.travel, (long)k.p.max_steps, (long)k.p.bound, (long)k.p.speed, (long)k.p.approach, m_sk_reason.c_str());
        std::string l = b;
        if (h40()) { const size_t at = l.rfind(" (SIMULATED)"); l.insert(at == std::string::npos ? l.size() : at, " keep_ms=0"); }   // APP40: after reason= (t40)
        say(l);
    }
    // Model::fault: the seek in hand ends with it (result FAULT, stage DONE), phase FAULT, the reference dropped. Stops in place.
    void seek_fault(const char* why) {
        if (m_sk.stage != r14home::DONE) { m_sk.result = r14home::R_FAULT; m_sk.stage = r14home::DONE; }
        m_sk_on = false; m_sk_reason = why;
        m_phase = 6; m_reason = why; m_ref_lost = true;
        seek_end_say();
    }
    void seek_done() {
        const int a = m_sk_axis;
        m_sk_on = false;
        if (r14home::result_faults(m_sk.result)) {   // stopped in place: a latched fault named by the result
            const char* w = r14wire::seek_fault_reason(m_sk.result);
            m_sk_reason = w; m_phase = 6; m_reason = w; m_ref_lost = true;
        } else {
            m_phase = 0;
            if (m_sk.result == r14home::R_START_OPEN) m_sk_reason = "SEEK_START_OPEN_NO_MOTION";
            else if (m_sk.p.mode == 1) { m_ax_ref[a] = phys(a); m_ax_pos[a] = 0; m_homed |= 1 << a; m_sk_reason = "SEEK_SENSOR_REFERENCE_SET"; }   // re-zeroed at home
            else m_sk_reason = "SEEK_DONE_REFERENCE_KEPT";
            m_reason = m_sk_reason;
        }
        seek_end_say();
    }
    void seek_tick(double now) {
        const uint64_t wall = uint64_t((now - m_sk_wall0) * 1e6);
        const int a = m_sk_axis;
        const R14SimHall h = hall_cfg(a);
        int steps = 0;
        while (m_sk_on && m_sk_us + 1000 <= wall && steps < 1000) {
            ++steps; m_sk_us += 1000;
            if (!g_sim_field.load()) { seek_fault("SEEK_FIELD_OR_POWER_LOST"); return; }
            if (g_sim_alarm.load() & 63) { seek_fault("SEEK_DRIVE_ALARM"); return; }
            if (!h40() && now - m_t_keep > 0.25) { seek_fault("HOST_HEARTBEAT_LOST"); return; }   // APP40: build 40 has no lease in a seek
            if (m_sk_us > m_sk.p.timeout_us) { seek_fault("SEEK_TIMEOUT"); return; }
            const int32_t prev = m_ax_pos[a];
            // The model's hard bound behind the seeker's own. APP42: the plan's up / down bounds (both = bound before build 42: as before).
            if (m_sk.p.outside(prev, 16)) { seek_fault(m_sk.p.outside_reason(prev)); return; }
            const int32_t t = m_sk.step(m_sk_us, prev, hall_closed(a, h));
            { const long long dn = -(long long)t * m_sk.p.dir; if (dn > 0) { std::lock_guard<std::mutex> g(g_sim_down_lock); if (dn > g_sim_down_max[a]) g_sim_down_max[a] = dn; } }   // APP42b
            if (m_sk.stage == r14home::DONE) { seek_done(); return; }
            if (std::abs(t - prev) > m_sk.max_tick_step()) { seek_fault("SEEK_FOLLOW_LOST"); return; }
            m_ax_pos[a] = t;   // the engine follows the target exactly
        }
        if (steps >= 1000) m_sk_us = wall;   // the reader was late by more than 1 s: the clock slips (as kMaxDtUs on the board)
    }
    void seek_cmd(const std::string& c, double now) {
        if (c == "COM:SEEK?") { seek_status_say(); return; }
        const char* p = c.c_str() + 9; char* e = nullptr;
        const unsigned long tok = strtoul(p, &e, 10); if (e == p || *e != ' ' || !tok) { say("COM:ERR invalid command or bounds"); return; }
        p = e; const unsigned long arm = strtoul(p, &e, 10); if (e == p || *e != ' ' || !arm) { say("COM:ERR invalid command or bounds"); return; }
        r14home::Request r;
        if (!r14home::parse_tail(e + 1, r) || (r.above && !d42())) { say("COM:ERR invalid command or bounds"); return; }   // APP42b: ABOVE on drop=1 boards only
        auto refuse = [&](const char* why) { say(std::string("SEEK:REFUSED reason=") + why + " (SIMULATED)"); reject(r14wire::kSeekKind); };
        r14home::Params pp;
        if (const char* why = r14home::make_params(r, m_gear, r14wire::limit_counts(m_limit_md, m_gear), m_hcal, pp)) { refuse(why); return; }
        if (h42()) {   // APP42: the start guard on the sensor now and the axis' hint (t42: after make_params, before the state check)
            const int hall = hall_mask();
            if (const char* g = guard_start(pp, hall)) {
                say(std::string("SEEK:REFUSED reason=") + g + " (SIMULATED)");
                char b[160]; snprintf(b, sizeof(b), "SEEK:GUARD axis=%d hall=0x%02x hint=%s", (int)r.axis, hall, r14home::hint_class_name(m_hk.ram[r.axis].valid ? m_hk.ram[r.axis].cls : r14home::H_NONE));
                std::string l = b;
                if (d42()) l += " need=" + std::to_string((long)pp.need_dn);   // APP42b
                say(l); reject(r14wire::kSeekKind); return;
            }
        }
        if (m_phase != 4 || m_ref_lost || tok != m_token || arm != m_arm || m_mask != (1 << r.axis) || !at_rest() || !g_sim_field.load() ||
            pp.bound <= 0 || pp.max_steps <= 0 || pp.timeout_us == 0) { refuse("STATE"); return; }
        if (h42()) guard_taken(1 << r.axis, &pp, false);
        m_sk.begin(pp, 0); m_sk_axis = pp.axis; m_sk_us = 0; m_sk_wall0 = now; m_sk_on = true; ++m_sk_seq; m_sk_reason = "SEEKING";
        m_phase = r14wire::kSeekPhase; m_reason = pp.mode == 1 ? "SEEK_SENSOR_REFERENCE" : "SEEK_MEASURE"; m_t_keep = now;
        accept(r14wire::kSeekKind);
    }
    // ── APP39, build 39 (SIMULATION): COM:SEEK6, the axes of a mask at the same time, mirroring t39 R14CommissionModel.h seek6_start /
    // seek6_tick / seek6_result / fault (READ-FROM-CODE) with the firmware's own parse_tail6 / make_params6 / Seeker; the console
    // lines in the build-39 protocol text (SEEK6:REFUSED + REJECT 33, COM:SEEK6? two lines, SEEK6:END once at the end).
    std::string m_homing_tag;
    // APP39 needs-home (SIMULATION of t39 R14Commission.cpp): homed bits only from a sensor-reference seek; cleared by any fault that
    // drops the reference (reason kept) and by any power event (field off, any drive alarm); motion but homing refused NEEDS_HOME.
    std::string m_home_lost = "BOOT"; uint32_t m_home_events = 0, m_home_refusals = 0; bool m_power_bad = false;
    // APP40: build 39 and later (homing=40 has every verb of 39); h40: no host lease in a seek (t40 R14CommissionModel.h kSeekLeaseUs 0).
    bool h39() const { return r14wire::homing_tag_num(m_homing_tag) >= 39; }
    bool h40() const { return r14wire::homing_tag_num(m_homing_tag) >= 40; }
    // APP41 (SIMULATION of build 41, homing=41 seek_keep_ms=0 keep_ms=0): no host lease in any phase (COM:KEEP taken, ignored); a
    // LIVE stream never ends HOST_SILENT; RAW silence past gap_ms holds the last pose (eng 5 HOLD: the pose frozen, g and b braked
    // to rest, armed, reference kept, no time limit); three good frames in a row rejoin with the engagement cross-fade
    // counts = b*B + g*P (B the held counts, g 0->1 and b 1->0 over in_ms with r14::Ease of R14PoseStage.h: speed <= 2/T,
    // acceleration <= 4/T^2 on the blend). The sim's IK is the identity (P = the frame's value / 10 counts) and the LIVE generator's
    // own vmax / acc / w20 / w100 bound is not modelled on top (the cross-fade alone is checked). Also (homing=41 only, so the 39 / 40
    // modes stay as they were): the E-stop chain, a field loss and a drive alarm fault a stream at once, as the board does.
    bool h41() const { return r14wire::homing_tag_num(m_homing_tag) >= 41; }
    SimPose41 m_ps;
    void pose_start(double now) {
        m_ps = SimPose41(); m_ps.on = h41() && !m_dry; m_ps.mask = m_mask; m_ps.t_step = now;
        m_ps.g.set(0); m_ps.b.set(0);
        // COM:TUNE rate window lp q interp div slew_lin slew_ang lead lead_tau in_ms out_ms gap_ms jump_lin jump_ang (R14PoseStage.h PoseTune)
        std::vector<long long> w; { const char* p = m_line_tune.c_str() + (m_line_tune.size() > 9 ? 9 : m_line_tune.size()); char* e = nullptr;
            for (long long v = strtoll(p, &e, 10); e != p; p = e, v = strtoll(p, &e, 10)) w.push_back(v); }
        if (w.size() > 12) {
            if (w[10] >= r14::PoseTune::kEaseMinMs && w[10] <= r14::PoseTune::kEaseMaxMs) m_ps.in_ms = int(w[10]);
            if (w[12] >= r14::PoseTune::kGapMinMs && w[12] <= r14::PoseTune::kGapMaxMs) m_ps.gap_ms = int(w[12]);
            if (w[11] >= r14::PoseTune::kEaseMinMs && w[11] <= r14::PoseTune::kEaseMaxMs) m_ps.out_ms = int(w[11]);   // build 46: the walk's ease
        }
        std::lock_guard<std::mutex> lk(g_pose_lock); g_pose_rows.clear(); g_pose_stats = R14SimPoseStats(); g_pose_stats.in_ms = m_ps.in_ms; g_pose_stats.gap_ms = m_ps.gap_ms;
    }
    void pose_rebase() {
        bool away = false;
        for (int i = 0; i < 6; ++i) { m_ps.B[i] = ((m_ps.mask >> i) & 1) ? m_ps.c[i] : 0; if (m_ps.B[i] != 0) away = true; }
        m_ps.g.set(0); m_ps.b.set(away ? 1.0f : 0.0f); m_ps.frozen = false;
    }
    // One 1 ms stage period at time t (the board: 500 us x div 2).
    void pose_step(double t) {
        const double dt = 0.001, T = m_ps.in_ms / 1000.0;
        const bool stale = t - m_ps.prev_rx > m_ps.gap_ms / 1000.0;
        const bool fresh = !stale && m_ps.run >= (m_ps.first ? 1 : 3);
        switch (m_ps.eng) {
        case ENG_PARKED: if (fresh) { if (m_ps.waiting) ++m_ps.back_home; m_ps.waiting = false; pose_rebase(); m_ps.first = false; m_ps.eng = ENG_RAMP_IN; } break;
        case ENG_RAMP_OUT:   // build 46: the walk home on silence; frames again: brake (HOLD) and rejoin from where it is
            if (fresh) { ++m_ps.back_walk; m_ps.walking = false; m_ps.eng = ENG_HOLD; }
            else if (m_ps.g.x == 0 && m_ps.b.x == 0) { m_ps.eng = ENG_PARKED; m_ps.walking = false; m_ps.waiting = true; ++m_ps.walks_home; }
            break;
        case ENG_RAMP_IN:
        case ENG_RUN:
            if (stale) { ++m_ps.gaps; m_ps.frozen = true; for (int i = 0; i < 6; ++i) m_ps.Pf[i] = m_ps.P[i]; m_ps.eng = ENG_HOLD; }
            else if (m_ps.eng == ENG_RAMP_IN && m_ps.g.r == 0 && m_ps.b.x == 0) m_ps.eng = ENG_RUN;
            break;
        case ENG_HOLD:
            if (fresh && m_ps.g.v == 0 && m_ps.b.v == 0) { pose_rebase(); ++m_ps.rejoins; m_ps.eng = ENG_RAMP_IN; }
            else if (!fresh && m_b46 && m_home_after > 0 && t - m_ps.prev_rx >= m_home_after / 1000.0) { m_ps.eng = ENG_RAMP_OUT; m_ps.walking = true; ++m_ps.walks; ++m_sil_total; }
            break;
        }
        if (m_ps.eng == ENG_RAMP_OUT) { const float To = float(m_ps.out_ms / 1000.0); m_ps.g.run(0.0f, To, float(dt)); m_ps.b.run(0.0f, To, float(dt)); }
        if (m_ps.eng == ENG_RAMP_IN) { m_ps.g.run(1.0f, float(T), float(dt)); m_ps.b.run(0.0f, float(T), float(dt)); }
        else if (m_ps.eng == ENG_HOLD) { m_ps.g.brake(float(T), float(dt)); m_ps.b.brake(float(T), float(dt)); }
        R14SimPoseRow row; row.t = t; row.eng = m_ps.eng; row.g = m_ps.g.x; row.b = m_ps.b.x;
        for (int i = 0; i < 6; ++i) {
            if (!((m_ps.mask >> i) & 1)) { m_ps.c[i] = 0; continue; }
            m_ps.c[i] = double(m_ps.b.x) * m_ps.B[i] + double(m_ps.g.x) * (m_ps.frozen ? m_ps.Pf[i] : m_ps.P[i]);
            row.c[i] = m_ps.c[i];
        }
        std::lock_guard<std::mutex> lk(g_pose_lock);
        if (g_pose_rows.size() < 600000) g_pose_rows.push_back(row);
        g_pose_stats.gaps = m_ps.gaps; g_pose_stats.rejoins = m_ps.rejoins; g_pose_stats.eng = m_ps.eng;
    }
    void pose_advance(double now) {
        if (!m_ps.on) return;
        if (m_phase != 11 || m_stopping) { pose_end(); return; }   // the run ended (any end): the stage is the stream's no more
        if (now - m_ps.t_step > 5.0) m_ps.t_step = now - 5.0;   // a reader away this long: the last 5 s are stepped
        while (m_ps.t_step + 0.001 <= now) { m_ps.t_step += 0.001; pose_step(m_ps.t_step); }
    }
    void pose_frame(const std::string& c, double now) {
        if (!m_ps.on) return;
        pose_advance(now);
        long long v[6] = {}; unsigned long tok = 0, arm = 0, k = 0, n = 0;
        if (sscanf(c.c_str(), "COM:RAW %lu %lu %lu %lu %lld %lld %lld %lld %lld %lld", &tok, &arm, &k, &n, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 10) return;
        const bool row = m_ps.run > 0 && now - m_ps.prev_rx <= m_ps.gap_ms / 1000.0;
        m_ps.run = row ? (m_ps.run < 255 ? m_ps.run + 1 : 255) : 1; m_ps.prev_rx = now;
        for (int i = 0; i < 6; ++i) m_ps.P[i] = double(v[i]) / 10.0;
    }
    void pose_end() { m_ps.on = false; }
    // APP41 (homing=41 only): the E-stop chain, a field loss or a drive alarm in a stream / arm: FAULT at once, the reference dropped.
    void stream_watch(double now) {
        if (!h41() || m_dry) return;
        if (m_phase != 1 && m_phase != 4 && m_phase != 7 && m_phase != 8 && m_phase != 11) return;
        const int al = g_sim_alarm.load() & 63;
        const char* why = g_sim_estop.load() ? "STREAM_ESTOP_REFERENCE_DROPPED" : !g_sim_field.load() ? "FIELD_OR_POWER_LOST" : al ? "DRIVE_ALARM" : nullptr;
        if (!why) return;
        const bool run = m_phase == 11 && !m_live6 && !m_six && !m_stopping;
        m_phase = 6; m_reason = why; m_ref_lost = true; m_stopping = false; m_homing = false; pose_end(); (void)now;
        if (run) say(std::string("STREAM:END seq=1 dry=0 open_step=0 detail=0 end=") + why + " phase=6 booked=0 pin=0 diff=0 fault=0 dead=0 quiet=1 done=0 cycles=0 pulses=0 underruns=0 refused=0 live=1 n500=0 (SIMULATED)");
    }
    void home_watch() {
        if (!h39()) return;
        if (m_ref_lost && m_homed) { m_homed = 0; m_home_lost = m_reason; }
        const int al = g_sim_alarm.load() & 63;
        const bool bad = !g_sim_field.load() || al;
        if (bad && !m_power_bad) {
            m_power_bad = true; ++m_home_events; m_homed = 0;
            m_home_lost = !g_sim_field.load() ? "FIELD_OR_POWER_LOST" : al == 0x3f ? "DRIVE_POWER_LOST_ALARMS_3F" : "DRIVE_ALARM";
            if (h42()) m_hk.power_event();   // APP42: a loaded arm may fall from here on: the RAM hints become POWER
            m_latch = false;                 // APP42b: a field / drive power event drops the torque latch
        } else if (!bad) m_power_bad = false;
    }
    bool home_gated(int kind) {
        if (!h39() || (m_homed & 63) == 63) return false;
        ++m_home_refusals;
        char b[160]; snprintf(b, sizeof(b), "HOME:REFUSED reason=NEEDS_HOME homed=0x%02x kind=%d lost=%s", m_homed, kind, m_home_lost.c_str());
        say(b); reject(kind); return true;
    }
    void home_say() {
        char b[200]; snprintf(b, sizeof(b), "HOME:homed=0x%02x needs_home=%d gate=1 lost=%s power_events=%lu refused=%lu", m_homed, (m_homed & 63) == 63 ? 0 : 1,
                              m_home_lost.c_str(), (unsigned long)m_home_events, (unsigned long)m_home_refusals);
        say(std::string(b) + (h42() ? torque_fields() : std::string()));   // APP42: + the torque-off dwell (t42 COM:HOME?)
    }
    // ── APP42, build 42 (SIMULATION of t42 working tree 2026-12-01, READ-FROM-CODE R14Commission.cpp / R14Homing.h): the homing start
    // guard. Every COM:SEEK / COM:SEEK6 start goes through the header's plan_start / plan_start6 on the simulated Hall bits and the
    // axis' hint (HintKeeper: track every pass, power_event on a drive power / field event, before_motion before the engine resumes
    // (the arm, a seek start), maybe_save at rest in OFF / FAULT, boot from the simulated NVS); a refusal prints SEEK:REFUSED +
    // SEEK:GUARD (SEEK6:REFUSED + SEEK6:GUARD) and moves nothing. COM:HINT? and the COM:HOME? torque fields as t42 prints them.
    // Torque: on while the board drives the motors (arming, ARMED and after, a seek), off otherwise; boot counts as off.
    bool h42() const { return r14wire::homing_tag_num(m_homing_tag) >= 42; }
    r14home::HintKeeper m_hk;
    r14home::Hint m_hint_before[6];
    int m_hint_homed0 = 0; bool m_hint_seek = false, m_hint_six = false;
    char m_last_plan[6] = {'-', '-', '-', '-', '-', '-'};
    std::string m_last_refusal = "NONE"; int m_last_refused = 0;
    bool m_tq_off = true, m_tq_ever = false; double m_tq_since = 0, m_tq_last_off = 0;
    // APP42b (drop=1): ONE torque latch for all six, set by the arm and held between runs; only the torque-drop homing, the E-stop or a
    // field / drive power event clears it (t42b: "torque stays latched ON between runs after any arm"). Build 42 hint-only: as before.
    bool m_latch = false;
    bool torque_now() const {
        if (d42()) return m_latch || (g_sim_plant.load() == 3 && m_dr_released);
        return m_phase == 1 || m_phase == 4 || m_phase == 5 || m_phase == 7 || m_phase == 8 || m_phase == 10 || m_phase == 11 || m_sk_on || m_s6_on;
    }
    bool d42() const { return h42() && g_sim_drop_caps.load(); }
    // ── APP42b: the torque-drop homing (SIMULATION of t42 R14Commission.cpp drop_begin / drop_pass / COM:DROP?) ──
    enum { DR_IDLE = 0, DR_DROP, DR_DWELL, DR_CHECK, DR_ENERGISE, DR_SETTLE, DR_SEEK, DR_DONE, DR_FAIL };
    static const char* drop_name(int s) { static const char* const n[] = {"IDLE", "DROP", "DWELL", "CHECK", "ENERGISE", "SETTLE", "SEEK", "DONE", "FAIL"}; return s >= 0 && s <= DR_FAIL ? n[s] : "?"; }
    int m_dr_state = DR_IDLE; uint32_t m_dr_seq = 0, m_dr_seek0 = 0; double m_dr_t0 = 0, m_dr_t1 = 0, m_dr_off_t = 0, m_dr_off = 0, m_dr_dwell = 0;
    bool m_dr_off_seen = false, m_dr_released = false, m_drop_internal = false; int m_dr_closed = 0, m_dr_open = 0; std::string m_dr_result = "NONE";
    r14home::Request6 m_dr_req; uint32_t m_dr_token = 0;
    bool drop_busy() const { return m_dr_state >= DR_DROP && m_dr_state <= DR_SETTLE; }
    void drop_to(int s, double now) { m_dr_state = s; m_dr_t1 = now; say("DROP:PHASE seq=" + std::to_string(m_dr_seq) + " state=" + drop_name(s)); }
    void drop_fail(const char* why) {
        m_dr_result = why; m_dr_state = DR_FAIL; m_dr_t1 = R14Link::qpcSeconds();
        char b[200]; snprintf(b, sizeof(b), "DROP:END seq=%lu result=FAIL reason=%s closed=0x%02x open=0x%02x", (unsigned long)m_dr_seq, why, m_dr_closed, m_dr_open); say(b);
    }
    void drop_say() {
        char b[300]; snprintf(b, sizeof(b), "DROP:seq=%lu state=%s result=%s dwell_ms=%ld off_ms=%lu closed=0x%02x open=0x%02x torque=%d reason=%s", (unsigned long)m_dr_seq, drop_name(m_dr_state),
                              m_dr_result.c_str(), (long)(m_dr_dwell * 1000.0 + 0.5), (unsigned long)(m_dr_off * 1000.0), m_dr_closed, m_dr_open, torque_now() ? 1 : 0, m_reason.c_str());
        say(b);
    }
    void drop_begin(const r14home::Request6& q, uint32_t token, double now) {
        ++m_dr_seq; m_dr_req = q; m_dr_req.drop_ms = 0; m_dr_req.below_mask = 63; m_dr_req.down_mask = 0; m_dr_req.above_mask = 0;
        m_dr_dwell = q.drop_ms / 1000.0; m_dr_token = token; m_dr_t0 = now; m_dr_result = "RUNNING"; m_dr_off_seen = false; m_dr_off = 0; m_dr_closed = m_dr_open = 0;
        m_dr_seek0 = m_s6_seq;
        drop_to(DR_DROP, now);
        m_phase = 6; m_reason = "HOMING_DROP_TORQUE_RELEASED"; m_ref_lost = true; m_homed = 0; m_home_lost = "HOMING_DROP_TORQUE_RELEASED";
        for (auto& h : m_hk.ram) h = r14home::Hint{};   // the arms are expected to move: every hint is void
        m_dr_released = true; m_latch = false;   // torque clear asserted (plant 3: the readback stays on)
        drop_to(DR_DWELL, now);
    }
    void drop_pass(double now) {
        if (!d42() || m_dr_state == DR_IDLE || m_dr_state == DR_DONE || m_dr_state == DR_FAIL) return;
        const int al = g_sim_alarm.load() & 63;
        const char* bad = g_sim_estop.load() ? "DROP_ESTOP" : !g_sim_field.load() ? "DROP_FIELD_OR_POWER_LOST" : al ? "DROP_DRIVE_ALARM" : nullptr;
        switch (m_dr_state) {
        case DR_DWELL:
            if (bad) { drop_fail(bad); break; }
            if (torque_now()) { if (now - m_dr_t0 > 0.5) drop_fail("DROP_TORQUE_NOT_RELEASED"); break; }
            if (!m_dr_off_seen) { m_dr_off_seen = true; m_dr_off_t = now; }
            m_dr_off = now - m_dr_off_t;
            if (m_dr_off >= m_dr_dwell) drop_to(DR_CHECK, now);
            break;
        case DR_CHECK: {
            if (bad) { drop_fail(bad); break; }
            const int hall = hall_mask(); m_dr_closed = hall & 63; m_dr_open = ~hall & 63;
            if (m_dr_open) { drop_fail("DROP_AXIS_STILL_OPEN"); break; }
            drop_to(DR_ENERGISE, now);
            m_drop_internal = true;   // the board's own COM:REF 63 + COM:ARM through the normal request path
            on("COM:REF " + std::to_string((unsigned long)m_dr_token) + " 63");
            on("COM:ARM " + std::to_string((unsigned long)m_dr_token));
            m_drop_internal = false;
            m_dr_released = false;
            break;
        }
        case DR_ENERGISE:
            if (m_phase == 4 && torque_now()) { drop_to(DR_SETTLE, now); break; }
            if (m_phase == 6 || now - m_dr_t1 > 3.0) drop_fail("DROP_ENERGISE_FAILED");
            break;
        case DR_SETTLE:
            if (bad || m_phase != 4 || !torque_now()) { drop_fail(bad ? bad : "DROP_ENERGISE_LOST"); break; }
            if (now - m_dr_t1 >= 0.3) {
                const int hall = hall_mask(); m_dr_closed = hall & 63; m_dr_open = ~hall & 63;
                if (m_dr_open) { drop_fail("DROP_AXIS_OPEN_AFTER_ENERGISE"); break; }
                const r14home::Request6& q = m_dr_req;
                char b[200]; snprintf(b, sizeof(b), "COM:SEEK6 %lu %lu 63 %d %ld %ld %ld %d %d%s BELOW", (unsigned long)m_dr_token, (unsigned long)m_arm, (int)q.mode, (long)q.speed,
                                      (long)q.approach, (long)q.travel, (int)q.reps, (int)q.timeout_s, q.beyond ? " FAR" : "");
                m_dr_seek0 = m_s6_seq; drop_to(DR_SEEK, now);
                m_drop_internal = true; on(b); m_drop_internal = false;
            }
            break;
        case DR_SEEK:
            if (m_s6_seq != m_dr_seek0) {
                if (!m_s6_on) {
                    if (seek6_result() == r14home::R_OK) {
                        m_dr_result = "HOMED"; m_dr_state = DR_DONE; m_dr_t1 = now;
                        char b[120]; snprintf(b, sizeof(b), "DROP:END seq=%lu result=HOMED closed=0x%02x open=0x00", (unsigned long)m_dr_seq, m_dr_closed); say(b);
                    } else drop_fail(m_s6_reason.c_str());
                }
            } else if (now - m_dr_t1 > 0.3) drop_fail("DROP_SEEK_REFUSED");
            break;
        default: break;
        }
    }
    static uint64_t us_of(double t) { return t > 0 ? uint64_t(t * 1e6) : 0; }
    std::string torque_fields() const {
        const double now = R14Link::qpcSeconds();
        auto ms = [](double s) { const double m = s * 1000.0; return (unsigned long)(m < 0 ? 0 : m > 2147483647.0 ? 2147483647.0 : m); };
        char b[120]; snprintf(b, sizeof(b), " torque_off=%d off_ms=%lu last_off_ms=%lu ever_on=%d", m_tq_off ? 1 : 0, m_tq_off ? ms(now - m_tq_since) : 0UL, ms(m_tq_last_off), m_tq_ever ? 1 : 0);
        return b;
    }
    void hint_before_motion() { if (!h42()) return; std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_hk.before_motion(sim_nvs_set); }
    void hint_pass(double now) {
        if (!h42() && !hm_build()) return;
        {   // r14_sim_move: between runs only (phase OFF), the count moving with the arm, the reference kept
            std::lock_guard<std::mutex> g(g_sim_move_lock);
            for (const auto& mv : g_sim_moves) if (mv.first >= 0 && mv.first < 6 && m_phase == 0 && !m_sk_on && !m_s6_on) m_ax_pos[mv.first] += int32_t(llround(mv.second * cpd()));
            g_sim_moves.clear();
        }
        if (!h42()) return;
        if (d42() && g_sim_estop.load() && !m_b47) m_latch = false;   // APP42b: the E-stop chain drops the torque latch (APP48: not on build 47: the button is a PAUSE, torque stays on)
        const bool tq = torque_now();
        // APP42b plant 1 (loaded): with the torque off every arm falls to the bottom (0 deg), its count following.
        if (d42() && !tq && g_sim_plant.load() == 1)
            for (int i = 0; i < 6; ++i) if (phys(i) > 0.0) m_ax_pos[i] = int32_t(llround((0.0 - m_ax_ref[i]) * cpd()));
        if (!tq) { if (!m_tq_off) m_tq_since = now; m_tq_off = true; }
        else if (m_tq_off) { m_tq_last_off = now - m_tq_since; m_tq_off = false; m_tq_ever = true; }
        int32_t pos[6]; for (int i = 0; i < 6; ++i) pos[i] = m_ax_pos[i];
        const int hall = hall_mask();
        m_hk.track(us_of(now), uint8_t(m_homed & 63), pos, pos, uint8_t(hall), m_hcal, m_gear);
        if (m_hint_seek && !m_sk_on && !m_s6_on) {   // the end of a seek taken into the hints (t42 r14_commission_tick)
            m_hint_seek = false;
            for (int a = 0; a < 6; ++a) {
                if (m_last_plan[a] == '-' || ((m_hint_homed0 >> a) & 1) || ((m_homed >> a) & 1)) continue;
                const r14home::Seeker& k = m_hint_six ? m_s6[a] : m_sk;
                m_hk.ram[a] = r14home::hint_after_seek(m_hint_before[a], k, m_ax_pos[a], ((hall >> a) & 1) != 0, m_gear);
            }
        }
        if ((m_phase == 0 || m_phase == 6) && !m_sk_on && !m_s6_on && !drop_busy()) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); m_hk.maybe_save(us_of(now), sim_nvs_set, true); }   // APP42b: not in a drop (t42)
    }
    // The guard of one start (after make_params): nullptr taken (p planned), else the refusal (SEEK:REFUSED + SEEK:GUARD said here).
    const char* guard_start(r14home::Params& p, int hall) {
        const int a = p.axis;
        const char* w = r14home::plan_start(p, ((hall >> a) & 1) != 0, m_hk.ram[a], m_gear, m_hcal.ax[a].set ? m_hcal.ax[a].offset : 0);
        if (w) { m_last_refusal = w; m_last_refused = 1 << a; }
        return w;
    }
    void guard_taken(int mask, const r14home::Params* p, bool six) {
        for (int i = 0; i < 6; ++i) { m_hint_before[i] = m_hk.ram[i]; m_last_plan[i] = ((mask >> i) & 1) ? r14home::plan_code(p[six ? i : 0].plan) : '-'; }
        m_hint_homed0 = m_homed; m_hint_seek = true; m_hint_six = six; m_last_refusal = "NONE"; m_last_refused = 0;
        hint_before_motion();
    }
    void hint_say() {
        std::string cls, e, hh; int cl = 0, nm = 0;
        for (int i = 0; i < 6; ++i) {
            const char* sep = i ? "," : ""; const r14home::Hint& x = m_hk.ram[i];
            const int32_t off = m_hcal.ax[i].set ? m_hcal.ax[i].offset : 0;
            cls += std::string(sep) + r14home::hint_class_name(x.valid ? x.cls : r14home::H_NONE);
            e += sep + std::to_string((long)(x.valid ? x.e : 0)); hh += sep + std::to_string((long)(x.valid ? x.e - off : 0));
            if (x.valid && x.closed) cl |= 1 << i;
            if (m_hk.nvs[i].valid) nm |= 1 << i;
        }
        static const char* const kSt[3] = {"none", "ok", "bad"};
        char b[520];
        snprintf(b, sizeof(b), "HINT:cls=%s e=%s h=%s closed=0x%02x gear=%d store=%s moving=%d nvs=0x%02x writes=%lu fails=%lu saves=%lu marks=%lu plan=%c%c%c%c%c%c refused=0x%02x refusal=%s",
                 cls.c_str(), e.c_str(), hh.c_str(), cl, m_gear, kSt[m_hk.stored >= 0 && m_hk.stored < 3 ? m_hk.stored : 2], m_hk.moving ? 1 : 0, nm, (unsigned long)m_hk.writes,
                 (unsigned long)m_hk.fails, (unsigned long)m_hk.saves, (unsigned long)m_hk.marks, m_last_plan[0], m_last_plan[1], m_last_plan[2], m_last_plan[3], m_last_plan[4],
                 m_last_plan[5], m_last_refused, m_last_refusal.c_str());
        say(std::string(b) + torque_fields());
    }
    r14home::Seeker m_s6[6]; bool m_s6_on = false; uint64_t m_s6_us = 0, m_s6_timeout = 0; double m_s6_wall0 = 0; uint32_t m_s6_seq = 0;
    int m_s6_mask = 0, m_s6_done = 0, m_s6_mode = 0, m_s6_fault_axis = -1, m_s6_rebased = 0, m_s6_down = 0, m_s6_reps = 0; bool m_s6_far = false;
    long m_s6_speed = 0, m_s6_approach = 0; std::string m_s6_reason = "NONE";
    int seek6_result() const {
        if (!m_s6_seq) return r14home::R_NONE;
        if (m_s6_on) return r14home::R_RUNNING;
        for (int a = 0; a < 6; ++a) if ((m_s6_mask >> a) & 1) { const int r = m_s6[a].result; if (r != r14home::R_OK && r != r14home::R_START_OPEN) return r14home::R_FAULT; }
        return r14home::R_OK;
    }
    int seek6_open() const { int o = 0; for (int a = 0; a < 6; ++a) if (((m_s6_mask >> a) & 1) && m_s6[a].result == r14home::R_START_OPEN) o |= 1 << a; return o; }
    template <class F> std::string csv6f(F f, bool dash) const {
        std::string o;
        for (int a = 0; a < 6; ++a) o += std::string(a ? "," : "") + (((m_s6_mask >> a) & 1) ? f(a) : (dash ? std::string("-") : std::string("0")));
        return o;
    }
    void seek6_status_say() {
        const int r = seek6_result();
        char b[600];
        snprintf(b, sizeof(b), "SEEK6:seq=%lu state=%s result=%s mask=0x%02x mode=%d far=%d down=0x%02x done=0x%02x hall=0x%02x homed=0x%02x fault_axis=%d bound=%s speed=%ld approach=%ld reps=%d reason=%s",
                 (unsigned long)m_s6_seq, !m_s6_seq ? "NONE" : m_s6_on ? "RUN" : "DONE", r == r14home::R_NONE ? "NONE" : r == r14home::R_RUNNING ? "RUNNING" : r == r14home::R_OK ? "OK" : "FAULT",
                 m_s6_mask, m_s6_mode, m_s6_far ? 1 : 0, m_s6_down, m_s6_done, hall_mask(), m_homed, m_s6_fault_axis,
                 csv6f([&](int a) { return std::to_string((long)m_s6[a].p.bound); }, false).c_str(), m_s6_speed, m_s6_approach, m_s6_reps, m_s6_reason.c_str());
        say(std::string(b) + (h40() ? " keep_ms=0" : ""));   // APP40: after reason= (t40 R14Commission.cpp COM:SEEK6?)
        std::string ax = "SEEK6:AX st=" + csv6f([&](int a) { return std::string(r14home::stage_name(m_s6[a].stage)); }, true) +
                         " res=" + csv6f([&](int a) { return std::string(r14home::result_name(m_s6[a].result)); }, true) +
                         " n=" + csv6f([&](int a) { return std::to_string(m_s6[a].n); }, false) +
                         " edge=" + csv6f([&](int a) { return std::to_string((long)m_s6[a].edge); }, false) +
                         " spread=" + csv6f([&](int a) { return std::to_string((long)m_s6[a].spread); }, false) +
                         " home=" + csv6f([&](int a) { return std::to_string((long)m_s6[a].home); }, false) +
                         " pos=" + csv6f([&](int a) { return std::to_string((long)m_ax_pos[a]); }, false);
        say(ax);
    }
    void seek6_end_say() {
        const int r = seek6_result();
        char b[700];
        snprintf(b, sizeof(b), "SEEK6:END seq=%lu result=%s mask=0x%02x mode=%d rebased=0x%02x open=0x%02x fault_axis=%d res=%s edge=%s spread=%s home=%s peak=%s reason=%s (SIMULATED)",
                 (unsigned long)m_s6_seq, r == r14home::R_OK ? "OK" : "FAULT", m_s6_mask, m_s6_mode, m_s6_rebased, seek6_open(), m_s6_fault_axis,
                 csv6f([&](int a) { return std::string(r14home::result_name(m_s6[a].result)); }, true).c_str(),
                 csv6f([&](int a) { return std::to_string((long)m_s6[a].edge); }, false).c_str(), csv6f([&](int a) { return std::to_string((long)m_s6[a].spread); }, false).c_str(),
                 csv6f([&](int a) { return std::to_string((long)m_s6[a].home); }, false).c_str(), csv6f([&](int a) { return std::to_string((long)m_s6[a].peak); }, false).c_str(),
                 m_s6_reason.c_str());
        say(b);
    }
    // Model::fault during SEEK6: every axis not done ends FAULT (an axis whose own result failed keeps it, a done axis keeps its
    // result); FAULT latched, the reference dropped; every arm stops where it is (pos = its last target).
    void seek6_fault(const char* why, int axis) {
        for (int a = 0; a < 6; ++a) if (((m_s6_mask >> a) & 1) && m_s6[a].stage != r14home::DONE) {
            if (!r14home::result_faults(m_s6[a].result)) m_s6[a].result = r14home::R_FAULT;
            m_s6[a].stage = r14home::DONE;
        }
        m_s6_fault_axis = axis; m_s6_reason = why; m_s6_rebased = 0; m_s6_on = false;
        m_phase = 6; m_reason = why; m_ref_lost = true;
        seek6_end_say();
    }
    void seek6_tick(double now) {
        const uint64_t wall = uint64_t((now - m_s6_wall0) * 1e6);
        R14SimHall h[6]; for (int a = 0; a < 6; ++a) h[a] = hall_cfg(a);
        const int m = m_s6_mask;
        int steps = 0;
        while (m_s6_on && m_s6_us + 1000 <= wall && steps < 1000) {
            ++steps; m_s6_us += 1000;
            if (g_sim_estop.load()) { seek6_fault("SEEK_ESTOP", -1); return; }
            if (!g_sim_field.load()) { seek6_fault("SEEK_FIELD_OR_POWER_LOST", -1); return; }
            if (g_sim_alarm.load() & 63) { seek6_fault("SEEK_DRIVE_ALARM", -1); return; }
            if (!h40() && now - m_t_keep > 0.25) { seek6_fault("HOST_HEARTBEAT_LOST", -1); return; }   // APP40: build 40 has no lease in a seek
            if (m_s6_us > m_s6_timeout) { seek6_fault("SEEK_TIMEOUT", -1); return; }
            for (int i = 0; i < 6; ++i) if (!((m >> i) & 1) && m_ax_pos[i]) { seek6_fault("SEEK_OTHER_AXIS_MOVED", i); return; }
            for (int a = 0; a < 6; ++a) {
                if (!((m >> a) & 1)) continue;
                const r14home::Seeker& k = m_s6[a];
                // kSeekLagMin: the hard bound behind the seeker. APP42: the plan's up / down bounds (symmetric before build 42).
                if (k.p.outside(m_ax_pos[a], 16)) { seek6_fault(k.p.outside_reason(m_ax_pos[a]), a); return; }
            }
            int32_t t[6]; for (int a = 0; a < 6; ++a) t[a] = m_ax_pos[a];
            for (int a = 0; a < 6; ++a) {
                if (!((m >> a) & 1) || ((m_s6_done >> a) & 1)) continue;
                r14home::Seeker& k = m_s6[a];
                const int32_t prev = m_ax_pos[a];
                t[a] = k.step(m_s6_us, prev, hall_closed(a, h[a]));
                { const long long dn = -(long long)t[a] * k.p.dir; if (dn > 0) { std::lock_guard<std::mutex> g(g_sim_down_lock); if (dn > g_sim_down_max[a]) g_sim_down_max[a] = dn; } }   // APP42b
                if (r14home::result_faults(k.result)) { seek6_fault(r14wire::seek_fault_reason(k.result), a); return; }   // the failing axis is at rest
                if (std::abs(t[a] - prev) > k.max_tick_step()) { seek6_fault("SEEK_FOLLOW_LOST", a); return; }
                if (k.stage == r14home::DONE) m_s6_done |= 1 << a;
            }
            for (int a = 0; a < 6; ++a) m_ax_pos[a] = t[a];   // every engine follows its target exactly, all in this one tick
            if (m_s6_done == m) {
                m_s6_on = false; m_phase = 0;
                int rb = 0;
                for (int a = 0; a < 6; ++a) if (((m >> a) & 1) && m_s6[a].result != r14home::R_START_OPEN && m_s6_mode == 1) rb |= 1 << a;
                for (int a = 0; a < 6; ++a) if ((rb >> a) & 1) { m_ax_ref[a] = phys(a); m_ax_pos[a] = 0; m_homed |= 1 << a; }   // re-zeroed together
                m_s6_rebased = rb;
                m_s6_reason = seek6_open() == m ? "SEEK6_START_OPEN_NO_MOTION" : rb ? "SEEK6_SENSOR_REFERENCE_SET" : "SEEK6_DONE_REFERENCE_KEPT";
                m_reason = m_s6_reason;
                seek6_end_say();
                return;
            }
        }
        if (steps >= 1000) m_s6_us = wall;
    }
    void seek6_cmd(const std::string& c, double now) {
        if (c == "COM:SEEK6?") { seek6_status_say(); return; }
        const char* p = c.c_str() + 10; char* e = nullptr;
        const unsigned long tok = strtoul(p, &e, 10); if (e == p || *e != ' ' || !tok) { say("COM:ERR invalid command or bounds"); return; }
        p = e; const unsigned long arm = strtoul(p, &e, 10); if (e == p || *e != ' ' || !arm) { say("COM:ERR invalid command or bounds"); return; }
        r14home::Request6 r;
        if (!r14home::parse_tail6(e + 1, r)) { say("COM:ERR invalid command or bounds"); return; }
        auto refuse = [&](const char* why, int axis) {
            say(std::string("SEEK6:REFUSED reason=") + why + " axis=" + std::to_string(axis) + " (SIMULATED)"); reject(r14wire::kSeek6Kind);
        };
        r14home::Params pp[6]; int bad = -1;
        if ((r.above_mask || r.drop_ms) && !d42()) { say("COM:ERR invalid command or bounds"); return; }   // APP42b tokens: drop=1 boards only
        if (r.drop_ms) r.below_mask = r.mask;   // APP42b: the drop: every axis seeks up as BELOW once it fell
        if (const char* why = r14home::make_params6(r, m_gear, r14wire::limit_counts(m_limit_md, m_gear), m_hcal, pp, &bad)) { refuse(why, bad); return; }
        if (r.drop_ms) {   // APP42b: the torque-drop homing (one torque latch for all six: mask 63 only)
            if (r.mask != 63) { refuse("DROP_NEEDS_ALL_SIX", -1); return; }
            if (m_phase != 4 || m_ref_lost || tok != m_token || arm != m_arm || m_mask != 63 || !at_rest() || !g_sim_field.load() || g_sim_estop.load()) { refuse("STATE", -1); return; }
            drop_begin(r, uint32_t(tok), now); accept(r14wire::kSeek6Kind); return;
        }
        if (h42()) {   // APP42: the start guard of every axis of the mask; all or nothing
            const int hall = hall_mask(); uint8_t rf = 0; int32_t need[6] = {};
            if (const char* g = r14home::plan_start6(pp, uint8_t(r.mask), uint8_t(hall), m_hk.ram, m_gear, m_hcal, &bad, &rf, need)) {
                m_last_refusal = g; m_last_refused = rf;
                say(std::string("SEEK6:REFUSED reason=") + g + " axis=" + std::to_string(bad) + " (SIMULATED)");
                char b[160]; snprintf(b, sizeof(b), "SEEK6:GUARD refused=0x%02x hall=0x%02x", (unsigned)rf, hall);
                std::string l = b;
                if (d42()) { snprintf(b, sizeof(b), " need=%ld,%ld,%ld,%ld,%ld,%ld", (long)need[0], (long)need[1], (long)need[2], (long)need[3], (long)need[4], (long)need[5]); l += b; }
                say(l); reject(r14wire::kSeek6Kind); return;
            }
        }
        if (m_phase != 4 || m_ref_lost || tok != m_token || arm != m_arm || m_mask != r.mask || !at_rest() || !g_sim_field.load() || g_sim_estop.load()) { refuse("STATE", -1); return; }
        if (h42()) guard_taken(r.mask, pp, true);
        uint64_t to = 0;
        for (int a = 0; a < 6; ++a) if ((r.mask >> a) & 1) {
            if (pp[a].bound <= 0 || pp[a].max_steps <= 0 || !pp[a].timeout_us) { refuse("STATE", -1); return; }
            to = pp[a].timeout_us; m_s6_speed = pp[a].speed; m_s6_approach = pp[a].approach;
        }
        for (int a = 0; a < 6; ++a) { m_s6[a] = r14home::Seeker{}; if ((r.mask >> a) & 1) m_s6[a].begin(pp[a], 0); }
        m_s6_mask = r.mask; m_s6_done = 0; m_s6_rebased = 0; m_s6_mode = r.mode; m_s6_fault_axis = -1; m_s6_far = r.beyond; m_s6_down = r.down_mask; m_s6_reps = r.reps;
        m_s6_timeout = to; m_s6_us = 0; m_s6_wall0 = now; m_s6_on = true; ++m_s6_seq; m_s6_reason = "SEEKING";
        m_phase = r14wire::kSeek6Phase; m_reason = r.mode == 1 ? "SEEK6_SENSOR_REFERENCE" : "SEEK6_MEASURE"; m_t_keep = now;
        accept(r14wire::kSeek6Kind);
    }
    void ref_cmd(const std::string& c, double now) {
        unsigned long tok = 0, mask = 0; int n = 0;
        if (sscanf(c.c_str(), "COM:REF %lu %lu%n", &tok, &mask, &n) != 2 || n != int(c.size()) || !tok || mask < 1 || mask > 63) { say("COM:ERR invalid command or bounds"); return; }
        if (hm_active()) { reject(1); return; }
        for (int i = 0; i < 6; ++i) if (!((mask >> i) & 1) && m_ax_pos[i]) { say("PADREF:refused axis=" + std::to_string(i) + " pin=" + std::to_string((long)m_ax_pos[i])); reject(1); return; }
        int keep_homed = m_homed & ~int(mask);
        for (int i = 0; i < 6; ++i) if ((mask >> i) & 1) {
            // APP39 (t39): COM:REF at home (count exactly 0) keeps the homed bit; away from home it clears it.
            if (h39() && ((m_homed >> i) & 1)) { if (m_ax_pos[i] == 0) keep_homed |= 1 << i; else m_home_lost = "REF_AWAY_FROM_HOME"; }
            m_ax_ref[i] = phys(i); m_ax_pos[i] = 0;
        }
        m_mask = int(mask); m_token = uint32_t(tok); m_ref_lost = false; m_phase = 0; m_homed = keep_homed; m_reason = "MANUAL_RELATIVE_REFERENCE"; m_t_keep = now;
        accept(1);
    }
    void disarm_cmd(const std::string& c) {
        unsigned long tok = 0, arm = 0; int n = 0;
        if (sscanf(c.c_str(), "COM:DISARM %lu %lu%n", &tok, &arm, &n) != 2 || n != int(c.size())) { say("COM:ERR invalid command or bounds"); return; }
        if (m_phase != 4 || tok != m_token || arm != m_arm) { reject(6); return; }
        m_phase = 0; m_reason = "DISARMED_REFERENCE_KEPT"; accept(6);
    }
    void homecal(const std::string& c) {
        if (c == "COM:HOMECAL?") {
            std::string o, d, k, m;
            for (int i = 0; i < 6; ++i) {
                const r14home::AxisCal& x = m_hcal.ax[i]; const char* sep = i ? "," : "";
                o += sep + std::to_string(x.set ? (long)x.offset : 0L); d += sep + std::to_string(x.set ? (long)x.dir : 0L);
                k += sep + std::to_string(x.set ? (long)x.clock : 0L); m += sep + std::to_string((long)m_hcal.max_steps[i]);
            }
            char b[460];
            snprintf(b, sizeof(b), "HOMECAL:stored=%s saved_equal=%d gear=%ld set=0x%02x max_set=0x%02x off=%s dir=%s clk=%s max=%s", r14wire::stored_name(m_hcal_stored),
                     m_hcal == m_hcal_saved ? 1 : 0, (long)m_hcal.gear, m_hcal.mask(), m_hcal.max_mask(), o.c_str(), d.c_str(), k.c_str(), m.c_str());
            say(b); return;
        }
        r14home::CalCmd q;
        if (!r14home::parse_cal(c.c_str() + 12, q)) { say("COM:ERR invalid command or bounds"); return; }
        static const char* const opn[5] = {"set", "off", "save", "load", "max"};
        const char* why = nullptr;
        if (q.op == 0 || q.op == 1 || q.op == 4) why = hm_active() ? "STATE" : r14home::apply_cal(m_hcal, q, m_gear);
        else if (m_phase != 0) why = "STATE";   // SAVE / LOAD in phase OFF only (a flash access), not in FAULT
        else if (q.op == 2) {
            std::lock_guard<std::mutex> g(g_sim_nvs_lock);
            if (r14home::save(sim_nvs_set, m_hcal)) { m_hcal_stored = m_hcal.any() ? r14home::OK : r14home::NONE; m_hcal_saved = m_hcal; }
            else why = "NVS_WRITE";
        } else {
            std::lock_guard<std::mutex> g(g_sim_nvs_lock);
            r14home::Cal l; const int st = r14home::load(sim_nvs_get, l);
            if (st == r14home::BAD) { why = "STORE_BAD"; m_hcal_stored = st; }
            else { m_hcal = l; m_hcal_saved = l; m_hcal_stored = st; }
        }
        say(std::string("HOMECAL:op=") + opn[q.op >= 0 && q.op < 5 ? q.op : 0] + " ok=" + (why ? "0" : "1") + " why=" + (why ? why : "NONE"));
        if (why) reject(r14wire::kHomecalKind); else accept(r14wire::kHomecalKind);
    }
    r14wire::GovSetting m_gov = [] { r14wire::GovSetting g; g.on = 0; return g; }();   // build 34: off at every boot
    bool m_sim_gov = [] { const char* e = getenv("STEWART_SIM_GOV"); return e && !strcmp(e, "1"); }();   // 48-gov
    long long m_clip_after = [] { const char* e = getenv("R14_SIM_CLIP_AFTER_RAW"); return e ? atoll(e) : 0LL; }();   // g31b capture tests
    int m_gear = 2, m_conf = 0; long long m_limit_md = 60000;   // builds 30/31: a fresh board (nothing stored: 60)
    int m_padsel = 0, m_seq = 0; bool m_homing = false; double m_t_home = 0; std::string m_end = "CONSOLE_STOP";
public:
    int m_bad_lane = -1;   // unit tests: a lane whose END6 diff is 1
    double m_t_park = 0; bool m_host_lost = false, m_tilt_on = false;
    int m_phase = 0; uint32_t m_arm = 0; std::string m_reason = m_dry ? "BOOT_LOCKED" : "MANUAL_RELATIVE_REFERENCE";
    double m_t_arm = 0, m_t_keep = 0, m_t_stop = 0; bool m_stopping = false; uint64_t m_feeds = 0;
    std::vector<uint8_t> m_in; std::deque<uint8_t> m_out;
};
}  // namespace
R14Port* r14_open_sim(bool dry, uint32_t token, int build, bool six, bool live6, const std::string& homing) { return new SimBoard(dry, token, build, six, live6, homing); }
// Build 43: the profile rule on a simulated board (r14_open with sim_profile).
static void sim_enable_profile(R14Port* p) { if (p) static_cast<SimBoard*>(p)->m_prof = true; }
// Build 45: no LIVE run time limit on a simulated board (r14_open with sim_run_cap0).
static void sim_enable_run_cap0(R14Port* p) { if (p) static_cast<SimBoard*>(p)->m_run_cap0 = true; }
long r14_sim_last_max_s() { return g_sim_last_max_s.load(); }
unsigned long long r14_sim_max_s_refusals() { return g_sim_max_s_refusals.load(); }
void r14_sim_cued(std::vector<R14SimCued>& out) { std::lock_guard<std::mutex> g(g_sim_cued_lock); out = g_sim_cued; }
void r14_sim_cued_clear() { std::lock_guard<std::mutex> g(g_sim_cued_lock); g_sim_cued.clear(); }
bool r14_sim_chain_probe(R14SimProbe& out) { std::lock_guard<std::mutex> g(g_sim_probe_lock); out = g_sim_probe; return g_sim_probe_on; }
void r14_sim_profile_corrupt(int field) { g_sim_prof_corrupt.store(field); }
void r14_sim_estop(bool on) { g_sim_estop.store(on); }
void r14_sim_mute(bool on) { g_sim_mute.store(on); }
void r14_sim_refuse_live() { g_sim_refuse_live.store(true); }
bool r14_sim_run_end(const char* end) {
    const int c = !end ? 0 : !strcmp(end, "CUE_CLIP") ? 1 : !strcmp(end, "LIVE_DIVERGENCE") ? 2 : -1;
    if (c < 0) return false;
    g_sim_run_end.store(c); return true;
}
void r14_sim_drop_caps(bool on) { g_sim_drop_caps.store(on); }   // APP42b
void r14_sim_plant(int mode) { g_sim_plant.store(mode < 0 || mode > 3 ? 0 : mode); }
void r14_sim_driven_down(long long out[6], bool reset) { std::lock_guard<std::mutex> g(g_sim_down_lock); for (int i = 0; i < 6; ++i) { if (out) out[i] = g_sim_down_max[i]; if (reset) g_sim_down_max[i] = 0; } }
void r14_sim_move(int axis, double deg) { std::lock_guard<std::mutex> g(g_sim_move_lock); g_sim_moves.push_back({axis, deg}); }   // APP42
void r14_sim_pose_trace(std::vector<R14SimPoseRow>& out, R14SimPoseStats* stats) {
    std::lock_guard<std::mutex> g(g_pose_lock); out = g_pose_rows; if (stats) *stats = g_pose_stats;
}
void r14_test_link_stall_ms(int ms) { g_link_stall_ms.store(ms < 0 ? 0 : ms); }
void r14_test_keep_stall_ms(int ms) { g_keep_stall_ms.store(ms < 0 ? 0 : ms); }
void r14_test_sim_poll_hint(bool on) { g_sim_poll_hint.store(on); }
void R14Link::testHoldLocks(int ms) {
    std::lock_guard<std::mutex> g(m_stat_lock); std::lock_guard<std::mutex> s(m_set_lock);
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
void r14_sim_nvs_clear() { std::lock_guard<std::mutex> g(g_sim_nvs_lock); sim_nvs().clear(); g_sim_nvs_fail_at = -1; g_sim_nvs_writes = 0; g_sim_store = SimStore(); }
void r14_sim_port_fail(bool on) { g_sim_port_fail.store(on); }
// APP48: the simulated board's flash as a file (the engine keeps it in its data folder, so stopping and starting the rig software
// keeps the simulated board's STORED settings as a real board keeps its NVS; its RAM, e.g. homed, is new at every engine start).
std::string r14_sim_nvs_text() {
    std::lock_guard<std::mutex> g(g_sim_nvs_lock);
    std::string o = "simnvs 1\n";
    for (const auto& kv : sim_nvs()) o += "nvs " + kv.first + " " + std::to_string((long)kv.second) + "\n";
    const SimAh& a = g_sim_store.ah;
    char b[300]; snprintf(b, sizeof(b), "ah %d %d %d %d %s %ld %ld %ld %ld %ld %d\nha %ld %d\nes %s %ld %ld %d\n", a.on_power ? 1 : 0, a.at_boot ? 1 : 0, a.params ? 1 : 0,
                          a.far_ ? 1 : 0, a.load.c_str(), a.speed, a.appr, a.travel, a.reps, a.tmo, a.stored ? 1 : 0, g_sim_store.home_after, g_sim_store.home_after_stored ? 1 : 0,
                          g_sim_store.es_mode.c_str(), g_sim_store.es_unc, g_sim_store.es_np, g_sim_store.es_stored ? 1 : 0);
    return o + b;
}
bool r14_sim_nvs_load_text(const std::string& t) {
    if (t.compare(0, 9, "simnvs 1\n")) return false;
    std::lock_guard<std::mutex> g(g_sim_nvs_lock);
    size_t i = 9;
    while (i < t.size()) {
        size_t e = t.find('\n', i); if (e == std::string::npos) e = t.size();
        const std::string l = t.substr(i, e - i); i = e + 1;
        char k[128] = {}, w[32] = {}; long v = 0; int x[5] = {};
        if (sscanf(l.c_str(), "nvs %127s %ld", k, &v) == 2) sim_nvs()[k] = int32_t(v);
        else if (l.compare(0, 3, "ah ") == 0) { SimAh& a = g_sim_store.ah; long sp = 0, ap = 0, tr = 0, rp = 0, tm = 0;
            if (sscanf(l.c_str(), "ah %d %d %d %d %31s %ld %ld %ld %ld %ld %d", &x[0], &x[1], &x[2], &x[3], w, &sp, &ap, &tr, &rp, &tm, &x[4]) == 11) {
                a.on_power = x[0]; a.at_boot = x[1]; a.params = x[2]; a.far_ = x[3]; a.load = w; a.speed = sp; a.appr = ap; a.travel = tr; a.reps = rp; a.tmo = tm; a.stored = x[4]; } }
        else if (l.compare(0, 3, "ha ") == 0) { long ms = 0; if (sscanf(l.c_str(), "ha %ld %d", &ms, &x[0]) == 2) { g_sim_store.home_after = ms; g_sim_store.home_after_stored = x[0]; } }
        else if (l.compare(0, 3, "es ") == 0) { long u = 0, n = 0; if (sscanf(l.c_str(), "es %31s %ld %ld %d", w, &u, &n, &x[0]) == 4) { g_sim_store.es_mode = w; g_sim_store.es_unc = u; g_sim_store.es_np = n; g_sim_store.es_stored = x[0]; } }
    }
    return true;
}
void r14_sim_cueax_ignore_axis(int axis) { g_sim_cueax_ignore = axis; }
void r14_sim_cuelive_force_refusal(const char* why) { g_sim_cuelive_force = why ? why : ""; }
void r14_sim_hall_set(int axis, const R14SimHall& h) { if (axis < 0 || axis > 5) return; std::lock_guard<std::mutex> g(g_sim_hall_lock); g_sim_hall[axis] = h; }
void r14_sim_hall_reset() {
    { std::lock_guard<std::mutex> g(g_sim_hall_lock); for (auto& h : g_sim_hall) h = R14SimHall(); }
    g_sim_field.store(true); g_sim_keep_ignore.store(false); g_sim_alarm.store(0); g_sim_estop.store(false); g_link_stall_ms.store(0); g_keep_stall_ms.store(0); g_sim_mute.store(false);
}
void r14_sim_field(bool on) { g_sim_field.store(on); }
void r14_sim_keep_ignore(bool on) { g_sim_keep_ignore.store(on); }
void r14_sim_alarm(int mask) { g_sim_alarm.store(mask & 63); }
void r14_sim_home_walk_ms(int ms) { g_sim_home_walk_ms.store(ms < 0 ? 300 : ms); }
void r14_sim_nvs_fail_at(int write_no) { std::lock_guard<std::mutex> g(g_sim_nvs_lock); g_sim_nvs_fail_at = write_no; g_sim_nvs_writes = 0; }

// ── The link ────────────────────────────────────────────────────────
R14Link::R14Link() {
#ifdef _WIN32
    // APP_PERFORMANCE_PLAN stage 1: the heartbeat thread parks on this event while the heartbeat is off (auto-reset; set when the
    // heartbeat is switched on and on close). For the life of the object, so a late SetEvent never meets a closed handle.
    m_keep_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    m_wake_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);   // the link thread's wake-up (wakeLink), likewise
    m_logq_ev = CreateEventW(nullptr, FALSE, FALSE, nullptr);   // the log writer's wake-up
#endif
    m_tx_frame.reserve(300); m_raw_line.reserve(160); m_rx_lines.reserve(32);
}
R14Link::~R14Link() {
    close();
#ifdef _WIN32
    if (m_keep_ev) CloseHandle((HANDLE)m_keep_ev);
    if (m_wake_ev) CloseHandle((HANDLE)m_wake_ev);
    if (m_logq_ev) CloseHandle((HANDLE)m_logq_ev);
#endif
}
void R14Link::wakeLink() {
#ifdef _WIN32
    if (m_wake_ev) SetEvent((HANDLE)m_wake_ev);
#endif
}
bool R14Link::portWrite(const uint8_t* p, size_t n) {
    if (!m_port) return false;
    if (m_port->concurrent()) return m_port->write(p, n);      // stage 1: the port keeps frames whole; no app lock
    std::lock_guard<std::mutex> pl(m_port_lock);               // a port that is not: as before (one lock around every call)
    return m_port->write(p, n);
}

// ── r14.log writer (APP_PERFORMANCE_PLAN stage 1) ───────────────────
// Every line keeps its format and its timestamp (taken by the producer, as before); only the formatting of TX hex dumps and
// the file writes move off the TIME_CRITICAL threads. Order in the file: the order the lines were queued.
void R14Link::logPush(int kind, double t, const char* text, size_t text_n, const uint8_t* bytes, size_t nbytes, bool ok) {
    if (!m_log || !m_logq) return;
    {
        std::lock_guard<std::mutex> g(m_logq_lock);
        const uint64_t h = m_logq_head.load(std::memory_order_relaxed);
        if (h - m_logq_tail.load() >= LOGQ) { m_logq_dropped.fetch_add(1); return; }
        LogEntry& e = m_logq[h % LOGQ];
        e.kind = kind; e.t = t; e.ok = ok;
        e.text.assign(text, text_n);                 // capacity kept from earlier lines: no allocation once warm
        e.bytes.assign(bytes, bytes + nbytes);
        m_logq_head.store(h + 1);                    // seq_cst: pairs with the writer's tail store / head load
        if (m_logq_tail.load() != h) return;         // the writer has lines in hand: it sees this one before it sleeps
    }
#ifdef _WIN32
    if (m_logq_ev) SetEvent((HANDLE)m_logq_ev);      // the queue was empty: wake the writer (once per batch, not per line)
#endif
}
void R14Link::logRun() {
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
    std::string hex; hex.reserve(3 * 300);
    for (;;) {
        const bool quit = m_logq_quit.load();
        uint64_t t = m_logq_tail.load();
        for (;;) {
            const uint64_t h = m_logq_head.load();
            if (t == h) break;
            for (; t < h; ++t) {
                const LogEntry& e = m_logq[t % LOGQ];
                if (e.kind == LOG_TX) {
                    hex.clear();
                    static const char kHex[] = "0123456789abcdef";
                    for (uint8_t b : e.bytes) { hex.push_back(kHex[b >> 4]); hex.push_back(kHex[b & 15]); }
                    fprintf(m_log, "%.6f TX %s %s%s\n", e.t, hex.c_str(), e.text.c_str(), e.ok ? "" : " WRITE-FAILED");
                } else if (e.kind == LOG_RX) fprintf(m_log, "%.6f RX %s\n", e.t, e.text.c_str());
                else fprintf(m_log, "%.6f %s\n", e.t, e.text.c_str());
            }
            m_logq_tail.store(t);                    // seq_cst, then the head is read again
        }
        if (m_logq_flush_req.exchange(false)) { fflush(m_log); m_logq_flushed.fetch_add(1); }
        if (quit) break;
#ifdef _WIN32
        WaitForSingleObject((HANDLE)m_logq_ev, INFINITE);
        // A short pause after a wake gathers a burst (up to 1 kHz of TX lines) into one pass: about 50 wakes/s at most.
        if (!m_logq_quit.load() && !m_logq_flush_req.load()) Sleep(20);
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
#endif
    }
}
void R14Link::logStart() {
    if (!m_log) return;
    if (!m_logq) m_logq.reset(new LogEntry[LOGQ]);
    m_logq_head.store(0); m_logq_tail.store(0); m_logq_dropped.store(0); m_logq_quit.store(false); m_logq_flush_req.store(false);
    m_log_thread = std::thread(&R14Link::logRun, this);
}
void R14Link::logStop() {   // every queued line written, the writer ended (the caller then closes the file)
    if (!m_log_thread.joinable()) return;
    m_logq_quit.store(true);
#ifdef _WIN32
    if (m_logq_ev) SetEvent((HANDLE)m_logq_ev);
#endif
    m_log_thread.join();
}
void R14Link::flushLog() {
    if (!m_log) return;
    if (!m_log_thread.joinable()) { fflush(m_log); return; }
    const uint64_t want = m_logq_flushed.load() + 1;
    m_logq_flush_req.store(true);
#ifdef _WIN32
    if (m_logq_ev) SetEvent((HANDLE)m_logq_ev);
#endif
    for (int i = 0; i < 5000 && m_logq_flushed.load() < want; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
}
void R14Link::keepSignal() {
#ifdef _WIN32
    if (m_keep_ev) SetEvent((HANDLE)m_keep_ev);
#endif
}

const char* R14Link::name(State s) {
    static const char* n[] = {"CLOSED", "OPENING", "READY", "SETUP", "ARMING", "STARTING", "STREAMING", "HOLDING", "STOPPING", "ENDED", "FAULT", "HOMING"};
    return n[int(s)];
}

void R14Link::log(const char* fmt, ...) {
    if (!m_log) return;
    char b[1024];
    va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    logPush(LOG_TEXT, qpcSeconds(), b, strlen(b), nullptr, 0, true);   // stage 1: written by the log thread, same format
}

void R14Link::setState(State s, const char* why) {
    if (s == m_state) return;
    log("EV state %s -> %s %s", name(m_state), name(s), why ? why : "");
    if (s == FAULT) m_home_ask = true;   // APP39 needs-home: a fault clears the homed bits on the board
    m_state = s; m_t_state = qpcSeconds();
    m_want_samples.store(s == STREAMING || s == HOLDING);   // stage 1: push() wakes the link only while a run takes samples
    if (s == STOPPING) { m_stop_why = why ? why : ""; m_sil_stop_asked = false; }   // build 46: COM:SILENCE? once in each stop
    if (s == ENDED || s == FAULT) m_b46_ask.store(true);   // build 46: the silence counters and the auto-home state after a run
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.state = name(s); m_stat.why = why ? why : "";
    if (s == FAULT && why) eventLocked(why, std::string("link FAULT ") + why, m_t_state);   // APP39 PCB status
}

bool R14Link::open(const R14LinkConfig& cfg, std::string& err) {
    if (m_open.load()) { err = "already open"; return false; }
    // REVIEW R1: a new open starts with no shaping (nothing carried over from an earlier open).
    { std::lock_guard<std::mutex> g(m_shape_lock); m_shape_next = tune::AxisShape(); m_gov_has = false; }   // build 34: and no governor setting
    m_shape_on = m_shape_prev = false; m_gov_sending = m_gov_match = false;
    const bool sim = starts(cfg.port, "capture:");
    // APP48: "usb:<VID>:<PID>:<serial>" (the board by its USB identity) and, with allow_tcp only, "tcp:<host>:<port>" (test relay).
    std::string u_vid, u_pid, u_serial;
    const bool usb = r14_usb_spec(cfg.port, u_vid, u_pid, u_serial), tcp = starts(cfg.port, "tcp:") && cfg.allow_tcp;
    if (starts(cfg.port, "usb:") && !usb) { err = "usb port: usb:<VID 4 hex>:<PID 4 hex>:<serial>"; return false; }
    if (!sim && !usb && !tcp && cfg.port != "COM10" && !cfg.allow_any_port) { err = "port must be COM10 (the bench), usb:<VID>:<PID>:<serial> or capture:<file>"; return false; }
    if (!cfg.token && !cfg.token_auto) { err = "token missing (the bench session's COM:REF token; or token_auto for a status / homing open)"; return false; }
    if (cfg.token && cfg.token_auto) { err = "token_auto: no token with it (the link takes the board's)"; return false; }
    if (cfg.token_auto && (cfg.six || cfg.live6 || cfg.dry)) { err = "token_auto: the status / homing open only (not six, live6 or dry)"; return false; }
    if (cfg.live6) {
        // Six-axis LIVE: its own bounds (per lane, the build's ceilings are checked again at the arm).
        // The widest any board takes (build 31, gear 1, 60 degrees: 83333; divergence 42000); the board's own figures
        // (COM:BUILD?, COM:GEAR?, COM:LIMIT?) bound the run again at the arm.
        r14wire::BuildCaps widest; widest.live6 = true; widest.limit_max = widest.win_max = widest.owner_max = r14wire::kStaticLimitMax; widest.div_cap = 42000;
        if (cfg.six) { err = "live6: not with six (engine-0 RAW mode)"; return false; }
        // Build 32: kFromBoard (-1) for div_max / live.limit is resolved at the arm from the board's COM:GEAR?.
        r14wire::LiveBounds lb = cfg.live; if (lb.limit == r14wire::kFromBoard) lb.limit = r14wire::kStaticLimitMax;
        const int32_t div_open = cfg.div_max == r14wire::kFromBoard ? 1 : cfg.div_max;
        if (cfg.live_win > 0 && cfg.live.limit == r14wire::kFromBoard) { err = "live6: live_win needs a numeric limit (not from the board)"; return false; }
        if (const char* why = r14wire::livecfg_refusal(cfg.livecfg)) { err = std::string("livecfg refused: ") + why; return false; }
        if (const char* why = r14wire::live6_refusal(lb, div_open, widest, cfg.live_win, cfg.livecfg)) { err = std::string("LIVE6 bounds refused: ") + why; return false; }
        if (cfg.window_cap < 100 || cfg.window_cap > r14wire::kStaticLimitMax) { err = "live6: window_cap 100..83333"; return false; }
        if (cfg.live_win > cfg.window_cap) { err = "live6: live_win over window_cap"; return false; }
        if (const char* why = r14wire::live6_setup_refusal(cfg.setup, std::min<int32_t>(cfg.window_cap, 10500))) { err = std::string("live6 setup refused: ") + why; return false; }
        {   // live6 takes only the tilt caps of six_bounds (its window cap is window_cap, its run time live.max_s)
            r14wire::SixBounds tb = cfg.six_bounds; tb.window_cap = 10500; tb.rate_cap = 185000; tb.max_s = 420;
            if (const char* why = r14wire::six_bounds_refusal(tb)) { err = std::string("live6 tilt caps refused: ") + why; return false; }
        }
        if (const char* why = r14wire::tilt_refusal(cfg.tilt, cfg.tilt_level, cfg.six_bounds)) { err = std::string("live6 tilt refused: ") + why; return false; }
        if (cfg.css < -1 || cfg.css > 1) { err = "live6 css: -1 (board's setting), 0 or 1"; return false; }
        if (cfg.padsel != 0 && cfg.padsel != 1 && cfg.padsel != 3) { err = "live6: padsel 0, 1 or 3"; return false; }
        if (cfg.padsel_alternate && cfg.padsel == 0) { err = "live6: padsel_alternate needs padsel 1 or 3"; return false; }
    } else {
        // Build 31: up to the widest a board takes (83333); the board's own limit bounds the run again at the arm.
        if (const char* why = r14wire::livecfg_refusal(cfg.livecfg)) { err = std::string("livecfg refused: ") + why; return false; }
        if (cfg.livecfg.set() && cfg.six) { err = "livecfg: not with six (engine-0 RAW mode has no LIVE run)"; return false; }
        if (const char* why = r14wire::live_refusal(cfg.live, r14wire::kStaticLimitMax, r14wire::kStaticLimitMax, cfg.livecfg)) { err = std::string("LIVE bounds refused: ") + why; return false; }
        for (const auto& l : cfg.setup) if (!r14wire::setup_allowed(l, cfg.six)) { err = "setup line not allowed: " + l; return false; }
    }
    if (cfg.six) {
        if (cfg.dry) { err = "six: not with dry (the spare cannot run engine 0)"; return false; }
        if (const char* why = r14wire::six_bounds_refusal(cfg.six_bounds)) { err = std::string("six caps refused: ") + why; return false; }
        if (const char* why = r14wire::six_setup_refusal(cfg.setup, cfg.six_bounds)) { err = std::string("six setup refused: ") + why; return false; }
    }
    if (!cfg.live6 && cfg.css != -1) { err = "css: the live6 option only"; return false; }
    if (const char* why = r14wire::cueax_plan_refusal(cfg.cueax)) { err = std::string("cueax refused: ") + why; return false; }
    if (cfg.cueax.mode != r14wire::CUEAX_NONE && !cfg.live6) { err = "cueax: the live6 option only"; return false; }
    if (const char* why = r14wire::cueenv_plan_refusal(cfg.cueenv)) { err = std::string("cueenv refused: ") + why; return false; }   // APP36
    if (cfg.cueenv.mode != r14wire::CUEENV_NONE && !cfg.live6) { err = "cueenv: the live6 option only"; return false; }
    if (cfg.metrics_hz < 0 || cfg.metrics_hz > 10) { err = "metrics_hz: 0 (none) .. 10"; return false; }
    if (cfg.metrics_hz > 0 && !cfg.live6) { err = "metrics_hz: the live6 option only"; return false; }
    if (cfg.expect_commit.size() > 40 || cfg.expect_commit.find_first_not_of("0123456789abcdef") != std::string::npos) { err = "expect_commit: hex"; return false; }
    for (int i = 0; i < 6; i++) {
        if (cfg.sign[i] != 1.0f && cfg.sign[i] != -1.0f) { err = "sign must be 1 or -1"; return false; }
        if (!(cfg.gain[i] >= 0.0f && cfg.gain[i] <= 2.0f)) { err = "gain must be 0..2"; return false; }
    }
    if (cfg.expect_build.empty() || cfg.expect_build.size() > 8) { err = "expect_build: one to eight builds"; return false; }
    if (cfg.expect_gear < 0 || cfg.expect_gear > 2) { err = "expect_gear: 0 (any), 1 or 2"; return false; }
    for (int b : cfg.expect_build) if (b < 1 || b > 9999) { err = "expect_build: a build is 1..9999"; return false; }
    if (cfg.hold_after_ms < 20 || cfg.hold_after_ms > 1000 || cfg.stop_after_ms < cfg.hold_after_ms || cfg.stop_after_ms > 10000) { err = "hold/stop times out of range"; return false; }
    m_cfg = cfg;
    m_open_limit = cfg.live.limit; m_open_win = cfg.live_win; m_open_cap = cfg.window_cap;
    m_open_vmax = cfg.live.vmax; m_open_w20 = cfg.live.w20; m_open_w100 = cfg.live.w100;
    // Build 33: motor 0 sends its setup lines as given; the board's LIVE ceilings go first when set.
    if (m_cfg.livecfg.set() && !m_cfg.live6) m_cfg.setup.insert(m_cfg.setup.begin(), r14wire::livecfg_line(m_cfg.livecfg));
    std::string logp = cfg.log_path;
    if (sim && logp.empty()) logp = cfg.port.substr(8);
    if (!logp.empty()) {
        m_log = fopen(logp.c_str(), "w");
        if (!m_log) { err = "cannot write the log " + logp; return false; }
        setvbuf(m_log, nullptr, _IOFBF, 1 << 16);
        logStart();   // stage 1: the log writer thread
    }
    R14Port* p = nullptr;
    std::string resolved;   // APP48: the COM name a usb: identity was found at
    if (cfg.port_factory && cfg.allow_any_port) p = cfg.port_factory();
    else if (sim) { p = r14_open_sim(cfg.dry, cfg.token, cfg.sim_build ? cfg.sim_build : cfg.expect_build.front(), cfg.six, cfg.live6, cfg.sim_homing);
                    if (cfg.sim_profile) sim_enable_profile(p);    // build 43
                    if (cfg.sim_run_cap0) sim_enable_run_cap0(p);   // build 45
                    if (cfg.sim_profile && cfg.sim_fixtick) static_cast<SimBoard*>(p)->m_fix = true;   // build 44
                    if (cfg.sim_profile && cfg.sim_fixtick && cfg.sim_b46) static_cast<SimBoard*>(p)->m_b46 = true;   // build 46
                    if (cfg.sim_profile && cfg.sim_fixtick && cfg.sim_b46 && cfg.sim_b47) static_cast<SimBoard*>(p)->m_b47 = true;   // build 47
                    if (cfg.sim_profile && cfg.sim_fixtick && cfg.sim_b46 && cfg.sim_b47 && cfg.sim_b47c) static_cast<SimBoard*>(p)->m_b47c = true; }   // build 47c
    else if (usb) {   // APP48: exactly one present port with this identity, else nothing is opened
        std::vector<R14UsbPort> found;
        for (const R14UsbPort& d : r14_usb_list())
            if (_stricmp(d.vid.c_str(), u_vid.c_str()) == 0 && _stricmp(d.pid.c_str(), u_pid.c_str()) == 0 && _stricmp(d.serial.c_str(), u_serial.c_str()) == 0) found.push_back(d);
        if (found.size() == 1) { p = r14_open_com(found[0].com, err); if (p) resolved = found[0].com; }
        else err = found.empty() ? "BOARD_NOT_PRESENT: no USB device " + u_vid + ":" + u_pid + " serial " + u_serial + " is present (nothing opened)"
                                 : "BOARD_AMBIGUOUS: two ports carry the identity " + u_serial + " (nothing opened)";
    }
    else if (tcp) {   // APP48 TEST ONLY
        const std::string hp = cfg.port.substr(4); const size_t c = hp.rfind(':');
        if (c == std::string::npos) err = "tcp:<host>:<port>"; else p = r14_open_tcp(hp.substr(0, c), atoi(hp.c_str() + c + 1), cfg.tcp_expect_serial, &resolved, err);
    }
    else { p = r14_open_com(cfg.port, err); }
    if (!p && err.empty()) err = "no port";
    if (!p) { if (m_log) { logStop(); fclose(m_log); m_log = nullptr; } return false; }
    m_port.reset(p);
    m_evented = m_port->rxEvent() != nullptr && !r14_legacy_port() && m_wake_ev != nullptr;   // stage 1
    m_rx_err = false;
    m_t_rx_fail0 = 0; m_tx_fail_n = 0; m_port_lost.store(false);   // APP48
    std::string builds;
    for (int b : cfg.expect_build) builds += (builds.empty() ? "" : ",") + std::to_string(b);
    log("EV open port=%s simulated=%d dry=%d token=%lu limit=%ld vmax=%ld w20=%ld acc=%ld w100=%ld stale=%ld max_s=%ld hold=%d stop=%d build=%s",
        cfg.port.c_str(), sim ? 1 : 0, cfg.dry ? 1 : 0, (unsigned long)cfg.token, (long)cfg.live.limit, (long)cfg.live.vmax, (long)cfg.live.w20,
        (long)cfg.live.acc, (long)cfg.live.w100, (long)cfg.live.stale_ms, (long)cfg.live.max_s, cfg.hold_after_ms, cfg.stop_after_ms, builds.c_str());
    if (cfg.token_auto) log("EV open token_auto: the board's token (COM:STATUS token=), else %lu; this open never arms a stream", (unsigned long)R14LinkConfig::kAutoToken);
    for (const auto& l : cfg.setup) log("EV setup %s", l.c_str());
    log("EV cueax plan mode=%s save=%d gain_milli=%s lp_mhz=%s", r14wire::cueax_mode_name(cfg.cueax.mode), cfg.cueax.save ? 1 : 0,
        r14wire::csv6_text(cfg.cueax.want.gain_milli).c_str(), r14wire::csv6_text(cfg.cueax.want.lp_mhz).c_str());
    if (cfg.cueenv.mode != r14wire::CUEENV_NONE || cfg.metrics_hz)   // APP36 (nothing logged for an open without it: the build 35 log exactly)
        log("EV cueenv plan mode=%s env=%s metrics_hz=%d", r14wire::cueenv_mode_name(cfg.cueenv.mode), r14wire::cueenv_text(cfg.cueenv.want).c_str(), cfg.metrics_hz);
    if (cfg.six) log("EV six mask=63 rate_cap=%ld window_cap=%ld tilt_k_cap=%ld tilt_max_cap=%ld tilt_rate_cap=%ld max_s=%ld commit=%s",
                     (long)cfg.six_bounds.rate_cap, (long)cfg.six_bounds.window_cap, (long)cfg.six_bounds.tilt_k_cap,
                     (long)cfg.six_bounds.tilt_max_cap, (long)cfg.six_bounds.tilt_rate_cap, (long)cfg.six_bounds.max_s, cfg.expect_commit.c_str());
    if (cfg.live6) log("EV live6 axes=63 div_max=%ld win=%ld padsel=%d alternate=%d window_cap=%ld tilt_level=%d/%d tilt_full=\"%s\"",
                       (long)cfg.div_max, (long)cfg.live_win, cfg.padsel, cfg.padsel_alternate ? 1 : 0, (long)cfg.window_cap, cfg.tilt_level, (int)cfg.tilt.levels,
                       r14wire::tilt_line(cfg.tilt, cfg.tilt.levels).c_str());
    {
        std::lock_guard<std::mutex> g(m_stat_lock);
        m_stat = R14LinkStatus();
        m_stat.port = cfg.port; m_stat.simulated = sim; m_stat.dry = cfg.dry; m_stat.token = cfg.token; m_stat.open = true; m_stat.six = cfg.six;
        m_stat.expect_builds = builds; m_stat.token_auto = cfg.token_auto;   // APP39b
        m_stat.port_resolved = resolved;                                      // APP48
        m_stat.live6 = cfg.live6; m_stat.tilt_level = cfg.tilt_level; m_stat.padsel_next = cfg.padsel; m_stat.live_win = cfg.live_win;
        m_stat.cueax_plan = std::string(r14wire::cueax_mode_name(cfg.cueax.mode)) + (cfg.cueax.mode == r14wire::CUEAX_NONE ? "" : " " + r14wire::cueax_text(cfg.cueax.want)) +
                            (cfg.cueax.save ? " (save)" : "");
        m_stat.cueenv_plan = std::string(r14wire::cueenv_mode_name(cfg.cueenv.mode)) + (cfg.cueenv.mode == r14wire::CUEENV_NONE ? "" : " " + r14wire::cueenv_text(cfg.cueenv.want));
        m_stat.metrics_hz = cfg.metrics_hz;
    }
    {   // APP36: no live request, envelope transaction or metric carried over from an earlier open.
        std::lock_guard<std::mutex> s(m_set_lock); m_lt_pending = false; m_env_req.clear();
    }
    m_lt_busy = m_lt_wait = m_lt_rb = m_lt_rb_wait = false; m_lt_i = 0; m_t_lt_start = -1; m_lt_replies.clear();
    m_env_lines.clear(); m_env_i = 0; m_env_busy = m_env_wait = m_env_check = m_env_save = m_env_saved_ok = false; m_env_prefix.clear(); m_env_fail.clear();
    m_env_judge = m_env_judge_saved = m_env_match = m_env_arm = false;
    m_t_livem = m_t_run_cl = m_t_cl_slew = 0; m_cl_asked_run = m_cl_read_req = m_cl_rb_open = false;
    { std::lock_guard<std::mutex> g(m_stat_lock); m_metrics.clear(); }
    {
        std::lock_guard<std::mutex> g(m_tl_lock); m_tune_log.clear();
        if (m_tune_jsonl) { fclose(m_tune_jsonl); m_tune_jsonl = nullptr; }
        if (cfg.live6 && !logp.empty()) {   // APP36: live_tune.jsonl next to r14.log (one JSON object per live request)
            const size_t k = logp.find_last_of("/\\");
            const std::string jp = (k == std::string::npos ? std::string() : logp.substr(0, k + 1)) + "live_tune.jsonl";
            m_tune_jsonl = fopen(jp.c_str(), "a");
            std::lock_guard<std::mutex> g2(m_stat_lock); m_stat.tune_log_path = m_tune_jsonl ? jp : std::string();
        }
    }
    {   // APP37: no homing action carried over from an earlier open.
        std::lock_guard<std::mutex> s(m_set_lock); m_hm_req.clear();
    }
    m_hm_busy = m_hm_wait = m_hm_tx = m_hm_keep = m_hm_got_end = false; m_hm_step = H_NONE; m_hm_lines.clear(); m_hm_i = 0;
    m_hm_prefix.clear(); m_hm_fail.clear(); m_hm_refused.clear(); m_hm_note.clear(); m_hm_arm = 0; m_t_hall = 0; m_hm_t_sk = 0;
    m_hall_req.store(false); m_hm_stop_req.store(false);
    m_hm_got_end6 = false; m_hm_end6 = r14wire::Seek6End(); m_hm_sk6 = r14wire::Seek6Status(); m_hm_t_sk6 = 0; m_hm_refused_axis = -1;   // APP39
    m_keep_on.store(false); m_keep_arm.store(0); m_keep_sent.store(0); m_keep_gap_max_us.store(0); m_keep_quit.store(false);
    m_keep_stall_us.store(0); m_keep_stall_stops.store(0); m_keep_stall_flag.store(false);
    m_keep_stall_on.store(true); m_seek_no_lease = false; m_keep_mark.store(0); m_keep_marked.store(false);   // APP40: until COM:BUILD? says otherwise
    m_no_lease = false;   // APP41: until COM:BUILD? says homing=41 keep_ms=0
    m_no_run_cap.store(false);   // build 45: the run time limit applies until COM:BUILD? says run_cap=0
    // Build 43: no profile rule until COM:BUILD? says profile=1; the open's profile is the next arm's (setProfile changes it).
    m_prof_caps.store(false); m_prof_on = false; m_prof_run = R14ProfileArm();
    m_fix_caps.store(false); m_tick_run = false;   // build 44
    { std::lock_guard<std::mutex> g(m_set_lock); m_prof_next = cfg.profile; }
    m_home39 = m_home_ask = m_home_refused_flag = false; m_t_home_ask = 0;   // APP39 needs-home
    m_guard42 = m_drop42 = m_hm_drop = m_hm_got_drop_end = false; m_t_hint_ask = 0;                                       // APP42: until COM:BUILD? says homing=42
    m_home37 = false; m_t_pcb = 0; m_last_board_reason.clear();               // APP39 PCB status
    m_fd_req.store(0); m_fd_busy = m_fd_wait = m_fd_want = m_fd_tx = false; m_fd_t0 = m_fd_t_stat = 0; m_fd_fail.clear();   // APP39b field
    m_token_pending = cfg.token_auto;                                          // APP39b: the board's token at its first COM:STATUS
    {   // APP35: no COM:CUEAX transaction or judgement carried over from an earlier open.
        std::lock_guard<std::mutex> s(m_set_lock); m_cx_req.clear();
    }
    m_cx_lines.clear(); m_cx_i = 0; m_cx_busy = m_cx_wait = m_cx_check = m_cx_save = false; m_cx_prefix.clear(); m_cx_fail.clear();
    m_cx_judge = m_cx_judge_saved = m_cx_match = m_cx_saved_ok = m_cx_arm = m_cx_saved_open = m_cx_open_asked = false;
    m_tilt_level.store(cfg.tilt_level); m_padsel_next = cfg.padsel;
    m_css.store(cfg.css); m_css_arm = -1;
    { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.css_next = cfg.css; }
    m_tilt_probe = 0; m_t_tilt_probe = 0; m_have_axes = m_axes_ok = m_got_end6 = m_end6_ok = m_live6_asked = false;
    m_t_axes = m_t_status = m_t_live6 = 0; m_padsel_seen = -1; m_build = -1; m_poll_k = 0; m_caps = r14wire::BuildCaps(); m_gov_tag = false;
    m_scale = r14wire::BoardScale(); m_gear_asked = false; m_t_gear_ask = 0;
    { std::lock_guard<std::mutex> g(m_set_lock); m_set_lines.clear(); }
    m_state = CLOSED; m_have_build = m_have_status = m_status_ok = m_build_ok = false;
    m_head.store(0); m_tail.store(0); m_ring_drop.store(0); m_samples_in.store(0);
    m_req.store(0); m_quit.store(false);
    m_rx = r14wire::Deframer(); m_index.reset(); m_arm = 0; m_last_seq = 0;
    m_t_last_rx = m_t_last_tx = 0;
    m_board_state = m_board_exact = -1; m_board_reason.clear(); m_t_board_state = 0; m_axes_asked = false;
    setState(OPENING, "open");
    m_open.store(true);
    m_thread = std::thread(&R14Link::run, this);
    m_keep_thread = std::thread(&R14Link::keepRun, this);   // APP39: the homing heartbeat, idle until a homing arm is accepted
    log("EV link wait %s (port %s)", m_evented ? "events (stage 1: received data, requests, samples, the next deadline)" : "1 ms tick",
        m_port->concurrent() ? "concurrent writes" : "one lock");
#ifdef _WIN32
    // APP39: TIME_CRITICAL from here, before either thread first runs. A new thread starts at the process's base priority and
    // sets its own priority only once it is scheduled: with every core busy at a higher priority it waited for the starvation
    // boost (~4 s; r14_homing_unit with a CPU hog: the link thread sent nothing for 5.3 s after the open, READY timed out).
    SetThreadPriority((HANDLE)m_thread.native_handle(), THREAD_PRIORITY_TIME_CRITICAL);
    SetThreadPriority((HANDLE)m_keep_thread.native_handle(), THREAD_PRIORITY_TIME_CRITICAL);
#endif
    return true;
}

bool R14Link::arm(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    {
        std::lock_guard<std::mutex> g(m_stat_lock);
        if (m_stat.state != "READY" && m_stat.state != "ENDED") { err = "not ready (state " + m_stat.state + ")"; return false; }
        if (m_cfg.token_auto) {   // APP39b: a status / homing open (the PCB Status panel's Open) never streams
            err = "ARM_REFUSED_NO_TOKEN: this is a status / homing open (no session token): close it and open the link with the session token to stream; nothing sent";
            m_stat.why = "ARM_REFUSED_NO_TOKEN"; eventLocked("ARM_REFUSED_NO_TOKEN", err, qpcSeconds());
            return false;
        }
        if (!m_cfg.dry && m_stat.needs_home()) {   // APP39 needs-home: the board would refuse the motion (HOME:REFUSED NEEDS_HOME)
            char b[96]; snprintf(b, sizeof(b), "homed=0x%02x", m_stat.home_state.homed);
            err = "NEEDS_HOME: homing required (" + std::string(b) + ", lost " + m_stat.home_state.lost + "): Home all six first; nothing sent";
            m_stat.why = "ARM_REFUSED_NEEDS_HOME"; eventLocked("ARM_REFUSED_NEEDS_HOME", err, qpcSeconds());
            return false;
        }
    }
    if (!m_gate.load()) { err = "gate closed (motion off or the bound entity disabled)"; return false; }
    m_req.store(1);
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
void R14Link::stop() { if (m_open.load()) { m_req.store(2); wakeLink(); } }
// Build 43: the next arm's profile. A run in hand (setup .. streaming) on another profile (game, digest or revision) ends in order.
// Build 44 (link thread, a fixed-tick run): the newest new sample of the bound game is sent as COM:RAWT at once, unless the last
// frame went out less than 1/send_cap ago; then it waits as the pending one (a newer sample replaces it: counted tick_capped). The
// board steps its cue on its own clock on the newest sample it has; nothing here repeats, blends or fills a sample. dt_us is the
// source's time since the sample sent before (its src clock when both have one, else the host arrival times), 1000..20000.
// Build 44b: EVERY new sample of the bound game, oldest first (the ring read from tail to head), not only the newest: iRacing's
// 360 Hz sub-samples arrive six at once per 60 Hz row and each is delivered in order. A token bucket keeps the average at most
// send_cap a second and lets a burst of up to kTickBurst go at once; when more than kTickBurst wait, the OLDEST is dropped
// (tick_capped), so a source above the cap keeps its newest data flowing.
void R14Link::tickStep(double now) {
    const uint64_t head = m_head.load(std::memory_order_acquire);
    uint64_t tail = m_tail.load(std::memory_order_relaxed);
    if (head != tail) {
        uint64_t lost = 0, other = 0, taken = 0, order = 0, dropped = 0; double age = 0;
        if (head - tail > RING) { lost = head - tail - RING; tail = head - RING; }
        for (; tail != head; ++tail) {
            const R14Sample s = m_ring[tail % RING];
            age = (now - s.t_host_s) * 1000.0;
            if (s.game != m_prof_run.game) { m_last_seq = s.seq; ++other; continue; }
            if (!(s.seq > m_last_seq || m_last_seq == 0)) { ++order; continue; }
            m_last_seq = s.seq;
            m_tick_q.push_back(s); ++taken;
            while (int(m_tick_q.size()) > kTickQueue) { m_tick_q.pop_front(); ++dropped; }
        }
        m_tail.store(head, std::memory_order_release);
        m_tick_in += taken;
        std::lock_guard<std::mutex> g(m_stat_lock);
        m_stat.decimated += lost; m_stat.last_sample_age_ms = age; m_stat.profile_dropped += other;
        m_stat.tick_in += taken; m_stat.tick_order_err += order; m_stat.tick_capped += dropped;
    }
    const int cap = m_prof_run.send_cap >= 50 && m_prof_run.send_cap <= 1000 ? m_prof_run.send_cap : 500;
    if (m_tick_tok_t <= 0) { m_tick_tok_t = now; m_tick_tokens = kTickBurst; }
    m_tick_tokens += (now - m_tick_tok_t) * double(cap); m_tick_tok_t = now;
    if (m_tick_tokens > kTickBurst) m_tick_tokens = kTickBurst;
    while (!m_tick_q.empty() && m_tick_tokens >= 1.0) {
        m_tick_pend = m_tick_q.front(); m_tick_q.pop_front(); m_tick_tokens -= 1.0;
        tickSend(now);
    }
    m_tick_pending = !m_tick_q.empty();
}
// One COM:RAWT of m_tick_pend. dt_us: the source's time since the sample sent before (its src clock when both have one, else the
// host arrival times), 1000..20000.
void R14Link::tickSend(double now) {
    const R14Sample& s = m_tick_pend;
    double dt = 10000.0;
    if (m_tick_have_prev) {
        if (s.has_src && m_tick_prev_src && s.src_us > m_tick_prev_src && !s.resync) dt = double(s.src_us - m_tick_prev_src);
        else dt = (s.t_host_s - m_tick_prev_t) * 1e6;
    }
    if (dt < 1000.0) dt = 1000.0; else if (dt > 20000.0) dt = 20000.0;
    int32_t v[6]; int bad = 0;
    r14wire::normalize(s.pct, m_cfg.sign, m_cfg.gain, v, &bad);
    m_raw_line = r14wire::rawt_line(m_cfg.token, m_arm, uint32_t(std::lround(dt)), ++m_tick_n, v, m_prof_run.game);
    if (send(m_raw_line, now)) m_t_last_keep = now;
    m_tick_last_tx = now; m_t_last_sample = now;
    m_tick_prev_src = s.has_src ? s.src_us : 0; m_tick_prev_t = s.t_host_s; m_tick_have_prev = true; m_tick_pending = false;
    if (m_state == HOLDING) setState(STREAMING, m_no_lease ? "DATA_AGAIN_BOARD_RAMPS_IN" : "DATA_AGAIN");
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.last_n = m_tick_n; m_stat.bad_values += uint64_t(bad); m_stat.tick_tx++;
}

void R14Link::setProfile(const R14ProfileArm& p) {
    bool stop = false;
    {
        std::lock_guard<std::mutex> s(m_set_lock);
        const R14ProfileArm& o = m_prof_next;
        stop = o.set != p.set || o.game != p.game || o.digest != p.digest || o.rev != p.rev;
        m_prof_next = p;
    }
    {
        std::lock_guard<std::mutex> g(m_stat_lock);
        if (m_stat.profile_state != "VERIFIED" && m_stat.profile_state != "BINDING") {
            m_stat.profile_state = !p.set ? "" : m_prof_caps.load() ? "PENDING" : (m_open.load() ? "NOT_VERIFIABLE" : "PENDING");
            m_stat.profile_game = p.game; m_stat.profile_key = p.key; m_stat.profile_name = p.name;
            m_stat.profile_digest_app = p.set ? r14wire::hex8(p.digest) : std::string(); m_stat.profile_canon_app = p.canon;
        }
    }
    if (stop) bumpStop();   // a run bound to the previous profile (if any) ends in order; between runs nothing happens
}
R14ProfileArm R14Link::profile() const { std::lock_guard<std::mutex> s(m_set_lock); return m_prof_next; }

bool R14Link::setTiltLevel(int level, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!m_cfg.live6) { err = "tilt level: the live6 option only (six: COM:TILT in the setup)"; return false; }
    if (const char* why = r14wire::tilt_refusal(m_cfg.tilt, level, m_cfg.six_bounds)) { err = std::string("tilt level refused: ") + why; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "FAULT" && m_stat.state != "OPENING") {
        err = "tilt level: between runs only (state " + m_stat.state + ")"; return false;
    }
    m_tilt_level.store(level); m_stat.tilt_level = level;
    return true;
}
bool R14Link::setCss(int css, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!m_cfg.live6) { err = "css: the live6 option only"; return false; }
    if (css < -1 || css > 1) { err = "css: -1 (board's setting), 0 or 1"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "FAULT" && m_stat.state != "OPENING") {
        err = "css: between runs only (state " + m_stat.state + ")"; return false;
    }
    m_css.store(css); m_stat.css_next = css;
    return true;
}
bool R14Link::setAxisShaping(const tune::AxisShape& shape, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::string why;
    if (!shape.valid(100, &why)) { err = "shaping: " + why; return false; }
    // APP35: one cue engine, the ESP. The board feed stays raw; per-axis gain and low-pass are board
    // settings (COM:CUEAX, the wizard's ESP cue page). Clearing (identity) is always taken.
    if (shape.any() && !m_cfg.allow_app_shaping) {
        err = "shaping: the app does not filter the board feed (one cue engine: the ESP). Set per-axis gain and low-pass on the board: ESP cue page (COM:CUEAX)";
        return false;
    }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "FAULT" && m_stat.state != "OPENING") {
        err = "shaping: between runs only (state " + m_stat.state + ")"; return false;
    }
    { std::lock_guard<std::mutex> s(m_shape_lock); m_shape_next = shape; }
    m_stat.shape_next = shape.any() ? shape.text() : "identity";
    return true;
}
bool R14Link::setGovernor(const r14wire::GovSetting* gov, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!m_cfg.live6) { err = "governor: the live6 option only (it sits in the six-axis pose stage)"; return false; }
    std::string line;
    if (gov) {
        // vmax 0: the run's own LIVE vmax, filled in at the arm (gov REVIEW F6: the governor plans to the lanes' speed).
        r14wire::GovSetting chk = *gov; if (chk.vmax == 0) chk.vmax = 500000;
        if (const char* why = r14wire::gov_refusal(chk)) { err = std::string("governor refused: ") + why; return false; }
        line = r14wire::gov_line(chk);
        if (gov->vmax == 0) { const size_t k = line.find(" vmax 500000"); if (k != std::string::npos) line.replace(k, 12, " vmax <the run's LIVE vmax>"); }
    }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "FAULT" && m_stat.state != "OPENING") {
        err = "governor: between runs only (state " + m_stat.state + ")"; return false;
    }
    { std::lock_guard<std::mutex> s(m_shape_lock); m_gov_has = gov != nullptr; if (gov) m_gov_next = *gov; }
    m_stat.gov_next = line;
    return true;
}
void R14Link::beginGovRun() {
    // One-shot: the setting this arm sent is spent; the next arm sends the governor OFF unless a new setting is sent.
    { std::lock_guard<std::mutex> s(m_shape_lock); m_gov_has = false; }
    if (m_gov_sending) log("EV gov run %s", r14wire::gov_line(m_gov_sent).c_str());
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.gov_next.clear();
}
void R14Link::beginShapeRun() {
    // REVIEW R1: one-shot. This run takes the next shape and the next is identity again.
    tune::AxisShape s;
    { std::lock_guard<std::mutex> g(m_shape_lock); s = m_shape_next; m_shape_next = tune::AxisShape(); }
    const bool raw = m_raw_next.exchange(false);   // the engine's motion test: this run's samples go as they are (no recipe shaping)
    if (raw) s = tune::AxisShape();
    else if (!s.any() && m_cfg.shape_each_arm) s = m_cfg.shape;   // the session recipe's shaping, every arm
    m_shape_on = s.any();
    m_shaper.start(s, 100);
    if (m_shape_on) log("EV shape %s", s.text().c_str());
    else if (m_shape_prev) log("EV shape identity");
    m_shape_prev = m_shape_on;
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.shape_run = m_shape_on ? s.text() : "identity";
    m_stat.shape_next = "identity";
}
void R14Link::estop() { if (m_open.load()) { m_req.store(3); wakeLink(); } }
// APP35: the ESP cue page (COM:CUEAX). Queued for the link thread, which runs one line at a time and waits for each reply.
static const char* cueax_page_refusal(const R14LinkStatus& st, bool six, bool busy) {
    if (six) return "the six option (engine-0 RAW) has no COM:CUEAX";
    if (!r14wire::cueax_build(st.board_build)) return "the board is not build 35 (COM:CUEAX needs build 35)";
    if (st.state != "READY" && st.state != "ENDED") return "between runs only";
    if (busy) return "a COM:CUEAX write or read is in hand";
    return nullptr;
}
bool R14Link::cueaxWrite(const r14wire::CueAxes& want, bool save, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!want.valid()) { err = "values out of the board's bounds (gain 0..2000 milli, lp -1, 0 or 500..20000 mHz)"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (const char* w = cueax_page_refusal(m_stat, m_cfg.six, m_stat.cueax_op == "busy")) { err = std::string("cueax: ") + w + " (state " + m_stat.state + ")"; return false; }
    std::lock_guard<std::mutex> s(m_set_lock);
    CueAxReq r; r.write = true; r.save = save; r.want = want;
    m_cx_req.push_back(r);
    m_stat.cueax_op = "busy"; m_stat.cueax_op_msg = save ? "writing and saving" : "writing";
    m_stat.cueax_op_want = r14wire::cueax_text(want);
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::cueaxRead(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (const char* w = cueax_page_refusal(m_stat, m_cfg.six, m_stat.cueax_op == "busy")) { err = std::string("cueax: ") + w + " (state " + m_stat.state + ")"; return false; }
    std::lock_guard<std::mutex> s(m_set_lock);
    m_cx_req.push_back(CueAxReq());
    m_stat.cueax_op = "busy"; m_stat.cueax_op_msg = "reading";
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
// Link thread, READY / ENDED: start a queued transaction, or take the next step of the one in hand.
void R14Link::cueaxStep(double now) {
    auto finish = [&](bool ok, const std::string& msg) {
        m_cx_busy = m_cx_wait = false;
        log("EV cueax %s %s", ok ? "ok" : "failed", msg.c_str());
        std::lock_guard<std::mutex> g(m_stat_lock); m_cx_judge = false; m_stat.cueax_op = ok ? "ok" : "failed"; m_stat.cueax_op_msg = msg;
    };
    if (!m_cx_busy) {
        CueAxReq r; bool have = false;
        { std::lock_guard<std::mutex> s(m_set_lock); if (!m_cx_req.empty()) { r = m_cx_req.front(); m_cx_req.erase(m_cx_req.begin()); have = true; } }
        if (!have) return;
        m_cx_lines.clear();
        if (r.write) { m_cx_lines = r14wire::cueax_lines(r.want); if (r.save) m_cx_lines.push_back("COM:CUEAX SAVE"); }
        m_cx_lines.push_back("COM:CUE?"); m_cx_lines.push_back("COM:CUEAX?");
        m_cx_i = 0; m_cx_busy = true; m_cx_wait = false; m_cx_fail.clear();
        m_cx_check = r.write; m_cx_save = r.save; m_cx_want = r.want;
        log("EV cueax %s%s want=%s", r.write ? "write" : "read", r.save ? "+save" : "", r.write ? r14wire::cueax_text(r.want).c_str() : "-");
    }
    if (m_cx_wait) { if (now - m_cx_t > 1.0) finish(false, "no reply to " + m_cx_lines[m_cx_i - 1]); return; }
    if (!m_cx_fail.empty()) {
        const std::string f = m_cx_fail; m_cx_fail.clear();
        if (m_cx_lines[m_cx_i - 1] == "COM:CUEAX SAVE") {   // the board's own CUEAX:saved= line says what the store holds now
            std::string sv; { std::lock_guard<std::mutex> g(m_stat_lock); sv = m_stat.cueax_saved; }
            finish(false, "SAVE not taken: " + (sv.empty() ? std::string("(no CUEAX:saved line)") : sv) + " (" + f + ")");
        } else finish(false, f + " (" + m_cx_lines[m_cx_i - 1] + ")");
        return;
    }
    if (m_cx_i > 0) {
        const std::string& prev = m_cx_lines[m_cx_i - 1];
        if (prev == "COM:CUEAX SAVE" && !m_cx_saved_ok) { std::string sv; { std::lock_guard<std::mutex> g(m_stat_lock); sv = m_stat.cueax_saved; } finish(false, "SAVE not taken: " + sv); return; }
        if (prev == "COM:CUEAX?" && m_cx_check) {
            bool match; std::string why; { std::lock_guard<std::mutex> g(m_stat_lock); match = m_cx_match; why = m_stat.cueax_why; }
            if (!match) { finish(false, "readback differs: " + why); return; }
        }
    }
    if (m_cx_i < m_cx_lines.size()) {
        const std::string l = m_cx_lines[m_cx_i++];
        m_cx_prefix = l == "COM:CUEAX?" ? "CUEAX:gain_milli=" : l == "COM:CUE?" ? "CUE:" : "COM:ACCEPT kind=12 ";
        if (l == "COM:CUEAX SAVE") m_cx_saved_ok = false;
        if (l == "COM:CUEAX?") { std::lock_guard<std::mutex> g(m_stat_lock); m_cx_judge = m_cx_check; m_cx_judge_want = m_cx_want; m_cx_judge_saved = m_cx_save; m_cx_match = false; }
        m_cx_wait = true; m_cx_t = now;
        if (!send(l, now)) { m_cx_wait = false; finish(false, "refused to send " + l); }
        return;
    }
    finish(true, m_cx_check ? std::string("the board holds ") + r14wire::cueax_text(m_cx_want) + (m_cx_save ? ", saved" : ", not saved (RAM until the next boot)") : "read");
}
// ── APP36, build 36: live tuning (COM:CUELIVE), the envelope (COM:CUEENV), the metrics window (COM:LIVEM?) ──
namespace {
std::string jstr(const std::string& v) {   // a JSON string literal
    std::string o = "\"";
    for (unsigned char ch : v) {
        if (ch == '"' || ch == '\\') { o += '\\'; o += char(ch); }
        else if (ch < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", ch); o += b; }
        else o += char(ch);
    }
    return o + "\"";
}
std::string jarr(const std::vector<std::string>& v) { std::string o = "["; for (size_t i = 0; i < v.size(); ++i) o += (i ? "," : "") + jstr(v[i]); return o + "]"; }
}  // namespace
void R14Link::tuneLogWrite(const std::string& json) {
    std::lock_guard<std::mutex> g(m_tl_lock);
    m_tune_log.push_back(json);
    while (m_tune_log.size() > 200) m_tune_log.pop_front();
    if (m_tune_jsonl) { fprintf(m_tune_jsonl, "%s\n", json.c_str()); fflush(m_tune_jsonl); }
}
std::vector<std::string> R14Link::tuneLog(size_t n) const {
    std::lock_guard<std::mutex> g(m_tl_lock);
    const size_t k = m_tune_log.size() > n ? m_tune_log.size() - n : 0;
    return std::vector<std::string>(m_tune_log.begin() + long(k), m_tune_log.end());
}
std::vector<r14wire::LiveMetrics> R14Link::metrics(uint64_t since_seq, size_t max_n) const {
    std::vector<r14wire::LiveMetrics> v;
    std::lock_guard<std::mutex> g(m_stat_lock);
    for (const auto& m : m_metrics) if (m.seq_app > since_seq) v.push_back(m);
    if (v.size() > max_n) v.erase(v.begin(), v.begin() + long(v.size() - max_n));
    return v;
}
bool R14Link::tiltLevelK(int level, int32_t& k_surge, int32_t& k_sway, std::string& err) const {
    if (level < 0 || level > m_cfg.tilt.levels) { err = "tilt_level: 0.." + std::to_string(m_cfg.tilt.levels) + " (the open's tilt profile)"; return false; }
    k_surge = int32_t(r14wire::tilt_k_at(m_cfg.tilt.k_surge, level, m_cfg.tilt.levels));
    k_sway = int32_t(r14wire::tilt_k_at(m_cfg.tilt.k_sway, level, m_cfg.tilt.levels));
    return true;
}
bool R14Link::liveTune(const r14wire::LiveTune& want, const std::string& src, const std::string& note, long long* id, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    bool bad = false;
    const std::vector<std::string> lines = r14wire::cuelive_lines(want, &bad);
    std::string why;
    R14LinkStatus st; { std::lock_guard<std::mutex> g(m_stat_lock); st = m_stat; }
    if (!m_cfg.live6) why = "live tuning: the live6 option only";
    else if (!r14wire::cuelive_build(st.board_build)) why = "live tuning: the board is not build 36 (COM:CUELIVE needs build 36)";
    else if (st.state != "STREAMING" && st.state != "HOLDING") why = "live tuning: only while a run streams (state " + st.state + ")";
    else if (bad) why = "live tuning: a value out of the firmware's bounds (nothing sent)";
    else if (lines.empty()) why = "live tuning: nothing asked";
    else if (src.empty() || src.size() > 16 || note.size() > 400) why = "live tuning: src 1..16 characters, note at most 400";
    else {
        const r14wire::CueEnvReply er = r14wire::parse_cueenv(st.cueenv_board);
        const r14wire::CueLiveAxReply ax = r14wire::parse_cuelive_ax(st.cuelive_ax_board);
        if (er.ok) { if (const char* w = r14wire::live_tune_env_refusal(want, er.env, ax.ok ? ax.follow : nullptr)) why = std::string("outside the board's envelope (") + w + "): nothing sent"; }
    }
    long long my = 0; bool merged = false;
    {   // lock order: never m_stat_lock inside m_set_lock here (cueaxWrite takes m_stat_lock first)
        std::lock_guard<std::mutex> s(m_set_lock);
        my = ++m_lt_ids;
        if (why.empty()) {
            merged = m_lt_pending;
            m_lt_next = LtReq(); m_lt_next.id = my; m_lt_next.src = src; m_lt_next.note = note; m_lt_next.lines = lines; m_lt_next.t_req = qpcSeconds();
            m_lt_pending = true;
        }
    }
    if (why.empty()) {
        std::lock_guard<std::mutex> g(m_stat_lock);
        m_stat.cuelive_requests++; if (merged) m_stat.cuelive_merged++;
        m_stat.cuelive_op = "busy"; m_stat.cuelive_op_id = my; m_stat.cuelive_op_msg = "queued: " + lines.front() + (lines.size() > 1 ? " (+" + std::to_string(lines.size() - 1) + ")" : "");
    }
    if (merged) log("EV live id=%lld src=%s replaces a request not started yet (merged)", my, src.c_str());
    if (id) *id = my;
    if (!why.empty()) {
        char b[64]; snprintf(b, sizeof(b), "%.6f", qpcSeconds());
        tuneLogWrite(std::string("{\"t\":") + b + ",\"id\":" + std::to_string(my) + ",\"src\":" + jstr(src) + ",\"note\":" + jstr(note) + ",\"lines\":" + jarr(lines) +
                     ",\"outcome\":\"refused_app\",\"msg\":" + jstr(why) + ",\"before\":{\"cuelive\":" + jstr(st.cuelive_board) + ",\"ax\":" + jstr(st.cuelive_ax_board) +
                     "},\"envelope\":" + jstr(st.cueenv_board) + ",\"state\":" + jstr(st.state) + "}");
        log("EV live id=%lld src=%s refused_app %s", my, src.c_str(), why.c_str());
        err = why; return false;
    }
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
// Link thread. streaming: STREAMING / HOLDING (lines may go); otherwise a request in hand ends "run ended".
void R14Link::liveStep(double now, bool streaming) {
    if (!m_caps.cuelive) return;
    if (!streaming) {
        if (m_lt_busy) liveFinish("failed", "the run ended before the request was done");
        bool drop = false; LtReq r;
        { std::lock_guard<std::mutex> s(m_set_lock); if (m_lt_pending) { drop = true; r = m_lt_next; m_lt_pending = false; } }
        if (drop) { m_lt_cur = r; m_lt_busy = true; m_lt_replies.clear(); m_lt_before.clear(); m_lt_before_ax.clear(); liveFinish("failed", "the run ended before the request started"); }
        return;
    }
    if (!m_lt_busy) {
        if (m_t_lt_start >= 0 && now - m_t_lt_start < 0.2) return;   // at most 5 requests a second
        LtReq r; bool have = false;
        { std::lock_guard<std::mutex> s(m_set_lock); if (m_lt_pending) { r = m_lt_next; m_lt_pending = false; have = true; } }
        if (!have) return;
        m_lt_cur = r; m_lt_busy = true; m_lt_i = 0; m_lt_wait = m_lt_rb = m_lt_rb_wait = false; m_lt_replies.clear(); m_lt_fail.clear(); m_lt_refused.clear();
        m_t_lt_start = now; m_lt_pre = true; m_lt_t = now;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_rb_wait = true; m_stat.cuelive_op_msg = "reading the board first"; }
        log("EV live id=%lld src=%s start lines=%d note=%s", r.id, r.src.c_str(), int(r.lines.size()), r.note.c_str());
        // Before: the board's live values read fresh (COM:CUELIVE?), not an older poll.
        if (!send("COM:CUELIVE?", now)) { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_rb_wait = false; }
        return;
    }
    if (m_lt_pre) {
        bool got; { std::lock_guard<std::mutex> g(m_stat_lock); got = !m_lt_rb_wait; }
        if (!got && now - m_lt_t < 0.5) return;
        m_lt_pre = false;
        std::lock_guard<std::mutex> g(m_stat_lock);
        m_lt_before = got ? m_stat.cuelive_board : "(no readback in 0.5 s) " + m_stat.cuelive_board; m_lt_before_ax = m_stat.cuelive_ax_board; m_stat.cuelive_op_msg = "sending";
    }
    if (m_lt_wait) {
        std::string ans; { std::lock_guard<std::mutex> g(m_stat_lock); ans = m_lt_answer; }
        if (ans.empty()) { if (now - m_lt_t > 0.5) { m_lt_wait = false; m_lt_replies.push_back("(no reply in 0.5 s)"); m_lt_fail = "no reply to " + m_lt_cur.lines[m_lt_i - 1]; } else return; }
        else {
            m_lt_wait = false; m_lt_replies.push_back(ans);
            const r14wire::CueLiveAnswer a = r14wire::parse_cuelive_answer(ans);
            if (a.ok && !a.taken && m_lt_refused.empty()) m_lt_refused = a.why;
            if (!a.ok) m_lt_fail = "the board answered " + ans;
            std::lock_guard<std::mutex> g(m_stat_lock); if (a.ok && a.taken) m_stat.cuelive_taken++; else if (a.ok) m_stat.cuelive_refused++;
        }
    }
    if (m_lt_rb_due > 0) {   // the readback goes 50 ms after the last answer: the board takes its slot at its next frame
        if (now < m_lt_rb_due) return;
        m_lt_rb_due = 0;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_rb_wait = true; }
        m_lt_rb = true; m_lt_t = now;
        if (!send("COM:CUELIVE?", now)) { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_rb_wait = false; }
        return;
    }
    if (m_lt_rb) {
        bool got; { std::lock_guard<std::mutex> g(m_stat_lock); got = !m_lt_rb_wait; }
        if (!got && now - m_lt_t < 0.5) return;
        m_lt_rb = false;
        liveFinish(!m_lt_fail.empty() ? "failed" : !m_lt_refused.empty() ? "refused" : "ok", !m_lt_fail.empty() ? m_lt_fail : !m_lt_refused.empty() ? m_lt_refused : std::string(got ? "taken; read back" : "taken; no readback in 0.5 s"));
        return;
    }
    if (m_lt_i < m_lt_cur.lines.size() && m_lt_fail.empty() && m_lt_refused.empty()) {   // the first refusal ends the request
        const std::string l = m_lt_cur.lines[m_lt_i++];
        { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_answer.clear(); m_stat.cuelive_lines++; }
        m_lt_wait = true; m_lt_t = now;
        if (!send(l, now)) { m_lt_wait = false; m_lt_fail = "refused to send " + l; }
        return;
    }
    // Every line answered (or a failure): read the live values back (the board's truth after the change), 50 ms on.
    m_lt_rb_due = now + 0.05;
}
void R14Link::liveFinish(const std::string& outcome, const std::string& msg) {
    m_lt_busy = m_lt_wait = m_lt_rb = m_lt_pre = false; m_lt_rb_due = 0;
    if (outcome == "ok") m_lt_settle_id = m_lt_cur.id;   // the board's values once the glide has ended are logged too (settled)
    R14LinkStatus st; { std::lock_guard<std::mutex> g(m_stat_lock); m_lt_rb_wait = false; st = m_stat; }
    std::string metrics; { std::lock_guard<std::mutex> g(m_stat_lock); metrics = m_stat.livem_board; }
    char b[64]; snprintf(b, sizeof(b), "%.6f", qpcSeconds());
    char lat[64]; snprintf(lat, sizeof(lat), "%.4f", m_t_lt_start >= 0 ? qpcSeconds() - m_lt_cur.t_req : 0.0);
    tuneLogWrite(std::string("{\"t\":") + b + ",\"id\":" + std::to_string(m_lt_cur.id) + ",\"src\":" + jstr(m_lt_cur.src) + ",\"note\":" + jstr(m_lt_cur.note) +
                 ",\"lines\":" + jarr(m_lt_cur.lines) + ",\"replies\":" + jarr(m_lt_replies) + ",\"outcome\":" + jstr(outcome) + ",\"msg\":" + jstr(msg) +
                 ",\"latency_s\":" + lat + ",\"before\":{\"cuelive\":" + jstr(m_lt_before) + ",\"ax\":" + jstr(m_lt_before_ax) + "},\"after\":{\"cuelive\":" + jstr(st.cuelive_board) +
                 ",\"ax\":" + jstr(st.cuelive_ax_board) + "},\"metrics\":" + jstr(metrics) + ",\"envelope\":" + jstr(st.cueenv_board) + ",\"run_s\":" + std::to_string(st.run_s) + "}");
    log("EV live id=%lld src=%s %s %s before=%s after=%s", m_lt_cur.id, m_lt_cur.src.c_str(), outcome.c_str(), msg.c_str(), m_lt_before.c_str(), st.cuelive_board.c_str());
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.cuelive_op_id == m_lt_cur.id) { m_stat.cuelive_op = outcome == "refused" ? "refused " + msg : outcome; m_stat.cuelive_op_msg = msg; }
}
static const char* cueenv_page_refusal(const R14LinkStatus& st, bool six, bool busy) {
    if (six) return "the six option (engine-0 RAW) has no COM:CUEENV";
    if (!r14wire::cuelive_build(st.board_build)) return "the board is not build 36 (COM:CUEENV needs build 36)";
    if (st.state != "READY" && st.state != "ENDED") return "between runs only";
    if (busy) return "a COM:CUEENV write or read is in hand";
    return nullptr;
}
bool R14Link::cueenvWrite(const r14wire::CueEnv& want, bool save, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!want.valid()) { err = "envelope out of the firmware's bounds (R14CueLive.h Env::valid)"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (const char* w = cueenv_page_refusal(m_stat, m_cfg.six, m_stat.cueenv_op == "busy")) { err = std::string("cueenv: ") + w + " (state " + m_stat.state + ")"; return false; }
    std::lock_guard<std::mutex> s(m_set_lock);
    EnvReq r; r.write = true; r.save = save; r.want = want;
    m_env_req.push_back(r);
    m_stat.cueenv_op = "busy"; m_stat.cueenv_op_msg = save ? "writing and saving" : "writing";
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::cueenvRead(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (const char* w = cueenv_page_refusal(m_stat, m_cfg.six, m_stat.cueenv_op == "busy")) { err = std::string("cueenv: ") + w + " (state " + m_stat.state + ")"; return false; }
    std::lock_guard<std::mutex> s(m_set_lock);
    m_env_req.push_back(EnvReq());
    m_stat.cueenv_op = "busy"; m_stat.cueenv_op_msg = "reading";
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::cueliveRead(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (!r14wire::cuelive_build(m_stat.board_build)) { err = "the board is not build 36"; return false; }
    m_cl_read_req = true;
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
// Link thread, READY / ENDED: the envelope transaction (cueaxStep's pattern).
void R14Link::cueenvStep(double now) {
    auto finish = [&](bool ok, const std::string& msg) {
        m_env_busy = m_env_wait = false;
        log("EV cueenv %s %s", ok ? "ok" : "failed", msg.c_str());
        std::lock_guard<std::mutex> g(m_stat_lock); m_env_judge = false; m_stat.cueenv_op = ok ? "ok" : "failed"; m_stat.cueenv_op_msg = msg;
    };
    if (!m_env_busy) {
        EnvReq r; bool have = false;
        { std::lock_guard<std::mutex> s(m_set_lock); if (!m_env_req.empty()) { r = m_env_req.front(); m_env_req.erase(m_env_req.begin()); have = true; } }
        if (!have) return;
        m_env_lines.clear();
        if (r.write) { m_env_lines = r14wire::cueenv_lines(r.want); if (r.save) m_env_lines.push_back("COM:CUEENV SAVE"); }
        m_env_lines.push_back("COM:CUEENV?");
        m_env_i = 0; m_env_busy = true; m_env_wait = false; m_env_fail.clear();
        m_env_check = r.write; m_env_save = r.save; m_env_want = r.want;
        log("EV cueenv %s%s want=%s", r.write ? "write" : "read", r.save ? "+save" : "", r.write ? r14wire::cueenv_text(r.want).c_str() : "-");
    }
    if (m_env_wait) { if (now - m_env_t > 1.0) finish(false, "no reply to " + m_env_lines[m_env_i - 1]); return; }
    if (!m_env_fail.empty()) {
        const std::string f = m_env_fail; m_env_fail.clear();
        if (m_env_lines[m_env_i - 1] == "COM:CUEENV SAVE") { std::string sv; { std::lock_guard<std::mutex> g(m_stat_lock); sv = m_stat.cueenv_saved; } finish(false, "SAVE not taken: " + sv + " (" + f + ")"); }
        else finish(false, f + " (" + m_env_lines[m_env_i - 1] + ")");
        return;
    }
    if (m_env_i > 0) {
        const std::string& prev = m_env_lines[m_env_i - 1];
        if (prev == "COM:CUEENV SAVE" && !m_env_saved_ok) { std::string sv; { std::lock_guard<std::mutex> g(m_stat_lock); sv = m_stat.cueenv_saved; } finish(false, "SAVE not taken: " + sv); return; }
        if (prev == "COM:CUEENV?" && m_env_check) {
            bool match; std::string why; { std::lock_guard<std::mutex> g(m_stat_lock); match = m_env_match; why = m_stat.cueenv_why; }
            if (!match) { finish(false, "readback differs: " + why); return; }
        }
    }
    if (m_env_i < m_env_lines.size()) {
        const std::string l = m_env_lines[m_env_i++];
        m_env_prefix = l == "COM:CUEENV?" ? "CUEENV:set=" : "COM:ACCEPT kind=12 ";
        if (l == "COM:CUEENV SAVE") m_env_saved_ok = false;
        if (l == "COM:CUEENV?") { std::lock_guard<std::mutex> g(m_stat_lock); m_env_judge = m_env_check; m_env_judge_want = m_env_want; m_env_judge_saved = m_env_save; m_env_match = false; }
        m_env_wait = true; m_env_t = now;
        if (!send(l, now)) { m_env_wait = false; finish(false, "refused to send " + l); }
        return;
    }
    finish(true, m_env_check ? std::string("the board holds ") + r14wire::cueenv_text(m_env_want) + (m_env_save ? ", saved" : ", not saved (RAM until the next boot)") : "read");
}
// ── APP37, build 37: homing (COM:SEEK / COM:HOMECAL, the admin Equipment window and the control API) ──
static const char* home_refusal(const R14LinkStatus& st, bool busy) {
    if (!r14wire::homing_build(st.board_build)) return "the board is not build 37 (COM:SEEK / COM:HOMECAL need build 37 or later); nothing sent";
    if (!st.home_caps) return "the board's build is not the one expected at the open (r14_open expect_build); nothing sent";
    if (st.state != "READY" && st.state != "ENDED") return "between runs only (READY or ENDED)";
    if (busy) return "a homing action is in hand";
    if (st.field_op == "busy") return "the sensor power (field) switch is in hand";   // APP39b
    return nullptr;
}
bool R14Link::homeQueue(const HomeReq& r0, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (const char* w = home_refusal(m_stat, m_stat.home_op == "busy")) {
        err = r0.label + ": " + w + " (state " + m_stat.state + ", build " + std::to_string(m_stat.board_build) + ")"; return false;
    }
    std::lock_guard<std::mutex> s(m_set_lock);
    HomeReq r = r0; r.id = ++m_hm_ids;
    m_hm_req.push_back(r);
    m_stat.home_op = "busy"; m_stat.home_op_what = r.label; m_stat.home_op_msg = "queued"; m_stat.home_op_id = r.id; m_stat.home_step.clear();
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::readHall(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (!r14wire::homing_build(m_stat.board_build) || !m_stat.home_caps) { err = "hall: the board is not build 37 (or not the build expected); nothing sent"; return false; }
    if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "HOMING" && m_stat.state != "FAULT") { err = "hall: not while a run is in hand (state " + m_stat.state + ")"; return false; }
    m_hall_req.store(true);
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::seek(const r14wire::SeekReq& req, std::string& err) { return seek(req, true, err); }
bool R14Link::seek(const r14wire::SeekReq& req, bool explicit_args, std::string& err) {
    if (r14wire::seek_line(1, 1, req).empty()) {
        err = "seek: outside the firmware's COM:SEEK bounds (axis 0-5, dir +1|-1, mode 0|1, speed 0.1..20 deg/s, approach 0.05..2 deg/s <= speed, travel 1..270 deg, reps 1..5, timeout 5..900 s): " +
              r14wire::seek_req_text(req);
        return false;
    }
    HomeReq r; r.what = HM_SEEK; r.seek = req; r.label = req.mode == 1 ? "reference from sensor" : "seek"; r.explicit_args = explicit_args;
    return homeQueue(r, err);
}
bool R14Link::homeFinetune(int axis, int32_t offset_counts, const r14wire::SeekReq& req, std::string& err) {
    int gear = 0;
    { std::lock_guard<std::mutex> g(m_stat_lock); gear = r14wire::gear_of_ppd(m_stat.ppd_milli); }
    if (req.mode != 1 || req.axis != axis) { err = "fine-tune: the seek must be mode 1 (reference from sensor) of the same axis"; return false; }
    if (!gear) { err = "fine-tune: the board's gear is not known (COM:GEAR?)"; return false; }
    if (!r14wire::finetune_offset_ok(offset_counts, gear)) {
        err = "fine-tune: offset " + std::to_string(offset_counts) + " counts is outside +-" + std::to_string(r14wire::finetune_max_counts(gear)) + " counts (+-5 deg at gear " + std::to_string(gear) + ")";
        return false;
    }
    if (r14wire::seek_line(1, 1, req).empty()) { err = "fine-tune: outside the firmware's COM:SEEK bounds: " + r14wire::seek_req_text(req); return false; }
    const std::string l = r14wire::homecal_set_line(axis, offset_counts, req.dir, 0);
    if (l.empty()) { err = "fine-tune: no HOMECAL line for that offset"; return false; }
    HomeReq r; r.what = HM_SEEK; r.seek = req; r.line = l; r.ft = true; r.ft_off = offset_counts; r.label = "fine-tune home (slow)";
    return homeQueue(r, err);
}
bool R14Link::homeAll(const r14wire::Seek6Req& req, std::string& err) { return homeAll(req, true, err); }
bool R14Link::homeAll(const r14wire::Seek6Req& req, bool explicit_args, std::string& err) {
    if (r14wire::seek6_line(1, 1, req).empty()) {
        err = "home all: outside the firmware's COM:SEEK6 bounds (mask 1-63, mode 0|1, speed 0.1..20 deg/s, approach 0.05..2 deg/s <= speed, travel 1..270 deg, reps 1..5, "
              "timeout 5..900 s, down inside the mask): " + r14wire::seek6_req_text(req);
        return false;
    }
    if (!m_open.load()) { err = "not open"; return false; }
    {
        std::lock_guard<std::mutex> g(m_stat_lock);
        if (!m_stat.home6_caps) {
            err = "home all: the board's COM:BUILD? does not say homing=39 or later (COM:SEEK6 needs build 39; homing=" + (m_stat.homing_tag.empty() ? std::string("none") : m_stat.homing_tag) +
                  ", build " + std::to_string(m_stat.board_build) + (m_stat.home_caps ? "" : ", or not the build expected at the open") + "); nothing sent";
            return false;
        }
    }
    HomeReq r; r.what = HM_SEEK6; r.seek6 = req; r.label = req.mode == 1 ? "home all (reference from sensor)" : "home all (measure)"; r.explicit_args = explicit_args;
    return homeQueue(r, err);
}
bool R14Link::seek6Read(std::string& err) {
    { std::lock_guard<std::mutex> g(m_stat_lock); if (m_open.load() && !m_stat.home6_caps) { err = "seek6 read: the board is not homing=39 or later; nothing sent"; return false; } }
    HomeReq r; r.what = HM_CAL; r.line = "COM:SEEK6?"; r.label = "seek6 read"; return homeQueue(r, err);
}
// ── APP39b: the sensor (field) supply switch (R14:FIELD=1 / R14:FIELD=0, then R14:STATUS until field_good_local says so) ──
bool R14Link::setField(bool on, std::string& err) {
    if (!m_open.load()) { err = "sensor power: the R14 link is not open; nothing sent"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    const char* why = nullptr;
    if (!m_stat.home_caps) why = "the board is not a build 37+ board expected at the open (r14_open expect_build)";
    else if (m_stat.state != "READY" && m_stat.state != "ENDED" && m_stat.state != "FAULT") why = "between runs only (READY, ENDED or FAULT; never while streaming or homing)";
    else if (m_stat.home_op == "busy") why = "a homing action is in hand";
    else if (m_stat.cueax_op == "busy" || m_stat.cueenv_op == "busy") why = "a cue settings transaction is in hand";
    else if (m_stat.field_op == "busy") why = "a sensor power switch is in hand";
    if (why) {
        err = std::string("sensor power ") + (on ? "on" : "off") + ": " + why + " (state " + m_stat.state + "); nothing sent";
        return false;
    }
    m_stat.field_op = "busy"; m_stat.field_op_msg = std::string("queued R14:FIELD=") + (on ? "1" : "0"); m_stat.field_want = on ? 1 : 0;
    m_fd_req.store(on ? 2 : 1);
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
// APP42b: the rig_load setting (app setting; the link only reads it at a homing request's pre-reads).
void R14Link::setRigLoad(int rig_load, long long dwell_ms) {
    m_rig_load.store(rig_load == r14wire::RL_UNLOADED || rig_load == r14wire::RL_LOADED ? rig_load : r14wire::RL_UNSET);
    m_lr_dwell_ms.store(dwell_ms < 0 ? 0 : dwell_ms > 600000 ? 600000 : dwell_ms);
}
void R14Link::fieldFinish(const char* outcome, const std::string& msg) {
    m_fd_busy = m_fd_wait = false; m_fd_fail.clear();
    m_home_ask = true;   // what the switch left (OFF clears every homed bit on the board)
    log("EV field %s: %s", outcome, msg.c_str());
    std::lock_guard<std::mutex> g(m_stat_lock); m_stat.field_op = outcome; m_stat.field_op_msg = msg;
}
void R14Link::fieldStep(double now) {
    if (!m_fd_busy) {
        const int r = m_fd_req.exchange(0);
        if (!r) return;
        m_fd_busy = true; m_fd_want = r == 2; m_fd_t0 = now; m_fd_t_stat = 0; m_fd_fail.clear();
        const std::string l = m_fd_want ? "R14:FIELD=1" : "R14:FIELD=0";
        log("EV field %s requested (sensor power %s)", l.c_str(), m_fd_want ? "on" : "off");
        m_fd_wait = true;
        m_fd_tx = true; const bool ok = send(l, now); m_fd_tx = false;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.field_op_msg = "sent " + l; }
        if (!ok) fieldFinish("failed", "could not send " + l);
        return;
    }
    if (m_fd_wait) {
        if (now - m_fd_t0 > 1.0) fieldFinish("failed", std::string("no reply to R14:FIELD=") + (m_fd_want ? "1" : "0"));
        return;
    }
    if (!m_fd_fail.empty()) { fieldFinish("failed", m_fd_fail); return; }
    r14wire::HallStatus h; double hq = 0;
    { std::lock_guard<std::mutex> g(m_stat_lock); h = m_stat.hall; hq = m_stat.hall_qpc; }
    if (hq > m_fd_t0 && h.ok && h.field_good == (m_fd_want ? 1 : 0)) {
        char b[200];
        snprintf(b, sizeof(b), "sensor power %s: R14:STATUS field_good_local=%d field_fault=%d%s", m_fd_want ? "ON" : "OFF", h.field_good, h.field_fault,
                 m_fd_want ? (h.field_fault == 1 ? " (FIELD FAULT: check the field supply and its fuse)" : "") : " (the board dropped homed: Home all six after power is back)");
        fieldFinish(m_fd_want && h.field_fault == 1 ? "failed" : "ok", b);
        return;
    }
    if (now - m_fd_t0 > 3.0) {
        char b[160]; snprintf(b, sizeof(b), "R14:STATUS still says field_good_local=%d after 3 s (asked %s)", h.ok ? h.field_good : -1, m_fd_want ? "on" : "off");
        fieldFinish("failed", b); return;
    }
    if (now - m_fd_t_stat >= 0.2) { m_fd_t_stat = now; sendHome("R14:STATUS", now); }
}
bool R14Link::homecalSet(int axis, int32_t offset_counts, int dir, int clock, std::string& err) {
    const std::string l = r14wire::homecal_set_line(axis, offset_counts, dir, clock);
    if (l.empty()) { err = "homecal: axis 0-5, offset within +-270 deg in counts, dir +1|-1, clock 12, 3 or 6"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = l; r.label = "homecal set";
    return homeQueue(r, err);
}
bool R14Link::homecalOff(int axis, std::string& err) {
    const std::string l = r14wire::homecal_off_line(axis);
    if (l.empty()) { err = "homecal: axis 0-5"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = l; r.label = "homecal off";
    return homeQueue(r, err);
}
bool R14Link::homecalMax(int axis, int32_t counts, std::string& err) {
    const std::string l = r14wire::homecal_max_line(axis, counts);
    if (l.empty()) { err = "homecal max: axis 0-5, counts 0 (clear) .. 270 deg at gear 1 (375000)"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = l; r.label = "homecal max";
    return homeQueue(r, err);
}
bool R14Link::homecalSave(std::string& err) { HomeReq r; r.what = HM_CAL; r.line = "COM:HOMECAL SAVE"; r.label = "homecal save"; return homeQueue(r, err); }
bool R14Link::homecalLoad(std::string& err) { HomeReq r; r.what = HM_CAL; r.line = "COM:HOMECAL LOAD"; r.label = "homecal load"; return homeQueue(r, err); }
bool R14Link::homecalRead(std::string& err) { HomeReq r; r.what = HM_CAL; r.line = "COM:HOMECAL?"; r.label = "homecal read"; return homeQueue(r, err); }
bool R14Link::seekRead(std::string& err) { HomeReq r; r.what = HM_CAL; r.line = "COM:SEEK?"; r.label = "seek read"; return homeQueue(r, err); }
// ── Build 46: the board settings of walk home on silence and auto-home (queued as the HOMECAL lines; the board takes them between
// runs only and stores them in NVS) ──
bool R14Link::homeAfterSet(long ms, std::string& err) {
    if (!m_sil_caps.load()) { err = "the board has no silence=1 (build 46)"; return false; }
    if (!(ms == 0 || (ms >= 500 && ms <= 600000))) { err = "home_after_ms: 0 (never) or 500..600000"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = "COM:HOMEAFTER " + std::to_string(ms) + "\nCOM:SILENCE?"; r.label = "home after";
    return homeQueue(r, err);
}
bool R14Link::autohomeSet(const std::vector<std::string>& tails, std::string& err) {
    bool caps = false; { std::lock_guard<std::mutex> g(m_stat_lock); caps = m_stat.autohome_caps; }
    if (!caps) { err = "the board has no autohome=1 (build 46)"; return false; }
    HomeReq r; r.what = HM_CAL; r.label = "autohome";
    for (const std::string& t : tails) r.line += "COM:AUTOHOME " + t + "\n";
    r.line += "COM:AUTOHOME?";
    return homeQueue(r, err);
}
bool R14Link::autohomeRead(std::string& err) { HomeReq r; r.what = HM_CAL; r.line = "COM:AUTOHOME?"; r.label = "autohome read"; return homeQueue(r, err); }
// ── Build 47: the pause settings (between runs, stored by the board) and the resume of a paused run ──
bool R14Link::estopSet(const std::string& mode, long unc_md, long npause, std::string& err) {
    if (!m_es_caps.load()) { err = "the board has no estop_pause=1 (build 47)"; return false; }
    if (!mode.empty() && mode != "ramp" && mode != "wait" && mode != "stop" && mode != "rehome") { err = "mode: rehome (default), ramp, wait or stop"; return false; }
    if (unc_md >= 0 && unc_md > 5000) { err = "unc_md: 0..5000 (milli-degrees of arm; 0: any bound re-references)"; return false; }
    if (npause >= 0 && npause > 1000) { err = "npause: 0..1000 (0 = never by count)"; return false; }
    HomeReq r; r.what = HM_CAL; r.label = "pause settings";
    if (!mode.empty()) r.line += "COM:ESTOP MODE " + mode + "\n";
    if (unc_md >= 0) r.line += "COM:ESTOP UNC " + std::to_string(unc_md) + "\n";
    if (npause >= 0) r.line += "COM:ESTOP NPAUSE " + std::to_string(npause) + "\n";
    r.line += "COM:ESTOP?";
    return homeQueue(r, err);
}
bool R14Link::estopRead(std::string& err) {
    if (!m_es_caps.load()) { err = "the board has no estop_pause=1 (build 47)"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = "COM:ESTOP?"; r.label = "pause read"; return homeQueue(r, err);
}
bool R14Link::stopBoardRun(std::string& err) {   // APP48
    long long st = -1; uint32_t arm = 0;
    { std::lock_guard<std::mutex> g(m_stat_lock); st = m_stat.board_state; arm = uint32_t(field_num(m_stat.last_status, "arm_id", 0)); }   // the BOARD's arm id
    if (st != 11 || !arm) { err = "the board holds no run"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = "COM:STREAM STOP " + std::to_string((unsigned long)m_cfg.token) + " " + std::to_string((unsigned long)arm) + "\nCOM:STATUS"; r.label = "end the board's earlier run";
    return homeQueue(r, err);
}
bool R14Link::faultClear(std::string& err) {   // APP48
    if (!m_open.load()) { err = "not open"; return false; }
    if (m_port_lost.load()) { err = "PORT_LOST: close and open again"; return false; }
    m_fault_clear_req.store(true); wakeLink(); return true;
}
bool R14Link::estopCal(std::string& err) {   // APP48 (build 47b): the gate-delay calibration at the next reset
    if (!m_es_caps.load()) { err = "the board has no estop_pause=1 (build 47)"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = "COM:ESTOP CAL\nCOM:ESTOP?"; r.label = "pause calibration"; return homeQueue(r, err);
}
// Build 47c: the way of the re-reference after a pause (fast: the default; full: build 47's), between runs, stored by the board.
bool R14Link::estopFast(const std::string& way, std::string& err) {
    bool caps = false; { std::lock_guard<std::mutex> g(m_stat_lock); caps = m_stat.estop_fast_caps; }
    if (!caps) { err = "the board has no estop_fastref=1 (build 47c)"; return false; }
    if (way != "fast" && way != "full") { err = "way: fast (default) or full"; return false; }
    HomeReq r; r.what = HM_CAL; r.label = "pause re-reference way"; r.line = "COM:ESTOP FAST " + way + "\nCOM:ESTOP FAST?"; return homeQueue(r, err);
}
bool R14Link::estopFastRead(std::string& err) {
    bool caps = false; { std::lock_guard<std::mutex> g(m_stat_lock); caps = m_stat.estop_fast_caps; }
    if (!caps) { err = "the board has no estop_fastref=1 (build 47c)"; return false; }
    HomeReq r; r.what = HM_CAL; r.line = "COM:ESTOP FAST?"; r.label = "pause fast read"; return homeQueue(r, err);
}
bool R14Link::estopResume(std::string& err) {
    if (!m_es_caps.load()) { err = "the board has no estop_pause=1 (build 47)"; return false; }
    if (!m_es_paused.load()) { err = "no paused run"; return false; }
    m_es_resume_req.store(true); return true;
}
double R14Link::stopWaitParkS() const {
    const long long b = m_park_budget_ms.load();
    return (std::max)(20.0, (b > 0 ? double(b) / 1000.0 : kParkBudgetMaxS) + kStopMarginS);
}
double R14Link::stopWaitHomeS(double floor_s) const {
    const long long b = m_home_budget_ms.load();
    return (std::max)(floor_s, (b > 0 ? double(b) / 1000.0 : kHomeBudgetMaxS) + kStopMarginS);
}
bool R14Link::homeStop(std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    m_hm_stop_req.store(true);
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::sendHome(const std::string& cmd, double now) {
    m_hm_tx = true;
    const bool ok = send(cmd, now);
    m_hm_tx = false;
    return ok;
}
// One line whose reply the step waits for (1 s): the reply's prefix by the line.
void R14Link::homeExpect(const std::string& l, double now) {
    m_hm_prefix = l == "COM:SEEK6?" ? "SEEK6:seq=" : starts(l, "COM:SEEK6 ") ? "COM:ACCEPT kind=" + std::to_string(r14wire::kSeek6Kind) + " "   // APP39
                : l == "R14:STATUS" ? "R14:iox=" : l == "COM:GEAR?" ? "GEAR:gear=" : l == "COM:LIMIT?" ? "LIMIT:deg=" : l == "COM:HOMECAL?" ? "HOMECAL:stored="
                : l == "COM:STATUS" ? "COM:state=" : l == "COM:SEEK?" ? "SEEK:seq=" : starts(l, "COM:HOMECAL ") ? "COM:ACCEPT kind=" + std::to_string(r14wire::kHomecalKind) + " "
                : starts(l, "COM:REF ") ? "COM:ACCEPT kind=1 " : starts(l, "COM:ARM ") ? "COM:ACCEPT kind=2 " : starts(l, "COM:DISARM ") ? "COM:ACCEPT kind=6 "
                : starts(l, "COM:SEEK ") ? "COM:ACCEPT kind=" + std::to_string(r14wire::kSeekKind) + " "
                : l == "COM:HOME?" ? "HOME:homed=" : l == "COM:HINT?" ? "HINT:cls=" : l == "COM:DROP?" ? "DROP:seq="   // APP42: the guard board's pre-reads
                : l == "COM:SILENCE?" ? "SILENCE:" : l == "COM:AUTOHOME?" ? "AUTOHOMEA:" : starts(l, "COM:HOMEAFTER ") ? "COM:ACCEPT kind=46 "   // build 46
                : starts(l, "COM:AUTOHOME ") ? "COM:ACCEPT kind=47 "
                : l == "COM:ESTOP?" ? "ESTOP:LAST " : l == "COM:ESTOP FAST?" ? "ESTOP:FAST " : starts(l, "COM:ESTOP ") ? "COM:ACCEPT kind=48 " : "?";   // build 47 / 47c
    m_hm_wait = true; m_hm_t = now; m_hm_fail.clear();
    if (!sendHome(l, now)) { m_hm_wait = false; m_hm_fail = "refused to send " + l; }
}
// onLine (under m_stat_lock): the homing replies into the status, and the reply the step waits for.
void R14Link::eventLocked(const std::string& code, const std::string& line, double now) {
    R14LinkStatus::Event e; e.t = now; e.code = code; e.line = line;
    m_stat.events.push_back(e); m_stat.events_total++;
    while (m_stat.events.size() > 20) m_stat.events.pop_front();
}
void R14Link::homeOnLine(const std::string& line, double now) {
    if (starts(line, "HINT:cls=")) {   // APP42: COM:HINT?
        if (r14wire::parse_hint(line, m_stat.hint)) { m_stat.hint_qpc = now; m_stat.hint_reads++; }
        m_stat.hint_line = line;
    } else if (starts(line, "SEEK:GUARD ") || starts(line, "SEEK6:GUARD ")) {   // APP42: the start guard refused (after SEEK:REFUSED / SEEK6:REFUSED)
        m_stat.guard_line = line; m_stat.guard = starts(line, "SEEK6:") ? r14wire::parse_seek6_guard(line) : r14wire::parse_seek_guard(line);
        m_stat.guard_reason = m_hm_refused;
        eventLocked(m_hm_refused.empty() ? std::string("SEEK_GUARD") : m_hm_refused, line, now);
    } else if (starts(line, "DROP:")) {   // APP42b: the torque-drop homing (COM:DROP?, DROP:PHASE, DROP:END, DROP:BUSY)
        if (starts(line, "DROP:seq=")) { if (r14wire::parse_drop_status(line, m_stat.drop)) m_stat.drop_qpc = now; m_stat.drop_line = line; }
        else if (starts(line, "DROP:PHASE ")) { const std::string s = r14wire::parse_drop_phase(line); if (!s.empty()) m_stat.drop_phases += (m_stat.drop_phases.empty() ? "" : ",") + s; }
        else if (starts(line, "DROP:END ")) {
            m_stat.drop_end_line = line; m_stat.drop_end = r14wire::parse_drop_end(line);
            if (m_hm_drop) m_hm_got_drop_end = true;
            if (m_stat.drop_end.ok && !m_stat.drop_end.homed) eventLocked(m_stat.drop_end.reason.empty() ? std::string("DROP_FAIL") : m_stat.drop_end.reason, line, now);
        } else if (starts(line, "DROP:BUSY ")) { m_stat.drop_busy = line; eventLocked("DROP_BUSY", line, now); }
    } else if (starts(line, "HOME:homed=")) {   // APP39 needs-home
        m_stat.home_line = line; m_stat.home_state = r14wire::parse_home_state(line); m_stat.home_qpc = now; m_stat.home_reads++;
    } else if (starts(line, "HOME:REFUSED ")) {
        m_stat.home_refused = line; m_stat.refused = line; m_home_refused_flag = true; m_home_ask = true;
    }
    if (m_hm_wait) {
        if (starts(line, m_hm_prefix.c_str())) {
            m_hm_wait = false;
            if (m_hm_prefix == "COM:ACCEPT kind=2 ") { const long long a = field_num(line, "arm_id"); m_hm_arm = a > 0 ? uint32_t(a) : 0; }
        } else if (starts(m_hm_prefix, "COM:ACCEPT ") && starts(line, ("COM:REJECT" + m_hm_prefix.substr(10)).c_str())) {
            m_hm_wait = false; m_hm_fail = "rejected by the board (" + line + ")";
        } else if (starts(line, "COM:ERR")) {
            m_hm_wait = false; m_hm_fail = "the board answered " + line;
        } else if (starts(line, "PADREF:refused") || starts(line, "GEAR:REFUSED ")) {
            m_hm_wait = false; m_hm_fail = line;
        }
    }
    if (starts(line, "R14:iox=")) {
        m_stat.hall_line = line; m_stat.hall = r14wire::parse_r14_status(line); m_stat.hall_qpc = now; m_stat.hall_reads++;
    } else if (starts(line, "SEEK6:seq=")) {   // APP39: COM:SEEK6? (first line)
        if (const int st = g_link_stall_ms.load()) std::this_thread::sleep_for(std::chrono::milliseconds(st));   // unit tests: a slow poll, the status lock held
        r14wire::parse_seek6_status(line, m_stat.seek6); m_stat.seek6_board = line; m_hm_sk6 = m_stat.seek6; m_hm_t_sk6 = now;
    } else if (starts(line, "SEEK6:AX ")) {
        r14wire::parse_seek6_ax(line, m_stat.seek6); m_stat.seek6_ax_board = line; m_hm_sk6 = m_stat.seek6;
    } else if (starts(line, "SEEK6:END ")) {
        const r14wire::Seek6End e = r14wire::parse_seek6_end(line);
        m_stat.seek6_end_line = line; m_stat.seek6_end = e;
        if (m_hm_cur.what == HM_SEEK6 && (m_hm_step == H_RUN || m_hm_step == H_SEEK)) { m_hm_got_end6 = true; m_hm_end6 = e; }
    } else if (starts(line, "SEEK6:REFUSED ")) {
        int ax = -1; m_hm_refused = r14wire::parse_seek6_refused(line, &ax); m_hm_refused_axis = ax;
        m_stat.seek6_refused = line; m_stat.seek6_refused_axis = ax;
    } else if (starts(line, "SEEK:seq=")) {
        if (const int st = g_link_stall_ms.load()) std::this_thread::sleep_for(std::chrono::milliseconds(st));
        m_stat.seek_board = line; m_stat.seek = r14wire::parse_seek_status(line); m_hm_sk = m_stat.seek; m_hm_t_sk = now;
    } else if (starts(line, "SEEK:END ")) {
        const r14wire::SeekEnd e = r14wire::parse_seek_end(line);
        m_stat.seek_end_line = line; m_stat.seek_end = e;
        if (e.ok) m_stat.seek_end_axis[e.axis] = e;
        if (m_hm_step == H_RUN || m_hm_step == H_SEEK) { m_hm_got_end = true; m_hm_end = e; }
    } else if (starts(line, "SEEK:REFUSED ")) {
        m_stat.seek_refused = line; m_hm_refused = r14wire::parse_seek_refused(line);
    } else if (starts(line, "HOMECAL:stored=")) {
        m_stat.homecal_board = line; m_stat.homecal = r14wire::parse_homecal(line);
    } else if (starts(line, "HOMECAL:op=")) {
        m_stat.homecal_answer = line;
    }
}
void R14Link::homeFinish(const char* outcome, const std::string& msg0) {
    const std::string what = m_hm_cur.label;
    std::string msg = msg0;
    if (m_guard42 && m_hm_cur.what != HM_CAL) {   // APP42: which rule supplied the BELOW confirmation of this homing
        std::lock_guard<std::mutex> g(m_stat_lock);
        char b[96];
        if (m_drop42) snprintf(b, sizeof(b), " (BELOW 0x%02x ABOVE 0x%02x DROP %d; rig_load %s)", m_stat.below_mask < 0 ? 0 : m_stat.below_mask, m_stat.above_mask, m_stat.drop_ms,
                               r14wire::rig_load_name(m_rig_load.load()));
        else snprintf(b, sizeof(b), " (BELOW 0x%02x)", m_stat.below_mask < 0 ? 0 : m_stat.below_mask);
        msg += "; confirmation: " + m_stat.below_source + b;
    }
    m_keep_on.store(false);   // APP39: the heartbeat stops with the action
    m_home_ask = true;        // APP39 needs-home: what the action left (COM:HOME?)
    m_hm_busy = m_hm_wait = m_hm_keep = false; m_hm_step = H_NONE; m_hm_lines.clear(); m_hm_i = 0;
    log("EV home %s %s: %s", what.c_str(), outcome, msg.c_str());
    {
        std::lock_guard<std::mutex> g(m_stat_lock);
        m_stat.home_op = outcome; m_stat.home_op_msg = msg; m_stat.seek_active = false; m_stat.home_step.clear();
    }
    if (m_state == HOMING) setState(READY, "HOMING_DONE");
}
// Link thread (READY / ENDED: start or step a calibration line, start a seek; HOMING: step the seek).
void R14Link::homeStep(double now) {
    auto step_name = [&](const char* n) { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_step = n; };
    // APP39: the heartbeat runs on its own thread (keepRun): this only switches it on for the arm in hand. Every path that ends
    // the heartbeat clears m_hm_keep; the guard below switches the thread off on the way out of this step.
    struct KeepSync { R14Link* l; ~KeepSync() { if (!l->m_hm_keep || !l->m_hm_busy) l->m_keep_on.store(false); } } keep_sync{this};
    auto keep = [&]() {
        if (!m_hm_keep || !m_hm_arm) return;
        if (!m_keep_on.load()) { m_keep_arm.store(m_hm_arm); m_keep_gap_max_us.store(0); m_keep_gen.fetch_add(1); m_keep_on.store(true); keepSignal(); m_hm_t_keep = now; }
    };
    // The lines of m_hm_lines one at a time, each awaited: 1 all done, 0 in hand, -1 failed (m_hm_fail).
    auto lines = [&]() -> int {
        if (m_hm_wait) {
            if (now - m_hm_t > 1.0) { m_hm_wait = false; m_hm_fail = "no reply to " + m_hm_lines[m_hm_i - 1]; return -1; }
            return 0;
        }
        if (!m_hm_fail.empty()) return -1;
        if (m_hm_i < m_hm_lines.size()) { homeExpect(m_hm_lines[m_hm_i++], now); return m_hm_fail.empty() ? 0 : -1; }
        return 1;
    };
    if (!m_hm_busy) {
        if (m_state != READY && m_state != ENDED) return;
        HomeReq r; bool have = false;
        { std::lock_guard<std::mutex> s(m_set_lock); if (!m_hm_req.empty()) { r = m_hm_req.front(); m_hm_req.erase(m_hm_req.begin()); have = true; } }
        if (!have) return;
        m_hm_cur = r; m_hm_busy = true; m_hm_wait = m_hm_keep = m_hm_got_end = false; m_hm_fail.clear(); m_hm_refused.clear(); m_hm_note.clear();
        m_hm_i = 0; m_hm_arm = 0; m_hm_t_step = now; m_hm_end = r14wire::SeekEnd(); m_hm_sk = r14wire::SeekStatus();
        if (r.what == HM_CAL) {
            m_hm_lines.clear();   // build 46: one request may carry several lines (split at newlines), each waited for in turn
            { size_t i = 0; while (i <= r.line.size()) { size_t j = r.line.find('\n', i); if (j == std::string::npos) j = r.line.size(); if (j > i) m_hm_lines.push_back(r.line.substr(i, j - i)); i = j + 1; } }
            if (starts(r.line, "COM:HOMECAL ")) m_hm_lines.push_back("COM:HOMECAL?");   // a set / off / save / load: the readback
            m_hm_step = H_CAL;
            log("EV home %s %s", r.label.c_str(), r.line.c_str());
            std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_op_msg = "sent " + r.line; m_stat.homecal_answer.clear();
        } else {
            m_hm_lines = {"R14:STATUS", "COM:GEAR?", "COM:LIMIT?", "COM:HOMECAL?", "COM:STATUS"};
            if (r.ft) { m_hm_lines.insert(m_hm_lines.begin(), r.line); log("EV home fine-tune: %s, then the reference from the sensor", r.line.c_str()); }   // APP37b: store the offset first
            m_hm_step = H_PRE;
            const bool six = r.what == HM_SEEK6;
            // APP42: a guard board (homing=42): the torque-off dwell (COM:HOME?) and the hints (COM:HINT?) are read too, before COM:REF /
            // COM:ARM (the arm turns the torque on). Builds 39-41: the pre-reads as before and BELOW is never sent (an owner BELOW dropped).
            {
                std::lock_guard<std::mutex> g(m_stat_lock);
                m_stat.guard_line.clear(); m_stat.guard_reason.clear(); m_stat.guard = r14wire::GuardLine(); m_stat.plan_predicted.clear(); m_stat.plan_refusal.clear();
                m_stat.below_owner_mask = six ? int(r.seek6.below_mask) : (r.seek.below ? 1 << r.seek.axis : 0); m_stat.below_off_ms = -1;
                m_stat.above_mask = 0; m_stat.drop_ms = 0;   // APP42b
                if (m_guard42) { m_stat.below_source = "none"; m_stat.below_mask = 0; m_stat.below_note = "pre-reads in hand"; }
                else if (m_stat.below_owner_mask || r.seek6.above_mask || r.seek.above) {
                    m_stat.below_source = "none"; m_stat.below_mask = 0;
                    m_stat.below_note = "BELOW / ABOVE not sent: the board (homing=" + m_stat.homing_tag + ") has no start guard (homing=42 only)";
                }
            }
            if (m_guard42) { m_hm_lines.push_back("COM:HOME?"); m_hm_lines.push_back("COM:HINT?"); }
            else if (m_hm_cur.seek6.below_mask || m_hm_cur.seek.below || m_hm_cur.seek6.above_mask || m_hm_cur.seek.above) {
                log("EV home: BELOW / ABOVE dropped (homing=%s board: no start guard; homing=42 tokens)", m_stat.homing_tag.c_str());
                m_hm_cur.seek6.below_mask = 0; m_hm_cur.seek.below = false; m_hm_cur.seek6.above_mask = 0; m_hm_cur.seek.above = false;
            }
            m_hm_drop = m_hm_got_drop_end = false;   // APP42b: decided in the pre-reads (guard boards; DROP is refused on others there)
            m_hm_got_end6 = false; m_hm_end6 = r14wire::Seek6End(); m_hm_sk6 = r14wire::Seek6Status(); m_hm_t_sk6 = 0; m_hm_refused_axis = -1;
            log("EV home %s requested: %s", r.label.c_str(), six ? r14wire::seek6_req_text(r.seek6).c_str() : r14wire::seek_req_text(r.seek).c_str());
            {
                std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_op_msg = "reading the board (hall, gear, limit, calibration, state)"; m_stat.seek_active = true; m_stat.seek_refused.clear();
                if (six) { m_stat.seek6_refused.clear(); m_stat.seek6_refused_axis = -1; }
            }
            step_name("read");
            setState(HOMING, six ? (r.seek6.mode == 1 ? "SEEK6_REFERENCE_FROM_SENSOR" : "SEEK6_MEASURE") : r.seek.mode == 1 ? "SEEK_REFERENCE_FROM_SENSOR" : "SEEK_MEASURE");
        }
    }
    const r14wire::SeekReq& q = m_hm_cur.seek;
    const bool six = m_hm_cur.what == HM_SEEK6;   // APP39
    const r14wire::Seek6Req& q6 = m_hm_cur.seek6;
    const int mask = six ? int(q6.mask) : (1 << q.axis);
    switch (m_hm_step) {
    case H_CAL: {
        const int k = lines();
        if (k == 0) break;
        std::string ans; { std::lock_guard<std::mutex> g(m_stat_lock); ans = m_stat.homecal_answer; }
        const r14wire::HomeCalOp op = r14wire::parse_homecal_op(ans);
        if (k < 0) { homeFinish(op.ok && !op.taken ? "refused" : "failed", m_hm_fail + (ans.empty() ? "" : " [" + ans + "]")); break; }
        std::string rb; { std::lock_guard<std::mutex> g(m_stat_lock); rb = m_hm_cur.line == "COM:SEEK?" ? m_stat.seek_board : m_hm_cur.line == "COM:SEEK6?" ? m_stat.seek6_board + " / " + m_stat.seek6_ax_board : m_stat.homecal_board; }
        homeFinish("ok", (m_hm_cur.line == "COM:HOMECAL?" || m_hm_cur.line == "COM:SEEK?" || m_hm_cur.line == "COM:SEEK6?" ? std::string("read: ") : m_hm_cur.line + " taken (" + ans + "); readback: ") + rb);
        break;
    }
    case H_PRE: {
        const int k = lines();
        if (k == 0) break;
        if (k < 0) { homeFinish("failed", "reading the board before the seek: " + m_hm_fail + " (nothing moved)"); break; }
        r14wire::HallStatus h; r14wire::HomeCalReply hc; long long bstate;
        { std::lock_guard<std::mutex> g(m_stat_lock); h = m_stat.hall; hc = m_stat.homecal; bstate = m_board_state; }
        auto refuse = [&](const std::string& why, const std::string& words) {
            homeFinish("refused", why + ": " + words + " (the app refused before COM:REF: nothing moved)");
        };
        // APP42 (guard boards only): the BELOW of this request (the owner's, else the loaded-rig rule's, else none) from the pre-reads
        // (R14:STATUS hall, COM:HOME? torque-off dwell, both read after this request started, before COM:REF / COM:ARM), and the app's
        // prediction of the board's start plan (display only: the board's own guard decides and may refuse).
        // APP42 / APP42b (guard boards only): the confirmation of this request from the pre-reads (R14:STATUS hall, COM:HOME? torque,
        // COM:HINT?, all read after this request started, before COM:REF / COM:ARM): the caller's own BELOW / ABOVE / DROP, else the
        // rig_load setting (r14wire::decide42), and the app's prediction of the board's start plan (display only: the board decides).
        // false: the app refused (nothing sent that moves). Builds 39-41: DROP refused, nothing else changes.
        auto guard42 = [&]() -> bool {
            if (!m_guard42) {
                if (six && q6.drop_ms) { refuse("DROP_NOT_SUPPORTED", "the board (homing=" + m_stat.homing_tag + ") has no torque-drop homing (drop=1, build 42b)"); return false; }
                return true;
            }
            r14wire::HomeState hs; r14wire::HintState hi; double hq = 0, iq = 0;
            { std::lock_guard<std::mutex> g(m_stat_lock); hs = m_stat.home_state; hq = m_stat.home_qpc; hi = m_stat.hint; iq = m_stat.hint_qpc; }
            r14home::Hint hh[6]; hi.hints(hh);
            const bool hint_fresh = iq > m_hm_t_step && hi.ok;
            r14wire::HomeAsk ask; ask.mask = mask; ask.six = six; ask.explicit_args = m_hm_cur.explicit_args;
            ask.down_mask = six ? int(q6.down_mask) : (q.down ? mask : 0);
            ask.below_mask = six ? int(q6.below_mask) : (q.below ? mask : 0);
            ask.above_mask = six ? int(q6.above_mask) : (q.above ? mask : 0);
            ask.drop_ms = six ? int(q6.drop_ms) : 0;
            // The plain start (no confirmation at all): U on every axis of the mask?
            bool plain_u = false;
            if (hint_fresh) {
                std::string w, p;
                if (six) { r14wire::Seek6Req pl = q6; pl.below_mask = pl.above_mask = pl.down_mask = 0; pl.drop_ms = 0; p = r14wire::predict_plan6(pl, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal(), h.hall_nc, hh, &w); }
                else { r14wire::SeekReq pl = q; pl.below = pl.above = pl.down = false; p = r14wire::predict_plan(pl, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal(), h.hall_nc, hh, &w); }
                plain_u = !p.empty();
                for (int a = 0; a < 6 && plain_u; ++a) if ((mask >> a) & 1) plain_u = p[size_t(a)] == 'U';
            }
            const r14wire::HomeDecision d = r14wire::decide42(ask, m_rig_load.load(), m_drop42, m_lr_dwell_ms.load(), hs, hq > m_hm_t_step, h.hall_nc, h.ok, plain_u);
            {
                std::lock_guard<std::mutex> g(m_stat_lock);
                m_stat.below_source = d.source; m_stat.below_mask = d.below_mask; m_stat.above_mask = d.above_mask; m_stat.drop_ms = d.drop_ms;
                m_stat.below_note = d.note; m_stat.below_off_ms = d.off_used_ms;
            }
            if (d.refuse) {
                log("EV home guard (homing=%s): app refusal %s: %s", m_stat.homing_tag.c_str(), d.why.c_str(), d.words.c_str());
                refuse(d.why, d.words); return false;
            }
            if (six) { m_hm_cur.seek6.below_mask = d.below_mask; m_hm_cur.seek6.above_mask = d.above_mask; m_hm_cur.seek6.drop_ms = d.drop_ms; }
            else { m_hm_cur.seek.below = d.below_mask != 0; m_hm_cur.seek.above = d.above_mask != 0; }
            m_hm_drop = six && d.drop_ms > 0;
            std::string why, plan;
            if (m_hm_drop) plan = "DROP";
            else if (!hint_fresh) why = "HINT_NOT_READ";
            else if (six) plan = r14wire::predict_plan6(q6, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal(), h.hall_nc, hh, &why);
            else plan = r14wire::predict_plan(q, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal(), h.hall_nc, hh, &why);
            log("EV home guard (homing=%s%s, rig_load %s): BELOW 0x%02x ABOVE 0x%02x DROP %d from %s (%s); hall_nc=0x%02x; predicted plan %s%s", m_stat.homing_tag.c_str(),
                m_drop42 ? " drop=1" : "", r14wire::rig_load_name(m_rig_load.load()), d.below_mask, d.above_mask, d.drop_ms, d.source.c_str(), d.note.c_str(),
                h.hall_nc, plan.empty() ? "-" : plan.c_str(), why.empty() ? "" : (" refusal " + why).c_str());
            std::lock_guard<std::mutex> g(m_stat_lock);
            m_stat.plan_predicted = plan; m_stat.plan_refusal = why;
            if (m_hm_drop) { m_stat.drop_phases.clear(); m_stat.drop_end = r14wire::DropEnd(); m_stat.drop_end_line.clear(); m_stat.drop_busy.clear(); }
            return true;
        };        if (!h.ok) { refuse("HALL_NOT_READ", "no valid R14:STATUS reply"); break; }
        if (h.field_good != 1) { refuse("FIELD_OFF", "R14:STATUS field_good_local=0: the Hall sensors are powered only with the field on (R14:FIELD=1)"); break; }
        if (h.alarms != 0) { char b[96]; snprintf(b, sizeof(b), "R14:STATUS alarms=0x%02x (a drive alarm)", h.alarms); refuse("DRIVE_ALARM", b); break; }
        if (bstate != r14wire::kPhaseOff && bstate != r14wire::kPhaseFault) { refuse("BOARD_ACTIVE", "COM:STATUS state=" + std::to_string(bstate) + " (not OFF or FAULT)"); break; }
        if (!m_scale.have || !m_scale.have_limit || (m_scale.gear != 1 && m_scale.gear != 2)) { refuse("GEAR_NOT_READ", "COM:GEAR? / COM:LIMIT? not read"); break; }
        if (!hc.ok) { refuse("HOMECAL_NOT_READ", "no valid COM:HOMECAL? reply"); break; }
        if (m_hm_cur.ft && (!((hc.set >> q.axis) & 1) || hc.off[q.axis] != m_hm_cur.ft_off || hc.dir[q.axis] != q.dir || hc.clk[q.axis] != 0)) {
            refuse("FINETUNE_NOT_STORED", "the readback after " + m_hm_cur.line + " does not hold that offset / dir (" + std::to_string((long long)hc.off[q.axis]) + " / " +
                   std::to_string(hc.dir[q.axis]) + ")"); break;
        }
        if (six) {   // APP39: the firmware's own make_params6 over every axis of the mask
            int bad = -1;
            if (const char* why = r14wire::seek6_refusal(q6, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal(), &bad)) {
                const std::string ax = bad >= 0 ? "axis " + std::to_string(bad) : std::string("the request");
                std::string words = ax + ": the firmware's own make_params6 at gear " + std::to_string(m_scale.gear) + ", LIMIT " + std::to_string(m_scale.limit_counts) + " counts";
                if (!strcmp(why, "FAR_REQUIRED")) words = "travel " + std::to_string(q6.travel / 1000.0).substr(0, 7) + " deg is past the travel LIMIT (" + std::to_string(m_scale.limit_md / 1000.0).substr(0, 6) + " deg): FAR (with a confirmation)";
                else if (!strcmp(why, "NO_MAX_STEPS")) words = ax + " has no max steps stored (Store max first)";
                else if (!strcmp(why, "NO_CALIBRATION")) words = ax + " has no HOMECAL set (its up direction and home offset come from it: Store to ESP first)";
                else if (!strcmp(why, "CAL_GEAR_MISMATCH")) words = "the calibration was stored at gear " + std::to_string(hc.gear) + ", the board is at gear " + std::to_string(m_scale.gear);
                refuse(why, words + (bad >= 0 ? " [axis=" + std::to_string(bad) + "]" : std::string())); break;
            }
            if (!guard42()) break;   // APP42 / APP42b
            m_hm_step = H_REF; step_name("ref");
            log("EV home all checks passed (field on, hall_nc=0x%02x, state %lld, gear %d, LIMIT %lld counts, cal set=0x%02x max_set=0x%02x mask=0x%02x): COM:REF", h.hall_nc, bstate,
                m_scale.gear, m_scale.limit_counts, hc.set, hc.max_set, int(q6.mask));
            m_hm_lines = {r14wire::ref_mask_line(m_cfg.token, int(q6.mask))}; m_hm_i = 0;
            { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_op_msg = m_hm_lines[0]; m_stat.seek6_runs++; }
            break;
        }
        if (const char* why = r14wire::seek_refusal(q, m_scale.gear, int32_t(m_scale.limit_counts), hc.cal())) {
            std::string words = "the firmware's own make_params at gear " + std::to_string(m_scale.gear) + ", LIMIT " + std::to_string(m_scale.limit_counts) + " counts";
            if (!strcmp(why, "FAR_REQUIRED")) words = "travel " + std::to_string(q.travel / 1000.0).substr(0, 7) + " deg is past the travel LIMIT (" + std::to_string(m_scale.limit_md / 1000.0).substr(0, 6) + " deg): tick FAR";
            else if (!strcmp(why, "NO_MAX_STEPS")) words = "no max steps stored for axis " + std::to_string(q.axis) + " (Store max first: the worst-case fall from home down, plus margin)";
            else if (!strcmp(why, "NO_CALIBRATION")) words = "the board holds no home calibration for axis " + std::to_string(q.axis) + " (Store to ESP first)";
            else if (!strcmp(why, "CAL_GEAR_MISMATCH")) words = "the calibration was measured at gear " + std::to_string(hc.gear) + ", the board is at gear " + std::to_string(m_scale.gear);
            else if (!strcmp(why, "CAL_DIR_MISMATCH")) words = "the seek direction differs from the stored one";
            refuse(why, words); break;
        }
        if (!guard42()) break;   // APP42 / APP42b
        m_hm_step = H_REF; step_name("ref");
        log("EV home seek checks passed (field on, hall_nc=0x%02x, state %lld, gear %d, LIMIT %lld counts, cal set=0x%02x): COM:REF", h.hall_nc, bstate, m_scale.gear, m_scale.limit_counts, hc.set);
        m_hm_lines = {r14wire::ref_line(m_cfg.token, q.axis)}; m_hm_i = 0;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_op_msg = "COM:REF " + std::to_string(m_cfg.token) + " " + std::to_string(1 << q.axis); }
        break;
    }
    case H_REF: {
        const int k = lines();
        if (k == 0) break;
        if (k < 0) { homeFinish("failed", "COM:REF (the seek's reference, mask " + std::to_string(mask) + "): " + m_hm_fail + " (nothing moved)"); break; }
        m_hm_step = H_ARM; step_name("arm");
        m_hm_lines = {"COM:ARM " + std::to_string((unsigned long)m_cfg.token)}; m_hm_i = 0;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.home_op_msg = "arming"; }
        break;
    }
    case H_ARM: {
        const int k = lines();
        if (k == 0) break;
        if (k < 0 || !m_hm_arm) { homeFinish("failed", "COM:ARM: " + (m_hm_fail.empty() ? std::string("no arm_id") : m_hm_fail) + " (nothing moved)"); break; }
        // APP41: a no-lease board (homing=41 keep_ms=0) needs no heartbeat in the arm either: the heartbeat thread is never switched on.
        m_hm_step = H_ARMED; step_name("armed-wait"); m_hm_t_step = now; m_hm_keep = !m_no_lease; m_hm_t_keep = 0; m_hm_t_stat = 0;
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.arm_id = m_hm_arm; m_stat.home_op_msg = m_no_lease ? "waiting for ARMED (state 4); homing=41: no heartbeat" : "waiting for ARMED (state 4), COM:KEEP every 50 ms"; }
        break;
    }
    case H_ARMED: {
        keep();
        if (now - m_hm_t_stat >= 0.25) { sendHome("COM:STATUS", now); m_hm_t_stat = now; }
        if (m_t_board_state > m_hm_t_step && m_board_state == r14wire::kPhaseArmed) {
            m_hm_step = H_SEEK; step_name("seek-sent");
            m_hm_lines = {six ? r14wire::seek6_line(m_cfg.token, m_hm_arm, q6) : r14wire::seek_line(m_cfg.token, m_hm_arm, q)}; m_hm_i = 0; m_hm_refused.clear(); m_hm_refused_axis = -1;
            log("EV home seek sent: %s", m_hm_lines[0].c_str());
            { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.seeks++; m_stat.home_op_msg = "sent " + m_hm_lines[0]; }
            break;
        }
        if (m_t_board_state > m_hm_t_step && m_board_state == r14wire::kPhaseFault) { m_hm_keep = false; homeFinish("failed", "the board faulted while arming (" + m_board_reason + ")"); break; }
        if (now - m_hm_t_step > 2.0) {
            sendHome("COM:STOP", now); m_hm_keep = false;
            homeFinish("failed", "ARM_NOT_STATE4: the board did not reach ARMED in 2 s (COM:STOP sent)"); break;
        }
        break;
    }
    case H_SEEK: {
        keep();
        const int k = lines();
        if (k == 0) break;
        if (k < 0) {
            // The board refused the seek: out of ARMED with the reference kept (COM:DISARM), COM:STOP if that is refused too.
            m_hm_note = (m_hm_refused.empty() ? std::string(six ? "COM:SEEK6 refused: " : "COM:SEEK refused: ") + m_hm_fail
                                               : m_hm_refused + (six ? ": the board refused COM:SEEK6 (SEEK6:REFUSED reason=" + m_hm_refused + " axis=" + std::to_string(m_hm_refused_axis) + ")"
                                                                     : ": the board refused COM:SEEK (SEEK:REFUSED reason=" + m_hm_refused + ")"));
            if (m_guard42 && r14wire::guard_reason(m_hm_refused)) {   // APP42: the start guard refused: nothing moved; what the owner can do
                std::string gl, src;
                { std::lock_guard<std::mutex> g(m_stat_lock); gl = m_stat.guard_line; src = m_stat.below_source; }
                m_hm_note += "; start guard: " + std::string(r14wire::guard_words(m_hm_refused)) + (gl.empty() ? std::string() : " [" + gl + "]") + "; confirmation: " + src;
            }
            m_hm_step = H_DISARM; step_name("disarm");
            m_hm_lines = {r14wire::disarm_line(m_cfg.token, m_hm_arm)}; m_hm_i = 0;
            // APP42 (guard boards only): the refusal's own m_hm_fail (the COM:REJECT) is taken here, so COM:DISARM goes out as designed
            // (a guard refusal is a normal answer: out of ARMED with the reference kept). Builds 39-41 unchanged: there the stale
            // m_hm_fail makes the disarm step fail at once and send COM:STOP (pre-existing behaviour, not touched).
            if (m_guard42) m_hm_fail.clear();
            break;
        }
        if (m_seek_no_lease) {
            // APP40: the board took the seek and needs no heartbeat in it (homing=40): the heartbeat stops here, not one COM:KEEP more.
            // APP41 (no lease anywhere): it never ran.
            m_hm_keep = false; m_keep_on.store(false);
            log(m_no_lease ? "EV home seek taken by a homing=%s board: no host lease anywhere, no heartbeat ran (no COM:KEEP, no stall stop)"
                           : "EV home seek taken by a homing=%s board: no host lease in the seek, the heartbeat stops (no COM:KEEP, no stall stop)", m_stat.homing_tag.c_str());
        }
        m_keep_mark.store(m_keep_sent.load()); m_keep_marked.store(true);
        m_hm_step = H_RUN; step_name("seeking"); m_hm_t_step = now; m_hm_t_poll = 0; m_hm_t_stat = now;
        m_hm_deadline = now + double(six ? q6.timeout_s : q.timeout_s) + 15.0; m_hm_t_done = 0;
        // APP42b: a torque-drop homing: + the dwell, the release (0.5 s), the energise (3 s), the settle and the seek start.
        if (m_hm_drop) { m_hm_deadline += double(q6.drop_ms) / 1000.0 + 5.0; m_hm_t_drop = 0; }
        {
            std::lock_guard<std::mutex> g(m_stat_lock);
            m_stat.home_op_msg = m_seek_no_lease ? (six ? "homing all at once (homing=" + m_stat.homing_tag + ": no heartbeat needed; COM:SEEK6? 5 Hz)" : "seeking (homing=" + m_stat.homing_tag + ": no heartbeat needed; COM:SEEK? 5 Hz)")
                                                 : (six ? "homing all at once (COM:KEEP every 50 ms on its own thread, COM:SEEK6? 5 Hz)" : "seeking (COM:KEEP every 50 ms, COM:SEEK? 5 Hz)");
        }
        log("EV home seek accepted (kind %d); deadline %d s", six ? r14wire::kSeek6Kind : r14wire::kSeekKind, (six ? q6.timeout_s : q.timeout_s) + 15);
        break;
    }
    case H_RUN: {
        keep();
        const char* poll = six ? "COM:SEEK6?" : "COM:SEEK?";
        if (m_seek_no_lease && m_t_last_rx > 0 && now - m_t_last_rx > kSeekLinkLostMs / 1000.0) {
            // APP40: the link is gone mid-seek. Nothing more is sent (no COM:STOP: it could not arrive either); the board needs no
            // heartbeat in a seek and ends it by itself. Said plainly; the newest seek state the app saw goes with it.
            char b[640];
            snprintf(b, sizeof(b), "LINK_LOST: no reply from the board for %.1f s during the seek (%s at 5 Hz unanswered); the app sent nothing more. "
                                   "The board (homing=%s) needs no heartbeat in a seek and finishes it by itself: done, its travel bound, its timeout, "
                                   "a sensor / drive alarm / field fault, the E-stop. Arms may still be moving until then. Re-open the link and read %s / COM:HOME? to see how it ended.",
                     now - m_t_last_rx, poll, m_stat.homing_tag.c_str(), poll);
            m_hm_keep = false; homeFinish("failed", b);
            break;
        }
        // Stage 1: the post lines are built only when the step ends (before: a new vector of two strings on every pass).
        auto post_lines = [&]() { m_hm_lines.clear(); m_hm_lines.push_back(poll); m_hm_lines.push_back("COM:STATUS"); if (m_hm_drop) m_hm_lines.push_back("COM:DROP?"); };
        if (m_hm_drop) {
            // APP42b: the board runs the torque-drop homing by itself (DROP, DWELL, CHECK, ENERGISE with its own COM:REF 63 + COM:ARM,
            // SETTLE, SEEK as BELOW). The app sends nothing that changes state (no REF / ARM / KEEP: refused DROP:BUSY anyway): COM:DROP? at
            // 5 Hz, COM:SEEK6? at 5 Hz once the board says SEEK, COM:STATUS at 1 Hz, until DROP:END. The board FAULTs on purpose at the
            // start (HOMING_DROP_TORQUE_RELEASED), so COM:STATUS FAULT is no end here.
            r14wire::DropStatus ds; std::string phases;
            { std::lock_guard<std::mutex> g(m_stat_lock); ds = m_stat.drop; phases = m_stat.drop_phases; m_stat.home_step = "drop " + (ds.ok ? ds.state : std::string("?")); }
            if (m_hm_got_drop_end) {
                m_hm_step = H_POST; step_name("post"); post_lines(); m_hm_i = 0;
                log("EV home drop end (phases %s)", phases.c_str());
                break;
            }
            if (now - m_hm_t_drop >= 0.2) { m_hm_t_drop = now; sendHome("COM:DROP?", now); }
            if (ds.ok && ds.state == "SEEK" && now - m_hm_t_poll >= 0.2) { sendHome(poll, now); m_hm_t_poll = now; std::lock_guard<std::mutex> g(m_stat_lock); m_stat.seek6_polls++; }
            if (now - m_hm_t_stat >= 1.0) { sendHome("COM:STATUS", now); m_hm_t_stat = now; }
            {
                std::lock_guard<std::mutex> g(m_stat_lock);
                char b[200]; snprintf(b, sizeof(b), "torque-drop homing: %s (off %lld ms of %lld, closed 0x%02x)", ds.ok ? ds.state.c_str() : "starting", ds.off_ms, ds.dwell_ms, ds.closed < 0 ? 0 : ds.closed);
                m_stat.home_op_msg = b;
            }
            if (now > m_hm_deadline) {
                sendHome("COM:STOP", now);
                m_hm_note = "APP_DEADLINE: no DROP:END in drop + timeout_s + 20 s, COM:STOP sent";
                m_hm_step = H_POST; step_name("post"); post_lines(); m_hm_i = 0;
            }
            break;
        }
        if (six ? m_hm_got_end6 : m_hm_got_end) {
            m_hm_keep = false; m_hm_step = H_POST; step_name("post"); post_lines(); m_hm_i = 0;
            if (six) log("EV home all end %s", m_hm_end6.ok ? m_hm_end6.result.c_str() : "(SEEK6:END not parsed)");
            else log("EV home seek end %s", m_hm_end.ok ? m_hm_end.result.c_str() : "(SEEK:END not parsed)");
            break;
        }
        if (now - m_hm_t_poll >= 0.2) { sendHome(poll, now); m_hm_t_poll = now; std::lock_guard<std::mutex> g(m_stat_lock); if (six) m_stat.seek6_polls++; else m_stat.seek_polls++; }
        if (now - m_hm_t_stat >= 1.0) { sendHome("COM:STATUS", now); m_hm_t_stat = now; }
        // No SEEK:END: the board's own SEEK? (done, or a result that is not RUNNING) for 0.5 s, or COM:STATUS FAULT.
        const bool sk_over = six ? (m_hm_t_sk6 > m_hm_t_step && m_hm_sk6.ok && m_hm_sk6.state == "DONE")
                                 : (m_hm_t_sk > m_hm_t_step && m_hm_sk.ok && (m_hm_sk.stage == r14home::DONE || m_hm_sk.res == r14home::R_FAULT) && m_hm_sk.res != r14home::R_RUNNING);
        const bool faulted = m_t_board_state > m_hm_t_step && m_board_state == r14wire::kPhaseFault;
        if (sk_over || faulted) {
            if (m_hm_t_done == 0) m_hm_t_done = now;
            else if (now - m_hm_t_done > 0.5) {
                m_hm_keep = false; m_hm_note = faulted ? "COM:STATUS FAULT (" + m_board_reason + ") with no SEEK:END" : "COM:SEEK? says the seek is over, no SEEK:END seen";
                m_hm_step = H_POST; step_name("post"); post_lines(); m_hm_i = 0;
                break;
            }
        }
        if (now > m_hm_deadline) {
            sendHome("COM:STOP", now); m_hm_keep = false;
            m_hm_note = "APP_DEADLINE: no end in timeout_s + 15 s, COM:STOP sent";
            m_hm_step = H_POST; step_name("post"); post_lines(); m_hm_i = 0;
        }
        break;
    }
    case H_POST: {
        const int k = lines();
        if (k == 0) break;
        if (six) {   // APP39: the six-at-once end, per axis
            r14wire::Seek6End e = m_hm_end6; r14wire::Seek6Status sk; const long long ppd = m_scale.ppd_milli;
            { std::lock_guard<std::mutex> g(m_stat_lock); sk = m_stat.seek6; }
            if (!m_hm_got_end6 && !m_hm_drop && sk.ok && sk.state == "DONE") {   // no SEEK6:END: the board's COM:SEEK6? says what happened
                e = r14wire::Seek6End(); e.ok = true; e.seq = sk.seq; e.res = sk.res; e.result = sk.result; e.mask = sk.mask; e.mode = sk.mode; e.fault_axis = sk.fault_axis;
                e.reason = sk.reason; e.rebased = 0; e.open = 0;
                for (int a = 0; a < 6; ++a) { e.rs[a] = sk.rs[a]; e.edge[a] = sk.edge[a]; e.spread[a] = sk.spread[a]; e.home[a] = sk.home[a]; if (sk.rs[a] == r14home::R_START_OPEN) e.open |= 1 << a; }
            }
            std::string msg;
            if (!e.ok) msg = "no end reported (" + m_hm_note + ")";
            else {
                char b[300];
                snprintf(b, sizeof(b), "%s mask 0x%02x mode %d: rebased 0x%02x open 0x%02x fault_axis %d (%s)", e.result.c_str(), e.mask, e.mode, e.rebased, e.open, e.fault_axis, e.reason.c_str());
                msg = b;
                if (e.res == r14home::R_FAULT) msg += "; every axis stopped at once: the board FAULT, the reference dropped";
                if (e.open) msg += "; START_OPEN axes did not move (the sensor read OPEN at the start: in the magnet)";
                for (int a = 0; a < 6; ++a) if ((e.mask >> a) & 1) {
                    snprintf(b, sizeof(b), "; axis %d %s edge %lld (%.3f deg) spread %lld home %lld pos %lld", a, e.rs[a] >= 0 ? r14home::result_name(e.rs[a]) : "-", e.edge[a],
                             r14wire::counts_deg(e.edge[a], ppd), e.spread[a], e.home[a], sk.pos[a]);
                    msg += b;
                }
                if (!m_hm_note.empty()) msg += "; " + m_hm_note;
            }
            bool good = e.ok && e.res == r14home::R_OK && (q6.mode == 0 || e.rebased == (int(q6.mask) & ~e.open)) && k > 0;
            if (m_hm_drop) {   // APP42b: the torque-drop homing: DROP:END first, then the seek it ran (if it got that far)
                r14wire::DropEnd de; std::string ph;
                { std::lock_guard<std::mutex> g(m_stat_lock); de = m_stat.drop_end; ph = m_stat.drop_phases; }
                char b[300];
                snprintf(b, sizeof(b), "torque-drop homing %s%s%s (phases %s; closed 0x%02x open 0x%02x)", de.ok ? de.result.c_str() : "no DROP:END", de.reason.empty() ? "" : " ",
                         de.reason.c_str(), ph.c_str(), de.closed < 0 ? 0 : de.closed, de.open < 0 ? 0 : de.open);
                std::string dm = b;
                if (de.ok && !de.homed) dm += "; the board FAULT, the reference and homed dropped; torque stays as the drop left it (off before ENERGISE)";
                msg = dm + (m_hm_got_end6 ? "; seek: " + msg : (m_hm_note.empty() ? std::string() : "; " + m_hm_note));
                good = good && m_hm_got_end6 && de.ok && de.homed;
            }
            homeFinish(good ? "ok" : "failed", msg + (k < 0 ? " (final readback: " + m_hm_fail + ")" : ""));
            break;
        }
        r14wire::SeekEnd e = m_hm_end; r14wire::SeekStatus sk; long long ppd = m_scale.ppd_milli;
        { std::lock_guard<std::mutex> g(m_stat_lock); sk = m_stat.seek; }
        if (!m_hm_got_end && sk.ok) {   // no SEEK:END: the board's SEEK? reply says what happened
            e.ok = true; e.seq = sk.seq; e.res = sk.res; e.result = sk.result; e.axis = sk.axis; e.edge = sk.edge; e.spread = sk.spread; e.edges = sk.edges; e.home = sk.home;
            e.rebased = 0; e.reason = sk.reason;
        }
        char b[400];
        if (!e.ok) snprintf(b, sizeof(b), "no end reported (%s)", m_hm_note.c_str());
        else if (e.res == r14home::R_OK)
            snprintf(b, sizeof(b), "OK axis %d: edge %lld counts (%.3f deg) spread %lld counts (%.3f deg) over %zu approach(es)%s", e.axis, e.edge, r14wire::counts_deg(e.edge, ppd),
                     e.spread, r14wire::counts_deg(e.spread, ppd), e.edges.size(),
                     q.mode == 1 ? (e.rebased == 1 ? (std::string("; home at ") + std::to_string(e.home) + " counts: the axis is re-zeroed there (reference from the sensor)").c_str() : "; NOT re-zeroed (rebased=0)")
                                 : "; back at the start count 0 (measure)");
        else if (e.res == r14home::R_FAULT)
            snprintf(b, sizeof(b), "FAULT axis %d: %s (the board stopped at once: phase FAULT, the reference dropped; stopped at %lld counts, %.3f deg)%s%s", e.axis, e.reason.c_str(),
                     sk.pos, r14wire::counts_deg(sk.pos, ppd), m_hm_note.empty() ? "" : "; ", m_hm_note.c_str());
        else if (e.res == r14home::R_START_OPEN)
            snprintf(b, sizeof(b), "START_OPEN axis %d (%s): the sensor read OPEN (magnet) at the start: no motion at all, phase OFF, the reference kept "
                     "(the arm is in the magnet, or the sensor is dead; an arm above home: Seek down)%s%s", e.axis, e.reason.c_str(), m_hm_note.empty() ? "" : "; ", m_hm_note.c_str());
        else   // NO_EDGE, MAX_STEPS, NO_RECLOSE, EDGE_LOST, HOME_RANGE: never reversed, stopped in place, a latched fault
            snprintf(b, sizeof(b), "%s axis %d (%s): stopped in place at %lld counts (%.3f deg) from the start, no reversal; the board FAULT, the reference dropped%s%s",
                     e.result.c_str(), e.axis, e.reason.c_str(), sk.pos, r14wire::counts_deg(sk.pos, ppd), m_hm_note.empty() ? "" : "; ", m_hm_note.c_str());
        const bool good = e.ok && e.res == r14home::R_OK && (q.mode == 0 || e.rebased == 1) && k > 0;
        homeFinish(good ? "ok" : "failed", std::string(b) + (k < 0 ? " (final readback: " + m_hm_fail + ")" : ""));
        break;
    }
    case H_DISARM: {
        keep();
        const int k = lines();
        if (k == 0) break;
        m_hm_keep = false;
        if (k < 0) { sendHome("COM:STOP", now); homeFinish("refused", m_hm_note + "; COM:DISARM refused (" + m_hm_fail + "): COM:STOP sent"); break; }
        homeFinish("refused", m_hm_note + "; disarmed (COM:DISARM), the reference kept; nothing moved");
        break;
    }
    default:
        break;
    }
}
bool R14Link::setGear(int gear, bool confirm, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (gear != 1 && gear != 2) { err = "gear: 1 or 2 (AASD-15A Pn098/Pn102 as set at the drives)"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.board_build < 30) { err = "gear: the board has no gear setting (build 30 or later)"; return false; }
    if (m_stat.state != "READY" && m_stat.state != "ENDED") { err = "gear: between runs only (state " + m_stat.state + ")"; return false; }
    const std::string l = std::string(confirm ? "COM:GEAR CONFIRM " : "COM:GEAR ") + std::to_string(gear);
    // Stage 1 audit note: m_stat.last_setting below is written with m_stat_lock held (g, above) as well as m_set_lock: not a race.
    // Lock order stat -> set, as everywhere (cueaxWrite, homeQueue, testHoldLocks); nothing takes them the other way round.
    std::lock_guard<std::mutex> s(m_set_lock);
    if (m_set_lines.size() >= 4) { err = "gear: settings queue full"; return false; }
    m_set_lines.push_back(l); m_stat.last_setting = l;
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
bool R14Link::setLimit(double deg, std::string& err) {
    if (!m_open.load()) { err = "not open"; return false; }
    if (!(deg >= 1.0 && deg <= 60.0)) { err = "limit: 1..60 degrees from home (the owner's +-60)"; return false; }
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_stat.board_build < 31) { err = "limit: the board has no travel limit setting (build 31 or later)"; return false; }
    if (m_stat.state != "READY" && m_stat.state != "ENDED") { err = "limit: between runs only (state " + m_stat.state + ")"; return false; }
    const long long md = (long long)llround(deg * 1000.0);
    const std::string l = r14wire::limit_line(md);
    if (!r14wire::limit_line_ok(l)) { err = "limit: " + l; return false; }
    std::lock_guard<std::mutex> s(m_set_lock);   // m_stat_lock held too (g, above): last_setting is written under both
    if (m_set_lines.size() >= 4) { err = "limit: settings queue full"; return false; }
    m_set_lines.push_back(l); m_stat.last_setting = l;
    wakeLink(); return true;   // stage 1: the link thread wakes for it at once
}
// The board's gear and travel limit into the caps of its build, and into the status (link thread).
void R14Link::applyScale() {
    m_caps = r14wire::build_caps(m_build);
    if (m_gov_tag) m_caps.gov = true;   // 48-gov: the caps are rebuilt here; the BUILD line's gov=1 stays
    r14wire::apply_scale(m_caps, m_scale, m_build);
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.limit_max = m_caps.limit_max; m_stat.win_max = m_caps.win_max; m_stat.window_max = m_caps.window_max;
    m_stat.owner_max = m_caps.owner_max; m_stat.div_cap = m_caps.div_cap;
    m_stat.gear_known = m_scale.have; m_stat.limit_known = m_scale.have_limit;
    m_stat.gear = m_scale.gear; m_stat.gear_confirmed = m_scale.confirmed; m_stat.gear_arm_ok = m_scale.arm_ok; m_stat.gear_why = m_scale.why;
    m_stat.ppd_milli = m_scale.ppd_milli; m_stat.live_max = m_scale.live_max; m_stat.div_max_board = m_scale.div_max;
    m_stat.limit_md = m_scale.limit_md; m_stat.limit_counts = m_scale.limit_counts; m_stat.limit_stored = m_scale.limit_stored;
}

void R14Link::close() {
    if (!m_open.load()) return;
    // An ordered end first if a run is in hand (at most 3 s), then the thread ends.
    m_req.store(2); wakeLink();
    for (int i = 0; i < (m_cfg.six ? 2000 : m_cfg.live6 ? 1600 : 300); i++) {   // six: a park eases six arms home (up to 20 s); live6: the walk home
        std::string st;
        { std::lock_guard<std::mutex> g(m_stat_lock); st = m_stat.state; }
        if (st != "STREAMING" && st != "HOLDING" && st != "STOPPING" && st != "STARTING" && st != "ARMING" && st != "SETUP" && st != "HOMING") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    m_quit.store(true); wakeLink();
    if (m_thread.joinable()) m_thread.join();
    m_keep_on.store(false); m_keep_quit.store(true); keepSignal();   // APP39: the heartbeat thread ends before the port closes
    if (m_keep_thread.joinable()) m_keep_thread.join();
    if (m_port) { std::lock_guard<std::mutex> pl(m_port_lock); m_port->close(); m_port.reset(); }
    log("EV close");
    if (m_log) { logStop(); fclose(m_log); m_log = nullptr; }
    m_want_samples.store(false);
    { std::lock_guard<std::mutex> g(m_tl_lock); if (m_tune_jsonl) { fclose(m_tune_jsonl); m_tune_jsonl = nullptr; } }   // APP36
    m_open.store(false);
    { std::lock_guard<std::mutex> g(m_shape_lock); m_shape_next = tune::AxisShape(); m_gov_has = false; }   // REVIEW R1: close clears it (and the governor setting)
    m_shape_on = m_shape_prev = false;
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.open = false; m_stat.state = "CLOSED"; m_stat.shape_next = "identity"; m_stat.gov_next.clear();
}

void R14Link::push(const R14Sample& s) {
    m_samples_in.fetch_add(1, std::memory_order_relaxed);
    const uint64_t h = m_head.load(std::memory_order_relaxed);
    if (h - m_tail.load(std::memory_order_acquire) >= RING) { m_ring_drop.fetch_add(1, std::memory_order_relaxed); return; }
    m_ring[h % RING] = s;
    m_head.store(h + 1, std::memory_order_release);
    if (m_want_samples.load(std::memory_order_relaxed)) wakeLink();   // stage 1: the link forwards it at once (no 1 ms tick)
}

R14LinkStatus R14Link::status() const {
    std::lock_guard<std::mutex> g(m_stat_lock);
    R14LinkStatus s = m_stat;
    s.stop_wait_park_s = stopWaitParkS(); s.stop_wait_live6_s = stopWaitHomeS(15.0); s.stop_wait_m0_s = stopWaitHomeS(30.0);   // build 46
    s.samples_in = m_samples_in.load();
    s.samples_dropped_ring = m_ring_drop.load();
    s.gate = m_gate.load();
    s.keep_thread_sent = m_keep_sent.load(); s.seek_keeps = s.keep_thread_sent; s.keep_gap_max_ms = double(m_keep_gap_max_us.load()) / 1000.0;   // APP39
    s.keep_stall_stops = m_keep_stall_stops.load(); s.keep_stall_ms = double(m_keep_stall_us.load()) / 1000.0;
    s.seek_keeps_in_run = m_keep_marked.load() ? s.keep_thread_sent - m_keep_mark.load() : 0;   // APP40
    s.rig_load = m_rig_load.load(); s.rig_dwell_ms = m_lr_dwell_ms.load();   // APP42b
    return s;
}

R14ThreadPerf R14Link::perf(bool take_gaps) {
    R14ThreadPerf p;
    p.open = m_open.load();
    p.link_wakes = m_link_wakes.wakes(); p.keep_wakes = m_keep_wakes.wakes();
    p.link_gap_max_us = take_gaps ? m_link_wakes.takeGapMaxUs() : m_link_wakes.peekGapMaxUs();
    p.keep_gap_max_us = take_gaps ? m_keep_wakes.takeGapMaxUs() : m_keep_wakes.peekGapMaxUs();
    p.keep_on = m_keep_on.load();
    p.keep_gap_max_ms = double(m_keep_gap_max_us.load()) / 1000.0;
    p.keep_sent = m_keep_sent.load();
    p.log_queued = m_logq_head.load(); p.log_dropped = m_logq_dropped.load();
    std::lock_guard<std::mutex> g(m_stat_lock);
    p.tx_frames = m_stat.tx_frames; p.tx_query = m_stat.tx_query; p.tx_keep = m_stat.tx_keep; p.tx_raw = m_stat.tx_raw; p.rx_lines = m_stat.rx_lines;
    p.state = m_stat.state;
    return p;
}

bool R14Link::send(const std::string& cmd, double now) {
    const bool homing = m_hm_tx && r14wire::homing_line_ok(cmd);   // APP37: the homing transaction's lines (r14_homing.h), from homeStep only
    const bool field = m_fd_tx && (cmd == "R14:FIELD=0" || cmd == "R14:FIELD=1");   // APP39b: the sensor power switch, from fieldStep only
    if (!homing && !field &&(m_cfg.live6 ? !r14wire::verb_allowed_live6(cmd) : !r14wire::verb_allowed(cmd, m_cfg.six))) {
        log("EV REFUSED-TO-SEND %s", cmd.c_str());
        std::lock_guard<std::mutex> g(m_stat_lock); m_stat.tx_refused++;
        return false;
    }
    std::vector<uint8_t>& f = m_tx_frame;   // stage 1: one buffer, reused (link thread only)
    if (!r14wire::frame_command(cmd, f)) return false;
    if (m_port_lost.load()) return false;   // APP48: nothing goes to a lost port
    const bool ok = portWrite(f.data(), f.size());   // APP39: shared with the heartbeat thread (stage 1: no app lock on a concurrent port)
    if (m_log) logPush(LOG_TX, now, cmd.data(), cmd.size(), f.data(), f.size(), ok);   // stage 1: hex dump and file write on the log thread
    m_tx_fail_n = ok ? 0 : m_tx_fail_n + 1;   // APP48
    std::lock_guard<std::mutex> g(m_stat_lock);
    if (m_t_last_tx > 0 && (now - m_t_last_tx) * 1000.0 > m_stat.tx_gap_max_ms && (m_state == STREAMING || m_state == HOLDING))
        m_stat.tx_gap_max_ms = (now - m_t_last_tx) * 1000.0;
    m_t_last_tx = now;
    m_stat.tx_frames++; m_stat.tx_bytes += f.size();
    if (starts(cmd, "COM:RAW ")) m_stat.tx_raw++;
    else if (starts(cmd, "COM:KEEP ")) m_stat.tx_keep++;
    else if (cmd.back() == '?' || cmd == "COM:STATUS") m_stat.tx_query++;
    return ok;
}

void R14Link::onLine(const std::string& line, double now) {
    if (m_log) logPush(LOG_RX, now, line.data(), line.size(), nullptr, 0, true);
    std::lock_guard<std::mutex> g(m_stat_lock);
    m_stat.rx_lines++;
    if (m_t_last_rx > 0 && (now - m_t_last_rx) * 1000.0 > m_stat.rx_gap_max_ms && (m_state == STREAMING || m_state == HOLDING))
        m_stat.rx_gap_max_ms = (now - m_t_last_rx) * 1000.0;
    m_t_last_rx = now; m_stat.last_rx_qpc = now;   // APP48
    homeOnLine(line, now);   // APP37: the homing replies (and the reply the homing step waits for)
    if (m_fd_wait) {         // APP39b: the reply to R14:FIELD=n (t39 R14Hardware.cpp:128; R14:ERR when refused)
        if (starts(line, "R14:FIELD request")) m_fd_wait = false;
        else if (starts(line, "R14:ERR") || starts(line, "COM:ERR")) { m_fd_wait = false; m_fd_fail = "the board answered " + line; }
    }
    {   // APP39 PCB status: every refusal, reject, COM:ERR and abnormal end into the event log (its code for r14_pcb.h's table).
        std::string rs;
        if (starts(line, "COM:REJECT ")) { if (!starts(line, "COM:REJECT kind=3 ")) eventLocked("COM_REJECT", line, now); }   // KEEP before ARMED: normal
        else if (starts(line, "COM:ERR")) eventLocked("COM_ERR", line, now);
        else if (starts(line, "PADREF:refused")) eventLocked("PADREF_REFUSED", line, now);
        else if (line.find("REFUSED ") != std::string::npos && r14wire::field(line, "reason", rs)) eventLocked(rs, line, now);
        else if (starts(line, "STREAM:END ") && r14wire::field(line, "end", rs) && rs != "CONSOLE_STOP" && rs != "PATTERN_DONE") eventLocked(rs, line, now);
        else if ((starts(line, "SEEK:END ") || starts(line, "SEEK6:END ")) && r14wire::field(line, "result", rs) && rs != "OK" && r14wire::field(line, "reason", rs)) eventLocked(rs, line, now);
    }
    if (starts(line, "BUILD:")) {
        m_have_build = true; m_stat.build_line = line;
        std::string commit; r14wire::field(line, "commit", commit);
        m_build_ok = field_num(line, "rev") == 11 && std::find(m_cfg.expect_build.begin(), m_cfg.expect_build.end(), field_num(line, "build")) != m_cfg.expect_build.end() && commit.find("dirty") == std::string::npos &&
                     (m_cfg.expect_commit.empty() || commit.compare(0, m_cfg.expect_commit.size(), m_cfg.expect_commit) == 0);
        m_build = field_num(line, "build"); m_caps = r14wire::build_caps(m_build);
        m_gov_tag = line.find(" gov=1") != std::string::npos;   // 48-gov: build 47c + the build-34b governor (COM:GOV grammar unchanged)
        if (m_gov_tag) m_caps.gov = true;
        {   // APP39b: what was expected and what the board says, in words (BOARD_BUILD_NOT_EXPECTED)
            std::string w;
            const long long rev = field_num(line, "rev");
            if (std::find(m_cfg.expect_build.begin(), m_cfg.expect_build.end(), m_build) == m_cfg.expect_build.end())
                w = "the board says build " + std::to_string(m_build) + ", this open expects build " + m_stat.expect_builds + " (r14_open expect_build)";
            else if (rev != 11) w = "the board says rev " + std::to_string(rev) + ", expected rev 11";
            else if (commit.find("dirty") != std::string::npos) w = "the board's commit is dirty (" + commit + ")";
            else if (!m_cfg.expect_commit.empty() && commit.compare(0, m_cfg.expect_commit.size(), m_cfg.expect_commit) != 0)
                w = "the board's commit " + commit + " is not the expected " + m_cfg.expect_commit;
            m_stat.build_why = m_build_ok ? std::string() : (w.empty() ? std::string("not the build expected") : w);
            if (!m_build_ok) log("EV build not expected: %s", m_stat.build_why.c_str());
        }
        m_stat.board_build = m_build; m_stat.window_max = m_caps.window_max; m_stat.limit_max = m_caps.limit_max; m_stat.win_max = m_caps.win_max;
        m_stat.cuelive_caps = m_caps.cuelive;
        m_stat.home_caps = r14wire::homing_build(m_build) && m_build_ok;   // APP37
        m_stat.homing_tag = r14wire::build_homing_tag(line);                // APP39: homing=39 has COM:SEEK6
        m_stat.home6_caps = m_stat.home_caps && r14wire::homing6_tag(m_stat.homing_tag);   // APP40: homing=39 or later
        // APP40: homing=40 seek_keep_ms=0: no host lease in a seek (no KEEP once the seek is taken, no HEARTBEAT_STALL stop).
        m_stat.seek_keep_ms = int(r14wire::field_num(line, "seek_keep_ms", -1));
        m_stat.seek_no_lease = m_stat.home6_caps && r14wire::seek_no_lease(line);
        m_seek_no_lease = m_stat.seek_no_lease; m_keep_stall_on.store(!m_seek_no_lease);
        // APP41: homing=41 keep_ms=0: no host lease in any phase: no COM:KEEP at all, no stale-data stop, no stall stop.
        m_stat.keep_ms = int(r14wire::field_num(line, "keep_ms", -1));
        m_stat.no_lease = r14wire::no_host_lease(line);
        m_no_lease = m_stat.no_lease;
        if (m_no_lease) { m_seek_no_lease = true; m_stat.seek_no_lease = m_stat.home6_caps; }
        m_keep_stall_on.store(!m_seek_no_lease && !m_no_lease);
        if (m_no_lease) log("EV board homing=%s keep_ms=%d: no host lease anywhere (no COM:KEEP at all, no stop on stale game data, no stall stop)", m_stat.homing_tag.c_str(), m_stat.keep_ms);
        else if (m_seek_no_lease) log("EV board homing=%s seek_keep_ms=%d: no host heartbeat in a seek (KEEP only through the arm, no stall stop)", m_stat.homing_tag.c_str(), m_stat.seek_keep_ms);
        m_home37 = m_stat.home_caps;   // APP39 PCB status: R14:STATUS polled between runs
        // Build 43: the profile rule (COM:BUILD? profile=1): every game stream needs the verified handshake and tagged frames.
        m_stat.profile_caps = r14wire::profile_caps(line); m_prof_caps.store(m_stat.profile_caps);
        if (m_stat.profile_caps) log("EV board profile=1: game streams need COM:PROFILE (verified digest) and tagged COM:RAW");
        // Build 45: run_cap=0: the board has no LIVE run time limit: max_s 0 is sent, no RUN_TIME stop.
        m_stat.no_run_cap = r14wire::no_run_cap(line); m_no_run_cap.store(m_stat.no_run_cap);
        if (m_stat.no_run_cap) log("EV board run_cap=0: no run time limit (max_s 0 sent, no RUN_TIME stop)");
        m_home39 = m_stat.home6_caps; if (m_home39) m_home_ask = true;   // APP39 needs-home: COM:HOME? at once
        // APP42: homing=42 (hint=1): the start guard; COM:HINT? with COM:HOME?, BELOW passed through. Builds 39-41: none of it.
        m_stat.guard42 = m_stat.home6_caps && r14wire::guard42(line); m_guard42 = m_stat.guard42;
        m_stat.drop42 = m_guard42 && r14wire::drop42(line); m_drop42 = m_stat.drop42;   // APP42b: ABOVE and DROP only with drop=1
        if (m_guard42) log("EV board homing=%s hint=1: the homing start guard (BELOW passed through, COM:HINT? read)", m_stat.homing_tag.c_str());
        // Build 44: the fixed-tick cue (COM:CUEMODE, COM:RAWT, COM:TICK?). Only beside profile=1 (the mode is part of the digest).
        m_stat.fixtick_caps = m_stat.profile_caps && line.find(" fixtick=1") != std::string::npos; m_fix_caps.store(m_stat.fixtick_caps);
        if (m_stat.fixtick_caps) log("EV board fixtick=1: a fixed-tick profile streams COM:RAWT at the plugin's rate");
        // Build 46: walk home on silence, auto-home, the play-out. COM:SILENCE? (the board's stop budgets) and COM:AUTOHOME? once.
        m_stat.silence_caps = line.find(" silence=1") != std::string::npos; m_stat.autohome_caps = line.find(" autohome=1") != std::string::npos;
        m_stat.playout_caps = m_stat.fixtick_caps && line.find(" playout=1") != std::string::npos;
        m_sil_caps.store(m_stat.silence_caps); m_playout_caps.store(m_stat.playout_caps);
        if (m_stat.silence_caps || m_stat.autohome_caps) { m_b46_ask.store(true); log("EV board silence=%d autohome=%d playout=%d: walks home on silence by itself; auto-home is a board setting", m_stat.silence_caps ? 1 : 0, m_stat.autohome_caps ? 1 : 0, m_stat.playout_caps ? 1 : 0); }
        // Build 47: estop_pause=1: the board's E-stop input pauses a game run and the board ramps back in by itself after the reset.
        m_stat.estop_caps = line.find(" estop_pause=1") != std::string::npos; m_es_caps.store(m_stat.estop_caps);
        if (m_stat.estop_caps) log("EV board estop_pause=1: the E-stop button PAUSES a run (no fault); the board resumes by itself after the reset");
        // Build 47c: estop_fastref=1: after a pause the board re-references by its fast path (lower edge from below, re-zero at the edge).
        m_stat.estop_fast_caps = m_stat.estop_caps && line.find(" estop_fastref=1") != std::string::npos;
        if (m_stat.estop_fast_caps) log("EV board estop_fastref=1: the re-reference after a pause takes the fast path (about 4.5 s from the release)");
    } else if (starts(line, "SILENCE:")) {
        // Build 46: COM:SILENCE? (m_stat_lock held). The phase of the run in hand and the board's own stop budgets.
        std::string ph; r14wire::field(line, "phase", ph);
        if (!ph.empty() && ph != m_stat.silence_phase) { m_stat.silence_phase_changes++; log("EV board silence phase %s -> %s", m_stat.silence_phase.c_str(), ph.c_str()); m_stat.silence_phase = ph; }
        m_stat.silence_line = line; m_stat.silence_walks = r14wire::field_num(line, "total", 0); m_stat.home_after_ms = r14wire::field_num(line, "home_after_ms", -1);
        m_stat.board_park_budget_ms = r14wire::field_num(line, "park_budget_ms", 0); m_stat.board_home_budget_ms = r14wire::field_num(line, "home_budget_ms", 0);
        m_park_budget_ms.store(m_stat.board_park_budget_ms); m_home_budget_ms.store(m_stat.board_home_budget_ms);
    } else if (starts(line, "ESTOP:state=") || starts(line, "ESTOP:PAUSE ") || starts(line, "ESTOP:RESUMED") || starts(line, "ESTOP:PAUSE_END") ||
               starts(line, "ESTOP:REREF") || starts(line, "ESTOP:LAST ") || starts(line, "ESTOP:set ") || starts(line, "ESTOP:CUT ") ||
               starts(line, "ESTOP:FASTREF") || starts(line, "ESTOP:FAST ")) {   // build 47c
        // Build 47 (m_stat_lock held): the pause of the run (not a fault) and the board's pause settings.
        std::string st = m_stat.estop_state;
        if (starts(line, "ESTOP:state=")) {
            m_stat.estop_line = line; r14wire::field(line, "state", st); r14wire::field(line, "mode", m_stat.estop_mode);
            m_stat.estop_unc_md = r14wire::field_num(line, "unc_md", -1); m_stat.estop_npause = r14wire::field_num(line, "npause", -1);
            m_stat.estop_pauses = r14wire::field_num(line, "pauses", 0); m_stat.estop_resumes = r14wire::field_num(line, "resumes", 0);
            m_stat.estop_rerefs = r14wire::field_num(line, "rerefs", 0); m_stat.estop_frames = r14wire::field_num(line, "frames_run", 0);
            m_stat.estop_acc_md = r14wire::field_num(line, "acc_md", 0);
            if (m_stat.estop_fast_caps) {   // build 47c (appended fields)
                r14wire::field(line, "way", m_stat.estop_way); r14wire::field(line, "fr_phase", m_stat.estop_fr_phase);
                m_stat.estop_fastrefs = r14wire::field_num(line, "fastrefs", 0); m_stat.estop_fast_falls = r14wire::field_num(line, "falls", 0);
            }
        } else if (starts(line, "ESTOP:LAST ")) m_stat.estop_last_line = line;
        else if (starts(line, "ESTOP:FAST ")) {   // build 47c: COM:ESTOP FAST?
            m_stat.estop_fast_line = line; r14wire::field(line, "way", m_stat.estop_way);
            m_stat.estop_fr_ms = r14wire::field_num(line, "ms", -1); m_stat.estop_rel_ms = r14wire::field_num(line, "rel_ms", -1);
            m_stat.estop_fastrefs = r14wire::field_num(line, "fastrefs", 0); m_stat.estop_fast_falls = r14wire::field_num(line, "falls", 0);
        } else if (starts(line, "ESTOP:FASTREF")) {   // build 47c: the fast re-reference's own lines
            if (line.find(" start ok=1") != std::string::npos) { st = "FASTREF"; m_stat.estop_fr_phase = "MOVE"; }
            else if (starts(line, "ESTOP:FASTREF paused")) { st = "HELD"; m_stat.estop_fr_phase = "NONE"; }
            else if (starts(line, "ESTOP:FASTREF fallback")) { st = "REREF_WALK"; m_stat.estop_fr_phase = "NONE"; }
            else if (starts(line, "ESTOP:FASTREF done")) m_stat.estop_fr_phase = "END";
            m_stat.estop_fast_event = line; m_stat.estop_last_event = line; log("EV board fast re-reference: %s", line.c_str());
        }
        else if (starts(line, "ESTOP:PAUSE ")) { st = "HELD"; m_stat.estop_pause_events++; m_stat.estop_last_event = line; log("EV board PAUSED by the E-stop button (no fault; the board resumes by itself after the reset): %s", line.c_str()); }
        else if (starts(line, "ESTOP:RESUMED")) { st = "NONE"; if (m_stat.estop_fast_caps) m_esf_ask.store(true); m_stat.estop_resume_events++; m_stat.estop_last_event = line; log("EV board resumed after the pause: %s", line.c_str()); }
        else if (starts(line, "ESTOP:PAUSE_END")) { st = "NONE"; m_stat.estop_last_event = line; log("EV board pause ended: %s", line.c_str()); }
        else if (starts(line, "ESTOP:REREF")) { if (line.find(" start ok=1") != std::string::npos) st = "REREF_SEEK"; m_stat.estop_last_event = line; log("EV board re-reference: %s", line.c_str()); }
        if (st != m_stat.estop_state) { m_stat.estop_state_changes++; log("EV pause state %s -> %s", m_stat.estop_state.c_str(), st.c_str()); m_stat.estop_state = st; }
        const std::string& s = m_stat.estop_state;
        m_stat.estop_label = s == "HELD" || s == "DEBOUNCE" || s == "SETTLE" ? "Paused (E-stop button)" : s == "WAIT" ? "Paused (E-stop button): waiting for Resume"
                           : s == "FASTREF" ? "Re-referencing (fast)"   // build 47c
                           : s == "REARM" || s == "REOPEN" ? "Resuming" : s == "REREF" ? "Re-referencing" : s == "REREF_WALK" || s == "REREF_SEEK" ? "Re-referencing" : s == "END_WALK" ? "Stopping (walk home)" : "";
        m_es_paused.store(!m_stat.estop_label.empty());
    } else if (starts(line, "AUTOHOMEA:")) {
        m_stat.autohomea_line = line;
    } else if (starts(line, "AUTOHOME:END ")) {
        m_stat.autohome_end_line = line; eventLocked("AUTOHOME_END", line, now);
    } else if (starts(line, "AUTOHOME:on_power=")) {
        m_stat.autohome_line = line;
    } else if (starts(line, "TICK:") || starts(line, "TICKP:")) {
        // Build 44: the board's fixed-tick counters (COM:TICK?, asked once a second in a fixed-tick run). m_stat_lock is held here.
        if (starts(line, "TICK:")) m_stat.tick_line = line; else m_stat.tickp_line = line;
    } else if (starts(line, "PROFILE:")) {
        // Build 43: the handshake's replies (r14_profile_wire.h). The COM:PROFILE? line ends the setup's wait; its canon follows.
        if (starts(line, "PROFILE:bound=")) {
            m_stat.profile_line = line; m_stat.profile_canon_board.clear();
            const r14wire::ProfileReply r = r14wire::parse_profile(line);
            if (r.ok) m_stat.profile_digest_board = r.board;
            if (m_wait_reply && m_wait_prefix == "PROFILE:bound=") m_wait_reply = false;
        } else if (starts(line, "PROFILE:CANON ")) m_stat.profile_canon_board = line.substr(14);
        else if (starts(line, "PROFILE:CANONW ")) m_stat.profile_canon_board += " " + line.substr(15);
        else if (starts(line, "PROFILE:REFUSED ")) { m_stat.profile_why = line; m_stat.refused = line; }
        else if (starts(line, "PROFILE:bind ")) m_stat.profile_line = line;
    } else if (starts(line, "GEAR:REFUSED ")) {
        // Build 30: the board refused an arm or a stream start for its gear (GEAR_UNCONFIRMED / GEAR_MISMATCH / GEAR_INVALID).
        m_stat.gear_refused = line; m_stat.refused = line;
    } else if (starts(line, "GEAR:gear=")) {
        m_stat.last_gear = line;
        r14wire::BoardScale s = m_scale;
        if (r14wire::parse_gear(line, s)) {
            const bool full = r14wire::field_num(line, "ppd_milli") != -999999999LL;
            if (!full) s.have = s.have && s.gear == m_scale.gear;   // a gear change: the full answer is asked again
            m_scale = s;
            m_stat.gear = s.gear; m_stat.gear_confirmed = s.confirmed; m_stat.gear_arm_ok = s.arm_ok; m_stat.gear_why = s.why;
            if (!full) m_gear_asked = false;
        }
    } else if (starts(line, "LIMIT:deg=")) {
        m_stat.last_limit = line;
        r14wire::BoardScale s = m_scale;
        const long long was = m_scale.limit_md;
        if (r14wire::parse_limit(line, s)) {
            m_scale = s; m_stat.limit_md = s.limit_md; m_stat.limit_counts = s.limit_counts;
            if (s.limit_md != was) m_gear_asked = false;   // a new limit: the bounds of the gear follow it, COM:GEAR? again
        }
    } else if (starts(line, "LIMIT:clamped=")) {
        m_stat.last_limit = line;
    } else if (starts(line, "COM:state=")) {
        m_have_status = true; m_stat.last_status = line;
        if (m_token_pending) {   // APP39b token_auto: the token the board holds (its last COM:REF), else kAutoToken
            const long long t = field_num(line, "token");
            m_cfg.token = t > 0 && t <= 0xffffffffLL ? uint32_t(t) : R14LinkConfig::kAutoToken;
            m_token_pending = false; m_stat.token = m_cfg.token;
            log("EV token_auto token=%lu (%s)", (unsigned long)m_cfg.token, t > 0 ? "the board's" : "the board holds none: the default");
        }
        const long long st = field_num(line, "state"), ref = field_num(line, "ref");
        m_stat.pos = field_num(line, "pos"); m_stat.pad = field_num(line, "pad");
        m_board_state = st; m_board_exact = field_num(line, "exact"); m_t_board_state = now; m_stat.board_state = st;
        { std::string rs; r14wire::field(line, "reason", rs); m_board_reason = rs; }
        m_t_status = now; m_stat.status_qpc = now;
        if ((st == 6 || st == 9) && m_board_reason != m_last_board_reason) eventLocked(m_board_reason, line, now);   // APP39: a board FAULT / HELD
        m_last_board_reason = (st == 6 || st == 9) ? m_board_reason : std::string();
        if (m_cfg.dry) m_status_ok = st == 0 && ref == 0;
        else m_status_ok = st == 0 && ref == 1 && field_num(line, "token") == (long long)m_cfg.token && field_num(line, "mask") == ((m_cfg.six || m_cfg.live6) ? 63 : 1) &&
                            field_num(line, "pos") == 0 && field_num(line, "target") == 0 && field_num(line, "pad") == 0 && field_num(line, "exact") == 1;
        if (m_state == ARMING && m_arm && st == 4) m_wait_reply = false;   // armed on axis 0 alone
    } else if (starts(line, "COM:ACCEPT ")) {
        m_stat.accepts++;
        if (m_cx_wait && starts(line, m_cx_prefix.c_str())) m_cx_wait = false;   // APP35: the page's COM:CUEAX line taken
        if (m_env_wait && starts(line, m_env_prefix.c_str())) m_env_wait = false; // APP36: the envelope line taken
        if (m_wait_reply && starts(line, m_wait_prefix.c_str())) {
            m_wait_reply = false;
            const long long a = field_num(line, "arm_id");
            if ((starts(line, "COM:ACCEPT kind=2 ") || starts(line, "COM:ACCEPT kind=24 ")) && a > 0) m_arm = uint32_t(a);
        }
    } else if (starts(line, "COM:REJECT ")) {
        m_stat.rejects++;
        if (starts(line, "COM:REJECT kind=11 ")) { m_stat.raw_rejects++; m_consec_raw_reject++; }
        if (m_cx_wait && starts(m_cx_prefix, "COM:ACCEPT ") && starts(line, ("COM:REJECT" + m_cx_prefix.substr(10)).c_str())) { m_cx_wait = false; m_cx_fail = "rejected by the board"; }
        if (m_env_wait && starts(m_env_prefix, "COM:ACCEPT ") && starts(line, ("COM:REJECT" + m_env_prefix.substr(10)).c_str())) { m_env_wait = false; m_env_fail = "rejected by the board"; }
        if (m_wait_reply && starts(m_wait_prefix, "COM:ACCEPT ") && starts(line, ("COM:REJECT" + m_wait_prefix.substr(10)).c_str())) { m_wait_reply = false; m_wait_prefix = "REJECTED"; }
    } else if (starts(line, "MCA:preset=")) {
        if (m_wait_reply && m_wait_prefix == "MCA:preset=") m_wait_reply = false;
    } else if (starts(line, "CUEAX:gain_milli=")) {
        // APP35, build 35: what the board holds (in force and in its store). Judged when the link sent COM:CUEAX? with values to expect.
        m_stat.cueax_board = line; m_stat.cueax_reads++;
        if (m_cx_judge) {
            std::string why;
            m_cx_match = r14wire::cueax_matches(r14wire::parse_cueax(line), m_cx_judge_want, m_cx_judge_saved, &why);
            m_stat.cueax_match = m_cx_match; m_stat.cueax_why = why;
            m_cx_judge = false;
        }
        if (m_wait_reply && m_wait_prefix == "CUEAX:gain_milli=") m_wait_reply = false;
        if (m_cx_wait && m_cx_prefix == "CUEAX:gain_milli=") m_cx_wait = false;
    } else if (starts(line, "CUEAX:saved=")) {
        m_stat.cueax_saved = line;
        const r14wire::CueAxSaved sv = r14wire::parse_cueax_saved(line);
        m_cx_saved_ok = sv.ok && sv.saved == 1 && sv.stored == r14::cueax::OK;
    } else if (starts(line, "CUELIVE:ok ") || starts(line, "CUELIVE:refused ")) {
        // APP36, build 36: the answer to the live line in hand.
        m_stat.cuelive_answer = line;
        if (m_lt_wait) m_lt_answer = line;
    } else if (starts(line, "CUELIVE:run=")) {
        m_stat.cuelive_board = line; m_stat.cuelive_reads++;
        m_cl_board_slew = field_num(line, "slewing", 0) == 1;   // APP36: read again while the board says a value glides
    } else if (starts(line, "CUELIVE:AX ")) {
        m_stat.cuelive_ax_board = line;
        m_lt_rb_wait = false;   // the second line of COM:CUELIVE?: the readback is in
    } else if (starts(line, "CUEENV:set=")) {
        m_stat.cueenv_board = line; m_stat.cueenv_reads++;
        if (m_env_judge) {
            std::string why;
            m_env_match = r14wire::cueenv_matches(r14wire::parse_cueenv(line), m_env_judge_want, m_env_judge_saved, &why);
            m_stat.cueenv_match = m_env_match; m_stat.cueenv_why = why;
            m_env_judge = false;
        }
        if (m_wait_reply && m_wait_prefix == "CUEENV:set=") m_wait_reply = false;
        if (m_env_wait && m_env_prefix == "CUEENV:set=") m_env_wait = false;
    } else if (starts(line, "CUEENV:saved=")) {
        m_stat.cueenv_saved = line;
        const r14wire::CueAxSaved sv = r14wire::parse_cueenv_saved(line);
        m_env_saved_ok = sv.ok && sv.saved == 1;
    } else if (starts(line, "LIVEM:")) {
        // APP36, build 36: one metrics window, converted with the board's own scale (COM:GEAR? ppd).
        m_stat.livem_board = line;
        r14wire::LiveMetrics mt = r14wire::parse_livem(line, m_scale.have ? m_scale.ppd_milli : 0);
        if (mt.ok) {
            mt.t_qpc = now; mt.seq_app = ++m_stat.metrics_seq; m_stat.livem_n++;
            m_metrics.push_back(mt);
            while (m_metrics.size() > 600) m_metrics.pop_front();
        } else m_stat.livem_bad++;
    } else if (starts(line, "CUE:")) {
        m_stat.cue_board = line;
        if (m_cx_wait && m_cx_prefix == "CUE:") m_cx_wait = false;
    } else if (m_cfg.live6 && starts(line, "COM:ERR") && m_tilt_probe == 1 && m_state == OPENING) {
        // Build 28 has no COM:TILT: COM:TILT? is an unknown command there (the probe's answer).
        m_stat.errs++; m_tilt_probe = 3;
    } else if (m_cfg.live6 && starts(line, "STREAM:REFUSED ")) {
        m_stat.refused = line;
        if (m_wait_reply && m_state == STARTING) { m_wait_reply = false; m_wait_prefix = "REJECTED"; }
    } else if (m_cfg.live6 && starts(line, "PADSEL:")) {
        m_padsel_seen = field_num(line, "set"); m_stat.padsel_set = m_padsel_seen;
    } else if (m_cfg.live6 && starts(line, "STREAM:END6 ")) {
        const r14wire::End6 e = r14wire::parse_end6(line);
        m_got_end6 = true; m_t_end6 = now; m_end6_ok = r14wire::end6_exact(e);
        if (m_end6_ok && m_padsel_arm) {
            // Review: the lanes counted must be the set this arm asked for (firmware pads_open kPadSet:
            // set 1 = axes 1 2 3, set 3 = axes 3 4 5, axis 0 always), not only the PADSEL: reply.
            const long long want = m_padsel_arm == 1 ? 0x0f : 0x39;
            if (e.counted != want) { m_end6_ok = false; log("EV END6 counted 0x%02llx but COM:PADSEL %d wants 0x%02llx", e.counted, m_padsel_arm, want); }
        }
        m_stat.last_end6 = line; m_stat.end6_runs++; m_stat.end6_exact = m_end6_ok; m_stat.counted = e.counted;
        for (int i = 0; i < 6; i++) { m_stat.booked6[i] = e.booked[i]; m_stat.pin6[i] = e.pin[i]; m_stat.diff6[i] = e.diff[i]; m_stat.known6[i] = e.known[i]; }
        if (m_end6_ok) m_stat.end6_exact_runs++; else m_stat.mismatch = true;
        // Build 31css: css=<on>,<blocks>,<scaled>,<hold>,<forced>,<smallest scale permille> (absent before 31css).
        {
            std::string cs;
            if (r14wire::field(line, "css", cs)) { m_stat.css_run = atoi(cs.c_str()); m_stat.css_figures = cs; }
            else { m_stat.css_run = -1; m_stat.css_figures.clear(); }
            if (m_css_arm >= 0 && m_stat.css_run != m_css_arm) log("EV END6 css %d but this arm sent COM:LIVE6CFG css %d", m_stat.css_run, m_css_arm);
        }
    } else if (m_cfg.live6 && starts(line, "GOV:on=")) {
        // Build 34: the governor's setting in force and the last run's figures. During this arm's setup it must be the setting sent.
        m_stat.gov_board = line;
        if (m_gov_sending && r14wire::gov_reply_matches(r14wire::parse_gov(line), m_gov_sent)) m_gov_match = true;
    } else if (m_cfg.live6 && starts(line, "LIVE6CFG:")) {
        m_stat.last_live6cfg = line; m_stat.css_board = (int)field_num(line, "css", -1);   // build 31css
    } else if (m_cfg.live6 && starts(line, "LIVE6:")) {
        if (starts(line, "LIVE6:AXES ")) m_stat.last_live6_axes = line;
        else if (starts(line, "LIVE6:PULSES ")) { m_stat.last_live6_pulses = line; m_t_live6 = now; }
        else m_stat.last_live6 = line;
    } else if (starts(line, "COM:ERR")) {
        m_stat.errs++;
        if (m_cx_wait) { m_cx_wait = false; m_cx_fail = "the board answered " + line; }   // APP35
        if (m_env_wait) { m_env_wait = false; m_env_fail = "the board answered " + line; }   // APP36
        if (m_lt_wait && m_lt_answer.empty()) m_lt_answer = line;                          // APP36: the live line in hand
        if (line.find("queue full") != std::string::npos) m_stat.queue_full++;
        if (m_wait_reply && m_state == SETUP) { m_wait_reply = false; m_wait_prefix = "REJECTED"; }
        if (m_cfg.live6 && m_wait_reply && m_state == STARTING) { m_wait_reply = false; m_wait_prefix = "REJECTED"; }
    } else if (starts(line, "STREAM:END ")) {
        m_got_end = true; m_t_end = now; m_end_phase = field_num(line, "phase", -1); m_stat.last_end = line; m_stat.end_rx_s = now;
        { std::string e; r14wire::field(line, "end", e); m_stat.board_end = e; }
        m_stat.booked = field_num(line, "booked"); m_stat.pin = field_num(line, "pin"); m_stat.diff = field_num(line, "diff");
        if (m_stat.diff != 0 || m_stat.booked != m_stat.pin) m_stat.mismatch = true;
    } else if (starts(line, "AXES:")) {
        m_stat.last_axes = line;
        m_have_axes = true; m_t_axes = now; m_axes_ok = r14wire::axes_at_rest(line);
    } else if (starts(line, "TILT:")) {
        m_stat.last_tilt = line;
        if (m_cfg.live6 && m_tilt_probe == 1) m_tilt_probe = 2;   // COM:TILT? answered: the board has COM:TILT
    } else if (starts(line, "LIVE:")) {
        m_stat.last_live = line;
        m_stat.live_feeds = field_num(line, "feeds", 0); m_stat.live_n500 = field_num(line, "n500", 0);
        std::string pose; if (r14wire::field(line, "pose", pose)) m_stat.live_pose_puts = atoll(pose.c_str());
        m_stat.pos = field_num(line, "pos", m_stat.pos); m_stat.pad = field_num(line, "pad", m_stat.pad);
    }
}

void R14Link::run() {
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    // 1 ms waits without timeBeginPeriod (as input_stream.cpp): a high-resolution waitable timer.
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
    HANDLE timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
#endif
#ifdef _WIN32
    HANDLE rx = m_port ? (HANDLE)m_port->rxEvent() : NULL;
#endif
    int immediate = 0;   // stage 1: passes in a row with no wait (bounded: a 4th waits at least 1 ms)
    while (!m_quit.load()) {
        m_link_wakes.tick();
        const State s0 = m_state; const int h0 = m_hm_step; const bool b0 = m_hm_busy;
        pass(qpcSeconds());
#ifdef _WIN32
        if (m_evented && timer) {
            // APP_PERFORMANCE_PLAN stage 1: wait for work. The port's received data, a request or a pushed sample (m_wake_ev), or
            // the next deadline of this state (nextWake; 1 ms in the states that keep the tick). A pass that changed the state
            // or the homing step runs again at once.
            const double now = qpcSeconds();
            const bool changed = m_state != s0 || m_hm_step != h0 || m_hm_busy != b0;
            double wait = changed ? 0 : nextWake(now) - now;
            if (wait <= 0 && ++immediate > 3) wait = 0.001;
            if (wait > 0) immediate = 0;
            if (wait <= 0) continue;
            if (wait > 1.0) wait = 1.0;
            LARGE_INTEGER due; due.QuadPart = -(LONGLONG)(wait * 1e7); if (!due.QuadPart) due.QuadPart = -1;
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) {
                HANDLE hs[3]; DWORD n = 0;
                hs[n++] = (HANDLE)m_wake_ev; hs[n++] = timer;
                if (rx && !m_rx_err) hs[n++] = rx;   // a failed read: the timer only (never a spin on a signalled event)
                WaitForMultipleObjects(n, hs, FALSE, DWORD(wait * 1000) + 50);
                continue;
            }
        }
        if (timer) {   // before stage 1 (and STEWART_R14_LEGACY_PORT=1, or a port with no rxEvent): a pass every 1 ms
            LARGE_INTEGER due; due.QuadPart = -10000;   // 1 ms, relative
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) { WaitForSingleObject(timer, 50); continue; }
        }
#endif
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
#ifdef _WIN32
    if (timer) CloseHandle(timer);
#endif
}

// APP_PERFORMANCE_PLAN stage 1: when the link thread must run its next pass (QPC seconds) if nothing wakes it before (received
// data, a request, a sample). Every timed condition of pass() in the states listed is a deadline here; a ">" condition is woken
// 0.2 ms after its deadline. Any state or transaction not listed keeps the 1 ms tick of before (opening, setup, arming,
// starting, stopping, a cue / envelope / field / calibration transaction, a live tune in hand). Extra passes are harmless (a
// pass with nothing due sends nothing); a missed deadline would not be, so anything unsure takes the tick.
double R14Link::nextWake(double now) {
    const double kTick = 0.001, kEps = 0.0002;
    double due = now + 1.0;
    auto at = [&](double t) { if (t + kEps < due) due = t + kEps; };
    auto tick = [&]() { return now + kTick; };
    if (m_port_lost.load()) return now + 0.1;   // APP48: nothing to do but wait to be closed
    if (m_port) { const double h = m_port->pollHintS(); if (h > 0) at(now + h - kEps); }
    if (m_rx_err) return tick();
    if (m_req.load() || m_hm_stop_req.load() || m_keep_stall_flag.load()) return now;
    const bool between = m_state == READY || m_state == ENDED;
    const bool streaming = m_state == STREAMING || m_state == HOLDING;
    {
        std::lock_guard<std::mutex> s(m_set_lock);
        if (between && (!m_set_lines.empty() || !m_cx_req.empty() || !m_env_req.empty() || !m_hm_req.empty())) return tick();
        if (m_lt_pending && m_caps.cuelive) return tick();
    }
    if (m_fd_req.load() && (between || m_state == FAULT)) return tick();
    if (m_cx_busy || m_env_busy || m_fd_busy || m_lt_busy || m_lt_rb_due > 0) return tick();
    if (m_home39 && m_home_ask && (between || m_state == OPENING || m_state == FAULT || m_state == HOMING)) return now;
    if (m_cl_read_req && (between || (streaming && m_caps.cuelive && m_cfg.live6))) return now;
    if (m_hall_req.load() && (between || m_state == FAULT || m_state == HOMING)) at(m_t_hall + 0.25);
    switch (m_state) {
    case READY:
    case ENDED:
    case FAULT:
        if (m_hm_busy) return tick();   // a calibration line in hand (H_CAL): short
        at(m_t_last_query + 0.5);
        if (m_home39) at(m_t_home_ask + 1.0);
        if (m_home37) at(m_t_pcb + 0.5);
        if (between && m_build >= 30 && !m_gear_asked) at(m_t_gear_ask + 0.15);
        return due;
    case STREAMING:
    case HOLDING: {
        if (m_head.load(std::memory_order_acquire) != m_tail.load(std::memory_order_relaxed)) return now;   // samples waiting
        if (m_tick_run && m_tick_pending) at(m_tick_tok_t + (1.0 - m_tick_tokens) / double(m_prof_run.send_cap >= 50 ? m_prof_run.send_cap : 500));   // build 44b: the next token of the send cap
        // APP41 merge: a no-lease board (homing=41 keep_ms=0) gets no KEEP and no stale-data stop, so neither is a deadline
        // (both lie in the past during a hold: as deadlines they would turn a held run into a 1 kHz spin).
        if (!m_no_lease) at(m_t_last_keep + 0.1);
        at(m_t_last_query + 0.25);
        if (!m_no_lease) at(m_t_last_sample + m_cfg.stop_after_ms / 1000.0);
        if (m_state == STREAMING) at(m_t_last_sample + m_cfg.hold_after_ms / 1000.0);
        if (!m_no_run_cap.load()) at(m_t_run0 + double(m_cfg.six ? m_cfg.six_bounds.max_s : m_cfg.live.max_s) - 0.5);   // build 45: none on run_cap=0
        if (m_cfg.six) at(m_t_run0 + 0.05);   // the board-state check opens 50 ms into the run
        if (m_caps.cuelive && m_cfg.live6) {
            if (m_cfg.metrics_hz > 0) at(m_t_livem + 1.0 / double(m_cfg.metrics_hz));
            if (!m_cl_asked_run) at(m_t_run_cl + 0.5);
            bool bslew = false; { std::lock_guard<std::mutex> g(m_stat_lock); bslew = m_cl_board_slew; }
            if (bslew || m_lt_settle_id > 0) at(m_t_cl_slew + 0.25);
            if (m_t_lt_start >= 0) at(m_t_lt_start + 0.2);
        }
        return due;
    }
    case HOMING: {
        if (!m_hm_busy) return tick();
        if (m_home39) at(m_t_home_ask + 1.0);
        if (m_hm_wait) at(m_hm_t + 1.0);
        switch (m_hm_step) {
        case H_ARMED: at(m_hm_t_stat + 0.25); at(m_hm_t_step + 2.0); break;
        case H_RUN:
            at(m_hm_t_poll + 0.2); at(m_hm_t_stat + 1.0); at(m_hm_deadline);
            if (m_seek_no_lease && m_t_last_rx > 0) at(m_t_last_rx + kSeekLinkLostMs / 1000.0);   // APP40 merge: LINK_LOST in a seek
            if (m_hm_t_done > 0) at(m_hm_t_done + 0.5);
            break;
        default:
            if (!m_hm_wait) return tick();   // a step between lines: short
            break;
        }
        return due;
    }
    default:
        return tick();
    }
}

// APP39: the homing heartbeat, on its own thread: COM:KEEP <token> <arm> every kKeepPeriodMs on an absolute schedule while
// m_keep_on. It takes only the port lock (held for one write by any thread, never while a reply is awaited) and its own log-queue
// lock, touches no status lock and writes no file, so a slow poll, a stalled link thread or a UI holding the status cannot hold it
// back. It sleeps to its next deadline in one high-resolution timer wait (no polling), opted out of power throttling, and while it
// is on the process is too (HomingBoost). Its gap monitor: a gap of its own past kKeepStallStopMs (the board faults at 250 ms) sends
// COM:STOP once instead of the KEEP, and no more KEEPs: the link thread ends the action failed HEARTBEAT_STALL (a clean stop).
void R14Link::keepRun() {
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    thread_no_throttling();
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
    HANDLE timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    HomingBoost boost;
#endif
    const double period = kKeepPeriodMs / 1000.0, stall_stop = kKeepStallStopMs / 1000.0;
    double next = 0, last = 0;
    bool was_on = false, stopped = false;
    uint32_t seen_gen = m_keep_gen.load();
    std::vector<uint8_t> f; f.reserve(64);   // stage 1: one frame buffer for the thread's life
    auto tx = [&](const char* b) -> bool {
        if (!r14wire::homing_line_ok(b) || !r14wire::frame_command(b, f)) return false;
        // Stage 1: on a concurrent port no app lock: the KEEP is handed to the port at once even while the link thread's own
        // write waits for the device (portWrite); the port keeps the two frames whole and in order.
        const bool ok = portWrite(f.data(), f.size());
        if (m_log) logPush(LOG_TX, qpcSeconds(), b, strlen(b), f.data(), f.size(), ok);   // the log thread writes it
        return true;
    };
    while (!m_keep_quit.load()) {
        m_keep_wakes.tick();
        const double now = qpcSeconds();
        const bool on = m_keep_on.load();
        if (!on) if (const int st = g_keep_stall_ms.exchange(0)) std::this_thread::sleep_for(std::chrono::milliseconds(st));   // APP40 unit tests: held while off
        const uint32_t gen = m_keep_gen.load();
        if (on && (!was_on || gen != seen_gen)) {   // stage 1: a new switch-on (gen) restarts the schedule even if no off was seen
            seen_gen = gen;
            next = now; last = 0; stopped = false;
#ifdef _WIN32
            boost.begin();
#endif
        }
#ifdef _WIN32
        if (!on && was_on) boost.end();
#endif
        if (on && !stopped && now >= next) {
            if (const int st = g_keep_stall_ms.exchange(0)) std::this_thread::sleep_for(std::chrono::milliseconds(st));   // unit tests
            // APP40 (homing=40 only): switched off while this thread was held (the board took the seek): no KEEP, nothing to stop.
            if (!m_keep_stall_on.load() && !m_keep_on.load()) { was_on = true; continue; }   // the next look ends the boost
            const double t0 = qpcSeconds();
            if (last > 0 && t0 - last > stall_stop && m_keep_stall_on.load()) {   // APP40: never against a homing=40 board
                // The gap monitor: this thread was held past kKeepStallStopMs. COM:STOP now (the board stops at once, FAULT, the
                // reference dropped) rather than a KEEP into a lease nearly out: a stall is a clean stop, not a surprise.
                tx("COM:STOP");
                stopped = true;
                m_keep_stall_us.store((long long)((t0 - last) * 1e6)); m_keep_stall_stops.fetch_add(1); m_keep_stall_flag.store(true); wakeLink();
            } else {
                char b[64]; snprintf(b, sizeof(b), "COM:KEEP %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_keep_arm.load());
                if (tx(b)) {
                    const double t = qpcSeconds();
                    if (last > 0) {
                        const long long gap = (long long)((t - last) * 1e6);
                        long long cur = m_keep_gap_max_us.load();
                        while (gap > cur && !m_keep_gap_max_us.compare_exchange_weak(cur, gap)) {}
                    }
                    last = t; m_keep_sent.fetch_add(1);
                }
            }
            next += period;
            if (next < now) next = now + period;   // never a burst to catch up
        }
        was_on = on;
        // To the next deadline in one wait while on. APP_PERFORMANCE_PLAN stage 1: while off (or stopped by its gap monitor) the
        // thread parks on m_keep_ev, set by keepSignal() the moment the heartbeat is switched on (homeStep's keep()) and on close:
        // the first KEEP goes out as soon as the thread runs (before: a look every 2 ms, ~500 wakes/s, first KEEP within 2 ms).
        // The 1 s timeout is only a safety net (a lost signal would delay the first KEEP by at most 1 s, not forever).
#ifdef _WIN32
        if ((!on || stopped) && m_keep_ev && !m_keep_quit.load()) {
            // APP41 merge: off, the wait has no timeout. m_keep_ev is auto-reset and keepSignal() follows every switch-on and the
            // close, so a signal given between the look at m_keep_on and this wait stays set and ends it at once: nothing is lost.
            // Against a homing=41 board (never switched on) the thread so wakes not at all after its first park.
            WaitForSingleObject((HANDLE)m_keep_ev, stopped && on ? 50 : INFINITE);
            continue;
        }
#endif
        double wait = 0.002;
        if (on && !stopped) { wait = next - qpcSeconds(); if (wait < 0.0002) wait = 0.0002; if (wait > period) wait = period; }
#ifdef _WIN32
        if (timer) {
            LARGE_INTEGER due; due.QuadPart = -(LONGLONG)(wait * 1e7);   // relative, 100 ns units
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) {
                // Stage 1: a new switch-on (keepSignal) during this wait wakes the thread at once too.
                HANDLE hs[2] = {timer, (HANDLE)m_keep_ev};
                WaitForMultipleObjects(m_keep_ev ? 2 : 1, hs, FALSE, DWORD(wait * 1000) + 50);
                continue;
            }
        }
#endif
        std::this_thread::sleep_for(std::chrono::microseconds((long long)(wait * 1e6)));
    }
#ifdef _WIN32
    boost.end();
    if (timer) CloseHandle(timer);
#endif
}

void R14Link::pass(double now) {
    // 1. Replies.
    {
        uint8_t buf[4096];
        std::vector<std::string>& lines = m_rx_lines; lines.clear();   // stage 1: reused
        const bool conc = m_port && m_port->concurrent();
        m_rx_err = false;
        for (int k = 0; k < 8; k++) {
            int n = -1;
            if (conc) n = m_port->read(buf, sizeof(buf));   // stage 1: a concurrent port needs no app lock (read is link-thread only)
            else { std::lock_guard<std::mutex> pl(m_port_lock); n = m_port ? m_port->read(buf, sizeof(buf)) : -1; }   // APP39: the port lock for the call only
            if (n < 0) m_rx_err = true;
            if (n <= 0) break;
            m_rx.feed(buf, size_t(n), lines);
        }
        for (const auto& l : lines) onLine(l, now);
        if (m_rx.bad) { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.rx_bad = m_rx.bad; }
    }
    // APP48: the port is gone (USB unplugged, the relay's connection dropped): reads failing for kPortLostS or writes failing in a row.
    // Nothing more is sent; FAULT PORT_LOST; the owner of the link closes it and opens it again for status (never re-arms by itself).
    if (m_rx_err) { if (m_t_rx_fail0 <= 0) m_t_rx_fail0 = now; } else m_t_rx_fail0 = 0;
    if (!m_port_lost.load() && ((m_t_rx_fail0 > 0 && now - m_t_rx_fail0 >= kPortLostS) || m_tx_fail_n >= kPortLostWrites)) {
        m_port_lost.store(true);
        log("EV port lost (%s): nothing more is sent", m_tx_fail_n >= kPortLostWrites ? "writes failed" : "reads failed");
        if (m_hm_busy) homeFinish("failed", "PORT_LOST: the connection to the board was lost");
        setState(FAULT, "PORT_LOST");
        std::lock_guard<std::mutex> g(m_stat_lock); m_stat.port_lost = true;
    }
    if (m_port_lost.load()) { m_req.store(0); return; }
    if (m_fault_clear_req.exchange(false) && m_state == FAULT) { setState(READY, "FAULT_CLEARED"); m_home_ask = true; m_t_last_query = 0; }   // APP48
    // APP39: the heartbeat's gap monitor sent COM:STOP (its own gap past kKeepStallStopMs): the homing action ends failed.
    if (m_keep_stall_flag.exchange(false)) {
        const double ms = double(m_keep_stall_us.load()) / 1000.0;
        log("EV home heartbeat stall: the KEEP thread was held %.1f ms (> %d ms; the homing=39 board's lease is 250 ms): COM:STOP sent", ms, kKeepStallStopMs);
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.estop_tx_s = now; }
        if (m_hm_busy) {
            char b[260]; snprintf(b, sizeof(b), "HEARTBEAT_STALL: the heartbeat thread was held %.0f ms (> %d ms, the homing=39 board's lease is 250 ms): COM:STOP sent "
                                  "(the board stops at once; a seek ends FAULT, the reference dropped)", ms, kKeepStallStopMs);
            homeFinish("failed", b);
        }
    }
    // 2. Requests.
    const int req = m_req.exchange(0);
    if (m_hm_stop_req.exchange(false)) {
        // APP37: the Equipment window's STOP (homeStop): COM:STOP at once, whatever is in hand.
        send("COM:STOP", now);
        log("EV home stop (operator): COM:STOP sent in state %s", name(m_state));
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.estop_tx_s = now; }
        if (m_hm_busy) homeFinish("failed", "STOP: COM:STOP sent by the operator (the board stops at once; a seek ends FAULT, the reference dropped)");
        if (m_state == SETUP || m_state == ARMING || m_state == STARTING || m_state == STREAMING || m_state == HOLDING || m_state == STOPPING) {
            setState(FAULT, "ESTOP_SENT_REFERENCE_DROPPED");
            return;
        }
    }
    if (req == 3) {
        if (m_hm_busy) homeFinish("failed", "E-STOP: COM:STOP sent");   // APP37
        send("COM:STOP", now);
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.estop_tx_s = now; }
        setState(FAULT, "ESTOP_SENT_REFERENCE_DROPPED");
        return;
    }
    if (req == 2) {
        if ((m_state == STREAMING || m_state == HOLDING) && m_got_end && !m_cfg.six) {
            // g31b (REVIEW8 R8-1): the board ended the run already (its STREAM:END is in hand): no COM:STREAM STOP
            // into a finished run (the board would answer REJECT kind=22 and print no second end), the end is kept.
            setState(STOPPING, "BOARD_ENDED");
        } else if (m_state == STREAMING || m_state == HOLDING) {
            char b[64]; snprintf(b, sizeof(b), m_cfg.six ? "COM:PARK %lu %lu" : "COM:STREAM STOP %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm);
            send(b, now); setState(STOPPING, "STOP_REQUESTED");   // g31b: a received end is never cleared (run start clears it)
        } else if (m_state == SETUP || m_state == ARMING || m_state == STARTING) {
            m_req.store(2);   // taken again once the run is in hand: it ends at once, in order
        } else if (m_state == HOMING) {
            // APP37: a seek has no ordered end: COM:STOP (the board stops at once, FAULT, the reference dropped).
            send("COM:STOP", now);
            log("EV home stop (r14_stop / close): COM:STOP sent");
            homeFinish("failed", "STOP requested: COM:STOP sent (the board stops at once; a seek ends FAULT, the reference dropped)");
        }
    }
    // APP39 needs-home: COM:HOME? on a homing=39 board at 1 Hz between runs (and while homing / in FAULT), at once when asked.
    if (m_home39 && (m_state == OPENING || m_state == READY || m_state == ENDED || m_state == FAULT || m_state == HOMING) && (m_home_ask || now - m_t_home_ask >= 1.0)) {
        // APP42: COM:HINT? with it when asked at once (after a homing action / fault / the open) and every 5 s (never in a seek).
        const bool hint = m_guard42 && m_state != HOMING && (m_home_ask || now - m_t_hint_ask >= 5.0);
        m_home_ask = false; m_t_home_ask = now; sendHome("COM:HOME?", now);
        if (hint) { m_t_hint_ask = now; sendHome("COM:HINT?", now); }
    }
    // APP39 PCB status: R14:STATUS (power, alarms, Hall lines) at 2 Hz between runs on a homing board (never while streaming or homing:
    // a seek's own SEEK? / SEEK6? carries hall= then).
    if (m_home37 && (m_state == READY || m_state == ENDED || m_state == FAULT) && now - m_t_pcb >= 0.5) { m_t_pcb = now; sendHome("R14:STATUS", now); }
    const bool gate_ok = m_gate.load() && m_stop_epoch.load() == m_epoch_at_arm;
    const char* kKeep = "COM:KEEP %lu %lu";
    auto keep = [&]() {
        char b[64]; snprintf(b, sizeof(b), kKeep, (unsigned long)m_cfg.token, (unsigned long)m_arm);
        send(b, now); m_t_last_keep = now;
    };
    // Samples that arrived while no run is in hand are not kept.
    if (m_state != STREAMING && m_state != HOLDING) m_tail.store(m_head.load(std::memory_order_acquire), std::memory_order_release);

    switch (m_state) {
    case OPENING:
        if (now - m_t_state < 0.002) break;
        if (!m_have_build && m_t_last_query < m_t_state) {
            send("COM:BUILD?", now); send("COM:STATUS", now); m_t_last_query = now;
            if (m_cfg.live6) { send("COM:AXES?", now); send("COM:TILT?", now); m_tilt_probe = 1; m_t_tilt_probe = now; }
        }
        if (m_cfg.live6 && m_tilt_probe == 1 && now - m_t_tilt_probe > 0.5) m_tilt_probe = 3;   // no answer: no tilt
        if (m_have_build && m_build >= 30 && !m_gear_asked) {
            send("COM:GEAR?", now); if (m_build >= 31) send("COM:LIMIT?", now);
            m_gear_asked = true; m_t_gear_ask = now;
        }
        if (m_have_build && m_build >= 30 && m_scale.have && (m_build < 31 || m_scale.have_limit)) applyScale();
        // APP35, build 35: what the board holds, read once at the open (the page and the status show it; nothing is written).
        if (m_have_build && r14wire::cueax_build(m_build) && !m_cfg.six && !m_cx_open_asked) {
            send("COM:CUE?", now); send("COM:CUEAX?", now); m_cx_open_asked = true;
            if (r14wire::cuelive_build(m_build)) { send("COM:CUEENV?", now); send("COM:CUELIVE?", now); }   // APP36: the envelope and the next arm's values
        }
        if (m_have_build && m_have_status && (!m_cfg.live6 || (m_have_axes && m_tilt_probe >= 2)) &&
            (m_build < 30 || (m_scale.have && (m_build < 31 || m_scale.have_limit)))) {
            if (m_cfg.live6) { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.tilt_on_board = m_tilt_probe == 2; }
            setState(READY, m_build_ok ? "BOARD_ANSWERED" : "BOARD_BUILD_NOT_EXPECTED");
        }
        else if (now - m_t_state > 3.0) setState(FAULT, "NO_REPLY");
        break;
    case READY:
    case ENDED:
        if (m_prof_on) {   // build 43: the run ended: the board cleared its binding (RUN_END); the next arm binds afresh
            m_prof_on = false;
            std::lock_guard<std::mutex> g(m_stat_lock); if (m_stat.profile_state == "VERIFIED") m_stat.profile_state = "SPENT";
        }
        if (now - m_t_last_query > 0.5) {
            // live6: COM:STATUS and COM:AXES? in turn (each once a second, 2 Hz in all).
            send(m_cfg.live6 && (m_poll_k++ & 1) ? "COM:AXES?" : "COM:STATUS", now); m_t_last_query = now;
        }
        // Build 46: once after the BUILD line (and after every run): the walk-home setting with the board's stop budgets, the auto-home state.
        if (m_b46_ask.exchange(false)) { bool ah = false; { std::lock_guard<std::mutex> g(m_stat_lock); ah = m_stat.autohome_caps; }
            if (m_sil_caps.load()) send("COM:SILENCE?", now); if (ah) send("COM:AUTOHOME?", now); }   // build 46 boards only
        if (m_build >= 30) {
            // Build 30/31: a setting from the control API (one a pass), then the gear and the limit read again.
            std::string l;
            { std::lock_guard<std::mutex> s(m_set_lock); if (!m_set_lines.empty()) { l = m_set_lines.front(); m_set_lines.erase(m_set_lines.begin()); } }
            if (!l.empty()) { log("EV setting %s", l.c_str()); send(l, now); m_gear_asked = false; m_scale.have = false; m_t_gear_ask = now; }
            else if (!m_gear_asked && now - m_t_gear_ask > 0.15) {
                send("COM:GEAR?", now); if (m_build >= 31) send("COM:LIMIT?", now);
                m_gear_asked = true; m_t_gear_ask = now;
            }
            if (m_scale.have && (m_build < 31 || m_scale.have_limit)) applyScale();
        }
        if (!m_hm_busy) cueaxStep(now);   // APP35: the ESP cue page's write / read, one line at a time
        if (!m_cx_busy && !m_hm_busy) cueenvStep(now);   // APP36: the envelope's write / read (one transaction at a time)
        if (!m_cx_busy && !m_env_busy && !m_hm_busy) fieldStep(now);   // APP39b: the sensor (field) supply switch
        if (!m_cx_busy && !m_env_busy && !m_fd_busy) homeStep(now);    // APP37: a homing action (a seek moves the link to HOMING)
        if (m_hall_req.load() && now - m_t_hall >= 0.25) { m_hall_req.store(false); m_t_hall = now; sendHome("R14:STATUS", now); }
        liveStep(now, false);              // APP36: a live request left from the run is ended and logged
        if (m_cl_read_req && !m_cx_busy && !m_env_busy) { m_cl_read_req = false; send("COM:CUELIVE?", now); }
        if (req == 1) {
            auto refuse = [&](const char* why) { log("EV arm refused %s", why); std::lock_guard<std::mutex> g(m_stat_lock); m_stat.why = why; eventLocked(why, std::string("arm refused ") + why, now); };
            if (!m_build_ok) { setState(m_state, nullptr); refuse("ARM_REFUSED_BUILD"); break; }
            if (m_cfg.token_auto) { refuse("ARM_REFUSED_NO_TOKEN"); break; }                 // APP39b: a status / homing open never streams
            if (m_fd_busy || m_fd_req.load()) { refuse("ARM_REFUSED_FIELD_BUSY"); break; }   // APP39b: the sensor power switch first
            if (m_cx_busy) { refuse("ARM_REFUSED_CUEAX_BUSY"); break; }   // APP35: the page's COM:CUEAX write / read first
            if (m_hm_busy) { refuse("ARM_REFUSED_HOMING_BUSY"); break; }  // APP37: a homing action first
            m_home_refused_flag = false;
            if (m_home39 && !m_cfg.dry) {   // APP39 needs-home: no motion until all six are homed (the board refuses it NEEDS_HOME)
                r14wire::HomeState hs; double hq = 0;
                { std::lock_guard<std::mutex> g(m_stat_lock); hs = m_stat.home_state; hq = m_stat.home_qpc; }
                if (!hs.ok || now - hq > 3.0) { m_home_ask = true; refuse("ARM_REFUSED_HOME_NOT_READ"); break; }
                if (!hs.homed_all()) { log("EV arm refused NEEDS_HOME homed=0x%02x lost=%s", hs.homed, hs.lost.c_str()); refuse("ARM_REFUSED_NEEDS_HOME"); break; }
            }
            if (m_env_busy) { refuse("ARM_REFUSED_CUEENV_BUSY"); break; }  // APP36: the envelope's write / read first
            {   // Build 43 (docs/GAME_PROFILES.md): the game profile of this arm, fresh (the active plugin's, as setProfile left it).
                R14ProfileArm pa; { std::lock_guard<std::mutex> s(m_set_lock); pa = m_prof_next; }
                m_prof_on = false; m_prof_run = pa; m_tick_run = false;
                auto pstate = [&](const char* st, const std::string& why) {
                    std::lock_guard<std::mutex> g(m_stat_lock);
                    m_stat.profile_state = st; m_stat.profile_why = why; m_stat.profile_game = pa.game; m_stat.profile_key = pa.key; m_stat.profile_name = pa.name;
                    m_stat.profile_digest_app = pa.set ? r14wire::hex8(pa.digest) : std::string(); m_stat.profile_canon_app = pa.canon;
                };
                if (m_prof_caps.load()) {
                    if (!m_cfg.live6) { pstate("REFUSED", "the profile handshake is made for the six-axis LIVE mode only"); refuse("ARM_REFUSED_PROFILE_MODE"); break; }
                    if (!pa.set || !pa.game) { pstate("REFUSED", "no game profile: the active plugin declares no game (plugin_game.h) or none is active"); refuse("ARM_REFUSED_PROFILE_NONE"); break; }
                    if (!pa.refusal.empty()) { pstate("REFUSED", pa.refusal); refuse("ARM_REFUSED_PROFILE_INVALID"); break; }
                    // Build 44: fixed tick needs a fixtick=1 board; per frame keeps build 43's 10 ms rule (100 Hz).
                    if (pa.cue_mode == 1 && pa.playout && !m_playout_caps.load()) { pstate("REFUSED", "the profile plays out every sample (PLAY), the board has no playout=1 (build 46): switch the play-out off or update the board"); refuse("ARM_REFUSED_PROFILE_NEEDS_PLAYOUT"); break; }   // build 46
                    if (pa.cue_mode == 1 && !m_fix_caps.load()) { pstate("REFUSED", "the profile is fixed tick, the board has no fixtick=1 (build 44): set the profile to per frame or update the board"); refuse("ARM_REFUSED_PROFILE_NEEDS_FIXTICK"); break; }
                    if (pa.cue_mode != 1 && pa.hz != 100) { pstate("REFUSED", "the link sends COM:RAW at 10 ms: the profile's COM:CUE rate must be 100 Hz (it is " + std::to_string(pa.hz) + ")"); refuse("ARM_REFUSED_PROFILE_RATE"); break; }
                    m_prof_on = true;
                    m_tick_run = pa.cue_mode == 1;   // build 44: COM:RAWT at the plugin's rate (checked above: a fixtick=1 board)
                    pstate("BINDING", "");
                    log("EV profile arm game=%u key=%s digest=%s rev=%llu lines=%d", unsigned(pa.game), pa.key.c_str(), r14wire::hex8(pa.digest).c_str(), (unsigned long long)pa.rev, int(pa.lines.size()));
                } else if (pa.set && pa.cue_mode == 1) {
                    // Build 44: an old board (no profile=1, so no fixtick=1 either) never gets a fixed-tick profile's run.
                    pstate("REFUSED", "the profile is fixed tick, the board has no fixtick=1 (build 44)"); refuse("ARM_REFUSED_PROFILE_NEEDS_FIXTICK"); break;
                } else if (pa.set) {
                    pstate("NOT_VERIFIABLE", "profile not verifiable on this board (COM:BUILD? has no profile=1): the arm runs as before build 43");
                    log("EV profile not verifiable on this board: game=%u key=%s (the setup lines of the open are sent, untagged frames)", unsigned(pa.game), pa.key.c_str());
                } else pstate("", "");
            }
            if (m_cfg.cueenv.mode != r14wire::CUEENV_NONE && !m_caps.cuelive) { refuse("ARM_REFUSED_CUEENV_NEEDS_BUILD_36"); break; }
            if (m_cfg.metrics_hz > 0 && !m_caps.cuelive) { refuse("ARM_REFUSED_METRICS_NEED_BUILD_36"); break; }
            // APP35: a plan (set / verify) needs a board whose COM:CUEAX grammar the app has read (build 35).
            if (m_cfg.cueax.mode != r14wire::CUEAX_NONE && !m_caps.cueax) { refuse("ARM_REFUSED_CUEAX_NEEDS_BUILD_35"); break; }
            if (!m_status_ok) { refuse("ARM_REFUSED_BOARD_STATE"); break; }
            if (m_build >= 30) {
                // Build 30/31: the gear and the travel limit of the board, read since the last setting.
                if (!m_scale.have || (m_build >= 31 && !m_scale.have_limit) || !m_gear_asked) { refuse("ARM_REFUSED_GEAR_NOT_READ"); break; }
                if (m_scale.arm_ok != 1) { refuse(m_scale.why == "GEAR_UNCONFIRMED" ? "ARM_REFUSED_GEAR_UNCONFIRMED" : m_scale.why == "GEAR_MISMATCH" ? "ARM_REFUSED_GEAR_MISMATCH" : "ARM_REFUSED_GEAR_INVALID"); break; }
                if (m_cfg.expect_gear && m_scale.gear != m_cfg.expect_gear) { refuse("ARM_REFUSED_GEAR_NOT_EXPECTED"); break; }
                if (!m_cfg.live6 && !m_cfg.six && r14wire::live_refusal(m_cfg.live, m_caps.limit_max, m_caps.owner_max, m_cfg.livecfg)) { refuse("ARM_REFUSED_LIMIT_OVER_BOARD"); break; }
            } else if (!m_cfg.live6 && !m_cfg.six && r14wire::live_refusal(m_cfg.live, 29000, 41666 - 2000, m_cfg.livecfg)) { refuse("ARM_REFUSED_LIMIT_OVER_BUILD"); break; }
            // Build 33: COM:LIVECFG needs a board that has it.
            if (m_cfg.livecfg.set() && !m_caps.livecfg) { refuse("ARM_REFUSED_LIVECFG_NEEDS_BUILD_33"); break; }
            if (m_cfg.live6) {
                if (!m_caps.live6) { refuse("ARM_REFUSED_BUILD_HAS_NO_LIVE6"); break; }
                if (now - m_t_status > 1.5) { refuse("ARM_REFUSED_STATUS_OLD"); break; }
                if (!m_cfg.dry && (!m_axes_ok || now - m_t_axes > 1.5)) { refuse("ARM_REFUSED_AXES_NOT_AT_REST"); break; }
                {   // setRunWindow (the engine's arm travel setting): this run's lane limit and pose window; 0: the open's values
                    const int32_t rw = m_run_win_req.load();
                    if (rw > 0) { m_cfg.live.limit = rw; m_cfg.live_win = m_open_win > 0 ? rw : 0; m_cfg.window_cap = (std::max)(m_open_cap, rw); }
                    else { m_cfg.live.limit = m_open_limit; m_cfg.live_win = m_open_win; m_cfg.window_cap = m_open_cap; }
                    std::lock_guard<std::mutex> g(m_stat_lock); m_stat.live_win = m_cfg.live_win;
                }
                {   // setLaneRates (the engine's motion preset): this run's lane rules; 0: the open's. The open's bounds again.
                    LaneReq lr; { std::lock_guard<std::mutex> g(m_lane_lock); lr = m_lane_req; }
                    if (lr.vmax > 0) { m_cfg.live.vmax = lr.vmax; m_cfg.live.w20 = lr.w20; m_cfg.live.w100 = lr.w100; }
                    else { m_cfg.live.vmax = m_open_vmax; m_cfg.live.w20 = m_open_w20; m_cfg.live.w100 = m_open_w100; }
                    r14wire::LiveBounds lb = m_cfg.live; lb.limit = 1;   // the limit is checked below, from the board
                    if (r14wire::live_refusal(lb, r14wire::kStaticLimitMax, r14wire::kStaticLimitMax, m_cfg.livecfg)) { refuse("ARM_REFUSED_LANE_RATES"); break; }
                    if (lr.vmax > 0) log("EV lane rules from the motion preset: vmax=%ld w20=%ld w100=%ld (open's %ld %ld %ld)", (long)lr.vmax, (long)lr.w20, (long)lr.w100, (long)m_open_vmax, (long)m_open_w20, (long)m_open_w100);
                }
                // Build 32: the lane limit and the divergence ceiling from the board when asked (kFromBoard).
                m_live_run = m_cfg.live; m_live_run.limit = r14wire::resolve_limit(m_cfg.live.limit, m_caps);
                m_div_run = r14wire::resolve_div(m_cfg.div_max, m_caps, m_scale);
                if (m_live_run.limit < 1) { refuse("ARM_REFUSED_LIMIT_NOT_FROM_BOARD"); break; }
                if (m_div_run < 1 && !(m_cfg.dry && m_cfg.div_max == 0)) { refuse("ARM_REFUSED_DIV_MAX_NOT_FROM_BOARD"); break; }
                if (m_live_run.limit > m_caps.limit_max || m_live_run.limit > m_caps.owner_max) { refuse("ARM_REFUSED_LIMIT_OVER_BUILD"); break; }
                if (m_div_run > m_caps.div_cap) { refuse("ARM_REFUSED_DIV_MAX_OVER_BOARD"); break; }
                if (m_cfg.live_win > m_live_run.limit) { refuse("ARM_REFUSED_WIN_OVER_LIMIT"); break; }
                log("EV live6 run limit=%ld div_max=%ld (cfg limit=%ld div_max=%ld; board gear=%d div_default=%lld div_max=%lld live_max=%lld)",
                    (long)m_live_run.limit, (long)m_div_run, (long)m_cfg.live.limit, (long)m_cfg.div_max, m_scale.gear, m_scale.div_default, m_scale.div_max, m_scale.live_max);
                { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.div_run = m_div_run; m_stat.limit_run = m_live_run.limit; }
                if (m_cfg.live_win > m_caps.win_max) { refuse("ARM_REFUSED_WIN_NEEDS_BUILD_29"); break; }
                if (r14wire::tune_window(m_cfg.setup) > m_caps.window_max) { refuse("ARM_REFUSED_WINDOW_OVER_BUILD"); break; }
                const int level = m_tilt_level.load();
                if (level > 0 && m_tilt_probe != 2) { refuse("ARM_REFUSED_TILT_NOT_ON_BOARD"); break; }
                // Build 34: the pose governor. A setting that turns it on goes to a build-34 board only; every arm on a build-34
                // board sends a COM:GOV line (the one-shot setting, else OFF), so the board's governor is never left on by accident.
                bool gov_has = false; r14wire::GovSetting gov_set;
                { std::lock_guard<std::mutex> s(m_shape_lock); gov_has = m_gov_has; gov_set = m_gov_next; }
                if (!gov_has && m_cfg.gov_each_arm && m_caps.gov) { gov_has = true; gov_set = m_cfg.gov; }   // 48-gov: the session recipe's governor, every arm
                if (gov_has && gov_set.on && !m_caps.gov) { refuse("ARM_REFUSED_GOV_NEEDS_BUILD_34"); break; }
                if (gov_has && gov_set.vmax == 0) gov_set.vmax = int(m_live_run.vmax);   // F6: the run's LIVE vmax
                if (gov_has && r14wire::gov_refusal(gov_set)) { refuse("ARM_REFUSED_GOV_SETTING"); break; }
                if (!m_gate.load()) { refuse("ARM_REFUSED_GATE"); break; }
                // This arm's lines: [COM:PADSEL n] + the setup + [COM:TILT ..|OFF] (build 28: no COM:TILT, the preset's tilt).
                m_lines6.clear();
                m_padsel_arm = m_padsel_next;
                // Build 31css: the shared speed scale first, when asked (-1: nothing sent, the lines as before).
                // Build 33: the board's LIVE ceilings first, when set (nothing sent otherwise: the lines as before).
                if (m_cfg.livecfg.set()) m_lines6.push_back(r14wire::livecfg_line(m_cfg.livecfg));
                m_css_arm = m_css.load();
                if (m_css_arm >= 0) m_lines6.push_back("COM:LIVE6CFG css " + std::to_string(m_css_arm));
                m_gov_sending = false; m_gov_match = false;
                if (m_caps.gov) {
                    if (!gov_has) { gov_set = r14wire::GovSetting(); gov_set.on = 0; }
                    m_gov_sent = gov_set; m_gov_sending = true;
                    m_lines6.push_back(r14wire::gov_line(gov_set));
                }
                if (m_padsel_next) m_lines6.push_back("COM:PADSEL " + std::to_string(m_padsel_next));
                std::string tl;
                if (m_prof_on) {   // build 43: the game profile's cue set (preset, COM:CUE, COM:TUNE, COM:TILT, COM:CUEAX, COM:CUEWASH)
                    for (const auto& l : m_prof_run.lines) m_lines6.push_back(l);
                    for (const auto& l : m_prof_run.lines) if (starts(l, "COM:TILT ")) tl = l;
                    // Build 44: a fixtick=1 board gets the profile's COM:CUEMODE (FRAME resets an earlier TICK; both are digested).
                    if (m_fix_caps.load() && !m_prof_run.mode_line.empty()) m_lines6.push_back(m_prof_run.mode_line);
                } else {
                for (const auto& l : m_cfg.setup) m_lines6.push_back(l);
                if (m_tilt_probe == 2) { tl = r14wire::tilt_line(m_cfg.tilt, level); m_lines6.push_back(tl); }
                }
                // APP35, build 35: the per-axis cue settings, after COM:CUE (the readback's eff corners are then the run's).
                // set: RESET + the plan's axes [+ SAVE once per open]; every build-35 arm then reads COM:CUEAX? back (none: logged only).
                m_cx_arm = false;
                if (m_caps.cueax) {
                    if (m_cfg.cueax.mode == r14wire::CUEAX_SET && !m_prof_on) {   // build 43: a profile carries its own COM:CUEAX lines
                        for (const auto& l : r14wire::cueax_lines(m_cfg.cueax.want)) m_lines6.push_back(l);
                        if (m_cfg.cueax.save && !m_cx_saved_open) m_lines6.push_back("COM:CUEAX SAVE");
                    }
                    m_lines6.push_back("COM:CUEAX?");
                    m_cx_arm = m_cfg.cueax.mode != r14wire::CUEAX_NONE && !m_prof_on;   // build 43: the profile's digest covers COM:CUEAX
                    log("EV cueax arm mode=%s want=%s", r14wire::cueax_mode_name(m_cfg.cueax.mode), r14wire::cueax_text(m_cfg.cueax.want).c_str());
                }
                // APP36, build 36: every arm reads the envelope back (verify: it must be the plan's, in force and saved).
                m_env_arm = false;
                if (m_caps.cuelive) {
                    m_lines6.push_back("COM:CUEENV?");
                    m_env_arm = m_cfg.cueenv.mode == r14wire::CUEENV_VERIFY;
                    log("EV cueenv arm mode=%s want=%s", r14wire::cueenv_mode_name(m_cfg.cueenv.mode), r14wire::cueenv_text(m_cfg.cueenv.want).c_str());
                }
                if (m_prof_on) {   // build 43: bind the run, then read the board's own digest back (judged after COM:PROFILE?)
                    m_lines6.push_back(r14wire::profile_bind_line(m_cfg.token, m_prof_run.game, m_prof_run.digest));
                    m_lines6.push_back("COM:PROFILE?");
                }
                log("EV live6 arm padsel=%d tilt_level=%d tilt=%s css=%d gov=%s", m_padsel_next, level, tl.empty() ? "none(build has no COM:TILT)" : tl.c_str(), m_css_arm,
                    m_gov_sending ? (gov_set.on ? "on" : "off") : "none(not build 34)");
                std::lock_guard<std::mutex> g(m_stat_lock); m_stat.tilt_line = tl; m_stat.tilt_level = level;
                m_stat.gov_arm = m_gov_sending ? r14wire::gov_line(gov_set) : std::string();
            }
            if (!m_gate.load()) { refuse("ARM_REFUSED_GATE"); break; }
            m_epoch_at_arm = m_stop_epoch.load();
            m_setup_i = 0; m_wait_reply = false; m_wait_prefix.clear(); m_arm = 0; m_consec_raw_reject = 0;
            setState(SETUP, "ARM_REQUESTED");
        }
        break;
    case SETUP:
        if (m_wait_reply) { if (now - m_t_last_tx > 1.0) setState(FAULT, "SETUP_NO_REPLY"); break; }
        if (m_wait_prefix == "REJECTED") { setState(FAULT, m_home_refused_flag ? "NEEDS_HOME" : "SETUP_REJECTED"); break; }
        {
            const std::vector<std::string>& lines = m_cfg.live6 ? m_lines6 : m_cfg.setup;
            if (m_cfg.live6 && m_setup_i > 0 && starts(lines[m_setup_i - 1], "COM:PADSEL ") && m_padsel_seen != m_padsel_next) {
                setState(FAULT, "PADSEL_NOT_SET"); break;
            }
            if (m_cfg.live6 && m_setup_i > 0 && starts(lines[m_setup_i - 1], "COM:GOV ")) {
                bool match; { std::lock_guard<std::mutex> g(m_stat_lock); match = m_gov_match; }
                if (!match) { log("EV gov reply does not carry the setting sent"); setState(FAULT, "GOV_NOT_SET"); break; }
            }
            // APP35, build 35: the SAVE of a set plan must be taken (CUEAX:saved=1 stored=ok); the readback must be the plan.
            if (m_cfg.live6 && m_setup_i > 0 && lines[m_setup_i - 1] == "COM:CUEAX SAVE") {
                if (!m_cx_saved_ok) { log("EV cueax SAVE not taken"); { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.cueax_arm = "SAVE not taken"; } setState(FAULT, "CUEAX_NOT_SAVED"); break; }
                m_cx_saved_open = true;
            }
            if (m_cfg.live6 && m_setup_i > 0 && lines[m_setup_i - 1] == "COM:CUEAX?" && m_cx_arm) {
                bool match; std::string why; { std::lock_guard<std::mutex> g(m_stat_lock); match = m_cx_match; why = m_stat.cueax_why; }
                {
                    std::lock_guard<std::mutex> g(m_stat_lock);
                    m_stat.cueax_arm = std::string(r14wire::cueax_mode_name(m_cfg.cueax.mode)) + (match ? " ok: " + r14wire::cueax_text(m_cfg.cueax.want) : " MISMATCH: " + why);
                }
                if (!match) { log("EV cueax mismatch %s", why.c_str()); setState(FAULT, "CUEAX_MISMATCH"); break; }
                log("EV cueax match mode=%s", r14wire::cueax_mode_name(m_cfg.cueax.mode));
            }
            if (m_prof_on && m_setup_i > 0 && lines[m_setup_i - 1] == "COM:PROFILE?") {   // build 43: the verified handshake
                std::string pl, why; { std::lock_guard<std::mutex> g(m_stat_lock); pl = m_stat.profile_line; }
                const r14wire::ProfileReply r = r14wire::parse_profile(pl);
                const std::string want = r14wire::hex8(m_prof_run.digest);
                if (!r.ok) why = "no PROFILE: readback";
                else if (!r.bound) why = "the board holds no binding (cleared=" + r.cleared + ")";
                else if (r.game != (long long)m_prof_run.game) why = "the board bound game " + std::to_string(r.game) + ", not " + std::to_string(m_prof_run.game);
                else if (r.token != (long long)m_cfg.token) why = "the board bound token " + std::to_string(r.token);
                else if (r.digest != want) why = "the board bound digest " + r.digest + ", not " + want;
                else if (r.board != want) why = "PROFILE_MISMATCH app=" + want + " board=" + r.board;
                {
                    std::lock_guard<std::mutex> g(m_stat_lock);
                    m_stat.profile_state = why.empty() ? "VERIFIED" : "MISMATCH"; m_stat.profile_why = why;
                    if (r.ok) m_stat.profile_digest_board = r.board;
                    if (why.empty()) { m_stat.profile_runs++; m_stat.profile_run_game = m_prof_run.game; m_stat.profile_dropped = 0; }
                }
                if (!why.empty()) {
                    log("EV profile MISMATCH %s (app canon: %s)", why.c_str(), m_prof_run.canon.c_str());
                    { std::lock_guard<std::mutex> g(m_stat_lock); eventLocked("PROFILE_MISMATCH", why, now); }
                    setState(FAULT, "PROFILE_MISMATCH"); break;
                }
                log("EV profile VERIFIED game=%u digest=%s (the board's own digest of what it holds)", unsigned(m_prof_run.game), want.c_str());
            }
            if (m_cfg.live6 && m_setup_i > 0 && lines[m_setup_i - 1] == "COM:CUEENV?" && m_env_arm) {   // APP36
                bool match; std::string why; { std::lock_guard<std::mutex> g(m_stat_lock); match = m_env_match; why = m_stat.cueenv_why; }
                { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.cueenv_arm = std::string("verify") + (match ? " ok: " + r14wire::cueenv_text(m_cfg.cueenv.want) : " MISMATCH: " + why); }
                if (!match) { log("EV cueenv mismatch %s", why.c_str()); setState(FAULT, "CUEENV_MISMATCH"); break; }
                log("EV cueenv match");
            }
            if (m_setup_i < int(lines.size())) {
                const std::string& l = lines[m_setup_i++];
                if (l == "COM:CUEENV?") {   // APP36: the reply line itself is awaited; judged (plan verify) in onLine
                    { std::lock_guard<std::mutex> g(m_stat_lock); m_env_judge = m_env_arm; m_env_judge_want = m_cfg.cueenv.want; m_env_judge_saved = true; m_env_match = false; }
                    m_wait_prefix = "CUEENV:set="; m_wait_reply = true; send(l, now);
                    break;
                }
                if (l == "COM:CUEAX?") {   // APP35: the reply line itself is awaited; judged (plan set / verify) in onLine
                    { std::lock_guard<std::mutex> g(m_stat_lock); m_cx_judge = m_cx_arm; m_cx_judge_want = m_cfg.cueax.want; m_cx_match = false;
                      m_cx_judge_saved = m_cfg.cueax.mode == r14wire::CUEAX_VERIFY || (m_cfg.cueax.mode == r14wire::CUEAX_SET && m_cfg.cueax.save); }
                    m_wait_prefix = "CUEAX:gain_milli="; m_wait_reply = true; send(l, now);
                    break;
                }
                if (l == "COM:PROFILE?") { m_wait_prefix = "PROFILE:bound="; m_wait_reply = true; send(l, now); break; }   // build 43
                if (l == "COM:CUEAX SAVE") m_cx_saved_ok = false;
                m_wait_prefix = (starts(l, "COM:CUE ") || starts(l, "COM:TILT ") || starts(l, "COM:CUEAX ") || starts(l, "COM:CUEWASH ") || starts(l, "COM:CUEMODE ")) ? "COM:ACCEPT kind=12 " :
                                starts(l, "COM:PROFILE ") ? "COM:ACCEPT kind=43 " : starts(l, "COM:TUNE ") ? "COM:ACCEPT kind=7 " :
                                starts(l, "COM:PADSEL ") ? "COM:ACCEPT kind=19 " : (starts(l, "COM:LIVE6CFG ") || starts(l, "COM:LIVECFG ") || starts(l, "COM:GOV ")) ? "COM:ACCEPT kind=29 " : "MCA:preset=";
                if (starts(l, "COM:GOV ")) { std::lock_guard<std::mutex> g(m_stat_lock); m_gov_match = false; }
                if (starts(l, "COM:PADSEL ")) m_padsel_seen = -1;
                m_wait_reply = true; send(l, now);
                break;
            }
        }
        if (m_cfg.live6 && m_cfg.dry) {
            m_wait_prefix = "COM:ACCEPT kind=24 "; m_wait_reply = true;
            send(r14wire::live6_line(m_cfg.token, 0, true, wire_bounds(m_live_run, m_no_run_cap.load()), m_div_run, m_cfg.live_win), now);
            setState(STARTING, "LIVE6_DRY_SENT");
        } else if (m_cfg.dry) {
            m_wait_prefix = "COM:ACCEPT kind=24 "; m_wait_reply = true;
            send(r14wire::live_line(m_cfg.token, 0, true, wire_bounds(m_cfg.live, m_no_run_cap.load())), now);
            setState(STARTING, "LIVE_DRY_SENT");
        } else {
            m_wait_prefix = "COM:ACCEPT kind=2 "; m_wait_reply = true;
            char b[48]; snprintf(b, sizeof(b), "COM:ARM %lu", (unsigned long)m_cfg.token);
            send(b, now);
            setState(ARMING, "ARM_SENT");
        }
        break;
    case ARMING:
        // First the accept (arm_id), then KEEP every 50 ms and STATUS every 250 ms (g31: <= 4 Hz in the arming wait too) until state 4.
        if (m_wait_prefix == "REJECTED") { setState(FAULT, m_home_refused_flag ? "NEEDS_HOME" : "ARM_REJECTED"); break; }
        if (m_wait_reply && !m_arm) { if (now - m_t_state > 1.0) setState(FAULT, "ARM_NO_REPLY"); break; }
        if (m_arm && m_wait_reply) {
            if (!m_no_lease && now - m_t_last_keep > 0.05) keep();   // APP41: no lease in the arm on a homing=41 board: no KEEP
            if (now - m_t_last_query > 0.25) { send("COM:STATUS", now); m_t_last_query = now; }
            if (now - m_t_state > 2.0) setState(FAULT, "ARM_NOT_STATE4");
            break;
        }
        if (m_arm && !m_wait_reply && m_wait_prefix == "COM:ACCEPT kind=2 ") {
            // The accept came: now wait for state 4 (m_wait_reply is cleared by the status line).
            m_wait_reply = true; m_wait_prefix = "STATE4";
            break;
        }
        if (m_arm && !m_wait_reply && m_wait_prefix == "STATE4") {
            if (!gate_ok) { setState(FAULT, "GATE_CLOSED_WHILE_ARMING"); break; }
            if (m_cfg.six) {
                // No COM:STREAM: the first COM:RAW of the arm starts the cue run on engine 0, all six arms.
                m_index.reset(); beginShapeRun(); m_t_run0 = now; m_t_last_sample = now; m_t_last_keep = now; m_got_end = false; m_axes_asked = false;
                m_tail.store(m_head.load(std::memory_order_acquire), std::memory_order_release);
                { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.arm_id = m_arm; m_stat.runs++; m_stat.mismatch = false; m_stat.last_end.clear(); }
                setState(STREAMING, "ARMED_SIX");
                break;
            }
            m_wait_prefix = "COM:ACCEPT kind=23 "; m_wait_reply = true;
            if (m_cfg.live6) { send(r14wire::live6_line(m_cfg.token, m_arm, false, wire_bounds(m_live_run, m_no_run_cap.load()), m_div_run, m_cfg.live_win), now); setState(STARTING, "LIVE6_SENT"); }
            else { send(r14wire::live_line(m_cfg.token, m_arm, false, wire_bounds(m_cfg.live, m_no_run_cap.load())), now); setState(STARTING, "LIVE_SENT"); }
        }
        break;
    case STARTING:
        if (m_wait_prefix == "REJECTED") {
            bool pr = false; { std::lock_guard<std::mutex> g(m_stat_lock); pr = m_prof_on && starts(m_stat.profile_why, "PROFILE:REFUSED "); if (pr) m_stat.profile_state = "REFUSED"; }
            setState(FAULT, m_home_refused_flag ? "NEEDS_HOME" : pr ? "PROFILE_REFUSED_BY_BOARD" : m_cfg.live6 ? "LIVE6_REFUSED" : "LIVE_REJECTED"); break;
        }
        if (m_wait_reply) {
            if (!m_cfg.dry && !m_no_lease && now - m_t_last_keep > 0.05) keep();   // APP41: none on a no-lease board
            if (now - m_t_state > 1.0) setState(FAULT, "LIVE_NO_REPLY");
            break;
        }
        m_index.reset(); beginShapeRun(); beginGovRun(); m_t_run0 = now; m_t_last_sample = now; m_t_last_keep = now; m_got_end = false; m_t_end = 0; m_end_phase = -1;
        // Each run takes its source's sample order afresh ("never older" holds within a run): the engine's motion test numbers its own
        // samples, and a game's samples after it (or a restarted plugin's) must not be held back as "older" than the run before.
        m_last_seq = 0;
        m_tick_n = 0; m_tick_last_tx = 0; m_tick_have_prev = false; m_tick_pending = false; m_tick_q.clear(); m_tick_tok_t = 0; m_tick_tokens = 0; m_tick_in = 0;   // build 44(b)
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.tick_run = m_tick_run; m_stat.tick_tx = 0; m_stat.tick_capped = 0; m_stat.tick_in = 0; m_stat.tick_order_err = 0;
          m_stat.tick_cap = m_tick_run ? m_prof_run.send_cap : 0; }
        m_got_end6 = m_end6_ok = m_live6_asked = false;
        m_tail.store(m_head.load(std::memory_order_acquire), std::memory_order_release);
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.arm_id = m_arm; m_stat.runs++; m_stat.mismatch = false; m_stat.last_end.clear();
          m_stat.last_end6.clear(); m_stat.end6_exact = false; m_stat.board_end.clear(); m_stat.end_reason.clear(); m_stat.counted = -1;
          m_stat.board_ended = false; m_stat.end_rx_s = 0; m_stat.estop_tx_s = 0;
          m_stat.cuelive_op.clear(); m_stat.cuelive_op_msg.clear(); }   // APP36: the board starts every run at its arm values
        m_t_livem = now; m_t_run_cl = now; m_cl_asked_run = false; m_t_cl_slew = now; m_t_lt_start = -1; m_lt_settle_id = 0; { std::lock_guard<std::mutex> g(m_stat_lock); m_cl_board_slew = false; }
        if (m_caps.cuelive) log("EV live run start: every live value is the arm's (board rule); metrics_hz=%d", m_cfg.metrics_hz);
        setState(STREAMING, m_cfg.live6 ? "LIVE6_ACCEPTED" : "LIVE_ACCEPTED");
        break;
    case STREAMING:
    case HOLDING: {
        char b[64];
        auto ordered_stop = [&](const char* why) {
            if (m_cfg.six) snprintf(b, sizeof(b), "COM:PARK %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm);
            else snprintf(b, sizeof(b), "COM:STREAM STOP %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm);
            send(b, now); setState(STOPPING, why);   // g31b (R8-1): m_got_end is cleared only at the run start, never here
        };
        if (m_cfg.six && m_t_board_state > m_t_run0 + 0.05) {
            // The board ended the run itself (a cue clamp or IK limit parks it, a fault, a held stop).
            if (m_board_state == 6) { setState(FAULT, "BOARD_FAULT"); break; }
            if (m_board_state == 9) { setState(FAULT, "BOARD_HELD"); break; }
            if (m_board_state == 8) { setState(STOPPING, "BOARD_PARKING"); break; }
            if (m_board_state == 0) { setState(STOPPING, "BOARD_PARKED"); break; }
        }
        if (!m_cfg.six) {
            // The board ended the run itself (HOST_SILENT, TIME_BUDGET, CUE_CLIP, LIVE_DIVERGENCE, a fault). g31b (REVIEW8
            // R8-1): motor-0 LIVE as live6 (it was live6 only: the motor-0 path kept sending COM:RAW into the ended run,
            // then its ordered stop cleared the end it had received and faulted END_NOT_SEEN 8 s later).
            if (m_got_end) { setState(STOPPING, "BOARD_ENDED"); break; }
            if (m_t_board_state > m_t_run0 + 0.05 && (m_board_state == 6 || m_board_state == 9)) { setState(FAULT, "BOARD_FAULT"); break; }
        }
        if (!gate_ok) { ordered_stop("GATE_CLOSED"); break; }
        // Build 45: a run_cap=0 board has no run time limit, and neither has the app against it. Older boards: as before.
        if (!m_no_run_cap.load() && now - m_t_run0 > double(m_cfg.six ? m_cfg.six_bounds.max_s : m_cfg.live.max_s) - 0.5) { ordered_stop("RUN_TIME"); break; }
        if (m_consec_raw_reject >= 20) { ordered_stop("BOARD_REJECTS_FRAMES"); break; }
        // The newest new sample only (review M5); the rest are counted.
        const uint64_t head = m_head.load(std::memory_order_acquire), tail = m_tail.load(std::memory_order_relaxed);
        if (m_tick_run) tickStep(now);   // build 44: a fixed-tick run (COM:RAWT at the plugin's rate, at most the cap)
        else if (head != tail) {
            const R14Sample s = m_ring[(head - 1) % RING];
            m_tail.store(head, std::memory_order_release);
            {
                std::lock_guard<std::mutex> g(m_stat_lock);
                m_stat.decimated += head - tail - 1;
                m_stat.last_sample_age_ms = (now - s.t_host_s) * 1000.0;
            }
            if (m_prof_on && s.game != m_prof_run.game) {
                // Build 43: a sample of another game (a plugin switch in flight, or no game): never sent under this run's profile.
                m_last_seq = s.seq;
                std::lock_guard<std::mutex> g(m_stat_lock); m_stat.profile_dropped++;
            } else
            if (s.seq > m_last_seq || m_last_seq == 0) {
                m_last_seq = s.seq;
                const uint32_t n = m_index.next(s.has_src && !s.resync ? true : s.has_src, s.src_us);
                if (n) {
                    int32_t v[6]; int bad = 0;
                    if (m_shape_on) {   // tuning wizard: the app-side per-axis shaping of this run
                        float shaped[6]; m_shaper.feed(n, s.pct, shaped);
                        r14wire::normalize(shaped, m_cfg.sign, m_cfg.gain, v, &bad);
                    } else r14wire::normalize(s.pct, m_cfg.sign, m_cfg.gain, v, &bad);
                    {   // stage 1: r14wire::raw_line's exact format, into a reused buffer (no allocation per sample; test_r14_link checks equality)
                        char rb[160];
                        snprintf(rb, sizeof(rb), "COM:RAW %lu %lu 10 %lu %ld %ld %ld %ld %ld %ld", (unsigned long)m_cfg.token, (unsigned long)m_arm,
                                 (unsigned long)n, (long)v[0], (long)v[1], (long)v[2], (long)v[3], (long)v[4], (long)v[5]);
                        m_raw_line.assign(rb);
                        if (m_prof_on) { char tg[16]; snprintf(tg, sizeof(tg), " %u", unsigned(m_prof_run.game)); m_raw_line += tg; }   // build 43: the frame's game tag
                    }
                    if (send(m_raw_line, now)) m_t_last_keep = now;
                    m_t_last_sample = now;
                    if (m_state == HOLDING) setState(STREAMING, m_no_lease ? "DATA_AGAIN_BOARD_RAMPS_IN" : "DATA_AGAIN");
                    std::lock_guard<std::mutex> g(m_stat_lock);
                    m_stat.last_n = n; m_stat.bad_values += uint64_t(bad);
                }
                std::lock_guard<std::mutex> g(m_stat_lock);
                m_stat.dup = m_index.dup; m_stat.rebases = m_index.rebases;
            }
        }
        const double silent = (now - m_t_last_sample) * 1000.0;
        // APP41 ("Stays until more data, but ramps in on more so no sudden
        // jerk"): against a no-lease board stale game data never ends the run and nothing is sent for it: the board holds the last
        // pose and ramps in again when COM:RAW comes back. Against older boards: KEEP every 100 ms and the ordered stop as before.
        if (!m_no_lease && silent > m_cfg.stop_after_ms) { ordered_stop("PLUGIN_SILENT"); break; }
        if (silent > m_cfg.hold_after_ms && m_state == STREAMING) {
            setState(HOLDING, m_no_lease ? "PLUGIN_STALE_BOARD_HOLDS" : "PLUGIN_STALE");
            std::lock_guard<std::mutex> g(m_stat_lock); m_stat.holds++;
        }
        if (!m_no_lease && now - m_t_last_keep > 0.1) keep();
        // Build 47: COM:ESTOP RESUME of the paused run (asked through the API).
        if (m_es_resume_req.exchange(false)) { char rb[64]; snprintf(rb, sizeof(rb), "COM:ESTOP RESUME %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm); send(rb, now); }
        if (now - m_t_last_query > 0.25) {   // <= 4 Hz; live6: COM:STATUS and COM:LIVE? in turn (2 Hz each)
            // Build 44: a fixed-tick run asks COM:TICK? in place of every fourth poll (once a second).
            if (m_tick_run && (m_poll_k & 3) == 3) { ++m_poll_k; send("COM:TICK?", now); }
            // Build 46: the silence phase of the run (HOLD / WALKING_HOME / WAITING_HOME) in place of every fourth poll (once a second).
            else if (m_sil_caps.load() && (m_poll_k & 3) == 1) { ++m_poll_k; send("COM:SILENCE?", now); }
            // Build 47: the pause state of the run (every fourth poll, and every poll while paused).
            else if (m_esf_ask.exchange(false)) send("COM:ESTOP FAST?", now);   // build 47c: once after a resume of a fast-capable board
            else if (m_es_caps.load() && ((m_poll_k & 3) == 2 || m_es_paused.load())) { ++m_poll_k; send("COM:ESTOP?", now); }
            else send(m_cfg.six ? "COM:STATUS" : m_cfg.live6 && (m_poll_k++ & 1) ? "COM:STATUS" : "COM:LIVE?", now);
            m_t_last_query = now;
        }
        if (m_caps.cuelive && m_cfg.live6) {
            // APP36, build 36: the metrics window at metrics_hz; the live values once 0.5 s into the run, then once a second while
            // the newest window says a value is still gliding (and after every request: liveStep reads them back).
            if (m_cfg.metrics_hz > 0 && now - m_t_livem >= 1.0 / double(m_cfg.metrics_hz)) { send("COM:LIVEM?", now); m_t_livem = now; }
            // The live values: 0.5 s into the run, then every 0.25 s while the board's own COM:CUELIVE? line says a value is still
            // gliding (and after every request: liveStep reads them before and after). Once a read says the glide has ended, the
            // settled values of the newest taken request are logged.
            bool bslew = false; { std::lock_guard<std::mutex> g(m_stat_lock); bslew = m_cl_board_slew; }
            if (!m_lt_busy && ((!m_cl_asked_run && now - m_t_run_cl > 0.5) || (bslew && now - m_t_cl_slew > 0.25) || m_cl_read_req)) {
                m_cl_asked_run = true; m_t_cl_slew = now; m_cl_read_req = false; send("COM:CUELIVE?", now);
            }
            if (m_lt_settle_id > 0 && !m_lt_busy && !bslew) {
                R14LinkStatus st; { std::lock_guard<std::mutex> g(m_stat_lock); st = m_stat; }
                const r14wire::CueLiveReply c = r14wire::parse_cuelive(st.cuelive_board);
                // Settled only on a line where the board has taken its newest slot (applied = seq) and nothing glides.
                if (!c.ok || c.applied_seq != c.seq) { if (now - m_t_cl_slew > 0.25) { m_t_cl_slew = now; send("COM:CUELIVE?", now); } }
                else {
                char b[64]; snprintf(b, sizeof(b), "%.6f", now);
                tuneLogWrite(std::string("{\"t\":") + b + ",\"id\":" + std::to_string(m_lt_settle_id) + ",\"event\":\"settled\",\"cuelive\":" + jstr(st.cuelive_board) +
                             ",\"ax\":" + jstr(st.cuelive_ax_board) + ",\"metrics\":" + jstr(st.livem_board) + ",\"run_s\":" + std::to_string(st.run_s) + "}");
                log("EV live id=%lld settled %s", m_lt_settle_id, st.cuelive_board.c_str());
                m_lt_settle_id = 0;
                }
            }
            liveStep(now, true);
        }
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.run_s = now - m_t_run0; }
        break;
    }
    case STOPPING:
        // Build 47: a stop asked while the board is paused waits for the reset (no time limit on a pause): the app's own stop wait
        // starts again from now while the board says it is paused; COM:ESTOP? is asked once a second meanwhile.
        if (m_es_caps.load() && m_es_paused.load()) {
            m_t_state = now;
            if (now - m_t_es_ask > 1.0) { m_t_es_ask = now; send("COM:ESTOP?", now); }
        }
        if (m_es_resume_req.exchange(false)) { char rb[64]; snprintf(rb, sizeof(rb), "COM:ESTOP RESUME %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm); send(rb, now); }
        if (m_cfg.live6) { liveStep(now, false); passLive6Stopping(now); break; }
        // Build 46: the board's park budget may depend on the profile's out_ms / in_ms: asked again once in the stop.
        if (m_sil_caps.load() && !m_sil_stop_asked) { m_sil_stop_asked = true; send("COM:SILENCE?", now); }
        if (now - m_t_last_query > 0.25) { send("COM:STATUS", now); m_t_last_query = now; }
        if (m_cfg.six) {
            // COM:PARK: every arm eases home, the board disarms at rest with the reference kept. The lease
            // stays renewed (KEEP every 100 ms) so the park is the host's, not HOST_LOST.
            // APP41: no lease in PARKING on a homing=41 board: no KEEP.
            if (!m_no_lease && now - m_t_last_keep > 0.1) { char kb[64]; snprintf(kb, sizeof(kb), "COM:KEEP %lu %lu", (unsigned long)m_cfg.token, (unsigned long)m_arm); send(kb, now); m_t_last_keep = now; }
            if (m_t_board_state > m_t_state && now - m_t_state > 0.1) {
                if (m_board_state == 6) { setState(FAULT, "BOARD_FAULT"); break; }
                if (m_board_state == 9) { setState(FAULT, "BOARD_HELD"); break; }
                if (m_board_state == 0) {
                    const bool kept = m_board_reason == "PARKED_REFERENCE_KEPT" || m_board_reason == "HOST_LOST_PARKED_REFERENCE_KEPT";
                    if (!kept || m_board_exact != 1) {
                        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.mismatch = true; m_stat.last_end = "SIX:" + m_board_reason + " after=" + m_stop_why; }
                        setState(FAULT, "PARK_NOT_EXACT"); break;
                    }
                    if (!m_axes_asked) { send("COM:AXES?", now); m_axes_asked = true; m_t_last_query = now; break; }
                    if (now - m_t_last_query > 0.1) {
                        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.last_end = "SIX:" + m_board_reason + " after=" + m_stop_why; }
                        setState(ENDED, "PARKED");
                    }
                }
            }
            if (now - m_t_state > stopWaitParkS()) setState(FAULT, "PARK_NOT_SEEN");   // build 46: above the board's park budget (was 20 s)
            break;
        }
        if (m_got_end) {
            // g31b: the end in hand (asked for, or the board's own). Exact counts first; then a COM:STATUS newer than
            // the end (not the one from before the arm) says where the board is: state 0 (walked home, disarmed):
            // ENDED, named by who ended the run; a fault or a hold: FAULT at once (not after the deadline).
            bool mismatch; std::string end_name;
            { std::lock_guard<std::mutex> g(m_stat_lock); mismatch = m_stat.mismatch; end_name = m_stat.board_end; }
            if (mismatch) { setState(FAULT, "BOOKED_PIN_DISAGREE"); break; }
            if (m_end_phase == 6 || m_end_phase == 9) {
                { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = end_name; }
                setState(FAULT, "BOARD_END_FAULT"); break;
            }
            if (m_t_board_state > m_t_end) {
                if (m_board_state == 6 || m_board_state == 9) {
                    { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = m_board_reason; }
                    setState(FAULT, "BOARD_FAULT_AFTER_END"); break;
                }
                if (m_board_state == 0 && now - m_t_state > 0.1) {
                    // Who ended it: the board names a host stop CONSOLE_STOP; any other end is the board's own (also when
                    // it crossed the host's stop, or came after the link's ordered stop on refused frames).
                    const bool board = !end_name.empty() && end_name != "CONSOLE_STOP";
                    const std::string why = board ? "BOARD_ENDED_" + (end_name.empty() ? std::string("UNNAMED") : end_name) : std::string("STREAM_ENDED");
                    { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = end_name; m_stat.board_ended = board; }
                    setState(ENDED, why.c_str()); break;
                }
            }
        }
        // No end: END_NOT_SEEN after 8 s. The end in hand but the board not home: HOME_NOT_SEEN after 30 s (the board's
        // own walk deadline at 60 degrees is 27 s, R14CommissionModel.h).
        if (!m_got_end && now - m_t_state > 8.0) setState(FAULT, "END_NOT_SEEN");
        else if (m_got_end && now - m_t_state > stopWaitHomeS(30.0)) setState(FAULT, "HOME_NOT_SEEN");   // build 46: above the board's walk-home budget
        break;
    case FAULT:
        if (m_prof_on) {   // build 43: a fault ends the board's binding
            m_prof_on = false;
            std::lock_guard<std::mutex> g(m_stat_lock); if (m_stat.profile_state == "VERIFIED" || m_stat.profile_state == "BINDING") m_stat.profile_state = "SPENT";
        }
        if (now - m_t_last_query > 0.5) { send("COM:STATUS", now); m_t_last_query = now; }
        if (!m_hm_busy) fieldStep(now);   // APP39b: the sensor (field) supply may be switched in FAULT too
        liveStep(now, false);   // APP36
        if (m_hall_req.load() && now - m_t_hall >= 0.25) { m_hall_req.store(false); m_t_hall = now; sendHome("R14:STATUS", now); }   // APP37
        break;
    case HOMING:   // APP37: a seek in hand (homeStep), with its own polls
        homeStep(now);
        if (m_state == HOMING && m_hall_req.load() && now - m_t_hall >= 0.25) { m_hall_req.store(false); m_t_hall = now; sendHome("R14:STATUS", now); }
        break;
    default:
        break;
    }
    (void)kKeep;
}

// Six-axis LIVE, after COM:STREAM STOP (or the board's own end): STREAM:END and STREAM:END6 (booked ==
// pin on every counted lane), then engine 0 walks every axis home and the board disarms with the
// reference kept (state 0, STREAM_DONE_DISARMED_REFERENCE_KEPT; dry: STREAM_DRY_DONE). Then the
// run's figures once (COM:LIVE6?, COM:AXES?). Status polls stay at 4 Hz. Anything else: FAULT.
void R14Link::passLive6Stopping(double now) {
    if (!m_live6_asked && now - m_t_last_query > 0.25) { send("COM:STATUS", now); m_t_last_query = now; }
    // Review: a board fault before the books (a fault in S_END or on the way home prints no END6 in
    // time, or none): FAULT now on a status newer than the stop, not after the 15 s deadline.
    if (!m_got_end6 && m_t_board_state > m_t_state && (m_board_state == 6 || m_board_state == 9)) {
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = m_board_reason; m_stat.mismatch = true; }
        setState(FAULT, "BOARD_FAULT_WHILE_STOPPING"); return;
    }
    if (m_got_end6 && !m_end6_ok) {
        { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.mismatch = true; m_stat.end_reason = "END6_NOT_EXACT"; }
        setState(FAULT, "BOOKED_PIN_DISAGREE"); return;
    }
    bool mismatch;
    { std::lock_guard<std::mutex> g(m_stat_lock); mismatch = m_stat.mismatch; }
    if (m_got_end && mismatch) { setState(FAULT, "BOOKED_PIN_DISAGREE"); return; }
    if (m_got_end && m_got_end6 && m_t_board_state > m_t_end6) {
        const std::string done = m_cfg.dry ? "STREAM_DRY_DONE" : "STREAM_DONE_DISARMED_REFERENCE_KEPT";
        if (m_board_state == 6 || m_board_state == 9) {
            { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = m_board_reason; }
            setState(FAULT, "BOARD_FAULT_AFTER_END"); return;
        }
        if (m_board_state == 0) {
            if (m_board_reason != done) {
                { std::lock_guard<std::mutex> g(m_stat_lock); m_stat.end_reason = m_board_reason; m_stat.mismatch = true; }
                setState(FAULT, "END_REASON"); return;
            }
            if (!m_live6_asked) {
                // g32b (REVIEW32b R3): COM:STREAM? too: its win= is the window the board used for this run (not what was sent).
                send("COM:LIVE6?", now); send("COM:AXES?", now); send("COM:STREAM?", now);
                if (m_caps.gov) send("COM:GOV?", now);   // build 34: what the governor did in this run (cuts, s_min, iv_*)
                m_live6_asked = true; m_t_live6_ask = now; m_t_last_query = now; return;
            }
            if (m_t_live6 > m_t_live6_ask || now - m_t_live6_ask > 1.0) {
                if (m_cfg.padsel_alternate) m_padsel_next = m_padsel_next == 1 ? 3 : 1;
                {
                    std::lock_guard<std::mutex> g(m_stat_lock);
                    m_stat.end_reason = m_board_reason; m_stat.padsel_next = m_padsel_next;
                    m_stat.last_end = "LIVE6:" + m_board_reason + " end=" + m_stat.board_end + " after=" + m_stop_why;
                }
                setState(ENDED, "STREAM_ENDED");
            }
            return;
        }
    }
    // The walk home from a 41,000 window at 20 pulses/ms per axis is about 2 s; the board's own
    // deadline is max|linked| * 100 us + 2 s (about 6.1 s). 15 s here.
    if (now - m_t_state > stopWaitHomeS(15.0)) setState(FAULT, m_got_end6 ? "HOME_NOT_SEEN" : "END_NOT_SEEN");   // build 46: above the board's walk-home budget (was 15 s)
}
