#pragma once
/*
 * Test Sequences link driver (tseq::Driver): one link thread that owns the transport
 * (a SerialPort of its own, or r14sim::SimTransport for port "sim") and the Sequencer.
 *
 *   caller threads (UI, control server, glue)          link thread (about 1 ms loop)
 *   -----------------------------------------          ------------------------------------
 *   connect / disconnect                               drain reply payloads, split into lines
 *   post(Request) / call(Request)   -> queue ->        Sequencer::onLine, requests, Sequencer::tick
 *   emergencyStop(): COM:STOP written at once          commands written from this thread
 *   snapshot / copySamples / linkStats  <- copies <-   publishes copies, never waits for a reader
 *
 * Only the link thread touches the Sequencer and reads the transport. Callers never
 * block it: it publishes with try_lock (a forced publish happens only when a request
 * was answered, so the caller of call() sees its own effect in the next snapshot()).
 *
 * The driver opens its OWN link; it never uses Entity::serial. After the open it does
 * what the app does (COBS mode, four 0x00) and then sends nothing until asked.
 * Real ports are refused in documentation mode; "sim" is always allowed.
 *
 * Lines the Sequencer did not consume go to a log ring here, not to handleHilLine.
 *
 * What the Sequencer learned belongs to one link: a link on another port (or sim after
 * real, real after sim) starts from Sequencer::resetForNewLink. Each result row carries
 * the port, board and sim flag of the link it was measured on.
 *
 * A pending recovery (stop counts per motor, home not yet confirmed) of a real port is
 * written to the state file (setStateFile) on every change and read back at the next
 * connect to that port, so it survives a disconnect and an app restart. The simulated
 * board is never stored.
 *
 * A stop (emergencyStop, Request::Kind::Stop) cancels every queued request that could
 * start motion, and such requests are refused for kStopHoldOffS afterwards.
 *
 * No ImGui, no app.h in here.
 */

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "test_sequence.h"

class ITransport;
namespace r14sim { class SimTransport; }

namespace tseq {

// True once the link driver is implemented.
bool driverAvailable();

// Firmware host heartbeat (R14CommissionModel): no command for this long stops the board.
constexpr double kHeartbeatLimitMs = 250.0;

// After a stop, requests that could start motion are refused for this long: a Start posted
// around the same moment as the Stop must not begin after it. Shorter than the 0.3 s the
// sequencer takes to settle a stop, so a deliberate next step is never held up by it.
constexpr double kStopHoldOffS = 0.25;

enum class LinkState { Closed, Open, Lost };
const char* linkStateName(LinkState s);

struct ConnectOptions {
    std::string port;                    // "COM10", ... or "sim"
    int         baud = 921600;
    std::string expected_fingerprint;    // board identity the preflight must find; empty: any board
    // Optional: true when someone else (an entity's HIL link) holds this port. The driver
    // has no view of the entities, so the caller supplies the check; a busy port is refused.
    std::function<bool(const std::string& port)> port_in_use;
};

// Gap statistics in milliseconds. Histogram bucket i counts gaps <= kGapEdgesMs[i]
// (and above the previous edge); the last bucket is everything above the last edge.
constexpr int kGapBuckets = 12;
extern const double kGapEdgesMs[kGapBuckets - 1];   // 2 5 10 15 20 30 50 100 150 200 250
struct GapStats {
    uint64_t n = 0;
    double   mean_ms = 0.0, p99_ms = 0.0, max_ms = 0.0;
    uint64_t late = 0;                   // gaps above LinkStats::late_ms
    uint32_t hist[kGapBuckets] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
};

struct LinkStats {
    LinkState   state = LinkState::Closed;
    std::string port;
    bool        sim = false;
    std::string expected_fingerprint;
    double      connected_s = 0.0;       // time since connect
    bool        time_critical = false;   // link thread got THREAD_PRIORITY_TIME_CRITICAL
    bool        mmcss = false;           // link thread joined MMCSS "Pro Audio"
    bool        hires_timer = false;     // loop paced by a high-resolution waitable timer
    bool        direct_write = false;    // commands go out through ITransport::sendCommandNow
    uint64_t    loops = 0;
    uint64_t    payloads_rx = 0, lines_rx = 0, lines_consumed = 0, lines_logged = 0;
    uint64_t    commands_tx = 0, send_failures = 0;
    uint64_t    direct_stops = 0;        // emergencyStop() calls that wrote COM:STOP
    uint64_t    stalls_injected = 0;
    uint64_t    cancelled_by_stop = 0;   // queued motion requests a stop removed
    std::string reserved_port;           // real port kept for Test Sequences (see Driver::reservesPort)
    // Period of the link loop since connect (or resetStats).
    GapStats    loop;
    // Gap between two commands while the drives can move (armed), for the current or
    // last run: reset when a sequence, direction check or recovery is accepted. This
    // is the figure to hold against the firmware heartbeat. `late` counts only gaps
    // inside the pose stream (ramp in, hold, ramp out).
    GapStats    send;
    double      late_ms = 15.0;          // COM:POSE interval of the run
    double      recent_loop_max_ms = 0.0;   // worst in the last 2 s
    double      recent_send_max_ms = 0.0;   // worst armed gap in the last 2 s (0: none)
    double      heartbeat_limit_ms = kHeartbeatLimitMs;
    double      status_age_s = 1e9;      // age of the last COM:STATUS reply, now
    double      publish_age_s = 0.0;     // age of the copies the link thread last published
    int         rx_bytes = 0, tx_bytes = 0, cobs_ok = 0, cobs_fail = 0;
};

struct Request {
    enum class Kind {
        None,
        Preflight,           // cfg
        Sequence,            // cfg
        DirectionCheck,      // dir
        DirectionAnswer,     // motor, answer
        Recover,             // mask, plan (empty: the recorded plan), operator_present
        DeclareHome,         // mask, confirm
        Stop,                // why; same as emergencyStop()
        Monitor,             // on
        DismissHomeConfirm,
        ClearResults,
        Stall,               // stall_ms: the link thread sleeps (fault injection, debug only)
    };
    Kind kind = Kind::None;
    SequenceConfig cfg;
    DirConfig      dir;
    int            motor = 0;
    DirAnswer      answer = DirAnswer::Unknown;
    int            mask = 1;
    std::vector<RecoverMove> plan;
    bool           operator_present = false;
    bool           confirm = false;
    bool           on = false;
    double         stall_ms = 0.0;
    bool           allow_real_port = false;   // Stall only: refused on a real port unless set
    std::string    why;
};
const char* requestKindName(Request::Kind k);

struct RequestResult {
    uint64_t    id = 0;
    bool        done = false;   // the link thread has answered
    bool        ok = false;
    std::string why;            // refusal text when !ok
};

struct LogLine {
    uint64_t    seq = 0;        // 1-based, never reused
    double      t = 0.0;        // driver clock, seconds (0 for sequencer events: the text carries it)
    std::string text;
};

class Driver {
public:
    using Clock = std::function<double()>;   // seconds, monotonic
    // Default clock: std::chrono::steady_clock starting at 100 s (as r14sim::SimTransport).
    explicit Driver(Clock clock = {});
    ~Driver();
    Driver(const Driver&) = delete;
    Driver& operator=(const Driver&) = delete;

    // File that holds the pending recovery of real ports. Set once, before the first
    // connect; empty (default): nothing is stored. Reading it reserves the port of a
    // stored pending recovery (reservesPort).
    void setStateFile(const std::string& path);
    std::string stateFile() const;

    // Opens the link and starts the link thread. False with `why` when refused; nothing
    // is open then. Refuses while a link is open (disconnect first).
    bool connect(const ConnectOptions& opt, std::string* why = nullptr);
    bool connect(const std::string& port, const std::string& expected_fingerprint = std::string(),
                 std::string* why = nullptr);
    // A transport built by the caller (tests). `port` is the name shown.
    bool connectTransport(std::shared_ptr<ITransport> transport, const std::string& port,
                          const std::string& expected_fingerprint = std::string(), std::string* why = nullptr);
    // Stops a running operation (COM:STOP), waits for the firmware to report stopped
    // (at most 1.5 s), ends the thread and closes the link.
    void disconnect();

    bool        connected() const { return state_.load() != LinkState::Closed; }
    LinkState   state() const { return state_.load(); }
    std::string port() const;
    bool        isSim() const { return sim_flag_.load(); }
    // True when the driver's link is on this port (case-insensitive). For the app's
    // auto-connect guard: an entity must not open a port the driver holds.
    bool        holdsPort(const std::string& port) const;
    // The app's HIL auto-connect must leave a port alone when this is true: the driver's
    // link is on it, or the port is reserved. A real port becomes reserved when a connect
    // to it is asked for (also a refused one: the caller then frees the port and tries
    // again), and stays reserved after the link is closed while a recovery or a home
    // confirmation is pending on it. disconnect() with nothing pending, and
    // releaseReservation(), end the reservation. "sim" is never reserved.
    bool        reservesPort(const std::string& port) const;
    // The real port held or reserved; empty when none.
    std::string reservedPort() const;
    void        releaseReservation();
    // The simulated board transport of a "sim" link (fault hooks, IK hook); null otherwise.
    std::shared_ptr<r14sim::SimTransport> simTransport() const;

    // Queue a request for the link thread. Returns its id (never 0). When no link is
    // open the request is answered at once as refused. Kind::Stop acts immediately.
    uint64_t post(const Request& rq);
    RequestResult result(uint64_t id) const;
    // post() and wait for the answer. False with `why` when refused or not answered in time.
    bool call(const Request& rq, std::string* why = nullptr, double timeout_s = 2.0);

    // Hard stop from any thread: COM:STOP is written to the link inside this call, then
    // the Sequencer is told (it repeats COM:STOP until the firmware reports stopped).
    // Returns true when the COM:STOP was handed to an open link.
    bool emergencyStop(const char* why = "OPERATOR_STOP");

    // Copies published by the link thread. status_age and phase_elapsed are advanced by
    // the age of the copy, so a stalled link thread shows as a growing status age.
    Snapshot snapshot(bool with_results = true) const;
    // Samples [from, size) of the current generation; returns that generation.
    uint64_t copySamples(size_t from, std::vector<Sample>& out) const;
    LinkStats linkStats() const;
    void resetStats();
    // Sequencer events / unconsumed board lines with seq >= from; returns the next seq.
    uint64_t copyEvents(uint64_t from, std::vector<LogLine>& out) const;
    uint64_t copyLog(uint64_t from, std::vector<LogLine>& out) const;

    double now() const { return clock_(); }
    // Turns of any link thread of this process that took longer than 50 ms without a
    // stall being asked for (the PC held the thread up). For tests on the real clock: a
    // run that such a stall hit says nothing about the code under test.
    static uint64_t hostStalls();

private:
    struct Impl;
    void linkThread();
    bool startLink(std::shared_ptr<ITransport> transport, std::shared_ptr<r14sim::SimTransport> sim,
                   const std::string& port, const std::string& fingerprint, std::string* why);

    Clock clock_;
    std::unique_ptr<Impl> d_;
    std::atomic<LinkState> state_{LinkState::Closed};
    std::atomic<bool> sim_flag_{false};
};

}  // namespace tseq
