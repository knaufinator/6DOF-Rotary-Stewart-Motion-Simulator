// Test Sequences link driver: see test_sequence_driver.h.

#include "test_sequence_driver.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <mutex>
#include <thread>
#include <utility>

#include "automation.h"       // IsDocumentationMode
#include "r14_sim_board.h"
#include "serial_port.h"
#include "transport.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <avrt.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

namespace tseq {

bool driverAvailable() { return true; }

const double kGapEdgesMs[kGapBuckets - 1] = {2, 5, 10, 15, 20, 30, 50, 100, 150, 200, 250};

const char* linkStateName(LinkState s) {
    switch (s) {
        case LinkState::Closed: return "closed";
        case LinkState::Open:   return "open";
        case LinkState::Lost:   return "lost";
    }
    return "?";
}

const char* requestKindName(Request::Kind k) {
    switch (k) {
        case Request::Kind::None:               return "none";
        case Request::Kind::Preflight:          return "preflight";
        case Request::Kind::Sequence:           return "sequence";
        case Request::Kind::DirectionCheck:     return "direction check";
        case Request::Kind::DirectionAnswer:    return "direction answer";
        case Request::Kind::Recover:            return "recover";
        case Request::Kind::DeclareHome:        return "declare home";
        case Request::Kind::Stop:               return "stop";
        case Request::Kind::Monitor:            return "monitor";
        case Request::Kind::DismissHomeConfirm: return "dismiss home confirm";
        case Request::Kind::ClearResults:       return "clear results";
        case Request::Kind::Stall:              return "stall";
    }
    return "?";
}

namespace {

// Commands leave through ITransport::sendCommandNow when the transport has it (a write
// from the calling thread, no writer thread in the path); sendCommand otherwise.
template <class T> auto sendNowImpl(T& t, const char* cmd, int) -> decltype(t.sendCommandNow(cmd)) { return t.sendCommandNow(cmd); }
template <class T> bool sendNowImpl(T& t, const char* cmd, long) { return t.sendCommand(cmd); }
template <class T> auto hasSendNow(T* t, int) -> decltype(t->sendCommandNow(""), true) { return true; }
template <class T> bool hasSendNow(T*, long) { return false; }
bool sendNow(ITransport& t, const char* cmd) { return sendNowImpl(t, cmd, 0); }

bool iequals(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        char x = a[i], y = b[i];
        if (x >= 'a' && x <= 'z') x = (char)(x - 'a' + 'A');
        if (y >= 'a' && y <= 'z') y = (char)(y - 'a' + 'A');
        if (x != y) return false;
    }
    return true;
}

std::string utcNow() {
    const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm tm = {};
#ifdef _WIN32
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
    return buf;
}

// A reply payload may hold several lines ended by CR, LF or CRLF; the Sequencer takes one.
template <class F> void forEachLine(const std::string& payload, F&& f) {
    size_t a = 0;
    const size_t n = payload.size();
    while (a < n) {
        size_t b = a;
        while (b < n && payload[b] != '\n' && payload[b] != '\r') ++b;
        if (b > a) f(payload.substr(a, b - a));
        a = b + 1;
    }
}

constexpr int    kFineBins  = 3000;    // 0.1 ms bins up to 300 ms, for the 99th percentile
constexpr double kFineBinMs = 0.1;

struct GapAcc {
    uint64_t n = 0, late = 0;
    double   sum = 0.0, max = 0.0;
    uint32_t hist[kGapBuckets] = {};
    std::vector<uint32_t> fine = std::vector<uint32_t>(kFineBins + 1, 0);

    void reset() {
        n = late = 0; sum = max = 0.0;
        std::fill(hist, hist + kGapBuckets, 0u);
        std::fill(fine.begin(), fine.end(), 0u);
    }
    void add(double ms, bool is_late) {
        if (ms < 0.0) ms = 0.0;
        ++n; sum += ms;
        if (ms > max) max = ms;
        if (is_late) ++late;
        int b = 0;
        while (b < kGapBuckets - 1 && ms > kGapEdgesMs[b]) ++b;
        ++hist[b];
        const double f = ms / kFineBinMs;
        ++fine[f >= kFineBins ? kFineBins : (int)f];
    }
    void fill(GapStats& out) const {
        out.n = n; out.late = late; out.max_ms = max;
        out.mean_ms = n ? sum / (double)n : 0.0;
        for (int i = 0; i < kGapBuckets; ++i) out.hist[i] = hist[i];
        out.p99_ms = 0.0;
        if (!n) return;
        // Smallest bin edge with at least 99 % of the gaps at or below it.
        const uint64_t need = (n * 99 + 99) / 100;
        uint64_t acc = 0;
        for (int i = 0; i <= kFineBins; ++i) {
            acc += fine[i];
            if (acc >= need) { out.p99_ms = i == kFineBins ? max : std::min(max, (i + 1) * kFineBinMs); break; }
        }
    }
};

// Worst gap of the last 2 s, in 100 ms slots.
struct Recent {
    static constexpr int kSlots = 20;
    double    worst[kSlots] = {};
    long long stamp[kSlots] = {};
    void reset() { for (int i = 0; i < kSlots; ++i) { worst[i] = 0.0; stamp[i] = 0; } }
    void add(double t, double ms) {
        const long long k = (long long)(t * 10.0);
        const int i = (int)(k % kSlots);
        if (stamp[i] != k) { stamp[i] = k; worst[i] = 0.0; }
        if (ms > worst[i]) worst[i] = ms;
    }
    double get(double t) const {
        const long long k = (long long)(t * 10.0);
        double m = 0.0;
        for (int i = 0; i < kSlots; ++i) if (stamp[i] > k - kSlots && stamp[i] <= k && worst[i] > m) m = worst[i];
        return m;
    }
};

bool isStreamPhase(Phase p) {
    return p == Phase::RampIn || p == Phase::Hold || p == Phase::RampOut || p == Phase::TrackMove;
}

bool startsMotion(Request::Kind k) {
    return k == Request::Kind::Sequence || k == Request::Kind::DirectionCheck || k == Request::Kind::Recover ||
           k == Request::Kind::DeclareHome;      // declaring home zeroes the counters a stop has just latched
}

std::string upper(std::string s) {
    for (char& ch : s) if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    return s;
}

// State file: one line per real port, "port=<NAME>\t<recoveryStateText>". Ports with nothing
// pending are not listed.
struct StoredState { std::string port; RecoveryState state; };

std::vector<StoredState> readStateFile(const std::string& path) {
    std::vector<StoredState> out;
    if (path.empty()) return out;
    std::ifstream f(path, std::ios::binary);
    if (!f) return out;
    std::string line;
    while (std::getline(f, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (line.compare(0, 5, "port=") != 0) continue;
        const size_t tab = line.find('\t');
        if (tab == std::string::npos || tab <= 5) continue;
        StoredState s;
        s.port = upper(line.substr(5, tab - 5));
        if (!parseRecoveryState(line.substr(tab + 1), s.state) || !s.state.any()) continue;
        out.push_back(std::move(s));
    }
    return out;
}

// Written beside the file and moved over it, so a crash leaves the old or the new content.
bool writeStateFile(const std::string& path, const std::vector<StoredState>& all) {
    if (path.empty()) return false;
    if (all.empty()) {
        std::remove(path.c_str());
        std::ifstream still(path, std::ios::binary);
        return !still;
    }
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        for (const StoredState& s : all) f << "port=" << s.port << '\t' << recoveryStateText(s.state) << '\n';
        f.flush();
        if (!f) return false;
    }
#ifdef _WIN32
    return MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
    return std::rename(tmp.c_str(), path.c_str()) == 0;
#endif
}

constexpr size_t kEventRing = 2000;
constexpr size_t kLogRing   = 1000;
constexpr size_t kResultRing = 64;
constexpr double kSlowLoopMs = 10.0;      // a loop turn above this is logged with its parts
constexpr int    kSlowLoopLogMax = 200;   // per connect
constexpr double kHostStallMs = 50.0;     // counted by Driver::hostStalls()
std::atomic<uint64_t> g_host_stalls{0};

}  // namespace

struct Driver::Impl {
    explicit Impl(Driver* owner) : self(owner), seq([this](const std::string& c) { sendFromLink(c); }) {}

    Driver* self;

    // connect / disconnect are serialized
    std::mutex ctl_mutex;

    // The link. Guarded by link_mutex for callers; the link thread holds its own copy.
    mutable std::mutex link_mutex;
    std::shared_ptr<ITransport> transport;
    std::shared_ptr<r14sim::SimTransport> sim;
    std::string port, fingerprint;
    std::string reserved;                 // real port reserved for this driver (upper case); empty: none
    std::string state_file;
    double connect_t = 0.0;
    std::thread thread;
    std::atomic<bool> quit{false};

    // Requests
    mutable std::mutex rq_mutex;
    std::condition_variable rq_cv;
    std::deque<std::pair<uint64_t, Request>> queue;
    std::deque<RequestResult> answers;
    uint64_t next_id = 1;

    // Stop from any thread
    std::atomic<bool> stop_flag{false};
    std::mutex stop_mutex;
    std::string stop_why;
    std::atomic<uint64_t> direct_stops{0};
    std::atomic<uint64_t> cancelled_by_stop{0};
    std::atomic<double> last_stop_t{-1e9};
    std::atomic<bool> reset_stats{false};

    // Published copies
    mutable std::mutex pub_mutex;
    Snapshot pub_snap;                    // results kept apart
    std::vector<StepResult> pub_results;
    double pub_t = 0.0;
    std::vector<Sample> pub_samples;
    uint64_t pub_generation = 0;
    std::deque<LogLine> pub_events, pub_log;
    uint64_t next_event_seq = 1, next_log_seq = 1;
    LinkStats pub_stats;

    // Link thread only
    Sequencer seq;
    ITransport* tr = nullptr;
    LinkState th_state = LinkState::Closed;
    GapAcc loop_acc, send_acc;
    Recent recent_loop, recent_send;
    double late_ms = 15.0;
    double last_send_t = 0.0;
    bool   last_send_armed = false, last_send_stream = false;
    uint64_t loops = 0, payloads_rx = 0, lines_rx = 0, lines_consumed = 0, lines_logged = 0;
    uint64_t commands_tx = 0, send_failures = 0, stalls_injected = 0;
    bool   time_critical = false, mmcss = false, hires_timer = false;
    size_t ev_seen = 0, stamped = 0;
    int    slow_logged = 0;
    std::vector<LogLine> log_pending;
    size_t res_size = 0;
    Op     res_op = Op::None;
    Phase  res_phase = Phase::Idle;
    double res_pub_t = -1e9, stats_t = -1e9;
    bool   res_dirty = true;
    LinkStats stats_cache;
    // The link the Sequencer's knowledge belongs to ("sim" or "real:<PORT>"); survives disconnect.
    std::string link_key;
    // Recovery state as last written to the state file for the current real port.
    bool          store_on = false;       // this link is stored (a real port and a state file)
    std::string   store_file, store_port;
    RecoveryState stored;

    // Link thread (or startLink / disconnect while no thread runs): keep the state file in step.
    void storeRecovery(double now) {
        if (!store_on) return;
        const RecoveryState cur = seq.recoveryState();
        if (cur == stored) return;
        std::vector<StoredState> all = readStateFile(store_file);
        for (size_t i = 0; i < all.size();) { if (all[i].port == store_port) all.erase(all.begin() + i); else ++i; }
        if (cur.any()) { StoredState s; s.port = store_port; s.state = cur; all.push_back(std::move(s)); }
        const bool ok = writeStateFile(store_file, all);
        stored = cur;      // also when the write failed: no retry every millisecond
        logLine(now, ok ? (cur.any() ? "recovery state stored for " + store_port : "recovery state cleared for " + store_port)
                        : "RECOVERY STATE NOT STORED: cannot write " + store_file);
    }

    void sendFromLink(const std::string& cmd) {
        const double t = self->clock_();
        const bool ok = tr && tr->isOpen() && sendNow(*tr, cmd.c_str());
        if (ok) ++commands_tx; else ++send_failures;
        const bool armed = seq.motionPossible();
        const bool stream = isStreamPhase(seq.phase());
        if (armed && last_send_armed) {
            const double ms = (t - last_send_t) * 1e3;
            send_acc.add(ms, stream && last_send_stream && ms > late_ms);
            recent_send.add(t, ms);
        }
        last_send_t = t; last_send_armed = armed; last_send_stream = stream;
    }

    void logLine(double t, const std::string& text) {
        if (log_pending.size() >= kLogRing) log_pending.erase(log_pending.begin(), log_pending.begin() + kLogRing / 2);
        LogLine l; l.t = t; l.text = text;
        log_pending.push_back(std::move(l));
        ++lines_logged;
    }

    void answer(uint64_t id, bool ok, const std::string& why) {
        {
            std::lock_guard<std::mutex> lock(rq_mutex);
            RequestResult r; r.id = id; r.done = true; r.ok = ok; r.why = why;
            answers.push_back(std::move(r));
            while (answers.size() > kResultRing) answers.pop_front();
        }
        rq_cv.notify_all();
    }

    // One request on the link thread. Returns the stall (ms) to perform after answering.
    double handle(const Request& in, double now, bool& ok, std::string& why) {
        ok = false; why.clear();
        const bool lost = th_state != LinkState::Open;
        auto needLink = [&]() { if (lost) why = "the link is lost: disconnect and connect again"; return !lost; };
        if (startsMotion(in.kind)) {
            // A stop was asked for moments ago (possibly after this request was taken from the queue).
            const double since = self->clock_() - last_stop_t.load();
            if (since < kStopHoldOffS) {
                char b[160];
                snprintf(b, sizeof(b), "cancelled by stop: a stop was sent %.2f s ago; start again when it is meant (after %.1f s)",
                         since < 0.0 ? 0.0 : since, kStopHoldOffS);
                why = b;
                res_dirty = true;
                return 0.0;
            }
        }
        switch (in.kind) {
            case Request::Kind::Preflight:
            case Request::Kind::Sequence: {
                if (!needLink()) break;
                SequenceConfig cfg = in.cfg;
                if (!fingerprint.empty()) {
                    if (cfg.expected_fingerprint.empty()) cfg.expected_fingerprint = fingerprint;
                    else if (!iequals(cfg.expected_fingerprint, fingerprint)) {
                        why = "the request names board " + cfg.expected_fingerprint + " but the link was opened for " + fingerprint;
                        break;
                    }
                }
                if (in.kind == Request::Kind::Preflight) ok = seq.startPreflight(cfg, now, &why);
                else {
                    ok = seq.startSequence(cfg, now, &why);
                    if (ok) { late_ms = cfg.tune.interval_ms; newRun(); }
                }
                break;
            }
            case Request::Kind::DirectionCheck:
                if (!needLink()) break;
                ok = seq.startDirectionCheck(in.dir, now, &why);
                if (ok) { late_ms = kTrackIntervalMs; newRun(); }
                break;
            case Request::Kind::Recover:
                if (!needLink()) break;
                ok = seq.startRecover(in.mask, in.plan, in.operator_present, now, &why);
                if (ok) { late_ms = kTrackIntervalMs; newRun(); }
                break;
            case Request::Kind::DeclareHome:
                if (!needLink()) break;
                ok = seq.startDeclareHome(in.mask, in.confirm, now, &why);
                break;
            case Request::Kind::DirectionAnswer:
                if (in.motor < 0 || in.motor > 5) { why = "motor must be 0..5"; break; }
                seq.answerDirection(in.motor, in.answer);
                ok = true;
                break;
            case Request::Kind::Monitor:
                seq.setMonitor(in.on);
                ok = true;
                break;
            case Request::Kind::DismissHomeConfirm:
                seq.dismissHomeConfirm();
                ok = true;
                break;
            case Request::Kind::ClearResults:
                seq.clearResults();
                stamped = seq.results().size();
                ok = true;
                break;
            case Request::Kind::Stall:
                if (!(in.stall_ms > 0.0) || in.stall_ms > 10000.0) { why = "stall_ms must be above 0 and at most 10000"; break; }
                if (!self->sim_flag_.load() && !in.allow_real_port) { why = "a stall can be injected on the simulated board only"; break; }
                ok = true;
                return in.stall_ms;
            case Request::Kind::Stop:       // handled in post(); kept for completeness
                seq.stop(now, in.why.empty() ? "OPERATOR_STOP" : in.why.c_str());
                ok = true;
                break;
            case Request::Kind::None:
                why = "empty request";
                break;
        }
        res_dirty = true;
        return 0.0;
    }

    void newRun() {
        send_acc.reset();
        recent_send.reset();
        last_send_armed = false; last_send_stream = false;
    }

    void fillStats(double now) {
        LinkStats& s = stats_cache;
        s.time_critical = time_critical; s.mmcss = mmcss; s.hires_timer = hires_timer;
        s.direct_write = hasSendNow((ITransport*)nullptr, 0);
        s.loops = loops; s.payloads_rx = payloads_rx; s.lines_rx = lines_rx;
        s.lines_consumed = lines_consumed; s.lines_logged = lines_logged;
        s.commands_tx = commands_tx; s.send_failures = send_failures; s.stalls_injected = stalls_injected;
        s.cancelled_by_stop = cancelled_by_stop.load();
        loop_acc.fill(s.loop);
        send_acc.fill(s.send);
        s.late_ms = late_ms;
        s.recent_loop_max_ms = recent_loop.get(now);
        s.recent_send_max_ms = recent_send.get(now);
        if (tr) { s.rx_bytes = tr->rxBytes(); s.tx_bytes = tr->txBytes(); s.cobs_ok = tr->cobsDecodeOk(); s.cobs_fail = tr->cobsDecodeFail(); }
        stats_t = now;
    }

    // Hand copies to the readers. Never waits for a reader unless `force`.
    bool publish(double now, bool force) {
        const std::vector<StepResult>& res = seq.results();
        if (res.size() != res_size || seq.op() != res_op || seq.phase() != res_phase || now - res_pub_t > 0.25) res_dirty = true;
        Snapshot s = seq.snapshot(now, false);
        std::vector<StepResult> res_copy;
        const bool with_results = res_dirty;
        if (with_results) res_copy = res;
        if (force || now - stats_t >= 0.1) fillStats(now);

        std::unique_lock<std::mutex> lock(pub_mutex, std::defer_lock);
        if (force) lock.lock();
        else if (!lock.try_lock()) return false;

        pub_snap = std::move(s);
        if (with_results) {
            pub_results.swap(res_copy);
            res_dirty = false; res_size = res.size(); res_op = seq.op(); res_phase = seq.phase(); res_pub_t = now;
        }
        pub_t = now;
        pub_stats = stats_cache;
        // Samples of the current generation.
        const std::vector<Sample>& sm = seq.samples();
        if (pub_generation != pub_snap.generation || sm.size() < pub_samples.size()) {
            pub_samples.clear();
            pub_generation = pub_snap.generation;
        }
        if (sm.size() > pub_samples.size()) pub_samples.insert(pub_samples.end(), sm.begin() + pub_samples.size(), sm.end());
        // Sequencer events (the core drops the oldest 2000 when it reaches 8000).
        const std::vector<std::string>& ev = seq.events();
        if (ev.size() < ev_seen) ev_seen = ev_seen >= 2000 && ev_seen - 2000 <= ev.size() ? ev_seen - 2000 : ev.size();
        for (; ev_seen < ev.size(); ++ev_seen) {
            LogLine l; l.seq = next_event_seq++; l.text = ev[ev_seen];
            pub_events.push_back(std::move(l));
        }
        while (pub_events.size() > kEventRing) pub_events.pop_front();
        for (LogLine& l : log_pending) { l.seq = next_log_seq++; pub_log.push_back(std::move(l)); }
        log_pending.clear();
        while (pub_log.size() > kLogRing) pub_log.pop_front();
        return true;
    }
};

Driver::Driver(Clock clock) : clock_(std::move(clock)) {
    if (!clock_) {
        const auto t0 = std::chrono::steady_clock::now();
        clock_ = [t0] { return 100.0 + std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    }
    d_.reset(new Impl(this));
}

Driver::~Driver() { disconnect(); }

std::string Driver::port() const {
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    return d_->port;
}

uint64_t Driver::hostStalls() { return g_host_stalls.load(); }

bool Driver::holdsPort(const std::string& port) const {
    if (state_.load() == LinkState::Closed || port.empty()) return false;
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    return iequals(d_->port, port);
}

bool Driver::reservesPort(const std::string& port) const {
    if (port.empty() || iequals(port, "sim")) return false;
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    if (state_.load() != LinkState::Closed && !d_->sim && iequals(d_->port, port)) return true;
    return !d_->reserved.empty() && iequals(d_->reserved, port);
}

std::string Driver::reservedPort() const {
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    if (state_.load() != LinkState::Closed && !d_->sim && !d_->port.empty()) return d_->port;
    return d_->reserved;
}

void Driver::releaseReservation() {
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    d_->reserved.clear();
}

void Driver::setStateFile(const std::string& path) {
    Impl& d = *d_;
    std::lock_guard<std::mutex> ctl(d.ctl_mutex);
    const std::vector<StoredState> all = readStateFile(path);
    std::lock_guard<std::mutex> lock(d.link_mutex);
    d.state_file = path;
    // A board that was stopped away from home (or whose home is not confirmed) is not to be
    // opened by the HIL auto-connect before Test Sequences has dealt with it.
    if (state_.load() == LinkState::Closed && d.reserved.empty() && !all.empty()) d.reserved = all.front().port;
}

std::string Driver::stateFile() const {
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    return d_->state_file;
}

std::shared_ptr<r14sim::SimTransport> Driver::simTransport() const {
    std::lock_guard<std::mutex> lock(d_->link_mutex);
    return d_->sim;
}

bool Driver::connect(const std::string& port, const std::string& expected_fingerprint, std::string* why) {
    ConnectOptions o;
    o.port = port; o.expected_fingerprint = expected_fingerprint;
    return connect(o, why);
}

bool Driver::connect(const ConnectOptions& opt, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    std::lock_guard<std::mutex> ctl(d_->ctl_mutex);
    if (state_.load() != LinkState::Closed) return no("a link is already open (" + port() + "): disconnect first");
    if (opt.port.empty()) return no("no port given");
    if (iequals(opt.port, "sim")) {
        auto sim = std::make_shared<r14sim::SimTransport>(clock_);
        return startLink(sim, sim, "sim", opt.expected_fingerprint, why);
    }
    if (IsDocumentationMode())
        return no("documentation mode: only the simulated board (port \"sim\") can be opened, not " + opt.port);
    // From here on the port is asked for by Test Sequences: the HIL auto-connect leaves it alone.
    {
        std::lock_guard<std::mutex> lock(d_->link_mutex);
        d_->reserved = upper(opt.port);
    }
    if (opt.port_in_use && opt.port_in_use(opt.port))
        return no(opt.port + " is held by an entity's HIL link: press Disconnect on that device, then connect here again. "
                  "Its Auto-connect will not take " + opt.port + " back while Test Sequences keeps it reserved.");
    auto sp = std::make_shared<SerialPort>();
    if (!sp->open(opt.port.c_str(), opt.baud))
        return no("cannot open " + opt.port + " (another program, or a device with Auto-connect that opened it first, may hold it)");
    return startLink(sp, nullptr, opt.port, opt.expected_fingerprint, why);
}

bool Driver::connectTransport(std::shared_ptr<ITransport> transport, const std::string& port,
                              const std::string& expected_fingerprint, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    std::lock_guard<std::mutex> ctl(d_->ctl_mutex);
    if (state_.load() != LinkState::Closed) return no("a link is already open (" + this->port() + "): disconnect first");
    if (!transport || !transport->isOpen()) return no("the transport is not open");
    return startLink(std::move(transport), nullptr, port.empty() ? "transport" : port, expected_fingerprint, why);
}

// ctl_mutex held, state Closed, no thread.
bool Driver::startLink(std::shared_ptr<ITransport> transport, std::shared_ptr<r14sim::SimTransport> sim,
                       const std::string& port, const std::string& fingerprint, std::string* why) {
    Impl& d = *d_;
    // As the app does after an open: COBS mode, four delimiters so the next command
    // frame starts cleanly, then nothing until asked.
    transport->setCobsMode(true);
    const uint8_t zeros[4] = {0, 0, 0, 0};
    if (!transport->write(zeros, 4)) {
        transport->close();
        if (why) *why = "cannot write to " + port;
        return false;
    }
    const double now = clock_();
    {
        std::lock_guard<std::mutex> lock(d.rq_mutex);
        d.queue.clear();
    }
    d.stop_flag.store(false);
    d.reset_stats.store(false);
    d.direct_stops.store(0);
    d.cancelled_by_stop.store(0);
    d.last_stop_t.store(-1e9);
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        d.transport = transport;
        d.sim = sim;
        d.port = port;
        d.fingerprint = fingerprint;
        d.connect_t = now;
    }
    // Link-thread state (no thread is running here).
    d.tr = transport.get();
    d.th_state = LinkState::Open;
    // Another port, or sim after real / real after sim: nothing the Sequencer learned on the
    // previous link (preflight, capabilities, identity, recovery plan) holds for this one.
    const std::string key = sim ? std::string("sim") : "real:" + upper(port);
    const bool new_key = key != d.link_key;
    if (new_key) {
        d.seq.resetForNewLink(now);
        d.link_key = key;
    }
    // A real port: what was pending on it when the app last had it comes back from the file.
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        d.store_file = d.state_file;
    }
    d.store_on = !sim && !d.store_file.empty();
    d.store_port = upper(port);
    d.stored = RecoveryState{};
    if (d.store_on) {
        for (const StoredState& s : readStateFile(d.store_file)) if (s.port == d.store_port) d.stored = s.state;
        if (new_key && d.stored.any()) {
            d.seq.restoreRecoveryState(d.stored);
            d.logLine(now, "recovery state of " + d.store_port + " restored from " + d.store_file);
        }
        d.storeRecovery(now);     // same port again: memory is the newer of the two
    }
    d.loop_acc.reset(); d.send_acc.reset(); d.recent_loop.reset(); d.recent_send.reset();
    d.slow_logged = 0;
    d.last_send_armed = false; d.last_send_stream = false;
    d.loops = d.payloads_rx = d.lines_rx = d.lines_consumed = d.lines_logged = 0;
    d.commands_tx = d.send_failures = d.stalls_injected = 0;
    d.time_critical = d.mmcss = d.hires_timer = false;
    d.res_dirty = true; d.stats_t = -1e9;
    d.stats_cache = LinkStats();
    d.quit.store(false);
    sim_flag_.store(sim != nullptr);
    state_.store(LinkState::Open);
    d.publish(now, true);
    d.thread = std::thread(&Driver::linkThread, this);
    return true;
}

void Driver::disconnect() {
    Impl& d = *d_;
    std::lock_guard<std::mutex> ctl(d.ctl_mutex);
    if (d.thread.joinable()) {
        d.quit.store(true);
        d.thread.join();
    }
    std::shared_ptr<ITransport> t;
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        t.swap(d.transport);
        d.sim.reset();
        d.port.clear();
        d.fingerprint.clear();
    }
    d.tr = nullptr;
    if (t) t->close();
    // The thread has ended: the Sequencer may be read here.
    if (d.store_on) d.storeRecovery(clock_());
    d.store_on = false;
    {
        // The port stays reserved while the board on it still needs recovery or a home confirmation.
        std::lock_guard<std::mutex> lock(d.link_mutex);
        // (In memory for the last link, or in the state file for a port not opened since the app started.)
        const bool real = d.link_key.compare(0, 5, "real:") == 0;
        bool keep = real && d.seq.recoveryState().any();
        if (keep) d.reserved = d.link_key.substr(5);
        if (!keep && !d.reserved.empty())
            for (const StoredState& st : readStateFile(d.state_file)) if (st.port == d.reserved) keep = true;
        if (!keep) d.reserved.clear();
    }
    sim_flag_.store(false);
    state_.store(LinkState::Closed);
    // Nobody is left to answer.
    std::deque<std::pair<uint64_t, Request>> left;
    {
        std::lock_guard<std::mutex> lock(d.rq_mutex);
        left.swap(d.queue);
    }
    for (const auto& q : left) d.answer(q.first, false, "disconnected");
}

uint64_t Driver::post(const Request& rq) {
    Impl& d = *d_;
    uint64_t id;
    {
        std::lock_guard<std::mutex> lock(d.rq_mutex);
        id = d.next_id++;
    }
    if (rq.kind == Request::Kind::Stop) {
        const bool sent = emergencyStop(rq.why.empty() ? "OPERATOR_STOP" : rq.why.c_str());
        d.answer(id, sent, sent ? "" : "no open link: COM:STOP was not sent");
        return id;
    }
    if (state_.load() == LinkState::Closed) {
        d.answer(id, false, "no link is open");
        return id;
    }
    {
        std::lock_guard<std::mutex> lock(d.rq_mutex);
        d.queue.emplace_back(id, rq);
    }
    return id;
}

RequestResult Driver::result(uint64_t id) const {
    std::lock_guard<std::mutex> lock(d_->rq_mutex);
    for (const RequestResult& r : d_->answers) if (r.id == id) return r;
    RequestResult r;
    r.id = id;
    return r;
}

bool Driver::call(const Request& rq, std::string* why, double timeout_s) {
    Impl& d = *d_;
    const uint64_t id = post(rq);
    std::unique_lock<std::mutex> lock(d.rq_mutex);
    RequestResult found;
    const bool got = d.rq_cv.wait_for(lock, std::chrono::duration<double>(timeout_s), [&] {
        for (const RequestResult& r : d.answers) if (r.id == id) { found = r; return true; }
        return false;
    });
    if (!got) {
        // Not answered: take it back so it cannot act later, unseen.
        bool removed = false;
        for (auto it = d.queue.begin(); it != d.queue.end(); ++it) if (it->first == id) { d.queue.erase(it); removed = true; break; }
        if (why) *why = removed ? "no answer from the link thread in time: the request was withdrawn"
                                : "no answer from the link thread in time";
        return false;
    }
    if (why) *why = found.why;
    return found.ok;
}

bool Driver::emergencyStop(const char* why) {
    Impl& d = *d_;
    std::shared_ptr<ITransport> t;
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        t = d.transport;
    }
    // First the wire, from this thread; the link thread may be busy or stalled.
    const bool sent = t && t->isOpen() && sendNow(*t, "COM:STOP");
    if (sent) d.direct_stops.fetch_add(1);
    {
        std::lock_guard<std::mutex> lock(d.stop_mutex);
        d.stop_why = why && *why ? why : "OPERATOR_STOP";
    }
    d.last_stop_t.store(clock_());
    d.stop_flag.store(true);
    // Whatever was queued to start motion was asked for before this stop: it does not begin after it.
    std::vector<uint64_t> cancelled;
    {
        std::lock_guard<std::mutex> lock(d.rq_mutex);
        for (auto it = d.queue.begin(); it != d.queue.end();) {
            if (startsMotion(it->second.kind)) { cancelled.push_back(it->first); it = d.queue.erase(it); }
            else ++it;
        }
    }
    for (uint64_t id : cancelled) d.answer(id, false, "cancelled by stop");
    d.cancelled_by_stop.fetch_add(cancelled.size());
    return sent;
}

Snapshot Driver::snapshot(bool with_results) const {
    const Impl& d = *d_;
    Snapshot s;
    double age;
    {
        std::lock_guard<std::mutex> lock(d.pub_mutex);
        s = d.pub_snap;
        if (with_results) s.results = d.pub_results;
        age = clock_() - d.pub_t;
    }
    if (state_.load() != LinkState::Closed && age > 0.0) {
        if (s.status_age < 1e8) s.status_age += age;
        if (s.op != Op::None) s.phase_elapsed += age;
    }
    return s;
}

uint64_t Driver::copySamples(size_t from, std::vector<Sample>& out) const {
    const Impl& d = *d_;
    out.clear();
    std::lock_guard<std::mutex> lock(d.pub_mutex);
    if (from < d.pub_samples.size()) out.assign(d.pub_samples.begin() + from, d.pub_samples.end());
    return d.pub_generation;
}

LinkStats Driver::linkStats() const {
    const Impl& d = *d_;
    LinkStats s;
    double status_age, age;
    {
        std::lock_guard<std::mutex> lock(d.pub_mutex);
        s = d.pub_stats;
        status_age = d.pub_snap.status_age;
        age = clock_() - d.pub_t;
    }
    s.state = state_.load();
    s.sim = sim_flag_.load();
    s.direct_stops = d.direct_stops.load();
    s.cancelled_by_stop = d.cancelled_by_stop.load();
    const bool open = s.state != LinkState::Closed;
    s.publish_age_s = open && age > 0.0 ? age : 0.0;
    s.status_age_s = status_age < 1e8 ? status_age + s.publish_age_s : status_age;
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        s.port = d.port;
        s.expected_fingerprint = d.fingerprint;
        s.connected_s = open ? clock_() - d.connect_t : 0.0;
        s.reserved_port = open && !d.sim && !d.port.empty() ? d.port : d.reserved;
    }
    return s;
}

void Driver::resetStats() { d_->reset_stats.store(true); }

static uint64_t copyRing(const std::deque<LogLine>& ring, uint64_t next, uint64_t from, std::vector<LogLine>& out) {
    out.clear();
    for (const LogLine& l : ring) if (l.seq >= from) out.push_back(l);
    return next;
}

uint64_t Driver::copyEvents(uint64_t from, std::vector<LogLine>& out) const {
    std::lock_guard<std::mutex> lock(d_->pub_mutex);
    return copyRing(d_->pub_events, d_->next_event_seq, from, out);
}

uint64_t Driver::copyLog(uint64_t from, std::vector<LogLine>& out) const {
    std::lock_guard<std::mutex> lock(d_->pub_mutex);
    return copyRing(d_->pub_log, d_->next_log_seq, from, out);
}

// ---------------------------------------------------------------------------------
// Link thread
// ---------------------------------------------------------------------------------

void Driver::linkThread() {
    Impl& d = *d_;
    Sequencer& seq = d.seq;

#ifdef _WIN32
    // The stream must not wait behind the render loop: highest priority of the process
    // class, plus MMCSS when the service takes the thread. 1 ms scheduler tick.
    timeBeginPeriod(1);
    d.time_critical = SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL) != 0;
    DWORD mm_index = 0;
    HANDLE mm = AvSetMmThreadCharacteristicsA("Pro Audio", &mm_index);
    d.mmcss = mm != nullptr;
    if (mm) AvSetMmThreadPriority(mm, AVRT_PRIORITY_CRITICAL);
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    d.hires_timer = timer != nullptr;
    auto wait1ms = [&] {
        LARGE_INTEGER due;
        due.QuadPart = -10000;   // 1 ms in 100 ns units, relative
        if (timer && SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(timer, 20);
        else Sleep(1);
    };
    auto stall = [](double ms) { Sleep((DWORD)(ms + 0.5)); };
#else
    auto wait1ms = [] { std::this_thread::sleep_for(std::chrono::milliseconds(1)); };
    auto stall = [](double ms) { std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(ms)); };
#endif

    // Keep the transport alive for the life of the thread.
    std::shared_ptr<ITransport> transport;
    std::string link_port;
    {
        std::lock_guard<std::mutex> lock(d.link_mutex);
        transport = d.transport;
        link_port = d.port;
    }
    const bool link_sim = sim_flag_.load();

    bool quit_seen = false;
    double quit_deadline = 0.0;
    double last_loop = clock_();
    std::vector<std::pair<uint64_t, Request>> todo;
    struct Answer { uint64_t id; bool ok; std::string why; };
    std::vector<Answer> answered;

    for (;;) {
        const double now = clock_();
        ++d.loops;
        {
            const double ms = (now - last_loop) * 1e3;
            last_loop = now;
            if (d.loops > 1) { d.loop_acc.add(ms, ms > d.late_ms); d.recent_loop.add(now, ms); }
        }
        if (d.reset_stats.exchange(false)) {
            d.loop_acc.reset(); d.send_acc.reset(); d.recent_loop.reset(); d.recent_send.reset();
            d.stats_t = -1e9;
        }

        // Link gone: nothing can be sent; the firmware heartbeat stops the board.
        if (d.th_state == LinkState::Open && !transport->isOpen()) {
            d.th_state = LinkState::Lost;
            state_.store(LinkState::Lost);
            seq.linkLost(now);
            d.logLine(now, "link lost");
            d.res_dirty = true;
        }

        // Stop asked for by another thread (its COM:STOP is already on the wire).
        if (d.stop_flag.exchange(false)) {
            std::string why;
            {
                std::lock_guard<std::mutex> lock(d.stop_mutex);
                why = d.stop_why;
            }
            if (d.th_state == LinkState::Open) seq.stop(now, why.c_str());
            d.res_dirty = true;
        }

        if (d.quit.load() && !quit_seen) {
            quit_seen = true;
            quit_deadline = now + 1.5;
            if (d.th_state == LinkState::Open && seq.active()) seq.stop(now, "DISCONNECT");
        }

        if (d.th_state == LinkState::Open) {
            // Replies: one string per payload, possibly several lines each.
            const std::vector<std::string> payloads = transport->drainLines();
            for (const std::string& p : payloads) {
                ++d.payloads_rx;
                forEachLine(p, [&](const std::string& line) {
                    ++d.lines_rx;
                    if (seq.onLine(line, now)) ++d.lines_consumed;
                    else d.logLine(now, line);
                });
            }
        }

        const double t_rx = clock_();

        // Requests. Callers hold this mutex only to push or to look up an answer.
        double stall_ms = 0.0;
        if (!quit_seen) {
            {
                std::unique_lock<std::mutex> lock(d.rq_mutex, std::try_to_lock);
                if (lock.owns_lock() && !d.queue.empty()) {
                    todo.assign(d.queue.begin(), d.queue.end());
                    d.queue.clear();
                }
            }
            for (const auto& q : todo) {
                Answer a;
                a.id = q.first;
                const double s = d.handle(q.second, now, a.ok, a.why);
                if (s > stall_ms) stall_ms = s;
                answered.push_back(std::move(a));
            }
            todo.clear();
        }

        const double t_rq = clock_();
        if (d.th_state == LinkState::Open) seq.tick(now);
        const double t_tick = clock_();

        // Every new result row: wall-clock stamp, and the link it was measured on (an export
        // made later, on another link or on none, must still say where the row came from).
        {
            std::vector<StepResult>& res = seq.mutableResults();
            if (res.size() < d.stamped) d.stamped = res.size();
            if (res.size() > d.stamped) {
                const std::string utc = utcNow();
                const std::string board = seq.snapshot(now, false).fingerprint;
                for (; d.stamped < res.size(); ++d.stamped) {
                    StepResult& r = res[d.stamped];
                    if (r.utc.empty()) r.utc = utc;
                    if (r.port.empty()) { r.port = link_port; r.fingerprint = board; r.sim = link_sim; }
                }
            }
        }

        // A pending recovery of a real port goes to disk when it changes (never inside a run:
        // it changes when an operation ends).
        if (d.store_on && !seq.motionPossible()) d.storeRecovery(now);

        const bool leaving = quit_seen && (!seq.active() || now >= quit_deadline || d.th_state != LinkState::Open);
        if (leaving && seq.active()) seq.linkLost(now);   // the board did not confirm the stop in time

        // Publish first, then answer: the caller of call() finds its effect in snapshot().
        d.publish(now, leaving || !answered.empty());
        for (const Answer& a : answered) d.answer(a.id, a.ok, a.why);
        answered.clear();
        if (leaving) break;
        const double t_pub = clock_();

        if (stall_ms > 0.0) {
            ++d.stalls_injected;
            d.logLine(now, "injected stall of " + std::to_string((int)(stall_ms + 0.5)) + " ms");
            stall(stall_ms);
        }
        wait1ms();
        // A slow turn is put on record with where the time went (it is the first
        // question when a gap shows up in the statistics).
        const double t_end = clock_();
        if (stall_ms <= 0.0 && (t_end - now) * 1e3 > kHostStallMs) ++g_host_stalls;
        if (stall_ms <= 0.0 && (t_end - now) * 1e3 > kSlowLoopMs && d.slow_logged < kSlowLoopLogMax) {
            ++d.slow_logged;
            char b[200];
            snprintf(b, sizeof(b), "slow loop %.1f ms: rx %.1f, requests %.1f, tick %.1f, publish %.1f, wait %.1f; phase %s",
                     (t_end - now) * 1e3, (t_rx - now) * 1e3, (t_rq - t_rx) * 1e3, (t_tick - t_rq) * 1e3, (t_pub - t_tick) * 1e3,
                     (t_end - t_pub) * 1e3, phaseName(seq.phase()));
            d.logLine(now, b);
        }
    }

#ifdef _WIN32
    if (timer) CloseHandle(timer);
    if (mm) AvRevertMmThreadCharacteristics(mm);
    timeEndPeriod(1);
#endif
}

}  // namespace tseq
