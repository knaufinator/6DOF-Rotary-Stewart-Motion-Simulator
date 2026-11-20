#pragma once
/*
 * Simulated R14 commissioning board ("sim" port).
 *
 * SimBoard is the fake firmware the Test Sequences unit tests have always run against,
 * moved here so the link driver tests and the app (documentation mode, port "sim") can
 * use it too. It is built on the firmware's own admission model
 * (controller/include/R14CommissionModel.h, included read-only), so REF / ARM / KEEP /
 * TRACK / POSE / DISARM are accepted and rejected by the same rules as on the board,
 * including the 250 ms host heartbeat. By default it answers as firmware rev 10: COM:STOP
 * goes through the model's abort()/hold() (HELD with the counts kept where the model grants
 * it, FAULT otherwise), a lost host in a pose run parks (PARKING), every stop prints a
 * COM:HELD line, COM:AXES? / COM:REARM / COM:PARK exist and the pose stage has the
 * engagement of R14PoseStage.h (ease in and out, stream gap, jump packet, rejoin; the ease
 * is linear here). With config_rev below 10 it behaves as rev 9: every stop is a fault.
 * It does NOT model the filter chain, the lead, the pulse engine or the drives.
 *
 * SimTransport is an ITransport loopback around one SimBoard: commands in, reply
 * payloads out, as SerialPort delivers COBS RESP frames (one string per payload; a
 * payload may hold several lines ended by CRLF). It opens no port and has no thread:
 * the board is advanced in 1 ms firmware steps up to the clock whenever it is touched.
 *
 * No ImGui, no Win32, no app.h in here.
 */

#include <atomic>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "R14CommissionModel.h"
#include "transport.h"

namespace r14sim {

// Fake IK: pose in um / urad (COM:POSE order) -> counts about home for six motors.
// Heave gives the same count on all six motors; the other axes spread them.
void fakeIkUm(const double v[6], double gain, double c[6]);

struct SimBoard {
    using Model = r14::CommissionModel;
    // Pose (um, urad) -> counts. Empty: fakeIkUm. The result is multiplied by ik_gain.
    using IkUmFn = std::function<void(const double v[6], double c[6])>;

    Model model;
    long pos[6] = {0, 0, 0, 0, 0, 0}, target[6] = {0, 0, 0, 0, 0, 0};
    long offset[6] = {0, 0, 0, 0, 0, 0};   // real arm count from true home = offset + pos
    long pad_off = 0;                      // pad counter minus axis-0 position
    long drift = 0;                        // injected pad drift during a pose run
    double travel = 0.0;
    bool field = false;
    double field_t0 = 0.0;
    bool alarm = false, torque = false, pulse = false;
    bool silent = false;                   // the board stops answering
    bool no_tune_echo = false;
    int  dir_invert = 42;
    int  config_rev = 10;                  // controller/include/FixtureConfig.h; below 10: legacy stop behaviour
    std::string config_extra;              // appended to COM_CONFIG
    bool legacy() const { return config_rev < 10; }
    // Rev 10 pose stage engagement: 0 PARKED 1 RAMP_IN 2 RUN 3 RAMP_OUT 4 BRAKE.
    int    eng = 0;
    double eng_g = 0.0, eng_b = 0.0;       // gain on the pose, weight of the counts held at the last re-base
    long   eng_base[6] = {0, 0, 0, 0, 0, 0};
    bool   eng_frozen = false, eng_first = true, eng_new = false;
    int    eng_run = 0;                    // length of the current run of good packets
    double eng_rx = -1e9, eng_prev_rx = -1e9;
    long   pose_in[6] = {0, 0, 0, 0, 0, 0}, pose_prev[6] = {0, 0, 0, 0, 0, 0}, pose_use[6] = {0, 0, 0, 0, 0, 0};
    long   gaps = 0, jumps = 0, rejoins = 0;
    long   tune_tail[5] = {3000, 3000, 100, 2000, 20000};   // in_ms out_ms gap_ms jump_um jump_urad
    // Counts latched at the last stop and how far each may be off (0 = exact).
    long   stop_pos[6] = {0, 0, 0, 0, 0, 0}, unc[6] = {0, 0, 0, 0, 0, 0};
    long   unc_inject = 0;                 // added to every unc at the next hard stop
    // Step engine mode (COM:ENGMODE) and phase frame (COM:ENGF?, rev 7 and newer).
    int  eng_mode = 0, eng_entry = 0;
    bool engmode_refuse = false;           // answers ok=0 and keeps the mode
    bool engmode_unknown = false;          // firmware without the command: COM:ERR
    long eng_deadman = 0;
    bool frame_locked = true;
    long write_unsure = 0;
    int  frame_reads = 0;                  // COM:ENGF? answered so far
    int  frame_unlock_after = -1;          // >= 0: the frame reads unlocked from this read on
    bool estop = false;                    // e-stop chain open: raw_estop=1, nothing is healthy
    long sat_inject = 0, lim_inject = 0;   // reported by COM:POSE? on top of the pose stage
    double ik_gain = 1.0;                  // != 1: firmware geometry differs from the app's
    IkUmFn ik;                             // replaces fakeIkUm when set (app geometry in sim runs)
    bool pose_on = false;
    long want[6] = {0, 0, 0, 0, 0, 0};
    long clamp = 0, sat = 0;
    long tune[10] = {20000, 500, 0, 707, 0, 1, 0, 0, 0, 0};
    uint32_t guard_cap = 0;
    std::vector<std::string> log;          // every command received
    std::vector<std::string> out;          // replies not yet delivered
    double now = 0.0;

    long physical(int i) const { return offset[i] + pos[i]; }
    int count(const char* prefix) const {
        int n = 0;
        for (const std::string& s : log) if (s.compare(0, strlen(prefix), prefix) == 0) ++n;
        return n;
    }
    int indexOf(const char* prefix, int from = 0) const {
        for (int i = from; i < (int)log.size(); ++i) if (log[i].compare(0, strlen(prefix), prefix) == 0) return i;
        return -1;
    }
    bool fieldGood() const { return field && now - field_t0 >= 0.2; }

    Model::Inputs inputs(uint32_t mask) const;
    void halt();
    void stopped(bool hard);
    bool stageHome(uint8_t mask) const;
    void stageRebase();
    void stageStart();
    void stageStep(double t, bool park);
    std::string stageText(const Model::Inputs& in) const;
    void reply(const std::string& s) { if (!silent) out.push_back(s); }
    void verdict(bool ok, int kind, uint32_t token);
    void ikCounts(const double v[6], double c[6]) const;

    // One command line from the host at firmware time t (seconds).
    void receive(const std::string& cmd, double t);
    // One millisecond of firmware time.
    void step(double t);
};

class SimTransport : public ITransport {
public:
    using Clock = std::function<double()>;   // seconds, monotonic
    // Default clock: std::chrono::steady_clock, starting at 100 s.
    explicit SimTransport(Clock clock = {});

    // Reply delivery. lines_per_payload 1 and crlf false (default): one bare line per
    // payload. Otherwise up to n board lines are joined into one payload, each line
    // ended by "\r\n" when crlf is set, "\n" otherwise.
    void setReplyGrouping(int lines_per_payload, bool crlf);

    // Fault injection for tests and documentation runs.
    void dropLink();                        // the link goes away; the board keeps running
    void injectFault(const char* reason);   // firmware fault now; `reason` must be a string literal
    // Run f(board) under the transport lock after advancing the board to the clock.
    template <class F> auto withBoard(F&& f) -> decltype(f(std::declval<SimBoard&>())) {
        std::lock_guard<std::mutex> lock(mutex_);
        advanceLocked(clock_());
        return f(board_);
    }
    // Advance the board to the clock without sending anything.
    void advance();
    double boardTime() const;
    int commandsReceived() const { return commands_.load(); }

    // ITransport
    bool isOpen() const override { return open_.load(); }
    void close() override { open_.store(false); }
    bool write(const uint8_t* data, int len) override;      // COBS byte stream, CH_CMD frames reach the board
    bool sendCommand(const char* cmd) override;
    bool sendCobsData(const uint32_t raw[6], int bit_depth) override;
    bool sendCobsDataRaw(const float raw[6]) override;
    bool sendCobsCommand(const char* cmd) override { return sendCommand(cmd); }
    std::vector<std::string> drainLines() override;
    ESP32Telemetry getLatestTelemetry() const override { return ESP32Telemetry{}; }
    const char* portName() const override { return "sim"; }
    int   rxBytes() const override { return rx_bytes_.load(); }
    int   txBytes() const override { return tx_bytes_.load(); }
    int   telemetrySeq() const override { return 0; }
    float telemetryRate() const override { return 0.0f; }
    int   telemetryRejected() const override { return 0; }
    void setCobsMode(bool v) override { cobs_mode_.store(v); }
    bool isCobsMode() const override { return cobs_mode_.load(); }
    int  cobsDelimiters() const override { return cobs_delimiters_.load(); }
    int  cobsDecodeOk() const override { return cobs_ok_.load(); }
    int  cobsDecodeFail() const override { return cobs_fail_.load(); }
    int  cobsTel() const override { return 0; }
    int  cobsResp() const override { return cobs_resp_.load(); }
    int  cobsLog() const override { return 0; }
    Kind kind() const override { return Kind::Serial; }

private:
    void advanceLocked(double now);
    void commandLocked(const std::string& cmd, double now);

    Clock clock_;
    mutable std::mutex mutex_;
    SimBoard board_;
    double board_t_ = 0.0;
    bool   started_ = false;
    int    lines_per_payload_ = 1;
    bool   crlf_ = false;
    std::vector<uint8_t> rx_acc_;           // bytes of the current COBS frame from write()
    std::atomic<bool> open_{true};
    std::atomic<bool> cobs_mode_{false};
    std::atomic<int> commands_{0}, rx_bytes_{0}, tx_bytes_{0};
    std::atomic<int> cobs_delimiters_{0}, cobs_ok_{0}, cobs_fail_{0}, cobs_resp_{0};
};

}  // namespace r14sim
