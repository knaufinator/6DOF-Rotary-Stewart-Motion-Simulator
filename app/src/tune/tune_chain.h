#pragma once
// APP36: the board's chain run ONLINE, one COM:RAW frame at a time (SIMULATION): the firmware's own CueStage (t36, with the
// live glide of COM:CUELIVE), PoseStage, the stewart-core IK and the six-lane LIVE generator (LiveGen6), stepped on the frame
// index (10 ms a frame, 500 us blocks), the same loop as tune_replay.cpp. The app's simulated build-36 board uses it so that
// its COM:CUELIVE? glides and its COM:LIVEM? window (per-arm generator lag, divergence spread, peaks, n500) come from the
// board's code on the real game frames, not from invented figures. It never opens a port and never moves anything.
#include "tune_rig.h"
#include "R14CueStage.h"   // r14fw t36: CueLiveValues
#include <cstdint>
#include <memory>
#include <string>

namespace tune {

struct ChainLane {                 // the run's lane rules (COM:STREAM LIVE ... and COM:LIVECFG), pulses
    int32_t limit = 83333, vmax = 500000, w20 = 10000, acc = 5000, w100 = 50000, stale_ms = 50, div_max = 24000, win = 0, css = 1;
    int32_t cap_w20 = 10000, cap_acc = 10000, cap_w100 = 50000;
};
struct ChainWindow {               // since the last read (COM:LIVEM? reads and clears)
    int32_t err[6] = {}, peak[6] = {};
    int32_t div = 0;
    uint32_t blocks = 0, n500 = 0, stale = 0;
};

// The board's CueTune of a rig model (as start() builds it). false: refused by CueTune::valid.
bool cue_tune_of(const RigModel& rig, r14::CueTune& ct);

class LiveChain {
public:
    LiveChain();
    ~LiveChain();
    // false and err: a setting the board's bounds refuse (nothing runs).
    bool start(const RigModel& rig, const ChainLane& lane, std::string& err);
    // One COM:RAW frame (index n, milli-percent as sent). The chain first runs the blocks up to this frame's time.
    void frame(uint32_t n, const int32_t raw[6]);
    // Build 44: one COM:RAWT frame of a TICK run (rig.cue_mode 1) at its own time (us; the first frame is time 0).
    void frame_at(int64_t t_us, const int32_t raw[6]);
    bool tick_mode() const;
    uint32_t tick_ticks() const;
    void live_set(const r14::CueLiveValues& v);
    r14::CueLiveValues live_now() const;
    r14::CueLiveValues live_arm() const;
    bool live_on() const;
    bool live_slewing() const;
    uint32_t cue_frames() const, cue_soft() const, cue_held() const;
    bool div_end() const;          // the run's divergence ceiling was passed (the board ends the run LIVE_DIVERGENCE)
    int32_t div_peak() const;
    ChainWindow take_window();     // read and clear
    // The whole run: per arm, the fastest 20 ms (pulses/s) and the biggest change of that speed over 20 ms (pulses/s/s), as delivered by the lanes.
    struct RunStats { double v_peak[6] = {}, a_peak[6] = {}; double ppd = 0; };
    RunStats run_stats() const;
    // The engine's motion test (SIMULATION read-out): the pose stage's pose given to the IK (device order, mm / rad), the lanes'
    // positions (counts from home) and the run's pose window (counts), as of the newest block run.
    void probe(float pose[6], int64_t counts[6], int32_t& window, int64_t& t_us) const;   // t_us: the chain's clock (the run's time)
    bool running() const { return m_on; }
    const r14::CueTune& cue_tune() const;   // the run's arm values
private:
    struct Impl;
    std::unique_ptr<Impl> m;
    bool m_on = false;
    void blocks_to(int64_t T);     // the 500 us blocks up to T (ticks of a TICK chain, evaluations, lanes)
};

}  // namespace tune
