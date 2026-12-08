#pragma once
/*
 * The motion test (docs/AXIS_TEST.md): the rig walks through its six motions one at a time, with no game running, so the owner can
 * see every axis work. Heave up and down slowly, then fast; then roll (tilt left / right), pitch (tilt forward / back), yaw (turn left /
 * right), surge (forward / back) and sway (left / right). Each move starts and ends in the middle (the homed pose) with a short hold,
 * on a raised-cosine (S-curve) path: no steps.
 *
 * How far ("full extension"): for each axis and direction separately, the largest excursion whose arm angles all stay inside the
 * travel in force (the run window of game runs, at most the board's own travel limit) with a margin (kEdgeShare of the window and at
 * least kEdgeDeg inside it, the governor's own edge), inside the IK's arm range and the board's pose bounds, and at most the cue's full
 * scale (100 %). Found on the rig geometry the board computes with (stewart-core IK, tune::RigModel geometry, the board's gear), not a
 * fixed number. The amplitude setting takes a share of it.
 *
 * How fast: each move's duration is chosen so that the fastest arm peaks at the speed asked (slow or fast, peak arm degrees per second),
 * each speed held under kCapShare of the speed cap in force (the lane vmax of game runs). The board's own speed cap, governor, travel
 * window and limits still apply unchanged: the test's values go to the board as a game's do (COM:RAW frames of a game profile).
 *
 * This file: the plan (pure: no link, no engine state) and its JSON. The engine side (verbs, the run thread) is in engine_axistest.cpp
 * and engine_rig.cpp.
 */
#include <cstdint>
#include <string>
#include <vector>

struct cJSON;

namespace eng {
namespace axt {

constexpr uint16_t kGame = 65000;      // = STEWART_GAME_AXIS_TEST (plugin_game.h): the test's profile id, never a plugin's
constexpr double kEdgeShare = 0.95;    // at most 95 % of the travel window ...
constexpr double kEdgeDeg = 0.5;       // ... and at least 0.5 arm degrees inside it (the pose governor plans to the window minus 0.5 deg)
constexpr double kCapShare = 0.7;      // each speed at most 70 % of the speed cap in force (the governor's budget is 80 % of it)
constexpr double kMinMoveS = 0.5;      // no move shorter than this
constexpr double kHoldOutS = 0.75;     // the hold at full extension
constexpr double kHoldHomeS = 0.5;     // the hold in the middle between moves
constexpr double kLeadS = 0.5;         // in the middle after the board's ease-in, before the first move
constexpr double kTailS = 0.5;         // in the middle after the last move, before the ordered stop
constexpr int kPoseLpMhz = 10000;      // the test profile's pose filter (COM:TUNE field 3): 10 Hz, see docs/AXIS_TEST.md

extern const char* const kAxisKey[6];   // app axis order: surge sway heave roll pitch yaw
extern const char* const kStepKeys[7];  // heave_slow heave_fast roll pitch yaw surge sway

struct Limits {
    int gear = 1;              // the board's drive gear (1388.889 pulses per arm degree at gear 1)
    long window_counts = 0;    // the travel window of the run, counts from home (the run window, at most the board's limit)
    double cap_dps = 0;        // the speed cap in force, peak arm degrees per second (lane vmax / pulses per degree)
    int in_ms = 3000;          // the board's ease-in at a run start (the profile's COM:TUNE field 11)
};
struct Want {
    int amplitude_pct = 100;
    double slow_dps = 10, fast_dps = 30;
    std::vector<std::string> axes;   // of heave roll pitch yaw surge sway; empty: all six
};
// One direction of one axis at full extension (before the amplitude setting).
struct Reach { double pct = 0, value = 0, arm_deg = 0; bool cue_full = false; };   // value: mm or deg; cue_full: limited by the cue's 100 %
struct Step { std::string key, title; int axis = -1; bool fast = false; double t0 = 0, t1 = 0; };
struct Seg { double t0 = 0, dur = 0; float from[6] = {}, to[6] = {}; int step = -1; std::string words; bool move = false; double peak_dps = 0; };
struct Plan {
    bool ok = false; std::string why;
    Limits lim; Want want;
    double ppd = 0, usable_counts = 0;
    float scale[6] = {};                 // the cue's full scale per app axis (mm, deg)
    Reach pos[6], neg[6];                // per app axis
    double slow_dps = 0, fast_dps = 0;   // the speeds used (after the cap)
    std::vector<Step> steps;
    std::vector<Seg> segs;
    double lead_s = 0, total_s = 0;
};

Plan make_plan(const Want& w, const Limits& l);
// The six values (app order, percent of the cue's full scale) at time t of the program (0 = the run streams; the lead-in is part
// of it). seg: the segment's index, -1 in the lead-in / after the end. step: its step (-1 none).
void eval(const Plan& p, double t, float out[6], int& seg, int& step);
cJSON* plan_json(const Plan& p);   // caller owns
// A pose of the board (device order x y z mm, roll pitch yaw rad) in app order and the driver's units (mm, deg).
void pose_to_app(const float dev[6], double app[6]);
// The arm angles' counts (from home) for six app-order percent values at the gear; false: outside the IK's range or the pose bounds.
bool counts_of(int gear, const double pct[6], double counts[6]);

}  // namespace axt
}  // namespace eng
