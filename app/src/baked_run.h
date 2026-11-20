// Baked runs as a motion source for the Test Sequences: .m6p reader, slice
// selection, and the pre-run scaling of a pose track into the bench envelope.
// No UI, no serial, no app state: everything here is unit tested
// (app/tests/test_test_sequence.cpp). See docs/APP_TEST_SEQUENCES.md.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "test_sequence.h"

namespace baked {

uint32_t crc32(const uint8_t* data, size_t size);

// A .m6p file (64-byte header, see controller/main/MiniRuntime.cpp parseSequence()).
struct M6pFile {
    int      version = 0;     // 1 = M6P1 (after cueing, uint16), 2 = M6P2 (before cueing, float32)
    int      rate_hz = 0;
    uint32_t count = 0, loop_point = 0;
    int      bits = 0;        // M6P1 only
    std::string name;
    uint32_t crc_stored = 0, crc_actual = 0;
    // Percent, -100..100, 6 per frame, app axis order: surge, sway, heave, roll, pitch, yaw.
    // (M6P1 stores wire order with surge and sway swapped; the reader swaps them back.)
    std::vector<float> pct;

    bool   crcOk() const { return crc_stored == crc_actual; }
    bool   preCue() const { return version == 2; }   // still needs input filter + motion cueing
    size_t frames() const { return pct.size() / 6; }
    double duration() const { return frames() > 1 && rate_hz > 0 ? double(frames() - 1) / rate_hz : 0.0; }
};

bool parseM6p(const uint8_t* data, size_t size, M6pFile& out, std::string& why);
bool loadM6p(const std::string& path, M6pFile& out, std::string& why);

// Start time (s) of the `window_s` long slice with the most motion: the largest sum over
// the six axes of |change of percent| per second. 0 when the run is shorter than the window.
double mostActiveStart(const std::vector<float>& pct, double rate_hz, double window_s);

// Linear resample of 6-channel frames. Output sample k is the source at
// start_s + k * speed / out_rate_hz, for a slice of duration_s seconds of output time.
std::vector<float> resampleSlice(const std::vector<float>& pct, double rate_hz, double start_s,
                                 double duration_s, double speed, double out_rate_hz);

// Percent to platform pose. range[i] is the displacement at 100 %: mm for surge, sway and
// heave, degrees for roll, pitch and yaw (the app's AxisScaleConfig for the entity).
// Output is in COM:POSE order: x = sway, y = surge, z = heave (mm), rx = roll, ry = pitch,
// rz = yaw (rad): the same surge/sway swap the app does before its own IK.
struct AxisRange {
    double scale[6] = {0, 0, 0, 0, 0, 0};
    bool   is_angle[6] = {false, false, false, true, true, true};
};
void percentToPose(const float pct[6], const AxisRange& range, double pose[6]);

// The machine's IK: pose (x y z mm, rx ry rz rad) to counts about home for the six motors.
// Returns the limit mask (bit i set when servo i is at or beyond its limit).
using IkFn = std::function<int(const double pose[6], double counts[6])>;

struct ScaleRequest {
    int    mask = 1;                 // driven motors
    double limit_deg = 8.0;          // largest arm angle allowed on a driven motor (hard maximum 10)
    bool   lead = true;              // tune A lead on for this step
    double lead_s = 0.028;           // lead + lead smoothing time the window check assumes
    double fade_s = 1.0;             // cosine fade from and to the home pose
    double max_scale = 1.0;          // never amplify the source beyond this
    double rate_max_pps = tseq::kRateMaxPps;
    int    window_max = tseq::kWindowMax;
};

enum class Limiter { None, Angle, Window, Rate, PoseRange, ServoLimit };
const char* limiterName(Limiter l);

struct ScaleResult {
    bool   ok = false;
    std::string why;
    double scale = 0.0;              // the one global factor ("intensity") applied to every pose
    Limiter limited_by = Limiter::None;
    double duration_s = 0.0;
    double peak_deg[6] = {0, 0, 0, 0, 0, 0};          // at `scale`
    double peak_pps[6] = {0, 0, 0, 0, 0, 0};
    double led_peak_counts[6] = {0, 0, 0, 0, 0, 0};
    double unscaled_peak_deg[6] = {0, 0, 0, 0, 0, 0}; // at max_scale, before limiting
    double unscaled_peak_pps[6] = {0, 0, 0, 0, 0, 0};
    int    window = 0;               // window the step will ask the firmware for
    int    iterations = 0;
    std::shared_ptr<tseq::PoseTrack> track;
};

// Scales `pose` (6 per frame at rate_hz, mm and rad, COM:POSE order, unscaled) by one
// global factor so that on every driven motor: the arm angle stays within limit_deg, the
// firmware window sum (led target x 1.05 + 56 pulses with lead, target + 56 without) stays
// within window_max, and the rate stays within rate_max_pps. The rate limit is met by
// scaling down, not by low-pass filtering. The first and last fade_s are faded in and out
// so the track starts and ends exactly at the home pose (count 0).
ScaleResult buildTrack(const std::vector<double>& pose, double rate_hz, const ScaleRequest& rq,
                       const IkFn& ik, const std::string& label);

// The lap as it ran on the bench (lap.sh, 2026-11-19): raw percentages, 8 deg arm angle
// limit, lead off, 60 s slices, a ladder of 2, 4, 6 and 8 deg.
constexpr double kLapLimitDeg = 8.0;
constexpr double kLapSliceS   = 60.0;
std::vector<double> lapLadderDeg();          // 2, 4, 6, 8
// buildTrack() request of that run: lead off (so no lead in the window sum), the given limit.
ScaleRequest lapAsProvenRequest(int mask, double limit_deg = kLapLimitDeg);

// One baked step per arm angle limit, lowest first: the same slice scaled to each limit.
// `rq` carries everything but the limit. Fails as a whole when a limit is not above the
// one before it, when one of them cannot be built, or when the list is empty: no partial
// ladder is returned.
struct LadderResult {
    bool ok = false;
    std::string why;
    std::vector<tseq::Step>  steps;      // source Baked, lead as in the request
    std::vector<ScaleResult> results;    // one per step
};
LadderResult bakedLadder(const std::vector<double>& pose, double rate_hz, const ScaleRequest& rq,
                         const std::vector<double>& limits_deg, const IkFn& ik, const std::string& label);

}  // namespace baked
