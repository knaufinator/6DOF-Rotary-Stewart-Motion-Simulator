#pragma once
/*
 * Tuning wizard engine (SIMULATION, PC only; no port, no board).
 *
 * replay():   a lap through the board's own chain, compiled from the firmware headers (app/src/r14fw):
 *             app shaping (AxisShaper) -> app normalize (r14wire::normalize) -> r14::CueStage -> r14::PoseStage (LIVE,
 *             mask 63, window = the run's win) [-> r14::PoseGovernor when rig.gov_on, armed as the board's pose_tick arms it]
 *             with the stewart-core IK at the gear -> put6 every evaluation ->
 *             r14m0::LiveGen6 for each lane set (the lane rules as parameters; css 0/1). Every 500 us block, as the
 *             board's engine 1. The generator's own divergence end is off (div_max 0) so the whole lap is seen; where a
 *             board run would have ended (CUE_CLIP, LIVE_DIVERGENCE) is recorded as an event.
 * analyze():  per arm budget use (travel, window, speed, w20, acc, w100, drive speed and following error), every limit /
 *             clip / divergence event, each attributed to the pose axis (Jacobian split of the arm's demand, in app
 *             axis terms: surge sway heave roll pitch yaw), the band (< lo, lo..hi, > hi Hz) and the maneuver (from the
 *             telemetry), spectra, and the sentences for the owner.
 * suggest():  per-axis gain and low-pass (the app-side shaping) that keep every arm inside its limits with the margin
 *             while keeping the most cue; each step is a full replay; the result is re-replayed to confirm.
 */
#include "tune_rig.h"
#include <atomic>
#include <functional>
#include <string>
#include <vector>

namespace tune {

enum RuleBit : uint8_t { RB_RATE = 1, RB_ACC = 2, RB_W20 = 4, RB_W100 = 8, RB_CLAMP = 16 };

struct FrameRec {           // one lap frame (100 Hz), app order
    int64_t t_us;           // since the lap start (t_run0)
    float src[6];           // the lap's telemetry, %, before shaping
    float in[6];            // what the board gets (after shaping, sign/gain, clamp, milli-%)
    float cue[6];           // cue output after the soft limit, % of the axis scale
    uint8_t soft, srcclip, bound, got;
    // REVIEW R5: the stream in front of this frame. skip: frames the index skipped (n advanced by skip + 1; 0 normal,
    // 255: 255 or more); dup: the index did not advance; gap_ms: host / game time since the previous frame.
    uint8_t skip = 0, dup = 0;
    uint16_t gap_ms = 10;
};
struct EvalRec {            // one pose-stage evaluation (div x 500 us)
    int64_t t_us;
    float pose[6];          // the led pose the stage asks for (device order x y z mm, roll pitch yaw rad): the request
    float gpose[6];         // the pose the IK was given: the governor's (build 34), = pose when the governor is off
    float gs[3];            // the governor's fractions per give-up group (0 first .. 2 last); 1 = nothing given up
    float ang[6];           // arm angle from home, deg (IK, clamped at +-60 as the firmware's)
    int32_t want[6];        // counts given to the lanes
    uint8_t limited, win_hit, eng;
};
struct BlockRec { int16_t step[6]; uint8_t hit[6]; int32_t spread; uint8_t fresh; };
struct LaneRun {
    LaneSet ls;
    bool ran = false;
    std::string refused;    // the board's refusal of this run line (live_refusal with the set's ceilings), if any
    std::vector<BlockRec> blk;   // from the lap start, every 500 us
    uint32_t hits[6][5] = {};    // per lane: rate acc w20 w100 clamp (blocks)
    int32_t spread_max = 0, div_judge = 0;
    uint32_t div_events = 0;
    double div_first_s = -1;
    int32_t err_max[6] = {};
    uint32_t css_blocks = 0, css_scaled = 0, css_hold = 0, css_forced = 0;
    int32_t css_min_pm = 1000;
    uint32_t n500_any = 0;       // blocks with a lane at 250 pulses (500k pps)
};
struct Replay {
    RigModel rig;                 // rig.settings_src says which lap settings it carries (REVIEW R2)
    std::string lap_name, lap_kind;
    bool lap_app_applied = false;
    // REVIEW R1: the lap's COM:RAW was recorded with the link's shaping on (lap.shaped); the model's shaping was then not
    // applied again (shape_skipped when rig.shape was not identity).
    std::string lap_shaped;
    bool shape_skipped = false;
    double lap_s = 0, eval_dt = 0;
    int64_t t_run0 = 0;
    std::vector<FrameRec> fr;
    std::vector<EvalRec> ev;
    LaneRun lane[2];
    float scale[6] = {};    // axis scale at 100 % (mm, deg), device order, from the geometry
    double ppd = 0;
    uint32_t cue_frames = 0, cue_primes = 0, cue_skips = 0, cue_soft = 0, cue_bound = 0, cue_held = 0, cue_dups = 0;
    uint32_t pose_gaps = 0, pose_jumps = 0, pose_rejoins = 0, evals_limited = 0, evals_win = 0;
    double wall_s = 0;
    // Build 34 pose governor (rig.gov_on): what the board's COM:GOV? would report for this run (READ-FROM-CODE gov_reply), the
    // evaluation divider the replay used while it was on (rig.gov_sim_div: the board's measured ~6 ms) and the travel it planned to.
    bool gov_on = false;
    int eval_div = 0;
    int32_t gov_travel = 0;
    float gov_dt_used = 0;
    uint32_t gov_evals = 0, gov_cut[3] = {}, gov_held = 0, gov_edge = 0, gov_yielded = 0;
    float gov_s_min[3] = {1, 1, 1};
};
struct ReplayOpts { int lane_mask = 3; };
bool replay(const RigModel& rig, const Lap& lap, Replay& out, std::string& err, const ReplayOpts& o = ReplayOpts(),
            const std::atomic<bool>* cancel = nullptr);

enum EvType { EV_SRC_CLIP = 0, EV_SOFT_KNEE, EV_POSE_BOUND, EV_IK_LIMIT, EV_WINDOW, EV_RATE, EV_ACC, EV_W20, EV_W100, EV_CLAMP,
              EV_DIVERGE, EV_DRIVE_SPEED, EV_DRIVE_FE, EV_STREAM_GAP, EV_COUNT };
// REVIEW R5: a stream event (the frame index skipped or stalled; the game / USB, not an axis) is never blamed on an axis.
const char* ev_name(int t);
const char* ev_meaning(int t);
bool ev_hard(int t);        // ends a board run (CUE_CLIP, LIVE_DIVERGENCE) or alarms the drive
const char* band_name(int b, const RigModel& rig, char* buf, size_t n);
enum Maneuver { MAN_STRAIGHT = 0, MAN_KERB, MAN_BRAKE, MAN_TRAIL, MAN_TURNIN, MAN_CORNER, MAN_EXIT, MAN_ACCEL, MAN_COUNT };
const char* man_name(int m);

struct Event {
    int type = 0, lane_set = -1, arm = -1, axis = -1;   // axis: app axis of a cue-side event; arm: lane of a lane event
    double t0 = 0, t1 = 0, tp = 0;
    int count = 0;
    double peak = 0;                 // the demand at the peak as a fraction of the limit (>1: over)
    float blame[6][3] = {};          // app axis x band, sums to 1
    int dof = -1, band = -1;
    float share = 0;
    int maneuver = 0;
    std::string text;                // the owner's sentence
    // REVIEW R5: a limit event whose peak is within one frame (plus one evaluation) of a stream gap (the accel rule: its
    // 30 ms; divergence: 100 ms; drive: 50 ms): stream_gap = frames skipped there (or 1 for a stall / repeated index),
    // gap_t its time. Such an event is not blamed on an axis.
    int stream_gap = 0;
    double gap_t = -1;
};
struct Budget {                       // demand use per arm (peak / limit); delivered use from the blocks
    double travel = 0, window = 0, speed = 0, w20 = 0, acc = 0, w100 = 0, drv_speed = 0, drv_fe = 0;
    // REVIEW R3: drv_speed is judged (counts in worst / ok) only when the lane rate cap vmax is above Pn051 in pulses.
    // At or below it (gear 1: 500k pps = 3000 rpm = Pn051) the delivered drive speed cannot pass Pn051: it is the lane
    // rate rule seen again, shown but not judged.
    bool drv_speed_judged = true;
    // REVIEW R5: the same demand budgets with the evaluations next to a stream gap left out.
    double ng_speed = 0, ng_w20 = 0, ng_acc = 0, ng_w100 = 0;
    bool gap_speed = false;          // the speed peak (t_speed) is on a stream gap
    double d_speed = 0, d_w20 = 0, d_w100 = 0;
    double t_travel = 0, t_speed = 0, t_w20 = 0, t_acc = 0, t_w100 = 0;
    float share_speed[6] = {}, share_travel[6] = {};   // app axis shares of the arm's demand at those peaks
};
struct Segment { double t0, t1; int m; };
// Build 34 governor: what it gave up, per app axis (surge sway heave roll pitch yaw), the governed pose against the request
// (SIMULATION; the gov_sim definitions, DESIGN.md section 4 glossary): mm for surge/sway/heave, deg for roll/pitch/yaw.
struct GovAxis {
    double mean = 0, p99 = 0, max = 0;    // |request - governed|
    double delivered = 1;                 // share of the requested motion delivered: sum |d governed| / sum |d request|
    double t_max = 0;                     // when the most was given up (s)
};
struct GovEpisode { double t0 = 0, t1 = 0; int maneuver = 0; float s_min[3] = {1, 1, 1}; double heave_max = 0; int axis = 2; double giveup_max = 0; };
struct GovAnalysis {
    bool on = false;
    GovAxis ax[6];
    double below1_pct[3] = {};            // share of evaluations each group's fraction is below 1, %
    float s_min[3] = {1, 1, 1};
    double man_share[MAN_COUNT] = {};     // share of the heave given up (mm x s) per maneuver, %
    std::vector<GovEpisode> episodes;     // fraction below 1, merged within 200 ms
    uint32_t short_eps = 0, long_eps = 0; // <= 150 ms (bump / kerb texture) and longer (swell, crest, braking zone)
    std::vector<std::string> lines;       // the owner's sentences
};
struct Analysis {
    bool valid = false;
    int lane_mask = 0;
    std::vector<Event> cue_ev;        // lane-independent (source, cue, IK, window)
    std::vector<Event> ev[2];         // lane events per set (rules, clamp, divergence, drive)
    Budget bud[2][6];
    double blame[2][6][3] = {};       // weighted blame per set, app axis x band (events + budgets over the margin)
    uint32_t ev_count[2][EV_COUNT] = {};
    int hard[2] = {};
    uint32_t chase_events[2] = {};    // lane rule hits with demand below 1 - margin (the lane chasing each evaluation step)
    bool ok[2] = {};                  // no hard event and every budget below 1 - margin
    double worst[2] = {};             // largest budget use of the set (drv_speed only when judged, R3)
    // REVIEW R5: the verdict with the stream gaps left out (events on a gap and budget peaks next to one): what an axis
    // setting can change. ok_ex_gap and worst_ex_gap are what the suggestion aims at.
    bool ok_ex_gap[2] = {};
    double worst_ex_gap[2] = {};
    int hard_on_gap[2] = {}, events_on_gap[2] = {};
    uint32_t stream_gaps = 0, stream_frames_skipped = 0, stream_dups = 0, stream_stalls = 0;
    uint32_t stream_small_skips = 0;  // index skips under rig.gap_frames (interpolated by the cue stage; not gaps)
    double gap_ex_frac[4] = {};       // the share of evaluations the stream-gap free budgets leave out: speed, w20, acc, w100
    std::vector<uint8_t> man;         // per frame
    std::vector<Segment> segs;
    std::vector<float> spec_f, spec_cue[6];        // PSD of the cue output per app axis (% ^2 / Hz)
    std::vector<float> spec_fa, spec_arm[6];       // PSD of each arm's angle (deg ^2 / Hz)
    // Cue kept per app axis against the reference replay (identity shaping), REVIEW R4: amplitude and lag apart.
    //   amp_kept   rms(cue) / rms(reference): how much of the motion is still there;
    //   lag_ms     the delay that best lines the cue up with the reference (cross-correlation, 0..300 ms);
    //   kept       "shape match" = 1 - nrmse against the reference as it is (phase lag counts as loss);
    //   match_lag  1 - nrmse after taking out lag_ms (what is lost besides the delay).
    double kept[6] = {1, 1, 1, 1, 1, 1};
    double amp_kept[6] = {1, 1, 1, 1, 1, 1}, lag_ms[6] = {}, match_lag[6] = {1, 1, 1, 1, 1, 1};
    bool have_ref = false;
    double rms_cue[6] = {};
    std::vector<std::string> lines[2];             // top sentences per set
    std::vector<std::string> axis_lines[2];        // per-axis summary per set
    GovAnalysis gov;                               // build 34: what the governor gave up (valid when gov.on)
};
void analyze(const Replay& r, Analysis& a, const Replay* ref = nullptr);
// REVIEW R4: the cue-kept figures of one axis (x: shaped, ref: unshaped; fs: sample rate; lag searched 0..max_lag_s).
struct KeptStats { double amp = 1, lag_ms = 0, match = 1, match_lag = 1; };
KeptStats cue_kept(const float* x, const float* ref, size_t n, size_t stride, double fs, double max_lag_s = 0.3);

struct SuggestStep { std::string text; AxisShape shape; bool ok = false; double worst = 0; int hard = 0; };
struct SuggestLap {                   // REVIEW R7: the combined setting verified on each lap
    std::string name, settings_src;
    bool ok = false, ok_all = false;  // ok: inside with stream gaps left out (the target); ok_all: inside counting them too
    double worst = 0, worst_all = 0;
    int hard = 0, events_on_gap = 0;
    double kept[6] = {1, 1, 1, 1, 1, 1}, amp_kept[6] = {1, 1, 1, 1, 1, 1}, lag_ms[6] = {};
};
struct Suggestion {
    bool valid = false, feasible = false;
    int lane_set = 1;
    AxisShape start, best;
    std::vector<SuggestStep> steps;
    // Cue kept (REVIEW R4), the mean over the laps weighted by frames: shape match, amplitude kept, lag.
    double kept[6] = {1, 1, 1, 1, 1, 1}, amp_kept[6] = {1, 1, 1, 1, 1, 1}, lag_ms[6] = {};
    std::vector<SuggestLap> laps;     // one per lap, from the final replay of each (REVIEW R7)
    std::string scope;                // "for this lap (name)" | "one setting for N laps: a, b, c"
    std::string summary;
};
using Progress = std::function<void(const std::string&, float)>;
// Starts from rig.shape; the reference (for the cue kept) is the identity shape. The target is ok_ex_gap of the set
// (no hard event and every budget inside the margin, with the stream gaps left out: shaping cannot change those).
// A lap recorded with the link's shaping on (lap.shaped) is refused.
bool suggest(const RigModel& rig, const Lap& lap, int lane_set, Suggestion& out, std::string& err,
             const Progress& progress = Progress(), const std::atomic<bool>* cancel = nullptr, int max_iter = 40);
// REVIEW R7: one setting for several laps. rigs[i] is lap i's rig (rig_for_lap; their shapes are ignored, rigs[0].shape is
// the start and rigs[0].margin the margin); every step replays every lap; the objective is the worst lap. The result is
// replayed on each lap and reported per lap (Suggestion::laps).
bool suggest_laps(const std::vector<RigModel>& rigs, const std::vector<const Lap*>& laps, int lane_set, Suggestion& out,
                  std::string& err, const Progress& progress = Progress(), const std::atomic<bool>* cancel = nullptr, int max_iter = 40);

// Report: report.json, report.md, events.csv, budgets.csv, blame.csv, maneuvers.csv and SVG graphs in dir.
// sug may be null; after (the confirming replay's analysis) is used with sug.
bool write_report(const std::string& dir, const Replay& r, const Analysis& a, const Suggestion* sug, const Analysis* after,
                  std::string& err, std::vector<std::string>* files = nullptr);
// The PSD helper (Welch, Hann, 50 % overlap); nfft a power of two.
void welch(const std::vector<float>& x, double fs, int nfft, std::vector<float>& f, std::vector<float>& p);

}  // namespace tune
