#pragma once
/*
 * Tuning wizard: the rig model (every parameter that shapes motion, from game telemetry to arm angle).
 * Inventory: the parameter list below. Each parameter carries a tag saying where its value
 * came from (READ-FROM-CODE default, app settings, a board reply, the run log, the owner-confirmed Pn file,
 * OWNER-STATED, ASSUMED, a user edit, MEASURED).
 *
 * Sources the model is filled from, in this order (each later one overrides):
 *   1. defaults below (the rig runner's g32 values and PARAMS.md; tagged per PARAMS.md);
 *   2. the app settings (stewart_settings.json "tune_rig", saved by the wizard);
 *   3. board query replies (GEAR: LIMIT: CUE: TUNE: TILT: LIVECFG: LIVE6CFG: GOV:) and the setup / run lines the app
 *      sent (MCA:preset:, COM:CUE, COM:TUNE, COM:TILT, COM:STREAM LIVE, COM:GOV, "EV open"), read from a lap's r14.log
 *      (apply_line); the same parser takes live replies. Nothing here opens a port or sends anything;
 *   4. the owner-confirmed drive Pn file (load_pn_file). Drive Pn are never written by the app.
 */
#include "MotionCueing.h"
#include "R14CueWash.h"   // build 43: the washout per axis (COM:CUEWASH)
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace tune {

enum class Tag : uint8_t { CODE = 0, APP, BOARD, LOG, PNFILE, OWNER, ASSUMED, USER, MEASURED };
const char* tag_name(Tag t);
bool tag_parse(const std::string& s, Tag& t);

// App axis order (the plugin's and COM:RAW's): surge sway heave roll pitch yaw.
extern const char* const kAxisName[6];
// Device (pose / IK) order: x y z roll pitch yaw; the cue stage swaps surge and sway (R14CueStage.h step()).
// dev_to_app[d]: the app axis of pose DOF d.
extern const int kDevToApp[6];

// The app-side per-axis shaping (the wizard's lever): gain then a 2nd-order low-pass (Q 0.707) per app axis,
// at the frame rate, before the app's sign/gain normalisation. Identity: gain 1, lp 0 (off).
struct AxisShape {
    float gain[6] = {1, 1, 1, 1, 1, 1};
    float lp_hz[6] = {0, 0, 0, 0, 0, 0};
    // Layered motion (owner 2026-12-05): each motion is split at split_hz into a slow layer and a detail layer; the slow layer
    // passes whole and detail[i] (0..1) of the detail layer is added back. split_hz 0 or detail 1: off (the signal as sent).
    float split_hz = 0.0f;
    float detail[6] = {1, 1, 1, 1, 1, 1};
    // The fastest the shaped signal may change, percent of full scale per second (0: no limit).
    float rate_max[6] = {0, 0, 0, 0, 0, 0};
    bool any() const;
    std::string text() const;   // "surge g1.00 lp off, ..." (one line)
    bool valid(int hz, std::string* why = nullptr) const;   // gain 0..1.5, lp 0 or 0.3 .. 0.4*hz
};

// One set of LIVE lane rules (COM:STREAM LIVE ... vmax w20 acc w100 stale; COM:LIVE6CFG css) and the ceilings
// the board checks them against (build 32: compile-time; build 33: COM:LIVECFG).
struct LaneSet {
    std::string name;
    int32_t vmax = 500000, w20 = 3800, acc = 3800, w100 = 3800, stale_ms = 50, css = 0;
    int32_t cap_w20 = 3900, cap_acc = 7800, cap_w100 = 3900;
    int32_t enabled = 1;      // lane set A (index 0) is off by default (500k is the only target)
};

// Which settings a lap is replayed with (REVIEW R2: the window and the CLI use the same rule, printed with every verdict).
//   MODEL     the rig model as it stands (defaults, app settings, Pn file, edits): today's rig (default);
//   RECORDED  the model with the lap's own r14.log settings lines on top ("as recorded"); values set by hand (tag USER)
//             are kept.
enum class LapSettings : uint8_t { MODEL = 0, RECORDED = 1 };
const char* lap_settings_name(LapSettings m);   // "model" | "as recorded"
bool lap_settings_parse(const std::string& s, LapSettings& m);

struct ParamRef {
    std::string key;      // "cue.gain", "shape.lp_hz" (arrays: count 6)
    const char* group;
    const char* label;
    const char* unit;
    char type;            // 'f' float, 'i' int32
    int count;            // 1 or 6
    void* p;
    Tag def_tag;
    const char* note;     // where it lives / its effect (PARAMS.md)
};

struct RigModel {
    // 2. App normalisation (r14_open sign/gain) and the wizard's shaping
    float sign[6] = {1, 1, 1, 1, 1, 1};
    float gain[6] = {1, 1, 1, 1, 1, 1};
    int32_t hold_ms = 100, stop_ms = 1500;
    AxisShape shape;
    // 3. Board cue stage (MCA:preset:, COM:CUE, COM:TILT)
    int32_t preset = 2;            // 0 off 1 gentle 2 moderate 3 aggressive 4 race_pro
    float cue_gain = 0.45f, lim_pct = 100.0f, in_lp_hz = 0.0f;
    int32_t hz = 100;
    // 3b. APP35, build 35: the board's per-axis input gain and low-pass (COM:CUEAX, R14CueStage.h CueAxes; app axis order).
    //     The ESP is the one cue engine: these are written to the board and kept in its NVS (the wizard's ESP cue page);
    //     the model replays them through the board's own CueStage. Unset (1000 / -1, the default) is build 33b exactly.
    int32_t cueax_gain_milli[6] = {1000, 1000, 1000, 1000, 1000, 1000};   // 0..2000; applied before the input low-pass
    int32_t cueax_lp_mhz[6] = {-1, -1, -1, -1, -1, -1};                   // -1 follow cue.in_lp_hz, 0 off, 500..20000
    r14::CueWash wash;   // build 43: the board's COM:CUEWASH override (unset: the preset's table, the replay as before)
    int32_t tilt_on = 0;           // 0: COM:TILT OFF (the preset's own tilt stays active)
    float tilt_k_surge = 0.07f, tilt_k_sway = 0.07f, tilt_lp_hz = 0.5f, tilt_rate_dps = 3.0f, tilt_max_deg = 4.0f, tilt_hp_hz = 0.0f;
    float tilt_fs_fwd = 1.0f, tilt_fs_back = 1.5f, tilt_fs_side = 1.5f;
    // 4. Board pose stage (COM:TUNE)
    int32_t pose_rate = 20000, pose_window = 10500;
    float pose_lp_hz = 40.0f, pose_lp_q = 0.707f;
    int32_t pose_interp = 1, pose_div = 8;
    // Build 44 (COM:CUEMODE): 0 per frame (the replay as before), 1 fixed tick at tick_hz (250 / 500): the cue on the board clock,
    // the pose stage every 4 ms with interpolation off (R14FixTick.h). Not a wizard search key.
    int32_t cue_mode = 0, tick_hz = 500;
    float slew_lin = 0, slew_ang = 0, lead = 0, lead_tau = 0;
    int32_t in_ms = 3000, out_ms = 3000, gap_ms = 100;
    float jump_lin = 50.0f, jump_ang = 0.5f;
    // 4b. Pose governor (build 34, COM:GOV; R14PoseGovernor.h). Between the pose stage and the IK: when the pose asked is
    //     more than the arms can do inside 500k pps (or travel), it does a portion of it, giving up axes in priority order
    //     (default heave first, then surge + sway, rotations last), so every arm still gets one real pose. OFF by default:
    //     the board boots with it off, and the model keeps it off until the owner turns it on.
    int32_t gov_on = 0;
    int32_t gov_use_pm = 950;      // share of a lane's step budget it plans to, per mille (0.95: the floor that keeps the lanes untouched)
    int32_t gov_rise = 25;         // fade-back: fastest rise of a fraction, 1/s (25: 0 -> 1 in 40 ms)
    int32_t gov_tau_ms = 30;       // return of the given-up pose, ms (never against the request's own motion)
    int32_t gov_groups[6] = {1, 1, 0, 2, 2, 2};   // give-up order per DEVICE axis x y z roll pitch yaw: 0 first, 2 last
    int32_t gov_edge_md = 500;     // travel planned to = the run window minus this, milli-degrees
    int32_t gov_vmax = 0;          // pulses/s it plans to; 0: lane set B's vmax (the LIVE run's, gov REVIEW F6)
    int32_t gov_per_us = 5500;     // the evaluation period the budget is sized from, us (0: nominal div x 500 us); FIX34
    int32_t gov_sim_div = 12;      // REPLAY ONLY: the evaluation divider while the governor is on (12 = 6 ms, the board's
                                   // MEASURED median period with it on, FIX34 section 1); 0: pose.div
    // 5. Geometry and scale (CONFIG?; the board's default geometry is ASSUMED on the rig)
    float geo_rd = 400.05f, geo_pd = 406.4f, geo_l1 = 184.15f, geo_l2 = 723.9f, geo_h = 648.134f, geo_theta_r = 10.0f, geo_theta_p = 30.0f;
    int32_t enc_ppr = 2500;
    float planetary = 50.0f, scale_margin = 0.90f;
    // 6. Board gear, travel limit, run window, divergence ceiling
    int32_t gear = 1;
    float limit_deg = 60.0f;
    int32_t win = 0;               // 0: the run's win = the lane limit (FIX32)
    int32_t div_max = -1;          // -1: the board's default at the gear (div_default)
    // 7. Lane rules: two sets shown side by side
    LaneSet lanes[2];              // [0] A: as recorded / build 32 (190k rule), a comparison, off by default; [1] B: the 500k target
    // 8. Drive AASD-15A (read-only design values or the owner-confirmed file; never written)
    int32_t pn098 = 1, pn102 = 1, pn051 = 3000, pn109 = 2;
    float pn110 = 50, pn111 = 20, pn112 = 10;
    int32_t pn113 = 0;
    float pn114 = 5;
    int32_t pn115 = 100, pn103 = 20;
    float kp_assumed = 60.0f;      // position loop 1/s (ASSUMED; Pn115 is in % with no absolute unit)
    // MEASURED axis scale when a CUE: reply was read (0: not read); the model computes its own from the geometry.
    float meas_scale_lin = 0, meas_scale_ang = 0;
    // 9. Analysis settings
    float margin = 0.10f, band_lo = 1.0f, band_hi = 5.0f;
    float man_kerb = 6.0f, man_brake = 25.0f, man_turnin = 120.0f, man_corner = 30.0f, man_accel = 15.0f;
    // REVIEW R5: a stream gap is an index skip of at least gap_frames frames (or a repeated index, or 30 ms or more
    // between frames). 2: a single skipped frame is the cadence of a game running under 100 Hz (L2, P10: one step in
    // three skips one) and the cue stage interpolates it; it is counted, not treated as a gap.
    int32_t gap_frames = 2;

    std::map<std::string, Tag> tags;   // the tag of every parameter set from a source; others take def_tag
    std::string pn_file, pn_file_date, pn_file_source;   // the owner-confirmed Pn file in force
    std::string pn_file_warn;          // REVIEW R9: e.g. a Pn listed for fewer than six drives (applied to all six, flagged)
    std::string settings_src = "model (today's rig)";   // REVIEW R2: which lap settings this rig carries (rig_for_lap)
    std::string log_shape;             // REVIEW R1: the EV shape of the run in the last applied r14.log ("" none / identity)
    std::vector<std::string> notes;    // what each fill step did (shown in the wizard and the report)

    RigModel();
    std::vector<ParamRef> params();
    Tag tag(const std::string& key) const;
    void set_tag(const std::string& key, Tag t) { tags[key] = t; }
    // "cue.gain=0.45", "shape.lp_hz[2]=3", "shape.gain=0.8" (all six). False and err on a bad key or value.
    bool set(const std::string& assign, Tag t, std::string& err);
    std::string get(const std::string& key);

    // Derived
    double ppd() const;            // pulses per arm degree at the gear (and Pn098/Pn102 must agree)
    int32_t limit_counts() const;  // r14limit::counts(limit, gear)
    int32_t win_counts() const;
    int32_t div_counts() const;    // the divergence ceiling of the run, pulses
    double motor_rpm_per_pps() const;   // motor rpm for one pulse per second (Pn098/Pn102, 10000 counts a turn)
    // Governor (4b): the vmax it plans to (gov_vmax, or lane set B's), its bounds as the board's COM:GOV parser and
    // GovTune::valid() take them (false and why: the board would refuse the line), its six-digit groups and one line.
    int32_t gov_vmax_eff() const { return gov_vmax > 0 ? gov_vmax : lanes[1].vmax; }
    bool gov_valid(std::string* why = nullptr) const;
    std::string gov_groups_text() const;   // "110222"
    std::string gov_text() const;          // "on, heave first then surge+sway, rotations last; use 0.950 rise 25/s ..."

    // Fill from one line of a board reply or of an r14.log ("<t> RX GEAR:...", "<t> TX COM:CUE ...", "<t> EV open ...",
    // or the bare reply). Returns true when the line set something.
    bool apply_line(const std::string& line, Tag t);
    // Every line of an r14.log (the lap's own settings in force). Returns how many lines set something.
    int apply_log(const std::string& path);
    // The owner-confirmed drive Pn file (JSON). Refused unless "confirmed": true; values per drive M0-M5 must agree
    // (the model has one drive model for all six). err says why it was refused; a refused file changes nothing (R9).
    // A Pn listed for fewer than the six drives is applied to all six and flagged in pn_file_warn and the notes.
    bool load_pn_file(const std::string& path, std::string& err);

    // JSON (the "tune_rig" object of stewart_settings.json, or a file of its own).
    std::string to_json() const;
    bool from_json(const std::string& text, std::string& err);
    bool save_file(const std::string& path, std::string& err) const;
    bool load_file(const std::string& path, std::string& err);
};

// The lap: frames of game telemetry in percent (app order), with the frame index n of the stream (10 ms steps).
struct Frame { uint32_t n; int64_t t_us; float pct[6]; };
struct Lap {
    std::string name, path, kind;   // kind: raw | capture
    std::vector<Frame> fr;
    bool app_applied = false;       // raw r14.log: the values are COM:RAW (after the run's sign/gain)
    // REVIEW R8: an r14.log may hold several arms; one arm's COM:RAW lines are taken (arm; arms lists every arm id seen).
    uint32_t arm = 0;
    std::vector<uint32_t> arms;
    // REVIEW R1: the run was recorded with the link's per-axis shaping on (its "EV shape ..." line): the COM:RAW values are
    // already shaped. The replay does not shape them again (Replay::shape_skipped) and a suggestion refuses such a lap.
    std::string shaped;
    double seconds() const { return fr.size() < 2 ? 0.0 : double(fr.back().t_us - fr.front().t_us) * 1e-6; }
};
// raw:   an r14.log; its COM:RAW lines (the exact board input). capture: a lap the wizard recorded (an r14.log
//        with "EV capture app_applied=0": plugin output before the app's sign/gain).
// from/to: frame indices (0-based, to < 0: the end). arm: the arm id of an r14.log to take (-1: the first in the file).
bool load_lap(const std::string& path, const RigModel& rig, Lap& lap, std::string& err, long from = 0, long to = -1, long arm = -1);

// REVIEW R2: the rig a lap is replayed with: base (MODEL), or base with the lap's r14.log settings on top (RECORDED), the
// values tagged USER in base kept. rig.settings_src says which, with the number of log lines; it goes with every verdict.
RigModel rig_for_lap(const RigModel& base, const Lap& lap, LapSettings m);

// Per-axis shaping that steps on the frame index n, as the board's cue stage does (R14CueStage.h feed()):
// a skip of up to 10 frames is interpolated, more (or the first frame) primes the filters at the frame.
// The same class runs in the model and in the R14 link, so the model replays what the link sends.
class AxisShaper {
public:
    void start(const AxisShape& s, int hz);
    // out = gain * LP(in), app order. Returns false (and out = in * gain) when not started.
    void feed(uint32_t n, const float in[6], float out[6]);
    const AxisShape& shape() const { return m_s; }
private:
    AxisShape m_s;
    BiquadFilter m_f[6] = {};   // stewart-core biquad (the firmware's filter code)
    BiquadFilter m_split[6] = {};   // the layer split (low-pass at split_hz)
    float m_prev[6] = {}, m_out[6] = {}, m_lim[6] = {};
    float m_dt = 0.01f; bool m_lim_have = false;
    float one(int i, float x);   // one filter step of motion i
    uint32_t m_last = 0;
    bool m_have = false, m_on = false;
    void prime(const float x[6]);
};

// Live capture of the plugin stream for the wizard (the stream thread pushes, the UI drains). One atomic load
// per sample while not capturing.
struct CaptureSample { uint64_t seq; bool has_src; bool resync; uint64_t src_us; float pct[6]; double t_host_s; };
void capture_push(const CaptureSample& s);
void capture_start();
void capture_stop();
bool capture_active();
size_t capture_count();
// Writes the captured samples as an r14.log-style lap (frame index as the link makes it, values before the app's
// sign/gain) and clears the buffer. False and err when nothing was captured or the file cannot be written.
bool capture_save(const std::string& path, std::string& err);

}  // namespace tune
