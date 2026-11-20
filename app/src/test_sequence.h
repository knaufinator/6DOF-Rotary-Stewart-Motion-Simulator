#pragma once
/*
 * Test Sequences: bring-up motion sequences for the R14 commissioning firmware.
 *
 * This unit holds everything that is not drawing and not a serial port: the step
 * list, the limits, the firmware reply parser and the state machine
 *
 *   idle -> preflight -> tuning -> field on -> referencing -> arming -> settling
 *        (-> phase-frame check, COM_CONFIG rev 7 and newer) -> ramp in -> hold -> ramp out -> returning -> verifying -> disarming
 *        -> stop -> field off -> (pause -> next step) | done
 *
 * plus the single-motor direction check, the recovery move after a stopped run and
 * the re-declaration of home. A step is either a heave sine (amplitude, frequency,
 * hold) or a baked run (a pose track computed before the run, see baked_run.h).
 * The unit is time-injected (tick(now), onLine(line, now)) and talks through a send
 * callback, so it runs unchanged against a fake firmware in
 * app/tests/test_test_sequence.cpp.
 *
 * Protocol and limits follow controller/tools/r14_pose_run.py and
 * r14_track_run.py (the tools the 2026-11-18 heave ladder was run with) and
 * controller/include/R14CommissionModel.h.
 *
 * No ImGui, no Win32, no app.h in here.
 */

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace tseq {

// Fixed limits (same numbers as the Python tools / firmware)
constexpr double kPulsesPerDeg   = 694.4445;  // AASD-15A pulses per arm degree
constexpr double kAmpMaxDeg      = 10.0;      // prescribed travel about the reference
constexpr int    kWindowMax      = 7000;      // pulses; led target included (firmware clamp)
constexpr int    kRateMaxPps     = 200000;    // per-axis pulse rate ceiling
constexpr int    kPadTolerance   = 64;        // firmware kTrackPadTolerance (TRACK_PAD_MISMATCH above)
constexpr int    kPadSettle      = 16;        // pad may differ this much at the end of a TRACK move
constexpr int    kTrackWindow    = 10500;     // firmware kTrackWindow
constexpr int    kTrackStepMax   = 330;       // host cap per 20 ms TRACK target
constexpr int    kTrackIntervalMs = 40;       // each TRACK target is approached over 40 ms
constexpr double kTrackStreamS   = 0.020;
constexpr int    kDirInvertExpected = 42;     // motors 1,3,5 inverted in the step engine
constexpr int    kConfigRevRequired = 5;
constexpr int    kConfigRevFrame    = 7;      // COM:ENGF? (phase frame of the step engine) from this rev
// Jump limit of the rev 10 pose stage per packet: firmware default and upper bound.
constexpr long   kJumpUmDefault = 2000, kJumpUradDefault = 20000, kJumpUmMax = 50000, kJumpUradMax = 500000;
constexpr int    kConfigRevRamp     = 10;     // first rev that may announce the engagement (engage=1)
constexpr int    kPollEntryDefault  = 20;     // COM:ENGMODE 1 <entry>, as on the bench (lap.sh)
constexpr int    kPollEntryMax      = 479;    // firmware bound of <entry>
constexpr double kHzMin = 0.05, kHzMax = 5.0;
constexpr double kHoldMinS = 1.0, kHoldMaxS = 120.0;
constexpr double kDirCheckMaxDeg = 2.0;
constexpr double kIkTableReachUm = 45000.0;   // a sine amplitude must map inside this heave
constexpr int    kPoseLinMaxUm   = 200000;    // COM:POSE x y z bound
constexpr int    kPoseRotMaxUrad = 700000;    // COM:POSE rx ry rz bound
constexpr int    kIkCheckTolerance = 3;       // counts the app IK may differ from COM:IK?
constexpr double kBakedMaxS = 600.0;

// Sequence definition
enum class Source { Sine, Baked };

// Pose stream of a baked run, computed and limit-checked before the run.
struct PoseTrack {
    struct Probe { int32_t pose[6]; int32_t counts[6]; };
    double rate_hz = 100.0;
    std::vector<int32_t> pose;     // 6 per sample: x y z (um), rx ry rz (urad), COM:POSE order
    std::vector<float>   counts;   // 6 per sample: counts about home from the app IK
    double peak_counts[6] = {0, 0, 0, 0, 0, 0};   // largest |count| per axis
    double peak_pps[6]    = {0, 0, 0, 0, 0, 0};   // largest |d count / dt| per axis
    double led_peak[6]    = {0, 0, 0, 0, 0, 0};   // largest |count + lead * d count / dt| per axis
    double scale = 1.0;            // global factor applied to the source poses
    double fade_s = 1.0;
    double lead_s = 0.028;         // lead time led_peak was computed with
    std::vector<Probe> probes;     // poses to compare with the firmware IK before the run
    std::string label;
    size_t frames() const { return pose.size() / 6; }
    double duration() const { return frames() > 1 ? double(frames() - 1) / rate_hz : 0.0; }
};

struct Step {
    Source source = Source::Sine;
    double amp_deg = 2.0;    // sine
    double hz      = 0.5;    // sine
    double hold_s  = 6.0;    // sine
    bool   lead    = true;   // tune A lead (24 ms / 4 ms) on or off
    std::shared_ptr<const PoseTrack> track;   // baked
    std::string label;       // free text for the results table
};

// Filter/rate settings sent with COM:TUNE. Defaults are "tune A" of 2026-11-18.
struct Tune {
    int    rate        = 200000;
    double lp_hz       = 40.0;
    double lp_q        = 0.707;
    bool   interp      = true;
    int    div         = 2;
    double slew_mm_s   = 0.0;
    double lead_ms     = 24.0;
    double lead_tau_ms = 4.0;
    int    interval_ms = 15;   // COM:POSE interval
    int    stream_ms   = 10;   // host pose period
    double ramp_cycles = 2.0;  // raised-cosine in/out of a sine, in periods
};

struct StepCheck {
    bool        ok = false;
    int         amp_pulses = 0;  // largest commanded count on a selected axis
    int         window = 0;      // pulses the led target needs
    double      peak_pps = 0.0;  // per-axis peak pulse rate
    double      ramp_s = 0.0;
    double      duration_s = 0.0;
    std::string why;             // empty when ok
};

StepCheck   checkStep(const Step& s, const Tune& t, int mask = 1);
std::string tuneCommand(const Step& s, const Tune& t, int window);
// Largest amplitude (deg, rounded down to 0.1) that passes checkStep at this hz/lead.
double      maxAmplitudeDeg(double hz, bool lead, const Tune& t);

struct MaskCheck { bool ok = false; std::string why; };
// A sequence needs axis 0 in the mask (status and pad counter are axis 0);
// anything beyond motor 0 needs the operator at the machine.
MaskCheck checkSequenceMask(int mask, bool operator_present);
MaskCheck checkDirectionMotor(int motor, bool operator_present);
int       maskCount(int mask);
std::string maskText(int mask);   // "0+5", "all six", ...
// Pad residual accepted as a warning at the end of a step: 64 with more than two
// axes (known six-axis pulse drift of firmware rev 5), 0 otherwise.
int       defaultResidualTolerance(int mask);

std::vector<Step> presetHeaveRampUp();    // 2 -> 5 -> 7.5 -> 10 deg at 0.5 Hz
std::vector<Step> presetLargerFaster();   // long holds at full travel, then a frequency ladder
// Filter settings of the lap as it ran on the bench (lap.sh, 2026-11-19): rate 200000,
// low-pass 40 Hz, interpolation on, lead off, pose interval 15 ms, host period 10 ms.
// The steps of such a run come from baked::bakedLadder() with baked::lapAsProvenRequest().
Tune presetLapAsProvenTune();

// Pulses versus seconds: raised-cosine in, constant amplitude, raised-cosine out.
double sineProfile(double t, double amp_pulses, double hz, double ramp_s, double hold_s);
// Smooth one-way move by `counts`.
double shiftProfile(double t, double counts, double seconds);
// Up, hold, back down (direction check).
double bumpProfile(double t, double counts, double rise_s, double hold_s);

// Firmware replies
using Fields = std::map<std::string, std::string>;
// "COM:state=4 ready=1 ..." / "COM_CONFIG:rev=5,axis_mask=1,..." -> key/value pairs.
Fields parseFields(const std::string& line);
bool   fieldInt(const Fields& f, const char* key, long long& out);

struct Status {
    bool valid = false;
    int  state = 0, ready = 0, ref = 0, mask = 0, raw_estop = 0;
    uint32_t token = 0, arm_id = 0;
    long pos = 0, target = 0, pad = 0, goal = 0, span = 0, perr = 0;
    // Rev 10 tail, -1 when the board does not report it: engagement state of the pose stage
    // (0 PARKED 1 RAMP_IN 2 RUN 3 RAMP_OUT 4 BRAKE), its stream counters, and whether the
    // board holds away from the reference with exact counts.
    int  eng = -1, away = -1, exact = -1;
    long gaps = -1, jumps = -1, rejoins = -1;
    std::string reason;
    double rx_time = 0.0;
};
bool parseStatus(const std::string& line, Status& out);
const char* stateName(int state);

struct Board {
    bool valid = false;
    std::string alarms;         // "0x00" when no drive alarm
    int pulse_enable = -1, torque_q_all = -1, field_good_local = -1, field_fault = -1, vcc5_mv = 0;
    double rx_time = 0.0;
};
bool parseBoard(const std::string& line, Board& out);

// What the board says about itself in COM_CONFIG. The one switch between the legacy
// stop behaviour (rev 5..9: every stop drops the reference) and the engagement of rev 10
// ("engage=1,in_ms=..,out_ms=..,gap_ms=..": the pose stage eases in and out, a stream gap
// or jump eases home, a stop keeps the counts): read from the board at every preflight,
// never from a setting. Keys this app does not know are ignored; an engage key on a rev
// below kConfigRevRamp is ignored too.
struct FirmwareCaps {
    bool valid = false;
    int  rev = 0;
    bool engine_stats = false;     // COM:ENG? (rev 5)
    bool frame = false;            // COM:ENGF? (rev 7)
    bool ramp = false;             // rev >= kConfigRevRamp and engage=1
    int  ramp_in_ms = 0, ramp_out_ms = 0;   // in_ms / out_ms
    int  gap_ms = 0;               // a pose stream silent this long eases home
    bool gap_hold = false;         // gap_ms announced: the firmware handles a stream gap
    bool estop_keeps_count = false;
    int  heartbeat_ms = 0;
    long track_window = 0, pose_rate_max = 0, track_mask_max = 0;
    bool legacy() const { return !ramp; }
};
bool parseFirmwareCaps(const std::string& config_line, FirmwareCaps& out);

// COM:ENGMODE reply (who runs the step engine: 0 interrupt, 1 poll task).
struct EngMode {
    bool valid = false;
    int  ok = 0, mode = -1, entry = -1;
    long deadman = 0, flash_ops = 0, tv_fail = 0, ipc = 0;
    std::string line;              // the full reply, for the log
};
bool parseEngMode(const std::string& line, EngMode& out);

// COM:ENGF? reply (phase frame of the step engine). The count is trustworthy while
// locked = 1 and write_unsure = 0.
struct EngFrame {
    bool valid = false;
    int  locked = -1;
    long write_unsure = 0, write_slow = 0, late_min = 0, late_max = 0;
};
bool parseEngFrame(const std::string& line, EngFrame& out);

struct Engine {
    bool valid = false;
    uint32_t isr = 0, cyc = 0, max = 0, gap_min = 0, resync = 0, skip_max = 0,
             guard_cap = 0, period = 0, dir_invert = 0, booked = 0;
    double rx_time = 0.0;
};
bool parseEngine(const std::string& line, Engine& out);

// Heave (um) against axis-0 counts from the firmware IK (COM:IK? 0 0 z 0 0 0).
class HeaveTable {
public:
    void clear() { z_.clear(); c_.clear(); }
    void add(double z_um, double counts) { z_.push_back(z_um); c_.push_back(counts); }
    size_t size() const { return z_.size(); }
    bool valid(std::string* why = nullptr) const;           // monotonic, zero at the centre
    bool heaveForCount(double counts, double& z_um) const;  // false outside the table
private:
    std::vector<double> z_, c_;
};

// Results
enum class Verdict { None, Pass, PassWarn, PadResidual, Stopped, Fault, Aborted };
const char* verdictName(Verdict v);
inline bool verdictPassed(Verdict v) { return v == Verdict::Pass || v == Verdict::PassWarn; }

struct StepResult {
    int     index = 0;           // 0-based row of the sequence
    Step    step;
    int     mask = 1;
    int     amp_pulses = 0, window = 0;
    Verdict verdict = Verdict::None;
    std::string reason;          // stop / fault / abort reason or warning, empty on a clean pass
    long    peak_pos = 0, peak_neg = 0;   // measured axis-0 count extremes
    long    max_perr = 0;        // largest perr seen (firmware faults above 64)
    long    max_pad_dev = 0;     // largest |pad - pos| seen
    bool    residual_valid = false;
    long    pad_residual = 0;    // pad - pos back at the reference
    long    final_pos = 0;       // axis-0 count when the step ended
    // Tracking error of axis 0 over the motion: firmware pos against firmware target,
    // and firmware pos against the count the app commanded at that instant.
    int     trk_n = 0;
    double  trk_mean = 0.0, trk_rms = 0.0, trk_max = 0.0;
    double  cmd_rms = 0.0, cmd_max = 0.0;
    bool    engine_valid = false;
    uint32_t isr_max = 0, period = 0, gap_min = 0, guard_cap = 0, resync = 0, skip_max = 0;
    bool    pose_valid = false;
    long    pose_clamp = 0, pose_sat = 0, pose_lim = 0, ik_max_us = 0;
    // The firmware reshaped the motion: window clamp, servo limit, or (baked run only,
    // which is scaled to fit) the rate cap. Same rule as r14_pose_run.py.
    bool    not_clean = false;
    bool    poll_mode = false;        // the engine was confirmed in poll mode for this step
    int     residual_tolerance = 0;   // pad residual that counted as a warning for this step
    // Phase frame of the step engine (COM:ENGF?, rev 7 and newer): just before the
    // motion and after it.
    bool    frame_start_valid = false, frame_end_valid = false;
    int     frame_locked_start = -1, frame_locked_end = -1;
    long    frame_write_unsure = 0, frame_late_min = 0, frame_late_max = 0;
    bool    count_untrusted = false;  // frame not locked or write_unsure != 0 after the motion
    std::string alarms;          // drive alarm byte at the end of the motion
    int     torque = -1, pulse_enable = -1;
    int     status_samples = 0, poses_sent = 0;
    double  status_gap_max_s = 0.0;
    double  duration_s = 0.0;
    std::string utc;             // stamped by the driver when the result appears
    // Pose stage engagement counters at the end of the motion (rev 10). Any non-zero value
    // means the stream was not continuous: not clean and not a pass.
    bool    engage_valid = false;
    long    pose_gaps = 0, pose_jumps = 0, pose_rejoins = 0;
    // The link this result was measured on, stamped by the driver with utc.
    std::string port, fingerprint;
    bool    sim = false;         // simulated board: not a hardware result
};

struct Sample {       // one COM:STATUS reply during motion
    int    step = 0;
    double t = 0.0;   // seconds from the start of the motion of this step
    double cmd = 0.0; // commanded axis-0 count at t (before the firmware filter)
    long   pos = 0, target = 0, pad = 0, perr = 0, span = 0;
    int    state = 0;
};

enum class DirAnswer { Unknown, Rose, Dropped, NoMove };
const char* dirAnswerName(DirAnswer a);
struct DirResult {
    DirAnswer answer = DirAnswer::Unknown;
    bool   moved = false;      // the firmware completed the bump
    int    counts = 0;
    long   peak = 0;           // axis-0 count (motor 0) or span (motors 1-5)
    std::string note;
};

struct Check { std::string name; bool ok = false; std::string detail; };

// One recovery move: the axes in `mask` are `counts` away from the reference and
// are brought back together. After a stopped heave all selected axes share one
// count; after a stopped baked run each axis has its own (see docs).
struct RecoverMove { int mask = 1; long counts = 0; bool estimated = false; };

enum class Op { None, Preflight, Sequence, DirectionCheck, Recover, DeclareHome };
enum class Phase {
    Idle,
    PfIdentity, PfFixture, PfStatus, PfBoard, PfIkTable, PfIkHeave, PfIkPose, PfEngine, PfEngMode,
    Tuning, TuneVerify, FieldOn, Referencing, Arming, Settling,
    RampIn, Hold, RampOut, Returning, Verifying, Disarming, Stopping, FieldOff, Pausing,
    TrackMove, TrackSettle,
    AbortStop,
    Engaging,   // rev 10: zero poses until the pose stage has eased in (eng = RUN)
    Parking,    // rev 10: COM:PARK sent or the firmware parks by itself; wait for OFF at the reference
};
const char* opName(Op op);
const char* phaseName(Phase p);

struct SequenceConfig {
    std::vector<Step> steps;
    Tune   tune;
    int    mask = 1;
    bool   operator_present = false;
    int    first_step = 0;          // start at this row (repeat runs)
    double pause_s = 3.0;           // between a passed step and the next
    bool   auto_advance = true;     // false: one step, then stop
    // Pad residual accepted as a warning; -1 = default: 0 in poll mode (any residual is
    // not a pass), otherwise the default for the mask.
    int    residual_tolerance = -1;
    std::string expected_fingerprint;   // empty: any board
    // Poll mode of the step engine, as every count-exact bench run used it: the preflight
    // sends "COM:ENGMODE 1 <poll_entry>" (nothing else; frame source 1 is the firmware
    // default) and requires ok=1 mode=1 entry=<poll_entry>. A refusal fails the preflight.
    // The mode stays in force on the board until its next reset.
    bool   poll_mode = true;
    int    poll_entry = kPollEntryDefault;
};

struct DirConfig {
    int    motor = 0;
    double deg = 1.0;             // small positive move
    double rise_s = 1.5, hold_s = 2.0;
    bool   operator_present = false;
    bool   poll_mode = true;      // as SequenceConfig
    int    poll_entry = kPollEntryDefault;
};

struct Snapshot {
    Op     op = Op::None;
    Phase  phase = Phase::Idle;
    std::string message;          // last outcome / reason, for the status line
    std::string last_stop_reason; // reason of the last stop, fault or abort
    int    mask = 1;
    int    step_index = -1, step_count = 0;
    Source step_source = Source::Sine;
    double step_elapsed = 0.0, step_total = 0.0;   // motion time of the current step
    double seq_elapsed = 0.0, seq_total = 0.0;     // motion time over the whole sequence
    double phase_elapsed = 0.0;
    // Last command sent to the firmware (zero when nothing is commanded).
    double cmd_counts = 0.0;         // axis 0
    double cmd_time = 0.0;           // when it was sent (same clock as tick())
    long   cmd_pose[6] = {0, 0, 0, 0, 0, 0};          // um / urad as sent in COM:POSE
    double cmd_axis_counts[6] = {0, 0, 0, 0, 0, 0};   // counts per axis, 0 outside the mask
    Status status; Board board; Engine engine;
    double status_age = 1e9;      // seconds since the last COM:STATUS reply
    long   live_peak_pos = 0, live_peak_neg = 0, live_max_perr = 0;
    uint32_t live_isr_max = 0, live_guard_cap = 0, live_resync = 0;
    std::string fingerprint, version_line, config_line, fixture_line;
    FirmwareCaps caps;            // from COM_CONFIG at the last preflight
    EngMode eng_mode;             // last COM:ENGMODE reply
    bool   poll_mode = false;     // the last preflight confirmed poll mode
    bool   preflight_done = false, preflight_ok = false;
    std::vector<Check> checks;
    std::vector<StepResult> results;
    DirResult dir[6];
    int    dir_pending = -1;      // motor whose direction answer is awaited
    bool   recover_needed = false;
    long   recover_counts = 0;    // axis 0
    int    recover_mask = 1;
    std::vector<RecoverMove> recover_plan;
    std::string recover_note;
    bool   home_confirm_pending = false;   // recovery move done: operator confirms home
    int    home_confirm_mask = 1;
    uint64_t generation = 0;      // bumps when the sample buffer restarts
    size_t sample_count = 0;
};

// What a stop left behind for the next operation. The driver keeps it across a
// reconnect and an app restart for a real port.
struct RecoveryState {
    bool needed = false;
    long counts = 0, expect_pos = 0;
    int  mask = 1;
    std::vector<RecoverMove> plan;
    std::string note;
    bool home_confirm_pending = false;
    int  home_confirm_mask = 1;
    bool any() const { return needed || home_confirm_pending; }
};
bool operator==(const RecoveryState& a, const RecoveryState& b);
std::string recoveryStateText(const RecoveryState& r);            // one line, for the state file
bool parseRecoveryState(const std::string& text, RecoveryState& out);
// "pos=1,2,3,4,5,6" in a COM:HELD / AXES: line.
bool parseSix(const std::string& line, const char* key, long out[6]);

class Sequencer {
public:
    using Send = std::function<void(const std::string&)>;
    explicit Sequencer(Send send);

    // Token source; the default is std::random_device. Tests inject a fixed one.
    void setTokenSource(std::function<uint32_t()> f) { token_source_ = std::move(f); }
    // Idle polling of COM:STATUS / R14:STATUS / COM:ENG? for the live readback.
    void setMonitor(bool on) { monitor_ = on; }
    // Poll mode for the operations that carry no configuration of their own (recovery).
    // Preflight, sequence and direction check set it from their configuration.
    void setPollMode(bool on, int entry = kPollEntryDefault) { poll_want_ = on; poll_entry_ = entry; }
    bool monitor() const { return monitor_; }

    bool active() const { return op_ != Op::None; }
    Op op() const { return op_; }
    Phase phase() const { return phase_; }
    // True from ARM until the firmware is known to be stopped.
    bool motionPossible() const;

    // Each start returns false and fills `why` when refused; nothing is sent then.
    bool startPreflight(const SequenceConfig& cfg, double now, std::string* why = nullptr);
    bool startSequence(const SequenceConfig& cfg, double now, std::string* why = nullptr);
    bool startDirectionCheck(const DirConfig& cfg, double now, std::string* why = nullptr);
    // Recovery after a stopped run. `plan` empty: use the plan recorded at the stop.
    bool startRecover(int mask, const std::vector<RecoverMove>& plan, bool operator_present, double now,
                      std::string* why = nullptr);
    bool startDeclareHome(int mask, bool operator_confirms_home, double now, std::string* why = nullptr);

    // Operator stop. Always sends COM:STOP at once, in every state.
    void stop(double now, const char* why = "OPERATOR_STOP");
    // The link went away: no command can reach the board (the firmware heartbeat stops it).
    void linkLost(double now);

    void answerDirection(int motor, DirAnswer a);
    void dismissHomeConfirm() { home_confirm_pending_ = false; }
    void clearResults();
    RecoveryState recoveryState() const;
    void restoreRecoveryState(const RecoveryState& r);
    // Another board or port: nothing learned from the previous link counts any more
    // (preflight, capabilities, identity, recovery plan, home confirmation, direction
    // answers). The results stay: each carries the link it was measured on.
    void resetForNewLink(double now);

    // True when the line was a reply to the sequencer (do not pass it on to the app).
    bool onLine(const std::string& line, double now);
    void tick(double now);

    Snapshot snapshot(double now, bool with_results = true) const;
    // Samples [from, size) of the current generation.
    void copySamples(size_t from, std::vector<Sample>& out) const;
    const std::vector<Sample>& samples() const { return samples_; }
    const std::vector<StepResult>& results() const { return results_; }
    std::vector<StepResult>& mutableResults() { return results_; }
    const std::vector<std::string>& events() const { return events_; }
    const DirResult* directionResults() const { return dir_; }

    // True for replies the sequencer polls for itself (kept out of the app console).
    static bool isPolledReply(const std::string& line);

private:
    enum class PfLevel { Full, Light };
    void send(const std::string& cmd, double now, bool log = true);
    void event(double now, const std::string& text);
    void enter(Phase p, double now);
    void beginPreflight(PfLevel level, double now);
    void preflightNext(double now);
    void preflightDone(double now);
    void failCheck(const std::string& name, const std::string& detail, double now);
    void passCheck(const std::string& name, const std::string& detail);
    void beginStep(int index, double now);
    void beginArmCycle(double now);
    void beginMotion(double now);
    void finishStep(double now);
    void finishOp(double now, const std::string& message);
    void abort(double now, Verdict v, const std::string& reason);
    void finalizeAbort(double now);
    void closeStepResult(Verdict v, const std::string& reason);
    void onStatus(const Status& s, double now);
    void onBoard(double now);
    void onEngine(const Engine& e, double now);
    void onAccept(int kind, const Fields& f, double now);
    void onReject(int kind, const std::string& line, double now);
    void onAskReply(const std::string& line, double now);
    void ask(const std::string& cmd, const std::string& prefix, double now, double timeout = 1.0, int tries = 3);
    void streamTick(double now);
    void trackTick(double now);
    void beginTrackMove(double now);
    void afterStopped(double now);
    void planRecovery(double now);
    void keepRecoveryRemainder(bool have_status);
    void engageTick(double now);
    void startProfile(double now);
    void beginPark(double now, const std::string& reason);
    void finishPark(double now);
    void maxPoseStep(long& um, long& urad);
    void verifyNext(double now);
    void abortNoSend(double now, Verdict v, const std::string& reason);
    void sendReference(double now);
    int  refMask() const;
    void poseAt(double t, long pose[6], double counts[6], bool& ok);
    void sendPose(const long pose[6], double now);
    void setCommanded(const long pose[6], const double counts[6], double now);
    void clearCommanded(double now);
    uint32_t newToken();
    bool streamPhase() const;
    int  residualTolerance() const;
    void leaveSettling(double now);

    Send send_;
    std::function<uint32_t()> token_source_;
    bool monitor_ = false;

    Op    op_ = Op::None;
    Phase phase_ = Phase::Idle;
    double phase_t0_ = 0.0;
    int    sub_ = 0;
    std::string message_, last_stop_reason_;

    // preflight
    PfLevel pf_level_ = PfLevel::Full;
    bool pf_got_config_ = false;
    int  pf_ik_index_ = 0;
    bool preflight_done_ = false, preflight_ok_ = false;
    std::vector<Check> checks_;
    std::string fingerprint_, version_line_, config_line_, fixture_line_;
    HeaveTable table_;
    std::vector<PoseTrack::Probe> pf_probes_;
    FirmwareCaps caps_;
    EngMode eng_mode_;
    bool poll_want_ = true;        // poll mode asked for by the last configuration
    int  poll_entry_ = kPollEntryDefault;
    bool poll_active_ = false;     // confirmed by the board at the last preflight
    long frame_unsure_start_ = 0;  // write_unsure of COM:ENGF? just before the motion

    // pending question
    bool ask_pending_ = false;
    std::string ask_cmd_, ask_prefix_;
    double ask_deadline_ = 0.0, ask_timeout_ = 1.0;
    int ask_tries_left_ = 0;

    // run
    SequenceConfig cfg_;
    DirConfig dir_cfg_;
    int    mask_ = 1;
    int    step_ = -1;
    StepCheck step_check_;
    uint32_t token_ = 0, arm_id_ = 0;
    bool   keep_ = false;
    double last_keep_ = 0.0;
    double next_status_ = 0.0, next_board_ = 0.0, next_engine_ = 0.0, next_stream_ = 0.0;
    double motion_t0_ = 0.0;
    double cmd_counts_ = 0.0, cmd_time_ = 0.0;
    long   cmd_pose_[6] = {0, 0, 0, 0, 0, 0};
    double cmd_axis_counts_[6] = {0, 0, 0, 0, 0, 0};
    bool   tracking_seen_ = false;
    double last_stop_ = 0.0;
    int    abort_stops_ = 0;
    Verdict abort_verdict_ = Verdict::None;
    std::string abort_reason_;
    bool   field_on_ = false;
    bool   armed_ = false;
    // TRACK moves (direction check, recovery)
    long   track_sent_ = 0, track_final_ = 0;
    double track_duration_ = 0.0;
    long   track_peak_ = 0;
    std::vector<RecoverMove> rec_plan_;
    size_t rec_i_ = 0;
    int    rec_stage_ = 0;          // 0 zero every counter, 1 move, 2 zero again
    bool   rec_check_pos_ = false;
    long   recover_expect_pos_ = 0;
    double armed_t0_ = 0.0;
    double cond_t0_ = -1.0;
    long   abort_want_[6] = {0, 0, 0, 0, 0, 0};
    bool   abort_want_valid_ = false;
    // Rev 10: the six counts and their uncertainty from COM:AXES? after a stop.
    long   abort_axes_[6] = {0, 0, 0, 0, 0, 0}, abort_unc_[6] = {0, 0, 0, 0, 0, 0};
    bool   abort_axes_valid_ = false;
    long   tune_tail_[5] = {0, 0, 0, 0, 0};   // in_ms out_ms gap_ms jump_um jump_urad sent with COM:TUNE (rev 10)
    std::string park_reason_;
    Phase  abort_from_ = Phase::Idle;
    struct Hist { double t; double c[6]; };
    std::vector<Hist> hist_;       // last commanded counts, for the recovery estimate

    Status status_; Board board_; Engine engine_;
    Engine eng_first_; bool eng_first_valid_ = false; bool eng_wait_first_ = false;
    StepResult cur_;
    bool   cur_open_ = false;
    double trk_sum_ = 0.0, trk_sumsq_ = 0.0, cmd_sumsq_ = 0.0;
    double last_status_rx_ = -1e9;
    double prev_motion_rx_ = -1e9;
    double seq_done_s_ = 0.0, seq_total_s_ = 0.0;

    std::vector<StepResult> results_;
    std::vector<Sample> samples_;
    std::vector<std::string> events_;
    uint64_t generation_ = 0;
    DirResult dir_[6];
    int   dir_pending_ = -1;
    bool  recover_needed_ = false;
    long  recover_counts_ = 0;
    int   recover_mask_ = 1;
    std::vector<RecoverMove> recover_plan_;
    std::string recover_note_;
    bool  home_confirm_pending_ = false;
    int   home_confirm_mask_ = 1;
};

// Export
struct ExportMeta {
    std::string utc, entity, port, fingerprint, version_line, config_line, fixture_line, note;
    int mask = 1;
    Tune tune;
    bool sim = false;            // a result (or, with no result, the data) is from the simulated board
    bool mixed_links = false;    // the results are not all from one link: see port/sim of each step
};
std::string jsonEscape(const std::string& s);
std::string resultsCsv(const std::vector<StepResult>& results);
std::string resultsJson(const ExportMeta& meta, const std::vector<StepResult>& results, const DirResult dir[6]);
std::string samplesCsv(const std::vector<Sample>& samples);

}  // namespace tseq
