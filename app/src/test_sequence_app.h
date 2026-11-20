#pragma once
/*
 * Test Sequences app glue: lap load, slice, pre-check (scale into the bench envelope),
 * amplitude ladder, sequence build, run export, board port match.
 *
 * Everything here runs on the caller's thread except PlanJob, which owns one worker
 * thread. Nothing in this unit sends a command or opens a port; matchBoardPort() only
 * lists the ports Windows knows (and lists nothing in documentation mode).
 *
 * The machine is passed in as the stewart-core types the entity already holds
 * (Entity::pipeline.geometry and .axis_scales), so there is no ImGui and no app.h in here.
 *
 * Owner defaults for v1 ("Lap as proven", the bench runs of 2026-11-19): the percentages
 * of the lap file are used as they are (no input filter, no motion cueing), arm angle
 * limit 8 deg, lead off, COM:POSE interval 15 ms, stream 10 ms, low-pass 40 Hz, rate
 * 200000, 60 s slices, amplitude ladder 2 / 4 / 6 / 8 deg, pad residual tolerance 0.
 *
 * See docs/APP_TEST_SEQUENCES.md.
 */

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "AxisScaling.h"          // stewart-core: AxisScaleConfig, StewartConfig
#include "InverseKinematics.h"
#include "baked_run.h"
#include "test_sequence.h"

namespace tseq {

// True once the glue is implemented.
bool glueAvailable();

// ---------------------------------------------------------------------------------
// Owner defaults
// ---------------------------------------------------------------------------------
constexpr double kLapLimitDeg       = 8.0;     // arm angle limit of a lap step
constexpr double kLapLimitMaxDeg    = 9.4;     // largest limit the glue accepts for a baked step
constexpr double kLapSliceS         = 60.0;    // bench slice length
constexpr double kLapMostActiveS    = 30.0;    // "most active" window
constexpr double kLapMinS           = 3.0;     // shortest slice (two 1 s fades and some motion)
constexpr double kLapStreamHz       = 100.0;   // pose track rate (10 ms stream)
constexpr double kLapFadeS          = 1.0;     // cosine fade from and to the home pose
constexpr int    kLadderMaxRows     = 8;
constexpr const char* kDefaultLapRelPath = "controller/profiles/mini/laps123_moderate.m6p";

// The bench board (ESP32-S3 USB serial/JTAG of the R14 PCB).
constexpr const char* kBoardUsbVid      = "303A";
constexpr const char* kBoardUsbPid      = "1001";
constexpr const char* kBoardUsbSerial   = "10:BD:A3:53:8C:0C";
constexpr const char* kBoardFingerprint = "10BDA3538C0C";

// Default amplitude ladder: 2, 4, 6, 8 deg.
std::vector<double> defaultLadderLimits();
// 1..kLadderMaxRows limits, each above 0 and at most kLapLimitMaxDeg, strictly rising.
bool checkLadderLimits(const std::vector<double>& limits_deg, std::string& why);

// "Lap as proven": tune A with the lead off (lead 0 ms, smoothing 0 ms), interval 15 ms,
// stream 10 ms, low-pass 40 Hz, interpolation on, rate 200000.
Tune tuneLapAsProven();

// ---------------------------------------------------------------------------------
// Machine: geometry and 100 % ranges of the entity, and the IK built from them
// ---------------------------------------------------------------------------------
struct Machine {
    StewartConfig   geometry;      // Entity::pipeline.geometry
    AxisScaleConfig axis_scales;   // Entity::pipeline.axis_scales
};
// stewart-core default geometry with computeAxisScalesFromGeometry(.., 0.9), as a new
// entity has it (177 mm and 16 deg at 100 %).
Machine defaultMachine();
baked::AxisRange axisRange(const AxisScaleConfig& scales);
// calculateAllServoAngles on this geometry: pose (x y z mm, rx ry rz rad, COM:POSE order)
// to counts about home; returns the servo-limit mask. The same function the firmware
// uses for COM:POSE and COM:IK?.
baked::IkFn makeIk(const StewartConfig& geometry);
// The same IK in the form r14sim::SimBoard::ik takes (pose in um / urad, counts rounded
// to whole pulses as the firmware reports them), so a sim run uses the entity geometry.
std::function<void(const double v_um_urad[6], double counts[6])> simBoardIk(const StewartConfig& geometry);

// ---------------------------------------------------------------------------------
// Lap file
// ---------------------------------------------------------------------------------
struct Lap {
    bool ok = false;
    std::string why;               // empty when ok
    std::string path;
    baked::M6pFile file;           // percent frames, app axis order
    bool   crc_ok = false;         // a bad CRC is reported, not fatal (same as the core)
    double duration_s = 0.0;
    double most_active_start_s = 0.0;   // start of the most active kLapMostActiveS
};
Lap loadLap(const std::string& path);
// First existing kDefaultLapRelPath seen from the working directory, the executable's
// directory or up to six parents of either. Empty when not found.
std::string findDefaultLap();
// Bench slice starts: 0, slice, 2 * slice ... while a whole slice fits, then one last
// slice ending at the end of the file (start rounded down to a whole second).
// 457.7 s lap, 60 s slices: 0 60 120 180 240 300 360 397.
std::vector<double> lapSliceStarts(double lap_duration_s, double slice_s = kLapSliceS);

// ---------------------------------------------------------------------------------
// Pre-check of one baked slice
// ---------------------------------------------------------------------------------
struct LapRequest {
    double start_s = 0.0;
    bool   most_active = false;    // start_s is replaced by the most active window of duration_s
    double duration_s = kLapSliceS;
    int    mask = 63;
    double limit_deg = kLapLimitDeg;
    bool   lead = false;
    std::string label;             // empty: "<lap name> <start> s +<duration> s, limit <deg> deg"
};

struct Precheck {
    bool ok = false;
    std::string why;               // empty when ok
    double start_s = 0.0, duration_s = 0.0;   // as used
    int    mask = 0;
    double limit_deg = 0.0;
    bool   lead = false;
    baked::ScaleResult scale;      // factor, limiter, per-motor peak deg and pulses/s, track
    StepCheck check;               // window, peak rate and duration as the sequencer will check them
    double peak_deg = 0.0;         // largest arm angle over the driven motors
    double peak_pps = 0.0;         // largest pulse rate over the driven motors
    std::string limiter;           // baked::limiterName(scale.limited_by)
    Step   step;                   // ready for SequenceConfig::steps when ok
};
// `cancel` (optional) is polled inside the scale search; a cancelled pre-check returns
// ok = false, why = "cancelled".
Precheck precheckLap(const Lap& lap, const Machine& machine, const LapRequest& rq, const Tune& tune,
                     const std::atomic<bool>* cancel = nullptr);

// ---------------------------------------------------------------------------------
// Sequence build
// ---------------------------------------------------------------------------------
// One row as the UI or the control server describes it, before any track exists.
struct StepSpec {
    Source source = Source::Sine;
    // sine
    double amp_deg = 2.0, hz = 0.5, hold_s = 6.0;
    // baked
    std::string file;              // .m6p path; empty: findDefaultLap()
    double start_s = 0.0;
    bool   most_active = false;
    double duration_s = kLapSliceS;
    double limit_deg = kLapLimitDeg;
    // both
    bool   lead = false;           // sineSpec() and the heave presets set it per row
    std::string label;
};
StepSpec sineSpec(double amp_deg, double hz, double hold_s, bool lead);
StepSpec bakedSpec(const std::string& file, double start_s, double duration_s, double limit_deg = kLapLimitDeg);
StepSpec bakedMostActiveSpec(const std::string& file, double duration_s, double limit_deg = kLapLimitDeg);
// The same slice at each limit (amplitude ramp-up). Refused limits give an empty list and `why`.
std::vector<StepSpec> lapLadderSpecs(const std::string& file, bool most_active, double start_s, double duration_s,
                                     const std::vector<double>& limits_deg, std::string* why = nullptr);

struct PresetInfo { const char* id; const char* title; const char* note; };
// heave_rampup, larger_faster, lap_as_proven (60 s slices over the lap at 8 deg),
// lap_ladder (most active 30 s at 2 / 4 / 6 / 8 deg).
const std::vector<PresetInfo>& presets();
// `lap_path` empty: findDefaultLap(). False with `why` for an unknown id or a missing lap.
// `tune` is set to the tune the preset was run with on the bench.
bool presetSpecs(const std::string& id, const std::string& lap_path, std::vector<StepSpec>& out, Tune& tune,
                 std::string& why);

struct BuildOptions {
    int    mask = 1;
    Tune   tune = tuneLapAsProven();
    double pause_s = 3.0;
    bool   auto_advance = true;
    int    residual_tolerance = 0;     // poll mode: any pad residual is not a pass
    std::string expected_fingerprint = kBoardFingerprint;   // empty: any board
};

struct PlanRow {
    StepSpec spec;
    bool ok = false;
    std::string why;
    bool   baked = false;
    double start_s = 0.0, duration_s = 0.0;   // baked: slice as used; sine: 0 and motion time
    double scale = 1.0;                       // baked: global factor; sine: 1
    std::string limiter;                      // baked: what limited the factor
    double peak_deg[6] = {0, 0, 0, 0, 0, 0};  // commanded arm angle per driven motor
    double peak_pps[6] = {0, 0, 0, 0, 0, 0};
    double peak_deg_max = 0.0, peak_pps_max = 0.0;
    int    window = 0;
    StepCheck check;
    Step   step;
};

struct SequencePlan {
    bool ok = false;               // every row passed and the list is not empty
    bool cancelled = false;
    std::string why;               // first failure, "row n: ..."
    std::vector<PlanRow> rows;
    // steps, tune, mask, pause, auto_advance, residual_tolerance and expected_fingerprint
    // are filled when ok. operator_present and first_step are left for the caller (the
    // API / panel layer owns the owner_present rule).
    SequenceConfig config;
    double total_s = 0.0;          // motion time over all rows
};

// fraction 0..1 and a short text ("row 2 of 4: ...").
using ProgressFn = std::function<void(double fraction, const std::string& text)>;
SequencePlan buildSequence(const std::vector<StepSpec>& specs, const Machine& machine, const BuildOptions& opt,
                           const ProgressFn& progress = {}, const std::atomic<bool>* cancel = nullptr);

// buildSequence on a worker thread. One job at a time; the last finished plan stays
// available until the next start().
class PlanJob {
public:
    enum class State { Idle, Running, Done, Cancelled };
    struct Status {
        State state = State::Idle;
        double fraction = 0.0;
        std::string text;
        uint64_t serial = 0;       // bumps with every start()
    };
    PlanJob();
    ~PlanJob();                    // cancels and joins
    PlanJob(const PlanJob&) = delete;
    PlanJob& operator=(const PlanJob&) = delete;

    // False when a job is still running (cancel() and wait() first).
    bool start(const std::vector<StepSpec>& specs, const Machine& machine, const BuildOptions& opt);
    void cancel();
    void wait();
    bool running() const;
    Status status() const;
    // Copy of the plan of the last job that ran to its end (Done). False when there is none
    // or a job is running.
    bool result(SequencePlan& out) const;

private:
    mutable std::mutex mutex_;
    std::thread thread_;
    std::atomic<bool> cancel_{false};
    Status status_;
    bool have_result_ = false;
    SequencePlan result_;
};

// ---------------------------------------------------------------------------------
// Export
// ---------------------------------------------------------------------------------
struct ExportData {
    ExportMeta meta;               // utc empty: stamped with the current UTC time
    std::vector<StepResult> results;
    DirResult dir[6];
    std::vector<Sample> samples;
    std::vector<std::string> events;
};
struct ExportOutcome {
    bool ok = false;
    std::string why;
    std::string folder;
    std::vector<std::string> files;   // full paths: results.csv, results.json, samples.csv, events.txt
};
// Writes testseq-<utc>-results.csv, -results.json, -samples.csv and -events.txt into
// `folder` (created when missing). Existing files are never overwritten: a counter is
// appended to the stamp instead.
ExportOutcome exportRun(const std::string& folder, const ExportData& data);

// Where an export's results came from, taken from the results themselves (the port,
// fingerprint and sim flag the driver stamped on each one when it was made), never from
// the link that happens to be open, or closed, when the export is asked for.
struct ExportLink {
    bool sim = false;              // at least one result is from the simulated board
    bool mixed = false;            // the results are from more than one link
    bool known = false;            // false: no stamped result and no open link
    std::string port, fingerprint; // of the results; "mixed" when mixed
};
// The link now open, as the caller sees it (port empty: no link open).
struct LiveLink {
    std::string port, fingerprint;
    bool sim = false;
};
// Sets data.meta.port / fingerprint / sim / mixed_links from data.results and puts
// "SIMULATED BOARD", "MIXED LINKS" or "BOARD NOT KNOWN" in front of data.meta.note. With
// no stamped result the open link is used (samples and events of a run that made no
// result). The version, COM_CONFIG and fixture lines in the meta are those of the open
// link: they are cleared when the results are from another link.
ExportLink stampExportLink(ExportData& data, const LiveLink& live);

// ---------------------------------------------------------------------------------
// The app's HIL auto-connect next to the Test Sequences link
// ---------------------------------------------------------------------------------
// The port an entity with no port configured may take from `ports` (in the order
// listed). Empty, nothing picked and nothing to remember, while Test Sequences holds or
// reserves a real port (`reserved_port` not empty): the board is spoken for, and another
// port on the PC is not this entity's board. The caller asks again at its next retry.
std::string hilAutoDetectPort(const std::vector<std::string>& ports, const std::string& reserved_port);
// False when `port` is the one Test Sequences holds or reserves (case-insensitive).
bool hilAutoConnectAllowed(const std::string& port, const std::string& reserved_port);
std::string utcNow();              // "2026-11-19T12:34:56Z"

// ---------------------------------------------------------------------------------
// Board port match (USB identity) and fingerprint
// ---------------------------------------------------------------------------------
struct UsbPort {
    std::string port;              // "COM10"
    std::string desc;
    bool usb = false;              // vid and pid are filled
    std::string vid, pid, serial;  // upper case; serial as Windows reports it, may be empty
};
// "USB\VID_303A&PID_1001\10:BD:A3:53:8C:0C" -> vid, pid, serial. A composite child
// ("USB\VID_303A&PID_1001&MI_00\7&24F2BE17&0&0000") gives vid and pid and an empty
// serial (the serial is on its parent). False for a device that is not USB.
bool parseUsbInstanceId(const std::string& instance_id, UsbPort& out);
// SerialPort::enumerate() plus the USB identity of each port. Lists nothing in
// documentation mode. Opens no port.
std::vector<UsbPort> listUsbPorts();

struct PortMatch {
    bool found = false;
    std::string port;              // set only when exactly one port carries the identity
    std::string why;               // what was seen when not found
    std::vector<std::string> same_kind;   // ports with the VID/PID but another serial
};
PortMatch matchBoardPort(const std::vector<UsbPort>& ports, const std::string& vid = kBoardUsbVid,
                         const std::string& pid = kBoardUsbPid, const std::string& serial = kBoardUsbSerial);
PortMatch matchBoardPort();        // on listUsbPorts()

// Hex digits only, upper case: "10:bd:a3:53:8c:0c" -> "10BDA3538C0C". A whole
// "FINGERPRINT:10BDA3538C0C,fw=..." reply is reduced to its first field first.
std::string normalizeFingerprint(const std::string& text);
// False for an empty or malformed (not 12 hex digits) fingerprint: fail closed.
bool fingerprintMatches(const std::string& reported, const std::string& expected = kBoardFingerprint);

}  // namespace tseq
