// Test Sequences app glue. See test_sequence_app.h and docs/APP_TEST_SEQUENCES.md.

#include "test_sequence_app.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <system_error>

#include "automation.h"     // IsDocumentationMode
#include "serial_port.h"    // SerialPort::enumerate

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#include <cfgmgr32.h>
#endif

namespace tseq {
namespace {

std::string fmt(const char* f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

std::string upper(std::string s) {
    for (char& c : s) c = (char)std::toupper((unsigned char)c);
    return s;
}

// Thrown out of the IK callback to leave baked::buildTrack when the job is cancelled.
struct CancelledBuild {};

bool isCancelled(const std::atomic<bool>* cancel) { return cancel && cancel->load(std::memory_order_relaxed); }

std::string trimNumber(double v) {
    std::string s = fmt("%.2f", v);
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
}

}  // namespace

bool glueAvailable() { return true; }

// ---------------------------------------------------------------------------------
// Owner defaults
// ---------------------------------------------------------------------------------

std::vector<double> defaultLadderLimits() { return {2.0, 4.0, 6.0, 8.0}; }

bool checkLadderLimits(const std::vector<double>& limits, std::string& why) {
    if (limits.empty()) { why = "the amplitude ladder has no rows"; return false; }
    if ((int)limits.size() > kLadderMaxRows) { why = fmt("the amplitude ladder has %d rows, limit %d", (int)limits.size(), kLadderMaxRows); return false; }
    for (size_t i = 0; i < limits.size(); ++i) {
        const double v = limits[i];
        if (!std::isfinite(v) || !(v > 0.0) || v > kLapLimitMaxDeg + 1e-9) {
            why = fmt("ladder row %d: the arm angle limit must be above 0 and at most %.1f deg", (int)i + 1, kLapLimitMaxDeg);
            return false;
        }
        if (i && !(v > limits[i - 1])) { why = fmt("ladder row %d: each limit must be larger than the one before", (int)i + 1); return false; }
    }
    why.clear();
    return true;
}

Tune tuneLapAsProven() {
    Tune t;                 // tune A: rate 200000, low-pass 40 Hz q 0.707, interpolation on, divider 2
    t.rate = 200000;
    t.lp_hz = 40.0;
    t.interp = true;
    t.lead_ms = 0.0;        // lead off
    t.lead_tau_ms = 0.0;
    t.interval_ms = 15;
    t.stream_ms = 10;
    return t;
}

// ---------------------------------------------------------------------------------
// Machine
// ---------------------------------------------------------------------------------

Machine defaultMachine() {
    Machine m{};
    initDefaultStewartConfig(&m.geometry);
    computeAxisScalesFromGeometry(&m.axis_scales, &m.geometry, 0.9f);
    return m;
}

baked::AxisRange axisRange(const AxisScaleConfig& scales) {
    baked::AxisRange r;
    for (int i = 0; i < 6; ++i) { r.scale[i] = scales.scale[i]; r.is_angle[i] = scales.is_angle[i] != 0; }
    return r;
}

baked::IkFn makeIk(const StewartConfig& geometry) {
    const StewartConfig cfg = geometry;
    std::array<float, 6> home{};
    const float zero[6] = {0, 0, 0, 0, 0, 0};
    calculateAllServoAngles(zero, &cfg, home.data());
    // Counts are AASD pulses about home at the bench drive setting (kPulsesPerDeg), not the
    // entity's steps_per_degree: every limit of the sequence core is in these pulses, and
    // the preflight compares the result with the firmware's COM:IK? before anything moves.
    return [cfg, home](const double pose[6], double counts[6]) {
        float p[6], a[6];
        for (int i = 0; i < 6; ++i) p[i] = (float)pose[i];
        calculateAllServoAngles(p, &cfg, a);
        int lim = 0;
        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(a[i]) || !std::isfinite(home[i])) {
                // No solution: report a servo limit and a count no envelope accepts.
                lim |= 1 << i;
                counts[i] = 1.0e9;
                continue;
            }
            if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) lim |= 1 << i;
            counts[i] = (double)(a[i] - home[i]) * IK_RAD_TO_DEG * kPulsesPerDeg;
        }
        return lim;
    };
}

std::function<void(const double[6], double[6])> simBoardIk(const StewartConfig& geometry) {
    const baked::IkFn ik = makeIk(geometry);
    return [ik](const double v[6], double c[6]) {
        // As the firmware does for COM:POSE / COM:IK?: integer um and urad to float mm and rad.
        double pose[6];
        for (int i = 0; i < 6; ++i) pose[i] = (double)((float)v[i] * (i < 3 ? 1e-3f : 1e-6f));
        ik(pose, c);
        for (int i = 0; i < 6; ++i) c[i] = (double)std::lround(c[i]);
    };
}

// ---------------------------------------------------------------------------------
// Lap file
// ---------------------------------------------------------------------------------

Lap loadLap(const std::string& path) {
    Lap lap;
    lap.path = path;
    if (path.empty()) { lap.why = "no lap file given"; return lap; }
    if (!baked::loadM6p(path, lap.file, lap.why)) {
        if (lap.why.empty()) lap.why = "cannot read " + path;
        return lap;
    }
    if (lap.file.frames() < 2 || lap.file.rate_hz <= 0) { lap.why = "the lap file holds no motion"; return lap; }
    for (float v : lap.file.pct) {
        if (!std::isfinite(v) || std::fabs(v) > 100.001f) { lap.why = "the lap file holds a value outside -100..100 percent"; return lap; }
    }
    lap.crc_ok = lap.file.crcOk();
    lap.duration_s = lap.file.duration();
    lap.most_active_start_s = baked::mostActiveStart(lap.file.pct, lap.file.rate_hz, kLapMostActiveS);
    lap.ok = true;
    return lap;
}

std::string findDefaultLap() {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::vector<fs::path> roots;
    const fs::path cwd = fs::current_path(ec);
    if (!ec) roots.push_back(cwd);
#ifdef _WIN32
    wchar_t exe[MAX_PATH] = {};
    const DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
    if (n > 0 && n < MAX_PATH) roots.push_back(fs::path(exe).parent_path());
#endif
    for (fs::path dir : roots) {
        for (int up = 0; up <= 6; ++up) {
            const fs::path candidate = dir / kDefaultLapRelPath;
            if (fs::is_regular_file(candidate, ec)) return candidate.lexically_normal().generic_string();
            const fs::path parent = dir.parent_path();
            if (parent.empty() || parent == dir) break;
            dir = parent;
        }
    }
    return {};
}

std::vector<double> lapSliceStarts(double lap_duration_s, double slice_s) {
    std::vector<double> out;
    if (!(slice_s >= kLapMinS) || !std::isfinite(lap_duration_s) || lap_duration_s + 1e-9 < slice_s) return out;
    for (double s = 0.0; s + slice_s <= lap_duration_s + 1e-9 && out.size() < 1000; s += slice_s) out.push_back(s);
    const double last = std::floor(lap_duration_s - slice_s + 1e-9);
    if (!out.empty() && last > out.back() + 0.5) out.push_back(last);
    return out;
}

// ---------------------------------------------------------------------------------
// Pre-check of one baked slice
// ---------------------------------------------------------------------------------

Precheck precheckLap(const Lap& lap, const Machine& machine, const LapRequest& rq, const Tune& tune,
                     const std::atomic<bool>* cancel) {
    Precheck p;
    p.mask = rq.mask;
    p.limit_deg = rq.limit_deg;
    p.lead = rq.lead;
    p.duration_s = rq.duration_s;
    p.start_s = rq.start_s;
    auto no = [&](const std::string& why) { p.ok = false; p.why = why; return p; };

    if (!lap.ok) return no(lap.why.empty() ? std::string("no lap file loaded") : lap.why);
    if (rq.mask < 1 || rq.mask > 63) return no("select at least one motor");
    if (!(rq.mask & 1)) return no("motor 0 must be part of a sequence: position, target and the pulse counter are reported for axis 0 only");
    if (!std::isfinite(rq.limit_deg) || !(rq.limit_deg > 0.0) || rq.limit_deg > kLapLimitMaxDeg + 1e-9)
        return no(fmt("the arm angle limit must be above 0 and at most %.1f deg", kLapLimitMaxDeg));
    if (!std::isfinite(rq.duration_s) || rq.duration_s < kLapMinS || rq.duration_s > kBakedMaxS + 1e-9)
        return no(fmt("the slice must be %.0f..%.0f s long", kLapMinS, kBakedMaxS));
    if (rq.duration_s > lap.duration_s + 1e-6)
        return no(fmt("the slice is %.1f s long, the lap only %.1f s", rq.duration_s, lap.duration_s));
    double start = rq.start_s;
    if (rq.most_active) start = baked::mostActiveStart(lap.file.pct, lap.file.rate_hz, rq.duration_s);
    if (!std::isfinite(start) || start < 0.0) return no("the slice start must be 0 or later");
    if (start + rq.duration_s > lap.duration_s + 1e-6)
        return no(fmt("the slice %.1f..%.1f s runs past the end of the lap (%.1f s)", start, start + rq.duration_s, lap.duration_s));
    p.start_s = start;
    // Lead on needs a lead time in the tune, or the window would be checked for none.
    const double lead_s = (tune.lead_ms + tune.lead_tau_ms) / 1000.0;
    if (rq.lead && !(lead_s > 0.0)) return no("lead is on for this step but the tune has a lead of 0 ms");

    // File rate -> 100 Hz, raw percentages (no input filter, no motion cueing), percent -> pose.
    const std::vector<float> slice = baked::resampleSlice(lap.file.pct, lap.file.rate_hz, start, rq.duration_s, 1.0, kLapStreamHz);
    if (slice.size() < 12) return no("the slice is empty");
    const baked::AxisRange range = axisRange(machine.axis_scales);
    for (int i = 0; i < 6; ++i)
        if (!std::isfinite(range.scale[i]) || !(range.scale[i] > 0.0)) return no("the entity has no axis range (geometry not set)");
    std::vector<double> pose(slice.size());
    for (size_t k = 0; k < slice.size() / 6; ++k) baked::percentToPose(&slice[k * 6], range, &pose[k * 6]);

    baked::ScaleRequest sr;
    sr.mask = rq.mask;
    sr.limit_deg = rq.limit_deg;
    sr.lead = rq.lead;
    sr.lead_s = rq.lead ? lead_s : 0.0;
    sr.fade_s = kLapFadeS;
    sr.max_scale = 1.0;
    sr.rate_max_pps = std::min(tune.rate, kRateMaxPps);
    sr.window_max = kWindowMax;

    const std::string label = !rq.label.empty() ? rq.label
        : fmt("%s %s s +%s s, limit %s deg", lap.file.name.empty() ? "lap" : lap.file.name.c_str(), trimNumber(start).c_str(),
              trimNumber(rq.duration_s).c_str(), trimNumber(rq.limit_deg).c_str());

    const baked::IkFn ik = makeIk(machine.geometry);
    const baked::IkFn guarded = [&ik, cancel](const double pose_in[6], double counts[6]) {
        if (isCancelled(cancel)) throw CancelledBuild{};
        return ik(pose_in, counts);
    };
    try {
        p.scale = baked::buildTrack(pose, kLapStreamHz, sr, guarded, label);
    } catch (const CancelledBuild&) {
        p.scale = baked::ScaleResult{};
        return no("cancelled");
    }
    p.limiter = baked::limiterName(p.scale.limited_by);
    if (!p.scale.ok) return no(p.scale.why.empty() ? std::string("the slice cannot be scaled into the bench envelope") : p.scale.why);
    for (int i = 0; i < 6; ++i) if ((rq.mask >> i) & 1) {
        p.peak_deg = std::max(p.peak_deg, p.scale.peak_deg[i]);
        p.peak_pps = std::max(p.peak_pps, p.scale.peak_pps[i]);
    }

    Step s;
    s.source = Source::Baked;
    s.track = p.scale.track;
    s.lead = rq.lead;
    s.label = label;
    // The figures the sequencer itself will check before it sends anything.
    p.check = checkStep(s, tune, rq.mask);
    if (!p.check.ok) return no(p.check.why.empty() ? std::string("the step fails the sequence limits") : p.check.why);
    // Belt and braces: the result must be inside the limit that was asked for.
    if (p.peak_deg > rq.limit_deg + 1e-6) return no(fmt("scaled slice reaches %.3f deg, limit %.3f deg", p.peak_deg, rq.limit_deg));
    p.step = s;
    p.ok = true;
    return p;
}

// ---------------------------------------------------------------------------------
// Sequence build
// ---------------------------------------------------------------------------------

StepSpec sineSpec(double amp_deg, double hz, double hold_s, bool lead) {
    StepSpec s;
    s.source = Source::Sine;
    s.amp_deg = amp_deg; s.hz = hz; s.hold_s = hold_s; s.lead = lead;
    return s;
}

StepSpec bakedSpec(const std::string& file, double start_s, double duration_s, double limit_deg) {
    StepSpec s;
    s.source = Source::Baked;
    s.file = file; s.start_s = start_s; s.most_active = false; s.duration_s = duration_s; s.limit_deg = limit_deg;
    s.lead = false;
    return s;
}

StepSpec bakedMostActiveSpec(const std::string& file, double duration_s, double limit_deg) {
    StepSpec s = bakedSpec(file, 0.0, duration_s, limit_deg);
    s.most_active = true;
    return s;
}

std::vector<StepSpec> lapLadderSpecs(const std::string& file, bool most_active, double start_s, double duration_s,
                                     const std::vector<double>& limits_deg, std::string* why) {
    std::vector<StepSpec> out;
    std::string w;
    if (!checkLadderLimits(limits_deg, w)) { if (why) *why = w; return out; }
    for (double limit : limits_deg) {
        StepSpec s = bakedSpec(file, start_s, duration_s, limit);
        s.most_active = most_active;
        out.push_back(s);
    }
    if (why) why->clear();
    return out;
}

const std::vector<PresetInfo>& presets() {
    static const std::vector<PresetInfo> list = {
        {"heave_rampup", "Heave ramp-up", "heave sine 2 / 5 / 7.5 deg (lead on) and 10 deg (lead off) at 0.5 Hz, tune A"},
        {"larger_faster", "Larger / faster", "10 and 9.4 deg for 20 s, then 5 deg at 0.75 / 1.0 / 1.5 Hz and 3 deg at 2 Hz, tune A"},
        {"lap_as_proven", "Lap as proven", "the lap in 60 s slices at 8 deg, raw percentages, lead off"},
        {"lap_ladder", "Lap amplitude ladder", "most active 30 s of the lap at 2 / 4 / 6 / 8 deg, raw percentages, lead off"},
    };
    return list;
}

bool presetSpecs(const std::string& id, const std::string& lap_path, std::vector<StepSpec>& out, Tune& tune,
                 std::string& why) {
    out.clear();
    why.clear();
    auto fromSteps = [&](const std::vector<Step>& steps) {
        for (const Step& s : steps) out.push_back(sineSpec(s.amp_deg, s.hz, s.hold_s, s.lead));
    };
    if (id == "heave_rampup") { tune = Tune(); fromSteps(presetHeaveRampUp()); return true; }
    if (id == "larger_faster") { tune = Tune(); fromSteps(presetLargerFaster()); return true; }
    if (id == "lap_as_proven" || id == "lap_ladder") {
        const std::string path = lap_path.empty() ? findDefaultLap() : lap_path;
        if (path.empty()) { why = std::string("the default lap file was not found (") + kDefaultLapRelPath + ")"; return false; }
        tune = tuneLapAsProven();
        if (id == "lap_ladder") {
            out = lapLadderSpecs(path, true, 0.0, kLapMostActiveS, defaultLadderLimits(), &why);
            return !out.empty();
        }
        const Lap lap = loadLap(path);
        if (!lap.ok) { why = lap.why; return false; }
        for (double start : lapSliceStarts(lap.duration_s, kLapSliceS)) out.push_back(bakedSpec(path, start, kLapSliceS, kLapLimitDeg));
        if (out.empty()) { why = fmt("the lap is shorter than one %.0f s slice", kLapSliceS); return false; }
        return true;
    }
    why = "unknown preset \"" + id + "\"";
    return false;
}

SequencePlan buildSequence(const std::vector<StepSpec>& specs, const Machine& machine, const BuildOptions& opt,
                           const ProgressFn& progress, const std::atomic<bool>* cancel) {
    SequencePlan plan;
    auto report = [&](double f, const std::string& t) { if (progress) progress(std::max(0.0, std::min(1.0, f)), t); };
    auto fail = [&](const std::string& why) { if (plan.why.empty()) plan.why = why; };

    if (specs.empty()) { plan.why = "the sequence has no steps"; return plan; }
    if (specs.size() > 64) { plan.why = "the sequence has more than 64 steps"; return plan; }
    if (opt.mask < 1 || opt.mask > 63) { plan.why = "select at least one motor"; return plan; }
    if (!(opt.mask & 1)) { plan.why = "motor 0 must be part of a sequence: position, target and the pulse counter are reported for axis 0 only"; return plan; }
    if (!(opt.pause_s >= 0.0) || opt.pause_s > 600.0) { plan.why = "the pause between steps must be 0..600 s"; return plan; }
    if (opt.residual_tolerance < 0 || opt.residual_tolerance > kPadTolerance) { plan.why = fmt("the pad residual tolerance must be 0..%d", kPadTolerance); return plan; }

    std::map<std::string, std::shared_ptr<Lap>> laps;
    std::string default_lap;
    const int n = (int)specs.size();
    for (int i = 0; i < n; ++i) {
        if (isCancelled(cancel)) { plan.cancelled = true; plan.ok = false; plan.why = "cancelled"; return plan; }
        const StepSpec& spec = specs[(size_t)i];
        PlanRow row;
        row.spec = spec;
        row.baked = spec.source == Source::Baked;
        if (!row.baked) {
            report((double)i / n, fmt("row %d of %d: heave sine %s deg %s Hz", i + 1, n, trimNumber(spec.amp_deg).c_str(), trimNumber(spec.hz).c_str()));
            Step s;
            s.source = Source::Sine;
            s.amp_deg = spec.amp_deg; s.hz = spec.hz; s.hold_s = spec.hold_s; s.lead = spec.lead;
            s.label = spec.label;
            if (!std::isfinite(spec.amp_deg) || !std::isfinite(spec.hz) || !std::isfinite(spec.hold_s)) row.why = "amplitude, frequency or hold is not a number";
            else {
                row.check = checkStep(s, opt.tune, opt.mask);
                row.ok = row.check.ok;
                row.why = row.check.why;
            }
            row.step = s;
            row.duration_s = row.check.duration_s;
            row.window = row.check.window;
            if (row.ok) {
                // A heave sine is commanded as the axis-0 count; the other driven arms follow the
                // same heave, so the row shows the requested amplitude for each of them.
                for (int m = 0; m < 6; ++m) if ((opt.mask >> m) & 1) { row.peak_deg[m] = spec.amp_deg; row.peak_pps[m] = row.check.peak_pps; }
                row.peak_deg_max = spec.amp_deg;
                row.peak_pps_max = row.check.peak_pps;
            }
        } else {
            std::string path = spec.file;
            if (path.empty()) {
                if (default_lap.empty()) default_lap = findDefaultLap();
                path = default_lap;
            }
            report((double)i / n, fmt("row %d of %d: lap slice, limit %s deg", i + 1, n, trimNumber(spec.limit_deg).c_str()));
            if (path.empty()) row.why = std::string("the default lap file was not found (") + kDefaultLapRelPath + ")";
            else {
                std::shared_ptr<Lap>& lap = laps[path];
                if (!lap) lap = std::make_shared<Lap>(loadLap(path));
                row.spec.file = path;
                LapRequest rq;
                rq.start_s = spec.start_s; rq.most_active = spec.most_active; rq.duration_s = spec.duration_s;
                rq.mask = opt.mask; rq.limit_deg = spec.limit_deg; rq.lead = spec.lead; rq.label = spec.label;
                const Precheck p = precheckLap(*lap, machine, rq, opt.tune, cancel);
                if (!p.ok && p.why == "cancelled" && isCancelled(cancel)) { plan.cancelled = true; plan.ok = false; plan.why = "cancelled"; return plan; }
                row.ok = p.ok;
                row.why = p.why;
                row.start_s = p.start_s;
                row.duration_s = p.scale.ok ? p.scale.duration_s : p.duration_s;
                row.scale = p.scale.scale;
                row.limiter = p.limiter;
                for (int m = 0; m < 6; ++m) { row.peak_deg[m] = p.scale.peak_deg[m]; row.peak_pps[m] = p.scale.peak_pps[m]; }
                row.peak_deg_max = p.peak_deg;
                row.peak_pps_max = p.peak_pps;
                row.check = p.check;
                row.window = p.check.window;
                row.step = p.step;
            }
        }
        if (!row.ok) {
            if (row.why.empty()) row.why = "refused";
            fail(fmt("row %d: ", i + 1) + row.why);
        } else plan.total_s += row.check.duration_s;
        plan.rows.push_back(row);
    }
    if (isCancelled(cancel)) { plan.cancelled = true; plan.ok = false; plan.why = "cancelled"; return plan; }
    report(1.0, plan.why.empty() ? fmt("%d row(s) inside the limits", n) : plan.why);
    if (!plan.why.empty()) return plan;

    SequenceConfig c;
    for (const PlanRow& r : plan.rows) c.steps.push_back(r.step);
    c.tune = opt.tune;
    c.mask = opt.mask;
    c.operator_present = false;     // the caller sets it from the operator / owner_present input
    c.first_step = 0;
    c.pause_s = opt.pause_s;
    c.auto_advance = opt.auto_advance;
    c.residual_tolerance = opt.residual_tolerance;
    c.expected_fingerprint = opt.expected_fingerprint;
    plan.config = c;
    plan.ok = true;
    return plan;
}

// ---------------------------------------------------------------------------------
// PlanJob
// ---------------------------------------------------------------------------------

PlanJob::PlanJob() = default;

PlanJob::~PlanJob() {
    cancel();
    wait();
}

bool PlanJob::start(const std::vector<StepSpec>& specs, const Machine& machine, const BuildOptions& opt) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (status_.state == State::Running) return false;
    }
    // The previous worker has left its last locked section; reap it before reuse.
    if (thread_.joinable()) thread_.join();
    uint64_t serial = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        cancel_.store(false);
        status_.state = State::Running;
        status_.fraction = 0.0;
        status_.text = "starting";
        serial = ++status_.serial;
        have_result_ = false;
        result_ = SequencePlan{};
    }
    thread_ = std::thread([this, specs, machine, opt, serial] {
        SequencePlan plan;
        try {
            plan = buildSequence(specs, machine, opt,
                [this](double f, const std::string& t) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    status_.fraction = f;
                    status_.text = t;
                }, &cancel_);
        } catch (const std::exception& e) {
            plan = SequencePlan{};
            plan.why = std::string("pre-check failed: ") + e.what();
        } catch (...) {
            plan = SequencePlan{};
            plan.why = "pre-check failed";
        }
        std::lock_guard<std::mutex> lock(mutex_);
        (void)serial;
        if (plan.cancelled || cancel_.load()) {
            status_.state = State::Cancelled;
            status_.text = "cancelled";
            have_result_ = false;
        } else {
            status_.state = State::Done;
            status_.fraction = 1.0;
            status_.text = plan.ok ? "pre-check passed" : plan.why;
            result_ = std::move(plan);
            have_result_ = true;
        }
    });
    return true;
}

void PlanJob::cancel() { cancel_.store(true); }

void PlanJob::wait() {
    if (thread_.joinable()) thread_.join();
}

bool PlanJob::running() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_.state == State::Running;
}

PlanJob::Status PlanJob::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

bool PlanJob::result(SequencePlan& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_.state != State::Done || !have_result_) return false;
    out = result_;
    return true;
}

// ---------------------------------------------------------------------------------
// Export
// ---------------------------------------------------------------------------------

std::string utcNow() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
    return buf;
}

ExportOutcome exportRun(const std::string& folder, const ExportData& data) {
    namespace fs = std::filesystem;
    ExportOutcome o;
    o.folder = folder;
    if (folder.empty()) { o.why = "no export folder given"; return o; }
    std::error_code ec;
    const fs::path dir = fs::u8path(folder);
    fs::create_directories(dir, ec);
    if (!fs::is_directory(dir, ec)) { o.why = "cannot create the folder " + folder; return o; }

    ExportMeta meta = data.meta;
    if (meta.utc.empty()) meta.utc = utcNow();
    // File stamp: digits and letters of the UTC time only ("20261119T123456Z").
    std::string stamp;
    for (char ch : meta.utc) if (std::isalnum((unsigned char)ch)) stamp += ch;
    if (stamp.empty()) stamp = "run";

    static const char* const kinds[4] = {"results.csv", "results.json", "samples.csv", "events.txt"};
    std::string base;
    for (int attempt = 0; attempt < 1000 && base.empty(); ++attempt) {
        const std::string candidate = "testseq-" + stamp + (attempt ? fmt("-%d", attempt + 1) : std::string());
        bool taken = false;
        for (const char* k : kinds) if (fs::exists(dir / (candidate + "-" + k), ec)) taken = true;
        if (!taken) base = candidate;
    }
    if (base.empty()) { o.why = "the folder already holds too many exports with this time stamp"; return o; }

    std::string events;
    for (const std::string& e : data.events) { events += e; events += '\n'; }
    const std::string texts[4] = {
        resultsCsv(data.results),
        resultsJson(meta, data.results, data.dir),
        samplesCsv(data.samples),
        events,
    };
    for (int i = 0; i < 4; ++i) {
        const fs::path file = dir / (base + "-" + kinds[i]);
        const std::string name = file.generic_u8string();
        FILE* f = nullptr;
#ifdef _WIN32
        f = _wfopen(file.wstring().c_str(), L"wb");
#else
        f = fopen(file.string().c_str(), "wb");
#endif
        if (!f) { o.why = "cannot write " + name; return o; }
        const size_t wrote = texts[i].empty() ? 0 : fwrite(texts[i].data(), 1, texts[i].size(), f);
        const bool closed = fclose(f) == 0;
        if (wrote != texts[i].size() || !closed) { o.why = "short write to " + name; return o; }
        o.files.push_back(name);
    }
    o.ok = true;
    return o;
}

ExportLink stampExportLink(ExportData& data, const LiveLink& live) {
    ExportLink o;
    int links = 0;
    bool unstamped = false;
    for (const StepResult& r : data.results) {
        if (r.port.empty()) { unstamped = true; continue; }
        if (r.sim) o.sim = true;
        if (links == 0) { o.port = r.port; o.fingerprint = r.fingerprint; links = 1; }
        else if (upper(r.port) != upper(o.port) || r.fingerprint != o.fingerprint) links = 2;
    }
    // A result nobody stamped has no known origin: it is never passed off as the open link's.
    if (unstamped && links > 0) links = 2;
    if (links == 0 && !unstamped && !live.port.empty()) {
        o.port = live.port; o.fingerprint = live.fingerprint; o.sim = live.sim; links = 1;
    }
    o.mixed = links > 1;
    o.known = links == 1;
    if (o.mixed) { o.port = "mixed"; o.fingerprint.clear(); }
    const bool same_as_live = o.known && !live.port.empty() && upper(live.port) == upper(o.port) && live.sim == o.sim;
    if (!same_as_live) {
        data.meta.version_line.clear();
        data.meta.config_line.clear();
        data.meta.fixture_line.clear();
    }
    data.meta.port = o.port;
    data.meta.fingerprint = o.fingerprint;
    data.meta.sim = o.sim;
    data.meta.mixed_links = o.mixed;
    std::string lead;
    // A run on the simulated board must never read as a bench result.
    if (o.sim) lead += o.mixed ? "SIMULATED BOARD in some steps (see sim of each step): not a hardware result. "
                               : "SIMULATED BOARD (port sim): not a hardware result. ";
    if (o.mixed) lead += "MIXED LINKS: the steps are not all from one link (see port and sim of each step). ";
    if (!o.known && !o.mixed) lead += "BOARD NOT KNOWN: no step result and no open link say where this data is from. ";
    data.meta.note = lead + data.meta.note;
    return o;
}

std::string hilAutoDetectPort(const std::vector<std::string>& ports, const std::string& reserved_port) {
    if (!reserved_port.empty()) return std::string();
    for (const std::string& p : ports) if (!p.empty()) return p;
    return std::string();
}

bool hilAutoConnectAllowed(const std::string& port, const std::string& reserved_port) {
    if (port.empty()) return false;
    return reserved_port.empty() || upper(port) != upper(reserved_port);
}

// ---------------------------------------------------------------------------------
// Board port match
// ---------------------------------------------------------------------------------

bool parseUsbInstanceId(const std::string& instance_id, UsbPort& out) {
    out.usb = false;
    out.vid.clear(); out.pid.clear(); out.serial.clear();
    const std::string id = upper(instance_id);
    if (id.compare(0, 4, "USB\\") != 0) return false;
    const size_t second = id.find('\\', 4);
    const std::string hardware = id.substr(4, second == std::string::npos ? std::string::npos : second - 4);
    const std::string tail = second == std::string::npos ? std::string() : id.substr(second + 1);
    auto hex4 = [&](const char* key, std::string& dst) {
        const size_t at = hardware.find(key);
        if (at == std::string::npos) return false;
        const std::string v = hardware.substr(at + strlen(key), 4);
        if (v.size() != 4) return false;
        for (char ch : v) if (!std::isxdigit((unsigned char)ch)) return false;
        dst = v;
        return true;
    };
    std::string vid, pid;
    if (!hex4("VID_", vid) || !hex4("PID_", pid)) return false;
    out.usb = true;
    out.vid = vid;
    out.pid = pid;
    // An interface of a composite device (&MI_nn) carries a Windows-made instance id
    // ("7&24F2BE17&0&0000"), not the device serial; so does a device without a serial.
    const bool composite_child = hardware.find("&MI_") != std::string::npos;
    if (!composite_child && !tail.empty() && tail.find('&') == std::string::npos) out.serial = tail;
    return true;
}

std::vector<UsbPort> listUsbPorts() {
    std::vector<UsbPort> out;
    if (IsDocumentationMode()) return out;
    const std::vector<ComPortInfo> ports = SerialPort::enumerate();
    for (const ComPortInfo& p : ports) {
        UsbPort u;
        u.port = p.port;
        u.desc = p.desc;
        out.push_back(u);
    }
#ifdef _WIN32
    if (out.empty()) return out;
    // Device identity of each present COM port: read from the device tree only, no port is opened.
    static const GUID kComPortInterface = {0x86E0D1E0, 0x8089, 0x11D0, {0x9C, 0xE4, 0x08, 0x00, 0x3E, 0x30, 0x1F, 0x73}};
    const HDEVINFO devs = SetupDiGetClassDevsA(&kComPortInterface, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (devs == INVALID_HANDLE_VALUE) return out;
    SP_DEVINFO_DATA dev = {};
    dev.cbSize = sizeof(dev);
    for (DWORD i = 0; SetupDiEnumDeviceInfo(devs, i, &dev); ++i) {
        char port_name[32] = {};
        const HKEY key = SetupDiOpenDevRegKey(devs, &dev, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
        if (key == INVALID_HANDLE_VALUE) continue;
        DWORD size = sizeof(port_name) - 1, type = 0;
        const bool have = RegQueryValueExA(key, "PortName", nullptr, &type, (LPBYTE)port_name, &size) == ERROR_SUCCESS;
        RegCloseKey(key);
        if (!have || !port_name[0]) continue;
        char instance[MAX_DEVICE_ID_LEN + 1] = {};
        if (!SetupDiGetDeviceInstanceIdA(devs, &dev, instance, MAX_DEVICE_ID_LEN, nullptr)) continue;
        UsbPort id;
        if (!parseUsbInstanceId(instance, id)) continue;
        if (id.serial.empty()) {
            // Composite device: the serial is on the parent ("USB\VID_303A&PID_1001\10:BD:A3:53:8C:0C").
            DEVINST parent = 0;
            char parent_id[MAX_DEVICE_ID_LEN + 1] = {};
            if (CM_Get_Parent(&parent, dev.DevInst, 0) == CR_SUCCESS &&
                CM_Get_Device_IDA(parent, parent_id, MAX_DEVICE_ID_LEN, 0) == CR_SUCCESS) {
                UsbPort up;
                if (parseUsbInstanceId(parent_id, up) && up.vid == id.vid && up.pid == id.pid) id.serial = up.serial;
            }
        }
        for (UsbPort& u : out) {
            if (upper(u.port) != upper(port_name)) continue;
            u.usb = true;
            u.vid = id.vid; u.pid = id.pid; u.serial = id.serial;
        }
    }
    SetupDiDestroyDeviceInfoList(devs);
#endif
    return out;
}

PortMatch matchBoardPort(const std::vector<UsbPort>& ports, const std::string& vid, const std::string& pid,
                         const std::string& serial) {
    PortMatch m;
    const std::string want_vid = upper(vid), want_pid = upper(pid), want_serial = normalizeFingerprint(serial);
    if (want_vid.empty() || want_pid.empty() || want_serial.empty()) { m.why = "no board identity to look for"; return m; }
    std::vector<std::string> hits;
    for (const UsbPort& p : ports) {
        if (!p.usb || upper(p.vid) != want_vid || upper(p.pid) != want_pid) continue;
        if (!p.serial.empty() && normalizeFingerprint(p.serial) == want_serial) hits.push_back(p.port);
        else m.same_kind.push_back(p.port);
    }
    if (hits.size() == 1) {
        m.found = true;
        m.port = hits[0];
        return m;
    }
    if (hits.size() > 1) {
        m.why = fmt("%d ports report the board serial %s; pick the port by hand", (int)hits.size(), serial.c_str());
        return m;
    }
    if (ports.empty()) m.why = IsDocumentationMode() ? "documentation mode: no serial port is listed" : "no serial port found";
    else if (!m.same_kind.empty()) {
        std::string list;
        for (const std::string& s : m.same_kind) list += (list.empty() ? "" : ", ") + s;
        m.why = "no port with the board serial " + serial + "; another board of the same kind is on " + list;
    } else m.why = "no port with USB id " + want_vid + ":" + want_pid + " serial " + serial;
    return m;
}

PortMatch matchBoardPort() { return matchBoardPort(listUsbPorts()); }

std::string normalizeFingerprint(const std::string& text) {
    std::string s = text;
    const std::string prefix = "FINGERPRINT:";
    if (upper(s).compare(0, prefix.size(), prefix) == 0) {
        s = s.substr(prefix.size());
        const size_t comma = s.find(',');
        if (comma != std::string::npos) s = s.substr(0, comma);
    }
    std::string out;
    for (char ch : s) {
        if (std::isxdigit((unsigned char)ch)) out += (char)std::toupper((unsigned char)ch);
        else if (ch == ':' || ch == '-' || ch == ' ' || ch == '\r' || ch == '\n' || ch == '\t') continue;
        else return {};      // anything else is not a MAC: no match
    }
    return out;
}

bool fingerprintMatches(const std::string& reported, const std::string& expected) {
    const std::string a = normalizeFingerprint(reported), b = normalizeFingerprint(expected);
    return a.size() == 12 && a == b;
}

}  // namespace tseq
