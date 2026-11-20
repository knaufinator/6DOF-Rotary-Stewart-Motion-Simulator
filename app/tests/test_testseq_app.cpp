// Unit tests for the Test Sequences app glue (app/src/test_sequence_app.*): lap load,
// pre-check, amplitude ladder, sequence build, worker job, export, board port match.
// No serial port, no hardware: the only board used is the simulated one, and the process
// puts itself in documentation mode so that no port is even listed.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "cJSON.h"

#include "automation.h"
#include "baked_run.h"
#include "r14_sim_board.h"
#include "test_sequence.h"
#include "test_sequence_app.h"

using namespace tseq;

static int g_checks = 0, g_failed = 0;
static const char* g_test = "";
#define CHECK(cond) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, g_test, #cond); } } while (0)
#define CHECK_MSG(cond, ...) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s : ", __FILE__, __LINE__, g_test, #cond); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define RUN(fn) do { g_test = #fn; const int before = g_failed; fn(); printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", #fn); fflush(stdout); } while (0)

static bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

static std::string readFile(const std::string& path) {
    std::ifstream f(std::filesystem::u8path(path), std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static int countLines(const std::string& text) {
    int n = 0;
    for (char c : text) if (c == '\n') ++n;
    return n;
}

static const Lap& repoLap() {
    static const Lap lap = loadLap(TSEQ_REPO_M6P);
    return lap;
}

static void glue_is_there_and_defaults() {
    CHECK(glueAvailable());
    const std::vector<double> ladder = defaultLadderLimits();
    CHECK(ladder.size() == 4 && ladder[0] == 2.0 && ladder[1] == 4.0 && ladder[2] == 6.0 && ladder[3] == 8.0);
    const Tune t = tuneLapAsProven();
    CHECK(t.rate == 200000 && t.lp_hz == 40.0 && t.interp && t.lead_ms == 0.0 && t.lead_tau_ms == 0.0);
    CHECK(t.interval_ms == 15 && t.stream_ms == 10);
    const BuildOptions o;
    CHECK(o.residual_tolerance == 0 && o.expected_fingerprint == "10BDA3538C0C" && o.mask == 1);
    const LapRequest rq;
    CHECK(rq.limit_deg == 8.0 && !rq.lead && rq.duration_s == 60.0 && rq.mask == 63);

    std::string why;
    CHECK(checkLadderLimits(ladder, why) && why.empty());
    CHECK(!checkLadderLimits({}, why) && !why.empty());
    CHECK(!checkLadderLimits({2.0, 2.0}, why));
    CHECK(!checkLadderLimits({4.0, 2.0}, why));
    CHECK(!checkLadderLimits({0.0, 2.0}, why));
    CHECK(!checkLadderLimits({2.0, 9.5}, why));
    CHECK(!checkLadderLimits({2.0, std::nan("")}, why));
    CHECK(!checkLadderLimits({1, 2, 3, 4, 5, 6, 7, 8, 9}, why));
    CHECK(checkLadderLimits({9.4}, why));
}

static void machine_and_ik() {
    const Machine m = defaultMachine();
    const baked::AxisRange r = axisRange(m.axis_scales);
    printf("       ranges at 100 %%: %.1f %.1f %.1f mm, %.2f %.2f %.2f deg\n", r.scale[0], r.scale[1], r.scale[2], r.scale[3], r.scale[4], r.scale[5]);
    for (int i = 0; i < 6; ++i) { CHECK(r.scale[i] > 0.0); CHECK(r.is_angle[i] == (i >= 3)); }
    const baked::IkFn ik = makeIk(m.geometry);
    double c[6];
    const double home[6] = {0, 0, 0, 0, 0, 0};
    CHECK(ik(home, c) == 0);
    for (int i = 0; i < 6; ++i) CHECK(c[i] == 0.0);
    // Pure heave moves all six arms the same way by the same amount.
    const double up[6] = {0, 0, 10.0, 0, 0, 0};
    CHECK(ik(up, c) == 0);
    for (int i = 1; i < 6; ++i) CHECK_MSG(std::fabs(c[i] - c[0]) < 2.0, "motor %d %.1f against %.1f", i, c[i], c[0]);
    CHECK(std::fabs(c[0]) > 100.0);
    // A pose far outside the workspace is a servo limit on every arm, never a silent number.
    const double far_away[6] = {0, 0, 5000.0, 0, 0, 0};
    CHECK(ik(far_away, c) == 63);

    // Sim form: um / urad in, whole pulses out, same geometry.
    const auto sim = simBoardIk(m.geometry);
    const double up_um[6] = {0, 0, 10000.0, 0, 0, 0};
    double cs[6];
    sim(up_um, cs);
    for (int i = 0; i < 6; ++i) { CHECK(cs[i] == std::round(cs[i])); }
    ik(up, c);
    for (int i = 0; i < 6; ++i) CHECK_MSG(std::fabs(cs[i] - c[i]) <= 0.5 + 1e-9, "motor %d sim %.1f app %.3f", i, cs[i], c[i]);
}

static void repo_lap_loads() {
    const Lap& lap = repoLap();
    CHECK_MSG(lap.ok, "%s: %s", TSEQ_REPO_M6P, lap.why.c_str());
    if (!lap.ok) return;
    CHECK(lap.file.version == 2 && lap.file.rate_hz == 50 && lap.file.count == 22886 && lap.file.name == "Nordschleife Lap 3");
    CHECK(lap.crc_ok);
    CHECK(std::fabs(lap.duration_s - 457.7) < 0.01);
    CHECK(lap.most_active_start_s >= 0.0 && lap.most_active_start_s <= lap.duration_s - 30.0);
    printf("       %s: %.1f s at %d Hz, most active 30 s at %.1f s\n", lap.file.name.c_str(), lap.duration_s, (int)lap.file.rate_hz, lap.most_active_start_s);

    const Lap none = loadLap("");
    CHECK(!none.ok && !none.why.empty());
    const Lap missing = loadLap("C:/6dof-build/WP3/there-is-no-such-lap.m6p");
    CHECK(!missing.ok && !missing.why.empty());

    const std::vector<double> starts = lapSliceStarts(lap.duration_s);
    const double want[8] = {0, 60, 120, 180, 240, 300, 360, 397};
    CHECK(starts.size() == 8);
    for (size_t i = 0; i < starts.size() && i < 8; ++i) CHECK_MSG(starts[i] == want[i], "slice %d starts at %.1f", (int)i, starts[i]);
    CHECK(lapSliceStarts(59.0).empty());
    CHECK(lapSliceStarts(60.0).size() == 1);
    CHECK(lapSliceStarts(120.0).size() == 2);
    CHECK(lapSliceStarts(100.0, 0.0).empty());

    // The default lap is found from the working directory when that is inside the repo.
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path before = fs::current_path(ec);
    const fs::path profile_dir = fs::path(TSEQ_REPO_M6P).parent_path();
    fs::current_path(profile_dir, ec);
    if (!ec) {
        const std::string found = findDefaultLap();
        CHECK_MSG(!found.empty() && fs::equivalent(fs::path(found), fs::path(TSEQ_REPO_M6P), ec), "found \"%s\"", found.c_str());
        fs::current_path(before, ec);
    }
}

static void most_active_30s_all_motors_8deg() {
    const Lap& lap = repoLap();
    if (!lap.ok) { CHECK(lap.ok); return; }
    const Machine m = defaultMachine();
    LapRequest rq;
    rq.most_active = true;
    rq.duration_s = 30.0;
    rq.mask = 63;
    rq.limit_deg = 8.0;
    rq.lead = false;
    const Precheck p = precheckLap(lap, m, rq, tuneLapAsProven());
    CHECK_MSG(p.ok, "%s", p.why.c_str());
    if (!p.ok) return;
    printf("       start %.1f s, scale %.4f, limited by %s, peak %.3f deg %.0f pulses/s, window %d, %d iterations\n",
           p.start_s, p.scale.scale, p.limiter.c_str(), p.peak_deg, p.peak_pps, p.check.window, p.scale.iterations);
    printf("       per motor deg:");
    for (int i = 0; i < 6; ++i) printf(" %.3f", p.scale.peak_deg[i]);
    printf("\n       per motor pulses/s:");
    for (int i = 0; i < 6; ++i) printf(" %.0f", p.scale.peak_pps[i]);
    printf("\n");
    CHECK(std::fabs(p.start_s - lap.most_active_start_s) < 1e-9);
    CHECK(p.scale.limited_by == baked::Limiter::Angle);
    CHECK(p.limiter == baked::limiterName(baked::Limiter::Angle));
    CHECK(p.scale.scale > 0.0 && p.scale.scale < 1.0);
    CHECK_MSG(p.peak_deg <= 8.0 + 1e-6 && p.peak_deg > 7.9, "peak %.4f deg", p.peak_deg);
    // Lead off: the window is the largest commanded count plus 56 pulses.
    double peak_counts = 0.0;
    for (int i = 0; i < 6; ++i) peak_counts = std::max(peak_counts, p.scale.peak_deg[i] * kPulsesPerDeg);
    CHECK(p.step.track != nullptr);
    if (p.step.track) {
        double track_peak = 0.0;
        for (int i = 0; i < 6; ++i) track_peak = std::max(track_peak, p.step.track->peak_counts[i]);
        CHECK_MSG(p.scale.window == (int)track_peak + 56, "window %d, peak %.2f", p.scale.window, track_peak);
        CHECK(std::fabs(track_peak - peak_counts) < 1.0);
    }
    CHECK_MSG(p.check.window == p.scale.window, "sequencer window %d, scale window %d", p.check.window, p.scale.window);
    CHECK(p.check.window <= kWindowMax && p.check.window > 5000);
    CHECK(p.peak_pps > 0.0 && p.peak_pps <= kRateMaxPps);
    CHECK(std::fabs(p.scale.duration_s - 30.0) < 0.05 && std::fabs(p.check.duration_s - 30.0) < 0.05);
    CHECK(p.step.source == Source::Baked && !p.step.lead);
    CHECK(has(p.step.label, "limit 8 deg") && has(p.step.label, "Nordschleife"));
    CHECK(p.mask == 63 && p.limit_deg == 8.0 && !p.lead);

    // The same request twice gives the same numbers.
    const Precheck q = precheckLap(lap, m, rq, tuneLapAsProven());
    CHECK(q.ok && q.scale.scale == p.scale.scale && q.check.window == p.check.window);
}

static void every_60s_slice_passes() {
    const Lap& lap = repoLap();
    if (!lap.ok) { CHECK(lap.ok); return; }
    const Machine m = defaultMachine();
    const Tune tune = tuneLapAsProven();
    for (double start : lapSliceStarts(lap.duration_s)) {
        LapRequest rq;
        rq.start_s = start;
        const Precheck p = precheckLap(lap, m, rq, tune);
        CHECK_MSG(p.ok, "slice %.0f: %s", start, p.why.c_str());
        if (!p.ok) continue;
        printf("       slice %3.0f s: scale %.4f (%s), peak %.3f deg, %.0f pulses/s, window %d\n",
               start, p.scale.scale, p.limiter.c_str(), p.peak_deg, p.peak_pps, p.check.window);
        CHECK(p.peak_deg <= 8.0 + 1e-6);
        CHECK(p.check.window <= kWindowMax);
        CHECK(p.peak_pps <= kRateMaxPps);
        CHECK(std::fabs(p.check.duration_s - 60.0) < 0.05);
        CHECK(p.scale.scale > 0.0 && p.scale.scale <= 1.0);
    }
}

static void ladder_scales_rise_with_the_limit() {
    const Lap& lap = repoLap();
    if (!lap.ok) { CHECK(lap.ok); return; }
    const Machine m = defaultMachine();
    std::string why;
    const std::vector<StepSpec> specs = lapLadderSpecs(TSEQ_REPO_M6P, true, 0.0, 30.0, defaultLadderLimits(), &why);
    CHECK_MSG(specs.size() == 4, "%s", why.c_str());
    BuildOptions opt;
    opt.mask = 63;
    const SequencePlan plan = buildSequence(specs, m, opt);
    CHECK_MSG(plan.ok, "%s", plan.why.c_str());
    CHECK(plan.rows.size() == 4);
    double last_scale = 0.0, last_peak = 0.0;
    int last_window = 0;
    for (size_t i = 0; i < plan.rows.size(); ++i) {
        const PlanRow& r = plan.rows[i];
        printf("       limit %.0f deg: scale %.4f (%s), peak %.3f deg, window %d\n", r.spec.limit_deg, r.scale, r.limiter.c_str(), r.peak_deg_max, r.window);
        CHECK(r.ok && r.baked);
        CHECK_MSG(r.scale > last_scale, "row %d scale %.4f after %.4f", (int)i, r.scale, last_scale);
        CHECK(r.peak_deg_max > last_peak && r.peak_deg_max <= r.spec.limit_deg + 1e-6);
        CHECK(r.window > last_window);
        CHECK(r.start_s == lap.most_active_start_s);
        last_scale = r.scale; last_peak = r.peak_deg_max; last_window = r.window;
    }
    if (plan.ok) {
        CHECK(plan.config.steps.size() == 4 && plan.config.mask == 63);
        CHECK(plan.config.residual_tolerance == 0 && plan.config.expected_fingerprint == kBoardFingerprint);
        CHECK(!plan.config.operator_present);          // never set by the glue
        CHECK(plan.config.tune.lead_ms == 0.0 && plan.config.tune.interval_ms == 15 && plan.config.tune.stream_ms == 10);
        for (const Step& s : plan.config.steps) CHECK(s.source == Source::Baked && s.track && !s.lead);
        CHECK(std::fabs(plan.total_s - 120.0) < 0.2);
    }
    // Linear in the limit: the 4 deg factor is close to twice the 2 deg one (the IK is not quite linear).
    if (plan.rows.size() == 4 && plan.rows[0].ok && plan.rows[1].ok)
        CHECK_MSG(std::fabs(plan.rows[1].scale / plan.rows[0].scale - 2.0) < 0.1, "ratio %.3f", plan.rows[1].scale / plan.rows[0].scale);

    CHECK(lapLadderSpecs(TSEQ_REPO_M6P, true, 0.0, 30.0, {4.0, 2.0}, &why).empty() && !why.empty());
    CHECK(lapLadderSpecs(TSEQ_REPO_M6P, true, 0.0, 30.0, {2.0, 12.0}, &why).empty() && !why.empty());
}

static void precheck_refusals() {
    const Lap& lap = repoLap();
    if (!lap.ok) { CHECK(lap.ok); return; }
    const Machine m = defaultMachine();
    const Tune tune = tuneLapAsProven();
    LapRequest base;
    base.most_active = true;
    base.duration_s = 5.0;
    { const Precheck p = precheckLap(lap, m, base, tune); CHECK_MSG(p.ok, "%s", p.why.c_str()); }
    { LapRequest r = base; r.mask = 0; const Precheck p = precheckLap(lap, m, r, tune); CHECK(!p.ok && !p.why.empty() && !p.step.track); }
    { LapRequest r = base; r.mask = 64; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.mask = 62; const Precheck p = precheckLap(lap, m, r, tune); CHECK(!p.ok && has(p.why, "motor 0")); }
    { LapRequest r = base; r.limit_deg = 0.0; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.limit_deg = -2.0; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.limit_deg = 9.5; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.limit_deg = std::nan(""); CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.duration_s = 2.0; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.duration_s = 601.0; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.most_active = false; r.start_s = -1.0; CHECK(!precheckLap(lap, m, r, tune).ok); }
    { LapRequest r = base; r.most_active = false; r.start_s = 455.0; const Precheck p = precheckLap(lap, m, r, tune); CHECK(!p.ok && has(p.why, "past the end")); }
    { LapRequest r = base; r.lead = true; const Precheck p = precheckLap(lap, m, r, tune); CHECK(!p.ok && has(p.why, "lead")); }
    { Lap bad; const Precheck p = precheckLap(bad, m, base, tune); CHECK(!p.ok && !p.why.empty()); }
    // An entity without geometry ranges is refused, not scaled against zeros.
    { Machine z = m; for (int i = 0; i < 6; ++i) z.axis_scales.scale[i] = 0.0f; CHECK(!precheckLap(lap, z, base, tune).ok); }
    // Lead on with tune A's lead: the window is the led one (larger than the plain one).
    {
        const Tune a;      // lead 24 ms, smoothing 4 ms
        LapRequest r = base; r.lead = true;
        const Precheck led = precheckLap(lap, m, r, a);
        const Precheck plain = precheckLap(lap, m, base, tune);
        CHECK_MSG(led.ok, "%s", led.why.c_str());
        if (led.ok && plain.ok) {
            CHECK(led.step.lead && led.check.window == led.scale.window);
            CHECK_MSG(led.check.window > plain.check.window || led.scale.scale < plain.scale.scale, "led window %d scale %.4f, plain window %d scale %.4f",
                      led.check.window, led.scale.scale, plain.check.window, plain.scale.scale);
        }
    }
    // A cancel flag that is already set stops the scale search.
    {
        std::atomic<bool> cancel{true};
        const Precheck p = precheckLap(lap, m, base, tune, &cancel);
        CHECK(!p.ok && p.why == "cancelled" && !p.step.track && !p.scale.track);
    }
}

static void presets_and_build() {
    const Machine m = defaultMachine();
    CHECK(presets().size() == 4);
    std::vector<StepSpec> specs;
    Tune tune;
    std::string why;

    CHECK(presetSpecs("heave_rampup", "", specs, tune, why));
    CHECK(specs.size() == presetHeaveRampUp().size() && !specs.empty());
    CHECK(tune.lead_ms == 24.0);
    {
        BuildOptions opt;
        opt.tune = tune;
        opt.mask = 63;
        const SequencePlan plan = buildSequence(specs, m, opt);
        CHECK_MSG(plan.ok, "%s", plan.why.c_str());
        CHECK(plan.rows.size() == specs.size());
        for (size_t i = 0; i < plan.rows.size(); ++i) {
            const PlanRow& r = plan.rows[i];
            CHECK(r.ok && !r.baked && r.window > 0 && r.peak_deg_max == specs[i].amp_deg && r.step.source == Source::Sine);
            CHECK(r.step.lead == specs[i].lead);
        }
        CHECK(plan.total_s > 0.0);
    }
    CHECK(presetSpecs("larger_faster", "", specs, tune, why) && specs.size() == presetLargerFaster().size());

    CHECK_MSG(presetSpecs("lap_ladder", TSEQ_REPO_M6P, specs, tune, why), "%s", why.c_str());
    CHECK(specs.size() == 4 && tune.lead_ms == 0.0);
    for (size_t i = 0; i < specs.size(); ++i)
        CHECK(specs[i].source == Source::Baked && specs[i].most_active && specs[i].duration_s == 30.0 && !specs[i].lead && specs[i].limit_deg == 2.0 * (double)(i + 1));

    CHECK_MSG(presetSpecs("lap_as_proven", TSEQ_REPO_M6P, specs, tune, why), "%s", why.c_str());
    CHECK(specs.size() == 8 && tune.lead_ms == 0.0);
    for (const StepSpec& s : specs) CHECK(s.source == Source::Baked && !s.most_active && s.duration_s == 60.0 && s.limit_deg == 8.0 && !s.lead);
    if (specs.size() == 8) CHECK(specs[0].start_s == 0.0 && specs[7].start_s == 397.0);

    CHECK(!presetSpecs("no_such_preset", "", specs, tune, why) && specs.empty() && has(why, "unknown preset"));
    CHECK(!presetSpecs("lap_as_proven", "C:/6dof-build/WP3/there-is-no-such-lap.m6p", specs, tune, why) && !why.empty());

    // Build refusals: nothing in config, first failing row named.
    BuildOptions opt;
    opt.mask = 63;
    {
        const SequencePlan plan = buildSequence({}, m, opt);
        CHECK(!plan.ok && !plan.why.empty() && plan.config.steps.empty());
    }
    {
        BuildOptions o = opt; o.mask = 62;
        CHECK(!buildSequence({sineSpec(2.0, 0.5, 6.0, true)}, m, o).ok);
        o.mask = 0;
        CHECK(!buildSequence({sineSpec(2.0, 0.5, 6.0, true)}, m, o).ok);
    }
    {
        BuildOptions o = opt; o.residual_tolerance = -1;
        CHECK(!buildSequence({sineSpec(2.0, 0.5, 6.0, false)}, m, o).ok);
        o.residual_tolerance = 65;
        CHECK(!buildSequence({sineSpec(2.0, 0.5, 6.0, false)}, m, o).ok);
    }
    {
        // Row 2 is over the 10 deg amplitude limit of the core.
        const SequencePlan plan = buildSequence({sineSpec(2.0, 0.5, 6.0, false), sineSpec(12.0, 0.5, 6.0, false)}, m, opt);
        CHECK(!plan.ok && has(plan.why, "row 2") && plan.rows.size() == 2 && plan.rows[0].ok && !plan.rows[1].ok);
        CHECK(plan.config.steps.empty());
    }
    {
        const SequencePlan plan = buildSequence({sineSpec(std::nan(""), 0.5, 6.0, false)}, m, opt);
        CHECK(!plan.ok && plan.config.steps.empty());
    }
    {
        const SequencePlan plan = buildSequence({bakedSpec("C:/6dof-build/WP3/there-is-no-such-lap.m6p", 0.0, 5.0)}, m, opt);
        CHECK(!plan.ok && has(plan.why, "row 1") && plan.config.steps.empty());
    }
    {
        // Mixed list: a sine row and a short lap row, with progress reports in order.
        std::vector<double> fractions;
        std::vector<std::string> texts;
        const SequencePlan plan = buildSequence({sineSpec(2.0, 0.5, 6.0, false), bakedMostActiveSpec(TSEQ_REPO_M6P, 5.0, 4.0)}, m, opt,
            [&](double f, const std::string& t) { fractions.push_back(f); texts.push_back(t); });
        CHECK_MSG(plan.ok, "%s", plan.why.c_str());
        CHECK(plan.rows.size() == 2 && plan.config.steps.size() == 2);
        CHECK(fractions.size() == 3 && fractions.front() == 0.0 && fractions.back() == 1.0);
        for (size_t i = 1; i < fractions.size(); ++i) CHECK(fractions[i] >= fractions[i - 1]);
        if (texts.size() == 3) CHECK(has(texts[0], "row 1 of 2") && has(texts[1], "row 2 of 2"));
    }
}

static void plan_job_runs_and_cancels() {
    const Machine m = defaultMachine();
    BuildOptions opt;
    opt.mask = 63;
    PlanJob job;
    SequencePlan plan;
    CHECK(job.status().state == PlanJob::State::Idle && !job.running() && !job.result(plan));

    // A short job to its end.
    CHECK(job.start({bakedMostActiveSpec(TSEQ_REPO_M6P, 5.0, 4.0), bakedMostActiveSpec(TSEQ_REPO_M6P, 5.0, 8.0)}, m, opt));
    job.wait();
    PlanJob::Status st = job.status();
    CHECK(st.state == PlanJob::State::Done && st.fraction == 1.0 && st.serial == 1 && !job.running());
    CHECK(job.result(plan));
    CHECK_MSG(plan.ok && plan.rows.size() == 2, "%s", plan.why.c_str());
    if (plan.rows.size() == 2) CHECK(plan.rows[1].scale > plan.rows[0].scale);

    // A failing job is Done with ok = false and the reason as the status text.
    CHECK(job.start({sineSpec(12.0, 0.5, 6.0, false)}, m, opt));
    job.wait();
    st = job.status();
    CHECK(st.state == PlanJob::State::Done && st.serial == 2 && has(st.text, "row 1"));
    CHECK(job.result(plan) && !plan.ok);

    // A long job (the whole lap, eight 60 s slices) cancelled while it runs.
    std::vector<StepSpec> specs;
    Tune tune;
    std::string why;
    CHECK(presetSpecs("lap_as_proven", TSEQ_REPO_M6P, specs, tune, why));
    CHECK(job.start(specs, m, opt));
    CHECK(!job.start(specs, m, opt));             // one job at a time
    CHECK(job.running());
    CHECK(!job.result(plan));                     // no stale plan while a job runs
    const auto t0 = std::chrono::steady_clock::now();
    while (job.status().fraction <= 0.0 && job.running() &&
           std::chrono::steady_clock::now() - t0 < std::chrono::seconds(60))
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    job.cancel();
    const auto t1 = std::chrono::steady_clock::now();
    job.wait();
    const double cancel_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
    st = job.status();
    printf("       cancel took %.1f ms, state %d, fraction %.3f\n", cancel_ms, (int)st.state, st.fraction);
    CHECK(st.state == PlanJob::State::Cancelled && st.serial == 3 && !job.running());
    CHECK(!job.result(plan));
    CHECK_MSG(cancel_ms < 2000.0, "%.1f ms", cancel_ms);

    // And it can be used again afterwards.
    CHECK(job.start({sineSpec(2.0, 0.5, 6.0, false)}, m, opt));
    job.wait();
    CHECK(job.status().state == PlanJob::State::Done && job.result(plan) && plan.ok);

    // Destroying a running job cancels and joins it.
    {
        PlanJob scoped;
        CHECK(scoped.start(specs, m, opt));
    }
    CHECK(true);
}

static void export_files_parse() {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path dir = fs::temp_directory_path(ec) / "tseq-wp3-export-test";
    fs::remove_all(dir, ec);
    const std::string folder = (dir / "nested").generic_string();

    ExportData d;
    d.meta.utc = "2026-11-19T12:34:56Z";
    d.meta.entity = "bench \"mini\"";
    d.meta.port = "sim";
    d.meta.fingerprint = "10BDA3538C0C";
    d.meta.mask = 63;
    d.meta.tune = tuneLapAsProven();
    d.meta.note = "unit test";
    for (int i = 0; i < 2; ++i) {
        StepResult r;
        r.index = i;
        r.mask = 63;
        r.step.source = Source::Baked;
        r.step.lead = false;
        r.step.label = i ? "lap 60 s, limit 8 deg" : "lap, \"quoted\", limit 2 deg";
        r.verdict = i ? Verdict::PassWarn : Verdict::Pass;
        r.reason = i ? "pad residual 2" : "";
        r.amp_pulses = 5555; r.window = 5611;
        r.residual_valid = true; r.pad_residual = i ? 2 : 0;
        r.duration_s = 60.0;
        r.utc = "2026-11-19T12:35:00Z";
        d.results.push_back(r);
    }
    for (int i = 0; i < 50; ++i) {
        Sample s;
        s.step = i / 25; s.t = i * 0.03; s.cmd = 10.0 * i; s.pos = 10 * i; s.target = 10 * i + 1; s.pad = 10 * i;
        d.samples.push_back(s);
    }
    d.events = {"12:34:56 sequence started", "12:35:56 step 1 pass"};

    const ExportOutcome o = exportRun(folder, d);
    CHECK_MSG(o.ok, "%s", o.why.c_str());
    CHECK(o.files.size() == 4);
    if (o.ok && o.files.size() == 4) {
        CHECK(has(o.files[0], "testseq-20261119T123456Z-results.csv"));
        CHECK(has(o.files[1], "testseq-20261119T123456Z-results.json"));
        CHECK(has(o.files[2], "testseq-20261119T123456Z-samples.csv"));
        CHECK(has(o.files[3], "testseq-20261119T123456Z-events.txt"));
        const std::string csv = readFile(o.files[0]), json = readFile(o.files[1]), samples = readFile(o.files[2]), events = readFile(o.files[3]);
        CHECK(csv == resultsCsv(d.results) && !csv.empty());
        CHECK_MSG(countLines(csv) == 3, "%d lines", countLines(csv));          // header + 2 rows
        // Every CSV row has as many fields as the header (quotes respected).
        {
            auto fields = [](const std::string& line) { int n = 1; bool q = false; for (char c : line) { if (c == '"') q = !q; else if (c == ',' && !q) ++n; } return n; };
            std::istringstream in(csv);
            std::string line;
            int want = -1, rows = 0;
            while (std::getline(in, line)) { if (line.empty()) continue; const int n = fields(line); if (want < 0) want = n; else { ++rows; CHECK_MSG(n == want, "row has %d fields, header %d", n, want); } }
            CHECK(rows == 2 && want > 10);
        }
        CHECK_MSG(countLines(samples) == 51, "%d lines", countLines(samples)); // header + 50 samples
        CHECK(samples == samplesCsv(d.samples));
        CHECK(events == "12:34:56 sequence started\n12:35:56 step 1 pass\n");
        cJSON* root = cJSON_Parse(json.c_str());
        CHECK(root != nullptr);
        if (root) {
            // The results are somewhere in the document as an array of two objects.
            int arrays_of_two = 0;
            for (cJSON* it = root->child; it; it = it->next)
                if (cJSON_IsArray(it) && cJSON_GetArraySize(it) == 2 && cJSON_IsObject(cJSON_GetArrayItem(it, 0))) ++arrays_of_two;
            CHECK_MSG(arrays_of_two >= 1, "no results array of two objects in the JSON");
            char* printed = cJSON_PrintUnformatted(root);
            if (printed) { CHECK(has(printed, "10BDA3538C0C") && has(printed, "2026-11-19T12:34:56Z")); cJSON_free(printed); }
            cJSON_Delete(root);
        }
    }

    // A second export with the same stamp does not overwrite the first.
    const ExportOutcome again = exportRun(folder, d);
    CHECK(again.ok && again.files.size() == 4);
    if (again.ok && o.ok && again.files.size() == 4 && o.files.size() == 4) {
        CHECK(again.files[0] != o.files[0] && has(again.files[0], "testseq-20261119T123456Z-2-results.csv"));
        CHECK(fs::exists(fs::u8path(o.files[0]), ec) && fs::exists(fs::u8path(again.files[0]), ec));
    }
    int files = 0;
    for (auto it = fs::directory_iterator(fs::u8path(folder), ec); !ec && it != fs::directory_iterator(); it.increment(ec)) ++files;
    CHECK_MSG(files == 8, "%d files", files);

    // No stamp given: the current UTC time is used.
    ExportData e = d;
    e.meta.utc.clear();
    const std::string now = utcNow();
    CHECK(now.size() == 20 && now[4] == '-' && now[10] == 'T' && now.back() == 'Z');
    const ExportOutcome stamped = exportRun(folder, e);
    CHECK(stamped.ok && stamped.files.size() == 4 && has(stamped.files[0], "testseq-20"));
    // An empty run still exports (headers only).
    const ExportOutcome empty = exportRun(folder, ExportData{});
    CHECK(empty.ok);

    CHECK(!exportRun("", d).ok);
    // A folder path that is a file is refused.
    if (o.ok && !o.files.empty()) { const ExportOutcome bad = exportRun(o.files[0], d); CHECK(!bad.ok && !bad.why.empty()); }
    fs::remove_all(dir, ec);
}

// The export says "simulated" from the results it holds, not from the link at export time.
static void export_link_comes_from_the_results() {
    auto result = [](const char* port, const char* board, bool sim) {
        StepResult r;
        r.verdict = Verdict::Pass;
        r.port = port; r.fingerprint = board; r.sim = sim;
        return r;
    };
    auto base = []() {
        ExportData d;
        d.meta.utc = "2026-11-19T12:34:56Z";
        d.meta.note = "operator note";
        d.meta.version_line = "VERSION:x"; d.meta.config_line = "COM_CONFIG:rev=9"; d.meta.fixture_line = "FIXTURE:y";
        return d;
    };
    const LiveLink none;
    LiveLink real; real.port = "COM10"; real.fingerprint = "10BDA3538C0C";
    LiveLink sim; sim.port = "sim"; sim.fingerprint = "51D000000001"; sim.sim = true;

    // Sim results, link closed since: still a simulated export.
    {
        ExportData d = base();
        d.results.push_back(result("sim", "51D000000001", true));
        const ExportLink l = stampExportLink(d, none);
        CHECK(l.sim && !l.mixed && l.known && l.port == "sim" && l.fingerprint == "51D000000001");
        CHECK(d.meta.sim && !d.meta.mixed_links && d.meta.port == "sim" && d.meta.fingerprint == "51D000000001");
        CHECK_MSG(d.meta.note.compare(0, 15, "SIMULATED BOARD") == 0 && has(d.meta.note, "operator note"), "%s", d.meta.note.c_str());
        CHECK(d.meta.version_line.empty() && d.meta.config_line.empty() && d.meta.fixture_line.empty());
        const std::string json = resultsJson(d.meta, d.results, d.dir);
        CHECK(has(json, "\"sim\": true,\n") && has(json, "\"mixed_links\": false") && has(json, "SIMULATED BOARD"));
        cJSON* root = cJSON_Parse(json.c_str());
        CHECK(root && cJSON_IsTrue(cJSON_GetObjectItem(root, "sim")) && cJSON_IsFalse(cJSON_GetObjectItem(root, "mixed_links")));
        if (root) cJSON_Delete(root);
    }
    // Sim results, a real link open now: not passed off as COM10, and COM10's lines are not attached.
    {
        ExportData d = base();
        d.results.push_back(result("sim", "51D000000001", true));
        d.results.push_back(result("sim", "51D000000001", true));
        const ExportLink l = stampExportLink(d, real);
        CHECK(l.sim && !l.mixed && l.known && d.meta.port == "sim" && d.meta.sim);
        CHECK(has(d.meta.note, "SIMULATED BOARD") && d.meta.version_line.empty() && d.meta.config_line.empty());
    }
    // Real results, the sim link open now: a hardware export, no simulated mark.
    {
        ExportData d = base();
        d.results.push_back(result("COM10", "10BDA3538C0C", false));
        const ExportLink l = stampExportLink(d, sim);
        CHECK(!l.sim && !l.mixed && l.known && d.meta.port == "COM10" && d.meta.fingerprint == "10BDA3538C0C" && !d.meta.sim);
        CHECK_MSG(d.meta.note == "operator note", "%s", d.meta.note.c_str());
        CHECK(d.meta.version_line.empty());                 // the sim board's lines are not this board's
        CHECK(has(resultsJson(d.meta, d.results, d.dir), "\"sim\": false,\n"));
    }
    // Real results on the link still open: the link's lines stay.
    {
        ExportData d = base();
        d.results.push_back(result("COM10", "10BDA3538C0C", false));
        const ExportLink l = stampExportLink(d, real);
        CHECK(!l.sim && l.known && d.meta.note == "operator note");
        CHECK(d.meta.version_line == "VERSION:x" && d.meta.config_line == "COM_CONFIG:rev=9" && d.meta.fixture_line == "FIXTURE:y");
        LiveLink lower = real; lower.port = "com10";
        ExportData e = base();
        e.results.push_back(result("COM10", "10BDA3538C0C", false));
        stampExportLink(e, lower);
        CHECK(e.meta.version_line == "VERSION:x");
    }
    // Both kinds in one export: marked as mixed and as (partly) simulated.
    {
        ExportData d = base();
        d.results.push_back(result("sim", "51D000000001", true));
        d.results.push_back(result("COM10", "10BDA3538C0C", false));
        const ExportLink l = stampExportLink(d, real);
        CHECK(l.sim && l.mixed && !l.known && l.port == "mixed" && l.fingerprint.empty());
        CHECK(d.meta.sim && d.meta.mixed_links && d.meta.port == "mixed");
        CHECK_MSG(has(d.meta.note, "SIMULATED BOARD in some steps") && has(d.meta.note, "MIXED LINKS") && has(d.meta.note, "operator note"),
                  "%s", d.meta.note.c_str());
        CHECK(d.meta.version_line.empty());
        const std::string json = resultsJson(d.meta, d.results, d.dir);
        CHECK(has(json, "\"mixed_links\": true"));
        const std::string csv = resultsCsv(d.results);    // each row still says where it is from
        CHECK(has(csv, "\"sim\",\"51D000000001\",1") && has(csv, "\"COM10\",\"10BDA3538C0C\",0"));
    }
    // Two real boards: mixed, not simulated.
    {
        ExportData d = base();
        d.results.push_back(result("COM10", "10BDA3538C0C", false));
        d.results.push_back(result("COM10", "AAAAAAAAAAAA", false));
        const ExportLink l = stampExportLink(d, real);
        CHECK(!l.sim && l.mixed && has(d.meta.note, "MIXED LINKS") && !has(d.meta.note, "SIMULATED"));
    }
    // A result nobody stamped is not passed off as the open link's.
    {
        ExportData d = base();
        d.results.push_back(result("", "", false));
        const ExportLink l = stampExportLink(d, real);
        CHECK(!l.known && !l.mixed && d.meta.port.empty() && has(d.meta.note, "BOARD NOT KNOWN") && d.meta.version_line.empty());
        ExportData e = base();
        e.results.push_back(result("", "", false));
        e.results.push_back(result("COM10", "10BDA3538C0C", false));
        CHECK(stampExportLink(e, real).mixed && e.meta.mixed_links);
    }
    // No result at all (samples and events only): the open link says where they are from.
    {
        ExportData d = base();
        const ExportLink l = stampExportLink(d, sim);
        CHECK(l.sim && l.known && d.meta.port == "sim" && has(d.meta.note, "SIMULATED BOARD") && d.meta.version_line == "VERSION:x");
        ExportData e = base();
        const ExportLink m = stampExportLink(e, real);
        CHECK(!m.sim && m.known && e.meta.port == "COM10" && e.meta.note == "operator note");
        ExportData f = base();
        const ExportLink n = stampExportLink(f, none);
        CHECK(!n.sim && !n.known && !n.mixed && f.meta.port.empty() && has(f.meta.note, "BOARD NOT KNOWN"));
    }
}

// The entity's HIL auto-connect next to a Test Sequences link or reservation.
static void hil_auto_connect_keeps_off_the_testseq_port() {
    const std::vector<std::string> ports = {"COM3", "COM10"};
    // Nobody else: first port listed, as before.
    CHECK(hilAutoDetectPort(ports, "") == "COM3");
    CHECK(hilAutoDetectPort({"", "COM7"}, "") == "COM7");
    CHECK(hilAutoDetectPort({}, "").empty());
    // Test Sequences holds or reserves the board: no other port is picked (and so none is kept).
    CHECK(hilAutoDetectPort(ports, "COM10").empty());
    CHECK(hilAutoDetectPort({"COM3"}, "COM10").empty());
    CHECK(hilAutoDetectPort(ports, "COM99").empty());
    // A configured port is opened unless it is that port.
    CHECK(hilAutoConnectAllowed("COM3", ""));
    CHECK(hilAutoConnectAllowed("COM3", "COM10"));
    CHECK(!hilAutoConnectAllowed("COM10", "COM10"));
    CHECK(!hilAutoConnectAllowed("com10", "COM10"));
    CHECK(!hilAutoConnectAllowed("COM10", "com10"));
    CHECK(!hilAutoConnectAllowed("", ""));
    CHECK(!hilAutoConnectAllowed("", "COM10"));
}

static void board_port_match() {
    UsbPort u;
    // The IDs Windows reports for the bench board (composite parent and its serial interface).
    CHECK(parseUsbInstanceId("USB\\VID_303A&PID_1001\\10:BD:A3:53:8C:0C", u));
    CHECK(u.usb && u.vid == "303A" && u.pid == "1001" && u.serial == "10:BD:A3:53:8C:0C");
    CHECK(parseUsbInstanceId("USB\\VID_303A&PID_1001&MI_00\\7&24F2BE17&0&0000", u));
    CHECK(u.usb && u.vid == "303A" && u.pid == "1001" && u.serial.empty());
    CHECK(parseUsbInstanceId("usb\\vid_303a&pid_1001\\10:bd:a3:53:8c:0c", u) && u.vid == "303A" && u.serial == "10:BD:A3:53:8C:0C");
    CHECK(parseUsbInstanceId("USB\\VID_1A86&PID_7523\\5&2A1B3C4D&0&3", u) && u.vid == "1A86" && u.serial.empty());
    CHECK(!parseUsbInstanceId("BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0000\\7&1A2B3C&0&000000000000_00000000", u) && !u.usb);
    CHECK(!parseUsbInstanceId("", u));
    CHECK(!parseUsbInstanceId("USB\\VID_30", u));
    CHECK(!parseUsbInstanceId("USB\\VID_30ZZ&PID_1001\\X", u));

    auto port = [](const char* name, const char* vid, const char* pid, const char* serial) {
        UsbPort p; p.port = name; p.usb = vid[0] != 0; p.vid = vid; p.pid = pid; p.serial = serial; return p;
    };
    const UsbPort bt = port("COM3", "", "", "");
    const UsbPort board = port("COM10", "303A", "1001", "10:BD:A3:53:8C:0C");
    const UsbPort other = port("COM11", "303A", "1001", "AA:BB:CC:DD:EE:FF");
    const UsbPort no_serial = port("COM12", "303A", "1001", "");
    const UsbPort ch340 = port("COM13", "1A86", "7523", "");

    PortMatch m = matchBoardPort({bt, ch340, board, other});
    CHECK(m.found && m.port == "COM10" && m.why.empty());
    CHECK(m.same_kind.size() == 1 && m.same_kind[0] == "COM11");
    // Lower case and no colons in the wanted serial still match.
    m = matchBoardPort({board}, "303a", "1001", "10bda3538c0c");
    CHECK(m.found && m.port == "COM10");
    // Another board of the same kind is never taken for the bench board.
    m = matchBoardPort({bt, other, no_serial});
    CHECK(!m.found && m.port.empty() && m.same_kind.size() == 2 && has(m.why, "COM11") && has(m.why, "COM12"));
    m = matchBoardPort({bt, ch340});
    CHECK(!m.found && m.port.empty() && m.same_kind.empty() && !m.why.empty());
    m = matchBoardPort(std::vector<UsbPort>{});
    CHECK(!m.found && !m.why.empty());
    // Two ports with the board serial: refuse to choose.
    UsbPort twin = board; twin.port = "COM14";
    m = matchBoardPort({board, twin});
    CHECK(!m.found && m.port.empty() && has(m.why, "2 ports"));
    // Nothing to look for is not a match.
    m = matchBoardPort({board}, "303A", "1001", "");
    CHECK(!m.found);
    // A port whose identity was not read (usb false) never matches, whatever its fields say.
    UsbPort unread = board; unread.usb = false;
    CHECK(!matchBoardPort({unread}).found);

    CHECK(normalizeFingerprint("10:bd:a3:53:8c:0c") == "10BDA3538C0C");
    CHECK(normalizeFingerprint("FINGERPRINT:10BDA3538C0C,fw=abc") == "10BDA3538C0C");
    CHECK(normalizeFingerprint("not a mac").empty());
    CHECK(fingerprintMatches("10BDA3538C0C"));
    CHECK(fingerprintMatches("FINGERPRINT:10bda3538c0c"));
    CHECK(fingerprintMatches("10:BD:A3:53:8C:0C", "10BDA3538C0C"));
    CHECK(!fingerprintMatches("10BDA3538C0D"));
    CHECK(!fingerprintMatches(""));
    CHECK(!fingerprintMatches("", ""));
    CHECK(!fingerprintMatches("10BDA3", "10BDA3"));
    CHECK(!fingerprintMatches("10BDA3538C0C", ""));

    // Documentation mode (set by main): no port is listed, so none is matched.
    CHECK(IsDocumentationMode());
    CHECK(listUsbPorts().empty());
    m = matchBoardPort();
    CHECK(!m.found && m.port.empty() && has(m.why, "documentation mode"));
}

// A reply payload may hold several lines; Sequencer::onLine takes one.
static std::vector<std::string> splitLines(const std::string& payload) {
    std::vector<std::string> out;
    size_t a = 0;
    while (a <= payload.size()) {
        size_t b = payload.find('\n', a);
        if (b == std::string::npos) b = payload.size();
        std::string l = payload.substr(a, b - a);
        while (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty()) out.push_back(l);
        a = b + 1;
    }
    return out;
}

// The plan the glue builds, run by the sequencer against the simulated board whose IK is
// the same entity geometry (virtual time, one thread).
static void built_lap_step_runs_on_the_sim_board() {
    const Machine m = defaultMachine();
    BuildOptions opt;
    opt.mask = 63;
    opt.pause_s = 0.5;
    SequencePlan plan = buildSequence({bakedMostActiveSpec(TSEQ_REPO_M6P, 5.0, 2.0)}, m, opt);
    CHECK_MSG(plan.ok, "%s", plan.why.c_str());
    if (!plan.ok) return;

    double now = 100.0;
    r14sim::SimTransport tr([&] { return now; });
    tr.withBoard([&](r14sim::SimBoard& b) { b.ik = simBoardIk(m.geometry); return 0; });
    int send_failures = 0;
    Sequencer seq([&](const std::string& c) { if (!tr.sendCommand(c.c_str())) ++send_failures; });
    uint32_t token = 1000;
    seq.setTokenSource([&] { return token++; });

    SequenceConfig cfg = plan.config;
    cfg.operator_present = true;       // simulated board only
    std::string why;
    const bool started = seq.startSequence(cfg, now, &why);
    CHECK_MSG(started, "%s", why.c_str());
    if (!started) return;
    const double end = now + 120.0;
    while (seq.active() && now < end) {
        now += 0.001;
        seq.tick(now);
        for (const std::string& p : tr.drainLines())
            for (const std::string& l : splitLines(p)) seq.onLine(l, now);
    }
    CHECK_MSG(!seq.active(), "phase %s", phaseName(seq.phase()));
    const Snapshot s = seq.snapshot(now);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        const StepResult& r = s.results[0];
        printf("       sim run: %s%s%s, window %d, peak %+ld %+ld, pad residual %ld, poses %d, not_clean %d\n", verdictName(r.verdict),
               r.reason.empty() ? "" : " - ", r.reason.c_str(), r.window, r.peak_pos, r.peak_neg, r.pad_residual, r.poses_sent, (int)r.not_clean);
        CHECK_MSG(r.verdict == Verdict::Pass, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.window == plan.rows[0].window);
        CHECK(r.residual_valid && r.pad_residual == 0 && r.final_pos == 0);
        CHECK(!r.not_clean);
        CHECK(r.poses_sent > 400);
    }
    CHECK(send_failures == 0);
}

int main() {
    // No port may be listed or opened by this test, whatever is plugged in.
#ifdef _WIN32
    _putenv_s("STEWART_DOCUMENTATION_MODE", "1");
#else
    setenv("STEWART_DOCUMENTATION_MODE", "1", 1);
#endif
    RUN(glue_is_there_and_defaults);
    RUN(machine_and_ik);
    RUN(repo_lap_loads);
    RUN(most_active_30s_all_motors_8deg);
    RUN(every_60s_slice_passes);
    RUN(ladder_scales_rise_with_the_limit);
    RUN(precheck_refusals);
    RUN(presets_and_build);
    RUN(plan_job_runs_and_cancels);
    RUN(export_files_parse);
    RUN(export_link_comes_from_the_results);
    RUN(hil_auto_connect_keeps_off_the_testseq_port);
    RUN(board_port_match);
    RUN(built_lap_step_runs_on_the_sim_board);
    printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
