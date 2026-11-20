// Unit tests for the Test Sequences core (app/src/test_sequence.*) and the baked-run
// source (app/src/baked_run.*): limits, reply parsers, the .m6p reader, the pre-run
// scaling, and the state machine run against a fake of the R14 commissioning firmware.
// The fake uses the firmware's own admission model (controller/include/R14CommissionModel.h,
// included read-only), so REF / ARM / KEEP / TRACK / POSE / DISARM are accepted and
// rejected by the same rules as on the board. No serial port, no hardware.

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "R14CommissionModel.h"
#include "baked_run.h"
#include "r14_sim_board.h"
#include "test_sequence.h"

extern "C" {
#include "InverseKinematics.h"
}
#include "AxisScaling.h"

using namespace tseq;

static int g_checks = 0, g_failed = 0;
static const char* g_test = "";
#define CHECK(cond) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, g_test, #cond); } } while (0)
#define CHECK_MSG(cond, ...) do { ++g_checks; if (!(cond)) { ++g_failed; printf("  FAIL %s:%d [%s] %s : ", __FILE__, __LINE__, g_test, #cond); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define RUN(fn) do { g_test = #fn; const int before = g_failed; fn(); printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", #fn); } while (0)

static std::string sfmt(const char* f, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}
static bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

// ---------------------------------------------------------------------------------
// Fake firmware
// ---------------------------------------------------------------------------------

// The fake firmware (former FakeBoard) and its fake IK live in app/src/r14_sim_board.*
// so the link driver tests and the app's "sim" port use the same board.
using FakeBoard = r14sim::SimBoard;
using r14sim::fakeIkUm;
static baked::IkFn fakeIk(double gain = 1.0) {
    return [gain](const double pose[6], double counts[6]) {
        double v[6];
        for (int i = 0; i < 6; ++i) v[i] = pose[i] * (i < 3 ? 1e3 : 1e6);
        fakeIkUm(v, gain, counts);
        int lim = 0;
        for (int i = 0; i < 6; ++i) if (std::fabs(counts[i]) >= 60.0 * kPulsesPerDeg) lim |= 1 << i;
        return lim;
    };
}

struct Sim {
    FakeBoard fw;
    Sequencer seq;
    double now = 100.0;
    uint32_t next_token = 1000;
    Sim() : seq([this](const std::string& c) { fw.receive(c, now); }) {
        seq.setTokenSource([this] { return next_token++; });
    }
    void step() {
        now += 0.001;
        seq.tick(now);
        fw.step(now);
        std::vector<std::string> lines;
        lines.swap(fw.out);
        for (const std::string& l : lines) seq.onLine(l, now);
    }
    void run(double seconds) { const double end = now + seconds; while (now < end) step(); }
    bool runUntilIdle(double max_s) {
        const double end = now + max_s;
        while (seq.active() && now < end) step();
        return !seq.active();
    }
    bool runUntilPhase(Phase p, double max_s) {
        const double end = now + max_s;
        while (seq.phase() != p && seq.active() && now < end) step();
        return seq.phase() == p;
    }
};

static SequenceConfig config(std::vector<Step> steps, int mask = 1, bool present = false) {
    SequenceConfig c;
    c.steps = std::move(steps);
    c.mask = mask;
    c.operator_present = present;
    c.pause_s = 0.5;
    return c;
}
static Step sine(double amp, double hz, double hold, bool lead = true) {
    Step s;
    s.amp_deg = amp; s.hz = hz; s.hold_s = hold; s.lead = lead;
    return s;
}

// ---------------------------------------------------------------------------------
// Limits
// ---------------------------------------------------------------------------------

static void limits_match_python_runner() {
    Tune t;
    // 10 deg with lead asks for 7375 pulses of window: refused.
    StepCheck c = checkStep(sine(10.0, 0.5, 6.0, true), t);
    CHECK(!c.ok);
    CHECK_MSG(c.window == 7375, "window %d", c.window);
    // 9.4 deg with lead: 6936, accepted.
    c = checkStep(sine(9.4, 0.5, 20.0, true), t);
    CHECK(c.ok);
    CHECK_MSG(c.window == 6936, "window %d", c.window);
    CHECK(c.amp_pulses == 6528);
    // 10 deg without lead: exactly the 7000 pulse window.
    c = checkStep(sine(10.0, 0.5, 20.0, false), t);
    CHECK(c.ok);
    CHECK_MSG(c.window == 7000, "window %d", c.window);
    CHECK(c.amp_pulses == 6944);
    CHECK(std::fabs(c.ramp_s - 4.0) < 1e-9);
    CHECK(std::fabs(c.duration_s - 28.0) < 1e-9);
    CHECK(std::fabs(c.peak_pps - 6944 * 3.14159265358979 ) < 1.0);
    // Amplitude above 10 deg is refused whatever the window says.
    CHECK(!checkStep(sine(10.1, 0.5, 6.0, false), t).ok);
    CHECK(!checkStep(sine(0.0, 0.5, 6.0, false), t).ok);
    // Rate: 10 deg at 5 Hz is 218 000 pulses/s.
    c = checkStep(sine(10.0, 5.0, 6.0, false), t);
    CHECK(!c.ok);
    CHECK(has(c.why, "rate"));
    CHECK(checkStep(sine(9.0, 5.0, 6.0, false), t).ok);
    // Frequency and hold bounds.
    CHECK(!checkStep(sine(2.0, 0.01, 6.0), t).ok);
    CHECK(!checkStep(sine(2.0, 6.0, 6.0), t).ok);
    CHECK(!checkStep(sine(2.0, 0.5, 0.5), t).ok);
    CHECK(!checkStep(sine(2.0, 0.5, 500.0), t).ok);
    // Largest amplitude helper.
    CHECK_MSG(std::fabs(maxAmplitudeDeg(0.5, true, t) - 9.4) < 1e-9, "%.2f", maxAmplitudeDeg(0.5, true, t));
    CHECK(std::fabs(maxAmplitudeDeg(0.5, false, t) - 10.0) < 1e-9);
    CHECK(maxAmplitudeDeg(5.0, false, t) < 10.0);
    // Tune command text.
    CHECK(tuneCommand(sine(2.0, 0.5, 6.0, true), t, 1519) == "COM:TUNE 200000 1519 40000 707 1 2 0 0 24000 4000");
    CHECK(tuneCommand(sine(10.0, 0.5, 6.0, false), t, 7000) == "COM:TUNE 200000 7000 40000 707 1 2 0 0 0 0");
    // A tune outside the firmware bounds is refused before anything is sent.
    Tune bad = t;
    bad.rate = 250000;
    CHECK(!checkStep(sine(2.0, 0.5, 6.0), bad).ok);
    bad = t; bad.lp_hz = 300;
    CHECK(!checkStep(sine(2.0, 0.5, 6.0), bad).ok);
}

static void presets_are_within_limits() {
    Tune t;
    const std::vector<Step> a = presetHeaveRampUp();
    CHECK(a.size() == 4);
    CHECK(a[0].amp_deg == 2.0 && a[1].amp_deg == 5.0 && a[2].amp_deg == 7.5 && a[3].amp_deg == 10.0);
    CHECK(a[0].lead && a[1].lead && a[2].lead && !a[3].lead);
    for (const Step& s : a) { CHECK(s.hz == 0.5); CHECK(checkStep(s, t, 63).ok); }
    const std::vector<Step> b = presetLargerFaster();
    CHECK(b.size() >= 4);
    double hz_max = 0;
    for (const Step& s : b) { const StepCheck c = checkStep(s, t, 63); CHECK_MSG(c.ok, "%s", c.why.c_str()); hz_max = std::max(hz_max, s.hz); }
    CHECK(hz_max > 0.5);
}

static void mask_and_operator_gate() {
    CHECK(checkSequenceMask(1, false).ok);
    CHECK(!checkSequenceMask(33, false).ok);
    CHECK(checkSequenceMask(33, true).ok);
    CHECK(!checkSequenceMask(63, false).ok);
    CHECK(checkSequenceMask(63, true).ok);
    CHECK(!checkSequenceMask(2, true).ok);     // motor 0 must be in the set
    CHECK(!checkSequenceMask(0, true).ok);
    CHECK(!checkSequenceMask(64, true).ok);
    CHECK(checkDirectionMotor(0, false).ok);
    CHECK(!checkDirectionMotor(3, false).ok);
    CHECK(checkDirectionMotor(3, true).ok);
    CHECK(!checkDirectionMotor(6, true).ok);
    CHECK(maskCount(63) == 6 && maskCount(33) == 2);
    CHECK(maskText(1) == "motor 0");
    CHECK(maskText(33) == "motors 0+5");
    CHECK(maskText(63) == "all six");
    CHECK(defaultResidualTolerance(1) == 0 && defaultResidualTolerance(33) == 0 && defaultResidualTolerance(63) == 64);
}

static void profiles() {
    CHECK(sineProfile(0.0, 1000, 0.5, 4, 6) == 0.0);
    CHECK(sineProfile(14.0, 1000, 0.5, 4, 6) == 0.0);
    CHECK(std::fabs(sineProfile(4.5, 1000, 0.5, 4, 6) - 1000.0) < 1e-6);   // quarter period into the hold
    double peak = 0;
    for (double t = 0; t < 14.0; t += 0.001) peak = std::max(peak, std::fabs(sineProfile(t, 1000, 0.5, 4, 6)));
    CHECK(peak <= 1000.0 + 1e-9 && peak > 999.0);
    CHECK(shiftProfile(0, -3432, 4) == 0.0);
    CHECK(shiftProfile(4, -3432, 4) == -3432.0);
    CHECK(std::fabs(shiftProfile(2, -3432, 4) + 1716.0) < 1e-6);
    CHECK(bumpProfile(0, 694, 1.5, 2) == 0.0);
    CHECK(bumpProfile(2.0, 694, 1.5, 2) == 694.0);
    CHECK(bumpProfile(5.0, 694, 1.5, 2) == 0.0);
}

// ---------------------------------------------------------------------------------
// Parsers
// ---------------------------------------------------------------------------------

static void parsers() {
    Status s;
    CHECK(parseStatus("COM:state=7 ready=1 ref=1 token=123456 arm_id=9 pos=-3432 target=-3430 pad=-3411 mask=63 goal=-3440 span=3440 perr=21 "
                      "raw_estop=0 reason=TRACKING_POSE_IK sample_us=1234567 time_us=1234999", s));
    CHECK(s.valid && s.state == 7 && s.ready == 1 && s.ref == 1 && s.token == 123456u && s.arm_id == 9u);
    CHECK(s.pos == -3432 && s.target == -3430 && s.pad == -3411 && s.mask == 63 && s.goal == -3440 && s.span == 3440 && s.perr == 21);
    CHECK(s.raw_estop == 0 && s.reason == "TRACKING_POSE_IK");
    CHECK(std::string(stateName(7)) == "TRACKING" && std::string(stateName(6)) == "FAULT");
    CHECK(!parseStatus("COM:ACCEPT kind=1 token=5 arm_id=0", s));
    CHECK(!parseStatus("COM:state=garbage", s));
    Board b;
    CHECK(parseBoard("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x04 field_good_local=1 field_fault=0 pulse_enable=1 torque_q_all=1 vcc5_mv=5012 motion_qualified=0", b));
    CHECK(b.alarms == "0x04" && b.field_good_local == 1 && b.field_fault == 0 && b.pulse_enable == 1 && b.torque_q_all == 1 && b.vcc5_mv == 5012);
    CHECK(!parseBoard("R14:FIELD request queued; verify R14:STATUS and remote voltage", b));
    Engine e;
    CHECK(parseEngine("ENG:isr=20000 cyc=700 max=1195 gap_min=310 gap_sum=5 dneg=0 dpos=0 dbig=0 mpos=0 since_max=3 booked=77 resync=2 skip_max=1 guard_cap=896 period=960 dir_invert=42", e));
    CHECK(e.max == 1195u && e.period == 960u && e.guard_cap == 896u && e.resync == 2u && e.dir_invert == 42u && e.gap_min == 310u);
    const Fields f = parseFields("COM_CONFIG:rev=5,axis_mask=1,track_window=10500,pose_rate_max=200000");
    long long v = 0;
    CHECK(fieldInt(f, "rev", v) && v == 5);
    CHECK(fieldInt(f, "pose_rate_max", v) && v == 200000);
    CHECK(!fieldInt(f, "missing", v));
    CHECK(Sequencer::isPolledReply("COM:state=0 ready=1") && Sequencer::isPolledReply("IK:c0=1") && !Sequencer::isPolledReply("CONFIG:RD=1"));

    HeaveTable t;
    for (int z = -50000; z <= 50000; z += 2500) t.add(z, 0.2 * z + 1e-7 * (double)z * z);
    std::string why;
    CHECK(t.valid(&why));
    double z = 0;
    CHECK(t.heaveForCount(0.0, z) && std::fabs(z) < 1e-9);
    CHECK(t.heaveForCount(2010.0, z) && std::fabs(z - 10000.0) < 1.0);
    CHECK(!t.heaveForCount(1e9, z));
    HeaveTable bad;
    bad.add(-1000, -10); bad.add(0, 5); bad.add(1000, 10);
    CHECK(!bad.valid(&why));   // count at home is not zero
}

// ---------------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------------

static void sequence_passes_and_advances() {
    Sim sim;
    std::string why;
    SequenceConfig cfg = config({sine(2.0, 0.5, 2.0, true), sine(5.0, 0.5, 2.0, true)});
    CHECK_MSG(sim.seq.startSequence(cfg, sim.now, &why), "%s", why.c_str());
    CHECK(sim.seq.active());
    // During the first hold the app reports what it commands.
    CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
    sim.run(0.5);
    Snapshot live = sim.seq.snapshot(sim.now);
    CHECK(live.op == Op::Sequence && live.step_index == 0 && live.step_count == 2);
    CHECK(live.status.valid && live.status.state == 7 && live.status_age < 0.05);
    CHECK(live.cmd_pose[2] != 0 && live.cmd_pose[0] == 0);
    CHECK(std::fabs(live.cmd_axis_counts[0]) > 10.0);
    CHECK(live.cmd_axis_counts[1] == 0.0);                    // not in the mask
    CHECK(std::fabs((double)live.status.pos - live.cmd_counts) < 120.0);
    CHECK(live.step_elapsed > 4.0 && live.step_total == 10.0);
    CHECK(sim.seq.motionPossible());
    CHECK_MSG(sim.runUntilIdle(60.0), "phase %s", phaseName(sim.seq.phase()));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 2);
    if (s.results.size() == 2) {
        for (int i = 0; i < 2; ++i) {
            const StepResult& r = s.results[i];
            CHECK_MSG(r.verdict == Verdict::Pass, "step %d: %s %s", i, verdictName(r.verdict), r.reason.c_str());
            CHECK(r.residual_valid && r.pad_residual == 0 && r.final_pos == 0);
            CHECK(r.max_perr == 0);
            CHECK_MSG(std::labs(r.peak_pos - r.amp_pulses) <= 3 && std::labs(r.peak_neg + r.amp_pulses) <= 3, "peaks %+ld %+ld amp %d", r.peak_pos, r.peak_neg, r.amp_pulses);
            CHECK(r.trk_n > 300 && r.trk_max <= 60.0);
            CHECK(r.engine_valid && r.isr_max == 1190u && r.period == 960u);
            CHECK(r.pose_valid && r.pose_clamp == 0);
            CHECK(r.alarms == "0x00");
            CHECK(r.status_samples > 300 && r.poses_sent > 900);
        }
        CHECK(s.results[0].amp_pulses == 1389 && s.results[1].amp_pulses == 3472);
        CHECK(s.results[1].guard_cap > 0);
    }
    CHECK(has(s.message, "Sequence complete"));
    CHECK(!s.recover_needed && !sim.seq.motionPossible());
    // The firmware ended stopped with the field supply off and every counter at zero.
    CHECK(!sim.fw.model.active() && !sim.fw.field && !sim.fw.pulse);
    for (int i = 0; i < 6; ++i) CHECK(sim.fw.physical(i) == 0);
    // Order on the wire for the first step: tune, field on, reference, arm, poses.
    const int tune = sim.fw.indexOf("COM:TUNE 200000 1520 40000 707 1 2 0 0 24000 4000");
    const int field = sim.fw.indexOf("R14:FIELD=1"), ref = sim.fw.indexOf("COM:REF "), arm = sim.fw.indexOf("COM:ARM "), pose = sim.fw.indexOf("COM:POSE ");
    CHECK_MSG(tune >= 0 && field > tune && ref > field && arm > ref && pose > arm, "tune %d field %d ref %d arm %d pose %d, first tune: %s", tune, field, ref, arm, pose,
              sim.fw.indexOf("COM:TUNE ") >= 0 ? sim.fw.log[sim.fw.indexOf("COM:TUNE ")].c_str() : "none");
    CHECK(sim.fw.indexOf("COM:REF 1001 1") >= 0 || sim.fw.indexOf("COM:REF 1002 1") >= 0);
    CHECK(sim.fw.count("COM:TUNE ") == 2 && sim.fw.count("COM:DISARM ") == 2);
    CHECK(sim.fw.count("COM:IK? ") == 42);
    // Samples for the plot and the CSV.
    CHECK(sim.seq.samples().size() > 600);
    CHECK(has(resultsCsv(s.results), "PASS"));
    CHECK(has(samplesCsv(sim.seq.samples()), "step,t_s,cmd_counts,pos"));
    ExportMeta m;
    m.entity = "bench \"A\""; m.mask = 1;
    const std::string json = resultsJson(m, s.results, s.dir);
    CHECK(has(json, "\"verdict\": \"PASS\"") && has(json, "bench \\\"A\\\"") && has(json, "\"amp_deg\": 5.000"));
}

static void single_step_without_auto_advance() {
    Sim sim;
    SequenceConfig cfg = config({sine(2.0, 0.5, 1.0), sine(5.0, 0.5, 1.0)});
    cfg.auto_advance = false;
    cfg.first_step = 1;
    CHECK(sim.seq.startSequence(cfg, sim.now));
    CHECK(sim.runUntilIdle(40.0));
    CHECK(sim.seq.results().size() == 1);
    CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].index == 1 && sim.seq.results()[0].verdict == Verdict::Pass);
}

static void start_refusals_send_nothing() {
    Sim sim;
    std::string why;
    CHECK(!sim.seq.startSequence(config({}), sim.now, &why));
    CHECK(!sim.seq.startSequence(config({sine(10.0, 0.5, 6.0, true)}), sim.now, &why));
    CHECK(has(why, "window"));
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 6.0)}, 33, false), sim.now, &why));
    CHECK(has(why, "operator"));
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 6.0)}, 62, true), sim.now, &why));
    DirConfig d;
    d.motor = 2;
    CHECK(!sim.seq.startDirectionCheck(d, sim.now, &why));
    d.operator_present = true; d.deg = 5.0;
    CHECK(!sim.seq.startDirectionCheck(d, sim.now, &why));
    CHECK(!sim.seq.startRecover(1, {}, false, sim.now, &why));
    CHECK(!sim.seq.startDeclareHome(1, false, sim.now, &why));
    CHECK(sim.fw.log.empty());
    CHECK(!sim.seq.active());
}

static void preflight_failures_do_not_arm() {
    {   // wrong direction inversion in the firmware
        Sim sim;
        sim.fw.dir_invert = 0;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_done && !s.preflight_ok);
        CHECK(has(s.message, "dir_invert"));
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0 && sim.fw.count("R14:FIELD=1") == 0);
        CHECK(s.results.empty());
    }
    {   // old firmware
        Sim sim;
        sim.fw.config_rev = 4;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(has(sim.seq.snapshot(sim.now).message, "rev 4"));
        CHECK(sim.fw.count("COM:ARM") == 0);
    }
    {   // board paired with another entity
        Sim sim;
        SequenceConfig cfg = config({sine(2.0, 0.5, 1.0)});
        cfg.expected_fingerprint = "AABBCCDDEEFF";
        CHECK(sim.seq.startSequence(cfg, sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(has(sim.seq.snapshot(sim.now).message, "identity"));
        CHECK(sim.fw.count("COM:ARM") == 0);
    }
    {   // drive alarm
        Sim sim;
        sim.fw.alarm = true;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(has(sim.seq.snapshot(sim.now).message, "alarm"));
        CHECK(sim.fw.count("COM:ARM") == 0);
    }
    {   // silent board
        Sim sim;
        sim.fw.silent = true;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(has(sim.seq.snapshot(sim.now).message, "NO_REPLY"));
        CHECK(sim.fw.count("COM:ARM") == 0);
    }
    {   // preflight alone
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}, 63, false), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_ok && s.checks.size() >= 7);
        CHECK(s.fingerprint == "10BDA3538C0C");
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:STOP") == 0);
    }
}

static void six_axis_pad_residual_is_a_warning() {
    Sim sim;
    sim.fw.drift = 21;    // pulse counter 21 counts off the booked position, as seen with six axes
    SequenceConfig cfg = config({sine(2.0, 0.5, 2.0), sine(5.0, 0.5, 2.0)}, 63, true);
    cfg.poll_mode = false;   // interrupt mode; in poll mode any residual is not a pass (poll_mode_residual_is_not_a_pass)
    CHECK(sim.seq.startSequence(cfg, sim.now));
    CHECK_MSG(sim.runUntilIdle(80.0), "phase %s", phaseName(sim.seq.phase()));   // must not hang waiting for a disarm
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 2);
    for (const StepResult& r : s.results) {
        CHECK_MSG(r.verdict == Verdict::PassWarn, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.pad_residual == 21 && r.max_perr == 21 && r.max_pad_dev == 21);
        CHECK(has(r.reason, "pad residual"));
    }
    // DISARM would be refused with a residual, so the app ends the step with COM:STOP instead.
    CHECK(sim.fw.count("COM:DISARM") == 0);
    CHECK(has(s.message, "Sequence complete"));
    for (int i = 0; i < 6; ++i) CHECK(sim.fw.physical(i) == 0);
    CHECK(sim.fw.indexOf("COM:REF 1001 63") >= 0 || sim.fw.indexOf("COM:REF 1002 63") >= 0);
}

static void two_axis_pad_residual_stops_the_sequence() {
    Sim sim;
    sim.fw.drift = 5;
    CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0), sine(5.0, 0.5, 2.0)}, 33, true), sim.now));
    CHECK(sim.runUntilIdle(60.0));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 1);
    CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::PadResidual && s.results[0].pad_residual == 5);
    CHECK(has(s.message, "Sequence stopped"));
    CHECK(!s.recover_needed);       // the arms are at the reference
    CHECK(sim.fw.count("COM:TUNE ") == 1);
}

static void firmware_fault_stops_and_offers_recovery() {
    Sim sim;
    sim.fw.drift = 80;    // above the firmware's 64 count tolerance: it faults by itself
    CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 2.0), sine(7.5, 0.5, 2.0)}, 63, true), sim.now));
    CHECK(sim.runUntilIdle(60.0));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 1);
    if (s.results.size() == 1) {
        CHECK(s.results[0].verdict == Verdict::Fault);
        CHECK_MSG(has(s.results[0].reason, "TRACK_PAD_MISMATCH"), "%s", s.results[0].reason.c_str());
        CHECK(s.results[0].max_perr == 80);
    }
    CHECK(has(s.last_stop_reason, "TRACK_PAD_MISMATCH"));
    CHECK(sim.fw.count("COM:STOP") >= 1);
    CHECK(!sim.fw.field);
    // Wherever the arms stopped, the plan brings them back by the counted amount.
    if (sim.fw.physical(0) != 0) {
        CHECK(s.recover_needed && s.recover_plan.size() == 1);
        CHECK(s.recover_plan.size() == 1 && s.recover_plan[0].counts == sim.fw.physical(0) && s.recover_plan[0].mask == 63);
    }
}

static void operator_stop_recover_and_declare_home() {
    Sim sim;
    std::string why;
    CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}, 33, true), sim.now));
    CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
    // Stop near a peak of the sine.
    while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
    const size_t sent = sim.fw.log.size();
    sim.seq.stop(sim.now);
    CHECK(sim.fw.log.size() == sent + 1 && sim.fw.log.back() == "COM:STOP");   // sent inside the call
    CHECK(!sim.fw.pulse);
    CHECK(sim.runUntilIdle(5.0));
    Snapshot s = sim.seq.snapshot(sim.now);
    const long stopped = sim.fw.physical(0);
    CHECK(std::labs(stopped) >= 3000 && sim.fw.physical(5) == stopped);
    CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Stopped && s.results[0].reason == "OPERATOR_STOP");
    CHECK(s.results.size() == 1 && s.results[0].final_pos == stopped);
    CHECK(s.recover_needed && s.recover_counts == stopped && s.recover_mask == 33);
    CHECK(s.recover_plan.size() == 1 && s.recover_plan[0].mask == 33 && s.recover_plan[0].counts == stopped && !s.recover_plan[0].estimated);
    CHECK(!sim.fw.field);
    // A new run is refused until the arms are back.
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}, 33, true), sim.now, &why));
    CHECK(has(why, "recover"));
    // Recovery needs the operator for anything beyond motor 0.
    CHECK(!sim.seq.startRecover(0, {}, false, sim.now, &why));
    CHECK_MSG(sim.seq.startRecover(0, {}, true, sim.now, &why), "%s", why.c_str());
    CHECK_MSG(sim.runUntilIdle(30.0), "phase %s", phaseName(sim.seq.phase()));
    s = sim.seq.snapshot(sim.now);
    CHECK_MSG(has(s.message, "Recovery move done"), "%s", s.message.c_str());
    CHECK(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0);
    CHECK(sim.fw.pos[0] == 0 && sim.fw.pos[5] == 0);
    CHECK(!s.recover_needed && s.home_confirm_pending && s.home_confirm_mask == 33);
    CHECK(!sim.fw.field && !sim.fw.model.active());
    // Still refused until the operator confirms home.
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}, 33, true), sim.now, &why));
    CHECK(!sim.seq.startDeclareHome(33, false, sim.now, &why));
    CHECK(sim.seq.startDeclareHome(33, true, sim.now, &why));
    CHECK(sim.runUntilIdle(10.0));
    s = sim.seq.snapshot(sim.now);
    CHECK(!s.home_confirm_pending && has(s.message, "Home declared"));
    CHECK(sim.fw.count("COM:ARM") == 2);      // the run and the recovery; declaring home never arms
    // And the next run passes.
    CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now, &why));
    CHECK(sim.runUntilIdle(40.0));
    CHECK(sim.seq.results().back().verdict == Verdict::Pass);
}

static void stop_always_sends_stop() {
    Sim sim;
    sim.seq.stop(sim.now);                       // idle
    CHECK(sim.fw.count("COM:STOP") == 1);
    CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}), sim.now));
    sim.run(0.02);                               // in the preflight
    sim.seq.stop(sim.now, "API_STOP");
    CHECK(sim.fw.count("COM:STOP") == 2);
    sim.seq.stop(sim.now);                       // again while the stop is being confirmed
    CHECK(sim.fw.count("COM:STOP") == 3);
    CHECK(sim.runUntilIdle(5.0));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.last_stop_reason == "API_STOP");
    CHECK(!s.recover_needed);                    // nothing was armed
    CHECK(sim.fw.count("COM:ARM") == 0);
    // Stop during the arming.
    CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}), sim.now));
    CHECK(sim.runUntilPhase(Phase::Arming, 10.0));
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(!sim.fw.model.active() && !sim.fw.pulse && !sim.fw.field);
    CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::Stopped);
    CHECK(!sim.seq.snapshot(sim.now).recover_needed);   // stopped at the reference count
}

static void silent_board_and_lost_link() {
    {
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
        sim.run(0.3);
        sim.fw.silent = true;
        const double t0 = sim.now;
        const int stops = sim.fw.count("COM:STOP");
        while (sim.fw.count("COM:STOP") == stops && sim.now < t0 + 2.0) sim.step();
        CHECK_MSG(sim.now - t0 < 0.6, "stop after %.3f s", sim.now - t0);
        CHECK(sim.runUntilIdle(6.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && has(s.results[0].reason, "STATUS_STALE"));
        CHECK(s.recover_needed);
    }
    {
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
        const size_t sent = sim.fw.log.size();
        sim.seq.linkLost(sim.now);
        CHECK(!sim.seq.active());
        CHECK(sim.fw.log.size() == sent);         // nothing can be sent on a dead link
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && s.results[0].reason == "LINK_LOST");
        CHECK(s.recover_needed && s.recover_plan.empty());
        // The firmware stops by itself when the heartbeat ends.
        for (int i = 0; i < 400; ++i) { sim.now += 0.001; sim.fw.step(sim.now); }
        // (The reason and the phase are the firmware model's: a fault on rev 5..9, a park in the
        // ramp design. This test only needs the motion to have ended.)
        CHECK(sim.fw.model.phase != r14::CommissionModel::TRACKING);
        CHECK_MSG(std::string(sim.fw.model.reason) == "HOST_HEARTBEAT_LOST" || std::string(sim.fw.model.reason) == "HOST_LOST_PARKING",
                  "%s", sim.fw.model.reason);
    }
}

static void drive_alarm_during_motion() {
    Sim sim;
    CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
    CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
    sim.fw.alarm = true;
    CHECK(sim.runUntilIdle(6.0));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Fault, "%s %s", s.results.empty() ? "-" : verdictName(s.results[0].verdict),
              s.results.empty() ? "-" : s.results[0].reason.c_str());
    // The firmware's own reason survives even when the refused pose arrives before the status poll.
    CHECK_MSG(s.results.size() == 1 && (has(s.results[0].reason, "INPUT_OR_OTHER_AXIS_FAULT") || has(s.results[0].reason, "DRIVE_ALARM")), "%s",
              s.results.empty() ? "-" : s.results[0].reason.c_str());
    CHECK(sim.fw.count("COM:STOP") >= 1);
}

static void direction_check() {
    Sim sim;
    std::string why;
    DirConfig d;
    d.motor = 3; d.deg = 1.0; d.operator_present = true;
    CHECK_MSG(sim.seq.startDirectionCheck(d, sim.now, &why), "%s", why.c_str());
    long peak = 0;
    const double end = sim.now + 30.0;
    while (sim.seq.active() && sim.now < end) {
        sim.step();
        peak = std::max(peak, sim.fw.pos[3]);
        for (int i = 0; i < 6; ++i) if (i != 3) CHECK(sim.fw.pos[i] == 0);
    }
    CHECK(!sim.seq.active());
    CHECK_MSG(peak == 694, "peak %ld", peak);
    CHECK(sim.fw.physical(3) == 0);
    Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.dir_pending == 3 && s.dir[3].moved && s.dir[3].counts == 694 && s.dir[3].peak == 694);
    CHECK(s.dir[3].answer == DirAnswer::Unknown);
    {   // the reference names motor 3 alone
        const int ref = sim.fw.indexOf("COM:REF ");
        CHECK_MSG(ref >= 0 && sim.fw.log[ref].size() > 2 && sim.fw.log[ref].substr(sim.fw.log[ref].size() - 2) == " 8", "%s", ref >= 0 ? sim.fw.log[ref].c_str() : "none");
        CHECK(sim.fw.count("COM:REF ") == 1);
    }
    CHECK(sim.fw.count("COM:POSE ") == 0 && sim.fw.count("COM:TRACK ") > 100);
    CHECK(!sim.fw.field && !sim.fw.model.active());
    sim.seq.answerDirection(3, DirAnswer::Rose);
    s = sim.seq.snapshot(sim.now);
    CHECK(s.dir_pending == -1 && s.dir[3].answer == DirAnswer::Rose);
    // Motor 0 needs no operator.
    DirConfig d0;
    CHECK(sim.seq.startDirectionCheck(d0, sim.now, &why));
    CHECK(sim.runUntilIdle(30.0));
    CHECK(sim.seq.snapshot(sim.now).dir[0].moved);
    // A stop in the middle leaves a recovery move for that motor alone.
    d.motor = 5;
    CHECK(sim.seq.startDirectionCheck(d, sim.now, &why));
    CHECK(sim.runUntilPhase(Phase::TrackMove, 20.0));
    while (sim.fw.pos[5] < 400) sim.step();
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    s = sim.seq.snapshot(sim.now);
    const long off = sim.fw.physical(5);
    CHECK(off >= 400);
    CHECK(s.recover_needed && s.recover_plan.size() == 1 && s.recover_plan[0].mask == 32 && s.recover_plan[0].counts == off && s.recover_plan[0].estimated);
    CHECK(sim.seq.startRecover(0, {}, true, sim.now, &why));
    CHECK(sim.runUntilIdle(30.0));
    CHECK(sim.fw.physical(5) == 0 && sim.fw.physical(0) == 0);
}

static void explicit_recovery_move() {
    Sim sim;
    std::string why;
    // The arms of motors 0 and 5 sit 3432 counts low while the counters read zero
    // (the dir-04 case after a reboot): the operator gives the count.
    sim.fw.offset[0] = -3432; sim.fw.offset[5] = -3432;
    RecoverMove m;
    m.mask = 33; m.counts = -3432;
    CHECK(!sim.seq.startRecover(33, {m}, false, sim.now, &why));
    RecoverMove far = m;
    far.counts = 20000;
    CHECK(!sim.seq.startRecover(33, {far}, true, sim.now, &why));
    RecoverMove outside = m;
    outside.mask = 2;
    CHECK(!sim.seq.startRecover(33, {outside}, true, sim.now, &why));
    CHECK_MSG(sim.seq.startRecover(33, {m}, true, sim.now, &why), "%s", why.c_str());
    CHECK(sim.runUntilIdle(30.0));
    CHECK(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0);
    CHECK(sim.seq.snapshot(sim.now).home_confirm_pending);
    sim.seq.dismissHomeConfirm();
    CHECK(!sim.seq.snapshot(sim.now).home_confirm_pending);
}

// ---------------------------------------------------------------------------------
// Baked run: .m6p reader, scaling, and a run through the state machine
// ---------------------------------------------------------------------------------

static std::vector<uint8_t> makeM6p(int version, int rate, const std::vector<float>& pct, const char* name, int bits = 12) {
    const size_t n = pct.size() / 6;
    std::vector<uint8_t> data;
    if (version == 2) {
        data.resize(n * 24);
        for (size_t i = 0; i < n * 6; ++i) memcpy(&data[i * 4], &pct[i], 4);
    } else {
        // Same encoding as bake_sequence() in control_server.cpp: wire order, surge and sway swapped.
        const float max_raw = (float)((1u << bits) - 1u), home = max_raw * 0.5f;
        data.resize(n * 12);
        for (size_t k = 0; k < n; ++k) {
            uint16_t raw[6];
            for (int i = 0; i < 6; ++i) {
                float r = (pct[k * 6 + i] / 100.0f) * home + home;
                if (r < 0) r = 0;
                if (r > max_raw) r = max_raw;
                raw[i] = (uint16_t)(r + 0.5f);
            }
            std::swap(raw[0], raw[1]);
            for (int i = 0; i < 6; ++i) { data[(k * 6 + i) * 2] = (uint8_t)(raw[i] & 0xFF); data[(k * 6 + i) * 2 + 1] = (uint8_t)(raw[i] >> 8); }
        }
    }
    std::vector<uint8_t> file(64, 0);
    memcpy(file.data(), version == 2 ? "M6P2" : "M6P1", 4);
    const uint16_t ver = (uint16_t)version, r16 = (uint16_t)rate;
    const uint32_t count = (uint32_t)n, loop = 0, crc = baked::crc32(data.data(), data.size());
    memcpy(&file[4], &ver, 2); memcpy(&file[6], &r16, 2); memcpy(&file[8], &count, 4); memcpy(&file[12], &loop, 4);
    strncpy((char*)&file[16], name, 31);
    if (version == 2) { file[48] = 1; file[49] = 6; }
    else { const uint16_t b = (uint16_t)bits; memcpy(&file[48], &b, 2); }
    memcpy(&file[52], &crc, 4);
    file.insert(file.end(), data.begin(), data.end());
    return file;
}

static std::vector<float> syntheticPercent(int rate, double seconds) {
    const size_t n = (size_t)(seconds * rate) + 1;
    std::vector<float> p(n * 6);
    for (size_t k = 0; k < n; ++k) {
        const double t = (double)k / rate;
        const double busy = t > 20.0 && t < 50.0 ? 1.0 : 0.15;   // the lively part
        p[k * 6 + 0] = (float)(busy * 60.0 * std::sin(2 * 3.14159265 * 0.7 * t));
        p[k * 6 + 1] = (float)(busy * 40.0 * std::sin(2 * 3.14159265 * 0.45 * t + 1.0));
        p[k * 6 + 2] = (float)(busy * 80.0 * std::sin(2 * 3.14159265 * 1.1 * t + 2.0));
        p[k * 6 + 3] = (float)(busy * 30.0 * std::sin(2 * 3.14159265 * 0.3 * t));
        p[k * 6 + 4] = (float)(busy * 50.0 * std::sin(2 * 3.14159265 * 0.6 * t + 0.5));
        p[k * 6 + 5] = (float)(busy * 20.0 * std::sin(2 * 3.14159265 * 0.25 * t));
    }
    return p;
}

static void m6p_reader() {
    const std::vector<float> pct = syntheticPercent(50, 4.0);
    std::string why;
    baked::M6pFile f;
    // M6P2: float32, app order, before cueing.
    std::vector<uint8_t> raw = makeM6p(2, 50, pct, "synthetic lap");
    CHECK_MSG(baked::parseM6p(raw.data(), raw.size(), f, why), "%s", why.c_str());
    CHECK(f.version == 2 && f.rate_hz == 50 && f.count == 201 && f.name == "synthetic lap" && f.preCue() && f.crcOk());
    CHECK(f.frames() == 201 && std::fabs(f.duration() - 4.0) < 1e-9);
    CHECK(f.pct == pct);
    // A flipped data byte is reported by the CRC but the frames still load.
    raw[64 + 100] ^= 0x01;
    CHECK(baked::parseM6p(raw.data(), raw.size(), f, why));
    CHECK(!f.crcOk());
    // M6P1: uint16, wire order, after cueing. Quantised to the bit depth.
    raw = makeM6p(1, 50, pct, "baked lap", 12);
    CHECK_MSG(baked::parseM6p(raw.data(), raw.size(), f, why), "%s", why.c_str());
    CHECK(f.version == 1 && f.bits == 12 && !f.preCue() && f.crcOk() && f.frames() == 201);
    double worst = 0;
    for (size_t i = 0; i < pct.size(); ++i) worst = std::max(worst, std::fabs((double)f.pct[i] - (double)pct[i]));
    CHECK_MSG(worst < 0.03, "worst %.4f", worst);    // half a count of 12 bits is 0.012 %
    // Refusals.
    CHECK(!baked::parseM6p(raw.data(), 40, f, why));
    CHECK(!baked::parseM6p(raw.data(), raw.size() - 30, f, why) && has(why, "truncated"));
    std::vector<uint8_t> bad = raw;
    bad[3] = '9';
    CHECK(!baked::parseM6p(bad.data(), bad.size(), f, why) && has(why, "magic"));
    bad = makeM6p(2, 50, pct, "x");
    bad[49] = 5;
    CHECK(!baked::parseM6p(bad.data(), bad.size(), f, why));
    bad = makeM6p(2, 0, pct, "x");
    CHECK(!baked::parseM6p(bad.data(), bad.size(), f, why));
    CHECK(!baked::loadM6p("no-such-file.m6p", f, why));
    CHECK(baked::crc32((const uint8_t*)"123456789", 9) == 0xCBF43926u);
}

#ifdef TSEQ_REPO_M6P
static void m6p_repo_lap() {
    baked::M6pFile f;
    std::string why;
    CHECK_MSG(baked::loadM6p(TSEQ_REPO_M6P, f, why), "%s: %s", TSEQ_REPO_M6P, why.c_str());
    if (f.pct.empty()) return;
    CHECK(f.version == 2 && f.rate_hz == 50 && f.count == 22886 && f.name == "Nordschleife Lap 3");
    CHECK(f.crcOk());
    CHECK(std::fabs(f.duration() - 457.7) < 0.01);
    float lo[6], hi[6];
    for (int i = 0; i < 6; ++i) { lo[i] = 1e9f; hi[i] = -1e9f; }
    for (size_t k = 0; k < f.frames(); ++k) for (int i = 0; i < 6; ++i) { lo[i] = std::min(lo[i], f.pct[k * 6 + i]); hi[i] = std::max(hi[i], f.pct[k * 6 + i]); }
    for (int i = 0; i < 6; ++i) CHECK(lo[i] >= -100.001f && hi[i] <= 100.001f);
    CHECK(hi[2] > 99.0f && lo[2] < -99.0f);        // heave reaches both ends
    const double start = baked::mostActiveStart(f.pct, f.rate_hz, 30.0);
    CHECK(start >= 0.0 && start <= f.duration() - 30.0);

    // The whole path the app uses, with the default geometry and the firmware's IK code:
    // percent -> pose -> IK -> one scale factor for an 8 degree limit on all six motors.
    StewartConfig cfg;
    initDefaultStewartConfig(&cfg);
    float home[6];
    const float zero[6] = {0, 0, 0, 0, 0, 0};
    calculateAllServoAngles(zero, &cfg, home);
    baked::IkFn ik = [&](const double pose[6], double counts[6]) {
        float p[6], a[6];
        for (int i = 0; i < 6; ++i) p[i] = (float)pose[i];
        calculateAllServoAngles(p, &cfg, a);
        int lim = 0;
        for (int i = 0; i < 6; ++i) {
            if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) lim |= 1 << i;
            counts[i] = (double)(a[i] - home[i]) * IK_RAD_TO_DEG * kPulsesPerDeg;
        }
        return lim;
    };
    // Displacement at 100 %: the app's own ranges for this geometry (PipelineConfig uses margin 0.9).
    AxisScaleConfig as;
    computeAxisScalesFromGeometry(&as, &cfg, 0.9f);
    baked::AxisRange range;
    for (int i = 0; i < 6; ++i) { range.scale[i] = as.scale[i]; range.is_angle[i] = as.is_angle[i] != 0; }
    printf("       ranges at 100 %%: surge %.1f mm, sway %.1f mm, heave %.1f mm, roll %.2f deg, pitch %.2f deg, yaw %.2f deg\n",
           as.scale[0], as.scale[1], as.scale[2], as.scale[3], as.scale[4], as.scale[5]);
    const std::vector<float> slice = baked::resampleSlice(f.pct, f.rate_hz, start, 30.0, 1.0, 100.0);
    CHECK(slice.size() == 3001u * 6u);
    std::vector<double> pose(slice.size());
    for (size_t k = 0; k < slice.size() / 6; ++k) baked::percentToPose(&slice[k * 6], range, &pose[k * 6]);
    baked::ScaleRequest rq;
    rq.mask = 63; rq.limit_deg = 8.0;
    const baked::ScaleResult r = baked::buildTrack(pose, 100.0, rq, ik, "lap slice");
    CHECK_MSG(r.ok, "%s", r.why.c_str());
    if (!r.ok) return;
    double peak = 0, pps = 0;
    for (int i = 0; i < 6; ++i) { peak = std::max(peak, r.peak_deg[i]); pps = std::max(pps, r.peak_pps[i]); }
    CHECK_MSG(peak <= 8.0 + 1e-6 && peak > 7.9 && pps <= 200000.0 && r.window <= 7000, "peak %.3f deg, %.0f pps, window %d", peak, pps, r.window);
    CHECK(r.scale > 0.0 && r.scale <= 1.0);
    Step s;
    s.source = Source::Baked; s.track = r.track; s.lead = true;
    CHECK(checkStep(s, Tune(), 63).ok);
    printf("       lap slice at %.1f s, 30 s, all six, limit 8 deg, no cueing: scale %.3f, limited by %s, peak %.2f deg, %.0f pulses/s, window %d\n",
           start, r.scale, baked::limiterName(r.limited_by), peak, pps, r.window);
    printf("       per motor peak deg: %.2f %.2f %.2f %.2f %.2f %.2f, unscaled %.1f %.1f %.1f %.1f %.1f %.1f\n", r.peak_deg[0], r.peak_deg[1],
           r.peak_deg[2], r.peak_deg[3], r.peak_deg[4], r.peak_deg[5], r.unscaled_peak_deg[0], r.unscaled_peak_deg[1], r.unscaled_peak_deg[2],
           r.unscaled_peak_deg[3], r.unscaled_peak_deg[4], r.unscaled_peak_deg[5]);
}
#endif

static std::vector<double> syntheticPose(double seconds, double heave_mm, double hz, double other = 1.0) {
    const size_t n = (size_t)(seconds * 100.0) + 1;
    std::vector<double> p(n * 6);
    for (size_t k = 0; k < n; ++k) {
        const double t = (double)k / 100.0, w = 2 * 3.14159265358979 * hz;
        p[k * 6 + 0] = other * 8.0 * std::sin(0.6 * w * t);              // x mm
        p[k * 6 + 1] = other * 6.0 * std::sin(0.8 * w * t + 0.4);        // y mm
        p[k * 6 + 2] = heave_mm * std::sin(w * t + 0.2);                 // z mm
        p[k * 6 + 3] = other * 0.03 * std::sin(0.5 * w * t);             // rad
        p[k * 6 + 4] = other * 0.04 * std::sin(0.7 * w * t + 1.0);
        p[k * 6 + 5] = other * 0.02 * std::sin(0.4 * w * t + 2.0);
    }
    return p;
}

static void scaling_into_the_envelope() {
    const baked::IkFn ik = fakeIk();
    {   // Angle limited: a 60 mm heave is far beyond 8 deg on this fake machine.
        baked::ScaleRequest rq;
        rq.mask = 63; rq.limit_deg = 8.0;
        const baked::ScaleResult r = baked::buildTrack(syntheticPose(12.0, 60.0, 0.5), 100.0, rq, ik, "angle");
        CHECK_MSG(r.ok, "%s", r.why.c_str());
        double peak = 0;
        for (int i = 0; i < 6; ++i) peak = std::max(peak, r.peak_deg[i]);
        CHECK_MSG(peak <= 8.0 + 1e-9 && peak > 7.95, "peak %.4f", peak);
        CHECK(r.limited_by == baked::Limiter::Angle && r.scale < 1.0 && r.scale > 0.0);
        CHECK(r.unscaled_peak_deg[0] > 8.0);
        CHECK(r.window <= 7000);
        CHECK(std::fabs(r.duration_s - 12.0) < 1e-9);
        // Starts and ends exactly at home.
        const PoseTrack& k = *r.track;
        for (int i = 0; i < 6; ++i) {
            CHECK(k.pose[i] == 0 && k.counts[i] == 0.0f);
            CHECK(k.pose[(k.frames() - 1) * 6 + i] == 0 && k.counts[(k.frames() - 1) * 6 + i] == 0.0f);
        }
        CHECK(k.frames() == 1201 && std::fabs(k.scale - r.scale) < 1e-12 && !k.probes.empty());
        Step s;
        s.source = Source::Baked; s.track = r.track; s.lead = true;
        const StepCheck c = checkStep(s, Tune(), 63);
        CHECK_MSG(c.ok, "%s", c.why.c_str());
        CHECK(c.window == r.window && std::fabs(c.duration_s - 12.0) < 1e-9);
    }
    {   // The hard maximum: 10 deg with lead is limited by the 7000 pulse window, not by the angle.
        baked::ScaleRequest rq;
        rq.mask = 1; rq.limit_deg = 10.0; rq.lead = true;
        const baked::ScaleResult r = baked::buildTrack(syntheticPose(12.0, 60.0, 0.5, 0.0), 100.0, rq, ik, "window");
        CHECK(r.ok);
        CHECK_MSG(r.limited_by == baked::Limiter::Window && r.window <= 7000 && r.window > 6950, "window %d limited by %s", r.window, baked::limiterName(r.limited_by));
        CHECK(r.peak_deg[0] < 10.0);
        // Without lead the full 10 deg fits.
        rq.lead = false;
        const baked::ScaleResult q = baked::buildTrack(syntheticPose(12.0, 60.0, 0.5, 0.0), 100.0, rq, ik, "no lead");
        CHECK_MSG(q.ok && q.limited_by == baked::Limiter::Angle && q.peak_deg[0] > 9.95 && q.peak_deg[0] <= 10.0 && q.window <= 7000, "ok %d limited by %s peak %.4f window %d", (int)q.ok,
                  baked::limiterName(q.limited_by), q.peak_deg[0], q.window);
        // A track checked without lead cannot be run with lead.
        Step s;
        s.source = Source::Baked; s.track = q.track; s.lead = true;
        CHECK(!checkStep(s, Tune(), 1).ok);
        s.lead = false;
        CHECK(checkStep(s, Tune(), 1).ok);
    }
    {   // Rate limited: 30 mm heave at 8 Hz would need about 300 000 pulses/s.
        baked::ScaleRequest rq;
        rq.mask = 63; rq.limit_deg = 10.0; rq.lead = false;
        const baked::ScaleResult r = baked::buildTrack(syntheticPose(8.0, 30.0, 8.0, 0.0), 100.0, rq, ik, "rate");
        CHECK(r.ok);
        double pps = 0;
        for (int i = 0; i < 6; ++i) pps = std::max(pps, r.peak_pps[i]);
        CHECK_MSG(r.limited_by == baked::Limiter::Rate && pps <= 200000.0 && pps > 195000.0, "pps %.0f limited by %s", pps, baked::limiterName(r.limited_by));
        CHECK(r.unscaled_peak_pps[0] > 200000.0);
    }
    {   // A small source is not amplified.
        baked::ScaleRequest rq;
        rq.mask = 63;
        const baked::ScaleResult r = baked::buildTrack(syntheticPose(8.0, 5.0, 0.5, 0.2), 100.0, rq, ik, "small");
        CHECK(r.ok && r.scale == 1.0 && r.limited_by == baked::Limiter::None);
        CHECK(r.peak_deg[0] < 8.0);
    }
    {   // Only the driven motors count.
        baked::ScaleRequest all, one;
        all.mask = 63; one.mask = 1;
        const std::vector<double> p = syntheticPose(12.0, 20.0, 0.5, 6.0);
        const baked::ScaleResult a = baked::buildTrack(p, 100.0, all, ik, "all"), b = baked::buildTrack(p, 100.0, one, ik, "one");
        CHECK(a.ok && b.ok && b.scale >= a.scale);
        CHECK(b.peak_deg[0] <= 8.0 + 1e-9);
    }
    {   // Refusals.
        baked::ScaleRequest rq;
        CHECK(!baked::buildTrack(syntheticPose(2.0, 10.0, 0.5), 100.0, rq, ik, "short").ok);
        rq.limit_deg = 12.0;
        CHECK(!baked::buildTrack(syntheticPose(12.0, 10.0, 0.5), 100.0, rq, ik, "limit").ok);
        rq.limit_deg = 8.0; rq.mask = 0;
        CHECK(!baked::buildTrack(syntheticPose(12.0, 10.0, 0.5), 100.0, rq, ik, "mask").ok);
        rq.mask = 1;
        CHECK(!baked::buildTrack(syntheticPose(12.0, 10.0, 0.5), 100.0, rq, baked::IkFn(), "ik").ok);
        CHECK(!baked::buildTrack(syntheticPose(700.0, 10.0, 0.5), 100.0, rq, ik, "long").ok);
    }
}

static void slices_and_mapping() {
    const std::vector<float> pct = syntheticPercent(50, 80.0);
    const double start = baked::mostActiveStart(pct, 50.0, 30.0);
    CHECK_MSG(start >= 19.0 && start <= 21.0, "start %.2f", start);
    CHECK(baked::mostActiveStart(pct, 50.0, 500.0) == 0.0);
    // Resample 50 Hz to 100 Hz: even samples are the source frames, odd ones the mean of the neighbours.
    const std::vector<float> out = baked::resampleSlice(pct, 50.0, 20.0, 30.0, 1.0, 100.0);
    CHECK(out.size() == 3001u * 6u);
    CHECK(out[0] == pct[1000 * 6] && out[2 * 6 + 2] == pct[1001 * 6 + 2]);
    CHECK(std::fabs(out[1 * 6 + 2] - 0.5f * (pct[1000 * 6 + 2] + pct[1001 * 6 + 2])) < 1e-4f);
    // Half speed: output sample 4 is source frame 1001.
    const std::vector<float> slow = baked::resampleSlice(pct, 50.0, 20.0, 10.0, 0.5, 100.0);
    CHECK(slow.size() == 1001u * 6u && slow[4 * 6 + 1] == pct[1001 * 6 + 1]);
    // Past the end the last frame is held.
    const std::vector<float> tail = baked::resampleSlice(pct, 50.0, 79.0, 5.0, 1.0, 100.0);
    CHECK(tail[(tail.size() / 6 - 1) * 6 + 2] == pct[(pct.size() / 6 - 1) * 6 + 2]);
    // Percent to pose: surge and sway swap, angles in radians.
    baked::AxisRange r;
    const double sc[6] = {100.0, 80.0, 60.0, 10.0, 12.0, 15.0};
    for (int i = 0; i < 6; ++i) r.scale[i] = sc[i];
    const float p[6] = {50.0f, -25.0f, 100.0f, 100.0f, -50.0f, 10.0f};
    double pose[6];
    baked::percentToPose(p, r, pose);
    CHECK(std::fabs(pose[0] + 20.0) < 1e-9);     // x = sway
    CHECK(std::fabs(pose[1] - 50.0) < 1e-9);     // y = surge
    CHECK(std::fabs(pose[2] - 60.0) < 1e-9);
    CHECK(std::fabs(pose[3] - 10.0 * 3.14159265358979 / 180.0) < 1e-9);
    CHECK(std::fabs(pose[4] + 6.0 * 3.14159265358979 / 180.0) < 1e-9);
    CHECK(std::fabs(pose[5] - 1.5 * 3.14159265358979 / 180.0) < 1e-9);
}

static Step bakedStep(int mask, double seconds = 10.0, double ik_gain = 1.0) {
    baked::ScaleRequest rq;
    rq.mask = mask; rq.limit_deg = 8.0;
    const baked::ScaleResult r = baked::buildTrack(syntheticPose(seconds, 40.0, 0.6), 100.0, rq, fakeIk(ik_gain), "synthetic run");
    Step s;
    s.source = Source::Baked; s.track = r.track; s.lead = true; s.label = "synthetic run";
    return s;
}

static void baked_step_runs_and_reports_tracking() {
    Sim sim;
    std::string why;
    const Step step = bakedStep(33);
    CHECK(step.track != nullptr);
    if (!step.track) return;
    CHECK_MSG(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0), step}, 33, true), sim.now, &why), "%s", why.c_str());
    // In the baked step the two motors are commanded to different counts, and the status says so.
    bool differ = false, seen = false;
    const double end = sim.now + 80.0;
    long peak0 = 0, peak5 = 0;
    while (sim.seq.active() && sim.now < end) {
        sim.step();
        if (sim.seq.phase() == Phase::Hold) {
            const Snapshot s = sim.seq.snapshot(sim.now, false);
            if (s.step_index == 1) {
                seen = true;
                CHECK(s.step_source == Source::Baked);
                if (std::fabs(s.cmd_axis_counts[0] - s.cmd_axis_counts[5]) > 50.0) differ = true;
                CHECK(s.cmd_axis_counts[1] == 0.0 && s.cmd_axis_counts[2] == 0.0);
                peak0 = std::max(peak0, std::labs(sim.fw.pos[0]));
                peak5 = std::max(peak5, std::labs(sim.fw.pos[5]));
            }
        }
        CHECK(sim.fw.pos[1] == 0 && sim.fw.pos[2] == 0 && sim.fw.pos[3] == 0 && sim.fw.pos[4] == 0);
    }
    CHECK(!sim.seq.active() && seen && differ);
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 2);
    if (s.results.size() == 2) {
        const StepResult& r = s.results[1];
        CHECK_MSG(r.verdict == Verdict::Pass, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.step.source == Source::Baked && r.pad_residual == 0 && r.final_pos == 0);
        CHECK(r.trk_n > 500 && r.trk_max < 250.0 && r.cmd_max < 250.0);
        CHECK(r.pose_valid && r.pose_clamp == 0);
        CHECK(std::labs(r.peak_pos) > 1000 || std::labs(r.peak_neg) > 1000);
        CHECK(std::max(r.peak_pos, -r.peak_neg) <= (long)(8.0 * kPulsesPerDeg) + 2);
    }
    CHECK(peak0 <= (long)(8.0 * kPulsesPerDeg) + 2 && peak5 <= (long)(8.0 * kPulsesPerDeg) + 2 && peak5 > 500);
    CHECK(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0);
    // The window asked for is the one from the pre-check.
    const StepCheck c = checkStep(step, Tune(), 33);
    CHECK(sim.fw.indexOf(sfmt("COM:TUNE 200000 %d ", c.window).c_str()) >= 0);
    // 42 heave probes plus the poses of the baked run were compared with the firmware IK.
    CHECK(sim.fw.count("COM:IK? ") == 42 + (int)step.track->probes.size());
    const std::string csv = resultsCsv(s.results);
    CHECK(has(csv, "baked") && has(csv, "synthetic run"));
}

static void baked_step_refused_when_firmware_geometry_differs() {
    Sim sim;
    sim.fw.ik_gain = 1.02;       // firmware IK gives 2 % more counts than the app expects
    const Step step = bakedStep(33);
    CHECK(sim.seq.startSequence(config({step}, 33, true), sim.now));
    CHECK(sim.runUntilIdle(10.0));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.preflight_done && !s.preflight_ok);
    CHECK_MSG(has(s.message, "ik_pose"), "%s", s.message.c_str());
    CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0 && sim.fw.count("COM:TUNE ") == 0);
}

static void baked_step_stop_and_per_axis_recovery() {
    // Rev 9: the stop is a fault, only motor 0 is reported; the others are estimates from COM:POSE?.
    // (Rev 10 reports all six counts: rev10_stop_holds_and_reports_six_counts.)
    Sim sim;
    sim.fw.config_rev = 9;
    std::string why;
    const Step step = bakedStep(33, 14.0);
    CHECK(sim.seq.startSequence(config({step}, 33, true), sim.now, &why));
    CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
    // Stop where the two arms are well apart.
    const double end = sim.now + 10.0;
    while (sim.now < end && !(std::labs(sim.fw.pos[0] - sim.fw.pos[5]) > 300 && std::labs(sim.fw.pos[0]) > 300 && std::labs(sim.fw.pos[5]) > 300)) sim.step();
    sim.seq.stop(sim.now, "CAMERA_MISMATCH");
    CHECK(sim.fw.log.back() == "COM:STOP");
    CHECK(sim.runUntilIdle(5.0));
    Snapshot s = sim.seq.snapshot(sim.now);
    const long a0 = sim.fw.physical(0), a5 = sim.fw.physical(5);
    CHECK(std::labs(a0) > 300 && std::labs(a5) > 300 && a0 != a5);
    CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Stopped && s.results[0].reason == "CAMERA_MISMATCH");
    CHECK(s.recover_needed && s.recover_plan.size() == 2);
    if (s.recover_plan.size() == 2) {
        CHECK(s.recover_plan[0].mask == 1 && s.recover_plan[0].counts == a0 && !s.recover_plan[0].estimated);
        CHECK_MSG(s.recover_plan[1].mask == 32 && std::labs(s.recover_plan[1].counts - a5) <= 2 && s.recover_plan[1].estimated,
                  "plan %ld, arm at %ld", s.recover_plan[1].counts, a5);
    }
    CHECK(sim.fw.count("COM:POSE?") >= 1);
    CHECK(sim.seq.startRecover(0, {}, true, sim.now, &why));
    CHECK_MSG(sim.runUntilIdle(60.0), "phase %s", phaseName(sim.seq.phase()));
    s = sim.seq.snapshot(sim.now);
    CHECK_MSG(has(s.message, "Recovery move done"), "%s", s.message.c_str());
    CHECK_MSG(sim.fw.physical(0) == 0 && std::labs(sim.fw.physical(5)) <= 2, "arms at %ld %ld", sim.fw.physical(0), sim.fw.physical(5));
    CHECK(s.home_confirm_pending);
    // The recorded plan is bound to the counter value at the stop.
    CHECK(!sim.seq.startRecover(0, {}, true, sim.now, &why));     // nothing recorded any more
}

static void recorded_recovery_refused_after_counter_change() {
    Sim sim;
    std::string why;
    CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
    CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
    while (std::labs(sim.fw.pos[0]) < 2000) sim.step();
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(sim.seq.snapshot(sim.now).recover_needed);
    // The board reboots: the counter reads zero although the arm is still displaced.
    sim.fw.offset[0] += sim.fw.pos[0];
    sim.fw.pos[0] = sim.fw.target[0] = 0;
    CHECK(sim.seq.startRecover(0, {}, false, sim.now, &why));
    CHECK(sim.runUntilIdle(10.0));
    CHECK(has(sim.seq.snapshot(sim.now).message, "counters changed"));
    CHECK(sim.fw.count("COM:ARM") == 1);      // only the original run armed
    CHECK(sim.seq.snapshot(sim.now).recover_needed);
}

static void idle_monitor_polls() {
    Sim sim;
    sim.run(1.0);
    CHECK(sim.fw.log.empty());
    sim.seq.setMonitor(true);
    sim.run(2.0);
    CHECK(sim.fw.count("COM:STATUS") >= 6 && sim.fw.count("R14:STATUS") >= 1 && sim.fw.count("COM:ENG?") >= 1);
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.status.valid && s.board.valid && s.engine.valid && s.engine.dir_invert == 42u);
    CHECK(sim.fw.count("COM:REF") == 0 && sim.fw.count("COM:ARM") == 0 && sim.fw.count("R14:FIELD") == 0);
    // Lines that are not replies to the sequencer are left for the app.
    CHECK(!sim.seq.onLine("CONFIG:RD=400.05,PD=406.40", sim.now));
    CHECK(!sim.seq.onLine("COM_CONFIG:rev=5,axis_mask=1", sim.now));
    CHECK(sim.seq.onLine("COM:state=0 ready=1 ref=0 token=0 arm_id=0 pos=0 target=0 pad=0 mask=1 goal=0 span=0 perr=0 raw_estop=0 reason=BOOT_LOCKED sample_us=1 time_us=2", sim.now));
}

// ---------------------------------------------------------------------------------
// Reconcile with the bench run: poll mode, phase frame, verdict, lap preset, ladder
// ---------------------------------------------------------------------------------

static const Check* findCheck(const Snapshot& s, const char* name) {
    for (const Check& c : s.checks) if (c.name == name) return &c;
    return nullptr;
}

static void firmware_caps_from_com_config() {
    FirmwareCaps c;
    // The bench board, rev 9 build 5.
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=9,axis_mask=1,required_drive_mask=63,hall_required=0,move_cap=350,window=500,hz_max=100,"
                            "heartbeat_ms=250,normal_motion_locked=1,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=200000", c));
    CHECK(c.valid && c.rev == 9 && c.engine_stats && c.frame && !c.ramp && c.legacy());
    CHECK(c.heartbeat_ms == 250 && c.track_window == 10500 && c.pose_rate_max == 200000 && c.track_mask_max == 63);
    CHECK(c.ramp_in_ms == 0 && c.ramp_out_ms == 0 && !c.gap_hold && !c.estop_keeps_count);
    // Keys this app has never heard of change nothing.
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=9,some_new_key=7,track_window=10500,another=abc,pose_rate_max=200000,flag", c));
    CHECK(c.valid && c.rev == 9 && c.legacy() && c.track_window == 10500 && c.pose_rate_max == 200000);
    // The graceful ramp is announced, not assumed.
    // Rev 10, the exact line of controller/include/FixtureConfig.h: engagement is announced, not assumed.
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=10,axis_mask=1,required_drive_mask=63,hall_required=0,move_cap=350,window=500,heartbeat_ms=250,"
                            "normal_motion_locked=1,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=200000,"
                            "engage=1,in_ms=3000,out_ms=3000,gap_ms=100", c));
    CHECK(c.valid && c.rev == 10 && c.ramp && !c.legacy() && c.ramp_in_ms == 3000 && c.ramp_out_ms == 3000 && c.gap_ms == 100 &&
          c.gap_hold && c.estop_keeps_count);
    CHECK(c.heartbeat_ms == 250 && c.track_window == 10500 && c.pose_rate_max == 200000 && c.track_mask_max == 63);
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=10,track_window=10500,engage=1,in_ms=500,out_ms=800,gap_ms=120,future=3", c));
    CHECK(c.ramp && c.ramp_in_ms == 500 && c.ramp_out_ms == 800 && c.gap_ms == 120);
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=10,track_window=10500", c));
    CHECK(c.rev == 10 && c.legacy() && !c.gap_hold);                    // rev 10 without the key: legacy
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=10,engage=0,in_ms=500,gap_ms=100", c));
    CHECK(c.legacy() && c.ramp_in_ms == 0 && c.gap_ms == 0 && !c.gap_hold && !c.estop_keeps_count);
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=9,engage=1,in_ms=500,out_ms=800,gap_ms=100", c));
    CHECK(c.rev == 9 && c.legacy() && c.ramp_in_ms == 0 && !c.gap_hold);   // an engage key on rev 9 is not believed
    // The names an earlier draft of this app guessed are not the firmware's: they mean nothing.
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=10,track_window=10500,ramp=1,ramp_in_ms=500,ramp_out_ms=800,gap_hold=1,estop_keeps_count=1", c));
    CHECK(c.rev == 10 && c.legacy() && !c.ramp && c.ramp_in_ms == 0 && !c.gap_hold && !c.estop_keeps_count);
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=5,track_window=10500", c));
    CHECK(c.engine_stats && !c.frame && c.legacy());
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=6", c) && !c.frame);
    CHECK(parseFirmwareCaps("COM_CONFIG:rev=7", c) && c.frame);
    // Not a COM_CONFIG line, or no rev: nothing is known.
    CHECK(!parseFirmwareCaps("COM_CONFIG:axis_mask=1,track_window=10500", c) && !c.valid);
    CHECK(!parseFirmwareCaps("FIXTURE:rev=1,hall_mask=0", c) && !c.valid);
    CHECK(!parseFirmwareCaps("", c) && !c.valid);

    EngMode m;
    CHECK(parseEngMode("ENGMODE:ok=1 mode=1 entry=20 shift=663 boundary_eff=937 tvoff_eff=0 beat=1 loops=0 parked=0 loop_core=1 deadman=0 flash_ops=2 tv_fail=0 ipc=0", m));
    CHECK(m.valid && m.ok == 1 && m.mode == 1 && m.entry == 20 && m.deadman == 0 && m.flash_ops == 2 && m.ipc == 0);
    CHECK(!parseEngMode("ENG:isr=1", m) && !m.valid && m.ok == 0);
    EngFrame f;
    CHECK(parseEngFrame("ENGF:boundary=640 band_before=128 band_after=64 upmethod=2 locked=1 acq_pulls=0 lock_retries=0 ref_early=0 "
                        "write_slow=0 write_unsure=0 late_max=796 late_min=10 wr_min=236 band_spin=0", f));
    CHECK(f.valid && f.locked == 1 && f.write_unsure == 0 && f.late_max == 796 && f.late_min == 10);
    CHECK(parseEngFrame("ENGF:boundary=640", f) && f.locked == -1);     // a reply without the key is not "locked"
    CHECK(!parseEngFrame("ENG:isr=1", f));

    {   // through the preflight, into the snapshot
        Sim sim;
        sim.fw.config_rev = 9;
        sim.fw.config_extra = ",brand_new_key=5";
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_ok && s.caps.valid && s.caps.rev == 9 && s.caps.frame && s.caps.legacy());
        const Check* fx = findCheck(s, "fixture");
        CHECK(fx && has(fx->detail, "legacy stop"));
    }
    {   // the sim board answers as rev 10 by default
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_ok && s.caps.rev == 10 && s.caps.ramp && s.caps.ramp_in_ms == 3000 && s.caps.ramp_out_ms == 3000 && s.caps.gap_ms == 100);
        const Check* fx = findCheck(s, "fixture");
        CHECK_MSG(fx && fx->ok && has(fx->detail, "engagement") && !has(fx->detail, "legacy stop"), "%s", fx ? fx->detail.c_str() : "-");
    }
    {   // engagement announced without usable times: nothing may arm
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        const double end = sim.now + 10.0;
        while (sim.seq.active() && sim.now < end) {
            sim.now += 0.001;
            sim.seq.tick(sim.now);
            sim.fw.step(sim.now);
            std::vector<std::string> lines;
            lines.swap(sim.fw.out);
            for (std::string& l : lines) {
                if (l.rfind("COM_CONFIG:", 0) == 0) l = "COM_CONFIG:rev=10,track_window=10500,pose_rate_max=200000,heartbeat_ms=250,engage=1,in_ms=3000";
                sim.seq.onLine(l, sim.now);
            }
        }
        const Snapshot s = sim.seq.snapshot(sim.now);
        const Check* fx = findCheck(s, "fixture");
        CHECK_MSG(!s.preflight_ok && fx && !fx->ok, "%s", fx ? fx->detail.c_str() : "-");
    }
    {   // a failed preflight leaves no capabilities of an earlier board behind
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(sim.seq.snapshot(sim.now).caps.valid && sim.seq.snapshot(sim.now).poll_mode);
        sim.fw.silent = true;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(!s.preflight_ok && !s.caps.valid && !s.poll_mode && !s.eng_mode.valid);
    }
}

static void poll_mode_preflight() {
    {   // default: poll mode on, entry 20, exactly the one command of the bench
        Sim sim;
        const SequenceConfig cfg = config({sine(2.0, 0.5, 1.0)});
        CHECK(cfg.poll_mode && cfg.poll_entry == 20);
        CHECK(sim.seq.startPreflight(cfg, sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_done && s.preflight_ok && s.poll_mode);
        CHECK(s.eng_mode.valid && s.eng_mode.ok == 1 && s.eng_mode.mode == 1 && s.eng_mode.entry == 20);
        CHECK(sim.fw.count("COM:ENGMODE") == 1 && sim.fw.indexOf("COM:ENGMODE") >= 0 && sim.fw.log[sim.fw.indexOf("COM:ENGMODE")] == "COM:ENGMODE 1 20");
        CHECK(sim.fw.count("COM:ENGCAL") == 0);
        CHECK(sim.fw.indexOf("COM:ENGMODE") > sim.fw.indexOf("COM:ENG?"));      // after the other checks
        CHECK(sim.fw.eng_mode == 1 && sim.fw.eng_entry == 20);
        const Check* c = findCheck(s, "eng_mode");
        CHECK(c && c->ok && has(c->detail, "ENGMODE:ok=1 mode=1 entry=20"));
        CHECK(s.checks.size() >= 8);
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0 && sim.fw.count("COM:STOP") == 0);
    }
    {   // not requested: nothing is sent, and poll mode is not claimed
        Sim sim;
        SequenceConfig cfg = config({sine(2.0, 0.5, 1.0)});
        cfg.poll_mode = false;
        CHECK(sim.seq.startPreflight(cfg, sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_ok && !s.poll_mode && !s.eng_mode.valid);
        CHECK(sim.fw.count("COM:ENGMODE") == 0 && sim.fw.eng_mode == 0);
        const Check* c = findCheck(s, "eng_mode");
        CHECK(c && c->ok && has(c->detail, "not requested"));
    }
    {   // another entry
        Sim sim;
        SequenceConfig cfg = config({sine(2.0, 0.5, 1.0)});
        cfg.poll_entry = 35;
        CHECK(sim.seq.startPreflight(cfg, sim.now));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(sim.seq.snapshot(sim.now).preflight_ok && sim.fw.log[sim.fw.indexOf("COM:ENGMODE")] == "COM:ENGMODE 1 35");
        CHECK(sim.seq.snapshot(sim.now).eng_mode.entry == 35);
    }
    {   // an entry the firmware cannot take is refused before anything is sent
        Sim sim;
        std::string why;
        SequenceConfig cfg = config({sine(2.0, 0.5, 1.0)});
        cfg.poll_entry = 480;
        CHECK(!sim.seq.startPreflight(cfg, sim.now, &why) && has(why, "entry"));
        CHECK(!sim.seq.startSequence(cfg, sim.now, &why) && has(why, "entry"));
        cfg.poll_entry = -1;
        CHECK(!sim.seq.startSequence(cfg, sim.now, &why));
        DirConfig d;
        d.poll_entry = 999;
        CHECK(!sim.seq.startDirectionCheck(d, sim.now, &why) && has(why, "entry"));
        CHECK(sim.fw.log.empty() && !sim.seq.active());
    }
    {   // refused by the board: the preflight fails and nothing is armed
        Sim sim;
        sim.fw.engmode_refuse = true;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.preflight_done && !s.preflight_ok && !s.poll_mode);
        CHECK_MSG(has(s.message, "eng_mode") && has(s.message, "refused") && has(s.message, "ok=0"), "%s", s.message.c_str());
        CHECK(s.eng_mode.valid && s.eng_mode.ok == 0);
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0 && sim.fw.count("R14:FIELD=1") == 0 && sim.fw.count("COM:TUNE ") == 0);
        CHECK(s.results.empty());
    }
    {   // a firmware that does not know the command
        Sim sim;
        sim.fw.engmode_unknown = true;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(!s.preflight_ok && !s.poll_mode);
        CHECK_MSG(has(s.message, "pf_eng_mode") && has(s.message, "COM:ERR"), "%s", s.message.c_str());
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0 && sim.fw.count("R14:FIELD=1") == 0);
    }
    {   // the board answers with another entry than the one asked for
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::PfEngMode, 10.0));
        sim.fw.out.clear();
        sim.seq.onLine("ENGMODE:ok=1 mode=1 entry=21 shift=663 boundary_eff=937 deadman=0 flash_ops=0 tv_fail=0 ipc=0", sim.now);
        CHECK(!sim.seq.active());
        CHECK(!sim.seq.snapshot(sim.now).preflight_ok && !sim.seq.snapshot(sim.now).poll_mode);
    }
    {   // interrupt mode reported back
        Sim sim;
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::PfEngMode, 10.0));
        sim.fw.out.clear();
        sim.seq.onLine("ENGMODE:ok=1 mode=0 entry=20 deadman=0 ipc=0", sim.now);
        CHECK(!sim.seq.active() && !sim.seq.snapshot(sim.now).preflight_ok);
    }
    {   // the poll task has tripped its deadman: the firmware holds a timing fault
        Sim sim;
        sim.fw.eng_deadman = 1;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(!s.preflight_ok && has(s.message, "deadman") && sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0);
    }
    {   // no answer at all
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::PfEngMode, 10.0));
        sim.fw.silent = true; sim.fw.out.clear();
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(!s.preflight_ok && has(s.message, "NO_REPLY COM:ENGMODE 1 20"));
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:REF") == 0);
    }
    {   // the light preflight of a direction check and of a recovery asks too
        Sim sim;
        DirConfig d;
        d.motor = 0; d.deg = 1.0;
        CHECK(d.poll_mode && d.poll_entry == 20);
        CHECK(sim.seq.startDirectionCheck(d, sim.now));
        CHECK(sim.runUntilIdle(30.0));
        CHECK(sim.fw.count("COM:ENGMODE 1 20") == 1 && sim.seq.snapshot(sim.now).poll_mode);
        CHECK(sim.seq.snapshot(sim.now).dir[0].moved);
        Sim rec;
        RecoverMove mv;
        mv.mask = 1; mv.counts = 100;
        CHECK(rec.seq.startRecover(1, {mv}, false, rec.now));
        CHECK(rec.runUntilIdle(30.0));
        CHECK(rec.fw.count("COM:ENGMODE 1 20") == 1);
        Sim off;
        off.seq.setPollMode(false);
        CHECK(off.seq.startRecover(1, {mv}, false, off.now));
        CHECK(off.runUntilIdle(30.0));
        CHECK(off.fw.count("COM:ENGMODE") == 0);
    }
}

static void phase_frame_is_checked_before_motion() {
    {   // rev 9: read just before the first pose and after the motion
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(40.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass);
        CHECK(sim.fw.count("COM:ENGF?") == 2);
        const int frame = sim.fw.indexOf("COM:ENGF?"), arm = sim.fw.indexOf("COM:ARM"), pose = sim.fw.indexOf("COM:POSE ");
        CHECK(arm >= 0 && frame > arm && pose > frame);
        if (!s.results.empty()) {
            const StepResult& r = s.results[0];
            CHECK(r.frame_start_valid && r.frame_end_valid && r.frame_locked_start == 1 && r.frame_locked_end == 1);
            CHECK(!r.count_untrusted && r.frame_write_unsure == 0 && r.frame_late_max == 796);
            CHECK(has(resultsCsv(s.results), "frame_locked_start,frame_locked_end"));
            ExportMeta m;
            CHECK(has(resultsJson(m, s.results, s.dir), "\"frame\": {\"locked_start\": 1, \"locked_end\": 1"));
        }
    }
    {   // not locked: no pose is ever sent
        Sim sim;
        sim.fw.frame_locked = false;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0), sine(5.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(40.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1);
        if (!s.results.empty()) {
            CHECK_MSG(s.results[0].verdict == Verdict::Aborted && has(s.results[0].reason, "FRAME_NOT_LOCKED"), "%s %s",
                      verdictName(s.results[0].verdict), s.results[0].reason.c_str());
            CHECK(s.results[0].frame_start_valid && s.results[0].frame_locked_start == 0);
        }
        CHECK(sim.fw.count("COM:POSE ") == 0 && sim.fw.count("COM:STOP") >= 1);
        CHECK(has(s.last_stop_reason, "FRAME_NOT_LOCKED"));
        for (int i = 0; i < 6; ++i) CHECK(sim.fw.physical(i) == 0);
    }
    {   // no reply to the question: no pose either
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Settling, 20.0));
        sim.fw.config_rev = 5;      // from here on the board answers COM:ERR to COM:ENGF?
        CHECK(sim.runUntilIdle(20.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted);
        CHECK(sim.fw.count("COM:POSE ") == 0 && sim.fw.count("COM:STOP") >= 1);
    }
    {   // rev 5 and 6 have no COM:ENGF?: it is not asked
        Sim sim;
        sim.fw.config_rev = 6;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(40.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass && !s.results[0].frame_start_valid && !s.results[0].count_untrusted);
        CHECK(sim.fw.count("COM:ENGF?") == 0 && !s.caps.frame);
    }
    {   // the frame lost its lock during the motion: warning, and the sequence does not go on
        Sim sim;
        sim.fw.frame_unlock_after = 1;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0), sine(5.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(60.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1);
        if (!s.results.empty()) {
            const StepResult& r = s.results[0];
            CHECK_MSG(r.verdict == Verdict::PassWarn && has(r.reason, "count not trustworthy"), "%s %s", verdictName(r.verdict), r.reason.c_str());
            CHECK(r.count_untrusted && r.frame_locked_start == 1 && r.frame_locked_end == 0);
        }
        CHECK(has(s.message, "Sequence stopped") && s.last_stop_reason == "COUNT_NOT_TRUSTED");
        CHECK(sim.fw.count("COM:TUNE ") == 1);
    }
    {   // a write the engine was not sure of during the motion
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
        sim.fw.write_unsure = 2;
        CHECK(sim.runUntilIdle(40.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::PassWarn && s.results[0].count_untrusted && s.results[0].frame_write_unsure == 2);
    }
    {   // the small moves (direction check) are gated the same way
        Sim sim;
        sim.fw.frame_locked = false;
        DirConfig d;
        d.motor = 0; d.deg = 1.0;
        CHECK(sim.seq.startDirectionCheck(d, sim.now));
        CHECK(sim.runUntilIdle(30.0));
        CHECK(sim.fw.count("COM:TRACK ") == 0 && sim.fw.count("COM:STOP") >= 1);
        CHECK(has(sim.seq.snapshot(sim.now).last_stop_reason, "FRAME_NOT_LOCKED"));
        CHECK(!sim.seq.snapshot(sim.now).dir[0].moved);
    }
}

static void poll_mode_residual_is_not_a_pass() {
    {   // six axes, 21 counts of pad residual: a warning in interrupt mode, not a pass in poll mode
        Sim sim;
        sim.fw.drift = 21;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0), sine(5.0, 0.5, 2.0)}, 63, true), sim.now));
        CHECK_MSG(sim.runUntilIdle(80.0), "phase %s", phaseName(sim.seq.phase()));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.poll_mode);
        CHECK(s.results.size() == 1);
        if (!s.results.empty()) {
            const StepResult& r = s.results[0];
            CHECK_MSG(r.verdict == Verdict::PadResidual, "%s %s", verdictName(r.verdict), r.reason.c_str());
            CHECK(!verdictPassed(r.verdict) && r.pad_residual == 21 && r.poll_mode && r.residual_tolerance == 0);
            CHECK(has(r.reason, "accepted: 0"));
        }
        CHECK(has(s.message, "Sequence stopped") && s.last_stop_reason == "PAD_RESIDUAL");
        CHECK(sim.fw.count("COM:TUNE ") == 1);      // the second step never starts
    }
    {   // one count is enough
        Sim sim;
        sim.fw.drift = 1;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}, 63, true), sim.now));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::PadResidual);
    }
    {   // no residual: a clean pass, with the rule on record
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}, 63, true), sim.now));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::Pass);
        CHECK(sim.seq.results()[0].poll_mode && sim.seq.results()[0].residual_tolerance == 0 && !sim.seq.results()[0].not_clean);
    }
    {   // an explicit tolerance is still honoured
        Sim sim;
        sim.fw.drift = 21;
        SequenceConfig cfg = config({sine(2.0, 0.5, 2.0)}, 63, true);
        cfg.residual_tolerance = 30;
        CHECK(sim.seq.startSequence(cfg, sim.now));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::PassWarn && sim.seq.results()[0].residual_tolerance == 30);
    }
    {   // interrupt mode keeps the old six-axis default
        Sim sim;
        sim.fw.drift = 21;
        SequenceConfig cfg = config({sine(2.0, 0.5, 2.0)}, 63, true);
        cfg.poll_mode = false;
        CHECK(sim.seq.startSequence(cfg, sim.now));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::PassWarn);
        CHECK(!sim.seq.results()[0].poll_mode && sim.seq.results()[0].residual_tolerance == kPadTolerance);
    }
}

static baked::LadderResult shortLadder(int mask, const std::vector<double>& limits, double seconds = 8.0) {
    return baked::bakedLadder(syntheticPose(seconds, 60.0, 0.5), 100.0, baked::lapAsProvenRequest(mask), limits, fakeIk(), "lap");
}

static void lap_as_proven_preset_and_ladder() {
    // Tune of the run on the bench.
    const Tune t = presetLapAsProvenTune();
    CHECK(t.rate == 200000 && t.lp_hz == 40.0 && t.interp && t.div == 2 && t.interval_ms == 15 && t.stream_ms == 10);
    CHECK(t.lead_ms == 0.0 && t.lead_tau_ms == 0.0 && std::fabs(t.lp_q - 0.707) < 1e-12);
    // The request: lead off, 8 deg.
    const baked::ScaleRequest rq = baked::lapAsProvenRequest(63);
    CHECK(rq.mask == 63 && rq.limit_deg == 8.0 && !rq.lead && rq.lead_s == 0.0);
    CHECK(baked::lapAsProvenRequest(33, 4.0).limit_deg == 4.0);
    CHECK(baked::kLapLimitDeg == 8.0 && baked::kLapSliceS == 60.0);
    const std::vector<double> ladder = baked::lapLadderDeg();
    CHECK(ladder.size() == 4 && ladder[0] == 2.0 && ladder[1] == 4.0 && ladder[2] == 6.0 && ladder[3] == 8.0);
    // The plain default of buildTrack() is unchanged.
    CHECK(baked::ScaleRequest().lead && baked::ScaleRequest().limit_deg == 8.0);

    const baked::LadderResult l = shortLadder(63, ladder, 12.0);
    CHECK_MSG(l.ok, "%s", l.why.c_str());
    CHECK(l.steps.size() == 4 && l.results.size() == 4);
    for (size_t i = 0; i < l.steps.size() && i < l.results.size(); ++i) {
        const Step& s = l.steps[i];
        CHECK(s.source == Source::Baked && s.track && !s.lead);
        double peak = 0;
        for (int k = 0; k < 6; ++k) peak = std::max(peak, l.results[i].peak_deg[k]);
        CHECK_MSG(peak <= ladder[i] + 1e-9 && peak > ladder[i] - 0.05, "step %d peak %.4f", (int)i, peak);
        CHECK(l.results[i].limited_by == baked::Limiter::Angle);
        if (i) CHECK(l.results[i].scale > l.results[i - 1].scale);
        CHECK(has(s.label, "lap") && has(s.label, sfmt("%g deg", ladder[i]).c_str()));
        // Each step is accepted with the lap tune (lead off: the window is the peak plus 56 pulses).
        const StepCheck c = checkStep(s, t, 63);
        CHECK_MSG(c.ok, "%s", c.why.c_str());
        CHECK_MSG(std::abs(c.window - ((int)(ladder[i] * kPulsesPerDeg) + 56)) <= 40, "window %d", c.window);
        const std::string cmd = tuneCommand(s, t, c.window);
        CHECK_MSG(has(cmd, "COM:TUNE 200000 ") && has(cmd, " 40000 707 1 2 0 0 0 0"), "%s", cmd.c_str());
    }
    // The scale of the 2 deg step is a quarter of the 8 deg one (same slice, linear in scale to first order).
    if (l.ok) CHECK_MSG(std::fabs(l.results[0].scale / l.results[3].scale - 0.25) < 0.03, "%.4f", l.results[0].scale / l.results[3].scale);

    // No partial ladders.
    CHECK(!shortLadder(63, {}).ok && shortLadder(63, {}).steps.empty());
    baked::LadderResult bad = shortLadder(63, {2.0, 4.0, 4.0});
    CHECK(!bad.ok && bad.steps.empty() && has(bad.why, "step 3"));
    bad = shortLadder(63, {4.0, 2.0});
    CHECK(!bad.ok && bad.steps.empty());
    bad = shortLadder(63, {2.0, 12.0});
    CHECK(!bad.ok && bad.steps.empty() && has(bad.why, "step 2"));
    bad = shortLadder(63, {0.0});
    CHECK(!bad.ok);
    bad = shortLadder(0, {2.0, 4.0});
    CHECK(!bad.ok && bad.steps.empty() && has(bad.why, "step 1"));
    bad = baked::bakedLadder(syntheticPose(8.0, 60.0, 0.5), 100.0, baked::lapAsProvenRequest(63), {2.0, 4.0}, baked::IkFn(), "lap");
    CHECK(!bad.ok && bad.steps.empty());

    // A two-rung ladder through the sequencer with the lap tune, all six motors.
    const baked::LadderResult two = shortLadder(63, {2.0, 4.0});
    CHECK(two.ok && two.steps.size() == 2);
    if (!two.ok) return;
    Sim sim;
    std::string why;
    SequenceConfig cfg = config(two.steps, 63, true);
    cfg.tune = t;
    CHECK_MSG(sim.seq.startSequence(cfg, sim.now, &why), "%s", why.c_str());
    CHECK_MSG(sim.runUntilIdle(80.0), "phase %s", phaseName(sim.seq.phase()));
    const Snapshot s = sim.seq.snapshot(sim.now);
    CHECK(s.results.size() == 2);
    for (const StepResult& r : s.results) {
        CHECK_MSG(r.verdict == Verdict::Pass, "%s %s", verdictName(r.verdict), r.reason.c_str());
        CHECK(r.poll_mode && !r.not_clean && r.residual_valid && r.pad_residual == 0 && r.frame_locked_end == 1);
    }
    CHECK(sim.fw.count("COM:ENGMODE 1 20") == 1);
    const int tune = sim.fw.indexOf("COM:TUNE ");
    CHECK_MSG(tune >= 0 && has(sim.fw.log[tune], " 40000 707 1 2 0 0 0 0"), "%s", tune >= 0 ? sim.fw.log[tune].c_str() : "none");
    const int pose = sim.fw.indexOf("COM:POSE ");
    CHECK(pose >= 0);
    if (pose >= 0) {
        unsigned long a = 0, b = 0;
        int interval = 0;
        CHECK(sscanf(sim.fw.log[pose].c_str(), "COM:POSE %lu %lu %d", &a, &b, &interval) == 3 && interval == 15);
    }
    for (int i = 0; i < 6; ++i) CHECK(sim.fw.physical(i) == 0);
}

static void rate_cap_makes_a_baked_run_not_clean() {
    {   // baked: the rate cap was hit, so the firmware reshaped a run that was scaled to fit
        Sim sim;
        sim.fw.sat_inject = 3;
        const Step step = bakedStep(33);
        CHECK(sim.seq.startSequence(config({step, step}, 33, true), sim.now));
        CHECK(sim.runUntilIdle(120.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 2);       // not clean is a warning, the sequence goes on
        for (const StepResult& r : s.results) {
            CHECK_MSG(r.verdict == Verdict::PassWarn && has(r.reason, "not clean") && has(r.reason, "rate cap hit 3"), "%s %s",
                      verdictName(r.verdict), r.reason.c_str());
            CHECK(r.not_clean && r.pose_sat == 3);
        }
        CHECK(has(resultsCsv(s.results), ",not_clean,"));
        ExportMeta m;
        CHECK(has(resultsJson(m, s.results, s.dir), "\"not_clean\": true"));
    }
    {   // a sine is allowed to touch the rate cap (as r14_pose_run.py: sat counts for baked runs only)
        Sim sim;
        sim.fw.sat_inject = 3;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(40.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::Pass);
        CHECK(!sim.seq.results()[0].not_clean && sim.seq.results()[0].pose_sat == 3);
    }
    {   // a servo limit is not clean on any step
        Sim sim;
        sim.fw.lim_inject = 4;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(40.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::PassWarn);
        CHECK(sim.seq.results()[0].not_clean && has(sim.seq.results()[0].reason, "servo limit mask 4"));
    }
    {   // clean baked run
        Sim sim;
        CHECK(sim.seq.startSequence(config({bakedStep(33)}, 33, true), sim.now));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.seq.results().size() == 1 && sim.seq.results()[0].verdict == Verdict::Pass && !sim.seq.results()[0].not_clean);
    }
}

static void sim_board_engine_mode_and_estop() {
    {   // COM:ENGMODE as the firmware: changed only while stopped, the reply carries the mode in force
        FakeBoard fw;
        CHECK(fw.config_rev == 10 && !fw.legacy());
        fw.receive("COM:ENGMODE?", 1.0);
        CHECK(fw.out.size() == 1 && has(fw.out.back(), "ENGMODE:ok=1 mode=0 entry=0 "));
        fw.receive("COM:ENGMODE 1 20", 1.0);
        CHECK(has(fw.out.back(), "ENGMODE:ok=1 mode=1 entry=20 ") && has(fw.out.back(), " deadman=0 ") && has(fw.out.back(), " ipc=0"));
        fw.receive("COM:ENGMODE 1 480", 1.0);
        CHECK(has(fw.out.back(), "ENGMODE:ok=0 mode=1 entry=20 "));
        fw.receive("COM:ENGMODE 2 20", 1.0);
        CHECK(has(fw.out.back(), "ENGMODE:ok=0 mode=1 entry=20 "));
        fw.receive("COM:ENGMODE 0 0", 1.0);
        CHECK(has(fw.out.back(), "ENGMODE:ok=1 mode=0 entry=0 "));
        fw.engmode_refuse = true;
        fw.receive("COM:ENGMODE 1 20", 1.0);
        CHECK(has(fw.out.back(), "ENGMODE:ok=0 mode=0 entry=0 ") && fw.eng_mode == 0);
        fw.engmode_unknown = true;
        fw.receive("COM:ENGMODE 1 20", 1.0);
        CHECK(has(fw.out.back(), "COM:ERR"));
        fw.receive("COM:ENGF?", 1.0);
        CHECK(has(fw.out.back(), "ENGF:boundary=640 ") && has(fw.out.back(), " locked=1 ") && has(fw.out.back(), " write_unsure=0 "));
        fw.frame_locked = false; fw.write_unsure = 5;
        fw.receive("COM:ENGF?", 1.0);
        CHECK(has(fw.out.back(), " locked=0 ") && has(fw.out.back(), " write_unsure=5 "));
        fw.config_rev = 6;
        fw.receive("COM:ENGF?", 1.0);
        CHECK(has(fw.out.back(), "COM:ERR"));
    }
    {   // refused while the engine runs
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 20.0));
        CHECK(sim.fw.eng_mode == 1);
        sim.fw.receive("COM:ENGMODE 0 0", sim.now);
        CHECK(has(sim.fw.out.back(), "ENGMODE:ok=0 mode=1 entry=20 ") && sim.fw.eng_mode == 1);
        sim.fw.out.pop_back();
        sim.seq.stop(sim.now, "TEST_END");
        CHECK(sim.runUntilIdle(10.0));
    }
    {   // e-stop chain open: the status says so and nothing can be referenced
        Sim sim;
        sim.fw.estop = true;
        sim.fw.receive("COM:STATUS", sim.now);
        CHECK(has(sim.fw.out.back(), " raw_estop=1 "));
        Status st;
        CHECK(parseStatus(sim.fw.out.back(), st) && st.raw_estop == 1);
        sim.fw.out.clear(); sim.fw.log.clear();
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(20.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(sim.fw.count("COM:ARM") == 0 && sim.fw.count("COM:POSE ") == 0);
        CHECK(s.results.empty() || !verdictPassed(s.results[0].verdict));
        for (int i = 0; i < 6; ++i) CHECK(sim.fw.physical(i) == 0);
        sim.fw.estop = false;
        sim.fw.receive("COM:STATUS", sim.now);
        CHECK(has(sim.fw.out.back(), " raw_estop=0 "));
    }
}

// ---------------------------------------------------------------------------------
// Review findings of 2026-11-19 (firmware rev 10, recovery plan, verdicts)
// ---------------------------------------------------------------------------------

// A stop that armed nothing must not erase what an earlier stop recorded.
static void unarmed_abort_keeps_the_recovery_plan() {
    Sim sim;
    std::string why;
    CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}, 33, true), sim.now));
    CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
    while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    const Snapshot stop = sim.seq.snapshot(sim.now);
    const long away = sim.fw.physical(0);
    CHECK(stop.recover_needed && stop.recover_plan.size() == 1 && stop.recover_plan[0].counts == away);
    auto same = [&](const Snapshot& s) {
        return s.recover_needed && s.recover_plan.size() == 1 && s.recover_plan[0].mask == 33 && s.recover_plan[0].counts == away &&
               s.recover_counts == stop.recover_counts && s.recover_note == stop.recover_note;
    };
    // Stop pressed during a preflight.
    CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now));
    sim.step();
    CHECK_MSG(sim.seq.active(), "%s", sim.seq.snapshot(sim.now).message.c_str());
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(same(sim.seq.snapshot(sim.now)));
    // Stop pressed during the preflight of the recovery itself.
    CHECK(sim.seq.startRecover(0, {}, true, sim.now, &why));
    sim.run(0.004);
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(same(sim.seq.snapshot(sim.now)));
    CHECK(sim.fw.physical(0) == away);
    // The link drops during a preflight.
    CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now));
    sim.step();
    CHECK(sim.seq.active());
    sim.seq.linkLost(sim.now);
    CHECK(!sim.seq.active() && same(sim.seq.snapshot(sim.now)));
    // Declaring home stopped before it did anything.
    CHECK(sim.seq.startDeclareHome(33, true, sim.now, &why));
    sim.run(0.02);
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(same(sim.seq.snapshot(sim.now)));
    // A new run is still refused, and the recorded recovery still brings the arms home.
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now, &why) && has(why, "recover"));
    CHECK_MSG(sim.seq.startRecover(0, {}, true, sim.now, &why), "%s", why.c_str());
    CHECK(sim.runUntilIdle(40.0));
    CHECK(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0);
    CHECK(sim.seq.snapshot(sim.now).home_confirm_pending && !sim.seq.snapshot(sim.now).recover_needed);
    // The home confirmation survives a stopped preflight and a stopped explicit recovery too.
    CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now));
    sim.step();
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(sim.seq.snapshot(sim.now).home_confirm_pending);
    CHECK(sim.seq.startRecover(33, {RecoverMove{33, 50, false}}, true, sim.now, &why));
    sim.run(0.004);
    sim.seq.stop(sim.now);
    CHECK(sim.runUntilIdle(5.0));
    CHECK(sim.seq.snapshot(sim.now).home_confirm_pending);
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now, &why) && has(why, "declare home"));
}

// A recovery interrupted after it zeroed the counters, with nothing armed: its moves are still to do.
static void interrupted_recovery_keeps_what_is_left() {
    for (int how = 0; how < 2; ++how) {
        Sim sim;
        std::string why;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}, 33, true), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
        sim.seq.stop(sim.now);
        CHECK(sim.runUntilIdle(5.0));
        const long away = sim.fw.physical(0);
        CHECK(sim.seq.startRecover(0, {}, true, sim.now, &why));
        // Until the first reference of the recovery (it zeroes every counter) has been taken.
        const double end = sim.now + 10.0;
        while (sim.now < end && !(sim.seq.phase() == Phase::Stopping && sim.fw.pos[0] == 0)) sim.step();
        CHECK(sim.seq.phase() == Phase::Stopping && sim.fw.pos[0] == 0 && sim.fw.physical(0) == away);
        CHECK(!sim.seq.motionPossible());
        if (how == 0) { sim.seq.stop(sim.now); CHECK(sim.runUntilIdle(5.0)); }
        else sim.seq.linkLost(sim.now);
        Snapshot s = sim.seq.snapshot(sim.now);
        CHECK_MSG(s.recover_needed && s.recover_plan.size() == 1 && s.recover_plan[0].mask == 33 && s.recover_plan[0].counts == away,
                  "how %d plan %d", how, (int)s.recover_plan.size());
        CHECK(has(s.recover_note, "interrupted") && !s.home_confirm_pending);
        CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now, &why));
        // The recorded plan is usable: the counter now reads zero and that is what is expected.
        CHECK_MSG(sim.seq.startRecover(0, {}, true, sim.now, &why), "%s", why.c_str());
        CHECK(sim.runUntilIdle(40.0));
        s = sim.seq.snapshot(sim.now);
        CHECK_MSG(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0, "how %d arms at %ld %ld", how, sim.fw.physical(0), sim.fw.physical(5));
        CHECK(!s.recover_needed && s.home_confirm_pending);
    }
    // The state the driver stores survives its text form.
    RecoveryState r;
    r.needed = true; r.counts = -3120; r.expect_pos = -3120; r.mask = 33;
    r.plan = {RecoverMove{1, -3120, false}, RecoverMove{32, 2210, true}};
    r.note = "Motors other than 0 are estimates; check by eye.";
    r.home_confirm_pending = false; r.home_confirm_mask = 33;
    RecoveryState back;
    CHECK(parseRecoveryState(recoveryStateText(r), back) && back == r);
    RecoveryState home;
    home.home_confirm_pending = true; home.home_confirm_mask = 63; home.mask = 63;
    CHECK(parseRecoveryState(recoveryStateText(home), back) && back == home && back.any() && back.plan.empty());
    CHECK(!parseRecoveryState("", back) && !parseRecoveryState("needed=1 counts=5", back));
    CHECK(!parseRecoveryState("needed=1 counts=5 expect=5 mask=1 home=0 home_mask=1 plan=32:5:0 note=", back));   // motor outside the mask
    CHECK(!parseRecoveryState("needed=1 counts=5 expect=5 mask=1 home=0 home_mask=1 plan=1:99999:0 note=", back)); // beyond the window
    Sim sim;
    sim.seq.restoreRecoveryState(r);
    CHECK(sim.seq.recoveryState() == r && sim.seq.snapshot(sim.now).recover_needed);
    std::string why;
    CHECK(!sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}, 33, true), sim.now, &why) && has(why, "recover"));
}

// A firmware fault while the app verifies or disarms is a fault of the step, not a pass.
static void fault_while_verifying_or_disarming_is_not_a_pass() {
    for (int rev = 9; rev <= 10; ++rev) for (int where = 0; where < 2; ++where) {
        Sim sim;
        sim.fw.config_rev = rev;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0), sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(where == 0 ? Phase::Verifying : Phase::Disarming, 60.0));
        sim.fw.model.fault("TEST_DRIVE_FAULT");
        sim.fw.stopped(true);
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Fault && has(s.results[0].reason, "TEST_DRIVE_FAULT"),
                  "rev %d where %d: %s %s", rev, where, s.results.empty() ? "-" : verdictName(s.results[0].verdict),
                  s.results.empty() ? "-" : s.results[0].reason.c_str());
        CHECK_MSG(has(s.message, verdictName(Verdict::Fault)) && has(s.last_stop_reason, "TEST_DRIVE_FAULT"), "%s | %s", s.message.c_str(), s.last_stop_reason.c_str());
        CHECK(sim.fw.count("COM:STOP") >= 1 && !sim.fw.field);
    }
}

// DISARM refused or never confirmed: the step is not a pass and the sequence ends.
static void disarm_refused_is_not_a_pass() {
    for (int rev = 9; rev <= 10; ++rev) {
        Sim sim;
        sim.fw.config_rev = rev;
        SequenceConfig cfg = config({sine(2.0, 0.5, 1.0), sine(2.0, 0.5, 1.0)});
        CHECK(sim.seq.startSequence(cfg, sim.now));
        CHECK(sim.runUntilPhase(Phase::Verifying, 60.0));
        sim.fw.pad_off = 3;          // appears after the residual was read: the firmware refuses DISARM
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && has(s.results[0].reason, "DISARM_REJECTED"),
                  "rev %d: %s %s", rev, s.results.empty() ? "-" : verdictName(s.results[0].verdict), s.results.empty() ? "-" : s.results[0].reason.c_str());
        CHECK_MSG(!verdictPassed(s.results[0].verdict) && has(s.message, verdictName(Verdict::Aborted)), "%s", s.message.c_str());
        CHECK(sim.fw.count("COM:STOP") >= 1 && sim.fw.count("COM:ARM") == 1);    // the second step never started
    }
    {   // the firmware accepts nothing and says nothing
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Disarming, 60.0));
        // Put the model back into its run: the DISARM was lost on the way.
        sim.fw.model.phase = FakeBoard::Model::TRACKING;
        sim.fw.pulse = true;
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && has(s.results[0].reason, "DISARM_NOT_CONFIRMED"),
                  "%s", s.results.empty() ? "-" : s.results[0].reason.c_str());
    }
}

// Rev 10: COM:STOP from a pose run holds (state 9 HELD); the plan comes from the six counts.
static void rev10_stop_holds_and_reports_six_counts() {
    CHECK(std::string(stateName(8)) == "PARKING" && std::string(stateName(9)) == "HELD" && std::string(stateName(10)) == "?");
    long six[6];
    CHECK(parseSix("AXES:phase=9 ref=1 away=1 exact=1 pos=10,-20,30,-40,50,-60 tgt=1,2,3,4,5,6 stop=0,0,0,0,0,0 unc=0,0,7,0,0,0", "pos=", six) &&
          six[0] == 10 && six[1] == -20 && six[5] == -60);
    CHECK(parseSix("COM:HELD phase=9 ref=1 reason=X pos=1,2,3,4,5,6 unc=0,0,7,0,0,0", "unc=", six) && six[2] == 7);
    CHECK(!parseSix("AXES:phase=9 pos=1,2,3", "pos=", six) && !parseSix("AXES:phase=9", "pos=", six));
    Status st;
    CHECK(parseStatus("COM:state=7 ready=1 ref=1 token=5 arm_id=1 pos=0 target=0 pad=0 mask=63 goal=0 span=0 perr=0 raw_estop=0 reason=TRACKING_POSE_IK "
                      "sample_us=1 time_us=1 eng=2 g=1000 b=0 parked=0 gaps=1 jumps=2 rejoins=3 away=0 exact=1", st));
    CHECK(st.eng == 2 && st.gaps == 1 && st.jumps == 2 && st.rejoins == 3 && st.away == 0 && st.exact == 1 && st.reason == "TRACKING_POSE_IK");
    CHECK(parseStatus("COM:state=0 ready=1 ref=0 token=0 arm_id=0 pos=0 target=0 pad=0 mask=1 goal=0 span=0 perr=0 raw_estop=0 reason=BOOT", st));
    CHECK(st.eng == -1 && st.gaps == -1 && st.jumps == -1);          // rev 9: not reported

    {   // baked run, two arms apart
        Sim sim;
        std::string why;
        CHECK(sim.seq.startSequence(config({bakedStep(33, 14.0)}, 33, true), sim.now, &why));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        const double end = sim.now + 10.0;
        while (sim.now < end && !(std::labs(sim.fw.pos[0] - sim.fw.pos[5]) > 300 && std::labs(sim.fw.pos[0]) > 300 && std::labs(sim.fw.pos[5]) > 300)) sim.step();
        sim.seq.stop(sim.now);
        CHECK(sim.fw.model.phase == FakeBoard::Model::HELD && sim.fw.model.referenced && sim.fw.model.away);
        const long a0 = sim.fw.pos[0], a5 = sim.fw.pos[5];
        sim.run(0.2);
        CHECK(sim.seq.phase() == Phase::AbortStop && sim.seq.snapshot(sim.now).status.state == 9);
        CHECK(sim.runUntilIdle(5.0));
        Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(sim.fw.pos[0] == a0 && sim.fw.pos[5] == a5 && sim.fw.physical(0) == a0);      // the counts were kept
        CHECK(sim.fw.count("COM:AXES?") == 1 && sim.fw.count("COM:POSE?") == 0);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Stopped);
        CHECK(s.recover_needed && s.recover_plan.size() == 2);
        if (s.recover_plan.size() == 2) {
            CHECK(s.recover_plan[0].mask == 1 && s.recover_plan[0].counts == a0 && !s.recover_plan[0].estimated);
            CHECK(s.recover_plan[1].mask == 32 && s.recover_plan[1].counts == a5 && !s.recover_plan[1].estimated);
        }
        CHECK(has(s.recover_note, "latched"));
        // The app drops the field after a stop, so the hold ends in a fault; the counts stay.
        sim.run(0.01);
        CHECK_MSG(sim.fw.model.phase == FakeBoard::Model::FAULT && std::string(sim.fw.model.reason) == "HELD_REFERENCE_LOST",
                  "phase %d reason %s field %d", (int)sim.fw.model.phase, sim.fw.model.reason, (int)sim.fw.field);
        CHECK(sim.seq.startRecover(0, {}, true, sim.now, &why));
        CHECK(sim.runUntilIdle(60.0));
        CHECK(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0);
    }
    {   // a count the firmware is not sure of is an estimate
        Sim sim;
        sim.fw.unc_inject = 4;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}, 33, true), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
        sim.seq.stop(sim.now);
        CHECK(sim.runUntilIdle(5.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.recover_plan.size() == 1 && s.recover_plan[0].mask == 33 && s.recover_plan[0].estimated && has(s.recover_note, "uncertain"));
    }
    {   // a board found holding: only recovery or declaring home may start
        Sim sim;
        std::string why;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Engaging, 30.0));
        sim.run(0.5);
        sim.fw.receive("COM:STOP", sim.now);      // someone else's stop, at the reference
        sim.fw.out.clear();
        sim.seq.linkLost(sim.now);
        sim.fw.field = true;                      // the field stays on: the hold stands
        sim.run(0.5);
        CHECK(sim.fw.model.phase == FakeBoard::Model::HELD);
        sim.seq.restoreRecoveryState(RecoveryState{});
        CHECK(sim.seq.startPreflight(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        const Check* c = findCheck(s, "status");
        CHECK(!s.preflight_ok && c && !c->ok && has(c->detail, "HELD") && has(c->detail, "recover"));
        CHECK(sim.seq.startDeclareHome(1, true, sim.now, &why));
        CHECK(sim.runUntilIdle(10.0));
        CHECK(has(sim.seq.snapshot(sim.now).message, "Home declared"));
    }
}

// Rev 10: the firmware parks (state 8) or its pose stage drops the stream: the app stops
// streaming, asks for the park and reports the step as not passed. No hard stop.
static void rev10_park_instead_of_hard_stop() {
    for (int how = 0; how < 3; ++how) {
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0), sine(2.0, 0.5, 1.0)}, 33, true), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
        if (how == 0) {
            // The firmware parks by itself (as after a lost host heartbeat).
            CHECK(sim.fw.model.park(sim.fw.model.token, sim.fw.model.arm_id, (uint64_t)(sim.now * 1e6), sim.fw.inputs(sim.fw.model.mask)));
        } else if (how == 1) {
            // The app stalls for 150 ms: a real stream gap, shorter than the host heartbeat.
            const double end = sim.now + 0.15;
            while (sim.now < end) { sim.now += 0.001; sim.fw.step(sim.now); }
            sim.fw.out.clear();
            CHECK(sim.fw.gaps == 1 && sim.fw.eng == 3 && sim.fw.model.phase == FakeBoard::Model::TRACKING);
        } else {
            // A packet 10 mm away from the stream: refused by the pose stage, never applied.
            const long before = sim.fw.target[0];
            sim.fw.receive(sfmt("COM:POSE %lu %lu 15 0 0 %ld 0 0 0", (unsigned long)sim.fw.model.token, (unsigned long)sim.fw.model.arm_id,
                                sim.fw.pose_in[2] + 10000), sim.now);
            sim.fw.step(sim.now + 0.001);
            CHECK(sim.fw.jumps == 1 && sim.fw.gaps == 0 && sim.fw.eng == 3);
            CHECK(std::labs(sim.fw.target[0] - before) < 400);
        }
        const size_t stops = sim.fw.count("COM:STOP");
        CHECK(sim.runUntilPhase(Phase::Parking, 2.0));
        CHECK(sim.fw.count("COM:PARK") == 1);
        const size_t poses = sim.fw.count("COM:POSE ");
        CHECK_MSG(sim.runUntilIdle(15.0), "how %d phase %s", how, phaseName(sim.seq.phase()));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(sim.fw.count("COM:POSE ") == poses);                 // no pose after the park began
        CHECK(sim.fw.count("COM:STOP") == stops);                  // no hard stop
        CHECK_MSG(sim.fw.physical(0) == 0 && sim.fw.physical(5) == 0, "how %d arms at %ld %ld", how, sim.fw.physical(0), sim.fw.physical(5));
        CHECK(sim.fw.model.phase == FakeBoard::Model::OFF && !sim.fw.field);
        CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted &&
                  has(s.results[0].reason, how == 0 ? "FIRMWARE_PARKING" : "POSE_STREAM_LOST") && has(s.results[0].reason, "parked"),
                  "how %d: %s", how, s.results.empty() ? "-" : s.results[0].reason.c_str());
        CHECK(!s.recover_needed && !s.home_confirm_pending && s.results[0].final_pos == 0);
        CHECK(sim.fw.count("COM:ARM") == 1);                       // the sequence ended there
    }
    {   // rev 9 knows no state 8: an unknown state is a hard stop
        Sim sim;
        sim.fw.config_rev = 9;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        sim.seq.onLine("COM:state=8 ready=1 ref=1 token=1 arm_id=1 pos=100 target=100 pad=100 mask=1 goal=100 span=100 perr=0 raw_estop=0 reason=X", sim.now);
        CHECK(sim.seq.phase() == Phase::AbortStop && sim.fw.count("COM:STOP") == 1 && sim.fw.count("COM:PARK") == 0);
        CHECK(sim.runUntilIdle(5.0));
    }
}

// Rev 10: the engagement tail of COM:TUNE, the ease-in before the profile and the counters.
static void rev10_engagement_tune_and_counters() {
    {
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 2.0, false)}, 63, true), sim.now));
        CHECK(sim.runUntilPhase(Phase::Engaging, 30.0));
        CHECK(sim.fw.count("COM:TUNE 200000 ") == 1);
        std::string tune;
        for (const std::string& l : sim.fw.log) if (l.rfind("COM:TUNE ", 0) == 0) tune = l;
        CHECK_MSG(has(tune, " 3000 3000 100 2000 20000"), "%s", tune.c_str());     // a slow heave: the firmware defaults
        CHECK(sim.fw.tune_tail[0] == 3000 && sim.fw.tune_tail[3] == 2000 && sim.fw.tune_tail[4] == 20000);
        const double t0 = sim.now;
        CHECK(sim.runUntilPhase(Phase::RampIn, 10.0));
        CHECK(sim.now - t0 > 2.9 && sim.now - t0 < 3.4 && sim.fw.eng == 2 && sim.fw.pos[0] == 0);   // eased in on zero poses
        CHECK(sim.runUntilIdle(60.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass);
        const StepResult& r = s.results[0];
        CHECK(r.engage_valid && r.pose_gaps == 0 && r.pose_jumps == 0 && r.pose_rejoins == 0 && !r.not_clean);
        CHECK_MSG(r.cmd_max < 250.0, "cmd_max %.1f", r.cmd_max);                    // the profile was not attenuated
        const std::string csv = resultsCsv(s.results);
        CHECK_MSG(has(csv, ",count_untrusted,pose_gaps,pose_jumps,pose_rejoins,port,fingerprint,sim\n") && has(csv, ",0,0,0,0,\"\",\"\",0\n"), "%s", csv.c_str());
        ExportMeta meta;
        CHECK(has(resultsJson(meta, s.results, s.dir), "\"engagement\": {\"gaps\": 0, \"jumps\": 0, \"rejoins\": 0}"));
    }
    {   // a fast heave needs a wider jump limit: sent, read back, and the run is continuous
        Sim sim;
        const Step fast = sine(6.0, 3.0, 1.0, false);
        if (checkStep(fast, Tune{}, 1).ok) {
            CHECK(sim.seq.startSequence(config({fast}), sim.now));
            CHECK(sim.runUntilIdle(60.0));
            const Snapshot s = sim.seq.snapshot(sim.now);
            CHECK_MSG(sim.fw.tune_tail[3] > 2000 && sim.fw.tune_tail[3] <= 50000, "jump_um %ld", sim.fw.tune_tail[3]);
            CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass && s.results[0].pose_jumps == 0,
                      "%s", s.results.empty() ? "-" : s.results[0].reason.c_str());
        } else CHECK(false);
    }
    {   // the firmware does not take the tail: nothing arms
        Sim sim;
        sim.fw.no_tune_echo = false;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Tuning, 30.0));
        sim.fw.tune_tail[3] = 777;        // the readback differs from what was sent
        sim.fw.model.phase = FakeBoard::Model::ARMED;   // the board refuses a new COM:TUNE while active; the reply is the old one
        sim.fw.model.phase = FakeBoard::Model::OFF;
        CHECK(sim.runUntilPhase(Phase::TuneVerify, 2.0) || !sim.seq.active());
        sim.fw.tune_tail[3] = 777;
        CHECK(sim.runUntilIdle(10.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && has(s.results[0].reason, "TUNE_MISMATCH"));
        CHECK(sim.fw.count("COM:ARM") == 0);
    }
    {   // counters that are not zero at the end are not a pass
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0), sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 60.0));
        sim.fw.rejoins = 1;               // a rejoin the stream itself survived: seen in the final COM:POSE? read
        CHECK(sim.runUntilIdle(20.0));
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK_MSG(s.results.size() == 1 && s.results[0].verdict == Verdict::Aborted && s.results[0].not_clean && s.results[0].pose_rejoins == 1 &&
                  has(s.results[0].reason, "not continuous"), "%s %s rejoins %ld", s.results.empty() ? "-" : verdictName(s.results[0].verdict),
                  s.results.empty() ? "-" : s.results[0].reason.c_str(), s.results.empty() ? -9L : s.results[0].pose_rejoins);
    }
    {   // rev 9: ten values, no ease-in phase
        Sim sim;
        sim.fw.config_rev = 9;
        CHECK(sim.seq.startSequence(config({sine(2.0, 0.5, 1.0)}), sim.now));
        CHECK(sim.runUntilIdle(60.0));
        std::string tune;
        for (const std::string& l : sim.fw.log) if (l.rfind("COM:TUNE ", 0) == 0) tune = l;
        int spaces = 0;
        for (char ch : tune) if (ch == ' ') ++spaces;
        CHECK_MSG(spaces == 10, "%s", tune.c_str());
        const Snapshot s = sim.seq.snapshot(sim.now);
        CHECK(s.results.size() == 1 && s.results[0].verdict == Verdict::Pass && !s.results[0].engage_valid && s.caps.legacy());
    }
}

// The sim board itself as rev 10 and as rev 9.
static void sim_board_rev10_stop_and_stage() {
    {
        Sim sim;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}, 63, true), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        while (std::labs(sim.fw.pos[0]) < 3000) sim.step();
        FakeBoard& fw = sim.fw;
        fw.out.clear();
        const long at = fw.pos[0];
        fw.receive("COM:STOP", sim.now);
        CHECK(fw.model.phase == FakeBoard::Model::HELD && fw.model.referenced && fw.model.away && !fw.pulse);
        CHECK(std::string(fw.model.reason) == "STOP_OR_EXTERNAL_HELD");
        CHECK(fw.out.size() == 2 && has(fw.out[0], sfmt("COM:HELD phase=9 ref=1 reason=STOP_OR_EXTERNAL_HELD pos=%ld,%ld,", at, at).c_str()) &&
              has(fw.out[0], " unc=0,0,0,0,0,0") && has(fw.out[1], "COM:STOP requested"));
        fw.out.clear();
        fw.receive("COM:AXES?", sim.now);
        CHECK(fw.out.size() == 1 && has(fw.out[0], sfmt("AXES:phase=9 ref=1 away=1 exact=1 pos=%ld,", at).c_str()) && has(fw.out[0], sfmt(" stop=%ld,", at).c_str()));
        fw.out.clear();
        fw.receive("COM:STATUS", sim.now);
        CHECK(has(fw.out[0], "COM:state=9 ") && has(fw.out[0], " away=1 exact=1") && has(fw.out[0], sfmt(" pos=%ld ", at).c_str()));
        fw.out.clear();
        // A second stop changes nothing; the hold stands while the field is on.
        fw.receive("COM:STOP", sim.now);
        for (int i = 0; i < 500; ++i) { sim.now += 0.001; fw.step(sim.now); }
        CHECK(fw.model.phase == FakeBoard::Model::HELD && fw.pos[0] == at && fw.torque);
        // REARM at the held counts, then PARK: the firmware's own way home.
        fw.out.clear();
        fw.receive(sfmt("COM:REARM %lu", (unsigned long)fw.model.token), sim.now);
        CHECK(has(fw.out.back(), "COM:ACCEPT kind=10"));
        for (int i = 0; i < 1500 && fw.model.phase != FakeBoard::Model::ARMED; ++i) {
            sim.now += 0.001; fw.step(sim.now);
            if (i % 50 == 0) fw.receive(sfmt("COM:KEEP %lu %lu", (unsigned long)fw.model.token, (unsigned long)fw.model.arm_id), sim.now);
        }
        CHECK(fw.model.phase == FakeBoard::Model::ARMED && fw.model.away && fw.pos[0] == at);
        fw.out.clear();
        fw.receive(sfmt("COM:PARK %lu %lu", (unsigned long)fw.model.token, (unsigned long)fw.model.arm_id), sim.now);
        CHECK(has(fw.out.back(), "COM:ACCEPT kind=9") && fw.model.phase == FakeBoard::Model::PARKING);
        for (int i = 0; i < 8000 && fw.model.phase == FakeBoard::Model::PARKING; ++i) {
            sim.now += 0.001; fw.step(sim.now);
            if (i % 50 == 0) fw.receive(sfmt("COM:KEEP %lu %lu", (unsigned long)fw.model.token, (unsigned long)fw.model.arm_id), sim.now);
        }
        CHECK_MSG(fw.model.phase == FakeBoard::Model::OFF && fw.model.referenced && fw.pos[0] == 0 && fw.pos[5] == 0 && fw.physical(0) == 0,
                  "phase %d reason %s pos %ld", (int)fw.model.phase, fw.model.reason, fw.pos[0]);
        CHECK(std::string(fw.model.reason) == "PARKED_REFERENCE_KEPT");
        // The field goes: the reference does not survive it.
        fw.receive("R14:FIELD=0", sim.now);
        for (int i = 0; i < 50; ++i) { sim.now += 0.001; fw.step(sim.now); }
        CHECK(!fw.model.referenced);
    }
    {   // a TRACK move is no pose run: COM:STOP there is a fault, as on every older rev
        Sim sim;
        DirConfig d;
        d.motor = 0;
        CHECK(sim.seq.startDirectionCheck(d, sim.now));
        CHECK(sim.runUntilPhase(Phase::TrackMove, 20.0));
        sim.run(1.0);
        sim.fw.out.clear();
        sim.fw.receive("COM:STOP", sim.now);
        CHECK(sim.fw.model.phase == FakeBoard::Model::FAULT && !sim.fw.model.referenced && !sim.fw.torque);
        CHECK(has(sim.fw.out[0], "COM:HELD phase=6 ref=0 reason=STOP_OR_EXTERNAL_FAULT"));
        sim.seq.stop(sim.now);
        CHECK(sim.runUntilIdle(5.0));
    }
    {   // rev 9: every stop is a fault, no COM:HELD line, no rev 10 commands, ten-value TUNE only
        Sim sim;
        sim.fw.config_rev = 9;
        CHECK(sim.seq.startSequence(config({sine(5.0, 0.5, 6.0)}), sim.now));
        CHECK(sim.runUntilPhase(Phase::Hold, 30.0));
        sim.fw.out.clear();
        sim.fw.receive("COM:STOP", sim.now);
        CHECK(sim.fw.model.phase == FakeBoard::Model::FAULT && !sim.fw.model.referenced);
        CHECK(sim.fw.out.size() == 1 && has(sim.fw.out[0], "COM:STOP requested"));
        sim.fw.out.clear();
        sim.fw.receive("COM:AXES?", sim.now);
        sim.fw.receive("COM:PARK 1 1", sim.now);
        sim.fw.receive("COM:REARM 1", sim.now);
        sim.fw.receive("COM:TUNE 200000 500 40000 707 1 2 0 0 0 0 3000 3000 100 2000 20000", sim.now);
        CHECK(sim.fw.out.size() == 4);
        for (const std::string& l : sim.fw.out) CHECK(has(l, "COM:ERR"));
        sim.fw.out.clear();
        sim.fw.receive("COM:STATUS", sim.now);
        CHECK(!has(sim.fw.out[0], " eng=") && !has(sim.fw.out[0], " gaps="));
        sim.fw.receive("FIXTURE?", sim.now);
        CHECK(has(sim.fw.out[1], "COM_CONFIG:rev=9,") && !has(sim.fw.out[1], "engage"));
        sim.seq.stop(sim.now);
        CHECK(sim.runUntilIdle(5.0));
    }
    {   // the rev 10 COM_CONFIG line is the one of controller/include/FixtureConfig.h
        FakeBoard fw;
        fw.receive("FIXTURE?", 1.0);
        CHECK(fw.out.size() == 2 && fw.out[0] ==
              "COM_CONFIG:rev=10,axis_mask=1,required_drive_mask=63,hall_required=0,move_cap=350,window=500,heartbeat_ms=250,"
              "normal_motion_locked=1,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=200000,"
              "engage=1,in_ms=3000,out_ms=3000,gap_ms=100");
        fw.out.clear();
        fw.receive("COM:TUNE 200000 500 40000 707 1 2 0 0 0 0 3000 3000 100 60000 20000", 1.0);    // jump_um beyond 50 mm
        CHECK(has(fw.out.back(), "COM:REJECT kind=7"));
        fw.receive("COM:TUNE 200000 500 40000 707 1 2 0 0 0 0 1000 2000 50 4000 30000", 1.0);
        CHECK(has(fw.out.back(), "COM:ACCEPT kind=7"));
        fw.receive("COM:TUNE?", 1.0);
        CHECK(has(fw.out.back(), " in_ms=1000 out_ms=2000 gap_ms=50 jump_um=4000 jump_urad=30000"));
        fw.receive("COM:TUNE 200000 500 40000 707 1 2 0 0 0 0", 1.0);                              // ten values: the tail takes the defaults
        fw.receive("COM:TUNE?", 1.0);
        CHECK(has(fw.out.back(), " in_ms=3000 out_ms=3000 gap_ms=100 jump_um=2000 jump_urad=20000"));
    }
}

int main() {
    printf("=== Test Sequences ===\n");
    RUN(limits_match_python_runner);
    RUN(presets_are_within_limits);
    RUN(mask_and_operator_gate);
    RUN(profiles);
    RUN(parsers);
    RUN(m6p_reader);
#ifdef TSEQ_REPO_M6P
    RUN(m6p_repo_lap);
#endif
    RUN(slices_and_mapping);
    RUN(scaling_into_the_envelope);
    RUN(start_refusals_send_nothing);
    RUN(preflight_failures_do_not_arm);
    RUN(sequence_passes_and_advances);
    RUN(single_step_without_auto_advance);
    RUN(six_axis_pad_residual_is_a_warning);
    RUN(two_axis_pad_residual_stops_the_sequence);
    RUN(firmware_fault_stops_and_offers_recovery);
    RUN(operator_stop_recover_and_declare_home);
    RUN(stop_always_sends_stop);
    RUN(silent_board_and_lost_link);
    RUN(drive_alarm_during_motion);
    RUN(direction_check);
    RUN(explicit_recovery_move);
    RUN(baked_step_runs_and_reports_tracking);
    RUN(baked_step_refused_when_firmware_geometry_differs);
    RUN(baked_step_stop_and_per_axis_recovery);
    RUN(recorded_recovery_refused_after_counter_change);
    RUN(idle_monitor_polls);
    RUN(firmware_caps_from_com_config);
    RUN(poll_mode_preflight);
    RUN(phase_frame_is_checked_before_motion);
    RUN(poll_mode_residual_is_not_a_pass);
    RUN(lap_as_proven_preset_and_ladder);
    RUN(rate_cap_makes_a_baked_run_not_clean);
    RUN(sim_board_engine_mode_and_estop);
    RUN(unarmed_abort_keeps_the_recovery_plan);
    RUN(interrupted_recovery_keeps_what_is_left);
    RUN(fault_while_verifying_or_disarming_is_not_a_pass);
    RUN(disarm_refused_is_not_a_pass);
    RUN(rev10_stop_holds_and_reports_six_counts);
    RUN(rev10_park_instead_of_hard_stop);
    RUN(rev10_engagement_tune_and_counters);
    RUN(sim_board_rev10_stop_and_stage);
    printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
