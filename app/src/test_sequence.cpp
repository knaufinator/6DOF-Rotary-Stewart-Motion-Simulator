// Test Sequences core: limits, firmware reply parser, state machine, export.
// See test_sequence.h and docs/APP_TEST_SEQUENCES.md.
#include "test_sequence.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

namespace tseq {
namespace {

const double kPi = 3.14159265358979323846;

std::string fmt(const char* f, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}
bool startsWith(const std::string& s, const char* p) { return s.compare(0, strlen(p), p) == 0; }
std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (unsigned char)s[a] <= ' ') ++a;
    while (b > a && (unsigned char)s[b - 1] <= ' ') --b;
    return s.substr(a, b - a);
}
long fieldLong(const Fields& f, const char* key, long def = 0) {
    long long v;
    return fieldInt(f, key, v) ? (long)v : def;
}
bool isPf(Phase p) { return p >= Phase::PfIdentity && p <= Phase::PfEngMode; }
long labs_(long v) { return v < 0 ? -v : v; }

bool tuneValid(const Tune& t, std::string& why) {
    if (t.rate < 2000 || t.rate > kRateMaxPps) why = "tune: rate must be 2000..200000 pulses/s";
    else if (t.lp_hz < 0 || t.lp_hz > 200) why = "tune: low-pass must be 0..200 Hz";
    else if (t.lp_q < 0.3 || t.lp_q > 2.0) why = "tune: low-pass Q must be 0.3..2";
    else if (t.div < 1 || t.div > 8) why = "tune: stage divider must be 1..8";
    else if (t.lp_hz > 0 && t.lp_hz * 4 * 500 * t.div > 1000000.0) why = "tune: low-pass too high for the stage rate";
    else if (t.slew_mm_s < 0) why = "tune: slew must be >= 0";
    else if (t.lead_ms < 0 || t.lead_ms > 100) why = "tune: lead must be 0..100 ms";
    else if (t.lead_tau_ms < 0 || t.lead_tau_ms > 50) why = "tune: lead smoothing must be 0..50 ms";
    else if (t.interval_ms < 5 || t.interval_ms > 100) why = "tune: pose interval must be 5..100 ms";
    else if (t.stream_ms < 5 || t.stream_ms > 50) why = "tune: stream period must be 5..50 ms";
    else if (t.ramp_cycles < 0.5 || t.ramp_cycles > 10) why = "tune: ramp must be 0.5..10 cycles";
    else return true;
    return false;
}

}  // namespace

// Limits

StepCheck checkStep(const Step& s, const Tune& t, int mask) {
    StepCheck c;
    if (!tuneValid(t, c.why)) return c;
    const double lead_ms = s.lead ? t.lead_ms : 0.0, tau_ms = s.lead ? t.lead_tau_ms : 0.0;
    const int rate_max = std::min(t.rate, kRateMaxPps);
    if (s.source == Source::Sine) {
        if (!(s.amp_deg > 0.0) || s.amp_deg > kAmpMaxDeg + 1e-9) { c.why = fmt("amplitude must be above 0 and at most %.0f deg", kAmpMaxDeg); return c; }
        if (!(s.hz >= kHzMin) || s.hz > kHzMax) { c.why = fmt("frequency must be %.2f..%.1f Hz", kHzMin, kHzMax); return c; }
        if (!(s.hold_s >= kHoldMinS) || s.hold_s > kHoldMaxS) { c.why = fmt("hold must be %.0f..%.0f s", kHoldMinS, kHoldMaxS); return c; }
        c.amp_pulses = (int)std::lround(s.amp_deg * kPulsesPerDeg);
        // Same sum as r14_pose_run.py: the lead adds amplitude, 5 % margin, 56 pulses of slack.
        const double swing = std::hypot(1.0, 2.0 * kPi * s.hz * (lead_ms + tau_ms) / 1000.0);
        c.window = (int)(c.amp_pulses * swing * (lead_ms > 0 ? 1.05 : 1.0)) + 56;
        c.peak_pps = c.amp_pulses * 2.0 * kPi * s.hz;
        c.ramp_s = t.ramp_cycles / s.hz;
        c.duration_s = 2.0 * c.ramp_s + s.hold_s;
    } else {
        const PoseTrack* k = s.track.get();
        if (!k || k->frames() < 2 || !(k->rate_hz > 0)) { c.why = "baked run has no pose track yet (run the pre-check)"; return c; }
        if (s.lead && k->lead_s + 1e-9 < (lead_ms + tau_ms) / 1000.0) { c.why = "baked run was checked for a shorter lead than the tune uses"; return c; }
        double peak = 0, led = 0, pps = 0;
        for (int i = 0; i < 6; ++i) if ((mask >> i) & 1) {
            peak = std::max(peak, k->peak_counts[i]);
            led = std::max(led, k->led_peak[i]);
            pps = std::max(pps, k->peak_pps[i]);
        }
        c.amp_pulses = (int)std::ceil(peak - 1e-6);
        c.window = s.lead ? (int)(led * 1.05) + 56 : (int)peak + 56;
        c.peak_pps = pps;
        c.ramp_s = k->fade_s;
        c.duration_s = k->duration();
        if (peak > kAmpMaxDeg * kPulsesPerDeg + 0.5) { c.why = fmt("baked run reaches %.2f deg, limit %.0f deg", peak / kPulsesPerDeg, kAmpMaxDeg); return c; }
        if (c.duration_s > kBakedMaxS + 2.0 * k->fade_s + 1.0) { c.why = fmt("baked run is %.0f s long, limit %.0f s", c.duration_s, kBakedMaxS); return c; }
    }
    if (c.window > kWindowMax) { c.why = fmt("needs a window of %d pulses, limit %d%s", c.window, kWindowMax, s.lead ? " (lead adds 5 % and its own swing)" : ""); return c; }
    if (c.peak_pps > rate_max) { c.why = fmt("peak rate %.0f pulses/s, limit %d", c.peak_pps, rate_max); return c; }
    c.ok = true;
    return c;
}

std::string tuneCommand(const Step& s, const Tune& t, int window) {
    return fmt("COM:TUNE %d %d %ld %ld %d %d %ld 0 %ld %ld", t.rate, window, std::lround(t.lp_hz * 1000.0),
               std::lround(t.lp_q * 1000.0), t.interp ? 1 : 0, t.div, std::lround(t.slew_mm_s * 1000.0),
               s.lead ? std::lround(t.lead_ms * 1000.0) : 0L, s.lead ? std::lround(t.lead_tau_ms * 1000.0) : 0L);
}

double maxAmplitudeDeg(double hz, bool lead, const Tune& t) {
    Step s;
    s.hz = hz; s.lead = lead; s.hold_s = kHoldMinS;
    for (int tenth = (int)(kAmpMaxDeg * 10); tenth >= 1; --tenth) {
        s.amp_deg = tenth / 10.0;
        if (checkStep(s, t).ok) return s.amp_deg;
    }
    return 0.0;
}

int maskCount(int mask) { int n = 0; for (int i = 0; i < 6; ++i) n += (mask >> i) & 1; return n; }

std::string maskText(int mask) {
    if (mask == 63) return "all six";
    if (mask <= 0 || mask > 63) return "none";
    std::string s = maskCount(mask) == 1 ? "motor " : "motors ";
    bool first = true;
    for (int i = 0; i < 6; ++i) if ((mask >> i) & 1) { if (!first) s += "+"; s += char('0' + i); first = false; }
    return s;
}

MaskCheck checkSequenceMask(int mask, bool operator_present) {
    MaskCheck c;
    if (mask < 1 || mask > 63) c.why = "select at least one motor";
    else if (!(mask & 1)) c.why = "motor 0 must be part of a sequence: position, target and the pulse counter are reported for axis 0 only";
    else if (mask != 1 && !operator_present) c.why = "motors beyond motor 0 need the operator at the machine: confirm \"operator present\"";
    else c.ok = true;
    return c;
}

MaskCheck checkDirectionMotor(int motor, bool operator_present) {
    MaskCheck c;
    if (motor < 0 || motor > 5) c.why = "motor must be 0..5";
    else if (motor != 0 && !operator_present) c.why = "motors 1 to 5 need the operator at the machine: confirm \"operator present\"";
    else c.ok = true;
    return c;
}

int defaultResidualTolerance(int mask) { return maskCount(mask) > 2 ? kPadTolerance : 0; }

std::vector<Step> presetHeaveRampUp() {
    std::vector<Step> v;
    const double amps[] = {2.0, 5.0, 7.5, 10.0};
    for (double a : amps) {
        Step s;
        s.amp_deg = a; s.hz = 0.5; s.hold_s = 6.0;
        s.lead = a < 10.0;   // 10 deg with lead needs 7375 pulses of window
        v.push_back(s);
    }
    return v;
}

std::vector<Step> presetLargerFaster() {
    std::vector<Step> v;
    auto add = [&](double amp, double hz, double hold, bool lead) {
        Step s;
        s.amp_deg = amp; s.hz = hz; s.hold_s = hold; s.lead = lead;
        v.push_back(s);
    };
    add(10.0, 0.5, 20.0, false);   // heave-02 of 2026-11-18
    add(9.4, 0.5, 20.0, true);     // heave-03 (largest amplitude that fits the window with lead)
    add(5.0, 0.75, 10.0, true);
    add(5.0, 1.0, 10.0, true);
    add(5.0, 1.5, 10.0, true);
    add(3.0, 2.0, 10.0, true);
    return v;
}

Tune presetLapAsProvenTune() {
    Tune t;
    t.rate = 200000; t.lp_hz = 40.0; t.lp_q = 0.707; t.interp = true; t.div = 2;
    t.lead_ms = 0.0; t.lead_tau_ms = 0.0;
    t.interval_ms = 15; t.stream_ms = 10;
    return t;
}

double sineProfile(double t, double amp_pulses, double hz, double ramp_s, double hold_s) {
    if (t <= 0.0 || t >= 2.0 * ramp_s + hold_s) return 0.0;
    double env = 1.0;
    if (t < ramp_s) env = 0.5 * (1.0 - std::cos(kPi * t / ramp_s));
    else if (t > ramp_s + hold_s) env = 0.5 * (1.0 + std::cos(kPi * (t - ramp_s - hold_s) / ramp_s));
    return amp_pulses * env * std::sin(2.0 * kPi * hz * t);
}

double shiftProfile(double t, double counts, double seconds) {
    if (t <= 0.0) return 0.0;
    if (t >= seconds || seconds <= 0.0) return counts;
    return counts * 0.5 * (1.0 - std::cos(kPi * t / seconds));
}

double bumpProfile(double t, double counts, double rise_s, double hold_s) {
    if (t <= 0.0 || t >= 2.0 * rise_s + hold_s) return 0.0;
    if (t < rise_s) return shiftProfile(t, counts, rise_s);
    if (t <= rise_s + hold_s) return counts;
    return counts - shiftProfile(t - rise_s - hold_s, counts, rise_s);
}

// Firmware replies

Fields parseFields(const std::string& line) {
    Fields f;
    size_t i = line.find(':');
    i = i == std::string::npos ? 0 : i + 1;
    while (i < line.size()) {
        while (i < line.size() && (line[i] == ' ' || line[i] == ',' || line[i] == '\r' || line[i] == '\n' || line[i] == '\t')) ++i;
        size_t j = i;
        while (j < line.size() && line[j] != ' ' && line[j] != ',' && line[j] != '\r' && line[j] != '\n' && line[j] != '\t') ++j;
        if (j > i) {
            const std::string tok = line.substr(i, j - i);
            const size_t eq = tok.find('=');
            if (eq != std::string::npos && eq > 0) f[tok.substr(0, eq)] = tok.substr(eq + 1);
        }
        i = j;
    }
    return f;
}

bool fieldInt(const Fields& f, const char* key, long long& out) {
    auto it = f.find(key);
    if (it == f.end() || it->second.empty()) return false;
    char* end = nullptr;
    const long long v = strtoll(it->second.c_str(), &end, 0);
    if (end == it->second.c_str() || *end) return false;
    out = v;
    return true;
}

bool parseStatus(const std::string& line, Status& out) {
    if (!startsWith(line, "COM:state=")) return false;
    const Fields f = parseFields(line);
    long long v;
    if (!fieldInt(f, "state", v) || !fieldInt(f, "pos", v) || !fieldInt(f, "pad", v) || !fieldInt(f, "target", v)) return false;
    Status s;
    s.valid = true;
    s.state = (int)fieldLong(f, "state"); s.ready = (int)fieldLong(f, "ready"); s.ref = (int)fieldLong(f, "ref");
    s.mask = (int)fieldLong(f, "mask", 1); s.raw_estop = (int)fieldLong(f, "raw_estop");
    if (fieldInt(f, "token", v)) s.token = (uint32_t)v;
    if (fieldInt(f, "arm_id", v)) s.arm_id = (uint32_t)v;
    s.pos = fieldLong(f, "pos"); s.target = fieldLong(f, "target"); s.pad = fieldLong(f, "pad");
    s.goal = fieldLong(f, "goal"); s.span = fieldLong(f, "span"); s.perr = fieldLong(f, "perr");
    if (fieldInt(f, "eng", v)) s.eng = (int)v;
    if (fieldInt(f, "away", v)) s.away = (int)v;
    if (fieldInt(f, "exact", v)) s.exact = (int)v;
    if (fieldInt(f, "gaps", v)) s.gaps = (long)v;
    if (fieldInt(f, "jumps", v)) s.jumps = (long)v;
    if (fieldInt(f, "rejoins", v)) s.rejoins = (long)v;
    auto it = f.find("reason");
    if (it != f.end()) s.reason = it->second;
    out = s;
    return true;
}

const char* stateName(int state) {
    static const char* names[] = {"OFF", "TORQUE_WAIT", "SUPERVISOR_WAIT", "PULSE_WAIT", "ARMED", "MOVING", "FAULT", "TRACKING",
                                  "PARKING", "HELD"};
    return state >= 0 && state <= 9 ? names[state] : "?";
}

bool parseSix(const std::string& line, const char* key, long out[6]) {
    const std::string k = std::string(" ") + key;
    const size_t at = line.find(k);
    if (at == std::string::npos) return false;
    long v[6];
    if (sscanf(line.c_str() + at + k.size(), "%ld,%ld,%ld,%ld,%ld,%ld", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
    for (int i = 0; i < 6; ++i) out[i] = v[i];
    return true;
}

bool parseBoard(const std::string& line, Board& out) {
    if (!startsWith(line, "R14:iox=")) return false;
    const Fields f = parseFields(line);
    Board b;
    b.valid = true;
    auto it = f.find("alarms");
    if (it != f.end()) b.alarms = it->second;
    b.pulse_enable = (int)fieldLong(f, "pulse_enable", -1); b.torque_q_all = (int)fieldLong(f, "torque_q_all", -1);
    b.field_good_local = (int)fieldLong(f, "field_good_local", -1); b.field_fault = (int)fieldLong(f, "field_fault", -1);
    b.vcc5_mv = (int)fieldLong(f, "vcc5_mv", 0);
    out = b;
    return true;
}

bool parseEngine(const std::string& line, Engine& out) {
    if (!startsWith(line, "ENG:isr=")) return false;
    const Fields f = parseFields(line);
    Engine e;
    e.valid = true;
    auto u = [&](const char* k) { long long v = 0; fieldInt(f, k, v); return (uint32_t)v; };
    e.isr = u("isr"); e.cyc = u("cyc"); e.max = u("max"); e.gap_min = u("gap_min"); e.resync = u("resync");
    e.skip_max = u("skip_max"); e.guard_cap = u("guard_cap"); e.period = u("period"); e.dir_invert = u("dir_invert");
    e.booked = u("booked");
    out = e;
    return true;
}

bool parseFirmwareCaps(const std::string& config_line, FirmwareCaps& out) {
    out = FirmwareCaps{};
    if (!startsWith(config_line, "COM_CONFIG:")) return false;
    const Fields f = parseFields(config_line);
    long long rev = 0;
    if (!fieldInt(f, "rev", rev) || rev < 0 || rev > 100000) return false;
    FirmwareCaps c;
    c.valid = true;
    c.rev = (int)rev;
    c.engine_stats = c.rev >= kConfigRevRequired;
    c.frame = c.rev >= kConfigRevFrame;
    c.heartbeat_ms = (int)fieldLong(f, "heartbeat_ms");
    c.track_window = fieldLong(f, "track_window"); c.pose_rate_max = fieldLong(f, "pose_rate_max");
    c.track_mask_max = fieldLong(f, "track_mask_max");
    // The engagement is used only when the board announces it on a rev that can have it:
    // "engage=1,in_ms=3000,out_ms=3000,gap_ms=100" (controller/include/FixtureConfig.h).
    // Anything else, unknown keys included, is the legacy behaviour.
    c.ramp = c.rev >= kConfigRevRamp && fieldLong(f, "engage") == 1;
    if (c.ramp) {
        c.ramp_in_ms = (int)fieldLong(f, "in_ms"); c.ramp_out_ms = (int)fieldLong(f, "out_ms");
        c.gap_ms = (int)fieldLong(f, "gap_ms");
        c.gap_hold = c.gap_ms > 0;
        c.estop_keeps_count = true;   // rev 10: a stop from a pose run holds the counts (HELD)
    }
    out = c;
    return true;
}

bool parseEngMode(const std::string& line, EngMode& out) {
    out = EngMode{};
    if (!startsWith(line, "ENGMODE:")) return false;
    const Fields f = parseFields(line);
    EngMode m;
    m.valid = true; m.line = line;
    m.ok = (int)fieldLong(f, "ok", 0); m.mode = (int)fieldLong(f, "mode", -1); m.entry = (int)fieldLong(f, "entry", -1);
    m.deadman = fieldLong(f, "deadman"); m.flash_ops = fieldLong(f, "flash_ops");
    m.tv_fail = fieldLong(f, "tv_fail"); m.ipc = fieldLong(f, "ipc");
    out = m;
    return true;
}

bool parseEngFrame(const std::string& line, EngFrame& out) {
    out = EngFrame{};
    if (!startsWith(line, "ENGF:")) return false;
    const Fields f = parseFields(line);
    EngFrame e;
    e.valid = true;
    e.locked = (int)fieldLong(f, "locked", -1);
    e.write_unsure = fieldLong(f, "write_unsure", -1); e.write_slow = fieldLong(f, "write_slow");
    e.late_min = fieldLong(f, "late_min"); e.late_max = fieldLong(f, "late_max");
    out = e;
    return true;
}

bool HeaveTable::valid(std::string* why) const {
    auto fail = [&](const char* w) { if (why) *why = w; return false; };
    if (z_.size() < 3) return fail("heave table has fewer than three points");
    bool zero = false;
    for (size_t i = 0; i < z_.size(); ++i) {
        if (i && (z_[i] <= z_[i - 1] || c_[i] <= c_[i - 1])) return fail("heave table is not strictly increasing");
        if (z_[i] == 0.0) { if (c_[i] != 0.0) return fail("firmware IK does not give count 0 at the home pose"); zero = true; }
    }
    return zero ? true : fail("heave table has no home point");
}

bool HeaveTable::heaveForCount(double counts, double& z_um) const {
    if (z_.size() < 2 || counts < c_.front() || counts > c_.back()) return false;
    size_t i = 1;
    while (i + 1 < c_.size() && c_[i] < counts) ++i;
    const double f = (counts - c_[i - 1]) / (c_[i] - c_[i - 1]);
    z_um = z_[i - 1] + f * (z_[i] - z_[i - 1]);
    return true;
}

const char* verdictName(Verdict v) {
    switch (v) {
    case Verdict::Pass: return "PASS";
    case Verdict::PassWarn: return "PASS (warning)";
    case Verdict::PadResidual: return "PAD RESIDUAL";
    case Verdict::Stopped: return "STOPPED";
    case Verdict::Fault: return "FAULT";
    case Verdict::Aborted: return "ABORTED";
    default: return "-";
    }
}
const char* dirAnswerName(DirAnswer a) {
    switch (a) {
    case DirAnswer::Rose: return "rose";
    case DirAnswer::Dropped: return "dropped";
    case DirAnswer::NoMove: return "did not move";
    default: return "not answered";
    }
}
const char* opName(Op op) {
    switch (op) {
    case Op::Preflight: return "preflight";
    case Op::Sequence: return "sequence";
    case Op::DirectionCheck: return "direction_check";
    case Op::Recover: return "recover";
    case Op::DeclareHome: return "declare_home";
    default: return "idle";
    }
}
const char* phaseName(Phase p) {
    static const char* names[] = {
        "idle", "pf_identity", "pf_fixture", "pf_status", "pf_board", "pf_ik_table", "pf_ik_heave", "pf_ik_pose", "pf_engine", "pf_eng_mode",
        "tuning", "tune_verify", "field_on", "referencing", "arming", "settling",
        "ramp_in", "hold", "ramp_out", "returning", "verifying", "disarming", "stopping", "field_off", "pausing",
        "track_move", "track_settle", "abort_stop", "engaging", "parking"};
    const int i = (int)p;
    return i >= 0 && i < (int)(sizeof(names) / sizeof(names[0])) ? names[i] : "?";
}

// Sequencer

Sequencer::Sequencer(Send send) : send_(std::move(send)) {
    token_source_ = [] { static std::random_device rd; return (uint32_t)rd(); };
}

uint32_t Sequencer::newToken() { return 1u + token_source_() % 0x7FFFFFFEu; }
bool Sequencer::motionPossible() const { return armed_; }
bool Sequencer::streamPhase() const { return phase_ == Phase::RampIn || phase_ == Phase::Hold || phase_ == Phase::RampOut; }
int Sequencer::residualTolerance() const {
    if (cfg_.residual_tolerance >= 0) return std::min(cfg_.residual_tolerance, kPadTolerance);
    // Poll mode is count-exact on the bench: any pad residual there is not a pass.
    return poll_active_ ? 0 : defaultResidualTolerance(mask_);
}
int Sequencer::refMask() const {
    if (op_ == Op::Recover && rec_stage_ != 0 && rec_i_ < rec_plan_.size()) return rec_plan_[rec_i_].mask;
    return mask_;
}

bool Sequencer::isPolledReply(const std::string& line) {
    return startsWith(line, "COM:state=") || startsWith(line, "R14:iox=") || startsWith(line, "ENG:isr=") ||
           startsWith(line, "IK:c0=") || startsWith(line, "POSE:on=") || startsWith(line, "TUNE:rate=") ||
           startsWith(line, "ENGF:") || startsWith(line, "ENGMODE:") || startsWith(line, "AXES:") || startsWith(line, "COM:HELD");
}

void Sequencer::send(const std::string& cmd, double now, bool log) {
    if (log) event(now, "TX " + cmd);
    if (send_) send_(cmd);
}
void Sequencer::event(double now, const std::string& text) {
    if (events_.size() >= 8000) events_.erase(events_.begin(), events_.begin() + 2000);
    events_.push_back(fmt("%10.3f  ", now) + text);
}
void Sequencer::enter(Phase p, double now) { phase_ = p; phase_t0_ = now; sub_ = 0; cond_t0_ = -1.0; }

void Sequencer::ask(const std::string& cmd, const std::string& prefix, double now, double timeout, int tries) {
    ask_pending_ = true; ask_cmd_ = cmd; ask_prefix_ = prefix; ask_timeout_ = timeout;
    ask_deadline_ = now + timeout; ask_tries_left_ = tries - 1;
    send(cmd, now, false);
}

void Sequencer::setCommanded(const long pose[6], const double counts[6], double now) {
    for (int i = 0; i < 6; ++i) { cmd_pose_[i] = pose[i]; cmd_axis_counts_[i] = ((refMask() >> i) & 1) ? counts[i] : 0.0; }
    int lowest = 0;
    while (lowest < 5 && !((refMask() >> lowest) & 1)) ++lowest;
    cmd_counts_ = (refMask() & 1) ? counts[0] : counts[lowest];
    cmd_time_ = now;
    if (hist_.size() >= 64) hist_.erase(hist_.begin(), hist_.begin() + 32);
    Hist h;
    h.t = now;
    for (int i = 0; i < 6; ++i) h.c[i] = cmd_axis_counts_[i];
    hist_.push_back(h);
}
void Sequencer::clearCommanded(double now) {
    for (int i = 0; i < 6; ++i) { cmd_pose_[i] = 0; cmd_axis_counts_[i] = 0.0; }
    cmd_counts_ = 0.0; cmd_time_ = now;
}

// Starts

bool Sequencer::startPreflight(const SequenceConfig& cfg, double now, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (active()) return no("another operation is running");
    if (cfg.poll_mode && (cfg.poll_entry < 0 || cfg.poll_entry > kPollEntryMax)) return no(fmt("poll mode entry must be 0..%d", kPollEntryMax));
    cfg_ = cfg; mask_ = cfg.mask > 0 && cfg.mask <= 63 ? cfg.mask : 1;
    poll_want_ = cfg.poll_mode; poll_entry_ = cfg.poll_entry;
    op_ = Op::Preflight; step_ = -1;
    event(now, "preflight");
    beginPreflight(PfLevel::Full, now);
    return true;
}

bool Sequencer::startSequence(const SequenceConfig& cfg, double now, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (active()) return no("another operation is running");
    if (cfg.steps.empty()) return no("the sequence has no steps");
    if (cfg.first_step < 0 || cfg.first_step >= (int)cfg.steps.size()) return no("first step is outside the sequence");
    if (cfg.poll_mode && (cfg.poll_entry < 0 || cfg.poll_entry > kPollEntryMax)) return no(fmt("poll mode entry must be 0..%d", kPollEntryMax));
    const MaskCheck m = checkSequenceMask(cfg.mask, cfg.operator_present);
    if (!m.ok) return no(m.why);
    if (recover_needed_) return no("the last run stopped away from the reference: recover to home first");
    if (home_confirm_pending_) return no("confirm that every arm is at home (declare home) first");
    const int last = cfg.auto_advance ? (int)cfg.steps.size() - 1 : cfg.first_step;
    for (int i = cfg.first_step; i <= last; ++i) {
        const StepCheck c = checkStep(cfg.steps[i], cfg.tune, cfg.mask);
        if (!c.ok) return no(fmt("step %d: ", i + 1) + c.why);
    }
    cfg_ = cfg; mask_ = cfg.mask; op_ = Op::Sequence; step_ = -1;
    poll_want_ = cfg.poll_mode; poll_entry_ = cfg.poll_entry;
    samples_.clear(); ++generation_;
    seq_done_s_ = 0.0; seq_total_s_ = 0.0;
    for (int i = cfg.first_step; i <= last; ++i) seq_total_s_ += checkStep(cfg.steps[i], cfg.tune, cfg.mask).duration_s;
    event(now, fmt("sequence start: %d step(s), mask %d (%s), first step %d", last - cfg.first_step + 1, mask_,
                   maskText(mask_).c_str(), cfg.first_step + 1));
    beginPreflight(PfLevel::Full, now);
    return true;
}

bool Sequencer::startDirectionCheck(const DirConfig& cfg, double now, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (active()) return no("another operation is running");
    const MaskCheck m = checkDirectionMotor(cfg.motor, cfg.operator_present);
    if (!m.ok) return no(m.why);
    if (!(cfg.deg > 0.0) || cfg.deg > kDirCheckMaxDeg + 1e-9) return no(fmt("direction check move must be above 0 and at most %.0f deg", kDirCheckMaxDeg));
    if (cfg.rise_s < 0.5 || cfg.rise_s > 10 || cfg.hold_s < 0.2 || cfg.hold_s > 20) return no("direction check: rise 0.5..10 s, hold 0.2..20 s");
    if (cfg.poll_mode && (cfg.poll_entry < 0 || cfg.poll_entry > kPollEntryMax)) return no(fmt("poll mode entry must be 0..%d", kPollEntryMax));
    if (recover_needed_) return no("the last run stopped away from the reference: recover to home first");
    if (home_confirm_pending_) return no("confirm that every arm is at home (declare home) first");
    dir_cfg_ = cfg; mask_ = 1 << cfg.motor; op_ = Op::DirectionCheck; step_ = -1;
    poll_want_ = cfg.poll_mode; poll_entry_ = cfg.poll_entry;
    dir_[cfg.motor] = DirResult{};
    dir_[cfg.motor].counts = (int)std::lround(cfg.deg * kPulsesPerDeg);
    if (dir_pending_ == cfg.motor) dir_pending_ = -1;
    samples_.clear(); ++generation_;
    event(now, fmt("direction check motor %d: +%d counts", cfg.motor, dir_[cfg.motor].counts));
    beginPreflight(PfLevel::Light, now);
    return true;
}

bool Sequencer::startRecover(int mask, const std::vector<RecoverMove>& plan, bool operator_present, double now, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (active()) return no("another operation is running");
    const bool recorded = plan.empty();
    std::vector<RecoverMove> p = recorded ? recover_plan_ : plan;
    if (recorded) mask = recover_mask_;
    if (p.empty()) return no("there is no recovery move: nothing was recorded and none was given");
    if (mask < 1 || mask > 63) return no("recovery mask must be 1..63");
    for (const RecoverMove& m : p) {
        if (m.mask < 1 || m.mask > 63 || (m.mask & ~mask)) return no("a recovery move names a motor outside the mask");
        if (labs_(m.counts) > kTrackWindow) return no(fmt("recovery of %ld counts is beyond the %d count track window", m.counts, kTrackWindow));
        if (m.counts == 0) return no("a recovery move of 0 counts");
    }
    if (mask != 1 && !operator_present) return no("recovering motors beyond motor 0 needs the operator at the machine");
    rec_plan_ = p; rec_i_ = 0; rec_stage_ = 0; rec_check_pos_ = recorded;
    mask_ = mask; op_ = Op::Recover; step_ = -1;
    samples_.clear(); ++generation_;
    std::string text;
    for (const RecoverMove& m : p) text += fmt(" [%s: %+ld]", maskText(m.mask).c_str(), -m.counts);
    event(now, "recover:" + text);
    beginPreflight(PfLevel::Light, now);
    return true;
}

bool Sequencer::startDeclareHome(int mask, bool operator_confirms_home, double now, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (active()) return no("another operation is running");
    if (mask < 1 || mask > 63) return no("mask must be 1..63");
    if (!operator_confirms_home) return no("declaring home needs the operator's confirmation that every selected arm is at home");
    mask_ = mask; op_ = Op::DeclareHome; step_ = -1; rec_stage_ = 0;
    event(now, fmt("declare home, mask %d", mask));
    beginPreflight(PfLevel::Light, now);
    return true;
}

void Sequencer::answerDirection(int motor, DirAnswer a) {
    if (motor < 0 || motor > 5) return;
    dir_[motor].answer = a;
    if (dir_pending_ == motor) dir_pending_ = -1;
}

void Sequencer::clearResults() {
    results_.clear();
    if (!active()) { samples_.clear(); ++generation_; }
}

// Stop paths

void Sequencer::stop(double now, const char* why) {
    send("COM:STOP", now);
    last_stop_ = now;
    if (op_ == Op::None) {
        message_ = fmt("Stop sent (%s)", why);
        clearCommanded(now);
        return;
    }
    if (phase_ == Phase::AbortStop) return;
    abortNoSend(now, Verdict::Stopped, why);
}

void Sequencer::abort(double now, Verdict v, const std::string& reason) {
    if (phase_ == Phase::AbortStop || op_ == Op::None) return;
    send("COM:STOP", now);
    last_stop_ = now;
    abortNoSend(now, v, reason);
}

void Sequencer::abortNoSend(double now, Verdict v, const std::string& reason) {
    std::string r = reason;
    if (v != Verdict::Stopped && status_.valid && status_.state == 6 && r.find(status_.reason) == std::string::npos)
        r += " (firmware: " + status_.reason + ")";
    abort_verdict_ = v; abort_reason_ = r; last_stop_reason_ = r;
    abort_stops_ = 1; abort_want_valid_ = false; abort_axes_valid_ = false;
    keep_ = false; ask_pending_ = false;
    event(now, "ABORT " + r);
    abort_from_ = phase_;
    enter(Phase::AbortStop, now);
    next_status_ = now;
}

void Sequencer::linkLost(double now) {
    if (op_ == Op::None) return;
    const bool moving = armed_;
    abort_verdict_ = Verdict::Aborted; abort_reason_ = "LINK_LOST"; last_stop_reason_ = "LINK_LOST";
    event(now, "ABORT LINK_LOST");
    keep_ = false; ask_pending_ = false; field_on_ = false;
    abort_from_ = phase_; abort_want_valid_ = false; abort_axes_valid_ = false;
    if (cur_open_) { cur_.final_pos = status_.pos; closeStepResult(abort_verdict_, abort_reason_); }
    if (op_ == Op::DirectionCheck) dir_[dir_cfg_.motor].note = "LINK_LOST";
    if (moving) {
        // The drives were armed: whatever was recorded before no longer describes the arms.
        const std::vector<RecoverMove> old = rec_plan_;
        recover_plan_.clear();
        recover_needed_ = true; recover_mask_ = mask_; recover_counts_ = status_.pos;
        recover_note_ = "The link was lost while the drives were armed. The firmware stops by itself when the heartbeat "
                        "ends, but the position is not known here. Reconnect, read the live status and recover with explicit counts.";
        if (op_ == Op::Recover) {
            // The moves of the interrupted recovery, the current one included, as estimates.
            for (size_t i = rec_i_; i < old.size(); ++i) { RecoverMove m = old[i]; m.estimated = true; recover_plan_.push_back(m); }
            recover_note_ += " The moves listed are those of the interrupted recovery; the one in progress was partly done.";
        }
    } else {
        // Nothing was armed, so nothing moved: what an earlier stop recorded still stands.
        planRecovery(now);
    }
    armed_ = false;
    finishOp(now, moving ? "Link lost during motion: reconnect and check the position" : "Link lost");
}

void Sequencer::finalizeAbort(double now) {
    if (field_on_) { send("R14:FIELD=0", now); field_on_ = false; }
    const bool had_motion = armed_;
    planRecovery(now);
    armed_ = false;
    std::string msg;
    if (cur_open_) {
        cur_.final_pos = status_.pos;
        closeStepResult(abort_verdict_, abort_reason_);
        msg = fmt("Step %d %s: %s", step_ + 1, verdictName(abort_verdict_), abort_reason_.c_str());
    } else {
        msg = fmt("%s %s: %s", opName(op_), verdictName(abort_verdict_), abort_reason_.c_str());
    }
    if (op_ == Op::DirectionCheck) dir_[dir_cfg_.motor].note = abort_reason_;
    if (recover_needed_) msg += fmt(" - axis 0 at %+ld counts, recover to home", recover_counts_);
    else if (had_motion) msg += " - axis 0 at the reference count";
    finishOp(now, msg);
}

// A recovery interrupted while nothing was armed: the moves not yet made still stand.
void Sequencer::keepRecoveryRemainder(bool have_status) {
    const size_t next = std::min(rec_plan_.size(), rec_stage_ == 2 ? rec_i_ + 1 : rec_i_);
    recover_plan_.assign(rec_plan_.begin() + (std::ptrdiff_t)next, rec_plan_.end());
    recover_mask_ = mask_;
    recover_needed_ = !recover_plan_.empty();
    recover_counts_ = 0;
    for (const RecoverMove& m : recover_plan_) if (m.mask & 1) { recover_counts_ = m.counts; break; }
    // The counters were zeroed by the recovery; axis 0 reads what the board says now.
    if (have_status) recover_expect_pos_ = status_.pos;
    else if (rec_stage_ != 0) recover_expect_pos_ = 0;
    if (recover_needed_) {
        recover_note_ = "The recovery was interrupted; this is what is left of it. The counters were zeroed away from home "
                        "when it started, so the counts shown are not what the board reads.";
    } else {
        recover_note_.clear();
        home_confirm_pending_ = true; home_confirm_mask_ = mask_;
    }
}

void Sequencer::planRecovery(double now) {
    const std::vector<RecoverMove> old = rec_plan_;
    if (!armed_) {
        // Nothing was armed, so nothing moved in this operation: the plan and the home
        // confirmation an earlier stop left behind still stand. Only a recovery that had
        // begun (its first reference zeroes every counter) changes what is left to do.
        const bool began = op_ == Op::Recover && !isPf(abort_from_) && abort_from_ != Phase::Idle &&
                           !(abort_from_ == Phase::FieldOn && rec_stage_ == 0);
        if (began) keepRecoveryRemainder(status_.valid && now - last_status_rx_ < 1.0);
        return;
    }
    recover_plan_.clear(); recover_note_.clear(); recover_needed_ = false; recover_counts_ = 0;
    recover_mask_ = mask_;
    const bool have = status_.valid && now - last_status_rx_ < 1.0;
    if (!have) {
        recover_needed_ = true;
        recover_note_ = "No status after the stop: the position is not known. Read the live status and recover with explicit counts.";
        if (op_ == Op::Recover) {
            for (size_t i = rec_i_; i < old.size(); ++i) { RecoverMove m = old[i]; m.estimated = true; recover_plan_.push_back(m); }
            recover_note_ += " The moves listed are those of the interrupted recovery; the one in progress was partly done.";
        }
        return;
    }
    const long pos0 = status_.pos;
    recover_expect_pos_ = pos0; recover_counts_ = pos0;
    auto add = [&](int mask, long counts, bool est) {
        if (labs_(counts) > 2) { RecoverMove m; m.mask = mask; m.counts = counts; m.estimated = est; recover_plan_.push_back(m); }
    };
    const bool baked = op_ == Op::Sequence && step_ >= 0 && step_ < (int)cfg_.steps.size() &&
                       cfg_.steps[step_].source == Source::Baked;
    if (op_ == Op::Sequence && abort_axes_valid_) {
        // Rev 10: the firmware reports the stop counts of all six axes (COM:AXES?). Axes at
        // the same count return together; a count the firmware is not sure of is an estimate.
        bool unsure = false;
        for (int i = 0; i < 6; ++i) if ((mask_ >> i) & 1) {
            const long cnt = abort_axes_[i];
            const bool est = abort_unc_[i] != 0;
            if (est) unsure = true;
            if (labs_(cnt) <= 2) continue;
            bool merged = false;
            for (RecoverMove& m : recover_plan_) if (m.counts == cnt && m.estimated == est) { m.mask |= 1 << i; merged = true; break; }
            if (!merged) add(1 << i, cnt, est);
        }
        if (!recover_plan_.empty())
            recover_note_ = unsure ? "Counts of every selected motor as the firmware latched them at the stop; it marks some as "
                                     "uncertain. Check every arm by eye after the move."
                                   : "Counts of every selected motor as the firmware latched them at the stop.";
    } else if (op_ == Op::Sequence && !baked) {
        add(mask_, pos0, false);
        if (mask_ != 1 && !recover_plan_.empty()) recover_note_ = "Heave: every selected arm is taken to be at the axis-0 count.";
    } else if (op_ == Op::Sequence) {
        // Each axis has its own count. Axis 0 is read back; the others come from the firmware
        // pose stage (want) at the stop, or from the last commanded counts when that read failed.
        const Hist* h = nullptr;
        for (size_t i = hist_.size(); i-- > 0;) if (hist_[i].t <= last_stop_ - 0.06) { h = &hist_[i]; break; }
        if (!h && !hist_.empty()) h = &hist_.front();
        add(1, pos0, false);
        for (int i = 1; i < 6; ++i) if ((mask_ >> i) & 1) {
            long c = 0;
            if (abort_want_valid_) c = abort_want_[i];
            else if (h) c = std::lround(h->c[i]);
            add(1 << i, c, true);
        }
        if (mask_ != 1)
            recover_note_ = abort_want_valid_
                ? fmt("Motors other than 0 are estimates from the firmware pose stage at the stop (axis 0: counted %+ld, pose stage %+ld). "
                      "Check every arm by eye after the move.", pos0, abort_want_[0])
                : "Motors other than 0 are estimates from the last commanded pose (the firmware did not answer COM:POSE?). "
                  "Check every arm by eye after the move.";
    } else if (op_ == Op::DirectionCheck) {
        if (dir_cfg_.motor == 0) add(1, pos0, false);
        else {
            add(mask_, track_sent_ < 0 ? -status_.span : status_.span, true);
            recover_note_ = "Only the span of this motor is reported; the sign is the commanded one.";
        }
    } else if (op_ == Op::Recover) {
        // Interrupted recovery: what is left of the current move, then the moves not yet started.
        size_t next = rec_i_;
        if (rec_stage_ == 1 && rec_i_ < old.size()) {
            const RecoverMove& m = old[rec_i_];
            const long moved = (m.mask & 1) ? pos0 : (track_final_ < 0 ? -status_.span : status_.span);
            add(m.mask, m.counts + moved, true);
            next = rec_i_ + 1;
        } else if (rec_stage_ == 2) next = rec_i_ + 1;
        for (size_t i = next; i < old.size(); ++i) add(old[i].mask, old[i].counts, old[i].estimated);
        recover_note_ = "The recovery was interrupted; this is what is left of it.";
        // Every move was made and only the last zeroing was cut short: home is to be confirmed.
        if (recover_plan_.empty()) { recover_note_.clear(); home_confirm_pending_ = true; home_confirm_mask_ = mask_; }
    }
    recover_needed_ = !recover_plan_.empty();
}

RecoveryState Sequencer::recoveryState() const {
    RecoveryState r;
    r.needed = recover_needed_; r.counts = recover_counts_; r.expect_pos = recover_expect_pos_; r.mask = recover_mask_;
    r.plan = recover_plan_; r.note = recover_note_;
    r.home_confirm_pending = home_confirm_pending_; r.home_confirm_mask = home_confirm_mask_;
    return r;
}

void Sequencer::restoreRecoveryState(const RecoveryState& r) {
    recover_needed_ = r.needed; recover_counts_ = r.counts; recover_expect_pos_ = r.expect_pos; recover_mask_ = r.mask;
    recover_plan_ = r.plan; recover_note_ = r.note;
    home_confirm_pending_ = r.home_confirm_pending; home_confirm_mask_ = r.home_confirm_mask;
}

void Sequencer::resetForNewLink(double now) {
    if (active()) linkLost(now);
    preflight_done_ = false; preflight_ok_ = false; checks_.clear();
    caps_ = FirmwareCaps{}; eng_mode_ = EngMode{}; poll_active_ = false;
    fingerprint_.clear(); version_line_.clear(); config_line_.clear(); fixture_line_.clear();
    table_.clear(); pf_probes_.clear();
    status_ = Status{}; board_ = Board{}; engine_ = Engine{}; last_status_rx_ = -1e9;
    restoreRecoveryState(RecoveryState{});
    for (int i = 0; i < 6; ++i) dir_[i] = DirResult{};
    dir_pending_ = -1;
    token_ = 0; arm_id_ = 0;
    message_.clear(); last_stop_reason_.clear();
    clearCommanded(now);
}

bool operator==(const RecoveryState& a, const RecoveryState& b) {
    if (a.needed != b.needed || a.counts != b.counts || a.expect_pos != b.expect_pos || a.mask != b.mask || a.note != b.note ||
        a.home_confirm_pending != b.home_confirm_pending || a.home_confirm_mask != b.home_confirm_mask || a.plan.size() != b.plan.size())
        return false;
    for (size_t i = 0; i < a.plan.size(); ++i)
        if (a.plan[i].mask != b.plan[i].mask || a.plan[i].counts != b.plan[i].counts || a.plan[i].estimated != b.plan[i].estimated) return false;
    return true;
}

// "needed=1 counts=5 expect=5 mask=63 home=0 home_mask=1 plan=1:500:0;32:-20:1 note=free text to the end"
std::string recoveryStateText(const RecoveryState& r) {
    std::string plan;
    for (const RecoverMove& m : r.plan) plan += fmt("%s%d:%ld:%d", plan.empty() ? "" : ";", m.mask, m.counts, m.estimated ? 1 : 0);
    std::string note = r.note;
    for (char& ch : note) if (ch == '\n' || ch == '\r') ch = ' ';
    return fmt("needed=%d counts=%ld expect=%ld mask=%d home=%d home_mask=%d plan=%s note=", r.needed ? 1 : 0, r.counts, r.expect_pos,
               r.mask, r.home_confirm_pending ? 1 : 0, r.home_confirm_mask, plan.empty() ? "-" : plan.c_str()) + note;
}

bool parseRecoveryState(const std::string& text, RecoveryState& out) {
    RecoveryState r;
    int needed = 0, home = 0, used = 0;
    char plan[1024] = {0};
    if (sscanf(text.c_str(), "needed=%d counts=%ld expect=%ld mask=%d home=%d home_mask=%d plan=%1000s note=%n", &needed, &r.counts,
               &r.expect_pos, &r.mask, &home, &r.home_confirm_mask, plan, &used) != 7 || used <= 0) return false;
    if ((needed != 0 && needed != 1) || (home != 0 && home != 1) || r.mask < 1 || r.mask > 63 || r.home_confirm_mask < 1 || r.home_confirm_mask > 63) return false;
    r.needed = needed == 1; r.home_confirm_pending = home == 1;
    r.note = text.substr((size_t)used);
    while (!r.note.empty() && (r.note.back() == '\n' || r.note.back() == '\r')) r.note.pop_back();
    if (std::strcmp(plan, "-") != 0) {
        const char* p = plan;
        while (*p) {
            RecoverMove m; int est = 0, n = 0;
            if (sscanf(p, "%d:%ld:%d%n", &m.mask, &m.counts, &est, &n) != 3 || m.mask < 1 || m.mask > 63 || (m.mask & ~r.mask) ||
                labs_(m.counts) > kTrackWindow || (est != 0 && est != 1)) return false;
            m.estimated = est == 1;
            r.plan.push_back(m);
            p += n;
            if (*p == ';') ++p; else if (*p) return false;
        }
    }
    out = r;
    return true;
}

void Sequencer::finishOp(double now, const std::string& message) {
    op_ = Op::None; phase_ = Phase::Idle; phase_t0_ = now;
    keep_ = false; ask_pending_ = false; armed_ = false;
    message_ = message;
    clearCommanded(now);
    event(now, message);
}

void Sequencer::closeStepResult(Verdict v, const std::string& reason) {
    cur_.verdict = v;
    if (!reason.empty()) cur_.reason = cur_.reason.empty() ? reason : reason + "; " + cur_.reason;
    if (cur_.trk_n > 0) {
        cur_.trk_mean = trk_sum_ / cur_.trk_n;
        cur_.trk_rms = std::sqrt(trk_sumsq_ / cur_.trk_n);
        cur_.cmd_rms = std::sqrt(cmd_sumsq_ / cur_.trk_n);
    }
    if (board_.valid) { cur_.alarms = board_.alarms; cur_.torque = board_.torque_q_all; cur_.pulse_enable = board_.pulse_enable; }
    results_.push_back(cur_);
    cur_open_ = false;
}

// Preflight

void Sequencer::beginPreflight(PfLevel level, double now) {
    pf_level_ = level; checks_.clear(); preflight_done_ = false; preflight_ok_ = false;
    // Nothing of an earlier preflight counts: the board may have been reset or swapped.
    caps_ = FirmwareCaps{}; eng_mode_ = EngMode{}; poll_active_ = false;
    phase_ = Phase::Idle;
    preflightNext(now);
}

void Sequencer::passCheck(const std::string& name, const std::string& detail) {
    Check c; c.name = name; c.ok = true; c.detail = detail;
    checks_.push_back(c);
}

void Sequencer::failCheck(const std::string& name, const std::string& detail, double now) {
    Check c; c.name = name; c.ok = false; c.detail = detail;
    checks_.push_back(c);
    preflight_done_ = true; preflight_ok_ = false;
    last_stop_reason_ = "PREFLIGHT " + name;
    // Nothing is armed during the preflight, so there is nothing to stop.
    finishOp(now, "Preflight failed: " + name + ": " + detail);
}

void Sequencer::preflightNext(double now) {
    Phase next = Phase::Idle;
    switch (phase_) {
    case Phase::Idle: next = Phase::PfIdentity; break;
    case Phase::PfIdentity: next = Phase::PfFixture; break;
    case Phase::PfFixture: next = Phase::PfStatus; break;
    case Phase::PfStatus: next = Phase::PfBoard; break;
    case Phase::PfBoard: next = pf_level_ == PfLevel::Full ? Phase::PfIkTable : Phase::PfEngine; break;
    case Phase::PfIkTable: next = Phase::PfIkHeave; break;
    case Phase::PfIkHeave: next = Phase::PfIkPose; break;
    case Phase::PfIkPose: next = Phase::PfEngine; break;
    case Phase::PfEngine: next = Phase::PfEngMode; break;
    default: preflightDone(now); return;
    }
    enter(next, now);
    switch (next) {
    case Phase::PfIdentity: ask("FINGERPRINT?", "FINGERPRINT:", now); break;
    case Phase::PfFixture: pf_got_config_ = false; config_line_.clear(); ask("FIXTURE?", "FIXTURE:", now); break;
    case Phase::PfStatus: next_status_ = now; break;
    case Phase::PfBoard: next_board_ = now; break;
    case Phase::PfIkTable: table_.clear(); pf_ik_index_ = 0; ask("COM:IK? 0 0 -50000 0 0 0", "IK:", now, 1.0, 1); break;
    case Phase::PfIkHeave: ask("COM:IK? 0 0 10000 0 0 0", "IK:", now, 1.0, 1); break;
    case Phase::PfIkPose: {
        const int last = op_ == Op::Sequence && !cfg_.auto_advance ? cfg_.first_step : (int)cfg_.steps.size() - 1;
        pf_probes_.clear();
        for (int i = std::max(0, cfg_.first_step); i <= last && i < (int)cfg_.steps.size(); ++i) {
            const Step& s = cfg_.steps[i];
            if (s.source == Source::Baked && s.track) {
                for (const PoseTrack::Probe& p : s.track->probes) if (pf_probes_.size() < 48) pf_probes_.push_back(p);
            } else if (s.source == Source::Sine) {
                const double amp = std::lround(s.amp_deg * kPulsesPerDeg);
                double zp = 0, zn = 0;
                if (!table_.heaveForCount(amp, zp) || !table_.heaveForCount(-amp, zn) ||
                    std::fabs(zp) > kIkTableReachUm || std::fabs(zn) > kIkTableReachUm) {
                    failCheck("ik_reach", fmt("step %d: %.1f deg does not map to a heave inside +/-%.0f mm", i + 1, s.amp_deg, kIkTableReachUm / 1000.0), now);
                    return;
                }
            }
        }
        pf_ik_index_ = 0;
        if (pf_probes_.empty()) { passCheck("ik_pose", "no baked run in the sequence"); preflightNext(now); return; }
        const int32_t* p = pf_probes_[0].pose;
        ask(fmt("COM:IK? %d %d %d %d %d %d", p[0], p[1], p[2], p[3], p[4], p[5]), "IK:", now, 1.0, 1);
        break;
    }
    case Phase::PfEngine: ask("COM:ENG?", "ENG:", now); break;
    case Phase::PfEngMode:
        // Only this one command, as on the bench: the frame source is 1 by firmware default.
        // The firmware refuses it unless the engine is stopped, which it is in a preflight.
        if (!poll_want_) {
            poll_active_ = false;
            passCheck("eng_mode", "poll mode not requested: the engine mode is left as it is");
            preflightNext(now);
        } else if (poll_entry_ < 0 || poll_entry_ > kPollEntryMax) {
            failCheck("eng_mode", fmt("poll mode entry %d is outside 0..%d", poll_entry_, kPollEntryMax), now);
        } else {
            ask(fmt("COM:ENGMODE 1 %d", poll_entry_), "ENGMODE:", now, 1.0, 2);
        }
        break;
    default: break;
    }
}

void Sequencer::preflightDone(double now) {
    preflight_done_ = true; preflight_ok_ = true;
    switch (op_) {
    case Op::Preflight: finishOp(now, "Preflight passed"); break;
    case Op::Sequence: beginStep(cfg_.first_step, now); break;
    default: beginArmCycle(now); break;
    }
}

void Sequencer::onAskReply(const std::string& line, double now) {
    const Fields f = parseFields(line);
    switch (phase_) {
    case Phase::PfIdentity:
        if (sub_ == 0) {
            std::string id = trim(line.substr(strlen("FINGERPRINT:")));
            const size_t comma = id.find(',');
            fingerprint_ = comma == std::string::npos ? id : id.substr(0, comma);
            if (fingerprint_.empty()) { failCheck("identity", "empty fingerprint", now); return; }
            if (!cfg_.expected_fingerprint.empty() && op_ != Op::None && cfg_.expected_fingerprint != fingerprint_) {
                failCheck("identity", "board " + fingerprint_ + " is not the board this entity is paired with (" + cfg_.expected_fingerprint + ")", now);
                return;
            }
            sub_ = 1;
            ask("VERSION?", "VERSION:", now);
        } else {
            version_line_ = line;
            passCheck("identity", fingerprint_ + "  " + line);
            preflightNext(now);
        }
        break;
    case Phase::PfFixture: {
        fixture_line_ = line;
        if (!pf_got_config_) { failCheck("fixture", "no COM_CONFIG line: this is not the R14 commissioning firmware", now); return; }
        const Fields c = parseFields(config_line_);
        if (!parseFirmwareCaps(config_line_, caps_)) { failCheck("fixture", "COM_CONFIG line has no rev: " + config_line_, now); return; }
        if (fieldLong(c, "rev") < kConfigRevRequired) { failCheck("fixture", fmt("COM_CONFIG rev %ld, need %d or newer", fieldLong(c, "rev"), kConfigRevRequired), now); return; }
        if (fieldLong(c, "track_window") != kTrackWindow || fieldLong(c, "pose_rate_max") != kRateMaxPps || fieldLong(c, "track_mask_max") != 63) {
            failCheck("fixture", "COM_CONFIG limits differ from the ones this app was written for: " + config_line_, now);
            return;
        }
        if (fieldLong(f, "hall_mask", -1) != 0 || fieldLong(f, "motion_locked", -1) != 1 || fieldLong(f, "estop_present", -1) != 1) {
            failCheck("fixture", "expected hall_mask=0 motion_locked=1 estop_present=1, got " + line, now);
            return;
        }
        if (caps_.ramp && (caps_.ramp_in_ms < 500 || caps_.ramp_in_ms > 20000 || caps_.ramp_out_ms < 500 || caps_.ramp_out_ms > 20000 ||
                           caps_.gap_ms < 30 || caps_.gap_ms > 200)) {
            failCheck("fixture", "COM_CONFIG announces engage=1 without usable in_ms/out_ms/gap_ms: " + config_line_, now);
            return;
        }
        passCheck("fixture", fmt("COM_CONFIG rev %ld (%s); ", fieldLong(c, "rev"),
                                 caps_.ramp ? fmt("engagement: ease in %d ms, out %d ms, stream gap %d ms; a stop holds the counts",
                                                  caps_.ramp_in_ms, caps_.ramp_out_ms, caps_.gap_ms).c_str()
                                            : "legacy stop: every stop drops the reference") + line);
        preflightNext(now);
        break;
    }
    case Phase::PfIkTable: {
        long long c0 = 0;
        if (!fieldInt(f, "c0", c0) || fieldLong(f, "lim", -1) != 0) { failCheck("ik_table", "COM:IK? gave " + line, now); return; }
        const int z = -50000 + 2500 * pf_ik_index_;
        table_.add(z, (double)c0);
        if (++pf_ik_index_ <= 40) { ask(fmt("COM:IK? 0 0 %d 0 0 0", -50000 + 2500 * pf_ik_index_), "IK:", now, 1.0, 1); return; }
        std::string w;
        if (!table_.valid(&w)) { failCheck("ik_table", w, now); return; }
        double z10 = 0;
        table_.heaveForCount(kAmpMaxDeg * kPulsesPerDeg, z10);
        passCheck("ik_table", fmt("41 heave points from the firmware IK; 10 deg = %.2f mm heave", z10 / 1000.0));
        preflightNext(now);
        break;
    }
    case Phase::PfIkHeave: {
        long c[6];
        for (int i = 0; i < 6; ++i) c[i] = fieldLong(f, fmt("c%d", i).c_str(), -999999);
        for (int i = 1; i < 6; ++i) if (labs_(c[i] - c[0]) > 1) { failCheck("ik_heave", "a heave does not give the same count on all six axes: " + line, now); return; }
        if (c[0] <= 0) { failCheck("ik_heave", "a positive heave does not give a positive count: " + line, now); return; }
        passCheck("ik_heave", fmt("10 mm heave = %ld counts on all six axes", c[0]));
        preflightNext(now);
        break;
    }
    case Phase::PfIkPose: {
        const PoseTrack::Probe& p = pf_probes_[pf_ik_index_];
        if (fieldLong(f, "lim", -1) != 0) { failCheck("ik_pose", "firmware IK reports a servo limit for a pose of the baked run: " + line, now); return; }
        for (int i = 0; i < 6; ++i) {
            const long c = fieldLong(f, fmt("c%d", i).c_str(), -999999);
            if (labs_(c - p.counts[i]) > kIkCheckTolerance) {
                failCheck("ik_pose", fmt("app IK and firmware IK disagree on axis %d: app %d, firmware %ld counts (probe %d). "
                                         "The geometry in the app is not the one in the firmware.", i, p.counts[i], c, pf_ik_index_ + 1), now);
                return;
            }
        }
        if (++pf_ik_index_ < (int)pf_probes_.size()) {
            const int32_t* q = pf_probes_[pf_ik_index_].pose;
            ask(fmt("COM:IK? %d %d %d %d %d %d", q[0], q[1], q[2], q[3], q[4], q[5]), "IK:", now, 1.0, 1);
            return;
        }
        passCheck("ik_pose", fmt("%d poses of the baked run: app IK matches the firmware IK within %d counts", (int)pf_probes_.size(), kIkCheckTolerance));
        preflightNext(now);
        break;
    }
    case Phase::PfEngine:
        if ((int)engine_.dir_invert != kDirInvertExpected) {
            failCheck("engine", fmt("dir_invert=%u, expected %d (motors 1, 3 and 5 inverted)", engine_.dir_invert, kDirInvertExpected), now);
            return;
        }
        passCheck("engine", fmt("dir_invert=%u period=%u", engine_.dir_invert, engine_.period));
        preflightNext(now);
        break;
    case Phase::PfEngMode: {
        EngMode m;
        parseEngMode(line, m);
        eng_mode_ = m;
        if (m.ok != 1 || m.mode != 1 || m.entry != poll_entry_) {
            failCheck("eng_mode", fmt("poll mode refused (need ok=1 mode=1 entry=%d): ", poll_entry_) + line, now);
            return;
        }
        // Either of these latches an engine timing fault in the firmware until a reboot.
        if (m.deadman != 0 || m.ipc != 0) { failCheck("eng_mode", "poll task tripped (deadman or ipc not 0), reboot the board: " + line, now); return; }
        poll_active_ = true;
        passCheck("eng_mode", line);
        preflightNext(now);
        break;
    }
    case Phase::Settling: {
        EngFrame e;
        parseEngFrame(line, e);
        if (cur_open_) {
            cur_.frame_start_valid = true; cur_.frame_locked_start = e.locked;
            frame_unsure_start_ = e.write_unsure;
        }
        // Without a locked phase frame the count is not trustworthy: no motion.
        if (e.locked != 1) { abort(now, Verdict::Aborted, "FRAME_NOT_LOCKED " + line); return; }
        leaveSettling(now);
        break;
    }
    case Phase::TuneVerify: {
        const Step& s = cfg_.steps[step_];
        const Tune& t = cfg_.tune;
        const bool same = fieldLong(f, "rate", -1) == t.rate && fieldLong(f, "window", -1) == step_check_.window &&
                          fieldLong(f, "lp_mhz", -1) == std::lround(t.lp_hz * 1000.0) && fieldLong(f, "interp", -1) == (t.interp ? 1 : 0) &&
                          fieldLong(f, "div", -1) == t.div &&
                          fieldLong(f, "lead_us", -1) == (s.lead ? std::lround(t.lead_ms * 1000.0) : 0) &&
                          fieldLong(f, "lead_tau_us", -1) == (s.lead ? std::lround(t.lead_tau_ms * 1000.0) : 0);
        bool tail = true;
        if (caps_.ramp) {
            static const char* keys[5] = {"in_ms", "out_ms", "gap_ms", "jump_um", "jump_urad"};
            for (int i = 0; i < 5; ++i) tail = tail && fieldLong(f, keys[i], -1) == tune_tail_[i];
        }
        if (!same || !tail) { abort(now, Verdict::Aborted, "TUNE_MISMATCH " + line); return; }
        beginArmCycle(now);
        break;
    }
    case Phase::Verifying:
        if (sub_ == 0) {
            cur_.pose_valid = true;
            cur_.pose_clamp = fieldLong(f, "clamp"); cur_.pose_sat = fieldLong(f, "sat");
            cur_.pose_lim = fieldLong(f, "lim"); cur_.ik_max_us = fieldLong(f, "ik_max");
            long long g = 0;
            if (caps_.ramp && fieldInt(f, "gaps", g)) {
                cur_.engage_valid = true;
                cur_.pose_gaps = fieldLong(f, "gaps"); cur_.pose_jumps = fieldLong(f, "jumps"); cur_.pose_rejoins = fieldLong(f, "rejoins");
            }
        } else if (sub_ == 2) {
            EngFrame e;
            parseEngFrame(line, e);
            cur_.frame_end_valid = true; cur_.frame_locked_end = e.locked;
            cur_.frame_write_unsure = e.write_unsure; cur_.frame_late_min = e.late_min; cur_.frame_late_max = e.late_max;
        }
        verifyNext(now);
        break;
    case Phase::AbortStop:
        if (startsWith(line, "AXES:")) {
            abort_axes_valid_ = parseSix(line, "pos=", abort_axes_) && parseSix(line, "unc=", abort_unc_);
            if (abort_axes_valid_) event(now, "RX " + line);
        } else {
            abort_want_valid_ = true;
            for (int i = 0; i < 6; ++i) abort_want_[i] = fieldLong(f, fmt("want%d", i).c_str(), 0);
        }
        finalizeAbort(now);
        break;
    default: break;
    }
}

// Steps

void Sequencer::beginStep(int index, double now) {
    step_ = index;
    const Step& s = cfg_.steps[index];
    step_check_ = checkStep(s, cfg_.tune, mask_);
    cur_ = StepResult{};
    cur_.index = index; cur_.step = s; cur_.mask = mask_;
    cur_.amp_pulses = step_check_.amp_pulses; cur_.window = step_check_.window;
    cur_.poll_mode = poll_active_; cur_.residual_tolerance = residualTolerance();
    frame_unsure_start_ = 0;
    cur_open_ = true;
    trk_sum_ = trk_sumsq_ = cmd_sumsq_ = 0.0; prev_motion_rx_ = -1e9;
    eng_first_valid_ = false; eng_wait_first_ = false;
    hist_.clear();
    if (!step_check_.ok) { abort(now, Verdict::Aborted, "LIMIT " + step_check_.why); return; }
    event(now, s.source == Source::Sine
                   ? fmt("step %d: sine %.2f deg %.2f Hz hold %.1f s lead %s (window %d)", index + 1, s.amp_deg, s.hz, s.hold_s, s.lead ? "on" : "off", step_check_.window)
                   : fmt("step %d: baked run %.1f s, peak %d counts, lead %s (window %d) %s", index + 1, step_check_.duration_s,
                         step_check_.amp_pulses, s.lead ? "on" : "off", step_check_.window, s.label.c_str()));
    std::string tune = tuneCommand(s, cfg_.tune, step_check_.window);
    if (caps_.ramp) {
        // Rev 10: a pose that changes by more than the jump limit between two packets eases
        // the platform home. The limit is set from this very profile, with margin for one
        // late packet; a profile that needs more than the firmware allows does not start.
        long um = 0, urad = 0;
        maxPoseStep(um, urad);
        tune_tail_[0] = caps_.ramp_in_ms; tune_tail_[1] = caps_.ramp_out_ms; tune_tail_[2] = caps_.gap_ms;
        tune_tail_[3] = std::max(kJumpUmDefault, (um * 5 + 1) / 2);
        tune_tail_[4] = std::max(kJumpUradDefault, (urad * 5 + 1) / 2);
        if (tune_tail_[3] > kJumpUmMax || tune_tail_[4] > kJumpUradMax) {
            abort(now, Verdict::Aborted, fmt("LIMIT the pose changes by up to %ld um / %ld urad per %d ms packet: beyond the firmware jump limit",
                                             um, urad, cfg_.tune.stream_ms));
            return;
        }
        tune += fmt(" %ld %ld %ld %ld %ld", tune_tail_[0], tune_tail_[1], tune_tail_[2], tune_tail_[3], tune_tail_[4]);
    }
    send(tune, now);
    enter(Phase::Tuning, now);
}

void Sequencer::beginArmCycle(double now) {
    send("R14:FIELD=1", now);
    field_on_ = true;
    enter(Phase::FieldOn, now);
    next_board_ = now + 0.05;
}

void Sequencer::sendReference(double now) {
    token_ = newToken(); arm_id_ = 0;
    send(fmt("COM:REF %u %d", token_, refMask()), now);
    enter(Phase::Referencing, now);
    next_status_ = now + 0.02;
}

void Sequencer::beginMotion(double now) {
    motion_t0_ = now; next_stream_ = now; tracking_seen_ = false;
    keep_ = false;    // every accepted pose renews the lease
    next_engine_ = now + 2.0;
    if (caps_.ramp) {
        // Rev 10: the pose stage eases in over in_ms. Zero poses until it reports RUN, so
        // the profile itself is not attenuated.
        enter(Phase::Engaging, now);
        engageTick(now);
        return;
    }
    enter(Phase::RampIn, now);
    streamTick(now);
}

void Sequencer::engageTick(double now) {
    if (now < next_stream_) return;
    const double period = cfg_.tune.stream_ms / 1000.0;
    next_stream_ += period;
    if (next_stream_ < now - period) next_stream_ = now;
    const long pose[6] = {0, 0, 0, 0, 0, 0};
    sendPose(pose, now);
}

void Sequencer::startProfile(double now) {
    motion_t0_ = now; next_stream_ = now; next_engine_ = now + 2.0;
    enter(Phase::RampIn, now);
    streamTick(now);
}

// Largest change of the pose from one stream packet to the next over the whole step.
void Sequencer::maxPoseStep(long& um, long& urad) {
    um = 0; urad = 0;
    const double period = cfg_.tune.stream_ms / 1000.0;
    long prev[6] = {0, 0, 0, 0, 0, 0}, pose[6];
    double counts[6];
    for (double t = 0.0; t <= step_check_.duration_s + period; t += period) {
        bool ok = true;
        poseAt(t, pose, counts, ok);
        if (!ok) continue;   // outside the heave table: the stream itself refuses that
        for (int i = 0; i < 6; ++i) {
            const long d = labs_(pose[i] - prev[i]);
            if (i < 3) um = std::max(um, d); else urad = std::max(urad, d);
            prev[i] = pose[i];
        }
    }
}

// Rev 10 clean stop of a pose run: the firmware eases every arm home and ends OFF with
// the reference kept. No COM:STOP, so no hold away from home and nothing to recover.
void Sequencer::beginPark(double now, const std::string& reason) {
    park_reason_ = reason; last_stop_reason_ = reason;
    event(now, "PARK " + reason);
    clearCommanded(now);
    send(fmt("COM:PARK %u %u", token_, arm_id_), now);
    keep_ = true; last_keep_ = now;
    enter(Phase::Parking, now);
}

void Sequencer::finishPark(double now) {
    keep_ = false; armed_ = false;
    send("R14:FIELD=0", now);
    field_on_ = false;
    std::string why = park_reason_ + "; the firmware parked every arm at the reference (" + status_.reason + ")";
    if (cur_open_) {
        cur_.final_pos = status_.pos; cur_.residual_valid = true; cur_.pad_residual = status_.pad - status_.pos;
        if (cur_.pad_residual != 0) why += fmt("; pad residual %+ld", cur_.pad_residual);
        closeStepResult(Verdict::Aborted, why);
    }
    finishOp(now, fmt("Sequence stopped. Step %d Aborted: ", step_ + 1) + why);
}

void Sequencer::leaveSettling(double now) {
    if (op_ == Op::Sequence) {
        eng_wait_first_ = true;
        send("COM:ENG? RESET", now, false);
        beginMotion(now);
    } else beginTrackMove(now);
}

void Sequencer::beginTrackMove(double now) {
    if (op_ == Op::DirectionCheck) {
        track_final_ = 0;
        track_duration_ = 2.0 * dir_cfg_.rise_s + dir_cfg_.hold_s;
    } else {
        track_final_ = -rec_plan_[rec_i_].counts;
        track_duration_ = std::max(4.0, labs_(track_final_) / 2500.0);
    }
    track_sent_ = 0; track_peak_ = 0;
    motion_t0_ = now; next_stream_ = now; tracking_seen_ = false; keep_ = false;
    enter(Phase::TrackMove, now);
    trackTick(now);
}

void Sequencer::poseAt(double t, long pose[6], double counts[6], bool& ok) {
    ok = true;
    for (int i = 0; i < 6; ++i) { pose[i] = 0; counts[i] = 0.0; }
    const Step& s = cfg_.steps[step_];
    if (t >= step_check_.duration_s) return;
    if (s.source == Source::Sine) {
        const double c = sineProfile(t, step_check_.amp_pulses, s.hz, step_check_.ramp_s, s.hold_s);
        double z = 0.0;
        ok = table_.heaveForCount(c, z);
        pose[2] = std::lround(z);
        for (int i = 0; i < 6; ++i) counts[i] = c;
        return;
    }
    const PoseTrack& k = *s.track;
    const double x = std::max(0.0, t * k.rate_hz);
    size_t i0 = (size_t)x;
    const size_t n = k.frames();
    if (i0 + 1 >= n) { i0 = n - 1; }
    const size_t i1 = std::min(i0 + 1, n - 1);
    const double f = i0 + 1 >= n ? 0.0 : x - (double)i0;
    for (int a = 0; a < 6; ++a) {
        pose[a] = std::lround(k.pose[i0 * 6 + a] + f * (k.pose[i1 * 6 + a] - k.pose[i0 * 6 + a]));
        counts[a] = k.counts[i0 * 6 + a] + f * (k.counts[i1 * 6 + a] - k.counts[i0 * 6 + a]);
    }
}

void Sequencer::sendPose(const long pose[6], double now) {
    send(fmt("COM:POSE %u %u %d %ld %ld %ld %ld %ld %ld", token_, arm_id_, cfg_.tune.interval_ms,
             pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]), now, false);
    if (cur_open_) ++cur_.poses_sent;
}

void Sequencer::streamTick(double now) {
    if (now < next_stream_) return;
    const double period = cfg_.tune.stream_ms / 1000.0;
    next_stream_ += period;
    if (next_stream_ < now - period) next_stream_ = now;
    const double t = now - motion_t0_;
    const double total = step_check_.duration_s;
    long pose[6]; double counts[6]; bool ok = true;
    poseAt(t, pose, counts, ok);
    if (!ok) { abort(now, Verdict::Aborted, "HEAVE_TABLE_RANGE"); return; }
    sendPose(pose, now);
    setCommanded(pose, counts, now);
    if (phase_ == Phase::Returning || phase_ == Phase::Verifying) return;
    const Phase want = t < step_check_.ramp_s ? Phase::RampIn : t < total - step_check_.ramp_s ? Phase::Hold : Phase::RampOut;
    if (want != phase_ && t <= total) { phase_ = want; phase_t0_ = now; }
    if (t > total + 0.3) enter(Phase::Returning, now);
    if (now >= next_engine_) { next_engine_ = now + 2.0; send("COM:ENG? RESET", now, false); }
}

void Sequencer::trackTick(double now) {
    if (now < next_stream_) return;
    next_stream_ += kTrackStreamS;
    if (next_stream_ < now - kTrackStreamS) next_stream_ = now;
    const double t = now - motion_t0_;
    const double want = op_ == Op::DirectionCheck
        ? bumpProfile(t, dir_[dir_cfg_.motor].counts, dir_cfg_.rise_s, dir_cfg_.hold_s)
        : shiftProfile(t, (double)track_final_, track_duration_);
    long tgt = std::lround(want);
    if (tgt > track_sent_ + kTrackStepMax) tgt = track_sent_ + kTrackStepMax;
    if (tgt < track_sent_ - kTrackStepMax) tgt = track_sent_ - kTrackStepMax;
    send(fmt("COM:TRACK %u %u %d %ld", token_, arm_id_, kTrackIntervalMs, tgt), now, false);
    track_sent_ = tgt;
    const long pose[6] = {0, 0, 0, 0, 0, 0};
    double counts[6];
    for (int i = 0; i < 6; ++i) counts[i] = (double)tgt;
    setCommanded(pose, counts, now);
    if (t >= track_duration_ && track_sent_ == track_final_) {
        keep_ = true; last_keep_ = now;
        enter(Phase::TrackSettle, now);
    }
}

void Sequencer::verifyNext(double now) {
    ++sub_;
    if (sub_ == 2 && !caps_.frame) ++sub_;     // no COM:ENGF? before rev 7
    if (sub_ == 1) ask("COM:ENG?", "ENG:", now, 0.6, 2);
    else if (sub_ == 2) ask("COM:ENGF?", "ENGF:", now, 0.6, 2);
    else if (sub_ == 3) { next_board_ = now; cond_t0_ = now; }
    else {
        // DISARM needs pos, target and pad all at zero; with a pad residual it would be refused.
        if (cur_.pad_residual != 0) {
            event(now, fmt("DISARM skipped: pad residual %+ld", cur_.pad_residual));
            send("COM:STOP", now); keep_ = false;
            enter(Phase::Stopping, now);
        } else {
            send(fmt("COM:DISARM %u %u", token_, arm_id_), now);
            enter(Phase::Disarming, now);
        }
    }
}

void Sequencer::afterStopped(double now) {
    armed_ = false;
    if (op_ == Op::Recover) {
        if (rec_stage_ == 0) { rec_stage_ = 1; rec_i_ = 0; sendReference(now); return; }
        if (rec_stage_ == 1) { rec_stage_ = 2; sendReference(now); return; }
        ++rec_i_;
        if (rec_i_ < rec_plan_.size()) { rec_stage_ = 1; sendReference(now); return; }
    }
    send("R14:FIELD=0", now);
    field_on_ = false;
    enter(Phase::FieldOff, now);
}

void Sequencer::finishStep(double now) {
    const long res = cur_.pad_residual;
    const int tol = residualTolerance();
    Verdict v = Verdict::Pass;
    std::string why;
    if (cur_.final_pos != 0) { v = Verdict::Aborted; why = fmt("ended at %+ld counts", cur_.final_pos); }
    else if (labs_(res) > tol) { v = Verdict::PadResidual; why = fmt("pad residual %+ld counts (accepted: %d)", res, tol); }
    else if (res != 0) { v = Verdict::PassWarn; why = fmt("pad residual %+ld counts (known six-axis pulse drift, accepted up to %d)", res, tol); }
    // The firmware reshaped the motion: window clamp or servo limit on any step, and the
    // rate cap on a baked run (which was scaled to fit, so a hit there is not expected).
    const bool baked = cur_.step.source == Source::Baked;
    cur_.not_clean = cur_.pose_valid && (cur_.pose_clamp > 0 || cur_.pose_lim != 0 || (baked && cur_.pose_sat > 0));
    if (verdictPassed(v) && cur_.pose_valid && (cur_.pose_clamp > 0 || cur_.pose_lim != 0)) {
        v = Verdict::PassWarn;
        why += fmt("%swindow clamp hit %ld times, servo limit mask %ld", why.empty() ? "" : "; ", cur_.pose_clamp, cur_.pose_lim);
    }
    if (verdictPassed(v) && cur_.pose_valid && baked && cur_.pose_sat > 0) {
        v = Verdict::PassWarn;
        why += fmt("%snot clean: rate cap hit %ld times", why.empty() ? "" : "; ", cur_.pose_sat);
    }
    // Rev 10: the pose stage lost the stream (gap or jump) or had to rejoin it. The motion
    // was not the one asked for.
    if (cur_.engage_valid && (cur_.pose_gaps != 0 || cur_.pose_jumps != 0 || cur_.pose_rejoins != 0)) {
        cur_.not_clean = true;
        v = Verdict::Aborted;
        why += fmt("%spose stream not continuous: gaps %ld, jumps %ld, rejoins %ld", why.empty() ? "" : "; ", cur_.pose_gaps,
                   cur_.pose_jumps, cur_.pose_rejoins);
    }
    if (cur_.frame_start_valid) {
        if (!cur_.frame_end_valid) {
            cur_.count_untrusted = true;
            if (verdictPassed(v)) { v = Verdict::PassWarn; why += std::string(why.empty() ? "" : "; ") + "phase frame not read after the motion"; }
        } else if (cur_.frame_locked_end != 1 || cur_.frame_write_unsure != frame_unsure_start_) {
            cur_.count_untrusted = true;
            if (verdictPassed(v)) {
                v = Verdict::PassWarn;
                why += fmt("%scount not trustworthy: phase frame locked=%d write_unsure=%ld (was %ld)", why.empty() ? "" : "; ",
                           cur_.frame_locked_end, cur_.frame_write_unsure, frame_unsure_start_);
            }
        }
    }
    cur_.duration_s = step_check_.duration_s;
    closeStepResult(v, why);
    seq_done_s_ += step_check_.duration_s;
    // A count that cannot be trusted is no base for a further step.
    const bool untrusted = cur_.count_untrusted;
    const bool more = cfg_.auto_advance && step_ + 1 < (int)cfg_.steps.size() && !untrusted;
    const std::string head = fmt("Step %d %s", step_ + 1, verdictName(v)) + (why.empty() ? "" : ": " + why);
    event(now, head);
    if (v == Verdict::PadResidual) last_stop_reason_ = "PAD_RESIDUAL";
    if (verdictPassed(v) && more) { message_ = head; enter(Phase::Pausing, now); return; }
    if (untrusted && verdictPassed(v)) { last_stop_reason_ = "COUNT_NOT_TRUSTED"; finishOp(now, "Sequence stopped. " + head); return; }
    finishOp(now, verdictPassed(v) ? (cfg_.auto_advance ? "Sequence complete. " + head : head) : "Sequence stopped. " + head);
}

// Replies

bool Sequencer::onLine(const std::string& raw, double now) {
    const std::string line = trim(raw);
    if (line.empty()) return false;
    Status st;
    if (parseStatus(line, st)) {
        st.rx_time = now; status_ = st; last_status_rx_ = now;
        onStatus(st, now);
        return true;
    }
    Board b;
    if (parseBoard(line, b)) { b.rx_time = now; board_ = b; onBoard(now); return true; }
    Engine e;
    if (parseEngine(line, e)) {
        e.rx_time = now; engine_ = e;
        onEngine(e, now);
        if (ask_pending_ && ask_prefix_ == "ENG:") { ask_pending_ = false; onAskReply(line, now); }
        return true;
    }
    // Rev 10 prints the six stop counts at every stop.
    if (startsWith(line, "COM:HELD")) { event(now, "RX " + line); return true; }
    if (op_ == Op::None) return isPolledReply(line) || startsWith(line, "COM:STOP requested") || startsWith(line, "R14:FIELD request");
    if (startsWith(line, "COM_CONFIG:")) { config_line_ = line; pf_got_config_ = true; return true; }
    if (ask_pending_ && startsWith(line, ask_prefix_.c_str())) { ask_pending_ = false; onAskReply(line, now); return true; }
    if (startsWith(line, "COM:ACCEPT") || startsWith(line, "COM:REJECT")) {
        const Fields f = parseFields(line);
        const int kind = (int)fieldLong(f, "kind", 0);
        const bool accept = line[4] == 'A';
        if (!(accept && kind == 3)) event(now, "RX " + line);
        if (accept) onAccept(kind, f, now); else onReject(kind, line, now);
        return true;
    }
    if (startsWith(line, "COM:ERR")) {
        event(now, "RX " + line);
        if (isPf(phase_)) failCheck(phaseName(phase_), line, now);
        else abort(now, Verdict::Aborted, line);
        return true;
    }
    if (startsWith(line, "COM:STOP requested") || startsWith(line, "R14:FIELD request")) return true;
    return isPolledReply(line);
}

void Sequencer::onAccept(int kind, const Fields& f, double now) {
    if (kind == 7 && phase_ == Phase::Tuning) {
        enter(Phase::TuneVerify, now);
        ask("COM:TUNE?", "TUNE:", now);
    } else if (kind == 2 && phase_ == Phase::Arming) {
        arm_id_ = (uint32_t)fieldLong(f, "arm_id", 0);
        keep_ = arm_id_ != 0; last_keep_ = now - 1.0;
    }
}

void Sequencer::onReject(int kind, const std::string& line, double now) {
    if (phase_ == Phase::AbortStop || phase_ == Phase::Stopping || phase_ == Phase::FieldOff || phase_ == Phase::Pausing || isPf(phase_)) return;
    // A stream request refused while armed almost always means the firmware has faulted by
    // itself. Ask for its reason before COM:STOP replaces it with STOP_OR_EXTERNAL_FAULT.
    if ((kind == 3 || kind == 5 || kind == 8) && armed_ && !(status_.valid && status_.state == 6)) send("COM:STATUS", now, false);
    switch (kind) {
    case 1: abort(now, Verdict::Aborted, "REF_REJECTED (needs the field supply good, no drive alarm, no pulse permission and every other axis at zero)"); break;
    case 2: abort(now, Verdict::Aborted, "ARM_REJECTED"); break;
    case 3: if (keep_) abort(now, Verdict::Aborted, "KEEP_REJECTED"); break;
    case 5: abort(now, Verdict::Aborted, "TRACK_REJECTED"); break;
    case 6:
        // The firmware did not accept the clean end: the run is not a pass, the stop is a
        // hard one and the recovery is planned from where the board says it is.
        if (phase_ == Phase::Disarming) abort(now, Verdict::Aborted, "DISARM_REJECTED");
        break;
    case 7: abort(now, Verdict::Aborted, "TUNE_REJECTED"); break;
    case 8: abort(now, Verdict::Aborted, "POSE_REJECTED"); break;
    case 9: if (phase_ == Phase::Parking) abort(now, Verdict::Aborted, "PARK_REJECTED (" + park_reason_ + ")"); break;
    default: (void)line; break;
    }
}

void Sequencer::onBoard(double now) {
    const Board& b = board_;
    if (phase_ == Phase::PfBoard) {
        if (b.alarms != "0x00") { failCheck("board", "drive alarm " + b.alarms, now); return; }
        if (b.pulse_enable != 0) { failCheck("board", "pulse permission is already on", now); return; }
        passCheck("board", fmt("alarms %s torque_q_all %d vcc5 %d mV", b.alarms.c_str(), b.torque_q_all, b.vcc5_mv));
        preflightNext(now);
        return;
    }
    if (op_ == Op::None || phase_ == Phase::AbortStop) return;
    if (armed_ && b.alarms != "0x00") { abort(now, Verdict::Fault, "DRIVE_ALARM " + b.alarms); return; }
    if (phase_ == Phase::FieldOn && b.field_good_local == 1 && b.field_fault == 0 && b.alarms == "0x00" && now - phase_t0_ >= 0.1)
        sendReference(now);
    else if (phase_ == Phase::Verifying && sub_ == 3 && now >= cond_t0_)
        verifyNext(now);
}

void Sequencer::onEngine(const Engine& e, double now) {
    (void)now;
    if (!cur_open_) return;
    if (eng_wait_first_) { eng_wait_first_ = false; eng_first_ = e; eng_first_valid_ = true; return; }
    if (!eng_first_valid_) return;
    cur_.engine_valid = true;
    cur_.isr_max = std::max(cur_.isr_max, e.max);
    if (e.gap_min && (!cur_.gap_min || e.gap_min < cur_.gap_min)) cur_.gap_min = e.gap_min;
    cur_.period = e.period; cur_.skip_max = e.skip_max;
    cur_.guard_cap = e.guard_cap - eng_first_.guard_cap;
    cur_.resync = e.resync - eng_first_.resync;
}

void Sequencer::onStatus(const Status& s, double now) {
    const bool motion = streamPhase() || phase_ == Phase::Returning || phase_ == Phase::TrackMove || phase_ == Phase::TrackSettle;
    if (motion) {
        const double t = now - motion_t0_;
        if (cur_open_) {
            ++cur_.status_samples;
            cur_.peak_pos = std::max(cur_.peak_pos, s.pos); cur_.peak_neg = std::min(cur_.peak_neg, s.pos);
            cur_.max_perr = std::max(cur_.max_perr, labs_(s.perr));
            cur_.max_pad_dev = std::max(cur_.max_pad_dev, labs_(s.pad - s.pos));
            if (prev_motion_rx_ > -1e8) cur_.status_gap_max_s = std::max(cur_.status_gap_max_s, now - prev_motion_rx_);
            prev_motion_rx_ = now;
            const double e1 = (double)(s.pos - s.target), e2 = (double)s.pos - cmd_counts_;
            ++cur_.trk_n; trk_sum_ += e1; trk_sumsq_ += e1 * e1; cmd_sumsq_ += e2 * e2;
            cur_.trk_max = std::max(cur_.trk_max, std::fabs(e1)); cur_.cmd_max = std::max(cur_.cmd_max, std::fabs(e2));
        } else {
            track_peak_ = std::max(track_peak_, (mask_ & 1) && rec_stage_ == 0 ? labs_(s.pos) : std::max(labs_(s.pos), s.span));
        }
        if (samples_.size() < 2000000) {
            Sample m;
            m.step = step_; m.t = t; m.cmd = cmd_counts_; m.pos = s.pos; m.target = s.target; m.pad = s.pad;
            m.perr = s.perr; m.span = s.span; m.state = s.state;
            samples_.push_back(m);
        }
    }
    switch (phase_) {
    case Phase::PfStatus: {
        if (!s.ready) { failCheck("status", "commissioning engine not ready", now); return; }
        if (s.raw_estop) { failCheck("status", "E-stop input is active (raw_estop=1)", now); return; }
        // HELD (rev 10): stopped with the counts kept, away from the reference. Only a
        // recovery or declaring home may start from there.
        const bool held = s.state == 9;
        if (s.state != 0 && s.state != 6 && !held) { failCheck("status", fmt("firmware is active (state %d %s)", s.state, stateName(s.state)), now); return; }
        if (op_ == Op::Recover) {
            if (rec_check_pos_ && s.pos != recover_expect_pos_) {
                failCheck("status", fmt("axis-0 counter is %+ld but the recorded stop was at %+ld: the counters changed since "
                                        "(reboot or new reference). Recover with explicit counts instead.", s.pos, recover_expect_pos_), now);
                return;
            }
        } else if (op_ != Op::DeclareHome) {
            if (labs_(s.pos) > 2 || labs_(s.target) > 2) {
                if (!recover_needed_) {
                    recover_needed_ = true; recover_counts_ = s.pos; recover_mask_ = mask_; recover_expect_pos_ = s.pos;
                    RecoverMove m; m.mask = mask_; m.counts = s.pos; m.estimated = mask_ != 1;
                    recover_plan_.assign(1, m);
                    recover_note_ = "From the axis-0 counter; assumes every selected arm is at the same count (true after a stopped heave).";
                }
                failCheck("status", fmt("axis 0 is at %+ld counts, not at the reference: recover to home first", s.pos), now);
                return;
            }
            if (held) { failCheck("status", "the board holds away from the reference (state 9 HELD, " + s.reason + "): recover to home first", now); return; }
            if (labs_(s.pad) > kPadTolerance) { failCheck("status", fmt("pad counter is at %+ld", s.pad), now); return; }
        }
        passCheck("status", fmt("state %d %s, pos %+ld, pad %+ld, reason %s", s.state, stateName(s.state), s.pos, s.pad, s.reason.c_str()));
        preflightNext(now);
        break;
    }
    case Phase::Referencing:
        if (s.ref && s.token == token_ && s.mask == refMask() && s.pos == 0 && s.pad == 0 && s.target == 0) {
            const bool zero_only = op_ == Op::DeclareHome || (op_ == Op::Recover && rec_stage_ != 1);
            if (zero_only) {
                send("COM:STOP", now);
                enter(Phase::Stopping, now);
            } else {
                send(fmt("COM:ARM %u", token_), now);
                armed_ = true; armed_t0_ = now;
                enter(Phase::Arming, now);
            }
        }
        break;
    case Phase::Arming:
        if (s.state == 6) { abort(now, Verdict::Fault, "ARM_FAULT " + s.reason); return; }
        if (s.state == 4 && s.token == token_) {
            if (!arm_id_) { arm_id_ = s.arm_id; keep_ = true; last_keep_ = now - 1.0; }
            enter(Phase::Settling, now);
        }
        break;
    case Phase::Settling:
        if (s.state != 4) abort(now, s.state == 6 ? Verdict::Fault : Verdict::Aborted, fmt("LEFT_ARMED state=%d reason=%s", s.state, s.reason.c_str()));
        break;
    case Phase::Engaging:
        if (s.state == 6) { abort(now, Verdict::Fault, "FIRMWARE_FAULT " + s.reason); return; }
        if (s.state == 8) { beginPark(now, "FIRMWARE_PARKING " + s.reason); return; }
        if (s.state == 7) tracking_seen_ = true;
        else if (tracking_seen_) { abort(now, Verdict::Aborted, fmt("LEFT_TRACKING state=%d reason=%s", s.state, s.reason.c_str())); return; }
        else if (now - phase_t0_ > 0.4) { abort(now, Verdict::Aborted, fmt("TRACKING_NOT_ENTERED state=%d reason=%s", s.state, s.reason.c_str())); return; }
        if (s.state == 7 && (s.gaps > 0 || s.jumps > 0)) {
            // On record in the result row even though the end of step read-out is not reached.
            cur_.engage_valid = true; cur_.pose_gaps = s.gaps; cur_.pose_jumps = s.jumps; cur_.pose_rejoins = s.rejoins;
            beginPark(now, fmt("POSE_STREAM_LOST gaps=%ld jumps=%ld", s.gaps, s.jumps));
            return;
        }
        if (s.state == 7 && s.eng == 2) startProfile(now);
        break;
    case Phase::Parking:
        if (s.state == 6) { abort(now, Verdict::Fault, "FIRMWARE_FAULT " + s.reason + " (" + park_reason_ + ")"); return; }
        if (s.state == 7 || s.state == 8) break;
        if (s.state == 0 && s.pos == 0 && s.target == 0) { finishPark(now); return; }
        abort(now, Verdict::Aborted, fmt("PARK_ENDED state=%d reason=%s pos=%ld (", s.state, s.reason.c_str(), s.pos) + park_reason_ + ")");
        break;
    case Phase::RampIn: case Phase::Hold: case Phase::RampOut: case Phase::Returning:
    case Phase::TrackMove: case Phase::TrackSettle: {
        if (s.state == 6) { abort(now, Verdict::Fault, "FIRMWARE_FAULT " + s.reason); return; }
        if (caps_.ramp && op_ == Op::Sequence && phase_ != Phase::TrackMove && phase_ != Phase::TrackSettle) {
            // Rev 10: the firmware is easing home (host lost) or its pose stage dropped the
            // stream. Stop streaming and let it park; the step is not a pass.
            if (s.state == 8) { beginPark(now, "FIRMWARE_PARKING " + s.reason); return; }
            if (s.state == 7 && (s.gaps > 0 || s.jumps > 0)) {
            // On record in the result row even though the end of step read-out is not reached.
            cur_.engage_valid = true; cur_.pose_gaps = s.gaps; cur_.pose_jumps = s.jumps; cur_.pose_rejoins = s.rejoins;
            beginPark(now, fmt("POSE_STREAM_LOST gaps=%ld jumps=%ld", s.gaps, s.jumps));
            return;
        }
        }
        if (s.state == 7) tracking_seen_ = true;
        else if (tracking_seen_) { abort(now, Verdict::Aborted, fmt("LEFT_TRACKING state=%d reason=%s", s.state, s.reason.c_str())); return; }
        else if (now - motion_t0_ > 0.4) { abort(now, Verdict::Aborted, fmt("TRACKING_NOT_ENTERED state=%d reason=%s", s.state, s.reason.c_str())); return; }
        if (phase_ == Phase::Returning) {
            const bool home = s.pos == 0 && s.target == 0 && s.goal == 0;
            if (!home) cond_t0_ = -1.0;
            else if (cond_t0_ < 0) cond_t0_ = now;
            else if (now - cond_t0_ >= 0.25) {
                cur_.residual_valid = true; cur_.pad_residual = s.pad - s.pos; cur_.final_pos = s.pos;
                keep_ = true; last_keep_ = now - 1.0;
                clearCommanded(now);
                enter(Phase::Verifying, now);
                ask("COM:POSE?", "POSE:", now, 0.6, 2);
            }
        } else if (phase_ == Phase::TrackSettle) {
            const long fin = track_final_;
            const bool there = (refMask() & 1) ? (s.pos == fin && s.target == fin && s.goal == fin && labs_(s.pad - fin) <= kPadSettle)
                                               : (s.span == labs_(fin) && s.goal == fin);
            if (!there) cond_t0_ = -1.0;
            else if (cond_t0_ < 0) cond_t0_ = now;
            else if (now - cond_t0_ >= 0.2) {
                clearCommanded(now);
                if (op_ == Op::DirectionCheck) {
                    dir_[dir_cfg_.motor].moved = true;
                    dir_[dir_cfg_.motor].peak = track_peak_;
                    send(fmt("COM:DISARM %u %u", token_, arm_id_), now);
                    enter(Phase::Disarming, now);
                } else {
                    send("COM:STOP", now); keep_ = false;
                    enter(Phase::Stopping, now);
                }
            }
        }
        break;
    }
    case Phase::Verifying:
        // The run is not over until the firmware is disarmed: a fault here is a fault of the step.
        if (s.state == 6) abort(now, Verdict::Fault, "FIRMWARE_FAULT " + s.reason);
        else if (s.state != 7) abort(now, Verdict::Aborted, fmt("LEFT_TRACKING state=%d reason=%s", s.state, s.reason.c_str()));
        break;
    case Phase::Disarming:
        if (s.state == 0) { send("COM:STOP", now); keep_ = false; enter(Phase::Stopping, now); }
        else if (s.state == 6) abort(now, Verdict::Fault, "FIRMWARE_FAULT " + s.reason);
        else if (s.state != 7) abort(now, Verdict::Aborted, fmt("LEFT_TRACKING state=%d reason=%s", s.state, s.reason.c_str()));
        break;
    case Phase::AbortStop:
        if (abort_verdict_ == Verdict::Aborted && s.state == 6 && s.reason != "STOP_OR_EXTERNAL_FAULT" &&
            abort_reason_.find("_REJECTED") != std::string::npos && abort_reason_.find(s.reason) == std::string::npos) {
            abort_verdict_ = Verdict::Fault;
            abort_reason_ = "FIRMWARE_FAULT " + s.reason + " (" + abort_reason_ + ")";
            last_stop_reason_ = abort_reason_;
            event(now, "ABORT " + abort_reason_);
        }
        // Stopped: OFF, FAULT, or (rev 10) HELD with the counts kept. Anything else keeps the
        // COM:STOP repeats going until the time-out.
        if ((s.state == 0 || s.state == 6 || s.state == 9) && now - phase_t0_ >= 0.3) sub_ = 1;
        break;
    default: break;
    }
}

// Clock

void Sequencer::tick(double now) {
    if (op_ == Op::None) {
        if (monitor_) {
            if (now >= next_status_) { next_status_ = now + 0.25; send("COM:STATUS", now, false); }
            if (now >= next_board_) { next_board_ = now + 1.0; send("R14:STATUS", now, false); }
            if (now >= next_engine_) { next_engine_ = now + 1.0; send("COM:ENG?", now, false); }
        }
        return;
    }
    // Pending question
    if (ask_pending_ && now >= ask_deadline_) {
        if (ask_tries_left_ > 0 && phase_ != Phase::AbortStop) {
            --ask_tries_left_; ask_deadline_ = now + ask_timeout_;
            send(ask_cmd_, now, false);
        } else {
            ask_pending_ = false;
            const std::string what = "NO_REPLY " + ask_cmd_;
            if (phase_ == Phase::AbortStop) { finalizeAbort(now); return; }
            if (isPf(phase_)) { failCheck(phaseName(phase_), what, now); return; }
            if (phase_ == Phase::Verifying) { event(now, what); verifyNext(now); }
            else { abort(now, Verdict::Aborted, what); }
        }
    }
    if (op_ == Op::None) return;
    // Polls
    const bool fast = armed_ || phase_ == Phase::AbortStop || phase_ == Phase::Referencing;
    if (now >= next_status_) { next_status_ = now + (fast ? 0.02 : 0.05); send("COM:STATUS", now, false); }
    if (now >= next_board_) { next_board_ = now + (phase_ == Phase::FieldOn || phase_ == Phase::PfBoard ? 0.1 : 0.5); send("R14:STATUS", now, false); }
    if (keep_ && arm_id_ && now - last_keep_ >= 0.05) { last_keep_ = now; send(fmt("COM:KEEP %u %u", token_, arm_id_), now, false); }
    // The firmware must keep answering while the drives can move.
    if (armed_ && phase_ != Phase::AbortStop && now - std::max(last_status_rx_, armed_t0_) > 0.5) {
        abort(now, Verdict::Aborted, "STATUS_STALE (no COM:STATUS reply for 0.5 s)");
        return;
    }
    const double el = now - phase_t0_;
    switch (phase_) {
    case Phase::PfStatus: if (el > 1.5) failCheck("status", "no COM:STATUS reply", now); break;
    case Phase::PfBoard: if (el > 1.5) failCheck("board", "no R14:STATUS reply", now); break;
    case Phase::Tuning: if (el > 1.0) abort(now, Verdict::Aborted, "TUNE_NO_REPLY"); break;
    case Phase::FieldOn:
        if (el > 3.0) abort(now, Verdict::Aborted, fmt("FIELD_NOT_GOOD field_good_local=%d field_fault=%d alarms=%s", board_.field_good_local, board_.field_fault, board_.alarms.c_str()));
        break;
    case Phase::Referencing: if (el > 1.5) abort(now, Verdict::Aborted, "REF_TIMEOUT"); break;
    case Phase::Arming: if (el > 2.5) abort(now, Verdict::Aborted, "ARM_TIMEOUT"); break;
    case Phase::Settling:
        if (el >= (op_ == Op::Sequence ? 1.2 : 0.6)) {
            if (now - last_status_rx_ > 0.2 || status_.state != 4 || status_.pos != 0 || labs_(status_.pad) > 1 || status_.target != 0) {
                abort(now, Verdict::Aborted, fmt("NOT_AT_REFERENCE_AFTER_ARM pos=%ld pad=%ld", status_.pos, status_.pad));
            } else if (caps_.frame) {
                // Rev 7 and newer: the phase frame must be locked just before the motion.
                if (sub_ == 0) { sub_ = 1; ask("COM:ENGF?", "ENGF:", now, 0.3, 2); }
            } else leaveSettling(now);
        }
        break;
    case Phase::Engaging:
        engageTick(now);
        if (el > caps_.ramp_in_ms / 1000.0 + 2.0) abort(now, Verdict::Aborted, fmt("ENGAGE_TIMEOUT eng=%d state=%d", status_.eng, status_.state));
        break;
    case Phase::Parking:
        if (el > (caps_.ramp_out_ms + caps_.ramp_in_ms / 2) / 1000.0 + 3.0)
            abort(now, Verdict::Aborted, fmt("PARK_TIMEOUT state=%d pos=%ld (", status_.state, status_.pos) + park_reason_ + ")");
        break;
    case Phase::RampIn: case Phase::Hold: case Phase::RampOut: streamTick(now); break;
    case Phase::Returning:
        streamTick(now);
        if (phase_ == Phase::Returning && el > 6.0) abort(now, Verdict::Aborted, fmt("RETURN_TIMEOUT pos=%ld target=%ld goal=%ld", status_.pos, status_.target, status_.goal));
        break;
    case Phase::Verifying:
        // Rev 10: zero poses go on until the pose stage counters are read, so the end of
        // the stream is not counted as a gap of this step.
        if (caps_.ramp && sub_ == 0) streamTick(now);
        if (sub_ == 3 && el > 3.0) verifyNext(now);
        break;
    case Phase::Disarming:
        if (el > 2.0) abort(now, Verdict::Aborted, "DISARM_NOT_CONFIRMED");
        break;
    case Phase::Stopping: if (el >= 0.3) afterStopped(now); break;
    case Phase::FieldOff:
        if (el >= 0.2) {
            if (op_ == Op::Sequence) finishStep(now);
            else if (op_ == Op::DirectionCheck) {
                dir_pending_ = dir_cfg_.motor;
                finishOp(now, fmt("Direction check motor %d done (+%d counts and back): did the arm rise?", dir_cfg_.motor, dir_[dir_cfg_.motor].counts));
            } else if (op_ == Op::Recover) {
                recover_needed_ = false; recover_plan_.clear(); recover_note_.clear(); recover_counts_ = 0;
                home_confirm_pending_ = true; home_confirm_mask_ = mask_;
                finishOp(now, "Recovery move done. Check that every arm is at home, then declare home.");
            } else {
                recover_needed_ = false; recover_plan_.clear(); recover_note_.clear(); recover_counts_ = 0;
                home_confirm_pending_ = false;
                finishOp(now, fmt("Home declared for %s: counters zeroed", maskText(mask_).c_str()));
            }
        }
        break;
    case Phase::Pausing: if (el >= cfg_.pause_s) beginStep(step_ + 1, now); break;
    case Phase::TrackMove: trackTick(now); break;
    case Phase::TrackSettle: if (el > 3.0) abort(now, Verdict::Aborted, fmt("SETTLE_TIMEOUT pos=%ld goal=%ld span=%ld pad=%ld", status_.pos, status_.goal, status_.span, status_.pad)); break;
    case Phase::AbortStop: {
        const bool run = op_ == Op::Sequence && step_ >= 0 && armed_;
        const bool baked = run && cfg_.steps[step_].source == Source::Baked && mask_ != 1;
        if (ask_pending_) break;
        if (sub_ == 1 || el > 2.5) {
            // Rev 10 reports the stop counts of all six axes; before that only a baked run
            // asks, for the pose stage targets.
            if (run && caps_.ramp && sub_ == 1) ask("COM:AXES?", "AXES:", now, 0.5, 1);
            else if (baked && sub_ == 1) ask("COM:POSE?", "POSE:", now, 0.5, 1);
            else finalizeAbort(now);
        } else if (now - last_stop_ >= 0.25 && abort_stops_ < 8) {
            ++abort_stops_; last_stop_ = now;
            send("COM:STOP", now);
        }
        break;
    }
    default: break;
    }
}

// Snapshot

Snapshot Sequencer::snapshot(double now, bool with_results) const {
    Snapshot s;
    s.op = op_; s.phase = phase_; s.message = message_; s.last_stop_reason = last_stop_reason_;
    s.mask = mask_; s.step_index = op_ == Op::Sequence ? step_ : -1;
    s.step_count = (int)cfg_.steps.size();
    if (op_ == Op::Sequence && step_ >= 0) {
        s.step_source = cfg_.steps[step_].source;
        s.step_total = step_check_.duration_s;
        if (streamPhase()) s.step_elapsed = std::min(now - motion_t0_, s.step_total);
        else if (phase_ >= Phase::Returning && phase_ <= Phase::FieldOff) s.step_elapsed = s.step_total;
        s.seq_total = seq_total_s_;
        s.seq_elapsed = seq_done_s_ + (phase_ == Phase::Pausing ? 0.0 : s.step_elapsed);
    }
    s.phase_elapsed = now - phase_t0_;
    s.cmd_counts = cmd_counts_; s.cmd_time = cmd_time_;
    for (int i = 0; i < 6; ++i) { s.cmd_pose[i] = cmd_pose_[i]; s.cmd_axis_counts[i] = cmd_axis_counts_[i]; }
    s.status = status_; s.board = board_; s.engine = engine_;
    s.status_age = status_.valid ? now - last_status_rx_ : 1e9;
    const StepResult* live = cur_open_ ? &cur_ : results_.empty() ? nullptr : &results_.back();
    if (live) {
        s.live_peak_pos = live->peak_pos; s.live_peak_neg = live->peak_neg; s.live_max_perr = live->max_perr;
        s.live_isr_max = live->isr_max; s.live_guard_cap = live->guard_cap; s.live_resync = live->resync;
    }
    s.fingerprint = fingerprint_; s.version_line = version_line_; s.config_line = config_line_; s.fixture_line = fixture_line_;
    s.caps = caps_; s.eng_mode = eng_mode_; s.poll_mode = poll_active_;
    s.preflight_done = preflight_done_; s.preflight_ok = preflight_ok_;
    s.checks = checks_;
    if (with_results) s.results = results_;
    for (int i = 0; i < 6; ++i) s.dir[i] = dir_[i];
    s.dir_pending = dir_pending_;
    s.recover_needed = recover_needed_; s.recover_counts = recover_counts_; s.recover_mask = recover_mask_;
    s.recover_plan = recover_plan_; s.recover_note = recover_note_;
    s.home_confirm_pending = home_confirm_pending_; s.home_confirm_mask = home_confirm_mask_;
    s.generation = generation_; s.sample_count = samples_.size();
    return s;
}

void Sequencer::copySamples(size_t from, std::vector<Sample>& out) const {
    out.clear();
    if (from < samples_.size()) out.assign(samples_.begin() + from, samples_.end());
}

// Export

std::string jsonEscape(const std::string& s) {
    std::string o;
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c == '\n') o += "\\n";
        else if (c == '\r') o += "\\r";
        else if (c == '\t') o += "\\t";
        else if (c < 0x20) o += fmt("\\u%04x", c);
        else o += (char)c;
    }
    return o;
}

namespace {
std::string csvText(const std::string& s) {
    std::string o = "\"";
    for (char c : s) { if (c == '"') o += '"'; o += (c == '\n' || c == '\r') ? ' ' : c; }
    return o + "\"";
}
}

std::string resultsCsv(const std::vector<StepResult>& results) {
    std::string o = "step,source,label,mask,amp_deg,hz,hold_s,lead,scale,amp_pulses,window,verdict,reason,peak_pos,peak_neg,"
                    "max_perr,max_pad_dev,pad_residual,final_pos,trk_n,trk_mean,trk_rms,trk_max,cmd_rms,cmd_max,"
                    "isr_max,period,gap_min,guard_cap,resync,skip_max,pose_clamp,pose_sat,pose_lim,ik_max_us,"
                    "alarms,torque,pulse_enable,status_samples,poses_sent,status_gap_max_s,duration_s,utc,"
                    "not_clean,poll_mode,residual_tolerance,frame_locked_start,frame_locked_end,frame_write_unsure,count_untrusted,"
                    "pose_gaps,pose_jumps,pose_rejoins,port,fingerprint,sim\n";
    for (const StepResult& r : results) {
        const bool sine = r.step.source == Source::Sine;
        o += fmt("%d,%s,%s,%d,%.3f,", r.index + 1, sine ? "sine" : "baked", csvText(r.step.label).c_str(), r.mask,
                 sine ? r.step.amp_deg : r.amp_pulses / kPulsesPerDeg);
        o += sine ? fmt("%.3f,%.2f,", r.step.hz, r.step.hold_s) : std::string(",,");
        o += fmt("%d,%s,%d,%d,%s,%s,%ld,%ld,%ld,%ld,", r.step.lead ? 1 : 0,
                 !sine && r.step.track ? fmt("%.4f", r.step.track->scale).c_str() : "", r.amp_pulses, r.window,
                 csvText(verdictName(r.verdict)).c_str(), csvText(r.reason).c_str(), r.peak_pos, r.peak_neg, r.max_perr, r.max_pad_dev);
        o += r.residual_valid ? fmt("%ld,", r.pad_residual) : std::string(",");
        o += fmt("%ld,%d,%.2f,%.2f,%.1f,%.2f,%.1f,", r.final_pos, r.trk_n, r.trk_mean, r.trk_rms, r.trk_max, r.cmd_rms, r.cmd_max);
        o += r.engine_valid ? fmt("%u,%u,%u,%u,%u,%u,", r.isr_max, r.period, r.gap_min, r.guard_cap, r.resync, r.skip_max) : std::string(",,,,,,");
        o += r.pose_valid ? fmt("%ld,%ld,%ld,%ld,", r.pose_clamp, r.pose_sat, r.pose_lim, r.ik_max_us) : std::string(",,,,");
        o += fmt("%s,%d,%d,%d,%d,%.3f,%.2f,%s,", r.alarms.c_str(), r.torque, r.pulse_enable, r.status_samples, r.poses_sent,
                 r.status_gap_max_s, r.duration_s, r.utc.c_str());
        o += fmt("%d,%d,%d,", r.not_clean ? 1 : 0, r.poll_mode ? 1 : 0, r.residual_tolerance);
        o += r.frame_start_valid ? fmt("%d,", r.frame_locked_start) : std::string(",");
        o += r.frame_end_valid ? fmt("%d,%ld,", r.frame_locked_end, r.frame_write_unsure) : std::string(",,");
        o += fmt("%d,", r.count_untrusted ? 1 : 0);
        o += r.engage_valid ? fmt("%ld,%ld,%ld,", r.pose_gaps, r.pose_jumps, r.pose_rejoins) : std::string(",,,");
        o += fmt("%s,%s,%d\n", csvText(r.port).c_str(), csvText(r.fingerprint).c_str(), r.sim ? 1 : 0);
    }
    return o;
}

std::string resultsJson(const ExportMeta& m, const std::vector<StepResult>& results, const DirResult dir[6]) {
    std::string o = "{\n";
    auto str = [&](const char* k, const std::string& v, bool comma = true) {
        o += fmt("  \"%s\": \"", k) + jsonEscape(v) + (comma ? "\",\n" : "\"\n");
    };
    str("utc", m.utc); str("entity", m.entity); str("port", m.port); str("fingerprint", m.fingerprint);
    str("version", m.version_line); str("com_config", m.config_line); str("fixture", m.fixture_line); str("note", m.note);
    o += fmt("  \"sim\": %s,\n  \"mixed_links\": %s,\n", m.sim ? "true" : "false", m.mixed_links ? "true" : "false");
    o += fmt("  \"axis_mask\": %d,\n", m.mask);
    o += fmt("  \"tune\": {\"rate\": %d, \"lp_hz\": %.3f, \"lp_q\": %.3f, \"interp\": %s, \"div\": %d, \"slew_mm_s\": %.3f, "
             "\"lead_ms\": %.3f, \"lead_tau_ms\": %.3f, \"interval_ms\": %d, \"stream_ms\": %d, \"ramp_cycles\": %.2f},\n",
             m.tune.rate, m.tune.lp_hz, m.tune.lp_q, m.tune.interp ? "true" : "false", m.tune.div, m.tune.slew_mm_s,
             m.tune.lead_ms, m.tune.lead_tau_ms, m.tune.interval_ms, m.tune.stream_ms, m.tune.ramp_cycles);
    o += "  \"direction_check\": [";
    for (int i = 0; i < 6; ++i)
        o += fmt("%s{\"motor\": %d, \"answer\": \"%s\", \"moved\": %s, \"counts\": %d, \"peak\": %ld, \"note\": \"%s\"}", i ? ", " : "", i,
                 dirAnswerName(dir[i].answer), dir[i].moved ? "true" : "false", dir[i].counts, dir[i].peak, jsonEscape(dir[i].note).c_str());
    o += "],\n  \"steps\": [\n";
    for (size_t i = 0; i < results.size(); ++i) {
        const StepResult& r = results[i];
        const bool sine = r.step.source == Source::Sine;
        o += fmt("    {\"step\": %d, \"source\": \"%s\", \"label\": \"%s\", \"axis_mask\": %d, ", r.index + 1, sine ? "sine" : "baked",
                 jsonEscape(r.step.label).c_str(), r.mask);
        if (sine) o += fmt("\"amp_deg\": %.3f, \"hz\": %.3f, \"hold_s\": %.2f, ", r.step.amp_deg, r.step.hz, r.step.hold_s);
        else o += fmt("\"peak_deg\": %.3f, \"scale\": %.4f, ", r.amp_pulses / kPulsesPerDeg, r.step.track ? r.step.track->scale : 0.0);
        o += fmt("\"lead\": %s, \"amp_pulses\": %d, \"window\": %d, \"verdict\": \"%s\", \"reason\": \"%s\", ", r.step.lead ? "true" : "false",
                 r.amp_pulses, r.window, verdictName(r.verdict), jsonEscape(r.reason).c_str());
        o += fmt("\"peak_pos\": %ld, \"peak_neg\": %ld, \"max_perr\": %ld, \"max_pad_dev\": %ld, \"pad_residual\": %s, \"final_pos\": %ld, ",
                 r.peak_pos, r.peak_neg, r.max_perr, r.max_pad_dev, r.residual_valid ? fmt("%ld", r.pad_residual).c_str() : "null", r.final_pos);
        o += fmt("\"tracking\": {\"n\": %d, \"pos_minus_target_mean\": %.3f, \"pos_minus_target_rms\": %.3f, \"pos_minus_target_max\": %.1f, "
                 "\"pos_minus_command_rms\": %.3f, \"pos_minus_command_max\": %.1f}, ",
                 r.trk_n, r.trk_mean, r.trk_rms, r.trk_max, r.cmd_rms, r.cmd_max);
        if (r.engine_valid)
            o += fmt("\"engine\": {\"isr_max\": %u, \"period\": %u, \"gap_min\": %u, \"guard_cap\": %u, \"resync\": %u, \"skip_max\": %u}, ",
                     r.isr_max, r.period, r.gap_min, r.guard_cap, r.resync, r.skip_max);
        if (r.pose_valid)
            o += fmt("\"pose_stage\": {\"clamp\": %ld, \"sat\": %ld, \"lim\": %ld, \"ik_max_us\": %ld}, ", r.pose_clamp, r.pose_sat, r.pose_lim, r.ik_max_us);
        if (r.engage_valid)
            o += fmt("\"engagement\": {\"gaps\": %ld, \"jumps\": %ld, \"rejoins\": %ld}, ", r.pose_gaps, r.pose_jumps, r.pose_rejoins);
        o += fmt("\"port\": \"%s\", \"fingerprint\": \"%s\", \"sim\": %s, ", jsonEscape(r.port).c_str(), jsonEscape(r.fingerprint).c_str(),
                 r.sim ? "true" : "false");
        o += fmt("\"not_clean\": %s, \"poll_mode\": %s, \"residual_tolerance\": %d, \"count_untrusted\": %s, ", r.not_clean ? "true" : "false",
                 r.poll_mode ? "true" : "false", r.residual_tolerance, r.count_untrusted ? "true" : "false");
        if (r.frame_start_valid || r.frame_end_valid)
            o += fmt("\"frame\": {\"locked_start\": %d, \"locked_end\": %d, \"write_unsure\": %ld, \"late_min\": %ld, \"late_max\": %ld}, ",
                     r.frame_locked_start, r.frame_locked_end, r.frame_write_unsure, r.frame_late_min, r.frame_late_max);
        o += fmt("\"alarms\": \"%s\", \"torque_q_all\": %d, \"pulse_enable\": %d, \"status_samples\": %d, \"poses_sent\": %d, "
                 "\"status_gap_max_s\": %.3f, \"duration_s\": %.2f, \"utc\": \"%s\"}%s\n",
                 jsonEscape(r.alarms).c_str(), r.torque, r.pulse_enable, r.status_samples, r.poses_sent, r.status_gap_max_s,
                 r.duration_s, jsonEscape(r.utc).c_str(), i + 1 < results.size() ? "," : "");
    }
    o += "  ]\n}\n";
    return o;
}

std::string samplesCsv(const std::vector<Sample>& samples) {
    std::string o = "step,t_s,cmd_counts,pos,target,pad,perr,span,state\n";
    o.reserve(samples.size() * 48 + 64);
    for (const Sample& s : samples)
        o += fmt("%d,%.4f,%.1f,%ld,%ld,%ld,%ld,%ld,%d\n", s.step + 1, s.t, s.cmd, s.pos, s.target, s.pad, s.perr, s.span, s.state);
    return o;
}

}  // namespace tseq
