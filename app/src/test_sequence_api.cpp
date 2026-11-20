/*
 * Test Sequences control-server commands (testseq_*).
 *
 * control_server.cpp calls apiHandle() for every command named here: testseq_stop,
 * testseq_estop, testseq_end and testseq_status on the connection thread (they never
 * wait for the render loop), everything else on the render thread. Arguments come
 * from the nested "args" object like every other control-server command.
 *
 * Rules applied in this layer (fail closed):
 *  - an argument this file does not know is refused, so a misspelt owner_present
 *    cannot turn into its default;
 *  - on a real port every command that moves an arm or declares where the arms are
 *    (start, direction check, recovery, declare home) needs "owner_present": true,
 *    given as a JSON boolean. On the simulated board it defaults to false and the
 *    core's own rule applies (without the operator: motor 0 only);
 *  - a sequence starts only from a finished pre-check of the steps now loaded;
 *  - real ports are refused in documentation mode (also by the driver and by
 *    SerialPort::open); "sim" is always allowed;
 *  - fault injection (testseq_sim) reaches the simulated board only.
 *
 * No ImGui, no app.h in here: the app side comes in through tseq::ApiHost.
 */
#include "control_server.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "automation.h"            // IsDocumentationMode
#include "cJSON.h"
#include "r14_sim_board.h"
#include "test_sequence.h"
#include "test_sequence_app.h"
#include "test_sequence_driver.h"

namespace tseq {

namespace {

// ---------------------------------------------------------------------------------
// Command table
// ---------------------------------------------------------------------------------
struct CommandInfo { const char* name; bool direct; };
const CommandInfo kCommands[] = {
    {"testseq_stop", true},
    {"testseq_estop", true},
    {"testseq_end", true},
    {"testseq_status", true},
    {"testseq_connect", false},
    {"testseq_disconnect", false},
    {"testseq_presets", false},
    {"testseq_load", false},
    {"testseq_lap", false},
    {"testseq_precheck", false},
    {"testseq_preflight", false},
    {"testseq_start", false},
    {"testseq_direction", false},
    {"testseq_direction_answer", false},
    {"testseq_recover", false},
    {"testseq_declare_home", false},
    {"testseq_monitor", false},
    {"testseq_export", false},
    {"testseq_sim", false},
};
constexpr int kCommandCount = int(sizeof(kCommands) / sizeof(kCommands[0]));

constexpr int kSamplesDefault = 500;
constexpr int kSamplesMax     = 5000;
constexpr int kLinesMax       = 500;
constexpr int kStepsMax       = 64;

// ---------------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------------
struct Loaded {
    bool        have = false;
    uint64_t    serial = 0;            // bumps with every load
    std::string title;                 // preset id, "lap ladder", "custom"
    std::vector<StepSpec> specs;
    BuildOptions opt;
};

struct State {
    std::mutex   mutex;                // loaded, plan bookkeeping, host, machine name
    ApiHost      host;
    Loaded       loaded;
    uint64_t     load_counter = 0;
    uint64_t     planned_for = 0;      // Loaded::serial the last started pre-check was for
    std::string  machine_name;         // entity the last pre-check used
    bool         machine_default = false;
    PlanJob      job;                  // has its own lock
    std::atomic<Driver*> external{nullptr};
    std::mutex   own_mutex;
    std::unique_ptr<Driver> own;       // created on first use
    std::mutex   intern_mutex;
    std::set<std::string> interned;    // fault reasons handed to the sim board (it keeps the pointer)
};
State& st() {
    static State s;
    return s;
}

std::string fmt(const char* f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

void hostLog(const std::string& text) {
    std::function<void(const std::string&)> log;
    {
        std::lock_guard<std::mutex> lock(st().mutex);
        log = st().host.log;
    }
    if (log) log(text);
}

bool iequals(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (std::tolower((unsigned char)a[i]) != std::tolower((unsigned char)b[i])) return false;
    return true;
}

// ---------------------------------------------------------------------------------
// Arguments: strict types, unknown keys refused
// ---------------------------------------------------------------------------------
struct Args {
    cJSON* a;
    std::string& err;
    Args(cJSON* args, std::string& error) : a(args), err(error) {}

    bool fail(const std::string& why) { if (err.empty()) err = why; return false; }
    cJSON* item(const char* k) const { return a ? cJSON_GetObjectItemCaseSensitive(a, k) : nullptr; }
    bool has(const char* k) const { return item(k) != nullptr; }

    // The args value must be absent, null or an object holding only these keys.
    bool keys(std::initializer_list<const char*> allowed) {
        if (!a || cJSON_IsNull(a)) { a = nullptr; return true; }
        if (!cJSON_IsObject(a)) return fail("args must be an object");
        for (const cJSON* it = a->child; it; it = it->next) {
            bool found = false;
            for (const char* k : allowed) if (it->string && !strcmp(it->string, k)) found = true;
            if (!found) return fail(std::string("unknown argument \"") + (it->string ? it->string : "") + "\"");
        }
        return true;
    }
    // Each getter: true when the key is absent (out untouched) or valid; false with err otherwise.
    bool boolean(const char* k, bool& out) {
        cJSON* v = item(k);
        if (!v) return true;
        if (!cJSON_IsBool(v)) return fail(std::string(k) + " must be true or false");
        out = cJSON_IsTrue(v) != 0;
        return true;
    }
    bool number(const char* k, double& out) {
        cJSON* v = item(k);
        if (!v) return true;
        if (!cJSON_IsNumber(v) || !std::isfinite(v->valuedouble)) return fail(std::string(k) + " must be a number");
        out = v->valuedouble;
        return true;
    }
    bool integer(const char* k, long long& out, long long lo, long long hi) {
        cJSON* v = item(k);
        if (!v) return true;
        if (!cJSON_IsNumber(v) || !std::isfinite(v->valuedouble) || v->valuedouble != std::floor(v->valuedouble) ||
            v->valuedouble < double(lo) || v->valuedouble > double(hi))
            return fail(fmt("%s must be a whole number %lld..%lld", k, lo, hi));
        out = (long long)v->valuedouble;
        return true;
    }
    bool integer(const char* k, int& out, int lo, int hi) {
        long long v = out;
        if (!integer(k, v, (long long)lo, (long long)hi)) return false;
        out = int(v);
        return true;
    }
    bool string(const char* k, std::string& out) {
        cJSON* v = item(k);
        if (!v) return true;
        if (!cJSON_IsString(v) || !v->valuestring) return fail(std::string(k) + " must be a string");
        out = v->valuestring;
        return true;
    }
};

// ---------------------------------------------------------------------------------
// JSON builders
// ---------------------------------------------------------------------------------
void addStr(cJSON* o, const char* k, const std::string& v) { cJSON_AddStringToObject(o, k, v.c_str()); }
void addNum(cJSON* o, const char* k, double v) { cJSON_AddNumberToObject(o, k, v); }
void addBool(cJSON* o, const char* k, bool v) { cJSON_AddBoolToObject(o, k, v); }

template <class T> cJSON* numArray(const T* v, int n) {
    cJSON* a = cJSON_CreateArray();
    for (int i = 0; i < n; ++i) cJSON_AddItemToArray(a, cJSON_CreateNumber(double(v[i])));
    return a;
}

const char* sourceName(Source s) { return s == Source::Baked ? "baked" : "sine"; }

cJSON* gapJson(const GapStats& g) {
    cJSON* o = cJSON_CreateObject();
    addNum(o, "n", double(g.n));
    addNum(o, "mean_ms", g.mean_ms);
    addNum(o, "p99_ms", g.p99_ms);
    addNum(o, "max_ms", g.max_ms);
    addNum(o, "late", double(g.late));
    cJSON_AddItemToObject(o, "hist", numArray(g.hist, kGapBuckets));
    return o;
}

cJSON* linkJson(const LinkStats& ls) {
    cJSON* o = cJSON_CreateObject();
    addStr(o, "state", linkStateName(ls.state));
    addBool(o, "open", ls.state == LinkState::Open);
    addStr(o, "port", ls.port);
    addBool(o, "sim", ls.sim);
    addStr(o, "reserved_port", ls.reserved_port);
    addNum(o, "cancelled_by_stop", double(ls.cancelled_by_stop));
    addStr(o, "expected_fingerprint", ls.expected_fingerprint);
    addNum(o, "connected_s", ls.connected_s);
    addBool(o, "time_critical", ls.time_critical);
    addBool(o, "mmcss", ls.mmcss);
    addBool(o, "hires_timer", ls.hires_timer);
    addBool(o, "direct_write", ls.direct_write);
    addNum(o, "loops", double(ls.loops));
    addNum(o, "payloads_rx", double(ls.payloads_rx));
    addNum(o, "lines_rx", double(ls.lines_rx));
    addNum(o, "lines_logged", double(ls.lines_logged));
    addNum(o, "commands_tx", double(ls.commands_tx));
    addNum(o, "send_failures", double(ls.send_failures));
    addNum(o, "direct_stops", double(ls.direct_stops));
    addNum(o, "stalls_injected", double(ls.stalls_injected));
    cJSON_AddItemToObject(o, "loop_gap", gapJson(ls.loop));
    cJSON_AddItemToObject(o, "send_gap", gapJson(ls.send));
    cJSON_AddItemToObject(o, "hist_edges_ms", numArray(kGapEdgesMs, kGapBuckets - 1));
    addNum(o, "late_ms", ls.late_ms);
    addNum(o, "recent_loop_max_ms", ls.recent_loop_max_ms);
    addNum(o, "recent_send_max_ms", ls.recent_send_max_ms);
    addNum(o, "heartbeat_limit_ms", ls.heartbeat_limit_ms);
    addNum(o, "status_age_s", ls.status_age_s);
    addNum(o, "publish_age_s", ls.publish_age_s);
    addNum(o, "rx_bytes", double(ls.rx_bytes));
    addNum(o, "tx_bytes", double(ls.tx_bytes));
    addNum(o, "cobs_ok", double(ls.cobs_ok));
    addNum(o, "cobs_fail", double(ls.cobs_fail));
    return o;
}

cJSON* tuneJson(const Tune& t) {
    cJSON* o = cJSON_CreateObject();
    addNum(o, "rate", t.rate);
    addNum(o, "lp_hz", t.lp_hz);
    addNum(o, "lp_q", t.lp_q);
    addBool(o, "interp", t.interp);
    addNum(o, "div", t.div);
    addNum(o, "slew_mm_s", t.slew_mm_s);
    addNum(o, "lead_ms", t.lead_ms);
    addNum(o, "lead_tau_ms", t.lead_tau_ms);
    addNum(o, "interval_ms", t.interval_ms);
    addNum(o, "stream_ms", t.stream_ms);
    addNum(o, "ramp_cycles", t.ramp_cycles);
    return o;
}

cJSON* specJson(const StepSpec& s) {
    cJSON* o = cJSON_CreateObject();
    addStr(o, "source", sourceName(s.source));
    if (s.source == Source::Sine) {
        addNum(o, "amp_deg", s.amp_deg);
        addNum(o, "hz", s.hz);
        addNum(o, "hold_s", s.hold_s);
    } else {
        addStr(o, "file", s.file);
        if (s.most_active) addStr(o, "start_s", "most_active");
        else addNum(o, "start_s", s.start_s);
        addNum(o, "duration_s", s.duration_s);
        addNum(o, "limit_deg", s.limit_deg);
    }
    addBool(o, "lead", s.lead);
    if (!s.label.empty()) addStr(o, "label", s.label);
    return o;
}

cJSON* resultJson(const StepResult& r) {
    cJSON* o = cJSON_CreateObject();
    addNum(o, "index", r.index);
    addStr(o, "label", r.step.label);
    addStr(o, "source", sourceName(r.step.source));
    if (r.step.source == Source::Sine) {
        addNum(o, "amp_deg", r.step.amp_deg);
        addNum(o, "hz", r.step.hz);
        addNum(o, "hold_s", r.step.hold_s);
    }
    addBool(o, "lead", r.step.lead);
    addNum(o, "mask", r.mask);
    addStr(o, "verdict", verdictName(r.verdict));
    addBool(o, "passed", verdictPassed(r.verdict));
    // "clean": passed with no warning, nothing reshaped by the firmware, count trusted.
    addBool(o, "clean", r.verdict == Verdict::Pass && !r.not_clean && !r.count_untrusted);
    addStr(o, "reason", r.reason);
    addNum(o, "amp_pulses", r.amp_pulses);
    addNum(o, "window", r.window);
    addNum(o, "peak_pos", double(r.peak_pos));
    addNum(o, "peak_neg", double(r.peak_neg));
    addNum(o, "max_perr", double(r.max_perr));
    addNum(o, "max_pad_dev", double(r.max_pad_dev));
    addBool(o, "residual_valid", r.residual_valid);
    addNum(o, "pad_residual", double(r.pad_residual));
    addNum(o, "residual_tolerance", r.residual_tolerance);
    addNum(o, "final_pos", double(r.final_pos));
    addNum(o, "trk_n", r.trk_n);
    addNum(o, "trk_rms", r.trk_rms);
    addNum(o, "trk_max", r.trk_max);
    addNum(o, "cmd_rms", r.cmd_rms);
    addNum(o, "cmd_max", r.cmd_max);
    addBool(o, "pose_valid", r.pose_valid);
    addNum(o, "pose_clamp", double(r.pose_clamp));
    addNum(o, "pose_sat", double(r.pose_sat));
    addNum(o, "pose_lim", double(r.pose_lim));
    addBool(o, "not_clean", r.not_clean);
    // Rev 10 pose stage counters of the step (engage_valid false: not read, rev 9).
    addBool(o, "engage_valid", r.engage_valid);
    addNum(o, "pose_gaps", double(r.pose_gaps));
    addNum(o, "pose_jumps", double(r.pose_jumps));
    addNum(o, "pose_rejoins", double(r.pose_rejoins));
    // The link the row was made on (stamped when it was made, not the link open now).
    addStr(o, "port", r.port);
    addStr(o, "fingerprint", r.fingerprint);
    addBool(o, "sim", r.sim);
    addBool(o, "poll_mode", r.poll_mode);
    addBool(o, "frame_start_valid", r.frame_start_valid);
    addBool(o, "frame_end_valid", r.frame_end_valid);
    addNum(o, "frame_locked_start", r.frame_locked_start);
    addNum(o, "frame_locked_end", r.frame_locked_end);
    addNum(o, "frame_write_unsure", double(r.frame_write_unsure));
    addBool(o, "count_untrusted", r.count_untrusted);
    addBool(o, "engine_valid", r.engine_valid);
    addNum(o, "isr_max", double(r.isr_max));
    addNum(o, "guard_cap", double(r.guard_cap));
    addNum(o, "resync", double(r.resync));
    addStr(o, "alarms", r.alarms);
    addNum(o, "torque", r.torque);
    addNum(o, "pulse_enable", r.pulse_enable);
    addNum(o, "status_samples", r.status_samples);
    addNum(o, "poses_sent", r.poses_sent);
    addNum(o, "status_gap_max_s", r.status_gap_max_s);
    addNum(o, "duration_s", r.duration_s);
    addStr(o, "utc", r.utc);
    return o;
}

cJSON* planRowJson(const PlanRow& row, int index) {
    cJSON* o = cJSON_CreateObject();
    addNum(o, "index", index);
    addStr(o, "label", !row.step.label.empty() ? row.step.label : row.spec.label);
    addStr(o, "source", row.baked ? "baked" : "sine");
    addBool(o, "ok", row.ok);
    addStr(o, "why", row.why);
    addNum(o, "start_s", row.start_s);
    addNum(o, "duration_s", row.duration_s);
    addNum(o, "scale", row.scale);
    addStr(o, "limiter", row.limiter);
    cJSON_AddItemToObject(o, "peak_deg", numArray(row.peak_deg, 6));
    cJSON_AddItemToObject(o, "peak_pps", numArray(row.peak_pps, 6));
    addNum(o, "peak_deg_max", row.peak_deg_max);
    addNum(o, "peak_pps_max", row.peak_pps_max);
    addNum(o, "window", row.window);
    addBool(o, "lead", row.spec.lead);
    return o;
}

const char* jobStateName(PlanJob::State s) {
    switch (s) {
        case PlanJob::State::Idle:      return "idle";
        case PlanJob::State::Running:   return "running";
        case PlanJob::State::Done:      return "done";
        case PlanJob::State::Cancelled: return "cancelled";
    }
    return "?";
}

// ---------------------------------------------------------------------------------
// Helpers on the state
// ---------------------------------------------------------------------------------
Driver& driver() {
    State& s = st();
    if (Driver* ext = s.external.load()) return *ext;
    std::lock_guard<std::mutex> lock(s.own_mutex);
    if (!s.own) s.own.reset(new Driver());
    return *s.own;
}

bool resolveMachine(int entity_id, Machine& m, std::string& name, bool& is_default, std::string& why) {
    std::function<bool(int, Machine&, std::string&, std::string&)> fn;
    {
        std::lock_guard<std::mutex> lock(st().mutex);
        fn = st().host.machine;
    }
    is_default = false;
    if (fn) return fn(entity_id, m, name, why);
    if (entity_id >= 0) { why = "no entity list is available here"; return false; }
    m = defaultMachine();
    name = "default geometry";
    is_default = true;
    return true;
}

// The simulated board answers COM:IK? and COM:POSE with the same geometry the tracks
// are built with; otherwise its preflight comparison could not pass.
void setSimIk(Driver& d, const Machine& m) {
    if (!d.isSim()) return;
    if (auto sim = d.simTransport()) {
        auto ik = simBoardIk(m.geometry);
        sim->withBoard([&](r14sim::SimBoard& b) { b.ik = ik; });
    }
}

// True when the plan of the last pre-check belongs to the steps now loaded and passed.
bool currentPlan(SequencePlan& plan, std::string& why) {
    State& s = st();
    Loaded loaded;
    uint64_t planned_for;
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        loaded = s.loaded;
        planned_for = s.planned_for;
    }
    if (!loaded.have) { why = "no sequence is loaded: testseq_load or testseq_lap first"; return false; }
    if (planned_for != loaded.serial) { why = "the loaded sequence has not been pre-checked: testseq_precheck first"; return false; }
    const PlanJob::Status js = s.job.status();
    if (js.state == PlanJob::State::Running) { why = "the pre-check is still running: poll testseq_status"; return false; }
    if (js.state != PlanJob::State::Done || !s.job.result(plan)) { why = "the pre-check did not finish: testseq_precheck again"; return false; }
    if (!plan.ok) { why = "the pre-check refused the sequence: " + plan.why; return false; }
    return true;
}

// owner_present of a command that moves an arm or declares where the arms are.
bool ownerGate(Args& args, Driver& d, const char* what, bool& owner) {
    owner = false;
    const bool given = args.has("owner_present");
    if (!args.boolean("owner_present", owner)) return false;
    if (!d.connected()) return args.fail("no link is open: testseq_connect first");
    if (!d.isSim() && !(given && owner))
        return args.fail(std::string(what) + " on a real port needs \"owner_present\": true "
                         "(the owner at the machine); nothing was sent");
    return true;
}

std::string cleanReason(const std::string& in, const char* fallback) {
    std::string out;
    for (char c : in) {
        if (out.size() >= 48) break;
        if (std::isalnum((unsigned char)c) || c == '_' || c == '-') out.push_back(c);
        else if (c == ' ') out.push_back('_');
    }
    return out.empty() ? std::string(fallback) : out;
}

bool parseTune(cJSON* t, Tune& tune, std::string& err) {
    if (!t) return true;
    Args a(t, err);
    if (!cJSON_IsObject(t)) return a.fail("tune must be an object");
    if (!a.keys({"rate", "lp_hz", "lp_q", "interp", "div", "slew_mm_s", "lead_ms", "lead_tau_ms",
                 "interval_ms", "stream_ms", "ramp_cycles"})) return false;
    if (!a.integer("rate", tune.rate, 1000, kRateMaxPps)) return false;
    if (!a.number("lp_hz", tune.lp_hz) || !a.number("lp_q", tune.lp_q)) return false;
    if (!a.boolean("interp", tune.interp)) return false;
    if (!a.integer("div", tune.div, 1, 16)) return false;
    if (!a.number("slew_mm_s", tune.slew_mm_s)) return false;
    if (!a.number("lead_ms", tune.lead_ms) || !a.number("lead_tau_ms", tune.lead_tau_ms)) return false;
    if (!a.integer("interval_ms", tune.interval_ms, 5, 100)) return false;
    if (!a.integer("stream_ms", tune.stream_ms, 5, 50)) return false;
    if (!a.number("ramp_cycles", tune.ramp_cycles)) return false;
    if (!(tune.lp_hz > 0.0 && tune.lp_hz <= 500.0)) return a.fail("tune.lp_hz must be above 0 and at most 500");
    if (!(tune.lp_q >= 0.3 && tune.lp_q <= 2.0)) return a.fail("tune.lp_q must be 0.3..2");
    if (!(tune.slew_mm_s >= 0.0 && tune.slew_mm_s <= 2000.0)) return a.fail("tune.slew_mm_s must be 0..2000");
    if (!(tune.lead_ms >= 0.0 && tune.lead_ms <= 100.0)) return a.fail("tune.lead_ms must be 0..100");
    if (!(tune.lead_tau_ms >= 0.0 && tune.lead_tau_ms <= 100.0)) return a.fail("tune.lead_tau_ms must be 0..100");
    if (!(tune.ramp_cycles >= 0.5 && tune.ramp_cycles <= 10.0)) return a.fail("tune.ramp_cycles must be 0.5..10");
    if (tune.stream_ms > tune.interval_ms) return a.fail("tune.stream_ms must not be above tune.interval_ms");
    return true;
}

// start_s: a number, or the string "most_active".
bool parseStart(Args& a, double& start_s, bool& most_active) {
    cJSON* v = a.item("start_s");
    if (!v) return true;
    if (cJSON_IsString(v) && v->valuestring && !strcmp(v->valuestring, "most_active")) { most_active = true; return true; }
    if (cJSON_IsNumber(v) && std::isfinite(v->valuedouble) && v->valuedouble >= 0.0) { start_s = v->valuedouble; most_active = false; return true; }
    return a.fail("start_s must be a number of seconds (0 or more) or \"most_active\"");
}

bool parseStep(cJSON* item, int index, StepSpec& spec, std::string& err) {
    std::string local;
    Args a(item, local);
    auto bad = [&]() { err = fmt("steps[%d]: ", index) + local; return false; };
    if (!cJSON_IsObject(item)) { local = "must be an object"; return bad(); }
    std::string source;
    if (!a.string("source", source)) return bad();
    if (source == "sine") {
        if (!a.keys({"source", "amp_deg", "hz", "hold_s", "lead", "label"})) return bad();
        spec = StepSpec();
        spec.source = Source::Sine;
        spec.lead = false;
        if (!a.has("amp_deg") || !a.has("hz") || !a.has("hold_s")) { local = "a sine step needs amp_deg, hz and hold_s"; return bad(); }
        if (!a.number("amp_deg", spec.amp_deg) || !a.number("hz", spec.hz) || !a.number("hold_s", spec.hold_s)) return bad();
    } else if (source == "baked") {
        if (!a.keys({"source", "file", "start_s", "duration_s", "limit_deg", "lead", "label"})) return bad();
        spec = StepSpec();
        spec.source = Source::Baked;
        spec.lead = false;
        spec.duration_s = kLapSliceS;
        spec.limit_deg = kLapLimitDeg;
        if (!a.string("file", spec.file)) return bad();
        if (!parseStart(a, spec.start_s, spec.most_active)) return bad();
        if (spec.most_active && !a.has("duration_s")) spec.duration_s = kLapMostActiveS;
        if (!a.number("duration_s", spec.duration_s) || !a.number("limit_deg", spec.limit_deg)) return bad();
    } else {
        local = "source must be \"sine\" or \"baked\"";
        return bad();
    }
    if (!a.boolean("lead", spec.lead) || !a.string("label", spec.label)) return bad();
    return true;
}

cJSON* loadedJson(const Loaded& l) {
    cJSON* o = cJSON_CreateObject();
    addBool(o, "have", l.have);
    if (!l.have) return o;
    addNum(o, "serial", double(l.serial));
    addStr(o, "title", l.title);
    addNum(o, "mask", l.opt.mask);
    addStr(o, "mask_text", maskText(l.opt.mask));
    addNum(o, "pause_s", l.opt.pause_s);
    addBool(o, "auto_advance", l.opt.auto_advance);
    addNum(o, "residual_tolerance", l.opt.residual_tolerance);
    addStr(o, "expected_fingerprint", l.opt.expected_fingerprint);
    cJSON_AddItemToObject(o, "tune", tuneJson(l.opt.tune));
    cJSON* steps = cJSON_CreateArray();
    for (const StepSpec& s : l.specs) cJSON_AddItemToArray(steps, specJson(s));
    cJSON_AddItemToObject(o, "steps", steps);
    return o;
}

void storeLoaded(const std::string& title, std::vector<StepSpec>&& specs, const BuildOptions& opt, Loaded& copy) {
    State& s = st();
    std::lock_guard<std::mutex> lock(s.mutex);
    s.loaded.have = true;
    s.loaded.serial = ++s.load_counter;
    s.loaded.title = title;
    s.loaded.specs = std::move(specs);
    s.loaded.opt = opt;
    copy = s.loaded;
}

// The fingerprint the link was opened for goes into every plan, so the pre-check, the
// preflight and the driver all name the same board.
std::string linkFingerprint(Driver& d) {
    return d.connected() ? d.linkStats().expected_fingerprint : std::string(kBoardFingerprint);
}

// mask (default 1), pause_s, auto_advance shared by testseq_load and testseq_lap.
bool parseRunOptions(Args& a, BuildOptions& opt) {
    if (!a.integer("mask", opt.mask, 1, 63)) return false;
    if (!(opt.mask & 1)) return a.fail("motor 0 must be part of a sequence (mask bit 0): position and the pulse counter are reported for axis 0 only");
    if (!a.number("pause_s", opt.pause_s)) return false;
    if (!(opt.pause_s >= 0.0 && opt.pause_s <= 600.0)) return a.fail("pause_s must be 0..600");
    if (!a.boolean("auto_advance", opt.auto_advance)) return false;
    return true;
}

// ---------------------------------------------------------------------------------
// Direct commands (connection thread)
// ---------------------------------------------------------------------------------
cJSON* cmdStop(Args& a, const char* fallback) {
    // The wire first: a stop is never held back by a badly formed argument.
    std::string why;
    if (a.a && cJSON_IsObject(a.a)) {
        cJSON* v = a.item("why");
        if (v && cJSON_IsString(v) && v->valuestring) why = v->valuestring;
    }
    const std::string reason = cleanReason(why, fallback);
    Driver& d = driver();
    const bool sent = d.emergencyStop(reason.c_str());
    hostLog(sent ? "Test Sequences: COM:STOP sent by the control API (" + reason + ")"
                 : "Test Sequences: control API stop, but no link is open: COM:STOP was not sent");
    if (!sent) { a.fail("no open link: COM:STOP was not sent"); return nullptr; }
    cJSON* r = cJSON_CreateObject();
    addBool(r, "sent", true);
    addStr(r, "command", "COM:STOP");
    addStr(r, "why", reason);
    addStr(r, "port", d.port());
    addStr(r, "note", "hard stop: the reference is dropped; poll testseq_status, then testseq_recover and testseq_declare_home");
    return r;
}

cJSON* cmdEnd(Args& a) {
    if (!a.keys({})) return nullptr;
    // A clean end needs either the ramp firmware (ramp home, reference kept) or a
    // "finish the fade, then stop the stream" path in the sequencer. Neither exists
    // yet, and a command that looks clean but is not would be worse than none.
    a.fail("testseq_end is not available yet: the sequencer has no clean end of run "
           "(it comes with the graceful-ramp firmware support). Nothing was sent. "
           "Use testseq_stop for a hard COM:STOP.");
    return nullptr;
}

cJSON* statusJson(bool with_results, long long samples_from, int samples_max, long long events_from, long long log_from,
                  bool want_samples, bool want_events, bool want_log) {
    State& s = st();
    Driver& d = driver();
    const Snapshot sn = d.snapshot(with_results);
    const LinkStats ls = d.linkStats();

    cJSON* r = cJSON_CreateObject();
    addStr(r, "utc", utcNow());
    addBool(r, "documentation_mode", IsDocumentationMode());
    cJSON_AddItemToObject(r, "link", linkJson(ls));

    addStr(r, "op", opName(sn.op));
    addStr(r, "phase", phaseName(sn.phase));
    addBool(r, "busy", sn.op != Op::None);
    addStr(r, "message", sn.message);
    addStr(r, "last_stop_reason", sn.last_stop_reason);
    addNum(r, "mask", sn.mask);
    addNum(r, "step_index", sn.step_index);
    addNum(r, "step_count", sn.step_count);
    addStr(r, "step_source", sourceName(sn.step_source));
    addNum(r, "step_elapsed_s", sn.step_elapsed);
    addNum(r, "step_total_s", sn.step_total);
    addNum(r, "seq_elapsed_s", sn.seq_elapsed);
    addNum(r, "seq_total_s", sn.seq_total);
    addNum(r, "phase_elapsed_s", sn.phase_elapsed);

    cJSON* cmd = cJSON_CreateObject();
    addNum(cmd, "axis0_counts", sn.cmd_counts);
    cJSON_AddItemToObject(cmd, "pose_um_urad", numArray(sn.cmd_pose, 6));
    cJSON_AddItemToObject(cmd, "axis_counts", numArray(sn.cmd_axis_counts, 6));
    double deg[6];
    for (int i = 0; i < 6; ++i) deg[i] = double(sn.cmd_axis_counts[i]) / kPulsesPerDeg;
    cJSON_AddItemToObject(cmd, "axis_deg", numArray(deg, 6));
    cJSON_AddItemToObject(r, "commanded", cmd);

    cJSON* fw = cJSON_CreateObject();
    addBool(fw, "valid", sn.status.valid);
    addNum(fw, "age_s", sn.status_age);
    addNum(fw, "state", sn.status.state);
    addStr(fw, "state_name", stateName(sn.status.state));
    addNum(fw, "ready", sn.status.ready);
    addNum(fw, "ref", sn.status.ref);
    addNum(fw, "mask", sn.status.mask);
    addNum(fw, "raw_estop", sn.status.raw_estop);
    addNum(fw, "pos", double(sn.status.pos));
    addNum(fw, "target", double(sn.status.target));
    addNum(fw, "pad", double(sn.status.pad));
    addNum(fw, "perr", double(sn.status.perr));
    addNum(fw, "span", double(sn.status.span));
    addStr(fw, "reason", sn.status.reason);
    // Rev 10 pose stage (-1: not reported by this firmware).
    addNum(fw, "eng", sn.status.eng);
    addNum(fw, "gaps", double(sn.status.gaps));
    addNum(fw, "jumps", double(sn.status.jumps));
    addNum(fw, "rejoins", double(sn.status.rejoins));
    cJSON_AddItemToObject(r, "firmware_status", fw);

    cJSON* bd = cJSON_CreateObject();
    addBool(bd, "valid", sn.board.valid);
    addStr(bd, "alarms", sn.board.alarms);
    addNum(bd, "pulse_enable", sn.board.pulse_enable);
    addNum(bd, "torque_q_all", sn.board.torque_q_all);
    addNum(bd, "field_good_local", sn.board.field_good_local);
    addNum(bd, "field_fault", sn.board.field_fault);
    addNum(bd, "vcc5_mv", sn.board.vcc5_mv);
    cJSON_AddItemToObject(r, "board", bd);

    cJSON* live = cJSON_CreateObject();
    addNum(live, "peak_pos", double(sn.live_peak_pos));
    addNum(live, "peak_neg", double(sn.live_peak_neg));
    addNum(live, "max_perr", double(sn.live_max_perr));
    addNum(live, "isr_max", double(sn.live_isr_max));
    addNum(live, "guard_cap", double(sn.live_guard_cap));
    addNum(live, "resync", double(sn.live_resync));
    cJSON_AddItemToObject(r, "live", live);

    cJSON* caps = cJSON_CreateObject();
    addBool(caps, "valid", sn.caps.valid);
    addNum(caps, "rev", sn.caps.rev);
    addBool(caps, "legacy", sn.caps.legacy());
    addBool(caps, "engine_stats", sn.caps.engine_stats);
    addBool(caps, "frame", sn.caps.frame);
    addBool(caps, "ramp", sn.caps.ramp);
    addNum(caps, "ramp_in_ms", sn.caps.ramp_in_ms);
    addNum(caps, "ramp_out_ms", sn.caps.ramp_out_ms);
    addNum(caps, "gap_ms", sn.caps.gap_ms);
    addBool(caps, "gap_hold", sn.caps.gap_hold);
    addBool(caps, "estop_keeps_count", sn.caps.estop_keeps_count);
    addNum(caps, "heartbeat_ms", sn.caps.heartbeat_ms);
    addNum(caps, "track_window", double(sn.caps.track_window));
    addNum(caps, "pose_rate_max", double(sn.caps.pose_rate_max));
    addNum(caps, "track_mask_max", double(sn.caps.track_mask_max));
    cJSON_AddItemToObject(r, "firmware_caps", caps);

    cJSON* em = cJSON_CreateObject();
    addBool(em, "valid", sn.eng_mode.valid);
    addNum(em, "mode", sn.eng_mode.mode);
    addNum(em, "entry", sn.eng_mode.entry);
    addStr(em, "line", sn.eng_mode.line);
    addBool(em, "poll_mode_confirmed", sn.poll_mode);
    cJSON_AddItemToObject(r, "engine_mode", em);

    cJSON* id = cJSON_CreateObject();
    addStr(id, "fingerprint", sn.fingerprint);
    addStr(id, "version_line", sn.version_line);
    addStr(id, "config_line", sn.config_line);
    addStr(id, "fixture_line", sn.fixture_line);
    cJSON_AddItemToObject(r, "identity", id);

    cJSON* pf = cJSON_CreateObject();
    addBool(pf, "done", sn.preflight_done);
    addBool(pf, "ok", sn.preflight_ok);
    cJSON* checks = cJSON_CreateArray();
    for (const Check& c : sn.checks) {
        cJSON* o = cJSON_CreateObject();
        addStr(o, "name", c.name);
        addBool(o, "ok", c.ok);
        addStr(o, "detail", c.detail);
        cJSON_AddItemToArray(checks, o);
    }
    cJSON_AddItemToObject(pf, "checks", checks);
    cJSON_AddItemToObject(r, "preflight", pf);

    cJSON* dir = cJSON_CreateArray();
    for (int i = 0; i < 6; ++i) {
        cJSON* o = cJSON_CreateObject();
        addNum(o, "motor", i);
        addStr(o, "answer", dirAnswerName(sn.dir[i].answer));
        addBool(o, "moved", sn.dir[i].moved);
        addNum(o, "counts", sn.dir[i].counts);
        addNum(o, "peak", double(sn.dir[i].peak));
        addStr(o, "note", sn.dir[i].note);
        cJSON_AddItemToArray(dir, o);
    }
    cJSON_AddItemToObject(r, "direction", dir);
    addNum(r, "direction_pending", sn.dir_pending);

    cJSON* rec = cJSON_CreateObject();
    addBool(rec, "needed", sn.recover_needed);
    addNum(rec, "axis0_counts", double(sn.recover_counts));
    addNum(rec, "mask", sn.recover_mask);
    cJSON* plan = cJSON_CreateArray();
    for (const RecoverMove& m : sn.recover_plan) {
        cJSON* o = cJSON_CreateObject();
        addNum(o, "mask", m.mask);
        addNum(o, "counts", double(m.counts));
        addNum(o, "deg", double(m.counts) / kPulsesPerDeg);
        addBool(o, "estimated", m.estimated);
        cJSON_AddItemToArray(plan, o);
    }
    cJSON_AddItemToObject(rec, "plan", plan);
    addStr(rec, "note", sn.recover_note);
    addBool(rec, "home_confirm_pending", sn.home_confirm_pending);
    addNum(rec, "home_confirm_mask", sn.home_confirm_mask);
    cJSON_AddItemToObject(r, "recover", rec);

    // Loaded sequence and its pre-check.
    Loaded loaded;
    uint64_t planned_for;
    std::string machine_name;
    bool machine_default;
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        loaded = s.loaded;
        planned_for = s.planned_for;
        machine_name = s.machine_name;
        machine_default = s.machine_default;
    }
    cJSON_AddItemToObject(r, "loaded", loadedJson(loaded));

    cJSON* pc = cJSON_CreateObject();
    const PlanJob::Status js = s.job.status();
    const bool for_loaded = loaded.have && planned_for == loaded.serial;
    addStr(pc, "state", jobStateName(js.state));
    addNum(pc, "fraction", js.fraction);
    addStr(pc, "text", js.text);
    addBool(pc, "for_loaded", for_loaded);
    addStr(pc, "machine", machine_name);
    addBool(pc, "machine_is_default_geometry", machine_default);
    bool ready = false;
    if (for_loaded && js.state == PlanJob::State::Done) {
        SequencePlan sp;
        if (s.job.result(sp)) {
            ready = sp.ok;
            addBool(pc, "ok", sp.ok);
            addStr(pc, "why", sp.why);
            addNum(pc, "total_s", sp.total_s);
            cJSON* rows = cJSON_CreateArray();
            for (size_t i = 0; i < sp.rows.size(); ++i) cJSON_AddItemToArray(rows, planRowJson(sp.rows[i], int(i)));
            cJSON_AddItemToObject(pc, "rows", rows);
        }
    }
    addBool(pc, "ready_to_start", ready);
    cJSON_AddItemToObject(r, "precheck", pc);

    addNum(r, "results_count", double(sn.results.size()));
    if (with_results) {
        cJSON* res = cJSON_CreateArray();
        for (const StepResult& x : sn.results) cJSON_AddItemToArray(res, resultJson(x));
        cJSON_AddItemToObject(r, "results", res);
    }

    addNum(r, "sample_generation", double(sn.generation));
    addNum(r, "sample_count", double(sn.sample_count));
    if (want_samples) {
        std::vector<Sample> samples;
        const uint64_t gen = d.copySamples(size_t(samples_from), samples);
        const size_t n = std::min(samples.size(), size_t(samples_max));
        cJSON* arr = cJSON_CreateArray();
        for (size_t i = 0; i < n; ++i) {
            const Sample& x = samples[i];
            // step, t, cmd, pos, target, pad, perr, span, state
            const double row[9] = {double(x.step), double(x.t), double(x.cmd), double(x.pos), double(x.target),
                                   double(x.pad), double(x.perr), double(x.span), double(x.state)};
            cJSON_AddItemToArray(arr, numArray(row, 9));
        }
        cJSON* so = cJSON_CreateObject();
        addNum(so, "generation", double(gen));
        addNum(so, "from", double(samples_from));
        addNum(so, "next", double(samples_from) + double(n));
        addBool(so, "more", n < samples.size());
        addStr(so, "columns", "step,t,cmd,pos,target,pad,perr,span,state");
        cJSON_AddItemToObject(so, "rows", arr);
        cJSON_AddItemToObject(r, "samples", so);
    }
    auto lines = [&](const char* key, bool events, long long from) {
        std::vector<LogLine> out;
        const uint64_t next = events ? d.copyEvents(uint64_t(from), out) : d.copyLog(uint64_t(from), out);
        const size_t skip = out.size() > size_t(kLinesMax) ? out.size() - size_t(kLinesMax) : 0;
        cJSON* arr = cJSON_CreateArray();
        for (size_t i = skip; i < out.size(); ++i) {
            cJSON* o = cJSON_CreateObject();
            addNum(o, "seq", double(out[i].seq));
            addNum(o, "t", out[i].t);
            addStr(o, "text", out[i].text);
            cJSON_AddItemToArray(arr, o);
        }
        cJSON* lo = cJSON_CreateObject();
        addNum(lo, "next", double(next));
        addNum(lo, "dropped", double(skip));
        cJSON_AddItemToObject(lo, "lines", arr);
        cJSON_AddItemToObject(r, key, lo);
    };
    if (want_events) lines("events", true, events_from);
    if (want_log) lines("log", false, log_from);
    return r;
}

cJSON* cmdStatus(Args& a) {
    if (!a.keys({"results", "samples_from", "samples_max", "events_from", "log_from"})) return nullptr;
    bool results = false;
    long long samples_from = 0, events_from = 0, log_from = 0;
    int samples_max = kSamplesDefault;
    if (!a.boolean("results", results)) return nullptr;
    if (!a.integer("samples_from", samples_from, 0, 100000000LL)) return nullptr;
    if (!a.integer("samples_max", samples_max, 1, kSamplesMax)) return nullptr;
    if (!a.integer("events_from", events_from, 0, 1000000000000LL)) return nullptr;
    if (!a.integer("log_from", log_from, 0, 1000000000000LL)) return nullptr;
    return statusJson(results, samples_from, samples_max, events_from, log_from, a.has("samples_from"),
                      a.has("events_from"), a.has("log_from"));
}

// ---------------------------------------------------------------------------------
// Render-thread commands
// ---------------------------------------------------------------------------------
cJSON* cmdConnect(Args& a) {
    if (!a.keys({"port", "fingerprint", "baud", "entity"})) return nullptr;
    std::string port, fingerprint;
    int baud = 921600, entity = -1;
    if (!a.string("port", port) || !a.string("fingerprint", fingerprint)) return nullptr;
    if (!a.integer("baud", baud, 9600, 4000000) || !a.integer("entity", entity, 0, 1000000)) return nullptr;
    if (port.empty()) { a.fail("testseq_connect needs port: \"COM10\", \"auto\" or \"sim\""); return nullptr; }

    const bool sim = iequals(port, "sim");
    if (!sim && IsDocumentationMode()) {
        a.fail("documentation mode: only the simulated board (port \"sim\") can be opened");
        return nullptr;
    }
    Driver& d = driver();
    if (d.connected()) { a.fail("a link is already open (" + d.port() + "): testseq_disconnect first"); return nullptr; }

    std::string matched_why;
    if (iequals(port, "auto")) {
        const PortMatch m = matchBoardPort();
        if (!m.found) { a.fail("auto: the board was not found by its USB identity: " + m.why); return nullptr; }
        port = m.port;
        matched_why = "matched by USB identity: " + m.why;
    }

    // The board the preflight must find. Never "any board" from this API.
    std::string expected = kBoardFingerprint;
    if (a.has("fingerprint")) {
        expected = normalizeFingerprint(fingerprint);
        if (expected.size() != 12) { a.fail("fingerprint must be 12 hex digits (for example 10BDA3538C0C)"); return nullptr; }
    }

    // The machine first: a sim link without the entity IK would fail its own preflight.
    Machine machine;
    std::string machine_name, why;
    bool machine_default = false;
    if (sim && !resolveMachine(entity, machine, machine_name, machine_default, why)) { a.fail(why); return nullptr; }

    ConnectOptions opt;
    opt.port = sim ? "sim" : port;
    opt.baud = baud;
    opt.expected_fingerprint = expected;
    {
        std::lock_guard<std::mutex> lock(st().mutex);
        opt.port_in_use = st().host.port_in_use;
    }
    if (!d.connect(opt, &why)) { a.fail(why.empty() ? "the link could not be opened" : why); return nullptr; }
    if (sim) setSimIk(d, machine);
    hostLog("Test Sequences: control API opened " + opt.port + " for board " + expected);

    cJSON* r = cJSON_CreateObject();
    addStr(r, "port", opt.port);
    addBool(r, "sim", sim);
    addStr(r, "expected_fingerprint", expected);
    if (!matched_why.empty()) addStr(r, "auto", matched_why);
    if (sim) addStr(r, "sim_geometry", machine_name);
    addStr(r, "note", "link open, nothing sent yet beyond the framing bytes: testseq_preflight next");
    cJSON_AddItemToObject(r, "link", linkJson(d.linkStats()));
    return r;
}

cJSON* cmdDisconnect(Args& a) {
    if (!a.keys({})) return nullptr;
    Driver& d = driver();
    const bool was = d.connected();
    const std::string port = d.port();
    Snapshot before;
    if (was) before = d.snapshot(false);
    d.disconnect();   // COM:STOP first when an operation runs; waits at most 1.5 s
    if (was) hostLog("Test Sequences: control API closed " + port);
    cJSON* r = cJSON_CreateObject();
    addBool(r, "was_connected", was);
    addStr(r, "port", port);
    addBool(r, "operation_was_running", was && before.op != Op::None);
    addBool(r, "recover_needed", d.snapshot(false).recover_needed);
    return r;
}

cJSON* cmdPresets(Args& a) {
    if (!a.keys({})) return nullptr;
    cJSON* r = cJSON_CreateObject();
    cJSON* arr = cJSON_CreateArray();
    for (const PresetInfo& p : presets()) {
        cJSON* o = cJSON_CreateObject();
        addStr(o, "id", p.id);
        addStr(o, "title", p.title);
        addStr(o, "note", p.note);
        cJSON_AddItemToArray(arr, o);
    }
    cJSON_AddItemToObject(r, "presets", arr);
    cJSON* def = cJSON_CreateObject();
    addStr(def, "lap_file", findDefaultLap());
    addNum(def, "limit_deg", kLapLimitDeg);
    addNum(def, "limit_max_deg", kLapLimitMaxDeg);
    addNum(def, "slice_s", kLapSliceS);
    addNum(def, "most_active_s", kLapMostActiveS);
    const std::vector<double> ladder = defaultLadderLimits();
    cJSON_AddItemToObject(def, "ladder_deg", numArray(ladder.data(), int(ladder.size())));
    addBool(def, "lead", false);
    addStr(def, "input", "raw lap percentages, no input filter, no motion cueing");
    cJSON_AddItemToObject(def, "lap_tune", tuneJson(tuneLapAsProven()));
    cJSON_AddItemToObject(r, "defaults", def);
    return r;
}

cJSON* loadReply(const Loaded& l) {
    cJSON* r = cJSON_CreateObject();
    cJSON_AddItemToObject(r, "loaded", loadedJson(l));
    addStr(r, "note", "loaded only: testseq_precheck builds and checks the tracks");
    return r;
}

cJSON* cmdLoad(Args& a) {
    if (!a.keys({"preset", "steps", "mask", "tune", "file", "pause_s", "auto_advance"})) return nullptr;
    const bool has_preset = a.has("preset"), has_steps = a.has("steps");
    if (has_preset == has_steps) { a.fail("testseq_load takes either preset or steps"); return nullptr; }

    Driver& d = driver();
    BuildOptions opt;
    opt.mask = 1;
    opt.residual_tolerance = 0;                 // any pad residual is not a pass
    opt.expected_fingerprint = linkFingerprint(d);
    if (!parseRunOptions(a, opt)) return nullptr;

    std::vector<StepSpec> specs;
    std::string title, file;
    if (!a.string("file", file)) return nullptr;
    if (has_preset) {
        std::string id, why;
        if (!a.string("preset", id)) return nullptr;
        if (!presetSpecs(id, file, specs, opt.tune, why)) { a.fail(why.empty() ? "unknown preset: testseq_presets lists them" : why); return nullptr; }
        title = id;
    } else {
        if (a.has("file")) { a.fail("file belongs to a preset; a baked step names its own file"); return nullptr; }
        cJSON* arr = a.item("steps");
        if (!cJSON_IsArray(arr)) { a.fail("steps must be an array"); return nullptr; }
        const int n = cJSON_GetArraySize(arr);
        if (n < 1 || n > kStepsMax) { a.fail(fmt("steps must hold 1..%d rows", kStepsMax)); return nullptr; }
        bool all_baked = true;
        for (int i = 0; i < n; ++i) {
            StepSpec spec;
            if (!parseStep(cJSON_GetArrayItem(arr, i), i, spec, a.err)) return nullptr;
            if (spec.source != Source::Baked) all_baked = false;
            specs.push_back(spec);
        }
        // A lap alone runs with the lap tune of the bench; anything with a sine in it
        // starts from tune A, as the heave ladder ran.
        opt.tune = all_baked ? tuneLapAsProven() : Tune();
        title = "custom";
    }
    if (!parseTune(a.item("tune"), opt.tune, a.err)) return nullptr;

    Loaded copy;
    storeLoaded(title, std::move(specs), opt, copy);
    return loadReply(copy);
}

cJSON* cmdLap(Args& a) {
    if (!a.keys({"file", "start_s", "duration_s", "mask", "limits_deg", "profile", "pause_s", "auto_advance"})) return nullptr;
    std::string file, profile = "proven";
    if (!a.string("file", file) || !a.string("profile", profile)) return nullptr;
    if (profile != "proven") { a.fail("profile must be \"proven\" (raw lap percentages, lead off, 15 ms / 10 ms, low-pass 40 Hz)"); return nullptr; }

    Driver& d = driver();
    BuildOptions opt;
    opt.mask = 1;
    opt.tune = tuneLapAsProven();
    opt.residual_tolerance = 0;
    opt.expected_fingerprint = linkFingerprint(d);
    if (!parseRunOptions(a, opt)) return nullptr;

    double start_s = 0.0, duration_s = 0.0;
    bool most_active = false;
    if (!a.has("start_s")) { a.fail("testseq_lap needs start_s: seconds into the lap, or \"most_active\""); return nullptr; }
    if (!parseStart(a, start_s, most_active)) return nullptr;
    duration_s = most_active ? kLapMostActiveS : kLapSliceS;
    if (!a.number("duration_s", duration_s)) return nullptr;

    std::vector<double> limits = defaultLadderLimits();
    if (cJSON* arr = a.item("limits_deg")) {
        if (!cJSON_IsArray(arr)) { a.fail("limits_deg must be an array of degrees, for example [2,4,6,8]"); return nullptr; }
        limits.clear();
        for (cJSON* it = arr->child; it; it = it->next) {
            if (!cJSON_IsNumber(it) || !std::isfinite(it->valuedouble)) { a.fail("limits_deg must hold numbers only"); return nullptr; }
            limits.push_back(it->valuedouble);
        }
    }
    std::string why;
    if (!checkLadderLimits(limits, why)) { a.fail("limits_deg: " + why); return nullptr; }

    if (file.empty()) file = findDefaultLap();
    if (file.empty()) { a.fail("the default lap file was not found: give file"); return nullptr; }
    std::vector<StepSpec> specs = lapLadderSpecs(file, most_active, start_s, duration_s, limits, &why);
    if (specs.empty()) { a.fail(why.empty() ? "the lap ladder could not be built" : why); return nullptr; }

    Loaded copy;
    storeLoaded("lap ladder", std::move(specs), opt, copy);
    return loadReply(copy);
}

cJSON* cmdPrecheck(Args& a) {
    if (!a.keys({"entity"})) return nullptr;
    int entity = -1;
    if (!a.integer("entity", entity, 0, 1000000)) return nullptr;
    State& s = st();
    Loaded loaded;
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        loaded = s.loaded;
    }
    if (!loaded.have) { a.fail("no sequence is loaded: testseq_load or testseq_lap first"); return nullptr; }

    Machine machine;
    std::string name, why;
    bool is_default = false;
    if (!resolveMachine(entity, machine, name, is_default, why)) { a.fail(why); return nullptr; }

    Driver& d = driver();
    // The plan must name the board the link was opened for.
    loaded.opt.expected_fingerprint = linkFingerprint(d);

    if (s.job.running()) { s.job.cancel(); s.job.wait(); }
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        s.planned_for = 0;
    }
    if (!s.job.start(loaded.specs, machine, loaded.opt)) { a.fail("a pre-check is still running"); return nullptr; }
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        s.planned_for = loaded.serial;
        s.machine_name = name;
        s.machine_default = is_default;
    }
    // Only while nothing runs on the simulated board: its IK must not change under a run.
    if (d.isSim() && d.snapshot(false).op == Op::None) setSimIk(d, machine);

    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addNum(r, "rows", double(loaded.specs.size()));
    addStr(r, "machine", name);
    addBool(r, "machine_is_default_geometry", is_default);
    addStr(r, "note", "poll testseq_status: precheck.state becomes \"done\", precheck.ready_to_start says whether it passed");
    return r;
}

cJSON* cmdPreflight(Args& a) {
    if (!a.keys({"mask", "poll_mode", "poll_entry"})) return nullptr;
    Driver& d = driver();
    if (!d.connected()) { a.fail("no link is open: testseq_connect first"); return nullptr; }

    // With a passed pre-check the preflight also compares the firmware IK on the probe
    // poses of the baked tracks; without one it checks the board alone.
    SequenceConfig cfg;
    SequencePlan plan;
    std::string why;
    const bool with_plan = currentPlan(plan, why);
    if (with_plan) cfg = plan.config;
    else {
        Loaded loaded;
        {
            std::lock_guard<std::mutex> lock(st().mutex);
            loaded = st().loaded;
        }
        cfg.tune = loaded.have ? loaded.opt.tune : Tune();
        cfg.mask = loaded.have ? loaded.opt.mask : 1;
        cfg.residual_tolerance = 0;
    }
    cfg.operator_present = false;
    cfg.expected_fingerprint = linkFingerprint(d);
    if (!a.integer("mask", cfg.mask, 1, 63)) return nullptr;
    if (!a.boolean("poll_mode", cfg.poll_mode)) return nullptr;
    if (!a.integer("poll_entry", cfg.poll_entry, 0, kPollEntryMax)) return nullptr;

    Request rq;
    rq.kind = Request::Kind::Preflight;
    rq.cfg = cfg;
    why.clear();
    if (!d.call(rq, &why)) { a.fail("preflight refused: " + why); return nullptr; }
    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addBool(r, "with_track_probes", with_plan);
    addBool(r, "poll_mode", cfg.poll_mode);
    addNum(r, "poll_entry", cfg.poll_entry);
    addStr(r, "note", "poll testseq_status: preflight.done and preflight.ok; no field, no arming, no motion");
    return r;
}

cJSON* cmdStart(Args& a) {
    if (!a.keys({"owner_present", "first_step", "auto_advance", "poll_mode", "poll_entry"})) return nullptr;
    Driver& d = driver();
    bool owner = false;
    if (!ownerGate(a, d, "starting a sequence", owner)) return nullptr;

    SequencePlan plan;
    std::string why;
    if (!currentPlan(plan, why)) { a.fail(why); return nullptr; }
    SequenceConfig cfg = plan.config;
    cfg.operator_present = owner;
    if (!a.integer("first_step", cfg.first_step, 0, int(cfg.steps.size()) - 1)) return nullptr;
    if (!a.boolean("auto_advance", cfg.auto_advance)) return nullptr;
    if (!a.boolean("poll_mode", cfg.poll_mode)) return nullptr;
    if (!a.integer("poll_entry", cfg.poll_entry, 0, kPollEntryMax)) return nullptr;
    // The pre-check may have run before the link was opened.
    cfg.expected_fingerprint = linkFingerprint(d);

    // The core has the same rule; said here in the API's words, before anything is queued.
    const MaskCheck mc = checkSequenceMask(cfg.mask, owner);
    if (!mc.ok) { a.fail(mc.why + " (pass \"owner_present\": true only when the owner is at the machine)"); return nullptr; }

    Request rq;
    rq.kind = Request::Kind::Sequence;
    rq.cfg = cfg;
    why.clear();
    if (!d.call(rq, &why)) { a.fail("start refused: " + why); return nullptr; }
    hostLog(fmt("Test Sequences: control API started %d step(s) on motors %s, owner_present=%d, port %s",
                int(cfg.steps.size()), maskText(cfg.mask).c_str(), owner ? 1 : 0, d.port().c_str()));
    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addNum(r, "steps", double(cfg.steps.size()));
    addNum(r, "first_step", cfg.first_step);
    addBool(r, "auto_advance", cfg.auto_advance);
    addNum(r, "mask", cfg.mask);
    addBool(r, "owner_present", owner);
    addBool(r, "poll_mode", cfg.poll_mode);
    addNum(r, "motion_s", plan.total_s);
    addStr(r, "note", "poll testseq_status; testseq_stop is the hard COM:STOP");
    return r;
}

cJSON* cmdDirection(Args& a) {
    if (!a.keys({"motor", "owner_present", "deg"})) return nullptr;
    Driver& d = driver();
    bool owner = false;
    if (!ownerGate(a, d, "a direction check", owner)) return nullptr;
    DirConfig cfg;
    if (!a.has("motor")) { a.fail("testseq_direction needs motor 0..5"); return nullptr; }
    if (!a.integer("motor", cfg.motor, 0, 5)) return nullptr;
    if (!a.number("deg", cfg.deg)) return nullptr;
    if (!(cfg.deg > 0.0 && cfg.deg <= 2.0)) { a.fail("deg must be above 0 and at most 2"); return nullptr; }
    cfg.operator_present = owner;
    const MaskCheck mc = checkDirectionMotor(cfg.motor, owner);
    if (!mc.ok) { a.fail(mc.why); return nullptr; }

    Request rq;
    rq.kind = Request::Kind::DirectionCheck;
    rq.dir = cfg;
    std::string why;
    if (!d.call(rq, &why)) { a.fail("direction check refused: " + why); return nullptr; }
    hostLog(fmt("Test Sequences: control API started a direction check on motor %d, owner_present=%d", cfg.motor, owner ? 1 : 0));
    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addNum(r, "motor", cfg.motor);
    addNum(r, "deg", cfg.deg);
    addStr(r, "note", "poll testseq_status until direction_pending names the motor, then testseq_direction_answer");
    return r;
}

cJSON* cmdDirectionAnswer(Args& a) {
    if (!a.keys({"motor", "answer"})) return nullptr;
    Driver& d = driver();
    if (!d.connected()) { a.fail("no link is open"); return nullptr; }
    int motor = -1;
    std::string answer;
    if (!a.integer("motor", motor, 0, 5) || !a.string("answer", answer)) return nullptr;
    if (motor < 0) { a.fail("testseq_direction_answer needs motor 0..5"); return nullptr; }
    Request rq;
    rq.kind = Request::Kind::DirectionAnswer;
    rq.motor = motor;
    if (answer == "rose") rq.answer = DirAnswer::Rose;
    else if (answer == "dropped") rq.answer = DirAnswer::Dropped;
    else if (answer == "no_move") rq.answer = DirAnswer::NoMove;
    else { a.fail("answer must be \"rose\", \"dropped\" or \"no_move\": what the arm was seen to do"); return nullptr; }
    const Snapshot sn = d.snapshot(false);
    if (sn.dir_pending != motor) { a.fail(fmt("no direction answer is awaited for motor %d", motor)); return nullptr; }
    std::string why;
    if (!d.call(rq, &why)) { a.fail(why); return nullptr; }
    cJSON* r = cJSON_CreateObject();
    addNum(r, "motor", motor);
    addStr(r, "answer", dirAnswerName(rq.answer));
    return r;
}

cJSON* cmdRecover(Args& a) {
    if (!a.keys({"plan", "owner_present", "mask"})) return nullptr;
    Driver& d = driver();
    bool owner = false;
    if (!ownerGate(a, d, "a recovery move", owner)) return nullptr;
    const Snapshot sn = d.snapshot(false);

    Request rq;
    rq.kind = Request::Kind::Recover;
    rq.operator_present = owner;
    rq.mask = sn.recover_mask;
    if (!a.integer("mask", rq.mask, 1, 63)) return nullptr;
    if (cJSON* arr = a.item("plan")) {
        if (!cJSON_IsArray(arr) || cJSON_GetArraySize(arr) < 1 || cJSON_GetArraySize(arr) > 6) {
            a.fail("plan must be an array of 1..6 moves {mask, counts}");
            return nullptr;
        }
        int seen = 0;
        const long long reach = (long long)std::lround(10.0 * kPulsesPerDeg);
        for (cJSON* it = arr->child; it; it = it->next) {
            std::string local;
            Args m(it, local);
            RecoverMove mv;
            long long counts = 0;
            int mask = 0;
            if (!cJSON_IsObject(it) || !m.keys({"mask", "counts"}) || !m.has("mask") || !m.has("counts") ||
                !m.integer("mask", mask, 1, 63) || !m.integer("counts", counts, -reach, reach)) {
                a.fail("plan: each move is {\"mask\":1..63, \"counts\":whole pulses within the 10 deg travel}" +
                       (local.empty() ? std::string() : " (" + local + ")"));
                return nullptr;
            }
            if (seen & mask) { a.fail("plan: a motor appears in two moves"); return nullptr; }
            seen |= mask;
            mv.mask = mask;
            mv.counts = long(counts);
            mv.estimated = false;
            rq.plan.push_back(mv);
        }
        if (!a.has("mask")) rq.mask = seen;
    } else if (!sn.recover_needed) {
        a.fail("no recovery is recorded and no plan was given");
        return nullptr;
    }
    std::string why;
    if (!d.call(rq, &why)) { a.fail("recovery refused: " + why); return nullptr; }
    hostLog(fmt("Test Sequences: control API started a recovery move, mask %d, owner_present=%d", rq.mask, owner ? 1 : 0));
    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addNum(r, "mask", rq.mask);
    addBool(r, "recorded_plan", rq.plan.empty());
    addStr(r, "note", "poll testseq_status; when recover.home_confirm_pending is true the owner checks every arm and testseq_declare_home confirms");
    return r;
}

cJSON* cmdDeclareHome(Args& a) {
    if (!a.keys({"mask", "confirm", "owner_present"})) return nullptr;
    Driver& d = driver();
    bool owner = false;
    if (!ownerGate(a, d, "declaring home", owner)) return nullptr;
    bool confirm = false;
    if (!a.boolean("confirm", confirm)) return nullptr;
    if (!confirm) { a.fail("testseq_declare_home needs \"confirm\": true: someone has looked and every arm in the mask is at home"); return nullptr; }
    const Snapshot sn = d.snapshot(false);
    Request rq;
    rq.kind = Request::Kind::DeclareHome;
    rq.confirm = true;
    rq.mask = sn.home_confirm_pending ? sn.home_confirm_mask : 0;
    if (!a.integer("mask", rq.mask, 1, 63)) return nullptr;
    if (rq.mask < 1) { a.fail("testseq_declare_home needs mask (no home confirmation is pending to take it from)"); return nullptr; }
    std::string why;
    if (!d.call(rq, &why)) { a.fail("declare home refused: " + why); return nullptr; }
    hostLog(fmt("Test Sequences: control API declared home for mask %d, owner_present=%d", rq.mask, owner ? 1 : 0));
    cJSON* r = cJSON_CreateObject();
    addBool(r, "started", true);
    addNum(r, "mask", rq.mask);
    return r;
}

cJSON* cmdMonitor(Args& a) {
    if (!a.keys({"on"})) return nullptr;
    Driver& d = driver();
    if (!d.connected()) { a.fail("no link is open: testseq_connect first"); return nullptr; }
    bool on = true;
    if (!a.boolean("on", on)) return nullptr;
    Request rq;
    rq.kind = Request::Kind::Monitor;
    rq.on = on;
    std::string why;
    if (!d.call(rq, &why)) { a.fail(why); return nullptr; }
    cJSON* r = cJSON_CreateObject();
    addBool(r, "monitor", on);
    return r;
}

cJSON* cmdExport(Args& a) {
    if (!a.keys({"folder", "note"})) return nullptr;
    std::string folder, note;
    if (!a.string("folder", folder) || !a.string("note", note)) return nullptr;
    if (folder.empty()) { a.fail("testseq_export needs folder"); return nullptr; }
    State& s = st();
    Driver& d = driver();
    const Snapshot sn = d.snapshot(true);
    const LinkStats ls = d.linkStats();

    ExportData data;
    data.meta.utc = utcNow();
    // Port, fingerprint and the simulated mark come from the results (stampExportLink below).
    data.meta.version_line = sn.version_line;
    data.meta.config_line = sn.config_line;
    data.meta.fixture_line = sn.fixture_line;
    data.meta.mask = sn.results.empty() ? sn.mask : sn.results.back().mask;
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        data.meta.entity = s.machine_name;
        data.meta.tune = s.loaded.have ? s.loaded.opt.tune : Tune();
    }
    data.meta.note = note;
    data.results = sn.results;
    for (int i = 0; i < 6; ++i) data.dir[i] = sn.dir[i];
    d.copySamples(0, data.samples);
    std::vector<LogLine> events;
    d.copyEvents(0, events);
    for (const LogLine& e : events) data.events.push_back(e.text);
    if (data.results.empty() && data.samples.empty() && data.events.empty()) { a.fail("there is nothing to export yet"); return nullptr; }
    // Simulated or not is a fact of each result, not of the link open (or closed) right now.
    LiveLink live;
    if (ls.state != LinkState::Closed) { live.port = ls.port; live.fingerprint = sn.fingerprint; live.sim = ls.sim; }
    const ExportLink from = stampExportLink(data, live);

    const ExportOutcome out = exportRun(folder, data);
    if (!out.ok) { a.fail("export failed: " + out.why); return nullptr; }
    cJSON* r = cJSON_CreateObject();
    addStr(r, "folder", out.folder);
    cJSON* files = cJSON_CreateArray();
    for (const std::string& f : out.files) cJSON_AddItemToArray(files, cJSON_CreateString(f.c_str()));
    cJSON_AddItemToObject(r, "files", files);
    addNum(r, "results", double(data.results.size()));
    addNum(r, "samples", double(data.samples.size()));
    addNum(r, "events", double(data.events.size()));
    addBool(r, "sim", from.sim);
    addBool(r, "mixed_links", from.mixed);
    addBool(r, "link_known", from.known);
    addStr(r, "port", from.port);
    addStr(r, "fingerprint", from.fingerprint);
    addStr(r, "note", data.meta.note);
    return r;
}

cJSON* cmdSim(Args& a) {
    if (!a.keys({"stall_ms", "estop", "fault", "drop_link"})) return nullptr;
    Driver& d = driver();
    if (!d.connected()) { a.fail("no link is open: testseq_connect with port \"sim\" first"); return nullptr; }
    auto sim = d.simTransport();
    if (!d.isSim() || !sim) { a.fail("testseq_sim reaches the simulated board only; this link is a real port and nothing was done"); return nullptr; }
    const int given = int(a.has("stall_ms")) + int(a.has("estop")) + int(a.has("fault")) + int(a.has("drop_link"));
    if (given != 1) { a.fail("testseq_sim takes exactly one of stall_ms, estop, fault, drop_link"); return nullptr; }

    cJSON* r = cJSON_CreateObject();
    addBool(r, "sim", true);
    if (a.has("stall_ms")) {
        double ms = 0.0;
        if (!a.number("stall_ms", ms)) { cJSON_Delete(r); return nullptr; }
        if (!(ms > 0.0) || ms > 10000.0) { a.fail("stall_ms must be above 0 and at most 10000"); cJSON_Delete(r); return nullptr; }
        Request rq;
        rq.kind = Request::Kind::Stall;
        rq.stall_ms = ms;
        rq.allow_real_port = false;
        // Posted, not awaited: the link thread sleeps as soon as it takes the request.
        d.post(rq);
        addNum(r, "stall_ms", ms);
        addStr(r, "note", "the link thread sleeps this long; above the heartbeat limit the simulated board stops by itself");
    } else if (a.has("estop")) {
        bool on = false;
        if (!a.boolean("estop", on)) { cJSON_Delete(r); return nullptr; }
        sim->withBoard([&](r14sim::SimBoard& b) { b.estop = on; });
        addBool(r, "estop", on);
    } else if (a.has("fault")) {
        std::string text;
        if (!a.string("fault", text)) { cJSON_Delete(r); return nullptr; }
        const std::string reason = cleanReason(text, "");
        if (reason.empty() || reason != text) { a.fail("fault must be 1..48 characters of A-Z, a-z, 0-9, _ or -"); cJSON_Delete(r); return nullptr; }
        const char* kept;
        {
            // The board model keeps the pointer: hand it one that lives as long as the process.
            std::lock_guard<std::mutex> lock(st().intern_mutex);
            if (st().interned.size() >= 256 && !st().interned.count(reason)) {
                a.fail("too many different fault texts were injected in this process");
                cJSON_Delete(r);
                return nullptr;
            }
            kept = st().interned.insert(reason).first->c_str();
        }
        sim->injectFault(kept);
        addStr(r, "fault", reason);
    } else {
        bool drop = false;
        if (!a.boolean("drop_link", drop)) { cJSON_Delete(r); return nullptr; }
        if (!drop) { a.fail("drop_link must be true"); cJSON_Delete(r); return nullptr; }
        sim->dropLink();
        addBool(r, "drop_link", true);
        addStr(r, "note", "the simulated link is gone: testseq_disconnect, then testseq_connect again");
    }
    return r;
}

}  // namespace

// ---------------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------------
void apiSetHost(const ApiHost& host) {
    std::lock_guard<std::mutex> lock(st().mutex);
    st().host = host;
}

Driver& apiDriver() { return driver(); }

void apiSetDriver(Driver* d) { st().external.store(d); }

int apiCommandCount() { return kCommandCount; }

const char* apiCommandName(int index) {
    return index >= 0 && index < kCommandCount ? kCommands[index].name : "";
}

bool apiIsCommand(const char* cmd) {
    if (!cmd) return false;
    for (const CommandInfo& c : kCommands) if (!strcmp(c.name, cmd)) return true;
    return false;
}

bool apiIsDirect(const char* cmd) {
    if (!cmd) return false;
    for (const CommandInfo& c : kCommands) if (c.direct && !strcmp(c.name, cmd)) return true;
    return false;
}

cJSON* apiHandle(const char* cmd, cJSON* args, std::string& error) {
    error.clear();
    if (!cmd) { error = "no command"; return nullptr; }
    Args a(args, error);
    cJSON* r = nullptr;
    try {
        if (!strcmp(cmd, "testseq_stop")) r = cmdStop(a, "API_STOP");
        else if (!strcmp(cmd, "testseq_estop")) r = cmdStop(a, "API_ESTOP");
        else if (!strcmp(cmd, "testseq_end")) r = cmdEnd(a);
        else if (!strcmp(cmd, "testseq_status")) r = cmdStatus(a);
        else if (!strcmp(cmd, "testseq_connect")) r = cmdConnect(a);
        else if (!strcmp(cmd, "testseq_disconnect")) r = cmdDisconnect(a);
        else if (!strcmp(cmd, "testseq_presets")) r = cmdPresets(a);
        else if (!strcmp(cmd, "testseq_load")) r = cmdLoad(a);
        else if (!strcmp(cmd, "testseq_lap")) r = cmdLap(a);
        else if (!strcmp(cmd, "testseq_precheck")) r = cmdPrecheck(a);
        else if (!strcmp(cmd, "testseq_preflight")) r = cmdPreflight(a);
        else if (!strcmp(cmd, "testseq_start")) r = cmdStart(a);
        else if (!strcmp(cmd, "testseq_direction")) r = cmdDirection(a);
        else if (!strcmp(cmd, "testseq_direction_answer")) r = cmdDirectionAnswer(a);
        else if (!strcmp(cmd, "testseq_recover")) r = cmdRecover(a);
        else if (!strcmp(cmd, "testseq_declare_home")) r = cmdDeclareHome(a);
        else if (!strcmp(cmd, "testseq_monitor")) r = cmdMonitor(a);
        else if (!strcmp(cmd, "testseq_export")) r = cmdExport(a);
        else if (!strcmp(cmd, "testseq_sim")) r = cmdSim(a);
        else error = "unknown cmd";
    } catch (const std::exception& e) {
        if (r) cJSON_Delete(r);
        r = nullptr;
        error = std::string("exception: ") + e.what();
    } catch (...) {
        r = nullptr;
        error = "exception";
    }
    if (!r && error.empty()) error = "refused";
    if (r && !error.empty()) { cJSON_Delete(r); r = nullptr; }   // a refusal is never half a result
    return r;
}

void apiShutdown() {
    State& s = st();
    s.job.cancel();
    s.job.wait();
    std::unique_ptr<Driver> own;
    {
        std::lock_guard<std::mutex> lock(s.own_mutex);
        own = std::move(s.own);
    }
    if (own) own->disconnect();
}

}  // namespace tseq
