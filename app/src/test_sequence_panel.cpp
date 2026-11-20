// Test Sequences operator panel. See test_sequence_panel.h.

#include "test_sequence_panel.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "imgui.h"
#include "implot.h"
#include "r14_sim_board.h"
#include "test_sequence_driver.h"

namespace tseq {

bool panelAvailable() { return true; }

const char* wizardStepName(int step) {
    static const char* names[kWizardSteps] = {
        "Link and preflight", "Direction check", "Heave ramp-up, motors 0+5",
        "Heave ramp-up, all six", "Lap playback", "Larger / faster or custom"};
    return step >= 0 && step < kWizardSteps ? names[step] : "?";
}

namespace {

const ImVec4 kRed(0.93f, 0.30f, 0.26f, 1.0f);
const ImVec4 kGreen(0.30f, 0.80f, 0.45f, 1.0f);
const ImVec4 kAmber(0.95f, 0.70f, 0.20f, 1.0f);
const ImVec4 kDim(0.60f, 0.62f, 0.66f, 1.0f);
const ImVec4 kHead(0.55f, 0.75f, 0.95f, 1.0f);

std::string sf(const char* fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    return buf;
}

struct Pending { uint64_t id = 0; std::string what; };

enum class RunStage { Idle, Posted, Running, Pause, Confirm };

struct Session {
    PanelInputs in;

    // per-frame copies
    Snapshot  snap;
    LinkStats stats;

    // connect
    bool ports_listed = false;
    std::vector<UsbPort> ports;
    PortMatch match;
    std::string connect_note;

    // requests posted and not answered yet
    std::vector<Pending> pending;
    std::string refusal;

    // lap
    Lap lap;
    bool lap_tried = false;
    std::string lap_loaded_path;      // path the Lap was loaded from
    std::vector<double> slice_starts;

    // pre-check
    PlanJob job;
    bool job_started = false;
    std::string job_sig;              // inputs the running / last job was started with
    bool have_plan = false;
    SequencePlan plan;
    std::string plan_sig;
    bool plan_current = false;        // as of the last draw / action
    std::string build_why;            // why the step list could not be made

    // run (the panel advances the sequence one step at a time)
    bool     run_active = false;
    RunStage stage = RunStage::Idle;
    int      run_step = 0;
    uint64_t run_rq = 0;
    size_t   run_results_before = 0;
    double   run_mark = 0.0;
    bool     run_seen_op = false;
    bool     end_after = false;
    int      cursor = 0;              // row the next Start runs
    int      last_ran = -1;
    std::string note;

    // live
    uint64_t sample_gen = 0;
    std::vector<Sample> samples;
    std::vector<double> px, pcmd, ppos, ppad, pperr;
    size_t   plot_built = 0;
    int      plot_step = -1;
    uint64_t event_next = 0;
    std::vector<LogLine> events;

    // wizard
    int applied_step = -1;

    std::string export_note;
    bool want_home_popup = false;
    int  home_popup_mask = 1;
    std::function<void(const std::string&)> log;
};

Session& S() {
    static Session s;
    return s;
}

void logLine(const std::string& text) {
    if (S().log) S().log(text);
}

bool opActive() { return S().snap.op != Op::None; }
bool busy() { return opActive() || S().run_active; }

uint64_t postRequest(Driver& d, const Request& rq, const std::string& what) {
    const uint64_t id = d.post(rq);
    S().pending.push_back({id, what});
    S().refusal.clear();
    return id;
}

void endRun(const std::string& note) {
    Session& s = S();
    s.run_active = false;
    s.stage = RunStage::Idle;
    s.end_after = false;
    s.note = note;
    if (!note.empty()) logLine("testseq panel: " + note);
}

// Red Stop and Esc: COM:STOP now, and the panel starts nothing further.
void hardStop(Driver& d, const char* from) {
    const bool sent = d.emergencyStop("OPERATOR_STOP");
    endRun(sf("STOP (%s): %s", from, sent ? "COM:STOP sent" : "no open link, nothing sent"));
}

// A step may be followed by the next one only after a pass with nothing to explain.
bool stepClean(const StepResult& r, std::string& why) {
    if (r.verdict != Verdict::Pass) {
        why = sf("verdict %s", verdictName(r.verdict));
        if (!r.reason.empty()) why += ": " + r.reason;
        return false;
    }
    if (!r.residual_valid) { why = "no pad residual was measured"; return false; }
    if (r.pad_residual != 0) { why = sf("pad residual %ld", r.pad_residual); return false; }
    if (r.pose_clamp != 0 || r.pose_sat != 0 || r.pose_lim != 0) {
        why = sf("firmware clamp %ld sat %ld lim %ld", r.pose_clamp, r.pose_sat, r.pose_lim);
        return false;
    }
    if (r.not_clean) { why = "marked not clean"; return false; }
    if (r.count_untrusted) { why = "count not trusted (phase frame)"; return false; }
    return true;
}

// ---------------------------------------------------------------------------------
// Step list from the inputs
// ---------------------------------------------------------------------------------
bool parseLadder(const char* text, std::vector<double>& out, std::string& why) {
    out.clear();
    const char* p = text;
    while (*p) {
        while (*p == ' ' || *p == ',' || *p == ';' || *p == '/') ++p;
        if (!*p) break;
        char* end = nullptr;
        const double v = strtod(p, &end);
        if (end == p) { why = "the ladder is a list of angles in deg, for example 2, 4, 6, 8"; return false; }
        out.push_back(v);
        p = end;
    }
    return checkLadderLimits(out, why);
}

std::string lapPath() {
    const PanelInputs& in = S().in;
    return in.lap_path[0] ? std::string(in.lap_path) : findDefaultLap();
}

// Loads the lap when the path changed. Cheap after the first call.
void ensureLap() {
    Session& s = S();
    const std::string path = lapPath();
    if (s.lap_tried && path == s.lap_loaded_path) return;
    s.lap_tried = true;
    s.lap_loaded_path = path;
    if (path.empty()) {
        s.lap = Lap();
        s.lap.why = std::string("the default lap file was not found (") + kDefaultLapRelPath + ")";
    } else {
        s.lap = loadLap(path);
    }
    s.slice_starts = s.lap.ok ? lapSliceStarts(s.lap.duration_s, kLapSliceS) : std::vector<double>();
    s.in.slice_on.assign(s.slice_starts.size(), false);
    if (!s.in.slice_on.empty()) s.in.slice_on[0] = true;
}

bool isLapSource(PanelSource src) { return src == PanelSource::LapLadder || src == PanelSource::LapSlices; }

bool buildSpecs(std::vector<StepSpec>& specs, Tune& tune, std::string& why) {
    Session& s = S();
    const PanelInputs& in = s.in;
    specs.clear();
    why.clear();
    switch (in.source) {
    case PanelSource::HeaveRampUp:  return presetSpecs("heave_rampup", "", specs, tune, why);
    case PanelSource::LargerFaster: return presetSpecs("larger_faster", "", specs, tune, why);
    case PanelSource::CustomSine:
        tune = Tune();
        if (in.sine.empty()) { why = "the table has no rows"; return false; }
        for (const PanelSineRow& r : in.sine) specs.push_back(sineSpec(r.amp_deg, r.hz, r.hold_s, r.lead));
        return true;
    case PanelSource::LapLadder:
    case PanelSource::LapSlices: {
        ensureLap();
        if (!s.lap.ok) { why = s.lap.why.empty() ? "no lap file is loaded" : s.lap.why; return false; }
        tune = tuneLapAsProven();
        if (in.source == PanelSource::LapLadder) {
            std::vector<double> limits;
            if (!parseLadder(in.ladder, limits, why)) return false;
            if (!(in.duration_s >= kLapMinS) || in.duration_s > kBakedMaxS) {
                why = sf("slice length must be %.0f..%.0f s", kLapMinS, kBakedMaxS);
                return false;
            }
            specs = lapLadderSpecs(s.lap.path, in.most_active, in.start_s, in.duration_s, limits, &why);
            return !specs.empty();
        }
        if (!(in.limit_deg > 0.0) || in.limit_deg > kLapLimitMaxDeg) {
            why = sf("limit must be above 0 and at most %.1f deg", kLapLimitMaxDeg);
            return false;
        }
        for (size_t i = 0; i < s.slice_starts.size() && i < in.slice_on.size(); ++i)
            if (in.slice_on[i]) specs.push_back(bakedSpec(s.lap.path, s.slice_starts[i], kLapSliceS, in.limit_deg));
        if (specs.empty()) { why = "no slice is selected"; return false; }
        return true;
    }
    }
    why = "unknown source";
    return false;
}

// Everything the pre-check depends on. A plan is usable only while this is unchanged.
std::string signature(const PanelHost& host) {
    const PanelInputs& in = S().in;
    std::string sig = sf("src%d mask%d ent%d", (int)in.source, panelMask(), host.entity_id);
    switch (in.source) {
    case PanelSource::LapLadder:
        sig += sf(" lap[%s] ma%d st%.3f du%.3f lad[%s]", lapPath().c_str(), in.most_active ? 1 : 0,
                  in.most_active ? 0.0 : in.start_s, in.duration_s, in.ladder);
        break;
    case PanelSource::LapSlices:
        sig += sf(" lap[%s] lim%.4f sl", lapPath().c_str(), in.limit_deg);
        for (bool on : in.slice_on) sig += on ? '1' : '0';
        break;
    case PanelSource::CustomSine:
        for (const PanelSineRow& r : in.sine) sig += sf(" (%.4f %.4f %.3f %d)", r.amp_deg, r.hz, r.hold_s, r.lead ? 1 : 0);
        break;
    default: break;
    }
    // The machine: the counts of one fixed pose and the 100 % ranges.
    const double pose[6] = {3000.0, -2000.0, 5000.0, 20000.0, -15000.0, 10000.0};
    double c[6] = {0, 0, 0, 0, 0, 0};
    if (auto ik = simBoardIk(host.machine.geometry)) ik(pose, c);
    sig += sf(" ik[%.0f %.0f %.0f %.0f %.0f %.0f]", c[0], c[1], c[2], c[3], c[4], c[5]);
    for (int i = 0; i < 6; ++i) sig += sf(" %.5g", (double)host.machine.axis_scales.scale[i]);
    return sig;
}

bool planCurrent(const PanelHost& host) {
    Session& s = S();
    s.plan_current = s.have_plan && s.plan_sig == signature(host);
    return s.plan_current;
}

bool startPrecheck(const PanelHost& host, std::string* why) {
    Session& s = S();
    if (s.run_active) { if (why) *why = "a sequence is running"; return false; }
    if (s.job.running()) { if (why) *why = "a pre-check is running"; return false; }
    std::vector<StepSpec> specs;
    BuildOptions opt;
    opt.mask = panelMask();
    opt.pause_s = s.in.pause_s;
    opt.auto_advance = false;
    if (opt.mask < 1) { s.build_why = "no motor is selected"; if (why) *why = s.build_why; return false; }
    if (!buildSpecs(specs, opt.tune, s.build_why)) { if (why) *why = s.build_why; return false; }
    s.build_why.clear();
    s.have_plan = false;
    s.job_sig = signature(host);
    if (!s.job.start(specs, host.machine, opt)) { if (why) *why = "the pre-check worker is busy"; return false; }
    s.job_started = true;
    return true;
}

// ---------------------------------------------------------------------------------
// Requests
// ---------------------------------------------------------------------------------
bool doConnect(const PanelHost& host, const std::string& port, std::string* why) {
    Session& s = S();
    if (!host.driver) { if (why) *why = "no link driver"; return false; }
    Driver& d = *host.driver;
    if (d.connected()) { if (why) *why = "a link is open: disconnect first"; return false; }
    if (!host.real_ports_allowed && port != "sim") {
        s.connect_note = "connect refused: documentation mode opens only the simulated board (sim)";
        if (why) *why = s.connect_note;
        return false;
    }
    ConnectOptions opt;
    opt.port = port;
    opt.expected_fingerprint = kBoardFingerprint;
    opt.port_in_use = host.port_in_use;
    std::string w;
    if (!d.connect(opt, &w)) {
        s.connect_note = "connect refused: " + w;
        logLine("testseq panel: " + s.connect_note);
        if (why) *why = w;
        return false;
    }
    if (auto sim = d.simTransport()) {
        // The simulated board answers COM:IK? and COM:POSE with the entity's geometry.
        auto ik = simBoardIk(host.machine.geometry);
        sim->withBoard([&](r14sim::SimBoard& b) { b.ik = ik; return 0; });
    }
    s.connect_note = "connected to " + port + (d.isSim() ? " (simulated board, nothing moves)" : "");
    logLine("testseq panel: " + s.connect_note);
    s.cursor = 0;
    s.last_ran = -1;
    return true;
}

void doDisconnect(Driver& d) {
    endRun("");
    d.disconnect();
    S().connect_note = "link closed";
    logLine("testseq panel: link closed");
}

void doPreflight(Driver& d) {
    Request rq;
    rq.kind = Request::Kind::Preflight;
    rq.cfg.mask = std::max(1, panelMask());
    rq.cfg.operator_present = S().in.operator_present;
    rq.cfg.expected_fingerprint = kBoardFingerprint;
    postRequest(d, rq, "preflight");
}

void startStep(Driver& d, int index) {
    Session& s = S();
    Request rq;
    rq.kind = Request::Kind::Sequence;
    rq.cfg = s.plan.config;
    rq.cfg.operator_present = s.in.operator_present;
    rq.cfg.first_step = index;
    rq.cfg.auto_advance = false;      // the panel starts the next step itself
    s.run_active = true;
    s.stage = RunStage::Posted;
    s.run_step = index;
    s.last_ran = index;
    s.run_results_before = s.snap.results.size();
    s.run_seen_op = false;
    s.run_mark = d.now();
    s.note = sf("step %d of %d requested", index + 1, (int)s.plan.config.steps.size());
    s.run_rq = postRequest(d, rq, sf("step %d", index + 1));
}

// Why Start is not possible now; empty when it is.
std::string startBlock(const PanelHost& host) {
    const Session& s = S();
    if (!host.driver || host.driver->state() != LinkState::Open) return "no open link";
    if (s.job.running()) return "the pre-check is running";
    if (!s.have_plan) return "run the pre-check first";
    if (s.plan_sig != signature(host)) return "the inputs changed: run the pre-check again";
    if (!s.plan.ok) return "the pre-check failed: " + s.plan.why;
    if (s.run_active || opActive()) return "an operation is running";
    if (s.snap.recover_needed) return "the last run stopped away from home: recover or declare home first";
    if (s.snap.home_confirm_pending) return "confirm home (declare home) first";
    const MaskCheck m = checkSequenceMask(panelMask(), s.in.operator_present);
    if (!m.ok) return m.why;
    if (s.cursor < 0 || s.cursor >= (int)s.plan.config.steps.size()) return "the start row is outside the sequence";
    return "";
}

void doRecover(Driver& d) {
    Request rq;
    rq.kind = Request::Kind::Recover;
    rq.mask = S().snap.recover_mask;
    rq.operator_present = S().in.operator_present;   // empty plan: the recorded one
    postRequest(d, rq, "recover");
}

void doDeclareHome(Driver& d, int mask) {
    Request rq;
    rq.kind = Request::Kind::DeclareHome;
    rq.mask = mask;
    rq.confirm = true;                // only reached from the confirm dialog (or the test hook)
    postRequest(d, rq, "declare home");
}

void doExport(const PanelHost& host) {
    Session& s = S();
    if (!host.driver) return;
    Driver& d = *host.driver;
    ExportData data;
    data.meta.entity = host.entity_name;
    data.meta.version_line = s.snap.version_line;
    data.meta.config_line = s.snap.config_line;
    data.meta.fixture_line = s.snap.fixture_line;
    data.meta.mask = s.snap.mask;
    data.meta.tune = s.plan.config.tune;
    data.results = s.snap.results;
    for (int i = 0; i < 6; ++i) data.dir[i] = s.snap.dir[i];
    d.copySamples(0, data.samples);
    std::vector<LogLine> ev;
    d.copyEvents(0, ev);
    for (const LogLine& l : ev) data.events.push_back(l.text);
    // Simulated or not is a fact of each result, not of the link open (or closed) right now.
    LiveLink live;
    if (d.connected()) { live.port = d.port(); live.fingerprint = s.snap.fingerprint; live.sim = d.isSim(); }
    const ExportLink from = stampExportLink(data, live);
    const ExportOutcome out = exportRun(s.in.export_folder[0] ? s.in.export_folder : "testseq_runs", data);
    s.export_note = out.ok ? sf("exported %d file(s) to %s", (int)out.files.size(), out.folder.c_str())
                           : "export failed: " + out.why;
    if (out.ok && from.sim) s.export_note += " (SIMULATED BOARD: not a hardware result)";
    if (out.ok && from.mixed) s.export_note += " (steps from more than one link)";
    logLine("testseq panel: " + s.export_note);
}

// ---------------------------------------------------------------------------------
// Drawing helpers
// ---------------------------------------------------------------------------------
bool colorButton(const char* label, const ImVec4& c, const ImVec2& size = ImVec2(0, 0)) {
    ImGui::PushStyleColor(ImGuiCol_Button, c);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(std::min(1.0f, c.x + 0.10f), std::min(1.0f, c.y + 0.10f), std::min(1.0f, c.z + 0.10f), 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(c.x * 0.8f, c.y * 0.8f, c.z * 0.8f, 1.0f));
    const bool hit = ImGui::Button(label, size);
    ImGui::PopStyleColor(3);
    return hit;
}

void section(const char* title) {
    ImGui::Spacing();
    ImGui::TextColored(kHead, "%s", title);
    ImGui::Separator();
}

void bar() {
    ImGui::SameLine();
    ImGui::TextColored(kDim, "|");
    ImGui::SameLine();
}

void drawTopStrip(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) { ImGui::TextColored(kRed, "No link driver: the Test Sequences panel is not available."); return; }

    // Always there, always enabled.
    if (colorButton("STOP   (Esc)", ImVec4(0.78f, 0.10f, 0.10f, 1.0f), ImVec2(-1, 42))) hardStop(*d, "Stop button");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Hard stop: COM:STOP is written to the board at once.\n"
                          "Esc does the same while an operation is active.\n"
                          "Freeze-on-stop firmware holds the arms where they are.");

    const Snapshot& sn = s.snap;
    const LinkStats& st = s.stats;
    const LinkState ls = d->state();
    ImGui::TextColored(ls == LinkState::Open ? kGreen : ls == LinkState::Lost ? kRed : kDim, "Link: %s", linkStateName(ls));
    if (ls != LinkState::Closed) {
        ImGui::SameLine();
        ImGui::Text("%s%s", st.port.c_str(), st.sim ? " (simulated board)" : "");
        bar();
        if (sn.fingerprint.empty()) ImGui::TextColored(kDim, "board not identified (run the preflight)");
        else ImGui::Text("board %s", sn.fingerprint.c_str());
        bar();
        if (!sn.caps.valid) ImGui::TextColored(kDim, "COM_CONFIG not read");
        else ImGui::Text("COM_CONFIG rev %d, %s", sn.caps.rev, sn.caps.legacy() ? "freeze-on-stop firmware" : "ramp firmware");

        if (!sn.eng_mode.valid) ImGui::TextColored(kDim, "Engine: mode not read");
        else if (sn.eng_mode.mode == 1) ImGui::Text("Engine: poll (entry %d)", sn.eng_mode.entry);
        else if (sn.eng_mode.mode == 0) ImGui::Text("Engine: interrupt");
        else ImGui::TextColored(kRed, "Engine: unknown mode %d", sn.eng_mode.mode);
        bar();
        if (sn.status.valid) {
            const char* name = stateName(sn.status.state);
            const bool unknown = !name || !*name || name[0] == '?';
            if (unknown) ImGui::TextColored(kRed, "State: UNKNOWN (%d)", sn.status.state);
            else ImGui::Text("State: %s (%d)", name, sn.status.state);
            bar();
            ImGui::TextColored(sn.status.raw_estop ? kRed : kGreen, "E-stop input: %s", sn.status.raw_estop ? "OPEN" : "closed");
        } else {
            ImGui::TextColored(kDim, "State: no COM:STATUS yet");
        }
        if (!sn.last_stop_reason.empty()) {
            bar();
            ImGui::TextColored(kAmber, "Last stop: %s", sn.last_stop_reason.c_str());
        }

        // Heartbeat margin: the firmware stops the board when no command arrives for 250 ms.
        const double lim = st.heartbeat_limit_ms > 0 ? st.heartbeat_limit_ms : kHeartbeatLimitMs;
        const double worst = st.recent_send_max_ms;
        const float frac = (float)std::min(1.0, worst / lim);
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, frac < 0.4f ? kGreen : frac < 0.7f ? kAmber : kRed);
        const std::string over = worst > 0.0 ? sf("worst command gap, last 2 s: %.1f ms of %.0f ms", worst, lim)
                                             : sf("no armed command stream (heartbeat limit %.0f ms)", lim);
        ImGui::ProgressBar(frac, ImVec2(-1, 0), over.c_str());
        ImGui::PopStyleColor();
        ImGui::TextColored(kDim, "Send gap this run: p99 %.1f ms, max %.1f ms, late %llu of %llu", st.send.p99_ms, st.send.max_ms,
                           (unsigned long long)st.send.late, (unsigned long long)st.send.n);
        bar();
        if (st.status_age_s > 1e6) ImGui::TextColored(kDim, "status age: none");
        else ImGui::TextColored(st.status_age_s > 0.5 && opActive() ? kRed : kDim, "status age %.2f s", st.status_age_s);
    }
    if (!s.refusal.empty()) ImGui::TextColored(kRed, "Refused: %s", s.refusal.c_str());
}

void drawRecoverBanner(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    const Snapshot& sn = s.snap;
    if (!d || (!sn.recover_needed && !sn.home_confirm_pending)) return;
    ImGui::Spacing();
    if (sn.recover_needed) {
        ImGui::TextColored(kRed, "STOPPED AWAY FROM HOME: %s", sn.last_stop_reason.empty() ? "(no reason recorded)" : sn.last_stop_reason.c_str());
        ImGui::TextWrapped("Start is disabled until the arms are back at home. The counts below are where the app believes each "
                           "arm stopped (read from the board where it could be, otherwise estimated from the last command).");
        if (!sn.recover_note.empty()) ImGui::TextWrapped("%s", sn.recover_note.c_str());
        long counts[6] = {0, 0, 0, 0, 0, 0};
        bool est[6] = {false, false, false, false, false, false};
        for (const RecoverMove& m : sn.recover_plan)
            for (int i = 0; i < 6; ++i)
                if (m.mask & (1 << i)) { counts[i] = m.counts; est[i] = m.estimated; }
        if (ImGui::BeginTable("##recover", 7, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("");
            for (int i = 0; i < 6; ++i) ImGui::TableSetupColumn(sf("Motor %d", i).c_str());
            ImGui::TableHeadersRow();
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted("counts from home");
            for (int i = 0; i < 6; ++i) {
                ImGui::TableNextColumn();
                if (!(sn.recover_mask & (1 << i))) ImGui::TextColored(kDim, "-");
                else if (est[i]) ImGui::TextColored(kAmber, "%+ld est.", counts[i]);
                else ImGui::Text("%+ld", counts[i]);
            }
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted("arm angle");
            for (int i = 0; i < 6; ++i) {
                ImGui::TableNextColumn();
                if (!(sn.recover_mask & (1 << i))) ImGui::TextColored(kDim, "-");
                else ImGui::Text("%+.2f deg", counts[i] / kPulsesPerDeg);
            }
            ImGui::EndTable();
        }
        const bool need_op = sn.recover_mask != 1 && !s.in.operator_present;
        ImGui::Checkbox("Operator at the machine##rec", &s.in.operator_present);
        ImGui::BeginDisabled(need_op || busy() || sn.recover_plan.empty());
        if (ImGui::Button("Recover: drive back by these counts")) doRecover(*d);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("Slow move back to the recorded reference, then you confirm home.\n"
                              "Needs \"Operator at the machine\" for anything beyond motor 0.");
        ImGui::SameLine();
        ImGui::BeginDisabled(busy());
        if (ImGui::Button("Arms levelled by hand: declare home...")) { s.want_home_popup = true; s.home_popup_mask = sn.recover_mask; }
        ImGui::EndDisabled();
    } else {
        ImGui::TextColored(kAmber, "RECOVERY MOVE DONE: check that every arm is level at home, then declare home.");
        ImGui::BeginDisabled(busy());
        if (ImGui::Button("Declare home...")) { s.want_home_popup = true; s.home_popup_mask = sn.home_confirm_mask; }
        ImGui::EndDisabled();
    }
    ImGui::Separator();
}

void drawHomePopup(const PanelHost& host) {
    Session& s = S();
    if (s.want_home_popup) { ImGui::OpenPopup("Declare home?##tseq"); s.want_home_popup = false; }
    if (ImGui::BeginPopupModal("Declare home?##tseq", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Motors: %s (mask %d)", maskText(s.home_popup_mask).c_str(), s.home_popup_mask);
        ImGui::TextUnformatted("This tells the board that every one of these arms is at home NOW.");
        ImGui::TextUnformatted("The count reference is set to zero where the arms are. Nothing moves.");
        ImGui::TextColored(kAmber, "Only confirm after you have looked at the arms.");
        ImGui::Spacing();
        if (colorButton("Yes, every arm is at home", ImVec4(0.15f, 0.55f, 0.35f, 1.0f))) {
            if (host.driver) doDeclareHome(*host.driver, s.home_popup_mask);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void drawConnect(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) return;
    section("Link");
    if (!s.ports_listed) {
        s.ports_listed = true;
        s.ports = listUsbPorts();
        s.match = matchBoardPort(s.ports);
        if (!s.in.port[0] && s.match.found) snprintf(s.in.port, sizeof(s.in.port), "%s", s.match.port.c_str());
        if (!s.in.port[0]) snprintf(s.in.port, sizeof(s.in.port), "sim");
    }
    const bool open = d->connected();
    ImGui::BeginDisabled(open);
    ImGui::SetNextItemWidth(120);
    ImGui::InputText("Port", s.in.port, sizeof(s.in.port));
    ImGui::SameLine();
    if (ImGui::SmallButton("sim")) snprintf(s.in.port, sizeof(s.in.port), "sim");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The simulated board: every screen works, nothing moves.");
    ImGui::SameLine();
    ImGui::BeginDisabled(!s.match.found);
    if (ImGui::SmallButton("matched board")) snprintf(s.in.port, sizeof(s.in.port), "%s", s.match.port.c_str());
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::SmallButton("Rescan")) s.ports_listed = false;
    ImGui::EndDisabled();
    if (s.match.found) ImGui::TextColored(kGreen, "Bench board found by USB identity on %s", s.match.port.c_str());
    else ImGui::TextColored(kDim, "Bench board not found by USB identity%s%s", s.match.why.empty() ? "" : ": ", s.match.why.c_str());
    const bool held = s.in.port[0] && host.port_in_use && host.port_in_use(s.in.port);
    if (!open && held)
        ImGui::TextColored(kAmber, "%s is held by an entity's HIL link. Disconnect it there (I/O tab) first.", s.in.port);
    // A port kept for Test Sequences after the link closed (a recovery or a home
    // confirmation is pending on it): the entity's HIL Auto-connect leaves it alone.
    const std::string reserved = open ? std::string() : d->reservedPort();
    if (!reserved.empty()) {
        ImGui::TextColored(kAmber, "%s is reserved for Test Sequences (recovery or home confirmation pending): "
                                   "HIL Auto-connect will not take it.", reserved.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton("Release")) {
            d->releaseReservation();
            logLine("testseq panel: reservation of " + reserved + " released by the operator");
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Gives the port back to the entity's HIL link. The stored recovery plan is kept:\n"
                              "connect here again to finish the recovery.");
    }
    if (!open) {
        ImGui::BeginDisabled(!s.in.port[0] || held);
        if (colorButton("Connect", ImVec4(0.15f, 0.55f, 0.35f, 1.0f), ImVec2(140, 0))) doConnect(host, s.in.port, nullptr);
        ImGui::EndDisabled();
    } else {
        ImGui::BeginDisabled(busy());
        if (ImGui::Button("Disconnect", ImVec2(140, 0))) doDisconnect(*d);
        ImGui::EndDisabled();
        if (busy()) { ImGui::SameLine(); ImGui::TextColored(kDim, "(stop the operation first)"); }
    }
    if (!s.connect_note.empty()) { ImGui::SameLine(); ImGui::TextColored(kDim, "%s", s.connect_note.c_str()); }
}

void drawMaskRow() {
    Session& s = S();
    ImGui::BeginDisabled(s.run_active);
    ImGui::TextUnformatted("Motors:");
    for (int i = 0; i < 6; ++i) {
        ImGui::SameLine();
        ImGui::Checkbox(sf("%d##motor", i).c_str(), &s.in.motor[i]);
    }
    auto preset = [&](const char* label, int mask) {
        ImGui::SameLine();
        if (ImGui::SmallButton(label)) for (int i = 0; i < 6; ++i) s.in.motor[i] = ((mask >> i) & 1) != 0;
    };
    preset("motor 0", 1);
    preset("0+5", 33);
    preset("all six", 63);
    ImGui::EndDisabled();
    const int mask = panelMask();
    ImGui::Checkbox("Operator at the machine", &s.in.operator_present);
    ImGui::SameLine();
    if (mask == 0) ImGui::TextColored(kRed, "no motor is selected");
    else if (mask != 1 && !s.in.operator_present) ImGui::TextColored(kRed, "required: %s is beyond motor 0", maskText(mask).c_str());
    else ImGui::TextColored(kDim, "mask %d (%s)", mask, maskText(mask).c_str());
}

void drawPreflight(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) return;
    section("Preflight");
    const Snapshot& sn = s.snap;
    ImGui::BeginDisabled(d->state() != LinkState::Open || busy());
    if (ImGui::Button("Run preflight", ImVec2(140, 0))) doPreflight(*d);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (sn.op == Op::Preflight) ImGui::TextColored(kAmber, "running: %s", phaseName(sn.phase));
    else if (!sn.preflight_done) ImGui::TextColored(kDim, "not run on this link yet (every Start runs it again)");
    else ImGui::TextColored(sn.preflight_ok ? kGreen : kRed, "%s", sn.preflight_ok ? "PASSED" : "FAILED");
    if (!sn.checks.empty() && ImGui::BeginTable("##pf", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn("Check");
        ImGui::TableSetupColumn("Result");
        ImGui::TableSetupColumn("Detail", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();
        for (const Check& c : sn.checks) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(c.name.c_str());
            ImGui::TableNextColumn(); ImGui::TextColored(c.ok ? kGreen : kRed, "%s", c.ok ? "ok" : "FAIL");
            ImGui::TableNextColumn(); ImGui::TextWrapped("%s", c.detail.c_str());
        }
        ImGui::EndTable();
    }
    if (!sn.version_line.empty()) ImGui::TextColored(kDim, "%s", sn.version_line.c_str());
    if (!sn.fixture_line.empty()) ImGui::TextColored(kDim, "%s", sn.fixture_line.c_str());

    ImGui::Spacing();
    ImGui::BeginDisabled(d->state() != LinkState::Open || busy() || panelMask() == 0);
    if (ImGui::Button("Arms levelled by hand: declare home...##pf")) { s.want_home_popup = true; s.home_popup_mask = panelMask(); }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("For the selected motors (%s). Use after levelling the arms by hand:\n"
                          "sets the count reference to zero where the arms are. Nothing moves.", maskText(panelMask()).c_str());
}

void drawDirection(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) return;
    section("Direction check");
    ImGui::TextWrapped("One motor at a time makes a small move up and back. Watch the arm and answer. "
                       "Motors 1 to 5 need \"Operator at the machine\".");
    const Snapshot& sn = s.snap;
    ImGui::Checkbox("Operator at the machine##dir", &s.in.operator_present);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(90);
    ImGui::InputDouble("move (deg)", &s.in.dir_deg, 0.0, 0.0, "%.1f");
    s.in.dir_deg = std::max(0.1, std::min(kDirCheckMaxDeg, s.in.dir_deg));
    const bool can = d->state() == LinkState::Open && !busy() && !sn.recover_needed && !sn.home_confirm_pending;
    if (ImGui::BeginTable("##dir", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn("Motor");
        ImGui::TableSetupColumn("Move");
        ImGui::TableSetupColumn("Board");
        ImGui::TableSetupColumn("Your answer");
        ImGui::TableSetupColumn("Note", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();
        for (int m = 0; m < 6; ++m) {
            const DirResult& r = sn.dir[m];
            ImGui::PushID(m);
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::Text("%d", m);
            ImGui::TableNextColumn();
            ImGui::BeginDisabled(!can || (m != 0 && !s.in.operator_present));
            if (ImGui::SmallButton("Bump up")) {
                Request rq;
                rq.kind = Request::Kind::DirectionCheck;
                rq.dir.motor = m;
                rq.dir.deg = s.in.dir_deg;
                rq.dir.operator_present = s.in.operator_present;
                postRequest(*d, rq, sf("direction check motor %d", m));
            }
            ImGui::EndDisabled();
            ImGui::TableNextColumn();
            if (sn.op == Op::DirectionCheck && sn.mask == (1 << m)) ImGui::TextColored(kAmber, "%s", phaseName(sn.phase));
            else if (r.counts == 0) ImGui::TextColored(kDim, "-");
            else if (r.moved) ImGui::TextColored(kGreen, "moved, peak %ld", r.peak);
            else ImGui::TextColored(kRed, "did not complete (peak %ld)", r.peak);
            ImGui::TableNextColumn();
            if (sn.dir_pending == m) {
                auto answer = [&](const char* label, DirAnswer a) {
                    if (ImGui::SmallButton(label)) {
                        Request rq;
                        rq.kind = Request::Kind::DirectionAnswer;
                        rq.motor = m;
                        rq.answer = a;
                        postRequest(*d, rq, "direction answer");
                    }
                };
                answer("Rose", DirAnswer::Rose);
                ImGui::SameLine();
                answer("Dropped", DirAnswer::Dropped);
                ImGui::SameLine();
                answer("Did not move", DirAnswer::NoMove);
            } else if (r.answer == DirAnswer::Unknown) {
                ImGui::TextColored(kDim, "-");
            } else {
                ImGui::TextColored(r.answer == DirAnswer::Rose ? kGreen : kRed, "%s", dirAnswerName(r.answer));
            }
            ImGui::TableNextColumn(); ImGui::TextWrapped("%s", r.note.c_str());
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
}

// `allowed` is a bit set of PanelSource values the caller offers.
void drawSequenceSetup(unsigned allowed) {
    Session& s = S();
    PanelInputs& in = s.in;
    section("Sequence");
    ImGui::BeginDisabled(s.run_active);

    static const char* names[] = {"Lap amplitude ladder", "Lap slices", "Heave ramp-up", "Larger / faster", "Custom sine table"};
    if (!(allowed & (1u << (int)in.source)) && !s.run_active)
        for (int i = 0; i < 5; ++i) if (allowed & (1u << i)) { in.source = (PanelSource)i; break; }
    int shown = 0;
    for (int i = 0; i < 5; ++i) {
        if (!(allowed & (1u << i))) continue;
        if (shown++) ImGui::SameLine();
        if (ImGui::RadioButton(names[i], (int)in.source == i)) in.source = (PanelSource)i;
    }

    if (isLapSource(in.source)) {
        ensureLap();
        ImGui::SetNextItemWidth(-140);
        ImGui::InputTextWithHint("Lap file", "(default lap)", in.lap_path, sizeof(in.lap_path));
        if (s.lap.ok) {
            ImGui::TextColored(kDim, "%s: %.1f s, %d frames at %.0f Hz%s; most active %.0f s start at %.1f s", s.lap.file.name.c_str(),
                               s.lap.duration_s, (int)s.lap.file.frames(), (double)s.lap.file.rate_hz, s.lap.crc_ok ? "" : " (CRC BAD)",
                               kLapMostActiveS, s.lap.most_active_start_s);
            ImGui::TextColored(kDim, "Profile \"Lap as proven\": raw lap percentages (no cueing), lead off, interval 15 ms, stream 10 ms.");
        } else {
            ImGui::TextColored(kRed, "%s", s.lap.why.c_str());
        }
        if (in.source == PanelSource::LapLadder) {
            ImGui::Checkbox("Most active window", &in.most_active);
            ImGui::SameLine();
            if (ImGui::SmallButton("Most active 30 s")) { in.most_active = true; in.duration_s = kLapMostActiveS; }
            ImGui::BeginDisabled(in.most_active);
            ImGui::SetNextItemWidth(110);
            ImGui::InputDouble("start (s)", &in.start_s, 1.0, 10.0, "%.1f");
            ImGui::EndDisabled();
            ImGui::SameLine();
            ImGui::SetNextItemWidth(110);
            ImGui::InputDouble("length (s)", &in.duration_s, 1.0, 10.0, "%.1f");
            in.duration_s = std::max(kLapMinS, std::min(kBakedMaxS, in.duration_s));
            in.start_s = std::max(0.0, in.start_s);
            if (s.lap.ok) in.start_s = std::min(in.start_s, std::max(0.0, s.lap.duration_s - in.duration_s));
            if (!s.slice_starts.empty()) {
                ImGui::TextUnformatted("Lap slices (60 s) from:");
                for (double st : s.slice_starts) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton(sf("%.0f##sl", st).c_str())) { in.most_active = false; in.start_s = st; in.duration_s = kLapSliceS; }
                }
            }
            ImGui::SetNextItemWidth(180);
            ImGui::InputText("limit ladder (deg)", in.ladder, sizeof(in.ladder));
            std::vector<double> limits;
            std::string why;
            if (!parseLadder(in.ladder, limits, why)) ImGui::TextColored(kRed, "%s", why.c_str());
            else ImGui::TextColored(kDim, "%d step(s): the same slice at each arm angle limit (max %.1f deg). One value = one run.", (int)limits.size(), kLapLimitMaxDeg);
        } else {
            ImGui::SetNextItemWidth(110);
            ImGui::InputDouble("arm angle limit (deg)", &in.limit_deg, 0.5, 1.0, "%.1f");
            in.limit_deg = std::max(0.5, std::min(kLapLimitMaxDeg, in.limit_deg));
            ImGui::TextUnformatted("60 s slices starting at (s):");
            for (size_t i = 0; i < s.slice_starts.size() && i < in.slice_on.size(); ++i) {
                bool on = in.slice_on[i];
                ImGui::SameLine();
                if (ImGui::Checkbox(sf("%.0f##slc", s.slice_starts[i]).c_str(), &on)) in.slice_on[i] = on;
            }
            if (ImGui::SmallButton("whole lap")) in.slice_on.assign(in.slice_on.size(), true);
            ImGui::SameLine();
            if (ImGui::SmallButton("none")) in.slice_on.assign(in.slice_on.size(), false);
        }
    } else if (in.source == PanelSource::CustomSine) {
        if (ImGui::BeginTable("##sine", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("Amplitude (deg)");
            ImGui::TableSetupColumn("Frequency (Hz)");
            ImGui::TableSetupColumn("Hold (s)");
            ImGui::TableSetupColumn("Lead");
            ImGui::TableSetupColumn("");
            ImGui::TableHeadersRow();
            int remove = -1;
            for (int i = 0; i < (int)in.sine.size(); ++i) {
                PanelSineRow& r = in.sine[i];
                ImGui::PushID(i);
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputDouble("##a", &r.amp_deg, 0.0, 0.0, "%.2f");
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputDouble("##h", &r.hz, 0.0, 0.0, "%.2f");
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputDouble("##t", &r.hold_s, 0.0, 0.0, "%.1f");
                ImGui::TableNextColumn(); ImGui::Checkbox("##l", &r.lead);
                ImGui::TableNextColumn(); if (ImGui::SmallButton("remove")) remove = i;
                ImGui::PopID();
            }
            ImGui::EndTable();
            if (remove >= 0) in.sine.erase(in.sine.begin() + remove);
        }
        ImGui::BeginDisabled((int)in.sine.size() >= kLadderMaxRows);
        if (ImGui::SmallButton("Add row")) in.sine.push_back(in.sine.empty() ? PanelSineRow() : in.sine.back());
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::TextColored(kDim, "heave sine about home: up to %.0f deg, %.2f..%.0f Hz, hold %.0f..%.0f s", kAmpMaxDeg, kHzMin, kHzMax, kHoldMinS, kHoldMaxS);
    } else {
        const char* id = in.source == PanelSource::HeaveRampUp ? "heave_rampup" : "larger_faster";
        for (const PresetInfo& p : presets())
            if (!strcmp(p.id, id)) ImGui::TextColored(kDim, "%s: %s", p.title, p.note);
    }
    ImGui::EndDisabled();

    drawMaskRow();
}

void drawPrecheck(const PanelHost& host) {
    Session& s = S();
    section("Pre-check");
    const PlanJob::Status js = s.job.status();
    const bool running = s.job.running();
    ImGui::BeginDisabled(running || s.run_active);
    if (ImGui::Button("Run pre-check", ImVec2(140, 0))) startPrecheck(host, nullptr);
    ImGui::EndDisabled();
    if (running) {
        ImGui::SameLine();
        if (ImGui::SmallButton("Cancel")) s.job.cancel();
        ImGui::ProgressBar((float)js.fraction, ImVec2(-1, 0), js.text.c_str());
        return;
    }
    const bool current = planCurrent(host);
    ImGui::SameLine();
    if (!s.build_why.empty()) ImGui::TextColored(kRed, "%s", s.build_why.c_str());
    else if (!s.have_plan) ImGui::TextColored(kDim, "computes every step against the bench envelope before anything can start");
    else if (!current) ImGui::TextColored(kAmber, "the inputs changed since this pre-check: run it again");
    else if (s.plan.ok) ImGui::TextColored(kGreen, "OK: %d step(s), %.0f s of motion", (int)s.plan.rows.size(), s.plan.total_s);
    else ImGui::TextColored(kRed, "FAILED: %s", s.plan.why.c_str());
    if (!s.have_plan) return;

    const int mask = s.plan.config.mask > 0 ? s.plan.config.mask : panelMask();
    const float h = ImGui::GetTextLineHeightWithSpacing() * (2.0f * (float)std::min<size_t>(s.plan.rows.size(), 5) + 2.5f);
    if (ImGui::BeginTable("##plan", 13, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY, ImVec2(0, h))) {
        ImGui::TableSetupScrollFreeze(2, 1);
        ImGui::TableSetupColumn("#");
        ImGui::TableSetupColumn("Step");
        ImGui::TableSetupColumn("Check");
        ImGui::TableSetupColumn("Scale");
        ImGui::TableSetupColumn("Limited by");
        ImGui::TableSetupColumn("Window");
        ImGui::TableSetupColumn("Time");
        for (int i = 0; i < 6; ++i) ImGui::TableSetupColumn(sf("Motor %d", i).c_str());
        ImGui::TableHeadersRow();
        for (int i = 0; i < (int)s.plan.rows.size(); ++i) {
            const PlanRow& r = s.plan.rows[i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            if (i == s.cursor && current) ImGui::TextColored(kHead, "%d >", i + 1);
            else ImGui::Text("%d", i + 1);
            ImGui::TableNextColumn();
            const std::string label = !r.step.label.empty() ? r.step.label : !r.spec.label.empty() ? r.spec.label
                                    : r.baked ? sf("lap, limit %.1f deg", r.spec.limit_deg)
                                              : sf("sine %.2f deg %.2f Hz, hold %.0f s%s", r.spec.amp_deg, r.spec.hz, r.spec.hold_s, r.spec.lead ? ", lead" : "");
            ImGui::TextUnformatted(label.c_str());
            if (r.baked) ImGui::TextColored(kDim, "from %.1f s, %.1f s, limit %.1f deg", r.start_s, r.duration_s, r.spec.limit_deg);
            ImGui::TableNextColumn();
            if (r.ok) ImGui::TextColored(kGreen, "ok");
            else { ImGui::TextColored(kRed, "FAIL"); if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", r.why.c_str()); }
            ImGui::TableNextColumn();
            if (r.baked) ImGui::Text("%.3f", r.scale); else ImGui::TextColored(kDim, "-");
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(r.baked ? r.limiter.c_str() : "-");
            ImGui::TableNextColumn(); ImGui::Text("%d", r.window);
            ImGui::TableNextColumn(); ImGui::Text("%.1f s", r.check.duration_s);
            for (int m = 0; m < 6; ++m) {
                ImGui::TableNextColumn();
                if (!(mask & (1 << m))) { ImGui::TextColored(kDim, "-"); continue; }
                ImGui::Text("%.2f deg", r.peak_deg[m]);
                ImGui::Text("%.0f pps", r.peak_pps[m]);
            }
        }
        ImGui::EndTable();
    }
    for (int i = 0; i < (int)s.plan.rows.size(); ++i)
        if (!s.plan.rows[i].ok) ImGui::TextColored(kRed, "Row %d: %s", i + 1, s.plan.rows[i].why.c_str());
    ImGui::TextColored(kDim, "Per motor: peak commanded arm angle and peak pulse rate (ceiling %d pps).", kRateMaxPps);
}

void drawRunButtons(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) return;
    section("Run");
    const int n = s.have_plan ? (int)s.plan.config.steps.size() : 0;
    ImGui::BeginDisabled(s.run_active);
    ImGui::Checkbox("Ask before each step", &s.in.ask_each);
    ImGui::SameLine();
    ImGui::BeginDisabled(s.in.ask_each);
    ImGui::SetNextItemWidth(60);
    ImGui::InputDouble("s pause between steps", &s.in.pause_s, 0.0, 0.0, "%.0f");
    s.in.pause_s = std::max(1.0, std::min(120.0, s.in.pause_s));
    ImGui::EndDisabled();
    if (n > 0) {
        int row = s.cursor + 1;
        ImGui::SameLine();
        ImGui::SetNextItemWidth(90);
        if (ImGui::InputInt("start at step", &row)) s.cursor = std::max(0, std::min(n - 1, row - 1));
    }
    ImGui::EndDisabled();

    const std::string block = startBlock(host);
    const bool confirm = s.run_active && s.stage == RunStage::Confirm;
    const ImVec4 go(0.15f, 0.55f, 0.35f, 1.0f);
    if (!confirm) {
        ImGui::BeginDisabled(!block.empty());
        if (colorButton(n > 0 ? sf("Start step %d of %d###start", s.cursor + 1, n).c_str() : "Start###start", go, ImVec2(190, 32)))
            startStep(*d, s.cursor);
        ImGui::EndDisabled();
    } else {
        if (colorButton(sf("Next: step %d of %d###start", s.cursor + 1, n).c_str(), go, ImVec2(190, 32))) {
            s.run_active = false;
            const std::string b = startBlock(host);
            if (b.empty()) startStep(*d, s.cursor);
            else endRun("next step not started: " + b);
        }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!s.run_active);
    if (confirm) {
        if (ImGui::Button("End###end", ImVec2(190, 32))) endRun("ended by the operator between steps");
    } else {
        if (ImGui::Button(s.end_after ? "Ending after this step###end" : "End after this step###end", ImVec2(190, 32))) s.end_after = !s.end_after;
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Lets the step in motion finish (it returns to home by itself), then starts nothing further.\n"
                          "To end a step in the middle use the red STOP: freeze-on-stop firmware then holds the arms\n"
                          "where they are and the run must be recovered.");
    ImGui::SameLine();
    ImGui::BeginDisabled(s.run_active || s.last_ran < 0 || s.last_ran >= n);
    if (ImGui::Button("Repeat step", ImVec2(120, 32))) s.cursor = s.last_ran;
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("Puts the start row back on the step that ran last.");

    if (!block.empty() && !s.run_active) ImGui::TextColored(kAmber, "Start is disabled: %s", block.c_str());
    if (s.run_active) {
        const char* what = s.stage == RunStage::Pause ? "pausing before the next step" : s.stage == RunStage::Confirm ? "waiting for you: Next or End"
                         : s.stage == RunStage::Posted ? "requesting" : "running";
        ImGui::TextColored(kAmber, "Sequence: step %d of %d, %s", s.run_step + 1, n, what);
    }
    if (!s.note.empty()) ImGui::TextWrapped("%s", s.note.c_str());
}

void rebuildPlot() {
    Session& s = S();
    const int step = s.samples.empty() ? -1 : s.samples.back().step;
    if (step != s.plot_step || s.plot_built > s.samples.size()) {
        s.px.clear(); s.pcmd.clear(); s.ppos.clear(); s.ppad.clear(); s.pperr.clear();
        s.plot_built = 0;
        s.plot_step = step;
    }
    for (size_t i = s.plot_built; i < s.samples.size(); ++i) {
        const Sample& a = s.samples[i];
        if (a.step != step) continue;
        s.px.push_back(a.t);
        s.pcmd.push_back(a.cmd);
        s.ppos.push_back((double)a.pos);
        s.ppad.push_back((double)(a.pad - a.pos));
        s.pperr.push_back((double)a.perr);
    }
    s.plot_built = s.samples.size();
}

void drawLive(const PanelHost& host) {
    Session& s = S();
    if (!host.driver) return;
    section("Live");
    const Snapshot& sn = s.snap;
    const LinkStats& st = s.stats;

    ImGui::Text("Operation: %s", opName(sn.op));
    bar();
    ImGui::Text("Phase: %s", phaseName(sn.phase));
    if (sn.step_count > 0 && sn.step_index >= 0) {
        bar();
        ImGui::Text("step %d of %d, %.1f / %.1f s", sn.step_index + 1, sn.step_count, sn.step_elapsed, sn.step_total);
        ImGui::ProgressBar(sn.step_total > 0 ? (float)std::min(1.0, sn.step_elapsed / sn.step_total) : 0.0f, ImVec2(-1, 6), "");
    }
    if (!sn.message.empty()) ImGui::TextWrapped("%s", sn.message.c_str());

    if (ImGui::BeginTable("##livenum", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
        auto cell = [](const char* name, const std::string& value, const ImVec4* col = nullptr) {
            ImGui::TableNextColumn();
            ImGui::TextColored(kDim, "%s", name);
            if (col) ImGui::TextColored(*col, "%s", value.c_str());
            else ImGui::TextUnformatted(value.c_str());
        };
        const std::string none = "-";
        const bool sv = sn.status.valid;
        const long padpos = sn.status.pad - sn.status.pos;
        ImGui::TableNextRow();
        cell("Firmware state", sv ? sf("%s (%d)", stateName(sn.status.state), sn.status.state) : none);
        cell("Count residual now (pad - pos)", sv ? sf("%+ld", padpos) : none, !sv ? nullptr : padpos == 0 ? &kGreen : &kAmber);
        cell("Motor 0 count / target", sv ? sf("%ld / %ld", sn.status.pos, sn.status.target) : none);
        cell("Following error (perr), max", sv ? sf("%ld, max %ld", sn.status.perr, sn.live_max_perr) : none);
        ImGui::TableNextRow();
        cell("Commanded count, motor 0", sf("%.0f", sn.cmd_counts));
        cell("Measured peaks, motor 0", sf("%+ld / %+ld", sn.live_peak_pos, sn.live_peak_neg));
        cell("Engine ISR max / guard / resync", sf("%u / %u / %u", sn.live_isr_max, sn.live_guard_cap, sn.live_resync));
        cell("Drive alarms / torque / pulse", sn.board.valid ? sf("%s / %d / %d", sn.board.alarms.c_str(), sn.board.torque_q_all, sn.board.pulse_enable) : none);
        ImGui::TableNextRow();
        const double hb = st.heartbeat_limit_ms;
        cell("Heartbeat send gap max (run)", sf("%.1f ms of %.0f ms", st.send.max_ms, hb),
             st.send.max_ms > 0.7 * hb ? &kRed : st.send.max_ms > 0.4 * hb ? &kAmber : nullptr);
        cell("Send gap p99 / late", sf("%.1f ms / %llu", st.send.p99_ms, (unsigned long long)st.send.late));
        cell("Commands sent / hard stops", sf("%llu / %llu", (unsigned long long)st.commands_tx, (unsigned long long)st.direct_stops));
        cell("Link loop max, last 2 s", sf("%.1f ms%s", st.recent_loop_max_ms, st.time_critical ? "" : " (not time-critical)"));
        ImGui::TableNextRow();
        cell("Home: reference set", sv ? std::string(sn.status.ref ? "yes" : "no") : none, sv && !sn.status.ref ? &kAmber : nullptr);
        cell("Home: recovery needed", sn.recover_needed ? "YES" : "no", sn.recover_needed ? &kRed : nullptr);
        cell("Home: confirm pending", sn.home_confirm_pending ? "YES" : "no", sn.home_confirm_pending ? &kAmber : nullptr);
        cell("Last stop reason", sn.last_stop_reason.empty() ? none : sn.last_stop_reason);
        ImGui::EndTable();
    }

    // Commanded arm angle per motor against the limit of the step.
    double limit = kAmpMaxDeg;
    if (s.have_plan && sn.step_index >= 0 && sn.step_index < (int)s.plan.rows.size() && s.plan.rows[sn.step_index].baked)
        limit = s.plan.rows[sn.step_index].spec.limit_deg;
    ImGui::TextColored(kDim, "Commanded arm angle per motor (limit %.1f deg). The board reports position for motor 0 only.", limit);
    if (ImGui::BeginTable("##bars", 6, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextRow();
        for (int m = 0; m < 6; ++m) {
            ImGui::TableNextColumn();
            const double deg = sn.cmd_axis_counts[m] / kPulsesPerDeg;
            const float frac = (float)std::min(1.0, std::fabs(deg) / limit);
            const bool driven = (sn.mask & (1 << m)) != 0 && opActive();
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, frac > 0.98f ? kRed : frac > 0.8f ? kAmber : kGreen);
            ImGui::ProgressBar(driven ? frac : 0.0f, ImVec2(-1, 0), driven ? sf("M%d %+.2f", m, deg).c_str() : sf("M%d -", m).c_str());
            ImGui::PopStyleColor();
        }
        ImGui::EndTable();
    }

    rebuildPlot();
    const int n = (int)s.px.size();
    const ImPlotFlags pf = ImPlotFlags_NoBoxSelect | ImPlotFlags_NoMenus;
    if (ImPlot::BeginPlot("##tseq_counts", ImVec2(-1, 190), pf)) {
        ImPlot::SetupAxes("s", "counts, motor 0", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        if (n > 0) {
            ImPlot::PlotLine("commanded", s.px.data(), s.pcmd.data(), n);
            ImPlot::PlotLine("firmware pos", s.px.data(), s.ppos.data(), n);
        }
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("##tseq_err", ImVec2(-1, 130), pf)) {
        ImPlot::SetupAxes("s", "counts", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        if (n > 0) {
            ImPlot::PlotLine("pad - pos", s.px.data(), s.ppad.data(), n);
            ImPlot::PlotLine("perr", s.px.data(), s.pperr.data(), n);
        }
        ImPlot::EndPlot();
    }
}

void drawResults(const PanelHost& host) {
    Session& s = S();
    Driver* d = host.driver;
    if (!d) return;
    section("Run history");
    const std::vector<StepResult>& rs = s.snap.results;
    ImGui::BeginDisabled(rs.empty());
    if (ImGui::SmallButton("Export")) doExport(host);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::SetNextItemWidth(260);
    ImGui::InputText("folder", s.in.export_folder, sizeof(s.in.export_folder));
    ImGui::SameLine();
    ImGui::BeginDisabled(rs.empty() || busy());
    if (ImGui::SmallButton("Clear")) { Request rq; rq.kind = Request::Kind::ClearResults; postRequest(*d, rq, "clear results"); }
    ImGui::EndDisabled();
    if (!s.export_note.empty()) ImGui::TextColored(kDim, "%s", s.export_note.c_str());
    if (rs.empty()) { ImGui::TextColored(kDim, "No step has run on this link yet."); return; }

    const float h = ImGui::GetTextLineHeightWithSpacing() * ((float)std::min<size_t>(rs.size(), 10) + 2.0f);
    if (ImGui::BeginTable("##results", 14, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY, ImVec2(0, h))) {
        ImGui::TableSetupScrollFreeze(1, 1);
        static const char* cols[] = {"Run", "UTC", "Step", "Motors", "Verdict", "Residual", "Clamp/sat/lim", "Peak +/-", "Max perr",
                                     "Track rms/max", "ISR max", "Status gap", "Time", "Reason"};
        for (const char* c : cols) ImGui::TableSetupColumn(c);
        ImGui::TableHeadersRow();
        for (int i = (int)rs.size() - 1; i >= 0; --i) {     // newest first
            const StepResult& r = rs[i];
            std::string why;
            const bool clean = stepClean(r, why);
            const bool passed = verdictPassed(r.verdict);
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::Text("%d", i + 1);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(r.utc.c_str());
            ImGui::TableNextColumn();
            if (!r.step.label.empty()) ImGui::TextUnformatted(r.step.label.c_str());
            else ImGui::Text("row %d: sine %.2f deg %.2f Hz", r.index + 1, r.step.amp_deg, r.step.hz);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(maskText(r.mask).c_str());
            ImGui::TableNextColumn();
            ImGui::TextColored(clean ? kGreen : passed ? kAmber : kRed, "%s%s", verdictName(r.verdict), !clean && passed ? " (not clean)" : "");
            ImGui::TableNextColumn();
            if (!r.residual_valid) ImGui::TextColored(kDim, "-");
            else ImGui::TextColored(r.pad_residual == 0 ? kGreen : kRed, "%+ld%s", r.pad_residual, r.poll_mode ? "" : " (irq)");
            ImGui::TableNextColumn();
            if (!r.pose_valid) ImGui::TextColored(kDim, "-");
            else ImGui::TextColored(r.pose_clamp || r.pose_sat || r.pose_lim ? kRed : kGreen, "%ld / %ld / %ld", r.pose_clamp, r.pose_sat, r.pose_lim);
            ImGui::TableNextColumn(); ImGui::Text("%+ld / %+ld", r.peak_pos, r.peak_neg);
            ImGui::TableNextColumn(); ImGui::Text("%ld", r.max_perr);
            ImGui::TableNextColumn(); ImGui::Text("%.1f / %.0f", r.trk_rms, r.trk_max);
            ImGui::TableNextColumn(); if (r.engine_valid) ImGui::Text("%u", r.isr_max); else ImGui::TextColored(kDim, "-");
            ImGui::TableNextColumn(); ImGui::Text("%.0f ms", r.status_gap_max_s * 1000.0);
            ImGui::TableNextColumn(); ImGui::Text("%.1f s", r.duration_s);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(clean ? "" : !r.reason.empty() ? r.reason.c_str() : why.c_str());
        }
        ImGui::EndTable();
    }
    ImGui::TextColored(kDim, "Green: pass with pad residual 0 and firmware clamp / sat / lim 0. Anything else is not a clean pass.");
}

void drawEvents() {
    Session& s = S();
    if (!ImGui::CollapsingHeader("Events (last 200)")) return;
    ImGui::BeginChild("##tseq_events", ImVec2(0, 160), ImGuiChildFlags_Borders);
    for (const LogLine& l : s.events) ImGui::TextUnformatted(l.text.c_str());
    if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4.0f) ImGui::SetScrollHereY(1.0f);
    ImGui::EndChild();
}

void drawSimTools(const PanelHost& host) {
    Driver* d = host.driver;
    if (!d || !d->isSim()) return;
    auto sim = d->simTransport();
    if (!sim) return;
    if (!ImGui::CollapsingHeader("Simulated board: faults")) return;
    ImGui::TextColored(kDim, "For trying the stop and recovery screens. Simulated board only.");
    bool estop = sim->withBoard([](r14sim::SimBoard& b) { return b.estop; });
    if (ImGui::Checkbox("E-stop chain open", &estop)) sim->withBoard([&](r14sim::SimBoard& b) { b.estop = estop; return 0; });
    ImGui::SameLine();
    if (ImGui::SmallButton("Firmware fault")) sim->injectFault("SIM_INJECTED_FAULT");
    ImGui::SameLine();
    if (ImGui::SmallButton("Drop the link")) sim->dropLink();
    ImGui::SameLine();
    if (ImGui::SmallButton("Stall the host 400 ms")) {
        Request rq;
        rq.kind = Request::Kind::Stall;
        rq.stall_ms = 400.0;
        postRequest(*d, rq, "stall");
    }
}

void drawHeader(const PanelHost& host) {
    if (!host.entity_name.empty()) ImGui::TextColored(kDim, "Machine: geometry and 100 %% ranges of \"%s\"", host.entity_name.c_str());
    else ImGui::TextColored(kDim, "Machine: default geometry (no entity)");
}

const unsigned kSrcLap = (1u << (int)PanelSource::LapLadder) | (1u << (int)PanelSource::LapSlices);
const unsigned kSrcHeave = 1u << (int)PanelSource::HeaveRampUp;
const unsigned kSrcLarger = (1u << (int)PanelSource::LargerFaster) | (1u << (int)PanelSource::CustomSine);
const unsigned kSrcAll = kSrcLap | kSrcHeave | kSrcLarger;

void drawRunBlock(const PanelHost& host, unsigned sources) {
    drawSequenceSetup(sources);
    drawPrecheck(host);
    drawRunButtons(host);
    drawLive(host);
    drawResults(host);
    drawEvents();
    drawSimTools(host);
}

// Entering a wizard step sets what the step is about. The operator can still change it.
void applyWizardStep(int step) {
    Session& s = S();
    if (s.applied_step == step || s.run_active) return;
    s.applied_step = step;
    auto setMask = [&](int mask) { for (int i = 0; i < 6; ++i) s.in.motor[i] = ((mask >> i) & 1) != 0; };
    if (step == 2) { s.in.source = PanelSource::HeaveRampUp; setMask(33); }
    if (step == 3) { s.in.source = PanelSource::HeaveRampUp; setMask(63); }
    if (step == 4 && !isLapSource(s.in.source)) s.in.source = PanelSource::LapLadder;
    if (step == 5 && s.in.source != PanelSource::LargerFaster && s.in.source != PanelSource::CustomSine) s.in.source = PanelSource::LargerFaster;
}

}  // namespace

// ---------------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------------
PanelInputs& panelInputs() { return S().in; }

int panelMask() {
    int mask = 0;
    for (int i = 0; i < 6; ++i) if (S().in.motor[i]) mask |= 1 << i;
    return mask;
}

bool& panelWindowOpen() {
    static bool open = false;
    return open;
}

PanelStatus panelStatus() {
    const Session& s = S();
    PanelStatus p;
    p.connected = s.stats.state != LinkState::Closed;
    p.precheck_running = s.job.running();
    p.have_plan = s.have_plan;
    p.plan_ok = s.have_plan && s.plan.ok;
    p.plan_current = s.have_plan && s.plan_current;
    p.plan_rows = (int)s.plan.rows.size();
    p.plan_why = s.have_plan ? s.plan.why : s.build_why;
    p.run_active = s.run_active;
    p.waiting_confirm = s.run_active && s.stage == RunStage::Confirm;
    p.end_after_step = s.end_after;
    p.cursor = s.cursor;
    p.note = s.note;
    p.refusal = s.refusal;
    p.export_note = s.export_note;
    return p;
}

void panelFrame(Driver* driver, const std::function<void(const std::string&)>& log) {
    Session& s = S();
    if (log) s.log = log;
    if (!driver) return;
    Driver& d = *driver;
    s.snap = d.snapshot(true);
    s.stats = d.linkStats();
    const double now = d.now();

    // Esc = hard stop while anything is active. Checked before everything else.
    if (ImGui::GetCurrentContext() && (opActive() || s.run_active) && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) hardStop(d, "Esc");

    // Answers of posted requests.
    for (size_t i = 0; i < s.pending.size();) {
        const RequestResult r = d.result(s.pending[i].id);
        if (!r.done) { ++i; continue; }
        if (!r.ok) {
            s.refusal = s.pending[i].what + ": " + r.why;
            logLine("testseq panel: refused, " + s.refusal);
        }
        s.pending.erase(s.pending.begin() + i);
    }

    // Pre-check finished?
    if (s.job_started && !s.job.running()) {
        s.job_started = false;
        SequencePlan plan;
        if (s.job.result(plan)) {
            s.plan = std::move(plan);
            s.have_plan = true;
            s.plan_sig = s.job_sig;
            s.cursor = 0;
            s.last_ran = -1;
        } else {
            s.build_why = "the pre-check was cancelled";
        }
    }

    // The run: one step per request, the next one only after a clean pass.
    if (s.run_active) {
        const int n = (int)s.plan.config.steps.size();
        if (d.state() != LinkState::Open) {
            endRun("the link went away: sequence ended");
        } else switch (s.stage) {
        case RunStage::Posted: {
            const RequestResult r = d.result(s.run_rq);
            if (r.done && !r.ok) endRun(sf("step %d refused: %s", s.run_step + 1, r.why.c_str()));
            else if (r.done) { s.stage = RunStage::Running; s.run_mark = now; s.note = sf("step %d of %d running", s.run_step + 1, n); }
            else if (now - s.run_mark > 3.0) endRun("the link thread did not answer the start request");
            break;
        }
        case RunStage::Running: {
            if (opActive()) s.run_seen_op = true;
            if (opActive() || (!s.run_seen_op && now - s.run_mark < 1.0)) break;
            std::string why;
            bool clean = false;
            if (s.snap.results.size() > s.run_results_before) clean = stepClean(s.snap.results.back(), why);
            else why = s.snap.message.empty() ? "the step ended without a result" : s.snap.message;
            if (!clean) {
                s.cursor = s.run_step;
                endRun(sf("step %d of %d did not pass clean (%s): nothing further is started", s.run_step + 1, n, why.c_str()));
            } else if (s.run_step + 1 >= n) {
                s.cursor = 0;
                endRun(sf("sequence complete: step %d of %d passed clean", s.run_step + 1, n));
            } else {
                s.cursor = s.run_step + 1;
                if (s.end_after) endRun(sf("step %d passed clean; ended by the operator before step %d", s.run_step + 1, s.cursor + 1));
                else if (s.in.ask_each) { s.stage = RunStage::Confirm; s.note = sf("step %d passed clean", s.run_step + 1); }
                else { s.stage = RunStage::Pause; s.run_mark = now; s.note = sf("step %d passed clean; step %d starts after the pause", s.run_step + 1, s.cursor + 1); }
            }
            break;
        }
        case RunStage::Pause:
            if (s.end_after) { endRun("ended by the operator between steps"); break; }
            if (now - s.run_mark >= s.in.pause_s) {
                if (s.snap.recover_needed || s.snap.home_confirm_pending || opActive()) endRun("next step not started: the board is not idle at home");
                else startStep(d, s.cursor);
            }
            break;
        case RunStage::Confirm:
        case RunStage::Idle:
            break;
        }
    }

    // Samples of the current run.
    {
        std::vector<Sample> fresh;
        const uint64_t gen = d.copySamples(s.samples.size(), fresh);
        if (gen != s.sample_gen) {
            s.sample_gen = gen;
            s.samples.clear();
            fresh.clear();
            d.copySamples(0, fresh);
        }
        s.samples.insert(s.samples.end(), fresh.begin(), fresh.end());
    }
    // Events, last 200.
    {
        std::vector<LogLine> fresh;
        s.event_next = d.copyEvents(s.event_next, fresh);
        s.events.insert(s.events.end(), fresh.begin(), fresh.end());
        if (s.events.size() > 200) s.events.erase(s.events.begin(), s.events.end() - 200);
    }
}

bool panelAction(const PanelHost& host, const std::string& action, std::string* why) {
    Session& s = S();
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (!host.driver) return no("no link driver");
    Driver& d = *host.driver;
    if (action == "connect_sim") return doConnect(host, "sim", why);
    if (action == "connect") return doConnect(host, s.in.port, why);
    if (action == "disconnect") { doDisconnect(d); return true; }
    if (action == "stop") { hardStop(d, "action"); return true; }
    if (action == "preflight") { doPreflight(d); return true; }
    if (action == "precheck") return startPrecheck(host, why);
    planCurrent(host);
    if (action == "start" || action == "next") {
        const bool next = action == "next";
        if (next && !(s.run_active && s.stage == RunStage::Confirm)) return no("not waiting for a next step");
        if (next) s.run_active = false;
        const std::string b = startBlock(host);
        if (!b.empty()) { if (next) endRun("next step not started: " + b); return no(b); }
        startStep(d, s.cursor);
        return true;
    }
    if (action == "repeat") {
        if (s.run_active || s.last_ran < 0) return no("no step to repeat");
        s.cursor = s.last_ran;
        return true;
    }
    if (action == "end_after") {
        if (!s.run_active) return no("no sequence is running");
        if (s.stage == RunStage::Confirm) endRun("ended by the operator between steps");
        else s.end_after = true;
        return true;
    }
    if (action == "recover") { doRecover(d); return true; }
    if (action == "declare_home") {
        const int mask = s.snap.recover_needed ? s.snap.recover_mask : s.snap.home_confirm_pending ? s.snap.home_confirm_mask : panelMask();
        if (mask < 1) return no("no motor is selected");
        doDeclareHome(d, mask);
        return true;
    }
    if (action == "export") { doExport(host); return true; }
    if (action == "clear_results") { Request rq; rq.kind = Request::Kind::ClearResults; postRequest(d, rq, "clear results"); return true; }
    if (action.rfind("dir_check:", 0) == 0) {
        Request rq;
        rq.kind = Request::Kind::DirectionCheck;
        rq.dir.motor = atoi(action.c_str() + 10);
        rq.dir.deg = s.in.dir_deg;
        rq.dir.operator_present = s.in.operator_present;
        postRequest(d, rq, "direction check");
        return true;
    }
    if (action.rfind("dir_answer:", 0) == 0) {
        Request rq;
        rq.kind = Request::Kind::DirectionAnswer;
        rq.motor = atoi(action.c_str() + 11);
        const std::string a = action.size() > 13 ? action.substr(13) : "";
        rq.answer = a == "rose" ? DirAnswer::Rose : a == "dropped" ? DirAnswer::Dropped : a == "nomove" ? DirAnswer::NoMove : DirAnswer::Unknown;
        if (rq.answer == DirAnswer::Unknown) return no("answer must be rose, dropped or nomove");
        postRequest(d, rq, "direction answer");
        return true;
    }
    return no("unknown action \"" + action + "\"");
}

void drawCommissioningTab(const PanelHost& host, int& step) {
    Session& s = S();
    step = std::max(0, std::min(kWizardSteps - 1, step));
    ImGui::PushID("tseq_wizard");
    drawTopStrip(host);
    drawRecoverBanner(host);
    drawHomePopup(host);
    if (!host.driver) { ImGui::PopID(); return; }
    drawHeader(host);

    // Step navigation header (as the Measure tab).
    ImGui::Spacing();
    ImGui::TextColored(kHead, "Step %d / %d: %s", step + 1, kWizardSteps, wizardStepName(step));
    ImGui::BeginDisabled(s.run_active);
    for (int i = 0; i < kWizardSteps; ++i) {
        if (i) ImGui::SameLine();
        const bool here = i == step;
        if (here) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::SmallButton(sf(" %d ##wz", i + 1).c_str())) step = i;
        if (here) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", wizardStepName(i));
    }
    ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 220.0f, ImGui::GetContentRegionAvail().x - 160.0f));
    if (step > 0) {
        if (ImGui::SmallButton("<< Prev")) step--;
        ImGui::SameLine();
    }
    if (step < kWizardSteps - 1) {
        if (ImGui::SmallButton("Next >>")) step++;
    }
    ImGui::EndDisabled();
    ImGui::Separator();
    applyWizardStep(step);

    switch (step) {
    case 0:
        ImGui::TextWrapped("Open the link to the board (or the simulated board) and run the preflight. Every check must pass before motion.");
        drawConnect(host);
        drawPreflight(host);
        drawEvents();
        drawSimTools(host);
        break;
    case 1:
        drawDirection(host);
        drawEvents();
        break;
    case 2:
        ImGui::TextWrapped("Heave sine ramp-up on motors 0 and 5: 2, 5, 7.5 and 10 deg at 0.5 Hz. Stay at the machine.");
        drawRunBlock(host, kSrcHeave);
        break;
    case 3:
        ImGui::TextWrapped("The same ramp-up on all six motors.");
        drawRunBlock(host, kSrcHeave);
        break;
    case 4:
        ImGui::TextWrapped("Lap playback, as proven on the bench: a slice of the lap, scaled into the arm angle limit, at a rising "
                           "ladder of limits (default 2, 4, 6, 8 deg) or as 60 s slices over the lap.");
        drawRunBlock(host, kSrcLap);
        break;
    default:
        ImGui::TextWrapped("Longer holds and higher frequencies, or your own table of heave sines.");
        drawRunBlock(host, kSrcLarger);
        break;
    }
    ImGui::PopID();
}

void drawTestSequencesWindow(const PanelHost& host, bool* open) {
    if (!open || !*open) return;
    ImGui::SetNextWindowSize(ImVec2(760, 820), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Test Sequences###testseq", open)) {
        ImGui::PushID("tseq_window");
        drawTopStrip(host);
        drawRecoverBanner(host);
        drawHomePopup(host);
        if (host.driver) {
            drawHeader(host);
            drawConnect(host);
            drawPreflight(host);
            if (ImGui::CollapsingHeader("Direction check##hdr")) drawDirection(host);
            drawSequenceSetup(kSrcAll);
            drawPrecheck(host);
            drawRunButtons(host);
            drawLive(host);
            drawResults(host);
            drawEvents();
            drawSimTools(host);
        }
        ImGui::PopID();
    }
    ImGui::End();
}

}  // namespace tseq
