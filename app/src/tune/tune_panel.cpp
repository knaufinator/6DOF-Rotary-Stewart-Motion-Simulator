// Tuning wizard window (View > Tuning Wizard). The app's own UI over the tune engine (tune_engine.h):
//   1 Rig model   every parameter from game to arm, its value and where it came from (tags), filled from the app
//                 settings, the lap's run log / the open link's board replies, and the owner-confirmed Pn file
//   2 Governor    the build-34 pose governor: on/off (OFF by default), give-up order, fade-back rate,
//                 budget, with plain help; what it gave up on the analysed lap
//   3 Laps        record a lap from the game (the plugin stream) or load one (r14.log)
//   4 Analyze     replay through the board's own chain; budget bars per arm, what causes the limit demand (axis x
//                 band), the event timeline with maneuvers, spectra, the governor's give-up, and the owner's sentences
//   5 Suggest     per-axis gain / low-pass that keep every arm inside its limits with the margin; accept; replay
//   6 Send        the accepted shaping and the governor setting to the R14 link for the next arm ONLY (one-shot: the link
//                 clears them at that run's start, and on open / close; REVIEW R1), behind an explicit engage confirmation.
//                 The governor goes to a build-34 board only; every arm on build 34 sends it OFF unless it was sent here.
//   7 ESP cue     APP35: the board's
//                 per-axis input gain and low-pass (build 35, COM:CUEAX) next to the all-axis COM:CUE fields. "Write to ESP"
//                 sends COM:CUEAX RESET + the set axes and COM:CUEAX SAVE; "Read from ESP" shows what the board holds. The
//                 readback is the truth: every axis that differs from the page is flagged. The app never filters the board feed.
//                 Page 5's app-side shaping stays a model what-if only: page 6 no longer sends it (the link refuses it).
//   8 Live        APP36: live cue tuning while a run streams
//                 (build 36, COM:CUELIVE): sliders bounded by the board's stored envelope (COM:CUEENV), sent on release, shown as
//                 target / board now / arm; Revert; the board's live metrics window (COM:LIVEM?); Keep (per-axis values into
//                 COM:CUEAX + SAVE between runs); the envelope itself between runs. Every change in live_tune.jsonl.
// Every page has a "?" that opens Help > Motion guide (docs/motion-guide.md, embedded) at its section.
// Lap settings (REVIEW R2): one rule for the window and the CLI, chosen here and printed with every verdict:
// "model" (today's rig, the default) or "as recorded" (the lap's own r14.log settings on top, USER values kept).
// All of it is SIMULATION except the send. Nothing here opens a port; the send uses the link the operator opened.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "app.h"
#include "tune_engine.h"
#include "imgui.h"
#include "implot.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <direct.h>
#endif

// Help > Motion guide (help_panel.cpp).
void HelpShow(const char* anchor);
void HelpButton(const char* anchor, const char* hint);

namespace {
struct Known { const char* name; const char* path; };
// Quick-load names: recorded laps, relative to the working directory (tune\laps\<name>.log; not in the repository).
const Known kKnownLaps[] = {
    {"P1", "tune\\laps\\P1.log"},
    {"P7", "tune\\laps\\P7.log"},
    {"P10", "tune\\laps\\P10.log"},
    {"R1", "tune\\laps\\R1g450.log"},
    {"R2", "tune\\laps\\R2g450.log"},
    {"L2", "tune\\laps\\L2.log"},
    {"R1b29", "tune\\laps\\R1b29.log"},
    {"R2b29", "tune\\laps\\R2b29.log"},
};
const ImVec4 kAxisCol[6] = {{0.16f, 0.47f, 0.83f, 1}, {0.91f, 0.47f, 0.06f, 1}, {0.11f, 0.62f, 0.35f, 1},
                            {0.77f, 0.24f, 0.22f, 1}, {0.54f, 0.36f, 0.82f, 1}, {0.48f, 0.42f, 0.33f, 1}};
const ImVec4 kManCol[tune::MAN_COUNT] = {{0.5f, 0.5f, 0.5f, 0.25f}, {0.77f, 0.24f, 0.22f, 0.45f}, {0.91f, 0.47f, 0.06f, 0.45f}, {0.83f, 0.63f, 0.09f, 0.45f},
                                         {0.54f, 0.36f, 0.82f, 0.45f}, {0.16f, 0.47f, 0.83f, 0.45f}, {0.11f, 0.62f, 0.35f, 0.45f}, {0.44f, 0.56f, 0.18f, 0.45f}};

struct Ui {
    bool show = false;
    tune::RigModel rig;
    std::vector<tune::Lap> laps;
    int sel = -1;
    char lap_path[512] = "";
    char pn_path[512] = "tune\\drive_pn_confirmed.json";
    char report_dir[512] = "tune\\reports";
    char cap_dir[512] = "tune\\laps";
    std::string msg;
    // Results (UI thread owns them; the worker hands them over under the lock).
    std::unique_ptr<tune::Replay> rp, ref;
    std::unique_ptr<tune::Analysis> an;
    std::unique_ptr<tune::Suggestion> sug;
    std::unique_ptr<tune::Analysis> after;
    int view_set = 1;
    int sug_set = 1;
    int lap_mode = 0;                 // REVIEW R2: 0 model, 1 as recorded (tune::LapSettings)
    std::vector<char> sug_pick;       // REVIEW R7: laps picked for one combined suggestion (none: the selected lap)
    int max_iter = 40;
    // Worker.
    std::thread th;
    std::atomic<bool> busy{false}, cancel{false};
    std::mutex lock;
    std::string progress;
    float frac = 0;
    std::unique_ptr<tune::Replay> w_rp, w_ref;
    std::unique_ptr<tune::Analysis> w_an, w_after;
    std::unique_ptr<tune::Suggestion> w_sug;
    std::string w_err;
    bool w_done = false;
    // Send.
    bool engage_ok = false;
    char engage_text[16] = "";
    std::string send_msg;
};
Ui& ui() { static Ui u; return u; }

void join_worker() { Ui& u = ui(); if (u.th.joinable()) u.th.join(); }

void start_analyze() {
    Ui& u = ui();
    if (u.busy.load() || u.sel < 0 || u.sel >= int(u.laps.size())) return;
    join_worker();
    u.busy = true; u.cancel = false; u.w_done = false; u.w_err.clear(); u.progress = "replay"; u.frac = 0.1f;
    tune::Lap lap = u.laps[size_t(u.sel)];
    tune::RigModel rig = tune::rig_for_lap(u.rig, lap, tune::LapSettings(u.lap_mode));   // REVIEW R2: the CLI's rule
    u.th = std::thread([rig, lap]() {
        Ui& u = ui();
        std::unique_ptr<tune::Replay> rp(new tune::Replay()), ref;
        std::unique_ptr<tune::Analysis> an(new tune::Analysis());
        std::string err;
        bool ok = true;
        if (rig.shape.any()) {
            ref.reset(new tune::Replay()); tune::RigModel r0 = rig; r0.shape = tune::AxisShape();
            ok = tune::replay(r0, lap, *ref, err, tune::ReplayOpts(), &u.cancel);
        }
        if (ok) ok = tune::replay(rig, lap, *rp, err, tune::ReplayOpts(), &u.cancel);
        if (ok) { { std::lock_guard<std::mutex> g(u.lock); u.progress = "analysis"; u.frac = 0.7f; } tune::analyze(*rp, *an, ref.get()); }
        std::lock_guard<std::mutex> g(u.lock);
        if (ok) { u.w_rp = std::move(rp); u.w_ref = std::move(ref); u.w_an = std::move(an); } else u.w_err = err;
        u.w_done = true; u.busy = false;
    });
}
void start_suggest() {
    Ui& u = ui();
    if (u.busy.load() || u.sel < 0 || u.sel >= int(u.laps.size())) return;
    join_worker();
    u.busy = true; u.cancel = false; u.w_done = false; u.w_err.clear(); u.progress = "suggestion"; u.frac = 0;
    // REVIEW R7: the picked laps (one setting for all of them), or the selected lap; each with its own settings (R2).
    std::vector<tune::Lap> laps;
    u.sug_pick.resize(u.laps.size(), 0);
    for (size_t i = 0; i < u.laps.size(); ++i) if (u.sug_pick[i]) laps.push_back(u.laps[i]);
    if (laps.empty()) laps.push_back(u.laps[size_t(u.sel)]);
    std::vector<tune::RigModel> rigs;
    for (const tune::Lap& l : laps) rigs.push_back(tune::rig_for_lap(u.rig, l, tune::LapSettings(u.lap_mode)));
    for (tune::RigModel& r : rigs) r.shape = u.rig.shape;
    const int set = u.sug_set, it = u.max_iter;
    u.th = std::thread([rigs, laps, set, it]() {
        Ui& u = ui();
        std::unique_ptr<tune::Suggestion> sug(new tune::Suggestion());
        std::string err;
        std::vector<const tune::Lap*> lp; for (const tune::Lap& l : laps) lp.push_back(&l);
        bool ok = tune::suggest_laps(rigs, lp, set, *sug, err, [](const std::string& m, float f) { Ui& v = ui(); std::lock_guard<std::mutex> g(v.lock); v.progress = m; v.frac = f; }, &u.cancel, it);
        const tune::RigModel& rig = rigs[0]; const tune::Lap& lap = laps[0];
        std::unique_ptr<tune::Replay> r0(new tune::Replay()), r1(new tune::Replay());
        std::unique_ptr<tune::Analysis> a1(new tune::Analysis());
        if (ok) {   // the confirming replay of both lane sets
            tune::RigModel rz = rig; rz.shape = tune::AxisShape(); tune::RigModel r2 = rig; r2.shape = sug->best;
            ok = tune::replay(rz, lap, *r0, err, tune::ReplayOpts(), &u.cancel) && tune::replay(r2, lap, *r1, err, tune::ReplayOpts(), &u.cancel);
            if (ok) tune::analyze(*r1, *a1, r0.get());
        }
        std::lock_guard<std::mutex> g(u.lock);
        if (ok) { u.w_sug = std::move(sug); u.w_after = std::move(a1); } else u.w_err = err;
        u.w_done = true; u.busy = false;
    });
}
void take_results() {
    Ui& u = ui();
    std::lock_guard<std::mutex> g(u.lock);
    if (!u.w_done) return;
    u.w_done = false;
    if (!u.w_err.empty()) { u.msg = "failed: " + u.w_err; return; }
    if (u.w_an) { u.rp = std::move(u.w_rp); u.ref = std::move(u.w_ref); u.an = std::move(u.w_an); u.msg = "analysis done"; }
    if (u.w_sug) { u.sug = std::move(u.w_sug); u.after = std::move(u.w_after); u.msg = "suggestion done"; }
}

void load_lap_ui(const std::string& path) {
    Ui& u = ui();
    tune::Lap lap; std::string err;
    if (!tune::load_lap(path, u.rig, lap, err)) { u.msg = err; return; }
    u.laps.push_back(lap); u.sel = int(u.laps.size()) - 1; u.sug_pick.resize(u.laps.size(), 0);
    char b[512]; snprintf(b, sizeof(b), "loaded %s: %zu frames, %.1f s (%s)%s%s", lap.name.c_str(), lap.fr.size(), lap.seconds(), lap.kind.c_str(),
                          lap.arms.size() > 1 ? "; the log holds several arms, the first is taken" : "",
                          lap.shaped.empty() ? "" : "; WARNING: recorded with the link's shaping on, replayed as recorded (not shaped again)");
    u.msg = b;
}

// REVIEW R2: the lap settings rule (the same as the CLI's --lap-settings), shown on the Analyze and Suggest pages.
void lap_settings_choice() {
    Ui& u = ui();
    ImGui::TextUnformatted("Lap settings:"); ImGui::SameLine();
    ImGui::RadioButton("model (today's rig)", &u.lap_mode, 0); ImGui::SameLine();
    ImGui::RadioButton("as recorded (the lap's r14.log on top)", &u.lap_mode, 1);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The lap's own settings lines (cue, tune, tilt, run line) over the model; values you set by hand (USER) stay.");
}

// ── 1 Rig model ────────────────────────────────────────────────────
void tab_rig() {
    Ui& u = ui();
    ImGui::TextWrapped("Every parameter from the game to the arm angle, with where its value came from. Edit a value to override it (tag USER). "
                       "The model never writes the board or the drives; only the shaping and the governor setting can be sent (page 6, engage-gated).");
    HelpButton("wizard-rig", "The rig model: every parameter from game to arm, and its source tag");
    if (ImGui::Button("Take settings from the selected lap's r14.log") && u.sel >= 0) {
        const tune::Lap& l = u.laps[size_t(u.sel)];
        { const int n = u.rig.apply_log(l.path); u.msg = std::to_string(n) + " settings lines applied from " + l.name; g_app.settings_dirty = true; }
    }
    ImGui::SameLine();
    if (ImGui::Button("Read from the open R14 link")) {
        if (!g_app.r14.isOpen()) u.msg = "the R14 output is not open (nothing is opened here)";
        else {
            const R14LinkStatus st = g_app.r14.status();
            int n = 0;
            if (st.gear_known) { u.rig.gear = st.gear; u.rig.set_tag("board.gear", tune::Tag::BOARD); ++n; }
            if (st.limit_known) { u.rig.limit_deg = float(st.limit_md) / 1000.0f; u.rig.set_tag("board.limit_deg", tune::Tag::BOARD); ++n; }
            if (st.css_board >= 0) {   // board-wide: the css of whatever run follows (both sets)
                u.rig.lanes[0].css = u.rig.lanes[1].css = st.css_board; u.rig.set_tag("lanes0.css", tune::Tag::BOARD); u.rig.set_tag("lanes1.css", tune::Tag::BOARD); ++n;
            }
            if (!st.last_tilt.empty() && u.rig.apply_line(st.last_tilt, tune::Tag::BOARD)) ++n;
            if (!st.gov_board.empty() && u.rig.apply_line(st.gov_board, tune::Tag::BOARD)) ++n;   // build 34: the governor in force
            if (!st.cue_board.empty() && u.rig.apply_line(st.cue_board, tune::Tag::BOARD)) ++n;     // APP35: COM:CUE? (all-axis fields)
            if (!st.cueax_board.empty() && u.rig.apply_line(st.cueax_board, tune::Tag::BOARD)) ++n; // APP35, build 35: COM:CUEAX?
            u.msg = std::to_string(n) + " values read from the link's board replies"; g_app.settings_dirty = true;
        }
    }
    ImGui::SetNextItemWidth(420); ImGui::InputText("##pn", u.pn_path, sizeof(u.pn_path)); ImGui::SameLine();
    if (ImGui::Button("Load owner-confirmed Pn file")) { std::string err; u.msg = u.rig.load_pn_file(u.pn_path, err) ? "Pn file loaded" : "Pn file: " + err; if (err.empty()) g_app.settings_dirty = true; }
    ImGui::SameLine();
    if (ImGui::Button("Defaults")) { u.rig = tune::RigModel(); u.msg = "defaults"; g_app.settings_dirty = true; }
    ImGui::SameLine();
    if (ImGui::Button("Save to app settings")) { g_app.saveSettings(); u.msg = "saved (stewart_settings.json, tune_rig)"; }
    if (!u.rig.pn_file.empty()) ImGui::TextDisabled("Pn file %s (%s, %s)", u.rig.pn_file.c_str(), u.rig.pn_file_date.c_str(), u.rig.pn_file_source.c_str());
    else ImGui::TextDisabled("No owner-confirmed Pn file loaded: drive values are the design values (OWNER-STATED / ASSUMED tags).");
    ImGui::Text("Derived: %.3f pulses/deg, limit %d pulses, window %d, divergence ceiling %d, motor %.4f rpm per pps%s",
                u.rig.ppd(), u.rig.limit_counts(), u.rig.win_counts(), u.rig.div_counts(), u.rig.motor_rpm_per_pps(),
                u.rig.pn098 != u.rig.gear ? "   WARNING: Pn098 differs from the board gear" : "");
    if (u.rig.meas_scale_lin > 0) ImGui::Text("Board axis scale (CUE: reply, MEASURED): %.1f mm, %.2f deg", u.rig.meas_scale_lin, u.rig.meas_scale_ang);
    for (int s = 0; s < 2; ++s) {
        char nb[64]; snprintf(nb, sizeof(nb), "lane set %c name##ln%d", 'A' + s, s);
        char buf[96]; snprintf(buf, sizeof(buf), "%s", u.rig.lanes[s].name.c_str());
        ImGui::SetNextItemWidth(300); if (ImGui::InputText(nb, buf, sizeof(buf))) u.rig.lanes[s].name = buf;
    }
    std::vector<tune::ParamRef> ps = u.rig.params();
    std::string group;
    if (ImGui::BeginTable("rig", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY, ImVec2(0, 0))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("parameter", ImGuiTableColumnFlags_WidthFixed, 230);
        ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthFixed, 420);
        ImGui::TableSetupColumn("unit", ImGuiTableColumnFlags_WidthFixed, 120);
        ImGui::TableSetupColumn("source", ImGuiTableColumnFlags_WidthFixed, 120);
        ImGui::TableSetupColumn("where / effect");
        ImGui::TableHeadersRow();
        for (const tune::ParamRef& p : ps) {
            if (group != p.group) {
                group = p.group;
                ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextColored(ImVec4(0.05f, 0.65f, 0.91f, 1), "%s", p.group);
            }
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(p.label);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", p.key.c_str());
            ImGui::TableNextColumn();
            ImGui::PushID(p.key.c_str());
            bool ch = false;
            const float w = p.count == 6 ? 66.0f : 120.0f;
            for (int i = 0; i < p.count; ++i) {
                if (i) ImGui::SameLine(0, 3);
                ImGui::PushID(i); ImGui::SetNextItemWidth(w);
                if (p.type == 'f') ch |= ImGui::InputFloat("##v", static_cast<float*>(p.p) + i, 0, 0, "%.4g");
                else ch |= ImGui::InputInt("##v", static_cast<int*>(p.p) + i, 0, 0);
                if (p.count == 6 && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tune::kAxisName[i]);
                ImGui::PopID();
            }
            ImGui::PopID();
            if (ch) { u.rig.set_tag(p.key, tune::Tag::USER); g_app.settings_dirty = true; }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(p.unit);
            ImGui::TableNextColumn();
            const tune::Tag t = u.rig.tag(p.key);
            const ImVec4 c = t == tune::Tag::ASSUMED ? ImVec4(0.95f, 0.6f, 0.2f, 1) : t == tune::Tag::USER ? ImVec4(0.6f, 0.8f, 1, 1) :
                             (t == tune::Tag::MEASURED || t == tune::Tag::BOARD || t == tune::Tag::LOG) ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(0.8f, 0.8f, 0.8f, 1);
            ImGui::TextColored(c, "%s", tune::tag_name(t));
            ImGui::TableNextColumn(); ImGui::TextUnformatted(p.note);
        }
        ImGui::EndTable();
    }
}

// ── 2 Governor ─────────────────────────────────────────────────────
// The build-34 pose governor as a wizard feature ("another feature, enabled in the wizard with documentation as to
// what it's doing, but disableable"). Everything here edits the rig model (SIMULATION); only page 6 sends it, engage-gated.
void gov_mark(const char* key) { ui().rig.set_tag(key, tune::Tag::USER); g_app.settings_dirty = true; }
void gov_plot(const tune::Replay& r, const tune::Analysis& a) {
    if (!r.gov_on || r.ev.empty()) return;
    const size_t N = r.ev.size(), step = std::max<size_t>(1, N / 20000);
    std::vector<double> t, req, gov, f0, f1, f2;
    int show[3] = {2, 1, 0};   // device z (heave), y (app surge), x (app sway)
    if (ImPlot::BeginPlot("Requested (grey) against governed pose", ImVec2(-1, 300))) {
        ImPlot::SetupAxes("lap time (s)", "mm", 0, ImPlotAxisFlags_AutoFit);
        for (int d : show) {
            t.clear(); req.clear(); gov.clear();
            for (size_t k = 0; k < N; k += step) { t.push_back(double(r.ev[k].t_us) * 1e-6); req.push_back(r.ev[k].pose[d]); gov.push_back(r.ev[k].gpose[d]); }
            const int ax = tune::kDevToApp[d];
            ImPlot::SetNextLineStyle(ImVec4(0.6f, 0.6f, 0.6f, 1)); ImPlot::PlotLine((std::string(tune::kAxisName[ax]) + " requested").c_str(), t.data(), req.data(), int(t.size()));
            ImPlot::SetNextLineStyle(kAxisCol[ax]); ImPlot::PlotLine((std::string(tune::kAxisName[ax]) + " governed").c_str(), t.data(), gov.data(), int(t.size()));
        }
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("Fraction kept per give-up group (1 = nothing given up)", ImVec2(-1, 180))) {
        ImPlot::SetupAxes("lap time (s)", nullptr, 0, 0);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05, ImPlotCond_Always);
        t.clear(); f0.clear(); f1.clear(); f2.clear();
        for (size_t k = 0; k < N; k += step) { t.push_back(double(r.ev[k].t_us) * 1e-6); f0.push_back(r.ev[k].gs[0]); f1.push_back(r.ev[k].gs[1]); f2.push_back(r.ev[k].gs[2]); }
        ImPlot::PlotLine("first group", t.data(), f0.data(), int(t.size()));
        ImPlot::PlotLine("second group", t.data(), f1.data(), int(t.size()));
        ImPlot::PlotLine("last group", t.data(), f2.data(), int(t.size()));
        ImPlot::EndPlot();
    }
    (void)a;
}
void gov_results(const tune::Replay& r, const tune::Analysis& a) {
    if (!a.gov.on) { ImGui::TextDisabled("This analysis ran with the governor off. Turn it on above and analyze again (page 4) to see what it gives up."); return; }
    for (const std::string& t : a.gov.lines) ImGui::BulletText("%s", t.c_str());
    if (ImGui::BeginTable("govax", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        for (const char* h : {"axis", "motion delivered", "given up mean", "p99", "most", "at"}) ImGui::TableSetupColumn(h);
        ImGui::TableHeadersRow();
        for (int i = 0; i < 6; ++i) {
            const tune::GovAxis& A = a.gov.ax[i]; const char* u = i < 3 ? "mm" : "deg";
            ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[i], "%s", tune::kAxisName[i]);
            ImGui::TableNextColumn(); ImGui::Text("%.1f %%", A.delivered * 100.0);
            ImGui::TableNextColumn(); ImGui::Text("%.2f %s", A.mean, u);
            ImGui::TableNextColumn(); ImGui::Text("%.2f %s", A.p99, u);
            ImGui::TableNextColumn(); ImGui::Text("%.1f %s", A.max, u);
            ImGui::TableNextColumn(); ImGui::Text("%.2f s", A.t_max);
        }
        ImGui::EndTable();
    }
    gov_plot(r, a);
}
void tab_governor() {
    Ui& u = ui(); tune::RigModel& g = u.rig;
    ImGui::TextWrapped("The pose governor (firmware build 34, COM:GOV) sits between the pose stage and the IK. When the pose the game asks for is more than "
                       "the six arms can do inside 500k pps, or would take an arm past its travel, it does a portion of it: it gives up axes in the order "
                       "below (default heave first, then surge and sway, rotations last) and hands every arm ONE real pose. The arms then never split "
                       "apart (no divergence end) and no axis moves the wrong way. Without it, each arm is held back on its own by its lane rules, the six "
                       "arms disagree, and the seat briefly takes a pose nobody asked for.");
    HelpButton("governor", "What the governor does, with the measured and simulated numbers");
    ImGui::Spacing();
    bool on = g.gov_on != 0;
    ImGui::SetWindowFontScale(1.2f);
    if (ImGui::Checkbox("Governor ON (in the rig model)", &on)) { g.gov_on = on ? 1 : 0; gov_mark("gov.on"); }
    ImGui::SetWindowFontScale(1.0f);
    ImGui::SameLine(); ImGui::TextDisabled("OFF by default: the board boots with it off, and page 6 sends it only with ENGAGE, to a build-34 board.");
    ImGui::TextColored(g.gov_on ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(0.8f, 0.8f, 0.8f, 1), "%s", g.gov_text().c_str());
    std::string why;
    if (!g.gov_valid(&why)) ImGui::TextColored(ImVec4(1, 0.45f, 0.4f, 1), "The board would refuse this setting: %s", why.c_str());
    ImGui::Separator();
    ImGui::TextUnformatted("Give-up order (who yields first when the arms cannot do everything):");
    HelpButton("governor-settings", "Give-up order: 1st is trimmed first; the last group is kept longest. Default: heave, then surge+sway, rotations last.");
    if (ImGui::Button("Heave first (default)")) { const int32_t d[6] = {1, 1, 0, 2, 2, 2}; for (int i = 0; i < 6; ++i) g.gov_groups[i] = d[i]; gov_mark("gov.groups"); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("110222: heave first, then surge and sway, rotations last. SIMULATION (FIX34, 12 laps, gain 1.0): 95.0 %% of heave delivered, rotations never given up.");
    ImGui::SameLine();
    if (ImGui::Button("One fraction for all")) { for (int i = 0; i < 6; ++i) g.gov_groups[i] = 0; gov_mark("gov.groups"); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("000000: every axis scaled together. SIMULATION (DESIGN T4, gain 1.0): 0.9 mm less heave error, but surge and sway are trimmed too (1.8 mm p99).");
    ImGui::SameLine();
    if (ImGui::Button("Rotations first")) { const int32_t d[6] = {2, 2, 1, 0, 0, 0}; for (int i = 0; i < 6; ++i) g.gov_groups[i] = d[i]; gov_mark("gov.groups"); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("221000: rotations yield first, heave is kept. SIMULATION (DESIGN T4): worse on every figure; it bends the platform the way clipping does.");
    static const char* const kOrd[3] = {"1st (yields first)", "2nd", "3rd (kept longest)"};
    for (int d = 0; d < 6; ++d) {
        if (d % 3) ImGui::SameLine(0, 18);
        ImGui::SetNextItemWidth(160);
        int v = g.gov_groups[d] < 0 || g.gov_groups[d] > 2 ? 0 : g.gov_groups[d];
        if (ImGui::Combo((std::string(tune::kAxisName[tune::kDevToApp[d]]) + "##gg" + std::to_string(d)).c_str(), &v, kOrd, 3)) { g.gov_groups[d] = v; gov_mark("gov.groups"); }
    }
    ImGui::Separator();
    ImGui::SetNextItemWidth(260);
    if (ImGui::SliderInt("fade-back rate (1/s)", &g.gov_rise, 1, 1000, "%d /s", ImGuiSliderFlags_Logarithmic)) gov_mark("gov.rise");
    HelpButton("governor-settings", "How fast a trimmed axis comes back. 25/s = from 0 back to full in 40 ms (default). 100/s: quicker, about 0.7 mm less heave error at gain 1.0; 8/s: smoother, about 1.1 mm more (SIMULATION, DESIGN T4).");
    ImGui::SetNextItemWidth(260);
    if (ImGui::SliderInt("return time constant (ms)", &g.gov_tau_ms, 20, 1000, "%d ms", ImGuiSliderFlags_Logarithmic)) gov_mark("gov.tau_ms");
    HelpButton("governor-settings", "How fast what was given up is caught up again, never against the request's own motion. 30 ms gives the least give-up; 100 or 300 ms only add lag (SIMULATION, DESIGN T4).");
    ImGui::SetNextItemWidth(260);
    if (ImGui::SliderInt("budget share (use, per mille)", &g.gov_use_pm, 100, 1000)) gov_mark("gov.use_pm");
    HelpButton("governor-settings", "How much of the 500k step budget it plans to. 950 is the floor that keeps the lanes untouched: at 1000 the IK's curvature makes the lanes clip again (14,623 lane misses at gain 1.0, SIMULATION).");
    ImGui::SetNextItemWidth(260);
    if (ImGui::InputInt("budget period (us; 0 = nominal 4 ms)", &g.gov_per_us, 100, 500)) gov_mark("gov.per_us");
    HelpButton("governor-settings", "The time between evaluations its budget is sized for. 5500 us: the board's measured period with the governor on is 6.0 ms median, 5.58 ms p05 (MEASURED). 5000 is the conservative choice; less than the real period brings lane misses back.");
    ImGui::SetNextItemWidth(260);
    if (ImGui::InputInt("speed it plans to (pps; 0 = the lanes' vmax)", &g.gov_vmax, 10000, 50000)) gov_mark("gov.vmax");
    ImGui::SetNextItemWidth(260);
    if (ImGui::InputInt("travel edge margin (milli-deg)", &g.gov_edge_md, 100, 500)) gov_mark("gov.edge_md");
    HelpButton("governor-settings", "It keeps every arm this far inside the run window: 500 = 59.5 deg at a 60 deg limit. At the edge, a still heave eases toward neutral so sway can still be done.");
    ImGui::SetNextItemWidth(260);
    if (ImGui::InputInt("replay evaluation divider (model only)", &g.gov_sim_div, 1, 2)) gov_mark("gov.sim_div");
    HelpButton("governor-settings", "Model only, never sent: with the governor on the board evaluates every ~6.0 ms (MEASURED), so the replay uses divider 12 (6 ms), as the FIX34 simulations did. 0 = pose.div.");
    if (ImGui::Button("Governor defaults (keeps on/off)")) {
        const tune::RigModel d; const int32_t keep = g.gov_on;
        g.gov_use_pm = d.gov_use_pm; g.gov_rise = d.gov_rise; g.gov_tau_ms = d.gov_tau_ms; for (int i = 0; i < 6; ++i) g.gov_groups[i] = d.gov_groups[i];
        g.gov_edge_md = d.gov_edge_md; g.gov_vmax = d.gov_vmax; g.gov_per_us = d.gov_per_us; g.gov_sim_div = d.gov_sim_div; g.gov_on = keep;
        for (const char* k : {"gov.use_pm", "gov.rise", "gov.tau_ms", "gov.groups", "gov.edge_md", "gov.vmax", "gov.per_us", "gov.sim_div"}) g.tags.erase(k);
        g_app.settings_dirty = true;
    }
    ImGui::SameLine();
    const bool can = u.sel >= 0 && !u.busy.load();
    if (!can) ImGui::BeginDisabled();
    if (ImGui::Button("Analyze the selected lap with this setting")) start_analyze();
    if (!can) ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.6f, 0.8f, 1, 1), "What it gave up on the analysed lap (SIMULATION):");
    if (u.an && u.an->valid && u.rp) gov_results(*u.rp, *u.an);
    else ImGui::TextDisabled("No analysis yet (pick a lap on page 3, then analyze).");
}

// ── 2 Laps ─────────────────────────────────────────────────────────
void tab_laps() {
    Ui& u = ui();
    ImGui::TextUnformatted("Record from the game (the active plugin's stream, the same samples the R14 link gets):");
    HelpButton("wizard-laps", "Recording or loading a lap");
    if (!tune::capture_active()) { if (ImGui::Button("Start recording")) { tune::capture_start(); u.msg = "recording the plugin stream"; } }
    else {
        if (ImGui::Button("Stop and save")) {
            tune::capture_stop();
            char name[64]; const time_t now = time(nullptr); strftime(name, sizeof(name), "lap-%Y%m%d-%H%M%S.log", localtime(&now));
            const std::string path = std::string(u.cap_dir) + "\\" + name;
#ifdef _WIN32
            _mkdir(u.cap_dir);
#endif
            std::string err;
            if (tune::capture_save(path, err)) load_lap_ui(path); else u.msg = "capture: " + err;
        }
        ImGui::SameLine(); ImGui::Text("recording: %zu samples", tune::capture_count());
    }
    ImGui::SameLine(); ImGui::SetNextItemWidth(360); ImGui::InputText("folder##cap", u.cap_dir, sizeof(u.cap_dir));
    ImGui::Separator();
    ImGui::SetNextItemWidth(600); ImGui::InputText("##lap", u.lap_path, sizeof(u.lap_path)); ImGui::SameLine();
    if (ImGui::Button("Load lap")) load_lap_ui(u.lap_path);
    ImGui::TextDisabled("An r14.log (its COM:RAW lines, the exact board input; a wizard capture too).");
    ImGui::TextUnformatted("Recorded laps:");
    for (size_t i = 0; i < sizeof(kKnownLaps) / sizeof(kKnownLaps[0]); ++i) {
        if (i % 6) ImGui::SameLine();
        if (ImGui::SmallButton(kKnownLaps[i].name)) load_lap_ui(kKnownLaps[i].path);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kKnownLaps[i].path);
    }
    ImGui::Separator();
    if (ImGui::BeginTable("laps", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        ImGui::TableSetupColumn("lap"); ImGui::TableSetupColumn("kind"); ImGui::TableSetupColumn("frames"); ImGui::TableSetupColumn("seconds"); ImGui::TableSetupColumn("path");
        ImGui::TableHeadersRow();
        for (size_t i = 0; i < u.laps.size(); ++i) {
            const tune::Lap& l = u.laps[i];
            ImGui::TableNextRow(); ImGui::TableNextColumn();
            if (ImGui::Selectable((l.name + "##" + std::to_string(i)).c_str(), u.sel == int(i), ImGuiSelectableFlags_SpanAllColumns)) u.sel = int(i);
            ImGui::TableNextColumn(); ImGui::Text("%s%s", l.kind.c_str(), l.app_applied ? " (COM:RAW)" : "");
            ImGui::TableNextColumn(); ImGui::Text("%zu", l.fr.size());
            ImGui::TableNextColumn(); ImGui::Text("%.1f", l.seconds());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(l.path.c_str());
        }
        ImGui::EndTable();
    }
}

// ── 3 Analyze ──────────────────────────────────────────────────────
void plot_budget(const tune::Analysis& a, int s, const tune::RigModel& rig, const char* id) {
    static const char* const names[7] = {"travel", "speed", "w20", "accel", "w100", "drive speed", "drive FE"};
    double v[7 * 6];
    for (int m = 0; m < 7; ++m) for (int arm = 0; arm < 6; ++arm) {
        const tune::Budget& b = a.bud[s][arm];
        const double x[7] = {b.travel, b.speed, b.w20, b.acc, b.w100, b.drv_speed, b.drv_fe};
        v[m * 6 + arm] = x[m] * 100.0;
    }
    if (ImPlot::BeginPlot(id, ImVec2(-1, 300))) {
        static const double ticks[6] = {0, 1, 2, 3, 4, 5};
        static const char* const lab[6] = {"arm 0", "arm 1", "arm 2", "arm 3", "arm 4", "arm 5"};
        ImPlot::SetupAxes(nullptr, "% of limit (demand)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisTicks(ImAxis_X1, ticks, 6, lab);
        ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
        ImPlot::PlotBarGroups(names, v, 7, 6, 0.8);
        const double lines[2] = {100.0, (1.0 - rig.margin) * 100.0};
        ImPlot::PlotInfLines("limit / 1-margin", lines, 2, ImPlotInfLinesFlags_Horizontal);
        ImPlot::EndPlot();
    }
}
void plot_blame(const tune::Analysis& a, int s, const tune::RigModel& rig) {
    double tot = 0; for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) tot += a.blame[s][i][b];
    double v[3 * 6];
    for (int b = 0; b < 3; ++b) for (int i = 0; i < 6; ++i) v[b * 6 + i] = tot > 0 ? a.blame[s][i][b] / tot * 100.0 : 0.0;
    char b0[32], b1[32], b2[32];
    const char* names[3] = {tune::band_name(0, rig, b0, 32), tune::band_name(1, rig, b1, 32), tune::band_name(2, rig, b2, 32)};
    if (ImPlot::BeginPlot("What causes the limit demand (axis x band)", ImVec2(-1, 260))) {
        static const double ticks[6] = {0, 1, 2, 3, 4, 5};
        ImPlot::SetupAxes(nullptr, "% of weighted demand", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisTicks(ImAxis_X1, ticks, 6, tune::kAxisName);
        ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
        ImPlot::PlotBarGroups(names, v, 3, 6, 0.6, 0, ImPlotBarGroupsFlags_Stacked);
        ImPlot::EndPlot();
    }
}
void plot_timeline(const tune::Analysis& a, int s, double lap_s) {
    if (ImPlot::BeginPlot("Events (colour = axis blamed) and maneuvers", ImVec2(-1, 340))) {
        static const char* rows[tune::EV_COUNT]; static double rt[tune::EV_COUNT];
        for (int t = 0; t < tune::EV_COUNT; ++t) { rows[t] = tune::ev_name(t); rt[t] = t; }
        ImPlot::SetupAxes("lap time (s)", nullptr, 0, ImPlotAxisFlags_Invert);
        ImPlot::SetupAxesLimits(0, std::max(1.0, lap_s), -1.5, tune::EV_COUNT, ImPlotCond_Once);
        ImPlot::SetupAxisTicks(ImAxis_Y1, rt, tune::EV_COUNT, rows);
        ImDrawList* dl = ImPlot::GetPlotDrawList();
        ImPlot::PushPlotClipRect();
        for (const tune::Segment& sg : a.segs) {
            const ImVec2 p0 = ImPlot::PlotToPixels(sg.t0, -1.4), p1 = ImPlot::PlotToPixels(sg.t1, -0.6);
            dl->AddRectFilled(ImVec2(p0.x, std::min(p0.y, p1.y)), ImVec2(std::max(p1.x, p0.x + 1), std::max(p0.y, p1.y)), ImGui::GetColorU32(kManCol[sg.m]));
        }
        auto draw = [&](const tune::Event& e) {
            const int c = e.dof >= 0 ? e.dof : 0;
            const ImVec2 p0 = ImPlot::PlotToPixels(e.t0, e.type - 0.3), p1 = ImPlot::PlotToPixels(e.t1, e.type + 0.3);
            dl->AddRectFilled(ImVec2(p0.x, std::min(p0.y, p1.y)), ImVec2(std::max(p1.x, p0.x + 2), std::max(p0.y, p1.y)), ImGui::GetColorU32(kAxisCol[c]));
        };
        for (const tune::Event& e : a.cue_ev) draw(e);
        for (const tune::Event& e : a.ev[s]) draw(e);
        ImPlot::PopPlotClipRect();
        ImPlot::EndPlot();
    }
    for (int i = 0; i < 6; ++i) { if (i) ImGui::SameLine(); ImGui::ColorButton(tune::kAxisName[i], kAxisCol[i], ImGuiColorEditFlags_NoTooltip, ImVec2(12, 12)); ImGui::SameLine(); ImGui::TextUnformatted(tune::kAxisName[i]); }
    for (int m = 0; m < tune::MAN_COUNT; ++m) {
        if (m) ImGui::SameLine();
        ImVec4 c = kManCol[m]; c.w = 1; ImGui::ColorButton(tune::man_name(m), c, ImGuiColorEditFlags_NoTooltip, ImVec2(12, 12)); ImGui::SameLine(); ImGui::TextUnformatted(tune::man_name(m));
    }
}
void plot_spectra(const tune::Analysis& a) {
    if (a.spec_f.size() < 3) return;
    if (ImPlot::BeginPlot("Cue output spectrum per axis", ImVec2(-1, 260))) {
        ImPlot::SetupAxes("Hz", "%^2/Hz", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10); ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
        for (int i = 0; i < 6; ++i) { ImPlot::SetNextLineStyle(kAxisCol[i]); ImPlot::PlotLine(tune::kAxisName[i], a.spec_f.data() + 1, a.spec_cue[i].data() + 1, int(a.spec_f.size()) - 1); }
        ImPlot::EndPlot();
    }
    if (a.spec_fa.size() >= 3 && ImPlot::BeginPlot("Arm angle spectrum", ImVec2(-1, 260))) {
        static const char* const arms[6] = {"arm 0", "arm 1", "arm 2", "arm 3", "arm 4", "arm 5"};
        ImPlot::SetupAxes("Hz", "deg^2/Hz", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10); ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
        for (int i = 0; i < 6; ++i) ImPlot::PlotLine(arms[i], a.spec_fa.data() + 1, a.spec_arm[i].data() + 1, int(a.spec_fa.size()) - 1);
        ImPlot::EndPlot();
    }
}
void tab_analyze() {
    Ui& u = ui();
    const bool can = u.sel >= 0 && !u.busy.load();
    if (!can) ImGui::BeginDisabled();
    if (ImGui::Button("Analyze the selected lap")) start_analyze();
    if (!can) ImGui::EndDisabled();
    ImGui::SameLine(); ImGui::TextDisabled("SIMULATION: the board's own cue / pose / governor / IK / lane code (app/src/r14fw) with the rig model.");
    HelpButton("wizard-analyze", "What the Analyze page shows and how to read it");
    lap_settings_choice();
    { ImGui::SameLine(); bool b = u.rig.lanes[0].enabled != 0;
      if (ImGui::Checkbox("also replay set A (190k comparison)", &b)) { u.rig.lanes[0].enabled = b ? 1 : 0; u.rig.set_tag("lanes0.enabled", tune::Tag::USER); g_app.settings_dirty = true; } }
    if (!u.an || !u.an->valid || !u.rp) { ImGui::TextUnformatted("No analysis yet."); return; }
    const tune::Analysis& a = *u.an; const tune::Replay& r = *u.rp;
    ImGui::Text("Lap %s, %.1f s; replay %.2f s; shaping: %s", r.lap_name.c_str(), r.lap_s, r.wall_s, r.rig.shape.text().c_str());
    ImGui::TextColored(r.gov_on ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(0.75f, 0.75f, 0.75f, 1), "governor: %s%s", r.rig.gov_text().c_str(),
                       r.gov_on ? (" (replayed at " + std::to_string(r.eval_div) + " x 500 us evaluations)").c_str() : "");
    ImGui::TextColored(ImVec4(0.6f, 0.8f, 1, 1), "settings: %s", r.rig.settings_src.c_str());
    if (!r.lap_shaped.empty()) ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "recorded with the link's shaping on (EV shape %s): replayed as recorded, the model's shaping not applied again", r.lap_shaped.c_str());
    if (a.stream_gaps) ImGui::TextColored(ImVec4(0.95f, 0.7f, 0.3f, 1), "stream: %u gaps in the frame index (%u frames skipped, %u repeated, %u stalls): the game / USB, not an axis; events on them are not blamed",
                                          a.stream_gaps, a.stream_frames_skipped, a.stream_dups, a.stream_stalls);
    for (int s = 0; s < 2; ++s) {
        const tune::LaneRun& L = r.lane[s];
        if (!L.ran) {
            if (L.refused.empty()) ImGui::TextDisabled("set %c %s: off (the comparison; 500k is the target)", 'A' + s, L.ls.name.c_str());
            else ImGui::Text("set %c %s: not replayed, the board refuses the run line (%s)", 'A' + s, L.ls.name.c_str(), L.refused.c_str());
            continue;
        }
        ImGui::TextColored(a.ok[s] ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "set %c %s: %s - worst budget %.0f %% (aim at most %.0f %%), %d hard events, spread max %d / %d   [settings: %s]",
                           'A' + s, L.ls.name.c_str(), a.ok[s] ? "inside every limit" : "OUTSIDE", a.worst[s] * 100, (1 - r.rig.margin) * 100, a.hard[s], L.spread_max, L.div_judge,
                           tune::lap_settings_name(r.rig.settings_src.rfind("as recorded", 0) == 0 ? tune::LapSettings::RECORDED : tune::LapSettings::MODEL));
        if (a.stream_gaps)
            ImGui::TextColored(a.ok_ex_gap[s] ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "      with the stream gaps left out: %s, worst %.0f %%; %d events on a gap (%d hard); evaluations left out: speed %.0f %%, w100 %.0f %%",
                               a.ok_ex_gap[s] ? "inside" : "OUTSIDE", a.worst_ex_gap[s] * 100, a.events_on_gap[s], a.hard_on_gap[s], a.gap_ex_frac[0] * 100, a.gap_ex_frac[3] * 100);
    }
    ImGui::TextDisabled("The margin covers model error (GATE c3): 88-90 %% is at the edge, not spare capacity.");
    ImGui::RadioButton("show set A", &u.view_set, 0); ImGui::SameLine(); ImGui::RadioButton("show set B", &u.view_set, 1);
    const int s = u.view_set;
    if (!((a.lane_mask >> s) & 1)) return;
    ImGui::SetNextItemWidth(500); ImGui::InputText("##rdir", u.report_dir, sizeof(u.report_dir)); ImGui::SameLine();
    if (ImGui::Button("Write report (numbers + SVG graphs)")) {
        std::string err; std::vector<std::string> files;
        u.msg = tune::write_report(u.report_dir, r, a, u.sug ? u.sug.get() : nullptr, u.after ? u.after.get() : nullptr, err, &files) ? "report written: " + std::to_string(files.size()) + " files" : "report: " + err;
    }
    if (ImGui::BeginTabBar("antabs")) {
        if (ImGui::BeginTabItem("Where and why")) {
            for (const std::string& t : a.axis_lines[s]) ImGui::BulletText("%s", t.c_str());
            ImGui::Separator();
            for (const std::string& t : a.lines[s]) ImGui::TextWrapped("%s", t.c_str());
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Budgets")) {
            plot_budget(a, s, r.rig, "Budget use per arm");
            if (ImGui::BeginTable("bud", 9, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
                for (const char* h : {"arm", "travel", "speed", "w20", "accel", "w100", "drive speed", "drive FE", "lane hits r/a/w/d/c"}) ImGui::TableSetupColumn(h);
                ImGui::TableHeadersRow();
                for (int arm = 0; arm < 6; ++arm) {
                    const tune::Budget& b = a.bud[s][arm]; const tune::LaneRun& L = r.lane[s];
                    ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::Text("%d", arm);
                    int col = 0;
                    for (double v : {b.travel, b.speed, b.w20, b.acc, b.w100, b.drv_speed, b.drv_fe}) {
                        ImGui::TableNextColumn();
                        if (col++ == 5 && !b.drv_speed_judged) {   // REVIEW R3: the rate cap seen again, not judged
                            ImGui::TextDisabled("%.0f %% (= rate cap)", v * 100);
                            if (ImGui::IsItemHovered()) ImGui::SetTooltip("vmax is at or below Pn051 in rpm: the delivered speed cannot pass Pn051. Shown, not judged.");
                            continue;
                        }
                        ImGui::TextColored(v > 1 ? ImVec4(1, 0.45f, 0.4f, 1) : v > 1 - r.rig.margin ? ImVec4(0.95f, 0.7f, 0.3f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1), "%.0f %%", v * 100);
                    }
                    ImGui::TableNextColumn(); ImGui::Text("%u/%u/%u/%u/%u", L.hits[arm][0], L.hits[arm][1], L.hits[arm][2], L.hits[arm][3], L.hits[arm][4]);
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Cause")) { plot_blame(a, s, r.rig); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Timeline")) { plot_timeline(a, s, r.lap_s); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Spectra")) { plot_spectra(a); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Governor")) { gov_results(r, a); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Events")) {
            if (ImGui::BeginTable("evs", 9, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders | ImGuiTableFlags_ScrollY, ImVec2(0, 420))) {
                for (const char* h : {"t (s)", "event", "arm/axis", "peak", "blocks", "axis blamed", "band", "share", "maneuver"}) ImGui::TableSetupColumn(h);
                ImGui::TableSetupScrollFreeze(0, 1); ImGui::TableHeadersRow();
                char bb[32];
                auto row = [&](const tune::Event& e) {
                    ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::Text("%.2f", e.tp);
                    ImGui::TableNextColumn(); ImGui::TextColored(tune::ev_hard(e.type) ? ImVec4(1, 0.45f, 0.4f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1), "%s%s", tune::ev_name(e.type), e.stream_gap && e.type != tune::EV_STREAM_GAP ? " (on stream gap)" : "");
                    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tune::ev_meaning(e.type));
                    if (e.type == tune::EV_STREAM_GAP || e.stream_gap) {   // REVIEW R5: the stream, not an axis
                        ImGui::TableNextColumn(); ImGui::TextUnformatted(e.arm >= 0 ? ("arm " + std::to_string(e.arm)).c_str() : "stream");
                        ImGui::TableNextColumn(); if (e.type == tune::EV_STREAM_GAP) ImGui::Text("%d frames", e.stream_gap); else ImGui::Text("%.0f %%", e.peak * 100);
                        ImGui::TableNextColumn(); ImGui::Text("%d", e.count);
                        ImGui::TableNextColumn(); ImGui::TextDisabled("stream (not an axis)");
                        ImGui::TableNextColumn(); ImGui::TextUnformatted("-");
                        ImGui::TableNextColumn(); ImGui::TextUnformatted("-");
                        ImGui::TableNextColumn(); ImGui::TextUnformatted(tune::man_name(e.maneuver));
                        return;
                    }
                    ImGui::TableNextColumn(); if (e.arm >= 0) ImGui::Text("arm %d", e.arm); else ImGui::Text("%s", tune::kAxisName[e.axis < 0 ? 0 : e.axis]);
                    ImGui::TableNextColumn(); ImGui::Text("%.0f %%", e.peak * 100);
                    ImGui::TableNextColumn(); ImGui::Text("%d", e.count);
                    ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[e.dof < 0 ? 0 : e.dof], "%s", tune::kAxisName[e.dof < 0 ? 0 : e.dof]);
                    ImGui::TableNextColumn(); ImGui::TextUnformatted(tune::band_name(e.band, r.rig, bb, sizeof(bb)));
                    ImGui::TableNextColumn(); ImGui::Text("%.0f %%", e.share * 100);
                    ImGui::TableNextColumn(); ImGui::TextUnformatted(tune::man_name(e.maneuver));
                };
                for (const tune::Event& e : a.cue_ev) row(e);
                for (const tune::Event& e : a.ev[s]) row(e);
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
}

// ── 4 Suggest ──────────────────────────────────────────────────────
void tab_suggest() {
    Ui& u = ui();
    ImGui::TextDisabled("Page help"); HelpButton("wizard-suggest", "How the suggestion picks per-axis gain and low-pass");
    ImGui::TextWrapped("Per-axis gain and low-pass on the app side (the only per-axis lever without new firmware): the axis and band that cause the most "
                       "limit demand are detuned or filtered one step at a time, each step a full replay, until every arm is inside its limits with the margin; "
                       "then each changed axis is backed off while it still fits. No hard stop, the rider is not slowed: the shaping changes what is asked of the arms.");
    lap_settings_choice();
    ImGui::RadioButton("against set B (500k target)", &u.sug_set, 1); ImGui::SameLine(); ImGui::RadioButton("against set A (comparison)", &u.sug_set, 0);
    ImGui::SameLine(); ImGui::SetNextItemWidth(120); if (ImGui::SliderFloat("margin", &u.rig.margin, 0.0f, 0.4f, "%.2f")) u.rig.set_tag("ana.margin", tune::Tag::USER);
    ImGui::SameLine(); ImGui::SetNextItemWidth(120); ImGui::SliderInt("max steps", &u.max_iter, 5, 80);
    // REVIEW R7: one setting for several laps. None ticked: the selected lap only.
    u.sug_pick.resize(u.laps.size(), 0);
    int picked = 0; for (char c : u.sug_pick) picked += c ? 1 : 0;
    ImGui::Text("Laps for one combined setting (none ticked: the selected lap only; %d ticked):", picked);
    for (size_t i = 0; i < u.laps.size(); ++i) {
        bool b = u.sug_pick[i] != 0; ImGui::SameLine();
        if (ImGui::Checkbox((u.laps[i].name + "##sp" + std::to_string(i)).c_str(), &b)) u.sug_pick[i] = b ? 1 : 0;
    }
    const bool can = u.sel >= 0 && !u.busy.load();
    if (!can) ImGui::BeginDisabled();
    if (ImGui::Button(picked > 1 ? "Suggest one setting for the ticked laps" : "Suggest (for this lap)")) start_suggest();
    if (!can) ImGui::EndDisabled();
    ImGui::SameLine(); ImGui::TextDisabled("aim at most %.0f %%: the margin covers model error (GATE c3)", (1 - u.rig.margin) * 100);
    if (!u.sug || !u.sug->valid) return;
    const tune::Suggestion& g = *u.sug;
    ImGui::TextColored(ImVec4(0.6f, 0.8f, 1, 1), "%s", g.scope.c_str());
    ImGui::TextColored(g.feasible ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "%s", g.summary.c_str());
    if (ImGui::BeginTable("sg", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        for (const char* h : {"axis", "gain", "low-pass", "amplitude kept", "lag", "shape match"}) ImGui::TableSetupColumn(h);
        ImGui::TableHeadersRow();
        for (int i = 0; i < 6; ++i) {
            ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[i], "%s", tune::kAxisName[i]);
            ImGui::TableNextColumn(); ImGui::Text("%.2f", g.best.gain[i]);
            ImGui::TableNextColumn(); if (g.best.lp_hz[i] > 0) ImGui::Text("%.2f Hz", g.best.lp_hz[i]); else ImGui::TextUnformatted("off");
            ImGui::TableNextColumn(); ImGui::Text("%.0f %%", g.amp_kept[i] * 100);
            ImGui::TableNextColumn(); ImGui::Text("%.0f ms", g.lag_ms[i]);
            ImGui::TableNextColumn(); ImGui::Text("%.0f %%", g.kept[i] * 100);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("1 - nrmse against the unshaped cue: the lag counts as loss (REVIEW R4). Amplitude kept is how much of the motion is still there.");
        }
        ImGui::EndTable();
    }
    if (g.laps.size() > 1 && ImGui::BeginTable("sgl", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        for (const char* h : {"lap", "stream gaps left out", "counting gaps", "hard", "settings"}) ImGui::TableSetupColumn(h);
        ImGui::TableHeadersRow();
        for (const tune::SuggestLap& l : g.laps) {
            ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(l.name.c_str());
            ImGui::TableNextColumn(); ImGui::TextColored(l.ok ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "%s %.0f %%", l.ok ? "inside" : "OUTSIDE", l.worst * 100);
            ImGui::TableNextColumn(); ImGui::TextColored(l.ok_all ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "%s %.0f %%", l.ok_all ? "inside" : "OUTSIDE", l.worst_all * 100);
            ImGui::TableNextColumn(); ImGui::Text("%d", l.hard);
            ImGui::TableNextColumn(); ImGui::TextDisabled("%s", l.settings_src.c_str());
        }
        ImGui::EndTable();
    }
    for (const tune::SuggestStep& st : g.steps) ImGui::BulletText("%s", st.text.c_str());
    if (u.after && u.after->valid) {
        for (int s = 0; s < 2; ++s) if ((u.after->lane_mask >> s) & 1)
            ImGui::TextColored(u.after->ok[s] ? ImVec4(0.5f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.4f, 1), "confirming replay (%s), set %c: %s, worst %.0f %%, %d hard events%s",
                               g.laps.empty() ? "" : g.laps[0].name.c_str(), 'A' + s, u.after->ok[s] ? "inside" : "OUTSIDE", u.after->worst[s] * 100, u.after->hard[s],
                               u.after->stream_gaps ? (u.after->ok_ex_gap[s] ? " (stream gaps left out: inside)" : " (stream gaps left out: OUTSIDE)") : "");
        if ((u.after->lane_mask >> g.lane_set) & 1) plot_budget(*u.after, g.lane_set, u.rig, "Budget use per arm after the suggestion");
    }
    if (ImGui::Button("Accept (the rig model's shaping)")) {
        u.rig.shape = g.best; u.rig.set_tag("shape.gain", tune::Tag::USER); u.rig.set_tag("shape.lp_hz", tune::Tag::USER); g_app.settings_dirty = true; u.msg = "accepted: " + g.best.text();
    }
    ImGui::SameLine();
    if (ImGui::Button("Accept and replay")) { u.rig.shape = g.best; g_app.settings_dirty = true; start_analyze(); }
}

// ── 5 Send ─────────────────────────────────────────────────────────
void tab_send() {
    Ui& u = ui();
    ImGui::TextWrapped("Send writes the governor setting into the R14 link for its NEXT arm ONLY (R14Link::setGovernor). APP35: the app-side "
                       "shaping is no longer sent (one cue engine, the ESP: the board feed stays raw; per-axis gain and low-pass are page 7). The governor goes to the board as "
                       "COM:GOV in that arm's setup, disarmed, and only to a board that reports build 34 (any other build refuses the arm); the board's GOV: "
                       "reply must carry exactly what was sent. No drive Pn. The link clears both when that run starts (and on open / close); every later "
                       "arm on build 34 sends the governor OFF unless you send again. It needs the R14 output open (the operator opens it) and the link between runs.");
    HelpButton("wizard-send", "What Send does, and what it never does");
    ImGui::Text("shaping in the rig model: %s", u.rig.shape.text().c_str());
    if (u.rig.shape.any())
        ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "APP35: the app-side shaping is a model what-if only and is not sent (the board feed stays raw). "
                           "Put per-axis gain and low-pass on the board: page 7 ESP cue.");
    ImGui::Text("governor in the rig model: %s", u.rig.gov_text().c_str());
    const bool open = g_app.r14.isOpen();
    static const R14LinkStatus kClosedStatus; const R14LinkStatus& st = open ? R14StatusFrame() : kClosedStatus;   // the frame's shared copy
    ImGui::Text("R14 link: %s%s", open ? st.state.c_str() : "not open", open && st.simulated ? " (simulated board)" : "");
    if (open) {
        const bool next_on = !st.shape_next.empty() && st.shape_next != "identity";
        const bool run_on = !st.shape_run.empty() && st.shape_run != "identity";
        ImGui::SetWindowFontScale(1.4f);
        ImGui::TextColored(next_on ? ImVec4(1, 0.7f, 0.3f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1), "next arm (one run): %s", next_on ? st.shape_next.c_str() : "identity");
        ImGui::TextColored(run_on ? ImVec4(1, 0.7f, 0.3f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1), "this / last run: %s", run_on ? st.shape_run.c_str() : "identity");
        ImGui::SetWindowFontScale(1.0f);
        const bool between_now = st.state == "READY" || st.state == "ENDED" || st.state == "FAULT" || st.state == "OPENING";
        if (next_on && between_now && ImGui::Button("Clear shaping (no engage needed: it only removes shaping)")) {
            std::string err;
            u.send_msg = g_app.r14.setAxisShaping(tune::AxisShape(), err) ? "shaping cleared: the next arm is unshaped" : "clear refused: " + err;
            g_app.log(-1, "tune", "%s", u.send_msg.c_str());
        }
        // Build 34 governor: what the next arm sends, what this / the last arm sent, and the board's own GOV: reply.
        const bool gnext = !st.gov_next.empty() && st.gov_next.find("COM:GOV on 1") == 0;
        ImGui::SetWindowFontScale(1.4f);
        ImGui::TextColored(gnext ? ImVec4(1, 0.7f, 0.3f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1), "governor, next arm (one run): %s",
                           st.gov_next.empty() ? (st.board_build == 34 ? "OFF (sent as COM:GOV on 0)" : "nothing sent (not a build-34 board)") : st.gov_next.c_str());
        ImGui::SetWindowFontScale(1.0f);
        ImGui::TextDisabled("this / last arm sent: %s", st.gov_arm.empty() ? "(none)" : st.gov_arm.c_str());
        if (!st.gov_board.empty()) ImGui::TextWrapped("board GOV: %s", st.gov_board.c_str());
        if (u.rig.gov_on && st.board_build >= 0 && st.board_build != 34)
            ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "the board reports build %lld: an arm with the governor on is refused (ARM_REFUSED_GOV_NEEDS_BUILD_34)", st.board_build);
        if (!st.gov_next.empty() && between_now && ImGui::Button("Clear governor (no engage needed: the next arm sends it OFF)")) {
            std::string err;
            u.send_msg = g_app.r14.setGovernor(nullptr, err) ? "governor cleared: the next arm on build 34 sends it OFF" : "clear refused: " + err;
            g_app.log(-1, "tune", "%s", u.send_msg.c_str());
        }
    }
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "ENGAGE CONFIRMATION");
    ImGui::Checkbox("I am at the rig, the e-stop is in reach, and the next arm (that one run only) will move all six arms with this shaping and governor setting", &u.engage_ok);
    ImGui::SetNextItemWidth(160); ImGui::InputText("type ENGAGE", u.engage_text, sizeof(u.engage_text));
    const bool between = open && (st.state == "READY" || st.state == "ENDED" || st.state == "FAULT" || st.state == "OPENING");
    const bool armed = u.engage_ok && std::string(u.engage_text) == "ENGAGE" && between;
    if (!armed) ImGui::BeginDisabled();
    if (ImGui::Button("Send to board (next arm only)")) {
        std::string err, why;
        // The governor first: when it is on and refused, nothing is sent (the shaping alone would be a different run than the one analysed).
        bool ok = true;
        if (u.rig.gov_on) {
            if (!u.rig.gov_valid(&why)) { ok = false; u.send_msg = "refused: governor " + why; }
            else {
                r14wire::GovSetting gs;
                gs.on = 1; gs.use_pm = u.rig.gov_use_pm; gs.rise = u.rig.gov_rise; gs.tau_ms = u.rig.gov_tau_ms; for (int i = 0; i < 6; ++i) gs.groups[i] = u.rig.gov_groups[i];
                gs.edge_md = u.rig.gov_edge_md; gs.vmax = u.rig.gov_vmax; gs.per_us = u.rig.gov_per_us;   // vmax 0: the run's LIVE vmax (the link fills it at the arm)
                if (!g_app.r14.setGovernor(&gs, err)) { ok = false; u.send_msg = "refused: " + err; }
            }
        } else if (!g_app.r14.setGovernor(nullptr, err) && err.find("live6") == std::string::npos) { ok = false; u.send_msg = "refused: " + err; }
        // APP35: one cue engine (the ESP). The app-side shaping is never sent: the next arm's COM:RAW stays raw (identity).
        // Per-axis gain and low-pass go to the board on page 7 (COM:CUEAX).
        if (ok) u.send_msg = g_app.r14.setAxisShaping(tune::AxisShape(), err)
                                 ? std::string("set for the next arm only (one run): governor ") + (u.rig.gov_on ? "ON" : "OFF") +
                                       (u.rig.shape.any() ? "; the model's app-side shaping is NOT sent (one cue engine: per-axis gain / low-pass are ESP settings, page 7)" : "")
                                 : "refused: " + err;
        g_app.log(-1, "tune", "send to board: %s", u.send_msg.c_str());
        u.engage_ok = false; u.engage_text[0] = 0;
    }
    if (!armed) ImGui::EndDisabled();
    if (!open) ImGui::TextDisabled("the R14 output is not open");
    else if (!between) ImGui::TextDisabled("between runs only");
    if (!u.send_msg.empty()) ImGui::TextWrapped("%s", u.send_msg.c_str());
}
// ── 7 ESP cue (APP35, build 35) ───────────────────────────────────
// The board's per-axis cue settings. The page edits the rig model (cueax.*, tag USER); Write sends them to the board and
// saves them there; Read takes the board's own COM:CUEAX? / COM:CUE? lines. What the board answers is the truth.
void tab_esp_cue() {
    Ui& u = ui();
    tune::RigModel& rig = u.rig;
    ImGui::TextWrapped("The ESP is the one cue engine. These are its per-axis input settings (build 35, COM:CUEAX): an input gain and an input "
                       "low-pass per axis, before the board's cue preset. Write to ESP sends them and saves them on the board (NVS, loaded at every "
                       "boot); Read from ESP shows what the board actually holds. The board's readback is the truth; any axis where it differs "
                       "from this page is flagged. The app never filters the board feed: COM:RAW stays raw. The values here also feed the "
                       "wizard's replay (pages 4 and 5) through the board's own cue stage.");
    HelpButton("wizard-esp-cue", "The ESP cue settings: per-axis gain and low-pass on the board");
    const bool open = g_app.r14.isOpen();
    static const R14LinkStatus kClosedStatus; const R14LinkStatus& st = open ? R14StatusFrame() : kClosedStatus;   // the frame's shared copy
    const bool b35 = open && r14wire::cueax_build(st.board_build);
    const bool between = open && (st.state == "READY" || st.state == "ENDED");
    const bool busy = open && st.cueax_op == "busy";
    ImGui::Text("R14 link: %s%s%s", open ? st.state.c_str() : "not open", open && st.simulated ? " (simulated board)" : "",
                open ? (b35 ? ", board build 35" : (st.board_build >= 0 ? (", board build " + std::to_string(st.board_build) + ": no COM:CUEAX (needs build 35)").c_str() : ", build not read yet")) : "");
    const r14wire::CueAxReply rb = r14wire::parse_cueax(open ? st.cueax_board : std::string());

    // All-axis fields (COM:CUE) and the preset: the model, and the board's own CUE: line.
    ImGui::SeparatorText("All six axes (COM:CUE, MCA preset)");
    static const char* kPre[] = {"off", "gentle", "moderate", "aggressive", "race_pro"};
    bool ch = false;
    ImGui::SetNextItemWidth(160); ch |= ImGui::Combo("preset##ec", &rig.preset, kPre, 5);
    ImGui::SameLine(); ImGui::SetNextItemWidth(120); ch |= ImGui::InputFloat("gain x##ec", &rig.cue_gain, 0, 0, "%.3f");
    ImGui::SameLine(); ImGui::SetNextItemWidth(120); ch |= ImGui::InputFloat("soft limit %##ec", &rig.lim_pct, 0, 0, "%.1f");
    ImGui::SameLine(); ImGui::SetNextItemWidth(120); ch |= ImGui::InputFloat("input low-pass Hz (0 off)##ec", &rig.in_lp_hz, 0, 0, "%.3f");
    ImGui::SameLine(); ImGui::SetNextItemWidth(80); ch |= ImGui::InputInt("rate Hz##ec", &rig.hz, 0);
    if (ch) { for (const char* k : {"cue.preset", "cue.gain", "cue.lim_pct", "cue.in_lp_hz", "cue.hz"}) rig.set_tag(k, tune::Tag::USER); g_app.settings_dirty = true; }
    ImGui::TextDisabled("Every arm sends the all-axis COM:CUE and the preset in its setup (the runner's r14_open setup), and the board keeps them in RAM "
                        "only; the model values here are what the replay uses. Board now: %s", open && !st.cue_board.empty() ? st.cue_board.c_str() : "(not read)");

    // Per axis.
    ImGui::SeparatorText("Per axis (COM:CUEAX, kept on the board)");
    int diff_n = 0, unsaved_n = 0;
    if (ImGui::BeginTable("cueax", 8, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        ImGui::TableSetupColumn("axis"); ImGui::TableSetupColumn("gain (milli)"); ImGui::TableSetupColumn("low-pass");
        ImGui::TableSetupColumn("mHz"); ImGui::TableSetupColumn("corner in the model"); ImGui::TableSetupColumn("board in force (gain / lp / corner)");
        ImGui::TableSetupColumn("board saved"); ImGui::TableSetupColumn("check");
        ImGui::TableHeadersRow();
        for (int i = 0; i < 6; ++i) {
            ImGui::PushID(i);
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[i], "%s", tune::kAxisName[i]);
            ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90);
            int g = rig.cueax_gain_milli[i];
            if (ImGui::InputInt("##g", &g, 0)) { rig.cueax_gain_milli[i] = std::max(0, std::min(2000, g)); rig.set_tag("cueax.gain_milli", tune::Tag::USER); g_app.settings_dirty = true; }
            ImGui::TableNextColumn();
            int mode = rig.cueax_lp_mhz[i] == -1 ? 0 : rig.cueax_lp_mhz[i] == 0 ? 1 : 2;
            static const char* kMode[] = {"follow COM:CUE", "off", "own corner"};
            ImGui::SetNextItemWidth(140);
            if (ImGui::Combo("##m", &mode, kMode, 3)) {
                rig.cueax_lp_mhz[i] = mode == 0 ? -1 : mode == 1 ? 0 : (rig.cueax_lp_mhz[i] >= 500 ? rig.cueax_lp_mhz[i] : 4000);
                rig.set_tag("cueax.lp_mhz", tune::Tag::USER); g_app.settings_dirty = true;
            }
            ImGui::TableNextColumn();
            if (mode == 2) {
                int lp = rig.cueax_lp_mhz[i]; ImGui::SetNextItemWidth(90);
                if (ImGui::InputInt("##lp", &lp, 0)) { rig.cueax_lp_mhz[i] = std::max(500, std::min(20000, lp)); rig.set_tag("cueax.lp_mhz", tune::Tag::USER); g_app.settings_dirty = true; }
            } else ImGui::TextDisabled(mode == 0 ? "-1" : "0");
            ImGui::TableNextColumn();
            const float fc = rig.cueax_lp_mhz[i] == -1 ? rig.in_lp_hz : float(rig.cueax_lp_mhz[i]) / 1000.0f;
            if (fc > 0) ImGui::Text("%.3f Hz", fc); else ImGui::TextDisabled("off");
            ImGui::TableNextColumn();
            if (rb.ok) {
                if (rb.eff[i] > 0) ImGui::Text("%d / %d / %.3f Hz", rb.ax.gain_milli[i], rb.ax.lp_mhz[i], rb.eff[i] / 1000.0); else ImGui::Text("%d / %d / off", rb.ax.gain_milli[i], rb.ax.lp_mhz[i]);
            } else ImGui::TextDisabled("(not read)");
            ImGui::TableNextColumn();
            if (rb.ok && rb.stored == r14::cueax::OK) ImGui::Text("%d / %d", rb.saved.gain_milli[i], rb.saved.lp_mhz[i]);
            else if (rb.ok) ImGui::TextDisabled("store %s", r14::cueax::stored_name(rb.stored));
            else ImGui::TextDisabled("-");
            ImGui::TableNextColumn();
            if (rb.ok) {
                const bool same = rb.ax.gain_milli[i] == rig.cueax_gain_milli[i] && rb.ax.lp_mhz[i] == rig.cueax_lp_mhz[i];
                const bool kept = rb.stored == r14::cueax::OK && rb.saved.gain_milli[i] == rb.ax.gain_milli[i] && rb.saved.lp_mhz[i] == rb.ax.lp_mhz[i];
                if (!same) { ++diff_n; ImGui::TextColored(ImVec4(1, 0.4f, 0.35f, 1), "BOARD DIFFERS"); }
                else if (!kept) { ++unsaved_n; ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "same, not saved"); }
                else ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.5f, 1), "same, saved");
            } else ImGui::TextDisabled("-");
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    r14wire::CueAxes want;
    for (int i = 0; i < 6; ++i) { want.gain_milli[i] = rig.cueax_gain_milli[i]; want.lp_mhz[i] = rig.cueax_lp_mhz[i]; }
    ImGui::Text("page: %s", r14wire::cueax_text(want).c_str());
    if (!want.valid()) ImGui::TextColored(ImVec4(1, 0.4f, 0.35f, 1), "out of the board's bounds (gain 0..2000, low-pass -1, 0 or 500..20000 mHz)");
    if (rb.ok) {
        ImGui::Text("board: %s, store %s%s", r14wire::cueax_text(rb.ax).c_str(), r14::cueax::stored_name(rb.stored), rb.stored == r14::cueax::OK ? (" (" + r14wire::cueax_text(rb.saved) + ")").c_str() : "");
        if (diff_n) ImGui::TextColored(ImVec4(1, 0.4f, 0.35f, 1), "%d axes: the board differs from this page (the board's values are what runs)", diff_n);
        else if (unsaved_n) ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "the board runs this page's values, but %d axes are not saved (lost at the next boot)", unsaved_n);
        else ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.5f, 1), "the board holds this page's values, saved");
    }
    if (ImGui::Button("Unset all six (follow COM:CUE: build 33b)")) {
        for (int i = 0; i < 6; ++i) { rig.cueax_gain_milli[i] = 1000; rig.cueax_lp_mhz[i] = -1; }
        rig.set_tag("cueax.gain_milli", tune::Tag::USER); rig.set_tag("cueax.lp_mhz", tune::Tag::USER); g_app.settings_dirty = true;
    }
    ImGui::SameLine();
    if (!rb.ok) ImGui::BeginDisabled();
    if (ImGui::Button("Take the board's values into the page")) {
        u.rig.apply_line(st.cueax_board, tune::Tag::BOARD); g_app.settings_dirty = true; u.send_msg = "page = the board's values (in force)";
    }
    if (!rb.ok) ImGui::EndDisabled();

    ImGui::Separator();
    const bool can = b35 && between && !busy;
    if (!can) ImGui::BeginDisabled();
    if (ImGui::Button("Read from ESP")) {
        std::string err; u.send_msg = g_app.r14.cueaxRead(err) ? "reading the board" : "read refused: " + err;
    }
    ImGui::SameLine();
    static bool save = true;
    if (!want.valid()) ImGui::BeginDisabled();
    if (ImGui::Button(save ? "Write to ESP and save" : "Write to ESP (RAM only, lost at the next boot)")) {
        std::string err;
        u.send_msg = g_app.r14.cueaxWrite(want, save, err) ? "writing the board: " + r14wire::cueax_text(want) : "write refused: " + err;
        g_app.log(-1, "tune", "ESP cue: %s", u.send_msg.c_str());
    }
    if (!want.valid()) ImGui::EndDisabled();
    ImGui::SameLine(); ImGui::Checkbox("save on the board (NVS)", &save);
    if (!can) ImGui::EndDisabled();
    if (!open) ImGui::TextDisabled("the R14 output is not open (the operator opens it; nothing is opened here)");
    else if (!b35) ImGui::TextDisabled("the board is not build 35: it has no COM:CUEAX");
    else if (!between) ImGui::TextDisabled("between runs only");
    ImGui::TextDisabled("Writing changes no motion now and needs no ENGAGE: it is a board setting the NEXT run uses. The board takes it between "
                        "runs only, and SAVE only disarmed.");
    if (open && !st.cueax_op.empty()) {
        const ImVec4 c = st.cueax_op == "ok" ? ImVec4(0.5f, 0.9f, 0.5f, 1) : st.cueax_op == "failed" ? ImVec4(1, 0.4f, 0.35f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1);
        ImGui::TextColored(c, "last write / read: %s: %s", st.cueax_op.c_str(), st.cueax_op_msg.c_str());
    }
    if (open && !st.cueax_plan.empty() && st.cueax_plan != "none") ImGui::TextWrapped("r14_open plan (every arm): %s; last arm: %s", st.cueax_plan.c_str(), st.cueax_arm.empty() ? "-" : st.cueax_arm.c_str());
    if (!u.send_msg.empty()) ImGui::TextWrapped("%s", u.send_msg.c_str());
    if (open && !st.cueax_board.empty()) ImGui::TextWrapped("board line: %s", st.cueax_board.c_str());
}
// ── 8 Live (APP36, build 36) ──────────────────────────────────────
// Live cue tuning while a run streams: sliders bounded by the board's own envelope (COM:CUEENV?) send COM:CUELIVE on release
// (R14Link::liveTune, src ui); each shows the target, the board now (it glides) and the arm value; the board's live metrics
// window (COM:LIVEM?) at the link's rate. Between runs: the envelope (the owner's setting) and Keep (the per-axis live values
// into COM:CUEAX + SAVE for the next arm). The board's readback is the truth; the board refuses anything outside its envelope.
struct LiveUi {
    int gain = 0, lim = 0, lp = 0, tilt = 0;
    int axg[6] = {}, axl[6] = {};
    bool seeded = false; long long seeded_run = -1;
    bool allow = true;                 // DESIGN36 call 4: the page writes freely within the envelope unless unticked here
    r14wire::CueEnv env_edit; bool env_seeded = false;
    std::string msg;
    std::vector<float> t, lag, gainv, divp;
    uint64_t last_seq = 0;
};
LiveUi& live_ui() { static LiveUi l; return l; }
void tab_live() {
    Ui& u = ui(); LiveUi& L = live_ui();
    ImGui::TextWrapped("Live tuning (build 36): while a run streams, the ESP takes new cue targets inside the envelope it holds and glides to "
                       "them (gain 250 milli/s, soft limit 25 %%/s, low-pass 1 octave/s; tilt through its own rate limit). No restart, no walk "
                       "home. LIMIT, the window, the divergence ceiling, w20/acc/w100, css, stale, STOP and the clamps stay the arm's. Every "
                       "change is logged with the board's values before and after (r14.log, live_tune.jsonl). The board resets every live value "
                       "at the next run start.");
    HelpButton("wizard-live", "Live tuning on the ESP while a run streams");
    const bool open = g_app.r14.isOpen();
    static const R14LinkStatus kClosedStatus; const R14LinkStatus& st = open ? R14StatusFrame() : kClosedStatus;   // the frame's shared copy
    const bool b36 = open && r14wire::cuelive_build(st.board_build);
    const bool streaming = open && (st.state == "STREAMING" || st.state == "HOLDING");
    const bool between = open && (st.state == "READY" || st.state == "ENDED");
    ImGui::Text("R14 link: %s%s%s, metrics %d Hz", open ? st.state.c_str() : "not open", open && st.simulated ? " (simulated board: SIMULATION)" : "",
                open ? (b36 ? ", board build 36" : (st.board_build >= 0 ? (", board build " + std::to_string(st.board_build) + ": no live tuning (needs build 36)").c_str() : ", build not read yet")) : "",
                open ? st.metrics_hz : 0);
    if (!b36) { ImGui::TextDisabled("Open the R14 output on a build-36 board (the operator / runner opens it; nothing is opened here)."); return; }
    const r14wire::CueEnvReply er = r14wire::parse_cueenv(st.cueenv_board);
    const r14wire::CueLiveReply cl = r14wire::parse_cuelive(st.cuelive_board);
    const r14wire::CueLiveAxReply ax = r14wire::parse_cuelive_ax(st.cuelive_ax_board);
    const r14wire::CueEnv& e = er.env;

    // Envelope (between runs: the owner's setting; streaming: read only).
    ImGui::SeparatorText("Envelope on the ESP (COM:CUEENV, stored; every live change must be inside it)");
    if (er.ok) ImGui::TextWrapped("board: %s; store %s%s", r14wire::cueenv_text(e).c_str(), r14::cueax::stored_name(er.stored), er.saved_equal == 1 ? ", saved" : ", NOT the saved one");
    else ImGui::TextDisabled("(not read)");
    if (!L.env_seeded && er.ok) { L.env_edit = e.set ? e : r14wire::CueEnv(); L.env_seeded = true; }
    if (ImGui::TreeNode("Edit the envelope (between runs)")) {
        r14wire::CueEnv& w = L.env_edit; w.set = true;
        ImGui::SetNextItemWidth(220); ImGui::InputInt2("gain lo / hi (milli)", &w.gain_min);
        ImGui::SetNextItemWidth(220); ImGui::InputInt2("soft limit lo / hi (mpct; 0 0 = no live change)", &w.lim_min);
        ImGui::SetNextItemWidth(120); ImGui::InputInt("tilt |k| max (milli)", &w.tilt_k_max, 0);
        if (ImGui::BeginTable("envax", 4, ImGuiTableFlags_Borders)) {
            ImGui::TableSetupColumn("axis"); ImGui::TableSetupColumn("gain max"); ImGui::TableSetupColumn("lp min mHz"); ImGui::TableSetupColumn("lp max mHz"); ImGui::TableHeadersRow();
            for (int i = 0; i < 6; ++i) {
                ImGui::PushID(100 + i); ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[i], "%s", tune::kAxisName[i]);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputInt("##g", &w.ax_gain_max[i], 0);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputInt("##l0", &w.ax_lp_min[i], 0);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(90); ImGui::InputInt("##l1", &w.ax_lp_max[i], 0);
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        if (!w.valid()) ImGui::TextColored(ImVec4(1, 0.4f, 0.35f, 1), "out of the firmware's bounds");
        const bool can = between && w.valid() && st.cueenv_op != "busy";
        if (!can) ImGui::BeginDisabled();
        if (ImGui::Button("Write envelope to ESP and save")) { std::string err; L.msg = g_app.r14.cueenvWrite(w, true, err) ? "writing the envelope" : "refused: " + err; g_app.log(-1, "tune", "envelope: %s", L.msg.c_str()); }
        ImGui::SameLine();
        if (ImGui::Button("Read envelope")) { std::string err; L.msg = g_app.r14.cueenvRead(err) ? "reading" : "refused: " + err; }
        if (!can) ImGui::EndDisabled();
        if (!between) ImGui::TextDisabled("between runs only (the board takes COM:CUEENV disarmed)");
        if (!st.cueenv_op.empty()) ImGui::TextWrapped("envelope: %s: %s", st.cueenv_op.c_str(), st.cueenv_op_msg.c_str());
        ImGui::TreePop();
    }

    // Live sliders.
    ImGui::SeparatorText("Live (COM:CUELIVE: sent on release, glided on the ESP)");
    ImGui::Checkbox("this page may write live changes (inside the envelope)", &L.allow);
    if (!cl.ok) { ImGui::TextDisabled("no COM:CUELIVE? reply yet"); return; }
    if (!L.seeded || L.seeded_run != cl.live_run) {
        L.gain = cl.gain.target; L.lim = cl.lim.target; L.lp = cl.in_lp.target; L.seeded = true; L.seeded_run = cl.live_run;
        for (int i = 0; i < 6; ++i) { L.axg[i] = ax.ok ? ax.gain_target[i] : 1000; L.axl[i] = ax.ok ? ax.lp_target[i] : 0; }
        int32_t k0 = 0, k1 = 0; L.tilt = 0;
        for (int lv = 0; lv <= 20; ++lv) { std::string err; if (!g_app.r14.tiltLevelK(lv, k0, k1, err)) break; if (k0 == cl.k_target[0]) { L.tilt = lv; break; } }
    }
    const bool can = streaming && L.allow && e.set;
    if (!streaming) ImGui::TextDisabled("live changes only while a run streams (state %s); the values shown are the next arm's", st.state.c_str());
    else if (!e.set) ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "the board holds no envelope: every live change is refused (only Revert)");
    auto send = [&](const r14wire::LiveTune& t, const char* what) {
        std::string err; long long id = 0;
        L.msg = g_app.r14.liveTune(t, "ui", what, &id, err) ? std::string("sent #") + std::to_string(id) + ": " + what : "refused: " + err;
        g_app.log(-1, "tune", "live: %s", L.msg.c_str());
    };
    auto marks = [&](const r14wire::Trio& t, const char* unit) { ImGui::SameLine(); ImGui::TextDisabled("target %d  board now %d  arm %d %s%s", t.target, t.now, t.arm, unit, t.now != t.target ? "  (gliding)" : ""); };
    if (!can) ImGui::BeginDisabled();
    ImGui::SetNextItemWidth(360);
    ImGui::SliderInt("overall gain (milli)", &L.gain, e.set ? e.gain_min : 0, e.set ? e.gain_max : 0);
    if (ImGui::IsItemDeactivatedAfterEdit()) { r14wire::LiveTune t; t.has_gain = true; t.gain_milli = L.gain; send(t, "overall gain"); }
    marks(cl.gain, "milli");
    if (e.lim_max > 0) {
        ImGui::SetNextItemWidth(360); ImGui::SliderInt("soft limit (mpct)", &L.lim, e.lim_min, e.lim_max);
        if (ImGui::IsItemDeactivatedAfterEdit()) { r14wire::LiveTune t; t.has_lim = true; t.lim_mpct = L.lim; send(t, "soft limit"); }
        marks(cl.lim, "mpct");
    } else ImGui::TextDisabled("soft limit: the envelope allows no live change");
    {   // The all-axis corner: inside every following axis's lp range.
        int lo = 0, hi = 0; bool any = false;
        for (int i = 0; i < 6; ++i) if (ax.ok && ax.follow[i] && e.ax_lp_max[i] > 0) { lo = any ? (std::max)(lo, int(e.ax_lp_min[i])) : e.ax_lp_min[i]; hi = any ? (std::min)(hi, int(e.ax_lp_max[i])) : e.ax_lp_max[i]; any = true; }
        if (any && lo <= hi && cl.in_lp.arm > 0) {
            ImGui::SetNextItemWidth(360); ImGui::SliderInt("cue low-pass, the axes that follow COM:CUE (mHz)", &L.lp, lo, hi);
            if (ImGui::IsItemDeactivatedAfterEdit()) { r14wire::LiveTune t; t.has_lp = true; t.in_lp_mhz = L.lp; send(t, "cue low-pass"); }
            marks(cl.in_lp, "mHz");
        } else ImGui::TextDisabled("cue low-pass: no live change (no following axis inside the envelope, or no low-pass at the arm)");
    }
    {
        std::string err; int32_t k0 = 0, k1 = 0; int maxlv = 0;
        for (int lv = 0; lv <= 20; ++lv) { if (!g_app.r14.tiltLevelK(lv, k0, k1, err)) break; if (std::abs(k0) <= e.tilt_k_max && std::abs(k1) <= e.tilt_k_max) maxlv = lv; }
        ImGui::SetNextItemWidth(200); ImGui::SliderInt("tilt level", &L.tilt, 0, maxlv);
        if (ImGui::IsItemDeactivatedAfterEdit() && g_app.r14.tiltLevelK(L.tilt, k0, k1, err)) { r14wire::LiveTune t; t.has_tilt = true; t.k_surge_milli = k0; t.k_sway_milli = k1; send(t, "tilt level"); }
        ImGui::SameLine(); ImGui::TextDisabled("k target %d,%d  board now %d,%d  arm %d,%d milli", cl.k_target[0], cl.k_target[1], cl.k_now[0], cl.k_now[1], cl.k_arm[0], cl.k_arm[1]);
    }
    if (ax.ok && ImGui::BeginTable("liveax", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
        ImGui::TableSetupColumn("axis"); ImGui::TableSetupColumn("gain (milli)"); ImGui::TableSetupColumn("low-pass (mHz)"); ImGui::TableSetupColumn("target / board now / arm");
        ImGui::TableHeadersRow();
        for (int i = 0; i < 6; ++i) {
            ImGui::PushID(200 + i); ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextColored(kAxisCol[i], "%s%s", tune::kAxisName[i], ax.follow[i] ? "" : " (own corner)");
            ImGui::TableNextColumn(); ImGui::SetNextItemWidth(200); ImGui::SliderInt("##g", &L.axg[i], 0, e.ax_gain_max[i]);
            if (ImGui::IsItemDeactivatedAfterEdit()) { r14wire::LiveTune t; t.has_ax[i] = true; t.ax_gain_milli[i] = L.axg[i]; t.ax_lp_mhz[i] = -1; send(t, "axis gain"); }
            ImGui::TableNextColumn();
            if (e.ax_lp_max[i] > 0 && ax.arm_lp[i] > 0) {
                ImGui::SetNextItemWidth(200); ImGui::SliderInt("##l", &L.axl[i], e.ax_lp_min[i], e.ax_lp_max[i]);
                if (ImGui::IsItemDeactivatedAfterEdit()) { r14wire::LiveTune t; t.has_ax[i] = true; t.ax_gain_milli[i] = L.axg[i]; t.ax_lp_mhz[i] = L.axl[i]; send(t, "axis low-pass"); }
            } else ImGui::TextDisabled(ax.arm_lp[i] > 0 ? "not in the envelope" : "no filter at the arm");
            ImGui::TableNextColumn();
            ImGui::Text("g %d / %d / %d   lp %d / %d / %d", ax.gain_target[i], ax.gain_now[i], ax.arm_gain[i], ax.lp_target[i], ax.lp_now[i], ax.arm_lp[i]);
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    if (!can) ImGui::EndDisabled();
    if (!streaming || !L.allow) ImGui::BeginDisabled();
    if (ImGui::Button("Revert (every target back to the arm's, glided)")) { r14wire::LiveTune t; t.revert = true; send(t, "revert"); }
    if (!streaming || !L.allow) ImGui::EndDisabled();
    ImGui::SameLine();
    {   // Keep: the per-axis live values into COM:CUEAX + SAVE for the next arm (between runs; the overall gain is the runner's COM:CUE).
        const bool kc = between && r14wire::cueax_build(st.board_build) && ax.ok && st.cueax_op != "busy";
        if (!kc) ImGui::BeginDisabled();
        if (ImGui::Button("Keep the per-axis values on the ESP (COM:CUEAX + SAVE)")) {
            r14wire::CueAxes want;
            for (int i = 0; i < 6; ++i) { want.gain_milli[i] = L.axg[i]; want.lp_mhz[i] = ax.follow[i] ? -1 : L.axl[i]; }
            std::string err; L.msg = g_app.r14.cueaxWrite(want, true, err) ? "keeping: " + r14wire::cueax_text(want) + " (the next arm's COM:CUE gain is the runner's --gain: use " + std::to_string(L.gain) + ")" : "keep refused: " + err;
            g_app.log(-1, "tune", "live keep: %s", L.msg.c_str());
        }
        if (!kc) ImGui::EndDisabled();
    }
    if (!st.cuelive_op.empty()) {
        const ImVec4 c = st.cuelive_op == "ok" ? ImVec4(0.5f, 0.9f, 0.5f, 1) : st.cuelive_op == "busy" ? ImVec4(0.85f, 0.85f, 0.85f, 1) : ImVec4(1, 0.4f, 0.35f, 1);
        ImGui::TextColored(c, "last request #%lld: %s: %s", st.cuelive_op_id, st.cuelive_op.c_str(), st.cuelive_op_msg.c_str());
    }
    if (!L.msg.empty()) ImGui::TextWrapped("%s", L.msg.c_str());

    // Metrics strip.
    ImGui::SeparatorText("Live metrics (COM:LIVEM?, the board's window since its last read)");
    const std::vector<r14wire::LiveMetrics> ms = g_app.r14.metrics(L.last_seq, 600);
    for (const auto& m : ms) {
        L.last_seq = m.seq_app;
        L.t.push_back(float(m.run_ms) / 1000.0f); L.lag.push_back(float(m.lag_max_deg)); L.gainv.push_back(float(m.gain_milli)); L.divp.push_back(float(m.div_pct));
        if (L.t.size() > 1200) { L.t.erase(L.t.begin()); L.lag.erase(L.lag.begin()); L.gainv.erase(L.gainv.begin()); L.divp.erase(L.divp.begin()); }
    }
    // The newest metrics line: from the new lines above when there are any; otherwise the link's newest, asked at most
    // twice a second (metrics(0, 1) walks the whole metrics store under the link's lock; it was asked every frame).
    static std::vector<r14wire::LiveMetrics> last;
    static double s_last_ask = -1e9;
    if (!ms.empty()) { last.assign(1, ms.back()); s_last_ask = g_app.frame_time; }
    else if (g_app.frame_time - s_last_ask >= 0.5) { last = g_app.r14.metrics(0, 1); s_last_ask = g_app.frame_time; }
    if (last.empty()) { ImGui::TextDisabled("no metrics yet (r14_open metrics_hz 0, or no run)"); }
    else {
        const r14wire::LiveMetrics& m = last.back();
        if (m.simulated) ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "SIMULATED (the app's simulated board: the board's code on the frames sent, not the rig)");
        for (int i = 0; i < 6; ++i) {
            char b[64]; snprintf(b, sizeof(b), "%s lag %.2f deg", tune::kAxisName[i], m.lag_deg[i]);
            ImGui::ProgressBar(float((std::min)(1.0, (std::max)(0.0, m.lag_deg[i] / 10.0))), ImVec2(230, 0), b); if (i % 3 != 2) ImGui::SameLine();
        }
        char d[96]; snprintf(d, sizeof(d), "divergence %.1f %% of %lld (run peak %lld)", m.div_pct, m.div_max, m.div_peak);
        ImGui::ProgressBar(float((std::min)(1.0, (std::max)(0.0, m.div_pct / 100.0))), ImVec2(480, 0), d);
        ImGui::Text("n500 %lld  clip %lld  soft %lld  held %lld  stale %lld  frames/s %.1f  gen_max %lld us  cue %lld/%lld us  ik_max %lld us  gain %lld  %s",
                    m.n500, m.clip, m.soft, m.held, m.stale, m.frames_per_s, m.gen_max_us, m.cue_us_max, m.cue_us_avg, m.ik_max, m.gain_milli, m.slewing ? "gliding" : "settled");
        if (!L.t.empty() && ImPlot::BeginPlot("lag (deg), divergence (% of ceiling) and gain (milli / 100)", ImVec2(-1, 220))) {
            ImPlot::SetupAxes("run time (s)", "", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            std::vector<float> g100(L.gainv.size()); for (size_t k = 0; k < g100.size(); ++k) g100[k] = L.gainv[k] / 100.0f;
            ImPlot::PlotLine("lag max deg", L.t.data(), L.lag.data(), int(L.t.size()));
            ImPlot::PlotLine("div %", L.t.data(), L.divp.data(), int(L.t.size()));
            ImPlot::PlotLine("gain/100", L.t.data(), g100.data(), int(L.t.size()));
            ImPlot::EndPlot();
        }
    }
    // The newest changes (any source: ui, api, mcp, script, policy).
    if (ImGui::TreeNode("Change log (newest 12; live_tune.jsonl)")) {
        for (const auto& j : g_app.r14.tuneLog(12)) ImGui::TextWrapped("%s", j.c_str());
        if (!st.tune_log_path.empty()) ImGui::TextDisabled("%s", st.tune_log_path.c_str());
        ImGui::TreePop();
    }
    (void)u;
}
}  // namespace

std::string TuneRigJson() { return ui().rig.to_json(); }
void TuneRigFromJson(const char* json) {
    std::string err;
    tune::RigModel r;
    if (r.from_json(json, err)) { r.notes.push_back("app settings (stewart_settings.json tune_rig)"); ui().rig = r; }
}
void TuneWizardShow() { ui().show = true; }
void TuneWizardShutdown() { Ui& u = ui(); u.cancel = true; join_worker(); }

void DrawTuneWizard() {
    Ui& u = ui();
    take_results();
    if (!u.show) return;
    ImGui::SetNextWindowSize(ImVec2(1250, 860), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Tuning Wizard", &u.show)) {
        if (u.busy.load()) {
            std::string p; float f; { std::lock_guard<std::mutex> g(u.lock); p = u.progress; f = u.frac; }
            ImGui::ProgressBar(f, ImVec2(300, 0), p.c_str()); ImGui::SameLine();
            if (ImGui::Button("Cancel")) u.cancel = true;
        } else if (!u.msg.empty()) ImGui::TextWrapped("%s", u.msg.c_str());
        if (u.sel >= 0 && u.sel < int(u.laps.size())) ImGui::Text("lap: %s (%.1f s)", u.laps[size_t(u.sel)].name.c_str(), u.laps[size_t(u.sel)].seconds());
        else ImGui::TextDisabled("no lap selected (page 3)");
        ImGui::SameLine(); ImGui::TextDisabled("   governor: %s", u.rig.gov_on ? "ON" : "off");
        ImGui::SameLine(); if (ImGui::SmallButton("Motion guide")) HelpShow("wizard");
        if (ImGui::BeginTabBar("wiz")) {
            if (ImGui::BeginTabItem("1 Rig model")) { tab_rig(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("2 Governor")) { tab_governor(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("3 Laps")) { tab_laps(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("4 Analyze")) { tab_analyze(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("5 Suggest")) { tab_suggest(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("6 Send to board")) { tab_send(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("7 ESP cue")) { tab_esp_cue(); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("8 Live")) { tab_live(); ImGui::EndTabItem(); }   // APP36, build 36
            ImGui::EndTabBar();
        }
    }
    ImGui::End();
}
