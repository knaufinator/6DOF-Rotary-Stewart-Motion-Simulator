// Tuning wizard, headless mode of the app (no window, no plugin, no port):
//
//   stewart-platform.exe --tune-analyze <lap> --report <dir> [options]
//
//   <lap>              an r14.log (its COM:RAW lines; a wizard capture too)
//   --report <dir>     where report.json / report.md / *.csv / *.svg go (created)
//   --rig <json>       a rig model file (the wizard's "Save rig"; or stewart_settings.json, its "tune_rig" object)
//   --lap-settings model|recorded
//                      the lap settings rule, the same as the window's (REVIEW R2; printed with every verdict):
//                      model (default): the rig model as it stands (today's rig); recorded: the model with the lap's own
//                      r14.log settings lines on top ("as recorded"), values set with --set kept. --no-log-rig = model.
//   --pn <json>        the owner-confirmed drive Pn file (refused unless "confirmed": true; a refused file changes nothing)
//   --set key=value    any rig parameter (repeatable), e.g. --set cue.gain=0.6 --set shape.lp_hz[2]=3 --set lanes1.w100=0
//                      lane set A (the as-recorded / build 32 190k comparison) is off by default (500k is
//                      the only target): --set lanes0.enabled=1 to replay it too
//                      the build-34 pose governor is off by default: --set gov.on=1 (and gov.groups=1,1,0,2,2,2, gov.rise=25,
//                      gov.use_pm=950, gov.tau_ms=30, gov.per_us=5500, gov.vmax=0, gov.edge_md=500, gov.sim_div=12)
//   --from N --to N    frame indices of the lap (0-based)
//   --arm N            the arm id of an r14.log holding several arms (default: the first in the file; REVIEW R8)
//   --suggest <0|1>    run the suggestion against lane set 1 (the 500k target) or 0 (the comparison), confirm it by replay
//   --suggest-lap <f>  another lap for the suggestion (repeatable): one setting for all the laps, verified on each (R7)
//   --max-iter N       suggestion steps (default 40)
//   --dump-rig         print the rig model (JSON) and exit
//
// The same code as the wizard window (tune_engine.h). Runs at below-normal priority. Exit code 0 done, 2 usage, 3 failed.
#include "tune_engine.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#endif

bool TuneCliRequested(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) if (!strcmp(argv[i], "--tune-analyze") || !strcmp(argv[i], "--tune-dump-rig")) return true;
    return false;
}

static FILE* g_log = nullptr;
static void say(const char* fmt, ...) {
    char b[4096];
    va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
    fputs(b, stdout); fflush(stdout);
    if (g_log) { fputs(b, g_log); fflush(g_log); }
}

int TuneCliMain(int argc, char** argv) {
#ifdef _WIN32
    // The app is a WIN32-subsystem program: print to the console it was started from, if any.
    // Only when no output was handed over (a redirect to a file or a pipe keeps it).
    const HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
    if ((out == nullptr || out == INVALID_HANDLE_VALUE || GetFileType(out) == FILE_TYPE_UNKNOWN) && AttachConsole(ATTACH_PARENT_PROCESS)) {
        FILE* f; freopen_s(&f, "CONOUT$", "w", stdout); freopen_s(&f, "CONOUT$", "w", stderr);
    }
    SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);
#endif
    std::string lap_path, dir, rig_path, pn_path;
    std::vector<std::string> sets;
    long from = 0, to = -1, arm = -1;
    int sug_set = -1, max_iter = 40;
    bool dump = false;
    tune::LapSettings mode = tune::LapSettings::MODEL;
    std::vector<std::string> more_laps;
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        auto nx = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
        if (k == "--tune-analyze") lap_path = nx();
        else if (k == "--report") dir = nx();
        else if (k == "--rig") rig_path = nx();
        else if (k == "--pn") pn_path = nx();
        else if (k == "--set") sets.push_back(nx());
        else if (k == "--from") from = atol(nx());
        else if (k == "--to") to = atol(nx());
        else if (k == "--suggest") sug_set = atoi(nx());
        else if (k == "--max-iter") max_iter = atoi(nx());
        else if (k == "--no-log-rig") mode = tune::LapSettings::MODEL;
        else if (k == "--lap-settings") { if (!tune::lap_settings_parse(nx(), mode)) { printf("tune: --lap-settings model|recorded\n"); return 2; } }
        else if (k == "--arm") arm = atol(nx());
        else if (k == "--suggest-lap") more_laps.push_back(nx());
        else if (k == "--dump-rig" || k == "--tune-dump-rig") dump = true;
        else { printf("tune: unknown option %s\n", k.c_str()); return 2; }
    }
    tune::RigModel rig;
    std::string err;
    if (!rig_path.empty() && !rig.load_file(rig_path, err)) { printf("tune: rig: %s\n", err.c_str()); return 3; }
    if (!pn_path.empty() && !rig.load_pn_file(pn_path, err)) { printf("tune: Pn file: %s\n", err.c_str()); return 3; }
    for (const std::string& s : sets) if (!rig.set(s, tune::Tag::USER, err)) { printf("tune: --set %s\n", err.c_str()); return 2; }
    if (dump) { printf("%s\n", rig.to_json().c_str()); return 0; }
    if (lap_path.empty() || dir.empty()) { printf("usage: stewart-platform --tune-analyze <lap> --report <dir> [--rig f] [--pn f] [--set k=v] [--suggest 0|1]\n"); return 2; }
    {
#ifdef _WIN32
        // The report folder and its parents.
        for (size_t i = 3; i <= dir.size(); ++i)
            if (i == dir.size() || dir[i] == '/' || dir[i] == '\\') CreateDirectoryA(dir.substr(0, i).c_str(), nullptr);
#endif
        g_log = fopen((dir + "\\cli.log").c_str(), "w");
    }
    say("tune: SIMULATION, PC only (no port). lap %s\n", lap_path.c_str());
    tune::Lap lap;
    if (!tune::load_lap(lap_path, rig, lap, err, from, to, arm)) { say("tune: lap: %s\n", err.c_str()); return 3; }
    const tune::RigModel base = rig;
    rig = tune::rig_for_lap(base, lap, mode);   // REVIEW R2: the window's rule
    for (const std::string& n : rig.notes) say("  %s\n", n.c_str());
    say("  %zu frames, %.1f s, kind %s%s\n", lap.fr.size(), lap.seconds(), lap.kind.c_str(), lap.app_applied ? " (COM:RAW: the run's own sign/gain)" : "");
    if (lap.arms.size() > 1) say("  arm %u of the log's %zu arms (--arm to pick another)\n", lap.arm, lap.arms.size());
    if (!lap.shaped.empty()) say("  WARNING: recorded with the link's shaping on (EV shape %s): replayed as recorded, not shaped again\n", lap.shaped.c_str());
    say("  settings: %s\n", rig.settings_src.c_str());
    say("  governor: %s\n", rig.gov_text().c_str());
    // The reference (identity shaping) for the cue kept, when shaping is set.
    tune::Replay ref; bool have_ref = false;
    if (rig.shape.any()) {
        tune::RigModel r0 = rig; r0.shape = tune::AxisShape();
        if (!tune::replay(r0, lap, ref, err)) { say("tune: replay: %s\n", err.c_str()); return 3; }
        have_ref = true;
    }
    tune::Replay rp;
    if (!tune::replay(rig, lap, rp, err)) { say("tune: replay: %s\n", err.c_str()); return 3; }
    say("  replay %.2f s wall: %zu evaluations, cue soft %u, IK-limited evals %u, window evals %u\n", rp.wall_s, rp.ev.size(), rp.cue_soft, rp.evals_limited, rp.evals_win);
    tune::Analysis an; tune::analyze(rp, an, have_ref ? &ref : nullptr);
    for (int s = 0; s < 2; ++s) {
        const tune::LaneRun& L = rp.lane[s];
        if (!L.ran) {
            if (L.refused.empty()) say("  set %d %s: off (the comparison; --set lanes%d.enabled=1)\n", s, L.ls.name.c_str(), s);
            else say("  set %d %s: not replayed, refused by the board's rules: %s\n", s, L.ls.name.c_str(), L.refused.c_str());
            continue;
        }
        say("  set %d %s: %s, worst budget %.1f %%, hard %d, spread max %d / %d [settings: %s]\n", s, L.ls.name.c_str(), an.ok[s] ? "INSIDE" : "OUTSIDE",
            an.worst[s] * 100.0, an.hard[s], L.spread_max, L.div_judge, lap_settings_name(mode));
        if (an.stream_gaps)
            say("    stream gaps left out: %s, worst %.1f %% (%u gaps, %u frames skipped; %d events on a gap, %d hard; evaluations left out: speed %.0f %%, w100 %.0f %%)\n",
                an.ok_ex_gap[s] ? "INSIDE" : "OUTSIDE", an.worst_ex_gap[s] * 100.0, an.stream_gaps, an.stream_frames_skipped, an.events_on_gap[s], an.hard_on_gap[s],
                an.gap_ex_frac[0] * 100.0, an.gap_ex_frac[3] * 100.0);
        for (size_t i = 0; i < an.lines[s].size() && i < 5; ++i) say("    %s\n", an.lines[s][i].c_str());
    }
    if (an.gov.on) {
        say("  governor (SIMULATION): delivered surge %.1f %%, sway %.1f %%, heave %.1f %%, roll %.1f %%, pitch %.1f %%, yaw %.1f %%; heave given up p99 %.2f mm, max %.1f mm\n",
            an.gov.ax[0].delivered * 100.0, an.gov.ax[1].delivered * 100.0, an.gov.ax[2].delivered * 100.0, an.gov.ax[3].delivered * 100.0,
            an.gov.ax[4].delivered * 100.0, an.gov.ax[5].delivered * 100.0, an.gov.ax[2].p99, an.gov.ax[2].max);
        for (const std::string& t : an.gov.lines) say("    %s\n", t.c_str());
    }
    tune::Suggestion sug; tune::Analysis after; tune::Replay rafter;
    if (sug_set == 0 || sug_set == 1) {
        say("tune: suggestion for lane set %d\n", sug_set);
        std::vector<tune::Lap> extra(more_laps.size());
        std::vector<tune::RigModel> rigs{rig};
        std::vector<const tune::Lap*> laps{&lap};
        for (size_t i = 0; i < more_laps.size(); ++i) {
            if (!tune::load_lap(more_laps[i], base, extra[i], err)) { say("tune: --suggest-lap: %s\n", err.c_str()); return 3; }
            rigs.push_back(tune::rig_for_lap(base, extra[i], mode));
            rigs.back().shape = rig.shape;
            say("  + lap %s (%.1f s), settings: %s\n", extra[i].name.c_str(), extra[i].seconds(), rigs.back().settings_src.c_str());
        }
        for (size_t i = 0; i < extra.size(); ++i) laps.push_back(&extra[i]);
        if (!tune::suggest_laps(rigs, laps, sug_set, sug, err, [](const std::string& m, float) { say("  .. %s\n", m.c_str()); }, nullptr, max_iter)) {
            say("tune: suggest: %s\n", err.c_str()); return 3;
        }
        say("  %s\n", sug.summary.c_str());
        for (const tune::SuggestLap& l : sug.laps)
            say("  lap %s: %s, worst %.1f %% (counting stream gaps: %s, %.1f %%), %d hard\n", l.name.c_str(), l.ok ? "INSIDE" : "OUTSIDE", l.worst * 100.0,
                l.ok_all ? "inside" : "OUTSIDE", l.worst_all * 100.0, l.hard);
        tune::RigModel r2 = rig; r2.shape = sug.best;
        tune::Replay r0; tune::RigModel rz = rig; rz.shape = tune::AxisShape();
        if (!tune::replay(rz, lap, r0, err) || !tune::replay(r2, lap, rafter, err)) { say("tune: confirm replay: %s\n", err.c_str()); return 3; }
        tune::analyze(rafter, after, &r0);
        for (int s = 0; s < 2; ++s) if ((after.lane_mask >> s) & 1) say("  confirm set %d: %s, worst %.1f %%, hard %d\n", s, after.ok[s] ? "INSIDE" : "OUTSIDE", after.worst[s] * 100.0, after.hard[s]);
    }
    std::vector<std::string> files;
    if (!tune::write_report(dir, rp, an, sug.valid ? &sug : nullptr, sug.valid ? &after : nullptr, err, &files)) { say("tune: report: %s\n", err.c_str()); return 3; }
    say("tune: report written to %s (%zu files)\n", dir.c_str(), files.size());
    if (g_log) fclose(g_log);
    return 0;
}
