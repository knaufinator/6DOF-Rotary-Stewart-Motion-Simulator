// Tuning wizard engine tests (no port, no window): the rig parser, the shaper, a replay of a synthetic lap, the
// analysis and the report. Usage: stewart-tune-tests <report dir>
#include "tune_engine.h"
#include "motion_guide.h"
#include "R14PoseStage.h"
#include "R14PoseGovernor.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static tune::Lap synth(double seconds, double heave_amp, double heave_hz, double surge_amp) {
    tune::Lap lap; lap.name = "synthetic"; lap.kind = "capture"; lap.app_applied = false;
    const int n = int(seconds * 100);
    for (int k = 0; k < n; ++k) {
        tune::Frame f; f.n = uint32_t(k + 1); f.t_us = int64_t(k) * 10000;
        const double t = k * 0.01;
        for (int i = 0; i < 6; ++i) f.pct[i] = 0;
        f.pct[2] = float(heave_amp * std::sin(2 * M_PI * heave_hz * t));
        f.pct[0] = float(surge_amp * (std::fmod(t, 8.0) < 2.0 ? -1.0 : 0.3));   // braking blocks
        f.pct[1] = float(40.0 * std::sin(2 * M_PI * 0.15 * t));
        lap.fr.push_back(f);
    }
    return lap;
}


// An r14.log with COM:RAW lines (milli-%): arms is a list of (arm id, frames, heave milli-%), optional lines before each arm.
struct ArmSpec { long id; int frames; long heave; std::string before; };
static std::string write_log(const std::string& path, const std::vector<ArmSpec>& arms, const std::string& head = "") {
    FILE* f = fopen(path.c_str(), "w");
    if (!f) return "";
    fputs(head.c_str(), f);
    double t = 100.0;
    for (const ArmSpec& a : arms) {
        if (!a.before.empty()) fprintf(f, "%.6f %s\n", t, a.before.c_str());
        for (int k = 0; k < a.frames; ++k, t += 0.01)
            fprintf(f, "%.6f TX 00 COM:RAW 7 %ld 10 %d 1000 0 %ld 0 0 0\n", t, a.id, k + 1, a.heave + k);
    }
    fclose(f);
    return path;
}
static bool write_text(const std::string& path, const char* text) {
    FILE* f = fopen(path.c_str(), "w"); if (!f) return false; fputs(text, f); fclose(f); return true;
}

// A plain IK for the stage-level check (the governor's off path never calls its Jacobian).
static int ik_lin(const float* p, int32_t* c) { for (int i = 0; i < 6; ++i) c[i] = int32_t(lroundf(p[i] * (i < 3 ? 100.0f : 10000.0f))); return 0; }

int main(int argc, char** argv) {
    const std::string dir = argc > 1 ? argv[1] : "tune-test-report";
    // 1. The parser takes the setup lines and replies as the board does.
    {
        tune::RigModel r; std::string err;
        CHECK(r.apply_line("719254.512429 EV setup COM:CUE 250 100000 0 100", tune::Tag::LOG));
        CHECK(std::fabs(r.cue_gain - 0.25f) < 1e-6f);
        CHECK(r.apply_line("719254.5 TX 0e02 COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000", tune::Tag::LOG));
        CHECK(r.pose_div == 8 && r.pose_lp_hz == 40.0f && r.jump_lin == 50.0f && r.jump_ang == 0.5f);
        CHECK(r.apply_line("1.0 TX 00 COM:STREAM LIVE 11 1 1 20000 500000 3800 3800 3800 50 200 63 4000 0 20000", tune::Tag::LOG));
        CHECK(r.lanes[0].w100 == 3800 && r.div_max == 4000 && r.win == 20000);
        CHECK(r.apply_line("2.0 RX GEAR:gear=1 confirmed=1 arm_ok=1 why=NONE ppd_milli=1388889 live_max=83333", tune::Tag::BOARD));
        CHECK(r.gear == 1 && r.tag("board.gear") == tune::Tag::BOARD);
        CHECK(r.apply_line("TILT:on=0 k_surge_milli=0", tune::Tag::BOARD) && r.tilt_on == 0);
        CHECK(r.apply_line("LIVECFG:w20=10000 acc=5000 w100=50000 default=3900,7800,3900", tune::Tag::BOARD) && r.lanes[1].cap_acc == 5000);
        CHECK(r.set("shape.lp_hz[2]=3", tune::Tag::USER, err) && r.shape.lp_hz[2] == 3.0f && r.shape.lp_hz[1] == 0.0f);
        CHECK(r.set("shape.gain=0.8", tune::Tag::USER, err) && r.shape.gain[5] == 0.8f);
        CHECK(!r.set("nope=1", tune::Tag::USER, err));
        tune::RigModel r2; CHECK(r2.from_json(r.to_json(), err)); CHECK(r2.shape.lp_hz[2] == 3.0f && r2.lanes[0].w100 == 3800);
        CHECK(r.limit_counts() == 83333 && r.div_counts() == 4000);
    }
    // 2. The shaper: identity passes the values; a low-pass settles on a constant; a repeated index holds.
    {
        tune::AxisShaper s; s.start(tune::AxisShape(), 100);
        const float x[6] = {1, -2, 3, -4, 5, -6}; float y[6];
        s.feed(1, x, y); for (int i = 0; i < 6; ++i) CHECK(y[i] == x[i]);
        tune::AxisShape sh; sh.lp_hz[2] = 2.0f; sh.gain[0] = 0.5f;
        s.start(sh, 100);
        s.feed(1, x, y); CHECK(std::fabs(y[2] - 3.0f) < 1e-4f); CHECK(std::fabs(y[0] - 0.5f) < 1e-6f);
        const float z[6] = {1, -2, 0, -4, 5, -6};
        s.feed(2, z, y); const float y2 = y[2]; CHECK(y2 > 2.5f && y2 < 3.0f);
        s.feed(2, z, y); CHECK(y[2] == y2);
    }
    // 3. Replay: deterministic, both lane sets; a hard heave at 3 Hz is blamed on heave 1-5 Hz.
    //    set A (the 190k comparison) is off by default; it is turned on here to test both.
    {
        tune::RigModel d; CHECK(d.lanes[0].enabled == 0 && d.lanes[1].enabled == 1);
        tune::Lap l = synth(5.0, 20.0, 1.0, 20.0); tune::Replay x; std::string e;
        CHECK(tune::replay(d, l, x, e)); CHECK(!x.lane[0].ran && x.lane[0].refused.empty() && x.lane[1].ran);
    }
    tune::RigModel rig; rig.lanes[0].enabled = 1;
    tune::Lap lap = synth(30.0, 90.0, 3.0, 60.0);
    tune::Replay a, b; std::string err;
    CHECK(tune::replay(rig, lap, a, err)); CHECK(tune::replay(rig, lap, b, err));
    CHECK(a.ev.size() == b.ev.size() && !a.ev.empty());
    bool same = a.ev.size() == b.ev.size();
    for (size_t k = 0; same && k < a.ev.size(); ++k) for (int i = 0; i < 6; ++i) if (a.ev[k].want[i] != b.ev[k].want[i]) same = false;
    CHECK(same);
    CHECK(a.lane[0].ran && a.lane[1].ran);
    printf("replay %.2f s wall, %zu evals, blocks %zu / %zu\n", a.wall_s, a.ev.size(), a.lane[0].blk.size(), a.lane[1].blk.size());
    tune::Analysis an; tune::analyze(a, an);
    CHECK(an.valid);
    printf("set0 worst %.2f hard %d; set1 worst %.2f hard %d\n", an.worst[0], an.hard[0], an.worst[1], an.hard[1]);
    double hv = 0, tot = 0;
    for (int i = 0; i < 6; ++i) for (int k = 0; k < 3; ++k) { tot += an.blame[0][i][k]; if (i == 2) hv += an.blame[0][i][k]; }
    printf("heave share of blame (set 0): %.2f\n", tot > 0 ? hv / tot : -1.0);
    CHECK(tot > 0 && hv / tot > 0.5);
    // 4. A build-33 line is refused against build-32 ceilings.
    {
        tune::RigModel r = rig; r.lanes[1].cap_w20 = 3900; r.lanes[1].cap_acc = 7800; r.lanes[1].cap_w100 = 3900;
        tune::Replay x; CHECK(tune::replay(r, lap, x, err)); CHECK(!x.lane[1].ran && x.lane[1].refused == "W20");
    }

    // ---- FIX1 (REVIEW R1-R9) ----
    // R1: a lap recorded with the link's shaping on (EV shape) is replayed as recorded: the model's shaping is not applied
    //     again; apply_log reads the EV shape; a suggestion refuses such a lap.
    {
        const std::string p = write_log("tune-test-shaped.log", {{21, 40, 5000, "EV shape surge g0.50 lp off, sway g1.00 lp off, heave g1.00 lp 3.00 Hz, roll g1.00 lp off, pitch g1.00 lp off, yaw g1.00 lp off"}});
        tune::RigModel m; tune::Lap l; std::string e;
        CHECK(tune::load_lap(p, m, l, e)); CHECK(l.shaped.find("surge g0.50") == 0);
        CHECK(m.apply_log(p) >= 0 && m.log_shape.find("surge g0.50") == 0);
        tune::RigModel ms = m; ms.shape.gain[2] = 0.5f; ms.shape.lp_hz[0] = 2.0f;
        tune::Replay a1, a2; CHECK(tune::replay(ms, l, a1, e)); CHECK(tune::replay(m, l, a2, e));
        CHECK(a1.shape_skipped && !a2.shape_skipped && a1.lap_shaped == l.shaped);
        bool same = a1.fr.size() == a2.fr.size();
        for (size_t k = 0; same && k < a1.fr.size(); ++k) for (int i = 0; i < 6; ++i) if (a1.fr[k].in[i] != a2.fr[k].in[i]) same = false;
        CHECK(same);
        tune::Suggestion sg; CHECK(!tune::suggest(m, l, 1, sg, e) && e.find("shaping") != std::string::npos);
        // An identity line after a shaped run: the second arm is not shaped.
        const std::string p2 = write_log("tune-test-shaped2.log", {{31, 20, 0, "EV shape surge g0.50 lp off"}, {32, 20, 0, "EV shape identity"}});
        tune::Lap l2; CHECK(tune::load_lap(p2, m, l2, e, 0, -1, 32)); CHECK(l2.shaped.empty() && l2.arm == 32);
        tune::Lap l3; CHECK(tune::load_lap(p2, m, l3, e)); CHECK(!l3.shaped.empty() && l3.arm == 31);
    }
    // R2: one rule for the lap settings: MODEL leaves the rig; RECORDED takes the lap's r14.log, keeps USER values, says so.
    {
        const std::string p = write_log("tune-test-rec.log", {{41, 30, 0, ""}}, "99.0 EV setup COM:CUE 250 100000 0 100\n");
        tune::RigModel base; std::string e; tune::Lap l; CHECK(tune::load_lap(p, base, l, e));
        const float g0 = base.cue_gain;
        tune::RigModel mo = tune::rig_for_lap(base, l, tune::LapSettings::MODEL);
        CHECK(mo.cue_gain == g0 && mo.settings_src.find("model") == 0);
        tune::RigModel re = tune::rig_for_lap(base, l, tune::LapSettings::RECORDED);
        CHECK(std::fabs(re.cue_gain - 0.25f) < 1e-6f && re.settings_src.find("as recorded") == 0);
        CHECK(base.set("cue.gain=0.6", tune::Tag::USER, e));
        tune::RigModel ru = tune::rig_for_lap(base, l, tune::LapSettings::RECORDED);
        CHECK(std::fabs(ru.cue_gain - 0.6f) < 1e-6f && ru.settings_src.find("hand-set") != std::string::npos);
        tune::LapSettings ms; CHECK(tune::lap_settings_parse("recorded", ms) && ms == tune::LapSettings::RECORDED);
        CHECK(tune::lap_settings_parse("model", ms) && ms == tune::LapSettings::MODEL && !tune::lap_settings_parse("x", ms));
    }
    // R3: at gear 1, 500k pps = 3000 rpm = Pn051: the drive speed is the rate rule again, shown and not judged.
    {
        tune::RigModel m; tune::Lap l = synth(10.0, 90.0, 3.0, 60.0); tune::Replay x; std::string e;
        CHECK(tune::replay(m, l, x, e)); tune::Analysis an; tune::analyze(x, an);
        bool any_judged = false; double ds = 0, other = 0;
        for (int arm = 0; arm < 6; ++arm) {
            const tune::Budget& b = an.bud[1][arm]; any_judged = any_judged || b.drv_speed_judged; ds = std::max(ds, b.drv_speed);
            for (double v : {b.travel, b.window, b.speed, b.w20, b.acc, b.w100, b.drv_fe}) other = std::max(other, v);
        }
        CHECK(!any_judged);
        CHECK(an.ev_count[1][tune::EV_DRIVE_SPEED] == 0);
        if (ds > other + 1e-6) CHECK(an.worst[1] < ds);   // the drive speed does not set the verdict
        tune::RigModel m2 = m; m2.pn051 = 2000;                 // a lower Pn051: the drive speed is a limit of its own
        tune::Replay y; CHECK(tune::replay(m2, l, y, e)); tune::Analysis a2; tune::analyze(y, a2);
        CHECK(a2.bud[1][0].drv_speed_judged);
        printf("R3: drive speed %.0f %% not judged; worst %.0f %%\n", ds * 100, an.worst[1] * 100);
    }
    // R4: cue kept apart: a copy at 0.8 x amplitude, 50 ms late, keeps 80 % amplitude, shows the 50 ms lag, and its shape
    //     match with the lag taken out is 0.8, while the plain shape match counts the lag as loss.
    {
        std::vector<float> ref(2000), x(2000);
        for (size_t k = 0; k < ref.size(); ++k) ref[k] = float(std::sin(2 * M_PI * 1.5 * double(k) / 100.0));
        for (size_t k = 0; k < x.size(); ++k) x[k] = k >= 5 ? 0.8f * ref[k - 5] : 0.0f;
        const tune::KeptStats ks = tune::cue_kept(x.data(), ref.data(), x.size(), 1, 100.0);
        printf("R4: amp %.3f lag %.0f ms match %.3f match_lag %.3f\n", ks.amp, ks.lag_ms, ks.match, ks.match_lag);
        CHECK(std::fabs(ks.amp - 0.8) < 0.01); CHECK(std::fabs(ks.lag_ms - 50.0) < 1e-6); CHECK(std::fabs(ks.match_lag - 0.8) < 0.01);
        CHECK(ks.match < 0.6);
        const tune::KeptStats id = tune::cue_kept(ref.data(), ref.data(), ref.size(), 1, 100.0);
        CHECK(id.amp == 1.0 && id.lag_ms == 0 && id.match == 1.0 && id.match_lag == 1.0);
        // In the analysis: a low-pass on heave keeps most of the amplitude though its shape match is lower.
        tune::RigModel m; tune::Lap l = synth(20.0, 40.0, 1.0, 0.0); tune::Replay r0, r1; std::string e;
        tune::RigModel ms = m; ms.shape.lp_hz[2] = 3.0f;
        CHECK(tune::replay(m, l, r0, e) && tune::replay(ms, l, r1, e));
        tune::Analysis an; tune::analyze(r1, an, &r0);
        printf("R4 analysis: heave amp %.2f lag %.0f ms shape match %.2f\n", an.amp_kept[2], an.lag_ms[2], an.kept[2]);
        CHECK(an.have_ref && an.amp_kept[2] > 0.8 && an.lag_ms[2] > 0 && an.match_lag[2] >= an.kept[2]);
    }
    // R5: a frame-index skip is a stream event; a limit event on it is not blamed on an axis.
    {
        auto step_lap = [](bool skip) {
            tune::Lap l; l.name = skip ? "step-skip" : "step"; l.kind = "capture";
            uint32_t n = 1;
            for (int k = 0; k < 1200; ++k) {
                tune::Frame f; f.n = n; f.t_us = int64_t(n - 1) * 10000;
                for (int i = 0; i < 6; ++i) f.pct[i] = 0;
                f.pct[2] = k >= 600 ? 90.0f : 0.0f;
                l.fr.push_back(f);
                n += (skip && k == 599) ? 5 : 1;   // four frames missing in front of the step
            }
            return l;
        };
        tune::RigModel m; std::string e;
        tune::Replay rs, rc; CHECK(tune::replay(m, step_lap(true), rs, e) && tune::replay(m, step_lap(false), rc, e));
        tune::Analysis as, ac; tune::analyze(rs, as); tune::analyze(rc, ac);
        CHECK(as.stream_gaps == 1 && as.stream_frames_skipped == 4 && ac.stream_gaps == 0);
        int gev = 0; for (const tune::Event& x : as.cue_ev) if (x.type == tune::EV_STREAM_GAP) { ++gev; CHECK(x.stream_gap == 4 && std::fabs(x.gap_t - 6.04) < 0.02); }
        CHECK(gev == 1 && as.ev_count[1][tune::EV_STREAM_GAP] == 1);
        CHECK(ac.events_on_gap[1] == 0);
        printf("R5: on gap %d (hard %d) of %zu lane events; worst %.2f, ex gap %.2f\n", as.events_on_gap[1], as.hard_on_gap[1], as.ev[1].size(), as.worst[1], as.worst_ex_gap[1]);
        for (const tune::Event& x : as.ev[1]) if (x.stream_gap) CHECK(x.gap_t > 6.0 && x.gap_t < 6.1);
        CHECK(as.worst_ex_gap[1] <= as.worst[1] + 1e-9);
        bool line = false; for (const std::string& t : as.lines[1]) if (t.find("Stream:") == 0) line = true;
        CHECK(line);
    }
    // R7: one setting for two laps, verified on each.
    {
        tune::RigModel m; std::string e;
        tune::Lap la = synth(8.0, 90.0, 3.0, 40.0); la.name = "A";
        tune::Lap lb = synth(8.0, 60.0, 6.0, 80.0); lb.name = "B";
        tune::Suggestion sg;
        CHECK(tune::suggest_laps({m, m}, {&la, &lb}, 1, sg, e, tune::Progress(), nullptr, 8));
        CHECK(sg.valid && sg.laps.size() == 2 && sg.laps[0].name == "A" && sg.laps[1].name == "B");
        CHECK(sg.scope.find("2 laps") != std::string::npos);
        printf("R7: %s\n", sg.summary.c_str());
        // The setting is the same for both and each lap's verdict is its own replay with it.
        for (int i = 0; i < 2; ++i) {
            tune::RigModel r = m; r.shape = sg.best; tune::Replay x; tune::Analysis an;
            CHECK(tune::replay(r, i ? lb : la, x, e)); tune::analyze(x, an);
            CHECK(std::fabs(an.worst_ex_gap[1] - sg.laps[size_t(i)].worst) < 1e-9);
        }
        tune::Suggestion s1; CHECK(tune::suggest(m, la, 1, s1, e, tune::Progress(), nullptr, 4)); CHECK(s1.scope.find("for this lap") == 0);
        CHECK(!tune::suggest_laps({m}, {&la, &lb}, 1, s1, e));   // one rig per lap
    }
    // R8: an r14.log with two arms: the arm id is honoured.
    {
        const std::string p = write_log("tune-test-arms.log", {{11, 25, 1000, ""}, {12, 30, 7000, ""}});
        tune::RigModel m; std::string e; tune::Lap a, b, c;
        CHECK(tune::load_lap(p, m, a, e)); CHECK(a.arm == 11 && a.fr.size() == 25 && a.arms.size() == 2 && std::fabs(a.fr[0].pct[2] - 1.0f) < 1e-6f);
        CHECK(tune::load_lap(p, m, b, e, 0, -1, 12)); CHECK(b.arm == 12 && b.fr.size() == 30 && std::fabs(b.fr[0].pct[2] - 7.0f) < 1e-6f);
        bool mono = true; for (size_t k = 1; k < b.fr.size(); ++k) if (b.fr[k].n <= b.fr[k - 1].n) mono = false;
        CHECK(mono);
        CHECK(!tune::load_lap(p, m, c, e, 0, -1, 99) && e.find("arm 99") != std::string::npos);
    }
    // R9: a refused Pn file changes nothing; a file listing only M0 is taken for all six and flagged.
    {
        tune::RigModel m; std::string e;
        const int32_t p051 = m.pn051, p098 = m.pn098; const float p111 = m.pn111;
        CHECK(write_text("tune-test-pn-bad.json", "{\"confirmed\": true, \"drives\": {\"M0\": {\"Pn051\": 2500, \"Pn111\": 30, \"Pn098\": 2, \"Pn103\": 10}, \"M1\": {\"Pn051\": 2500, \"Pn111\": 30, \"Pn098\": 2, \"Pn103\": 20}}}"));
        CHECK(!m.load_pn_file("tune-test-pn-bad.json", e) && e.find("Pn103") != std::string::npos);
        CHECK(m.pn051 == p051 && m.pn098 == p098 && m.pn111 == p111 && m.tag("drive.pn051") != tune::Tag::PNFILE && m.pn_file.empty());
        CHECK(write_text("tune-test-pn-m0.json", "{\"confirmed\": true, \"date\": \"2026-11-23\", \"drives\": {\"M0\": {\"Pn051\": 2800}}}"));
        CHECK(m.load_pn_file("tune-test-pn-m0.json", e)); CHECK(m.pn051 == 2800 && !m.pn_file_warn.empty() && m.pn_file_warn.find("M0 only") != std::string::npos);
        CHECK(write_text("tune-test-pn-no.json", "{\"confirmed\": false, \"drives\": {\"M0\": {\"Pn051\": 1000}}}"));
        CHECK(!m.load_pn_file("tune-test-pn-no.json", e) && m.pn051 == 2800);
    }
    // G. Build 34 pose governor (vendored t34 52b540a headers).
    // G1. The stage with a governor that is off is the stage with none, bit for bit (the firmware's own claim, checked on the copy here).
    {
        r14::PoseTune pt; pt.div = 8; pt.lp_hz = 40; pt.lp_q = 0.707f; pt.interp = true; pt.window = 80000; pt.in_ms = 300; pt.out_ms = 300;
        r14::PoseStage s0, s1; r14::PoseGovernor gv; r14::GovTune off; gv.start(off);
        const int32_t z[6] = {}; s0.start(pt, z, 63); s1.start(pt, z, 63); s0.live = s1.live = true; s1.gov = &gv;
        r14::PoseInput in; bool same_off = true;
        for (int k = 0; k < 4000; ++k) {
            const int64_t now = int64_t(k) * 500;
            if (k % 20 == 0) {
                for (int i = 0; i < 6; ++i) { in.from[i] = s0.u[i]; in.in[i] = float((i < 3 ? 30.0 : 0.05) * std::sin(0.0007 * k * (i + 1))); }
                in.t0 = now; in.dur = 10000; ++in.seq;
            }
            if (k % 8 == 0) { s0.evaluate(in, now, ik_lin, 63); s1.evaluate(in, now, ik_lin, 63); for (int i = 0; i < 6; ++i) if (s0.want[i] != s1.want[i]) same_off = false; }
        }
        CHECK(same_off);
    }
    // G2. The rig: off by default, its bounds, the board's lines and replies, JSON.
    {
        tune::RigModel g; std::string e, why;
        CHECK(g.gov_on == 0 && g.gov_valid(&why) && g.gov_groups_text() == "110222" && g.gov_vmax_eff() == g.lanes[1].vmax && g.gov_per_us == 5500 && g.gov_sim_div == 12);
        CHECK(g.gov_text().find("off; gives up heave then sway+surge then roll+pitch+yaw") == 0);
        CHECK(g.apply_line("12.5 TX 00 COM:GOV on 1 use 900 rise 100 tau 40 groups 000000 edge 600 vmax 400000 per 5000", tune::Tag::LOG));
        CHECK(g.gov_on == 1 && g.gov_use_pm == 900 && g.gov_rise == 100 && g.gov_tau_ms == 40 && g.gov_groups[2] == 0 && g.gov_edge_md == 600 && g.gov_vmax == 400000 && g.gov_per_us == 5000 && g.tag("gov.on") == tune::Tag::LOG);
        CHECK(g.apply_line("13.0 RX GOV:on=0 use_pm=950 rise=25 tau_ms=30 groups=110222 edge_md=500 vmax=500000 per_us=5500 dt_us=0 armed=0 travel=0 evals=0", tune::Tag::BOARD));
        CHECK(g.gov_on == 0 && g.gov_groups[0] == 1 && g.gov_per_us == 5500 && g.tag("gov.groups") == tune::Tag::BOARD);
        CHECK(!g.apply_line("COM:GOV on 1 use 900 rise 100 tau 40 groups 0003 edge 600 vmax 400000", tune::Tag::LOG));
        CHECK(g.set("gov.on=1", tune::Tag::USER, e) && g.set("gov.groups=2,2,1,0,0,0", tune::Tag::USER, e) && g.gov_groups[3] == 0 && g.gov_groups[0] == 2);
        tune::RigModel g2; CHECK(g2.from_json(g.to_json(), e) && g2.gov_on == 1 && g2.gov_groups[0] == 2);
        g.gov_use_pm = 50; CHECK(!g.gov_valid(&why) && why.find("use") != std::string::npos); g.gov_use_pm = 950;
        g.gov_per_us = 3000; CHECK(!g.gov_valid(&why)); g.gov_per_us = 0; CHECK(g.gov_valid(&why));
        g.gov_groups[1] = 3; CHECK(!g.gov_valid(&why));
        tune::RigModel lim; CHECK(lim.apply_line("COM:CUE 450 0 0 100", tune::Tag::LOG) && lim.lim_pct == 0.0f);   // build 33b: lim 0 = no soft limit
    }
    // G3. Replay with the governor on, against off, on a hard synthetic lap (SIMULATION): the six arms stay together (no
    //     divergence event, a small spread), every fraction is within [0, 1], heave is given up and rotations are not, and the
    //     governed pose never moves an axis against the request's own motion. Off: gpose == pose and every fraction 1.
    {
        tune::RigModel off; tune::RigModel on = off; on.gov_on = 1;
        tune::Lap gl = synth(20.0, 90.0, 3.0, 60.0);
        tune::Replay r0, r1; std::string e;
        CHECK(tune::replay(off, gl, r0, e)); CHECK(tune::replay(on, gl, r1, e));
        bool off_id = !r0.gov_on && r0.eval_div == 8;
        for (const tune::EvalRec& v : r0.ev) for (int i = 0; i < 6; ++i) if (v.gpose[i] != v.pose[i] || (i < 3 && v.gs[i] != 1.0f)) off_id = false;
        CHECK(off_id);
        CHECK(r1.gov_on && r1.eval_div == 12 && std::fabs(r1.eval_dt - 0.006) < 1e-9 && std::fabs(r1.gov_dt_used - 0.0055f) < 1e-6f);
        CHECK(r1.gov_travel == r1.rig.win_counts() - int32_t(lroundf(0.5f * float(r1.ppd))));
        tune::Analysis a0, a1; tune::analyze(r0, a0); tune::analyze(r1, a1);
        printf("G3: off spread %d div events %u; on spread %d div events %u; cuts %u/%u/%u s_min %.2f/%.2f/%.2f; heave delivered %.3f p99 %.1f mm; rot max %.4f deg\n",
               r0.lane[1].spread_max, r0.lane[1].div_events, r1.lane[1].spread_max, r1.lane[1].div_events, r1.gov_cut[0], r1.gov_cut[1], r1.gov_cut[2],
               r1.gov_s_min[0], r1.gov_s_min[1], r1.gov_s_min[2], a1.gov.ax[2].delivered, a1.gov.ax[2].p99, std::max(a1.gov.ax[3].max, std::max(a1.gov.ax[4].max, a1.gov.ax[5].max)));
        CHECK(a1.gov.on && !a0.gov.on);
        CHECK(r0.lane[1].div_events > 0);                    // the per-lane clipping today ends this lap
        CHECK(r1.lane[1].div_events == 0 && r1.lane[1].spread_max < r1.lane[1].div_judge);
        CHECK(r1.gov_cut[0] > 0 && r1.gov_s_min[0] < 1.0f && a1.gov.ax[2].delivered < 1.0 && a1.gov.ax[2].max > 0.0);
        CHECK(r1.gov_s_min[2] == 1.0f && r1.gov_cut[2] == 0);   // rotations kept
        bool in01 = true; int wrong = 0;
        for (size_t k = 1; k < r1.ev.size(); ++k) {
            const tune::EvalRec& v = r1.ev[k]; const tune::EvalRec& p = r1.ev[k - 1];
            for (int g = 0; g < 3; ++g) if (!(v.gs[g] >= 0.0f && v.gs[g] <= 1.0f)) in01 = false;
            for (int d = 0; d < 6; ++d) {
                const double dr = double(v.pose[d]) - double(p.pose[d]), dg = double(v.gpose[d]) - double(p.gpose[d]);
                const double still = (d < 3 ? 5.0 : 0.0087) * r1.eval_dt;
                if (std::fabs(dr) > still && dg * dr < -1e-9) ++wrong;
            }
        }
        printf("G3: wrong-way axis steps %d of %zu evaluations\n", wrong, r1.ev.size());
        CHECK(in01 && wrong == 0);
        CHECK(!a1.gov.lines.empty() && !a1.gov.episodes.empty());
        std::vector<std::string> gf;
        CHECK(tune::write_report(dir + "\\gov", r1, a1, nullptr, nullptr, e, &gf));
        bool svg = false; for (const std::string& f : gf) if (f.find("governor.svg") != std::string::npos) svg = true;
        CHECK(svg);
        // Invalid settings are refused before a replay.
        tune::RigModel bad = on; bad.gov_rise = 0; tune::Replay rb; CHECK(!tune::replay(bad, gl, rb, e) && e.find("rise") != std::string::npos);
    }
    // H. The motion guide is in the app, and every section the app links to exists in it.
    {
        CHECK(tune::motion_guide_text().size() > 10000);
        CHECK(tune::motion_guide_sections().size() > 20);
        for (int i = 0; i < tune::kGuideAnchorCount; ++i) {
            const int k = tune::motion_guide_find(tune::kGuideAnchors[i]);
            if (k < 0) printf("guide: anchor %s missing\n", tune::kGuideAnchors[i]);
            CHECK(k >= 0);
        }
        CHECK(tune::motion_guide_find("no-such-anchor") < 0);
    }
    // 5. Report files.
    std::vector<std::string> files;
    CHECK(tune::write_report(dir, a, an, nullptr, nullptr, err, &files));
    CHECK(files.size() >= 10);
    printf("%s (%d failures)\n", g_fail ? "FAILED" : "ok", g_fail);
    return g_fail ? 1 : 0;
}
