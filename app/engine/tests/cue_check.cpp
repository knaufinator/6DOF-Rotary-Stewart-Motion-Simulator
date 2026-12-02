// UI2 round 4: the graph correctness check. Replays the samples the rig software fed its cue preview (debug_cue_trace) through an
// INDEPENDENT r14::CueStage started from the profile's own JSON (gp::from_json -> gp::cue_tune: the floats the board makes from
// the profile's lines), and compares sample for sample with what the preview sent to the plot. Also prints, per motion, the RMS
// of the game's values and of the rig's (after the settings), so the size of the rig line can be reasoned about.
//   cue_check <trace.json>          -> one JSON line: {n, max_abs_diff, rms_game[6], rms_rig[6], ...}; exit 0 when equal (< 1e-4)
//   cue_check --step <axis> <trace.json>  (round 5) -> {axis, measured_s, formula_s}: a steady push (20 % on that motion) through an
//       independent CueStage with the trace's profile; measured_s = time until the rig's output stays below 10 % of its peak; formula_s
//       = the washout high-pass alone (ui2_return.h). measured_s is the same measurement as the engine's ui2::cue_return_s (profile_get.return_s). Exit 0 when formula_s is within 25 %.
#include "game_profile.h"
#include "R14CueStage.h"
#include "cJSON.h"
#include "../../ui2/ui2_return.h"
#include "../ui2_return_cue.h"   // round 6: the board's axis scales (the preview uses them)
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstdlib>
#include <algorithm>

static int step_mode(int axis, const gp::GameProfile& p) {
    r14::CueStage cue; float scale[6]; ui2::rig_scales(scale);
    cue.start(gp::cue_tune(p), scale, 100);
    float in[6] = {0, 0, 0, 0, 0, 0}, pose[6];
    uint32_t seq = 1; int64_t t = 0; double peak = 0, last_big = 0;
    std::vector<double> out;
    for (int k = 0; k < 300; ++k) { cue.feed(seq++, in, t, pose); t += 10000; }   // 3 s at rest
    in[axis] = 20.0f;
    for (int k = 0; k < 3000; ++k) { const float y = cue.feed(seq++, in, t, pose) ? cue.out_pct[axis] : 0.0f; t += 10000; out.push_back(y); peak = std::max(peak, std::fabs(double(y))); }
    for (size_t k = 0; k < out.size(); ++k) if (std::fabs(out[k]) >= 0.1 * peak) last_big = (k + 1) * 0.01;
    const r14::CueWash w = gp::wash_in_force(p);
    const double f = ui2::return_time_s(w.hp_mhz[axis], w.hp_q_milli[axis]);
    printf("{\"axis\":%d,\"peak_pct\":%.3f,\"measured_s\":%.3f,\"formula_s\":%.3f,\"hp_mhz\":%d,\"q_milli\":%d}\n", axis, peak, last_big, f, (int)w.hp_mhz[axis], (int)w.hp_q_milli[axis]);
    return std::fabs(last_big - f) <= 0.25 * last_big ? 0 : 1;   // the high-pass alone is a sanity bound; the definition is measured_s
}

// Round 6: the sign of the rig line against the game line. For every motion: a +20 % step on that motion alone (shipped profile,
// seat tilt as in the profile), from rest. Prints, per motion, the rig output of THAT motion at the onset (largest |value| in the
// first 0.3 s), the largest response on any OTHER motion, and the value 1.5 s and 4 s into the held push (the return swing).
// Exit 0 when every motion's onset has the sign of the push and is the largest response.
static int signs_mode(const gp::GameProfile& p) {
    int bad = 0;
    printf("{\"signs\":[");
    for (int ax = 0; ax < 6; ++ax) {
        r14::CueStage cue; float scale[6]; ui2::rig_scales(scale);
        cue.start(gp::cue_tune(p), scale, 100);
        float in[6] = {0, 0, 0, 0, 0, 0}, pose[6];
        uint32_t seq = 1; int64_t t = 0;
        for (int k = 0; k < 300; ++k) { cue.feed(seq++, in, t, pose); t += 10000; }
        in[ax] = 20.0f;
        double onset = 0, other = 0, at15 = 0, at4 = 0, minv = 0; int other_ax = -1;
        for (int k = 0; k < 500; ++k) {
            if (!cue.feed(seq++, in, t, pose)) { t += 10000; continue; }
            t += 10000;
            const double y = cue.out_pct[ax];
            if (k < 30 && std::fabs(y) > std::fabs(onset)) onset = y;
            if (k < 30) for (int j = 0; j < 6; ++j) if (j != ax && std::fabs(cue.out_pct[j]) > std::fabs(other)) { other = cue.out_pct[j]; other_ax = j; }
            if (k == 150) at15 = y;
            if (k == 399) at4 = y;
            minv = std::min(minv, y);
        }
        const bool ok = onset > 0 && std::fabs(onset) >= std::fabs(other);
        if (!ok) ++bad;
        printf("%s{\"axis\":%d,\"onset\":%.3f,\"other_axis\":%d,\"other\":%.3f,\"at_1_5s\":%.3f,\"at_4s\":%.3f,\"min\":%.3f,\"ok\":%s}",
               ax ? "," : "", ax, onset, other_ax, other, at15, at4, minv, ok ? "true" : "false");
    }
    printf("]}\n");
    return bad ? 1 : 0;
}

int main(int argc, char** argv) {
    bool signs = false;
    if (argc >= 3 && std::string(argv[1]) == "--signs") { signs = true; argv += 1; argc -= 1; }
    int step_axis = -1;
    if (argc >= 4 && std::string(argv[1]) == "--step") { step_axis = atoi(argv[2]); argv += 2; argc -= 2; }
    if (argc < 2) { fprintf(stderr, "usage: cue_check [--step axis] <trace.json>\n"); return 2; }
    std::ifstream f(argv[1], std::ios::binary); std::stringstream ss; ss << f.rdbuf();
    cJSON* root = cJSON_Parse(ss.str().c_str());
    if (!root) { fprintf(stderr, "bad JSON\n"); return 2; }
    cJSON* prof = cJSON_GetObjectItem(root, "profile"); cJSON* rows = cJSON_GetObjectItem(root, "rows");
    char* pt = cJSON_PrintUnformatted(prof);
    gp::GameProfile p; std::string err;
    if (!pt || !gp::from_json(pt, p, err)) { fprintf(stderr, "profile: %s\n", err.c_str()); return 2; }
    cJSON_free(pt);
    if (step_axis >= 0) { const int rc = step_mode(step_axis, p); cJSON_Delete(root); return rc; }
    if (signs) { const int rc = signs_mode(p); cJSON_Delete(root); return rc; }
    r14::CueStage cue;
    float scale[6]; ui2::rig_scales(scale);
    cue.start(gp::cue_tune(p), scale, 100);
    double maxd = 0, sg[6] = {}, sr[6] = {}, sref[6] = {}; int n = 0;
    for (cJSON* r = rows ? rows->child : nullptr; r; r = r->next) {
        double v[14]; int k = 0;
        for (cJSON* x = r->child; x && k < 14; x = x->next) v[k++] = x->valuedouble;
        if (k < 14) continue;
        float in[6], pose[6], ref[6] = {0, 0, 0, 0, 0, 0};
        for (int i = 0; i < 6; ++i) in[i] = float(v[2 + i]);
        if (cue.feed(uint32_t(v[0]), in, int64_t(v[1]), pose)) for (int i = 0; i < 6; ++i) ref[i] = cue.out_pct[i];
        for (int i = 0; i < 6; ++i) {
            maxd = std::max(maxd, std::fabs(double(ref[i]) - v[8 + i]));
            sg[i] += v[2 + i] * v[2 + i]; sr[i] += v[8 + i] * v[8 + i]; sref[i] += double(ref[i]) * ref[i];
        }
        ++n;
    }
    printf("{\"n\":%d,\"max_abs_diff\":%.6g,\"gain\":%.3f,\"rms_game\":[", n, maxd, p.gain_milli / 1000.0);
    for (int i = 0; i < 6; ++i) printf("%s%.3f", i ? "," : "", n ? std::sqrt(sg[i] / n) : 0.0);
    printf("],\"rms_rig\":[");
    for (int i = 0; i < 6; ++i) printf("%s%.3f", i ? "," : "", n ? std::sqrt(sr[i] / n) : 0.0);
    printf("],\"rms_ref\":[");
    for (int i = 0; i < 6; ++i) printf("%s%.3f", i ? "," : "", n ? std::sqrt(sref[i] / n) : 0.0);
    printf("]}\n");
    cJSON_Delete(root);
    return (n > 0 && maxd < 1e-4) ? 0 : 1;
}
