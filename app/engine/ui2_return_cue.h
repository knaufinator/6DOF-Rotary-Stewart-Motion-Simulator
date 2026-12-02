#pragma once
// UI2 rounds 5-6: the rig line's motion code, run in the rig software, and the ONE definition of "back to the middle in about X s".
//
// rig_scales(): the board's axis scales (stewart-core computeAxisScalesFromGeometry on the commissioning geometry, tune::RigModel
// defaults, as tune_chain.cpp does). Round 6: the preview used scale 1 on every axis; the cue's percent output does not depend on
// it EXCEPT the seat tilt (R14CueStage.h tilt_step adds tilt_deg * 100 / scale to roll and pitch before out_pct), so with scale 1
// a tilt of a few degrees read as hundreds of percent. With the board's scales the rig line INCLUDES seat tilt, as the board does.
//
// cue_return_s(): a steady 20 % push on one motion through the motion code (r14::CueStage from the profile, 100 samples/s), and
// the time from the start of the push until the rig's output stays below 10 % of its peak. Round 6: measured WITHOUT that
// motion's extra smoothing (cueax lp) and without seat tilt, so the return-to-the-middle control has its own time;
// smooth_delay_s() is what the smoothing adds on top (shown separately).
#include "game_profile.h"
#include "R14CueStage.h"
#include "InverseKinematics.h"
#include "AxisScaling.h"
#include "tune_rig.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ui2 {
inline void rig_scales(float s[6]) {
    static float cache[6]; static bool have = false;
    if (!have) {
        const tune::RigModel rig;
        StewartConfig geo; initDefaultStewartConfig(&geo);
        geo.RD = rig.geo_rd; geo.PD = rig.geo_pd; geo.ServoArmLengthL1 = rig.geo_l1; geo.ConnectingArmLengthL2 = rig.geo_l2;
        geo.platformHeight = rig.geo_h; geo.theta_r = rig.geo_theta_r; geo.theta_p = rig.geo_theta_p;
        geo.encoder_ppr = rig.enc_ppr; geo.planetary_ratio = rig.planetary; geo.virtual_gear = 1.0f;
        computeStepsPerDegree(&geo);
        AxisScaleConfig sc; computeAxisScalesFromGeometry(&sc, &geo, rig.scale_margin);
        for (int i = 0; i < 6; ++i) cache[i] = sc.scale[i] > 0 ? sc.scale[i] : 1.0f;
        have = true;
    }
    for (int i = 0; i < 6; ++i) s[i] = cache[i];
}

inline double cue_step_time_s(const gp::GameProfile& p, int axis) {
    const r14::CueWash w = gp::wash_in_force(p);
    if (axis < 0 || axis > 5 || w.hp_mhz[axis] <= 0) return 0.0;   // 0 = this motion does not return by itself
    gp::GameProfile q = p; q.tilt_level = 0;                        // the motion itself (seat tilt holds, by design)
    r14::CueStage cue; float scale[6]; rig_scales(scale);
    cue.start(gp::cue_tune(q), scale, 100);
    float in[6] = {0, 0, 0, 0, 0, 0}, pose[6];
    uint32_t seq = 1; int64_t t = 0;
    for (int k = 0; k < 300; ++k) { cue.feed(seq++, in, t, pose); t += 10000; }   // 3 s at rest
    in[axis] = 20.0f;
    double peak = 0, last_big = 0; static thread_local double out[3000];
    for (int k = 0; k < 3000; ++k) { const float y = cue.feed(seq++, in, t, pose) ? cue.out_pct[axis] : 0.0f; t += 10000; out[k] = y; peak = std::max(peak, std::fabs(double(y))); }
    for (int k = 0; k < 3000; ++k) if (std::fabs(out[k]) >= 0.1 * peak) last_big = (k + 1) * 0.01;
    return peak > 0 ? last_big : 0.0;
}
// The return-to-the-middle control's own time (that motion's extra smoothing off).
inline double cue_return_s(const gp::GameProfile& p, int axis) {
    gp::GameProfile q = p; if (axis >= 0 && axis < 6) q.cueax_lp[axis] = -1;
    return cue_step_time_s(q, axis);
}
// What the motion's extra smoothing adds to it (0 when smoothing is off).
inline double smooth_delay_s(const gp::GameProfile& p, int axis) {
    if (axis < 0 || axis > 5 || p.cueax_lp[axis] <= 0) return 0.0;
    return std::max(0.0, cue_step_time_s(p, axis) - cue_return_s(p, axis));
}
}  // namespace ui2
