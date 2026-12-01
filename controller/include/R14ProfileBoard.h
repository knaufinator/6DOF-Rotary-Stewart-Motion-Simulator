#pragma once
// Build 43: the board's readback of a game profile (R14Profile.h): the cue values the board HOLDS (CueTune of COM:CUE /
// MCA:preset / COM:CUEAX / COM:TILT and PoseTune of COM:TUNE, as the request handlers left them) converted to the canon's
// integers with the same rounding the board's own query replies use (COM:CUE?, COM:CUEAX?, COM:TILT?, COM:TUNE?).
// Not an echo of the command text: a value the board did not take, took differently, or lost is seen here.
#include "R14Profile.h"
#include "R14CueStage.h"
#include "R14PoseStage.h"
#include <cmath>

namespace r14 {
namespace profile {

inline Canon canon_of(const CueTune& c,const PoseTune& t) {
    Canon k;
    k.preset=int32_t(c.preset);
    k.gain_milli=int32_t(lroundf(c.gain*1000));
    k.lim_mpct=int32_t(lroundf(c.lim_pct*1000));
    k.in_lp_mhz=int32_t(lroundf(c.in_lp_hz*1000));
    k.hz=int32_t(c.hz);
    for(int i=0;i<6;++i){k.ax_gain_milli[i]=c.ax.gain_milli[i];k.ax_lp_mhz[i]=c.ax.lp_mhz[i];}
    if(c.tilt.on) {
        const TiltTune& a=c.tilt;
        const int32_t v[kTiltN]={1,int32_t(lroundf(a.k_surge*1000)),int32_t(lroundf(a.k_sway*1000)),int32_t(lroundf(a.lp_hz*1000)),
            int32_t(lroundf(a.rate_dps*1000)),int32_t(lroundf(a.max_deg*1000)),int32_t(lroundf(a.hp_hz*1000)),
            int32_t(lroundf(a.fs_fwd_g*1000)),int32_t(lroundf(a.fs_back_g*1000)),int32_t(lroundf(a.fs_side_g*1000))};
        for(int i=0;i<kTiltN;++i)k.tilt[i]=v[i];
    } else tilt_off(k);
    const int32_t u[kTuneN]={t.rate,t.window,int32_t(lroundf(t.lp_hz*1000)),int32_t(lroundf(t.lp_q*1000)),t.interp?1:0,int32_t(t.div),
        int32_t(lroundf(t.slew_lin*1000)),int32_t(lroundf(t.slew_ang*1000000)),int32_t(lroundf(t.lead*1000000)),int32_t(lroundf(t.lead_tau*1000000)),
        t.in_ms,t.out_ms,t.gap_ms,int32_t(lroundf(t.jump_lin*1000)),int32_t(lroundf(t.jump_ang*1000000))};
    for(int i=0;i<kTuneN;++i)k.tune[i]=u[i];
    // Build 43: the washout in force (the COM:CUEWASH override, else the preset's compiled table read through stewart-core).
    const CueWash w=cuewash::in_force(c.preset,c.wo);
    for(int i=0;i<6;++i){k.wash[i]=w.hp_mhz[i];k.wash[6+i]=w.lp_mhz[i];k.wash[12+i]=w.gain_milli[i];k.wash[18+i]=w.hp_q_milli[i];k.wash[24+i]=w.lp_q_milli[i];}
    for(int i=0;i<kWashTiltN;++i)k.wash_tilt[i]=w.tilt[i];
    // Build 44: the cue mode (COM:CUEMODE); per frame keeps both 0, so the text is format 1 exactly (R14Profile.h).
    k.mode[0]=int32_t(c.mode);k.mode[1]=c.mode!=0?int32_t(c.tick_hz):0;
    return k;
}
inline uint32_t board_digest(uint32_t game,const CueTune& c,const PoseTune& t){return digest(game,canon_of(c,t));}

}  // namespace profile
}  // namespace r14
