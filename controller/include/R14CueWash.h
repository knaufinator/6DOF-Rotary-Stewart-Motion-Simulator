#pragma once
// Build 43 (owner 2026-12-01: "Washout per profile packed in cue, added to motion cue app setting ui"): the washout of the
// cue stage, settable per axis. Until build 42 the washout (per-axis high-pass and low-pass corner, their Q, the channel
// gain, and the preset's own tilt terms) existed only as the five compiled preset tables of stewart-core
// (MotionCueing.cpp PRESET_TABLE). CueWash holds the same values as integers; set (an override) the cue stage applies them
// right after setMotionCueingPreset, with the same biquad calls, so stewart-core is unchanged (the Mini is bit for bit) and
// an R14 board with no override is build 41 bit for bit. RAM only: the app's game profile is the store.
//
// Grammar (R14Commission.cpp, request kind 12, between runs only, as COM:CUE):
//   COM:CUEWASH <axis> <hp_mhz> <lp_mhz> <gain_milli> <hp_q_milli> <lp_q_milli>
//       axis: index 0..5 or surge sway heave roll pitch yaw (app order). The first set line after a preset starts from that
//       preset's table (the named preset is the starting point); the other axes keep the preset's values.
//   COM:CUEWASH TILT <on 0|1> <fc_mhz> <q_milli> <surge_gain_milli> <sway_gain_milli>   the preset's tilt terms (the MCA tilt,
//       not COM:TILT; COM:TILT on still replaces it, build 26d)
//   COM:CUEWASH PRESET     no override: the preset's own table again;   MCA:preset:<name> also clears the override
//   COM:CUEWASH?           WASH:set=<0|1> preset=<p> hp=<6> lp=<6> gain=<6> hpq=<6> lpq=<6> tilt=<5>  (the values in force)
// Bounds (checked on the board; CueTune::valid with the stream rate hz):
//   hp_mhz 0 (off) or 50..5000; lp_mhz 0 (off) or 500..min(40000, 400 x hz); gain_milli 0..3000; q_milli 300..2000 (hp and
//   lp); tilt on 0|1, fc_mhz 0 or 100..5000 (and <= 400 x hz), q_milli 300..2000, gains 0..1000.
#include <cmath>
#include <cstdint>
#include <cstring>
#include "MotionCueing.h"

namespace r14 {

struct CueWash {
    static constexpr int32_t kHpMin=50,kHpMax=5000,kLpMin=500,kLpMax=40000,kGainMax=3000,kQMin=300,kQMax=2000;
    static constexpr int32_t kTiltFcMin=100,kTiltFcMax=5000,kTiltGainMax=1000;
    bool set=false;   // false: the preset's table (nothing below is applied)
    int32_t hp_mhz[6]={},lp_mhz[6]={},gain_milli[6]={},hp_q_milli[6]={},lp_q_milli[6]={};
    int32_t tilt[5]={};   // on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli
    static bool hp_ok(int32_t v){return v==0 || (v>=kHpMin && v<=kHpMax);}
    static bool lp_ok(int32_t v,int hz){return v==0 || (v>=kLpMin && v<=kLpMax && v<=400*hz);}
    static bool q_ok(int32_t v){return v>=kQMin && v<=kQMax;}
    bool valid(int hz) const {
        if(!set)return true;
        for(int i=0;i<6;++i)if(!hp_ok(hp_mhz[i]) || !lp_ok(lp_mhz[i],hz) || gain_milli[i]<0 || gain_milli[i]>kGainMax || !q_ok(hp_q_milli[i]) || !q_ok(lp_q_milli[i]))return false;
        if(tilt[0]!=0 && tilt[0]!=1)return false;
        if(!(tilt[1]==0 || (tilt[1]>=kTiltFcMin && tilt[1]<=kTiltFcMax && tilt[1]<=400*hz)))return false;
        if(!q_ok(tilt[2]) || tilt[3]<0 || tilt[3]>kTiltGainMax || tilt[4]<0 || tilt[4]>kTiltGainMax)return false;
        return true;
    }
    bool operator==(const CueWash& o) const {
        return set==o.set && !std::memcmp(hp_mhz,o.hp_mhz,sizeof(hp_mhz)) && !std::memcmp(lp_mhz,o.lp_mhz,sizeof(lp_mhz)) &&
               !std::memcmp(gain_milli,o.gain_milli,sizeof(gain_milli)) && !std::memcmp(hp_q_milli,o.hp_q_milli,sizeof(hp_q_milli)) &&
               !std::memcmp(lp_q_milli,o.lp_q_milli,sizeof(lp_q_milli)) && !std::memcmp(tilt,o.tilt,sizeof(tilt));
    }
};

namespace cuewash {
inline int32_t milli(float v){return int32_t(std::lround(double(v)*1000.0));}
// A preset's table as integers (read through setMotionCueingPreset itself, so it is the compiled table): set=true.
inline CueWash of_preset(int preset) {
    MotionCueingConfig m;initMotionCueing(&m,100.0f);setMotionCueingPreset(&m,preset);
    CueWash w;w.set=true;
    for(int i=0;i<6;++i) {
        const AxisChannelFilter& c=m.channels[i];
        w.hp_mhz[i]=c.hp_enabled?milli(c.hp.fc):0;w.lp_mhz[i]=c.lp_enabled?milli(c.lp.fc):0;w.gain_milli[i]=milli(c.gain);
        w.hp_q_milli[i]=milli(c.hp.Q);w.lp_q_milli[i]=milli(c.lp.Q);
    }
    w.tilt[0]=m.tilt.enabled?1:0;w.tilt[1]=milli(m.tilt.fc);w.tilt[2]=milli(m.tilt.Q);w.tilt[3]=milli(m.tilt.surge_gain);w.tilt[4]=milli(m.tilt.sway_gain);
    return w;
}
// The values in force for a CueTune's preset and override (what the board digests and COM:CUEWASH? reports).
inline CueWash in_force(int preset,const CueWash& w){return w.set?w:of_preset(preset);}
// After setMotionCueingPreset(cfg, preset): the override, with the calls setMotionCueingPreset makes.
inline void apply(MotionCueingConfig* cfg,const CueWash& w) {
    if(!w.set)return;
    const float fs=cfg->sample_rate;
    for(int i=0;i<6;++i) {
        AxisChannelFilter* ch=&cfg->channels[i];
        const float hp=float(w.hp_mhz[i])/1000.0f,lp=float(w.lp_mhz[i])/1000.0f,hq=float(w.hp_q_milli[i])/1000.0f,lq=float(w.lp_q_milli[i])/1000.0f;
        ch->hp_enabled=hp>0.0f?1:0;ch->lp_enabled=lp>0.0f?1:0;ch->gain=float(w.gain_milli[i])/1000.0f;ch->rate_limit=0.0f;
        if(ch->hp_enabled)biquadSetHighpass(&ch->hp,hp,fs,hq);else {ch->hp.fc=0.0f;ch->hp.Q=hq;}
        if(ch->lp_enabled)biquadSetLowpass(&ch->lp,lp,fs,lq);else {ch->lp.fc=0.0f;ch->lp.Q=lq;}
    }
    const float tf=float(w.tilt[1])/1000.0f,tq=float(w.tilt[2])/1000.0f;
    cfg->tilt.enabled=w.tilt[0];cfg->tilt.surge_gain=float(w.tilt[3])/1000.0f;cfg->tilt.sway_gain=float(w.tilt[4])/1000.0f;
    cfg->tilt.fc=tf;cfg->tilt.Q=tq;
    if(tf>0.0f){biquadSetLowpass(&cfg->tilt.surge_lp,tf,fs,tq);biquadSetLowpass(&cfg->tilt.sway_lp,tf,fs,tq);}
    if(w.tilt[0]) {
        if(cfg->tilt.hp_fc<=0.0f)cfg->tilt.hp_fc=0.3f;
        if(cfg->tilt.hp_Q<=0.0f)cfg->tilt.hp_Q=0.707f;
        cfg->tilt.hp_enabled=1;cfg->tilt.surge_hp_enabled=1;cfg->tilt.sway_hp_enabled=1;
    }
}
inline int axis_of(const char*& q) {
    static const char* const k[6]={"surge","sway","heave","roll","pitch","yaw"};
    while(*q==' ')++q;
    const char* e=q;while(*e && *e!=' ')++e;
    const size_t n=size_t(e-q);int a=-1;
    if(n==1 && *q>='0' && *q<='5')a=*q-'0';
    for(int i=0;i<6 && a<0;++i)if(n==std::strlen(k[i]) && !std::strncmp(q,k[i],n))a=i;
    if(a>=0)q=e;
    return a;
}
inline bool int_of(const char*& q,int32_t& v) {
    while(*q==' ')++q;
    bool neg=false;if(*q=='-'){neg=true;++q;}
    if(*q<'0' || *q>'9')return false;
    int64_t x=0;int d=0;
    while(*q>='0' && *q<='9'){x=x*10+(*q-'0');++q;if(++d>9)return false;}
    if(*q && *q!=' ')return false;
    v=int32_t(neg?-x:x);return true;
}
inline bool at_end(const char* q){while(*q==' ')++q;return !*q;}
// What follows "COM:CUEWASH ": op 0 an axis (v[0..4] = hp lp gain hpq lpq), 1 TILT (v[0..4]), 2 PRESET. Grammar only; the
// bounds that do not depend on the rate are checked here as well (the rate-bound ones by CueTune::valid at the request).
struct Req { int op=-1; int axis=-1; int32_t v[5]={}; };
inline bool parse(const char* q,Req& r) {
    while(*q==' ')++q;
    if(!std::strcmp(q,"PRESET")){r.op=2;return true;}
    if(!std::strncmp(q,"TILT ",5)) {
        q+=5;r.op=1;
        for(int i=0;i<5;++i)if(!int_of(q,r.v[i]))return false;
        return at_end(q) && (r.v[0]==0 || r.v[0]==1) && (r.v[1]==0 || (r.v[1]>=CueWash::kTiltFcMin && r.v[1]<=CueWash::kTiltFcMax)) &&
               CueWash::q_ok(r.v[2]) && r.v[3]>=0 && r.v[3]<=CueWash::kTiltGainMax && r.v[4]>=0 && r.v[4]<=CueWash::kTiltGainMax;
    }
    r.op=0;r.axis=axis_of(q);
    if(r.axis<0)return false;
    for(int i=0;i<5;++i)if(!int_of(q,r.v[i]))return false;
    return at_end(q) && CueWash::hp_ok(r.v[0]) && (r.v[1]==0 || (r.v[1]>=CueWash::kLpMin && r.v[1]<=CueWash::kLpMax)) &&
           r.v[2]>=0 && r.v[2]<=CueWash::kGainMax && CueWash::q_ok(r.v[3]) && CueWash::q_ok(r.v[4]);
}
// The request applied to a CueTune's washout (starting from the preset's table when no override is set).
inline void take(int preset,CueWash& w,const Req& r) {
    if(r.op==2){w=CueWash{};return;}
    if(!w.set)w=of_preset(preset);
    if(r.op==1){for(int i=0;i<5;++i)w.tilt[i]=r.v[i];return;}
    w.hp_mhz[r.axis]=r.v[0];w.lp_mhz[r.axis]=r.v[1];w.gain_milli[r.axis]=r.v[2];w.hp_q_milli[r.axis]=r.v[3];w.lp_q_milli[r.axis]=r.v[4];
}
}  // namespace cuewash
}  // namespace r14
