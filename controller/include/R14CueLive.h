// Build 36: live cue tuning while a LIVE run streams (COM:CUELIVE), its envelope (COM:CUEENV, NVS),
// and the pure rules both need. Shared by the firmware, the PC sim and the host tests (pure logic: no
// SDK call, no lock; the store is the two calls of R14CueAxes.h).
//
//   COM:CUELIVE GAIN <milli>                      overall gain target (COM:CUE gain), 0..2000
//   COM:CUELIVE LIM <mpct>                        soft-limit target, 10000..100000 (the run armed with lim > 0)
//   COM:CUELIVE LP <mhz>                          COM:CUE in_lp target: moves every axis that follows it
//   COM:CUELIVE AX <axis> <gain_milli> <lp_mhz>   per-axis target; lp -1 = leave that axis's corner target as it is
//   COM:CUELIVE TILT <k_surge_milli> <k_sway_milli>   tilt k targets (the run armed with tilt on, rate > 0)
//   COM:CUELIVE REVERT                            every target back to the arm's values (glided); no envelope needed
//   COM:CUEENV GAIN <min> <max> | LIM <min> <max> | AX <axis> <gain_max> <lp_min> <lp_max> | TILT <k_max> | OFF | SAVE
//
// The cue stage glides each "now" value to its target at the fixed rates below, one step per cue frame
// (R14CueStage.h live_advance). Nothing that bounds motion is here: LIMIT, the window, the divergence
// ceiling, w20/acc/w100, css, stale, max_s, STOP and the clamps stay the arm's and are never touched.
//
// Envelope (fail closed): with no envelope set (boot with no store, a cut-short store, COM:CUEENV OFF)
// every live change but REVERT is refused. A field never written is closed: gain [0,0], lim [0,0] (no
// change), per-axis gain max 0, per-axis lp [0,0] (no change), tilt |k| <= 0. The arm values need not be
// inside the envelope; every live target must be.
//
// Store: NVS namespace "stewart"; keys cueenvg (gain min*65536+max), cueenvl0 / cueenvl1 (lim min / max),
// cueenvag0..5 (per-axis gain max), cueenval0..5 (lp min*32768+lp max), cueenvt (tilt k max), and
// cueenv_ok, written 0 first and 1 last: a save cut short boots with no envelope (every change refused);
// an empty envelope saved (COM:CUEENV OFF, SAVE) is cueenv_ok 2 alone.
#pragma once
#include "R14CueStage.h"
#include "R14CueAxes.h"
#include <cstdint>
#include <cstring>
namespace r14 {
namespace cuelive {
// ---- Requests -------------------------------------------------------------------------------
enum Op : int { GAIN=0, LIM=1, LP=2, AX=3, TILT=4, REVERT=5 };
struct Req { int op=-1; int axis=-1; int32_t a=0,b=0; };
// Bounds of the grammar (the envelope narrows them).
constexpr int32_t kGainMax=2000,kLimMin=10000,kLimMax=100000,kKMax=1000;
inline bool lp_in(int32_t m){return m>=CueAxes::kLpMinMhz && m<=CueAxes::kLpMaxMhz;}
// What follows "COM:CUELIVE ". false: not a line of the grammar, or out of the grammar's bounds.
// AX lp 0 and LP 0 parse (the refusal names them ARM_TIME_ONLY: filter off <-> on is arm-time only).
inline bool parse(const char* q,Req& r) {
    r=Req{};
    using cueax::int_of;using cueax::at_end;
    while(*q==' ')++q;
    auto word=[&](const char* w)->bool{const size_t n=std::strlen(w);if(std::strncmp(q,w,n) || (q[n] && q[n]!=' '))return false;q+=n;return true;};
    if(word("GAIN")){r.op=GAIN;return int_of(q,r.a) && at_end(q) && r.a>=0 && r.a<=kGainMax;}
    if(word("LIM")){r.op=LIM;return int_of(q,r.a) && at_end(q) && r.a>=kLimMin && r.a<=kLimMax;}
    if(word("LP")){r.op=LP;return int_of(q,r.a) && at_end(q) && (r.a==0 || lp_in(r.a));}
    if(word("AX")) {
        r.op=AX;r.axis=cueax::axis_of(q);
        return r.axis>=0 && int_of(q,r.a) && int_of(q,r.b) && at_end(q) && r.a>=0 && r.a<=kGainMax &&
               (r.b==CueAxes::kLpUnset || r.b==0 || lp_in(r.b));
    }
    if(word("TILT")){r.op=TILT;return int_of(q,r.a) && int_of(q,r.b) && at_end(q) && r.a>=-kKMax && r.a<=kKMax && r.b>=-kKMax && r.b<=kKMax;}
    if(word("REVERT")){r.op=REVERT;return at_end(q);}
    return false;
}
// ---- Envelope -------------------------------------------------------------------------------
struct Env {
    bool set=false;
    int32_t gain_min=0,gain_max=0;        // milli
    int32_t lim_min=0,lim_max=0;          // mpct; [0,0]: no live soft-limit change
    int32_t ax_gain_max[6]={};            // milli, per axis (app order)
    int32_t ax_lp_min[6]={},ax_lp_max[6]={};   // mHz; [0,0]: no live corner change on that axis
    int32_t tilt_k_max=0;                 // milli, on |k|
    static bool gain_ok(int32_t lo,int32_t hi){return lo>=0 && lo<=hi && hi<=kGainMax;}
    static bool lim_ok(int32_t lo,int32_t hi){return (lo==0 && hi==0) || (lo>=kLimMin && lo<=hi && hi<=kLimMax);}
    static bool lp_ok(int32_t lo,int32_t hi){return (lo==0 && hi==0) || (lp_in(lo) && lo<=hi && lp_in(hi));}
    static bool axg_ok(int32_t g){return g>=0 && g<=kGainMax;}
    static bool tilt_ok(int32_t k){return k>=0 && k<=kKMax;}
    bool valid() const {
        if(!set)return true;
        if(!gain_ok(gain_min,gain_max) || !lim_ok(lim_min,lim_max) || !tilt_ok(tilt_k_max))return false;
        for(int i=0;i<6;++i)if(!axg_ok(ax_gain_max[i]) || !lp_ok(ax_lp_min[i],ax_lp_max[i]))return false;
        return true;
    }
    bool operator==(const Env& o) const {
        if(set!=o.set)return false;
        if(!set)return true;
        if(gain_min!=o.gain_min || gain_max!=o.gain_max || lim_min!=o.lim_min || lim_max!=o.lim_max || tilt_k_max!=o.tilt_k_max)return false;
        for(int i=0;i<6;++i)if(ax_gain_max[i]!=o.ax_gain_max[i] || ax_lp_min[i]!=o.ax_lp_min[i] || ax_lp_max[i]!=o.ax_lp_max[i])return false;
        return true;
    }
};
enum EnvOp : int { E_GAIN=0, E_LIM=1, E_AX=2, E_TILT=3, E_OFF=4, E_SAVE=5 };
struct EnvReq { int op=-1; int axis=-1; int32_t v[3]={}; };
// What follows "COM:CUEENV ". false: not a line of the grammar or a field out of its bounds.
inline bool parse_env(const char* q,EnvReq& r) {
    r=EnvReq{};
    using cueax::int_of;using cueax::at_end;
    while(*q==' ')++q;
    auto word=[&](const char* w)->bool{const size_t n=std::strlen(w);if(std::strncmp(q,w,n) || (q[n] && q[n]!=' '))return false;q+=n;return true;};
    if(word("GAIN")){r.op=E_GAIN;return int_of(q,r.v[0]) && int_of(q,r.v[1]) && at_end(q) && Env::gain_ok(r.v[0],r.v[1]);}
    if(word("LIM")){r.op=E_LIM;return int_of(q,r.v[0]) && int_of(q,r.v[1]) && at_end(q) && Env::lim_ok(r.v[0],r.v[1]);}
    if(word("AX")) {
        r.op=E_AX;r.axis=cueax::axis_of(q);
        return r.axis>=0 && int_of(q,r.v[0]) && int_of(q,r.v[1]) && int_of(q,r.v[2]) && at_end(q) && Env::axg_ok(r.v[0]) && Env::lp_ok(r.v[1],r.v[2]);
    }
    if(word("TILT")){r.op=E_TILT;return int_of(q,r.v[0]) && at_end(q) && Env::tilt_ok(r.v[0]);}
    if(word("OFF")){r.op=E_OFF;return at_end(q);}
    if(word("SAVE")){r.op=E_SAVE;return at_end(q);}
    return false;
}
// One field into the envelope (E_OFF: empty). The first field written makes the envelope set, every
// other field closed. false: nothing changed (E_SAVE is not a field; a bad field).
inline bool apply_env(Env& e,const EnvReq& r) {
    Env n=e;
    if(r.op==E_OFF){e=Env{};return true;}
    if(!n.set){n=Env{};n.set=true;}
    switch(r.op) {
        case E_GAIN:n.gain_min=r.v[0];n.gain_max=r.v[1];break;
        case E_LIM:n.lim_min=r.v[0];n.lim_max=r.v[1];break;
        case E_AX:if(r.axis<0 || r.axis>5)return false;n.ax_gain_max[r.axis]=r.v[0];n.ax_lp_min[r.axis]=r.v[1];n.ax_lp_max[r.axis]=r.v[2];break;
        case E_TILT:n.tilt_k_max=r.v[0];break;
        default:return false;
    }
    if(!n.valid())return false;
    e=n;return true;
}
// ---- Arm values and targets -----------------------------------------------------------------
// What the run was armed with (CueTune at the first frame), and what is arm-time only.
struct Arm {
    CueLiveValues v;
    bool follow[6]={};      // the axis's corner follows COM:CUE in_lp (CUEAX lp -1 at the arm)
    bool filtered[6]={};    // the axis had an input low-pass at the arm (eff corner > 0)
    bool lim_on=false;      // the soft limit was on at the arm (lim > 0)
    bool tilt_live=false;   // COM:TILT on with a rate limit at the arm: k may change
};
inline Arm arm_of(const CueTune& t) {
    Arm a;a.v=CueLiveValues::of(t);
    for(int i=0;i<6;++i){a.follow[i]=t.ax.lp_mhz[i]==CueAxes::kLpUnset;a.filtered[i]=a.v.ax_lp_mhz[i]>0;}
    a.lim_on=t.lim_pct!=0.0f;
    a.tilt_live=t.tilt.on && t.tilt.rate_dps>0.0f;
    return a;
}
// The targets of the run as the console holds them (the board's slot gets v).
struct Want { CueLiveValues v; bool follow[6]={}; };
inline Want want_of(const Arm& a){Want w;w.v=a.v;for(int i=0;i<6;++i)w.follow[i]=a.follow[i];return w;}
// The refusal of one request, given the envelope, the run's arm values and the targets now. nullptr:
// taken, and out holds the new targets. Refusal names: NO_ENVELOPE ENV_GAIN ENV_LIM ENV_AX_GAIN ENV_AX_LP
// ENV_TILT ARM_TIME_ONLY BAD.
inline const char* refusal(const Env& env,const Arm& arm,const Want& now,const Req& r,Want& out) {
    out=now;
    if(r.op==REVERT){out=want_of(arm);return nullptr;}
    if(!env.set)return "NO_ENVELOPE";
    switch(r.op) {
        case GAIN:
            if(r.a<env.gain_min || r.a>env.gain_max)return "ENV_GAIN";
            out.v.gain_milli=r.a;return nullptr;
        case LIM:
            if(!arm.lim_on)return "ARM_TIME_ONLY";
            if(env.lim_max==0 || r.a<env.lim_min || r.a>env.lim_max)return "ENV_LIM";
            out.v.lim_mpct=r.a;return nullptr;
        case LP: {
            if(r.a==0 || arm.v.in_lp_mhz==0)return "ARM_TIME_ONLY";
            bool any=false;
            for(int i=0;i<6;++i) {
                if(!now.follow[i])continue;
                if(!arm.filtered[i])return "ARM_TIME_ONLY";
                if(env.ax_lp_max[i]==0 || r.a<env.ax_lp_min[i] || r.a>env.ax_lp_max[i])return "ENV_AX_LP";
                any=true;
            }
            if(!any)return "ARM_TIME_ONLY";   // no axis follows COM:CUE's corner
            out.v.in_lp_mhz=r.a;
            for(int i=0;i<6;++i)if(now.follow[i])out.v.ax_lp_mhz[i]=r.a;
            return nullptr;
        }
        case AX: {
            const int i=r.axis;
            if(i<0 || i>5)return "BAD";
            if(r.a>env.ax_gain_max[i])return "ENV_AX_GAIN";
            if(r.b!=CueAxes::kLpUnset) {
                if(r.b==0 || !arm.filtered[i])return "ARM_TIME_ONLY";
                if(env.ax_lp_max[i]==0 || r.b<env.ax_lp_min[i] || r.b>env.ax_lp_max[i])return "ENV_AX_LP";
                out.v.ax_lp_mhz[i]=r.b;out.follow[i]=false;   // an own corner: COM:CUELIVE LP no longer moves it
            }
            out.v.ax_gain_milli[i]=r.a;
            return nullptr;
        }
        case TILT: {
            if(!arm.tilt_live)return "ARM_TIME_ONLY";
            const int32_t s=r.a<0?-r.a:r.a,w=r.b<0?-r.b:r.b;
            if(s>env.tilt_k_max || w>env.tilt_k_max)return "ENV_TILT";
            out.v.k_surge_milli=r.a;out.v.k_sway_milli=r.b;return nullptr;
        }
        default:return "BAD";
    }
}
// ---- Store ----------------------------------------------------------------------------------
static constexpr const char* kEnvOkKey="cueenv_ok";
constexpr int32_t kEnvSavedEmpty=2;   // cueenv_ok of a saved empty envelope
static constexpr const char* kEnvGainKey="cueenvg";
static constexpr const char* kEnvLimKey[2]={"cueenvl0","cueenvl1"};
static constexpr const char* kEnvTiltKey="cueenvt";
inline const char* env_ag_key(int i){static const char* const k[6]={"cueenvag0","cueenvag1","cueenvag2","cueenvag3","cueenvag4","cueenvag5"};return i>=0 && i<6?k[i]:nullptr;}
inline const char* env_al_key(int i){static const char* const k[6]={"cueenval0","cueenval1","cueenval2","cueenval3","cueenval4","cueenval5"};return i>=0 && i<6?k[i]:nullptr;}
inline int32_t pack_gain(int32_t lo,int32_t hi){return lo*65536+hi;}
inline int32_t pack_lp(int32_t lo,int32_t hi){return lo*32768+hi;}
inline bool unpack_gain(int32_t v,int32_t& lo,int32_t& hi){if(v<0)return false;lo=v>>16;hi=v&0xffff;return Env::gain_ok(lo,hi);}
inline bool unpack_lp(int32_t v,int32_t& lo,int32_t& hi){if(v<0)return false;lo=v>>15;hi=v&0x7fff;return Env::lp_ok(lo,hi);}
// Boot: read once. Only a complete store is taken; anything else is no envelope (fail closed) and BAD
// (NONE: no cueenv_ok key at all).
inline int env_load(cueax::Get get,Env& e) {
    e=Env{};
    int32_t ok=0;
    if(!get || !get(kEnvOkKey,&ok))return cueax::NONE;
    if(ok==kEnvSavedEmpty)return cueax::NONE;   // COM:CUEENV OFF then SAVE: nothing kept
    if(ok!=1)return cueax::BAD;
    Env r;r.set=true;int32_t v=0;
    if(!get(kEnvGainKey,&v) || !unpack_gain(v,r.gain_min,r.gain_max))return cueax::BAD;
    if(!get(kEnvLimKey[0],&r.lim_min) || !get(kEnvLimKey[1],&r.lim_max) || !Env::lim_ok(r.lim_min,r.lim_max))return cueax::BAD;
    if(!get(kEnvTiltKey,&r.tilt_k_max) || !Env::tilt_ok(r.tilt_k_max))return cueax::BAD;
    for(int i=0;i<6;++i) {
        if(!get(env_ag_key(i),&r.ax_gain_max[i]) || !Env::axg_ok(r.ax_gain_max[i]))return cueax::BAD;
        if(!get(env_al_key(i),&v) || !unpack_lp(v,r.ax_lp_min[i],r.ax_lp_max[i]))return cueax::BAD;
    }
    if(!r.valid())return cueax::BAD;
    e=r;return cueax::OK;
}
// An empty envelope (COM:CUEENV OFF) saves as cueenv_ok = kEnvSavedEmpty alone: the boot then has none (NONE).
inline bool env_save(cueax::Set set,const Env& e) {
    if(!set || !e.valid() || !set(kEnvOkKey,0))return false;
    if(!e.set)return set(kEnvOkKey,kEnvSavedEmpty);
    if(!set(kEnvGainKey,pack_gain(e.gain_min,e.gain_max)) || !set(kEnvLimKey[0],e.lim_min) || !set(kEnvLimKey[1],e.lim_max) ||
       !set(kEnvTiltKey,e.tilt_k_max))return false;
    for(int i=0;i<6;++i)if(!set(env_ag_key(i),e.ax_gain_max[i]) || !set(env_al_key(i),pack_lp(e.ax_lp_min[i],e.ax_lp_max[i])))return false;
    return set(kEnvOkKey,1);
}
}
}
