// Build 35 CueStage (R14CueStage.h at 063aab6), byte for byte but for the namespace r14 -> r14b35, for the
// build 36 bit-identity tests (test_r14_cue_live.cpp). Do not edit: regenerate from git show 063aab6:controller/include/R14CueStage.h.
// Cue stage of the commissioning profile (rev 11): one telemetry frame in percent (app axis
// order surge sway heave roll pitch yaw, before motion cueing) to one platform pose in mm and
// rad, through the cue engine of stewart-core (MotionCueing.cpp), unchanged:
//   input filter -> washout preset + tilt -> output stage (gain) -> soft limit -> surge<->sway
//   -> percent to counts about home -> mapRawToPosition -> pose bounds of COM:POSE.
// The chain is the TGT_RAW chain of MiniRuntime.cpp with the soft limit in place of its clamp.
// One filter step per frame at a fixed rate hz; the time base is the frame index n, so the
// output depends only on the frame sequence and can be replayed on a PC.
// A frame whose index does not advance is dropped: no filter step, no prime, nothing forwarded.
// Any prime after the first forwarded frame of a start() (arrival gap, index too far ahead, the
// frame after a refused one) is a break in the cue output; the frames that follow are stepped
// but withheld from the pose stage until more than gap_ms + kHoldUs have passed since the last
// forwarded one, so the pose stage always meets the break through its own freeze and rejoin
// path (gain 0), never through its jump limit.
// Pure logic: no SDK call, no lock. The owner (poll task) calls start() and feed().
#pragma once
#include "MotionCueing.h"
#include "AxisScaling.h"
#include <cmath>
#include <cstdint>
#include <cstring>

namespace r14b35 {
// Finite by the bit pattern. The firmware is compiled with -ffast-math, under which the
// compiler takes std::isfinite to be always true and removes the check (seen in the rev 11
// image: the refusal text was not in it). Integer tests are not touched by that option.
inline bool cue_finite(float v){uint32_t u;std::memcpy(&u,&v,sizeof(u));return (u&0x7f800000u)!=0x7f800000u;}
// Build 26d: tilt coordination of the R14 cue stage, set by COM:TILT. Off (the default) leaves the
// preset's own tilt of stewart-core in place, bit for bit. On, it replaces it:
//   a = surge or sway percent * full scale (G per 100 %, the app's normalisation; surge may be
//       asymmetric as the LFS plugin's -1.5 / +1.0 G)
//   -> low-pass (two one-pole stages at lp_hz: the "sustained" part)
//   -> s = k * a, limited to +-sin(max_deg) -> angle = asin(s)
//   -> rate limit (rate_dps) -> optional washout (hp_hz, 0 = held while the acceleration lasts)
//   -> added to pitch and roll AFTER the output stage (the overall gain does not scale it)
// Sign: k > 0 is the physical sense, with the seat facing +Y and +X on the driver's right:
//   surge + (speeding up)  -> pitch + (nose up): gravity presses the driver into the seat back
//   surge - (braking)      -> pitch - (nose down): gravity pushes the driver into the belts
//   sway + (right turn, acceleration toward +X) -> roll - (left side down): gravity pulls the
//       driver to the left, where the turn pushes him
// The preset tilt does the opposite in roll (SIGNS.md section 4). k < 0 turns a channel round
// (a seat that faces the other way).
struct TiltTune {
    bool on=false;
    float k_surge=0.0f,k_sway=0.0f;   // share of the specific force shown by tilt, -1..1
    float lp_hz=0.5f;                 // 0 = off, else kLpMin..kLpMax (and at most 0.4 * hz)
    float rate_dps=3.0f;              // tilt rate limit, deg/s; 0 = off
    float max_deg=8.0f;               // largest tilt angle, deg
    float hp_hz=0.0f;                 // washout of the tilt angle, 0 = off (held), else kHpMin..kHpMax
    float fs_fwd_g=1.0f,fs_back_g=1.5f,fs_side_g=1.5f;   // G at +100 % surge, -100 % surge, +-100 % sway
    static constexpr float kKMax=1.0f,kLpMin=0.1f,kLpMax=5.0f,kRateMin=0.5f,kRateMax=30.0f;
    static constexpr float kMaxMin=0.5f,kMaxMax=15.0f,kHpMin=0.01f,kHpMax=1.0f,kFsMin=0.1f,kFsMax=5.0f;
    bool valid() const {
        if(!on)return true;
        const float v[9]={k_surge,k_sway,lp_hz,rate_dps,max_deg,hp_hz,fs_fwd_g,fs_back_g,fs_side_g};
        for(float x:v)if(!cue_finite(x))return false;
        return k_surge>=-kKMax && k_surge<=kKMax && k_sway>=-kKMax && k_sway<=kKMax &&
               (lp_hz==0.0f || (lp_hz>=kLpMin && lp_hz<=kLpMax)) &&
               (rate_dps==0.0f || (rate_dps>=kRateMin && rate_dps<=kRateMax)) &&
               max_deg>=kMaxMin && max_deg<=kMaxMax &&
               (hp_hz==0.0f || (hp_hz>=kHpMin && hp_hz<=kHpMax)) &&
               fs_fwd_g>=kFsMin && fs_fwd_g<=kFsMax && fs_back_g>=kFsMin && fs_back_g<=kFsMax &&
               fs_side_g>=kFsMin && fs_side_g<=kFsMax;
    }
};
// Build 35: per-axis input settings of the cue stage (COM:CUEAX), app axis order surge sway heave
// roll pitch yaw. Per axis an input gain (milli, applied to the frame before the input filter, so it
// is an input-level scale, not a second cue engine) and an input low-pass corner (mHz, the same
// biquad, Q 0.707, as COM:CUE's in_lp_mhz). Unset (the default: gain 1000, lp kLpUnset) follows
// COM:CUE exactly, so a board with nothing set is build 33b bit for bit. Values are in physical units
// (Hz, not per frame): the coefficients are computed at start() for the stream's rate, so the same
// settings hold for the future 1 kHz input stage (input1k/DESIGN.md).
struct CueAxes {
    static constexpr int32_t kGainMax=2000;              // milli: 0 (axis muted) .. 2.0
    static constexpr int32_t kLpUnset=-1;                // follow COM:CUE in_lp_mhz
    static constexpr int32_t kLpMinMhz=500,kLpMaxMhz=20000;   // 0 = off; 20 Hz = 0.4 * 50 Hz, the lowest rate
    int32_t gain_milli[6]={1000,1000,1000,1000,1000,1000};
    int32_t lp_mhz[6]={kLpUnset,kLpUnset,kLpUnset,kLpUnset,kLpUnset,kLpUnset};
    static bool gain_ok(int32_t g){return g>=0 && g<=kGainMax;}
    static bool lp_ok(int32_t l){return l==kLpUnset || l==0 || (l>=kLpMinMhz && l<=kLpMaxMhz);}
    bool valid() const {
        for(int i=0;i<6;++i){if(!gain_ok(gain_milli[i]) || !lp_ok(lp_mhz[i]))return false;}
        return true;
    }
    bool is_default() const {
        for(int i=0;i<6;++i){if(gain_milli[i]!=1000 || lp_mhz[i]!=kLpUnset)return false;}
        return true;
    }
    bool operator==(const CueAxes& o) const {
        for(int i=0;i<6;++i){if(gain_milli[i]!=o.gain_milli[i] || lp_mhz[i]!=o.lp_mhz[i])return false;}
        return true;
    }
    // The input low-pass corner of axis i in Hz, given COM:CUE's all-axis corner (0 = off). The same
    // division as COM:CUE's (mHz / 1000), so a per-axis value equal to in_lp_mhz gives the same float.
    float lp_hz(int i,float all_hz) const {return lp_mhz[i]==kLpUnset?all_hz:float(lp_mhz[i])/1000.0f;}
};
struct CueTune {
    int preset=0;          // McaPreset 0..4 (off gentle moderate aggressive race_pro)
    float gain=0.0f;       // overall output gain 0..2 (MotionCueingConfig::intensity)
    float lim_pct=100.0f;  // soft limit of the cue output, percent of the axis scale, 10..100; 0 = no soft limit
                           // (build 33b, owner msg 109: COM:CUE lim 0 removes the cap that held pure heave at
                           // 52.47 deg; the output is then linear up to the pose bounds kLinMax / kAngMax and the
                           // travel clamp of the pose stage, which still end a run as before)
    float in_lp_hz=0.0f;   // input low-pass on every axis, 0 = off, else kLpMin .. 0.4 * hz
    int hz=100;            // frame rate the coefficients are computed for: 50, 100, 125 or 200
    TiltTune tilt;         // build 26d: COM:TILT; off = the preset's own tilt
    CueAxes ax;            // build 35: COM:CUEAX per-axis input gain and low-pass; default = COM:CUE's
    static constexpr float kKnee=0.8f;   // soft limit is exactly linear below kKnee * lim_pct
    static constexpr int kSkipMax=10;    // most frame indices stepped over by interpolation
    static constexpr float kGainMax=2.0f,kLinMax=200.0f,kAngMax=0.7f;  // kLin/kAng: COM:POSE bounds
    // Below this corner the float32 low-pass coefficients lose their meaning (b0 rounds toward 0
    // and the result depends on the compiler's float options), so board and PC replay differ.
    static constexpr float kLpMin=0.5f;
    static constexpr int64_t kHoldUs=10000;  // margin over gap_ms of the withholding after a prime
    // The frame interval of the stream must be the period the coefficients are computed for.
    bool interval_ok(uint32_t interval_ms) const {return hz>0 && interval_ms*uint32_t(hz)==1000u;}
    bool valid() const {
        return preset>=0 && preset<MCA_PRESET_COUNT && cue_finite(gain) && gain>=0.0f && gain<=kGainMax &&
               cue_finite(lim_pct) && (lim_pct==0.0f || (lim_pct>=10.0f && lim_pct<=100.0f)) && hz>=50 && hz<=200 && 1000%hz==0 &&
               cue_finite(in_lp_hz) && (in_lp_hz==0.0f || (in_lp_hz>=kLpMin && in_lp_hz<=0.4f*float(hz))) &&
               tilt.valid() && (!tilt.on || tilt.lp_hz<=0.4f*float(hz)) &&
               ax.valid();   // build 35: per-axis corners are at most kLpMaxMhz = 0.4 * the lowest rate
    }
};

class CueStage {
public:
    static constexpr float kMaxRaw=4094.0f;
    CueTune tune;
    MotionCueingConfig mca;
    InputFilterConfig filter;
    AxisScaleConfig scales;
    // What feed() did with the frame. Only FORWARD goes to the pose stage.
    enum Got : uint8_t { FORWARD=0, DUP=1, HELD=2, BAD=3 };
    Got got=BAD;
    uint32_t frames=0,primes=0,skips=0,soft=0,bound=0,bad=0,last_n=0;
    uint32_t dups=0,held=0;   // frames dropped for an index that did not advance; frames withheld after a prime
    float peak_pct[6]={};   // largest |cue output| per app axis, before the soft limit
    float out_pct[6]={};    // cue output of the last step, app order, after the soft limit
    float tilt_deg[2]={};   // build 26d, COM:TILT on: tilt of the last step, deg, physical sense:
                            // [0] pitch from surge (+ nose up), [1] roll from sway (+ left side down)
    bool have=false;

    // scale: axis scale at 100 % in mm (x y z) and degrees (roll pitch yaw), device order.
    void start(const CueTune& t,const float scale[6],int32_t gap_ms) {
        tune=t;gap_us=int64_t(gap_ms)*1000;
        initMotionCueing(&mca,float(t.hz));setMotionCueingPreset(&mca,t.preset);
        if(t.tilt.on)mca.tilt.enabled=0;   // COM:TILT replaces the preset's tilt (build 26d)
        mca.intensity=t.gain;   // the output stage multiplies by this; bounds are CueTune's
        initInputFilter(&filter,float(t.hz));
        // Build 35: the corner per axis (CueAxes::lp_hz). With nothing set every axis takes in_lp_hz,
        // the build 33b loop exactly (same call, same arguments, same flags).
        for(int i=0;i<6;++i) {
            const float fc=t.ax.lp_hz(i,t.in_lp_hz);
            if(fc>0.0f){biquadSetLowpass(&filter.axes[i].lp,fc,float(t.hz),0.707f);filter.axes[i].lp_enabled=1;filter.enabled=1;}
            ax_scale[i]=t.ax.gain_milli[i]!=1000;
            ax_gain[i]=float(t.ax.gain_milli[i])/1000.0f;
        }
        resetMotionCueing(&mca);resetInputFilter(&filter);
        for(int i=0;i<6;++i){scales.scale[i]=scale[i];scales.is_angle[i]=i>=3;peak_pct[i]=0;out_pct[i]=0;prev[i]=0;}
        frames=primes=skips=soft=bound=bad=last_n=dups=held=0;last_t=last_fwd=0;have=fwd=hold=false;got=BAD;
        for(int i=0;i<6;++i)last_pose[i]=0;
        for(int j=0;j<2;++j){tl1[j]=tl2[j]=ang[j]=th[j]=0;tilt_deg[j]=0;}
        const float fs=float(t.hz);
        ta_lp=t.tilt.lp_hz>0?1.0f-std::exp(-6.283185307f*t.tilt.lp_hz/fs):1.0f;
        ta_hp=t.tilt.hp_hz>0?1.0f-std::exp(-6.283185307f*t.tilt.hp_hz/fs):0.0f;
        tcap=t.tilt.rate_dps>0?t.tilt.rate_dps/fs:0.0f;
        tsmax=std::sin(t.tilt.max_deg*0.017453292519943295f);
    }
    // One frame. false: the output is not finite (got == BAD). true: pose is set; it goes to the
    // pose stage only when got == FORWARD (see the head of this file).
    bool feed(uint32_t n,const float pct[6],int64_t t_us,float pose[6]) {
        ++frames;
        const uint32_t k=n-last_n;
        bool ok=true;
        for(int i=0;i<6;++i)if(!cue_finite(pct[i]))ok=false;
        if(ok && have && t_us-last_t<=gap_us && n<=last_n) {
            // A repeated or backward index inside a live stream: not a frame of this sequence.
            ++dups;std::memcpy(pose,last_pose,sizeof(last_pose));got=DUP;return true;
        }
        if(ok) {
            if(!have || t_us-last_t>gap_us || k>uint32_t(CueTune::kSkipMax)) {
                prime(pct);++primes;ok=step(pct,pose);
                if(fwd)hold=true;   // a break in the output after something was forwarded
            } else {
                skips+=k-1;
                for(uint32_t j=1;j<=k && ok;++j) {
                    float x[6];
                    if(j==k)std::memcpy(x,pct,sizeof(x));
                    else for(int i=0;i<6;++i)x[i]=prev[i]+(pct[i]-prev[i])*(float(j)/float(k));
                    ok=step(x,pose);
                }
            }
        }
        if(!ok){++bad;have=false;got=BAD;return false;}
        std::memcpy(prev,pct,sizeof(prev));last_n=n;last_t=t_us;have=true;
        std::memcpy(last_pose,pose,sizeof(last_pose));
        if(hold) {
            if(t_us-last_fwd>gap_us+CueTune::kHoldUs)hold=false;
            else {++held;got=HELD;return true;}
        }
        fwd=true;last_fwd=t_us;got=FORWARD;
        return true;
    }
    // The owner's time stamp of the packet it made of the last FORWARD frame (the pose stage
    // judges its gap on that one); never earlier than the t_us given to feed().
    void forwarded(int64_t t_us){if(t_us>last_fwd)last_fwd=t_us;}
    bool holding() const {return hold;}
private:
    float prev[6]={},last_pose[6]={};
    // Build 35: the per-axis input gain (COM:CUEAX); an axis at 1000 is not multiplied at all.
    float ax_gain[6]={1,1,1,1,1,1};bool ax_scale[6]={};
    void in_gain(const float x[6],float g[6]) const {for(int i=0;i<6;++i)g[i]=ax_scale[i]?x[i]*ax_gain[i]:x[i];}
    // Tilt of COM:TILT (build 26d): two one-pole low-pass states, the rate-limited angle and the
    // washout's slow state, per channel (0 surge -> pitch, 1 sway -> roll); coefficients of start().
    float tl1[2]={},tl2[2]={},ang[2]={},th[2]={};
    float ta_lp=1.0f,ta_hp=0.0f,tcap=0.0f,tsmax=0.0f;
    // Specific force in G of one surge or sway percent value (the app's full scale per sign).
    float tilt_g(int j,float pct) const {
        const TiltTune& t=tune.tilt;
        return pct*0.01f*(j==1?t.fs_side_g:pct>=0.0f?t.fs_fwd_g:t.fs_back_g);
    }
    // The tilt angle (deg, physical sense, before the washout) for a low-passed specific force.
    float tilt_target(int j,float g) const {
        float s=(j==0?tune.tilt.k_surge:tune.tilt.k_sway)*g;
        if(s>tsmax)s=tsmax; else if(s<-tsmax)s=-tsmax;
        return std::asin(s)*57.29577951308232f;
    }
    // One frame of the tilt; x is the filtered input (app order). Adds to o (app order, percent
    // of the axis scale).
    void tilt_step(const float x[6],float o[6]) {
        for(int j=0;j<2;++j) {
            const float g=tilt_g(j,x[j]);
            tl1[j]+=ta_lp*(g-tl1[j]);tl2[j]+=ta_lp*(tl1[j]-tl2[j]);
            const float want=tilt_target(j,tl2[j]);
            float d=want-ang[j];
            if(tcap>0){if(d>tcap)d=tcap; else if(d<-tcap)d=-tcap;}
            ang[j]+=d;
            float out=ang[j];
            if(ta_hp>0){th[j]+=ta_hp*(ang[j]-th[j]);out=ang[j]-th[j];}
            tilt_deg[j]=out;
        }
        // pitch + = nose up for surge +; roll - = left side down for sway + (see TiltTune).
        o[4]+=tilt_deg[0]*100.0f/scales.scale[4];
        o[3]-=tilt_deg[1]*100.0f/scales.scale[3];
    }
    // Steady state of the tilt for the constant filtered frame x: the low-pass at its input, the
    // angle at its target, the washout (when on) at 0 output.
    void tilt_prime(const float x[6]) {
        for(int j=0;j<2;++j) {
            const float g=tilt_g(j,x[j]);
            tl1[j]=tl2[j]=g;ang[j]=tilt_target(j,g);th[j]=ang[j];
        }
    }
    int64_t last_t=0,last_fwd=0,gap_us=0;
    bool fwd=false,hold=false;
    // State of a direct form II transposed biquad that has had the constant input x for ever
    // and gives the constant output y.
    static void settle(BiquadFilter& f,float x,float y){f.z1=y-f.b0*x;f.z2=f.b2*x-f.a2*y;}
    // Every filter at its steady state for the constant frame x: a high-pass at 0, a low-pass at
    // its input. The step that follows then gives the washed-out (steady) output, not an onset.
    void prime(const float xin[6]) {
        float x[6];in_gain(xin,x);   // build 35
        float f[6];
        for(int i=0;i<6;++i) {
            f[i]=x[i];
            if(filter.enabled) {
                if(filter.axes[i].lp_enabled)settle(filter.axes[i].lp,x[i],x[i]);
                if(filter.axes[i].notch_enabled)settle(filter.axes[i].notch,x[i],x[i]);
            }
        }
        if(tune.tilt.on)tilt_prime(f);
        if(!mca.enabled)return;
        for(int i=0;i<6;++i) {
            AxisChannelFilter& ch=mca.channels[i];
            float y=f[i];
            if(ch.hp_enabled){settle(ch.hp,y,0.0f);y=0.0f;}
            if(ch.lp_enabled)settle(ch.lp,y,y);
            ch.last_output=y*ch.gain;
        }
        if(mca.tilt.enabled) {
            settle(mca.tilt.surge_lp,f[0],f[0]);settle(mca.tilt.sway_lp,f[1],f[1]);
            if(mca.tilt.surge_hp_enabled)settle(mca.tilt.surge_hp,f[0]*mca.tilt.surge_gain,0.0f);
            if(mca.tilt.sway_hp_enabled)settle(mca.tilt.sway_hp,f[1]*mca.tilt.sway_gain,0.0f);
        }
    }
    bool step(const float xin[6],float pose[6]) {
        float x[6];in_gain(xin,x);   // build 35
        float f[6],m[6],o[6];
        processInputFilter(&filter,x,f);
        processMotionCueing(&mca,f,m);
        mcaApplyOutputStage(&mca,m,o);
        if(tune.tilt.on)tilt_step(f,o);
        const float knee=CueTune::kKnee*tune.lim_pct;
        const bool soft_on=tune.lim_pct!=0.0f;   // build 33b: lim 0 = no soft limit (owner msg 109)
        for(int i=0;i<6;++i) {
            if(!cue_finite(o[i]))return false;
            const float a=std::fabs(o[i]);
            if(a>peak_pct[i])peak_pct[i]=a;
            if(soft_on) {
                if(a>knee)++soft;
                o[i]=mcaSoftLimit(o[i],tune.lim_pct,CueTune::kKnee);
            }
            out_pct[i]=o[i];
        }
        const float tmp=o[0];o[0]=o[1];o[1]=tmp;   // surge<->sway: app order to device order
        const float home=float(int(kMaxRaw)/2);
        float counts[6];
        for(int i=0;i<6;++i)counts[i]=home*(1.0f+o[i]*0.01f);
        mapRawToPosition(counts,&scales,kMaxRaw,pose);
        for(int i=0;i<6;++i) {
            if(!cue_finite(pose[i]))return false;
            const float lim=i<3?CueTune::kLinMax:CueTune::kAngMax;
            if(pose[i]>lim){pose[i]=lim;++bound;} else if(pose[i]<-lim){pose[i]=-lim;++bound;}
        }
        return true;
    }
};
}
