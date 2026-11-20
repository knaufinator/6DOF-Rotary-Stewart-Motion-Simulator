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

namespace r14 {
// Finite by the bit pattern. The firmware is compiled with -ffast-math, under which the
// compiler takes std::isfinite to be always true and removes the check (seen in the rev 11
// image: the refusal text was not in it). Integer tests are not touched by that option.
inline bool cue_finite(float v){uint32_t u;std::memcpy(&u,&v,sizeof(u));return (u&0x7f800000u)!=0x7f800000u;}
struct CueTune {
    int preset=0;          // McaPreset 0..4 (off gentle moderate aggressive race_pro)
    float gain=0.0f;       // overall output gain 0..2 (MotionCueingConfig::intensity)
    float lim_pct=100.0f;  // soft limit of the cue output, percent of the axis scale, 10..100
    float in_lp_hz=0.0f;   // input low-pass on every axis, 0 = off, else kLpMin .. 0.4 * hz
    int hz=100;            // frame rate the coefficients are computed for: 50, 100, 125 or 200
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
               cue_finite(lim_pct) && lim_pct>=10.0f && lim_pct<=100.0f && hz>=50 && hz<=200 && 1000%hz==0 &&
               cue_finite(in_lp_hz) && (in_lp_hz==0.0f || (in_lp_hz>=kLpMin && in_lp_hz<=0.4f*float(hz)));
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
    bool have=false;

    // scale: axis scale at 100 % in mm (x y z) and degrees (roll pitch yaw), device order.
    void start(const CueTune& t,const float scale[6],int32_t gap_ms) {
        tune=t;gap_us=int64_t(gap_ms)*1000;
        initMotionCueing(&mca,float(t.hz));setMotionCueingPreset(&mca,t.preset);
        mca.intensity=t.gain;   // the output stage multiplies by this; bounds are CueTune's
        initInputFilter(&filter,float(t.hz));
        if(t.in_lp_hz>0.0f) {
            for(int i=0;i<6;++i){biquadSetLowpass(&filter.axes[i].lp,t.in_lp_hz,float(t.hz),0.707f);filter.axes[i].lp_enabled=1;}
            filter.enabled=1;
        }
        resetMotionCueing(&mca);resetInputFilter(&filter);
        for(int i=0;i<6;++i){scales.scale[i]=scale[i];scales.is_angle[i]=i>=3;peak_pct[i]=0;out_pct[i]=0;prev[i]=0;}
        frames=primes=skips=soft=bound=bad=last_n=dups=held=0;last_t=last_fwd=0;have=fwd=hold=false;got=BAD;
        for(int i=0;i<6;++i)last_pose[i]=0;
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
    int64_t last_t=0,last_fwd=0,gap_us=0;
    bool fwd=false,hold=false;
    // State of a direct form II transposed biquad that has had the constant input x for ever
    // and gives the constant output y.
    static void settle(BiquadFilter& f,float x,float y){f.z1=y-f.b0*x;f.z2=f.b2*x-f.a2*y;}
    // Every filter at its steady state for the constant frame x: a high-pass at 0, a low-pass at
    // its input. The step that follows then gives the washed-out (steady) output, not an onset.
    void prime(const float x[6]) {
        float f[6];
        for(int i=0;i<6;++i) {
            f[i]=x[i];
            if(filter.enabled) {
                if(filter.axes[i].lp_enabled)settle(filter.axes[i].lp,x[i],x[i]);
                if(filter.axes[i].notch_enabled)settle(filter.axes[i].notch,x[i],x[i]);
            }
        }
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
    bool step(const float x[6],float pose[6]) {
        float f[6],m[6],o[6];
        processInputFilter(&filter,x,f);
        processMotionCueing(&mca,f,m);
        mcaApplyOutputStage(&mca,m,o);
        const float knee=CueTune::kKnee*tune.lim_pct;
        for(int i=0;i<6;++i) {
            if(!cue_finite(o[i]))return false;
            const float a=std::fabs(o[i]);
            if(a>peak_pct[i])peak_pct[i]=a;
            if(a>knee)++soft;
            o[i]=mcaSoftLimit(o[i],tune.lim_pct,CueTune::kKnee);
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
