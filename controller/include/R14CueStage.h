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
#include "R14CueWash.h"   // build 43: the washout per axis (COM:CUEWASH); unset = the preset's table, build 41 bit for bit
#include <cmath>
#include <cstdint>
#include <cstring>

namespace r14 {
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
    CueWash wo;            // build 43: COM:CUEWASH washout override (corners, Q, channel gain, preset tilt); unset = the preset's
    // Build 44 (owner A32, 2026-12-01), COM:CUEMODE FRAME | TICK <hz>: how a LIVE game run steps the cue.
    //   mode 0 (FRAME, the boot default): one step per received frame at hz (builds 41 / 43, bit for bit).
    //   mode 1 (TICK): a fixed tick of the board clock at tick_hz (250 or 500), coefficients computed for tick_hz, each tick
    //   on the newest received sample (zero-order hold: nothing interpolated, no frame index, no kSkipMax); frames
    //   (COM:RAWT) at any rate from 50 to 1000 per second. hz (COM:CUE) is not used by a TICK run.
    //   mode 2 (PLAY, build 46, COM:CUEMODE PLAY <hz>): mode 1 with the play-out of every sample: each COM:RAWT sample is
    //   put into the ring at a play time on the board clock made from the source's own clock (the sum of its dt_us) plus a
    //   fixed delay (R14FixTick.h PlayOut, kPlayDelayUs), not at its arrival, so a burst of sub-samples (iRacing: six 360/s
    //   samples within ~1 ms per 60 Hz row) is played one per tick in order instead of the newest only. Digested as m=2,<hz>.
    int mode=0;
    int tick_hz=500;
    static constexpr int kModeFrame=0,kModeTick=1,kModePlay=2;
    static bool tick_ok(int h){return h==250 || h==500;}
    bool ticked() const {return mode==kModeTick || mode==kModePlay;}   // build 46: both fixed-tick modes
    // The rate the coefficients of a run of this mode are computed for.
    int run_hz() const {return ticked()?tick_hz:hz;}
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
               ax.valid() &&  // build 35: per-axis corners are at most kLpMaxMhz = 0.4 * the lowest rate
               wo.valid(hz) &&  // build 43: the washout override's bounds at this rate
               (mode==kModeFrame || (ticked() && tick_ok(tick_hz)));   // build 44 (every bound above at hz holds at 250 / 500); 46: PLAY
    }
};

// Build 36 (COM:CUELIVE, R14CueLive.h): the cue values that may change while a LIVE run streams, as
// integers in the units of their commands. ax_lp_mhz is the corner in force per axis (0 = no filter).
struct CueLiveValues {
    int32_t gain_milli=0,lim_mpct=0,in_lp_mhz=0;
    int32_t ax_gain_milli[6]={},ax_lp_mhz[6]={};
    int32_t k_surge_milli=0,k_sway_milli=0;
    static CueLiveValues of(const CueTune& t) {
        CueLiveValues v;
        v.gain_milli=int32_t(std::lround(double(t.gain)*1000.0));v.lim_mpct=int32_t(std::lround(double(t.lim_pct)*1000.0));
        v.in_lp_mhz=int32_t(std::lround(double(t.in_lp_hz)*1000.0));
        for(int i=0;i<6;++i){v.ax_gain_milli[i]=t.ax.gain_milli[i];v.ax_lp_mhz[i]=int32_t(std::lround(double(t.ax.lp_hz(i,t.in_lp_hz))*1000.0));}
        if(t.tilt.on){v.k_surge_milli=int32_t(std::lround(double(t.tilt.k_surge)*1000.0));v.k_sway_milli=int32_t(std::lround(double(t.tilt.k_sway)*1000.0));}
        return v;
    }
    bool operator==(const CueLiveValues& o) const {
        if(gain_milli!=o.gain_milli || lim_mpct!=o.lim_mpct || in_lp_mhz!=o.in_lp_mhz || k_surge_milli!=o.k_surge_milli || k_sway_milli!=o.k_sway_milli)return false;
        for(int i=0;i<6;++i)if(ax_gain_milli[i]!=o.ax_gain_milli[i] || ax_lp_mhz[i]!=o.ax_lp_mhz[i])return false;
        return true;
    }
    bool operator!=(const CueLiveValues& o) const {return !(*this==o);}
};
// Build 36: the glide of a live change, per second; converted per frame for the stream rate at start().
// Gain (overall and per axis) and the soft limit move linearly in micro-units; a corner moves by a factor
// per frame (1 octave/s, integer ppm per rate). At the target a value snaps to exactly the float its
// command gives at the arm (milli / 1000.0f), so a gain or soft-limit glide that has ended gives the
// output of a run armed at the target from that frame on (they hold no state).
struct CueGlide {
    static constexpr int64_t kGainMilliPerS=250;    // 86 -> 656 milli: 2.3 s
    static constexpr int64_t kLimMpctPerS=25000;    // 25 % of the axis scale a second
    // 2^(1/hz) - 1 in ppm (1 octave/s), for the four rates CueTune takes.
    // Build 44: and the two tick rates (250: 2776, 500: 1387).
    static int64_t lp_ppm(int hz){return hz==50?13959:hz==100?6956:hz==125?5561:hz==200?3472:hz==250?2776:hz==500?1387:0;}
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
        cuewash::apply(&mca,t.wo);   // build 43: nothing unless COM:CUEWASH set an override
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
        // Build 36: no live change in force; the targets are the arm's.
        live_on=false;live_sets=0;live_arm=CueLiveValues::of(t);live_tgt=live_arm;
        live_gain_u=int64_t(live_arm.gain_milli)*1000;live_lim_u=int64_t(live_arm.lim_mpct)*1000;
        for(int i=0;i<6;++i){live_axg_u[i]=int64_t(live_arm.ax_gain_milli[i])*1000;live_lp_u[i]=int64_t(live_arm.ax_lp_mhz[i])*1000;hx0[i]=hx1[i]=hy0[i]=hy1[i]=0;}
        live_k[0]=live_arm.k_surge_milli;live_k[1]=live_arm.k_sway_milli;
        const int64_t rate=t.hz>0?t.hz:100;
        live_step_g=CueGlide::kGainMilliPerS*1000/rate;live_step_l=CueGlide::kLimMpctPerS*1000/rate;live_ppm=CueGlide::lp_ppm(t.hz);
    }
    // Build 36: new live targets (the pose task, from the console's slot). Each value glides to its target
    // from the next step on. A corner target on an axis with no input filter at the arm is not taken (the
    // console refuses it: ARM_TIME_ONLY), nor a tilt k with COM:TILT off, nor a soft limit on a run armed
    // with none (lim 0).
    CueLiveValues live_arm,live_tgt;   // the arm's values; the targets in force
    bool live_on=false;                // a live target was set in this run (none: build 35 exactly)
    uint32_t live_sets=0;
    void live_set(const CueLiveValues& t) {
        live_tgt=t;
        for(int i=0;i<6;++i)if(!filter.axes[i].lp_enabled)live_tgt.ax_lp_mhz[i]=live_arm.ax_lp_mhz[i];
        if(!tune.tilt.on){live_tgt.k_surge_milli=live_arm.k_surge_milli;live_tgt.k_sway_milli=live_arm.k_sway_milli;}
        if(live_arm.lim_mpct==0)live_tgt.lim_mpct=0;
        live_on=true;++live_sets;
    }
    // The values in force now (rounded to the units of the commands).
    CueLiveValues live_now() const {
        if(!live_on)return live_arm;
        CueLiveValues v=live_tgt;
        v.gain_milli=int32_t((live_gain_u+500)/1000);v.lim_mpct=int32_t((live_lim_u+500)/1000);
        for(int i=0;i<6;++i){v.ax_gain_milli[i]=int32_t((live_axg_u[i]+500)/1000);v.ax_lp_mhz[i]=int32_t((live_lp_u[i]+500)/1000);}
        v.k_surge_milli=live_k[0];v.k_sway_milli=live_k[1];
        return v;
    }
    // A value is still on its way to its target.
    bool live_slewing() const {
        if(!live_on)return false;
        if(live_gain_u!=int64_t(live_tgt.gain_milli)*1000 || live_lim_u!=int64_t(live_tgt.lim_mpct)*1000)return true;
        for(int i=0;i<6;++i)if(live_axg_u[i]!=int64_t(live_tgt.ax_gain_milli[i])*1000 || live_lp_u[i]!=int64_t(live_tgt.ax_lp_mhz[i])*1000)return true;
        return false;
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
    // Build 36: the live glide. Now values in micro-units (gain milli*1000, lim mpct*1000, corner mHz*1000),
    // the steps per frame, the tilt k in force (milli), and per axis the input filter's last two inputs and
    // outputs (x after the per-axis gain, y the filter's output), for the retune of a corner.
    int64_t live_gain_u=0,live_lim_u=0,live_axg_u[6]={},live_lp_u[6]={};
    int64_t live_step_g=0,live_step_l=0,live_ppm=0;
    int32_t live_k[2]={};
    float hx0[6]={},hx1[6]={},hy0[6]={},hy1[6]={};
    static bool glide_lin(int64_t& now,int32_t t,int64_t step) {
        const int64_t g=int64_t(t)*1000;
        if(now==g)return false;
        if(now<g)now=now+step>=g?g:now+step; else now=now-step<=g?g:now-step;
        return true;
    }
    static bool glide_log(int64_t& now,int32_t t,int64_t ppm) {
        const int64_t g=int64_t(t)*1000;
        if(now==g)return false;
        if(now<g){const int64_t n=now+now*ppm/1000000;now=n>=g?g:n;}
        else {const int64_t n=now-now*ppm/(1000000+ppm);now=n<=g?g:n;}
        return true;
    }
    // The float of a now value: at its target exactly the arm's float (milli / 1000.0f).
    static float live_float(int64_t now,int32_t t){return now==int64_t(t)*1000?float(t)/1000.0f:float(int32_t(now))/1000000.0f;}
    // A new corner for the input low-pass of axis i (an axis filtered at the arm) with no transient: the
    // coefficients as start() computes them, the direct form II transposed state rebuilt from the filter's
    // own last two inputs and outputs, so it goes on as a direct form I filter with switched coefficients.
    void retune(int i,float fc) {
        BiquadFilter& f=filter.axes[i].lp;
        biquadSetLowpass(&f,fc,float(tune.hz),0.707f);
        f.z1=f.b1*hx0[i]+f.b2*hx1[i]-f.a1*hy0[i]-f.a2*hy1[i];
        f.z2=f.b2*hx0[i]-f.a2*hy0[i];
    }
    // One frame of every glide, before the frame's filter step. Nothing set: returns at once.
    void live_advance() {
        if(!live_on)return;
        if(glide_lin(live_gain_u,live_tgt.gain_milli,live_step_g))mca.intensity=live_float(live_gain_u,live_tgt.gain_milli);
        if(glide_lin(live_lim_u,live_tgt.lim_mpct,live_step_l))
            tune.lim_pct=(live_tgt.lim_mpct>=100000 && live_lim_u==int64_t(live_tgt.lim_mpct)*1000)?100.0f:live_float(live_lim_u,live_tgt.lim_mpct);
        for(int i=0;i<6;++i) {
            if(glide_lin(live_axg_u[i],live_tgt.ax_gain_milli[i],live_step_g)){ax_gain[i]=live_float(live_axg_u[i],live_tgt.ax_gain_milli[i]);ax_scale[i]=true;}
            if(filter.axes[i].lp_enabled && glide_log(live_lp_u[i],live_tgt.ax_lp_mhz[i],live_ppm))retune(i,live_float(live_lp_u[i],live_tgt.ax_lp_mhz[i]));
        }
        // Tilt k at once: the tilt angle goes through its own rate limit (rate_dps > 0 at the arm).
        if(live_k[0]!=live_tgt.k_surge_milli){live_k[0]=live_tgt.k_surge_milli;tune.tilt.k_surge=float(live_k[0])/1000.0f;}
        if(live_k[1]!=live_tgt.k_sway_milli){live_k[1]=live_tgt.k_sway_milli;tune.tilt.k_sway=float(live_k[1])/1000.0f;}
    }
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
            hx0[i]=hx1[i]=hy0[i]=hy1[i]=x[i];   // build 36: a settled history for a retune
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
        live_advance();              // build 36: nothing live set: returns at once
        float x[6];in_gain(xin,x);   // build 35
        float f[6],m[6],o[6];
        processInputFilter(&filter,x,f);
        for(int i=0;i<6;++i){hx1[i]=hx0[i];hx0[i]=x[i];hy1[i]=hy0[i];hy0[i]=f[i];}   // build 36: stores only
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
