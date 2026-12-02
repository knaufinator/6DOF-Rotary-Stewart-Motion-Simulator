// r14-cue-replay: the PC pre-check of a cued playback (rev 11).
//
// Runs telemetry frames through the same code the board runs: r14::CueStage (R14CueStage.h,
// stewart-core MotionCueing / AxisScaling), the IK of stewart-core and r14::PoseStage, at ideal
// timing (500 us ticks, one frame every interval). The first frame is held as a pre-roll until
// the stage follows at full gain, then the frames are played, then the last one is held.
//
//   r14-cue-replay FRAMES.f32 [--preset N] [--gain G] [--lim PCT] [--lp HZ] [--hz HZ]
//                  [--interval-ms MS] [--in-ms MS] [--out-ms MS] [--gap-ms MS] [--rate N]
//                  [--window N] [--jump-um N] [--jump-urad N] [--mask N] [--tail-ms MS] [--poses]
//                  [--interp] [--div N] [--pose-lp-hz HZ] [--pose-lp-q Q] [--slew-mm-s V]
//                  [--slew-rad-s V] [--lead-s S] [--lead-tau-s S] [--dry N]
// --poses adds the pose (mm, rad) and the IK counts of every frame of the slice.
// --dry N: only the cue stage, started fresh on the first frame, for the first N frames: what
// COM:CUEDRY RESET and N COM:CUEDRY frames answer (um, urad, counts, IK limit mask).
//
// FRAMES.f32: little-endian float32, six per frame, percent, app order (surge sway heave roll
// pitch yaw). Every value is rounded to a milli-percent, as COM:RAW carries it.
// Output: one JSON object on stdout. Exit 0 when the replay ran (limits are in the JSON, the
// caller decides), 2 on bad arguments or input.
//
// Geometry: the default StewartConfig with virtual_gear 2, as the host tests of the
// commissioning profile use. That this is the board's geometry is proven per run by the
// COM:CUE? readback (lin_um / ang_urad) and the COM:CUEDRY comparison, not here.
#include "R14CueStage.h"
#include "R14PoseStage.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using r14::CueStage;
using r14::CueTune;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;

static StewartConfig geometry;
static float home_angles[6];
// Same arithmetic as the commissioning ops in StepDirRuntime.cpp.
static int ik(const float* pose,int32_t* counts) {
    float a[6];int limited=0;calculateAllServoAngles(pose,&geometry,a);
    for(int i=0;i<6;++i) {
        if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
        counts[i]=(int32_t)lroundf((a[i]-home_angles[i])*(float)IK_RAD_TO_DEG*geometry.steps_per_degree);
    }
    return limited;
}
static int usage(const char* why) {
    std::fprintf(stderr,"r14-cue-replay: %s\n",why);
    return 2;
}

int main(int argc,char** argv) {
    if(argc<2)return usage("no frame file");
    CueTune ct;ct.preset=0;ct.gain=1.0f;ct.lim_pct=100.0f;ct.in_lp_hz=0;ct.hz=100;
    PoseTune pt;
    int interval_ms=10,mask=63,tail_ms=200,dry=0;bool poses=false;
    for(int a=2;a<argc;++a) {
        const std::string k=argv[a];
        if(k=="--poses"){poses=true;continue;}
        if(k=="--interp"){pt.interp=true;continue;}
        if(a+1>=argc)return usage("option without a value");
        const double v=std::atof(argv[++a]);
        if(k=="--preset")ct.preset=int(v);
        else if(k=="--gain")ct.gain=float(v);
        else if(k=="--lim")ct.lim_pct=float(v);
        else if(k=="--lp")ct.in_lp_hz=float(v);
        else if(k=="--hz")ct.hz=int(v);
        else if(k=="--interval-ms")interval_ms=int(v);
        else if(k=="--in-ms")pt.in_ms=int32_t(v);
        else if(k=="--out-ms")pt.out_ms=int32_t(v);
        else if(k=="--gap-ms")pt.gap_ms=int32_t(v);
        else if(k=="--rate")pt.rate=int32_t(v);
        else if(k=="--window")pt.window=int32_t(v);
        else if(k=="--jump-um")pt.jump_lin=float(v)/1000.0f;
        else if(k=="--jump-urad")pt.jump_ang=float(v)/1000000.0f;
        else if(k=="--mask")mask=int(v);
        else if(k=="--tail-ms")tail_ms=int(v);
        else if(k=="--dry")dry=int(v);
        else if(k=="--div")pt.div=uint32_t(v);
        else if(k=="--pose-lp-hz")pt.lp_hz=float(v);
        else if(k=="--pose-lp-q")pt.lp_q=float(v);
        else if(k=="--slew-mm-s")pt.slew_lin=float(v);
        else if(k=="--slew-rad-s")pt.slew_ang=float(v);
        else if(k=="--lead-s")pt.lead=float(v);
        else if(k=="--lead-tau-s")pt.lead_tau=float(v);
        else return usage(("unknown option "+k).c_str());
    }
    if(!ct.valid())return usage("cue settings out of bounds");
    if(!pt.valid())return usage("pose tune out of bounds");
    if(interval_ms<5 || interval_ms>100 || mask<1 || mask>63 || tail_ms<0)return usage("interval, mask or tail out of bounds");
    if(!ct.interval_ok(uint32_t(interval_ms)))return usage("the frame interval is not the period of the cue rate (the firmware refuses such a stream)");

    std::vector<float> raw;
    {
        FILE* f=std::fopen(argv[1],"rb");
        if(!f)return usage("cannot open the frame file");
        float buf[600];size_t n;
        while((n=std::fread(buf,sizeof(float),600,f))>0)raw.insert(raw.end(),buf,buf+n);
        std::fclose(f);
    }
    if(raw.empty() || raw.size()%6)return usage("frame file is empty or not a multiple of six float32");
    const size_t nf=raw.size()/6;
    for(float v:raw)if(!std::isfinite(v) || std::fabs(v)>2000.0f)return usage("frame value not finite or beyond 2000 percent");

    initDefaultStewartConfig(&geometry);geometry.virtual_gear=2.0f;computeStepsPerDegree(&geometry);
    {const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&geometry,home_angles);}
    AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&geometry,0.90f);
    float scale[6];for(int i=0;i<6;++i)scale[i]=sc.scale[i];

    if(dry>0) {
        CueStage shadow;shadow.start(ct,scale,1000000);
        std::printf("{\"dry\":[");
        for(size_t k=0;k<nf && k<size_t(dry);++k) {
            float pct[6],pose[6];int32_t c[6];
            for(int i=0;i<6;++i)pct[i]=float(int32_t(lroundf(raw[k*6+i]*1000.0f)))*1e-3f;
            if(!shadow.feed(uint32_t(k+1),pct,0,pose))return usage("cue output not finite");
            const int limited=ik(pose,c);
            std::printf("%s[%zu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d]",k?",":"",k+1,lroundf(pose[0]*1000),lroundf(pose[1]*1000),lroundf(pose[2]*1000),
                lroundf(pose[3]*1000000),lroundf(pose[4]*1000000),lroundf(pose[5]*1000000),long(c[0]),long(c[1]),long(c[2]),long(c[3]),long(c[4]),long(c[5]),limited);
        }
        std::printf("],\"soft\":%u}\n",shadow.soft);
        return 0;
    }
    CueStage cue;cue.start(ct,scale,pt.gap_ms);
    PoseStage st;PoseInput in;
    const int32_t zero[6]={};
    st.start(pt,zero,uint8_t(mask));

    const int64_t interval=int64_t(interval_ms)*1000;
    const int pre=(pt.in_ms+500+interval_ms-1)/interval_ms,tail=tail_ms/interval_ms;
    const size_t total=size_t(pre)+nf+size_t(tail);
    int64_t now=0;uint32_t tick=0,n=0;
    float pose[6]={},prev_pose[6]={};
    double step_lin=0,step_ang=0;            // largest pose change of one frame, slice only
    int32_t peak[6]={},rate_peak[6]={},before[6]={};
    long lim_periods=0,bad=0;
    int run_at_slice=0;
    std::vector<float> out;std::vector<int32_t> out_counts;
    if(poses)out.reserve(nf*6);
    for(size_t k=0;k<total;++k) {
        const size_t fi=k<size_t(pre)?0:std::min(k-size_t(pre),nf-1);
        float pct[6];
        for(int i=0;i<6;++i)pct[i]=float(int32_t(lroundf(raw[fi*6+i]*1000.0f)))*1e-3f;
        const bool ok=cue.feed(++n,pct,now,pose);
        if(!ok)++bad;
        else if(cue.got==r14::CueStage::FORWARD) {   // as the firmware: a dropped or withheld frame is no packet
            for(int i=0;i<6;++i){in.from[i]=st.u[i];in.in[i]=pose[i];}
            in.t0=now;in.dur=interval;++in.seq;cue.forwarded(now);
        }
        const bool slice=k>=size_t(pre) && k<size_t(pre)+nf;
        if(k==size_t(pre))run_at_slice=st.eng==PoseStage::RUN && st.g.x==1.0f?1:0;
        if(slice && ok) {
            if(k>size_t(pre))for(int i=0;i<6;++i) {
                const double d=std::fabs(double(pose[i])-double(prev_pose[i]));
                if(i<3){if(d>step_lin)step_lin=d;} else if(d>step_ang)step_ang=d;
            }
            if(poses){int32_t c[6];ik(pose,c);out.insert(out.end(),pose,pose+6);out_counts.insert(out_counts.end(),c,c+6);}
        }
        if(ok)std::memcpy(prev_pose,pose,sizeof(prev_pose));
        for(const int64_t end=now+interval;now<end;now+=PoseTune::kTickUs) {
            if(tick%pt.div==0) {
                st.evaluate(in,now,ik,uint8_t(mask));
                if(st.limited)++lim_periods;
            }
            for(int i=0;i<6;++i)if((mask>>i)&1)st.step(i,PoseTune::kTickUs);
            if(++tick%2==0) {            // every 1 ms: peak counts and count rate
                for(int i=0;i<6;++i) {
                    const int32_t c=st.last[i],d=std::abs(c-before[i]);
                    if(std::abs(c)>peak[i])peak[i]=std::abs(c);
                    if(d>rate_peak[i])rate_peak[i]=d;
                    before[i]=c;
                }
            }
        }
    }
    const auto six_f=[](const float* v){char t[200];std::snprintf(t,sizeof(t),"[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f]",double(v[0]),double(v[1]),double(v[2]),double(v[3]),double(v[4]),double(v[5]));return std::string(t);};
    const auto six_i=[](const int32_t* v,int mul){char t[200];std::snprintf(t,sizeof(t),"[%ld,%ld,%ld,%ld,%ld,%ld]",long(v[0])*mul,long(v[1])*mul,long(v[2])*mul,long(v[3])*mul,long(v[4])*mul,long(v[5])*mul);return std::string(t);};
    std::printf("{\"frames\":%zu,\"preroll_frames\":%d,\"interval_ms\":%d,",nf,pre,interval_ms);
    std::printf("\"cue\":{\"preset\":%d,\"gain\":%.6f,\"lim_pct\":%.4f,\"in_lp_hz\":%.4f,\"hz\":%d,\"knee\":%.2f},",ct.preset,double(ct.gain),double(ct.lim_pct),double(ct.in_lp_hz),ct.hz,double(CueTune::kKnee));
    std::printf("\"tune\":{\"in_ms\":%d,\"out_ms\":%d,\"gap_ms\":%d,\"rate\":%d,\"window\":%d,\"jump_um\":%ld,\"jump_urad\":%ld,\"mask\":%d,\"interp\":%d,\"div\":%u},",
        int(pt.in_ms),int(pt.out_ms),int(pt.gap_ms),int(pt.rate),int(pt.window),lroundf(pt.jump_lin*1e3f),lroundf(pt.jump_ang*1e6f),mask,pt.interp?1:0,unsigned(pt.div));
    std::printf("\"scale\":%s,\"steps_per_degree\":%.4f,",six_f(scale).c_str(),double(geometry.steps_per_degree));
    std::printf("\"peak_pct\":%s,\"soft\":%u,\"bound\":%u,\"bad\":%ld,\"primes\":%u,\"skips\":%u,\"dups\":%u,\"held\":%u,",six_f(cue.peak_pct).c_str(),cue.soft,cue.bound,bad,cue.primes,cue.skips,cue.dups,cue.held);
    std::printf("\"pose_step_mm\":%.5f,\"pose_step_rad\":%.6f,",step_lin,step_ang);
    std::printf("\"peak_counts\":%s,\"peak_rate\":%s,",six_i(peak,1).c_str(),six_i(rate_peak,1000).c_str());
    std::printf("\"run_at_slice\":%d,\"gaps\":%u,\"jumps\":%u,\"rejoins\":%u,\"clamp\":%u,\"sat\":%u,\"lim\":%ld,\"end_eng\":%d",
        run_at_slice,st.gaps,st.jumps,st.rejoins,st.clamped,st.saturated,lim_periods,int(st.eng));
    if(poses) {
        std::printf(",\"poses\":[");
        for(size_t k=0;k<out.size()/6;++k)
            std::printf("%s[%.6g,%.6g,%.6g,%.6g,%.6g,%.6g]",k?",":"",double(out[k*6]),double(out[k*6+1]),double(out[k*6+2]),double(out[k*6+3]),double(out[k*6+4]),double(out[k*6+5]));
        std::printf("],\"counts\":[");
        for(size_t k=0;k<out_counts.size()/6;++k)
            std::printf("%s[%ld,%ld,%ld,%ld,%ld,%ld]",k?",":"",long(out_counts[k*6]),long(out_counts[k*6+1]),long(out_counts[k*6+2]),long(out_counts[k*6+3]),long(out_counts[k*6+4]),long(out_counts[k*6+5]));
        std::printf("]");
    }
    std::printf("}\n");
    return 0;
}
