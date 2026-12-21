// Uses only portable Stewart math. Never starts a transport or a device.
#include "cobra_monitor.h"
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <fstream>

static void check(bool test,const char* what){
    if(!test){std::fprintf(stderr,"%s\n",what);std::exit(1);}
}
static CobraCue race(){
    CobraCue cue;
    cue.cfg.initDefaults();
    initMotionCueing(&cue.cfg.mca,60.f);
    setMotionCueingPreset(&cue.cfg.mca,MCA_RACE_PRO);
    return cue;
}
static void impulse(int hz){
    auto c=race();
    c.cfg.axis_gain[0]=75.f;
    c.cfg.axis_invert[0]=true;
    c.cfg.intensity=60.f;
    c.cfg.input_filter.enabled=1;
    c.cfg.input_filter.axes[0].lp_enabled=1;
    biquadSetLowpass(&c.cfg.input_filter.axes[0].lp,8.f,60.f,.707f);
    auto ref=c.cfg;
    inputFilterUpdateSampleRate(&ref.input_filter,float(hz));
    mcaUpdateSampleRate(&ref.mca,float(hz));
    resetMotionCueing(&ref.mca);
    resetInputFilter(&ref.input_filter);
    for(int i=0;i<hz;++i){
        float axes[6]={i==3?60.f:0.f, i==8?-8.f:0.f,0,0,0,0};
        check(c.step(hz,i==0,axes),"non-finite step");
        float filtered[6], out[6], pose[6], angles[6];
        processInputFilter(&ref.input_filter,axes,filtered);
        processMotionCueing(&ref.mca,filtered,out);
        for(int j=0;j<6;++j){
            const float scaled=out[j]*.6f*(j?1.f:-.75f);
            check(std::fabs(c.pct[j]-scaled)<1e-5f,"different configured output");
            pose[j]=scaled/100.f*ref.axis_scales.scale[j];
            if(ref.axis_scales.is_angle[j])pose[j]*=0.017453292519943295f;
        }
        std::swap(pose[0],pose[1]);
        calcAllActuatorAngles(pose,&ref.platform,angles);
        for(int j=0;j<6;++j)
            check(std::fabs(c.angles[j]-angles[j])<1e-5f,"different Stewart actuator angle");
    }
    check(c.changed>0 && c.processed==hz && c.peak>0,"short impulse missed");
    float zero[6]{};
    check(c.step(hz,true,zero),"reset failed");
    for(float x:c.pct)check(x==0.f,"residual after reset");
    std::printf("PASS %d Hz filtering, inversion, scaling, IK and discontinuity\n",hz);
}
int main(int argc,char** argv){
    for(int hz:{100,250,500,1000})impulse(hz);
    if(argc==1)return 0;
    // Recompute the Ring camera runs or deck reset sequence directly from the
    // 51-value game log. Render gaps inside a continuous run do not reset MCA.
    const bool deck=argc>3 && !std::strcmp(argv[3],"deck");
    for(int intensity:{100,95,90,85,80,75,70,60,50}){
        std::ifstream f(argv[1],std::ios::binary);
        auto c=race();
        c.cfg.intensity=float(intensity);
        double row[51];
        int count=0,prev=0,first=0,last=0,mask=0,resets=0;
        while(f.read(reinterpret_cast<char*>(row),sizeof(row))){
            ++count;
            const int tick=int(row[0]);
            check(tick==prev+1 || (deck&&tick==1),"bad trace order");
            const bool reset=tick==1||(!deck&&tick==20001);
            if(reset)++resets;
            prev=tick;
            float axes[6];
            for(int i=0;i<6;i++)
                axes[i]=float(100.*std::clamp(row[i<3?20+i:23+i]/(i<3?19.6133:3.141592653589793),-1.,1.));
            auto limited=c.limited;
            check(c.step(1000,reset,axes),"IK replay");
            if(c.limited!=limited){
                if(!first)first=count;
                last=count;
                for(int i=0;i<6;++i)
                    if(c.angles[i]<=c.cfg.platform.servo_min_rad||c.angles[i]>=c.cfg.platform.servo_max_rad)
                        mask|=1<<i;
            }
        }
        check(f.gcount()==0 && (deck?(count>8200&&prev==200&&resets==3):(count==40000&&resets==2)),"incomplete input");
        std::printf("Sweep %d %016llx %llu %llu %d %d %d\n",intensity,c.signature,c.changed,c.limited,first,last,mask);
        if(intensity==100 && argc>2)
            check(c.signature==std::strtoull(argv[2],nullptr,16),"replay did not match");
    }
}
