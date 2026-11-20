// Cue stage of the commissioning profile (R14CueStage.h, rev 11): unit tests on a PC.
// The cue engine itself is stewart-core MotionCueing.cpp, linked unchanged.
#include "R14CueStage.h"
#include "R14PoseStage.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
using r14::CueStage;
using r14::CueTune;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;
static int checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}
static StewartConfig cfg;
static float home_a[6],scale[6];
static const float kRad=0.017453292519943295f;
static int ik(const float* pose,int32_t* counts){
 float a[6];int limited=0;calculateAllServoAngles(pose,&cfg,a);
 for(int i=0;i<6;++i){
  if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
  counts[i]=(int32_t)lroundf((a[i]-home_a[i])*(float)IK_RAD_TO_DEG*cfg.steps_per_degree);}
 return limited;}
static const char* const kNames[5]={"off","gentle","moderate","aggressive","race_pro"};
static CueTune tune_of(int preset,float gain=1.0f,float lim=100.0f,float lp=0.0f,int hz=100){
 CueTune t;t.preset=preset;t.gain=gain;t.lim_pct=lim;t.in_lp_hz=lp;t.hz=hz;return t;}
// The lap, resampled from its 50 Hz to 100 Hz by linear interpolation (as the host does).
static std::vector<float> lap;   // 6 per frame
static void load_lap(){
 FILE* f=std::fopen(R14_LAP_FILE,"rb");require(f!=nullptr,std::string("lap file not found: ")+R14_LAP_FILE);
 unsigned char h[64];require(std::fread(h,1,64,f)==64 && !std::memcmp(h,"M6P2",4),"not an M6P2 file");
 const unsigned rate=h[6]|(h[7]<<8);uint32_t count;std::memcpy(&count,h+8,4);
 require(rate==50 && count>1000,"lap header not as expected (50 Hz)");
 std::vector<float> raw(size_t(count)*6);
 require(std::fread(raw.data(),sizeof(float),raw.size(),f)==raw.size(),"lap truncated");std::fclose(f);
 lap.resize((size_t(count)*2-1)*6);
 for(size_t i=0;i<count;++i)for(int a=0;a<6;++a){
  lap[(2*i)*6+a]=raw[i*6+a];
  if(i+1<count)lap[(2*i+1)*6+a]=0.5f*(raw[i*6+a]+raw[(i+1)*6+a]);}}
static size_t lap_frames(){return lap.size()/6;}

// 1. After a prime the output is the steady one: 0 where a high-pass washes out, the mapped
// input for preset off; and it stays there.
static void prime_steady(){
 const float frames[3][6]={{40,-30,20,10,-15,5},{-70,60,-50,30,20,-40},{5,0,-3,0,1,0}};
 double worst=0;
 for(int p=0;p<5;++p)for(const auto& x:frames){
  CueStage c;c.start(tune_of(p,0.5f),scale,100);
  float pose[6],first[6];require(c.feed(1,x,0,pose),"feed");
  std::memcpy(first,c.out_pct,sizeof(first));
  require(c.primes==1 && c.frames==1,"first frame did not prime once");
  for(int i=0;i<6;++i){
   const AxisChannelFilter& ch=c.mca.channels[i];
   if(p==0)require(std::fabs(first[i]-0.5f*x[i])<1e-5f,"preset off: output is not gain * input");
   else if(ch.hp_enabled && !(c.mca.tilt.enabled && (i==3 || i==4)))
    require(std::fabs(first[i])<1e-3f,std::string("high-passed axis not 0 after prime, preset ")+kNames[p]);}
  for(uint32_t n=2;n<=1001;++n){
   require(c.feed(n,x,int64_t(n-1)*10000,pose),"feed");
   for(int i=0;i<6;++i)worst=std::max(worst,double(std::fabs(c.out_pct[i]-first[i])));}
  require(c.primes==1,"a constant stream primed again");}
 std::printf("  prime_steady: largest drift over 1000 frames %.3g %% (allowed 1e-3)\n",worst);
 require(worst<=1e-3,"output drifted after a prime by more than 1e-3 %");}

// 2. feed() is the MiniRuntime TGT_RAW chain, bit for bit, on 30 s of the real lap.
static void chain_equals_reference(){
 for(int p=0;p<5;++p){
  CueStage c;c.start(tune_of(p,0.3f,100.0f,p==2?15.0f:0.0f),scale,100);
  float pose[6];require(c.feed(1,&lap[0],0,pose),"feed");
  MotionCueingConfig mca=c.mca;InputFilterConfig filter=c.filter;AxisScaleConfig sc=c.scales;
  for(uint32_t n=2;n<=3000;++n){
   const float* x=&lap[size_t(n-1)*6];
   require(c.feed(n,x,int64_t(n-1)*10000,pose),"feed");
   float f[6],m[6],o[6],counts[6],ref[6];
   processInputFilter(&filter,x,f);processMotionCueing(&mca,f,m);mcaApplyOutputStage(&mca,m,o);
   for(int i=0;i<6;++i)o[i]=mcaSoftLimit(o[i],100.0f,0.8f);
   std::swap(o[0],o[1]);
   for(int i=0;i<6;++i)counts[i]=2047.0f*(1.0f+o[i]*0.01f);
   mapRawToPosition(counts,&sc,4094.0f,ref);
   require(!std::memcmp(ref,pose,sizeof(ref)),std::string("feed() differs from the reference chain, preset ")+kNames[p]);}
  require(c.primes==1 && c.skips==0 && c.bad==0 && c.bound==0,"counters after 30 s in sequence");}}

// 3. A frame index k ahead equals the k linearly interpolated frames.
static void skip_interpolates(){
 for(uint32_t k=2;k<=10;++k){
  CueStage a,b;a.start(tune_of(4,0.4f),scale,100);b.start(tune_of(4,0.4f),scale,100);
  float pa[6],pb[6];uint32_t n=0;
  for(;n<200;){++n;a.feed(n,&lap[size_t(n-1)*6],0,pa);b.feed(n,&lap[size_t(n-1)*6],0,pb);}
  const float* from=&lap[size_t(n-1)*6];const float* to=&lap[size_t(n+k-1)*6];
  a.feed(n+k,to,0,pa);
  for(uint32_t j=1;j<=k;++j){
   float x[6];
   if(j==k)std::memcpy(x,to,sizeof(x)); else for(int i=0;i<6;++i)x[i]=from[i]+(to[i]-from[i])*(float(j)/float(k));
   b.feed(n+j,x,0,pb);}
  require(!std::memcmp(pa,pb,sizeof(pa)),"a skipped index is not the interpolated frames");
  require(a.skips==k-1 && a.primes==1 && b.skips==0,"skips counter");}}

// 4. What primes: the first frame, an arrival gap, an index that does not advance, a far skip.
static void prime_triggers(){
 CueStage c;c.start(tune_of(2,0.5f),scale,100);
 float x[6]={10,20,30,5,5,5},pose[6];int64_t t=0;uint32_t n=1;
 c.feed(n,x,t,pose);require(c.primes==1,"first frame");
 for(int i=0;i<50;++i){t+=10000;c.feed(++n,x,t,pose);}
 require(c.primes==1,"in sequence primed");
 t+=100000;c.feed(++n,x,t,pose);require(c.primes==1,"a gap of exactly gap_ms primed");
 t+=100001;c.feed(++n,x,t,pose);require(c.primes==2,"an arrival gap over gap_ms did not prime");
 t+=10000;c.feed(n,x,t,pose);require(c.primes==3,"a repeated index did not prime");
 t+=10000;c.feed(n-5,x,t,pose);require(c.primes==4,"an index going back did not prime");
 n=c.last_n;t+=10000;c.feed(n+=10,x,t,pose);require(c.primes==4 && c.skips==9,"10 ahead must interpolate");
 t+=10000;c.feed(n+=11,x,t,pose);require(c.primes==5 && c.skips==9,"11 ahead must prime");
 t+=10000;c.feed(n+=1,x,t,pose);require(c.primes==5,"next in sequence primed");
 require(c.frames==uint32_t(1+50+7) && c.bad==0,"frames counter");
 // A value that is not finite: refused, counted, and the next frame primes.
 float bad[6]={0,0,NAN,0,0,0};
 t+=10000;require(!c.feed(n+=1,bad,t,pose) && c.bad==1 && !c.have,"a frame that is not finite was not refused");
 t+=10000;require(c.feed(n+=1,x,t,pose) && c.primes==6,"the frame after a refused one did not prime");}

// 5. Soft limit: never beyond lim, exactly linear below the knee, counted above it.
static void soft_limit(){
 CueStage lim,wide;lim.start(tune_of(0,2.0f,50.0f),scale,100);wide.start(tune_of(0,2.0f,100.0f),scale,100);
 float pose[6],pw[6];uint32_t hits=0;float top=0;
 for(uint32_t n=1;n<=6000;++n){
  float x[6];for(int i=0;i<6;++i)x[i]=lap[size_t(n-1)*6+i]*0.39f;   // up to 78 % after the gain
  lim.feed(n,x,0,pose);wide.feed(n,x,0,pw);
  for(int i=0;i<6;++i){
   const float o=wide.out_pct[i];
   top=std::max(top,std::fabs(lim.out_pct[i]));
   require(std::fabs(lim.out_pct[i])<=50.0f,"output beyond the limit");
   if(std::fabs(o)<=40.0f)require(lim.out_pct[i]==o,"not bit-identical below the knee");
   else {++hits;require(std::fabs(lim.out_pct[i])<=std::fabs(o) && std::fabs(lim.out_pct[i])>=40.0f,"above the knee");}}}
 require(wide.soft==0,"setup: the wide limit was reached");
 require(hits>0 && lim.soft==hits,"soft counter is not the number of values above the knee");
 require(lim.bound==0,"pose bound acted");
 for(int i=0;i<6;++i)require(lim.peak_pct[i]==wide.peak_pct[i],"peak is taken before the soft limit");
 std::printf("  soft_limit: %u values above the knee, largest output %.3f %% of a 50 %% limit\n",hits,double(top));}

// 6. Mapping: percent to mm / rad with the axis scales; surge lands on y, sway on x.
static void mapping(){
 const int dev[6]={1,0,2,3,4,5};
 for(int a=0;a<6;++a)for(float v:{50.0f,-25.0f}){
  CueStage c;c.start(tune_of(0,1.0f),scale,100);
  float x[6]={},pose[6];x[a]=v;c.feed(1,x,0,pose);
  for(int d=0;d<6;++d){
   const float want=d==dev[a]?scale[d]*v*0.01f*(d>=3?kRad:1.0f):0.0f;
   require(std::fabs(pose[d]-want)<=std::fabs(want)*1e-5f+1e-6f,"axis mapping or sign");}}
 // 100 %: the soft limit holds it just under the scale (tanh), never over.
 CueStage c;c.start(tune_of(0,1.0f),scale,100);
 float x[6]={100,100,100,100,100,100},pose[6];c.feed(1,x,0,pose);
 for(int d=0;d<6;++d){const float full=scale[d]*(d>=3?kRad:1.0f);
  require(pose[d]>0.9f*full && pose[d]<=full,"100 % is not just under the axis scale");}
 require(c.soft==6 && c.bound==0,"100 % must count as soft, not as bound");}

// 7. Below the knee the output is linear in the gain.
static void gain_linear(){
 double all=0;
 for(int p=0;p<5;++p){
  CueStage a,b;a.start(tune_of(p,0.05f),scale,100);b.start(tune_of(p,0.15f),scale,100);
  float pa[6],pb[6];double worst=0;
  for(uint32_t n=1;n<=3000;++n){
   a.feed(n,&lap[size_t(n-1)*6],0,pa);b.feed(n,&lap[size_t(n-1)*6],0,pb);
   // relative to the axis scale at this gain (15 %)
   for(int i=0;i<6;++i)worst=std::max(worst,double(std::fabs(pb[i]-3.0f*pa[i]))/double(0.15f*scale[i]*(i>=3?kRad:1.0f)));}
  require(a.soft==0 && b.soft==0,"gain_linear ran into the knee");
  all=std::max(all,worst);
  require(worst<1e-5,std::string("output is not linear in the gain, preset ")+kNames[p]);}
 std::printf("  gain_linear: largest deviation %.3g of the scaled axis range (allowed 1e-5)\n",all);}

// 8. CueTune bounds.
static void tune_valid(){
 require(tune_of(0).valid() && tune_of(4,2.0f,10.0f,40.0f,100).valid() && tune_of(1,0.0f,100.0f,0.0f,50).valid() && tune_of(3,1,100,80,200).valid(),"valid tunes refused");
 require(!tune_of(-1).valid() && !tune_of(5).valid(),"preset bound");
 require(!tune_of(1,-0.01f).valid() && !tune_of(1,2.01f).valid() && !tune_of(1,NAN).valid(),"gain bound");
 require(!tune_of(1,1,9.9f).valid() && !tune_of(1,1,100.1f).valid() && !tune_of(1,1,NAN).valid(),"limit bound");
 require(!tune_of(1,1,100,-1).valid() && !tune_of(1,1,100,40.1f,100).valid() && !tune_of(1,1,100,INFINITY).valid(),"low-pass bound");
 require(!tune_of(1,1,100,0,49).valid() && !tune_of(1,1,100,0,201).valid(),"rate bound");
 CueTune d;require(d.preset==0 && d.gain==0.0f && d.valid(),"default tune is preset off at gain 0");}

// 9. A second start() leaves nothing of the first run.
static void start_clears(){
 CueStage c;std::vector<float> first;float pose[6];
 for(int run=0;run<2;++run){
  c.start(tune_of(3,0.6f,80.0f,20.0f),scale,100);
  require(c.frames==0 && c.primes==0 && c.skips==0 && c.soft==0 && c.bound==0 && c.bad==0 && c.last_n==0 && !c.have,"counters after start");
  for(int i=0;i<6;++i)require(c.peak_pct[i]==0,"peak after start");
  for(uint32_t n=1;n<=2000;++n){
   c.feed(n,&lap[size_t(n+3000)*6],0,pose);
   if(run==0)first.insert(first.end(),pose,pose+6);
   else require(!std::memcmp(pose,&first[size_t(n-1)*6],sizeof(pose)),"second run differs from the first");}}}

// 10. The whole lap at gain 1 through every preset: finite, inside the limit and the pose bounds.
static void real_lap_all_presets(){
 for(int p=0;p<5;++p){
  CueStage c;c.start(tune_of(p,1.0f),scale,100);
  float pose[6];double step_lin=0,step_ang=0;float prev[6]={};
  for(uint32_t n=1;n<=lap_frames();++n){
   require(c.feed(n,&lap[size_t(n-1)*6],0,pose),"output not finite");
   for(int i=0;i<6;++i){
    require(std::isfinite(pose[i]) && std::fabs(c.out_pct[i])<=100.0f,"outside the limit");
    require(std::fabs(pose[i])<=scale[i]*(i>=3?kRad:1.0f)*1.00001f,"pose beyond the axis scale");
    if(n>1){double& s=i<3?step_lin:step_ang;s=std::max(s,double(std::fabs(pose[i]-prev[i])));}}
   std::memcpy(prev,pose,sizeof(prev));}
  require(c.bound==0 && c.bad==0 && c.primes==1 && c.skips==0,"counters over the lap");
  std::printf("  lap gain 1 preset %-10s peak %% %.1f %.1f %.1f %.1f %.1f %.1f soft=%u largest frame step %.2f mm %.4f rad\n",kNames[p],
   double(c.peak_pct[0]),double(c.peak_pct[1]),double(c.peak_pct[2]),double(c.peak_pct[3]),double(c.peak_pct[4]),double(c.peak_pct[5]),c.soft,step_lin,step_ang);}}

// 11. Cue stage into the real pose stage at 1 kHz: prime at the start, gap and rejoin, a refused
// jump, park. Outside RUN no period steps beyond the ease bound plus the motion of the stream.
static void cue_into_stage(){
 for(int p:{0,2,4}){
  PoseTune t;t.in_ms=500;t.out_ms=500;t.rate=200000;t.jump_lin=50.0f;t.jump_ang=0.5f;t.interp=true;t.lp_hz=40.0f;
  const float gain=p==0?0.05f:0.15f;
  // The largest frame step of this stream decides the jump limit used: just above it, so the
  // stream is followed and a far frame is refused.
  PoseStage s;const int32_t zero[6]={};
  CueStage c;
  PoseInput in;int64_t now=0;uint32_t n=0,tick=0;size_t frame=3000;
  int32_t worst=0,stream=0,peak=0;bool send=true,hold=false,in_run=false;float held[6];
  {CueStage c2;c2.start(tune_of(p,gain),scale,t.gap_ms);float pose[6],prev[6];double lin=0,ang=0;
   for(uint32_t k=1;k<=1500;++k){c2.feed(k,&lap[(frame+(k>1?k-1:0))*6],0,pose);
    if(k>1)for(int i=0;i<6;++i){double& m=i<3?lin:ang;m=std::max(m,double(std::fabs(pose[i]-prev[i])));}
    std::memcpy(prev,pose,sizeof(prev));}
   t.jump_lin=float(lin*1.5+0.05);t.jump_ang=float(ang*1.5+0.0005);}
  require(t.valid(),"setup: tune");
  c.start(tune_of(p,gain),scale,t.gap_ms);s.start(t,zero,0x3f);
  const auto publish=[&](const float* x){
   float pose[6];require(c.feed(++n,x,now,pose),"feed");
   for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=pose[i];}
   in.t0=now;in.dur=10000;++in.seq;};
  const auto run=[&](int ms){
   for(const int64_t end=now+int64_t(ms)*1000;now<end;now+=500,++tick){
    if(now%10000==0 && send){
     if(!hold){std::memcpy(held,&lap[frame*6],sizeof(held));++frame;}
     publish(held);}
    if(tick%2==0){
     int32_t before[6];std::memcpy(before,s.want,sizeof(before));
     const bool was_run=s.eng==PoseStage::RUN;
     s.evaluate(in,now,ik,0x3f);
     for(int i=0;i<6;++i){const int32_t d=std::abs(s.want[i]-before[i]);
      if(was_run && s.eng==PoseStage::RUN && in_run)stream=std::max(stream,d); else worst=std::max(worst,d);
      peak=std::max(peak,std::abs(s.want[i]));}}
    for(int i=0;i<6;++i)s.step(i,500);}};
  hold=true;std::memcpy(held,&lap[frame*6],sizeof(held));
  run(700);require(s.eng==PoseStage::RUN && c.primes==1,"pre-roll did not reach RUN on one prime");
  hold=false;in_run=true;run(3000);
  require(s.eng==PoseStage::RUN && s.jumps==0 && s.gaps==0,"the stream was not followed");
  send=false;run(150);require(s.eng==PoseStage::RAMP_OUT && s.gaps==1,"a 150 ms silence is one gap");
  send=true;run(2000);require(c.primes==2 && s.rejoins==1 && s.eng==PoseStage::RUN,"return: one more prime and one rejoin");
  // A frame the stage must refuse as a jump: far away in one step, in sequence for the cue.
  {float far_frame[6];for(int i=0;i<6;++i)far_frame[i]=lap[frame*6+i];
   far_frame[2]=far_frame[2]>0?-95.0f:95.0f;
   while(now%10000)run(1);
   send=false;publish(far_frame);run(10);send=true;}
  if(s.jumps!=1 || c.primes!=2)std::printf("  jumps %u primes %u gaps %u rejoins %u eng %d
",s.jumps,c.primes,s.gaps,s.rejoins,int(s.eng));
  require(s.jumps==1 && c.primes==2,"the far frame must be one jump for the stage and no prime for the cue");
  run(3000);require(s.eng==PoseStage::RUN && s.rejoins==2,"no rejoin after the jump");
  in.park=true;hold=true;
  run(1200);
  require(s.eng==PoseStage::PARKED && s.parked(0x3f),"park did not end parked");
  for(int i=0;i<6;++i)require(s.last[i]==0 && s.want[i]==0,"park did not end at the reference");
  const double v=2.0/0.5,dt=1e-3;
  const int32_t bound=int32_t(std::ceil(double(peak)*v*dt*1.05))+2+stream+int32_t(std::ceil(2.0*v*dt*stream));
  std::printf("  cue_into_stage preset %-10s largest period step outside RUN %d counts, in RUN (the stream) %d, bound %d, peak %d counts, jump limit %.2f mm %.4f rad\n",
   kNames[p],worst,stream,bound,peak,double(t.jump_lin),double(t.jump_ang));
  require(peak>100,"setup: the run hardly moved");
  require(worst<=bound,"a period stepped beyond the ease bound");
  require(bound<200,"setup: the bound is not below the rate cap per period");}}

int main(){
 initDefaultStewartConfig(&cfg);cfg.virtual_gear=2.0f;computeStepsPerDegree(&cfg);
 {const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&cfg,home_a);}
 {AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
 std::printf("axis scales at 100 %%: %.3f %.3f %.3f mm, %.3f %.3f %.3f deg\n",double(scale[0]),double(scale[1]),double(scale[2]),double(scale[3]),double(scale[4]),double(scale[5]));
 struct T {const char* name;void(*fn)();};
 const T tests[]={{"prime_steady",prime_steady},{"chain_equals_reference",chain_equals_reference},{"skip_interpolates",skip_interpolates},
  {"prime_triggers",prime_triggers},{"soft_limit",soft_limit},{"mapping",mapping},{"gain_linear",gain_linear},{"tune_valid",tune_valid},
  {"start_clears",start_clears},{"real_lap_all_presets",real_lap_all_presets},{"cue_into_stage",cue_into_stage}};
 const int count=int(sizeof(tests)/sizeof(tests[0]));
 int failed=0;
 try{load_lap();}catch(const std::exception& e){std::printf("FAIL load_lap: %s\n",e.what());return 1;}
 for(const T& t:tests){
  const int before=checks;
  try{t.fn();std::printf("PASS %s (%d checks)\n",t.name,checks-before);}
  catch(const std::exception& e){++failed;std::printf("FAIL %s: %s\n",t.name,e.what());}
  std::fflush(stdout);}
 std::printf("CUE STAGE: %d tests, %d passed, %d failed, %d checks\n",count,count-failed,failed,checks);
 return failed?1:0;}
