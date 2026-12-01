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

// 4. What primes: the first frame, an arrival gap, a far skip, the frame after a refused one.
// An index that does not advance inside a live stream is dropped. A prime after something was
// forwarded withholds the frames until more than gap_ms + kHoldUs have passed since the last
// forwarded one.
static void prime_triggers(){
 CueStage c;c.start(tune_of(2,0.5f),scale,100);
 float x[6]={10,20,30,5,5,5},pose[6];int64_t t=0;uint32_t n=1;
 c.feed(n,x,t,pose);require(c.primes==1 && c.got==CueStage::FORWARD,"first frame");
 for(int i=0;i<50;++i){t+=10000;c.feed(++n,x,t,pose);require(c.got==CueStage::FORWARD,"in sequence not forwarded");}
 require(c.primes==1,"in sequence primed");
 t+=100000;c.feed(++n,x,t,pose);require(c.primes==1,"a gap of exactly gap_ms primed");
 t+=100001;c.feed(++n,x,t,pose);require(c.primes==2,"an arrival gap over gap_ms did not prime");
 // 100.001 ms since the last forwarded frame: not yet over gap_ms + 10 ms, so withheld.
 require(c.got==CueStage::HELD && c.held==1 && c.holding(),"the frame of a prime 100.001 ms after the last forwarded one was forwarded");
 t+=10000;c.feed(++n,x,t,pose);require(c.got==CueStage::FORWARD && c.held==1 && !c.holding(),"110.001 ms after the last forwarded frame: not forwarded");
 // A repeated and a backward index in a live stream: dropped, nothing changes.
 {float y[6]={90,-90,90,-9,9,-9},was[6],got[6];std::memcpy(was,pose,sizeof(was));
  const CueStage before=c;
  t+=10000;require(c.feed(n,y,t,got) && c.got==CueStage::DUP && c.dups==1 && c.primes==2,"a repeated index was not dropped");
  require(!std::memcmp(got,was,sizeof(was)),"a dropped frame did not give the last pose");
  t+=10000;require(c.feed(n-5,y,t,got) && c.got==CueStage::DUP && c.dups==2 && c.primes==2,"an index going back was not dropped");
  require(c.last_n==before.last_n && c.skips==before.skips && c.soft==before.soft,"a dropped frame changed the counters");
  // The filter state is untouched: the next frame in sequence gives what it gives without the two.
  CueStage ref=before;float a[6],b[6];
  ref.feed(n+1,x,t+10000,a);c.feed(n+1,x,t+10000,b);++n;t+=10000;
  require(!std::memcmp(a,b,sizeof(a)) && c.got==CueStage::FORWARD,"a dropped frame changed the filter state");}
 const uint32_t skips0=c.skips;
 t+=10000;c.feed(n+=10,x,t,pose);require(c.primes==2 && c.skips==skips0+9 && c.got==CueStage::FORWARD,"10 ahead must interpolate");
 t+=10000;c.feed(n+=11,x,t,pose);require(c.primes==3 && c.skips==skips0+9,"11 ahead must prime");
 require(c.got==CueStage::HELD && c.held==2,"the frame of a prime inside a run was forwarded");
 // Withheld from 10 ms to 110 ms after the last forwarded frame, forwarded at 120 ms.
 for(int i=0;i<10;++i){t+=10000;c.feed(n+=1,x,t,pose);require(c.got==CueStage::HELD && c.primes==3,"a frame after the prime was forwarded inside the gap time");}
 require(c.held==12,"held counter");
 t+=10000;c.feed(n+=1,x,t,pose);require(c.got==CueStage::FORWARD && c.primes==3 && !c.holding(),"not forwarded once the gap time had passed");
 // The owner's packet time stamp is the one the hold counts from.
 {CueStage d=c;int64_t u=t;uint32_t m=n;
  d.forwarded(u+14000);
  u+=10000;d.feed(m+=11,x,u,pose);
  for(int i=0;i<10;++i){u+=10000;d.feed(m+=1,x,u,pose);}
  u+=10000;d.feed(m+=1,x,u,pose);require(d.got==CueStage::HELD,"forwarded 106 ms after the owner's time stamp");
  u+=10000;d.feed(m+=1,x,u,pose);require(d.got==CueStage::FORWARD,"not forwarded 116 ms after the owner's time stamp");}
 // A value that is not finite: refused, counted; the next frame primes and is withheld.
 float bad[6]={0,0,NAN,0,0,0};
 t+=10000;require(!c.feed(n+=1,bad,t,pose) && c.bad==1 && !c.have && c.got==CueStage::BAD,"a frame that is not finite was not refused");
 t+=10000;require(c.feed(n+=1,x,t,pose) && c.primes==4 && c.got==CueStage::HELD,"the frame after a refused one did not prime, or was forwarded");
 // After a silence over gap_ms an index that went back is a new stream: it primes, and it is
 // forwarded because the pose stage has seen the silence.
 t+=300000;require(c.feed(3,x,t,pose) && c.primes==5 && c.got==CueStage::FORWARD && c.dups==2,"an index back after a silence was not taken as a new stream");}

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
 // The frame period must be a whole number of ms: 50, 100, 125, 200 Hz.
 require(tune_of(1,1,100,0,125).valid() && !tune_of(1,1,100,0,60).valid() && !tune_of(1,1,100,0,120).valid() && !tune_of(1,1,100,0,150).valid(),"rate that is not a whole ms period");
 // Input low-pass: off, or at least kLpMin (below it the float32 coefficients are not usable).
 require(!tune_of(1,1,100,0.001f).valid() && !tune_of(1,1,100,0.49f).valid() && tune_of(1,1,100,0.5f).valid() && tune_of(1,1,100,0.0f).valid(),"low-pass lower bound");
 // The stream's frame interval against the rate of the coefficients.
 require(tune_of(1,1,100,0,100).interval_ok(10) && !tune_of(1,1,100,0,100).interval_ok(20) && !tune_of(1,1,100,0,100).interval_ok(0),"interval at 100 Hz");
 require(tune_of(1,1,100,0,50).interval_ok(20) && !tune_of(1,1,100,0,50).interval_ok(10),"interval at 50 Hz");
 require(tune_of(1,1,100,0,125).interval_ok(8) && tune_of(1,1,100,0,200).interval_ok(5) && !tune_of(1,1,100,0,200).interval_ok(10),"interval at 125 and 200 Hz");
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
   if(c.got!=CueStage::FORWARD)return;
   for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=pose[i];}
   in.t0=now;in.dur=10000;++in.seq;c.forwarded(now);};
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
  // Build 41 (was: RAMP_OUT): the gap holds (HOLD), the counts stand.
  send=false;run(150);require(s.eng==PoseStage::HOLD && s.gaps==1,"a 150 ms silence is one gap (build 41: held)");
  {int32_t at[6];std::memcpy(at,s.want,sizeof(at));run(1000);require(!std::memcmp(at,s.want,sizeof(at)) && s.eng==PoseStage::HOLD,"build 41: the counts moved in a hold");}
  send=true;run(2000);require(c.primes==2 && s.rejoins==1 && s.eng==PoseStage::RUN,"return: one more prime and one rejoin");
  // A frame the stage must refuse as a jump: far away in one step, in sequence for the cue.
  {float far_frame[6];for(int i=0;i<6;++i)far_frame[i]=lap[frame*6+i];
   while(now%10000)run(1);
   // The axis is the first whose far value moves the cue output (on a copy of the cue state)
   // by clearly more than the jump limit: a channel with a low-pass does not pass a step.
   int axis=-1;
   for(int a=0;a<6 && axis<0;++a){
    CueStage probe=c;float x[6],was[6],pose[6];std::memcpy(x,far_frame,sizeof(x));
    probe.feed(n,held,now,was);probe=c;
    x[a]=x[a]>0?-100.0f:100.0f;probe.feed(n+1,x,now,pose);
    for(int i=0;i<6;++i)if(std::fabs(pose[i]-in.in[i])>1.2f*(i<3?t.jump_lin:t.jump_ang))axis=a;}
   require(axis>=0,"setup: no axis passes a step beyond the jump limit");
   far_frame[axis]=far_frame[axis]>0?-100.0f:100.0f;
   send=false;publish(far_frame);run(10);send=true;}
  if(s.jumps!=1 || c.primes!=2)std::printf("  jumps %u primes %u gaps %u rejoins %u eng %d\n",s.jumps,c.primes,s.gaps,s.rejoins,int(s.eng));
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

// The owner's loop of the firmware on a PC: 100 Hz frames into the cue stage, only FORWARD frames
// become a pose packet, the pose stage runs at 1 kHz with the tune of the fast ("racy") run:
// rate 200000, jump limit 50 mm / 0.5 rad, interpolation on, 40 Hz low-pass.
struct Bench {
 PoseTune t;PoseStage s;CueStage c;PoseInput in;int64_t now=0;uint32_t tick=0;
 int32_t in_run=0,out_run=0,peak=0;bool measure=false;
 Bench(int preset,float gain){
  t.in_ms=500;t.out_ms=500;t.rate=200000;t.jump_lin=50.0f;t.jump_ang=0.5f;t.interp=true;t.lp_hz=40.0f;
  require(t.valid(),"setup: tune");
  const int32_t zero[6]={};
  c.start(tune_of(preset,gain),scale,t.gap_ms);s.start(t,zero,0x3f);}
 // One frame slot of 10 ms: the frame (or none), then 10 ms of the stage.
 bool slot(bool send,uint32_t n,const float* x){
  bool ok=true;
  if(send){
   float pose[6];ok=c.feed(n,x,now,pose);
   if(ok && c.got==CueStage::FORWARD){
    for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=pose[i];}
    in.t0=now;in.dur=10000;++in.seq;c.forwarded(now);}}
  for(int k=0;k<20;++k,now+=500,++tick){
   if(tick%2==0){
    int32_t before[6];std::memcpy(before,s.want,sizeof(before));
    const bool was_run=s.eng==PoseStage::RUN;
    s.evaluate(in,now,ik,0x3f);
    for(int i=0;i<6;++i){const int32_t d=std::abs(s.want[i]-before[i]);
     if(measure){if(was_run && s.eng==PoseStage::RUN)in_run=std::max(in_run,d); else out_run=std::max(out_run,d);}
     peak=std::max(peak,std::abs(s.want[i]));}}
   for(int i=0;i<6;++i)s.step(i,500);}
  return ok;}
 // The pose step a prime at this frame would hand to the pose stage: mm and rad.
 void prime_step(uint32_t n,const float* x,double& lin,double& ang) const {
  CueStage probe=c;float pose[6];
  probe.feed(n+11,x,now,pose);
  for(int i=0;i<6;++i){double& m=i<3?lin:ang;m=std::max(m,double(std::fabs(pose[i]-in.in[i])));}}
};

// 12. The lap through race_pro at the gain of the fast run, with an index repeated or gone back
// every so often (finding: a repeated index primed the filters, and the pose step of that prime
// was inside the 50 mm jump limit, so the pose stage followed it at the rate cap). Now: no
// prime, no gap, no jump, and no period steps further than in the same run without the faults.
static void lap_repeated_index(){
 const float gain=0.117f;const size_t first=3000,frames=6000;
 Bench clean(4,gain),faulty(4,gain);
 uint32_t nc=0,nf=0;
 for(int k=0;k<70;++k){clean.slot(true,++nc,&lap[first*6]);faulty.slot(true,++nf,&lap[first*6]);}
 require(clean.s.eng==PoseStage::RUN && faulty.s.eng==PoseStage::RUN,"pre-roll did not reach RUN");
 clean.measure=faulty.measure=true;
 uint32_t injected=0;double lin=0,ang=0;
 for(size_t k=1;k<=frames;++k){
  const float* x=&lap[(first+k)*6];
  clean.slot(true,++nc,x);
  if(k%97==0){faulty.prime_step(nf,x,lin,ang);faulty.slot(true,nf,x);++injected;}             // the same index again
  if(k%211==0){faulty.prime_step(nf,x,lin,ang);faulty.slot(true,nf-5,x);++injected;}          // an index that went back
  faulty.slot(true,++nf,x);}
 std::printf("  lap_repeated_index: %u repeated or backward indices in %zu frames; a prime at those frames would have stepped the pose by up to %.2f mm / %.4f rad (jump limit %.0f mm / %.1f rad)\n",
  injected,frames,lin,ang,double(faulty.t.jump_lin),double(faulty.t.jump_ang));
 std::printf("  lap_repeated_index: primes %u dups %u held %u; stage gaps %u jumps %u rejoins %u; largest period step %d counts with the faults, %d without, peak %d counts\n",
  faulty.c.primes,faulty.c.dups,faulty.c.held,faulty.s.gaps,faulty.s.jumps,faulty.s.rejoins,faulty.in_run,clean.in_run,faulty.peak);
 require(injected>=80 && lin>1.0,"setup: the faults were not injected where a prime would move the pose");
 require(faulty.c.primes==1 && faulty.c.dups==injected && faulty.c.held==0 && faulty.c.bad==0,"a repeated or backward index primed the cue filters");
 require(faulty.s.eng==PoseStage::RUN && faulty.s.gaps==0 && faulty.s.jumps==0 && faulty.s.rejoins==0 && faulty.out_run==0,"the pose stage left RUN");
 require(faulty.in_run<=clean.in_run+1,"a period stepped further than in the run without the faults");
 require(clean.c.primes==1 && clean.s.gaps==0 && clean.s.jumps==0,"setup: the clean run was disturbed");
 require(clean.peak>100,"setup: the run hardly moved");}

// 13. A prime inside a run (an index eleven ahead in time; the frame after a refused frame): the
// frames after it are withheld, so the pose stage meets a stream gap (eased out, rejoined at
// gain 0), never the pose step of the prime.
static void prime_inside_run(){
 const float gain=0.117f;const size_t first=3000;
 Bench b(4,gain);
 uint32_t n=0;size_t k=0;
 for(int i=0;i<70;++i)b.slot(true,++n,&lap[first*6]);
 require(b.s.eng==PoseStage::RUN,"pre-roll did not reach RUN");
 b.measure=true;
 const auto run=[&](int slots){for(int i=0;i<slots;++i){++k;b.slot(true,++n,&lap[(first+k)*6]);}};
 // On to a frame where a prime moves the pose by more than 6 mm.
 const auto seek=[&]{
  for(int i=0;i<4000;++i){
   run(1);double lin=0,ang=0;b.prime_step(n,&lap[(first+k+1)*6],lin,ang);
   if(lin>6.0)return lin;}
  throw std::runtime_error("setup: no frame where a prime moves the pose by 6 mm");};
 run(1000);
 require(b.s.gaps==0 && b.s.jumps==0 && b.out_run==0,"setup: the stream was not followed");
 // (a) an index eleven ahead, in time
 const double step_a=seek();
 ++k;n+=10;b.slot(true,++n,&lap[(first+k)*6]);
 require(b.c.primes==2 && b.c.got==CueStage::HELD && b.c.held==1,"the frame of the prime was not withheld");
 require(b.s.eng==PoseStage::RUN && b.s.jumps==0,"the pose of the prime reached the pose stage");
 run(9);require(b.c.held==10 && b.s.jumps==0,"withheld frames");
 run(200);
 const uint32_t held_a=b.c.held;
 require(held_a==11,"frames withheld after the prime: "+std::to_string(held_a)+", expected 11 (10 ms .. 110 ms)");
 require(b.s.gaps==1 && b.s.jumps==0 && b.s.rejoins==1 && b.s.eng==PoseStage::RUN,"the prime was not met as one stream gap with one rejoin");
 // (b) a frame that is not finite, then the stream goes on
 const double step_b=seek();
 {float bad[6];std::memcpy(bad,&lap[(first+k+1)*6],sizeof(bad));bad[2]=NAN;++k;
  require(!b.slot(true,++n,bad) && b.c.bad==1,"a frame that is not finite was not refused");}
 run(1);
 require(b.c.primes==3 && b.c.got==CueStage::HELD,"the frame after a refused one was forwarded");
 require(b.s.eng==PoseStage::RUN && b.s.jumps==0,"the pose of the prime reached the pose stage");
 run(200);
 require(b.c.held>held_a+8,"frames withheld after the refused frame");
 require(b.s.gaps==2 && b.s.jumps==0 && b.s.rejoins==2 && b.s.eng==PoseStage::RUN,"the refused frame was not met as one stream gap with one rejoin");
 // (c) a host that stalls for 105 ms (over gap_ms, inside gap_ms + 10 ms): the pose stage has
 // only just seen the gap; the return frame primes and is forwarded 115 ms after the last one.
 seek();
 for(int i=0;i<11;++i)b.slot(false,0,nullptr);
 run(200);
 require(b.c.primes==4 && b.s.gaps==3 && b.s.jumps==0 && b.s.rejoins==3 && b.s.eng==PoseStage::RUN,"a host stall was not one prime, one gap, one rejoin");
 // The same lap frames with no fault: the stream's own largest period step.
 Bench clean(4,gain);
 {uint32_t m=0;for(int i=0;i<70;++i)clean.slot(true,++m,&lap[first*6]);
  clean.measure=true;for(size_t j=1;j<=k;++j)clean.slot(true,++m,&lap[(first+j)*6]);}
 require(clean.s.gaps==0 && clean.s.jumps==0 && clean.out_run==0,"setup: the clean run was disturbed");
 const int32_t stream=clean.in_run;
 const double v=2.0/0.5,dt=1e-3;
 const int32_t bound=int32_t(std::ceil(double(b.peak)*v*dt*1.05))+2+stream+int32_t(std::ceil(2.0*v*dt*stream));
 std::printf("  prime_inside_run: prime steps %.2f mm and %.2f mm withheld; held %u; gaps %u jumps %u rejoins %u; largest period step outside RUN %d counts, in RUN %d, ease bound %d, peak %d counts\n",
  step_a,step_b,b.c.held,b.s.gaps,b.s.jumps,b.s.rejoins,b.out_run,b.in_run,bound,b.peak);
 require(b.out_run<=bound,"a period stepped beyond the ease bound");
 require(b.in_run<=stream+2,"in RUN a period stepped further than the stream itself");
 require(bound<200,"setup: the bound is not below the rate cap per period");}

// 14. The pose stage's own guard against a value that is not finite, by the bit pattern (the
// firmware's -ffast-math may remove std::isfinite): the packet is a jump, its pose is not used.
static void pose_stage_refuses_not_finite(){
 require(r14::pose_finite(0.0f) && r14::pose_finite(-1e30f) && !r14::pose_finite(NAN) && !r14::pose_finite(INFINITY) && !r14::pose_finite(-INFINITY),"pose_finite");
 require(r14::cue_finite(3.0f) && !r14::cue_finite(NAN) && !r14::cue_finite(-INFINITY),"cue_finite");
 Bench b(4,0.117f);uint32_t n=0;
 for(int i=0;i<70;++i)b.slot(true,++n,&lap[3000*6]);
 for(int k=1;k<=300;++k)b.slot(true,++n,&lap[size_t(3000+k)*6]);
 require(b.s.eng==PoseStage::RUN && b.s.jumps==0,"setup: not in RUN");
 float was[6];std::memcpy(was,b.s.u,sizeof(was));
 for(int i=0;i<6;++i)b.in.from[i]=b.s.u[i];
 b.in.in[2]=NAN;b.in.t0=b.now;b.in.dur=10000;++b.in.seq;
 b.slot(false,0,nullptr);
 // Build 41 (was: RAMP_OUT): a refused jump holds.
 require(b.s.jumps==1 && b.s.eng==PoseStage::HOLD,"a pose that is not finite was not refused as a jump");
 for(int i=0;i<6;++i)require(r14::pose_finite(b.s.u[i]) && r14::pose_finite(float(b.s.want[i])),"a value that is not finite entered the pose chain");
 require(b.s.u[2]==was[2],"the value that is not finite changed the stage's pose on its axis");}


// ---- Build 26d: tilt coordination of COM:TILT (R14CueStage.h TiltTune) ----
static r14::TiltTune tilt_of(float ks,float kw,float lp=0.5f,float rate=3.0f,float mx=8.0f,float hp=0.0f){
 r14::TiltTune t;t.on=true;t.k_surge=ks;t.k_sway=kw;t.lp_hz=lp;t.rate_dps=rate;t.max_deg=mx;t.hp_hz=hp;return t;}
static CueTune tilt_tune(int preset,const r14::TiltTune& tt,float gain=1.0f){CueTune t=tune_of(preset,gain);t.tilt=tt;return t;}
// Frames of a held input after zeros; returns the cue stage after `hold` frames of x.
static void run_hold(CueStage& c,const float x[6],int zeros,int hold,std::vector<float>* roll=nullptr,std::vector<float>* pitch=nullptr){
 const float z[6]={0,0,0,0,0,0};float pose[6];uint32_t n=0;
 for(int k=0;k<zeros;++k)require(c.feed(++n,z,int64_t(n)*10000,pose),"feed zeros");
 for(int k=0;k<hold;++k){require(c.feed(++n,x,int64_t(n)*10000,pose),"feed hold");
  if(roll)roll->push_back(pose[3]*57.29578f);if(pitch)pitch->push_back(pose[4]*57.29578f);}}

// 15. Off (the default) is bit for bit the chain of build 26c: the preset's tilt stays.
static void tilt_off_is_unchanged(){
 for(int p=0;p<5;++p){
  CueStage a,b;CueTune ta=tune_of(p,0.8f);CueTune tb=ta;tb.tilt=tilt_of(0.3f,0.3f);tb.tilt.on=false;
  a.start(ta,scale,100);b.start(tb,scale,100);
  require(a.mca.tilt.enabled==b.mca.tilt.enabled,"tilt off changed the preset's tilt");
  float pa[6],pb[6];
  for(uint32_t n=1;n<=3000;++n){a.feed(n,&lap[size_t(n)*6],0,pa);b.feed(n,&lap[size_t(n)*6],0,pb);
   require(!std::memcmp(pa,pb,sizeof(pa)),"tilt off: pose differs from the unchanged chain");}}
 CueTune d;require(!d.tilt.on,"default tilt is off");}

// 16. On: the preset's tilt is replaced; the six other cue outputs are those of the preset with
// its tilt off (only roll and pitch get the new term).
static void tilt_on_replaces_preset_tilt(){
 for(int p=1;p<5;++p){
  CueStage a,b;a.start(tilt_tune(p,tilt_of(0.0f,0.0f)),scale,100);
  b.start(tune_of(p,1.0f),scale,100);b.mca.tilt.enabled=0;
  require(a.mca.tilt.enabled==0,"COM:TILT on did not switch the preset's tilt off");
  float pa[6],pb[6];
  for(uint32_t n=1;n<=3000;++n){a.feed(n,&lap[size_t(n)*6],0,pa);b.feed(n,&lap[size_t(n)*6],0,pb);
   require(!std::memcmp(pa,pb,sizeof(pa)),"k 0: pose differs from the preset with its tilt off");}}}

// 17. Signs and size, preset off with gain 0 (only the tilt moves the pose), lp 0.5 Hz,
// rate 3 deg/s, max 8 deg, no washout, LFS full scale (-1.5 / +1.0 G surge, 1.5 G sway).
//   accelerating (surge +)  -> pitch + = nose up      braking (surge -) -> pitch - = nose down
//   right turn (sway +)     -> roll - = left side down    left turn (sway -) -> roll + = right side down
static void tilt_signs_and_size(){
 struct C{float surge,sway;float want_pitch,want_roll;const char* what;};
 const float k=0.2f;
 // 40 % surge = 0.4 G forward; -40 % = 0.6 G braking; 30 % sway = 0.45 G (all below max_deg).
 const C cases[]={{40,0,float(std::asin(k*0.4)*57.29578),0,"accelerating: nose up"},
                  {-40,0,-float(std::asin(k*0.6)*57.29578),0,"braking: nose down"},
                  {0,30,0,-float(std::asin(k*0.45)*57.29578),"right turn: left side down"},
                  {0,-30,0,float(std::asin(k*0.45)*57.29578),"left turn: right side down"}};
 for(const C& cs:cases){
  CueStage c;c.start(tilt_tune(0,tilt_of(k,k),0.0f),scale,100);
  const float x[6]={cs.surge,cs.sway,0,0,0,0};std::vector<float> roll,pitch;
  run_hold(c,x,50,1500,&roll,&pitch);
  const float pe=pitch.back(),re=roll.back();
  require(std::fabs(pe-cs.want_pitch)<0.002f && std::fabs(re-cs.want_roll)<0.002f,std::string("steady tilt wrong: ")+cs.what);
  // The physical-sense readback: pitch + nose up; roll + left side down = -pose roll.
  require(std::fabs(c.tilt_deg[0]-pe)<1e-4f && std::fabs(c.tilt_deg[1]+re)<1e-4f,"tilt_deg readback");
  // Monotone approach from 0, never past the end value.
  for(size_t i=1;i<pitch.size();++i){
   require((cs.want_pitch>=0?pitch[i]>=pitch[i-1]-1e-6f && pitch[i]<=cs.want_pitch+1e-4f:pitch[i]<=pitch[i-1]+1e-6f && pitch[i]>=cs.want_pitch-1e-4f),"pitch overshoot");
   require((cs.want_roll>=0?roll[i]>=roll[i-1]-1e-6f && roll[i]<=cs.want_roll+1e-4f:roll[i]<=roll[i-1]+1e-6f && roll[i]>=cs.want_roll-1e-4f),"roll overshoot");}
  std::printf("  tilt_signs_and_size %-28s steady pitch %+.3f deg roll %+.3f deg (pose; roll + = right side down)\n",cs.what,double(pe),double(re));}
 // k < 0 turns a channel round (a seat facing the other way).
 CueStage c;c.start(tilt_tune(0,tilt_of(-k,-k),0.0f),scale,100);
 const float x[6]={40,50,0,0,0,0};std::vector<float> roll,pitch;run_hold(c,x,10,1500,&roll,&pitch);
 require(pitch.back()<0 && roll.back()>0,"negative k did not turn the tilt round");}

// 18. Rate limit and largest angle: no frame moves the tilt more than rate/hz, the angle never
// passes max_deg, also on a full-scale step and on the real lap.
static void tilt_rate_and_max(){
 const float rates[]={1.0f,3.0f,10.0f,30.0f};
 for(float r:rates){
  CueStage c;c.start(tilt_tune(0,tilt_of(1.0f,1.0f,0.0f,r,6.0f),0.0f),scale,100);
  const float x[6]={-100,100,0,0,0,0};std::vector<float> roll,pitch;run_hold(c,x,10,2000,&roll,&pitch);
  float worst=0,top=0;
  for(size_t i=1;i<roll.size();++i){worst=std::max(worst,std::max(std::fabs(roll[i]-roll[i-1]),std::fabs(pitch[i]-pitch[i-1])));
   top=std::max(top,std::max(std::fabs(roll[i]),std::fabs(pitch[i])));}
  require(worst<=r/100.0f+1e-4f,"tilt rate above the limit");
  require(top<=6.0f+1e-3f && std::fabs(pitch.back()+6.0f)<1e-3f && std::fabs(roll.back()+6.0f)<1e-3f,"tilt not held at max_deg");
  std::printf("  tilt_rate_and_max rate %4.1f deg/s: largest step %.4f deg/frame, top %.3f deg\n",double(r),double(worst),double(top));}
 // Real lap, preset 2, onset and tilt together: tilt steps bounded by the rate limit.
 CueStage c;c.start(tilt_tune(2,tilt_of(0.25f,0.25f,0.5f,3.0f,8.0f),0.45f),scale,100);float pose[6];
 float prev[2]={0,0},worst=0,top=0;
 for(uint32_t n=1;n<lap_frames();++n){require(c.feed(n,&lap[size_t(n)*6],0,pose),"lap feed");
  for(int j=0;j<2;++j){if(n>1)worst=std::max(worst,std::fabs(c.tilt_deg[j]-prev[j]));top=std::max(top,std::fabs(c.tilt_deg[j]));prev[j]=c.tilt_deg[j];}}
 require(worst<=0.03f+1e-4f && top<=8.0f+1e-3f,"lap: tilt rate or angle above the limit");
 std::printf("  tilt_rate_and_max lap preset 2: largest tilt step %.4f deg/frame (limit 0.03), largest tilt %.3f deg\n",double(worst),double(top));}

// 19. Washout (hp on) returns a held tilt to 0; held (hp 0) keeps it.
static void tilt_washout(){
 const float x[6]={0,40,0,0,0,0};
 CueStage held,wash;held.start(tilt_tune(0,tilt_of(0.2f,0.2f,0.5f,0.0f),0.0f),scale,100);
 wash.start(tilt_tune(0,tilt_of(0.2f,0.2f,0.5f,0.0f,8.0f,0.1f),0.0f),scale,100);
 run_hold(held,x,10,6000);run_hold(wash,x,10,6000);
 const float want=float(std::asin(0.2*0.6)*57.29578);
 require(std::fabs(held.tilt_deg[1]-want)<0.002f,"held tilt did not stay");
 require(std::fabs(wash.tilt_deg[1])<0.05f*want,"washout did not return the tilt");}

// 20. Prime: a constant frame primes the tilt at its steady value, the next frames stay there.
static void tilt_prime_steady(){
 const float x[6]={-30,30,0,0,0,0};
 CueStage c;c.start(tilt_tune(2,tilt_of(0.25f,0.25f)),scale,100);float pose[6],first[6];
 require(c.feed(1,x,0,first),"feed");
 for(uint32_t n=2;n<200;++n){require(c.feed(n,x,0,pose),"feed");
  for(int i=0;i<6;++i)require(std::fabs(pose[i]-first[i])<2e-5f,"primed tilt not steady");}
 require(std::fabs(c.tilt_deg[0]+float(std::asin(0.25*0.45)*57.29578))<0.002f && std::fabs(c.tilt_deg[1]-float(std::asin(0.25*0.45)*57.29578))<0.002f,"primed tilt not at its target");}

// 21. TiltTune bounds (COM:TILT refuses what valid() refuses).
static void tilt_tune_valid(){
 require(tilt_of(0.25f,0.25f).valid() && tilt_of(-1,1,0,0,15,1).valid() && tilt_of(0,0,5,30,0.5f,0.01f).valid(),"valid tilt refused");
 require(!tilt_of(1.01f,0).valid() && !tilt_of(0,-1.01f).valid() && !tilt_of(NAN,0).valid(),"k bound");
 require(!tilt_of(0,0,0.05f).valid() && !tilt_of(0,0,5.1f).valid(),"lp bound");
 require(!tilt_of(0,0,0.5f,0.4f).valid() && !tilt_of(0,0,0.5f,30.1f).valid(),"rate bound");
 require(!tilt_of(0,0,0.5f,3,0.4f).valid() && !tilt_of(0,0,0.5f,3,15.1f).valid(),"max bound");
 require(!tilt_of(0,0,0.5f,3,8,0.005f).valid() && !tilt_of(0,0,0.5f,3,8,1.1f).valid(),"hp bound");
 r14::TiltTune f=tilt_of(0.2f,0.2f);f.fs_back_g=0.05f;require(!f.valid(),"fs bound");
 require(tilt_tune(1,tilt_of(0.2f,0.2f)).valid() && !tilt_tune(1,tilt_of(2.0f,0.2f)).valid(),"CueTune takes the tilt bounds");
 r14::TiltTune off;off.k_surge=99;require(off.valid(),"off is always valid");}

// 22. Build 33b (owner msg 109): lim 0 = no soft limit. Valid; the output is the linear output stage past
// the knee (pure heave above 100 % of the scale, so the arm can reach the travel limit); the default lim
// 100 is bit for bit the soft limit as before (the reference: mcaSoftLimit on the same output).
static void soft_off(){
 require(tune_of(0,1.5f,0.0f).valid() && tune_of(2,2.0f,0.0f,0.0f,100).valid(),"lim 0 refused");
 require(!tune_of(0,1.5f,-0.001f).valid() && !tune_of(0,1.5f,0.5f).valid() && !tune_of(0,1.5f,9.99f).valid(),"only 0 or 10..100");
 const float amps[]={10.0f,50.0f,74.6f,80.0f,100.0f};
 for(float amp:amps){
  CueStage off,on;off.start(tune_of(0,1.5f,0.0f),scale,100);on.start(tune_of(0,1.5f,100.0f),scale,100);
  float x[6]={0,0,amp,0,0,0},po[6],pn[6];
  for(int n=1;n<=50;++n){require(off.feed(uint32_t(n),x,int64_t(n)*10000,po) && on.feed(uint32_t(n),x,int64_t(n)*10000,pn),"feed");}
  const float lin=1.5f*amp;
  require(off.soft==0 && std::fabs(off.out_pct[2]-lin)<1e-4f,"lim 0: the output is gain * input past the knee");
  const float ref=mcaSoftLimit(lin,100.0f,CueTune::kKnee);
  require(on.out_pct[2]==ref,"lim 100: the soft limit as before");
  if(lin>80.0f)require(on.soft>0 && on.out_pct[2]<lin && off.out_pct[2]>on.out_pct[2],"knee reached at lim 100 only");
  // heave in mm: linear in the output (the pose bound kLinMax 200 mm still clamps above it)
  const float mm=std::min(lin*0.01f*scale[2],CueTune::kLinMax);
  require(std::fabs(po[2]-mm)<1e-2f*scale[2],"lim 0: heave is the linear output (bounded by kLinMax)");}
 std::printf("  soft_off: heave scale %.1f mm, 74.6 %% x 1.5 -> %.1f mm off vs %.1f mm at lim 100\n",double(scale[2]),
  double(std::min(1.5f*74.6f*0.01f*scale[2],CueTune::kLinMax)),double(mcaSoftLimit(1.5f*74.6f,100.0f,CueTune::kKnee)*0.01f*scale[2]));}

int main(){
 initDefaultStewartConfig(&cfg);cfg.virtual_gear=2.0f;computeStepsPerDegree(&cfg);
 {const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&cfg,home_a);}
 {AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
 std::printf("axis scales at 100 %%: %.3f %.3f %.3f mm, %.3f %.3f %.3f deg\n",double(scale[0]),double(scale[1]),double(scale[2]),double(scale[3]),double(scale[4]),double(scale[5]));
 struct T {const char* name;void(*fn)();};
 const T tests[]={{"prime_steady",prime_steady},{"chain_equals_reference",chain_equals_reference},{"skip_interpolates",skip_interpolates},
  {"prime_triggers",prime_triggers},{"soft_limit",soft_limit},{"mapping",mapping},{"gain_linear",gain_linear},{"tune_valid",tune_valid},
  {"start_clears",start_clears},{"real_lap_all_presets",real_lap_all_presets},{"cue_into_stage",cue_into_stage},
  {"lap_repeated_index",lap_repeated_index},{"prime_inside_run",prime_inside_run},
  {"pose_stage_refuses_not_finite",pose_stage_refuses_not_finite},
  {"tilt_off_is_unchanged",tilt_off_is_unchanged},{"tilt_on_replaces_preset_tilt",tilt_on_replaces_preset_tilt},
  {"tilt_signs_and_size",tilt_signs_and_size},{"tilt_rate_and_max",tilt_rate_and_max},{"tilt_washout",tilt_washout},
  {"tilt_prime_steady",tilt_prime_steady},{"tilt_tune_valid",tilt_tune_valid},{"soft_off",soft_off}};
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
