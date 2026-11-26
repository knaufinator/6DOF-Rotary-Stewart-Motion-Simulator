// Build 36, COM:CUELIVE / COM:CUEENV (R14CueLive.h, the live glide of R14CueStage.h) and the live metrics window
// of LiveGen6 (COM:LIVEM?). Unit tests on a PC:
//   parse_bounds     the grammar of both commands, every field over its bounds, malformed lines refused
//   envelope         every refusal named, inside / outside each bound, an empty envelope, arm-time-only changes
//   identity_35      nothing live = the build 35 cue stage (tests/ref35, 063aab6) bit for bit, every frame; a live
//                    set of the arm's own values changes nothing either
//   gain_glide       the overall gain and the soft limit move at most one step a frame; once at the target the
//                    output is bit for bit that of a run armed at the target (up, down, with tilt)
//   lp_retune        a corner glide: constant input stays put; equals a direct form I filter with switched
//                    coefficients; the output's change per frame stays within that of the filter held at either end
//   no_goal_step     per change (gain, lim, LP, per-axis gain, per-axis LP, tilt) mid-lap: the largest pose change per
//                    frame with the change against the runs armed at either end value
//   fuzz             random live sequences inside the A2 envelope over the lap: finite, inside the pose bounds, and
//                    the pose change per frame bounded as in no_goal_step
//   run_reset        a new start() after live changes is a fresh stage, bit for bit
//   env_store        the envelope store: keys, every bound round trip, a save cut at each write never boots a mix
//   live_window      LiveGen6's window (read and clear) equals the offline maxima; the run's books and every target
//                    are bit for bit the same with and without reads
#include "R14CueLive.h"
#include "R14CueStage.h"
#include "R14StreamM0Model.h"
#include "InverseKinematics.h"
#include "ref35/R14CueStage35.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
using r14::CueAxes;
using r14::CueLiveValues;
using r14::CueStage;
using r14::CueTune;
namespace cl=r14::cuelive;
namespace cueax=r14::cueax;
static int checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}
static float scale[6];
static uint32_t bits(float v){uint32_t u;std::memcpy(&u,&v,4);return u;}

static std::vector<float> lap;
static void load_lap(){
 FILE* f=std::fopen(R14_LAP_FILE,"rb");require(f!=nullptr,std::string("lap file not found: ")+R14_LAP_FILE);
 unsigned char h[64];require(std::fread(h,1,64,f)==64 && !std::memcmp(h,"M6P2",4),"not an M6P2 file");
 uint32_t count;std::memcpy(&count,h+8,4);
 std::vector<float> raw(size_t(count)*6);
 require(std::fread(raw.data(),sizeof(float),raw.size(),f)==raw.size(),"lap truncated");std::fclose(f);
 lap.resize((size_t(count)*2-1)*6);
 for(size_t i=0;i<count;++i)for(int a=0;a<6;++a){
  lap[(2*i)*6+a]=raw[i*6+a];
  if(i+1<count)lap[(2*i+1)*6+a]=0.5f*(raw[i*6+a]+raw[(i+1)*6+a]);}}
static size_t frames(){return lap.size()/6;}

// A tune as COM:CUE / COM:CUEAX / COM:TILT give it (milli / 1000.0f).
struct Arm { int preset=2; int32_t gain=656,lim=100000,lp=4000; bool tilt=false; int32_t k=0; int32_t heave_lp=-1,heave_g=1000; int32_t all_g=1000; };
template<class T> static T tune_as(const Arm& a){
 T t;t.preset=a.preset;t.gain=float(a.gain)/1000.0f;t.lim_pct=a.lim>=100000?100.0f:float(a.lim)/1000.0f;t.in_lp_hz=float(a.lp)/1000.0f;t.hz=100;
 if(a.tilt){t.tilt.on=true;t.tilt.k_surge=float(a.k)/1000.0f;t.tilt.k_sway=float(a.k)/1000.0f;t.tilt.lp_hz=0.5f;t.tilt.rate_dps=3.0f;t.tilt.max_deg=4.0f;}
 for(int i=0;i<6;++i)t.ax.gain_milli[i]=a.all_g;
 t.ax.gain_milli[2]=a.heave_g;t.ax.lp_mhz[2]=a.heave_lp;
 return t;}

// One lap: out_pct and pose bits every frame (a 200 ms gap at frame 3000, an index skip of 3 at 5000), and the
// pose as floats. change(c,k) is called before frame k is fed (a live set).
struct Run { std::vector<uint32_t> out,pose; std::vector<float> posef; };
template<class Stage,class Tune,class F> static Run run_lap(const Tune& t,F change){
 Stage c;c.start(t,scale,100);Run r;
 int64_t tu=0;uint32_t n=0;
 for(size_t k=0;k<frames();++k){
  change(c,k);
  float x[6];std::memcpy(x,&lap[k*6],sizeof(x));
  tu+=k==3000?200000:10000;n+=k==5000?3:1;
  float pose[6];require(c.feed(n,x,tu,pose),"feed");
  for(int i=0;i<6;++i){r.out.push_back(bits(c.out_pct[i]));r.pose.push_back(bits(pose[i]));r.posef.push_back(pose[i]);}}
 return r;}
static Run run36(const Arm& a){return run_lap<CueStage>(tune_as<CueTune>(a),[](CueStage&,size_t){});}
template<class F> static Run run36(const Arm& a,F f){return run_lap<CueStage>(tune_as<CueTune>(a),f);}
static Run run35(const Arm& a){return run_lap<r14b35::CueStage>(tune_as<r14b35::CueTune>(a),[](r14b35::CueStage&,size_t){});}

static cl::Env a2_env(){
 cl::Env e;e.set=true;e.gain_min=0;e.gain_max=656;e.lim_min=60000;e.lim_max=100000;e.tilt_k_max=70;
 for(int i=0;i<6;++i){e.ax_gain_max[i]=1200;e.ax_lp_min[i]=i==2?1500:3000;e.ax_lp_max[i]=i==2?4000:6000;}
 return e;}

static void parse_bounds(){
 cl::Req r;
 require(cl::parse("GAIN 656",r) && r.op==cl::GAIN && r.a==656,"GAIN");
 require(cl::parse("  LIM   60000 ",r) && r.op==cl::LIM && r.a==60000,"LIM spaces");
 require(cl::parse("LP 2000",r) && r.op==cl::LP && r.a==2000,"LP");
 require(cl::parse("LP 0",r) && r.a==0,"LP 0 parses (refused ARM_TIME_ONLY)");
 require(cl::parse("AX heave 1000 2000",r) && r.op==cl::AX && r.axis==2 && r.a==1000 && r.b==2000,"AX by name");
 require(cl::parse("AX 5 0 -1",r) && r.axis==5 && r.a==0 && r.b==-1,"AX by index, keep corner");
 require(cl::parse("TILT -1000 1000",r) && r.op==cl::TILT && r.a==-1000 && r.b==1000,"TILT bounds");
 require(cl::parse("REVERT",r) && r.op==cl::REVERT,"REVERT");
 for(int32_t v=-3;v<=2003;++v)require(cl::parse(("GAIN "+std::to_string(v)).c_str(),r)==(v>=0 && v<=2000),"GAIN "+std::to_string(v));
 for(int32_t v=9997;v<=100003;++v)require(cl::parse(("LIM "+std::to_string(v)).c_str(),r)==(v>=10000 && v<=100000),"LIM "+std::to_string(v));
 for(int32_t v=-3;v<=20003;++v){
  const bool lp=v==0 || (v>=500 && v<=20000);
  require(cl::parse(("LP "+std::to_string(v)).c_str(),r)==lp,"LP "+std::to_string(v));
  require(cl::parse(("AX pitch 1000 "+std::to_string(v)).c_str(),r)==(lp || v==-1),"AX lp "+std::to_string(v));}
 for(int32_t v=-1003;v<=1003;++v){const bool ok=v>=-1000 && v<=1000;
  require(cl::parse(("TILT "+std::to_string(v)+" 0").c_str(),r)==ok && cl::parse(("TILT 0 "+std::to_string(v)).c_str(),r)==ok,"TILT "+std::to_string(v));}
 const char* names[6]={"surge","sway","heave","roll","pitch","yaw"};
 for(int i=0;i<6;++i){require(cl::parse((std::string("AX ")+names[i]+" 1 500").c_str(),r) && r.axis==i,"axis name");
  require(cl::parse(("AX "+std::to_string(i)+" 2000 20000").c_str(),r) && r.axis==i,"axis index");}
 const char* bad[]={"","GAIN","GAIN 1 2","GAIN x","GAIN 5x","gain 500","GAINS 500","LIM","LIM 50000 1","LP","LP 2.5","AX","AX heave","AX heave 1000",
  "AX heave 1000 2000 1","AX 6 1000 -1","AX Heave 1000 -1","AX heave 2001 -1","AX heave -1 -1","AX heave 1000 -2","AX heave 1000 499",
  "TILT","TILT 1","TILT 1 2 3","TILT 1001 0","REVERT 1","REVERTX","SAVE","OFF","GAIN 1234567890","GAIN --5","GAIN -","LP 20001","TILT 0 -1001"};
 for(const char* q:bad)require(!cl::parse(q,r),std::string("taken: '")+q+"'");
 // COM:CUEENV
 cl::EnvReq e;
 require(cl::parse_env("GAIN 0 656",e) && e.op==cl::E_GAIN && e.v[0]==0 && e.v[1]==656,"ENV GAIN");
 require(cl::parse_env("LIM 60000 100000",e) && e.op==cl::E_LIM,"ENV LIM");
 require(cl::parse_env("LIM 0 0",e),"ENV LIM closed");
 require(cl::parse_env("AX heave 1200 1500 4000",e) && e.op==cl::E_AX && e.axis==2 && e.v[0]==1200 && e.v[1]==1500 && e.v[2]==4000,"ENV AX");
 require(cl::parse_env("AX 0 0 0 0",e),"ENV AX closed");
 require(cl::parse_env("TILT 70",e) && e.op==cl::E_TILT && e.v[0]==70,"ENV TILT");
 require(cl::parse_env("OFF",e) && e.op==cl::E_OFF && cl::parse_env("SAVE",e) && e.op==cl::E_SAVE,"ENV OFF / SAVE");
 const char* ebad[]={"","GAIN 656","GAIN 657 656","GAIN -1 5","GAIN 0 2001","LIM 9999 100000","LIM 60000 100001","LIM 70000 60000","LIM 0 60000",
  "AX heave 1200 1500","AX heave 2001 1500 4000","AX heave 1000 499 4000","AX heave 1000 4000 1500","AX heave 1000 0 4000","AX heave 1000 1500 20001",
  "AX 6 1000 1500 4000","TILT","TILT 1001","TILT -1","OFF 1","SAVE 1","save"};
 for(const char* q:ebad)require(!cl::parse_env(q,e),std::string("env taken: '")+q+"'");
 // The first field written opens a set envelope with every other field closed; OFF empties it.
 cl::Env env;require(cl::parse_env("GAIN 0 656",e) && cl::apply_env(env,e) && env.set && env.gain_max==656 && env.lim_max==0 && env.ax_gain_max[2]==0 && env.tilt_k_max==0,"first field");
 require(cl::parse_env("OFF",e) && cl::apply_env(env,e) && !env.set,"OFF");}

static void envelope(){
 const cl::Env env=a2_env();
 Arm A;A.gain=86;A.lp=4000;A.tilt=true;A.k=0;A.heave_lp=2000;
 const cl::Arm arm=cl::arm_of(tune_as<CueTune>(A));
 require(arm.v.gain_milli==86 && arm.v.ax_lp_mhz[2]==2000 && arm.v.ax_lp_mhz[0]==4000 && arm.follow[0] && !arm.follow[2] && arm.tilt_live && arm.lim_on,"arm values");
 const cl::Want w0=cl::want_of(arm);cl::Want w;cl::Req r;
 auto why=[&](const char* line)->std::string{require(cl::parse(line,r),std::string("parse ")+line);const char* y=cl::refusal(env,arm,w0,r,w);return y?y:"";};
 require(why("GAIN 656")=="" && w.v.gain_milli==656,"gain at max");
 require(why("GAIN 657")=="ENV_GAIN" && why("GAIN 0")=="","gain bounds");
 require(why("LIM 60000")=="" && why("LIM 59999")=="ENV_LIM" && why("LIM 100000")=="","lim bounds");
 require(why("LP 3000")=="" && w.v.ax_lp_mhz[0]==3000 && w.v.ax_lp_mhz[2]==2000 && w.v.in_lp_mhz==3000,"LP moves the followers only");
 require(why("LP 2999")=="ENV_AX_LP" && why("LP 6001")=="ENV_AX_LP" && why("LP 0")=="ARM_TIME_ONLY","LP bounds");
 require(why("AX heave 1200 1500")=="" && w.v.ax_gain_milli[2]==1200 && w.v.ax_lp_mhz[2]==1500,"AX at the bounds");
 require(why("AX heave 1201 -1")=="ENV_AX_GAIN" && why("AX heave 1000 1499")=="ENV_AX_LP" && why("AX heave 1000 4001")=="ENV_AX_LP" && why("AX heave 1000 0")=="ARM_TIME_ONLY","AX bounds");
 require(why("AX surge 500 -1")=="" && w.v.ax_lp_mhz[0]==4000 && w.follow[0],"AX keep corner, still follows");
 require(why("AX surge 1000 5000")=="" && !w.follow[0],"AX own corner: no longer follows");
 {cl::Want x;require(cl::parse("AX surge 1000 5000",r) && !cl::refusal(env,arm,w0,r,x),"own corner");
  require(cl::parse("LP 3500",r) && !cl::refusal(env,arm,x,r,w) && w.v.ax_lp_mhz[0]==5000 && w.v.ax_lp_mhz[1]==3500,"LP leaves an own corner");}
 require(why("TILT 70 -70")=="" && w.v.k_surge_milli==70 && w.v.k_sway_milli==-70,"tilt at the bound");
 require(why("TILT 71 0")=="ENV_TILT" && why("TILT 0 -71")=="ENV_TILT","tilt bounds");
 require(why("REVERT")=="" && w.v==arm.v,"REVERT");
 // An empty envelope refuses all but REVERT; a set envelope with a field never written refuses that field.
 {cl::Env none;cl::Want x;
  for(const char* l:{"GAIN 86","LIM 100000","LP 4000","AX heave 1000 -1","TILT 0 0"}){require(cl::parse(l,r),"p");require(std::string(cl::refusal(none,arm,w0,r,x)?cl::refusal(none,arm,w0,r,x):"")=="NO_ENVELOPE",std::string("empty envelope took ")+l);}
  require(cl::parse("REVERT",r) && !cl::refusal(none,arm,w0,r,x),"REVERT with no envelope");
  cl::EnvReq q;cl::Env one;require(cl::parse_env("GAIN 0 656",q) && cl::apply_env(one,q),"one field");
  require(cl::parse("GAIN 600",r) && !cl::refusal(one,arm,w0,r,x),"the field written");
  require(cl::parse("LIM 90000",r) && std::string(cl::refusal(one,arm,w0,r,x))=="ENV_LIM","closed lim");
  require(cl::parse("AX heave 900 -1",r) && std::string(cl::refusal(one,arm,w0,r,x))=="ENV_AX_GAIN","closed axis gain");
  require(cl::parse("AX heave 0 -1",r) && !cl::refusal(one,arm,w0,r,x),"axis gain 0 inside a closed max 0");
  require(cl::parse("LP 4000",r) && std::string(cl::refusal(one,arm,w0,r,x))=="ENV_AX_LP","closed lp");
  require(cl::parse("TILT 1 0",r) && std::string(cl::refusal(one,arm,w0,r,x))=="ENV_TILT","closed tilt");}
 // Arm-time only: lim 0 at the arm, LP with no input filter at the arm, tilt off or rate 0, an axis not filtered.
 {Arm B=A;B.lim=0;B.lp=0;B.tilt=false;B.heave_lp=-1;const cl::Arm b=cl::arm_of(tune_as<CueTune>(B));const cl::Want bw=cl::want_of(b);cl::Want x;
  for(const char* l:{"LIM 90000","LP 4000","AX heave 1000 3000","TILT 10 10"}){require(cl::parse(l,r),"p");const char* y=cl::refusal(env,b,bw,r,x);require(y && std::string(y)=="ARM_TIME_ONLY",std::string("arm-time only taken: ")+l);}
  require(cl::parse("AX heave 900 -1",r) && !cl::refusal(env,b,bw,r,x),"gain on an unfiltered axis");
  Arm C=A;C.tilt=true;CueTune ct=tune_as<CueTune>(C);ct.tilt.rate_dps=0;const cl::Arm c=cl::arm_of(ct);
  require(cl::parse("TILT 10 10",r) && std::string(cl::refusal(env,c,cl::want_of(c),r,x))=="ARM_TIME_ONLY","tilt with no rate limit");}
 // The arm need not be inside the envelope (A0 at 86 armed, gain_min 100): the change must.
 {cl::Env e2=env;e2.gain_min=100;cl::Want x;require(cl::parse("GAIN 99",r) && std::string(cl::refusal(e2,arm,w0,r,x))=="ENV_GAIN" && cl::parse("GAIN 100",r) && !cl::refusal(e2,arm,w0,r,x),"gain_min");}}

// Nothing live = build 35, every frame, bit for bit; a live set of the arm's own values changes nothing.
static void identity_35(){
 int runs=0;
 for(int p:{0,2,4})for(int tilt=0;tilt<2;++tilt)for(int32_t lp:{0,4000})for(int32_t hl:{-1,2000}){
  if(lp==0 && hl!=-1)continue;
  Arm a;a.preset=p;a.tilt=tilt!=0;a.k=50;a.lp=lp;a.heave_lp=hl;a.gain=p==0?1000:656;
  const Run x=run35(a),y=run36(a);
  require(x.out==y.out && x.pose==y.pose,"build 36 with nothing live differs from 35: preset "+std::to_string(p)+" tilt "+std::to_string(tilt));
  const Run z=run36(a,[&](CueStage& c,size_t k){if(k==100)c.live_set(c.live_arm);});
  require(x.out==z.out && x.pose==z.pose,"a live set of the arm's values changed the output");
  ++runs;}
 Arm l0;l0.lim=0;require(run35(l0).pose==run36(l0).pose,"lim 0");
 std::printf("  identity_35: %d tunes x %zu frames bit for bit (and with a live set of the arm's own values)\n",runs,frames());}

static void gain_glide(){
 for(int tilt=0;tilt<2;++tilt)for(int dir=0;dir<2;++dir){
  Arm lo;lo.gain=86;lo.tilt=tilt!=0;lo.k=50;Arm hi=lo;hi.gain=656;
  const Arm from=dir?hi:lo,to=dir?lo:hi;
  const size_t at=2000;CueLiveValues tgt;float prev=0;bool have=false;size_t done_at=0;int glide=0;
  const Run g=run36(from,[&](CueStage& c,size_t k){
   if(k==at){tgt=c.live_arm;tgt.gain_milli=to.gain;c.live_set(tgt);}
   if(k>at){const float d=std::fabs(c.mca.intensity-prev);require(d<=0.0025f+1e-6f,"gain moved more than a step");if(d>0)++glide;}
   if(!done_at && k>at && c.mca.intensity==float(to.gain)/1000.0f)done_at=k;
   prev=c.mca.intensity;have=true;});
  (void)have;
  require(done_at>at,"the glide never ended");
  const Run t=run36(to);
  // The step of frame done_at-1 set the snapped value: from that frame's output on, the run armed at the target.
  for(size_t k=(done_at-1)*6;k<t.out.size();++k)require(g.out[k]==t.out[k] && g.pose[k]==t.pose[k],"after the glide not the run armed at the target, frame "+std::to_string(k/6));
  const int want=int((656-86)/2.5);
  require(glide>=want-2 && glide<=want+2,"glide frames "+std::to_string(glide));
  if(!tilt)std::printf("  gain_glide %s: %d frames (%.2f s at 100 Hz), bit for bit the run armed at %d from frame %zu\n",dir?"656->86":"86->656",glide,glide/100.0,to.gain,done_at-1);}
 // Soft limit 100 -> 60 %, then the run armed at 60 % bit for bit.
 {Arm a;a.gain=1000;Arm b=a;b.lim=60000;size_t done_at=0;
  const Run g=run36(a,[&](CueStage& c,size_t k){if(k==1500){CueLiveValues v=c.live_arm;v.lim_mpct=60000;c.live_set(v);}
   if(!done_at && k>1500 && c.tune.lim_pct==60.0f)done_at=k;});
  require(done_at,"lim glide never ended");const Run t=run36(b);
  for(size_t k=(done_at-1)*6;k<t.out.size();++k)require(g.out[k]==t.out[k],"after the lim glide not the run armed at 60 %");
  std::printf("  lim glide 100->60 %%: %zu frames, then bit for bit the run armed at 60 %%\n",done_at-1-1500);}}

// Direct form I with the given coefficients each frame (the reference of a switched filter).
struct Df1 { float x1=0,x2=0,y1=0,y2=0; float step(const BiquadFilter& c,float x){const float y=c.b0*x+c.b1*x1+c.b2*x2-c.a1*y1-c.a2*y2;x2=x1;x1=x;y2=y1;y1=y;return y;} };
static int64_t glide_log_ref(int64_t now,int32_t t){const int64_t g=int64_t(t)*1000;if(now==g)return now;
 if(now<g){const int64_t n=now+now*6956/1000000;return n>=g?g:n;}const int64_t n=now-now*6956/(1000000+6956);return n<=g?g:n;}
static void lp_retune(){
 // a. A constant input through 4 -> 2 -> 20 Hz (preset off, gain 1, no soft limit: out = the filter's output).
 {Arm a;a.preset=0;a.gain=1000;a.lim=0;a.lp=4000;CueStage c;c.start(tune_as<CueTune>(a),scale,100);
  const float x[6]={12.5f,-30.0f,47.0f,5.0f,-6.0f,70.0f};float p[6];double worst=0;
  for(uint32_t n=1;n<1500;++n){
   if(n==50){CueLiveValues v=c.live_arm;for(int i=0;i<6;++i)v.ax_lp_mhz[i]=2000;c.live_set(v);}
   if(n==400){CueLiveValues v=c.live_arm;for(int i=0;i<6;++i)v.ax_lp_mhz[i]=20000;c.live_set(v);}
   require(c.feed(n,x,int64_t(n)*10000,p),"feed");
   for(int i=0;i<6;++i)worst=std::max(worst,std::fabs(double(c.out_pct[i])-x[i])/std::fabs(double(x[i])));}
  // The float coefficients' own DC error: a filter held at a corner on the way (1.5 .. 20 Hz) with this input for ever.
  double held=0;
  for(float fc:{1.5f,2.0f,2.5f,3.0f,4.0f,8.0f,20.0f}){BiquadFilter f;biquadSetLowpass(&f,fc,100.0f,0.707f);
   for(int i=0;i<6;++i){f.z1=x[i]-f.b0*x[i];f.z2=f.b2*x[i]-f.a2*x[i];float y=0;for(int n=0;n<2000;++n)y=biquadProcess(&f,x[i]);held=std::max(held,std::fabs(double(y)-x[i])/std::fabs(double(x[i])));}}
  require(worst<=3*held+1e-6,"constant input moved by "+std::to_string(worst)+" (held filters' own DC error "+std::to_string(held)+")");
  require(c.live_now().ax_lp_mhz[0]==20000 && !c.live_slewing(),"corner did not reach 20 Hz");
  std::printf("  lp_retune constant input 4->2->20 Hz: worst relative error %.3g (held float filters' own DC error up to %.3g)\n",worst,held);}
 // b. The lap's heave (preset off): heave 4 -> 2 Hz at frame 2000. Against a DF1 with the same switched
 //    coefficients, and the change per frame against the filter held at 4 Hz and at 2 Hz.
 {Arm a;a.preset=0;a.gain=1000;a.lim=0;a.lp=0;a.heave_lp=4000;
  BiquadFilter cf;biquadSetLowpass(&cf,4.0f,100.0f,0.707f);Df1 ref;int64_t now_u=4000000;double dev=0,rng=0;
  std::vector<float> yg;
  CueStage c;c.start(tune_as<CueTune>(a),scale,100);
  for(size_t k=0;k<8000 && k<frames();++k){
   if(k==2000){CueLiveValues v=c.live_arm;v.ax_lp_mhz[2]=2000;c.live_set(v);}
   if(k>=2000 && now_u!=2000000){now_u=glide_log_ref(now_u,2000);biquadSetLowpass(&cf,now_u==2000000?2.0f:float(int32_t(now_u))/1000000.0f,100.0f,0.707f);}
   float x[6],p[6];std::memcpy(x,&lap[k*6],sizeof(x));
   require(c.feed(uint32_t(k+1),x,int64_t(k+1)*10000,p),"feed");
   const float r=k==0?(ref.x1=ref.x2=ref.y1=ref.y2=x[2],x[2]):ref.step(cf,x[2]);
   dev=std::max(dev,std::fabs(double(c.out_pct[2])-r));rng=std::max(rng,std::fabs(double(r)));yg.push_back(c.out_pct[2]);}
  require(dev<=1e-4*std::max(1.0,rng),"the retuned filter is not the switched DF1: "+std::to_string(dev));
  auto held=[&](float fc){InputFilterConfig f;initInputFilter(&f,100.0f);biquadSetLowpass(&f.axes[2].lp,fc,100.0f,0.707f);
   float y=0;std::vector<float> o;f.axes[2].lp.z1=lap[2]-f.axes[2].lp.b0*lap[2];f.axes[2].lp.z2=f.axes[2].lp.b2*lap[2]-f.axes[2].lp.a2*lap[2];
   for(size_t k=0;k<yg.size();++k){y=biquadProcess(&f.axes[2].lp,lap[k*6+2]);o.push_back(y);}return o;};
  const std::vector<float> h4=held(4.0f),h2=held(2.0f);double dg=0,dh=0;
  for(size_t k=2001;k<2200;++k){dg=std::max(dg,double(std::fabs(yg[k]-yg[k-1])));dh=std::max({dh,double(std::fabs(h4[k]-h4[k-1])),double(std::fabs(h2[k]-h2[k-1]))});}
  require(dg<=dh*1.05+1e-6,"the glide's output moved more per frame ("+std::to_string(dg)+") than the held filters ("+std::to_string(dh)+")");
  std::printf("  lp_retune heave 4->2 Hz on the lap: DF1 deviation %.3g (range %.1f); per-frame change during the glide %.4f vs held filters %.4f\n",dev,rng,dg,dh);}}

// The largest per-frame pose change (mm for x y z, rad for the angles, by axis) over the lap, skipping the frames
// next to the gap (3000) and the skip (5000).
static void dpose(const Run& r,double m[6],size_t k0=1,size_t k1=SIZE_MAX){
 for(int i=0;i<6;++i)m[i]=0;
 for(size_t k=std::max<size_t>(k0,1);k<r.posef.size()/6 && k<k1;++k){if(k==3000 || k==5000 || k==3001)continue;
  for(int i=0;i<6;++i)m[i]=std::max(m[i],double(std::fabs(r.posef[k*6+i]-r.posef[(k-1)*6+i])));}}
static double max_pose(const Run& r,int i,size_t k0=0,size_t k1=SIZE_MAX){double m=0;for(size_t k=k0;k<r.posef.size()/6 && k<k1;++k)m=std::max(m,double(std::fabs(r.posef[k*6+i])));return m;}
static void no_goal_step(){
 struct Ch{const char* name;Arm a,b;std::function<void(CueLiveValues&)> f;double allow_gain;bool tilt_rate=false;};
 Arm base;base.gain=656;base.tilt=true;base.k=0;base.lim=100000;
 Arm g86=base;g86.gain=86;Arm l60=base;l60.lim=60000;Arm lp3=base;lp3.lp=3000;Arm hh=base;hh.heave_lp=2000;Arm hg=base;hg.heave_g=600;Arm tk=base;tk.k=70;
 std::vector<Ch> ch={
  {"gain 86->656",g86,base,[](CueLiveValues& v){v.gain_milli=656;},0.0025},
  {"gain 656->86",base,g86,[](CueLiveValues& v){v.gain_milli=86;},0.0025},
  {"lim 100->60",base,l60,[](CueLiveValues& v){v.lim_mpct=60000;},0},
  {"LP all 4->3 Hz",base,lp3,[](CueLiveValues& v){for(int i=0;i<6;++i)v.ax_lp_mhz[i]=3000;v.in_lp_mhz=3000;},0},
  {"heave LP 4->2 Hz",base,hh,[](CueLiveValues& v){v.ax_lp_mhz[2]=2000;},0},
  {"heave gain 1000->600",base,hg,[](CueLiveValues& v){v.ax_gain_milli[2]=600;},0},
  {"tilt k 0->70",base,tk,[](CueLiveValues& v){v.k_surge_milli=70;v.k_sway_milli=70;},0,true}};
 for(const Ch& c:ch){
  for(size_t at:{size_t(1200),size_t(2600),size_t(4400)}){
   const Run w=run36(c.a,[&](CueStage& s,size_t k){if(k==at){CueLiveValues v=s.live_arm;c.f(v);s.live_set(v);}});
   const Run ra=run36(c.a),rb=run36(c.b);
   // The whole lap, and the 4 s from the change on (the glide and what follows it), against the armed runs over the same frames.
   for(int part=0;part<2;++part){
    const size_t k0=part?at:1,k1=part?at+400:SIZE_MAX;
    double mw[6],ma[6],mb[6];dpose(w,mw,k0,k1);dpose(ra,ma,k0,k1);dpose(rb,mb,k0,k1);
    double worst=0;
    for(int i=0;i<6;++i){
     // A gain glide adds at most one step x |washout output| a frame: step / gain_hi x the largest pose of the run at gain_hi.
     double allow=c.allow_gain>0?c.allow_gain/0.656*max_pose(c.a.gain>c.b.gain?ra:rb,i,k0,k1):0;
     // A tilt k change moves the tilt angle through its rate limit (rate_dps 3 at 100 Hz: 0.03 deg a frame) on top of
     // the motion; the runs armed at either k have their tilt already settled there.
     if(c.tilt_rate && (i==3 || i==4))allow+=3.0/100.0*0.017453292519943295;
     const double ref=std::max(ma[i],mb[i]);
     worst=std::max(worst,(mw[i]-allow)/std::max(ref,1e-9));
     require(mw[i]<=ref*1.02+allow+1e-6,std::string(c.name)+" at frame "+std::to_string(at)+(part?" (4 s after)":" (lap)")+": axis "+std::to_string(i)+" pose step "+std::to_string(mw[i])+" over the armed runs' "+std::to_string(ref));}
    if(part)std::printf("  no_goal_step %-22s at frame %4zu: largest pose step per frame in the 4 s after / the armed runs' largest there: %.4f\n",c.name,at,worst);}}}}

static void fuzz(){
 std::mt19937 rng(36);const cl::Env env=a2_env();
 Arm base;base.gain=86;base.tilt=true;base.k=0;base.heave_lp=2000;
 Arm top=base;top.gain=656;top.lp=6000;top.heave_lp=4000;top.k=70;for(int i=0;i<1;++i){}
 Arm bot=base;bot.gain=0;bot.lp=3000;bot.heave_lp=1500;bot.lim=60000;
 double ref[6],m1[6],m2[6];dpose(run36(top),m1);dpose(run36(bot),m2);
 Arm top12=top;top12.heave_g=1200;top12.all_g=1200;double m3[6];dpose(run36(top12),m3);
 for(int i=0;i<6;++i)ref[i]=std::max({m1[i],m2[i],m3[i]});
 const Run topr=run36(top12);
 const cl::Arm arm=cl::arm_of(tune_as<CueTune>(base));
 const char* ax[6]={"surge","sway","heave","roll","pitch","yaw"};
 double worst=0;int seqs=0,changes=0,refused=0;
 for(int s=0;s<200;++s){
  std::vector<std::pair<size_t,std::string>> ev;const int n=1+int(rng()%6);
  for(int j=0;j<n;++j){
   const size_t at=size_t(rng()%frames());std::string l;
   switch(rng()%6){
    case 0:l="GAIN "+std::to_string(rng()%700);break;
    case 1:l="LIM "+std::to_string(55000+rng()%45001);break;
    case 2:l="LP "+std::to_string(2900+rng()%3200);break;
    case 3:{const int a=int(rng()%6);l=std::string("AX ")+ax[a]+" "+std::to_string(rng()%1300)+" "+(rng()%3?std::to_string((a==2?1400:2900)+rng()%3200):std::string("-1"));break;}
    case 4:l="TILT "+std::to_string(int(rng()%150)-75)+" "+std::to_string(int(rng()%150)-75);break;
    default:l="REVERT";}
   ev.push_back({at,l});}
  cl::Want w=cl::want_of(arm);
  const Run r=run36(base,[&](CueStage& c,size_t k){for(auto& e:ev)if(e.first==k){cl::Req q;cl::Want nw;
    require(cl::parse(e.second.c_str(),q),"fuzz parse "+e.second);
    if(cl::refusal(env,arm,w,q,nw)){++refused;continue;}
    w=nw;c.live_set(nw.v);++changes;
    // never outside the envelope: every target taken is inside it
    require(nw.v.gain_milli<=env.gain_max && std::abs(nw.v.k_surge_milli)<=env.tilt_k_max,"target outside the envelope");}});
  double m[6];dpose(r,m);
  for(int i=0;i<6;++i){
   const double allow=0.0025/0.656*max_pose(topr,i);
   worst=std::max(worst,(m[i]-allow)/ref[i]);
   require(m[i]<=ref[i]*1.25+allow+1e-6,"fuzz sequence "+std::to_string(s)+" axis "+std::to_string(i)+": pose step "+std::to_string(m[i])+" over "+std::to_string(ref[i]));}
  for(float v:r.posef)require(std::isfinite(v),"fuzz not finite");
  for(size_t k=0;k<r.posef.size();++k){const int i=int(k%6);require(std::fabs(r.posef[k])<=(i<3?CueTune::kLinMax:CueTune::kAngMax),"outside the pose bounds");}
  ++seqs;}
 std::printf("  fuzz: %d sequences, %d changes taken, %d refused by the envelope; largest pose step per frame / envelope-corner runs' largest: %.4f\n",seqs,changes,refused,worst);}

static void run_reset(){
 Arm a;a.gain=86;a.tilt=true;a.k=0;a.heave_lp=2000;
 const CueTune t=tune_as<CueTune>(a);
 CueStage c;c.start(t,scale,100);
 for(size_t k=0;k<3000;++k){if(k==100){CueLiveValues v=c.live_arm;v.gain_milli=656;v.ax_lp_mhz[2]=3000;v.k_surge_milli=50;v.lim_mpct=70000;c.live_set(v);}
  float x[6],p[6];std::memcpy(x,&lap[k*6],sizeof(x));c.feed(uint32_t(k+1),x,int64_t(k+1)*10000,p);}
 require(c.live_on && c.live_now().gain_milli==656,"live values not in force");
 c.start(t,scale,100);
 require(!c.live_on && c.live_now()==cl::arm_of(t).v && c.live_tgt==c.live_arm,"start() kept live values");
 CueStage f;f.start(t,scale,100);
 for(size_t k=0;k<frames();++k){float x[6],p1[6],p2[6];std::memcpy(x,&lap[k*6],sizeof(x));c.feed(uint32_t(k+1),x,int64_t(k+1)*10000,p1);f.feed(uint32_t(k+1),x,int64_t(k+1)*10000,p2);
  for(int i=0;i<6;++i)require(bits(p1[i])==bits(p2[i]) && bits(c.out_pct[i])==bits(f.out_pct[i]),"the second run is not a fresh stage");}}

static std::map<std::string,int32_t> store;
static int fail_at=-1,writes=0;
static bool get(const char* k,int32_t* v){auto it=store.find(k);if(it==store.end())return false;*v=it->second;return true;}
static bool set(const char* k,int32_t v){if(fail_at>=0 && writes>=fail_at)return false;++writes;store[k]=v;return true;}
static void env_store(){
 std::vector<std::string> ks={cl::kEnvOkKey,cl::kEnvGainKey,cl::kEnvLimKey[0],cl::kEnvLimKey[1],cl::kEnvTiltKey};
 for(int i=0;i<6;++i){ks.push_back(cl::env_ag_key(i));ks.push_back(cl::env_al_key(i));}
 std::vector<std::string> others={"pose_rmax","pose_rmax1","pose_rmax2","pose_rmax3","pose_rmax4","arm_lim_md","input_src","tick_us","drv_gear",cueax::kOkKey};
 for(int i=0;i<6;++i)others.push_back(cueax::key(i));
 for(size_t i=0;i<ks.size();++i){require(ks[i].size()<=15,"key length "+ks[i]);for(size_t j=0;j<i;++j)require(ks[i]!=ks[j],"keys shared "+ks[i]);
  for(const std::string& o:others)require(ks[i]!=o,"key of another setting "+ks[i]);}
 require(!cl::env_ag_key(6) && !cl::env_al_key(-1),"key of no axis");
 for(int32_t lo:{0,1,86,655,656,2000})for(int32_t hi:{0,1,656,1999,2000})if(cl::Env::gain_ok(lo,hi)){int32_t a,b;require(cl::unpack_gain(cl::pack_gain(lo,hi),a,b) && a==lo && b==hi,"gain pack");}
 for(int32_t lo:{0,500,1500,3000,19999,20000})for(int32_t hi:{0,500,4000,6000,20000})if(cl::Env::lp_ok(lo,hi)){int32_t a,b;require(cl::unpack_lp(cl::pack_lp(lo,hi),a,b) && a==lo && b==hi,"lp pack");}
 {int32_t a,b;require(!cl::unpack_lp(cl::pack_lp(499,600),a,b) && !cl::unpack_lp(cl::pack_lp(600,500),a,b) && !cl::unpack_gain(cl::pack_gain(5,4),a,b) && !cl::unpack_gain(-1,a,b),"unpack bounds");}
 {store.clear();cl::Env e;require(cl::env_load(nullptr,e)==cueax::NONE && !e.set,"no store");require(cl::env_load(get,e)==cueax::NONE && !e.set,"empty store");}
 const cl::Env a=a2_env();
 {store.clear();writes=0;fail_at=-1;require(cl::env_save(set,a) && writes==18 && store.at(cl::kEnvOkKey)==1,"save: 18 writes");
  cl::Env b;require(cl::env_load(get,b)==cueax::OK && b==a,"load equals save");
  // every bound of every field
  cl::Env c=a;c.gain_min=2000;c.gain_max=2000;c.lim_min=10000;c.lim_max=10000;c.tilt_k_max=1000;
  for(int i=0;i<6;++i){c.ax_gain_max[i]=i%2?0:2000;c.ax_lp_min[i]=i%3?500:0;c.ax_lp_max[i]=i%3?20000:0;}
  require(cl::env_save(set,c) && cl::env_load(get,b)==cueax::OK && b==c,"bounds round trip");
  cl::Env bad=a;bad.ax_lp_min[2]=499;const auto before=store;require(!cl::env_save(set,bad) && store==before,"invalid envelope written");
  cl::Env none;require(cl::env_save(set,none) && store.at(cl::kEnvOkKey)==cl::kEnvSavedEmpty && cl::env_load(get,b)==cueax::NONE && !b.set,"saved empty");}
 for(int k=0;k<18;++k){
  store.clear();writes=0;fail_at=-1;cl::Env old=a;old.gain_max=500;require(cl::env_save(set,old),"first save");
  writes=0;fail_at=k;require(!cl::env_save(set,a),"cut save said ok");fail_at=-1;
  cl::Env b;const int st=cl::env_load(get,b);
  require(k==0?(st==cueax::OK && b==old):(st==cueax::BAD && !b.set),"cut at write "+std::to_string(k));}
 {store.clear();writes=0;require(cl::env_save(set,a),"save");store["cueenval2"]=cl::pack_lp(400,4000);cl::Env b;require(cl::env_load(get,b)==cueax::BAD && !b.set,"value out of range");
  require(cl::env_save(set,a),"save");store.erase("cueenvt");require(cl::env_load(get,b)==cueax::BAD && !b.set,"key missing");
  require(cl::env_save(set,a),"save");store[cl::kEnvOkKey]=3;require(cl::env_load(get,b)==cueax::BAD && !b.set,"ok 3");}}

// LiveGen6's window: two generators fed the same targets, one read (and cleared) every 37 blocks, one never.
static void live_window(){
 r14m0::LiveParams p;p.limit=83333;p.vmax=500000;p.w20=10000;p.acc=5000;p.w100=50000;p.stale_ms=50;p.max_s=240;p.src=1;p.axes=63;p.div_max=24000;p.css=1;
 for(int css=0;css<2;++css){
  p.css=css;
  static r14m0::LiveGen6 a,b;a.start(p,0);b.start(p,0);
  int64_t Pa[6]={},Pb[6]={};int32_t T[6]={};bool have=false;
  int32_t err[6]={},peak[6]={},div=0;uint32_t blocks=0,n500=0,reads=0;
  for(uint32_t blk=0;blk<40000;++blk){
   const int64_t now=int64_t(blk)*500;
   if(blk%8==0 && blk<36000){
    for(int i=0;i<6;++i){const double t=double(blk)/2000.0;T[i]=int32_t(std::lround((20000+i*3000)*std::sin(t*(1.3+0.4*i))+(blk>20000 && blk<20400?30000:0)));}
    a.put6(T,now);b.put6(T,now);have=true;}
   int64_t ta[6],tb[6];
   // offline window: |goal - P| before the step (goal T once a set is in hand and fresh), |target|, spread
   const bool act=!a.done && !a.quit;
   a.step(ta,Pa,now);b.step(tb,Pb,now);
   for(int i=0;i<6;++i)require(ta[i]==tb[i],"a read changed a target");
   int fast=0;int64_t emax=-1,emin=-1;
   for(int i=0;i<6;++i){
    const int64_t goal=(a.was_stale||!a.have)?Pa[i]:int64_t(a.T[i]);
    if(act){err[i]=std::max<int32_t>(err[i],int32_t(std::llabs(goal-Pa[i])));peak[i]=std::max<int32_t>(peak[i],int32_t(std::llabs(ta[i])));}
    const int64_t d=ta[i]-Pa[i];if(d>=250 || d<=-250)++fast;
    const int64_t e=std::llabs(goal-ta[i]);if(emax<0 || e>emax)emax=e;if(emin<0 || e<emin)emin=e;}
   if(act){++blocks;if(fast)++n500;if(!a.was_stale && a.have)div=std::max<int32_t>(div,int32_t(emax-emin));}
   for(int i=0;i<6;++i){Pa[i]=ta[i];Pb[i]=tb[i];}
   if(blk%37==36){
    for(int i=0;i<6;++i){require(a.err_w[i]==err[i],"window err lane "+std::to_string(i)+" "+std::to_string(a.err_w[i])+" vs "+std::to_string(err[i]));
     require(a.peak_w[i]==peak[i],"window peak lane "+std::to_string(i));}
    require(a.div_w==div && a.blocks_w==blocks && a.n500_w==n500,"window div / blocks / n500 at block "+std::to_string(blk));
    a.win_clear();++reads;for(int i=0;i<6;++i){err[i]=0;peak[i]=0;}div=0;blocks=n500=0;}}
  require(a.div_peak==b.div_peak && a.updates==b.updates && a.stale_blocks==b.stale_blocks && a.div_over==b.div_over && a.div_hits==b.div_hits && a.div_end==b.div_end,"run books differ with reads");
  for(int k=0;k<=6;++k)require(a.n500_k[k]==b.n500_k[k],"n500_k differs with reads");
  for(int i=0;i<6;++i)require(a.sh[i].err_max==b.sh[i].err_max && a.sh[i].peak_hi==b.sh[i].peak_hi && a.sh[i].n500==b.sh[i].n500 && a.sh[i].hit_rate==b.sh[i].hit_rate,"lane books differ with reads");
  require(a.css_blocks==b.css_blocks && a.css_scaled==b.css_scaled,"css books differ with reads");
  // The run's err_max is the maximum of the windows' (same measure).
  std::printf("  live_window css %d: %u reads over 40000 blocks equal the offline window maxima; div_peak %d; books and targets bit for bit with and without reads\n",css,reads,a.div_peak);}}

int main(){
 StewartConfig cfg;initDefaultStewartConfig(&cfg);cfg.virtual_gear=1.0f;computeStepsPerDegree(&cfg);
 {AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
 struct T {const char* name;void(*fn)();};
 const T tests[]={{"parse_bounds",parse_bounds},{"envelope",envelope},{"identity_35",identity_35},{"gain_glide",gain_glide},
  {"lp_retune",lp_retune},{"no_goal_step",no_goal_step},{"fuzz",fuzz},{"run_reset",run_reset},{"env_store",env_store},{"live_window",live_window}};
 const int count=int(sizeof(tests)/sizeof(tests[0]));int failed=0;
 try{load_lap();}catch(const std::exception& e){std::printf("FAIL load_lap: %s\n",e.what());return 1;}
 for(const T& t:tests){const int before=checks;
  try{t.fn();std::printf("PASS %s (%d checks)\n",t.name,checks-before);}
  catch(const std::exception& e){++failed;std::printf("FAIL %s: %s\n",t.name,e.what());}
  std::fflush(stdout);}
 std::printf("CUE LIVE: %d tests, %d passed, %d failed, %d checks\n",count,count-failed,failed,checks);
 return failed?1:0;}
