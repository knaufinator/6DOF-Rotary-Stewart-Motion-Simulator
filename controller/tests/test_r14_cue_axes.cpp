// Build 35, COM:CUEAX (R14CueAxes.h, CueAxes in R14CueStage.h): per-axis input gain and input low-pass
// of the cue stage. Unit tests on a PC: the parser and its bounds, the settings store (a mock of the
// two store calls), and the cue stage itself on the lap: nothing set is build 33b bit for bit, every axis
// set to the all-axis value is the all-axis filter bit for bit, and a heave-only change leaves the
// other five outputs bit for bit as they were.
#include "R14CueAxes.h"
#include "R14CueStage.h"
#include "InverseKinematics.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
using r14::CueAxes;
using r14::CueStage;
using r14::CueTune;
namespace cueax=r14::cueax;
static int checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}
static float scale[6];
static CueTune tune_of(int preset,float gain=1.0f,float lim=100.0f,float lp=0.0f,int hz=100){
 CueTune t;t.preset=preset;t.gain=gain;t.lim_pct=lim;t.in_lp_hz=lp;t.hz=hz;return t;}
static uint32_t bits(float v){uint32_t u;std::memcpy(&u,&v,4);return u;}

// The lap of the cue stage tests (profiles/mini, 50 Hz), resampled to 100 Hz as the host does.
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

// One lap through a stage: out_pct and pose of every frame, as raw bits. A gap and a skip are put in so
// the prime and interpolation paths are covered too (frame 3000: 200 ms gap; frame 5000: index +3).
struct Run { std::vector<uint32_t> out,pose; };
static Run run(const CueTune& t,float in_scale2=1.0f){
 CueStage c;c.start(t,scale,100);Run r;
 int64_t tu=0;uint32_t n=0;
 for(size_t k=0;k<frames();++k){
  float x[6];std::memcpy(x,&lap[k*6],sizeof(x));x[2]*=in_scale2;
  tu+=k==3000?200000:10000;n+=k==5000?3:1;
  float pose[6];require(c.feed(n,x,tu,pose),"feed");
  for(int i=0;i<6;++i){r.out.push_back(bits(c.out_pct[i]));r.pose.push_back(bits(pose[i]));}}
 require(c.primes==2 && c.skips==2,"the gap and the skip were not taken");
 return r;}

static void parse_bounds(){
 int a;int32_t g,l;
 require(cueax::parse_set("heave 1000 2500",a,g,l) && a==2 && g==1000 && l==2500,"heave by name");
 require(cueax::parse_set("2 600 -1",a,g,l) && a==2 && g==600 && l==-1,"by index, lp unset");
 const char* names[6]={"surge","sway","heave","roll","pitch","yaw"};
 for(int i=0;i<6;++i){
  require(cueax::parse_set((std::string(names[i])+" 0 0").c_str(),a,g,l) && a==i && g==0 && l==0,"name "+std::string(names[i]));
  require(cueax::parse_set((std::to_string(i)+" 2000 20000").c_str(),a,g,l) && a==i && g==2000 && l==20000,"index upper bounds");}
 require(cueax::parse_set("yaw 1 500",a,g,l) && l==500,"lp floor");
 require(cueax::parse_set("  pitch   1000   4000  ",a,g,l) && a==4 && l==4000,"spaces");
 const char* bad[]={"", "heave", "heave 1000", "heave 1000 2500 7", "6 1000 2500", "-1 1000 2500", "Heave 1000 2500",
  "heaves 1000 2500", "heave -1 2500", "heave 2001 2500", "heave 1000 -2", "heave 1000 1", "heave 1000 499",
  "heave 1000 20001", "heave 1000 2500x", "heave 10x 2500", "heave 1000 1234567890", "heave - 2500", "heave 1000 --1",
  "heave 1000 2.5", "05 1000 2500", "heave 99999999999 0", "SAVE", "RESET"};
 for(const char* q:bad)require(!cueax::parse_set(q,a,g,l),std::string("taken: '")+q+"'");
 // Every lp value in -5..21000: taken exactly when lp_ok says so, and lp_ok is the documented set.
 for(int32_t v=-5;v<=21000;++v){
  const bool want=v==-1 || v==0 || (v>=500 && v<=20000);
  require(CueAxes::lp_ok(v)==want,"lp_ok "+std::to_string(v));
  require(cueax::parse_set(("roll 1000 "+std::to_string(v)).c_str(),a,g,l)==want,"parse lp "+std::to_string(v));}
 for(int32_t v=-3;v<=2003;++v)require(CueAxes::gain_ok(v)==(v>=0 && v<=2000),"gain_ok "+std::to_string(v));}

static void tune_valid(){
 CueTune t=tune_of(2,1.0f,100.0f,4.0f);require(t.valid() && t.ax.is_default() && t.ax.valid(),"default");
 for(int hz:{50,100,125,200}){CueTune u=t;u.hz=hz;for(int i=0;i<6;++i)u.ax.lp_mhz[i]=20000;require(u.valid(),"20 Hz at "+std::to_string(hz)+" Hz");}
 CueTune u=t;u.ax.gain_milli[2]=2001;require(!u.valid(),"gain over the bound valid");
 u=t;u.ax.lp_mhz[5]=499;require(!u.valid(),"lp under the floor valid");
 u=t;u.ax.lp_mhz[0]=-2;require(!u.valid(),"lp -2 valid");
 u=t;u.ax.gain_milli[2]=600;u.ax.lp_mhz[2]=2500;require(u.valid() && !u.ax.is_default(),"heave set");
 // lp_hz: unset follows COM:CUE; set is mHz/1000 exactly as COM:CUE divides.
 require(bits(u.ax.lp_hz(2,4.0f))==bits(2.5f) && bits(u.ax.lp_hz(0,4.0f))==bits(4.0f) && u.ax.lp_hz(1,0.0f)==0.0f,"lp_hz");
 for(int32_t m=500;m<=20000;++m){CueAxes a;a.lp_mhz[0]=m;require(bits(a.lp_hz(0,0))==bits(float(m)/1000.0f),"lp_hz division");}}

// Mock store: the two calls of the settings store.
static std::map<std::string,int32_t> store;
static int fail_at=-1,writes=0;
static bool get(const char* k,int32_t* v){auto it=store.find(k);if(it==store.end())return false;*v=it->second;return true;}
static bool set(const char* k,int32_t v){if(fail_at>=0 && writes>=fail_at)return false;++writes;store[k]=v;return true;}
static void store_round_trip(){
 // Keys: at most 15 characters (NVS), distinct, and none of the other keys of the "stewart" namespace.
 const char* others[]={"pose_rmax","pose_rmax1","pose_rmax2","pose_rmax3","pose_rmax4","arm_lim_md","input_src","tick_us"};
 std::vector<std::string> ks={cueax::kOkKey};for(int i=0;i<6;++i)ks.push_back(cueax::key(i));
 for(size_t i=0;i<ks.size();++i){require(ks[i].size()<=15,"key length "+ks[i]);
  for(size_t j=0;j<i;++j)require(ks[i]!=ks[j],"keys shared");for(const char* o:others)require(ks[i]!=o,"key of another setting");}
 require(!cueax::key(-1) && !cueax::key(6),"key of no axis");
 // pack / unpack: every bound.
 for(int32_t g:{0,1,600,999,1000,1999,2000})for(int32_t l:{-1,0,500,2500,4000,19999,20000}){
  int32_t g2,l2;require(cueax::unpack(cueax::pack(g,l),g2,l2) && g2==g && l2==l,"pack round trip");}
 {int32_t g2,l2;require(!cueax::unpack(-1,g2,l2) && !cueax::unpack(cueax::pack(2001,0),g2,l2) && !cueax::unpack(cueax::pack(0,1),g2,l2) &&
  !cueax::unpack(cueax::pack(0,20001),g2,l2),"unpack bounds");
  require(cueax::unpack(0,g2,l2) && g2==0 && l2==-1,"0 is gain 0, lp unset");}
 // Nothing stored, and no store at all: unset, NONE.
 {store.clear();CueAxes a;a.gain_milli[2]=5;require(cueax::load(nullptr,a)==cueax::NONE && a.is_default(),"no store");
  a.gain_milli[2]=5;require(cueax::load(get,a)==cueax::NONE && a.is_default(),"empty store");
  require(!cueax::save(nullptr,a),"saved without a store");}
 // Save then load: the same values; 8 writes, cueax_ok 0 first and 1 last.
 {store.clear();writes=0;fail_at=-1;CueAxes a;a.gain_milli[2]=600;a.lp_mhz[2]=2500;a.lp_mhz[0]=0;a.gain_milli[5]=0;a.lp_mhz[4]=20000;
  require(cueax::save(set,a) && writes==8 && store.at(cueax::kOkKey)==1,"save");
  CueAxes b;require(cueax::load(get,b)==cueax::OK && b==a,"load equals save");
  CueAxes d;require(cueax::save(set,d),"save of the default");CueAxes e;e.gain_milli[0]=7;require(cueax::load(get,e)==cueax::OK && e.is_default(),"default round trip");
  CueAxes bad=a;bad.lp_mhz[1]=7;const auto before=store;require(!cueax::save(set,bad) && store==before,"an invalid set was written");}
 // A save cut short at every write: the boot never takes a part (BAD, unset), never a mix.
 for(int k=0;k<8;++k){
  store.clear();writes=0;fail_at=-1;CueAxes old;old.lp_mhz[3]=3000;require(cueax::save(set,old),"first save");
  writes=0;fail_at=k;CueAxes a;a.gain_milli[2]=600;a.lp_mhz[2]=2500;require(!cueax::save(set,a),"cut save said ok");fail_at=-1;
  CueAxes b;const int st=cueax::load(get,b);
  require(k==0?(st==cueax::OK && b==old):(st==cueax::BAD && b.is_default()),"cut at write "+std::to_string(k));}
 // A store with a value out of range, or cueax_ok not 1, or a key missing: BAD, unset.
 {store.clear();writes=0;CueAxes a;a.gain_milli[2]=600;require(cueax::save(set,a),"save");
  store["cueax2"]=cueax::pack(2001,0);CueAxes b;require(cueax::load(get,b)==cueax::BAD && b.is_default(),"value out of range");
  require(cueax::save(set,a),"save");store.erase("cueax4");require(cueax::load(get,b)==cueax::BAD && b.is_default(),"key missing");
  require(cueax::save(set,a),"save");store[cueax::kOkKey]=2;require(cueax::load(get,b)==cueax::BAD && b.is_default(),"ok 2");}}

// Nothing set, and every axis set to "follow" with gain 1000 written out: the build 33b chain. The 33b
// chain is computed here independently: the start() loop of 4b38d28 on a stage with ax default.
static void default_is_33b(){
 for(int p=0;p<5;++p)for(float lp:{0.0f,2.25f,4.0f,10.0f}){
  CueTune t=tune_of(p,0.75f,100.0f,lp);
  CueStage c;c.start(t,scale,100);
  // The 33b start(): the same call on every axis when in_lp_hz > 0, filter.enabled only then.
  InputFilterConfig ref;initInputFilter(&ref,100.0f);
  if(lp>0.0f){for(int i=0;i<6;++i){biquadSetLowpass(&ref.axes[i].lp,lp,100.0f,0.707f);ref.axes[i].lp_enabled=1;}ref.enabled=1;}
  require(c.filter.enabled==ref.enabled,"filter.enabled differs from 33b");
  for(int i=0;i<6;++i){const BiquadFilter& a=c.filter.axes[i].lp;const BiquadFilter& b=ref.axes[i].lp;
   require(c.filter.axes[i].lp_enabled==ref.axes[i].lp_enabled && bits(a.b0)==bits(b.b0) && bits(a.b1)==bits(b.b1) && bits(a.b2)==bits(b.b2) &&
           bits(a.a1)==bits(b.a1) && bits(a.a2)==bits(b.a2),"coefficients differ from 33b");}
  CueTune t2=t;for(int i=0;i<6;++i){t2.ax.gain_milli[i]=1000;t2.ax.lp_mhz[i]=CueAxes::kLpUnset;}
  if(p==2 && lp==4.0f){const Run a=run(t),b=run(t2);require(a.out==b.out && a.pose==b.pose,"explicit default differs");}}}

// Every axis set to the all-axis corner = the all-axis filter, bit for bit; also from COM:CUE lp 0.
static void per_axis_equals_all(){
 for(int p:{0,2,4})for(int32_t m:{500,2250,4000,10000}){
  const CueTune all=tune_of(p,1.0f,100.0f,float(m)/1000.0f);
  CueTune ax=all;for(int i=0;i<6;++i)ax.ax.lp_mhz[i]=m;
  CueTune ax0=tune_of(p,1.0f,100.0f,0.0f);ax0.ax=ax.ax;
  const Run a=run(all),b=run(ax),c=run(ax0);
  require(a.out==b.out && a.pose==b.pose,"per-axis = all-axis, preset "+std::to_string(p)+" mhz "+std::to_string(m));
  require(a.out==c.out && a.pose==c.pose,"per-axis over lp 0 = all-axis, preset "+std::to_string(p)+" mhz "+std::to_string(m));}}

// Heave only (corner, gain, both, and off): the other five cue outputs and the five other pose axes bit
// for bit; heave changes. With tilt on too (tilt reads surge and sway only).
static void heave_only(){
 for(int tilt=0;tilt<2;++tilt)for(int p:{2,4}){
  CueTune base=tune_of(p,0.656f,0.0f,4.0f);
  if(tilt){base.tilt.on=true;base.tilt.k_surge=0.5f;base.tilt.k_sway=0.5f;}
  const Run a=run(base);
  struct V{int32_t g,l;};
  for(V v:{V{1000,2500},V{600,-1},V{600,2500},V{1000,0},V{1000,20000},V{0,-1}}){
   CueTune t=base;t.ax.gain_milli[2]=v.g;t.ax.lp_mhz[2]=v.l;
   const Run b=run(t);size_t diff=0;
   for(size_t k=0;k<a.out.size();++k){
    const int i=int(k%6);
    if(i!=2){require(a.out[k]==b.out[k],"axis "+std::to_string(i)+" output changed by heave "+std::to_string(v.g)+"/"+std::to_string(v.l));
             require(a.pose[k]==b.pose[k],"pose axis "+std::to_string(i)+" changed by heave");}
    else diff+=a.out[k]!=b.out[k];}
   require(diff>1000,"heave did not change");}}}

// The per-axis gain is an input scale: heave gain 600 equals the frames with heave * 0.6f fed in (no skip
// in this lap part: interpolation of scaled values is then the same), and the other axes as before.
static void gain_is_input_scale(){
 CueTune t=tune_of(2,1.0f,100.0f,4.0f);t.ax.gain_milli[2]=600;
 CueStage a,b;a.start(t,scale,100);b.start(tune_of(2,1.0f,100.0f,4.0f),scale,100);
 const float g=float(600)/1000.0f;
 for(size_t k=0;k<frames();++k){
  float x[6],y[6],pa[6],pb[6];std::memcpy(x,&lap[k*6],sizeof(x));std::memcpy(y,x,sizeof(y));y[2]=x[2]*g;
  require(a.feed(uint32_t(k+1),x,int64_t(k)*10000,pa) && b.feed(uint32_t(k+1),y,int64_t(k)*10000,pb),"feed");
  for(int i=0;i<6;++i)require(bits(a.out_pct[i])==bits(b.out_pct[i]) && bits(pa[i])==bits(pb[i]),"gain is not the input scale");}
 // Gain 0 mutes the axis: heave output 0 throughout.
 CueTune z=tune_of(2,1.0f,100.0f,4.0f);z.ax.gain_milli[2]=0;CueStage c;c.start(z,scale,100);
 for(size_t k=0;k<frames();++k){float x[6],p[6];std::memcpy(x,&lap[k*6],sizeof(x));c.feed(uint32_t(k+1),x,int64_t(k)*10000,p);
  require(c.out_pct[2]==0.0f,"gain 0 is not muted");}}

// A per-axis corner primes to its steady state: a constant frame after a prime gives the steady output
// at once (heave LP 2.5 Hz under COM:CUE lp 0).
static void prime_per_axis(){
 CueTune t=tune_of(0,1.0f,100.0f,0.0f);t.ax.lp_mhz[2]=2500;t.ax.gain_milli[2]=500;
 CueStage c;c.start(t,scale,100);require(c.filter.enabled==1 && c.filter.axes[2].lp_enabled==1 && !c.filter.axes[0].lp_enabled,"only heave filtered");
 const float x[6]={10,20,40,5,6,7};float p[6];
 for(uint32_t n=1;n<50;++n){require(c.feed(n,x,int64_t(n)*10000,p),"feed");
  require(std::fabs(c.out_pct[2]-20.0f)<1e-4f && c.out_pct[0]==10.0f,"not steady after prime");}}

int main(){
 StewartConfig cfg;initDefaultStewartConfig(&cfg);cfg.virtual_gear=1.0f;computeStepsPerDegree(&cfg);
 {AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
 struct T {const char* name;void(*fn)();};
 const T tests[]={{"parse_bounds",parse_bounds},{"tune_valid",tune_valid},{"store_round_trip",store_round_trip},
  {"default_is_33b",default_is_33b},{"per_axis_equals_all",per_axis_equals_all},{"heave_only",heave_only},
  {"gain_is_input_scale",gain_is_input_scale},{"prime_per_axis",prime_per_axis}};
 const int count=int(sizeof(tests)/sizeof(tests[0]));int failed=0;
 try{load_lap();}catch(const std::exception& e){std::printf("FAIL load_lap: %s\n",e.what());return 1;}
 for(const T& t:tests){const int before=checks;
  try{t.fn();std::printf("PASS %s (%d checks)\n",t.name,checks-before);}
  catch(const std::exception& e){++failed;std::printf("FAIL %s: %s\n",t.name,e.what());}
  std::fflush(stdout);}
 std::printf("CUE AXES: %d tests, %d passed, %d failed, %d checks\n",count,count-failed,failed,checks);
 return failed?1:0;}
