#include "R14PoseStage.h"
#include "InverseKinematics.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <stdexcept>
#include <vector>
using r14::Ease;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;
static int checks=0;
static void require(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
static StewartConfig cfg;
static float home[6];
// Same arithmetic as the commissioning ops in StepDirRuntime.cpp.
static int ik(const float* pose,int32_t* counts){
 float a[6];int limited=0;calculateAllServoAngles(pose,&cfg,a);
 for(int i=0;i<6;++i){
  if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
  counts[i]=(int32_t)lroundf((a[i]-home[i])*(float)IK_RAD_TO_DEG*cfg.steps_per_degree);}
 return limited;}
// The stage as it was before engagement existed, kept word for word as the transparency baseline:
// once the new stage is in RUN its output must be bit-identical to this.
namespace was {
class PoseStage {
public:
    using Ik=int(*)(const float*,int32_t*);
    PoseTune tune;
    float u[6]={},f[6]={},s[6]={};
    float v[6]={},l[6]={};
    int32_t want[6]={},last[6]={},share[6]={};
    int limited=0;
    uint32_t clamped=0,saturated=0;
    void reset(const PoseTune& t) {
        tune=t;limited=0;clamped=saturated=0;
        std::memset(u,0,sizeof(u));std::memset(f,0,sizeof(f));std::memset(s,0,sizeof(s));
        std::memset(v,0,sizeof(v));std::memset(l,0,sizeof(l));
        std::memset(want,0,sizeof(want));std::memset(last,0,sizeof(last));std::memset(share,0,sizeof(share));
        const float fs=1e6f/float(PoseTune::kTickUs*tune.div);
        initInputFilter(&filter,fs);
        for(int i=0;i<6 && tune.lp_hz>0;++i) {
            biquadSetLowpass(&filter.axes[i].lp,tune.lp_hz,fs,tune.lp_q);
            filter.axes[i].lp.fc=tune.lp_hz;filter.axes[i].lp.Q=tune.lp_q;filter.axes[i].lp_enabled=1;
        }
        filter.enabled=tune.lp_hz>0;resetInputFilter(&filter);
    }
    void evaluate(const PoseInput& in,int64_t now,Ik ik,uint8_t mask) {
        const int64_t t=now-in.t0;
        for(int i=0;i<6;++i)
            u[i]=!tune.interp || t>=in.dur?in.in[i]:t<=0?in.from[i]:
                 in.from[i]+(in.in[i]-in.from[i])*(float(t)/float(in.dur));
        processInputFilter(&filter,u,f);
        const float dt=float(PoseTune::kTickUs*tune.div)*1e-6f;
        const float a=tune.lead_tau>0?dt/(tune.lead_tau+dt):1.0f;
        for(int i=0;i<6;++i) {
            const float cap=(i<3?tune.slew_lin:tune.slew_ang)*dt;
            float d=f[i]-s[i];
            if(cap>0){if(d>cap)d=cap; else if(d < -cap)d=-cap;}
            s[i]+=d;
            v[i]+=a*(d/dt-v[i]);
            l[i]=s[i]+tune.lead*v[i];
        }
        int32_t c[6]={};limited=ik(l,c);
        bool hit=false;
        for(int i=0;i<6;++i) {
            if((mask>>i)&1) {
                if(c[i]>tune.window){c[i]=tune.window;hit=true;}
                else if(c[i] < -tune.window){c[i]=-tune.window;hit=true;}
            }
            want[i]=c[i];
            const int32_t d=c[i]>last[i]?c[i]-last[i]:last[i]-c[i];
            share[i]=(d+int32_t(tune.div)-1)/int32_t(tune.div);
        }
        if(hit)++clamped;
    }
    int32_t step(int i,int64_t elapsed_us) {
        if(elapsed_us>3*int64_t(PoseTune::kTickUs))elapsed_us=3*int64_t(PoseTune::kTickUs);
        int32_t cap=elapsed_us>0?int32_t(int64_t(tune.rate)*elapsed_us/1000000):0;
        if(cap<1)cap=1;
        int32_t d=want[i]-last[i];
        const int32_t even=share[i]<1?1:share[i];
        if(d>even)d=even; else if(d < -even)d=-even;
        if(d>cap){d=cap;++saturated;} else if(d < -cap){d=-cap;++saturated;}
        last[i]+=d;return last[i];
    }
private:
    InputFilterConfig filter;
};
}
// The cases that predate engagement. The helper streams the home pose until the stage is in RUN,
// then runs the old stage beside it on the same input and counts every difference. The host
// repeats its pose every interval, as a stream does; a single 20 mm packet needs the jump limit
// opened, since by default a step of that size is now refused.
struct Run {
 PoseStage s;was::PoseStage ref;PoseInput in;int64_t now=0;uint32_t n=0,keep=10;uint8_t mask=1;long differs=0;
 explicit Run(PoseTune t){
  t.gap_ms=200;t.jump_lin=50;s.reset(t);ref.reset(t);
  in.t0=now;in.dur=10000;++in.seq;
  while(s.eng!=PoseStage::RUN || n%t.div){
   if(now>int64_t(t.in_ms+100)*1000)throw std::runtime_error("home stream did not reach RUN");
   if(now-in.t0>=int64_t(keep)*1000){in.t0=now;++in.seq;}
   if(n++%t.div==0)s.evaluate(in,now,ik,mask);
   if(s.step(0,PoseTune::kTickUs)!=0)throw std::runtime_error("home stream moved the axis");
   now+=PoseTune::kTickUs;}
  if(s.clamped || s.saturated || s.gaps || s.jumps || s.rejoins)throw std::runtime_error("home stream was not clean");}
 void pose(float heave,uint32_t interval_ms=20){
  for(int i=0;i<6;++i)in.from[i]=s.u[i];
  in.in[2]=heave;in.t0=now;in.dur=int64_t(interval_ms)*1000;++in.seq;keep=interval_ms;}
 // One 500 us timer tick; returns the issued axis-0 target.
 int32_t tick(){
  if(now-in.t0>=int64_t(keep)*1000){for(int i=0;i<6;++i)in.from[i]=in.in[i];in.t0=now;++in.seq;}
  if(n++%s.tune.div==0){
   s.evaluate(in,now,ik,mask);ref.evaluate(in,now,ik,mask);
   if(std::memcmp(s.want,ref.want,sizeof(ref.want)) || std::memcmp(s.share,ref.share,sizeof(ref.share)) ||
      std::memcmp(s.l,ref.l,sizeof(ref.l)) || std::memcmp(s.s,ref.s,sizeof(ref.s)) ||
      std::memcmp(s.v,ref.v,sizeof(ref.v)) || s.limited!=ref.limited || s.clamped!=ref.clamped)++differs;}
  const int32_t out=s.step(0,PoseTune::kTickUs);
  if(out!=ref.step(0,PoseTune::kTickUs) || s.saturated!=ref.saturated || s.eng!=PoseStage::RUN)++differs;
  now+=PoseTune::kTickUs;return out;}
 // Bit-identical to the old stage on every tick since RUN.
 bool same() const {return differs==0 && s.gaps==0 && s.jumps==0 && s.rejoins==0;}
};
// Build 41: the gap rule of the stages the harnesses below make. The tests written for builds up to 40 run with
// false (a lost stream eases home, RAMP_OUT): they stay as the regression of the ease-out, brake and rejoin
// mechanics, which a park and the rejoin from HOLD still use. The firmware never sets it false; the build 41 part at
// the end runs with true (HOLD) and checks the hold and the ramp in.
static bool g_gap_hold=false;
// Six-axis engagement cases: a host that sends a pose every 10 ms while its function says so.
struct Sim {
 PoseStage s;PoseInput in;int64_t now=0,phase=0;uint32_t n=0;uint8_t mask;
 std::vector<std::array<int32_t,6>> log;   // issued counts at the end of every stage period
 int visited=0;                            // one bit per engagement state seen
 int32_t tick_step=0,over=0;               // largest issued change in one tick; largest |count|
 explicit Sim(const PoseTune& t,const int32_t* pos=nullptr,uint8_t m=0x3f):mask(m){
  const int32_t zero[6]={};s.start(t,pos?pos:zero,m);s.gap_hold=g_gap_hold;}
 void send(const float* p){
  for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=p[i];}
  in.t0=now;in.dur=10000;++in.seq;}
 void tick(){
  if(n%s.tune.div==0){s.evaluate(in,now,ik,mask);visited|=1<<s.eng;}
  std::array<int32_t,6> at{};
  for(int i=0;i<6;++i){
   const int32_t before=s.last[i];
   if((mask>>i)&1)s.step(i,PoseTune::kTickUs);
   at[i]=s.last[i];
   if(std::abs(at[i]-before)>tick_step)tick_step=std::abs(at[i]-before);
   if(std::abs(at[i])>over)over=std::abs(at[i]);
   if(((mask>>i)&1) && std::abs(s.want[i])>over)over=std::abs(s.want[i]);}
  now+=PoseTune::kTickUs;
  if(++n%s.tune.div==0)log.push_back(at);}
 template<class F> void run(int ms,F pose){
  for(const int64_t end=now+int64_t(ms)*1000;now<end;){
   if((now-phase)%10000==0){float p[6]={};if(pose(now*1e-6,p))send(p);}
   tick();}}
 void quiet(int ms){run(ms,[](double,float*){return false;});}
 bool on(const float* p) const {   // in RUN, asked for and issued exactly IK(p)
  int32_t c[6];ik(p,c);
  for(int i=0;i<6;++i)if(s.want[i]!=c[i] || (((mask>>i)&1) && s.last[i]!=c[i]))return false;
  return s.eng==PoseStage::RUN;}
 bool zero() const {for(int i=0;i<6;++i)if(s.last[i]!=0 || s.want[i]!=0)return false;return true;}
 // Largest issued change of any axis over one stage period, from log index a.
 int32_t step(size_t a=0) const {
  int32_t m=0;
  for(size_t k=a?a:1;k<log.size();++k)for(int i=0;i<6;++i)m=std::max(m,std::abs(log[k][i]-log[k-1][i]));
  return m;}
 // Largest change of travel between two adjacent windows of w periods: speed steps show here.
 int32_t bend(size_t w,size_t a=0) const {
  int32_t m=0;
  for(size_t k=a;k+2*w<log.size();++k)for(int i=0;i<6;++i)
   m=std::max(m,std::abs(log[k+2*w][i]-2*log[k+w][i]+log[k][i]));
  return m;}
};
// One period of an ease inside its limits. The landing period covers what was left (m): no
// faster than the period before, and from no more than two speed steps above rest.
static bool ease_ok(const Ease& e,const Ease& was,float a,float top,float dt){
 const float kv=a*dt,tol=kv*1e-3f+top*1e-6f,pv=was.v,m=e.r==0?was.r:was.x;
 if(e.x<0 || e.x>1 || std::fabs(e.x+e.r-1.0f)>1e-6f || std::fabs(e.v)>top+tol)return false;
 if((e.x==0 || e.r==0) && e.v==0 && pv!=0){const float sp=m/dt;return sp<=std::fabs(pv)+tol && std::fabs(pv)<=2*kv+tol;}
 return std::fabs(e.v-pv)<=kv+tol;}
static int32_t peak(const float* p){int32_t c[6];ik(p,c);int32_t m=0;for(int i=0;i<6;++i)m=std::max(m,std::abs(c[i]));return m;}
// Build 31css2: the board's LIVE pose task, a host pose every 10 ms through evaluate() alone (no step()).
// A host pose every 10 ms through evaluate() alone: the board's LIVE pose task.
struct LiveSim {
 PoseStage s;PoseInput in;int64_t now=0,phase=0;uint32_t n=0;uint8_t mask=0x3f;
 std::vector<std::array<int32_t,6>> log;int visited=0;
 std::vector<std::array<float,3>> ev;   // eng, g, b of every evaluation (diagnostics)
 LiveSim(const PoseTune& t,bool live){const int32_t zero[6]={};s.start(t,zero,mask);s.live=live;s.gap_hold=g_gap_hold;}
 void send(const float* p){for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=p[i];}in.t0=now;in.dur=10000;++in.seq;}
 void tick(){
  if(n%s.tune.div==0){s.evaluate(in,now,ik,mask);visited|=1<<s.eng;
   std::array<int32_t,6> w{};for(int i=0;i<6;++i)w[i]=s.want[i];log.push_back(w);ev.push_back({float(s.eng),s.g.x,s.b.x});}
  ++n;now+=PoseTune::kTickUs;}
 template<class F> void run(int ms,F pose){
  for(const int64_t end=now+int64_t(ms)*1000;now<end;){
   if((now-phase)%10000==0){float p[6]={};if(pose(now*1e-6,p))send(p);}
   tick();}}
 void quiet(int ms){run(ms,[](double,float*){return false;});}
 int32_t step(size_t a=0) const {
  int32_t m=0;
  for(size_t k=a?a:1;k<log.size();++k)for(int i=0;i<6;++i)m=std::max(m,std::abs(log[k][i]-log[k-1][i]));
  return m;}
 bool on(const float* p) const {int32_t c[6];ik(p,c);for(int i=0;i<6;++i)if(s.want[i]!=c[i])return false;return s.eng==PoseStage::RUN;}
};
int main(){try{
 initDefaultStewartConfig(&cfg);cfg.virtual_gear=2.0f;computeStepsPerDegree(&cfg);
 require(std::fabs(cfg.steps_per_degree-694.4445f)<0.01f,"steps per degree");
 const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&cfg,home);
 int32_t c[6];
 require(ik(zero,c)==0,"home pose at a servo limit");
 for(int i=0;i<6;++i)require(c[i]==0,"home pose is not zero counts");
 const float up[6]={0,0,20,0,0,0};ik(up,c);
 for(int i=1;i<6;++i)require(std::abs(c[i]-c[0])<=2,"heave is not common to the six servos");
 require(std::abs(c[0])>2000 && std::abs(c[0])<7000,"20 mm heave outside the expected arm angle");
 const int32_t heave20=c[0];

 {PoseTune t;require(t.valid(),"default tune invalid");
  t.rate=PoseTune::kRateCeiling+1;require(!t.valid(),"rate ceiling");t.rate=PoseTune::kRateMin-1;require(!t.valid(),"rate floor");
  t=PoseTune{};t.window=PoseTune::kWindowMax+1;require(!t.valid(),"window ceiling");
  t=PoseTune{};t.div=0;require(!t.valid(),"zero divisor");t.div=9;require(!t.valid(),"divisor ceiling");
  t=PoseTune{};t.lp_hz=200;t.div=2;require(t.valid(),"200 Hz at 1 kHz");t.div=8;require(!t.valid(),"cutoff above a quarter of the stage rate");
  t=PoseTune{};t.lp_q=0.2f;require(!t.valid(),"Q floor");
  t=PoseTune{};t.lead=0.1f;t.lead_tau=0.05f;require(t.valid(),"lead bounds");
  t.lead=0.11f;require(!t.valid(),"lead ceiling");t.lead=0.02f;t.lead_tau=0.06f;require(!t.valid(),"lead smoothing ceiling");
  t.lead=-0.001f;t.lead_tau=0;require(!t.valid(),"negative lead");
  // Engagement: defaults, ranges, and no zero or bypass value.
  t=PoseTune{};require(t.in_ms==3000 && t.out_ms==3000 && t.gap_ms==100 && t.jump_lin==2.0f && t.jump_ang==0.02f,"engagement defaults");
  t.in_ms=500;t.out_ms=20000;t.gap_ms=30;t.jump_lin=50;t.jump_ang=0.5f;require(t.valid(),"engagement range ends");
  t.gap_ms=200;require(t.valid(),"gap ceiling is valid");
  t=PoseTune{};t.in_ms=0;require(!t.valid(),"zero ramp in");t.in_ms=499;require(!t.valid(),"ramp in floor");t.in_ms=20001;require(!t.valid(),"ramp in ceiling");
  t=PoseTune{};t.out_ms=0;require(!t.valid(),"zero ramp out");t.out_ms=499;require(!t.valid(),"ramp out floor");t.out_ms=20001;require(!t.valid(),"ramp out ceiling");
  t=PoseTune{};t.gap_ms=29;require(!t.valid(),"gap floor");t.gap_ms=201;require(!t.valid(),"gap ceiling");
  t=PoseTune{};t.jump_lin=0;require(!t.valid(),"zero linear jump");t.jump_lin=50.5f;require(!t.valid(),"linear jump ceiling");
  t=PoseTune{};t.jump_ang=0;require(!t.valid(),"zero angular jump");t.jump_ang=0.51f;require(!t.valid(),"angular jump ceiling");}

 // Ease: 0 to 1 in T within two periods, monotone, inside the speed and acceleration limits, and
 // exactly on the end.
 {const struct{float T,dt;} cases[]={{0.5f,1e-3f},{3.0f,1e-3f},{20.0f,1e-3f},{3.0f,0.5e-3f},{3.0f,4e-3f},{0.5f,4e-3f}};
  for(const auto& k:cases){
   const float a=4.0f/(k.T*k.T),top=2.0f/k.T;
   Ease e;long n=0;float px=0,pv=0;bool ok=true;
   while(e.r!=0 && n<100000){
    const Ease was=e;e.run(1.0f,k.T,k.dt);++n;
    if(e.x<px || e.v<0 || !ease_ok(e,was,a,top,k.dt))ok=false;
    px=e.x;pv=e.v;}
   require(ok,"ease rise left its speed or acceleration limit, or went back");
   require(e.x==1.0f && e.v==0 && e.r==0,"ease did not land exactly on 1");
   require(std::labs(n-lroundf(k.T/k.dt))<=2,"ease rise does not take T");
   e.run(1.0f,k.T,k.dt);require(e.x==1.0f && e.v==0,"ease moved after landing");
   n=0;px=1;pv=0;
   while(e.x!=0 && n<100000){
    const Ease was=e;e.run(0.0f,k.T,k.dt);++n;
    if(e.x>px || e.v>0 || !ease_ok(e,was,a,top,k.dt))ok=false;
    px=e.x;pv=e.v;}
   require(ok && e.x==0 && e.v==0 && e.r==1.0f,"ease fall");
   require(std::labs(n-lroundf(k.T/k.dt))<=2,"ease fall does not take T");}}

 // Ease reversal at ten points of a rise: speed continuous, inside 0..1, exactly on 0. And brake.
 {const float T=3.0f,dt=1e-3f,a=4.0f/(T*T),top=2.0f/T;
  for(int j=1;j<=10;++j){
   Ease e;const int at=j*3000/11;float pv=0;bool ok=true;
   for(int i=0;i<at;++i){e.run(1.0f,T,dt);pv=e.v;}
   require(e.x>0 && e.x<1,"reversal point is not inside the rise");
   long n=0;
   while(!(e.x==0 && e.v==0) && n<100000){
    const Ease was=e;e.run(0.0f,T,dt);++n;
    if(!ease_ok(e,was,a,top,dt))ok=false;}
   require(ok,"reversal stepped the speed or left 0..1");
   require(e.x==0 && e.v==0 && n<=4500,"reversal did not land exactly on 0");
   Ease k;pv=0;ok=true;
   for(int i=0;i<at;++i){k.run(1.0f,T,dt);pv=k.v;}
   n=0;float px=k.x;
   while(k.v!=0 && n<100000){
    const Ease was=k;k.brake(T,dt);++n;
    if(k.x<px || k.v>pv || !ease_ok(k,was,a,top,dt))ok=false;
    px=k.x;pv=k.v;}
   require(ok && n<=1500,"brake did not reach rest within T/2 inside the limits");
   const float rest=k.x;k.brake(T,dt);require(k.x==rest && k.v==0,"brake moved at rest");}
  // A speed carried over from a short T into a long one stops on the end, not through it.
  {Ease e;for(int i=0;i<430;++i)e.run(1.0f,0.5f,dt);
   require(e.x>0.9f && e.x<1 && e.v>0.2f,"carry-over case is not near the end at speed");
   float pv=e.v;bool ok=true;long n=0;
   while(e.r!=0 && n<100000){e.run(1.0f,20.0f,dt);++n;if(e.v>pv || e.v<0 || e.x>1)ok=false;pv=e.v;}
   require(ok && e.x==1.0f && e.v==0,"carried speed overshot or sped up");
   require(pv<0.01f,"carried speed was cut off at the end instead of braked");}}

 // Hold-only: the IK target jumps with the pose and the axis approaches at the rate cap.
 {PoseTune t;t.rate=20000;Run r(t);r.pose(20);
  int32_t prev=0;int ticks=0;
  while(r.s.last[0]!=heave20 && ticks<5000){const int32_t out=r.tick();++ticks;
   require(std::abs(out-prev)<=10,"per-tick step above the rate cap");prev=out;}
  require(r.s.want[0]==heave20,"hold target");
  require(ticks>=(std::abs(heave20)+9)/10 && ticks<=(std::abs(heave20)+9)/10+1,"rate-capped approach time");
  require(r.s.saturated>0 && r.s.clamped==0,"saturation accounting");
  for(int i=1;i<6;++i)require(r.s.last[i]==0 && std::abs(r.s.want[i]-heave20)<=2,"undriven axis stepped or not computed");
  require(r.same(),"hold case differs from the stage before engagement");}

 // Window clamp applies to the driven axis only.
 {PoseTune t;t.window=1000;t.rate=200000;Run r(t);r.pose(20);
  for(int i=0;i<400;++i)require(std::abs(r.tick())<=1000,"driven axis left the window");
  require(std::abs(r.s.last[0])==1000 && r.s.clamped>0,"clamp not reached or not counted");
  require(std::abs(r.s.want[1])>1000,"undriven axis report was clamped");
  require(r.same(),"window case differs from the stage before engagement");}

 // Linear interpolation over the host interval: no saturation at a rate the ramp needs.
 {PoseTune t;t.interp=true;t.div=1;t.rate=200000;Run r(t);r.pose(20,40);
  int32_t prev=0,biggest=0;
  for(int i=0;i<200;++i){const int32_t out=r.tick();if(std::abs(out-prev)>biggest)biggest=std::abs(out-prev);prev=out;}
  require(r.s.last[0]==heave20,"interpolated target not reached");
  require(biggest<=std::abs(heave20)/40+2,"interpolation not spread over the interval");
  require(r.s.saturated==0,"interpolated ramp saturated");
  require(r.same(),"interpolation case differs from the stage before engagement");}

 // A stage period of travel is issued evenly over its ticks: no burst at the evaluation tick.
 {PoseTune t;t.interp=true;t.div=2;t.rate=200000;Run r(t);r.pose(20,40);
  int32_t prev=0,biggest=0;
  for(int i=0;i<200;++i){const int32_t out=r.tick();if(std::abs(out-prev)>biggest)biggest=std::abs(out-prev);prev=out;}
  require(r.s.last[0]==heave20,"spread target not reached");
  require(std::abs(heave20)/40>100,"spread case does not exceed one tick of the rate cap per period");
  require(biggest<=std::abs(heave20)/80+2,"stage period issued as a burst");
  require(r.s.saturated==0,"even issue counted as saturation");
  require(r.same(),"even-issue case differs from the stage before engagement");}

 // Lead: on a ramp the IK pose runs ahead by lead * rate, and nothing is left once the pose rests.
 {PoseTune t;t.interp=true;t.div=2;t.rate=200000;t.lead=0.02f;t.lead_tau=0.004f;Run r(t);r.pose(20,100);
  for(int i=0;i<100;++i)r.tick();
  require(std::fabs(r.s.v[2]-200.0f)<4.0f,"pose rate on a 200 mm/s ramp");
  require(std::fabs((r.s.l[2]-r.s.s[2])-4.0f)<0.1f,"20 ms lead on a 200 mm/s ramp");
  for(int i=1;i<6;++i)require(r.s.last[i]==0,"lead stepped an undriven axis");
  for(int i=0;i<400;++i)r.tick();
  require(std::fabs(r.s.l[2]-20.0f)<1e-3f && r.s.want[0]==heave20 && r.s.last[0]==heave20,"lead left an offset at rest");
  PoseTune w=t;w.window=std::abs(heave20)+10;Run c(w);c.pose(20,20);
  for(int i=0;i<400;++i)require(std::abs(c.tick())<=w.window,"lead left the window");
  require(c.s.clamped>0 && c.s.last[0]==heave20,"lead overshoot not clamped or not settled");
  r.pose(0,100);for(int i=0;i<4000;++i)r.tick();
  require(r.s.want[0]==0 && r.s.last[0]==0,"led return does not end on the reference");
  require(r.same() && c.same(),"lead case differs from the stage before engagement");}

 // Low-pass: monotone-ish step response that settles on the target; 63 % time near the model.
 {PoseTune t;t.lp_hz=10;t.lp_q=0.5f;t.rate=200000;Run r(t);r.pose(20);
  int at63=-1,peak=0;
  for(int i=0;i<2000;++i){const int32_t out=std::abs(r.tick());if(out>peak)peak=out;
   if(at63<0 && out>=std::abs(heave20)*63/100)at63=i;}
  require(std::abs(std::abs(r.s.last[0])-std::abs(heave20))<=1,"low-pass did not settle on the target");
  require(peak<=std::abs(heave20)+2,"critically damped low-pass overshot");
  // Critically damped second order at 10 Hz reaches 63 % at about 2.15/(2*pi*10) s = 34 ms.
  require(at63>50 && at63<90,"low-pass time constant");
  require(r.same(),"low-pass case differs from the stage before engagement");}

 // Per-time slew on the pose.
 {PoseTune t;t.slew_lin=100;t.rate=200000;Run r(t);r.pose(20);
  for(int i=0;i<200;++i)r.tick();
  require(std::fabs(r.s.s[2]-10.0f)<0.2f,"100 mm/s slew after 100 ms");
  for(int i=0;i<400;++i)r.tick();
  require(r.s.last[0]==heave20,"slewed target not reached");
  require(r.same(),"slew case differs from the stage before engagement");}

 // Return to the zero pose ends exactly on zero counts.
 {PoseTune t;t.lp_hz=20;Run r(t);r.pose(20);for(int i=0;i<2000;++i)r.tick();
  r.pose(0);for(int i=0;i<4000;++i)r.tick();
  require(r.s.want[0]==0 && r.s.last[0]==0,"filtered return does not end on the reference");
  require(r.same(),"return case differs from the stage before engagement");}

 // Transparency on a moving stream: a 10 ms sine through low-pass, slew, interpolation and lead
 // is bit-identical to the old stage on every tick once in RUN, on all six axes of the report.
 for(int k=0;k<4;++k){
  PoseTune t;t.rate=200000;
  if(k==1){t.lp_hz=20;t.interp=true;}
  if(k==2){t.lead=0.02f;t.lead_tau=0.004f;t.interp=true;t.div=1;}
  if(k==3){t.lp_hz=30;t.slew_lin=150;t.lead=0.01f;t.lead_tau=0.01f;t.div=4;t.window=2000;}
  Run r(t);const int64_t t0=r.now;
  for(int i=0;i<12000;++i){
   if((r.now-t0)%10000==0)r.pose(15.0f*std::sin(6.2831853f*1.0f*float(r.now-t0)*1e-6f),10);
   r.tick();}
  require(r.s.want[0]!=0 && r.same(),"sine stream differs from the stage before engagement");
  require(k!=3 || r.s.clamped>0,"sine case never reached its window");}

 // Start: the first pose is a full-window heave step. Nothing moves in the first period, the
 // arms ease in inside the ease bound, and they are on IK(pose) at in_ms.
 {PoseTune t;t.window=PoseTune::kWindowMax;
  float p[6]={};while(p[2]<200 && peak(p)<PoseTune::kWindowMax-150)p[2]+=0.25f;
  require(peak(p)>10000 && peak(p)<=PoseTune::kWindowMax && ik(p,c)==0,"full-window heave not found");
  Sim m(t);m.run(1,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
  require(m.zero() && m.s.eng==PoseStage::RAMP_IN,"start moved in its first period");
  m.run(t.in_ms+1,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
  require(m.on(p),"not on IK(pose) at in_ms");
  // 2/T of 10500 counts is 7 counts per ms; the IK is not quite linear in the gain.
  require(m.step()<=8 && m.tick_step<=4,"start left the ease bound");
  require(m.bend(50)<=20,"start bent the speed");
  require(m.s.saturated==0 && m.s.clamped==0 && m.over<=t.window,"start saturated or clamped");
  require(m.s.gaps==0 && m.s.jumps==0 && m.s.rejoins==0 && m.visited==0x6,"start counters or states");}

 // Gap: poses stop. RAMP_OUT begins one period after gap_ms, all six are home within
 // gap_ms + out_ms, and the stage reports parked.
 {PoseTune t;Sim m(t);const float p[6]={0,0,20,0,0,0};
  m.run(4000,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});   // last packet at 3990 ms
  require(m.on(p),"gap case did not reach RUN");
  m.quiet(91);require(m.s.eng==PoseStage::RUN && !m.s.frozen,"left RUN before gap_ms");
  m.quiet(1);require(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen && m.s.gaps==1,"RAMP_OUT did not begin one period after gap_ms");
  const size_t at=m.log.size();
  m.quiet(t.out_ms-2);require(m.now==int64_t(3990+t.gap_ms+t.out_ms)*1000 && m.zero(),"not home within gap_ms + out_ms");
  m.quiet(3);require(m.s.parked(m.mask) && m.s.eng==PoseStage::PARKED,"not parked after the ramp out");
  require(m.s.g.x==0 && m.s.b.x==0 && m.s.g.v==0 && m.s.b.v==0,"parked gains");
  require(m.step(at)<=3 && m.bend(50,at-100)<=std::abs(heave20)*4/9/400*3/2+3,"ramp out left the ease bound");
  m.quiet(1000);require(m.s.parked(m.mask) && m.s.gaps==1 && m.s.rejoins==0,"parked stage moved on");}

 // Today's event: a track is running, the stream is silent for 253 ms and resumes at the
 // wall-time pose. No count step above the track-plus-ease bound, and back on IK(pose) within
 // brake + in_ms. The track is interpolated over the 10 ms interval, so its own speed is far
 // below the rate cap and a catch-up would show.
 {PoseTune t;t.interp=true;Sim m(t);
  const auto track=[](double s,float* q){q[2]=10.0f*float(std::sin(6.283185307*0.5*s));return true;};
  m.run(6000,track);   // last packet at 5990 ms
  require(m.s.eng==PoseStage::RUN && m.on(m.s.u),"track did not reach RUN");
  const int32_t run_step=m.step(),amp=std::abs(heave20)/2;
  require(run_step<=amp*3142/1000000+2,"track speed is not what the case assumes");
  m.quiet(253);m.phase=m.now;
  require(m.s.eng==PoseStage::RAMP_OUT && m.s.gaps==1,"253 ms of silence did not start a ramp out");
  m.run(30+t.out_ms/2+t.in_ms+10,track);
  require(m.s.eng==PoseStage::RUN && m.on(m.s.u),"not back on IK(pose) within brake + in_ms");
  require(m.s.gaps==1 && m.s.jumps==0 && m.s.rejoins==1 && (m.visited&(1<<PoseStage::BRAKE)),"rejoin accounting");
  // Track speed plus the ease of the full amplitude; the rate cap would be 20 counts per ms.
  require(m.step()<=run_step+amp*2/3000+2 && m.step()<12,"stream return stepped the counts");
  require(m.s.saturated==0,"stream return ran into the rate cap");}

 // Return during the ramp out at 10, 50 and 90 percent, with a different pose: BRAKE, then
 // RAMP_IN from where the arms are. No bend in the counts beyond the acceleration bound.
 for(int pct:{10,50,90}){
  PoseTune t;Sim m(t);const float p[6]={0,0,20,0,0,0},q2[6]={0,0,-10,0.01f,0,0};
  m.run(3500,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
  require(m.on(p),"rejoin case did not reach RUN");
  const size_t at=m.log.size();
  m.quiet(t.gap_ms+t.out_ms*pct/100);m.phase=m.now;m.visited=0;
  require(m.s.eng==PoseStage::RAMP_OUT && !m.zero(),"not in the ramp out at the return");
  const float g_at=m.s.g.x;
  m.run(20,[&](double,float* q){std::memcpy(q,q2,sizeof(q2));return true;});
  require(m.s.eng==PoseStage::RAMP_OUT,"two packets re-engaged");
  m.run(2,[&](double,float* q){std::memcpy(q,q2,sizeof(q2));return true;});
  require(m.s.eng==PoseStage::BRAKE,"three good packets did not start the brake");
  m.run(t.out_ms/2+t.in_ms+10,[&](double,float* q){std::memcpy(q,q2,sizeof(q2));return true;});
  require(m.on(q2),"rejoin did not end on IK(pose)");
  require(m.s.rejoins==1 && m.s.gaps==1 && m.s.jumps==0,"rejoin counters");
  require(m.visited==((1<<PoseStage::RAMP_OUT)|(1<<PoseStage::BRAKE)|(1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"rejoin states");
  require(pct!=50 || (g_at>0.4f && g_at<0.6f),"50 percent return is not at half gain");
  // 4/T^2 of the counts involved, over 50 ms windows, with half as much again for the IK.
  const int32_t bound=(std::abs(heave20)+peak(q2))*4/9/400*3/2+3;
  require(m.bend(50,at)<=bound,"rejoin bent the counts beyond the acceleration bound");
  require(m.step(at)<=(std::abs(heave20)+peak(q2))*2/3000+2,"rejoin stepped the counts");
  require(m.s.saturated==0 && m.s.clamped==0,"rejoin saturated or clamped");}

 // Fewer than three good packets do not re-engage: a flapping stream ends parked.
 {PoseTune t;Sim m(t);const float p[6]={0,0,20,0,0,0};
  const auto hold=[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;};
  m.run(3500,hold);require(m.on(p),"flap case did not reach RUN");
  m.quiet(600);m.visited=0;
  m.run(20,hold);m.quiet(300);m.run(20,hold);m.quiet(150);m.run(20,hold);
  require(m.s.eng==PoseStage::RAMP_OUT && m.s.rejoins==0,"a flapping stream re-engaged");
  m.quiet(t.out_ms);
  require(m.s.parked(m.mask) && m.visited==((1<<PoseStage::RAMP_OUT)|(1<<PoseStage::PARKED)),"flapping stream did not end parked");
  require(m.s.gaps==1 && m.s.rejoins==0 && m.s.jumps==0,"flap counters");
  // Parked, the same rule holds: two packets do nothing, the third engages.
  m.run(20,hold);require(m.s.eng==PoseStage::PARKED && m.zero(),"two packets engaged a parked stage");
  m.run(2,hold);require(m.s.eng==PoseStage::RAMP_IN,"three packets did not engage a parked stage");
  m.run(t.in_ms+10,hold);require(m.on(p) && m.s.rejoins==0,"parked stage did not ramp back in");}

 // Jump: one packet beyond the limit while in RUN is not applied, and the stream rejoins by
 // cross-fade. Angular at 3 x jump_ang from home, linear at 3 x jump_lin from a held pose.
 for(int k=0;k<2;++k){
  PoseTune t;Sim m(t);
  float p[6]={0,0,k?10.0f:0.0f,0,0,0},j[6]={0,0,k?16.0f:0.0f,k?0.0f:0.06f,0,0};
  m.run(3500,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
  require(m.on(p),"jump case did not reach RUN");
  const size_t at=m.log.size();
  m.run(1,[&](double,float* q){std::memcpy(q,j,sizeof(j));return true;});
  require(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen && m.s.jumps==1 && m.s.gaps==0,"jump not caught");
  require(m.s.s[2]==p[2] && m.s.s[3]==0 && m.s.u[2]==j[2],"jump packet was applied");
  m.run(9,[&](double,float*){return false;});
  int32_t was[6];ik(p,was);for(int i=0;i<6;++i)require(std::abs(m.s.last[i]-was[i])<=1,"jump moved the counts");
  m.run(20+t.out_ms/2+t.in_ms+10,[&](double,float* q){std::memcpy(q,j,sizeof(j));return true;});
  require(m.on(j) && m.s.jumps==1 && m.s.gaps==0 && m.s.rejoins==1,"jump did not rejoin by cross-fade");
  require(m.step(at)<=(peak(p)+peak(j))*2/3000+2,"jump stepped the counts");
  require(m.s.saturated==0,"jump ran into the rate cap");}
 // A 10 degree, 1 Hz sine in 10 ms steps never triggers it.
 {PoseTune t;t.window=PoseTune::kWindowMax;Sim m(t);
  m.run(8000,[](double s,float* q){q[3]=0.1745329f*float(std::sin(6.283185307*s));return true;});
  require(m.s.jumps==0 && m.s.gaps==0 && m.s.rejoins==0 && m.s.eng==PoseStage::RUN && m.visited==0x6,"sine tripped the jump guard");}

 // Held start: the arms are where a stop left them.
 {PoseTune t;const int32_t B[6]={-170,1332,1992,-1605,1087,387};
  // With park set, the first output is the held counts and all six reach home together.
  {Sim m(t,B);m.in.park=true;
   for(int i=0;i<6;++i)require(m.s.last[i]==B[i] && m.s.want[i]==B[i],"held start is not at the held counts");
   require(!m.s.parked(m.mask) && m.s.b.x==1.0f && m.s.g.x==0,"held start reports parked");
   m.quiet(1);
   for(int i=0;i<6;++i)require(m.s.last[i]==B[i] && m.s.want[i]==B[i],"first held output is not the held counts");
   require(m.s.eng==PoseStage::RAMP_OUT,"held park did not start the return");
   m.quiet(t.out_ms/2-1);
   for(int i=0;i<6;++i)require(std::abs(2*m.s.last[i]-B[i])<=4,"held axes do not return together");
   m.quiet(t.out_ms/2);require(m.zero(),"held return not home within out_ms");
   m.quiet(3);require(m.s.parked(m.mask),"held return not parked");
   require(m.step()<=1992*2/3000+2 && m.over<=1992 && m.s.saturated==0 && m.s.clamped==0,"held return left its bound");
   require(m.s.gaps==0 && m.s.jumps==0 && m.s.rejoins==0,"held return counters");
   // Parked on command stays parked whatever arrives.
   const float p[6]={0,0,15,0,0,0};
   m.run(500,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   require(m.s.parked(m.mask) && m.zero(),"poses moved a stage parked on command");}
  // Held and silent with no park: nothing moves.
  {Sim m(t,B);m.quiet(500);
   for(int i=0;i<6;++i)require(m.s.last[i]==B[i] && m.s.want[i]==B[i],"silent held start moved");
   require(m.s.eng==PoseStage::PARKED && !m.s.parked(m.mask),"silent held start changed state");}
  // With a live pose it cross-fades from the held counts to IK(pose), inside the window.
  {Sim m(t,B);const float p[6]={0,0,15,0.02f,0,0};
   m.run(1,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   for(int i=0;i<6;++i)require(m.s.last[i]==B[i] && m.s.want[i]==B[i] && m.s.B[i]==B[i],"cross-fade does not start at the held counts");
   m.run(t.in_ms+1,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   require(m.on(p) && m.s.b.x==0 && m.s.g.x==1.0f,"held start did not cross-fade to IK(pose)");
   require(m.over<=std::max(1992,peak(p))+2 && m.over<=t.window && m.s.clamped==0,"cross-fade left the window");
   require(m.step()<=(1992+peak(p))*2/3000+2 && m.s.saturated==0,"cross-fade stepped the counts");
   require(m.bend(50)<=(1992+peak(p))*4/9/400*3/2+3,"cross-fade bent the counts");
   require(m.s.rejoins==0 && m.s.gaps==0 && m.s.jumps==0,"cross-fade counters");}
  // Only the driven mask is held or stepped.
  {Sim m(t,B,0x05);m.in.park=true;
   require(m.s.B[0]==B[0] && m.s.B[1]==0 && m.s.B[2]==B[2] && m.s.last[1]==0 && m.s.last[3]==0,"undriven axis took a held count");
   m.quiet(t.out_ms+5);require(m.s.parked(0x05) && m.zero(),"masked held return");}}

 // Held at the window while the stream asks for more on the same side: the sum of the held
 // part and the pose part is cut at the window all through the cross-fade.
 {PoseTune t;t.interp=true;
  const int32_t sg=heave20<0?-1:1;
  int32_t B[6];for(int i=0;i<6;++i)B[i]=sg*t.window;
  Sim m(t,B);
  const auto far=[](double,float* q){q[2]=45.0f;return true;};
  float p[6]={};p[2]=45.0f;int32_t c[6];ik(p,c);
  int32_t raw=0;   // largest uncut sum seen on the way
  for(int k=0;k<t.in_ms+20;++k){
   m.run(1,far);
   float e[6]={};e[2]=m.s.g.x*45.0f;int32_t d[6];ik(e,d);
   for(int i=0;i<6;++i)raw=std::max(raw,std::abs(int32_t(std::lround(m.s.b.x*float(B[i])))+d[i]));}
  require(std::abs(c[0])>t.window*8/10 && raw>t.window+500,"held-at-window case does not press the window");
  require(m.over<=t.window && m.s.clamped>0,"held part plus pose part passed the window");
  require(m.s.eng==PoseStage::RUN && m.s.b.x==0,"held-at-window case did not reach RUN");}

 // COM:PARK with the stream alive: the speed is continuous at the park instant and the stage
 // ends parked although poses continue.
 {PoseTune t;t.interp=true;Sim m(t);
  const auto track=[](double s,float* q){q[2]=10.0f*float(std::sin(6.283185307*0.5*s));return true;};
  m.run(5750,track);require(m.s.eng==PoseStage::RUN,"park case did not reach RUN");   // near peak track speed
  const size_t at=m.log.size();
  // Track acceleration (2 pi 0.5)^2 of the amplitude over 50 ms windows, plus the ease.
  const int32_t amp=std::abs(heave20)/2,bound=amp*987/100/400*3/2+amp*4/9/400+3;
  require(m.bend(50)<=bound,"track is not as smooth as the case assumes");
  m.in.park=true;m.run(200,track);
  require(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen && m.s.gaps==0,"park with a live stream froze the pose");
  require(m.bend(50,at-150)<=bound,"speed stepped at the park instant");
  m.run(t.out_ms-200+5,track);
  require(m.s.parked(m.mask) && m.zero(),"park with a live stream did not end parked");
  m.run(1500,track);
  require(m.s.parked(m.mask) && m.zero() && m.s.eng==PoseStage::PARKED,"poses re-engaged a parked stage");
  require(m.bend(50,at-150)<=bound && m.s.gaps==0 && m.s.jumps==0 && m.s.rejoins==0 && m.s.saturated==0,"park bent the counts");
  // Park released with the stream still good: straight back in.
  m.in.park=false;m.run(t.in_ms+10,track);
  require(m.s.eng==PoseStage::RUN && m.on(m.s.u) && m.s.rejoins==0,"release of the park did not ramp back in");}

 // Fuzz: random gaps, stalls, jumps, park and return. Counts stay in the window, no period
 // steps beyond the ease-plus-stream bound, and a quiet tail always ends in RUN or PARKED
 // within brake + in + out.
 {std::mt19937 rng(20261119u);
  // Counts of the largest walk step of the fuzzing host: 0.1 mm and 0.2 mrad on every axis.
  int32_t walk=0;
  for(int sgn=0;sgn<64;++sgn){float w[6];for(int i=0;i<6;++i)w[i]=(i<3?0.1f:0.0002f)*((sgn>>i)&1?1.0f:-1.0f);walk=std::max(walk,peak(w));}
  require(walk>20 && walk<150,"fuzz walk step");
  const auto pick=[&](int lo,int hi){return lo+int(rng()%uint32_t(hi-lo+1));};
  long ends[3]={},seen[5]={},total_gaps=0,total_jumps=0,total_rejoins=0;
  for(int k=0;k<10000;++k){
   PoseTune t;t.div=8;t.rate=200000;t.window=3000;
   t.in_ms=pick(500,1000);t.out_ms=pick(500,1000);t.gap_ms=pick(30,200);t.jump_lin=1.0f;t.jump_ang=0.004f;
   if(k%3==1)t.lp_hz=10;
   if(k%5==2){t.lead=0.01f;t.lead_tau=0.02f;}
   if(!t.valid())throw std::runtime_error("fuzz tune invalid");
   int32_t B[6]={};if(k%2)for(int i=0;i<6;++i)B[i]=pick(-2500,2500);
   Sim m(t,B);
   float p[6]={};double silent_until=0;bool ok=true;
   int32_t prev[6];std::memcpy(prev,m.s.want,sizeof(prev));
   // The ease moves at most 2/T of the held counts plus the window per period, and the stream
   // one packet of its walk; half as much again for the IK.
   const int32_t bound=(6000*2*4/500+walk)*3/2+2;
   const auto host=[&](double s,float* q){
    if(s<silent_until)return false;
    const int r=pick(0,999);
    if(r<12){silent_until=s+pick(20,600)*1e-3;return false;}   // gap or short stall
    if(r<20)m.in.park=!m.in.park;
    for(int i=0;i<6;++i){
     const float lim=i<3?5.0f:0.008f,d=(i<3?0.1f:0.0002f)*float(pick(-100,100))*0.01f;
     p[i]+=d;if(p[i]>lim)p[i]=lim;if(p[i] < -lim)p[i]=-lim;}
    // A jump, toward the far side so the limit below cannot shrink it under the guard.
    if(r>=20 && r<28){const int i=pick(0,5);p[i]+=(i<3?1.0f:0.01f)*float(pick(3,8))*(p[i]>0?-1.0f:1.0f);
     const float lim=i<3?5.0f:0.008f;if(p[i]>lim)p[i]=lim;if(p[i] < -lim)p[i]=-lim;}
    std::memcpy(q,p,sizeof(p));return true;};
   const auto steady=[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;};
   // mode 0: silence, 1: the fuzzing host, 2: a steady stream
   const auto watch=[&](int ms,int mode){
    for(const int64_t end=m.now+int64_t(ms)*1000;m.now<end;){
     if(mode && m.now%10000==0){float q[6]={};if(mode==1?host(m.now*1e-6,q):steady(0,q))m.send(q);}
     const bool eval=m.n%t.div==0;
     const int was=m.s.eng;
     m.tick();
     if(eval)for(int i=0;i<6;++i){
      if(std::abs(m.s.want[i]-prev[i])>bound && ok){ok=false;
       std::fprintf(stderr,"fuzz %d at %lld us axis %d: %d -> %d, eng %d -> %d, g %g b %g\n",k,(long long)m.now,i,prev[i],m.s.want[i],was,int(m.s.eng),m.s.g.x,m.s.b.x);}
      prev[i]=m.s.want[i];}}};
   watch(3000,1);
   // Quiet tail: silence, a steady stream, or a park with a steady stream.
   const int tail=k%3,limit=t.gap_ms+t.out_ms/2+t.in_ms+t.out_ms+100;
   if(tail==1)m.in.park=false;
   if(tail==2)m.in.park=true;
   watch(limit,tail?2:0);
   if(!ok)throw std::runtime_error("fuzz: a period stepped beyond the bound");
   ++checks;
   if(m.over>t.window)throw std::runtime_error("fuzz: counts left the window");
   ++checks;
   if(tail==1?!(m.s.eng==PoseStage::RUN && m.s.g.x==1.0f && m.s.b.x==0):!m.s.parked(m.mask)){
    std::fprintf(stderr,"fuzz %d tail %d eng %d g %g b %g\n",k,tail,int(m.s.eng),m.s.g.x,m.s.b.x);
    throw std::runtime_error("fuzz: stage stuck outside RUN or PARKED");}
   ++checks;
   if(m.s.g.x<0 || m.s.g.x>1 || m.s.b.x<0 || m.s.b.x>1)throw std::runtime_error("fuzz: gain left 0..1");
   ++ends[tail];for(int i=0;i<5;++i)if(m.visited&(1<<i))++seen[i];
   total_gaps+=m.s.gaps;total_jumps+=m.s.jumps;total_rejoins+=m.s.rejoins;}
  require(ends[0]>3000 && ends[1]>3000 && ends[2]>3000,"fuzz tails");
  for(int i=0;i<5;++i)require(seen[i]>2000,"fuzz did not exercise every engagement state");
  require(total_gaps>10000 && total_jumps>5000 && total_rejoins>5000,"fuzz did not exercise gaps, jumps and rejoins");
  std::printf("fuzz: 10000 sequences, %ld gaps, %ld jumps, %ld rejoins; walk %d counts per packet\n",total_gaps,total_jumps,total_rejoins,walk);}

 // ---- Build 31css2 (review R2): LIVE. The stream takes want of every evaluation as the counts and
 // step() is never called (R14Commission.cpp pose_tick). Before 31css2, last stayed at the start
 // counts there, so a rejoin re-based on B = 0 and the counts stepped home in one evaluation (the
 // L2 lap: a 110 ms plugin stall, roll -3.3 deg to 0 in one evaluation). With live set, the
 // counts given are booked as issued: the rejoin starts from them and the ease carries them.
 {
  // The L2 pose before the stall: roll -3.3 deg, some heave and pitch, a 1.5 Hz sway on top.
  const float roll=-3.3f*0.017453292f;
  const auto lap=[&](double s,float* q){q[1]=4.0f*float(std::sin(6.283185307*1.5*s));q[2]=6.0f;q[3]=roll;q[4]=0.01f;return true;};
  // After the stall the game is somewhere else: roll 0, heave -4 (a pose step of 3.3 deg and 10 mm).
  const auto after=[&](double s,float* q){q[1]=4.0f*float(std::sin(6.283185307*1.5*s));q[2]=-4.0f;q[3]=0;q[4]=0.01f;return true;};
  for(uint32_t div:{8u,2u}){
   PoseTune t;t.div=div;t.window=PoseTune::kWindowMax;t.jump_lin=50;t.jump_ang=0.5f;t.interp=true;t.lp_hz=40;
   int32_t step_live=0,step_old=0;
   for(int live=0;live<2;++live){
    LiveSim m(t,live!=0);
    m.run(5000,lap);
    require(m.s.eng==PoseStage::RUN,"LIVE lap did not reach RUN");
    const size_t at=m.log.size();
    const int32_t run_step=m.step(at>200?at-200:1);
    m.quiet(110);m.phase=m.now;
    require(m.s.eng==PoseStage::RAMP_OUT && m.s.gaps==1 && m.s.frozen,"110 ms stall did not start a ramp out");
    m.run(30+t.out_ms/2+t.in_ms+100,after);
    require(m.s.rejoins==1 && m.s.gaps==1 && m.s.jumps==0 && (m.visited&(1<<PoseStage::BRAKE)),"LIVE rejoin accounting");
    require(m.s.eng==PoseStage::RUN && m.s.g.x==1.0f && m.s.b.x==0,"LIVE rejoin did not end in RUN");
    const int32_t s=m.step(at);
    // The ease of the held and the live counts (speed 2/T on each share per evaluation), plus
    // the lap's own motion, half as much again for the IK.
    int32_t pb[6],pa[6];float p0[6]={0,0,6.0f,roll,0.01f,0},p1[6]={0,4.0f,-4.0f,0,0.01f,0};
    ik(p0,pb);ik(p1,pa);int32_t big=0;for(int i=0;i<6;++i)big=std::max(big,std::abs(pb[i])+std::abs(pa[i]));
    const int32_t bound=run_step+int32_t(std::ceil(2.0*big/(t.in_ms*1e-3)*div*PoseTune::kTickUs*1e-6*1.5))+2;
    if(live){step_live=s;require(s<=bound,"LIVE: the rejoin after a 110 ms stall stepped the counts");}
    else step_old=s;
    std::printf("LIVE div %u live %d: largest change of one evaluation after the 110 ms stall %d counts (lap itself %d, bound %d)\n",div,live,s,run_step,bound);}
   // The defect the change removes: without live the counts stepped home in one evaluation.
   require(step_old>4*step_live && step_old>1500,"LIVE: the old stall step is not seen without live (test not sharp)");}
  // Transparency: with no break in the stream, live changes nothing the stream is given.
  {PoseTune t;t.div=8;t.window=PoseTune::kWindowMax;t.lp_hz=40;t.interp=true;t.jump_lin=50;t.jump_ang=0.5f;
   LiveSim a(t,false),b(t,true);
   const auto sine=[](double s,float* q){q[0]=8.0f*float(std::sin(6.283185307*0.7*s));q[2]=12.0f*float(std::sin(6.283185307*2.1*s));
    q[3]=0.05f*float(std::sin(6.283185307*1.3*s));q[5]=0.04f*float(std::cos(6.283185307*0.4*s));return true;};
   a.run(20000,sine);b.run(20000,sine);
   require(a.log==b.log && a.s.eng==PoseStage::RUN && b.s.gaps==0 && b.s.jumps==0,"LIVE: live changed an unbroken stream");}
  // A refused jump in LIVE: the counts do not move with the jump, and the rejoin is eased.
  {PoseTune t;t.div=8;LiveSim m(t,true);
   float p[6]={0,0,10.0f,-0.04f,0,0},j[6]={0,0,10.0f,0.02f,0,0};
   m.run(4000,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   require(m.on(p),"LIVE jump case did not reach RUN");
   const size_t at=m.log.size();
   m.run(30+t.out_ms/2+t.in_ms+100,[&](double,float* q){std::memcpy(q,j,sizeof(j));return true;});
   require(m.on(j) && m.s.jumps==1 && m.s.rejoins==1,"LIVE jump did not rejoin by cross-fade");
   require(m.step(at)<=(peak(p)+peak(j))*2*8/(2*3000)+3,"LIVE jump stepped the counts");}
  // Park in LIVE with the stream alive: home exactly, parked, from any point.
  {PoseTune t;t.div=8;LiveSim m(t,true);const float p[6]={0,0,10.0f,-0.04f,0,0};
   m.run(4000,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   m.in.park=true;m.run(t.out_ms+200,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
   require(m.s.parked(m.mask),"LIVE park did not end parked");
   for(int i=0;i<6;++i)require(m.s.want[i]==0 && m.s.last[i]==0,"LIVE park is not at home");}
  // LIVE fuzz: gaps, stalls, jumps and parks; no evaluation changes a count beyond the ease bound.
  // The same sequences without live are counted too: the bound is sharp enough to see the old step.
  {const float lim6[6]={5.0f,5.0f,5.0f,0.008f,0.008f,0.008f};
   const float walk6[6]={0.1f,0.1f,0.1f,0.0002f,0.0002f,0.0002f};
   int32_t pk=0,pw=0;
   for(int sg=0;sg<64;++sg){float q[6],w[6];for(int i=0;i<6;++i){q[i]=((sg>>i)&1)?lim6[i]:-lim6[i];w[i]=((sg>>i)&1)?walk6[i]:-walk6[i];}
    pk=std::max(pk,peak(q));pw=std::max(pw,peak(w));}
   long rejoins=0,gaps=0,jumps=0,old_over=0;
   for(int k=0;k<1500;++k)for(int live=1;live>=0;--live){
    std::mt19937 rng(31002+k);auto pick=[&](int a,int b){return std::uniform_int_distribution<int>(a,b)(rng);};
    PoseTune t;t.div=uint32_t(pick(0,1)?8:2);t.in_ms=t.out_ms=pick(500,3000);
    LiveSim m(t,live!=0);float p[6]={};double silent_until=-1;
    // 2/T on the held and on the live share, both at most pk; one packet's walk (pw), half as much again for the IK.
    const int32_t bound=int32_t(std::ceil((2.0*2*pk/(t.in_ms*1e-3)*t.div*PoseTune::kTickUs*1e-6+pw)*1.5))+4;
    const auto host=[&](double s,float* q){
     if(s<silent_until)return false;
     const int r=pick(0,999);
     if(r<12){silent_until=s+pick(20,600)*1e-3;return false;}
     if(r<16)m.in.park=!m.in.park;
     for(int i=0;i<6;++i){const float d=(i<3?0.1f:0.0002f)*float(pick(-100,100))*0.01f;
      p[i]+=d;if(p[i]>lim6[i])p[i]=lim6[i];if(p[i] < -lim6[i])p[i]=-lim6[i];}
     std::memcpy(q,p,sizeof(p));
     // A jump: one packet beyond the guard (3 mm or 0.03 rad), and the host back on its walk after it.
     if(r>=20 && r<26){const int i=pick(0,5);q[i]+=(i<3?3.0f:0.03f)*(p[i]>0?-1.0f:1.0f);}
     return true;};
    m.run(6000,host);
    const int32_t s=m.step();
    if(!live){if(s>bound)++old_over;continue;}
    if(s>bound){
     std::fprintf(stderr,"LIVE fuzz %d: step %d bound %d div %u T %d\n",k,s,bound,t.div,t.in_ms);
     for(size_t e=1;e<m.log.size();++e){int32_t d=0;for(int i=0;i<6;++i)d=std::max(d,std::abs(m.log[e][i]-m.log[e-1][i]));
      if(d>bound)for(size_t z=e>3?e-3:0;z<=e+1 && z<m.log.size();++z)std::fprintf(stderr,"  eval %zu eng %g g %g b %g want0 %d want3 %d\n",z,m.ev[z][0],m.ev[z][1],m.ev[z][2],m.log[z][0],m.log[z][3]);
      if(d>bound)break;}throw std::runtime_error("LIVE fuzz: an evaluation stepped beyond the bound");}
    ++checks;rejoins+=m.s.rejoins;gaps+=m.s.gaps;jumps+=m.s.jumps;}
   require(rejoins>500 && gaps>500 && jumps>200,"LIVE fuzz did not exercise rejoins");
   require(old_over>200,"LIVE fuzz: the bound does not see the old step");
   std::printf("LIVE fuzz: 1500 sequences, %ld gaps, %ld jumps, %ld rejoins, every evaluation inside the ease bound (without live: %ld of 1500 over it)\n",gaps,jumps,rejoins,old_over);}
 }

 // Held counts outside the window (a tune changed between the stop and the start): the way in
 // is still the eased one. The window never pulls an arm to its edge in one period.
 for(int way=0;way<2;++way){
  PoseTune t;t.window=2000;t.in_ms=t.out_ms=500;
  const int32_t B[6]={6000,-6000,5000,-2500,6000,100};
  const float p[6]={0,0,2.0f,0,0,0};
  require(peak(p)>50 && peak(p)<t.window,"pose for the held start outside the window");
  Sim m(t,B);if(way==0)m.in.park=true;
  for(int i=0;i<6;++i)require(m.s.want[i]==B[i],"held start does not begin at the held counts");
  // Ease speed limit 2/T on the held share and, for a pose, on the share of the pose.
  const int32_t bound=int32_t(std::ceil(2.0*(6000+(way?peak(p):0))/(t.in_ms*1e-3)*t.div*PoseTune::kTickUs*1e-6))+2;
  int32_t jump=0,before[6];
  auto pose=[&](double,float* q){if(!way)return false;std::memcpy(q,p,sizeof(p));return true;};
  for(int ms=0;ms<1500;++ms){
   std::memcpy(before,m.s.want,sizeof(before));
   m.run(1,pose);
   for(int i=0;i<6;++i)jump=std::max(jump,std::abs(m.s.want[i]-before[i]));}
  require(jump<=bound,"held counts outside the window were pulled to it at once");
  if(way)require(m.on(p),"start from held counts outside the window did not end on the pose");
  else require(m.s.parked(m.mask) && m.zero(),"park from held counts outside the window did not end at home");}

 // ---- Build 41 (owner 2026-11-30): a lost stream HOLDS (eng HOLD), with no time limit, and the return ramps in.
 g_gap_hold=true;
 {PoseStage d;require(d.gap_hold,"build 41: the stage does not hold by default");}
 // live 1 only: the board's LIVE pose task books want as issued (31css2); without it a rebase is on stale counts (the old
 // defect the LIVE tests above show), and engine 0 (step(), live 0) is case 5 below.
 for(int live=1;live>=1;--live)for(int T:{500,3000}){
  PoseTune t;t.div=2;t.in_ms=t.out_ms=T;
  // 1. RUN on P, then 5 s of silence: HOLD from one evaluation after gap_ms, the counts never move.
  auto mk=[&](){return LiveSim(t,live!=0);};
  LiveSim m=mk();const float P[6]={0,0,20.0f,0,0,0},Q[6]={3,-2,12,0.010f,-0.008f,0.012f};
  m.run(2*T+500,[&](double,float* q){std::memcpy(q,P,sizeof(P));return true;});
  require(m.on(P),"build 41: no RUN on P");
  const std::array<int32_t,6> held=m.log.back();
  m.quiet(t.gap_ms+2);
  require(m.s.eng==PoseStage::HOLD && m.s.frozen && m.s.gaps==1 && m.s.jumps==0,"build 41: silence did not hold");
  const size_t h0=m.log.size();m.quiet(5000);
  for(size_t k=h0>40?h0-40:0;k<m.log.size();++k)require(m.log[k]==held,"build 41: the counts moved in a hold");
  require(m.s.eng==PoseStage::HOLD && m.s.g.x==1.0f && m.s.b.x==0 && m.s.rejoins==0,"build 41: hold left after 5 s");
  // 2. The stream returns at Q (every axis differs): BRAKE, rebase on the held counts, RAMP_IN over in_ms. Each evaluation
  //    inside the ease speed bound 2/T on the held and on the pose share, the second difference inside 4/T^2 of them
  //    (with 3 counts for the rounding and the IK); it ends exactly on Q.
  m.phase=m.now;const size_t r0=m.log.size()-1;
  m.run(T+300,[&](double,float* q){std::memcpy(q,Q,sizeof(Q));return true;});
  require(m.on(Q) && m.s.rejoins==1 && m.s.gaps==1 && (m.visited&(1<<PoseStage::BRAKE)) && (m.visited&(1<<PoseStage::HOLD)),"build 41: no rejoin from the hold to Q");
  int32_t c[6];ik(Q,c);
  const double dt=t.div*PoseTune::kTickUs*1e-6,Ts=T*1e-3;
  for(int i=0;i<6;++i){
   const double span=std::abs(held[i])+std::abs(c[i]);
   const double vb=2.0*span/Ts*dt*1.02+3,ab=4.0*span/(Ts*Ts)*dt*dt*1.5+3;
   int32_t vmax=0,amax=0;
   for(size_t k=r0+1;k<m.log.size();++k){vmax=std::max(vmax,std::abs(m.log[k][i]-m.log[k-1][i]));
    if(k>=r0+2)amax=std::max(amax,std::abs(m.log[k][i]-2*m.log[k-1][i]+m.log[k-2][i]));}
   require(m.log[r0+1][i]-m.log[r0][i]==0 || std::abs(m.log[r0+1][i]-m.log[r0][i])<=int32_t(4.0*span/(Ts*Ts)*dt*dt*2+3),"build 41: the first evaluation of the return stepped");
   if(vmax>vb || amax>ab){std::fprintf(stderr,"axis %d live %d T %d: speed %d (bound %.1f) accel %d (bound %.1f)\n",i,live,T,vmax,vb,amax,ab);
    throw std::runtime_error("build 41: the return left the ease bounds");}
   if(i==2 && live==1)std::printf("build 41 hold+return T %d ms: axis 2 held %d -> %d, largest change %d counts/eval (bound %.1f), second difference %d (bound %.1f)\n",T,held[i],c[i],vmax,vb,amax,ab);}
 }
 // 3. Lost in the middle of a RAMP_IN: g and b brake to rest (deceleration 4/T^2 of out_ms), then the counts stand.
 {PoseTune t;t.div=2;t.in_ms=t.out_ms=3000;LiveSim m(t,true);const float P[6]={0,0,20.0f,0,0,0};
  m.run(1000,[&](double,float* q){std::memcpy(q,P,sizeof(P));return true;});
  require(m.s.eng==PoseStage::RAMP_IN && m.s.g.x>0.05f && m.s.g.x<0.95f,"build 41: not inside the ramp in");
  m.quiet(t.gap_ms+2);require(m.s.eng==PoseStage::HOLD,"build 41: a loss in the ramp in did not hold");
  const size_t a=m.log.size();m.quiet(3000);
  require(m.s.g.v==0 && m.s.b.v==0,"build 41: the hold did not bring the ease to rest");
  const std::array<int32_t,6> rest=m.log.back();
  for(size_t k=m.log.size()-500;k<m.log.size();++k)require(m.log[k]==rest,"build 41: counts moved after the brake");
  int32_t c[6];ik(P,c);int32_t big=0;for(int i=0;i<6;++i)big=std::max(big,std::abs(c[i]));
  require(m.step(a)<=int32_t(std::ceil(2.0*big/3.0*t.div*PoseTune::kTickUs*1e-6))+2,"build 41: the brake stepped");}
 // 4. A refused jump in RUN holds too (no motion with the jump); a park from a hold eases home.
 {PoseTune t;t.div=2;LiveSim m(t,true);float p[6]={0,0,10.0f,-0.04f,0,0},j[6]={0,0,10.0f,0.02f,0,0};
  m.run(4000,[&](double,float* q){std::memcpy(q,p,sizeof(p));return true;});
  require(m.on(p),"build 41: jump case did not reach RUN");const std::array<int32_t,6> at=m.log.back();
  m.run(10,[&](double,float* q){std::memcpy(q,j,sizeof(j));return true;});m.quiet(4);   // one packet beyond the guard, then nothing
  require(m.s.eng==PoseStage::HOLD && m.s.jumps==1 && m.log.back()==at,"build 41: a jump was not held");
  m.quiet(2000);require(m.log.back()==at,"build 41: the jump hold moved");
  m.in.park=true;m.quiet(t.out_ms+300);
  require(m.s.parked(m.mask),"build 41: a park from a hold did not end at home");for(int i=0;i<6;++i)require(m.s.want[i]==0 && m.s.last[i]==0,"build 41: a park from a hold is not at home");}
 // 5. Engine 0 (COM:POSE, step() issues): the hold issues nothing, the return is eased the same way.
 {PoseTune t;t.in_ms=t.out_ms=500;Sim m(t);const float P[6]={0,0,5.0f,0,0,0},Q[6]={1,-0.5f,-3,0.004f,-0.003f,0.005f};
  m.run(1500,[&](double,float* q){std::memcpy(q,P,sizeof(P));return true;});require(m.on(P),"build 41: engine 0 not on P");
  const std::array<int32_t,6> at=m.log.back();m.quiet(3000);
  require(m.s.eng==PoseStage::HOLD && m.log.back()==at,"build 41: engine 0 moved in a hold");
  m.tick_step=0;m.phase=m.now;m.run(1500,[&](double,float* q){std::memcpy(q,Q,sizeof(Q));return true;});
  require(m.on(Q) && m.s.rejoins==1,"build 41: engine 0 did not rejoin");
  require(m.tick_step<=int32_t(std::ceil(2.0*(peak(P)+peak(Q))/0.5*PoseTune::kTickUs*1e-6))+2,"build 41: engine 0 return stepped");}
 // 6. LIVE fuzz with the hold: gaps, stalls, jumps, parks: no evaluation beyond the ease bound.
 {const float lim6[6]={5.0f,5.0f,5.0f,0.008f,0.008f,0.008f};int32_t pk=0,pw=0;
  const float walk6[6]={0.1f,0.1f,0.1f,0.0002f,0.0002f,0.0002f};
  for(int sg=0;sg<64;++sg){float q[6],w[6];for(int i=0;i<6;++i){q[i]=((sg>>i)&1)?lim6[i]:-lim6[i];w[i]=((sg>>i)&1)?walk6[i]:-walk6[i];}pk=std::max(pk,peak(q));pw=std::max(pw,peak(w));}
  long holds=0,rejoins=0;
  for(int k=0;k<800;++k){std::mt19937 rng(41002+k);auto pick=[&](int a,int b){return std::uniform_int_distribution<int>(a,b)(rng);};
   PoseTune t;t.div=uint32_t(pick(0,1)?8:2);t.in_ms=t.out_ms=pick(500,3000);LiveSim m(t,true);float p[6]={};double silent_until=-1;
   const int32_t bound=int32_t(std::ceil((2.0*2*pk/(t.in_ms*1e-3)*t.div*PoseTune::kTickUs*1e-6+pw)*1.5))+4;
   int hv=0;
   m.run(6000,[&](double s,float* q){
    if(m.s.eng==PoseStage::HOLD)hv=1;
    if(s<silent_until)return false;const int r=pick(0,999);
    if(r<12){silent_until=s+pick(20,2000)*1e-3;return false;}
    if(r<14)m.in.park=!m.in.park;
    for(int i=0;i<6;++i){const float d=(i<3?0.1f:0.0002f)*float(pick(-100,100))*0.01f;p[i]+=d;if(p[i]>lim6[i])p[i]=lim6[i];if(p[i] < -lim6[i])p[i]=-lim6[i];}
    std::memcpy(q,p,sizeof(p));if(r>=20 && r<26){const int i=pick(0,5);q[i]+=(i<3?3.0f:0.03f)*(p[i]>0?-1.0f:1.0f);}return true;});
   require(m.step()<=bound,"build 41: LIVE fuzz with the hold stepped beyond the ease bound");
   holds+=hv;rejoins+=m.s.rejoins;++checks;}
  require(holds>400 && rejoins>300,"build 41: the hold fuzz did not exercise holds and rejoins");
  std::printf("build 41 hold fuzz: 800 sequences, %ld with a hold, %ld rejoins, every evaluation inside the ease bound\n",holds,rejoins);}
 // 7. The test-only switch still gives the build-40 rule (the tests above it rely on it).
 {g_gap_hold=false;PoseTune t;LiveSim m(t,true);const float P[6]={0,0,10.0f,0,0,0};
  m.run(7000,[&](double,float* q){std::memcpy(q,P,sizeof(P));return true;});m.quiet(t.gap_ms+2);
  require(m.s.eng==PoseStage::RAMP_OUT,"gap_hold false is not the build-40 rule");g_gap_hold=true;}

 std::printf("PASS R14 pose stage: %d checks; hold, interpolation, even issue, low-pass, slew, lead, window, rate cap, driven-axis mask, "
             "ease, start, transparency, gap, rejoin, jump, held start, park, fuzz, LIVE rejoin (31css2), build 41 hold and ramp in\n",checks);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"FAIL %s\n",e.what());return 1;}}
