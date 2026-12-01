// R14 graceful engagement, stage layer: one named case per row of the start / stop / return
// scenario matrix, on r14::PoseStage alone (six driven axes, the real IK, no hardware).
//
// Every case records the issued counts of all six axes at the end of every stage period and
// checks them with the same helper:
//   NO SNAP    the count change of a period, its second difference and the change of travel
//              between adjacent 50 ms windows stay inside a bound derived from in_ms / out_ms
//              (ease speed 2/T, acceleration 4/T^2) and the counts involved (held counts plus the
//              slope of IK(g * pose) over g). The bound has to be below the count-rate cap, so
//              the cap itself is never what makes a case pass (the rows whose documented limit
//              is the cap say so in their line: bound=...(ratecap)).
//              The first period after a start, return or re-arm is checked on its own.
//   END        engagement state, gains, counters (gaps, jumps, rejoins) and the counts.
//   REFERENCE  the stage has no reference flag; at this layer it is the zero of the counts and
//              what the stage holds on to: the held counts B, the frozen pose s, parked().
// One line per case: SCENARIO <row id> <name> PASS|FAIL max_step=<counts/ms> ...
// Arguments: row ids or names to run only those. R14_ENGAGE_TRACE=1 prints the first offender.
//
// Build 41 (owner 2026-11-30): a lost stream HOLDS (PoseStage HOLD: frozen, g and b braked to rest, the counts
// standing, no time limit) instead of easing home (RAMP_OUT); the return is the same brake / re-base / ramp in
// from the held counts. Every Sim takes PoseStage::gap_hold from g_gap_hold (true: the firmware's rule). The
// shared pieces (silence_to, to_third) wait for the lost state of the rule in force (HOLD, or RAMP_OUT under the
// old rule). Rows rewritten for the hold say "Build 41" in a comment and in their ref= text. Rows whose subject
// is ease-out mechanics a gap can no longer reach (a return inside a gap's ramp out, a stage parked by a gap) run
// under the build-40 rule (g_gap_hold false) through legacy<>: their line carries note=legacy_build40_gap_rule;
// they stay as the regression of the RAMP_OUT / BRAKE arithmetic, which a park and the hold's brake still use.
#include "R14PoseStage.h"
#include "R14CueStage.h"
#include "AxisScaling.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
using r14::Ease;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;
static StewartConfig cfg;
static float home_a[6];
// Same arithmetic as the commissioning ops in StepDirRuntime.cpp.
static int ik(const float* pose,int32_t* counts){
 float a[6];int limited=0;calculateAllServoAngles(pose,&cfg,a);
 for(int i=0;i<6;++i){
  if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
  counts[i]=(int32_t)lroundf((a[i]-home_a[i])*(float)IK_RAD_TO_DEG*cfg.steps_per_degree);}
 return limited;}
// The same, not rounded: for the slope of the counts over the engagement gain.
static void ikf(const float* pose,double* counts){
 float a[6];calculateAllServoAngles(pose,&cfg,a);
 for(int i=0;i<6;++i)counts[i]=double(a[i]-home_a[i])*double(IK_RAD_TO_DEG)*double(cfg.steps_per_degree);}
static int32_t peak(const float* p){int32_t c[6];ik(p,c);int32_t m=0;for(int i=0;i<6;++i)m=std::max(m,std::abs(c[i]));return m;}
// The stage as it was before engagement existed, word for word as in test_r14_pose_stage.cpp:
// the transparency baseline.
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
struct Rec { std::array<int32_t,6> last{},want{}; uint8_t eng=0; bool frozen=false; float g=0,b=0; };
// Build 41: the gap rule of every Sim made (PoseStage::gap_hold); legacy<> sets it false around a build-40 row.
static bool g_gap_hold=true;
static bool g_legacy_part=false;   // a part of a row ran under the build-40 rule (its line says so)
struct LegacyGap {bool was;LegacyGap():was(g_gap_hold){g_gap_hold=false;g_legacy_part=true;} ~LegacyGap(){g_gap_hold=was;}};
// A host that sends a pose every interval while its function says so, and the stage ticked at
// 500 us as the firmware does: evaluate every div ticks, step every driven axis every tick.
struct Sim {
 PoseStage s;PoseInput in;int64_t now=0,phase=0,interval=10000;uint32_t n=0,sent=0,seen=0;uint8_t mask;
 std::vector<Rec> log;                     // end of every stage period
 int visited=0;                            // one bit per engagement state seen
 int32_t tick_step=0,over=0,lag=0;         // largest issued change in one tick; largest |count|; largest |want-last| at a period end
 bool finite=true;                         // s and l stayed finite
 int64_t extra=0;                          // time the next tick comes late by (see stall)
 was::PoseStage* ref=nullptr;long ref_int=0,ref_flt=0,ref_eng=0;
 explicit Sim(const PoseTune& t,const int32_t* pos=nullptr,uint8_t m=0x3f):mask(m){
  const int32_t zero[6]={};s.start(t,pos?pos:zero,m);s.gap_hold=g_gap_hold;}
 // Build 41: the state a lost stream goes to under the rule in force.
 int lost_eng() const {return s.gap_hold?PoseStage::HOLD:PoseStage::RAMP_OUT;}
 bool lost() const {return s.eng==lost_eng() && s.frozen;}
 double dt() const {return double(PoseTune::kTickUs*s.tune.div)*1e-6;}
 size_t per50() const {return size_t(50000/(PoseTune::kTickUs*s.tune.div));}
 int32_t cap() const {return int32_t(int64_t(s.tune.rate)*PoseTune::kTickUs*s.tune.div/1000000);}  // rate cap per period
 void send(const float* p){
  for(int i=0;i<6;++i){in.from[i]=s.u[i];in.in[i]=p[i];}
  in.t0=now;in.dur=interval;++in.seq;++sent;}
 void tick(){
  if(n%s.tune.div==0){
   s.evaluate(in,now,ik,mask);visited|=1<<s.eng;seen=sent;
   for(int i=0;i<6;++i)if(!std::isfinite(s.s[i]) || !std::isfinite(s.l[i]))finite=false;
   if(ref){
    ref->evaluate(in,now,ik,mask);
    if(std::memcmp(s.want,ref->want,sizeof(ref->want)) || std::memcmp(s.share,ref->share,sizeof(ref->share)) || s.limited!=ref->limited)++ref_int;
    if(std::memcmp(s.l,ref->l,sizeof(ref->l)) || std::memcmp(s.s,ref->s,sizeof(ref->s)) || std::memcmp(s.v,ref->v,sizeof(ref->v)))++ref_flt;
    if(s.eng!=PoseStage::RUN)++ref_eng;}}
  Rec r;
  for(int i=0;i<6;++i){
   const int32_t before=s.last[i];
   if((mask>>i)&1){
    s.step(i,PoseTune::kTickUs+extra);
    if(ref && ref->step(i,PoseTune::kTickUs)!=s.last[i])++ref_int;}
   r.last[i]=s.last[i];r.want[i]=s.want[i];
   if(std::abs(r.last[i]-before)>tick_step)tick_step=std::abs(r.last[i]-before);
   if(std::abs(r.last[i])>over)over=std::abs(r.last[i]);
   if(((mask>>i)&1) && std::abs(s.want[i])>over)over=std::abs(s.want[i]);}
  now+=PoseTune::kTickUs;extra=0;
  if(++n%s.tune.div==0){
   r.eng=s.eng;r.frozen=s.frozen;r.g=s.g.x;r.b=s.b.x;
   for(int i=0;i<6;++i)if((mask>>i)&1)lag=std::max(lag,std::abs(s.want[i]-s.last[i]));
   log.push_back(r);}}
 template<class F> void run_us(int64_t us,F pose){
  for(const int64_t end=now+us;now<end;){
   if((now-phase)%interval==0){float p[6]={};if(pose((now-phase)*1e-6,p))send(p);}
   tick();}}
 template<class F> void run(int ms,F pose){run_us(int64_t(ms)*1000,pose);}
 // Up to the end of the k-th stage period from here.
 template<class F> void periods(int k,F pose){const size_t goal=log.size()+size_t(k);while(log.size()<goal)run_us(PoseTune::kTickUs,pose);}
 void quiet(int ms){run(ms,[](double,float*){return false;});}
 // The tick callback held up for us: no tick runs, the host goes on sending (only the freshest
 // packet is there afterwards), and the next tick sees the longer time since the last one.
 template<class F> void stall(int64_t us,F pose){
  const int64_t end=now+us;
  for(int64_t b=now;b<end;b+=PoseTune::kTickUs)
   if((b-phase)%interval==0){now=b;float p[6]={};if(pose((now-phase)*1e-6,p))send(p);}
  now=end;extra+=us;}
 // Asked for and issued exactly these counts on every driven axis.
 bool at(const int32_t* c) const {
  for(int i=0;i<6;++i)if(s.want[i]!=c[i] || (((mask>>i)&1) && s.last[i]!=c[i]))return false;
  return true;}
 bool on(const float* p) const {int32_t c[6];ik(p,c);return at(c) && s.eng==PoseStage::RUN;}   // in RUN on IK(p)
 bool following() const {int32_t c[6];ik(s.l,c);return at(c) && s.eng==PoseStage::RUN && s.g.r==0 && s.b.x==0;}
 bool zero() const {for(int i=0;i<6;++i)if(s.last[i]!=0 || s.want[i]!=0)return false;return true;}
 bool pose_is(const float* p) const {return std::memcmp(s.s,p,sizeof(s.s))==0;}
};
// Raw mode (rev 11 rows, stage_cue_rows.inc): while g_cue is set, every packet of a held pose
// goes out as its telemetry frame through that cue stage.
namespace r14 { class CueStage; }
static r14::CueStage* g_cue=nullptr;static uint32_t g_cue_n=0;static int64_t g_cue_t=0;
static bool cue_hold(const float* p,float* q);
struct Hold {const float* p;bool operator()(double,float* q) const {if(g_cue)return cue_hold(p,q);std::memcpy(q,p,6*sizeof(float));return true;}};
static bool none(double,float*){return false;}
// Slope and curvature of the counts over the engagement gain: max |d IK(g p)/dg| and
// max |d2 IK(g p)/dg2| over g in 0..1 and the six axes, in counts.
struct Shape {double S=0,C=0;};
static Shape shape(const float* p){
 const int N=40;double c[N+1][6];Shape sh;
 for(int k=0;k<=N;++k){float q[6];for(int i=0;i<6;++i)q[i]=p[i]*float(k)/float(N);ikf(q,c[k]);}
 for(int i=0;i<6;++i){
  for(int k=0;k<N;++k)sh.S=std::max(sh.S,std::fabs(c[k+1][i]-c[k][i])*N);
  for(int k=1;k<N;++k)sh.C=std::max(sh.C,std::fabs(c[k+1][i]-2*c[k][i]+c[k-1][i])*N*N);}
 return sh;}
static Shape both(const Shape& a,const Shape& b){Shape s;s.S=std::max(a.S,b.S);s.C=std::max(a.C,b.C);return s;}
// What one stage period may do to the counts: change, second difference, change of travel
// between two adjacent 50 ms windows. A negative dd or bend is not checked.
struct Bound {int32_t step=0,dd=0,bend=0;bool capped=false;};
// counts = round(b * B) + IK(g * pose): the eases move at no more than 2/T with acceleration
// 4/T^2 (twice that in the landing period), so the counts move at (|B| + S) * 2/T and bend by
// (|B| + S) * 4/T^2 + C * (2/T)^2. Two rounded terms: 2 counts on a change, 4 on a second difference.
// With a lead the pose given to the IK is g * pose + lead * d(g * pose)/dt: the speed of the
// counts gains lead * a * S, and every change of the ease acceleration (2a at most) becomes a
// change of speed of lead * 2a * S, spread over lead_tau by the rate smoothing.
static Bound ease_bound(const Sim& m,double held,const Shape& sh,int T_ms){
 const double T=T_ms*1e-3,v=2.0/T,a=4.0/(T*T),dt=m.dt(),W=double(m.per50())*dt,acc=(held+sh.S)*a+sh.C*v*v;
 const double lead=m.s.tune.lead,tau=m.s.tune.lead_tau;
 Bound b;
 b.step=int32_t(std::ceil((held+sh.S)*v*dt*1.05+lead*a*sh.S*dt))+2;
 b.dd=int32_t(std::ceil(acc*dt*dt*2.0+lead*2.0*a*sh.S*dt*(dt/(tau+dt))))+4;
 b.bend=int32_t(std::ceil(acc*W*W*1.1+lead*2.0*a*sh.S*W))+3;
 return b;}
static Bound wider(const Bound& a,const Bound& b){Bound r;r.step=std::max(a.step,b.step);r.dd=std::max(a.dd,b.dd);r.bend=std::max(a.bend,b.bend);r.capped=a.capped||b.capped;return r;}
// What the stream itself does to the counts while the stage is in RUN, measured over [a,e).
struct Stream {int32_t step=0,dd=0,bend=0;};
static Stream stream_of(const Sim& m,size_t a,size_t e){
 Stream s;const size_t w=m.per50();const auto& L=m.log;
 for(int i=0;i<6;++i){
  for(size_t k=a+1;k<e;++k)s.step=std::max(s.step,std::abs(L[k].last[i]-L[k-1].last[i]));
  for(size_t k=a+2;k<e;++k)s.dd=std::max(s.dd,std::abs(L[k].last[i]-2*L[k-1].last[i]+L[k-2].last[i]));
  for(size_t k=a;k+2*w<e;++k)s.bend=std::max(s.bend,std::abs(L[k+2*w].last[i]-2*L[k+w].last[i]+L[k].last[i]));}
 return s;}
// Ease bound of a stream scaled by g: the stream's own motion plus the cross term 2 g' s'.
// halts: the host stops sending in the middle of the motion. The pose stays where the last
// packet left it, so the stream's own speed ends there and then; that is the host's doing and
// is allowed for as one stream step of speed.
static Bound with_stream(Bound b,const Sim& m,const Stream& st,int T_ms,bool halts=false){
 const double v=2.0/(T_ms*1e-3),dt=m.dt(),w=double(m.per50());
 b.step+=st.step;
 b.dd+=st.dd+int32_t(std::ceil(2.0*v*dt*st.step));
 b.bend+=st.bend+int32_t(std::ceil(2.0*v*w*dt*st.step*w));
 if(halts){
  // The lead on the stream's speed (lead * speed, in counts) is given back as well, over lead_tau.
  const double lead=m.s.tune.lead,tau=m.s.tune.lead_tau,back=lead*st.step/dt;
  b.dd+=st.step+int32_t(std::ceil(back*dt/(tau+dt)));b.bend+=int32_t(st.step*w)+int32_t(std::ceil(back));}
 return b;}
// First period of an ease from rest: 4/T^2 * dt^2 of the counts, rounded. 0 at 1 kHz.
static int32_t rest_allow(const Sim& m,double counts,int T_ms){
 const double T=T_ms*1e-3,dt=m.dt();return int32_t(std::floor(1.5*counts*4.0/(T*T)*dt*dt+0.5));}
// Largest distance of the first recorded period from the counts the stage was started at.
static long first_out(const Sim& m,const int32_t* base=nullptr){
 long d=0;if(m.log.empty())return 1000000;
 for(int i=0;i<6;++i){const int32_t e=base?base[i]:0;
  d=std::max<long>(d,std::abs(m.log[0].last[i]-e));d=std::max<long>(d,std::abs(m.log[0].want[i]-e));}
 return d;}
static const char* eng_name(int e){static const char* n[]={"PARKED","RAMP_IN","RUN","RAMP_OUT","BRAKE","HOLD"};return e>=0 && e<6?n[e]:"?";}
static bool trace(){static const bool on=std::getenv("R14_ENGAGE_TRACE")!=nullptr;return on;}

struct Case {
 const char* id="";const char* name="";
 int checks=0,fails=0,rigs=0;std::string why,end="-",ref="-",note;
 double max_step=0,bound=0;long max_dd=0,max_bend=0,max_first=-1,max_over=0;bool defaults=false,capped=false;
 double ret50=-1,join50=-1;   // largest count change per ms in the 50 ms after the first returning packet / after the re-base
 void after(const Sim& m,size_t ret,size_t rebase){
  const double ms=m.dt()*1e3;const size_t w=m.per50();
  const auto win=[&](size_t a){double mx=0;
   for(int i=0;i<6;++i)for(size_t k=std::max<size_t>(a,1);k<a+w && k<m.log.size();++k)mx=std::max(mx,std::abs(m.log[k].last[i]-m.log[k-1].last[i])/ms);
   return mx;};
  if(ret)ret50=std::max(ret50,win(ret));
  if(rebase)join50=std::max(join50,win(rebase));}
 void req(bool ok,const char* what){
  ++checks;
  if(!ok && trace())std::fprintf(stderr,"  %s rig %d: %s\n",id,rigs,what);
  if(!ok){++fails;if(why.size()<400 && why.find(what)==std::string::npos){if(!why.empty())why+="; ";why+=what;}}}
 // Counts every rig; a rig on the production engagement times marks the case.
 void tune(const PoseTune& t){
  ++rigs;req(t.valid(),"setup: tune invalid");
  const PoseTune d;if(t.in_ms==d.in_ms && t.out_ms==d.out_ms && t.gap_ms==d.gap_ms)defaults=true;}
 // NO SNAP over the periods [a,e) of the log.
 void path(const Sim& m,size_t a,size_t e,const Bound& b,const char* what="path"){
  const auto& L=m.log;if(e>L.size())e=L.size();
  const size_t w=m.per50();const double ms=m.dt()*1e3;
  bool so=true,dok=true,bo=true;
  for(int i=0;i<6;++i){
   for(size_t k=std::max<size_t>(a,1);k<e;++k){
    const int32_t d=std::abs(L[k].last[i]-L[k-1].last[i]);
    if(d/ms>max_step)max_step=d/ms;
    if(d>b.step){if(so && trace())std::fprintf(stderr,"  %s %s: step %d > %d at period %zu axis %d (%s g %g b %g)\n",id,what,d,b.step,k,i,eng_name(L[k].eng),L[k].g,L[k].b);so=false;}}
   for(size_t k=a+2;k<e;++k){
    const int32_t d=std::abs(L[k].last[i]-2*L[k-1].last[i]+L[k-2].last[i]);
    if(d>max_dd)max_dd=d;
    if(b.dd>=0 && d>b.dd){if(dok && trace())std::fprintf(stderr,"  %s %s: second difference %d > %d at period %zu axis %d (%s g %g b %g)\n",id,what,d,b.dd,k,i,eng_name(L[k].eng),L[k].g,L[k].b);dok=false;}}
   for(size_t k=a;k+2*w<e;++k){
    const int32_t d=std::abs(L[k+2*w].last[i]-2*L[k+w].last[i]+L[k].last[i]);
    if(d>max_bend)max_bend=d;
    if(b.bend>=0 && d>b.bend){if(bo && trace())std::fprintf(stderr,"  %s %s: bend %d > %d at period %zu axis %d (%s g %g b %g)\n",id,what,d,b.bend,k+w,i,eng_name(L[k+w].eng),L[k+w].g,L[k+w].b);bo=false;}}}
  if(b.step/ms>bound)bound=b.step/ms;
  if(b.capped)capped=true;
  else req(b.step<m.cap(),"setup: the ease bound is not below the count-rate cap, the cap would hide a snap");
  req(so,"NO SNAP: a period stepped beyond the ease bound");
  req(dok,"NO SNAP: second difference of the counts beyond the acceleration bound");
  req(bo,"NO SNAP: speed stepped (50 ms windows) beyond the acceleration bound");}
 // First period after a start, return or re-arm: counts moved against what the ease allows.
 void first(long moved,long allowed,const char* what){
  if(moved>max_first)max_first=moved;
  req(moved<=allowed,what);}
 // Largest change of any issued count or target in period k against the period before.
 static long delta(const Sim& m,size_t k){
  long d=0;if(k==0 || k>=m.log.size())return 0;
  for(int i=0;i<6;++i){
   d=std::max<long>(d,std::abs(m.log[k].last[i]-m.log[k-1].last[i]));
   d=std::max<long>(d,std::abs(m.log[k].want[i]-m.log[k-1].last[i]));}
  return d;}
 void counters(const Sim& m,uint32_t gaps,uint32_t jumps,uint32_t rejoins){
  req(m.s.gaps==gaps && m.s.jumps==jumps && m.s.rejoins==rejoins,"END: gaps / jumps / rejoins are not as designed");
  if(m.s.gaps!=gaps || m.s.jumps!=jumps || m.s.rejoins!=rejoins){
   char t[96];std::snprintf(t,sizeof(t)," [counters g%u j%u r%u, expected g%u j%u r%u]",m.s.gaps,m.s.jumps,m.s.rejoins,gaps,jumps,rejoins);
   if(why.size()<400)why+=t;}}
 void ended(const Sim& m){
  char t[64];std::snprintf(t,sizeof(t),"%s/g%u/j%u/r%u",eng_name(m.s.eng),m.s.gaps,m.s.jumps,m.s.rejoins);end=t;}
 void parked(const Sim& m){
  req(m.s.parked(m.mask) && m.s.eng==PoseStage::PARKED && m.zero(),"END: not parked with all six counts at 0");
  req(m.s.g.x==0 && m.s.b.x==0 && m.s.g.v==0 && m.s.b.v==0,"END: parked gains or their speeds are not zero");}
 // Build 41: the end of a lost stream under the rule in force: held at rest (HOLD, frozen, both eases braked to
 // rest), or parked under the build-40 rule.
 void settled(const Sim& m){
  if(!m.s.gap_hold){parked(m);return;}
  req(m.s.eng==PoseStage::HOLD && m.s.frozen && m.s.g.v==0 && m.s.b.v==0 && !m.s.parked(m.mask),"END: not held at rest after the loss (HOLD, frozen, ease braked)");}
 void running(const Sim& m,const float* p){
  req(m.on(p),"END: not in RUN on IK(pose) exactly");
  req(m.s.g.r==0 && m.s.g.x==1.0f && m.s.b.x==0,"END: RUN gains are not g = 1, b = 0");}
 void print() const {
  std::printf("SCENARIO %s %s %s max_step=%.2f counts/ms bound=%.2f(%s) max_dd=%ld bend50=%ld first=%ld ret50=%.2f join50=%.2f defaults=%d rigs=%d checks=%d end=%s ref=%s%s%s%s%s\n",
   id,name,fails?"FAIL":"PASS",max_step,bound,capped?"ratecap":"ease",max_dd,max_bend,max_first,ret50,join50,defaults?1:0,rigs,checks,
   end.c_str(),ref.c_str(),note.empty()?"":" ",note.c_str(),fails?" why=":"",fails?why.c_str():"");}
};

// ---------------------------------------------------------------- shared pieces
static const float kHome[6]={0,0,0,0,0,0};
static const float kP20[6]={0,0,20,0,0,0};
static float kHeaveUp[6],kHeaveDown[6],kMixed[6],kRoll[6];   // full-window poses, set in main
static const int32_t kHeld[6]={-170,1332,1992,-1605,1087,387};
static int32_t held_max(const int32_t* B){int32_t m=0;for(int i=0;i<6;++i)m=std::max(m,std::abs(B[i]));return m;}
// Shortened engagement at the slowest stage period; the rate cap is opened so the ease bound
// stays below it.
static PoseTune fast(){PoseTune t;t.in_ms=500;t.out_ms=500;t.gap_ms=30;t.div=8;t.rate=200000;return t;}
// Largest k * dir whose peak count stays at or below target.
static void scale_to(const float* dir,int32_t target,float* out){
 float best[6]={};
 for(int k=1;k<=4000;++k){
  float p[6];for(int i=0;i<6;++i)p[i]=dir[i]*float(k)/4000.0f;
  if(peak(p)>target)break;
  std::memcpy(best,p,sizeof(best));}
 std::memcpy(out,best,sizeof(best));}
static void clamp_ik(const float* p,int32_t window,int32_t* c){
 ik(p,c);for(int i=0;i<6;++i){if(c[i]>window)c[i]=window;if(c[i] < -window)c[i]=-window;}}
// Stream a constant pose from a fresh start until the stage is in RUN on it.
static void to_run(Case& c,Sim& m,const float* p,int extra_ms=500){
 m.run(m.s.tune.in_ms+extra_ms,Hold{p});
 c.req(m.on(p) && m.s.g.r==0 && m.s.b.x==0,"setup: the stream did not reach RUN on its pose");}
// Silence until the given percentage of the ramp out (the last packet was one interval ago). Build 41: under the
// hold rule the same time is spent in the hold (the counts stand once it has braked).
static void silence_to(Case& c,Sim& m,int pct){
 for(int guard=0;guard<2000 && m.s.eng!=m.lost_eng();++guard)m.periods(1,none);
 m.quiet(m.s.tune.out_ms*pct/100);
 c.req(m.lost(),m.s.gap_hold?"setup: silence did not start a frozen hold":"setup: silence did not start a frozen ramp out");}
struct Rj {size_t ret=0,third=0,rebase=0,run=0;int brake_periods=0;long rebase_step=0,brake_dd=0;bool from_parked=false,done=false;};
// The return of a stream into a ramp out, up to the evaluation that has seen the third packet:
// until then the stage must stay in the ramp out (or parked), frozen on the old pose, and with a
// silent twin given, on exactly the twin's counts. `already` packets of the run were sent before.
template<class F> static Rj to_third(Case& c,Sim& m,F pose,int32_t dd_allow,Sim* twin=nullptr,int already=0){
 Rj r;float fs[6];std::memcpy(fs,m.s.s,sizeof(fs));
 c.req(m.lost() || m.s.eng==PoseStage::PARKED,"return: the stage is not in a frozen ramp out / hold or parked");
 const uint32_t sent0=m.sent-uint32_t(already);
 if(!already)m.phase=m.now;
 r.ret=m.log.size();
 bool pre=true,same=true,cont=true;int eng_before=m.s.eng;
 for(int guard=0;guard<2000;++guard){
  eng_before=m.s.eng;
  m.periods(1,pose);if(twin)twin->periods(1,none);
  const size_t k=m.log.size()-1;
  if(m.seen-sent0>=3)break;
  if(!(m.lost() || m.s.eng==PoseStage::PARKED) || !m.pose_is(fs))pre=false;
  if(twin && (m.log[k].last!=twin->log.back().last || m.log[k].want!=twin->log.back().want))same=false;
  if(k>=2)for(int i=0;i<6;++i)if(std::abs(m.log[k].last[i]-2*m.log[k-1].last[i]+m.log[k-2].last[i])>dd_allow)cont=false;}
 r.third=m.log.size()-1;r.from_parked=eng_before==PoseStage::PARKED;
 c.req(pre,"return: one or two packets changed the state, or the frozen pose was replaced");
 c.req(cont,"NO SNAP: the first packets of a return changed the speed of the counts");
 if(twin){c.req(same,"NO SNAP: the counts differ from the silent twin before the third good packet");c.first(same?0:1,0,"NO SNAP: first count change after the return is not zero");}
 if(r.from_parked)c.req(m.s.eng==PoseStage::RAMP_IN,"return: the third good packet did not engage a parked stage");
 else c.req(m.s.eng==PoseStage::BRAKE && m.s.frozen && m.pose_is(fs),"return: the third good packet did not start a frozen brake");
 return r;}
// From the brake (or the ramp in of a parked stage) through the re-base to RUN. target, when
// given, is the constant pose the stage must end on; stop_g ends early inside the ramp in.
// With a silent twin given, brake_dd is the largest second difference of (counts - twin counts)
// over the brake: what the brake alone does to the speed in one period.
template<class F> static void finish_(Case& c,Sim& m,Rj& r,F pose,const float* target,float stop_g,Sim* twin){
 const PoseTune& t=m.s.tune;const uint32_t rj0=m.s.rejoins;
 float fs[6];std::memcpy(fs,m.s.s,sizeof(fs));
 if(!r.from_parked){
  bool held=true;const int limit=int(t.out_ms*0.5e-3/m.dt())+4;
  while(m.s.eng==PoseStage::BRAKE && r.brake_periods<=limit){
   if(!m.s.frozen || !m.pose_is(fs))held=false;
   m.periods(1,pose);++r.brake_periods;
   if(twin){
    twin->periods(1,none);const size_t k=m.log.size()-1;
    if(k>=2 && twin->log.size()==m.log.size())for(int i=0;i<6;++i){
     const long d0=m.log[k].last[i]-twin->log[k].last[i],d1=m.log[k-1].last[i]-twin->log[k-1].last[i],d2=m.log[k-2].last[i]-twin->log[k-2].last[i];
     r.brake_dd=std::max<long>(r.brake_dd,std::labs(d0-2*d1+d2));}}}
  c.req(held,"return: the pose was not frozen all through the brake");
  c.req(r.brake_periods<=limit,"return: the brake took longer than out_ms / 2");
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.rejoins==rj0+1,"return: the brake did not end in a re-base (RAMP_IN, rejoins + 1)");
 } else c.req(m.s.rejoins==rj0,"return: a start from PARKED was counted as a rejoin");
 r.rebase=m.log.size()-1;
 if(r.rebase>=1){
  // REFERENCE of the cross-fade: B is exactly what was issued, so nothing moves at the re-base.
  bool basis=true;
  for(int i=0;i<6;++i){
   const int32_t before=m.log[r.rebase-1].last[i];
   if(((m.mask>>i)&1) && m.s.B[i]!=before)basis=false;
   r.rebase_step=std::max<long>(r.rebase_step,std::abs(m.log[r.rebase].want[i]-before));}
  c.req(basis,"REFERENCE: B is not the issued counts at the re-base");
  c.first(r.rebase_step,1+rest_allow(m,m.over,std::min(t.in_ms,t.out_ms)),"NO SNAP: the counts moved in the re-base period");}
 c.req(!m.s.frozen,"return: still frozen after the re-base");
 const size_t limit=m.log.size()+size_t(t.in_ms*1e-3/m.dt())+4;
 while(m.s.eng==PoseStage::RAMP_IN && m.log.size()<=limit){
  if(m.s.g.x>=stop_g)return;
  m.periods(1,pose);}
 r.run=m.log.size()-1;r.done=true;
 c.req(m.s.eng==PoseStage::RUN && m.s.g.r==0 && m.s.b.x==0,"END: the rejoin did not reach RUN within in_ms");
 if(target)c.req(m.on(target),"END: the rejoin did not end on IK(pose) exactly");
 else c.req(m.following(),"END: the rejoin did not end on IK(led pose)");}
template<class F> static void finish(Case& c,Sim& m,Rj& r,F pose,const float* target,float stop_g=2.0f,Sim* twin=nullptr){
 finish_(c,m,r,pose,target,stop_g,twin);
 c.after(m,r.ret,r.rebase);}   // a caller that stops inside the ramp in calls after() again at its end
template<class F> static Rj rejoin(Case& c,Sim& m,F pose,const float* target,int32_t dd_allow,Sim* twin=nullptr,int already=0){
 Rj r=to_third(c,m,pose,dd_allow,twin,already);finish(c,m,r,pose,target);return r;}

// ---------------------------------------------------------------- start
// start-01: the home pose streamed after ARM, six axes.
static void start_01(Case& c){
 struct V {int in_ms;uint32_t div;};
 for(const V v:{V{3000,2},V{500,1},V{500,8},V{20000,8}}){
  PoseTune t;t.in_ms=v.in_ms;t.div=v.div;c.tune(t);
  Sim m(t);
  m.periods(1,Hold{kHome});
  c.req(m.s.eng==PoseStage::RAMP_IN && m.sent==1,"one fresh home packet did not engage");
  c.first(first_out(m),0,"NO SNAP: the first period of a home start moved");
  bool still=m.zero(),b0=m.s.b.x==0,rising=true;float gp=m.s.g.x;
  const size_t limit=size_t((v.in_ms+200)*1e-3/m.dt());
  while(m.s.eng!=PoseStage::RUN && m.log.size()<limit){
   m.periods(1,Hold{kHome});
   if(!m.zero())still=false;
   if(m.s.b.x!=0)b0=false;
   if(m.s.g.x<gp)rising=false;
   gp=m.s.g.x;}
  const double ms=double(m.log.size())*m.dt()*1e3,per=m.dt()*1e3;
  c.req(m.s.eng==PoseStage::RUN && m.s.g.r==0 && m.s.g.x==1.0f && m.s.b.x==0,"END: the home stream did not reach RUN with g = 1, b = 0");
  // g lands in the period that completes in_ms; RUN is the evaluation after it.
  c.req(std::fabs(ms-per-v.in_ms)<=2*per,"END: time to RUN is not in_ms within two periods");
  c.req(still,"REFERENCE: a count left 0 during the ramp in of the home pose");
  c.req(b0 && rising,"the held weight was not 0 or the gain did not rise all the way");
  m.run(500,Hold{kHome});
  for(const Rec& r:m.log)for(int i=0;i<6;++i)if(r.want[i]!=0 || r.last[i]!=0)still=false;
  c.req(still && m.zero() && m.s.eng==PoseStage::RUN,"REFERENCE: all six want / last did not stay 0");
  c.req(m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"states other than RAMP_IN and RUN were visited");
  c.counters(m,0,0,0);
  c.req(m.s.saturated==0 && m.s.clamped==0,"home stream saturated or clamped");
  c.path(m,0,m.log.size(),ease_bound(m,0,shape(kHome),t.in_ms));
  c.ended(m);}
 c.ref="zero_kept";}

// start-04: the first pose is a full-window step: heave, a mixed roll/pitch whose arms move in
// opposite directions with one arm meeting the window, and a roll inside the window.
static void start_04(Case& c){
 for(int k=0;k<3;++k){
  PoseTune t;t.window=PoseTune::kWindowMax;c.tune(t);
  const float* p=k==0?kHeaveUp:k==1?kMixed:kRoll;
  int32_t raw[6],goal[6];ik(p,raw);clamp_ik(p,t.window,goal);
  bool pos=false,neg=false,cut=false;
  for(int i=0;i<6;++i){if(raw[i]>500)pos=true;if(raw[i] < -500)neg=true;if(raw[i]!=goal[i])cut=true;}
  c.req(peak(p)>10000,"setup: the pose is not a full-window one");
  c.req(k==0?!(pos && neg):(pos && neg),"setup: arm directions of the pose are not what the case needs");
  c.req(cut==(k==1),"setup: the window cut is not where the case needs it");
  Sim m(t);
  m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_IN,"the first pose did not engage");
  c.first(first_out(m),0,"NO SNAP: a full-window start moved in its first period");
  m.run(t.in_ms+1,Hold{p});
  c.req(m.s.eng==PoseStage::RUN && m.at(goal),"END: not in RUN on IK(pose) (cut at the window) at in_ms + 1 ms");
  c.req(m.s.g.r==0 && m.s.b.x==0,"END: gains");
  Bound b=ease_bound(m,0,shape(p),t.in_ms);
  if(k==1){
   // An arm that meets the window stops there: the speed the ease still had at that gain ends
   // in one period. Late in the ramp it is small; allow exactly that much.
   const double T=t.in_ms*1e-3,gc=double(t.window)/double(peak(p)),sp=std::sqrt(2.0*4.0/(T*T)*(1.0-gc))*shape(p).S;
   b.dd+=int32_t(std::ceil(sp*m.dt()));b.bend+=int32_t(std::ceil(sp*double(m.per50())*m.dt()));}
  c.path(m,0,m.log.size(),b,k==0?"heave":k==1?"mixed":"roll");
  // The figures of the row: 2/T of 10500 counts is 7 counts per ms.
  if(k==0){const Stream all=stream_of(m,0,m.log.size());c.req(all.step<=8 && all.bend<=20,"NO SNAP: the heave start is beyond 8 counts per ms or bends the speed by more than 20 over 50 ms");}
  c.req(m.tick_step<=4,"NO SNAP: more than 4 counts in one tick");
  c.req(m.s.saturated==0 && m.over<=t.window,"start ran into the rate cap or left the window");
  c.req(k==1?m.s.clamped>0:m.s.clamped==0,"window clamp count is not what the pose implies");
  c.req(m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"states other than RAMP_IN and RUN were visited");
  c.counters(m,0,0,0);c.ended(m);}
 c.ref="zero_kept,window_kept";}

// start-06: a far first pose with in_ms at its floor. The ease asks for more than the rate cap.
static void start_06(Case& c){
 // At the default rate: the cap takes over. The documented limit here is the cap, not the ease.
 {PoseTune t;t.in_ms=500;t.window=PoseTune::kWindowMax;c.tune(t);
  Sim m(t);const float* p=kHeaveUp;
  c.req(2.0*peak(p)/(t.in_ms*1e-3)>t.rate,"setup: the ease peak speed is not above the rate cap");
  m.periods(1,Hold{p});
  c.first(first_out(m),0,"NO SNAP: the capped start moved in its first period");
  int32_t lag_at_run=-1;
  for(int ms=0;ms<2500 && !m.on(p);++ms){
   const int was=m.s.eng;
   m.periods(1,Hold{p});
   if(was!=PoseStage::RUN && m.s.eng==PoseStage::RUN)lag_at_run=m.lag;}
  c.req(m.s.saturated>0,"the rate cap never acted");
  c.req(lag_at_run>0,"the issued counts did not lag the eased target when g landed");
  c.req(m.tick_step<=int32_t(int64_t(t.rate)*PoseTune::kTickUs/1000000),"NO SNAP: a tick exceeded the rate cap");
  c.running(m,p);
  Bound b;b.step=m.cap();b.dd=-1;b.bend=-1;b.capped=true;
  c.path(m,0,m.log.size(),b);
  c.req(m.s.clamped==0 && m.over<=t.window,"capped start left the window");
  c.counters(m,0,0,0);c.ended(m);}
 // The same ramp with the cap opened is the ease itself, inside its bound: no bypass by a short in_ms.
 {PoseTune t;t.in_ms=500;t.window=PoseTune::kWindowMax;t.rate=PoseTune::kRateCeiling;c.tune(t);
  Sim m(t);const float* p=kHeaveUp;
  m.periods(1,Hold{p});
  c.first(first_out(m),0,"NO SNAP: the 500 ms start moved in its first period");
  m.run(t.in_ms+1,Hold{p});
  c.running(m,p);
  c.req(m.s.saturated==0 && m.lag==0,"with the cap opened the 500 ms ramp still saturated");
  c.path(m,0,m.log.size(),ease_bound(m,0,shape(p),t.in_ms));
  c.counters(m,0,0,0);}
 c.ref="zero_kept";c.note="first_rig_bound_is_the_rate_cap";}

// start-07: the stream is already far from home and moving when the first packet arrives.
static void start_07(Case& c){
 struct V {const char* tag;float hz,ph;bool interp;float lp,slew,lead,tau;uint32_t div;int in_ms;int32_t rate;};
 const V vs[]={
  {"default_hold",0.05f,0.9f,false,0,0,0,0,2,3000,20000},
  {"interp_zero_crossing",0.5f,0.0f,true,0,0,0,0,2,3000,20000},
  {"interp_mid_wave",0.5f,0.9f,true,0,0,0,0,2,3000,20000},
  {"interp_lp20",0.5f,0.9f,true,20,0,0,0,2,3000,20000},
  {"interp_lead_div1",0.5f,0.9f,true,0,0,0.02f,0.004f,1,3000,60000},   // rate opened: the led stream alone runs at the default cap
  {"interp_lp30_slew_lead_div4",0.5f,0.9f,true,30,150,0.01f,0.01f,4,3000,20000},
  {"fast_lead_max_div8",0.5f,2.2f,true,10,0,0.1f,0.05f,8,500,200000}};
 for(const V& v:vs){
  PoseTune t;t.interp=v.interp;t.lp_hz=v.lp;t.slew_lin=v.slew;t.lead=v.lead;t.lead_tau=v.tau;t.div=v.div;t.in_ms=v.in_ms;t.rate=v.rate;c.tune(t);
  const auto track=[&](double s,float* q){
   q[2]=10.0f*float(std::sin(6.283185307*v.hz*s+v.ph));q[3]=0.02f*float(std::cos(6.283185307*v.hz*s+v.ph));return true;};
  float amp[6]={0,0,10,0.02f,0,0};
  was::PoseStage ref;ref.reset(t);
  Sim m(t);m.ref=&ref;
  float first[6]={};track(0,first);
  c.req(v.ph==0 || peak(first)>500,"setup: the stream does not start far from home");
  m.periods(1,track);
  c.req(m.s.eng==PoseStage::RAMP_IN && m.sent==1,"the first packet of a moving stream did not engage");
  c.first(first_out(m),rest_allow(m,peak(amp),t.in_ms),"NO SNAP: the first period of a start on a moving stream moved");
  if(t.lp_hz==0)c.req(m.s.s[2]==m.s.u[2] && m.s.s[3]==m.s.u[3],"REFERENCE: the pose chain did not restart on the live pose");
  const size_t limit=size_t((t.in_ms+100)*1e-3/m.dt());
  while(m.s.eng!=PoseStage::RUN && m.log.size()<limit)m.periods(1,track);
  const size_t run_at=m.log.size();const double per=m.dt()*1e3;
  c.req(m.s.eng==PoseStage::RUN && std::fabs(run_at*per-per-t.in_ms)<=2*per,"END: RUN is not reached at in_ms within two periods");
  // Following: after a settling second the counts are those of the stage before engagement.
  m.run(1000,track);m.ref_int=m.ref_flt=m.ref_eng=0;
  const size_t steady=m.log.size();
  m.run(2500,track);
  c.req(m.following(),"END: not in RUN on IK(led pose)");
  c.req(m.ref_int==0 && m.ref_eng==0,"following differs from the stage before engagement (counts, shares or issue)");
  if(t.lp_hz==0 && t.lead_tau==0 && t.slew_lin==0)c.req(m.ref_flt==0,"following is not bit-identical to the stage before engagement");
  c.req(m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"states other than RAMP_IN and RUN were visited");
  c.counters(m,0,0,0);
  const Stream st=stream_of(m,steady,m.log.size());
  if(trace())std::fprintf(stderr,"  start-07 %s: stream step %d dd %d bend %d cap %d saturated %u clamped %u tick_step %d lag %d\n",v.tag,st.step,st.dd,st.bend,m.cap(),m.s.saturated,m.s.clamped,m.tick_step,m.lag);
  c.path(m,0,m.log.size(),with_stream(ease_bound(m,0,shape(amp),t.in_ms),m,st,t.in_ms),v.tag);
  c.req(m.s.saturated==0 && m.s.clamped==0,"start on a moving stream saturated or clamped");
  c.ended(m);}
 c.ref="zero_kept,chain_restarts_on_live_pose";}

// start-09: one far packet (or two) after ARM, then silence.
static void start_09(Case& c){
 struct V {int packets;bool quick;const float* p;};
 for(const V v:{V{1,false,kP20},V{1,false,kHeaveUp},V{2,false,kHeaveUp},V{1,true,kP20}}){
  PoseTune t=v.quick?fast():PoseTune{};t.window=PoseTune::kWindowMax;c.tune(t);
  Sim m(t);const float* p=v.p;
  while(int(m.sent)<v.packets || m.seen<m.sent)m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_IN && int(m.sent)==v.packets,"the single packet did not engage");
  c.first(first_out(m),rest_allow(m,peak(p),t.in_ms),"NO SNAP: the first period moved");
  // Stale one period after gap_ms from the last packet.
  const int64_t last_rx=int64_t(10*(v.packets-1))*1000;
  while(m.s.eng==PoseStage::RAMP_IN && m.now<last_rx+int64_t(t.gap_ms+50)*1000)m.periods(1,none);
  const double per=m.dt()*1e3,at_ms=(m.now-last_rx)*1e-3;
  c.req(m.lost() && m.s.gaps==1,"silence after the packet did not start a frozen hold (build 41) / ramp out");
  c.req(at_ms>t.gap_ms && at_ms<=t.gap_ms+2*per,"the hold did not begin one period after gap_ms");
  const float g_gap=m.s.g.x,g_theory=2.0f*float((at_ms+per+10.0*(v.packets-1))/t.in_ms)*float((at_ms+per+10.0*(v.packets-1))/t.in_ms);
  c.req(g_gap>0 && g_gap<1.3f*g_theory+1e-4f,"the gain after gap_ms is not the small one the ease gives");
  // Build 41 (was: eases home and parks): the hold brakes the small gain to rest and the counts stand there.
  m.quiet(t.gap_ms+t.out_ms);
  c.settled(m);
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was not kept");
  c.req(!(m.visited&((1<<PoseStage::RUN)|(1<<PoseStage::BRAKE))),"a single packet reached RUN or BRAKE");
  const Shape sh=shape(p);
  c.req(m.over<=int32_t(sh.S*4.0*g_theory)+2,"the excursion of a single packet is larger than the ease allows");
  c.counters(m,1,0,0);
  c.path(m,0,m.log.size(),ease_bound(m,0,sh,std::min(t.in_ms,t.out_ms)));
  const Rec stand=m.log.back();
  m.quiet(1000);c.settled(m);c.counters(m,1,0,0);
  c.req(m.log.back().last==stand.last && m.log.back().want==stand.want,"build 41: the held counts moved");
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="build41:frozen_pose_kept,held_at_rest";}

// A parked stage that has run before (first == false): two packets do nothing, the third ramps
// in from zero.
static void from_parked(Case& c,PoseTune t,const float* p,const float* q){
 c.tune(t);Sim m(t);
 to_run(c,m,p);
 m.quiet(t.gap_ms+t.out_ms+20);
 c.parked(m);c.counters(m,1,0,0);
 m.visited=0;m.phase=m.now;
 const uint32_t sent0=m.sent;bool idle=true;
 for(int guard=0;guard<200;++guard){
  m.periods(1,Hold{q});
  if(m.seen-sent0>=3)break;
  if(m.s.eng!=PoseStage::PARKED || !m.zero())idle=false;}
 c.req(idle && m.seen-sent0==3,"two good packets engaged a parked stage");
 const size_t at=m.log.size()-1;
 c.req(m.s.eng==PoseStage::RAMP_IN,"the third good packet did not engage a parked stage");
 c.first(Case::delta(m,m.log.size()-1),rest_allow(m,peak(q),t.in_ms),"NO SNAP: the re-start moved in its first period");
 c.req(m.s.B[0]==0 && m.s.B[3]==0 && m.s.b.x==0,"REFERENCE: a re-start from home has held counts");
 const size_t limit=m.log.size()+size_t((t.in_ms+50)*1e-3/m.dt());
 while(m.s.eng==PoseStage::RAMP_IN && m.log.size()<limit)m.periods(1,Hold{q});
 const double per=m.dt()*1e3;
 c.req(std::fabs(double(m.log.size()-at)*per-t.in_ms)<=4*per,"the re-start ramp is not in_ms long");
 c.running(m,q);
 c.counters(m,1,0,0);
 c.req(!(m.visited&((1<<PoseStage::BRAKE)|(1<<PoseStage::RAMP_OUT))),"a start from PARKED went through BRAKE or RAMP_OUT");
 // With in_ms = out_ms the window reaches back over the landing of the ramp out as well.
 c.path(m,t.in_ms!=t.out_ms?at-5:at>100?at-100:0,m.log.size(),ease_bound(m,0,shape(q),t.in_ms));
 c.req(m.s.saturated==0 && m.s.clamped==0 && m.over<=t.window,"re-start saturated, clamped or left the window");
 c.ended(m);}
// start-10
static void start_10(Case& c){
 {PoseTune t;t.window=PoseTune::kWindowMax;from_parked(c,t,kP20,kRoll);}
 {PoseTune t=fast();t.window=PoseTune::kWindowMax;from_parked(c,t,kP20,kRoll);}
 {PoseTune t;from_parked(c,t,kP20,kP20);}
 c.ref="zero_kept,B=0";}

// start-15: the same PoseStage object started again, as the firmware's static stage is. A twin
// built fresh and given the same input must be bit-identical in every period.
static void start_15(Case& c){
 for(int k=0;k<2;++k)for(int held=0;held<2;++held){
  PoseTune t;t.interp=true;t.lp_hz=20;t.lead=0.05f;t.lead_tau=0.02f;t.slew_lin=400;t.slew_ang=2;
  if(k){t.in_ms=t.out_ms=500;t.div=4;t.rate=PoseTune::kRateCeiling;}
  c.tune(t);
  Sim a(t);
  const auto track=[](double s,float* q){q[2]=10.0f*float(std::sin(6.283185307*0.5*s));q[4]=0.02f*float(std::cos(6.283185307*0.5*s));return true;};
  a.run(t.in_ms+1650,track);
  bool lively=a.s.eng==PoseStage::RUN && peak(a.s.s)>300;
  float vmax=0,fmax=0;for(int i=0;i<6;++i){vmax=std::max(vmax,std::fabs(a.s.v[i]));fmax=std::max(fmax,std::fabs(a.s.f[i]));}
  c.req(lively && vmax>0 && fmax>0,"setup: the first run did not leave a pose, a rate and a filter state behind");
  // A stop in the middle of that: the counts are where they are (held) or the stage was parked (0).
  int32_t pos[6]={};if(held)std::memcpy(pos,a.s.last,sizeof(pos));
  const uint32_t old_seq=a.in.seq;
  a.s.start(t,pos,a.mask);a.in=PoseInput{};a.in.t0=a.now;a.n=0;a.log.clear();a.visited=0;a.tick_step=a.over=a.lag=0;a.phase=a.now;
  Sim f(t,pos);f.now=a.now;f.phase=a.phase;f.in=a.in;
  bool clear=a.s.eng==PoseStage::PARKED && !a.s.frozen && a.s.g.x==0 && a.s.g.v==0 && a.s.b.v==0 && a.s.b.x==(held?1.0f:0.0f) &&
             a.s.gaps==0 && a.s.jumps==0 && a.s.rejoins==0 && a.s.clamped==0 && a.s.saturated==0 && a.s.limited==0;
  for(int i=0;i<6;++i)if(a.s.u[i]!=0 || a.s.f[i]!=0 || a.s.s[i]!=0 || a.s.v[i]!=0 || a.s.l[i]!=0 || a.s.share[i]!=0 ||
                         a.s.last[i]!=pos[i] || a.s.want[i]!=pos[i] || a.s.B[i]!=pos[i])clear=false;
  c.req(clear,"start() left pose, rate, counters or counts of the previous run behind");
  // Silent: nothing moves, however long.
  a.quiet(300);f.quiet(300);
  c.req(a.s.eng==PoseStage::PARKED && a.at(pos),"a re-started stage moved before any pose");
  // One packet engages again. It carries the sequence number the previous run saw last.
  const float q[6]={0,0,-8,0,0.03f,0};
  a.send(q);a.in.seq=old_seq;f.send(q);f.in.seq=old_seq;
  a.phase=a.now+5000;f.phase=a.phase;        // the next packets follow 5 ms later, every 10 ms
  bool same=true;
  const auto step_both=[&](){
   a.periods(1,Hold{q});f.periods(1,Hold{q});
   const PoseStage &x=a.s,&y=f.s;
   if(std::memcmp(x.want,y.want,sizeof(x.want)) || std::memcmp(x.last,y.last,sizeof(x.last)) || std::memcmp(x.share,y.share,sizeof(x.share)) ||
      std::memcmp(x.u,y.u,sizeof(x.u)) || std::memcmp(x.f,y.f,sizeof(x.f)) || std::memcmp(x.s,y.s,sizeof(x.s)) ||
      std::memcmp(x.v,y.v,sizeof(x.v)) || std::memcmp(x.l,y.l,sizeof(x.l)) || std::memcmp(x.B,y.B,sizeof(x.B)) ||
      x.g.x!=y.g.x || x.g.v!=y.g.v || x.b.x!=y.b.x || x.b.v!=y.b.v || x.eng!=y.eng || x.frozen!=y.frozen ||
      x.gaps!=y.gaps || x.jumps!=y.jumps || x.rejoins!=y.rejoins || x.clamped!=y.clamped || x.saturated!=y.saturated)same=false;};
  const size_t at=a.log.size();
  step_both();
  c.req(a.s.eng==PoseStage::RAMP_IN,"one packet did not engage the re-started stage (sequence number or run length leaked)");
  bool begin=true;for(int i=0;i<6;++i)if(a.log[at].last[i]!=pos[i] || a.log[at].want[i]!=pos[i])begin=false;
  c.req(begin,"REFERENCE: the first output of a re-start is not the given counts");
  c.first(Case::delta(a,at),0,"NO SNAP: the first period of a re-start moved");
  for(int n=0;n<int((t.in_ms+1200)*1e-3/a.dt());++n)step_both();
  c.req(same,"a re-started stage differs from a fresh one on the same input: state of the previous run leaked");
  c.req(a.following() && f.following(),"END: the re-started stage is not in RUN on IK(led pose)");
  int32_t goal[6];ik(q,goal);bool near=true;for(int i=0;i<6;++i)if(std::abs(a.s.last[i]-goal[i])>2)near=false;
  c.req(near,"END: the re-started stage is not on IK(pose)");
  c.counters(a,0,0,0);
  c.path(a,0,a.log.size(),ease_bound(a,held_max(pos),shape(q),t.in_ms));
  c.req(a.s.saturated==0 && a.s.clamped==0,"saturated or clamped");
  c.ended(a);}
 c.ref="given_counts_kept,fresh_twin_identical";}

// start-17: held counts, and a stream that moves during the cross-fade.
static void start_17(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};t.interp=true;c.tune(t);
  Sim m(t,kHeld);
  const auto track=[](double s,float* q){q[2]=10.0f*float(std::sin(6.283185307*0.5*s+0.9));q[3]=0.02f*float(std::cos(6.283185307*0.5*s+0.9));return true;};
  const float amp[6]={0,0,10,0.02f,0,0};
  bool begin=true;for(int i=0;i<6;++i)if(m.s.last[i]!=kHeld[i] || m.s.want[i]!=kHeld[i])begin=false;
  c.req(begin && !m.s.parked(m.mask) && m.s.b.x==1.0f,"REFERENCE: a held start is not at the held counts");
  m.periods(1,track);
  begin=true;for(int i=0;i<6;++i)if(std::abs(m.log[0].last[i]-kHeld[i])>rest_allow(m,held_max(kHeld)+peak(amp),t.in_ms) || m.s.B[i]!=kHeld[i])begin=false;
  c.req(begin && m.s.eng==PoseStage::RAMP_IN,"REFERENCE: the first output of the cross-fade is not the held counts on all six");
  c.first(first_out(m,kHeld),rest_allow(m,held_max(kHeld)+peak(amp),t.in_ms),"NO SNAP: the cross-fade moved in its first period");
  // counts = round(b * B) + IK(led pose), every period.
  bool law=true,falling=true,rising=true;float bp=m.s.b.x,gp=m.s.g.x;
  const size_t limit=size_t((t.in_ms+100)*1e-3/m.dt());
  while(m.s.eng!=PoseStage::RUN && m.log.size()<limit){
   m.periods(1,track);
   int32_t e[6];ik(m.s.l,e);
   for(int i=0;i<6;++i)if(m.s.want[i]!=e[i]+int32_t(lroundf(m.s.b.x*float(kHeld[i]))))law=false;
   if(m.s.b.x>bp)falling=false;
   if(m.s.g.x<gp)rising=false;
   bp=m.s.b.x;gp=m.s.g.x;}
  const size_t run_at=m.log.size();const double per=m.dt()*1e3;
  c.req(law,"the counts are not round(b * B) + IK(g * pose) during the cross-fade");
  c.req(falling && rising,"b did not fall or g did not rise all the way");
  c.req(m.s.eng==PoseStage::RUN && m.s.b.x==0 && m.s.g.x==1.0f && m.s.g.r==0,"END: the cross-fade did not reach RUN with b = 0, g = 1");
  c.req(std::fabs(run_at*per-per-t.in_ms)<=2*per,"END: the cross-fade is not in_ms long");
  m.run(2500,track);
  c.req(m.following(),"END: not on IK(live pose)");
  const Stream st=stream_of(m,run_at+size_t(500/per),m.log.size());
  c.path(m,0,m.log.size(),with_stream(ease_bound(m,held_max(kHeld),shape(amp),t.in_ms),m,st,t.in_ms));
  c.req(m.over<=held_max(kHeld)+peak(amp)+2 && m.over<=t.window && m.s.clamped==0 && m.s.saturated==0,"the cross-fade left its range, the window or the rate cap");
  c.counters(m,0,0,0);c.ended(m);}
 c.ref="held_counts_B_kept_then_faded";}

// start-21: held counts with park set and no pose: the REARM-then-PARK path.
static void start_21(Case& c){
 for(int k=0;k<4;++k){
  // 0 production times; 1 only axes 0 and 2 driven; 2 held counts outside the window; 3 shortened
  PoseTune t=k==3?fast():PoseTune{};
  int32_t B[6];std::memcpy(B,kHeld,sizeof(B));
  if(k==2){t.window=2000;const int32_t far[6]={6000,-6000,5000,-2500,6000,100};std::memcpy(B,far,sizeof(B));}
  const uint8_t mask=k==1?0x05:0x3f;
  c.tune(t);Sim m(t,B,mask);m.in.park=true;
  int32_t E[6];for(int i=0;i<6;++i)E[i]=((mask>>i)&1)?B[i]:0;
  bool begin=true;for(int i=0;i<6;++i){const int32_t e=((mask>>i)&1)?B[i]:0;if(m.s.last[i]!=e || m.s.want[i]!=e || m.s.B[i]!=e)begin=false;}
  c.req(begin && !m.s.parked(mask) && m.s.b.x==1.0f && m.s.g.x==0,"REFERENCE: the held start is not at the held counts of the driven axes");
  m.periods(1,none);
  begin=true;for(int i=0;i<6;++i){const int32_t e=((mask>>i)&1)?B[i]:0;if(std::abs(m.log[0].last[i]-e)>rest_allow(m,held_max(B),t.out_ms) || std::abs(m.log[0].want[i]-e)>rest_allow(m,held_max(B),t.out_ms))begin=false;}
  c.req(begin && m.s.eng==PoseStage::RAMP_OUT,"the first output of a held park is not the held counts, or the return did not start");
  c.first(first_out(m,E),rest_allow(m,held_max(B),t.out_ms),"NO SNAP: the held return moved in its first period");
  m.run_us(int64_t(t.out_ms)*500-int64_t(PoseTune::kTickUs)*t.div,none);   // half way
  // Half way at half time, within two periods of travel at the top speed of the ease.
  const int32_t tol=4+int32_t(std::ceil(4.0*held_max(B)*2.0/(t.out_ms*1e-3)*m.dt()));
  bool together=true;for(int i=0;i<6;++i)if(((mask>>i)&1) && std::abs(2*m.s.last[i]-B[i])>tol)together=false;
  c.req(together,"the held axes do not return together (not half way at out_ms / 2)");
  m.quiet(t.out_ms/2);
  c.req(m.zero(),"END: the held return is not home within out_ms");
  m.quiet(int(3*m.dt()*1e3)+1);
  c.parked(m);
  c.counters(m,0,0,0);
  c.req(m.over<=held_max(B) && m.s.saturated==0 && m.s.clamped==0,"the held return left its range, saturated or was pulled to the window");
  c.req(m.visited==((1<<PoseStage::RAMP_OUT)|(1<<PoseStage::PARKED)),"a held park visited other states than RAMP_OUT and PARKED");
  c.path(m,0,m.log.size(),ease_bound(m,held_max(B),shape(kHome),t.out_ms));
  // Parked on command stays parked whatever arrives.
  const float p[6]={0,0,15,0,0,0};m.phase=m.now;
  m.run(600,Hold{p});
  c.parked(m);c.counters(m,0,0,0);
  for(int i=0;i<6;++i)if(!((mask>>i)&1))c.req(m.s.last[i]==0 && m.s.B[i]==0,"an axis outside the mask was held or stepped");
  c.ended(m);}
 // Held and silent with no park: nothing moves.
 {PoseTune t;c.tune(t);Sim m(t,kHeld);m.quiet(800);
  c.req(m.at(kHeld) && m.s.eng==PoseStage::PARKED && !m.s.parked(m.mask),"REFERENCE: a silent held start moved or reported parked");}
 c.ref="held_counts_eased_to_zero";}

// start-35: no tune bypasses the ramp.
static void start_35(Case& c){
 PoseTune t;
 c.req(t.valid() && t.in_ms==3000 && t.out_ms==3000 && t.gap_ms==100 && t.jump_lin==2.0f && t.jump_ang==0.02f,"engagement defaults");
 const float nan=std::numeric_limits<float>::quiet_NaN();
 for(int which=0;which<2;++which){
  for(int ms:{-1,0,1,499,20001,1000000}){
   PoseTune x;(which?x.out_ms:x.in_ms)=ms;c.req(!x.valid(),"an ease time outside 500..20000 ms is accepted");}
  for(int ms:{500,3000,20000}){
   PoseTune x;(which?x.out_ms:x.in_ms)=ms;c.req(x.valid(),"an ease time inside 500..20000 ms is refused");}}
 for(int ms:{0,29,201}){PoseTune x;x.gap_ms=ms;c.req(!x.valid(),"gap_ms outside 30..200 is accepted");}
 for(int ms:{30,100,200}){PoseTune x;x.gap_ms=ms;c.req(x.valid(),"gap_ms inside 30..200 is refused");}
 for(float j:{0.0f,-1.0f,50.5f,nan}){PoseTune x;x.jump_lin=j;c.req(!x.valid(),"jump_lin outside (0,50] is accepted");}
 for(float j:{0.0f,-0.1f,0.51f,nan}){PoseTune x;x.jump_ang=j;c.req(!x.valid(),"jump_ang outside (0,0.5] is accepted");}
 {PoseTune x;x.jump_lin=50;x.jump_ang=0.5f;c.req(x.valid(),"jump limits at their ceiling are refused");}
 // The shortest accepted ramp is still an ease: nothing in the first period, RUN not before in_ms.
 for(int k=0;k<2;++k){
  PoseTune x;x.in_ms=PoseTune::kEaseMinMs;x.out_ms=PoseTune::kEaseMinMs;x.window=PoseTune::kWindowMax;x.rate=PoseTune::kRateCeiling;if(k)x.div=8;
  c.tune(x);Sim m(x);
  m.periods(1,Hold{kHeaveUp});
  c.first(first_out(m),rest_allow(m,peak(kHeaveUp),x.in_ms),"NO SNAP: the shortest ramp moved in its first period");
  while(m.s.eng!=PoseStage::RUN && m.now<1000000)m.periods(1,Hold{kHeaveUp});
  c.req(m.now>=int64_t(x.in_ms)*1000 && m.now<=int64_t(x.in_ms)*1000+3*int64_t(PoseTune::kTickUs)*x.div,"the shortest ramp is not in_ms long");
  c.running(m,kHeaveUp);
  c.path(m,0,m.log.size(),ease_bound(m,0,shape(kHeaveUp),x.in_ms));
  c.ended(m);}
 {PoseTune d;c.tune(d);}   // the defaults are part of the row
 c.ref="n/a";}

// ---------------------------------------------------------------- stop and loss
// stop-and-loss-01: COM:PARK in RUN with the stream alive.
static void stop_01(Case& c){
 // A constant pose, production times and shortened.
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
  to_run(c,m,p);const size_t at=m.log.size();
  m.in.park=true;m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"park with a live stream did not start an unfrozen ramp out");
  c.first(Case::delta(m,at),rest_allow(m,peak(p),t.out_ms),"NO SNAP: the park moved the counts in its first period");
  const float q[6]={0,0,19.98f,0,0,0};   // the stream moves on a little: still followed, scaled by g
  m.run(t.out_ms/2,Hold{q});
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen && std::fabs(m.s.s[2]-q[2])<1e-4f,"REFERENCE: the pose is not followed during a commanded ramp out");
  m.run(t.out_ms/2+20,Hold{q});
  c.parked(m);c.counters(m,0,0,0);
  m.run(1500,Hold{p});
  c.parked(m);c.counters(m,0,0,0);
  c.req(!(m.visited&(1<<PoseStage::BRAKE)),"poses during a commanded park reached BRAKE");
  c.path(m,at>200?at-200:0,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 // A moving track near its peak speed: the speed is continuous at the park instant.
 {PoseTune t;t.interp=true;c.tune(t);Sim m(t);
  const auto track=[&](double,float* q){q[2]=10.0f*float(std::sin(6.283185307*0.5*(m.now*1e-6)));return true;};
  const float amp[6]={0,0,10,0,0,0};
  m.run(5750,track);
  c.req(m.following(),"setup: the track did not reach RUN");
  const size_t at=m.log.size();
  const Stream st=stream_of(m,size_t(t.in_ms+500),at);
  const Bound b=with_stream(ease_bound(m,0,shape(amp),t.out_ms),m,st,t.out_ms);
  m.in.park=true;m.periods(1,track);
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"park on a moving track did not start an unfrozen ramp out");
  c.first(Case::delta(m,at),st.step+1,"NO SNAP: the park on a moving track stepped beyond the track speed");
  m.run(t.out_ms+20,track);
  c.parked(m);c.counters(m,0,0,0);
  m.run(1500,track);
  c.parked(m);
  c.path(m,at-500,m.log.size(),b,"track");
  c.req(m.s.saturated==0,"park on a track ran into the rate cap");}
 c.ref="pose_followed_scaled_by_g,parked_at_zero";}

// stop-and-loss-04: COM:PARK during RAMP_IN.
static void stop_04(Case& c){
 struct V {float frac;int in_ms,out_ms;bool held;};
 for(const V v:{V{0.3f,3000,3000,false},V{0.7f,3000,3000,false},V{0.5f,3000,3000,true},V{0.3f,500,20000,false},V{0.7f,2000,500,true}}){
  PoseTune t;t.in_ms=v.in_ms;t.out_ms=v.out_ms;t.window=PoseTune::kWindowMax;
  if(v.in_ms!=3000)t.rate=PoseTune::kRateCeiling;
  c.tune(t);
  int32_t B[6]={};if(v.held)std::memcpy(B,kHeld,sizeof(B));
  Sim m(t,B);const float* p=v.held?kP20:kHeaveUp;
  m.periods(1,Hold{p});
  c.first(first_out(m,B),0,"NO SNAP: the start moved in its first period");
  while(m.s.eng==PoseStage::RAMP_IN && m.s.g.x<v.frac)m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.g.x>=v.frac && m.s.g.x<v.frac+0.02f && m.s.g.v>0,"setup: not at the wanted point of the ramp in");
  if(v.held)c.req(m.s.b.x>0 && m.s.b.x<1,"setup: the cross-fade is not under way");
  const size_t at=m.log.size();const int64_t t_park=m.now;const float g_at=m.s.g.x;
  m.in.park=true;m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"park in RAMP_IN did not start an unfrozen ramp out");
  c.first(Case::delta(m,at),Case::delta(m,at-1)+ease_bound(m,held_max(B),shape(p),std::min(t.in_ms,t.out_ms)).dd,"NO SNAP: the park changed the speed of the counts in its first period");
  float g_top=m.s.g.x;
  // The reversal first spends the speed of the ramp in: in_ms / 2 at most when the two times
  // are alike, the room left to g = 1 at that speed when out_ms is far longer (in_ms at most).
  const int64_t limit=t_park+int64_t((t.out_ms>2*t.in_ms?t.in_ms:t.in_ms/2)+t.out_ms+20)*1000;
  while(!m.s.parked(m.mask) && m.now<limit){m.periods(1,Hold{p});g_top=std::max(g_top,m.s.g.x);}
  c.req(m.s.parked(m.mask),"END: not parked within about in_ms / 2 + out_ms of the park");
  c.parked(m);
  c.req(g_top>=g_at && g_top<=1.0f,"the gain did not reverse with continuous speed below 1");
  c.req(!(m.visited&((1<<PoseStage::RUN)|(1<<PoseStage::BRAKE))),"a park in RAMP_IN reached RUN or BRAKE");
  c.counters(m,0,0,0);
  c.path(m,0,m.log.size(),ease_bound(m,held_max(B),shape(p),std::min(t.in_ms,t.out_ms)));
  c.req(m.s.saturated==0 && m.s.clamped==0 && m.over<=t.window,"saturated, clamped or left the window");
  m.run(800,Hold{p});c.parked(m);
  c.ended(m);}
 c.ref="parked_at_zero,RUN_never_reached";}

// stop-and-loss-06: the park flag arriving in a gap ramp out, and in BRAKE.
static void stop_06(Case& c){
 const float q[6]={0,0,-10,0.01f,0,0};
 for(int k=0;k<2;++k){
  // Gap ramp out, park set, then the stream returns for good: three good packets must not brake.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size();
   silence_to(c,m,30);
   m.in.park=true;m.phase=m.now;
   Sim tw=m;bool same=true;
   for(int n=0;n<int(500e-3/m.dt());++n){
    m.periods(1,Hold{q});tw.periods(1,none);
    if(m.log.back().last!=tw.log.back().last || m.log.back().want!=tw.log.back().want)same=false;}
   c.req(m.sent>=tw.sent+40 || k,"setup: the stream did not return");
   c.req(same,"NO SNAP: the counts differ from the silent twin although park is set");
   c.first(same?0:1,0,"NO SNAP: first count change after the return under park is not zero");
   c.req(m.s.frozen && m.pose_is(p),"REFERENCE: the frozen pose was replaced during a parked ramp out");
   m.run(t.out_ms,Hold{q});
   c.parked(m);c.counters(m,1,0,0);
   c.req(!(m.visited&(1<<PoseStage::BRAKE)),"three good packets started a brake although park is set");
   c.path(m,at-10,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));
   m.run(1000,Hold{q});c.parked(m);c.counters(m,1,0,0);c.ended(m);}
  // The stream returns, the brake starts, then park is set in the brake.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size();
   silence_to(c,m,50);
   const Bound b=ease_bound(m,0,shape(p),t.out_ms);
   to_third(c,m,Hold{q},b.dd);
   m.periods(std::max(2,int(t.out_ms*0.05e-3/m.dt())),Hold{q});
   c.req(m.s.eng==PoseStage::BRAKE && m.s.g.v!=0,"setup: not inside the brake");
   const size_t at_park=m.log.size();
   m.in.park=true;m.periods(1,Hold{q});
   c.req(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen,"park in BRAKE did not go to a frozen ramp out");
   c.counters(m,1,0,0);
   c.first(Case::delta(m,at_park),Case::delta(m,at_park-1)+b.dd,"NO SNAP: park in BRAKE changed the speed of the counts");
   m.run(t.out_ms+20,Hold{q});
   c.parked(m);c.counters(m,1,0,0);
   c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced");
   c.req(!(m.visited&(1<<PoseStage::BRAKE))==false && m.s.rejoins==0,"the brake was not visited, or it re-based");
   c.path(m,at-10,m.log.size(),b);
   c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");}}
 c.ref="frozen_pose_kept,parked_at_zero";}

// stop-and-loss-10: the stream goes silent in RUN, in RAMP_IN and in a held cross-fade.
static void stop_10(Case& c){
 // In RUN, production times, to the millisecond.
 {PoseTune t;c.tune(t);Sim m(t);const float* p=kP20;
  m.run(4000,Hold{p});   // last packet at 3990 ms
  c.req(m.on(p),"setup: RUN");
  m.quiet(91);c.req(m.s.eng==PoseStage::RUN && !m.s.frozen,"left RUN before gap_ms");
  const size_t at=m.log.size();
  m.quiet(1);c.req(m.lost() && m.s.gaps==1,"the hold (build 41) did not begin one period after gap_ms");
  c.first(Case::delta(m,at),rest_allow(m,peak(p),t.out_ms),"NO SNAP: the gap moved the counts in its first period");
  // Build 41 (was: home and parked within gap_ms + out_ms): from RUN nothing is moving, so the hold stands at
  // IK(pose) from its first period on, for as long as the silence lasts.
  m.quiet(t.gap_ms+t.out_ms+50);
  c.settled(m);
  {int32_t e[6];ik(p,e);bool stood=true;for(size_t k=at;k<m.log.size();++k)for(int i=0;i<6;++i)if(m.log[k].last[i]!=e[i] || m.log[k].want[i]!=e[i])stood=false;
   c.req(stood,"build 41: the counts left IK(pose) in the hold");}
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was not held");
  c.path(m,at-200,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));
  m.quiet(1000);c.settled(m);c.counters(m,1,0,0);c.ended(m);}
 // In RAMP_IN (g about a half) from home and from held counts; shortened as well.
 for(int k=0;k<4;++k){
  PoseTune t=k==3?fast():PoseTune{};t.window=PoseTune::kWindowMax;c.tune(t);
  int32_t B[6]={};if(k==1)std::memcpy(B,kHeld,sizeof(B));
  Sim m(t,B);const float* p=k==1?kP20:kHeaveUp;
  const int live=k==2?t.in_ms*85/100:t.in_ms/2;   // k == 2: late in the ramp in, g about 0.95
  m.run(live,Hold{p});
  const int64_t last_rx=m.now-10000;
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.g.x>0.3f && m.s.g.x<1,"setup: not in the ramp in");
  if(k==1)c.req(m.s.b.x>0.3f,"setup: the held weight is not under way");
  while(m.s.eng==PoseStage::RAMP_IN && m.now<last_rx+int64_t(t.gap_ms+50)*1000)m.periods(1,none);
  const double per=m.dt()*1e3,at_ms=(m.now-last_rx)*1e-3;
  const size_t at=m.log.size()-1;
  c.req(m.lost() && m.s.gaps==1,"a gap in RAMP_IN did not start a frozen hold (build 41)");
  c.req(at_ms>t.gap_ms && at_ms<=t.gap_ms+2*per,"the hold did not begin one period after gap_ms");
  const Bound b=ease_bound(m,held_max(B),shape(p),std::min(t.in_ms,t.out_ms));
  c.first(Case::delta(m,at),Case::delta(m,at-1)+b.dd,"NO SNAP: the gap changed the speed of the counts in its first period");
  // Build 41 (was: the gain spends its speed, then eases home): the gain and the held weight spend their speed
  // (out_ms / 2 at most at the out_ms deceleration) and the counts stand there.
  while(!(m.s.g.v==0 && m.s.b.v==0) && m.now<last_rx+int64_t(t.gap_ms+t.out_ms/2)*1000+int64_t(4*per*1000))m.periods(1,none);
  c.req(m.s.g.v==0 && m.s.b.v==0,"END: the hold did not brake to rest within gap_ms + out_ms / 2");
  c.settled(m);c.counters(m,1,0,0);
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was not held");
  c.req(!(m.visited&((1<<PoseStage::RUN)|(1<<PoseStage::BRAKE)|(1<<PoseStage::RAMP_OUT))),"a gap in RAMP_IN reached RUN, BRAKE or a ramp out");
  c.path(m,0,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0 && m.over<=t.window,"saturated, clamped or left the window");
  const Rec stand=m.log.back();m.quiet(1000);c.settled(m);c.counters(m,1,0,0);
  c.req(m.log.back().last==stand.last,"build 41: the held counts moved");}
 c.ref="build41:frozen_pose_kept,held_at_rest";}

// Largest count change one accepted packet can ask for at pose p: every pose axis at its jump limit.
static int32_t jump_counts(const float* p,const PoseTune& t){
 int32_t base[6],m=0;ik(p,base);
 for(int sgn=0;sgn<64;++sgn){
  float q[6];int32_t c[6];
  for(int i=0;i<6;++i)q[i]=p[i]+(i<3?t.jump_lin:t.jump_ang)*((sgn>>i)&1?1.0f:-1.0f);
  ik(q,c);for(int i=0;i<6;++i)m=std::max(m,std::abs(c[i]-base[i]));}
 return m;}
// stop-and-loss-12: a stall shorter than gap_ms, and the two sides of the gap_ms edge.
static void stop_12(Case& c){
 // Sub-gap stall on a moving track, then resume at the wall-time pose: transparent.
 for(int k=0;k<4;++k){
  PoseTune t;
  if(k==1){t.lp_hz=20;t.interp=true;}
  if(k==2){t.lead=0.02f;t.lead_tau=0.004f;t.interp=true;t.div=1;}
  if(k==3){t.div=8;t.interp=true;t.gap_ms=200;}
  c.tune(t);
  was::PoseStage ref;ref.reset(t);
  Sim m(t);m.ref=&ref;
  m.run(t.in_ms+20,Hold{kHome});
  c.req(m.s.eng==PoseStage::RUN && m.zero() && m.ref_int==0 && m.ref_flt==0,"setup: the home stream did not reach RUN beside the old stage");
  m.ref_eng=0;
  const int64_t t0=m.now;const size_t at=m.log.size();
  const float amp_mm=k==3?1.5f:3.0f;   // 1 Hz: the pose moves less than jump_lin over the stall
  const auto track=[&](double,float* q){q[2]=amp_mm*float(std::sin(6.283185307*1.0*((m.now-t0)*1e-6)));return true;};
  m.run(1000,track);   // last packet at 990 ms, at the zero crossing: peak speed
  const int stall=t.gap_ms-10;
  float before[6];std::memcpy(before,m.in.in,sizeof(before));
  m.quiet(stall-10);
  c.req(m.s.eng==PoseStage::RUN && !m.s.frozen,"a stall shorter than gap_ms left RUN");
  const size_t at_resume=m.log.size();
  m.phase=m.now;m.run(1500,track);
  float moved=0;{float q[6]={};const double s=(double(stall)-10.0+1000.0)*1e-3;q[2]=amp_mm*float(std::sin(6.283185307*s));moved=std::fabs(q[2]-before[2]);}
  c.req(moved>0.5f*t.jump_lin && moved<t.jump_lin,"setup: the pose change over the stall is not just under the jump limit");
  c.req(m.s.eng==PoseStage::RUN && !m.s.frozen && m.following(),"END: the stall did not stay in RUN");
  c.counters(m,0,0,0);
  c.req(m.ref_int==0 && m.ref_flt==0 && m.ref_eng==0,"the stage is not bit-identical to the one before engagement across the stall");
  c.req(m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"a stall shorter than gap_ms visited another state");
  // The catch-up is the documented limit of no-snap: bounded by the jump limit and the rate cap.
  int32_t catch_up=0;for(int i=0;i<6;++i)for(size_t n=at_resume;n<at_resume+3 && n<m.log.size();++n)catch_up=std::max(catch_up,std::abs(m.log[n].want[i]-m.log[at_resume-1].want[i]));
  const float z[6]={};
  c.req(catch_up<=jump_counts(z,t)+jump_counts(z,t)/4,"the catch-up target is larger than the counts of the jump limit");
  Bound b;b.step=m.cap();b.dd=-1;b.bend=-1;b.capped=true;
  c.path(m,at,m.log.size(),b,"stall");
  c.ended(m);}
 // The edge: packet spacing of exactly gap_ms is a row; one period more is late and ramps out,
 // although no evaluation ever saw the stream stale.
 for(int k=0;k<3;++k){
  PoseTune t;if(k==2)t.div=8;
  c.tune(t);Sim m(t);const float p[6]={0,0,10,0,0,0},p2[6]={0,0,11,0,0,0};
  m.run(k==2?3604:3500,Hold{p});   // div 8: the last packet at 3600 ms is on an evaluation
  c.req(m.on(p),"setup: RUN");
  const int64_t last_rx=m.in.t0;const size_t at=m.log.size();
  // k 0: next packet exactly gap_ms later. k 1: gap_ms + one period. k 2 (div 8): gap_ms + 1 ms, between two evaluations.
  const int64_t spacing=int64_t(t.gap_ms)*1000+(k==0?0:k==1?int64_t(PoseTune::kTickUs)*t.div:1000);
  bool stale_seen=false;
  while(m.now<last_rx+spacing){m.run_us(PoseTune::kTickUs,none);if(m.s.eng!=PoseStage::RUN)stale_seen=true;}
  c.req(!stale_seen && m.s.eng==PoseStage::RUN && !m.s.frozen,"an evaluation saw the stream stale before the late packet");
  m.send(p2);
  while(m.seen<m.sent)m.periods(1,none);
  if(k==0){
   c.req(m.s.eng==PoseStage::RUN && !m.s.frozen && m.pose_is(p2),"a packet exactly gap_ms after the last was not accepted as a row");
   m.phase=m.in.t0;m.run(300,Hold{p2});
   c.running(m,p2);c.counters(m,0,0,0);
   Bound b;b.step=m.cap();b.dd=-1;b.bend=-1;b.capped=true;c.path(m,at,m.log.size(),b,"edge");
  } else {
   c.req(m.lost() && m.s.gaps==1 && m.s.jumps==0,"a late packet did not start a frozen hold (build 41)");
   c.req(m.pose_is(p),"REFERENCE: the late packet was applied");
   c.first(Case::delta(m,m.log.size()-1),rest_allow(m,peak(p),t.out_ms),"NO SNAP: the late packet moved the counts");
   m.quiet(t.out_ms+20);
   c.settled(m);c.counters(m,1,0,0);
   c.path(m,at,m.log.size(),ease_bound(m,0,shape(p),t.out_ms),"late");}
  if(k==2)c.ended(m);}
 c.ref="pose_followed_in_RUN,late_packet_not_applied";c.note="stall_catch_up_bound_is_the_rate_cap(documented_limit)";}

// A stream that jumps once in the given state and then stays on the new pose.
// where: 0 RUN, 1 RAMP_IN, 2 gap ramp out (already frozen), 3 commanded ramp out (not frozen), 4 BRAKE
static void jump_in(Case& c,PoseTune t,int where,const float* p,const float* j){
 c.tune(t);Sim m(t);
 const float q[6]={p[0],p[1],p[2]-1.0f,p[3],p[4],p[5]};   // a pose the stream returns with before it jumps
 const Bound b=wider(ease_bound(m,0,both(shape(p),shape(q)),std::min(t.in_ms,t.out_ms)),ease_bound(m,double(peak(p)),shape(j),std::min(t.in_ms,t.out_ms)));
 uint32_t gaps=0,jumps=1;size_t at=0;
 if(where==1){
  m.run(t.in_ms/2,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.g.x>0.3f,"setup: not in the ramp in");
 } else {
  to_run(c,m,p);at=m.log.size()-10;}
 if(where==2 || where==4){
  silence_to(c,m,where==2?20:50);gaps=1;
  if(where==2){
   // First returning packet is late (run 1); the second jumps away from it. Already frozen: not counted.
   m.phase=m.now;m.periods(int(10e-3/m.dt()),Hold{q});jumps=0;
   c.req(m.s.eng==m.lost_eng() && m.sent>0,"setup: first returning packet");
  } else {
   to_third(c,m,Hold{q},b.dd);
   m.periods(std::max(2,int(t.out_ms*0.05e-3/m.dt())),Hold{q});
   c.req(m.s.eng==PoseStage::BRAKE && m.s.g.v!=0,"setup: not inside the brake");}}
 if(where==3){
  m.in.park=true;m.run(t.out_ms*3/10,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"setup: commanded ramp out with a live stream");}
 // The jump packet.
 float held[6];std::memcpy(held,m.s.s,sizeof(held));
 while((m.now-m.phase)%m.interval)m.run_us(PoseTune::kTickUs,none);
 const size_t at_jump=m.log.size();const uint32_t sent0=m.sent;
 const Sim tw=m;
 m.periods(std::max(1,int(1e-3/m.dt())),Hold{j});
 while(m.seen<=sent0)m.periods(1,Hold{j});
 c.req(where==3?(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen):m.lost(),"a jump packet did not leave the stage frozen in a hold (build 41) / ramp out");
 c.req(m.pose_is(held),"REFERENCE: the jump packet was applied to the pose");
 c.counters(m,gaps,jumps,0);
 // The counts do not move with the packet: the same as a twin that never got it, for the
 // states that were ramping out anyway, and no speed step for the others.
 {Sim silent=tw;while(silent.log.size()<m.log.size())silent.periods(1,none);
  if(where==2 || (where==0 && m.s.gap_hold)){c.req(silent.log.back().last==m.log.back().last,"NO SNAP: the jump packet moved the counts off the silent ramp out");c.first(silent.log.back().last==m.log.back().last?0:1,0,"NO SNAP: jump packet in a frozen ramp out");}
  else c.first(Case::delta(m,at_jump),Case::delta(m,at_jump-1)+b.dd,"NO SNAP: the jump packet changed the speed of the counts");}
 if(where==3){
  // Park stays set: no rejoin, home, and it stays there with the stream on the far pose.
  m.run(t.out_ms+20,Hold{j});
  c.parked(m);c.counters(m,0,1,0);
  c.req(m.pose_is(held) && !(m.visited&(1<<PoseStage::BRAKE)),"REFERENCE: a far pose under park was applied or started a brake");
  m.run(800,Hold{j});c.parked(m);
 } else {
  // The jump packet starts a new run: two more and the stage brakes, re-bases and cross-fades.
  Rj r=to_third(c,m,Hold{j},b.dd,nullptr,1);
  finish(c,m,r,Hold{j},j);
  c.running(m,j);
  c.counters(m,gaps,jumps,1);}
 c.path(m,at,m.log.size(),b);
 c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
 c.ended(m);}
// stop-and-loss-18
static void stop_18(Case& c){
 const float p[6]={0,0,10,0,0,0},jl[6]={0,0,16,0,0,0},ja[6]={0,0,10,0.06f,0,0};
 for(int where=0;where<5;++where){
  // Build 41: where 4 needs a brake with speed left, which a gap reaches only under the build-40 rule (from a hold
  // at rest the brake re-bases at once): that part runs under it (note part_legacy_build40_gap_rule).
  if(where==4){LegacyGap lg;jump_in(c,PoseTune{},where,p,jl);jump_in(c,PoseTune{},where,p,ja);continue;}
  jump_in(c,PoseTune{},where,p,jl);
  jump_in(c,PoseTune{},where,p,ja);}
 jump_in(c,fast(),0,p,jl);{LegacyGap lg;jump_in(c,fast(),4,p,ja);}
 // A far pose as the very first packet after a start is not a jump: it is ramped in.
 {PoseTune t;c.tune(t);Sim m(t);const float far[6]={0,0,12,0.04f,-0.03f,0};
  c.req(peak(far)<t.window,"setup: the far pose is outside the window");
  m.periods(1,Hold{far});
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.jumps==0,"a far first packet was refused as a jump");
  c.first(first_out(m),0,"NO SNAP: a far first packet moved the counts in its first period");
  m.run(t.in_ms+10,Hold{far});
  c.running(m,far);c.counters(m,0,0,0);
  c.path(m,0,m.log.size(),ease_bound(m,0,shape(far),t.in_ms));}
 // A 10 degree, 1 Hz sine in 10 ms steps never trips the guard.
 {PoseTune t;t.window=PoseTune::kWindowMax;c.tune(t);Sim m(t);
  m.run(8000,[](double s,float* q){q[3]=0.1745329f*float(std::sin(6.283185307*s));return true;});
  c.req(m.s.eng==PoseStage::RUN && m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"a 10 degree 1 Hz sine left RUN");
  c.counters(m,0,0,0);}
 c.ref="jump_pose_not_applied,B=issued_counts_at_rebase";}

// stop-and-loss-20: a non-finite pose value reaching the stage. Four cases, one line each.
// where: 0 in RUN, 1 as the first packet after start, 2 as the first packet after a gap (from PARKED), 3 as the first returning packet in a ramp out
static void bad_value(Case& c,int where,bool interp){
 const float bads[3]={std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),-std::numeric_limits<float>::infinity()};
 for(float bad:bads)for(int axis:{2,3}){
  PoseTune t;t.interp=interp;c.tune(t);Sim m(t);
  const float p[6]={0,0,10,0,0,0},good[6]={0,0,9,0.005f,0,0};
  float nanp[6];std::memcpy(nanp,p,sizeof(nanp));nanp[axis]=bad;
  const Bound b=wider(ease_bound(m,0,shape(p),t.out_ms),ease_bound(m,double(peak(p)),shape(good),t.in_ms));
  size_t at=0;uint32_t gaps=0,jumps=0,rejoins=0;
  if(where==0){to_run(c,m,p);at=m.log.size()-10;}
  // Build 41: after the gap the stage holds at rest (was: parked); the bad packet meets the hold.
  if(where==2){to_run(c,m,p);at=m.log.size()-10;m.quiet(t.gap_ms+t.out_ms+20);c.settled(m);gaps=1;}
  if(where==3){to_run(c,m,p);at=m.log.size()-10;silence_to(c,m,40);gaps=1;}
  // The bad packet, then the stream is good again.
  m.phase=m.now;
  const size_t at_bad=m.log.size();
  const Sim tw=m;
  m.periods(int(10e-3/m.dt()),Hold{nanp});
  Sim silent=tw;silent.periods(int(10e-3/m.dt()),none);
  // Whatever the state, a non-finite packet must not move any count.
  bool still=true;
  for(size_t k=at_bad;k<m.log.size();++k)if(m.log[k].last!=silent.log[k].last || m.log[k].want!=silent.log[k].want)still=false;
  c.req(still,"NO SNAP: a non-finite packet moved the counts (they differ from a twin that never got it)");
  c.first(still?0:Case::delta(m,at_bad),0,"NO SNAP: first count change caused by a non-finite packet is not zero");
  if(where==0){
   c.req(m.lost() && m.s.jumps==1 && m.s.gaps==0,"a non-finite packet in RUN was not refused as a jump");
   c.req(m.pose_is(p),"REFERENCE: a non-finite packet was applied to the pose");
   jumps=1;}
  // Good packets: the first is still refused where the previous one is the comparison (in RUN);
  // three good ones in a row bring the stage back by brake and cross-fade, or by a ramp in.
  for(int n=0;n<int((t.out_ms/2+t.in_ms+200)*1e-3/m.dt());++n)m.periods(1,Hold{good});
  rejoins=(where==0 || where==3 || (where==2 && m.s.gap_hold))?1:0;   // build 41: from a hold it is a rejoin
  c.req(m.finite,"a non-finite value reached the pose chain (s or l)");
  c.req(m.over<=peak(p)+peak(good)+2,"the counts left the range of the poses involved");
  c.running(m,good);
  // A stage that takes a non-finite first packet has no designed counters to hold it to.
  if(where!=1)c.counters(m,gaps,jumps,rejoins);
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  if(trace() && c.fails){
   std::fprintf(stderr,"  %s %s where %d axis %d bad %g interp %d: end %s g%u j%u r%u finite %d over %d last %d %d %d %d %d %d s %g %g %g %g %g %g u %g %g %g %g %g %g\n",c.id,c.name,where,axis,double(bad),int(interp),
    eng_name(m.s.eng),m.s.gaps,m.s.jumps,m.s.rejoins,int(m.finite),int(m.over),int(m.s.last[0]),int(m.s.last[1]),int(m.s.last[2]),int(m.s.last[3]),int(m.s.last[4]),int(m.s.last[5]),
    double(m.s.s[0]),double(m.s.s[1]),double(m.s.s[2]),double(m.s.s[3]),double(m.s.s[4]),double(m.s.s[5]),double(m.s.u[0]),double(m.s.u[1]),double(m.s.u[2]),double(m.s.u[3]),double(m.s.u[4]),double(m.s.u[5]));}
  c.ended(m);}
 c.ref="bad_pose_never_applied";}
static void stop_20_run(Case& c){bad_value(c,0,false);}
static void stop_20_run_interp(Case& c){bad_value(c,0,true);}
static void stop_20_first(Case& c){bad_value(c,1,false);}
static void stop_20_parked(Case& c){bad_value(c,2,false);}
static void stop_20_return(Case& c){bad_value(c,3,false);}

// stop-and-loss-22: a flapping stream.
static void stop_22(Case& c){
 for(int k=0;k<2;++k){
  // Bursts of two: never re-engage. The counts are those of a silent ramp out.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size();
   silence_to(c,m,15);
   m.visited=0;m.phase=m.now;Sim tw=m;
   // Two packets 10 ms apart, then silence for longer than gap_ms, again and again.
   const int cycle=2+(t.gap_ms+50)/10;
   const auto flap=[&](double s,float* q){std::memcpy(q,p,sizeof(float)*6);return (int64_t(s*100+0.5)%cycle)<2;};
   bool same=true;
   for(int n=0;n<int((t.out_ms+100)*1e-3/m.dt());++n){
    m.periods(1,flap);tw.periods(1,none);
    if(m.log.back().last!=tw.log.back().last)same=false;}
   c.req(m.sent>tw.sent+6,"setup: the stream did not flap");
   c.req(same,"NO SNAP: a flapping stream moved the counts off the silent hold");
   c.first(same?0:1,0,"NO SNAP: first count change caused by a flap is not zero");
   c.settled(m);c.counters(m,1,0,0);
   c.req(m.visited==(1<<PoseStage::HOLD),"a flapping stream visited other states than HOLD (build 41)");
   // Build 41 (was: parked, a third packet in a row ramps in from zero): held, flapping on does nothing, a third
   // packet in a row re-bases on the held counts and cross-fades (a rejoin).
   m.run(1000,flap);c.settled(m);
   const size_t at_in=m.log.size();
   while((m.now-m.phase)%m.interval)m.run_us(PoseTune::kTickUs,none);
   m.phase=m.now;m.quiet(t.gap_ms+20);m.phase=m.now;
   m.run(t.in_ms+100,Hold{p});
   c.running(m,p);c.counters(m,1,0,1);
   c.path(m,at-10,m.log.size(),ease_bound(m,double(peak(p)),shape(p),std::min(t.in_ms,t.out_ms)));
   c.req(Case::delta(m,at_in)==0,"the counts moved while the parked stage was flapped at");
   c.ended(m);}
  // Bursts of three: each reaches BRAKE and loses the stream again.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size();
   silence_to(c,m,20);
   const Bound b=ease_bound(m,double(peak(p)),shape(p),std::min(t.in_ms,t.out_ms));
   uint32_t gaps=1;
   for(int burst=0;burst<3 && !k;++burst){
    // Build 41: from a hold at rest the brake re-bases at once (a rejoin), and the loss comes in the ramp in.
    to_third(c,m,Hold{p},b.dd);
    c.req(m.s.eng==PoseStage::BRAKE,"a burst of three did not reach BRAKE");
    while((m.s.eng==PoseStage::BRAKE || m.s.eng==PoseStage::RAMP_IN) && m.now-m.in.t0<int64_t(t.gap_ms+50)*1000)m.periods(1,none);
    ++gaps;
    c.req(m.lost(),"losing the stream after a burst of three did not return to a frozen hold");
    c.counters(m,gaps,0,gaps-1);
    m.quiet(t.out_ms/20);}
   if(k){
    to_third(c,m,Hold{p},b.dd);
    while((m.s.eng==PoseStage::BRAKE || m.s.eng==PoseStage::RAMP_IN) && m.now-m.in.t0<int64_t(t.gap_ms+50)*1000)m.periods(1,none);
    ++gaps;c.req(m.lost(),"losing the stream after a burst of three did not return to a frozen hold");}
   m.quiet(t.out_ms+t.gap_ms);
   c.settled(m);c.counters(m,gaps,0,gaps-1);
   c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced");
   c.path(m,at-10,m.log.size(),b);
   c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");}}
 c.ref="build41:frozen_pose_kept,held_at_rest,three_in_a_row_rejoins";}

// ---------------------------------------------------------------- return and rejoin
static const float kQ2[6]={0,0,-10,0.01f,0,0};
// Ramp out of p, brake, cross-fade of the counts held from p to q.
static Bound ret_bound(const Sim& m,const float* p,const float* q){
 const PoseTune& t=m.s.tune;
 return wider(ease_bound(m,0,shape(p),t.out_ms),ease_bound(m,double(peak(p)),shape(q),std::min(t.in_ms,t.out_ms)));}
static void no_post(Case&,Sim&,Rj&,const Bound&){}
// RUN on p, silence to pct of the ramp out, the stream returns on q for good. The silent twin
// runs beside it to the end of the brake.
template<class P> static void ret_pct(Case& c,PoseTune t,int pct,const float* p,const float* q,P post){
 c.tune(t);Sim m(t);
 to_run(c,m,p);const size_t at=m.log.size()-10;
 silence_to(c,m,pct);
 const Bound b=ret_bound(m,p,q);
 Sim tw=m;
 Rj r=to_third(c,m,Hold{q},b.dd,&tw);
 const size_t third=m.log.size();
 finish(c,m,r,Hold{q},q,2.0f,&tw);
 c.running(m,q);
 c.counters(m,1,0,r.from_parked?0:1);
 const double per=m.dt()*1e3;
 c.req(double(m.log.size()-third)*per<=t.out_ms/2+t.in_ms+4*per,"END: brake and ramp in took longer than out_ms / 2 + in_ms");
 c.path(m,at,m.log.size(),b);
 c.req(m.s.saturated==0 && m.s.clamped==0 && m.over<=t.window,"saturated, clamped or left the window");
 post(c,m,r,b);
 c.ended(m);}

// return-and-rejoin-01: return with a different pose at 10, 50 and 90 % of the ramp out.
static void return_01(Case& c){
 for(int pct:{10,50,90}){
  ret_pct(c,PoseTune{},pct,kP20,kQ2,no_post);
  ret_pct(c,fast(),pct,kP20,kQ2,no_post);}
 {PoseTune t;t.div=1;ret_pct(c,t,50,kP20,kQ2,no_post);}
 {PoseTune t;t.div=8;ret_pct(c,t,50,kP20,kQ2,no_post);}
 {PoseTune t;t.in_ms=1000;t.out_ms=6000;ret_pct(c,t,50,kP20,kQ2,no_post);}
 c.ref="frozen_pose_kept_to_rebase,B=issued_counts";}

// return-and-rejoin-02: return at 1 % of the ramp out.
static void return_02(Case& c){
 ret_pct(c,PoseTune{},1,kP20,kQ2,[](Case& c,Sim& m,Rj& r,const Bound&){
  const PoseTune& t=m.s.tune;const double per=m.dt()*1e3;
  // The brake undoes the speed built up since the ramp out began: about as long as that took.
  c.req(r.brake_periods*per<=t.out_ms/100+20+10+4*per,"the brake at 1 % took longer than the ramp out had run");
  int32_t e[6];ik(kP20,e);bool nearp=true;
  for(int i=0;i<6;++i)if(std::abs(m.s.B[i]-e[i])>std::abs(e[i])/100+2)nearp=false;
  c.req(nearp,"REFERENCE: B at a 1 % return is not about IK(frozen pose)");});
 ret_pct(c,fast(),1,kP20,kQ2,no_post);
 c.ref="frozen_pose_kept_to_rebase,B~IK(frozen_pose)";}

// return-and-rejoin-03: return at 99 % of the ramp out.
static void return_03(Case& c){
 const float q[6]={0,0,-10,0,0,0};
 const auto post=[](Case& c,Sim& m,Rj& r,const Bound&){
  // No way back toward the old pose: from the return on no count goes further out on the
  // side of the frozen pose than it was.
  int32_t e[6];ik(kP20,e);bool back=false;
  for(int i=0;i<6;++i){const int sg=e[i]>0?1:-1;
   for(size_t k=r.ret;k<m.log.size();++k)if(sg*m.log[k].last[i]>sg*m.log[r.ret-1].last[i]+1)back=true;}
  c.req(!back,"NO SNAP: the counts went back toward the old pose after a late return");
  c.req(r.from_parked || held_max(m.s.B)<=peak(kP20)/20+2,"REFERENCE: B at a 99 % return is not the few counts left");};
 ret_pct(c,PoseTune{},99,kP20,q,post);
 ret_pct(c,PoseTune{},97,kP20,q,post);
 ret_pct(c,fast(),90,kP20,q,post);
 ret_pct(c,fast(),99,kP20,q,post);   // lands before the third packet: a start from PARKED
 c.ref="B=issued_counts(small),no_way_back";}

// return-and-rejoin-04: the first count change caused by the return itself.
static void return_04(Case& c){
 const float far[6]={0,0,-14,-0.03f,0.02f,0};   // far on the other side: applied early it would show at once
 c.req(peak(far)>1000 && peak(far)<PoseTune{}.window,"setup: the far pose");
 for(int k=0;k<2;++k)for(int pct:{10,50,90}){
  PoseTune t=k?fast():PoseTune{};
  ret_pct(c,t,pct,kP20,far,[](Case& c,Sim& m,Rj& r,const Bound&){
   const PoseTune& t=m.s.tune;
   const Bound out=ease_bound(m,0,shape(kP20),t.out_ms);
   // The brake against the silent ramp out: the speed changes by no more than the two
   // decelerations of the ease together.
   c.req(r.from_parked || r.brake_dd<=2L*out.dd,"NO SNAP: the brake changed the speed by more than the ease allows against the silent ramp out");
   c.req(r.from_parked || r.rebase_step<=1+rest_allow(m,m.over,std::min(t.in_ms,t.out_ms)),"NO SNAP: the target moved in the re-base period by more than the first period of the ease");
   c.req(r.from_parked || r.brake_periods>=1,"the return did not go through the brake");});}
 c.ref="equal_to_silent_twin_until_third_packet,frozen_through_brake";}

// return-and-rejoin-05: return after the stage has fully parked.
static void return_05(Case& c){
 {PoseTune t;t.window=PoseTune::kWindowMax;from_parked(c,t,kP20,kHeaveDown);}
 {PoseTune t;t.window=PoseTune::kWindowMax;from_parked(c,t,kP20,kRoll);}
 {PoseTune t=fast();t.window=PoseTune::kWindowMax;from_parked(c,t,kP20,kHeaveUp);}
 c.ref="zero_kept,B=0,not_a_rejoin";}

// return-and-rejoin-06: the third good packet around the period the ramp out lands.
static void return_06(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t;if(k)t.div=8;
  const float* p=kP20;const float* q=kQ2;
  size_t L=0;
  {Sim m(t);m.run(t.in_ms+500,Hold{p});m.quiet(t.gap_ms+t.out_ms+100);
   for(size_t n=0;n<m.log.size();++n)if(m.log[n].eng==PoseStage::RAMP_OUT && m.log[n].g==0){L=n;break;}}
  c.req(L>0,"setup: the landing period was not found");
  const int per_pkt=int(10e-3/(double(PoseTune::kTickUs*t.div)*1e-6)+0.5);   // periods between packets (not whole at div 8)
  int brakes=0,starts=0;
  for(int off=-5;off<=5;++off){
   c.tune(t);Sim m(t);
   to_run(c,m,p);const size_t at=m.log.size()-10;
   while(m.log.size()+2*size_t(per_pkt)<L+size_t(off))m.periods(1,none);
   const Bound b=ret_bound(m,p,q);
   Sim tw=m;
   Rj r=to_third(c,m,Hold{q},b.dd,&tw);
   if(r.from_parked)++starts; else ++brakes;
   const size_t third=m.log.size()-1;
   finish(c,m,r,Hold{q},q);
   // Nothing moves in the transition: the brake has no speed to shed.
   long moved=0;for(size_t n=third;n<=r.rebase && n<m.log.size();++n)moved=std::max(moved,Case::delta(m,n));
   c.first(moved,2,"NO SNAP: the counts moved by more than the lag left when the return met the landing");
   if(!r.from_parked)c.req(r.brake_periods<=8,"a brake at the landing took more than a few periods");
   c.running(m,q);
   c.counters(m,1,0,r.from_parked?0:1);
   c.path(m,at,m.log.size(),b);
   c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
   c.ended(m);}
  c.req(brakes>0 && starts>0,"setup: the sweep did not cover both sides of the landing");}
 c.ref="B=issued_counts(0_or_residual)";}

// return-and-rejoin-07: the brake is entered and the stream goes silent again.
static void return_07(Case& c){
 for(int k=0;k<2;++k)for(int pct:{20,50,80}){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
  to_run(c,m,p);const size_t at=m.log.size()-10;
  silence_to(c,m,pct);
  const Bound b=ease_bound(m,0,shape(p),t.out_ms);
  Sim tw=m;
  to_third(c,m,Hold{kQ2},b.dd,&tw);
  const int64_t last_rx=m.in.t0;
  while(m.s.eng==PoseStage::BRAKE && m.now<last_rx+int64_t(t.gap_ms+50)*1000)m.periods(1,none);
  const size_t at_loss=m.log.size()-1;
  c.req(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen,"losing the stream in BRAKE did not return to a frozen ramp out");
  c.counters(m,2,0,0);
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced by the brake");
  c.first(Case::delta(m,at_loss),Case::delta(m,at_loss-1)+b.dd,"NO SNAP: the second loss changed the speed of the counts");
  m.quiet(t.out_ms+t.gap_ms);
  c.parked(m);c.counters(m,2,0,0);
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced");
  c.req(!(m.visited&(1<<PoseStage::PARKED))==false && (m.visited&(1<<PoseStage::BRAKE)),"the brake was not visited");
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  m.quiet(500);c.parked(m);
  c.ended(m);}
 c.ref="frozen_pose_kept,no_rebase,parked_at_zero";}

// return-and-rejoin-08: a jump packet during the brake, then a steady stream.
static void return_08(Case& c){
 const float p[6]={0,0,10,0,0,0},jl[6]={0,0,16,0,0,0},ja[6]={0,0,10,0.06f,0,0},jf[6]={0,0,-14,0,0.03f,0};
 jump_in(c,PoseTune{},4,p,jl);
 jump_in(c,PoseTune{},4,p,ja);
 jump_in(c,PoseTune{},4,kP20,jf);
 jump_in(c,fast(),4,p,jl);
 c.ref="jump_pose_not_applied,B=issued_counts_at_rebase";}

// return-and-rejoin-09: the stream is lost again during the ramp in of a rejoin.
static void return_09(Case& c){
 const float q3[6]={0,0,12,-0.02f,0.01f,0};
 for(int k=0;k<2;++k)for(float stop_g:{0.15f,0.4f,0.8f}){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
  to_run(c,m,p);const size_t at=m.log.size()-10;
  // 20 %: the brake comes to rest away from home (from half way it lands exactly on home).
  silence_to(c,m,20);
  const Bound b1=ret_bound(m,p,kQ2);
  const Bound b=wider(b1,ease_bound(m,double(peak(p))+double(peak(kQ2)),both(shape(kQ2),shape(q3)),std::min(t.in_ms,t.out_ms)));
  Rj r=to_third(c,m,Hold{kQ2},b.dd);
  finish(c,m,r,Hold{kQ2},kQ2,stop_g);
  if(trace() && !(m.s.eng==PoseStage::RAMP_IN && m.s.b.x>0 && m.s.g.x>=stop_g && m.s.g.x<1))std::fprintf(stderr,"  return-09 k %d stop_g %g: %s g %g b %g B %d parked %d rejoins %u brake %d last %d\n",k,double(stop_g),eng_name(m.s.eng),double(m.s.g.x),double(m.s.b.x),int(held_max(m.s.B)),int(r.from_parked),m.s.rejoins,r.brake_periods,int(m.s.last[0]));
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.b.x>0 && m.s.g.x>=stop_g && m.s.g.x<1,"setup: not inside the cross-fade of the rejoin");
  const int64_t last_rx=m.in.t0;
  while(m.s.eng==PoseStage::RAMP_IN && m.now<last_rx+int64_t(t.gap_ms+50)*1000)m.periods(1,none);
  const size_t at_loss=m.log.size()-1;
  c.req(m.lost(),"a loss in the cross-fade did not start a frozen hold (build 41)");
  c.counters(m,2,0,1);
  c.first(Case::delta(m,at_loss),Case::delta(m,at_loss-1)+b.dd,"NO SNAP: the loss in the cross-fade changed the speed of the counts");
  float frozen_pose[6];std::memcpy(frozen_pose,m.s.s,sizeof(frozen_pose));
  m.quiet(t.out_ms*30/100);
  c.req(m.lost() && m.s.g.x>0 && m.pose_is(frozen_pose),"setup: second hold (build 41)");
  Sim tw=m;
  Rj r2=rejoin(c,m,Hold{q3},q3,b.dd,&tw);
  c.req(!r2.from_parked,"setup: the second return was a start from PARKED");
  c.running(m,q3);
  c.counters(m,2,0,2);
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="B=blended_counts_at_second_rebase";}

// return-and-rejoin-10: the stream returns with the pose it left with.
static void return_10(Case& c){
 for(int k=0;k<2;++k)for(int pct:{1,10,50,90}){
  PoseTune t=k?fast():PoseTune{};
  ret_pct(c,t,pct,kP20,kP20,[](Case& c,Sim& m,Rj& r,const Bound&){
   if(r.from_parked)return;
   // From the re-base on: straight from the braked counts to IK(p). No dip toward home, no
   // overshoot: the blend of two points of the curved path IK(g * p) lies off that path by no
   // more than an eighth of its curvature, and that is all the room given.
   const long bow=long(std::ceil(shape(kP20).C/8.0))+1;
   int32_t e[6];ik(kP20,e);bool mono=true,inside=true;
   for(int i=0;i<6;++i){const int sg=e[i]>0?1:-1;long top=sg*m.log[r.rebase-1].last[i];
    for(size_t n=r.rebase;n<m.log.size();++n){
     const long v=sg*m.log[n].last[i];
     if(v<top-bow)mono=false;
     if(v>top)top=v;
     if(v>sg*e[i]+bow || v<sg*m.s.B[i]-1)inside=false;
     c.max_over=std::max(c.max_over,v-sg*e[i]);}}
   c.req(mono,"NO SNAP: a return on the same pose dipped toward home during the cross-fade");
   c.req(inside,"NO SNAP: a return on the same pose left the span between the braked counts and IK(pose)");});}
 char note[64];std::snprintf(note,sizeof(note),"overshoot_past_IK(pose)_max=%ld_counts",c.max_over);c.note=note;
 c.ref="B~IK(g0*pose),monotone_to_IK(pose)";}

// return-and-rejoin-11: return with a pose at the opposite end of the window.
static void return_11(Case& c){
 for(int pct:{5,50}){
  PoseTune t;t.window=PoseTune::kWindowMax;
  ret_pct(c,t,pct,kHeaveUp,kHeaveDown,[](Case& c,Sim& m,Rj&,const Bound& b){
   c.req(peak(kHeaveUp)>10000 && peak(kHeaveDown)>10000,"setup: the poses are not at the two ends of the window");
   c.req(m.s.saturated==0,"NO SNAP: the full-span cross-fade ran into the rate cap");
   c.req(m.s.clamped==0 && m.over<=m.s.tune.window,"the full-span cross-fade left the window");
   c.req(m.s.jumps==0,"the returning far pose was judged as a jump");
   c.req(b.step<m.cap(),"the ease bound of the full span is not below the rate cap");});}
 {PoseTune t=fast();t.window=PoseTune::kWindowMax;ret_pct(c,t,10,kHeaveUp,kHeaveDown,no_post);}
 c.ref="B=issued_counts,window_kept";}

// return-and-rejoin-12: a stall shorter than gap_ms with a pose change under, and over, the jump limit.
static void return_12(Case& c){
 const float p[6]={0,0,10,0,0,0};
 // Under the limit: no engagement event at all. The catch-up is the documented limit of no-snap.
 for(int k=0;k<3;++k){
  PoseTune t;if(k==1)t.interp=true;if(k==2){t.div=8;t.gap_ms=200;}
  c.tune(t);
  const float q[6]={0,0,11.9f,k?0.019f:0.0f,0,0};
  was::PoseStage ref;ref.reset(t);
  Sim m(t);m.ref=&ref;
  to_run(c,m,p);m.ref_int=m.ref_flt=m.ref_eng=0;
  const size_t at=m.log.size();
  int32_t before[6];std::memcpy(before,m.s.last,sizeof(before));
  m.quiet(t.gap_ms-20);                       // the next packet is gap_ms - 10 after the last
  c.req(m.s.eng==PoseStage::RUN && !m.s.frozen,"a stall shorter than gap_ms left RUN");
  m.phase=m.now;
  m.run(600,Hold{q});
  c.running(m,q);
  c.counters(m,0,0,0);
  c.req(m.visited==((1<<PoseStage::RAMP_IN)|(1<<PoseStage::RUN)),"a stall under gap_ms and under the jump limit visited another state");
  c.req(m.ref_int==0 && m.ref_flt==0 && m.ref_eng==0,"the catch-up is not bit-identical to the stage before engagement");
  int32_t e[6],moved=0;ik(q,e);for(int i=0;i<6;++i)moved=std::max(moved,std::abs(e[i]-before[i]));
  c.req(moved>0 && moved<=jump_counts(p,t),"the catch-up is larger than the counts of the jump limit");
  // Issued at the rate cap and no faster; there in the time the cap needs.
  size_t arrived=at;for(size_t n=at;n<m.log.size();++n){bool there=true;for(int i=0;i<6;++i)if(m.log[n].last[i]!=e[i])there=false;if(there){arrived=n;break;}}
  const size_t gone=at+size_t((t.gap_ms-20)*1e-3/m.dt());
  c.req(arrived>gone && arrived-gone<=size_t(moved/m.cap())+size_t(20e-3/m.dt())+3,"the catch-up took longer than the rate cap needs");
  Bound b;b.step=m.cap();b.dd=-1;b.bend=-1;b.capped=true;
  c.path(m,at,m.log.size(),b,"stall");
  c.ended(m);}
 // Over the limit: refused as a jump, and rejoined by brake and cross-fade.
 for(int k=0;k<2;++k){
  PoseTune t;c.tune(t);
  const float q[6]={0,0,k?10.0f:12.5f,k?0.03f:0.0f,0,0};
  Sim m(t);
  to_run(c,m,p);const size_t at=m.log.size()-10;
  m.quiet(t.gap_ms-20);
  m.phase=m.now;
  const Bound b=ret_bound(m,p,q);
  const size_t at_jump=m.log.size();
  m.periods(1,Hold{q});
  c.req(m.lost() && m.pose_is(p),"a change over the jump limit after a stall was not refused");
  c.counters(m,0,1,0);
  c.first(Case::delta(m,at_jump),rest_allow(m,peak(p),t.out_ms),"NO SNAP: the refused packet moved the counts");
  Rj r=to_third(c,m,Hold{q},b.dd,nullptr,1);
  finish(c,m,r,Hold{q},q);
  c.running(m,q);
  c.counters(m,0,1,1);
  c.path(m,at,m.log.size(),b,"refused");
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");}
 c.ref="RUN_kept_under_limit,jump_pose_not_applied";c.note="stall_catch_up_bound_is_the_rate_cap(documented_limit)";}

// return-and-rejoin-13: packets that never make a run of three during the ramp out.
static void return_13(Case& c){
 for(int k=0;k<2;++k)for(int pattern=0;pattern<4;++pattern){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
  to_run(c,m,p);const size_t at=m.log.size()-10;
  silence_to(c,m,10);
  m.visited=0;m.phase=m.now;
  Sim tw=m;
  const int gap_slots=t.gap_ms/10+1;          // 10 ms slots: the first spacing wider than gap_ms
  // 0: one packet every 150 ms. 1: pairs. 2: one packet every first spacing over gap_ms. 3: pairs whose pose jumps.
  const auto pat=[&](double s,float* q){
   const int64_t slot=int64_t(s*100+0.5);
   std::memcpy(q,kQ2,sizeof(float)*6);
   if(pattern==0)return slot%15==0;
   if(pattern==2)return slot%gap_slots==0;
   if(pattern==3 && slot%(gap_slots+2)==1)q[2]=25;
   return slot%(gap_slots+2)<2;};
  bool same=true;
  for(int n=0;n<int((t.out_ms+200)*1e-3/m.dt());++n){
   m.periods(1,pat);tw.periods(1,none);
   if(m.log.back().last!=tw.log.back().last || m.log.back().want!=tw.log.back().want)same=false;}
  c.req(m.sent>=tw.sent+4,"setup: no packets were sent");
  c.req(same,"NO SNAP: packets short of a run of three moved the counts off the silent hold");
  c.first(same?0:1,0,"NO SNAP: first count change after a flapping return is not zero");
  c.settled(m);c.counters(m,1,0,0);
  c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced");
  c.req(m.visited==(1<<PoseStage::HOLD),"states other than HOLD were visited (build 41)");
  m.run(1000,pat);
  c.settled(m);c.counters(m,1,0,0);
  c.path(m,at,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));
  c.ended(m);}
 c.ref="build41:frozen_pose_kept,equal_to_silent_hold";}

// return-and-rejoin-14: ten loss / return cycles in a row.
static void return_14(Case& c){
 const float poses[5][6]={{0,0,-10,0.01f,0,0},{0,0,15,0,-0.02f,0},{3,-2,5,0,0,0.03f},{0,0,20,0,0,0},{-4,3,-12,0.015f,0.01f,-0.02f}};
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);
  to_run(c,m,kP20);const size_t at=m.log.size()-10;
  Shape sh=shape(kP20);int32_t pk=peak(kP20);
  for(const auto& q:poses){sh=both(sh,shape(q));pk=std::max(pk,peak(q));}
  const Bound b=ease_bound(m,double(pk),sh,std::min(t.in_ms,t.out_ms));
  for(int cycle=0;cycle<10;++cycle){
   const float* q=poses[cycle%5];
   silence_to(c,m,10+8*cycle);
   Sim tw=m;
   Rj r=rejoin(c,m,Hold{q},q,b.dd,&tw);
   c.req(!r.from_parked,"setup: a cycle returned after parking");
   c.running(m,q);
   c.counters(m,uint32_t(cycle+1),0,uint32_t(cycle+1));
   m.run(200,Hold{q});
   c.running(m,q);}
  c.counters(m,10,0,10);
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="exact_IK_after_every_rebase";}

// return-and-rejoin-15: rejoin with the filter chain on.
static void return_15(Case& c){
 struct V {const char* tag;bool interp;float lp,slew_lin,slew_ang,lead,tau;uint32_t div;};
 const V vs[]={
  {"interp",true,0,0,0,0,0,2},
  {"interp_lp20",true,20,0,0,0,0,2},
  {"interp_slew",true,0,50,0.5f,0,0,2},
  {"interp_lead_div1",true,0,0,0,0.02f,0.004f,1},
  {"interp_lp10_lead_max_div8",true,10,0,0,0.1f,0.05f,8},
  {"interp_lead_max_div4",true,0,0,0,0.1f,0.05f,4},
  {"hold_lp30_div4",false,30,0,0,0,0,4}};
 long worst=0;
 for(const V& v:vs)for(int pct:{15,60}){
  PoseTune t;t.interp=v.interp;t.lp_hz=v.lp;t.slew_lin=v.slew_lin;t.slew_ang=v.slew_ang;t.lead=v.lead;t.lead_tau=v.tau;t.div=v.div;
  if(v.lead>0)t.rate=100000;     // the led stream alone runs at the default cap; the ease bound must stay below it
  c.tune(t);
  was::PoseStage ref;ref.reset(t);
  Sim m(t);m.ref=&ref;
  const auto track=[&](double,float* q){
   const double s=m.now*1e-6;
   q[2]=10.0f*float(std::sin(6.283185307*0.5*s+0.4));q[3]=0.02f*float(std::cos(6.283185307*0.5*s+0.4));return true;};
  const float amp[6]={0,0,10,0.02f,0,0};
  m.run(t.in_ms+2600,track);     // stop near the peak speed of the wave
  c.req(m.following(),"setup: the track did not reach RUN");
  const double per=m.dt()*1e3;
  const Stream st=stream_of(m,size_t((t.in_ms+600)/per),m.log.size());
  const size_t at=m.log.size()-10;
  const int T=std::min(t.in_ms,t.out_ms);
  // The lead adds lead * rate to the pose: its counts ride on the same eases.
  Bound b=with_stream(wider(ease_bound(m,0,shape(amp),t.out_ms),ease_bound(m,double(peak(amp))*1.2,shape(amp),T)),m,st,T,true);
  if(trace())std::fprintf(stderr,"  return-15 %s pct %d: stream step %d dd %d bend %d, bound step %d dd %d bend %d cap %d\n",v.tag,pct,st.step,st.dd,st.bend,b.step,b.dd,b.bend,m.cap());
  silence_to(c,m,pct);
  Sim tw=m;tw.ref=nullptr;
  Rj r=to_third(c,m,track,b.dd,&tw);
  finish(c,m,r,track,nullptr);
  worst=std::max(worst,r.rebase_step);
  c.req(!r.from_parked,"setup: the return was a start from PARKED");
  c.counters(m,1,0,1);
  // Following again: after a settling time the counts are those of the stage before engagement.
  m.run(1500,track);m.ref_int=m.ref_flt=m.ref_eng=0;
  m.run(2500,track);
  c.req(m.following(),"END: not in RUN on IK(led pose) after the rejoin");
  c.req(m.ref_int==0 && m.ref_eng==0,"after the rejoin the counts differ from the stage before engagement");
  c.req(m.finite,"a non-finite value in the pose chain");
  c.path(m,at,m.log.size(),b,v.tag);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 char note[64];std::snprintf(note,sizeof(note),"rebase_period_step_max=%ld",worst);c.note=note;
 c.ref="B=issued_counts(lead_residual_included),chain_restarts_on_live_pose";}

// return-and-rejoin-16: poses keep arriving while park is set.
static void return_16(Case& c){
 const float far[6]={0,0,-30,-0.05f,0.04f,0};
 for(int k=0;k<2;++k){
  // Frozen by a gap first, then park, then the stream returns far away and stays.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size()-10;
   silence_to(c,m,20);
   m.in.park=true;m.periods(std::max(1,int(50e-3/m.dt())),none);
   c.req(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen,"park in a gap hold (build 41) did not start a frozen ramp out");
   m.visited=0;m.phase=m.now;
   Sim tw=m;bool same=true;
   for(int n=0;n<int((t.out_ms+200)*1e-3/m.dt());++n){
    m.periods(1,Hold{far});tw.periods(1,none);
    if(m.log.back().last!=tw.log.back().last || m.log.back().want!=tw.log.back().want)same=false;}
   c.req(m.sent>tw.sent+10,"setup: the stream did not return");
   c.req(same,"NO SNAP: a returning stream under park moved the counts off the silent ramp out");
   c.first(same?0:1,0,"NO SNAP: first count change after a return under park is not zero");
   c.req(m.s.frozen && m.pose_is(p),"REFERENCE: the frozen pose was replaced under park");
   c.parked(m);c.counters(m,1,0,0);
   c.req(m.visited==((1<<PoseStage::RAMP_OUT)|(1<<PoseStage::PARKED)),"a return under park visited other states than RAMP_OUT and PARKED");
   m.run(1000,Hold{far});c.parked(m);c.counters(m,1,0,0);
   c.path(m,at,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));
   c.ended(m);}
  // Commanded park from RUN with the stream alive; parked, a far pose arrives and stays.
  {PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size()-10;
   m.in.park=true;m.run(t.out_ms+50,Hold{p});
   c.parked(m);c.counters(m,0,0,0);
   c.req(!m.s.frozen,"a commanded park with a live stream froze the pose");
   const size_t at_far=m.log.size();
   m.run(1000,Hold{far});
   c.parked(m);
   c.req(m.s.rejoins==0 && m.s.gaps==0,"a far pose at a parked stage was counted as a gap or a rejoin");
   long moved=0;for(size_t n=at_far;n<m.log.size();++n)moved=std::max(moved,Case::delta(m,n));
   c.first(moved,0,"NO SNAP: a far pose moved a stage parked on command");
   c.path(m,at,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));}}
 // A far pose during the commanded ramp out: refused, frozen, home, parked.
 {const float p[6]={0,0,10,0,0,0},jl[6]={0,0,16,0,0,0},ja[6]={0,0,10,0.06f,0,0};
  jump_in(c,PoseTune{},3,p,jl);jump_in(c,PoseTune{},3,p,ja);jump_in(c,fast(),3,p,far);}
 c.ref="frozen_pose_kept_under_park,parked_at_zero";}

// return-and-rejoin-17: park cleared in the middle of a ramp out with the stream frozen.
static void return_17(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};
  // The host-return path: gap at gap_ms, park at 250 ms, park cleared with the first pose, brake on the third.
  for(int back_ms:{400,1500}){
   c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size()-10;
   const int64_t last_rx=m.in.t0;
   m.run_us(last_rx+250000-m.now,none);
   c.req(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen && m.s.gaps==1,"setup: no frozen ramp out 250 ms after the last packet");
   m.in.park=true;
   m.run_us(last_rx+int64_t(k?250+back_ms/10:back_ms)*1000-m.now,none);
   c.req(m.s.eng==PoseStage::RAMP_OUT && m.s.frozen && m.s.g.x>0,"setup: not in the parked ramp out when the host returns");
   const Bound b=ret_bound(m,p,kQ2);
   Sim tw=m;                                  // the twin keeps park and hears nothing
   m.in.park=false;
   Rj r=to_third(c,m,Hold{kQ2},b.dd,&tw);
   finish(c,m,r,Hold{kQ2},kQ2,2.0f,&tw);
   c.req(!r.from_parked,"setup: the host returned after the stage had parked");
   c.running(m,kQ2);
   c.counters(m,1,0,1);
   c.path(m,at,m.log.size(),b);
   c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
   c.ended(m);}
  // Clearing park alone, with no packet, changes nothing.
  {c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);const size_t at=m.log.size()-10;
   silence_to(c,m,20);m.in.park=true;m.periods(std::max(1,int(50e-3/m.dt())),none);
   Sim tw=m;m.in.park=false;bool same=true;
   for(int n=0;n<int((t.out_ms+100)*1e-3/m.dt());++n){
    m.periods(1,none);tw.periods(1,none);
    if(m.log.back().last!=tw.log.back().last || m.log.back().want!=tw.log.back().want || m.s.eng!=tw.s.eng)same=false;}
   c.req(same,"NO SNAP: clearing park alone changed the ramp out");
   c.first(same?0:1,0,"NO SNAP: first count change after park was cleared is not zero");
   c.parked(m);c.counters(m,1,0,0);
   c.req(m.pose_is(p),"REFERENCE: the frozen pose was replaced");
   c.path(m,at,m.log.size(),ease_bound(m,0,shape(p),t.out_ms));}
  // Released from PARKED with the stream alive: straight in from zero, over in_ms.
  {c.tune(t);Sim m(t);const float* p=kP20;
   to_run(c,m,p);
   m.in.park=true;m.run(t.out_ms+50,Hold{p});
   c.parked(m);
   while(m.n%t.div)m.run_us(PoseTune::kTickUs,Hold{p});   // to a period boundary
   const size_t at=m.log.size();
   m.in.park=false;m.periods(1,Hold{p});
   if(trace() && !(m.s.eng==PoseStage::RAMP_IN && m.s.b.x==0 && held_max(m.s.B)==0))std::fprintf(stderr,"  return-17 k %d release: %s g %g b %g B %d\n",k,eng_name(m.s.eng),double(m.s.g.x),double(m.s.b.x),int(held_max(m.s.B)));
   c.req(m.s.eng==PoseStage::RAMP_IN && m.s.b.x==0 && held_max(m.s.B)==0,"a release from PARKED with a live stream did not ramp in from zero");
   c.first(Case::delta(m,at),rest_allow(m,peak(p),t.in_ms),"NO SNAP: the release moved the counts in its first period");
   m.run(t.in_ms+20,Hold{p});
   c.running(m,p);
   c.counters(m,0,0,0);
   const size_t run_at=m.log.size();
   c.path(m,at-10,run_at,ease_bound(m,0,shape(p),t.in_ms));
   c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");}}
 c.ref="frozen_pose_kept_until_rebase,B=issued_counts";}

// ---------------------------------------------------------------- extension rows (x)
// Cases added after the review of the matrix: each one names what it pins down.
static Bound cap_bound(const Sim& m){Bound b;b.step=m.cap();b.dd=-1;b.bend=-1;b.capped=true;return b;}

// stop-and-loss-x01: a jump packet, or silence, in a brake whose pose is NOT frozen yet (park
// released with the stream alive). The pose must freeze there and then.
static void x_brake_unfrozen(Case& c){
 for(int k=0;k<2;++k)for(int ev=0;ev<2;++ev){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t);
  const float* p=kP20;const float j[6]={0,0,-12,0.02f,0,0};
  to_run(c,m,p);const size_t at=m.log.size()-10;
  m.in.park=true;m.run(t.out_ms*3/10,Hold{p});
  c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"setup: no commanded ramp out with a live stream");
  m.in.park=false;
  for(int guard=0;guard<50 && m.s.eng==PoseStage::RAMP_OUT;++guard)m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::BRAKE && !m.s.frozen,"setup: releasing park with a live stream did not start an unfrozen brake");
  m.periods(std::max(2,int(t.out_ms*0.05e-3/m.dt())),Hold{p});
  c.req(m.s.eng==PoseStage::BRAKE && !m.s.frozen && m.s.g.v!=0,"setup: not inside the unfrozen brake");
  while((m.now-m.phase)%m.interval)m.run_us(PoseTune::kTickUs,none);
  const Bound b=wider(ease_bound(m,0,both(shape(p),shape(j)),std::min(t.in_ms,t.out_ms)),ease_bound(m,double(peak(p)),shape(j),std::min(t.in_ms,t.out_ms)));
  const size_t at_ev=m.log.size();const uint32_t sent0=m.sent;
  if(ev==0){
   m.periods(1,Hold{j});while(m.seen<=sent0)m.periods(1,Hold{j});
   c.req(m.lost(),"a jump packet in an unfrozen brake did not start a frozen hold (build 41)");
   c.req(m.pose_is(p),"REFERENCE: the jump packet in the brake was applied to the pose");
   c.counters(m,0,1,0);
   c.first(Case::delta(m,at_ev),Case::delta(m,at_ev-1)+b.dd,"NO SNAP: the jump packet in the brake changed the speed of the counts");
   Rj r=to_third(c,m,Hold{j},b.dd,nullptr,1);
   finish(c,m,r,Hold{j},j);
   c.running(m,j);c.counters(m,0,1,1);
  } else {
   for(int guard=0;guard<int((t.gap_ms+20)*1e-3/m.dt()) && m.s.eng==PoseStage::BRAKE;++guard)m.periods(1,none);
   c.req(m.lost(),"silence in an unfrozen brake did not start a frozen hold (build 41)");
   c.counters(m,1,0,0);
   m.quiet(t.out_ms+50);
   c.settled(m);c.counters(m,1,0,0);
   c.req(m.pose_is(p),"REFERENCE: the frozen pose was not kept to the end");}
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="pose_frozen_at_the_event";}

// stop-and-loss-x02: silence, a jump packet and a value that is not finite while the slew and
// the low-pass are still moving the pose. From the period that freezes it the slewed pose and the
// filter output must not change by one bit until the stage is parked.
static void x_frozen_chain(Case& c){
 for(int ev=0;ev<3;++ev)for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};t.lp_hz=20;t.slew_lin=20;t.slew_ang=1;if(k)t.div=4;
  c.tune(t);Sim m(t);
  m.run(t.in_ms+300,Hold{kHome});
  c.req(m.s.eng==PoseStage::RUN && m.zero(),"setup: not in RUN at home");
  const size_t at=m.log.size()-10;
  m.phase=m.now;
  m.run(200,[](double s,float* q){q[2]=float(std::min(15.0,100.0*s));return true;});
  const Stream st=stream_of(m,at,m.log.size());
  c.req(m.s.eng==PoseStage::RUN && !m.s.frozen && m.s.u[2]==15.0f && m.s.s[2]>1.0f && m.s.s[2]<8.0f,"setup: the slewed pose is not well behind the stream");
  const float far[6]={0,0,25,0,0,0};float bad[6]={0,0,15,0,0,0};bad[2]=std::numeric_limits<float>::quiet_NaN();
  uint32_t gaps=0,jumps=0;
  if(ev==0)gaps=1;
  else {const uint32_t sent0=m.sent;m.periods(1,Hold{ev==1?far:bad});while(m.seen<=sent0)m.periods(1,none);jumps=1;
   c.req(m.lost(),"the refused packet did not freeze the pose in its own period");}
  for(int guard=0;guard<int((t.gap_ms+50)*1e-3/m.dt()) && !m.s.frozen;++guard)m.periods(1,none);
  c.req(m.lost(),"no frozen hold (build 41)");
  float fs[6],ff[6];std::memcpy(fs,m.s.s,sizeof(fs));std::memcpy(ff,m.s.f,sizeof(ff));
  c.req(std::isfinite(fs[2]) && fs[2]<12.0f,"setup: the pose froze on the stream value, not behind it");
  bool held=true,filt=true;
  for(int guard=0;guard<int((t.out_ms+400)*1e-3/m.dt());++guard){
   m.periods(1,none);
   if(std::memcmp(m.s.s,fs,sizeof(fs)))held=false;
   if(std::memcmp(m.s.f,ff,sizeof(ff)))filt=false;}
  c.req(held,"REFERENCE: the slew kept moving the frozen pose");
  c.req(filt,"REFERENCE: the low-pass kept running on a frozen pose");
  c.req(m.finite && std::isfinite(m.s.u[2]),"a value that is not finite reached the pose chain");
  c.settled(m);c.counters(m,gaps,jumps,0);
  const float p15[6]={0,0,15,0,0,0};
  c.path(m,at,m.log.size(),with_stream(ease_bound(m,0,shape(p15),std::min(t.in_ms,t.out_ms)),m,st,t.out_ms,true));
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="frozen_pose_and_filter_bit_exact,build41:held_at_rest";}

// stop-and-loss-x03: with the count-rate cap saturated the issued counts trail the eased target.
// The stage is not parked, and does not say so, before every issued count is 0.
static void x_parked_waits(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=fast();t.div=k?8:2;t.rate=PoseTune::kRateMin;c.tune(t);Sim m(t);const float* p=kP20;
  c.req(2.0*peak(p)/(t.out_ms*1e-3)>2.0*t.rate,"setup: the ease-out speed is not far above the rate cap");
  for(int n=0;n<20000 && !m.on(p);++n)m.periods(1,Hold{p});
  c.req(m.on(p) && m.s.saturated>0,"setup: RUN on the pose was not reached under the cap");
  const size_t at=m.log.size()-10;
  int trailing=0;bool early=false;
  // Build 41 (was: the silence eased home): a gap no longer leads home; the ramp out is the park, with the
  // stream silent. The park is seen before the silence is (no gap counted).
  m.in.park=true;
  for(int n=0;n<20000 && m.s.eng!=PoseStage::PARKED;++n){
   m.periods(1,none);
   bool issued0=true,want0=true;
   for(int i=0;i<6;++i){if(m.s.last[i])issued0=false;if(m.s.want[i])want0=false;}
   if(m.s.g.x==0 && want0 && !issued0)++trailing;
   if(!issued0 && (m.s.eng==PoseStage::PARKED || m.s.parked(m.mask)))early=true;}
  c.req(trailing*m.dt()>0.1,"setup: the issued counts never trailed a landed ramp out");
  c.req(!early,"REFERENCE: the stage called itself parked while issued counts were not 0");
  c.parked(m);c.counters(m,0,0,0);
  m.quiet(300);c.parked(m);
  c.path(m,at,m.log.size(),cap_bound(m));
  c.ended(m);}
 c.ref="parked_only_at_issued_zero";c.note="bound_is_the_rate_cap_by_design";}

// return-and-rejoin-x01: the same saturation when the stream returns: the cross-fade starts from
// the counts that were issued, not from the target the stage was asking for.
static void x_rejoin_trailing(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=fast();t.div=k?8:2;t.rate=PoseTune::kRateMin;c.tune(t);Sim m(t);const float* p=kP20;const float* q=kQ2;
  for(int n=0;n<20000 && !m.on(p);++n)m.periods(1,Hold{p});
  c.req(m.on(p),"setup: RUN on the pose was not reached under the cap");
  const size_t at=m.log.size()-10;
  silence_to(c,m,60);
  Rj r=to_third(c,m,Hold{q},1000000);
  finish(c,m,r,Hold{q},q,0.0f);
  c.req(!r.from_parked && r.rebase>=2,"setup: the return did not go through the brake");
  if(r.rebase>=2){
   long trail=0;bool stay=true;
   for(int i=0;i<6;++i){
    const Rec& a=m.log[r.rebase-1];const Rec& z=m.log[r.rebase];
    trail=std::max<long>(trail,std::abs(a.want[i]-a.last[i]));
    // The gain has run its first period by then: the first counts of the ease, no more.
    const long tol=2+rest_allow(m,m.over,t.in_ms);
    if(m.s.B[i]!=a.last[i] || std::labs(z.want[i]-a.last[i])>tol || std::labs(z.last[i]-a.last[i])>tol)stay=false;}
   c.req(trail>20,"setup: the issued counts were not trailing the target at the re-base");
   c.req(stay,"REFERENCE: the re-base did not take the issued counts (B equal to them, target and issue on them)");}
  for(int n=0;n<20000 && !m.on(q);++n)m.periods(1,Hold{q});
  c.running(m,q);c.counters(m,1,0,1);
  c.after(m,r.ret,r.rebase);
  c.path(m,at,m.log.size(),cap_bound(m));
  c.ended(m);}
 c.ref="B=issued_counts_not_target";c.note="bound_is_the_rate_cap_by_design;a_saturated_issue_stops_in_one_period_at_the_rebase";}

// return-and-rejoin-x02: rejoin with the pose slew on and the new pose far from the frozen one.
// The pose chain restarts on the live pose in the re-base period (the gain is 0 there), it does
// not slew over from the old pose during the ramp in.
static void x_rejoin_slew(Case& c){
 for(int k=0;k<2;++k)for(int pct:{15,60}){
  PoseTune t=k?fast():PoseTune{};t.slew_lin=5;t.slew_ang=0.05f;c.tune(t);Sim m(t);
  const float* p=kP20;const float* q=kQ2;
  to_run(c,m,p);const size_t at=m.log.size()-10;
  silence_to(c,m,pct);
  const Bound b=ret_bound(m,p,q);
  Sim tw=m;
  Rj r=to_third(c,m,Hold{q},b.dd,&tw);
  finish(c,m,r,Hold{q},q,0.0f,&tw);
  c.req(m.s.eng==PoseStage::RAMP_IN && m.pose_is(q),"REFERENCE: with the slew on the pose chain did not restart on the live pose at the re-base");
  const size_t limit=m.log.size()+size_t(t.in_ms*1e-3/m.dt())+4;
  while(m.s.eng==PoseStage::RAMP_IN && m.log.size()<=limit)m.periods(1,Hold{q});
  c.running(m,q);c.counters(m,1,0,1);
  c.after(m,r.ret,r.rebase);
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="chain_restarts_on_live_pose";}

// start-x01 (white box): RUN needs the held weight at exactly 0, not only the gain at 1. The two
// eases start together at every re-base, so the test sets the gain ahead by hand.
static void x_run_needs_b0(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};c.tune(t);Sim m(t,kHeld);
  m.run(t.in_ms/2,Hold{kHome});
  c.req(m.s.eng==PoseStage::RAMP_IN && m.s.b.x>0.2f && m.s.b.x<0.8f,"setup: not in the cross-fade of held counts");
  const size_t at=m.log.size()-10;
  m.s.g.set(1.0f);
  bool early=false,follows=true;int n=0;
  for(;n<int((t.in_ms+50)*1e-3/m.dt()) && m.s.b.x>0;++n){
   m.periods(1,Hold{kHome});
   if(m.s.b.x>0 && m.s.eng!=PoseStage::RAMP_IN)early=true;
   for(int i=0;i<6;++i)if(m.s.want[i]!=int32_t(lroundf(m.s.b.x*float(kHeld[i]))))follows=false;}
  c.req(!early,"the stage went to RUN while held counts still had weight");
  c.req(follows,"REFERENCE: the counts are not round(b * B) while the held weight runs out");
  m.periods(2,Hold{kHome});
  c.req(m.s.eng==PoseStage::RUN && m.s.b.x==0 && m.zero(),"END: not in RUN at 0 once the held weight landed");
  c.path(m,at,m.log.size(),ease_bound(m,double(held_max(kHeld)),shape(kHome),t.in_ms));
  c.counters(m,0,0,0);c.ended(m);}
 c.ref="b=0_before_RUN";c.note="white_box:gain_set_ahead_by_hand";}

// start-x02: the speed limit of the ease (2/T) with a speed carried in from a shorter T. On the
// Ease alone, and through the stage: held counts cross-fading over 500 ms, parked after 30 ms
// with out_ms = 5000, so the held weight runs on toward 0 under the longer time.
static void x_ease_speed(Case& c){
 // Rest to rest: never above 2/T, lands exactly, takes T.
 for(float T:{0.5f,3.0f,20.0f})for(float dt:{0.0005f,0.001f,0.004f}){
  ++c.rigs;Ease e;float top=0;int n=0;
  for(;n<int(T/dt)+50 && e.r>0;++n){e.run(1.0f,T,dt);top=std::max(top,std::fabs(e.v));}
  c.req(e.r==0 && e.x==1.0f && e.v==0,"ease did not land on exactly 1 at rest");
  c.req(top<=2.0f/T*1.0001f,"ease from rest went faster than 2/T");
  c.req(std::fabs(n*dt-T)<=T*0.01f+3*dt,"a full ease does not take T");
  for(n=0;n<int(T/dt)+50 && e.x>0;++n){e.run(0.0f,T,dt);top=std::max(top,std::fabs(e.v));}
  c.req(e.x==0 && e.r==1.0f && e.v==0,"ease did not land on exactly 0 at rest");
  c.req(top<=2.0f/T*1.0001f,"ease back went faster than 2/T");}
 // Carried speed between 2/T and what the distance alone would allow: it comes down to 2/T.
 for(float T:{0.5f,5.0f,20.0f})for(float dt:{0.0005f,0.004f})for(int up=0;up<2;++up){
  ++c.rigs;Ease e;const float lim=2.0f/T,v0=1.25f*lim;
  e.x=up?0.01f:0.99f;e.r=1.0f-e.x;e.v=up?v0:-v0;
  bool faster=false,over=false;float prev=v0;
  const int settle=int((v0-lim)/(4.0f/(T*T))/dt)+3;
  int n=0;
  for(;n<int(2*T/dt) && (up?e.r>0:e.x>0);++n){
   e.run(up?1.0f:0.0f,T,dt);
   const float sp=std::fabs(e.v);
   if(sp>prev*1.0001f && sp>lim*1.0001f)faster=true;
   if(n>=settle && sp>lim*1.0001f)over=true;
   prev=std::max(sp,lim);}
  c.req(!faster,"ease sped up above 2/T from a carried speed");
  c.req(!over,"a carried speed did not come down to 2/T at the ease acceleration");
  c.req((up?e.r==0:e.x==0) && e.v==0,"ease with a carried speed did not land");}
 // Through the stage.
 for(int k=0;k<2;++k){
  PoseTune t;t.in_ms=500;t.out_ms=5000;t.gap_ms=30;t.div=k?2:1;t.rate=PoseTune::kRateCeiling;c.tune(t);
  Sim m(t,kHeld);const float* p=kHome;
  m.run(30,Hold{p});
  const float lim=2.0f/(t.out_ms*1e-3f),v0=std::fabs(m.s.b.v);
  c.req(m.s.eng==PoseStage::RAMP_IN && v0>lim*1.05f && v0<lim*1.38f && m.s.b.x>0.98f,"setup: the held weight is not moving a little faster than 2/out_ms");
  m.in.park=true;
  bool faster=false,over=false;float prev=v0;int n=0;
  const float Tout=t.out_ms*1e-3f;
  const int settle=int((v0-lim)/(4.0f/(Tout*Tout))/float(m.dt()))+4;
  // The gain was rising at the park and turns under the out_ms acceleration: allow for that time.
  for(;n<int(4*t.out_ms*1e-3/m.dt()) && m.s.eng!=PoseStage::PARKED;++n){
   m.periods(1,Hold{p});
   const float sp=std::fabs(m.s.b.v);
   if(sp>prev*1.0001f)faster=true;
   if(n>=settle && sp>lim*1.0001f)over=true;
   prev=std::max(sp,lim);}
  c.req(!faster,"NO SNAP: the held weight sped up after the park (speed limit of the longer ramp not applied)");
  c.req(!over,"NO SNAP: the held weight stayed faster than 2/out_ms");
  c.parked(m);c.counters(m,0,0,0);
  // In counts: inside the in_ms bound all through, and inside the out_ms speed once it is down.
  const size_t down=size_t(30e-3/m.dt())+size_t(settle)+2;
  c.path(m,0,m.log.size(),ease_bound(m,double(held_max(kHeld)),shape(kHome),t.in_ms),"whole");
  {Bound b=ease_bound(m,double(held_max(kHeld)),shape(kHome),t.out_ms);b.dd=-1;b.bend=-1;
   c.path(m,down,m.log.size(),b,"after_the_carried_speed");}
  c.ended(m);}
 c.ref="speed<=2/T";}

// return-and-rejoin-x03: return in the ramp out (early, middle, late) and after it has parked,
// with the longest ramps and with the two times far apart. Each part is held to the bound of its
// own time, not the shorter of the two.
static void x_long_ramps(Case& c){
 struct V {int in,out;};
 for(const V v:{V{20000,20000},V{500,20000},V{20000,500}}){
  PoseTune t;t.in_ms=v.in;t.out_ms=v.out;t.gap_ms=30;t.rate=PoseTune::kRateCeiling;
  for(int pct:{10,50,95})ret_pct(c,t,pct,kP20,kQ2,[](Case& c,Sim& m,Rj& r,const Bound&){
   const PoseTune& t=m.s.tune;
   if(r.from_parked || !r.done)return;
   c.path(m,r.ret>10?r.ret-10:0,r.rebase,ease_bound(m,0,shape(kP20),t.out_ms),"ramp_out_and_brake");
   c.path(m,r.rebase,m.log.size(),ease_bound(m,double(held_max(m.s.B)),shape(kQ2),t.in_ms),"cross_fade");
   const double per=m.dt()*1e3;
   c.req(double(r.run-r.rebase)*per>=t.in_ms-4*per,"the cross-fade was shorter than in_ms");});
  {LegacyGap lg;from_parked(c,t,kP20,kQ2);}}   // build 41: a stage parked by a gap needs the build-40 rule
 c.ref="frozen_pose_kept_to_rebase,B=issued_counts";}

// stop-and-loss-x04: the stage ticked late or irregularly (the timer callback held up for more
// than three tick periods).
static void x_late_ticks(Case& c){
 // A hold-up shorter than gap_ms is only lost time: the periods that follow are those of a
 // twin that was never held up, count for count.
 for(int k=0;k<2;++k)for(int state:{1,2,3,5,4})for(int us:{2000,5000,k?15000:20000,k?15500:60500}){
  PoseTune t=k?fast():PoseTune{};if(k)t.div=2;c.tune(t);Sim m(t);const float* p=kP20;
  size_t at=0;
  if(state==1){m.run(t.in_ms/2,Hold{p});c.req(m.s.eng==PoseStage::RAMP_IN,"setup: not in the ramp in");}
  else {to_run(c,m,p);at=m.log.size()-10;}
  if(state==3){m.in.park=true;m.run(t.out_ms*3/10,Hold{p});c.req(m.s.eng==PoseStage::RAMP_OUT && !m.s.frozen,"setup: no commanded ramp out");}
  // Build 41: state 4 (a brake with speed left) is reached from a gap only under the build-40 rule.
  if(state==4 && m.s.gap_hold)continue;
  if(state==5 || state==4)silence_to(c,m,30);
  if(state==4){
   to_third(c,m,Hold{p},1000000);
   m.periods(std::max(2,int(t.out_ms*0.05e-3/m.dt())),Hold{p});
   c.req(m.s.eng==PoseStage::BRAKE && m.s.g.v!=0,"setup: not inside the brake");}
  const int eng0=m.s.eng;
  Sim tw=m;const size_t from=m.log.size();
  if(state==5)m.stall(us,none); else m.stall(us,Hold{p});
  const int n=int((t.in_ms+t.out_ms+300)*1e-3/m.dt());
  bool same=true;
  for(int i=0;i<n;++i){
   if(state==5){m.periods(1,none);tw.periods(1,none);} else {m.periods(1,Hold{p});tw.periods(1,Hold{p});}
   const Rec& a=m.log.back();const Rec& z=tw.log.back();
   if(a.last!=z.last || a.want!=z.want || a.eng!=z.eng || a.frozen!=z.frozen)same=false;
   if(i==0)c.req(m.s.eng==eng0,"a hold-up shorter than gap_ms changed the engagement state");}
  c.req(same,"NO SNAP: after a hold-up shorter than gap_ms the counts are not those of the twin that was not held up");
  c.first(Case::delta(m,from),Case::delta(tw,from),"NO SNAP: the first period after the hold-up moved more than the twin's");
  c.req(m.s.gaps==tw.s.gaps && m.s.jumps==tw.s.jumps && m.s.rejoins==tw.s.rejoins,"END: the hold-up changed gaps / jumps / rejoins");
  if(state==3)c.parked(m); else if(state==5)c.settled(m); else c.running(m,p);
  c.path(m,at,m.log.size(),ret_bound(m,p,p));
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 // A hold-up longer than gap_ms with the host still sending is a lost stream: frozen ramp out,
 // then the three-packet return, brake and cross-fade. Never a jump to the live pose.
 for(int k=0;k<2;++k)for(int state:{1,2,4}){
  PoseTune t=k?fast():PoseTune{};if(k)t.div=2;c.tune(t);Sim m(t);const float* p=kP20;
  size_t at=0;uint32_t gaps=1;
  if(state==4 && m.s.gap_hold)continue;   // build 41: see above
  if(state==1){m.run(t.in_ms/2,Hold{p});c.req(m.s.eng==PoseStage::RAMP_IN,"setup: not in the ramp in");}
  else {to_run(c,m,p);at=m.log.size()-10;}
  if(state==4){
   silence_to(c,m,30);to_third(c,m,Hold{p},1000000);
   m.periods(std::max(2,int(t.out_ms*0.05e-3/m.dt())),Hold{p});
   c.req(m.s.eng==PoseStage::BRAKE && m.s.g.v!=0,"setup: not inside the brake");gaps=2;}
  const Bound b=ret_bound(m,p,p);
  const size_t from=m.log.size();
  m.stall(int64_t(t.gap_ms+50)*1000+500,Hold{p});
  m.periods(1,Hold{p});
  c.req(m.lost(),"a hold-up longer than gap_ms did not start a frozen hold (build 41)");
  c.counters(m,gaps,0,0);
  c.first(Case::delta(m,from),Case::delta(m,from-1)+b.dd,"NO SNAP: the first period after a long hold-up changed the speed of the counts");
  Rj r;r.ret=from;
  for(int guard=0;guard<200 && m.s.eng==m.lost_eng();++guard)m.periods(1,Hold{p});
  c.req(m.s.eng==PoseStage::BRAKE && m.s.frozen,"the stream that went on did not start a frozen brake");
  finish(c,m,r,Hold{p},p);
  c.running(m,p);c.counters(m,gaps,0,1);
  c.path(m,at,m.log.size(),b);
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 // Hold-ups at random all through start, loss, return and park.
 for(int k=0;k<2;++k)for(uint32_t seed:{1u,7u,1234567u}){
  PoseTune t=k?fast():PoseTune{};if(k)t.div=2;c.tune(t);Sim m(t);const float* p=kP20;const float* q=kQ2;
  uint32_t x=seed;int held_up=0;
  const auto rnd=[&x]{x=x*1664525u+1013904223u;return x>>16;};
  const auto go=[&](bool send,const float* pose){
   if(rnd()%6==0){const int64_t us=500*int64_t(1+rnd()%12);++held_up;if(send)m.stall(us,Hold{pose}); else m.stall(us,none);}
   if(send)m.periods(1,Hold{pose}); else m.periods(1,none);};
  const int lim=int(3*(t.in_ms+t.out_ms)*1e-3/m.dt());
  for(int n=0;n<lim && !m.on(p);++n)go(true,p);
  c.req(m.on(p),"random hold-ups: RUN on the first pose was not reached");
  // Build 41: silence holds (was: ramps out to g < 0.6); the hold is given 300 ms.
  if(m.s.gap_hold){for(int n=0;n<lim && !m.lost();++n)go(false,p);for(int n=0;n<int(0.3/m.dt());++n)go(false,p);}
  else for(int n=0;n<lim && !(m.s.eng==PoseStage::RAMP_OUT && m.s.g.x<0.6f);++n)go(false,p);
  c.req(m.lost(),"random hold-ups: silence did not start a frozen hold (build 41) / ramp out");
  const size_t ret=m.log.size();
  for(int n=0;n<lim && !m.on(q);++n)go(true,q);
  c.running(m,q);c.counters(m,1,0,1);
  c.after(m,ret,0);
  m.in.park=true;
  for(int n=0;n<lim && m.s.eng!=PoseStage::PARKED;++n)go(true,q);
  c.parked(m);c.counters(m,1,0,1);
  c.req(held_up>50,"setup: too few hold-ups");
  c.path(m,0,m.log.size(),wider(ret_bound(m,p,q),ease_bound(m,0,shape(q),t.out_ms)));
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);}
 c.ref="equal_to_twin_not_held_up";}
// Build 41: the parts of stop-and-loss-x04 in a brake with speed left (state 4), which only the build-40 rule reaches from a gap.
static void x_late_ticks_brake(Case& c){x_late_ticks(c);}

// return-and-rejoin-x04: the return swept in half-millisecond steps across one host interval, so
// the three packets meet the stage period and the ramp at every phase.
static void x_phase_sweep(Case& c){
 for(int k=0;k<2;++k){
  PoseTune t=k?fast():PoseTune{};if(k)t.div=4;
  for(int pct:{20,50,80}){
   if(!k && pct!=50)continue;
   for(int off=0;off<20;++off){
    c.tune(t);Sim m(t);
    to_run(c,m,kP20);const size_t at=m.log.size()-10;
    silence_to(c,m,pct);m.run_us(int64_t(off)*500,none);
    const Bound b=ret_bound(m,kP20,kQ2);
    Sim tw=m;
    Rj r=to_third(c,m,Hold{kQ2},b.dd,&tw);
    finish(c,m,r,Hold{kQ2},kQ2,2.0f,&tw);
    c.req(!r.from_parked,"setup: the stage parked before the return");
    c.running(m,kQ2);c.counters(m,1,0,1);
    c.path(m,at,m.log.size(),b);
    c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
    c.ended(m);}}}
 c.ref="equal_to_silent_twin_until_third_packet";}

// ---------------------------------------------------------------- table
#include "stage_cue_rows.inc"

// Build 41: a row run under the build-40 gap rule (a lost stream eases home). Its line says so.
template<void(*F)(Case&)> static void legacy(Case& c){
 g_gap_hold=false;
 try{F(c);}catch(...){g_gap_hold=true;throw;}
 g_gap_hold=true;
 c.note=c.note.empty()?"note=legacy_build40_gap_rule":c.note+" note=legacy_build40_gap_rule";}
struct Entry {const char* id;const char* name;void(*fn)(Case&);};
static const Entry kCases[]={
 {"start-01","home_pose_stream_after_arm",start_01},
 {"start-04","first_pose_full_window_step",start_04},
 {"start-06","far_first_pose_shortest_ramp_rate_cap",start_06},
 {"start-07","first_packet_far_and_moving",start_07},
 {"start-09","single_packet_then_silence",start_09},
 {"start-10","start_from_parked_after_gap_three_packets",legacy<start_10>},
 {"start-15","restart_same_stage_object_no_leak",start_15},
 {"start-17","held_counts_crossfade_moving_stream",start_17},
 {"start-21","held_counts_park_no_pose",start_21},
 {"start-35","tune_has_no_ramp_bypass",start_35},
 {"stop-and-loss-01","park_in_run_stream_alive",stop_01},
 {"stop-and-loss-04","park_in_ramp_in",stop_04},
 {"stop-and-loss-06","park_in_gap_ramp_out_and_in_brake",legacy<stop_06>},
 {"stop-and-loss-10","gap_in_run_ramp_in_crossfade",stop_10},
 {"stop-and-loss-12","sub_gap_stall_and_gap_edge",stop_12},
 {"stop-and-loss-18","jump_packet_every_state",stop_18},
 {"stop-and-loss-20","nan_in_run",stop_20_run},
 {"stop-and-loss-20","nan_in_run_interp",stop_20_run_interp},
 {"stop-and-loss-20","nan_first_packet_after_start",stop_20_first},
 {"stop-and-loss-20","nan_first_packet_after_gap_parked",stop_20_parked},
 {"stop-and-loss-20","nan_first_returning_packet_in_ramp_out",stop_20_return},
 {"stop-and-loss-22","flapping_stream_bursts",stop_22},
 {"return-and-rejoin-01","return_at_10_50_90_pct_different_pose",return_01},
 {"return-and-rejoin-02","return_at_1_pct",return_02},
 {"return-and-rejoin-03","return_at_99_pct",legacy<return_03>},
 {"return-and-rejoin-04","first_count_change_vs_silent_twin",return_04},
 {"return-and-rejoin-05","return_after_parked",legacy<return_05>},
 {"return-and-rejoin-06","third_packet_at_the_landing_period",legacy<return_06>},
 {"return-and-rejoin-07","brake_then_silent_again",legacy<return_07>},
 {"return-and-rejoin-08","jump_during_brake",legacy<return_08>},
 {"return-and-rejoin-09","loss_during_rejoin_ramp_in",return_09},
 {"return-and-rejoin-10","return_same_pose_monotone",return_10},
 {"return-and-rejoin-11","return_opposite_end_of_window",return_11},
 {"return-and-rejoin-12","sub_gap_stall_under_and_over_jump_limit",return_12},
 {"return-and-rejoin-13","flapping_return_equals_silent_ramp_out",return_13},
 {"return-and-rejoin-14","ten_loss_return_cycles",return_14},
 {"return-and-rejoin-15","rejoin_with_filter_chain",return_15},
 {"return-and-rejoin-16","poses_while_park_set",return_16},
 {"return-and-rejoin-17","park_cleared_mid_ramp_out",legacy<return_17>},
 {"start-x01","run_only_once_held_weight_is_zero",x_run_needs_b0},
 {"start-x02","ease_speed_limit_with_carried_speed",x_ease_speed},
 {"stop-and-loss-x01","jump_or_silence_in_unfrozen_brake",x_brake_unfrozen},
 {"stop-and-loss-x02","frozen_pose_with_slew_and_low_pass",x_frozen_chain},
 {"stop-and-loss-x03","not_parked_until_issued_counts_are_zero",x_parked_waits},
 {"stop-and-loss-x04","late_and_irregular_stage_ticks",x_late_ticks},
 {"stop-and-loss-x04","late_and_irregular_stage_ticks_brake_with_speed",legacy<x_late_ticks_brake>},
 {"return-and-rejoin-x01","rejoin_from_issued_counts_under_rate_cap",legacy<x_rejoin_trailing>},
 {"return-and-rejoin-x02","rejoin_with_slew_restarts_on_live_pose",x_rejoin_slew},
 {"return-and-rejoin-x03","return_with_longest_and_asymmetric_ramps",x_long_ramps},
 {"return-and-rejoin-x04","return_swept_across_tick_phase",x_phase_sweep},
 R14_STAGE_CUE_CASES
};

int main(int argc,char** argv){
 initDefaultStewartConfig(&cfg);cfg.virtual_gear=2.0f;computeStepsPerDegree(&cfg);
 {const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&cfg,home_a);}
 // Full-window poses: the largest of each direction that stays inside the widest window, and a
 // mixed one a little outside it, so one arm meets the window.
 {const float up[6]={0,0,200,0,0,0},down[6]={0,0,-200,0,0,0},roll[6]={0,0,0,0.6f,0,0},mixed[6]={0,0,0,0.42f,0.24f,0};
  scale_to(up,PoseTune::kWindowMax,kHeaveUp);scale_to(down,PoseTune::kWindowMax,kHeaveDown);
  scale_to(roll,PoseTune::kWindowMax,kRoll);scale_to(mixed,PoseTune::kWindowMax+120,kMixed);}
 int ran=0,failed=0;
 for(const Entry& e:kCases){
  bool wanted=argc<2;
  for(int a=1;a<argc;++a)if(std::strcmp(argv[a],e.id)==0 || std::strcmp(argv[a],e.name)==0)wanted=true;
  if(!wanted)continue;
  Case c;c.id=e.id;c.name=e.name;g_legacy_part=false;
  try{e.fn(c);}
  catch(const std::exception& x){c.req(false,x.what());}
  catch(...){c.req(false,"exception");}
  if(c.checks==0)c.req(false,"no checks ran");
  if(g_legacy_part){c.note=c.note.empty()?"note=part_legacy_build40_gap_rule":c.note+" note=part_legacy_build40_gap_rule";g_legacy_part=false;}
  c.print();std::fflush(stdout);
  ++ran;if(c.fails)++failed;}
 std::printf("ENGAGE STAGE SCENARIOS: %d cases, %d passed, %d failed (heave window pose %.2f mm, %d counts)\n",ran,ran-failed,failed,double(kHeaveUp[2]),int(peak(kHeaveUp)));
 return failed || ran==0?1:0;}
