// Rev 10 graceful engagement: one named case per row of the start / stop-and-loss /
// return-and-rejoin matrix, model layer.
//
// Each case drives the production CommissionModel together with the production PoseStage
// through a small rig that repeats the calls R14Commission.cpp makes around them (request,
// tick, apply, stage park flag, stop counts). The six axes are ideal: the booked count is the
// stage output. The rig is a copy of the glue for the test, not the glue itself; the plant
// layer covers that. What is under test here is the model decision and the count trajectory
// the stage produces because of it.
//
// Every rig records the six counts once per stage period (1 ms). Row::traj() checks the
// whole record:
//   - the first period after a start, a return or a re-arm moves 0 counts (from rest) or no
//     more than the ease bound (while a ramp is under way);
//   - every period step is inside 2/T of the counts involved, every second difference
//     inside 4/T^2 of them (per period and over 50 ms windows), T the shorter of in_ms and
//     out_ms; the bound itself must be below the raw rate cap and the stage must never
//     have saturated on it;
//   - nothing moves between a stop and the next engagement.
// One line per case: SCENARIO <row id> <name> PASS|FAIL max_step=<counts/ms> ...
//
// Build 41 (owner 2026-11-30): no host lease in any phase and a lost stream HOLDS (PoseStage HOLD).
// The rows that asserted a host-lost park (HOST_LOST_PARKING / HOST_LOST_PARKED_REFERENCE_KEPT), a
// host-lost disarm or hold (HOST_LOST_DISARMED_REFERENCE_KEPT / HOST_LOST_HELD) or a heartbeat fault
// (HOST_HEARTBEAT_LOST) now assert the build-41 behaviour: the phase goes on with no COM:KEEP, a pose
// run holds its counts with no time limit, the host's return is the cross-fade from the held counts
// (inside the same traj() bounds), and the way out is the commanded park or disarm. The row ids and
// case names are kept (other layers list them); each rewritten row says so in a "Build 41" comment.
#include "R14CommissionModel.h"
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
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>
using M=r14::CommissionModel;
using r14::PoseInput;
using r14::PoseStage;
using r14::PoseTune;
static StewartConfig cfg;
static float home_rad[6];
// Same arithmetic as the commissioning ops in StepDirRuntime.cpp (and test_r14_pose_stage.cpp).
static int ik(const float* pose,int32_t* counts){
 float a[6];int limited=0;calculateAllServoAngles(pose,&cfg,a);
 for(int i=0;i<6;++i){
  if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
  counts[i]=(int32_t)lroundf((a[i]-home_rad[i])*(float)IK_RAD_TO_DEG*cfg.steps_per_degree);}
 return limited;}
static int32_t peak(const float* p){int32_t c[6];ik(p,c);int32_t m=0;for(int i=0;i<6;++i)m=std::max(m,std::abs(c[i]));return m;}
static constexpr uint32_t TOKEN=123;
static bool is(const char* a,const char* b){return a && !std::strcmp(a,b);}
static const char* phase_name(int p){
 static const char* n[]={"OFF","TORQUE_WAIT","SUPERVISOR_WAIT","PULSE_WAIT","ARMED","MOVING","FAULT","TRACKING","PARKING","HELD"};
 return p>=0 && p<10?n[p]:"?";}
// Poses. P20 is the 20 mm heave of the bench runs; the others differ from it on every axis so
// a return that snapped to the host's latest coordinate would show on all six arms.
static float P20[6]={0,0,20,0,0,0};
static float Q12[6]={3,-2,12,0.010f,-0.008f,0.012f};
static float P5[6]={0,0,5,0,0,0};
static float Q3[6]={1,-0.5f,-3,0.004f,-0.003f,0.005f};
static const float ZERO[6]={0,0,0,0,0,0};
// ---- rev 11: telemetry frames through the cue stage (kind 11) and its settings (kind 12)
using r14::CueStage;
using r14::CueTune;
using Frame=std::array<long,6>;
static bool g_raw=false;          // raw mode: every pose a rig sends goes out as its COM:RAW frame
static long g_raw_frames=0,g_raw_bad=0;
static void cue_scales(float scale[6]){AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
static CueTune cue_tune_of(int preset,float gain,float lim,int hz){CueTune t;t.preset=preset;t.gain=gain;t.lim_pct=lim;t.in_lp_hz=0;t.hz=hz;return t;}
// Pose of one frame with the preset off at gain 1 (no memory).
static void frame_pose(const Frame& f,float pose[6]){
 float scale[6],pct[6];cue_scales(scale);
 CueStage c;c.start(cue_tune_of(0,1.0f,100.0f,100),scale,100);
 for(int i=0;i<6;++i)pct[i]=float(int32_t(f[i]))*1e-3f;
 if(!c.feed(1,pct,0,pose))throw std::runtime_error("cue output of a frame not finite");}
// The frame nearest to a pose: the map is measured on the cue stage, one axis at a time.
static Frame frame_of(const float* pose){
 static bool done=false;static float per[6];static int from[6];
 if(!done){
  for(int i=0;i<6;++i){
   Frame f={0,0,0,0,0,0};float out[6];f[i]=10000;frame_pose(f,out);
   int j=0;for(int k=1;k<6;++k)if(std::fabs(out[k])>std::fabs(out[j]))j=k;
   per[j]=out[j]/10000.0f;from[j]=i;}
  done=true;}
 Frame s={0,0,0,0,0,0};
 for(int j=0;j<6;++j)s[from[j]]=lroundf(pose[j]/per[j]);
 return s;}
static void snap(const float* p,float* q){frame_pose(frame_of(p),q);}
static PoseTune short_tune(){PoseTune t;t.in_ms=500;t.out_ms=500;return t;}
static bool defaults(const PoseTune& t){return t.in_ms==3000 && t.out_ms==3000 && t.gap_ms==100;}

// Everything of the model a refused command must leave alone.
struct Snap {
 int phase;bool ref,away,inexact,pose_mode,torque_seen;uint32_t token,arm_id;int32_t goal,issued,track_goal;
 uint8_t mask,kind;uint64_t deadline,since;const char* reason;
 explicit Snap(const M& m):phase(m.phase),ref(m.referenced),away(m.away),inexact(m.inexact),pose_mode(m.pose_mode),
  torque_seen(m.torque_seen),token(m.token),arm_id(m.arm_id),goal(m.goal),issued(m.issued),track_goal(m.track_goal),
  mask(m.mask),kind(m.park_kind),deadline(m.park_deadline),since(m.parked_since),reason(m.reason){}
 bool operator==(const Snap& o) const {
  return phase==o.phase && ref==o.ref && away==o.away && inexact==o.inexact && pose_mode==o.pose_mode &&
   torque_seen==o.torque_seen && token==o.token && arm_id==o.arm_id && goal==o.goal && issued==o.issued &&
   track_goal==o.track_goal && mask==o.mask && kind==o.kind && deadline==o.deadline && since==o.since && reason==o.reason;}
};

struct Rig {
 M m;PoseStage stage;PoseInput pin;PoseTune tune,ptune;
 bool pose_on=false,pose_reset=false;uint8_t pmask=0;uint32_t seq=0,nstage=0;int32_t base[6]={};
 struct Seg {bool on=false;uint8_t mask=0;int32_t start=0,goal=0,last=0;int64_t t0=0,dur=1;} seg; // count TRACK interpolator
 uint64_t now=0,skew=0;                 // poll time, us; skew moves the model's clock inside one period
 int32_t pos[6]={},stop_pos[6]={},unc[6]={},snap[2][6]={};int snaps=0;
 // Board.
 bool torque=false,pulse=false,estop_in=false,power=true,alarm=false,io=true;
 bool torque_dead=false,pulse_dead=false; // a readback that never comes
 bool stuck=false;                        // the arms do not follow: a park cannot finish
 bool exact_stops=false;                  // every stop reports zero count uncertainty
 std::function<void(M::Inputs&)> ovr;     // one model input forced, as a test names it
 // Host.
 bool keepalive=true,streaming=false;float host_pose[6]={};uint32_t s_id=0;uint64_t stream_t0=0,last_pose_at=0;
 long accepted=0,rejected=0;
 // Cue stage and stream kind, as R14Commission.cpp keeps them (kinds 11 and 12).
 CueStage cue;CueTune cue_tune=cue_tune_of(0,1.0f,100.0f,50);bool cue_set=g_raw,scales_ok=true,bad_scales=false;
 int stream=0;uint32_t raw_n=0;
 // Record.
 enum Kind {REST,MOVING};
 struct Mark {size_t at;Kind kind;};
 std::vector<std::array<int32_t,6>> log;  // booked counts at the end of every 1 ms stage period
 std::vector<Mark> marks;                 // start, return, re-arm
 std::vector<size_t> halts,breaks;        // stops; places where the counts were redefined (reference, a nudge)
 M::Action last=M::NONE;int stops=0,steps=0;bool last_hard=false,saturated=false,clamped=false,moved_ever=false;
 unsigned seen=0;                         // one bit per model phase seen after a poll
 uint64_t off_at=0;
 Rig(){}
 explicit Rig(const PoseTune& t){tune=t;m.in_ms=uint32_t(t.in_ms);m.out_ms=uint32_t(t.out_ms);}
 uint64_t t() const {return now+skew;}
 int32_t tgt(int i) const {return stuck && pose_on && ((pmask>>i)&1)?stage.last[i]:pos[i];}
 M::Inputs inputs(int mask=-1) const {
  const uint32_t k=mask<0?m.mask:uint32_t(mask);
  M::Inputs in;in.io_ok=io;in.alarm=alarm;in.power_ok=power;in.estop=estop_in;in.torque=torque;in.pulse=pulse;
  in.exact=true;for(int i=0;i<6;++i)if(unc[i])in.exact=false;
  in.position=pos[0];in.target=tgt(0);in.pad_count=pos[0];
  for(int i=0;i<6;++i){
   const int32_t a=pos[i],b=tgt(i);
   if(a!=stop_pos[i] || b!=stop_pos[i])in.moved=true;
   if((k>>i)&1){const int32_t s=std::max(std::abs(a),std::abs(b));if(s>in.span)in.span=s;}
   else if(i && (a!=0 || b!=0))in.other_axes_zero=false;}
  in.healthy=in.io_ok && in.power_ok && !in.alarm && !in.estop;
  in.parked=pose_on && !pose_reset && stage.parked(pmask);
  if(ovr)ovr(in);
  return in;}
 // Inputs with every permission good: only the phase or the ids can refuse a command.
 M::Inputs good() const {
  M::Inputs in=inputs();in.healthy=in.io_ok=in.power_ok=in.torque=in.pulse=in.exact=true;
  in.alarm=in.estop=in.moved=false;in.other_axes_zero=true;return in;}
 void mark(Kind k){marks.push_back({log.size(),k});}
 void stopped(bool hard){
  pose_on=false;seg.on=false;pulse=false;
  for(int i=0;i<6;++i){
   if(snaps && hard && !exact_stops)unc[i]+=std::abs(pos[i]-snap[0][i]);
   stop_pos[i]=pos[i];}
  snaps=0;++stops;last_hard=hard;halts.push_back(log.size());
  if(m.phase==M::OFF)off_at=t();}
 void apply(M::Action a,bool hard){
  switch(a){
  case M::TORQUE:if(!torque_dead)torque=true;break;
  case M::ARM_EDGE:if(!estop_in && !pulse_dead)pulse=true;break;
  case M::STEP:pos[0]=m.issued;++steps;break;
  case M::STOP:stopped(hard);break;
  default:break;}}
 // ---- commands, as r14_commission_tick() handles a request
 bool reference(uint32_t tok,uint32_t mask=63){
  if(!m.reference(tok,t(),inputs(int(mask)),mask))return false;
  pulse=false;pose_on=false;seg=Seg{};pos[0]=0;
  for(int i=0;i<6;++i){if((mask>>i)&1)pos[i]=0;stop_pos[i]=pos[i];unc[i]=0;}
  snaps=0;breaks.push_back(log.size());return true;}
 bool arm(uint32_t tok){if(!m.arm(tok,t(),inputs()))return false;apply(M::TORQUE,false);return true;}
 bool rearm(uint32_t tok){if(!m.rearm(tok,t(),inputs()))return false;snaps=0;apply(M::TORQUE,false);mark(REST);return true;}
 bool keep(uint32_t tok,uint32_t id){return m.keep(tok,id,t());}
 bool move(uint32_t tok,uint32_t id,int n){if(!m.move(tok,id,n,t(),inputs()))return false;mark(MOVING);return true;}
 bool track(uint32_t tok,uint32_t id,int32_t count,uint32_t interval){
  const bool first=m.phase!=M::TRACKING;
  if(!m.track(tok,id,count,interval,t(),inputs()))return false;
  if(first){seg.last=0;mark(MOVING);}
  seg.mask=m.mask;seg.start=seg.last;seg.goal=count;seg.t0=int64_t(now);seg.dur=int64_t(interval)*1000;seg.on=true;return true;}
 bool disarm(uint32_t tok,uint32_t id){if(!m.disarm(tok,id,inputs()))return false;stopped(false);return true;}
 void publish(bool first,bool rejoin,const float* p,uint32_t interval){
  if(first){ptune=tune;pmask=m.mask;pose_reset=true;std::memcpy(base,pos,sizeof(base));mark(REST);}
  else if(rejoin)mark(stage.eng==PoseStage::PARKED?REST:MOVING);
  // Build 41: a pose that reaches a held stage is a return; at rest once the hold has braked the ease.
  else if(pose_on && stage.eng==PoseStage::HOLD)mark(stage.g.v==0 && stage.b.v==0?REST:MOVING);
  for(int i=0;i<6;++i){pin.from[i]=first?0.0f:stage.u[i];pin.in[i]=p[i];}
  pin.t0=int64_t(now);pin.dur=int64_t(interval)*1000;if(!++seq)++seq;
  pin.seq=seq;pin.park=m.phase==M::PARKING;pose_on=true;last_pose_at=t();}
 // kind 8. An arm that streams COM:RAW takes no COM:POSE.
 bool pose(uint32_t tok,uint32_t id,const float* p,uint32_t interval=20){
  if(g_raw)return raw(tok,id,++raw_n,frame_of(p),interval);
  const bool first=m.phase==M::ARMED,rejoin=m.phase==M::PARKING && m.park_kind==1;
  if(!(first || stream!=11) || !m.pose(tok,id,interval,t(),inputs()))return false;
  stream=8;publish(first,rejoin,p,interval);return true;}
 // kind 11: one telemetry frame (milli-percent) through the cue stage, then the pose path.
 bool raw(uint32_t tok,uint32_t id,uint32_t n,const Frame& f,uint32_t interval=20){
  const bool first=m.phase==M::ARMED,rejoin=m.phase==M::PARKING && m.park_kind==1;
  if(!(cue_set && scales_ok && (first || stream!=8) && cue_tune.interval_ok(interval)) || !m.pose(tok,id,interval,t(),inputs()))return false;
  if(first || stream!=11){
   float scale[6];cue_scales(scale);
   if(bad_scales)for(int i=0;i<6;++i)scale[i]=NAN;
   cue.start(cue_tune,scale,int32_t(tune.gap_ms));stream=11;}
  float pct[6],next[6];
  for(int i=0;i<6;++i)pct[i]=float(int32_t(f[i]))*1e-3f;
  ++g_raw_frames;
  if(cue.feed(n,pct,int64_t(t()),next)){if(cue.got==CueStage::FORWARD)publish(first,rejoin,next,interval);return true;}
  ++g_raw_bad;
  if(first){m.fault("CUE_OUTPUT_INVALID");stopped(true);}
  return false;}
 // kind 12: cue settings change only between runs. what 1: the preset alone (MCA:preset:<name>).
 bool cue_cfg(const CueTune& want,int what=0){
  CueTune t=cue_tune;
  if(what==1)t.preset=want.preset;
  else {t.gain=want.gain;t.lim_pct=want.lim_pct;t.in_lp_hz=want.in_lp_hz;t.hz=want.hz;}
  if(m.active() || !t.valid())return false;
  cue_tune=t;if(what!=1)cue_set=true;
  return true;}
 bool park(uint32_t tok,uint32_t id){
  const bool first=m.phase==M::ARMED;
  if(!m.park(tok,id,t(),inputs()))return false;
  if(first){ptune=tune;pmask=m.mask;pose_reset=true;std::memcpy(base,pos,sizeof(base));
   pin=PoseInput{};pin.t0=int64_t(now);pose_on=true;stream=0;mark(REST);}
  pin.park=true;return true;}
 bool set_tune(const PoseTune& t){
  bool ok=!m.active() && t.valid();
  for(int i=0;i<6 && m.away;++i)if(((m.mask>>i)&1) && (stop_pos[i]>t.window || stop_pos[i] < -t.window))ok=false;
  if(ok){tune=t;m.in_ms=uint32_t(t.in_ms);m.out_ms=uint32_t(t.out_ms);}
  return ok;}
 // COM:STOP / ESTOP:FULL: the gate closes first, then the model decides.
 M::Action stop_cmd(){
  pulse=false;last=m.abort(inputs());
  if(last==M::STOP)stopped(true);
  seen|=1u<<m.phase;return last;}
 void press(){estop_in=true;pulse=false;}
 void release(){estop_in=false;}
 void nudge(int i,int32_t d){pos[i]+=d;breaks.push_back(log.size());}
 // The arms stop following in mid-motion: a break in the record made by the test, not by the stage.
 void stall(){stuck=true;breaks.push_back(log.size());}
 // ---- time
 void stage_tick(int64_t at){
  if(pose_on){
   if(pose_reset){stage.start(ptune,base,pmask);nstage=0;pose_reset=false;}
   if(nstage++%stage.tune.div==0)stage.evaluate(pin,at,ik,pmask);
   for(int i=0;i<6;++i)if((pmask>>i)&1){const int32_t v=stage.step(i,PoseTune::kTickUs);if(!stuck)pos[i]=v;}
   if(stage.saturated)saturated=true;
   if(stage.clamped)clamped=true;}
  if(seg.on){
   const int64_t e=at-seg.t0;
   const int32_t want=e>=seg.dur?seg.goal:e<=0?seg.start:seg.start+int32_t(int64_t(seg.goal-seg.start)*e/seg.dur);
   int32_t d=want-seg.last;const int32_t cap=int32_t(int64_t(M::kTrackRateMax)*500/1000000);
   if(d>cap)d=cap; else if(d < -cap)d=-cap;
   if(d){seg.last+=d;for(int i=0;i<6;++i)if((seg.mask>>i)&1)pos[i]=seg.last;}}}
 M::Action poll(){
  const M::Inputs in=inputs();
  if(in.pulse && !in.estop){
   std::memcpy(snap[0],snaps?snap[1]:pos,sizeof(snap[0]));std::memcpy(snap[1],pos,sizeof(snap[1]));snaps=snaps?2:1;}
  if(m.pose_mode && (m.phase==M::TRACKING || m.phase==M::PARKING)){
   int32_t goal=0;
   for(int i=0;i<6;++i)if(((m.mask>>i)&1) && std::abs(stage.want[i])>std::abs(goal))goal=stage.want[i];
   m.pose_goal(goal);}
  last=m.tick(t(),in);
  apply(last,!in.healthy || !in.pulse || m.phase==M::FAULT);
  pin.park=m.phase==M::PARKING;
  seen|=1u<<m.phase;return last;}
 void host(){
  if(streaming && (now-stream_t0)%10000==0){if(pose(TOKEN,s_id,host_pose))++accepted; else ++rejected;}
  else if(keepalive && now%50000==0)keep(TOKEN,m.arm_id);}
 M::Action step(){
  stage_tick(int64_t(now)+500);stage_tick(int64_t(now)+1000);now+=1000;
  std::array<int32_t,6> at{};for(int i=0;i<6;++i){at[i]=pos[i];if(pos[i])moved_ever=true;}
  log.push_back(at);host();return poll();}
 M::Action run(int ms){M::Action a=M::NONE;for(int i=0;i<ms;++i)a=step();return a;}
 template<class F> bool run_until(F done,int max_ms){for(int i=0;i<max_ms;++i){step();if(done())return true;}return false;}
 bool until(M::Phase p,int max_ms){return run_until([&]{return m.phase==p;},max_ms);}
 // One more model tick d us after the last poll, the stage not advanced (d below one period).
 M::Action poke(uint64_t d){skew=d;const M::Action a=poll();skew=0;if(d>=1000)now=(now+d+999)/1000*1000;return a;}
 // The host sends p now and then every 10 ms with the present arm_id.
 bool host_on(const float* p){
  std::memcpy(host_pose,p,sizeof(host_pose));streaming=true;s_id=m.arm_id;stream_t0=now;
  const bool ok=pose(TOKEN,s_id,host_pose);if(ok)++accepted; else ++rejected;return ok;}
 void host_gone(){streaming=false;keepalive=false;}
 bool arm_ok(){
  const bool k=keepalive;keepalive=true;
  const bool ok=arm(TOKEN) && until(M::ARMED,400);keepalive=k;return ok;}
 bool rearm_ok(){
  const bool k=keepalive;keepalive=true;
  const bool ok=rearm(TOKEN) && until(M::ARMED,400);keepalive=k;return ok;}
 bool to_armed(uint32_t mask=63){return reference(TOKEN,mask) && arm_ok();}
 // In RUN, every arm exactly on IK(p).
 bool on(const float* p) const {
  int32_t c[6];ik(p,c);
  for(int i=0;i<6;++i)if(pos[i]!=c[i])return false;
  return pose_on && stage.eng==PoseStage::RUN;}
 bool zero() const {for(int i=0;i<6;++i)if(pos[i]!=0)return false;return true;}
 bool at(const int32_t* c) const {for(int i=0;i<6;++i)if(pos[i]!=c[i])return false;return true;}
 bool flat(size_t from) const {
  for(size_t k=from?from:1;k<log.size();++k)if(log[k]!=log[k-1])return false;
  return log.empty() || at(log.back().data());}
 uint64_t budget() const {return uint64_t(m.out_ms)*1000+uint64_t(m.in_ms)*500+M::kParkExtraUs;}
 // Build 41: a pose run whose host fell silent: still TRACKING, the stage in HOLD, no stop, no park.
 bool holding() const {return m.phase==M::TRACKING && m.pose_mode && m.park_kind==0 && stage.eng==PoseStage::HOLD && stops==0 &&
  is(m.reason,"TRACKING_POSE_IK") && m.referenced;}
};
// Referenced on all six, armed, first pose p, eased in: in RUN on IK(p).
static bool running(Rig& r,const float* p){
 if(!r.to_armed() || !r.host_on(p))return false;
 r.run(r.tune.in_ms+50);return r.on(p) && r.m.phase==M::TRACKING && r.m.pose_mode;}
// A pose run stopped by the E-stop at rest on IK(p): HELD with exact counts, E-stop released.
static bool held_exact(Rig& r,const float* p){
 if(!running(r,p))return false;
 int32_t c[6];ik(p,c);
 r.press();r.run(1);r.host_gone();r.keepalive=true;r.release();r.run(1);
 return r.m.phase==M::HELD && r.m.referenced && r.m.away && r.inputs().exact && r.at(c);}
// A pose run stopped by the E-stop in the middle of its ease in: HELD, counts in doubt.
static bool held_inexact(Rig& r,const float* p){
 if(!r.to_armed() || !r.host_on(p))return false;
 r.run(r.tune.in_ms/2);r.press();r.run(1);r.host_gone();r.keepalive=true;r.release();r.run(1);
 return r.m.phase==M::HELD && r.m.referenced && r.m.away && !r.inputs().exact && !r.zero();}

struct Row {
 const char* id;const char* name;
 int fails=0,checks=0,rigs=0;std::string why,end="-";
 double max_step=0,bound=0,max_cstep=0,cbound=0;int32_t max_dd=0,max_bend=0,max_first=0;bool used_defaults=false,moved=false;
 double after50=-1;   // largest count change per period (1 ms) in the 50 ms after any start, host return or re-arm
 const char* ckind="count_mode_cap"; // MOVE and count TRACK have no ease: their own cap, reported apart
 void req(bool v,const char* text){++checks;if(!v){if(!fails)why=text;++fails;std::fprintf(stderr,"  %s: %s\n",id,text);}}
 void state(const Rig& r){
  char b[200];std::snprintf(b,sizeof(b),"%s/%s ref=%d away=%d counts=%ld,%ld,%ld,%ld,%ld,%ld",phase_name(r.m.phase),r.m.reason,
   r.m.referenced?1:0,r.m.away?1:0,(long)r.pos[0],(long)r.pos[1],(long)r.pos[2],(long)r.pos[3],(long)r.pos[4],(long)r.pos[5]);
  end=b;}
 // The whole count record of one rig. A: the counts the eases act on (held counts plus the
 // largest pose). step_cap >= 0 replaces the ease bound for the count modes, which have none.
 void traj(Rig& r,int32_t A,int32_t step_cap=-1){
  ++rigs;state(r);
  const auto& L=r.log;const double T=std::min(r.tune.in_ms,r.tune.out_ms);
  const bool ease=step_cap<0;
  const int32_t sb=ease?int32_t(std::ceil(2.0*A/T*1.5))+2:step_cap;
  const int32_t db=int32_t(std::ceil(4.0*A/(T*T)*1.5))+2;
  const int32_t bb=int32_t(std::ceil(4.0*A/(T*T)*2500.0*1.5))+3;
  if(r.moved_ever){moved=true;if(ease && defaults(r.tune))used_defaults=true;}
  if(ease){
   if(sb>bound)bound=sb;
   req(int64_t(sb)*1000<r.tune.rate,"the ease bound of this case is not below the raw rate cap");
   req(!r.saturated,"the stage stepped at the raw rate cap");
   req(!r.clamped,"the stage clamped at the window");}
  else if(sb>cbound)cbound=sb;
  // Segments between stops and redefinitions of the counts.
  std::vector<size_t> cut=r.halts;cut.insert(cut.end(),r.breaks.begin(),r.breaks.end());
  cut.push_back(0);cut.push_back(L.size());std::sort(cut.begin(),cut.end());
  bool step_ok=true,dd_ok=true,bend_ok=true;
  for(size_t s=0;s+1<cut.size();++s){
   const size_t a=cut[s],e=cut[s+1];
   for(size_t k=a+1;k<e;++k)for(int i=0;i<6;++i){
    const int32_t d=std::abs(L[k][i]-L[k-1][i]);
    if(ease){if(d>max_step)max_step=d;} else if(d>max_cstep)max_cstep=d;
    if(d>sb)step_ok=false;
    if(ease && k>=a+2){
     const int32_t dd=std::abs(L[k][i]-2*L[k-1][i]+L[k-2][i]);
     if(dd>max_dd)max_dd=dd;
     if(dd>db)dd_ok=false;}}
   for(size_t k=a;ease && k+100<e;++k)for(int i=0;i<6;++i){
    const int32_t b=std::abs(L[k+100][i]-2*L[k+50][i]+L[k][i]);
    if(b>max_bend)max_bend=b;
    if(b>bb){if(bend_ok && std::getenv("R14_ENGAGE_TRACE"))std::fprintf(stderr,"  %s: rig %d bend %ld > %ld at period %zu of segment %zu..%zu axis %d\n",id,rigs,(long)b,(long)bb,k,a,e,i);bend_ok=false;}}}
  req(step_ok,"NO SNAP: a period stepped beyond the bound");
  req(dd_ok,"NO SNAP: second difference of the counts beyond the acceleration bound");
  req(bend_ok,"NO SNAP: speed stepped (50 ms windows) beyond the acceleration bound");
  // First period after every start, return and re-arm.
  bool first_ok=true,early_ok=true;
  for(const auto& mk:r.marks){
   if(mk.at==0 || mk.at>=L.size())continue;
   bool redefined=false;for(size_t b:r.breaks)if(b==mk.at)redefined=true;
   if(redefined)continue;
   for(int i=0;i<6;++i){
    const int32_t d=std::abs(L[mk.at][i]-L[mk.at-1][i]);
    if(d>max_first)max_first=d;
    if(d>(mk.kind==Rig::REST?(ease?1:sb):sb))first_ok=false;
    if(ease && mk.kind==Rig::REST){
     // From rest the ease has covered 2 A t^2 / T^2 after t.
     size_t far=std::min(mk.at+9,L.size()-1);
     for(size_t c:cut)if(c>mk.at && c<=far)far=c-1;
     if(std::abs(L[far][i]-L[mk.at-1][i])>int32_t(std::ceil(2.0*A*100.0/(T*T)))+1)early_ok=false;}}}
  req(first_ok,"NO SNAP: the first period after a start, return or re-arm moved more than the ease allows");
  bool after_ok=true;
  if(ease)for(const auto& mk:r.marks){
   if(mk.at==0 || mk.at>=L.size())continue;
   size_t end=std::min(mk.at+50,L.size());
   for(size_t x:cut)if(x>mk.at && x<end)end=x;
   bool redefined=false;for(size_t b:r.breaks)if(b==mk.at)redefined=true;
   for(size_t k=redefined?mk.at+1:mk.at;k<end;++k)for(int i=0;i<6;++i){
    const double d=std::abs(L[k][i]-L[k-1][i]);
    if(d>after50)after50=d;
    if(d>sb)after_ok=false;}}
  req(after_ok,"NO SNAP: a period in the 50 ms after a start, return or re-arm stepped beyond the ease bound");
  req(early_ok,"NO SNAP: the first 10 ms after a start from rest moved more than the ease allows");
  // Stopped is stopped: nothing moves until the next engagement.
  bool still=true;
  for(size_t h:r.halts){
   if(h==0)continue;
   size_t to=L.size();
   for(const auto& mk:r.marks)if(mk.at>=h && mk.at<to)to=mk.at;
   for(size_t b:r.breaks)if(b>=h && b<to)to=b;
   for(size_t k=h;k<to;++k)if(L[k]!=L[h-1])still=false;}
  req(still,"counts moved between a stop and the next engagement");}
 void print() const {
  std::printf("SCENARIO %s %s %s max_step=%.2f counts/ms bound=%.2f(ease) count_mode_max_step=%.2f count_mode_bound=%.2f(%s) max_dd=%ld bend50=%ld first=%ld after50=%.2f moved=%d defaults=%d rigs=%d checks=%d end=%s%s%s\n",
   id,name,fails?"FAIL":"PASS",max_step,bound,max_cstep,cbound,ckind,(long)max_dd,(long)max_bend,(long)max_first,after50,moved?1:0,used_defaults?1:0,
   rigs,checks,end.c_str(),fails?" why=":"",fails?why.c_str():"");}
};
static const unsigned kStopped=(1u<<M::FAULT)|(1u<<M::HELD);

// ---------------------------------------------------------------- start
static void start_11(Row& c){
 // Build 41 (was: host silent past 250 ms while armed is a clean disarm, HOST_LOST_DISARMED_REFERENCE_KEPT):
 // no lease. Armed at the reference with no pose and no COM:KEEP for 60 s: still ARMED, the reference kept,
 // nothing moved, no stop; the end is the disarm by command, and the next arm needs no reference.
 {Rig r;c.req(r.to_armed(),"setup: armed at the reference");const uint32_t id=r.m.arm_id;
  r.keepalive=false;c.req(r.keep(TOKEN,id),"last heartbeat");
  r.run(60000);c.req(r.m.phase==M::ARMED && r.stops==0 && r.last==M::NONE,"build 41: host silent 60 s while armed ended the arm");
  c.req(r.m.referenced && !r.m.away && is(r.m.reason,"ARMED_AXIS_MASK"),"reference or reason changed in the silence");
  c.req(!(r.seen&kStopped) && !(r.seen&(1u<<M::OFF)),"it was a fault, a hold or a stop");
  c.req(r.zero() && r.flat(0) && r.inputs().exact,"something moved or the counts are in doubt");
  c.req(r.disarm(TOKEN,id) && r.m.phase==M::OFF && r.m.referenced && !r.last_hard && is(r.m.reason,"DISARMED_REFERENCE_KEPT"),"disarm by command after the silence");
  r.run(300);c.req(r.m.phase==M::OFF && r.m.referenced,"idle afterwards");
  r.keepalive=true;c.req(r.arm_ok() && r.m.arm_id!=id,"arm after the disarm needed a new reference");
  c.traj(r,0);}
 {Rig r;c.req(r.to_armed(),"setup: pulse loss");r.pulse=false;
  c.req(r.run(1)==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"PULSE_LOST_HELD"),
        "pulse loss armed at the reference is not HELD with the reference");
  c.req(r.zero() && r.flat(0),"pulse loss moved something");c.traj(r,0);}}

static void start_13(Row& c){
 // Commanded park, production ramp times.
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;
  c.req(r.park(TOKEN,id),"park");r.host_gone();
  c.req(r.until(M::OFF,r.tune.out_ms+200),"park did not end");
  c.req(r.m.referenced && !r.m.away && r.m.issued==0 && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero(),"park end state");
  r.keepalive=true;c.req(r.arm(TOKEN),"arm after a park needed a new reference");
  c.req(r.m.arm_id!=id && r.m.phase==M::TORQUE_WAIT,"no new arm_id");
  c.req(r.until(M::ARMED,400),"arm sequence");
  c.req(!r.pose(TOKEN,id,Q12),"pose with the arm_id of the parked run");
  c.req(r.host_on(Q12) && r.m.phase==M::TRACKING && r.m.pose_mode,"pose after park and arm refused");
  r.run(1);c.req(r.zero(),"new run moved in its first period");
  r.run(r.tune.in_ms+50);c.req(r.on(Q12),"new run is not on IK(pose) at in_ms");
  c.traj(r,std::max(peak(P20),peak(Q12)));}
 // Build 41 (was: the host-lost park ends HOST_LOST_PARKED_REFERENCE_KEPT): the host gone holds the run with no
 // time limit; the commanded park ends it, and the next run needs no reference.
 {Rig r(short_tune());c.req(running(r,P5),"setup");int32_t at[6];std::memcpy(at,r.pos,sizeof(at));r.host_gone();
  r.run(200);const size_t from=r.log.size();r.run(3000);
  c.req(r.holding() && r.at(at) && r.flat(from),"build 41: host gone did not hold the run in place");
  c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,1200) && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced && r.zero(),"park after the hold");
  r.keepalive=true;c.req(r.arm_ok() && r.host_on(Q3) && r.m.phase==M::TRACKING,"arm and pose after the park");
  r.run(r.tune.in_ms+50);c.req(r.on(Q3),"run after the park");c.traj(r,std::max(peak(P5),peak(Q3)));}
 // Return from inexact held counts: the reference is gone, arm waits for a new one.
 {Rig r(short_tune());c.req(held_inexact(r,P5),"setup");c.req(r.rearm_ok(),"rearm");
  c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,800),"park from inexact counts");
  c.req(!r.m.referenced && is(r.m.reason,"RETURNED_UNVERIFIED_HOME") && !r.m.away && r.zero(),"unverified return end state");
  c.req(!r.arm(TOKEN),"arm admitted at an unverified home");
  c.req(r.reference(TOKEN) && r.arm_ok() && r.host_on(P5),"reference, arm, pose after an unverified return");
  r.run(r.tune.in_ms+50);c.req(r.on(P5),"run after declaring home");c.traj(r,peak(P5));}}

static void start_16(Row& c){
 // Production ramp times; the pose after the re-arm is not the held one.
 {Rig r;c.req(held_exact(r,P20),"setup");const uint32_t id=r.m.arm_id;int32_t held[6];std::memcpy(held,r.pos,sizeof(held));
  const size_t from=r.log.size();
  c.req(r.rearm(TOKEN) && r.m.phase==M::TORQUE_WAIT && is(r.m.reason,"REARMING_AT_HELD_COUNTS"),"rearm");
  c.req(r.m.arm_id!=id && r.m.referenced && r.m.away,"rearm bookkeeping");
  c.req(r.until(M::ARMED,400) && r.m.away && is(r.m.reason,"ARMED_AT_HELD_COUNTS"),"arm sequence at the held counts");
  c.req(r.at(held) && r.flat(from) && r.stops==1,"re-arm moved the arms");
  M::Inputs in=r.inputs();in.exact=false;c.req(!r.m.pose(TOKEN,r.m.arm_id,20,r.now,in),"pose admitted with uncertain counts");
  in=r.inputs();in.moved=true;c.req(!r.m.pose(TOKEN,r.m.arm_id,20,r.now,in),"pose admitted with moved counts");
  c.req(r.m.phase==M::ARMED,"refused pose changed the phase");
  c.req(r.host_on(Q12) && r.m.phase==M::TRACKING && r.m.pose_mode,"pose refused from exact held counts");
  r.run(1);c.req(r.at(held),"first period after the pose moved the arms");
  r.run(r.tune.in_ms+50);c.req(r.on(Q12) && r.m.phase==M::TRACKING,"not on IK(pose) after the cross-fade");
  c.traj(r,peak(P20)+peak(Q12));}
 // Home pose from held counts, then a clean disarm.
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");c.req(r.rearm_ok(),"rearm");
  c.req(r.host_on(ZERO),"home pose from held counts");
  r.run(r.tune.in_ms+50);c.req(r.zero() && r.stage.eng==PoseStage::RUN,"not home after the cross-fade");
  c.req(r.disarm(TOKEN,r.m.arm_id) && r.m.phase==M::OFF && r.m.referenced && !r.m.away,"disarm at home after a held start");
  r.streaming=false;c.req(r.arm_ok(),"arm after it");c.traj(r,peak(P5));}}

static void start_20(Row& c){
 {Rig r;c.req(held_exact(r,P20),"setup");c.req(r.rearm_ok() && r.m.away,"rearm");const uint32_t id=r.m.arm_id;
  M::Inputs in=r.inputs();in.moved=true;const Snap s(r.m);
  c.req(!r.m.park(TOKEN,id,r.now,in) && s==Snap(r.m),"park admitted armed away with moved counts");
  const uint64_t tp=r.now;
  c.req(r.park(TOKEN,id) && r.m.phase==M::PARKING && r.m.park_kind==2 && r.m.pose_mode,"park refused at held counts");
  c.req(r.m.park_deadline==tp+6500000 && is(r.m.reason,"PARKING_ON_COMMAND"),"park bookkeeping");
  r.run(1);c.req(!r.zero() && r.stops==1,"first period of the park");
  r.run(r.tune.out_ms/2);c.req(r.inputs().moved && r.m.phase==M::PARKING,"motion during the park read as a held-count fault");
  c.req(r.until(M::OFF,r.tune.out_ms) && r.last==M::STOP,"park did not end");
  c.req(r.off_at==r.m.parked_since-1+M::kParkSettleUs,"park did not rest 50 ms at home");
  c.req(r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero(),"exact park end state");
  c.req(!(r.seen&(1u<<M::FAULT)),"fault on the way");
  c.req(r.arm_ok(),"arm after an exact return");c.traj(r,peak(P20));}
 {Rig r(short_tune());c.req(held_inexact(r,P5),"setup");c.req(r.rearm_ok() && r.m.inexact,"rearm with uncertain counts");
  // Sticky: an ordered stop that reports zero uncertainty does not make the counts exact.
  c.req(r.disarm(TOKEN,r.m.arm_id) && r.m.phase==M::HELD,"disarm back to held");
  for(int i=0;i<6;++i)r.unc[i]=0;
  c.req(r.rearm_ok() && r.m.inexact && !r.pose(TOKEN,r.m.arm_id,P5),"inexact counts became exact without a reference");
  c.req(r.park(TOKEN,r.m.arm_id) && r.m.park_kind==2,"park refused at inexact held counts");
  c.req(r.until(M::OFF,800) && !r.m.referenced && !r.m.away && is(r.m.reason,"RETURNED_UNVERIFIED_HOME"),"inexact park end state");
  c.req(r.zero() && !r.arm(TOKEN),"arm admitted at an unverified home");
  c.req(r.reference(TOKEN) && r.arm_ok(),"reference after an unverified return");c.traj(r,peak(P5));}}

static void start_25(Row& c){
 {Rig r;c.req(held_inexact(r,P20),"setup");c.req(r.rearm_ok(),"rearm");const size_t from=r.log.size();
  c.req(!r.pose(TOKEN,r.m.arm_id,P20) && r.m.phase==M::ARMED,"pose admitted from inexact held counts");
  const long acc=r.accepted;r.host_on(Q12);r.run(300);r.streaming=false;
  c.req(r.accepted==acc && r.rejected==31 && r.m.phase==M::ARMED,"a streamed pose was admitted");
  c.req(r.flat(from),"refused poses moved the arms");
  c.req(r.park(TOKEN,r.m.arm_id),"park is the way on");
  c.req(r.until(M::OFF,r.tune.out_ms+200) && r.zero() && is(r.m.reason,"RETURNED_UNVERIFIED_HOME"),"park home");
  c.traj(r,peak(P20));}
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");c.req(r.rearm_ok() && !r.m.inexact,"rearm");
  M::Inputs in=r.inputs();in.moved=true;c.req(!r.m.pose(TOKEN,r.m.arm_id,20,r.now,in),"pose admitted armed away with moved counts");
  in=r.inputs();in.exact=false;c.req(!r.m.pose(TOKEN,r.m.arm_id,20,r.now,in),"pose admitted armed away with !exact");
  c.req(r.m.phase==M::ARMED && !r.m.pose_mode,"refused pose changed the state");
  c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,800) && r.m.referenced,"park after the refusals");c.traj(r,peak(P5));}}

static void start_27(Row& c){
 // HELD with the E-stop still in.
 {Rig r(short_tune());c.req(running(r,P5),"setup");r.press();r.run(1);r.host_gone();r.keepalive=true;
  c.req(r.m.phase==M::HELD,"held");const Snap s(r.m);
  c.req(!r.rearm(TOKEN) && s==Snap(r.m),"rearm with the E-stop in");
  r.release();M::Inputs in=r.inputs();in.healthy=false;
  c.req(!r.m.rearm(TOKEN,r.now,in) && s==Snap(r.m),"rearm while not healthy");
  c.req(r.rearm_ok(),"rearm after release");c.traj(r,peak(P5));}
 // Referenced and idle with the E-stop in: no arm, reference kept.
 {Rig r;c.req(r.reference(TOKEN),"reference");r.press();r.run(5);
  c.req(!r.arm(TOKEN) && r.m.phase==M::OFF && r.m.referenced,"arm with the E-stop in");
  r.release();r.run(5);c.req(r.arm_ok(),"arm after release");c.traj(r,0);}
 // Armed at the reference, E-stop before the first pose.
 {Rig r;c.req(r.to_armed(),"setup");const uint32_t id=r.m.arm_id;r.press();
  c.req(!r.pose(TOKEN,id,P20) && r.m.phase==M::ARMED,"pose with the E-stop in");
  c.req(r.run(1)==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"ESTOP_HELD"),"E-stop armed at the reference");
  c.req(!r.pose(TOKEN,id,P20),"pose while held");
  r.release();c.req(r.run(1)==M::NONE && r.m.phase==M::HELD,"E-stop release changed the state");
  r.host_on(P20);r.run(200);r.streaming=false;
  c.req(r.accepted==0 && r.m.phase==M::HELD && r.zero() && r.flat(0),"poses after release were admitted or moved something");
  c.req(!r.arm(TOKEN),"arm while held");
  c.req(r.rearm_ok() && r.m.arm_id!=id,"rearm at the reference counts");
  c.req(r.host_on(P20) && r.m.phase==M::TRACKING,"pose after the re-arm");
  r.run(1);c.req(r.zero(),"first period moved");
  r.run(r.tune.in_ms+50);c.req(r.on(P20),"not on IK(pose)");c.traj(r,peak(P20));}}

static void start_29(Row& c){
 // HELD and a count changes.
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  M::Inputs in=r.inputs();const Snap s(r.m);
  in.moved=true;c.req(!r.m.rearm(TOKEN,r.now,in),"rearm with moved counts");
  in=r.inputs();in.pulse=true;c.req(!r.m.rearm(TOKEN,r.now,in),"rearm with pulse permission present");
  in=r.inputs();in.pad_count+=2;c.req(!r.m.rearm(TOKEN,r.now,in),"rearm with the pad 2 off");
  in=r.inputs();in.pad_count-=2;c.req(!r.m.rearm(TOKEN,r.now,in) && s==Snap(r.m),"rearm with the pad -2 off");
  r.nudge(3,1);
  c.req(r.run(1)==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,"HELD_REFERENCE_LOST"),"held counts moved without a fault");
  c.req(!r.rearm(TOKEN),"rearm after the held reference was lost");c.traj(r,peak(P5));}
 // Moved while arming at the held counts, and while armed there.
 for(int when=0;when<4;++when){Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  if(when==0){c.req(r.rearm(TOKEN),"rearm");r.ovr=[](M::Inputs& in){in.moved=true;};}
  else {c.req(r.rearm_ok(),"rearm");
   if(when==1)r.ovr=[](M::Inputs& in){in.moved=true;};
   if(when==2)r.ovr=[](M::Inputs& in){in.pad_count+=2;};
   if(when==3){r.ovr=[](M::Inputs& in){in.pad_count-=1;};
    c.req(r.run(1)==M::NONE && r.m.phase==M::ARMED,"pad 1 off armed away is inside the tolerance");
    r.ovr=[](M::Inputs& in){in.pad_count-=2;};}}
  c.req(r.run(1)==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,"COUNT_OR_TARGET_MISMATCH"),
        "moved or pad-off counts at the held counts went unnoticed");
  c.traj(r,peak(P5));}
 // At home: arm refused off the reference; first pose refused for each count that is not 0.
 {Rig r;c.req(r.reference(TOKEN),"reference");M::Inputs in=r.inputs();in.span=1;
  c.req(!r.m.arm(TOKEN,r.now,in) && r.m.phase==M::OFF,"arm with a masked axis off the reference");
  c.req(r.arm_ok(),"arm");const uint32_t id=r.m.arm_id;const Snap s(r.m);
  for(int k=0;k<4;++k){in=r.good();
   if(k==0)in.position=1;if(k==1)in.target=1;if(k==2)in.pad_count=1;if(k==3)in.span=1;
   c.req(!r.m.pose(TOKEN,id,20,r.now,in) && s==Snap(r.m),"first pose admitted with a count off the reference");}
  c.req(r.host_on(P20),"pose at the reference");c.traj(r,peak(P20));}
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,300),"count move");
  c.req(r.arm_ok() && r.m.issued==10,"arm after the move");
  c.req(!r.pose(TOKEN,r.m.arm_id,P20) && r.m.phase==M::ARMED,"pose admitted after a count move");c.traj(r,0,1);}}

static void start_31(Row& c){
 {Rig r;c.req(r.reference(TOKEN),"reference");Snap s(r.m);
  c.req(!r.arm(TOKEN+1) && s==Snap(r.m),"arm with a wrong token");
  c.req(r.arm_ok(),"arm");const uint32_t id=r.m.arm_id;s=Snap(r.m);
  c.req(!r.pose(TOKEN+1,id,P20) && !r.pose(TOKEN,id+1,P20) && !r.pose(TOKEN,id-1,P20),"pose wrong token or arm_id");
  c.req(!r.park(TOKEN+1,id) && !r.park(TOKEN,id+1),"park wrong token or arm_id");
  c.req(!r.track(TOKEN+1,id,10,10) && !r.track(TOKEN,id+1,10,10),"track wrong token or arm_id");
  c.req(!r.keep(TOKEN+1,id) && !r.keep(TOKEN,id+1),"keep wrong token or arm_id");
  c.req(!r.disarm(TOKEN+1,id) && !r.disarm(TOKEN,id+1),"disarm wrong token or arm_id");
  c.req(s==Snap(r.m) && !r.pose_on && !r.seg.on && r.zero(),"a refused command changed the state");
  c.traj(r,0);}
 {Rig r;c.req(r.to_armed(1),"setup");const uint32_t old=r.m.arm_id;
  c.req(!r.move(TOKEN+1,old,5) && !r.move(TOKEN,old+1,5),"move wrong token or arm_id");
  c.req(r.move(TOKEN,old,5) && r.until(M::OFF,200) && r.arm_ok(),"move, arm again");const Snap s(r.m);
  c.req(!r.move(TOKEN,old,1) && s==Snap(r.m),"move with the previous arm_id");c.traj(r,0,1);}
 // Build 41 (was: a stale pose in a host-lost park): stale poses in the hold of a silent host and in a commanded
 // park; then a pose with the arm_id from before a re-arm.
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;r.host_gone();r.run(300);
  c.req(r.holding(),"build 41: the silent host did not hold");const size_t hf=r.log.size();const Snap h0(r.m);
  c.req(!r.pose(TOKEN,id+1,P20) && !r.pose(TOKEN+1,id,P20) && h0==Snap(r.m),"stale pose taken in a hold");
  r.run(300);c.req(r.holding() && r.stage.rejoins==0 && r.flat(hf),"stale pose moved a hold or rejoined");
  c.req(r.park(TOKEN,id),"park");r.run(500);const Snap s(r.m);
  c.req(!r.pose(TOKEN,id+1,P20) && !r.pose(TOKEN+1,id,P20) && s==Snap(r.m),"stale pose changed a park");
  c.req(!r.park(TOKEN+1,id) && !r.park(TOKEN,id+1) && s==Snap(r.m),"stale park took over");
  r.exact_stops=true;                               // counts taken as exact for the admission below
  r.press();r.run(1);r.release();r.run(1);c.req(r.m.phase==M::HELD,"held");const Snap h(r.m);
  c.req(!r.rearm(TOKEN+1) && h==Snap(r.m),"rearm with a wrong token");
  r.keepalive=true;c.req(r.rearm_ok() && r.m.arm_id!=id,"rearm");const Snap a(r.m);const size_t from=r.log.size();
  c.req(!r.pose(TOKEN,id,Q12) && !r.park(TOKEN,id) && !r.keep(TOKEN,id) && a==Snap(r.m),"command with the arm_id from before the re-arm");
  r.run(50);c.req(r.flat(from),"stale commands moved the arms");
  c.req(r.host_on(Q12),"pose with the new arm_id");r.run(r.tune.in_ms+50);c.req(r.on(Q12),"cross-fade");
  c.traj(r,peak(P20)+peak(Q12));}}

static void start_33(Row& c){
 // OFF and the three arming steps: no pose, park, re-arm, whatever the inputs say.
 {Rig r;c.req(r.reference(TOKEN),"reference");r.pulse_dead=true;
  auto none=[&](const char* text){
   const Snap s(r.m);const M::Inputs g=r.good();const uint32_t id=r.m.arm_id;
   c.req(!r.m.pose(TOKEN,id,20,r.now,g) && !r.m.park(TOKEN,id,r.now,g) && !r.m.rearm(TOKEN,r.now,g) && s==Snap(r.m),text);};
  none("pose, park or rearm admitted while OFF");
  c.req(r.arm(TOKEN) && r.m.phase==M::TORQUE_WAIT,"arm");none("pose, park or rearm admitted in TORQUE_WAIT");
  r.run(1);c.req(r.m.phase==M::SUPERVISOR_WAIT,"supervisor wait");none("pose, park or rearm admitted in SUPERVISOR_WAIT");
  c.req(r.until(M::PULSE_WAIT,310),"pulse wait");none("pose, park or rearm admitted in PULSE_WAIT");
  c.req(r.zero() && r.flat(0),"moved");c.traj(r,0);}
 // ARMED, pose run, park: no re-arm.
 {Rig r(short_tune());c.req(r.to_armed(),"setup");M::Inputs g=r.good();
  c.req(!r.m.rearm(TOKEN,r.now,g) && r.m.phase==M::ARMED,"rearm admitted while ARMED");
  c.req(r.host_on(P5),"pose");r.run(600);g=r.good();g.pulse=false;
  c.req(!r.m.rearm(TOKEN,r.now,g) && r.m.phase==M::TRACKING,"rearm admitted in a pose run");
  c.req(r.park(TOKEN,r.m.arm_id),"park");r.run(100);
  c.req(!r.m.rearm(TOKEN,r.now,g) && r.m.phase==M::PARKING,"rearm admitted in a park");
  // HELD without a re-arm: no pose, park, arm, keep; reference by hand is the other way out.
  r.press();r.run(1);r.host_gone();r.release();r.run(1);c.req(r.m.phase==M::HELD,"held");
  const Snap s(r.m);g=r.good();const uint32_t id=r.m.arm_id;
  c.req(!r.m.pose(TOKEN,id,20,r.now,g) && !r.m.park(TOKEN,id,r.now,g),"pose or park admitted while HELD");
  c.req(!r.m.arm(TOKEN,r.now,g) && !r.m.keep(TOKEN,id,r.now) && !r.m.track(TOKEN,id,0,20,r.now,g) && !r.m.move(TOKEN,id,1,r.now,g),
        "arm, keep, track or move admitted while HELD");
  c.req(!r.m.disarm(TOKEN,id,g) && s==Snap(r.m),"disarm admitted while HELD");
  c.req(r.reference(TOKEN) && r.m.phase==M::OFF && !r.m.away && r.m.referenced,"reference refused from HELD");
  c.traj(r,peak(P5));}
 // FAULT.
 {Rig r(short_tune());c.req(running(r,P5),"setup");r.torque=false;r.run(1);c.req(r.m.phase==M::FAULT,"fault");
  r.host_gone();r.torque=true;const Snap s(r.m);const M::Inputs g=r.good();const uint32_t id=r.m.arm_id;
  c.req(!r.m.pose(TOKEN,id,20,r.now,g) && !r.m.park(TOKEN,id,r.now,g) && !r.m.rearm(TOKEN,r.now,g) &&
        !r.m.arm(TOKEN,r.now,g) && !r.m.keep(TOKEN,id,r.now) && s==Snap(r.m),"a command was admitted after a fault");
  c.traj(r,peak(P5));}
 // Count modes: no pose, no park.
 {Rig r;c.req(r.to_armed(1) && r.track(TOKEN,r.m.arm_id,100,10),"count track");r.run(10);const uint32_t id=r.m.arm_id;
  M::Inputs g=r.good();
  c.req(!r.m.pose(TOKEN,id,20,r.now,g) && !r.m.park(TOKEN,id,r.now,g) && !r.m.rearm(TOKEN,r.now,g) && r.m.phase==M::TRACKING && !r.m.pose_mode,
        "pose, park or rearm admitted in count tracking");c.traj(r,0,20);}
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,20),"move");r.run(50);M::Inputs g=r.good();const uint32_t id=r.m.arm_id;
  c.req(!r.m.pose(TOKEN,id,20,r.now,g) && !r.m.park(TOKEN,id,r.now,g) && !r.m.rearm(TOKEN,r.now,g) && r.m.phase==M::MOVING,
        "pose, park or rearm admitted during a move");
  c.req(r.until(M::OFF,400) && r.arm_ok(),"move end, arm");
  c.req(!r.park(TOKEN,r.m.arm_id) && !r.pose(TOKEN,r.m.arm_id,P20) && r.m.phase==M::ARMED,"park or pose admitted armed after a count move");
  c.traj(r,0,1);}}

static void start_38(Row& c){
 {Rig r;c.req(r.to_armed(1),"setup");const uint32_t id=r.m.arm_id;
  c.req(!r.move(TOKEN,id,351) && !r.move(TOKEN,id,-351) && !r.move(TOKEN,id,0),"move bounds");
  const size_t from=r.log.size();
  c.req(r.move(TOKEN,id,350) && r.m.phase==M::MOVING && is(r.m.reason,"FINITE_MOVE"),"move refused");
  c.req(r.until(M::OFF,3700) && is(r.m.reason,"MOVE_DONE_DISARMED") && r.m.referenced && !r.m.away,"move end state");
  c.req(r.steps==350 && r.pos[0]==350 && r.m.issued==350 && r.inputs().exact,"not exactly 350 pulses");
  // One count per 10 ms, never two closer.
  bool spaced=true;size_t prev=0;
  for(size_t k=from?from:1;k<r.log.size();++k)if(r.log[k][0]!=r.log[k-1][0]){if(prev && k-prev<10)spaced=false;prev=k;}
  c.req(spaced,"two steps closer than 10 ms");
  c.req(!(r.seen&kStopped),"hold or fault in a clean move");
  c.req(r.arm_ok() && !r.move(TOKEN,r.m.arm_id,151),"window of 500 about the reference");
  c.req(r.move(TOKEN,r.m.arm_id,150) && r.until(M::OFF,1700) && r.pos[0]==500,"second move");
  c.req(r.arm_ok() && r.move(TOKEN,r.m.arm_id,-350) && r.until(M::OFF,3700),"move back");
  c.req(r.arm_ok() && r.move(TOKEN,r.m.arm_id,-150) && r.until(M::OFF,1700) && r.zero() && r.steps==1000,"return to the reference");
  c.traj(r,0,1);}
 // No catch-up after a stalled poll.
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,5),"setup");
  r.now+=100000;c.req(r.keep(TOKEN,r.m.arm_id),"keep");
  c.req(r.poke(0)==M::STEP && r.poke(0)==M::NONE && r.steps==1,"catch-up burst after a stall");
  c.req(r.until(M::OFF,100) && r.steps==5,"move end");c.traj(r,0,1);}
 // Not with a multi-axis mask, not from held counts.
 {Rig r;c.req(r.to_armed(63) && !r.move(TOKEN,r.m.arm_id,10) && r.m.phase==M::ARMED,"count move admitted with a six-axis mask");c.traj(r,0,1);}
 {Rig r(short_tune());c.req(held_exact(r,P5) && r.rearm_ok(),"setup");
  c.req(!r.m.move(TOKEN,r.m.arm_id,1,r.now,r.good()),"count move admitted at held counts");c.traj(r,peak(P5));}
 // Build 41 (was: host loss in a move is a fault, HOST_HEARTBEAT_LOST): a move with no COM:KEEP completes.
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,50),"setup");r.keepalive=false;
  c.req(r.until(M::OFF,2000) && is(r.m.reason,"MOVE_DONE_DISARMED") && r.m.referenced && r.pos[0]==50 && r.steps==50,"build 41: a move with no KEEP did not complete");
  c.req(!(r.seen&kStopped) && r.inputs().exact,"hold or fault in a silent move");c.traj(r,0,1);}
 // Any other stop in a move is a fault: no HELD, no ramp.
 for(int cause=1;cause<3;++cause){Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,50),"setup");r.run(100);r.keepalive=false;
  if(cause==1){r.press();r.run(1);}
  if(cause==2)r.stop_cmd();
  static const char* why[3]={"HOST_HEARTBEAT_LOST","INPUT_OR_OTHER_AXIS_FAULT","STOP_OR_EXTERNAL_FAULT"};
  c.req(r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,why[cause]) && !(r.seen&(1u<<M::HELD)),"stop in a move was not a fault");
  const size_t from=r.log.size();r.run(100);c.req(r.flat(from) && r.pos[0]==r.stop_pos[0],"moved after the fault");
  c.traj(r,0,1);}
 c.cbound=0.1;c.ckind="one_count_per_10ms";c.max_cstep=c.max_cstep/10.0;}

static void start_39(Row& c){
 {Rig r;c.req(r.to_armed(1),"setup");const uint32_t id=r.m.arm_id;Snap s(r.m);
  c.req(!r.track(TOKEN,id,201,10),"track step above the rate cap");
  c.req(!r.track(TOKEN,id,10,4) && !r.track(TOKEN,id,10,101),"track interval bounds");
  M::Inputs in;
  for(int k=0;k<4;++k){in=r.good();
   if(k==0)in.position=1;if(k==1)in.target=1;if(k==2)in.pad_count=1;if(k==3)in.span=1;
   c.req(!r.m.track(TOKEN,id,10,10,r.now,in),"track admitted off the untouched reference");}
  c.req(s==Snap(r.m),"refused track changed the state");
  c.req(r.track(TOKEN,id,200,10) && r.m.phase==M::TRACKING && !r.m.pose_mode && is(r.m.reason,"TRACKING_HOST_TARGETS"),"track refused");
  c.req(!r.pose(TOKEN,id,P20) && !r.park(TOKEN,id) && !r.move(TOKEN,id,1),"pose, park or move admitted in count tracking");
  // Out to the window edge and back, 200 counts per 10 ms: at the cap, inside it.
  int32_t goal=200;r.keepalive=false;bool ok=true;
  while(goal<M::kTrackWindow){r.run(10);goal=std::min(goal+200,int32_t(M::kTrackWindow));ok=ok && r.track(TOKEN,id,goal,10);}
  r.run(10);c.req(ok && r.pos[0]==M::kTrackWindow,"window walk");
  c.req(!r.track(TOKEN,id,M::kTrackWindow+1,10),"target beyond the track window");
  c.req(!r.disarm(TOKEN,id),"disarm away from the reference");
  while(goal>0){goal=std::max(goal-200,0);ok=ok && r.track(TOKEN,id,goal,10);r.run(10);}
  c.req(ok && r.zero() && !(r.seen&kStopped),"return walk");
  c.req(r.disarm(TOKEN,id) && r.m.phase==M::OFF && r.m.referenced,"disarm at the reference");
  c.traj(r,0,20);}
 // Build 41 (was: heartbeat loss in count tracking is a fault at 251 ms): no lease. With no target and no KEEP the
 // run rests at its last target and stays TRACKING; the next target in the rate cap is taken.
 {Rig r;c.req(r.to_armed(1) && r.track(TOKEN,r.m.arm_id,100,10),"setup");r.keepalive=false;r.run(20);
  const size_t from=r.log.size();r.run(5000);
  c.req(r.m.phase==M::TRACKING && !r.m.pose_mode && r.pos[0]==100 && r.flat(from) && r.stops==0 && r.m.referenced,"build 41: silence ended or moved count tracking");
  c.req(r.track(TOKEN,r.m.arm_id,300,10),"target after the silence");r.run(20);c.req(r.pos[0]==300,"target after the silence not reached");
  c.req(r.track(TOKEN,r.m.arm_id,100,10) && (r.run(20),r.track(TOKEN,r.m.arm_id,0,10)),"back");r.run(20);
  c.req(r.zero() && r.disarm(TOKEN,r.m.arm_id) && r.m.phase==M::OFF && r.m.referenced,"disarm at the reference");c.traj(r,0,20);}
 // Every stop in count tracking is a fault.
 for(int cause=1;cause<4;++cause){Rig r;c.req(r.to_armed(1) && r.track(TOKEN,r.m.arm_id,100,10),"setup");r.keepalive=false;
  r.run(20);
  if(cause==1){r.press();r.run(1);}
  if(cause==2)r.stop_cmd();
  if(cause==3){r.pulse=false;r.run(1);}
  static const char* why[4]={"HOST_HEARTBEAT_LOST","INPUT_OR_OTHER_AXIS_FAULT","STOP_OR_EXTERNAL_FAULT","HARDWARE_PERMISSION_LOST"};
  c.req(r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,why[cause]) && !(r.seen&(1u<<M::HELD)),"stop in count tracking was not a fault");
  c.traj(r,0,20);}
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,300) && r.arm_ok(),"setup");
  c.req(!r.track(TOKEN,r.m.arm_id,20,10),"track admitted after a count move");c.traj(r,0,1);}
 {Rig r(short_tune());c.req(held_exact(r,P5) && r.rearm_ok(),"setup");
  c.req(!r.m.track(TOKEN,r.m.arm_id,r.pos[0],20,r.now,r.good()),"track admitted at held counts");c.traj(r,peak(P5));}
 c.cbound=20;c.ckind="track_rate_cap_no_ease_by_design";}

// ---------------------------------------------------------------- stop and loss
static void stop_03(Row& c){
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;const uint64_t tp=r.now;
  c.req(!r.park(TOKEN+1,id) && !r.park(TOKEN,id+1) && r.m.phase==M::TRACKING,"park wrong token or arm_id");
  c.req(r.park(TOKEN,id) && r.m.phase==M::PARKING && r.m.park_kind==2 && is(r.m.reason,"PARKING_ON_COMMAND"),"park refused in a pose run");
  c.req(r.m.park_deadline==tp+3000000+1500000+2000000 && r.m.parked_since==0,"park deadline");
  const long before=r.accepted;r.run(500);
  c.req(r.accepted==before+50 && r.rejected==0 && r.m.phase==M::PARKING && r.m.park_kind==2,"poses in a commanded park were refused or re-engaged");
  c.req(r.stage.eng==PoseStage::RAMP_OUT && r.stage.rejoins==0,"stage left its ramp out");
  r.host_gone();c.req(r.until(M::OFF,r.tune.out_ms) && r.last==M::STOP && !r.last_hard,"commanded park needed a host");
  c.req(r.off_at==r.m.parked_since-1+M::kParkSettleUs,"did not rest 50 ms");
  c.req(r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero() && !(r.seen&kStopped),"end state");
  c.traj(r,peak(P20));}
 // Build 41 (was: a host-lost park taken over by COM:PARK): the silent host holds; COM:PARK from the hold is a
 // commanded park with its own deadline, and a returning stream does not re-engage it.
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;r.host_gone();
  r.run(400);c.req(r.holding(),"build 41: the silent host did not hold");
  r.run(500);const uint64_t tp=r.now;
  c.req(r.park(TOKEN,id) && r.m.park_kind==2 && is(r.m.reason,"PARKING_ON_COMMAND"),"park from the hold");
  c.req(r.m.park_deadline==tp+r.budget(),"park deadline from the hold");
  c.req(r.host_on(P20) && r.m.phase==M::PARKING && r.m.park_kind==2,"pose rejoined a commanded park");
  r.run(300);c.req(r.rejected==0 && r.m.phase==M::PARKING && r.stage.eng==PoseStage::RAMP_OUT,"stream re-engaged a taken-over park");
  c.req(r.until(M::OFF,r.tune.out_ms) && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced && r.zero(),"end state");
  c.req(r.stage.rejoins==0 && !(r.seen&kStopped),"rejoin, hold or fault on the way");c.traj(r,peak(P20));}}

static void stop_07(Row& c){
 {Rig r;c.req(r.to_armed(),"setup");const uint32_t id=r.m.arm_id;const Snap s(r.m);M::Inputs in;
  for(int k=0;k<4;++k){in=r.good();
   if(k==0)in.position=1;if(k==1)in.target=1;if(k==2)in.pad_count=1;if(k==3)in.span=1;
   c.req(!r.m.park(TOKEN,id,r.now,in) && s==Snap(r.m),"park admitted armed with a count off the reference");}
  const uint64_t tp=r.now;
  c.req(r.park(TOKEN,id) && r.m.phase==M::PARKING && r.m.park_kind==2 && r.m.pose_mode,"park refused armed at the reference");
  r.keepalive=false;
  c.req(r.until(M::OFF,60) && r.last==M::STOP && !r.last_hard,"park at rest did not end");
  c.req(r.off_at==r.m.parked_since-1+M::kParkSettleUs && r.off_at-tp<=52000 && r.off_at-tp>=50000,"not the 50 ms settle");
  c.req(r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero() && r.flat(0),"end state");
  c.req(!r.park(TOKEN,id) && r.m.phase==M::OFF,"park admitted while OFF");
  r.keepalive=true;c.req(r.arm_ok(),"arm after it");c.traj(r,0);}
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,300) && r.arm_ok(),"setup");
  c.req(!r.park(TOKEN,r.m.arm_id),"park admitted after a count move");c.traj(r,0,1);}
 {Rig r;c.req(r.to_armed(),"setup");r.press();r.run(1);r.release();r.run(1);c.req(r.m.phase==M::HELD,"held");const Snap s(r.m);
  c.req(!r.m.park(TOKEN,r.m.arm_id,r.now,r.good()) && s==Snap(r.m),"park admitted while HELD");
  r.m.fault("TEST");const Snap f(r.m);
  c.req(!r.m.park(TOKEN,r.m.arm_id,r.now,r.good()) && f==Snap(r.m),"park admitted in FAULT");c.traj(r,0);}}

static void stop_13(Row& c){
 // Build 41 (was: host silent 250 ms parks HOST_LOST_PARKING and ends HOST_LOST_PARKED_REFERENCE_KEPT): no lease.
 // The stage holds one period after gap_ms; at 250001 us and for a minute after it the run is still TRACKING, the
 // counts where they were, no park, no stop. The host's return cross-fades from the held counts; the end is the
 // commanded park (its settle as before), and the next arm needs no reference.
 Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;int32_t at[6];std::memcpy(at,r.pos,sizeof(at));
 r.host_gone();const uint64_t t0=r.last_pose_at;
 c.req(r.run_until([&]{return r.now==t0+250000;},260) && r.m.phase==M::TRACKING,"phase at 250000 us");
 c.req(r.stage.eng==PoseStage::HOLD && r.stage.gaps==1 && r.stage.frozen,"build 41: stage did not hold at gap_ms");
 const M::Action a=r.poke(1);
 c.req(a==M::NONE && r.holding(),"build 41: something other than the hold at 250001 us");
 const size_t from=r.log.size();r.run(60000);
 c.req(r.holding() && r.at(at) && r.flat(from) && r.m.active() && r.m.referenced,"build 41: the hold did not stand for a minute");
 c.req(r.host_on(Q12) && r.m.phase==M::TRACKING,"host return after a minute");
 r.run(r.tune.in_ms+100);c.req(r.on(Q12) && r.stage.rejoins==1 && r.stage.gaps==1,"return not cross-faded onto IK(pose)");
 r.host_gone();r.run(300);c.req(r.holding(),"second silence did not hold");
 c.req(r.park(TOKEN,id) && r.m.phase==M::PARKING && r.m.park_kind==2 && r.m.parked_since==0,"park");
 c.req(r.run_until([&]{return r.m.parked_since!=0;},r.tune.out_ms+100) && r.m.phase==M::PARKING,"park never came to rest");
 c.req(r.zero() && r.inputs().parked,"rest declared away from the reference");
 // The settle restarts on a non-zero target.
 r.run(20);r.ovr=[](M::Inputs& in){in.target=1;};
 c.req(r.run(1)==M::NONE && r.m.parked_since==0 && r.m.phase==M::PARKING,"settle not restarted");
 r.ovr=nullptr;r.run(1);const uint64_t since=r.m.parked_since;c.req(since==r.now+1,"settle restart");
 r.run(49);c.req(r.m.phase==M::PARKING,"ended before 50 ms at rest");
 c.req(r.run(1)==M::STOP && r.m.phase==M::OFF && r.now==since-1+M::kParkSettleUs,"did not end at 50 ms at rest");
 c.req(r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && !r.last_hard && !(r.seen&kStopped),"end state");
 r.keepalive=true;c.req(r.arm_ok() && r.m.arm_id!=id,"arm after the park needed a reference");
 c.req(r.host_on(P20),"pose");r.run(r.tune.in_ms+50);c.req(r.on(P20),"next run");
 c.traj(r,peak(P20)+peak(Q12));}

static void stop_16(Row& c){
 // kind: 1 (build 41: was host lost) COM:PARK after the silent host held the run, 2 COM:PARK. in/out as tuned.
 struct Case {int kind,in_ms,out_ms;uint64_t budget;} cases[]={
  {1,3000,3000,6500000},{2,3000,3000,6500000},{1,1000,2000,4500000},{2,1000,2000,4500000},{2,20000,20000,32000000}};
 for(const Case& k:cases){PoseTune t;t.in_ms=k.in_ms;t.out_ms=k.out_ms;Rig r;
  c.req(r.set_tune(t) && r.m.in_ms==uint32_t(k.in_ms) && r.m.out_ms==uint32_t(k.out_ms),"tune");
  if(k.in_ms==20000){
   // Only the deadline: the 20 s ease in is not run.
   c.req(r.to_armed(),"setup");c.req(r.park(TOKEN,r.m.arm_id) && r.m.park_deadline==r.now+k.budget,"deadline at the longest ramp times");
   c.traj(r,0);continue;}
  c.req(running(r,P5),"setup");r.stuck=true;uint64_t tp=0;
  if(k.kind==1){r.host_gone();r.run(400);c.req(r.holding(),"build 41: hold before the park");tp=r.now;c.req(r.park(TOKEN,r.m.arm_id),"park");}
  else {tp=r.now;c.req(r.park(TOKEN,r.m.arm_id),"park");r.host_gone();}
  c.req(r.m.park_kind==2 && r.m.park_deadline==tp+k.budget,"deadline is not out + in/2 + 2 s");
  const uint64_t d=r.m.park_deadline;
  c.req(r.run_until([&]{return r.now==d;},int(k.budget/1000)+10) && r.m.phase==M::PARKING && r.last==M::NONE,"stopped at or before the deadline");
  c.req(r.inputs().parked && !r.zero(),"setup: stage home, arms not");
  const M::Action a=r.poke(1);
  c.req(a==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"PARK_TIMEOUT"),"park timeout was not HELD with the reference");
  c.req(r.m.park_kind==0 && r.inputs().exact,"held bookkeeping");c.traj(r,peak(P5));}
 // The model caps the ramp times it is given at 20 s each.
 {Rig r;r.m.in_ms=60000;r.m.out_ms=60000;c.req(r.to_armed(),"setup");
  c.req(r.park(TOKEN,r.m.arm_id) && r.m.park_deadline==r.now+32000000,"deadline not capped");c.traj(r,0);}
 // Power lost in the tick of the timeout: fault, reference dropped.
 for(int consistent=0;consistent<2;++consistent){Rig r(short_tune());c.req(running(r,P5),"setup");r.stuck=true;r.host_gone();
  c.req(r.park(TOKEN,r.m.arm_id),"park");const uint64_t d=r.m.park_deadline;   // build 41: commanded (was host-lost)
  c.req(r.run_until([&]{return r.now==d;},4000),"deadline");
  if(consistent)r.power=false; else r.ovr=[](M::Inputs& in){in.power_ok=false;};
  const M::Action a=r.poke(1);
  c.req(a==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && !r.m.away,"timeout without power kept the reference");
  // With healthy derived from power, as the firmware does, the health check answers first.
  c.req(is(r.m.reason,consistent?"INPUT_OR_OTHER_AXIS_FAULT":"PARK_TIMEOUT"),"timeout fault reason");c.traj(r,peak(P5));}}

static void stop_24(Row& c){
 // Build 41 (was: host lost armed at the reference disarms HOST_LOST_DISARMED_REFERENCE_KEPT, and armed after a
 // count move faults HOST_HEARTBEAT_LOST): no lease. Both stay ARMED with the host silent; the disarm by command ends
 // them with the reference kept, and the immediate stops still stop at once.
 {Rig r;c.req(r.to_armed(),"setup");r.keepalive=false;c.req(r.keep(TOKEN,r.m.arm_id),"keep");
  r.run(5000);c.req(r.m.phase==M::ARMED && r.stops==0 && r.m.referenced && !r.m.away,"build 41: armed at the reference ended in silence");
  c.req(r.zero() && r.flat(0) && !(r.seen&kStopped),"moved, held or faulted");
  c.req(r.disarm(TOKEN,r.m.arm_id) && r.m.phase==M::OFF && r.m.referenced && is(r.m.reason,"DISARMED_REFERENCE_KEPT"),"disarm after the silence");c.traj(r,0);}
 {Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,300) && r.arm_ok(),"setup");
  r.keepalive=false;c.req(r.keep(TOKEN,r.m.arm_id),"keep");const int s0=r.stops;r.run(5000);
  c.req(r.m.phase==M::ARMED,"build 41: armed after a count move left ARMED in silence");
  c.req(r.stops==s0 && r.m.referenced && r.pos[0]==10,"build 41: armed after a count move stopped in silence");
  c.req(r.flat(r.log.size()-4000),"build 41: armed after a count move moved in silence");
  c.req(r.stop_cmd()==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,"STOP_OR_EXTERNAL_FAULT"),"COM:STOP after the silence is still a fault at once");
  c.req(r.pos[0]==10 && !r.arm(TOKEN),"counts or arm after the fault");c.traj(r,0,1);}}

static void stop_26(Row& c){
 // Build 41 (was: cause 0, host loss, faults HOST_HEARTBEAT_LOST in every arming step, a move and count tracking):
 // no lease. Cause 0 now: the arming steps go on to ARMED with no COM:KEEP (readbacks live), the move completes, count
 // tracking rests at its target; none of them stops. Causes 1 (E-stop) and 2 (COM:STOP) are faults at once as before.
 for(int mode=0;mode<5;++mode){Rig r;r.keepalive=false;
  c.req(r.reference(TOKEN,1),"reference");
  if(mode<3){c.req(r.arm(TOKEN),"arm");
   const M::Phase want=M::Phase(M::TORQUE_WAIT+mode);
   c.req(r.m.phase==want || r.run_until([&]{return r.m.phase==want;},400),"setup phase");
   c.req(r.until(M::ARMED,400) && r.stops==0,"build 41: an arming step with no KEEP did not arm");
   r.run(3000);c.req(r.m.phase==M::ARMED && r.stops==0 && r.m.referenced && r.zero() && r.flat(0),"build 41: ARMED did not stand with no KEEP");
   c.traj(r,0);continue;}
  if(mode==3){c.req(r.arm(TOKEN) && r.until(M::ARMED,400) && r.move(TOKEN,r.m.arm_id,50),"move");
   c.req(r.until(M::OFF,2000) && is(r.m.reason,"MOVE_DONE_DISARMED") && r.pos[0]==50 && r.m.referenced,"build 41: the move with no KEEP did not complete");
   c.traj(r,0,1);continue;}
  c.req(r.arm(TOKEN) && r.until(M::ARMED,400) && r.track(TOKEN,r.m.arm_id,100,10),"track");r.run(20);
  const size_t from=r.log.size();r.run(3000);
  c.req(r.m.phase==M::TRACKING && r.pos[0]==100 && r.flat(from) && r.stops==0,"build 41: count tracking with no KEEP did not rest at its target");
  c.traj(r,0,20);}
 static const char* why[3]={"","INPUT_OR_OTHER_AXIS_FAULT","STOP_OR_EXTERNAL_FAULT"};
 for(int mode=0;mode<5;++mode)for(int cause=1;cause<3;++cause){Rig r;r.keepalive=false;
  c.req(r.reference(TOKEN,1),"reference");
  if(mode==0){r.torque_dead=true;c.req(r.arm(TOKEN),"arm");r.run(1);}
  if(mode==1){c.req(r.arm(TOKEN),"arm");r.run(1);}
  if(mode==2){r.pulse_dead=true;c.req(r.arm(TOKEN),"arm");r.run(60);c.req(r.keep(TOKEN,r.m.arm_id),"keep");
   c.req(r.until(M::PULSE_WAIT,300),"pulse wait");}
  if(mode==3){c.req(r.arm_ok() && r.move(TOKEN,r.m.arm_id,50),"move");r.run(100);r.keepalive=false;}
  if(mode==4){c.req(r.arm_ok() && r.track(TOKEN,r.m.arm_id,100,10),"track");r.keepalive=false;r.run(20);}
  const M::Phase want=mode<3?M::Phase(M::TORQUE_WAIT+mode):mode==3?M::MOVING:M::TRACKING;
  c.req(r.m.phase==want,"setup phase");
  if(cause==1){r.press();c.req(r.run(1)==M::STOP,"E-stop");}
  if(cause==2)c.req(r.stop_cmd()==M::STOP,"COM:STOP");
  c.req(r.m.phase==M::FAULT && !r.m.referenced && !r.m.away,"not a fault, or the reference was kept");
  c.req(is(r.m.reason,why[cause]),"fault reason");
  c.req(!(r.seen&(1u<<M::HELD)) && !(r.seen&(1u<<M::PARKING)),"held or parked on the way");
  c.req(r.at(r.stop_pos),"stop counts not latched");
  const size_t from=r.log.size();r.release();r.run(100);
  c.req(r.flat(from) && !r.arm(TOKEN) && !r.rearm(TOKEN),"moved or armed after the fault");
  c.traj(r,0,mode==4?20:1);}
}

static void stop_30(Row& c){
 // cause: 0 E-stop, 1 pulse readback lost, 2 COM:STOP. with: 0 nothing else, 1 torque lost,
 // 2 alarm, 3 power lost, 4 board I/O bad, 5 an axis outside the mask off zero.
 for(int cause=0;cause<3;++cause)for(int with=0;with<6;++with){
  const bool def=with==0;Rig r(def?PoseTune{}:short_tune());const float* p=def?P20:P5;
  c.req(running(r,p),"setup");int32_t at[6];std::memcpy(at,r.pos,sizeof(at));
  if(with==1)r.torque=false;if(with==2)r.alarm=true;if(with==3)r.power=false;if(with==4)r.io=false;
  if(with==5)r.ovr=[](M::Inputs& in){in.other_axes_zero=false;};
  M::Action a=M::NONE;
  if(cause==0){r.press();a=r.run(1);}
  if(cause==1){r.pulse=false;a=r.run(1);}
  if(cause==2)a=r.stop_cmd();
  r.host_gone();c.req(a==M::STOP && r.last_hard,"no hard stop");
  if(with==0){
   static const char* why[3]={"ESTOP_HELD","PULSE_LOST_HELD","STOP_OR_EXTERNAL_HELD"};
   c.req(r.m.phase==M::HELD && r.m.referenced && r.m.away && !r.m.active() && is(r.m.reason,why[cause]),"not HELD with the reference");
   c.req(r.at(at) && r.at(r.stop_pos) && r.inputs().exact,"held counts");
  } else {
   const char* why=cause==2?"STOP_OR_EXTERNAL_FAULT":cause==1 && with==1?"HARDWARE_PERMISSION_LOST":"INPUT_OR_OTHER_AXIS_FAULT";
   c.req(r.m.phase==M::FAULT && !r.m.referenced && !r.m.away,"reference kept without torque, power, I/O or with an alarm");
   c.req(is(r.m.reason,why),"fault reason");}
  const size_t from=r.log.size();r.run(200);c.req(r.flat(from),"moved after the stop");
  c.traj(r,peak(p));}
 // hold() itself with an axis outside the mask off zero.
 {Rig r(short_tune());c.req(running(r,P5),"setup");M::Inputs in=r.inputs();in.other_axes_zero=false;
  c.req(r.m.hold("TEST",in)==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,"TEST"),"hold with other axes off zero");
  r.host_gone();r.stopped(true);c.traj(r,peak(P5));}}

static void stop_33(Row& c){
 // park: 0 (build 41: was host lost, kind 1) COM:PARK after the silent host held the run, 1 COM:PARK in a pose run,
 // 2 COM:PARK armed at held counts (all kind 2).
 for(int park=0;park<3;++park)for(int cause=0;cause<16;++cause){
  const bool def=park==0 && (cause==9 || cause==13);
  Rig r(def?PoseTune{}:short_tune());const float* p=def?P20:P5;
  if(park==2){c.req(held_exact(r,p) && r.rearm_ok(),"setup");c.req(r.park(TOKEN,r.m.arm_id),"park");r.host_gone();}
  else {c.req(running(r,p),"setup");
   if(park==0){r.host_gone();r.run(300);c.req(r.holding(),"build 41: hold before the park");c.req(r.park(TOKEN,r.m.arm_id),"park");}
   else {c.req(r.park(TOKEN,r.m.arm_id),"park");r.host_gone();}}
  c.req(r.m.phase==M::PARKING && r.m.park_kind==2,"park kind");
  if(cause==11)r.stall();
  r.run(r.tune.out_ms/3);c.req(r.m.phase==M::PARKING && !r.zero(),"setup: in the middle of the ramp out");
  bool held=false;const char* why="INPUT_OR_OTHER_AXIS_FAULT";M::Action a=M::NONE;bool by_tick=true;
  if(cause==0)r.alarm=true;
  if(cause==1){r.torque=false;why="HARDWARE_PERMISSION_LOST";}
  if(cause==2)r.ovr=[](M::Inputs& in){in.other_axes_zero=false;};
  if(cause==3){r.ovr=[](M::Inputs& in){in.pad_error=M::kTrackPadTolerance;};
   c.req(r.run(1)==M::NONE && r.m.phase==M::PARKING,"pad error at the tolerance stopped a park");
   r.ovr=[](M::Inputs& in){in.pad_error=M::kTrackPadTolerance+1;};why="TRACK_PAD_MISMATCH";}
  if(cause==4){r.ovr=[](M::Inputs& in){in.span=M::kTrackWindow+1;};why="TRACK_WINDOW_EXCEEDED";}
  if(cause==5){r.press();r.alarm=true;}
  if(cause==6){r.press();r.power=false;}
  if(cause==7){r.press();r.io=false;}
  if(cause==8){r.press();r.torque=false;}
  if(cause==9){r.press();held=true;why="ESTOP_HELD";}
  if(cause==10){r.pulse=false;held=true;why="PULSE_LOST_HELD";}
  if(cause==11){const uint64_t d=r.m.park_deadline;
   c.req(r.run_until([&]{return r.now==d;},4000) && r.m.phase==M::PARKING,"deadline");
   a=r.poke(1);by_tick=false;held=true;why="PARK_TIMEOUT";}
  if(cause==12){r.ovr=[](M::Inputs& in){if(in.parked)in.pad_count=1;};
   c.req(r.until(M::FAULT,r.tune.out_ms+100),"pad residue at rest");a=r.last;by_tick=false;why="PARK_PAD_RESIDUAL";
   c.req(r.zero(),"setup: at rest on the reference");}
  if(cause==13){a=r.stop_cmd();by_tick=false;held=true;why="STOP_OR_EXTERNAL_HELD";}
  if(cause==14){r.torque=false;a=r.stop_cmd();by_tick=false;why="STOP_OR_EXTERNAL_FAULT";}
  if(cause==15){r.power=false;a=r.stop_cmd();by_tick=false;why="STOP_OR_EXTERNAL_FAULT";}
  if(by_tick)a=r.run(1);
  c.req(a==M::STOP,"cause did not stop the park");
  if(held)c.req(r.m.phase==M::HELD && r.m.referenced && r.m.away && !r.m.active() && r.m.park_kind==0,"park stop was not HELD with the reference");
  else c.req(r.m.phase==M::FAULT && !r.m.referenced && !r.m.away,"park fault kept the reference");
  c.req(is(r.m.reason,why),"reason");
  c.req(r.at(r.stop_pos),"stop counts not latched");
  const size_t from=r.log.size();r.run(200);c.req(r.flat(from),"moved after the stop");
  c.traj(r,peak(p));}}

static void stop_36(Row& c){
 // cause: 0 E-stop, 1 COM:STOP. where: 0 armed at the reference, 1 armed at held counts.
 for(int cause=0;cause<2;++cause)for(int where=0;where<2;++where){
  Rig r(cause==0?PoseTune{}:short_tune());const float* p=cause==0?P20:P5;
  if(where==0)c.req(r.to_armed(),"setup"); else c.req(held_exact(r,p) && r.rearm_ok(),"setup");
  int32_t at[6];std::memcpy(at,r.pos,sizeof(at));const uint32_t id=r.m.arm_id;const size_t from=r.log.size();
  M::Action a=M::NONE;
  if(cause==0){r.press();a=r.run(1);r.release();} else a=r.stop_cmd();
  c.req(a==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away,"not HELD with the reference");
  c.req(is(r.m.reason,cause==0?"ESTOP_HELD":"STOP_OR_EXTERNAL_HELD"),"reason");
  c.req(r.at(at) && r.at(r.stop_pos) && r.inputs().exact,"held counts moved or in doubt");
  r.run(50);c.req(r.m.phase==M::HELD && r.flat(from),"held state");
  c.req(!r.arm(TOKEN) && r.m.phase==M::HELD,"arm admitted while held");
  if(where==0 && cause==1){
   // A new reference is the other way on.
   c.req(r.reference(TOKEN) && r.m.phase==M::OFF && !r.m.away && r.arm_ok(),"reference from held");c.traj(r,0);continue;}
  c.req(r.rearm_ok() && r.m.arm_id!=id && r.m.away && is(r.m.reason,"ARMED_AT_HELD_COUNTS") && r.at(at),"rearm");
  if(cause==0){
   c.req(r.host_on(Q12) && r.m.phase==M::TRACKING,"pose after the re-arm");r.run(1);c.req(r.at(at),"first period moved");
   r.run(r.tune.in_ms+50);c.req(r.on(Q12),"not on IK(pose)");c.traj(r,(where?peak(p):0)+peak(Q12));
  } else {
   c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,r.tune.out_ms+200),"park after the re-arm");
   c.req(r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero(),"park end state");c.traj(r,peak(p));}}
 // Armed after a count move: a fault.
 for(int cause=0;cause<2;++cause){Rig r;c.req(r.to_armed(1) && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,300) && r.arm_ok(),"setup");
  M::Action a=M::NONE;
  if(cause==0){r.press();a=r.run(1);} else a=r.stop_cmd();
  c.req(a==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,cause==0?"INPUT_OR_OTHER_AXIS_FAULT":"STOP_OR_EXTERNAL_FAULT"),
        "stop armed after a count move was not a fault");c.traj(r,0,1);}}

static void stop_40(Row& c){
 // cause: 0 torque, 1 power (field or 5 V: one model input), 2 board I/O, 3 alarm, 4 a count
 // changed, 5 a target changed, 6 an axis outside the mask off zero, 7 none: reference by hand.
 for(int cause=0;cause<8;++cause){const bool def=cause==4;Rig r(def?PoseTune{}:short_tune());const float* p=def?P20:P5;
  c.req(running(r,p),"setup");int32_t at[6];std::memcpy(at,r.pos,sizeof(at));
  r.press();c.req(r.run(1)==M::STOP && r.m.phase==M::HELD,"held");r.host_gone();const size_t from=r.log.size();
  r.run(60000);c.req(r.m.phase==M::HELD && r.last==M::NONE && r.m.referenced,"HELD needed a heartbeat");
  r.release();c.req(r.run(1)==M::NONE && r.m.phase==M::HELD && r.m.away,"E-stop release changed the state");
  c.req(r.flat(from) && r.at(at),"moved while held");
  if(cause==7){
   c.req(r.reference(TOKEN) && r.m.phase==M::OFF && !r.m.away && r.m.referenced && r.zero(),"reference by hand from HELD");
   r.keepalive=true;c.req(r.arm_ok(),"arm after it");c.traj(r,peak(p));continue;}
  if(cause==0)r.torque=false;if(cause==1)r.power=false;if(cause==2)r.io=false;if(cause==3)r.alarm=true;
  if(cause==4)r.nudge(4,-1);
  if(cause==5)r.ovr=[](M::Inputs& in){in.moved=true;};
  if(cause==6)r.ovr=[](M::Inputs& in){in.other_axes_zero=false;};
  c.req(r.run(1)==M::STOP && r.m.phase==M::FAULT && !r.m.referenced && !r.m.away && is(r.m.reason,"HELD_REFERENCE_LOST"),
        "held state outlived a lost guarantee");
  r.torque=r.power=r.io=true;r.alarm=false;r.ovr=nullptr;r.run(5);
  c.req(!r.rearm(TOKEN) && !r.arm(TOKEN) && r.m.phase==M::FAULT,"rearm or arm after the held reference was lost");
  c.traj(r,peak(p));}}

static void stop_42(Row& c){
 auto same=[&](Rig& r,const char* text){
  const Snap s(r.m);const int stops=r.stops;const size_t from=r.log.size();
  c.req(r.stop_cmd()==M::NONE && s==Snap(r.m) && r.stops==stops,text);
  r.run(20);c.req(s==Snap(r.m) && r.flat(from),text);};
 {Rig r;same(r,"COM:STOP at boot changed something");
  c.req(r.reference(TOKEN),"reference");same(r,"COM:STOP while OFF with a reference changed something");
  c.req(r.m.referenced && r.arm_ok(),"reference lost or arm refused after an idle stop");c.traj(r,0);}
 {Rig r;c.req(running(r,P20),"setup");c.req(r.park(TOKEN,r.m.arm_id),"park");r.host_gone();
  c.req(r.until(M::OFF,r.tune.out_ms+200),"park end");same(r,"COM:STOP while OFF after a park changed something");
  c.req(r.m.referenced && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"reference or reason");c.traj(r,peak(P20));}
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");same(r,"COM:STOP while HELD changed something");
  c.req(r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"ESTOP_HELD"),"held state");
  c.req(r.rearm_ok(),"rearm after a stop while held");c.traj(r,peak(P5));}
 {Rig r(short_tune());c.req(running(r,P5),"setup");r.torque=false;r.run(1);r.host_gone();c.req(r.m.phase==M::FAULT,"fault");
  same(r,"COM:STOP while FAULT changed something");c.req(is(r.m.reason,"HARDWARE_PERMISSION_LOST") && !r.m.referenced,"fault state");
  c.traj(r,peak(P5));}}

static void stop_46(Row& c){
 // how the run ended: 0 COM:PARK, 1 (build 41: was host-lost park) COM:PARK after the silent host held the run,
 // 2 disarm, 3 (build 41: was host lost while armed) COM:DISARM after 2 s armed with the host silent.
 // cause: 0 power, 1 alarm, 2 board I/O, 3 torque dropped, 4 E-stop alone, 5 all four at once.
 static const char* why[6]={"REFERENCE_LOST_POWER","REFERENCE_LOST_ALARM","REFERENCE_LOST_IO","REFERENCE_LOST_TORQUE_DROPPED",nullptr,"REFERENCE_LOST_POWER"};
 for(int end=0;end<4;++end)for(int cause=0;cause<6;++cause){
  const bool def=end==0 && cause==3;Rig r(def?PoseTune{}:short_tune());const float* p=def?P20:P5;
  if(end<2){c.req(running(r,p),"setup");
   if(end==0)c.req(r.park(TOKEN,r.m.arm_id),"park");
   r.host_gone();
   if(end==1){r.run(400);c.req(r.holding(),"build 41: hold before the park");c.req(r.park(TOKEN,r.m.arm_id),"park from the hold");}
   c.req(r.until(M::OFF,r.tune.out_ms+600),"park end");}
  if(end==2){c.req(r.to_armed() && r.disarm(TOKEN,r.m.arm_id),"disarm");}
  if(end==3){c.req(r.to_armed(),"setup");r.keepalive=false;r.run(2000);c.req(r.m.phase==M::ARMED && r.stops==0,"build 41: armed ended in silence");
   c.req(r.disarm(TOKEN,r.m.arm_id),"disarm after the silence");}
  r.keepalive=false;r.run(10);
  c.req(r.m.phase==M::OFF && r.m.referenced && r.m.torque_seen && r.zero(),"setup: idle with the reference and torque seen");
  const int stops=r.stops;const char* reason=r.m.reason;const size_t from=r.log.size();
  if(cause==0 || cause==5)r.power=false;if(cause==1 || cause==5)r.alarm=true;if(cause==2 || cause==5)r.io=false;
  if(cause==3 || cause==5)r.torque=false;if(cause==4)r.press();
  const M::Action a=r.run(1);
  c.req(a==M::NONE && r.stops==stops && r.m.phase==M::OFF,"idle reference check stopped or changed the phase");
  if(cause==4){
   c.req(r.m.referenced && r.m.reason==reason,"E-stop alone dropped an idle reference");
   r.release();r.run(1);r.keepalive=true;c.req(r.arm_ok(),"arm after the E-stop");
  } else {
   c.req(!r.m.referenced && is(r.m.reason,why[cause]) && !r.m.torque_seen,"idle reference outlived the cause");
   r.power=r.io=r.torque=true;r.alarm=false;r.run(5);
   c.req(!r.m.referenced && is(r.m.reason,why[cause]) && !r.arm(TOKEN),"a dropped reference came back with the inputs");
   c.req(r.reference(TOKEN) && r.arm_ok(),"new reference");}
  c.req(r.flat(from),"moved");c.traj(r,end<2?peak(p):0);}}

// ---------------------------------------------------------------- return and rejoin
static void rejoin_18(Row& c){
 // Build 41 (was: the host returns at 10, 50 and 90 % of a host-lost park's ramp out): there is no host-lost park.
 // The host returns after 150 ms, 1 s and 5 s of silence (held, the counts standing) with a pose that is not the
 // held one: no snap, the run is never stopped, the stage cross-fades from the held counts onto IK(pose). A later
 // loss holds again (no park, no deadline); the commanded park ends the run.
 for(int k=0;k<4;++k){const bool def=k<3;Rig r(def?PoseTune{}:short_tune());
  const float* p=def?P20:P5;const float* q=def?Q12:Q3;const int quiet=k==0?150:k==1?1000:k==2?5000:1000;
  c.req(running(r,p),"setup");const uint32_t id=r.m.arm_id;r.host_gone();
  r.run(quiet);c.req(r.holding(),"build 41: not holding in the silence");
  int32_t at[6];std::memcpy(at,r.pos,sizeof(at));c.req(r.on(p) || r.stage.eng==PoseStage::HOLD,"setup: held");
  const int32_t sb=int32_t(std::ceil(2.0*(peak(p)+peak(q))/std::min(r.tune.in_ms,r.tune.out_ms)*1.5))+2;
  c.req(r.host_on(q) && r.m.phase==M::TRACKING && r.m.park_kind==0 && is(r.m.reason,"TRACKING_POSE_IK"),"host return was not taken");
  c.req(r.m.arm_id==id && r.m.referenced && r.m.pose_mode && r.stops==0,"the return changed the arm, the reference or stopped");
  r.run(1);
  bool near=true;for(int i=0;i<6;++i)if(std::abs(r.pos[i]-at[i])>sb)near=false;
  c.req(near,"NO SNAP: first period after the return left the held counts");
  r.keepalive=false;r.run(r.tune.in_ms+200);
  c.req(r.on(q) && r.stage.rejoins==1 && r.stage.gaps==1 && r.stage.jumps==0,"not cross-faded onto IK(pose)");
  c.req(r.m.phase==M::TRACKING && r.rejected==0 && !(r.seen&kStopped),"run after the rejoin");
  r.host_gone();r.run(r.tune.out_ms+3000);
  c.req(r.holding() && r.on(q)==false && r.stage.gaps==2 && r.m.arm_id==id && r.m.parked_since==0,"build 41: second loss did not hold");
  c.req(r.park(TOKEN,id) && r.until(M::OFF,r.tune.out_ms+100) && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced && r.zero(),"park end");
  c.traj(r,peak(p)+peak(q));}}

// A park that a rejected or lease-only message must not disturb: same end, same counts, same
// instant as the park nothing was sent to.
struct Undisturbed {
 Rig ctl,r;uint32_t id=0;
 bool setup(){
  if(!running(ctl,P20) || !running(r,P20))return false;
  // Build 41: the park is the commanded one (there is no host-lost park), the host silent after it.
  id=r.m.arm_id;
  if(!ctl.park(TOKEN,ctl.m.arm_id) || !r.park(TOKEN,id))return false;
  ctl.host_gone();r.host_gone();
  return ctl.m.phase==M::PARKING && r.m.phase==M::PARKING && ctl.now==r.now && r.m.park_kind==2;}
 bool same() const {return r.log==ctl.log && r.off_at==ctl.off_at && r.m.phase==ctl.m.phase && r.m.reason==ctl.m.reason &&
  r.m.referenced==ctl.m.referenced && r.m.park_deadline==ctl.m.park_deadline;}
};
static void rejected_in_park(Row& c,int kind){
 Undisturbed u;c.req(u.setup(),"setup");Rig& r=u.r;const Snap s(r.m);
 // kind: 0 wrong arm_id, 1 wrong token, 2 interval out of range, 3 COM:KEEP only.
 for(int i=0;i<3200;++i){
  u.ctl.step();r.step();
  if(i%10==0 && r.m.phase==M::PARKING){
   if(kind==0)c.req(!r.pose(TOKEN,u.id+1,Q12) && !r.pose(TOKEN,u.id-1,Q12),"pose with a wrong arm_id admitted in a park");
   if(kind==1)c.req(!r.pose(TOKEN+1,u.id,Q12),"pose with a wrong token admitted in a park");
   if(kind==2)c.req(!r.pose(TOKEN,u.id,Q12,4) && !r.pose(TOKEN,u.id,Q12,101),"pose with an interval out of range admitted in a park");
   if(kind==3)c.req(r.keep(TOKEN,u.id),"keep refused in a park");
   if(i==500){Snap n(r.m);n.track_goal=s.track_goal;c.req(s==n,"park bookkeeping changed");}
   c.req(r.m.phase==M::PARKING && r.m.park_kind==2 && r.m.park_deadline==s.deadline && r.m.referenced,"park state changed");}}
 c.req(r.m.phase==M::OFF && r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero(),"park did not complete");
 c.req(u.same() && r.stage.rejoins==0,"the park did not run as if nothing had arrived");
 c.req(!(r.seen&kStopped) && r.stops==1,"hold or fault");
 c.traj(r,peak(P20));}
// Build 41: the same messages in the hold of a silent host: the hold stands exactly as the hold nothing was sent to.
static void rejected_in_hold(Row& c,int kind){
 Rig ctl,r;c.req(running(ctl,P20) && running(r,P20),"setup");const uint32_t id=r.m.arm_id;ctl.host_gone();r.host_gone();
 for(int i=0;i<3000;++i){
  ctl.step();r.step();
  if(i%10==0 && i>150){
   if(kind==0)c.req(!r.pose(TOKEN,id+1,Q12) && !r.pose(TOKEN,id-1,Q12),"pose with a wrong arm_id admitted in a hold");
   if(kind==1)c.req(!r.pose(TOKEN+1,id,Q12),"pose with a wrong token admitted in a hold");
   if(kind==2)c.req(!r.pose(TOKEN,id,Q12,4) && !r.pose(TOKEN,id,Q12,101),"pose with an interval out of range admitted in a hold");
   if(kind==3)c.req(r.keep(TOKEN,id),"keep refused in a hold");}}
 c.req(r.holding() && ctl.holding() && r.log==ctl.log && r.stage.rejoins==0 && r.stage.gaps==1,"the hold did not stand as if nothing had arrived");
 c.req(r.park(TOKEN,id) && r.until(M::OFF,r.tune.out_ms+200) && is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.zero(),"park after the hold");
 c.traj(r,peak(P20));}
static void rejoin_19(Row& c){
 rejected_in_park(c,0);rejected_in_hold(c,0);
 // The same in a park that cannot finish: the timeout comes at the same instant.
 Rig r(short_tune());c.req(running(r,P5),"setup");const uint32_t id=r.m.arm_id;r.stuck=true;r.host_gone();
 c.req(r.park(TOKEN,id),"park");const uint64_t d=r.m.park_deadline;   // build 41: commanded (was host-lost)
 c.req(r.run_until([&]{if(r.now%10000==0)r.pose(TOKEN,id+1,Q3);return r.now==d;},4000) && r.m.phase==M::PARKING && r.m.park_deadline==d,"deadline moved");
 c.req(r.poke(1)==M::STOP && r.m.phase==M::HELD && is(r.m.reason,"PARK_TIMEOUT") && r.m.referenced,"park timeout after wrong-id poses");
 c.traj(r,peak(P5));}
static void rejoin_20(Row& c){rejected_in_park(c,1);rejected_in_park(c,2);rejected_in_hold(c,1);rejected_in_hold(c,2);}
static void rejoin_21(Row& c){rejected_in_park(c,3);rejected_in_hold(c,3);}

static void rejoin_22(Row& c){
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;c.req(r.park(TOKEN,id),"park");const Snap s(r.m);
  r.run(300);c.req(!r.pose(TOKEN,id+1,P20) && !r.pose(TOKEN+1,id,P20),"wrong-id pose admitted in a commanded park");
  c.req(r.m.phase==M::PARKING && r.m.park_kind==2 && r.m.park_deadline==s.deadline,"commanded park state");
  // The stream stays up to the end and never re-engages.
  c.req(r.until(M::OFF,r.tune.out_ms) && r.rejected==0,"park end with the stream alive");
  c.req(is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced && r.zero() && r.stage.rejoins==0 && !(r.seen&kStopped),"end state");
  const long n=r.accepted;r.run(100);c.req(r.accepted==n && r.rejected==10 && r.m.phase==M::OFF && r.flat(r.halts.back()),"poses after the park");
  c.traj(r,peak(P20));}
 // Build 41 (was: COM:PARK takes over a host-lost park): COM:PARK from the hold of a silent host.
 {Rig r(short_tune());c.req(running(r,P5),"setup");const uint32_t id=r.m.arm_id;r.host_gone();r.run(300);c.req(r.holding(),"build 41: hold");
  r.run(100);c.req(r.park(TOKEN,id) && r.m.park_kind==2,"park from the hold");
  c.req(r.host_on(Q3) && r.m.phase==M::PARKING && r.m.park_kind==2,"pose rejoined a taken-over park");
  c.req(r.until(M::OFF,600) && r.rejected==0 && r.stage.rejoins==0,"end with the stream alive");
  c.req(is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced && r.zero(),"end state");c.traj(r,peak(P5)+peak(Q3));}}

static void rejoin_23(Row& c){
 // Build 41 (was: a host return inside the settle window of a host-lost park rejoins): the park is the commanded
 // one, which a returning stream never re-engages: a pose inside the settle window is taken and changes nothing,
 // the park ends at 50 ms at rest as if nothing had arrived.
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;c.req(r.park(TOKEN,id),"park");r.host_gone();
  c.req(r.run_until([&]{return r.m.parked_since!=0;},r.tune.out_ms+400) && r.m.phase==M::PARKING,"at rest");
  const uint64_t t0=r.m.parked_since-1;
  r.run(25);c.req(r.m.phase==M::PARKING && r.zero() && r.stage.eng==PoseStage::PARKED && r.stops==0,"inside the settle window");
  c.req(r.host_on(Q12) && r.m.phase==M::PARKING && r.m.park_kind==2 && r.stops==0 && r.m.arm_id==id && r.m.referenced,"return in the settle window");
  r.run(1);c.req(r.zero(),"first period after the return moved");
  c.req(r.until(M::OFF,60) && r.now==t0+M::kParkSettleUs && r.zero() && r.stage.rejoins==0 && !(r.seen&kStopped),"the settle did not end the park after the return");
  c.req(is(r.m.reason,"PARKED_REFERENCE_KEPT") && r.m.referenced,"end");
  c.traj(r,peak(P20));}
 // One tick after it.
 {Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;c.req(r.park(TOKEN,id),"park");r.host_gone();
  c.req(r.run_until([&]{return r.m.parked_since!=0;},r.tune.out_ms+400),"at rest");const uint64_t t0=r.m.parked_since-1;
  r.run(49);c.req(r.now==t0+49000 && r.m.phase==M::PARKING,"49 ms");
  c.req(r.poke(999)==M::NONE && r.m.phase==M::PARKING,"ended before 50 ms");
  c.req(r.run(1)==M::STOP && r.m.phase==M::OFF && r.now==t0+50000 && !r.last_hard,"did not end at 50 ms");
  const Snap s(r.m);
  c.req(!r.pose(TOKEN,id,Q12) && !r.keep(TOKEN,id) && s==Snap(r.m),"pose or keep admitted after the park ended");
  const long n=r.accepted;r.s_id=id;r.streaming=true;r.stream_t0=r.now;std::memcpy(r.host_pose,Q12,sizeof(Q12));r.run(200);
  c.req(r.accepted==n && r.m.phase==M::OFF && r.zero() && r.flat(r.halts.back()),"late poses moved something");
  c.traj(r,peak(P20));}}

static void rejoin_24(Row& c){
 // Build 41 (was: after a host-lost park): after the commanded park that ended a held run.
 Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;r.host_gone();r.run(300);c.req(r.holding(),"build 41: hold");
 c.req(r.park(TOKEN,id),"park");
 c.req(r.until(M::OFF,r.tune.out_ms+600) && r.m.referenced && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"park end");
 const Snap s(r.m);const size_t from=r.log.size();
 c.req(!r.pose(TOKEN,id,Q12) && !r.keep(TOKEN,id) && !r.park(TOKEN,id) && s==Snap(r.m),"old-id command admitted while OFF");
 r.run(50);c.req(r.flat(from) && !r.pose_on,"old-id pose moved something");
 r.keepalive=true;c.req(r.arm(TOKEN) && r.m.arm_id!=id && r.m.referenced,"arm needed a new reference");
 c.req(r.until(M::ARMED,400),"arm sequence");const Snap a(r.m);
 c.req(!r.pose(TOKEN,id,Q12) && !r.keep(TOKEN,id) && a==Snap(r.m),"old-id pose admitted after the new arm");
 c.req(r.host_on(Q12) && r.m.phase==M::TRACKING && r.m.pose_mode && is(r.m.reason,"TRACKING_POSE_IK"),"first pose of the new run");
 r.run(1);c.req(r.zero(),"first period moved");
 r.run(r.tune.in_ms+50);c.req(r.on(Q12) && r.stage.rejoins==0,"new run not eased in onto IK(pose)");
 c.traj(r,std::max(peak(P20),peak(Q12)));}

static void rejoin_25(Row& c){
 // Build 41 (was: ten host losses each parking with a fresh deadline, each return rejoining the park): ten losses each
 // HOLD (no park, no deadline, the counts standing once the hold has braked), each return cross-fading from the held
 // counts; some returns are cut short in the ease in. The commanded park ends it.
 Rig r;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;const float* q=P20;
 for(int k=0;k<10;++k){
  r.host_gone();
  r.run(k%3==2?150:150+150*k);
  c.req(r.holding(),"build 41: loss did not hold");
  c.req(r.m.arm_id==id && r.m.referenced && r.m.pose_mode && r.stops==0 && r.m.park_kind==0,"arm, reference, a park or a stop");
  q=k%2?P20:Q12;
  c.req(r.host_on(q) && r.m.phase==M::TRACKING && r.m.park_kind==0,"return was not taken");
  if(k%3==1)r.run(700);
  else {r.run(r.tune.out_ms+r.tune.in_ms+100);c.req(r.on(q),"not on IK(pose) after the rejoin");}
  c.req(r.m.phase==M::TRACKING && r.m.arm_id==id && r.m.referenced,"run after the rejoin");}
 c.req(r.stage.gaps==10 && r.stage.rejoins==10,"build 41: ten holds and ten rejoins");
 c.req(!(r.seen&kStopped) && r.stops==0 && r.rejected==0 && r.stage.jumps==0 && !(r.seen&(1u<<M::PARKING)),"hold, fault, stop, park or refused pose in ten cycles");
 r.host_gone();r.run(500);c.req(r.holding(),"last hold");
 c.req(r.park(TOKEN,id) && r.until(M::OFF,r.tune.out_ms+600) && r.m.referenced && r.zero() && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"last park");
 c.traj(r,peak(P20)+peak(Q12));}

static void rejoin_26(Row& c){
 // The arms do not follow, so the park is still open at its deadline.
 // Build 41 (was: a return 1 us before a host-lost park's deadline rejoins): a hold has no deadline. Held for twice
 // the park budget, the return is still a rejoin and nothing times out.
 {Rig r(short_tune());c.req(running(r,P5),"setup");r.host_gone();
  const uint64_t d=r.now+2*r.budget();c.req(r.run_until([&]{return r.now+1000>=d;},20000) && r.holding(),"build 41: the hold did not last two park budgets");
  r.skew=999;c.req(r.host_on(P5) && r.m.phase==M::TRACKING && r.m.park_kind==0,"return after two park budgets");r.skew=0;
  r.run(2000);c.req(r.m.phase==M::TRACKING && r.stops==0 && !(r.seen&kStopped) && r.rejected==0 && r.on(P5) && r.stage.rejoins==1,"rejoin after a long hold");
  c.traj(r,peak(P5));}
 {Rig r(short_tune());c.req(running(r,P5),"setup");const uint32_t id=r.m.arm_id;r.stuck=true;r.host_gone();c.req(r.park(TOKEN,id),"park");   // build 41: commanded
  const uint64_t d=r.m.park_deadline;c.req(r.run_until([&]{return r.now==d;},4000) && r.m.phase==M::PARKING && r.last==M::NONE,"at the deadline");
  c.req(r.poke(1)==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"PARK_TIMEOUT"),"1 us after the deadline");
  int32_t at[6];std::memcpy(at,r.pos,sizeof(at));const size_t from=r.log.size();r.stuck=false;
  c.req(!r.pose(TOKEN,id,P5) && r.m.phase==M::HELD,"pose admitted after the park timeout");
  const long n=r.accepted;r.host_on(P5);r.run(300);r.streaming=false;
  c.req(r.accepted==n && r.m.phase==M::HELD && r.flat(from) && r.at(at),"late poses moved something");
  c.req(!r.arm(TOKEN),"arm admitted while held");
  r.keepalive=true;c.req(r.rearm_ok() && r.m.away && r.at(at),"rearm is the way on");
  c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,800) && r.m.referenced && r.zero() && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"park home");
  c.traj(r,peak(P5));}}

static void rejoin_27(Row& c){
 // The whole way, counts exact: park, E-stop, pose refused, release, pose still refused,
 // re-arm, pose accepted, cross-fade.
 // Build 41: the park is the commanded one (was host-lost).
 {Rig r;r.exact_stops=true;c.req(running(r,P20),"setup");const uint32_t id=r.m.arm_id;c.req(r.park(TOKEN,id),"park");r.host_gone();
  r.run(1000);c.req(!r.zero() && r.stage.eng==PoseStage::RAMP_OUT,"inside the ramp out");
  r.press();
  c.req(!r.pose(TOKEN,id,Q12) && r.m.phase==M::PARKING && r.m.park_kind==2,"pose admitted with the E-stop in");
  c.req(r.run(1)==M::STOP && r.m.phase==M::HELD && r.m.referenced && r.m.away && is(r.m.reason,"ESTOP_HELD") && r.last_hard,"E-stop in a park");
  int32_t at[6];std::memcpy(at,r.pos,sizeof(at));const size_t from=r.log.size();
  r.host_on(Q12);r.run(300);
  c.req(r.m.phase==M::HELD && r.flat(from),"poses with the E-stop in moved something");
  r.release();c.req(r.run(1)==M::NONE && r.m.phase==M::HELD,"E-stop release changed the state");
  const long n=r.accepted;r.run(300);r.streaming=false;
  c.req(r.accepted==n && r.m.phase==M::HELD && r.flat(from) && r.at(at),"poses after the release were admitted or moved something");
  c.req(!r.arm(TOKEN) && !r.pose(TOKEN,id,Q12),"arm or pose admitted while held");
  r.keepalive=true;c.req(r.rearm_ok() && r.m.arm_id!=id && r.at(at) && r.flat(from),"rearm");
  c.req(!r.pose(TOKEN,id,Q12),"pose with the old arm_id");
  c.req(r.host_on(Q12) && r.m.phase==M::TRACKING,"pose after the re-arm");
  r.run(1);c.req(r.at(at),"first period after the pose moved");
  r.run(r.tune.in_ms+50);c.req(r.on(Q12),"not cross-faded onto IK(pose)");
  c.traj(r,peak(P20)+peak(Q12));}
 // The same stop with the counts in doubt: no pose, park only, and home is unverified.
 {Rig r(short_tune());c.req(running(r,P5),"setup");c.req(r.park(TOKEN,r.m.arm_id),"park");r.host_gone();   // build 41: commanded
  r.run(150);r.press();r.run(1);r.release();r.run(1);
  c.req(r.m.phase==M::HELD && !r.inputs().exact,"setup: held with counts in doubt");
  r.keepalive=true;c.req(r.rearm_ok() && r.m.inexact,"rearm");const size_t from=r.log.size();
  c.req(!r.pose(TOKEN,r.m.arm_id,Q3) && r.m.phase==M::ARMED && r.flat(from),"pose admitted with counts in doubt");
  c.req(r.park(TOKEN,r.m.arm_id) && r.until(M::OFF,800) && !r.m.referenced && is(r.m.reason,"RETURNED_UNVERIFIED_HOME") && r.zero(),"park home");
  c.traj(r,peak(P5));}
 // E-stop with an alarm; pulse permission alone; torque.
 for(int k=0;k<3;++k){Rig r(short_tune());c.req(running(r,P5),"setup");const uint32_t id=r.m.arm_id;r.host_gone();
  c.req(r.park(TOKEN,id),"park");r.run(150);   // build 41: commanded (was host-lost)
  if(k==0){r.press();r.alarm=true;}
  if(k==1)r.pulse=false;
  if(k==2)r.torque=false;
  c.req(!r.pose(TOKEN,id,Q3) && r.m.phase==M::PARKING,"pose admitted without health, pulse or torque");
  c.req(r.run(1)==M::STOP,"no stop");
  if(k==1)c.req(r.m.phase==M::HELD && r.m.referenced && is(r.m.reason,"PULSE_LOST_HELD"),"pulse loss in a park");
  else c.req(r.m.phase==M::FAULT && !r.m.referenced && is(r.m.reason,k==0?"INPUT_OR_OTHER_AXIS_FAULT":"HARDWARE_PERMISSION_LOST"),"fault in a park");
  const size_t from=r.log.size();r.release();r.alarm=false;r.torque=true;r.host_on(Q3);r.run(200);
  c.req(r.flat(from) && r.m.phase==(k==1?M::HELD:M::FAULT),"poses afterwards moved something");
  c.traj(r,peak(P5));}}

// ---------------------------------------------------------------- added rows (x)
// Arm sequences that fail, stops in the later steps of a re-arm, faults while armed at held
// counts, commands in phases that cannot take them, each guard of a command on its own.
static void fault_kept_nothing(Row& c,Rig& r,const char* why,const int32_t* counts,size_t from,int stops){
 c.req(r.m.phase==M::FAULT,"not a fault");
 c.req(is(r.m.reason,why),why);
 c.req(!r.m.referenced && !r.m.away,"the fault kept the reference");
 c.req(r.last==M::STOP && r.stops==stops && !r.pulse,"no single stop, or the gate stayed open");
 c.req(r.at(counts) && r.flat(from),"the fault moved the arms");
 const Snap s(r.m);
 c.req(!r.arm(TOKEN) && !r.rearm(TOKEN) && !r.pose(TOKEN,r.m.arm_id,P5) && !r.park(TOKEN,r.m.arm_id) &&
       !r.move(TOKEN,r.m.arm_id,5) && !r.track(TOKEN,r.m.arm_id,0,20) && !r.disarm(TOKEN,r.m.arm_id) && s==Snap(r.m),
       "a command was admitted in FAULT");
 r.run(300);c.req(r.m.phase==M::FAULT && r.flat(from) && s==Snap(r.m),"the fault did not stand");}
// COM:REF, then COM:ARM and a pose: the only way on after a fault.
static void recover(Row& c,Rig& r,const float* p){
 r.torque_dead=r.pulse_dead=false;r.release();r.power=r.io=true;r.alarm=false;r.ovr=nullptr;r.keepalive=true;r.streaming=false;
 const uint32_t id=r.m.arm_id;
 c.req(r.reference(TOKEN) && r.m.phase==M::OFF && r.m.referenced && !r.m.away && r.zero(),"COM:REF after the fault");
 c.req(r.arm_ok() && r.m.arm_id!=id,"COM:ARM after COM:REF");
 c.req(r.host_on(p) && r.m.phase==M::TRACKING,"pose after COM:REF and COM:ARM");
 r.run(1);c.req(r.zero(),"the run after recovery moved in its first period");
 r.run(r.tune.in_ms+50);c.req(r.on(p),"the run after recovery is not on IK(pose)");}

// ARM at the reference (kind 0) and REARM at held counts away from home (kind 1): every way
// the sequence can fail, by reason name.
static void x_arm_fail(Row& c){
 static const char* why[6]={"TORQUE_READBACK_TIMEOUT","TORQUE_LOST","TORQUE_LOST","PULSE_GATE_TIMEOUT",
  "UNEXPECTED_PULSE_PERMISSION","UNEXPECTED_PULSE_PERMISSION"};
 for(int kind=0;kind<2;++kind)for(int f=0;f<6;++f){
  Rig r(short_tune());
  c.req(kind==0?r.reference(TOKEN):held_exact(r,P5),"setup");
  int32_t held[6];std::memcpy(held,r.pos,sizeof(held));
  c.req(kind==0?r.zero():!r.zero(),"setup counts");
  const size_t from=r.log.size();const int stops=r.stops;const uint32_t id=r.m.arm_id;
  if(f==0 || f==4)r.torque_dead=true;
  if(f==2 || f==3)r.pulse_dead=true;
  c.req(kind==0?r.arm(TOKEN):r.rearm(TOKEN),"sequence start");
  c.req(r.m.phase==M::TORQUE_WAIT && r.m.arm_id!=id && is(r.m.reason,kind==0?"ARMING_ALL_SIX_TORQUE":"REARMING_AT_HELD_COUNTS"),"first step");
  c.req(r.m.away==(kind==1) && r.m.referenced,"bookkeeping of the first step");
  if(f==0){r.torque=false;r.run(199);c.req(r.m.phase==M::TORQUE_WAIT,"torque readback timeout came early");
   c.req(r.until(M::FAULT,5),"no torque readback timeout");}
  if(f==1){c.req(r.until(M::SUPERVISOR_WAIT,5),"supervisor wait");r.run(100);r.torque=false;c.req(r.run(1)==M::STOP,"torque loss in SUPERVISOR_WAIT");}
  if(f==2){c.req(r.until(M::PULSE_WAIT,400),"pulse wait");r.run(10);r.torque=false;c.req(r.run(1)==M::STOP,"torque loss in PULSE_WAIT");}
  if(f==3){c.req(r.until(M::PULSE_WAIT,400),"pulse wait");r.run(48);c.req(r.m.phase==M::PULSE_WAIT,"pulse gate timeout came early");
   c.req(r.until(M::FAULT,5),"no pulse gate timeout");}
  if(f==4){r.torque=false;r.run(20);c.req(r.m.phase==M::TORQUE_WAIT,"torque wait");r.pulse=true;c.req(r.run(1)==M::STOP,"pulse permission in TORQUE_WAIT");}
  if(f==5){c.req(r.until(M::SUPERVISOR_WAIT,5),"supervisor wait");r.run(50);r.pulse=true;c.req(r.run(1)==M::STOP,"pulse permission in SUPERVISOR_WAIT");}
  fault_kept_nothing(c,r,why[f],held,from,stops+1);
  recover(c,r,Q3);
  c.traj(r,std::max(peak(P5),peak(Q3)));}}

// A stop or the E-stop in each step of a REARM away from home: a fault, the reference gone, nothing moved; COM:REF
// then ARM and a pose is the way on. Build 41 (was: cause 2, host loss, a fault HOST_HEARTBEAT_LOST): with no
// COM:KEEP each step goes on to ARMED at the held counts, which stands, and a pose cross-fades from there.
static void x_rearm_steps(Row& c){
 static const char* why[3]={"INPUT_OR_OTHER_AXIS_FAULT","STOP_OR_EXTERNAL_FAULT",""};
 for(int step=0;step<3;++step){
  Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  int32_t held[6];std::memcpy(held,r.pos,sizeof(held));const size_t from=r.log.size();const int stops=r.stops;
  r.keepalive=false;c.req(r.rearm(TOKEN),"rearm");
  c.req((r.m.phase==M::Phase(M::TORQUE_WAIT+step) || r.run_until([&]{return r.m.phase==M::Phase(M::TORQUE_WAIT+step);},400)) && r.m.away,"setup phase");
  c.req(r.until(M::ARMED,400) && r.m.away && is(r.m.reason,"ARMED_AT_HELD_COUNTS"),"build 41: a rearm step with no KEEP did not arm");
  r.run(3000);c.req(r.m.phase==M::ARMED && r.stops==stops && r.at(held) && r.flat(from) && r.m.referenced,"build 41: armed at held counts did not stand with no KEEP");
  c.req(r.host_on(Q3) && r.m.phase==M::TRACKING,"pose after the silent rearm");r.run(1);c.req(r.at(held),"first period moved");
  r.run(r.tune.in_ms+50);c.req(r.on(Q3),"not on IK(pose) after the cross-fade");
  c.traj(r,peak(P5)+peak(Q3));}
 for(int step=0;step<3;++step)for(int cause=0;cause<2;++cause){
  Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  int32_t held[6];std::memcpy(held,r.pos,sizeof(held));
  const size_t from=r.log.size();const int stops=r.stops;
  if(step==0)r.torque_dead=true;
  if(step==2)r.pulse_dead=true;
  r.keepalive=false;
  c.req(r.rearm(TOKEN),"rearm");
  if(step==0){r.torque=false;r.run(20);}
  if(step==1){r.run(60);if(cause!=2)c.req(r.keep(TOKEN,r.m.arm_id),"keep");r.run(60);}
  if(step==2){r.run(75);c.req(r.keep(TOKEN,r.m.arm_id),"keep");c.req(r.until(M::PULSE_WAIT,300),"pulse wait");r.run(5);}
  c.req(r.m.phase==M::Phase(M::TORQUE_WAIT+step) && r.m.away,"setup phase");
  if(cause==0){r.press();c.req(r.run(1)==M::STOP,"E-stop");}
  if(cause==1)c.req(r.stop_cmd()==M::STOP,"COM:STOP");
  fault_kept_nothing(c,r,why[cause],held,from,stops+1);
  recover(c,r,Q3);
  c.traj(r,std::max(peak(P5),peak(Q3)));}}

// Armed again at held counts away from home, no pose yet: each thing that can go wrong.
static void x_armed_away(Row& c){
 struct K {const char* what;const char* why;bool held;};
 static const K k[11]={
  {"torque lost","HARDWARE_PERMISSION_LOST",false},{"supply lost","INPUT_OR_OTHER_AXIS_FAULT",false},
  {"drive alarm","INPUT_OR_OTHER_AXIS_FAULT",false},{"stale board I/O","INPUT_OR_OTHER_AXIS_FAULT",false},
  {"pulse permission lost","PULSE_LOST_HELD",true},{"E-stop","ESTOP_HELD",true},{"COM:STOP","STOP_OR_EXTERNAL_HELD",true},
  {"host lost (build 41: no stop)","",true},{"an arm moved","COUNT_OR_TARGET_MISMATCH",false},
  {"not healthy, no part named","INPUT_OR_OTHER_AXIS_FAULT",false},{"E-stop with an alarm","INPUT_OR_OTHER_AXIS_FAULT",false}};
 for(int f=0;f<11;++f){
  Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  int32_t held[6];std::memcpy(held,r.pos,sizeof(held));
  c.req(r.rearm_ok() && r.m.away && is(r.m.reason,"ARMED_AT_HELD_COUNTS"),"rearm");
  r.run(100);c.req(r.m.phase==M::ARMED && r.at(held),"armed at the held counts");
  size_t from=r.log.size();const int stops=r.stops;const uint32_t id=r.m.arm_id;
  M::Action a=M::NONE;
  switch(f){
  case 0:r.torque=false;a=r.run(1);break;
  case 1:r.power=false;a=r.run(1);break;
  case 2:r.alarm=true;a=r.run(1);break;
  case 3:r.io=false;a=r.run(1);break;
  case 4:r.pulse=false;a=r.run(1);break;
  case 5:r.press();a=r.run(1);break;
  case 6:a=r.stop_cmd();break;
  case 7:{
   // Build 41 (was: host loss armed at held counts is held, HOST_LOST_HELD): the arm stands with no host, the
   // counts do not move, and a pose cross-fades from the held counts.
   r.host_gone();r.run(5000);
   c.req(r.m.phase==M::ARMED && r.m.away && r.stops==stops && r.at(held) && r.flat(from) && r.m.referenced,"build 41: armed at held counts ended in silence");
   c.req(r.host_on(Q3) && r.m.phase==M::TRACKING,"pose after the silence");r.run(1);c.req(r.at(held),"first period moved");
   r.run(r.tune.in_ms+50);c.req(r.on(Q3),"not on IK(pose) after the cross-fade");
   c.traj(r,peak(P5)+peak(Q3));continue;}
  case 8:r.nudge(2,5);held[2]+=5;a=r.run(1);++from;break;
  case 9:r.ovr=[](M::Inputs& in){in.healthy=false;};a=r.run(1);break;
  case 10:r.press();r.alarm=true;a=r.run(1);break;}
  c.req(a==M::STOP,k[f].what);
  if(k[f].held){
   c.req(r.m.phase==M::HELD && is(r.m.reason,k[f].why),k[f].why);
   c.req(r.m.referenced && r.m.away && r.stops==stops+1 && !r.pulse,"held bookkeeping");
   c.req(r.at(held) && r.flat(from) && r.inputs().exact,"the hold moved the arms or put the counts in doubt");
   c.req(!r.pose(TOKEN,id,Q3) && !r.park(TOKEN,id) && !r.arm(TOKEN),"a command was admitted while held");
   r.release();r.keepalive=true;r.run(300);
   c.req(r.m.phase==M::HELD && r.at(held) && r.flat(from),"the hold did not stand");
   c.req(r.rearm_ok() && r.m.arm_id!=id,"second rearm at the same held counts");
   c.req(r.host_on(Q3) && r.m.phase==M::TRACKING,"pose after the second rearm");
   r.run(1);c.req(r.at(held),"the cross-fade moved in its first period");
   r.run(r.tune.in_ms+50);c.req(r.on(Q3),"not on IK(pose) after the cross-fade");
   c.traj(r,peak(P5)+peak(Q3));}
  else{
   fault_kept_nothing(c,r,k[f].why,held,from,stops+1);
   recover(c,r,Q3);
   c.traj(r,std::max(peak(P5),peak(Q3)));}}}

// COM:REF and COM:ARM in every phase that cannot take them; COM:DISARM in every phase.
static void x_ref_arm_disarm(Row& c){
 // 0 TORQUE_WAIT 1 SUPERVISOR_WAIT 2 PULSE_WAIT 3 ARMED 4 MOVING 5 count TRACKING
 // 6 pose ramp in 7 pose run 8 (build 41: was host-lost PARKING) pose run held by a silent host 9 commanded PARKING
 // 10 ARMED at held counts
 for(int ph=0;ph<11;++ph){
  Rig r(short_tune());bool ok=true;
  switch(ph){
  case 0:r.torque_dead=true;ok=r.reference(TOKEN) && r.arm(TOKEN);r.run(5);break;
  case 1:ok=r.reference(TOKEN) && r.arm(TOKEN) && r.until(M::SUPERVISOR_WAIT,5);r.run(20);break;
  case 2:r.pulse_dead=true;ok=r.reference(TOKEN) && r.arm(TOKEN) && r.until(M::PULSE_WAIT,400);r.run(5);break;
  case 3:ok=r.to_armed();break;
  case 4:ok=r.to_armed(1) && r.move(TOKEN,r.m.arm_id,50);r.run(100);break;
  case 5:ok=r.to_armed() && r.track(TOKEN,r.m.arm_id,100,20);r.run(10);break;
  case 6:ok=r.to_armed() && r.host_on(P5);r.run(r.tune.in_ms/2);break;
  case 7:ok=running(r,P5);break;
  case 8:ok=running(r,P5);r.host_gone();r.run(400);ok=ok && r.holding();r.keepalive=true;break;
  case 9:ok=running(r,P5) && r.park(TOKEN,r.m.arm_id);r.streaming=false;r.run(100);break;
  case 10:ok=held_exact(r,P5) && r.rearm_ok();break;}
  c.req(ok && r.m.active(),"setup phase");
  const size_t from=r.log.size(),nb=r.breaks.size();const Snap s(r.m);const int stops=r.stops;
  std::array<int32_t,6> before{};for(int i=0;i<6;++i)before[i]=r.pos[i];
  // Every permission good and the gate read closed: only the phase is left to refuse.
  M::Inputs in=r.good();in.pulse=false;in.position=in.target=in.pad_count=r.m.issued;in.span=0;
  c.req(!r.m.reference(TOKEN+1,r.t(),in,63) && !r.m.reference(TOKEN,r.t(),in,r.m.mask) && s==Snap(r.m),"COM:REF admitted in an active phase");
  c.req(!r.m.arm(TOKEN,r.t(),in) && s==Snap(r.m),"COM:ARM admitted in an active phase");
  c.req(!r.reference(TOKEN) && !r.arm(TOKEN) && s==Snap(r.m) && r.stops==stops,"COM:REF or COM:ARM through the rig");
  bool same=true;for(int i=0;i<6;++i)if(r.pos[i]!=before[i])same=false;
  c.req(same && r.breaks.size()==nb,"a refused COM:REF zeroed the counts");
  // COM:DISARM.
  const uint32_t id=r.m.arm_id;
  c.req(!r.disarm(TOKEN+1,id) && !r.disarm(TOKEN,id+1) && s==Snap(r.m),"COM:DISARM with a wrong token or arm_id");
  if(ph==3){
   c.req(r.disarm(TOKEN,id) && r.m.phase==M::OFF && r.m.referenced && !r.m.away && is(r.m.reason,"DISARMED_REFERENCE_KEPT"),"disarm at the reference");
   c.req(r.stops==stops+1 && !r.last_hard && r.zero() && r.inputs().exact,"disarm at the reference was not a clean stop");
   c.req(r.arm_ok() && r.host_on(Q3),"arm and pose after a disarm");r.run(r.tune.in_ms+50);c.req(r.on(Q3),"run after a disarm");
   c.traj(r,peak(Q3));continue;}
  if(ph==10){
   int32_t held[6];std::memcpy(held,r.pos,sizeof(held));
   c.req(r.disarm(TOKEN,id) && r.m.phase==M::HELD && is(r.m.reason,"DISARMED_HELD"),"disarm armed at held counts is not DISARMED_HELD");
   c.req(r.m.referenced && r.m.away && r.stops==stops+1 && !r.last_hard && !r.pulse,"DISARMED_HELD bookkeeping");
   c.req(r.at(held) && r.inputs().exact,"disarm at held counts moved the arms or put the counts in doubt");
   c.req(!r.disarm(TOKEN,id) && !r.pose(TOKEN,id,Q3) && !r.park(TOKEN,id) && !r.arm(TOKEN),"a command was admitted in DISARMED_HELD");
   r.host_gone();r.run(600);c.req(r.m.phase==M::HELD && r.at(held) && r.flat(from),"DISARMED_HELD did not stand without a host");
   r.keepalive=true;c.req(r.rearm_ok() && r.m.arm_id!=id && r.host_on(Q3),"rearm and pose after DISARMED_HELD");
   r.run(1);c.req(r.at(held),"first period after it moved");
   r.run(r.tune.in_ms+50);c.req(r.on(Q3),"cross-fade after DISARMED_HELD");
   c.traj(r,peak(P5)+peak(Q3));continue;}
  if(ph==5){
   // A count TRACK run may disarm only back at the reference.
   c.req(!r.disarm(TOKEN,id) && s.phase==r.m.phase,"disarm of a count run away from the reference");
   c.req(r.track(TOKEN,id,0,20),"track back");r.run(60);
   c.req(r.zero() && r.disarm(TOKEN,id) && r.m.phase==M::OFF && r.m.referenced && is(r.m.reason,"DISARMED_REFERENCE_KEPT"),"disarm of a count run at the reference");
   c.traj(r,0,20);continue;}
  c.req(!r.disarm(TOKEN,id) && s==Snap(r.m) && r.stops==stops,"COM:DISARM admitted where it cannot be");
  // The run goes on as if nothing had been sent.
  if(ph<=2){r.torque_dead=r.pulse_dead=false;r.pulse=false;
   // A sequence that was held up by the test's board ends in its own timeout; a fresh one arms.
   if(ph==1)c.req(r.until(M::ARMED,400),"arm sequence after the refused commands");
   else{c.req(r.until(M::FAULT,400),"timeout");c.req(r.reference(TOKEN) && r.arm_ok(),"new sequence");}
   c.traj(r,0);continue;}
  if(ph==4){c.req(r.until(M::OFF,1200) && r.pos[0]==50 && is(r.m.reason,"MOVE_DONE_DISARMED"),"move after the refused commands");c.traj(r,0,1);continue;}
  if(ph==8){r.run(500);c.req(r.holding() && r.flat(from),"build 41: the hold after the refused commands");
   c.req(r.host_on(Q3),"return");r.run(r.tune.in_ms+100);c.req(r.on(Q3) && r.stage.rejoins==1,"rejoin after the refused commands");}
  if(ph==6 || ph==7 || ph==8){if(ph!=8){r.run(r.tune.in_ms+50);c.req(r.on(P5) && r.m.phase==M::TRACKING,"pose run after the refused commands");}
   c.req(r.park(TOKEN,id) && (r.streaming=false,r.until(M::OFF,r.tune.out_ms+200)) && r.zero() && r.m.referenced,"park at the end");}
  if(ph==9){c.req(r.until(M::OFF,r.tune.out_ms+200) && r.zero() && r.m.referenced,"park after the refused commands");
   c.req(is(r.m.reason,"PARKED_REFERENCE_KEPT"),"park reason");}
  c.req(r.stops==stops+1 && !(r.seen&kStopped),"fault or hold on the way");
  c.traj(r,ph==8?peak(P5)+peak(Q3):peak(P5));}
 // HELD, FAULT and OFF: no disarm; COM:ARM only from OFF.
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");const Snap s(r.m);
  c.req(!r.disarm(TOKEN,r.m.arm_id) && !r.arm(TOKEN) && s==Snap(r.m),"disarm or arm admitted in HELD");
  r.torque=false;r.run(1);c.req(r.m.phase==M::FAULT && is(r.m.reason,"HELD_REFERENCE_LOST"),"held guarantee");const Snap f(r.m);
  r.torque=true;c.req(!r.disarm(TOKEN,r.m.arm_id) && !r.arm(TOKEN) && f==Snap(r.m),"disarm or arm admitted in FAULT");
  c.req(r.reference(TOKEN),"reference");const Snap o(r.m);
  c.req(!r.disarm(TOKEN,r.m.arm_id) && o==Snap(r.m),"disarm admitted in OFF");c.traj(r,peak(P5));}}

// Each guard of a command on its own: with everything else good the command is taken (shown
// on a copy of the model), with the one condition bad it is refused.
static void x_guards(Row& c){
 // REARM from HELD.
 {Rig r(short_tune());c.req(held_exact(r,P5),"setup");
  M::Inputs g=r.good();g.pulse=false;g.pad_count=g.position;
  {M k=r.m;c.req(k.rearm(TOKEN,r.now,g) && k.phase==M::TORQUE_WAIT,"control: rearm with every input good");}
  struct V {const char* what;void(*set)(M::Inputs&);};
  static const V v[]={
   {"rearm admitted with the E-stop in",[](M::Inputs& i){i.estop=true;}},
   {"rearm admitted without torque",[](M::Inputs& i){i.torque=false;}},
   {"rearm admitted while not healthy",[](M::Inputs& i){i.healthy=false;}},
   {"rearm admitted with stale I/O",[](M::Inputs& i){i.io_ok=false;}},
   {"rearm admitted without supply",[](M::Inputs& i){i.power_ok=false;}},
   {"rearm admitted with an alarm",[](M::Inputs& i){i.alarm=true;}},
   {"rearm admitted with the gate open",[](M::Inputs& i){i.pulse=true;}},
   {"rearm admitted with moved counts",[](M::Inputs& i){i.moved=true;}},
   {"rearm admitted with another axis off zero",[](M::Inputs& i){i.other_axes_zero=false;}},
   {"rearm admitted with the pad count 2 off",[](M::Inputs& i){i.pad_count=i.position+2;}}};
  for(const V& x:v){M k=r.m;M::Inputs in=g;x.set(in);const Snap s(k);
   c.req(!k.rearm(TOKEN,r.now,in) && s==Snap(k),x.what);}
  {M k=r.m;const Snap s(k);c.req(!k.rearm(TOKEN+1,r.now,g) && s==Snap(k),"rearm admitted with a wrong token");}
  // The same through the board: torque off while held ends the hold; the E-stop refuses.
  r.press();c.req(!r.rearm(TOKEN) && r.m.phase==M::HELD,"rearm with the E-stop in");r.release();
  c.req(r.rearm_ok(),"rearm");c.traj(r,peak(P5));}
 // PARK from ARMED at the reference and from a pose run.
 for(int from_run=0;from_run<2;++from_run){
  Rig r(short_tune());c.req(from_run?running(r,P5):r.to_armed(),"setup");const uint32_t id=r.m.arm_id;
  const M::Inputs g=r.inputs();
  {M k=r.m;c.req(k.park(TOKEN,id,r.now,g) && k.phase==M::PARKING,"control: park with every input good");}
  struct V {const char* what;void(*set)(M::Inputs&);};
  static const V v[]={
   {"park admitted while not healthy",[](M::Inputs& i){i.healthy=false;}},
   {"park admitted without torque",[](M::Inputs& i){i.torque=false;}},
   {"park admitted without pulse permission",[](M::Inputs& i){i.pulse=false;}},
   {"park admitted with another axis off zero",[](M::Inputs& i){i.other_axes_zero=false;}}};
  for(const V& x:v){M k=r.m;M::Inputs in=g;x.set(in);const Snap s(k);
   c.req(!k.park(TOKEN,id,r.now,in) && s==Snap(k),x.what);}
  {M k=r.m;const Snap s(k);c.req(!k.park(TOKEN+1,id,r.now,g) && !k.park(TOKEN,id+1,r.now,g) && s==Snap(k),"park admitted with a wrong token or arm_id");}
  // Through the board: the E-stop in, a park command changes nothing and the stop decides.
  const size_t at=r.log.size();r.press();const Snap s(r.m);
  c.req(!r.park(TOKEN,id) && s==Snap(r.m),"park with the E-stop in");
  c.req(r.run(1)==M::STOP && r.m.phase==M::HELD && is(r.m.reason,"ESTOP_HELD"),"E-stop after the refused park");
  r.release();r.streaming=false;r.run(100);c.req(r.flat(at),"something moved after the refused park");
  c.traj(r,peak(P5));}
 // Count MOVE and count TRACK are refused armed at held counts, also when those are all zero.
 {Rig r(short_tune());c.req(r.to_armed(1) && r.host_on(ZERO),"setup");r.run(r.tune.in_ms+50);
  r.press();r.run(1);r.host_gone();r.keepalive=true;r.release();r.run(1);
  c.req(r.m.phase==M::HELD && r.m.away && r.zero() && r.inputs().exact,"held at all-zero counts");
  c.req(r.rearm_ok() && r.m.away && r.m.mask==1,"rearm");const uint32_t id=r.m.arm_id;const Snap s(r.m);
  const M::Inputs g=r.inputs();
  {M k=r.m;k.away=false;c.req(k.move(TOKEN,id,10,r.now,g),"control: the same move at the reference");}
  {M k=r.m;k.away=false;c.req(k.track(TOKEN,id,5,20,r.now,g),"control: the same track at the reference");}
  {M k=r.m;c.req(!k.move(TOKEN,id,10,r.now,g) && !k.move(TOKEN,id,-1,r.now,g) && s==Snap(k),"count MOVE admitted armed at held counts");}
  {M k=r.m;c.req(!k.track(TOKEN,id,5,20,r.now,g) && !k.track(TOKEN,id,0,20,r.now,g) && s==Snap(k),"count TRACK admitted armed at held counts");}
  c.req(!r.move(TOKEN,id,10) && !r.track(TOKEN,id,5,20) && s==Snap(r.m) && r.m.phase==M::ARMED,"count motion through the rig armed at held counts");
  // The two ways on from here both work: a park (already home) and a pose.
  c.req(r.park(TOKEN,id) && r.until(M::OFF,r.tune.out_ms+200) && r.m.referenced && !r.m.away && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"park from held all-zero counts");
  c.req(r.zero() && r.flat(1),"a park at all-zero held counts moved something");
  c.req(r.arm_ok() && r.move(TOKEN,r.m.arm_id,10) && r.until(M::OFF,400) && r.pos[0]==10,"count MOVE after the park and a new arm");
  c.traj(r,0,1);}
 // Count TRACK is refused once the run is a pose run.
 {Rig r(short_tune());c.req(running(r,P5),"setup");const uint32_t id=r.m.arm_id;const Snap s(r.m);
  const M::Inputs g=r.good();
  {M k=r.m;k.pose_mode=false;c.req(k.track(TOKEN,id,k.track_goal,20,r.now,g),"control: the same track in a count run");}
  {M k=r.m;c.req(!k.track(TOKEN,id,k.track_goal,20,r.now,g) && s==Snap(k),"count TRACK admitted in a pose run");}
  c.req(!r.track(TOKEN,id,r.m.track_goal,20) && !r.move(TOKEN,id,5) && s==Snap(r.m),"count motion through the rig in a pose run");
  r.run(50);c.req(r.on(P5),"pose run after the refused count commands");
  // And in the park that ends it.
  c.req(r.park(TOKEN,id),"park");r.streaming=false;r.run(100);
  c.req(!r.track(TOKEN,id,0,20) && !r.move(TOKEN,id,5) && r.m.phase==M::PARKING,"count motion admitted in a park");
  c.req(r.until(M::OFF,r.tune.out_ms+200) && r.zero(),"park end");c.traj(r,peak(P5));}
 // COM:ARM starts with a clean slate: a left-over inexact flag would make the next park drop
 // the reference. (No command sequence leaves the flag set in OFF with a reference; it is
 // set here by hand.)
 {Rig r(short_tune());c.req(r.reference(TOKEN),"setup");r.m.inexact=true;
  c.req(r.arm_ok() && !r.m.inexact,"arm kept the inexact flag");
  c.req(r.host_on(P5),"pose");r.run(r.tune.in_ms+50);
  c.req(r.park(TOKEN,r.m.arm_id),"park");r.streaming=false;
  c.req(r.until(M::OFF,r.tune.out_ms+200) && r.m.referenced && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"park after it lost the reference");
  c.traj(r,peak(P5));}
 // CommissionModel::stop() (OPERATOR_STOP). No command reaches it in R14Commission.cpp; what
 // it does if called is pinned here: off, reference gone, one stop.
 {Rig r(short_tune());c.req(running(r,P5),"setup");
  const M::Action a=r.m.stop();r.apply(a,true);r.streaming=false;const size_t from=r.log.size();
  c.req(a==M::STOP && r.m.phase==M::OFF && !r.m.referenced && !r.m.away && is(r.m.reason,"OPERATOR_STOP"),"OPERATOR_STOP state");
  r.run(100);c.req(r.flat(from) && !r.arm(TOKEN) && !r.rearm(TOKEN),"moved or armed after OPERATOR_STOP");
  c.traj(r,peak(P5));}}

// Count MOVE: each fault by its name.
static void x_move_faults(Row& c){
 static const char* why[3]={"MOVE_TIMEOUT","POSITION_MISMATCH","FINAL_PAD_COUNT_MISMATCH"};
 for(int f=0;f<3;++f){
  Rig r;c.req(r.to_armed(1),"setup");const uint32_t id=r.m.arm_id;
  c.req(r.move(TOKEN,id,50) && r.m.phase==M::MOVING,"move");
  if(f==0){
   // The engine never reports the last issued step done: one step is issued, then nothing, and
   // the move ends at its deadline (50 steps * 20 ms + 1 s).
   r.run(15);c.req(r.steps>=1,"first steps");const int steps=r.steps;
   r.ovr=[](M::Inputs& in){in.position=in.target-1;in.pad_count=in.position;};
   r.run(1900);c.req(r.m.phase==M::MOVING && r.steps==steps,"stepped on without the position, or ended early");
   c.req(r.until(M::FAULT,120),"no move timeout");}
  if(f==1){
   r.run(100);c.req(r.m.phase==M::MOVING && r.steps>=5,"under way");
   r.ovr=[](M::Inputs& in){in.position=in.target+2;in.pad_count=in.position;};
   c.req(r.run(1)==M::STOP,"position two counts off");}
  if(f==2){
   r.ovr=[](M::Inputs& in){in.pad_count=in.position+1;};
   c.req(r.until(M::FAULT,1200),"pad count one off at the goal");
   c.req(r.steps==50 && r.pos[0]==50,"the move did not reach its goal before the pad check");}
  c.req(r.m.phase==M::FAULT && is(r.m.reason,why[f]),why[f]);
  c.req(!r.m.referenced && !r.m.away && r.last==M::STOP && !r.pulse,"fault bookkeeping");
  const int steps=r.steps;r.ovr=nullptr;r.run(200);
  c.req(r.steps==steps && r.m.phase==M::FAULT && !r.arm(TOKEN) && !r.move(TOKEN,id,1),"stepped or armed after the fault");
  c.req(r.reference(TOKEN,1),"COM:REF after the fault");
  c.req(r.arm_ok() && r.move(TOKEN,r.m.arm_id,5),"ARM and MOVE after COM:REF");
  c.req(r.until(M::OFF,300) && r.pos[0]==5,"the move after COM:REF");
  c.traj(r,0,1);}}

#include "model_cue_rows.inc"

struct Entry {const char* id;const char* name;void(*fn)(Row&);};
static const Entry table[]={
 {"start-11","start-11_armed_no_pose_host_silent",start_11},
 {"start-13","start-13_arm_and_pose_after_park_without_ref",start_13},
 {"start-16","start-16_rearm_then_pose_from_held_exact",start_16},
 {"start-20","start-20_rearm_then_park_exact_and_inexact",start_20},
 {"start-25","start-25_pose_refused_at_inexact_held_counts",start_25},
 {"start-27","start-27_start_refused_with_estop_in",start_27},
 {"start-29","start-29_start_refused_counts_moved_or_off_reference",start_29},
 {"start-31","start-31_start_refused_wrong_token_or_stale_arm_id",start_31},
 {"start-33","start-33_pose_park_rearm_in_a_phase_that_cannot_start",start_33},
 {"start-38","start-38_count_move_start_unchanged",start_38},
 {"start-39","start-39_count_track_start_unchanged",start_39},
 {"stop-and-loss-03","stop-and-loss-03_park_in_pose_run_and_takeover",stop_03},
 {"stop-and-loss-07","stop-and-loss-07_park_at_rest_armed_at_reference",stop_07},
 {"stop-and-loss-13","stop-and-loss-13_host_silent_250ms_parks_and_ends",stop_13},
 {"stop-and-loss-16","stop-and-loss-16_park_deadline_timeout",stop_16},
 {"stop-and-loss-24","stop-and-loss-24_host_lost_armed_at_reference",stop_24},
 {"stop-and-loss-26","stop-and-loss-26_host_lost_in_move_track_arming",stop_26},
 {"stop-and-loss-30","stop-and-loss-30_hard_stop_in_pose_run_held_vs_fault",stop_30},
 {"stop-and-loss-33","stop-and-loss-33_hard_causes_during_parking",stop_33},
 {"stop-and-loss-36","stop-and-loss-36_estop_or_stop_while_armed",stop_36},
 {"stop-and-loss-40","stop-and-loss-40_held_guarantee_lost",stop_40},
 {"stop-and-loss-42","stop-and-loss-42_stop_while_off_held_fault",stop_42},
 {"stop-and-loss-46","stop-and-loss-46_idle_reference_dropped",stop_46},
 {"return-and-rejoin-18","return-and-rejoin-18_host_returns_in_host_lost_park",rejoin_18},
 {"return-and-rejoin-19","return-and-rejoin-19_wrong_arm_id_pose_in_park",rejoin_19},
 {"return-and-rejoin-20","return-and-rejoin-20_wrong_token_pose_in_park",rejoin_20},
 {"return-and-rejoin-21","return-and-rejoin-21_keep_only_in_park",rejoin_21},
 {"return-and-rejoin-22","return-and-rejoin-22_poses_in_commanded_park",rejoin_22},
 {"return-and-rejoin-23","return-and-rejoin-23_return_in_settle_window",rejoin_23},
 {"return-and-rejoin-24","return-and-rejoin-24_return_after_park_completed",rejoin_24},
 {"return-and-rejoin-25","return-and-rejoin-25_ten_loss_return_cycles",rejoin_25},
 {"return-and-rejoin-26","return-and-rejoin-26_return_around_park_deadline",rejoin_26},
 {"return-and-rejoin-27","return-and-rejoin-27_return_with_estop_in",rejoin_27},
 {"start-x10","start-x10_arm_and_rearm_failures_by_reason",x_arm_fail},
 {"start-x11","start-x11_ref_arm_disarm_in_every_phase",x_ref_arm_disarm},
 {"start-x12","start-x12_each_command_guard_alone",x_guards},
 {"stop-and-loss-x10","stop-and-loss-x10_stop_estop_host_loss_in_rearm_steps",x_rearm_steps},
 {"stop-and-loss-x11","stop-and-loss-x11_faults_while_armed_at_held_counts",x_armed_away},
 {"stop-and-loss-x12","stop-and-loss-x12_count_move_faults_by_name",x_move_faults},
 R14_MODEL_CUE_CASES
};
int main(int argc,char** argv){
 initDefaultStewartConfig(&cfg);cfg.virtual_gear=2.0f;computeStepsPerDegree(&cfg);
 calculateAllServoAngles(ZERO,&cfg,home_rad);
 int32_t z[6];
 if(std::fabs(cfg.steps_per_degree-694.4445f)>=0.01f || ik(ZERO,z)!=0 || peak(ZERO)!=0 || peak(P20)<2000 || peak(P20)>7000 ||
    ik(Q12,z)!=0 || ik(Q3,z)!=0 || peak(Q12)<1000 || peak(Q3)<300){std::fprintf(stderr,"FAIL kinematics setup\n");return 2;}
 static_assert(M::OFF==0 && M::FAULT==6 && M::TRACKING==7 && M::PARKING==8 && M::HELD==9,"phase numbers moved");
 int failed=0,ran=0,checks=0;
 for(const Entry& e:table){
  if(argc>1 && std::strcmp(argv[1],e.id))continue;
  Row row{e.id,e.name};
  try{e.fn(row);}
  catch(const std::exception& x){row.req(false,x.what());}
  row.print();++ran;checks+=row.checks;if(row.fails)++failed;}
 std::printf("%s r14 engage scenarios (model layer): %d of %d rows passed, %d checks; counts: P20 %ld, Q12 %ld, P5 %ld, Q3 %ld\n",
  failed || !ran?"FAIL":"PASS",ran-failed,ran,checks,(long)peak(P20),(long)peak(Q12),(long)peak(P5),(long)peak(Q3));
 return failed || !ran?1:0;}
