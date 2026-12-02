// Rev 11 rows of the start / stop / return matrix at the model layer: the production
// CommissionModel, PoseStage and CueStage through the rig's copy of the kind 11 / kind 12 glue
// (Rig::raw, Rig::cue_cfg, the stream kind of an arm). Included by
// test_r14_engage_scenarios_model.cpp after its rows.
//
// Two kinds of row:
//  - raw<row>: a row of the pose matrix run unchanged with every pose sent as its COM:RAW
//    frame, preset off at gain 1 (g_raw). The pose constants are replaced by the poses of
//    their nearest frames first, so the exact count checks of the row hold.
//  - mc_*: rows of their own (refusals, mixing, washout presets, index breaks, soft limit).
// The COM:RAW / COM:CUE / COM:CUEDRY text and the real glue are the plant layer's.
struct RawOn {
 float keep[4][6];long frames0;
 RawOn(){
  float* p[4]={P20,Q12,P5,Q3};
  for(int k=0;k<4;++k){std::memcpy(keep[k],p[k],sizeof(keep[k]));snap(keep[k],p[k]);}
  g_raw=true;frames0=g_raw_frames;}
 ~RawOn(){float* p[4]={P20,Q12,P5,Q3};for(int k=0;k<4;++k)std::memcpy(p[k],keep[k],sizeof(keep[k]));g_raw=false;}
};
template<void(*F)(Row&)> static void raw(Row& c){
 RawOn on;const long bad0=g_raw_bad;
 F(c);
 c.req(g_raw_frames>on.frames0,"raw mode: no frame went through the cue stage");
 c.req(g_raw_bad==bad0,"raw mode: the cue stage refused a frame");}

static int32_t log_step(const Rig& r,size_t from){
 int32_t d=0;
 for(size_t k=std::max<size_t>(from,1);k<r.log.size();++k)for(int i=0;i<6;++i)d=std::max(d,std::abs(r.log[k][i]-r.log[k-1][i]));
 return d;}
static int32_t log_peak(const Rig& r){int32_t d=0;for(int i=0;i<6;++i)d=std::max(d,std::abs(r.pos[i]));return d;}
// Frames by hand: one every 20 ms.
struct Feed {
 Rig& r;uint32_t n=0;Frame last={0,0,0,0,0,0};long refused=0;
 explicit Feed(Rig& rig):r(rig){}
 bool frame(const Frame& f,int skip=0){
  n+=1u+uint32_t(skip);last=f;
  const bool ok=r.raw(TOKEN,r.m.arm_id,n,f,20);
  if(!ok)++refused;
  r.run(20);return ok;}
 void hold(const Frame& f,int ms){for(int k=0;k<ms/20;++k)frame(f);}
 void sine(int amp_mpct,int frames=325,int skip_every=0){
  Frame f={0,0,0,0,0,0};
  for(int i=1;i<=frames;){
   int skip=0;
   if(skip_every && i%skip_every==0 && i+2<=frames)skip=2;
   i+=skip;
   const double w=i<200?0.5-0.5*std::cos(3.14159265358979*i/200.0):1.0;
   f[2]=lround(w*amp_mpct*std::sin(2*3.14159265358979*i/100.0));
   frame(f,skip);++i;}}
};
static bool cue_armed(Rig& r,int preset,float gain,float lim=100.0f){
 return r.cue_cfg(cue_tune_of(preset,0,0,0),1) && r.cue_cfg(cue_tune_of(0,gain,lim,50)) && r.to_armed();}

// start-c01: zero frames until RUN (nothing moves), then a profile through a washout preset.
static void mc_start01(Row& c){
 for(int preset:{2,4}){
  Rig r;c.req(cue_armed(r,preset,0.5f),"setup: cue set and armed");
  Feed h(r);const Frame z={0,0,0,0,0,0};
  h.hold(z,r.tune.in_ms+100);
  c.req(r.m.phase==M::TRACKING && r.m.pose_mode && r.stage.eng==PoseStage::RUN && is(r.m.reason,"TRACKING_POSE_IK"),"pre-roll did not reach RUN");
  c.req(r.zero() && r.flat(0),"REFERENCE: a count left 0 during the pre-roll");
  const size_t at=r.log.size();
  h.sine(10000);
  c.req(h.refused==0 && r.m.phase==M::TRACKING && r.stage.eng==PoseStage::RUN,"the profile was refused or left RUN");
  c.req(r.stage.gaps==0 && r.stage.jumps==0 && r.stage.rejoins==0,"stage counters");
  c.req(r.cue.primes==1 && r.cue.bad==0 && r.cue.skips==0 && r.cue.frames==h.n,"cue counters");
  c.req(log_peak(r)>50,"setup: the profile did not move the counts");
  c.req(log_step(r,at)<=r.tune.rate/1000 && !r.clamped,"a period stepped beyond the rate cap, or clamped");
  const uint32_t id=r.m.arm_id;
  c.req(r.park(TOKEN,id) && r.m.phase==M::PARKING,"park refused");
  for(int k=0;k<(r.tune.out_ms+200)/20 && r.m.phase==M::PARKING;++k)h.frame(h.last);
  c.req(r.m.phase==M::OFF && r.zero() && r.m.referenced && is(r.m.reason,"PARKED_REFERENCE_KEPT"),"end state");
  c.state(r);++c.rigs;c.moved=true;c.used_defaults=true;}}

static void mc_start02(Row& c){Rig r;c.req(running(r,Q12),"far first frame did not ease in to RUN on its pose");c.req(r.stage.jumps==0 && r.stage.gaps==0 && r.cue.primes==1 && r.rejected==0,"counters");c.traj(r,peak(Q12));}
// start-c03: COM:RAW is refused until the cue gain has been set; no scales, no frames.
static void mc_start03(Row& c){
 {Rig r;c.req(r.to_armed(),"setup");const uint32_t id=r.m.arm_id;const Frame f=frame_of(P5);
  c.req(!r.cue_set && !r.raw(TOKEN,id,1,f) && r.m.phase==M::ARMED && r.stream==0 && !r.pose_on,"a frame was taken before the cue was set");
  c.req(!r.cue_cfg(cue_tune_of(4,0,0,0),1) && !r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && !r.cue_set,"cue settings were taken while armed");
  c.req(!r.raw(TOKEN,id,2,f) && r.m.phase==M::ARMED,"a frame was taken after refused cue settings");
  r.run(100);c.req(r.zero() && r.flat(0) && r.stops==0,"something moved");
  c.req(r.host_on(P5) && r.m.phase==M::TRACKING && r.stream==8,"COM:POSE no longer starts a run");
  r.run(r.tune.in_ms+50);c.req(r.on(P5),"pose run");c.traj(r,peak(P5));}
 {Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && r.cue_set && r.to_armed(),"setup");
  r.scales_ok=false;
  c.req(!r.raw(TOKEN,r.m.arm_id,1,frame_of(P5)) && r.m.phase==M::ARMED,"a frame was taken with no axis scales");
  r.scales_ok=true;
  c.req(r.raw(TOKEN,r.m.arm_id,1,frame_of(P5)) && r.m.phase==M::TRACKING && r.stream==11,"a frame was refused with the cue set");
  c.traj(r,peak(P5));}
 {Rig r;
  c.req(!r.cue_cfg(cue_tune_of(0,2.5f,100.0f,50)) && !r.cue_cfg(cue_tune_of(0,1.0f,5.0f,50)) && !r.cue_cfg(cue_tune_of(0,1.0f,100.0f,30)) &&
        !r.cue_cfg(cue_tune_of(0,1.0f,100.0f,250)) && !r.cue_cfg(cue_tune_of(7,0,0,0),1) && !r.cue_set,"cue settings out of bounds were taken");
  c.traj(r,0);}}

// start-c04: one arm streams poses or frames, not both.
static void mc_start04(Row& c){
 float p5[6];snap(P5,p5);
 {Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && r.to_armed(),"setup");const uint32_t id=r.m.arm_id;
  Feed h(r);h.hold(frame_of(p5),r.tune.in_ms+60);
  c.req(r.stream==11 && r.on(p5),"raw run");
  const PoseInput before=r.pin;
  c.req(!r.pose(TOKEN,id,Q3) && r.stream==11 && r.pin.seq==before.seq,"COM:POSE was taken in an arm that streams frames");
  h.hold(frame_of(p5),200);
  c.req(r.on(p5) && r.stage.jumps==0 && r.stage.gaps==0 && h.refused==0,"the refused pose disturbed the raw run");
  c.traj(r,peak(p5));}
 {Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && running(r,P5),"setup");const uint32_t id=r.m.arm_id;
  const uint32_t seq=r.pin.seq;
  c.req(r.stream==8 && !r.raw(TOKEN,id,1,frame_of(Q3)) && r.pin.seq==seq && r.cue.frames==0,"COM:RAW was taken in an arm that streams poses");
  r.run(200);c.req(r.on(P5) && r.stage.jumps==0,"the refused frame disturbed the pose run");
  // The next arm may stream the other kind.
  c.req(r.park(TOKEN,id),"park");r.host_gone();r.keepalive=true;
  c.req(r.until(M::OFF,r.tune.out_ms+400) && r.zero(),"parked");
  c.req(r.arm_ok() && r.raw(TOKEN,r.m.arm_id,1,frame_of(p5)) && r.stream==11 && r.m.phase==M::TRACKING,"the next arm did not take frames");
  c.traj(r,peak(P5));}}

// start-c05: cue settings are refused while a run is active and used by the next start.
static void mc_start05(Row& c){
 Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && r.to_armed(),"setup");
 float p5[6];snap(P5,p5);
 c.req(!r.cue_cfg(cue_tune_of(0,0.5f,50.0f,50)) && !r.cue_cfg(cue_tune_of(4,0,0,0),1) && r.cue_tune.gain==1.0f && r.cue_tune.preset==0,"cue settings taken while armed");
 Feed h(r);h.hold(frame_of(p5),r.tune.in_ms+60);
 c.req(r.on(p5),"raw run");
 c.req(!r.cue_cfg(cue_tune_of(0,0.5f,50.0f,50)) && !r.cue_cfg(cue_tune_of(4,0,0,0),1) && r.cue_tune.gain==1.0f && r.cue.tune.gain==1.0f,"cue settings taken in a run");
 const uint32_t id=r.m.arm_id;
 c.req(r.park(TOKEN,id),"park");
 c.req(!r.cue_cfg(cue_tune_of(0,0.5f,50.0f,50)),"cue settings taken in a park");
 c.req(r.until(M::OFF,r.tune.out_ms+400) && r.zero(),"parked");
 c.req(r.cue_cfg(cue_tune_of(0,0.5f,50.0f,50)) && r.cue_tune.gain==0.5f,"cue settings refused between runs");
 c.req(r.arm_ok(),"second arm");
 Feed g(r);g.hold(frame_of(p5),r.tune.in_ms+60);
 c.req(r.cue.tune.gain==0.5f && r.cue.primes==1 && r.stage.eng==PoseStage::RUN,"the next start did not use the new settings");
 float half[6];for(int i=0;i<6;++i)half[i]=p5[i]*0.5f;
 int32_t want[6];ik(half,want);bool nearh=true;
 for(int i=0;i<6;++i)if(std::abs(r.pos[i]-want[i])>3)nearh=false;
 c.req(nearh,"gain 0.5 did not halve the pose");
 c.traj(r,peak(p5));}

// start-c08: three axes in the mask.
static void mc_start08(Row& c){
 Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && r.to_armed(0x15),"setup");
 float p5[6];snap(P5,p5);int32_t want[6];ik(p5,want);
 Feed h(r);h.hold(frame_of(p5),r.tune.in_ms+60);
 bool ok=r.stage.eng==PoseStage::RUN && h.refused==0;
 for(int i=0;i<6;++i)if(r.pos[i]!=(((0x15>>i)&1)?want[i]:0))ok=false;
 c.req(ok,"masked raw run is not on IK(pose) on the driven arms and 0 on the others");
 bool others=true;for(const auto& L:r.log)for(int i=0;i<6;++i)if(!((0x15>>i)&1) && L[i]!=0)others=false;
 c.req(others,"REFERENCE: an arm outside the mask moved");
 c.traj(r,peak(p5));}

// stop-and-loss-c02: a pause shorter than the gap.
static void mc_stop02(Row& c){
 Rig r;c.req(running(r,P20),"setup");
 r.streaming=false;r.run(60);
 c.req(r.m.phase==M::TRACKING && r.stage.eng==PoseStage::RUN,"a 60 ms pause left RUN");
 c.req(r.host_on(P20),"frames refused after the pause");r.run(300);
 c.req(r.on(P20) && r.stage.gaps==0 && r.stage.jumps==0 && r.stage.rejoins==0 && r.rejected==0 && r.cue.primes==1,"counters after a short pause");
 c.traj(r,peak(P20));}

// stop-and-loss-c04: a frame whose pose steps beyond the jump limit.
static void mc_stop04(Row& c){
 Rig r;c.req(running(r,P20),"setup");
 float j[6]={0,0,28,0,0,0};snap(j,j);
 int32_t held[6];ik(P20,held);
 c.req(r.host_on(j),"the jump frame was refused by the model");
 r.run(5);
 // Build 41 (was: the jump eases out, RAMP_OUT): the jump holds (HOLD) where the counts were.
 c.req(r.stage.jumps==1 && r.stage.eng==PoseStage::HOLD && r.stage.frozen,"a far frame was not taken as a jump");
 bool nearp=true;for(int i=0;i<6;++i)if(std::abs(r.pos[i]-held[i])>std::abs(held[i])/50+3)nearp=false;
 c.req(nearp,"NO SNAP: the jump frame moved the counts");
 r.run(r.tune.out_ms/2+r.tune.in_ms+500);
 c.req(r.on(j) && r.stage.rejoins==1 && r.stage.gaps==0 && r.m.phase==M::TRACKING && r.rejected==0,"no rejoin on the far frame");
 c.traj(r,peak(P20)+peak(j));}

// stop-and-loss-c05: indices stepped over inside the gap: interpolated, no prime, no jump.
static void mc_stop05(Row& c){
 Rig r;c.req(cue_armed(r,4,0.5f),"setup");
 Feed h(r);const Frame z={0,0,0,0,0,0};
 h.hold(z,r.tune.in_ms+100);
 const size_t at=r.log.size();
 h.sine(10000,325,10);
 c.req(h.refused==0 && r.cue.skips>0 && r.cue.primes==1 && r.cue.bad==0,"stepped-over indices were not interpolated without a prime");
 c.req(r.m.phase==M::TRACKING && r.stage.eng==PoseStage::RUN && r.stage.gaps==0 && r.stage.jumps==0,"the run was disturbed");
 c.req(log_step(r,at)<=r.tune.rate/1000 && !r.clamped,"a period stepped beyond the rate cap, or clamped");
 c.state(r);++c.rigs;c.moved=true;c.used_defaults=true;}

// stop-and-loss-c06: an index that does not advance is dropped; a prime inside a run reaches the
// pose stage as a stream gap, never as a pose step.
static void mc_stop06(Row& c){
 {// preset off, index back: dropped, nothing moves
  Rig r;c.req(cue_armed(r,0,1.0f),"setup");float p5[6];snap(P5,p5);
  Feed h(r);h.hold(frame_of(p5),r.tune.in_ms+60);
  c.req(r.on(p5),"raw run");const size_t at=r.log.size();
  h.n-=3;h.hold(frame_of(p5),200);
  c.req(r.cue.primes==1 && r.cue.dups==3 && h.refused==0,"index back: the frames were not dropped");
  c.req(r.on(p5) && r.flat(at) && r.stage.jumps==0 && r.stage.gaps==0,"NO SNAP: dropped frames moved the counts");
  c.traj(r,peak(p5));}
 {// washout, output far from its steady state, index back: dropped, the run goes on
  Rig r(short_tune());c.req(cue_armed(r,4,1.0f),"setup");
  Feed h(r);const Frame z={0,0,0,0,0,0};
  h.hold(z,r.tune.in_ms+100);h.sine(60000);
  c.req(r.stage.eng==PoseStage::RUN && r.stage.jumps==0 && r.stage.gaps==0,"setup: the sine itself was refused");
  const int32_t before=log_peak(r);const size_t at=r.log.size();
  const Frame crest=h.last;
  h.n-=2;c.req(h.frame(crest),"the frame with the index back was refused by the model");
  --h.n;c.req(h.frame(crest),"the frame with a repeated index was refused by the model");
  c.req(r.cue.primes==1 && r.cue.dups==2,"index back primed the filters");
  c.req(r.stage.jumps==0 && r.stage.eng==PoseStage::RUN,"a dropped frame disturbed the stage");
  h.n+=1;h.hold(crest,400);
  c.req(r.stage.eng==PoseStage::RUN && r.stage.gaps==0 && r.stage.jumps==0 && r.stage.rejoins==0 && r.m.phase==M::TRACKING,"the run was disturbed");
  c.req(before>1000 && log_step(r,at)<=r.tune.rate/1000 && !r.clamped,"a period stepped beyond the rate cap, or clamped");
  c.state(r);++c.rigs;c.moved=true;}
 for(int big=1;big>=0;--big){// washout, index eleven ahead in time: a prime inside the run
  Rig r(short_tune());c.req(cue_armed(r,4,big?1.0f:0.5f),"setup");
  Feed h(r);const Frame z={0,0,0,0,0,0};
  h.hold(z,r.tune.in_ms+100);h.sine(big?60000:10000);
  c.req(r.stage.eng==PoseStage::RUN && r.stage.jumps==0 && r.stage.gaps==0,"setup: the sine itself was refused");
  const size_t at=r.log.size();
  const Frame crest=h.last;
  c.req(h.frame(crest,10),"the frame eleven ahead was refused by the model");
  c.req(r.cue.primes==2 && r.cue.held==1,"the frame of a prime inside a run was not withheld");
  c.req(r.stage.jumps==0 && r.stage.eng==PoseStage::RUN,"the pose of the prime reached the stage");
  c.req(log_step(r,at)<=std::max(log_step(r,at-40),1)+4,"NO SNAP: the prime changed the speed of the counts");
  for(int k=0;k<(r.tune.in_ms+r.tune.out_ms+1000)/20 && !(r.stage.rejoins==1 && r.stage.eng==PoseStage::RUN && r.stage.g.r==0);++k)h.frame(crest);
  c.req(r.stage.eng==PoseStage::RUN && r.stage.rejoins==1 && r.stage.gaps==1 && r.stage.jumps==0 && r.m.phase==M::TRACKING,"the prime was not eased as a stream gap");
  c.req(r.cue.held>=5 && h.refused==0,"frames after the prime were not withheld over the gap time");
  h.hold(crest,200);
  c.req(log_peak(r)<=2,"after the prime a constant frame did not settle at its steady state");
  c.req(log_step(r,at)<=r.tune.rate/1000 && !r.clamped,"a period stepped beyond the rate cap, or clamped");
  c.state(r);++c.rigs;c.moved=true;}
 {// a stream whose interval is not the period of the cue filters is refused
  Rig r;c.req(r.cue_cfg(cue_tune_of(4,0,0,0),1) && r.cue_cfg(cue_tune_of(0,0.117f,100.0f,100)) && r.to_armed(),"setup");
  Feed h(r);const Frame f={0,0,1000,0,0,0};
  h.hold(f,100);
  c.req(h.refused==5 && r.cue.frames==0 && r.m.phase==M::ARMED,"20 ms frames were taken with the cue filters set for 100 Hz");}}

// stop-and-loss-c08: the cue output reaches the soft limit.
static void mc_stop08(Row& c){
 Rig r(short_tune());c.req(cue_armed(r,0,1.0f,10.0f),"setup");
 Feed h(r);Frame f={0,0,0,0,0,0};
 h.hold(f,r.tune.in_ms+100);
 const Frame lim={0,0,10000,0,0,0};float pl[6];frame_pose(lim,pl);const int32_t top=peak(pl);
 bool bounded=true,mono=true;int32_t prev=0;
 for(int i=1;i<=300;++i){
  f[2]=i*100;h.frame(f);
  const int32_t a=log_peak(r);
  if(a>top+2)bounded=false;
  if(a<prev-1)mono=false;
  prev=a;}
 c.req(bounded,"the counts went beyond lim_pct of the axis scale");
 c.req(mono,"the soft limit is not monotonic");
 c.req(prev>top*8/10,"setup: the knee was not passed");
 c.req(r.cue.soft>0 && r.cue.bad==0 && r.cue.bound==0 && h.refused==0,"soft not counted");
 c.req(r.stage.eng==PoseStage::RUN && r.stage.jumps==0 && r.stage.gaps==0 && r.m.phase==M::TRACKING,"the run was disturbed");
 c.state(r);++c.rigs;c.moved=true;}

// stop-and-loss-c10 (model part): a cue output that is not finite is never forwarded. On the
// first frame of an arm there is no stage yet: fault CUE_OUTPUT_INVALID, nothing moves.
// (Malformed COM:RAW text is refused by the parser: plant layer.)
static void mc_stop10(Row& c){
 Rig r;c.req(r.cue_cfg(cue_tune_of(0,1.0f,100.0f,50)) && r.to_armed(),"setup");
 r.bad_scales=true;
 c.req(!r.raw(TOKEN,r.m.arm_id,1,frame_of(P5)),"a frame with no finite output was accepted");
 c.req(r.m.phase==M::FAULT && is(r.m.reason,"CUE_OUTPUT_INVALID") && r.stops==1 && !r.pose_on && r.cue.bad==1,"first frame with no finite output did not end in the fault");
 r.run(300);
 c.req(r.zero() && r.flat(0) && r.m.phase==M::FAULT,"something moved");
 c.traj(r,0);}

// cue-eq-01: frames with the preset off give the same counts, period by period, as the poses.
static void mc_eq(Row& c){
 RawOn snapped;g_raw=false;   // the snapped poses, sent as poses
 const auto drive=[&](Rig& r){
  bool ok=running(r,P20);
  ok=ok && r.host_on(Q12);r.run(5);r.run(r.tune.in_ms+r.tune.out_ms);
  r.host_gone();r.run(400);ok=ok && r.holding();r.run(r.tune.out_ms/2);   // build 41: a hold (was a host-lost park)
  r.keepalive=true;ok=ok && r.host_on(Q3);r.run(r.tune.out_ms/2+r.tune.in_ms+300);
  return ok;};
 Rig a;const bool oka=drive(a);
 g_raw=true;Rig b;const bool okb=drive(b);g_raw=false;
 c.req(oka && okb,"setup");
 c.req(b.cue.frames>0 && b.cue.bad==0 && a.cue.frames==0,"the frame run did not go through the cue stage");
 c.req(a.log==b.log,"counts of the frame stream differ from the counts of the pose stream");
 c.req(a.stage.gaps==b.stage.gaps && a.stage.jumps==b.stage.jumps && a.stage.rejoins==b.stage.rejoins && a.m.phase==b.m.phase,"counters or phase differ");
 c.traj(b,peak(P20)+peak(Q12));}

// cue-dry-01 (model part): a shadow cue stage on the same frames gives the same poses and
// leaves the live one alone. The COM:CUEDRY command is the plant layer's.
static void mc_dry(Row& c){
 Rig r(short_tune());c.req(cue_armed(r,2,0.5f),"setup");
 Feed h(r);const Frame z={0,0,0,0,0,0};
 CueStage dry;float scale[6];cue_scales(scale);dry.start(r.cue_tune,scale,int32_t(r.tune.gap_ms));
 bool same=true;Frame f=z;float q[6];
 for(int i=1;i<=250;++i){
  if(i>50){f[2]=lround(8000*std::sin(i*0.0628));f[0]=lround(5000*std::sin(i*0.031));}
  float pct[6];for(int k=0;k<6;++k)pct[k]=float(int32_t(f[k]))*1e-3f;
  h.frame(f);dry.feed(uint32_t(i),pct,int64_t(i)*20000,q);
  for(int k=0;k<6;++k)if(q[k]!=r.pin.in[k])same=false;}
 c.req(same,"the shadow cue stage differs from the live one");
 c.req(r.cue.frames==250 && dry.frames==250 && r.cue.primes==1 && h.refused==0,"counters");
 c.state(r);++c.rigs;c.moved=true;}

#define R14_MODEL_CUE_CASES \
 {"start-c01","start-c01_raw_preroll_first_frame_then_profile",mc_start01},\
 {"start-c02","start-c02_raw_far_first_frame_preset_off",raw<mc_start02>},\
 {"start-c03","start-c03_raw_refused_until_cue_set",mc_start03},\
 {"start-c04","start-c04_pose_and_raw_not_mixed_in_one_arm",mc_start04},\
 {"start-c05","start-c05_cue_config_refused_when_active_used_by_next_start",mc_start05},\
 {"start-c06","start-c06_second_raw_run_after_park_no_reference",raw<start_13>},\
 {"start-c07","start-c07_rearm_then_raw_from_held_counts",raw<start_16>},\
 {"start-c08","start-c08_partial_axis_mask_raw",mc_start08},\
 {"start-c09","start-c09_raw_wrong_token_or_arm_id",raw<start_31>},\
 {"stop-and-loss-c01","stop-and-loss-c01_park_from_raw_run",raw<stop_03>},\
 {"stop-and-loss-c02","stop-and-loss-c02_short_gap_rejoin_raw",raw<mc_stop02>},\
 {"stop-and-loss-c03","stop-and-loss-c03_host_lost_park_raw",raw<stop_13>},\
 {"stop-and-loss-c04","stop-and-loss-c04_raw_step_frame_is_jump",raw<mc_stop04>},\
 {"stop-and-loss-c05","stop-and-loss-c05_index_skip_within_gap",mc_stop05},\
 {"stop-and-loss-c06","stop-and-loss-c06_index_back_or_far_skip",mc_stop06},\
 {"stop-and-loss-c07","stop-and-loss-c07_stop_estop_fault_in_raw_run",raw<stop_30>},\
 {"stop-and-loss-c08","stop-and-loss-c08_soft_limit_reached",mc_stop08},\
 {"stop-and-loss-c09","stop-and-loss-c09_flapping_host_raw",raw<rejoin_25>},\
 {"stop-and-loss-c10","stop-and-loss-c10_malformed_raw_is_silence",mc_stop10},\
 {"return-and-rejoin-c01","return-and-rejoin-c01_return_during_host_lost_park_raw",raw<rejoin_18>},\
 {"return-and-rejoin-c02","return-and-rejoin-c02_return_far_frame_preset_off",raw<rejoin_24>},\
 {"return-and-rejoin-c03","return-and-rejoin-c03_raw_during_commanded_park_only_renews_lease",raw<rejoin_22>},\
 {"return-and-rejoin-c04","return-and-rejoin-c04_repeated_loss_and_return_raw",raw<rejoin_25>},\
 {"return-and-rejoin-c05","return-and-rejoin-c05_return_at_each_point_of_ramp_out_raw",raw<rejoin_26>},\
 {"cue-eq-01","cue-eq-01_raw_preset_off_equals_pose",mc_eq},\
 {"cue-dry-01","cue-dry-01_cuedry_matches_live",mc_dry},
