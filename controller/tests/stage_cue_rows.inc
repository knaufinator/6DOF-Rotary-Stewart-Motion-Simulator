// Rev 11 rows of the start / stop / return matrix at the stage layer: telemetry frames through
// r14::CueStage (the firmware's cue code) into r14::PoseStage, no model and no step engine.
// Included by test_r14_engage_scenarios_stage.cpp after its helpers.
//
// Two kinds of row:
//  - "raw mode" rows run a helper of the pose matrix unchanged, with every packet of the stream
//    going through a CueStage with the preset off at gain 1 (Hold routes through g_cue);
//  - washout rows drive a CueStage with a preset by hand (CueRun), 20 ms frames at hz 50.
// Rows that are decided by the model glue alone (refusals, token, mixing of streams, stop
// sources, COM:CUEDRY) cannot be expressed here: they get one thin check and say so in note.
using r14::CueStage;
using r14::CueTune;
using Frame=std::array<long,6>;

static void cue_scales(float scale[6]){AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&cfg,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
static CueTune cue_tune(int preset,float gain,float lim,int hz){CueTune t;t.preset=preset;t.gain=gain;t.lim_pct=lim;t.in_lp_hz=0;t.hz=hz;return t;}
// Pose of one frame with the preset off at gain 1 (no memory).
static void frame_pose(const Frame& f,float pose[6]){
 float scale[6],pct[6];cue_scales(scale);
 CueStage c;c.start(cue_tune(0,1.0f,100.0f,100),scale,100);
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
// The pose the firmware gets for the frame nearest to p: what a raw-mode row must be given.
static void snap(const float* p,float* q){frame_pose(frame_of(p),q);}

// Raw mode of Hold (see cue_hold in the main file).
static bool cue_hold(const float* p,float* q){
 const Frame f=frame_of(p);float pct[6];
 for(int i=0;i<6;++i)pct[i]=float(int32_t(f[i]))*1e-3f;
 g_cue_t+=10000;
 return g_cue->feed(++g_cue_n,pct,g_cue_t,q);}
struct RawMode {
 CueStage c;
 RawMode(){float scale[6];cue_scales(scale);c.start(cue_tune(0,1.0f,100.0f,100),scale,100);g_cue=&c;g_cue_n=0;g_cue_t=0;}
 ~RawMode(){g_cue=nullptr;}
};
static void cue_note(Case& c,const CueStage& q,const char* text){
 char t[200];std::snprintf(t,sizeof(t),"%s frames=%u primes=%u skips=%u soft=%u bound=%u bad=%u",text,q.frames,q.primes,q.skips,q.soft,q.bound,q.bad);
 c.note=t;}
static void raw_checks(Case& c,const RawMode& r,const char* text){
 c.req(r.c.frames>0,"raw mode: no packet went through the cue stage");
 c.req(r.c.bad==0 && r.c.soft==0 && r.c.bound==0,"raw mode: cue stage refused, limited or bounded a frame");
 cue_note(c,r.c,text);}

static float kCP[6],kCQ[6],kCFar[6],kCJump[6];   // snapped poses, set by cue_poses()
static void cue_poses(){
 static bool done=false;if(done)return;done=true;
 const float p[6]={0,0,20,0,0,0},q[6]={0,0,-10,0.01f,0,0},far_[6]={0,0,30,0.005f,0,0},j[6]={0,0,28,0,0,0};
 snap(p,kCP);snap(q,kCQ);snap(far_,kCFar);snap(j,kCJump);}

// A cue stage with a preset in front of the pose stage, frames at 20 ms (hz 50).
struct CueRun {
 Sim m;CueStage c;uint32_t n=0;int64_t t=0;float pose[6]={};
 CueRun(const PoseTune& pt,const CueTune& ct):m(pt){
  float scale[6];cue_scales(scale);c.start(ct,scale,int32_t(pt.gap_ms));m.interval=20000;}
 bool frame(const Frame& f,int skip=0){
  n+=1u+uint32_t(skip);float pct[6];
  for(int i=0;i<6;++i)pct[i]=float(int32_t(f[i]))*1e-3f;
  const bool ok=c.feed(n,pct,t,pose);
  if(ok && c.got==CueStage::FORWARD)m.send(pose);
  m.run_us(20000,none);t+=20000;
  return ok;}
 void hold(const Frame& f,int ms){for(int k=0;k<ms/20;++k)frame(f);}
 // Heave sine of 0.5 Hz faded in over 4 s, ending on a crest.
 void sine(int amp_mpct,int frames=325,int skip_every=0){
  Frame f={0,0,0,0,0,0};
  for(int i=1;i<=frames;){
   int skip=0;
   if(skip_every && i%skip_every==0 && i+2<=frames)skip=2;
   i+=skip;
   const double w=i<200?0.5-0.5*std::cos(3.14159265358979*i/200.0):1.0;
   f[2]=lround(w*amp_mpct*std::sin(2*3.14159265358979*i/100.0));
   frame(f,skip);++i;}
  last=f;}
 Frame last={0,0,0,0,0,0};
};

// start-c01: zero frames until RUN (nothing moves), then a profile through a washout preset.
static void start_c01(Case& c){
 for(int preset:{2,4}){
  PoseTune t;c.tune(t);
  CueRun r(t,cue_tune(preset,0.5f,100.0f,50));
  const Frame z={0,0,0,0,0,0};
  r.hold(z,t.in_ms+500);
  c.req(r.m.on(kHome) && r.m.s.g.x==1.0f,"pre-roll of zero frames did not reach RUN on home");
  bool still=true;for(const Rec& x:r.m.log)for(int i=0;i<6;++i)if(x.last[i]!=0 || x.want[i]!=0)still=false;
  c.req(still,"REFERENCE: a count left 0 during the pre-roll");
  c.first(first_out(r.m),0,"NO SNAP: the first period of the pre-roll moved");
  const size_t at=r.m.log.size();
  r.sine(10000);
  c.req(r.m.s.eng==PoseStage::RUN && r.m.following(),"END: not in RUN on IK(cue pose) after the profile");
  c.req(r.m.over>50,"setup: the profile did not move the counts");
  c.counters(r.m,0,0,0);
  c.req(r.c.primes==1 && r.c.bad==0 && r.c.skips==0,"cue stage: primes / bad / skips not 1 / 0 / 0");
  c.path(r.m,0,at,ease_bound(r.m,0,shape(kHome),t.in_ms),"pre-roll");
  c.path(r.m,at,r.m.log.size(),cap_bound(r.m),"profile");
  c.ended(r.m);cue_note(c,r.c,"washout");}
 c.ref="zero_kept_in_preroll";}

// start-c02: the first frame is far, preset off: eased in from 0 like a far first pose.
static void start_c02(Case& c){
 cue_poses();
 for(const PoseTune t:{PoseTune{},fast()}){
  c.tune(t);RawMode r;Sim m(t);
  m.periods(1,Hold{kCFar});
  c.first(first_out(m),rest_allow(m,double(peak(kCFar)),t.in_ms),"NO SNAP: the first period of a far first frame moved");
  to_run(c,m,kCFar);
  c.running(m,kCFar);c.counters(m,0,0,0);
  c.path(m,0,m.log.size(),ease_bound(m,0,shape(kCFar),t.in_ms));
  c.req(m.s.saturated==0 && m.s.clamped==0,"saturated or clamped");
  c.ended(m);raw_checks(c,r,"preset_off");}
 c.ref="eased_from_0";}

// start-c06 (stage part): commanded park from a raw run, then a new start of the stage.
static void start_c06(Case& c){
 cue_poses();PoseTune t=fast();c.tune(t);RawMode r;Sim m(t);
 to_run(c,m,kCP);
 m.in.park=true;m.run(t.out_ms+40,Hold{kCP});
 c.parked(m);
 const int32_t zero[6]={};
 m.in=PoseInput{};m.s.start(t,zero,m.mask);m.phase=m.now;
 const size_t at=m.log.size();
 m.run(t.in_ms+500,Hold{kCQ});
 c.running(m,kCQ);c.counters(m,0,0,0);
 c.path(m,at,m.log.size(),ease_bound(m,0,shape(kCQ),t.in_ms));
 c.ended(m);raw_checks(c,r,"preset_off, second start of the stage");}

// start-c07: a raw stream after a re-arm with the counts held off home.
static void start_c07(Case& c){
 cue_poses();
 for(const PoseTune t:{PoseTune{},fast()}){
  c.tune(t);RawMode r;Sim m(t,kHeld);
  m.periods(1,Hold{kCP});
  c.first(first_out(m,kHeld),1+rest_allow(m,double(held_max(kHeld)+peak(kCP)),t.in_ms),"NO SNAP: the first period after a re-arm moved off the held counts");
  m.run(t.in_ms+500,Hold{kCP});
  c.running(m,kCP);
  c.path(m,0,m.log.size(),ease_bound(m,double(held_max(kHeld)),shape(kCP),t.in_ms));
  c.ended(m);raw_checks(c,r,"preset_off");}
 c.ref="B=held_counts";}

// start-c08: a mask of three axes.
static void start_c08(Case& c){
 cue_poses();PoseTune t=fast();c.tune(t);RawMode r;Sim m(t,nullptr,0x15);
 to_run(c,m,kCP);
 bool undriven=true;for(const Rec& x:m.log)for(int i=0;i<6;++i)if(!((0x15>>i)&1) && x.last[i]!=0)undriven=false;
 c.req(undriven,"REFERENCE: an axis outside the mask moved");
 c.running(m,kCP);c.counters(m,0,0,0);
 c.path(m,0,m.log.size(),ease_bound(m,0,shape(kCP),t.in_ms));
 c.ended(m);raw_checks(c,r,"preset_off mask=0x15");}

// stop-and-loss-c01: commanded park from a raw run.
static void stop_c01(Case& c){
 cue_poses();
 for(const PoseTune t:{PoseTune{},fast()}){
  c.tune(t);RawMode r;Sim m(t);
  to_run(c,m,kCP);const size_t at=m.log.size()-10;
  m.in.park=true;m.run(t.out_ms+40,Hold{kCP});
  c.parked(m);c.counters(m,0,0,0);
  c.path(m,at,m.log.size(),ease_bound(m,0,shape(kCP),t.out_ms));
  c.ended(m);raw_checks(c,r,"preset_off");}
 c.ref="home";}

// stop-and-loss-c02: a pause shorter than the gap, then the stream goes on.
static void stop_c02(Case& c){
 cue_poses();PoseTune t;c.tune(t);RawMode r;Sim m(t);
 to_run(c,m,kCP);
 m.quiet(int(t.gap_ms)/2);
 m.phase=m.now;m.run(500,Hold{kCP});
 c.running(m,kCP);c.counters(m,0,0,0);
 c.path(m,0,m.log.size(),ease_bound(m,0,shape(kCP),t.in_ms));
 c.ended(m);raw_checks(c,r,"preset_off");}

// stop-and-loss-c03: the frames stop. Build 41 (was: a frozen ramp out to home): the stage holds the frozen pose,
// the counts stand at IK(pose) for as long as the frames stay away.
static void stop_c03(Case& c){
 cue_poses();
 for(const PoseTune t:{PoseTune{},fast()}){
  c.tune(t);RawMode r;Sim m(t);
  to_run(c,m,kCP);const size_t at=m.log.size()-10;
  const Rec was=m.log.back();
  m.quiet(int(t.gap_ms)+t.out_ms+100);
  c.settled(m);c.counters(m,1,0,0);
  c.req(m.log.back().last==was.last && m.log.back().want==was.want,"build 41: the counts moved when the frames stopped");
  c.path(m,at,m.log.size(),ease_bound(m,0,shape(kCP),t.out_ms));
  c.ended(m);raw_checks(c,r,"preset_off");}
 c.ref="held";}

// stop-and-loss-c04: a frame that steps the pose beyond the jump limit.
static void stop_c04(Case& c){
 cue_poses();
 {RawMode r;jump_in(c,PoseTune{},0,kCP,kCJump);raw_checks(c,r,"preset_off");}
 {RawMode r;jump_in(c,fast(),0,kCP,kCJump);}
 {RawMode r;jump_in(c,fast(),1,kCP,kCJump);}
 c.ref="jump_frame_not_applied";}

// stop-and-loss-c05: frame indices stepped over inside the gap: interpolated, no prime, no jump.
static void stop_c05(Case& c){
 PoseTune t;c.tune(t);
 CueRun r(t,cue_tune(4,0.5f,100.0f,50)),whole(t,cue_tune(4,0.5f,100.0f,50));
 const Frame z={0,0,0,0,0,0};
 r.hold(z,t.in_ms+500);whole.hold(z,t.in_ms+500);
 const size_t at=r.m.log.size();
 r.sine(10000,325,10);whole.sine(10000,325,0);
 c.req(r.c.skips>0 && r.c.primes==1 && r.c.bad==0,"cue stage: stepped-over indices were not interpolated without a prime");
 c.req(r.m.s.eng==PoseStage::RUN && r.m.following(),"END: not in RUN on IK(cue pose)");
 c.counters(r.m,0,0,0);
 // Linear interpolation of a 0.5 Hz sine over 3 frames: the end pose is close to the stream
 // that lost nothing.
 double d=0;for(int i=0;i<6;++i)d=std::max(d,double(std::fabs(r.pose[i]-whole.pose[i])));
 c.req(d<0.05,"the cue output with interpolated frames is not near the output of the whole stream");
 c.path(r.m,at,r.m.log.size(),cap_bound(r.m),"profile with skips");
 c.ended(r.m);cue_note(c,r.c,"washout");}

// stop-and-loss-c06: an index that does not advance is dropped; an index too far ahead primes the
// filters, and that break reaches the pose stage as a stream gap (eased, rejoined at gain 0),
// never as a pose step.
static void stop_c06(Case& c){
 cue_poses();
 {// preset off, index back: three frames dropped, nothing moves
  PoseTune t=fast();t.gap_ms=100;c.tune(t);
  CueRun r(t,cue_tune(0,1.0f,100.0f,50));
  const Frame f=frame_of(kCP);
  r.hold(f,t.in_ms+500);
  c.req(r.m.on(kCP),"setup: not in RUN on the frame's pose");
  const size_t at=r.m.log.size();
  r.n-=3;r.hold(f,200);
  c.req(r.c.primes==1 && r.c.dups==3 && r.c.held==0,"index back: the frames were not dropped");
  bool same=true;for(size_t k=at;k<r.m.log.size();++k)if(r.m.log[k].last!=r.m.log[at-1].last)same=false;
  c.req(same && r.m.on(kCP),"NO SNAP: dropped frames moved the counts");
  c.counters(r.m,0,0,0);}
 {// washout, output far from its steady state, index back and repeated: dropped, the run goes on
  PoseTune t=fast();t.gap_ms=100;c.tune(t);
  CueRun r(t,cue_tune(4,1.0f,100.0f,50));
  const Frame z={0,0,0,0,0,0};
  r.hold(z,t.in_ms+500);
  r.sine(60000);
  c.req(r.m.s.eng==PoseStage::RUN && r.m.s.jumps==0 && r.m.s.gaps==0,"setup: the sine itself was refused");
  float held[6];std::memcpy(held,r.m.s.s,sizeof(held));
  const size_t at=r.m.log.size();
  r.n-=2;r.frame(r.last);--r.n;r.frame(r.last);
  c.req(r.c.primes==1 && r.c.dups==2 && r.c.got==CueStage::DUP,"index back primed the filters");
  c.req(r.m.s.jumps==0 && r.m.s.eng==PoseStage::RUN && !r.m.s.frozen,"a dropped frame disturbed the stage");
  c.req(r.m.pose_is(held),"REFERENCE: a dropped frame changed the stage's pose");
  r.n+=1;r.hold(r.last,400);
  c.req(r.c.primes==1 && r.m.s.eng==PoseStage::RUN && r.m.following(),"END: not on IK(cue pose) after the dropped frames");
  c.counters(r.m,0,0,0);
  c.path(r.m,at,r.m.log.size(),cap_bound(r.m),"dropped frames");
  c.ended(r.m);cue_note(c,r.c,"washout");}
 for(int big=1;big>=0;--big){// washout, index eleven ahead in time: a prime inside the run
  PoseTune t=fast();t.gap_ms=100;c.tune(t);
  CueRun r(t,cue_tune(4,big?1.0f:0.5f,100.0f,50));
  const Frame z={0,0,0,0,0,0};
  r.hold(z,t.in_ms+500);
  r.sine(big?60000:10000);
  c.req(r.m.s.eng==PoseStage::RUN && r.m.s.jumps==0 && r.m.s.gaps==0,"setup: the sine itself was refused");
  float held[6];std::memcpy(held,r.m.s.s,sizeof(held));
  const size_t at=r.m.log.size();const long before=Case::delta(r.m,at-1);
  r.frame(r.last,10);
  c.req(r.c.primes==2 && r.c.got==CueStage::HELD && r.c.held==1,"the frame of a prime inside a run was not withheld");
  c.req(r.m.s.jumps==0 && r.m.s.eng==PoseStage::RUN,"the pose of the prime reached the stage");
  c.req(r.m.pose_is(held),"REFERENCE: the pose of the prime was applied");
  c.first(Case::delta(r.m,at),before+ease_bound(r.m,double(r.m.over),shape(kHome),std::min(t.in_ms,t.out_ms)).dd,"NO SNAP: the prime changed the speed of the counts");
  bool jumped=false;
  for(int k=0;k<(t.in_ms+t.out_ms+1000)/20 && !(r.m.s.rejoins==1 && r.m.s.eng==PoseStage::RUN && r.m.s.g.r==0);++k){r.frame(r.last);if(r.m.s.jumps)jumped=true;}
  c.req(!jumped,"the pose stage judged the prime by its jump limit");
  c.req(r.m.s.eng==PoseStage::RUN && r.m.following(),"END: no rejoin after the prime");
  c.req(r.c.held>=5 && !r.c.holding(),"frames after the prime were not withheld over the gap time");
  c.counters(r.m,1,0,1);
  c.path(r.m,at,r.m.log.size(),cap_bound(r.m),"prime");
  c.ended(r.m);cue_note(c,r.c,"washout");}
 c.ref="index_back_dropped;prime_inside_run_is_a_stream_gap_never_a_pose_step";}

// stop-and-loss-c08: the cue output reaches the soft limit: bounded, monotonic, no jump.
static void stop_c08(Case& c){
 PoseTune t=fast();c.tune(t);
 CueRun r(t,cue_tune(0,1.0f,10.0f,50));
 float scale[6];cue_scales(scale);
 Frame f={0,0,0,0,0,0};
 r.hold(f,t.in_ms+500);
 bool bounded=true,mono=true;float prev=0;
 for(int i=1;i<=300;++i){
  f[2]=i*100;r.frame(f);
  float z=0;for(int k=0;k<3;++k)z=std::max(z,std::fabs(r.pose[k]));
  if(z>scale[2]*0.10f*1.0001f)bounded=false;
  if(z<prev)mono=false;
  prev=z;}
 c.req(bounded,"the pose went beyond lim_pct of the axis scale");
 c.req(mono,"the soft limit is not monotonic");
 c.req(prev>scale[2]*0.08f,"setup: the soft limit knee was not passed");
 c.req(r.c.soft>0 && r.c.bad==0 && r.c.bound==0,"cue stage: soft not counted");
 c.req(r.m.s.eng==PoseStage::RUN && r.m.following(),"END: not in RUN on IK(cue pose)");
 c.counters(r.m,0,0,0);
 c.path(r.m,0,r.m.log.size(),cap_bound(r.m));
 c.ended(r.m);cue_note(c,r.c,"lim_pct=10 knee=0.8 input to 30 %");}

// return-and-rejoin-c01 / c02 / c04 / c05: the stream of frames returns into the ramp out.
static void return_c01(Case& c){
 cue_poses();
 {RawMode r;ret_pct(c,PoseTune{},50,kCP,kCP,no_post);raw_checks(c,r,"preset_off, same frame");}
 {RawMode r;ret_pct(c,fast(),50,kCP,kCP,no_post);}
 c.ref="frozen_pose_kept_to_rebase,B=issued_counts";}
static void return_c02(Case& c){
 cue_poses();
 {RawMode r;ret_pct(c,PoseTune{},50,kCP,kCFar,no_post);raw_checks(c,r,"preset_off, far frame");}
 {RawMode r;ret_pct(c,fast(),50,kCP,kCFar,no_post);}
 c.ref="frozen_pose_kept_to_rebase,B=issued_counts";}
static void return_c04(Case& c){
 cue_poses();PoseTune t=fast();c.tune(t);RawMode r;Sim m(t);
 to_run(c,m,kCP);
 const float* cur=kCP;const float* nxt=kCQ;
 Bound b=wider(ret_bound(m,kCP,kCQ),ret_bound(m,kCQ,kCP));
 uint32_t rejoins=0;
 for(int k=0;k<4;++k){
  silence_to(c,m,40);
  Rj x=rejoin(c,m,Hold{nxt},nxt,b.dd);
  if(!x.from_parked)++rejoins;
  c.running(m,nxt);
  m.run(200,Hold{nxt});
  std::swap(cur,nxt);}
 c.counters(m,4,0,rejoins);
 c.path(m,0,m.log.size(),b);
 c.ended(m);raw_checks(c,r,"preset_off, 4 losses");}
static void return_c05(Case& c){
 cue_poses();
 for(int pct:{1,10,50,90,99}){RawMode r;ret_pct(c,fast(),pct,kCP,kCQ,no_post);raw_checks(c,r,"preset_off at 1 10 50 90 99 %");}
 {RawMode r;ret_pct(c,PoseTune{},50,kCP,kCQ,no_post);}
 c.ref="frozen_pose_kept_to_rebase";}

// cue-eq-01: with the preset off at gain 1 the frames of a pose stream give the stage exactly
// the same counts, period by period, as the poses themselves.
static void cue_eq(Case& c){
 cue_poses();
 for(const PoseTune t:{PoseTune{},fast()}){
  c.tune(t);
  Sim a(t),b(t);
  const auto drive=[&](Sim& m){
   to_run(c,m,kCP);m.run(300,Hold{kCQ});m.run(300,Hold{kCQ});
   m.quiet(int(t.gap_ms)+t.out_ms/2);m.phase=m.now;m.run(t.out_ms/2+t.in_ms+500,Hold{kCQ});};
  drive(a);
  {RawMode r;drive(b);c.req(r.c.frames==b.sent && r.c.bad==0,"raw mode: not every packet went through the cue stage");cue_note(c,r.c,"preset_off");}
  bool same=a.log.size()==b.log.size();
  for(size_t k=0;same && k<a.log.size();++k)if(a.log[k].last!=b.log[k].last || a.log[k].want!=b.log[k].want || a.log[k].eng!=b.log[k].eng)same=false;
  c.req(same,"counts of the frame stream differ from the counts of the pose stream");
  c.req(a.s.gaps==b.s.gaps && a.s.jumps==b.s.jumps && a.s.rejoins==b.s.rejoins,"counters differ");
  c.ended(b);}
 c.ref="identical_counts_every_period";}

// Rows decided by the model glue (kind 11 / 12, token, stream kind, stop sources, CUEDRY): the
// stage never sees a refused frame. Thin check: a stage that is given nothing stays parked at 0.
static void glue_only(Case& c){
 PoseTune t;c.tune(t);Sim m(t);
 m.quiet(1000);
 c.parked(m);c.counters(m,0,0,0);
 c.ended(m);c.note="THIN at this layer: decided by the model glue, see the model and plant rows";}
// cue-dry-01 (stage part): a second cue stage fed the same frames gives the same poses and
// does not touch the first.
static void cue_dry(Case& c){
 PoseTune t=fast();c.tune(t);
 CueRun live(t,cue_tune(2,0.5f,100.0f,50)),dry(t,cue_tune(2,0.5f,100.0f,50));
 const Frame z={0,0,0,0,0,0};
 live.hold(z,t.in_ms+500);dry.hold(z,t.in_ms+500);
 bool same=true;Frame f=z;
 for(int i=1;i<=200;++i){
  f[2]=lround(8000*std::sin(i*0.0628));f[0]=lround(5000*std::sin(i*0.031));
  live.frame(f);dry.frame(f);
  if(std::memcmp(live.pose,dry.pose,sizeof(live.pose)))same=false;}
 c.req(same,"two cue stages on the same frames differ");
 c.req(live.c.frames==dry.c.frames && live.c.primes==1,"counters differ");
 c.counters(live.m,0,0,0);
 c.ended(live.m);cue_note(c,live.c,"moderate; the COM:CUEDRY command itself is a plant row");}

#define R14_STAGE_CUE_CASES \
 {"start-c01","raw_preroll_first_frame_then_profile",start_c01},\
 {"start-c02","raw_far_first_frame_preset_off",start_c02},\
 {"start-c03","raw_refused_until_cue_set",glue_only},\
 {"start-c04","pose_and_raw_not_mixed_in_one_arm",glue_only},\
 {"start-c05","cue_config_refused_when_active_used_by_next_start",glue_only},\
 {"start-c06","second_raw_run_after_park_no_reference",start_c06},\
 {"start-c07","rearm_then_raw_from_held_counts",start_c07},\
 {"start-c08","partial_axis_mask_raw",start_c08},\
 {"start-c09","raw_wrong_token_or_arm_id",glue_only},\
 {"stop-and-loss-c01","park_from_raw_run",stop_c01},\
 {"stop-and-loss-c02","short_gap_rejoin_raw",stop_c02},\
 {"stop-and-loss-c03","host_lost_park_raw",stop_c03},\
 {"stop-and-loss-c04","raw_step_frame_is_jump",stop_c04},\
 {"stop-and-loss-c05","index_skip_within_gap",stop_c05},\
 {"stop-and-loss-c06","index_back_or_far_skip",stop_c06},\
 {"stop-and-loss-c07","stop_estop_fault_in_raw_run",glue_only},\
 {"stop-and-loss-c08","soft_limit_reached",stop_c08},\
 {"stop-and-loss-c09","flapping_host_raw",glue_only},\
 {"stop-and-loss-c10","malformed_raw_is_silence",glue_only},\
 {"return-and-rejoin-c01","return_during_host_lost_park_raw",return_c01},\
 {"return-and-rejoin-c02","return_far_frame_preset_off",return_c02},\
 {"return-and-rejoin-c03","raw_during_commanded_park_only_renews_lease",glue_only},\
 {"return-and-rejoin-c04","repeated_loss_and_return_raw",return_c04},\
 {"return-and-rejoin-c05","return_at_each_point_of_ramp_out_raw",return_c05},\
 {"cue-eq-01","raw_preset_off_equals_pose",cue_eq},\
 {"cue-dry-01","cuedry_matches_live",cue_dry},
