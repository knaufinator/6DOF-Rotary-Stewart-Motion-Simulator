#include "R14CommissionModel.h"
#include <cstdio>
#include <cstring>
#include <stdexcept>
using M=r14::CommissionModel;
static int checks=0;
void require(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
struct Fixture {
 M m;M::Inputs in;uint64_t now=0;int pulses=0;
 Fixture(){in.healthy=in.io_ok=in.power_ok=true;}
 void arm(){require(m.arm(123,now,in),"arm rejected");arming();}
 void rearm(){require(m.rearm(123,now,in),"rearm rejected");arming();}
 void arming(){
  in.torque=true;require(m.tick(now,in)==M::INHIBIT_RELEASE,"torque did not release inhibit");
  now+=300000;require(m.keep(123,m.arm_id,now),"arming heartbeat");
  require(m.tick(now,in)==M::ARM_EDGE,"missing delayed arm edge");
  in.pulse=true;now+=5000;require(m.tick(now,in)==M::RESUME,"no resume after gate readback");
 }
 void ref(){require(m.reference(123,now,in),"manual reference rejected");}
 void at(int32_t n){in.position=in.target=in.pad_count=in.span=n;m.pose_goal(n);}
 // Six-axis pose run standing at n counts on every arm.
 void pose_run(int32_t n){
  require(m.reference(123,now,in,63),"six-axis reference rejected");arm();
  require(m.pose(123,m.arm_id,20,now,in),"pose run rejected");at(n);
  require(m.tick(now,in)==M::NONE,"pose run tick");
 }
 void estop(){in.healthy=false;in.estop=true;in.pulse=false;}
 void release(){in.healthy=true;in.estop=false;}
 void move(int n){
  require(m.move(123,m.arm_id,n,now,in),"bounded move rejected");int before=pulses;
  for(int i=0;i<1000 && m.active();++i){
   now+=10000;m.keep(123,m.arm_id,now);auto a=m.tick(now,in);
   if(a==M::STEP){++pulses;in.position=in.target=in.pad_count=m.issued;}
   else require(a==M::NONE || a==M::STOP,"unexpected action during move");
  }
  require(m.phase==M::OFF && m.referenced,"completion did not disarm preserving reference");
  require(pulses-before==(n>0?n:-n),"wrong finite count");
  in.pulse=false;
 }
};
int main(){try{
 {Fixture f;require(!f.m.arm(123,0,f.in),"boot arm without reference");require(!f.m.move(123,1,1,0,f.in),"boot move");
  f.ref();require(!f.m.arm(124,0,f.in),"wrong reference token");f.arm();
  require(!f.m.move(123,f.m.arm_id,351,f.now,f.in),"move cap");
  require(!f.m.move(123,f.m.arm_id,0,f.now,f.in),"zero move");f.move(350);
  uint32_t old=f.m.arm_id;f.arm();require(!f.m.move(123,old,1,f.now,f.in),"stale arm replay");
  require(!f.m.move(123,f.m.arm_id,151,f.now,f.in),"cumulative window");f.move(150);f.arm();f.move(-350);f.arm();f.move(-150);
  require(f.in.position==0 && f.in.pad_count==0,"symmetric reference return");}
 {Fixture f;f.in.pulse=true;require(!f.m.reference(123,0,f.in),"live pulse gate admitted reference");}
 {Fixture f;f.ref();require(f.m.arm(123,0,f.in),"spurious gate setup");f.in.pulse=true;
  require(f.m.tick(1,f.in)==M::STOP,"spurious gate permitted before arm edge");}
 for(int fault=0;fault<7;++fault){Fixture f;f.ref();f.arm();
  // Pulse loss and host loss stay faults only away from the untouched reference.
  if(fault==2 || fault==6){f.move(10);f.arm();}
  if(fault==0)f.in.healthy=false;if(fault==1)f.in.torque=false;if(fault==2)f.in.pulse=false;
  if(fault==3)f.in.other_axes_zero=false;if(fault==4)f.in.pad_count=2;if(fault==5)f.in.target=1;
  // Build 41: host silence is no fault (no lease); armed away from the reference it stays ARMED.
  if(fault==6){f.now+=60000000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::ARMED && f.m.referenced,"build 41: silence faulted ARMED");continue;}
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"fault did not stop/invalidate");
  require(!f.m.arm(123,f.now,f.in),"fault rearm without manual reference");}
 {Fixture f;f.ref();require(f.m.arm(123,0,f.in),"torque timeout setup");f.now=200001;f.m.keep(123,1,f.now);
  require(f.m.tick(f.now,f.in)==M::STOP,"torque timeout");}
 {Fixture f;f.ref();f.arm();require(f.m.move(123,1,350,f.now,f.in),"stall setup");
  f.now+=8000001;f.m.keep(123,1,f.now);require(f.m.tick(f.now,f.in)==M::STOP,"move deadline");}
 {Fixture f;f.ref();f.arm();require(f.m.move(123,1,5,f.now,f.in),"burst setup");
  f.now+=100000;f.m.keep(123,1,f.now);require(f.m.tick(f.now,f.in)==M::STEP,"single delayed step");
  f.in.position=f.in.target=f.in.pad_count=f.m.issued;
  require(f.m.tick(f.now,f.in)==M::NONE,"catch-up burst admitted");
  require(!f.m.keep(999,1,f.now+250000),"wrong heartbeat token");
  // Build 41: no lease: the move goes on with no COM:KEEP (one step a tick, never a catch-up).
  require(f.m.tick(f.now+250001,f.in)==M::STEP && f.m.phase==M::MOVING,"build 41: silence stopped a move");}
 for(int n=1;n<=350;n+=7){Fixture f;f.ref();f.arm();f.move(n);f.arm();f.move(-n);require(f.in.position==0,"repeated count roundtrip");}
 // ---- host-streamed target tracking
 {Fixture f;f.ref();f.arm();const uint32_t id=f.m.arm_id;
  require(!f.m.track(123,id,201,10,f.now,f.in),"track step above rate cap");
  require(!f.m.track(123,id,10,4,f.now,f.in) && !f.m.track(123,id,10,101,f.now,f.in),"track interval bounds");
  require(!f.m.track(124,id,10,10,f.now,f.in) && !f.m.track(123,id+1,10,10,f.now,f.in),"track wrong token or arm");
  require(f.m.track(123,id,200,10,f.now,f.in) && f.m.phase==M::TRACKING && f.m.track_goal==200,"track rejected");
  require(!f.m.move(123,id,1,f.now,f.in),"count move admitted while tracking");
  f.in.position=f.in.target=f.in.pad_count=f.in.span=200;
  require(f.m.tick(f.now,f.in)==M::NONE,"tracking tick faulted in bounds");
  // Walk out to the window edge in rate-capped steps; one more step is refused.
  int32_t goal=200;
  while(goal<M::kTrackWindow){goal+=400;if(goal>M::kTrackWindow)goal=M::kTrackWindow;
   f.now+=20000;require(f.m.track(123,id,goal,20,f.now,f.in),"window walk rejected");
   f.in.position=f.in.target=f.in.pad_count=f.in.span=goal;require(f.m.tick(f.now,f.in)==M::NONE,"window walk tick");}
  require(!f.m.track(123,id,M::kTrackWindow+1,20,f.now,f.in),"target beyond track window");
  require(!f.m.disarm(123,id,f.in),"disarm away from reference");
  while(goal>0){goal-=400;if(goal<0)goal=0;
   f.now+=20000;require(f.m.track(123,id,goal,20,f.now,f.in),"return walk rejected");
   f.in.position=f.in.target=f.in.pad_count=f.in.span=goal;require(f.m.tick(f.now,f.in)==M::NONE,"return walk tick");}
  require(!f.m.disarm(123,id+1,f.in),"disarm stale arm");
  require(f.m.disarm(123,id,f.in) && f.m.phase==M::OFF && f.m.referenced,"clean disarm did not keep reference");
  f.in.pulse=false;f.arm();require(f.m.arm_id!=id,"rearm after tracking");
  require(f.m.track(123,f.m.arm_id,-100,10,f.now,f.in),"second tracking run");}
 for(int fault=0;fault<8;++fault){Fixture f;f.ref();f.arm();
  require(f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"tracking fault setup");
  f.in.position=f.in.target=f.in.pad_count=f.in.span=100;
  if(fault==0)f.in.healthy=false;if(fault==1)f.in.torque=false;if(fault==2)f.in.pulse=false;
  if(fault==3)f.in.other_axes_zero=false;if(fault==4)f.in.pad_error=M::kTrackPadTolerance+1;
  if(fault==5)f.in.span=M::kTrackWindow+1;
  // Build 41 (was: host silence faults count tracking): no lease; 60 s of silence rests at the target.
  if(fault==6){f.now+=60000000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING && f.m.referenced,"build 41: silence ended count tracking");continue;}
  if(fault==7){f.in.pad_error=M::kTrackPadTolerance;require(f.m.tick(f.now,f.in)==M::NONE,"pad tolerance edge");continue;}
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"tracking fault did not stop/invalidate");
  require(!f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"tracking continued after fault");}
 {Fixture f;f.ref();f.arm();f.move(350);f.arm();
  require(!f.m.track(123,f.m.arm_id,360,100,f.now,f.in),"tracking admitted away from the reference");}
 {Fixture f;require(!f.m.reference(123,0,f.in,0) && !f.m.reference(123,0,f.in,64),"axis mask bounds");
  require(f.m.reference(123,0,f.in,63) && f.m.mask==63,"six-axis reference rejected");
  f.in.span=1;require(!f.m.arm(123,0,f.in),"masked axis off reference admitted arm");f.in.span=0;f.arm();
  require(!f.m.move(123,f.m.arm_id,10,f.now,f.in),"count move admitted with a multi-axis mask");
  require(f.m.track(123,f.m.arm_id,50,10,f.now,f.in),"six-axis tracking rejected");}
 {Fixture f;require(f.m.reference(123,0,f.in,2),"axis-1 reference rejected");f.arm();
  require(f.m.track(123,f.m.arm_id,50,10,f.now,f.in),"axis-1 tracking rejected");f.in.span=50;
  require(f.m.tick(f.now,f.in)==M::NONE,"axis-1 tracking tick");
  f.in.position=1;require(f.m.tick(f.now,f.in)==M::STOP,"unmasked axis 0 moved without fault");}
 // ---- IK test mode: host-streamed poses
 {Fixture f;f.ref();f.arm();const uint32_t id=f.m.arm_id;
  require(!f.m.pose(123,id,4,f.now,f.in) && !f.m.pose(123,id,101,f.now,f.in),"pose interval bounds");
  require(!f.m.pose(124,id,20,f.now,f.in) && !f.m.pose(123,id+1,20,f.now,f.in),"pose wrong token or arm");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::TRACKING && f.m.pose_mode,"pose rejected");
  require(!f.m.track(123,id,10,20,f.now,f.in) && !f.m.move(123,id,1,f.now,f.in),"count commands admitted in pose mode");
  f.m.pose_goal(6000);f.in.position=f.in.target=f.in.pad_count=f.in.span=6000;
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.track_goal==6000,"pose tick faulted in bounds");
  require(!f.m.disarm(123,id,f.in),"pose disarm away from reference");
  f.now+=200000;require(f.m.pose(123,id,20,f.now,f.in),"pose stream rejected");
  f.now+=200000;require(f.m.tick(f.now,f.in)==M::NONE,"pose did not renew the lease");
  f.in.position=f.in.target=f.in.pad_count=f.in.span=0;
  require(!f.m.disarm(123,id,f.in),"pose disarm with a nonzero IK goal");
  f.m.pose_goal(0);require(f.m.disarm(123,id,f.in) && f.m.phase==M::OFF && f.m.referenced,"pose disarm at reference");
  f.m.pose_goal(5);require(f.m.track_goal==0,"pose goal written outside pose tracking");
  f.in.pulse=false;f.arm();require(!f.m.pose_mode,"rearm kept pose mode");
  require(f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"count tracking after a pose run");
  require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose admitted during count tracking");}
 for(int fault=0;fault<5;++fault){Fixture f;f.ref();f.arm();
  require(f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose fault setup");
  if(fault==0)f.in.healthy=false;if(fault==1)f.in.torque=false;if(fault==2)f.in.other_axes_zero=false;
  if(fault==3)f.in.pad_error=M::kTrackPadTolerance+1;if(fault==4)f.in.span=M::kTrackWindow+1;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"pose fault did not stop/invalidate");
  require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose continued after fault");}
 {Fixture f;f.ref();f.arm();f.move(350);f.arm();
  require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose admitted away from the reference");}
 // ---- graceful engagement: PARKING, HELD and re-arm at held counts
 static_assert(M::OFF==0 && M::TORQUE_WAIT==1 && M::SUPERVISOR_WAIT==2 && M::PULSE_WAIT==3 && M::ARMED==4 &&
               M::MOVING==5 && M::FAULT==6 && M::TRACKING==7 && M::PARKING==8 && M::HELD==9,"phase numbers moved");
 // Build 41 (was: host lost in a pose run parks, HOST_LOST_PARKING): silence is no park and no fault. The run stays
 // TRACKING for a minute with no pose and no COM:KEEP (the pose stage holds, R14PoseStage.h HOLD), a returning host
 // goes on, and the way out is the commanded park, which needs no host to finish.
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;
  for(int k=0;k<120;++k){f.now+=500000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING && f.m.referenced && f.m.park_kind==0,"build 41: pose silence left TRACKING");}
  require(!std::strcmp(f.m.reason,"TRACKING_POSE_IK") && f.m.track_goal==4000,"build 41: pose silence changed the run");
  require(!f.m.pose(123,id+1,20,f.now,f.in) && !f.m.pose(124,id,20,f.now,f.in),"stale pose admitted");
  require(!f.m.track(123,id,0,20,f.now,f.in) && !f.m.move(123,id,1,f.now,f.in),"count command admitted in a pose run");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::TRACKING,"host return after silence");
  require(f.m.park(123,id,f.now,f.in) && f.m.phase==M::PARKING && f.m.park_kind==2,"park after silence");
  // Stage parked while the counts are still out: not done.
  f.in.parked=true;f.now+=5000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park ended away from the reference");
  f.at(0);require(f.m.tick(f.now,f.in)==M::NONE,"park ended without settling");
  f.now+=25000;f.in.target=1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.parked_since==0,"settle not restarted");
  f.in.target=0;require(f.m.tick(f.now,f.in)==M::NONE,"settle restart");
  f.now+=49999;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park ended before 50 ms at rest");
  f.now+=1;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && f.m.referenced && !f.m.away,"park did not end OFF with the reference");
  require(!std::strcmp(f.m.reason,"PARKED_REFERENCE_KEPT") && f.m.track_goal==0,"park end state");
  f.in.pulse=false;f.in.parked=false;f.arm();require(f.m.arm_id!=id,"arm after a park needed a new reference");
  require(f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose run after a park");}
 // COM:PARK: later poses renew the lease only; it needs no host to finish.
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;
  require(!f.m.park(124,id,f.now,f.in) && !f.m.park(123,id+1,f.now,f.in),"park wrong token or arm");
  require(f.m.park(123,id,f.now,f.in) && f.m.phase==M::PARKING && f.m.park_kind==2,"park rejected in a pose run");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::PARKING && f.m.park_kind==2,"pose re-engaged a commanded park");
  f.now+=3000000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"commanded park needed a heartbeat");
  f.at(0);f.in.parked=true;require(f.m.tick(f.now,f.in)==M::NONE,"commanded park settle");
  f.now+=50000;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && f.m.referenced &&
          !std::strcmp(f.m.reason,"PARKED_REFERENCE_KEPT"),"commanded park end state");
  f.in.pulse=false;f.in.parked=false;f.arm();
  // From ARMED at the reference a park ends at once after the settle time.
  require(f.m.park(123,f.m.arm_id,f.now,f.in) && f.m.phase==M::PARKING && f.m.pose_mode,"park rejected when armed at the reference");
  f.in.parked=true;f.m.tick(f.now,f.in);f.now+=50000;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && f.m.referenced,"armed park end state");
  require(!f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted while OFF");}
 // Build 41 (was: COM:PARK takes over a host-lost park): there is no host-lost park any more; after a silence the
 // commanded park is taken and a pose does not rejoin it.
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;
  f.now+=250001;f.m.tick(f.now,f.in);require(f.m.phase==M::TRACKING && f.m.park_kind==0,"build 41: silence parked");
  require(f.m.park(123,id,f.now,f.in) && f.m.park_kind==2,"park after a silence");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::PARKING,"pose rejoined after COM:PARK");}
 {Fixture f;f.ref();f.arm();require(f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"count track setup");
  require(!f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted in count tracking");}
 {Fixture f;f.ref();f.arm();f.move(10);f.arm();
  require(!f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted after a count move");
  require(f.m.move(123,f.m.arm_id,5,f.now,f.in) && !f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted during a move");}
 // Every hard cause still stops a park at once.
 for(int cause=0;cause<13;++cause){Fixture f;f.pose_run(4000);
  // Build 41: the park is the commanded one (silence parks no more).
  require(f.m.park(123,f.m.arm_id,f.now,f.in) && f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park cause setup");
  bool held=false;const char* why=nullptr;
  if(cause==0)f.in.healthy=false;
  if(cause==1)f.in.torque=false;
  if(cause==2)f.in.other_axes_zero=false;
  if(cause==3)f.in.pad_error=M::kTrackPadTolerance+1;
  if(cause==4)f.in.span=M::kTrackWindow+1;
  if(cause==5){f.estop();f.in.alarm=true;}
  if(cause==6){f.estop();f.in.power_ok=false;}
  if(cause==7){f.estop();f.in.io_ok=false;}
  if(cause==8){f.estop();f.in.torque=false;}
  if(cause==9){f.estop();held=true;why="ESTOP_HELD";}
  if(cause==10){f.in.pulse=false;held=true;why="PULSE_LOST_HELD";}
  if(cause==11){f.now+=6500001;held=true;why="PARK_TIMEOUT";}
  if(cause==12){f.at(0);f.in.parked=true;f.in.pad_count=1;why="PARK_PAD_RESIDUAL";}
  require(f.m.tick(f.now,f.in)==M::STOP,"park cause did not stop");
  if(held)require(f.m.phase==M::HELD && f.m.referenced && f.m.away && !f.m.active() && !std::strcmp(f.m.reason,why),"park stop was not held");
  else require(f.m.phase==M::FAULT && !f.m.referenced && !f.m.away,"park fault kept the reference");
  if(why && !held)require(!std::strcmp(f.m.reason,why),"park fault reason");}
 {Fixture f;f.pose_run(4000);require(f.m.park(123,f.m.arm_id,f.now,f.in),"park setup");f.m.tick(f.now,f.in);
  f.now+=6500000;require(f.m.tick(f.now,f.in)==M::NONE,"park deadline early");
  f.in.power_ok=false;f.now+=1;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !std::strcmp(f.m.reason,"PARK_TIMEOUT"),"park timeout held without power");}
 // E-stop, pulse loss and COM:STOP in a pose run: held with the reference if torque and power stand.
 for(int cause=0;cause<8;++cause){Fixture f;f.pose_run(4000);M::Action a=M::NONE;bool held=cause<3;
  if(cause==0){f.estop();a=f.m.tick(f.now,f.in);}
  if(cause==1){f.in.pulse=false;a=f.m.tick(f.now,f.in);}
  if(cause==2)a=f.m.abort(f.in);
  if(cause==3){f.estop();f.in.torque=false;a=f.m.tick(f.now,f.in);}
  if(cause==4){f.estop();f.in.alarm=true;a=f.m.tick(f.now,f.in);}
  if(cause==5){f.estop();f.in.power_ok=false;a=f.m.tick(f.now,f.in);}
  if(cause==6){f.in.torque=false;a=f.m.abort(f.in);}
  if(cause==7){f.in.io_ok=false;a=f.m.hold("TEST",f.in);}
  require(a==M::STOP,"hard stop gave no STOP");
  if(held)require(f.m.phase==M::HELD && f.m.referenced && f.m.away,"hard stop with torque and power good was not held");
  else require(f.m.phase==M::FAULT && !f.m.referenced,"hard stop without torque or power kept the reference");}
 // MOVE, count tracking and the arming steps keep today's rule: any stop is a fault.
 for(int mode=0;mode<5;++mode)for(int cause=0;cause<3;++cause){Fixture f;f.ref();
  if(mode<3){require(f.m.arm(123,f.now,f.in),"arming setup");
   if(mode>0){f.in.torque=true;f.m.tick(f.now,f.in);}
   if(mode>1){f.now+=300000;f.m.keep(123,f.m.arm_id,f.now);f.m.tick(f.now,f.in);}
   require(f.m.phase==M::TORQUE_WAIT+mode,"arming phase setup");
  } else {f.arm();
   if(mode==3)require(f.m.move(123,f.m.arm_id,50,f.now,f.in),"move setup");
   if(mode==4){require(f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"count track setup");f.at(100);}}
  M::Action a=M::NONE;
  // Build 41: cause 0 (host silence) is no stop any more; it is tested in the build 41 part below. The E-stop
  // and COM:STOP still fault at once.
  if(cause==0)continue;
  if(cause==1){f.estop();if(mode<3)f.in.pulse=false;a=f.m.tick(f.now,f.in);}
  if(cause==2)a=f.m.abort(f.in);
  require(a==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"old-rule phase did not fault");}
 // Build 41 (was: host lost while armed at the reference is a clean disarm, HOST_LOST_DISARMED_REFERENCE_KEPT):
 // silence leaves it ARMED; the disarm is by command. COM:STOP while idle changes nothing.
 {Fixture f;f.ref();f.arm();f.now+=60000001;
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::ARMED && f.m.referenced &&
          !std::strcmp(f.m.reason,"ARMED_AXIS0_ONLY"),"build 41: armed silence at the reference");
  require(f.m.disarm(123,f.m.arm_id,f.in) && f.m.phase==M::OFF && f.m.referenced,"disarm after a silence");
  require(f.m.abort(f.in)==M::NONE && f.m.phase==M::OFF && f.m.referenced,"idle stop dropped the reference");
  f.in.pulse=false;f.arm();
  f.in.pulse=false;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::HELD && f.m.referenced,"armed pulse loss at the reference");
  require(f.m.abort(f.in)==M::NONE && f.m.phase==M::HELD && f.m.referenced,"held stop changed state");
  f.m.fault("TEST");require(f.m.abort(f.in)==M::NONE && f.m.phase==M::FAULT,"faulted stop changed state");}
 // HELD: no heartbeat; lost only by a cause that could have let an arm move.
 for(int cause=0;cause<7;++cause){Fixture f;f.pose_run(4000);f.estop();
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::HELD,"held setup");
  f.now+=60000000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::HELD,"held needed a heartbeat");
  f.release();require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::HELD,"E-stop release changed state");
  if(cause==0)f.in.moved=true;if(cause==1)f.in.torque=false;if(cause==2)f.in.alarm=true;
  if(cause==3)f.in.power_ok=false;if(cause==4)f.in.io_ok=false;if(cause==5)f.in.other_axes_zero=false;
  if(cause==6){require(!f.m.arm(123,f.now,f.in) && !f.m.keep(123,f.m.arm_id,f.now),"arm or keep admitted while held");
   require(f.m.reference(123,f.now,f.in,63) && f.m.phase==M::OFF && !f.m.away && f.m.referenced,"reference refused from held");continue;}
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced &&
          !std::strcmp(f.m.reason,"HELD_REFERENCE_LOST"),"held state survived a lost guarantee");
  require(!f.m.rearm(123,f.now,f.in),"rearm after the held reference was lost");}
 // Re-arm from HELD runs the arm sequence at the held counts.
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;f.estop();f.m.tick(f.now,f.in);f.in.exact=true;
  require(!f.m.rearm(123,f.now,f.in),"rearm with the E-stop still in");f.release();
  require(!f.m.rearm(124,f.now,f.in),"rearm wrong token");
  f.in.moved=true;require(!f.m.rearm(123,f.now,f.in),"rearm with moved counts");f.in.moved=false;
  f.in.pulse=true;require(!f.m.rearm(123,f.now,f.in),"rearm with pulse permission present");f.in.pulse=false;
  f.in.pad_count=4002;require(!f.m.rearm(123,f.now,f.in),"rearm with the pad off the held count");f.in.pad_count=4000;
  f.rearm();require(f.m.phase==M::ARMED && f.m.away && f.m.arm_id!=id && f.in.position==4000,"rearm did not arm at the held counts");
  require(!std::strcmp(f.m.reason,"ARMED_AT_HELD_COUNTS"),"rearm reason");
  // Armed away: no count commands; disarm returns to HELD.
  require(!f.m.move(123,f.m.arm_id,1,f.now,f.in) && !f.m.track(123,f.m.arm_id,4000,20,f.now,f.in),"count command admitted at held counts");
  require(f.m.tick(f.now,f.in)==M::NONE,"armed-away tick faulted at the held counts");
  require(f.m.disarm(123,f.m.arm_id,f.in) && f.m.phase==M::HELD && f.m.referenced && f.m.away,"armed-away disarm did not return to held");
  f.in.pulse=false;f.rearm();
  // Build 41 (was: host lost armed away is held again, HOST_LOST_HELD): silence leaves it ARMED away; the disarm
  // by command returns to HELD.
  f.now+=60000001;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::ARMED && f.m.away && f.m.referenced,"build 41: armed-away silence");
  require(f.m.disarm(123,f.m.arm_id,f.in) && f.m.phase==M::HELD,"armed-away disarm after a silence");
  f.in.pulse=false;f.rearm();
  // Exact counts: a pose is admitted away from the reference and can be disarmed at home.
  f.in.exact=false;require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose admitted from inexact held counts");f.in.exact=true;
  require(f.m.pose(123,f.m.arm_id,20,f.now,f.in) && f.m.phase==M::TRACKING && f.m.pose_mode,"pose rejected from exact held counts");
  f.at(0);require(f.m.tick(f.now,f.in)==M::NONE,"tracking from held counts");
  require(f.m.disarm(123,f.m.arm_id,f.in) && f.m.phase==M::OFF && f.m.referenced && !f.m.away,"disarm at home after a held start");
  f.in.pulse=false;f.arm();}
 {Fixture f;f.pose_run(4000);f.estop();f.m.tick(f.now,f.in);f.release();f.in.exact=true;f.rearm();
  f.in.moved=true;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"armed-away move went unnoticed");}
 {Fixture f;f.pose_run(4000);f.estop();f.m.tick(f.now,f.in);f.release();f.in.exact=true;
  require(f.m.rearm(123,f.now,f.in),"arming-away setup");f.in.moved=true;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT,"arming at held counts ignored a moved count");}
 // Park from held counts: reference kept only when the counts were exact.
 for(int exact=0;exact<2;++exact){Fixture f;f.pose_run(4000);f.estop();f.m.tick(f.now,f.in);f.release();
  f.in.exact=exact!=0;f.rearm();
  if(!exact){
   // Sticky: a later ordered stop reporting zero uncertainty does not make the counts exact.
   require(f.m.disarm(123,f.m.arm_id,f.in),"inexact disarm");f.in.pulse=false;f.in.exact=true;f.rearm();
   require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in),"inexact counts became exact without a reference");}
  require(f.m.park(123,f.m.arm_id,f.now,f.in) && f.m.phase==M::PARKING && f.m.park_kind==2,"park rejected at held counts");
  f.in.moved=true;require(f.m.tick(f.now,f.in)==M::NONE,"park motion read as a held-count fault");
  f.at(0);f.in.parked=true;f.m.tick(f.now,f.in);f.now+=50000;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && !f.m.away && f.m.referenced==(exact==1),"park from held counts end state");
  require(!std::strcmp(f.m.reason,exact?"PARKED_REFERENCE_KEPT":"RETURNED_UNVERIFIED_HOME"),"park from held counts reason");
  f.in.pulse=false;f.in.parked=false;f.in.moved=false;
  if(exact)f.arm();
  else {require(!f.m.arm(123,f.now,f.in),"arm admitted at an unverified home");
   require(f.m.reference(123,f.now,f.in,63),"reference after an unverified return");f.arm();
   require(f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose run after declaring home");}}
 // A kept reference is dropped if torque is lost while disarmed.
 {Fixture f;f.ref();
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.referenced && !f.m.torque_seen,"reference with torque off was dropped");
  f.arm();require(f.m.disarm(123,f.m.arm_id,f.in),"torque watch setup");f.in.pulse=false;
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.referenced && f.m.torque_seen,"torque watch tripped with torque on");
  f.in.torque=false;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::OFF && !f.m.referenced &&
          !std::strcmp(f.m.reason,"REFERENCE_LOST_TORQUE_DROPPED"),"disarmed torque loss kept the reference");
  require(!f.m.arm(123,f.now,f.in),"arm after the reference was dropped");
  f.ref();require(f.m.tick(f.now,f.in)==M::NONE && f.m.referenced,"new reference with torque off was dropped");}
 // So it is when the drive supply, an alarm or the board's watch goes while idle, torque seen or not.
 for(int k=0;k<3;++k){Fixture f;f.ref();
  const char* why[3]={"REFERENCE_LOST_POWER","REFERENCE_LOST_ALARM","REFERENCE_LOST_IO"};
  f.in.healthy=false;if(k==0)f.in.power_ok=false;else if(k==1)f.in.alarm=true;else f.in.io_ok=false;
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::OFF && !f.m.referenced && !std::strcmp(f.m.reason,why[k]),
          "idle reference outlived a supply, alarm or board I/O loss");
  f.in.healthy=f.in.power_ok=f.in.io_ok=true;f.in.alarm=false;
  require(f.m.tick(f.now,f.in)==M::NONE && !f.m.referenced && !f.m.arm(123,f.now,f.in),"a dropped reference came back with the inputs");
  f.ref();f.arm();}
 // The E-stop alone leaves it: the drives keep their supply and their position.
 {Fixture f;f.ref();f.estop();
  require(f.m.tick(f.now,f.in)==M::NONE && f.m.referenced,"E-stop while idle dropped the reference");
  f.release();f.arm();}
 // ---- 500 kHz burst on axis 0 (stage 1d): bounds, refusals, booking only of an exact count
 require(M::burst_bounds(100,3,20,10,false) && M::burst_bounds(200,4,9,40,true) && M::burst_bounds(2,1,1,1,false) &&
         M::burst_bounds(200,50,9,40,false) && M::burst_bounds(200,10000,9,40,true),"burst bounds refused a legal run");
 require(!M::burst_bounds(2001,1,100,3,false) && !M::burst_bounds(0,1,20,1,false) && !M::burst_bounds(-5,1,20,1,false) &&
         !M::burst_bounds(100,0,20,10,false) && !M::burst_bounds(100,10001,20,10,true),"burst count or repeat bound");
 require(!M::burst_bounds(100,3,20,7,false) && !M::burst_bounds(100,3,20,100,false) && !M::burst_bounds(100,3,20,41,false) &&
         !M::burst_bounds(100,3,20,0,false) && !M::burst_bounds(1,1,20,1,false),"burst loop pass bound");
 // Average rate: (2n + 2) pulses per period (lead, burst, way back) at most 50000 per second.
 require(!M::burst_bounds(200,3,8,40,false) && M::burst_bounds(200,3,9,40,false) && !M::burst_bounds(100,3,4,10,false) &&
         M::burst_bounds(100,3,5,10,false) && !M::burst_bounds(100,3,0,10,false) && !M::burst_bounds(100,3,10001,10,false),"burst average rate bound");
 // One way only, the lead steps add up: reps * n stays inside the window.
 require(!M::burst_bounds(100,101,20,10,false) && M::burst_bounds(100,100,20,10,false) && M::burst_bounds(100,101,20,10,true),"burst walk bound");
 // Build 12: n to 2000 under the same rules (loop passes, average rate, walk), hold 2..2000 ms.
 require(M::burst_bounds(2000,1,81,40,false) && M::burst_bounds(2000,5,100,2,false) && M::burst_bounds(2000,10000,100,40,true) &&
         M::burst_bounds(400,1,100,40,false) && M::burst_bounds(1200,1,100,10,false) && M::burst_bounds(201,1,20,3,false),"burst to 2000 refused");
 require(!M::burst_bounds(2000,1,80,40,false) && !M::burst_bounds(2000,1,100,1,false) && !M::burst_bounds(2000,6,100,40,false) &&
         !M::burst_bounds(2040,1,100,40,false) && !M::burst_bounds(2000,1,100,3,false),"burst to 2000: a bound did not hold");
 require(M::burst_bounds(100,3,20,10,false,2) && M::burst_bounds(2000,1,100,40,true,2000) && !M::burst_bounds(100,3,20,10,false,1) &&
         !M::burst_bounds(100,3,20,10,false,0) && !M::burst_bounds(100,3,20,10,false,2001),"burst hold bound");
 {struct Burst:Fixture {
   // Engine and pad follow the count of the model, as the glue and the hardware do.
   // DIR0 is left the way of the last step; stuck: DIR0 stays the other way of every lead.
   bool stuck=false;
   void follow(){if(m.issued!=in.position)in.dir0=m.issued>in.position?1:-1;
    if(stuck && m.issued)in.dir0=-m.burst_dir;
    in.position=in.target=in.pad_count=in.span=m.issued;}
   M::Action step(uint64_t us=500){now+=us;if(now%50000<us)m.keep(123,m.arm_id,now);return m.tick(now,in);}
   void up(){require(m.reference(123,now,in,1),"axis-0 reference");arm();}
   // Runs to the FIRE of the next burst; returns false when the run ended first.
   bool to_fire(){
    for(int i=0;i<100000;++i){const M::Action a=step();
     if(a==M::FIRE)return true;
     if(a==M::STEP)follow();
     else if(a==M::STOP)return false;
     else require(a==M::NONE,"unexpected action in a burst run");}
    throw std::runtime_error("burst run stuck");}
  };
  // Refusals: every armed condition.
  {Burst f;require(!f.m.burst(123,1,100,3,20,10,false,f.now,f.in),"burst at boot");
   f.ref();require(!f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"burst disarmed");
   f.arm();const uint32_t id=f.m.arm_id;
   require(!f.m.burst(124,id,100,3,20,10,false,f.now,f.in) && !f.m.burst(123,id+1,100,3,20,10,false,f.now,f.in),"burst wrong token or arm");
   require(!f.m.burst(123,id,2001,1,100,3,false,f.now,f.in) && !f.m.burst(123,id,100,3,4,10,false,f.now,f.in),"burst out of bounds");
   for(int k=0;k<8;++k){M::Inputs in=f.in;
    if(k==0)in.healthy=false;if(k==1)in.torque=false;if(k==2)in.pulse=false;if(k==3)in.other_axes_zero=false;
    if(k==4)in.position=1;if(k==5)in.target=1;if(k==6)in.pad_count=1;if(k==7)in.span=1;
    require(!f.m.burst(123,id,100,3,20,10,false,f.now,in) && f.m.phase==M::ARMED,"burst admitted with a condition missing");}
   require(f.m.burst(123,id,100,3,20,10,false,f.now,f.in) && f.m.phase==M::BURST && f.m.active(),"burst refused armed at the reference");
   require(!f.m.burst(123,id,100,3,20,10,false,f.now,f.in) && !f.m.move(123,id,1,f.now,f.in) && !f.m.disarm(123,id,f.in) &&
           !f.m.track(123,id,10,10,f.now,f.in) && !f.m.reference(123,f.now,f.in),"a request taken in a burst run");}
  // Six axes referenced, or away from the reference: not a burst.
  {Burst f;require(f.m.reference(123,f.now,f.in,63),"six-axis reference");f.arm();
   require(!f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"burst with six axes referenced");}
  {Burst f;f.ref();f.arm();f.move(10);f.arm();
   require(!f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"burst away from the reference");}
  // A run: lead step by the engine, 2 ms of rest, FIRE, exact count booked, 2 ms, way back, next.
  for(int alt=0;alt<2;++alt){Burst f;f.up();
   require(f.m.burst(123,f.m.arm_id,100,3,20,10,alt!=0,f.now,f.in),"burst run refused");uint64_t fired=0;
   for(int rep=0;rep<3;++rep){
    const int dir=alt && rep==1?-1:1;
    require(f.to_fire(),"run ended before its bursts");
    require(f.m.issued==dir && f.m.burst_dir==dir && f.m.burst_stage==M::B_FIRE,"lead step or direction of a burst");
    require(rep==0 || f.now-fired>=20000,"bursts closer than the period");fired=f.now;
    require(f.m.burst_result(100*dir,true,f.now)==M::NONE && f.m.issued==101*dir && f.m.burst_last==100*dir,"exact burst not booked");
    f.follow();const uint64_t t1=f.now;
    M::Action a=M::NONE;while((a=f.step())==M::NONE);
    require(a==M::STEP && f.m.issued==0 && f.now-t1>=M::kBurstHoldUs,"way back not ordered after the hold");
    f.in.target=0;require(f.step()==M::NONE && f.m.burst_done==uint32_t(rep),"repeat counted before the engine was back");
    f.in.position=0;f.in.span=0;require(f.step()==M::NONE && f.m.burst_done==uint32_t(rep),"repeat counted with the pad not back");
    f.in.pad_count=0;a=f.step();
    require(f.m.burst_done==uint32_t(rep+1) && a==(rep==2?M::STOP:M::NONE),"repeat not counted at rest at the reference");}
   require(f.m.phase==M::OFF && f.m.referenced && f.m.burst_bad==0 && !std::strcmp(f.m.reason,"BURST_DONE_DISARMED"),"run did not end disarmed with its reference");
   f.in.pulse=false;f.arm();f.move(5);}
  // DIR0 the other way at rest after the lead (the engine stepped an extra lead pulse back):
  // no FIRE; back to the reference and the lead again, then the burst as ever.
  for(int alt=0;alt<2;++alt){Burst f;f.up();
   require(f.m.burst(123,f.m.arm_id,100,2,20,10,alt!=0,f.now,f.in),"burst run refused");
   for(int rep=0;rep<2;++rep){
    const int dir=alt && rep==1?-1:1;
    M::Action a=M::NONE;while((a=f.step())==M::NONE);
    require(a==M::STEP && f.m.issued==dir && f.m.burst_stage==M::B_LEAD,"lead step");
    f.follow();f.in.dir0=-dir;const uint64_t t0=f.now;
    while((a=f.step())==M::NONE);
    require(a==M::STEP && f.m.issued==0 && f.m.burst_stage==M::B_BACK && f.now-t0>=M::kBurstLeadUs && f.m.burst_relead==uint32_t(rep+1),"no way back with DIR0 the other way");
    f.follow();require(f.step()==M::STEP && f.m.issued==dir && f.m.burst_stage==M::B_LEAD,"lead not done again");
    f.follow();require(f.in.dir0==dir && f.to_fire() && f.m.burst_stage==M::B_FIRE,"no burst after the lead done again");
    require(f.m.burst_result(100*dir,true,f.now)==M::NONE,"exact burst not booked");f.follow();
    while((a=f.step())==M::NONE);require(a==M::STEP && f.m.issued==0,"way back");f.follow();
    a=f.step();require(a==(rep==1?M::STOP:M::NONE) && f.m.burst_done==uint32_t(rep+1),"repeat not counted");}
   require(f.m.phase==M::OFF && f.m.referenced && f.m.burst_bad==0 && f.m.burst_relead==2,"run with leads done again did not end disarmed");}
  // DIR0 never right: kBurstLeadTries leads done again, then a fault, and never a FIRE.
  {Burst f;f.up();f.stuck=true;
   require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in) && !f.to_fire(),"FIRE with DIR0 the other way");
   require(f.m.phase==M::FAULT && !std::strcmp(f.m.reason,"BURST_DIR_NOT_SET") && f.m.burst_relead==M::kBurstLeadTries &&
           f.m.issued==1 && f.m.burst_done==0 && f.m.burst_bad==0,"DIR0 fault figures");}
  // A count that is not exactly n: nothing booked, fault, reference gone.
  for(int k=0;k<4;++k){Burst f;f.up();
   require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in) && f.to_fire(),"burst fault setup");
   const int32_t counted=k==0?99:k==1?101:k==2?-100:100;
   require(f.m.burst_result(counted,k!=3,f.now)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced && f.m.issued==1 &&
           f.m.burst_last==counted && f.m.burst_bad==(k==3?0u:1u) && f.m.burst_done==0,"a wrong burst count was booked");
   require(!std::strcmp(f.m.reason,k==3?"BURST_SEND_FAILED":"BURST_COUNT_MISMATCH"),"burst fault reason");
   require(!f.m.arm(123,f.now,f.in),"arm after a burst fault without a reference");}
  // burst_result outside its moment is a fault, and so is a FIRE left unanswered.
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"setup");
   require(f.m.burst_result(100,true,f.now)==M::STOP && !std::strcmp(f.m.reason,"BURST_STATE"),"burst result with no burst sent");}
  {Burst f;f.ref();f.arm();require(f.m.burst_result(100,true,f.now)==M::STOP && f.m.phase==M::FAULT,"burst result while armed");}
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in) && f.to_fire(),"setup");
   require(f.step()==M::STOP && !std::strcmp(f.m.reason,"BURST_STATE"),"an unanswered FIRE went on");}
  // Faults of the run: 0 no lead step, 1 torque, 2 gate, 3 target moved, 4 rest lost in the
  // settle, 5 booked count not on the pad, 6 pad not back, 7 host silent, 8 health.
  for(int k=0;k<9;++k){Burst f;f.up();
   require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"setup");
   const char* why="";M::Action a=M::NONE;
   if(k==0){require(f.step()==M::STEP,"lead step");f.in.target=1;
    for(int i=0;i<2000 && a==M::NONE;++i)a=f.step();why="BURST_TIMEOUT";}
   else if(k==1 || k==2 || k==3 || k==7 || k==8){require(f.step()==M::STEP,"lead step");f.follow();
    if(k==1)f.in.torque=false;if(k==2)f.in.pulse=false;if(k==3)f.in.target=5;if(k==8)f.in.healthy=false;
    // Build 41: k 7 (host silent) is no fault: the run goes on (a whole run with no KEEP is in the build 41 part).
    if(k==7){f.now+=M::kHeartbeatUs+1;a=f.m.tick(f.now,f.in);require(a!=M::STOP && f.m.phase==M::BURST,"build 41: silence stopped a burst");continue;}else a=f.step();
    why=k==3?"COUNT_OR_TARGET_MISMATCH":k==7?"HOST_HEARTBEAT_LOST":k==8?"INPUT_OR_OTHER_AXIS_FAULT":"HARDWARE_PERMISSION_LOST";}
   else if(k==4){require(f.step()==M::STEP,"lead step");f.follow();require(f.step()==M::NONE && f.m.burst_stage==M::B_SETTLE,"settle");
    f.in.pad_count=2;a=f.step();why="BURST_REST_MISMATCH";}
   else if(k==5){require(f.to_fire() && f.m.burst_result(100,true,f.now)==M::NONE,"booking");
    f.in.position=f.in.target=101;f.in.pad_count=100;a=f.step();why="BURST_BOOK_MISMATCH";}
   else {require(f.to_fire() && f.m.burst_result(100,true,f.now)==M::NONE,"booking");f.follow();
    while((a=f.step())==M::NONE);require(a==M::STEP,"way back");
    f.in.position=f.in.target=f.in.span=0;f.in.pad_count=1;a=M::NONE;
    for(int i=0;i<20 && a==M::NONE;++i)a=f.step();why="BURST_RETURN_PAD_MISMATCH";}
   require(a==M::STOP && f.m.phase==M::FAULT && !f.m.referenced && !std::strcmp(f.m.reason,why),why);}
  // The E-stop in a burst run is a fault, never a held stop: a count may be in flight.
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in) && f.step()==M::STEP,"setup");f.follow();
   f.estop();require(f.step()==M::STOP && f.m.phase==M::FAULT,"E-stop in a burst run held the counts");}
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in) && f.step()==M::STEP,"setup");f.follow();
   require(f.m.abort(f.in)==M::STOP && f.m.phase==M::FAULT && !std::strcmp(f.m.reason,"STOP_OR_EXTERNAL_FAULT"),"COM:STOP in a burst run held the counts");}
  // Build 12. No hold given and a hold of 2 ms are one and the same run, tick for tick.
  {Burst f,g;f.up();g.up();
   require(f.m.burst(123,f.m.arm_id,200,3,9,40,true,f.now,f.in) && g.m.burst(123,g.m.arm_id,200,3,9,40,true,g.now,g.in,2) &&
           f.m.burst_hold_ms==2 && g.m.burst_hold_ms==2,"default hold");
   for(int i=0;i<400000 && (f.m.phase==M::BURST || g.m.phase==M::BURST);++i) {
    const M::Action a=f.step(),b=g.step();
    require(a==b && f.m.phase==g.m.phase && f.m.burst_stage==g.m.burst_stage && f.m.issued==g.m.issued && f.m.burst_done==g.m.burst_done,"hold 2 differs from no hold");
    if(a==M::STEP){f.follow();g.follow();}
    if(a==M::FIRE){require(f.m.burst_result(200*f.m.burst_dir,true,f.now)==M::NONE && g.m.burst_result(200*g.m.burst_dir,true,g.now)==M::NONE,"booking");f.follow();g.follow();}
   }
   require(f.m.phase==M::OFF && g.m.phase==M::OFF && f.m.burst_done==3 && g.m.burst_done==3 && f.now==g.now,"runs with and without hold 2 did not end alike");}
  // 2000 pulses with the longest hold: nothing is ordered during the hold, the way back comes
  // after it, and the repeat is not timed out although it outlasts period + kBurstRepTimeoutUs.
  {Burst f;f.up();
   require(!f.m.burst(123,f.m.arm_id,2000,1,100,40,false,f.now,f.in,2001) && !f.m.burst(123,f.m.arm_id,2000,1,100,40,false,f.now,f.in,1) &&
           !f.m.burst(123,f.m.arm_id,2001,1,100,3,false,f.now,f.in,2) && f.m.phase==M::ARMED,"burst out of the build 12 bounds admitted");
   require(f.m.burst(123,f.m.arm_id,2000,2,100,40,true,f.now,f.in,2000) && f.m.burst_hold_ms==2000,"burst of 2000 with a hold refused");
   for(int rep=0;rep<2;++rep){const int dir=rep?-1:1;
    require(f.to_fire() && f.m.issued==dir,"lead of a long burst");
    require(f.m.burst_result(2000*dir,true,f.now)==M::NONE && f.m.issued==2001*dir,"long burst not booked");f.follow();
    const uint64_t t1=f.now;M::Action a=M::NONE;
    while((a=f.step())==M::NONE)require(f.m.burst_stage==M::B_HOLD && f.m.issued==2001*dir,"something changed during the hold");
    require(a==M::STEP && f.m.issued==0 && f.now-t1>=2000000 && f.now-t1<2000000+1000,"way back not ordered at the end of the hold");
    f.follow();a=f.step();
    require(f.m.burst_done==uint32_t(rep+1) && a==(rep==1?M::STOP:M::NONE),"long repeat not counted");}
   require(f.m.phase==M::OFF && f.m.referenced && !std::strcmp(f.m.reason,"BURST_DONE_DISARMED"),"long run did not end disarmed");}
  // The repeat timeout is the old one plus the hold beyond 2 ms: a way back that never ends is still caught.
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,2000,1,100,40,false,f.now,f.in,2000),"setup");
   require(f.to_fire() && f.m.burst_result(2000,true,f.now)==M::NONE,"booking");f.follow();
   const uint64_t t0=f.now;M::Action a=M::NONE;while((a=f.step())==M::NONE);require(a==M::STEP,"way back");
   f.in.target=0;a=M::NONE;for(int i=0;i<4000 && a==M::NONE;++i)a=f.step();
   require(a==M::STOP && !std::strcmp(f.m.reason,"BURST_TIMEOUT") && f.now-t0<100000+M::kBurstRepTimeoutUs+2000000,"stuck way back after a long hold not timed out");}
  // The hold adds itself only once the burst is booked: a lead that never comes to rest is caught as before it.
  {Burst f;f.up();require(f.m.burst(123,f.m.arm_id,2000,1,100,40,false,f.now,f.in,2000) && f.step()==M::STEP && f.m.burst_stage==M::B_LEAD,"setup");
   const uint64_t t0=f.now;f.in.target=f.m.issued;M::Action a=M::NONE;for(int i=0;i<8000 && a==M::NONE;++i)a=f.step();
   require(a==M::STOP && !std::strcmp(f.m.reason,"BURST_TIMEOUT") && f.now-t0>100000+M::kBurstRepTimeoutUs &&
           f.now-t0<=100000+M::kBurstRepTimeoutUs+500,"stuck lead of a run with a long hold not timed out in the old time");}
  // In a long hold every check of the run is live: 0 host silent, 1 torque, 2 gate, 3 the count moved, 4 health, 5 COM:STOP.
  for(int k=0;k<6;++k){Burst f;f.up();require(f.m.burst(123,f.m.arm_id,2000,1,100,40,false,f.now,f.in,2000),"setup");
   require(f.to_fire() && f.m.burst_result(2000,true,f.now)==M::NONE,"booking");f.follow();
   for(int i=0;i<2000;++i)require(f.step()==M::NONE && f.m.burst_stage==M::B_HOLD,"hold");   // one second into it
   M::Action a=M::NONE;
   // Build 41: k 0 (host silent) is no stop: the hold goes on.
   if(k==0){f.now+=M::kHeartbeatUs+1;a=f.m.tick(f.now,f.in);require(a==M::NONE && f.m.phase==M::BURST && f.m.burst_stage==M::B_HOLD,"build 41: silence stopped a burst hold");continue;}
   else if(k==5)a=f.m.abort(f.in);
   else {if(k==1)f.in.torque=false;if(k==2)f.in.pulse=false;if(k==3)f.in.pad_count=2000;if(k==4)f.in.healthy=false;a=f.step();}
   const char* why=k==0?"HOST_HEARTBEAT_LOST":k==1 || k==2?"HARDWARE_PERMISSION_LOST":k==3?"BURST_BOOK_MISMATCH":k==4?"INPUT_OR_OTHER_AXIS_FAULT":"STOP_OR_EXTERNAL_FAULT";
   require(a==M::STOP && f.m.phase==M::FAULT && !f.m.referenced && f.m.issued==2001 && !std::strcmp(f.m.reason,why),why);}
 }
 // ---- build 13: pad counters of axes 1-5 (Inputs::pad_axes, pad_diff, pad_err)
 // Not counted (pad_axes 0, build 12): the fields are not looked at.
 {Fixture f;for(int i=1;i<6;++i){f.in.pad_diff[i]=500;f.in.pad_err[i]=500;}
  f.pose_run(4000);require(f.m.tick(f.now,f.in)==M::NONE && f.m.pad_axis==-1,"uncounted axes judged");}
 for(int axis=1;axis<6;++axis)for(int k=0;k<11;++k){Fixture f;f.in.pad_axes=uint8_t(1<<axis);
  char why[40];const char* rule="";int was=M::OFF;
  if(k==0){
   // A run: the bracket error against the tolerance of axis 0; pin - booked alone is not judged.
   f.pose_run(4000);f.in.pad_err[axis]=M::kTrackPadTolerance;f.in.pad_diff[axis]=-500;
   require(f.m.tick(f.now,f.in)==M::NONE && f.m.pad_axis==-1,"pad tolerance edge of a counted axis");
   f.in.pad_err[axis]=M::kTrackPadTolerance+1;rule="TRACK_PAD_MISMATCH";was=M::TRACKING;
  }
  if(k==1){
   // The same while parking.
   f.pose_run(4000);require(f.m.park(123,f.m.arm_id,f.now,f.in) && f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park setup");   // build 41: a commanded park (silence parks no more)
   f.in.pad_err[axis]=M::kTrackPadTolerance+1;rule="TRACK_PAD_MISMATCH";was=M::PARKING;
  }
  if(k==2){
   // The end of a park: exact, judged when the rest at home has lasted the settle time.
   f.pose_run(4000);require(f.m.park(123,f.m.arm_id,f.now,f.in) && f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park setup");   // build 41: a commanded park (silence parks no more)
   f.at(0);f.in.parked=true;f.in.pad_diff[axis]=-1;
   require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park residual judged before the settle time");
   f.now+=M::kParkSettleUs-1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park residual judged early");
   f.now+=1;rule="PARK_PAD_RESIDUAL";was=M::PARKING;
  }
  if(k==3){
   // A counted axis outside the mask: any difference.
   f.ref();f.arm();require(f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose setup");
   f.in.pad_diff[axis]=1;rule="UNMASKED_PAD_COUNT";was=M::TRACKING;
  }
  if(k==4){
   // Armed at the reference nothing is in flight: one count apart starts nothing and stops.
   require(f.m.reference(123,f.now,f.in,63),"reference");f.arm();
   require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::ARMED,"armed rest with the counts equal");
   f.in.pad_diff[axis]=(axis&1)?1:-1;
   require(!f.m.pose(123,f.m.arm_id,20,f.now,f.in) && !f.m.track(123,f.m.arm_id,50,10,f.now,f.in) &&
           !f.m.park(123,f.m.arm_id,f.now,f.in),"a start with a pin count off");
   rule="REST_PAD_MISMATCH";was=M::ARMED;
  }
  if(k==5){
   // No arm with a pin count off, and a pose run inside the mask is not stopped by a
   // difference its bracket explains (pulses in flight).
   require(f.m.reference(123,f.now,f.in,63),"reference");f.in.pad_diff[axis]=1;
   require(!f.m.arm(123,f.now,f.in),"arm with a pin count off");
   f.in.pad_diff[axis]=0;f.arm();require(f.m.pose(123,f.m.arm_id,20,f.now,f.in),"pose after the count agreed");
   f.at(4000);f.in.pad_diff[axis]=-40;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING,"masked axis stopped inside its bracket");
   continue;
  }
  if(k==6){
   // Re-arm at held counts: at most one apart, as axis 0.
   f.pose_run(4000);f.estop();f.m.tick(f.now,f.in);f.in.exact=true;f.release();
   require(f.m.phase==M::HELD,"held setup");
   f.in.pad_diff[axis]=2;require(!f.m.rearm(123,f.now,f.in),"rearm with a pin count two off");
   f.in.pad_diff[axis]=1;f.rearm();require(f.m.phase==M::ARMED && f.m.away,"rearm one count apart");
   // Armed there the one cut pulse still stands; two apart stops.
   require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::ARMED,"armed at held counts stopped one count apart");
   f.in.pad_diff[axis]=-2;rule="REST_PAD_MISMATCH";was=M::ARMED;
  }
  if(k==7){
   // Another axis that is not counted is not judged; the lowest counted axis is named.
   const int other=axis==5?1:axis+1;
   f.pose_run(4000);f.in.pad_err[other]=1000;f.in.pad_diff[other]=1000;
   require(f.m.tick(f.now,f.in)==M::NONE,"uncounted axis judged");
   f.in.pad_axes=0x3e;for(int i=axis;i<6;++i)f.in.pad_err[i]=M::kTrackPadTolerance+1;
   f.in.pad_err[other]=other<axis?0:f.in.pad_err[other];rule="TRACK_PAD_MISMATCH";was=M::TRACKING;
  }
  if(k==8){
   // Count tracking has no park: one count apart is inside the tolerance under way and at a
   // target away from the reference, and stops once the run has stood at the reference for
   // the settle time.
   require(f.m.reference(123,f.now,f.in,63),"reference");f.arm();
   require(f.m.track(123,f.m.arm_id,100,20,f.now,f.in),"track setup");f.in.position=f.in.target=f.in.pad_count=f.in.span=100;
   f.in.pad_diff[axis]=-1;f.in.pad_err[axis]=1;
   f.now+=M::kParkSettleUs*2;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING,"count tracking stopped one count apart away from the reference");
   require(f.m.track(123,f.m.arm_id,0,20,f.now,f.in),"track home");f.in.position=f.in.target=f.in.pad_count=f.in.span=0;
   require(f.m.tick(f.now,f.in)==M::NONE,"count tracking judged before the settle time");
   require(!f.m.disarm(123,f.m.arm_id,f.in),"disarm with a pin count off");
   f.now+=M::kParkSettleUs-1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING,"count tracking judged early");
   f.now+=1;rule="PARK_PAD_RESIDUAL";was=M::TRACKING;
  }
  if(k==9){
   // A held stop: one count apart stands (the pulse a hard stop may cut), two stops.
   f.pose_run(4000);f.estop();f.m.tick(f.now,f.in);f.in.exact=true;f.release();
   require(f.m.phase==M::HELD,"held setup");
   f.in.pad_diff[axis]=(axis&1)?-1:1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::HELD,"held stop faulted one count apart");
   f.in.pad_diff[axis]=(axis&1)?2:-2;rule="REST_PAD_MISMATCH";was=M::HELD;
  }
  if(k==10){
   // A burst run moves axis 0 alone: a counted axis beside it is exact.
   f.ref();f.arm();require(f.m.burst(123,f.m.arm_id,100,3,20,10,false,f.now,f.in),"burst setup");
   f.in.pad_diff[axis]=(axis&1)?1:-1;rule="REST_PAD_MISMATCH";was=M::BURST;
  }
  std::snprintf(why,sizeof(why),"%s_AXIS%d",rule,axis);
  require(f.m.phase==was,"pad rule setup");
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::FAULT && !f.m.referenced && !f.m.active(),"pad mismatch did not stop and drop the reference");
  require(f.m.pad_axis==axis && !std::strcmp(f.m.reason,why),why);
  // Nothing starts from the fault; a reference clears the axis.
  require(!f.m.arm(123,f.now,f.in) && !f.m.rearm(123,f.now,f.in),"arm after a pad mismatch");
  f.in=M::Inputs{};f.in.healthy=f.in.io_ok=f.in.power_ok=true;
  require(f.m.reference(123,f.now,f.in,63) && f.m.pad_axis==-1,"reference did not clear the pad axis");
 }
 // Axis 0 comes first: its reason is the one it always was, and no axis of 1-5 is named.
 {Fixture f;f.in.pad_axes=0x3e;f.pose_run(4000);f.in.pad_error=M::kTrackPadTolerance+1;f.in.pad_err[3]=M::kTrackPadTolerance+1;
  require(f.m.tick(f.now,f.in)==M::STOP && !std::strcmp(f.m.reason,"TRACK_PAD_MISMATCH") && f.m.pad_axis==-1,"axis 0 pad fault changed");}
 // ---- Build 41 (owner 2026-11-30): no host lease in any phase. Every run below sends NO COM:KEEP at all (m.keep is
 // never called after the reference): silence in each phase is no fault and no motion beyond what the phase itself
 // finishes, and every immediate stop is still immediate.
 {static_assert(M::kHostLeaseUs==0 && M::kSeekLeaseUs==0,"build 41: no lease");
  struct Q {M m;M::Inputs in;uint64_t now=0;int keeps=0;
   Q(){in.healthy=in.io_ok=in.power_ok=true;}
   // The arm sequence with ticks 1 s apart and no COM:KEEP: each step waits on its own readback.
   void arm(){require(m.arm(123,now,in),"b41 arm");
    in.torque=true;now+=1000000;require(m.tick(now,in)==M::INHIBIT_RELEASE && m.phase==M::SUPERVISOR_WAIT,"b41 torque wait with no KEEP");
    now+=1000000;require(m.tick(now,in)==M::ARM_EDGE && m.phase==M::PULSE_WAIT,"b41 supervisor wait with no KEEP");
    in.pulse=true;now+=1000000;require(m.tick(now,in)==M::RESUME && m.phase==M::ARMED,"b41 pulse wait with no KEEP");}
   void at(int32_t n){in.position=in.target=in.pad_count=in.span=n;m.pose_goal(n);}
   // Silence of `us` in ticks of 10 ms: nothing but NONE, the phase unchanged.
   void quiet(uint64_t us,M::Phase ph,const char* why){for(uint64_t t=0;t<us;t+=10000){now+=10000;require(m.tick(now,in)==M::NONE && m.phase==ph,why);}}
  };
  // 1. Arming and ARMED: two minutes armed with no KEEP; the reference and torque stay.
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();q.quiet(120000000,M::ARMED,"b41 ARMED silence");
   require(q.m.referenced && q.m.issued==0,"b41 ARMED kept the reference");
   // Immediate stops with zero KEEPs: E-stop at the reference is held at once; COM:STOP at once.
   q.in.healthy=false;q.in.estop=true;q.in.pulse=false;require(q.m.tick(q.now,q.in)==M::STOP && q.m.phase==M::HELD,"b41 E-stop after silence");}
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();q.quiet(5000000,M::ARMED,"b41 ARMED silence");
   require(q.m.abort(q.in)==M::STOP && q.m.phase==M::HELD,"b41 COM:STOP after silence");}
  for(int cause=0;cause<4;++cause){Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();q.quiet(3000000,M::ARMED,"b41 ARMED silence");
   if(cause==0)q.in.alarm=true,q.in.healthy=false;if(cause==1)q.in.power_ok=false,q.in.healthy=false;
   if(cause==2)q.in.io_ok=false,q.in.healthy=false;if(cause==3)q.in.torque=false;
   require(q.m.tick(q.now,q.in)==M::STOP && q.m.phase==M::FAULT && !q.m.referenced,"b41 alarm / field / IO / torque after silence");}
  // 2. MOVING: a finite move with no KEEP completes and disarms (one step a tick, 10 ms apart).
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();require(q.m.move(123,q.m.arm_id,40,q.now,q.in),"b41 move");
   int steps=0;for(int i=0;i<1000 && q.m.active();++i){q.now+=10000;const M::Action a=q.m.tick(q.now,q.in);
    if(a==M::STEP){++steps;q.in.position=q.in.target=q.in.pad_count=q.m.issued;} else require(a==M::NONE || a==M::STOP,"b41 move action");}
   require(steps==40 && q.m.phase==M::OFF && q.m.referenced && !std::strcmp(q.m.reason,"MOVE_DONE_DISARMED"),"b41 move did not complete with no KEEP");}
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();require(q.m.move(123,q.m.arm_id,40,q.now,q.in),"b41 move");
   q.now+=10000;require(q.m.tick(q.now,q.in)==M::STEP,"b41 first step");q.in.healthy=false;q.in.estop=true;
   require(q.m.tick(q.now,q.in)==M::STOP && q.m.phase==M::FAULT,"b41 E-stop in a move");}
  // 3. Count TRACKING: rests at the last accepted target and holds there for a minute; the next target is taken
  //    (inside the per-target rate cap, which bounds the speed of any step: kTrackRateMax).
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");q.arm();require(q.m.track(123,q.m.arm_id,150,10,q.now,q.in),"b41 track");
   q.in.position=q.in.target=q.in.pad_count=q.in.span=150;q.quiet(60000000,M::TRACKING,"b41 count tracking silence");
   require(q.m.track_goal==150 && q.m.referenced,"b41 count tracking hold");
   require(!q.m.track(123,q.m.arm_id,150+M::kTrackRateMax/100+1,10,q.now,q.in),"b41 a far target after silence was taken");
   require(q.m.track(123,q.m.arm_id,150+M::kTrackRateMax/100,10,q.now,q.in),"b41 track after silence");
   require(q.m.abort(q.in)==M::STOP && q.m.phase==M::FAULT,"b41 COM:STOP in count tracking");}
  // 4. Pose TRACKING: a minute with no pose and no KEEP; no park (HOST_LOST_PARKING is gone); E-stop held at once.
  {Q q;require(q.m.reference(123,q.now,q.in,63),"b41 ref6");q.arm();require(q.m.pose(123,q.m.arm_id,20,q.now,q.in),"b41 pose");q.at(3000);
   q.quiet(60000000,M::TRACKING,"b41 pose silence");require(q.m.park_kind==0 && q.m.pose_mode,"b41 pose silence parked");
   q.in.healthy=false;q.in.estop=true;q.in.pulse=false;require(q.m.tick(q.now,q.in)==M::STOP && q.m.phase==M::HELD,"b41 E-stop in a pose run");}
  // 5. PARKING (commanded): completes with no KEEP; nothing renews anything.
  {Q q;require(q.m.reference(123,q.now,q.in,63),"b41 ref6");q.arm();require(q.m.pose(123,q.m.arm_id,20,q.now,q.in),"b41 pose");q.at(3000);
   require(q.m.park(123,q.m.arm_id,q.now,q.in),"b41 park");q.quiet(2000000,M::PARKING,"b41 park on its way");
   q.at(0);q.in.parked=true;q.now+=10000;require(q.m.tick(q.now,q.in)==M::NONE,"b41 park settle");
   q.now+=60000;require(q.m.tick(q.now,q.in)==M::STOP && q.m.phase==M::OFF && q.m.referenced && !std::strcmp(q.m.reason,"PARKED_REFERENCE_KEPT"),"b41 park did not complete");}
  // 6. BURST: a whole run of 3 repeats with no KEEP completes.
  {Q q;require(q.m.reference(123,q.now,q.in,1),"b41 ref1");q.arm();require(q.m.burst(123,q.m.arm_id,100,3,20,10,false,q.now,q.in),"b41 burst");
   int fires=0;M::Action a=M::NONE;
   for(int i=0;i<400000 && q.m.phase==M::BURST;++i){q.now+=500;a=q.m.tick(q.now,q.in);
    if(a==M::FIRE){++fires;require(q.m.burst_result(100*q.m.burst_dir,true,q.now)==M::NONE,"b41 burst booking");}
    if(a==M::STEP || a==M::FIRE){if(q.m.issued!=q.in.position)q.in.dir0=q.m.issued>q.in.position?1:-1;q.in.position=q.in.target=q.in.pad_count=q.in.span=q.m.issued;}
    else require(a==M::NONE || a==M::STOP,"b41 burst action");}
   require(fires==3 && q.m.phase==M::OFF && q.m.referenced && !std::strcmp(q.m.reason,"BURST_DONE_DISARMED"),"b41 burst did not complete with no KEEP");}
  // 7. COM:KEEP is still taken in every active phase and changes nothing.
  {Q q;require(q.m.reference(123,q.now,q.in),"b41 ref");require(q.m.arm(123,q.now,q.in),"b41 arm");
   require(q.m.keep(123,q.m.arm_id,q.now) && !q.m.keep(124,q.m.arm_id,q.now),"b41 KEEP taken");}
 }
 std::printf("PASS axis-0 commissioning model: %d checks; finite counts, direction, caps, stale commands, health faults, timeouts, streamed-target tracking, IK pose mode, parking, held stops, re-arm and the 500 kHz burst booking\n",checks);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"FAIL %s\n",e.what());return 1;}}
