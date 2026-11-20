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
  if(fault==6)f.now+=250001;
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
  require(f.m.tick(f.now+250001,f.in)==M::STOP,"bad heartbeat renewed lease");}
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
  if(fault==5)f.in.span=M::kTrackWindow+1;if(fault==6)f.now+=250001;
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
 // Host lost in a pose run: no fault, the stage eases home, a returning host rejoins.
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;
  f.now+=250000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING,"lease ended early");
  f.now+=1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING && f.m.referenced && f.m.active(),"pose host loss did not park");
  require(f.m.park_kind==1 && f.m.park_deadline==f.now+6500000 && !std::strcmp(f.m.reason,"HOST_LOST_PARKING"),"host-lost park bookkeeping");
  f.now+=1000000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park needed a heartbeat");
  require(!f.m.pose(123,id+1,20,f.now,f.in) && !f.m.pose(124,id,20,f.now,f.in) && f.m.phase==M::PARKING,"stale pose rejoined a park");
  require(!f.m.track(123,id,0,20,f.now,f.in) && !f.m.move(123,id,1,f.now,f.in) && !f.m.disarm(123,id,f.in),"count command admitted in a park");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::TRACKING && f.m.park_kind==0,"host return did not rejoin");
  f.now+=250000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::TRACKING,"rejoin did not renew the lease");
  f.now+=1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"second host loss did not park");
  // Stage parked while the counts are still out: not done.
  f.in.parked=true;f.now+=5000;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park ended away from the reference");
  f.at(0);require(f.m.tick(f.now,f.in)==M::NONE,"park ended without settling");
  f.now+=25000;f.in.target=1;require(f.m.tick(f.now,f.in)==M::NONE && f.m.parked_since==0,"settle not restarted");
  f.in.target=0;require(f.m.tick(f.now,f.in)==M::NONE,"settle restart");
  f.now+=49999;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park ended before 50 ms at rest");
  f.now+=1;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && f.m.referenced && !f.m.away,"park did not end OFF with the reference");
  require(!std::strcmp(f.m.reason,"HOST_LOST_PARKED_REFERENCE_KEPT") && f.m.track_goal==0,"host-lost park end state");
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
 {Fixture f;f.pose_run(4000);const uint32_t id=f.m.arm_id;
  f.now+=250001;f.m.tick(f.now,f.in);require(f.m.phase==M::PARKING && f.m.park_kind==1,"upgrade setup");
  require(f.m.park(123,id,f.now,f.in) && f.m.park_kind==2,"park did not take over a host-lost park");
  require(f.m.pose(123,id,20,f.now,f.in) && f.m.phase==M::PARKING,"pose rejoined after COM:PARK");}
 {Fixture f;f.ref();f.arm();require(f.m.track(123,f.m.arm_id,100,10,f.now,f.in),"count track setup");
  require(!f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted in count tracking");}
 {Fixture f;f.ref();f.arm();f.move(10);f.arm();
  require(!f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted after a count move");
  require(f.m.move(123,f.m.arm_id,5,f.now,f.in) && !f.m.park(123,f.m.arm_id,f.now,f.in),"park admitted during a move");}
 // Every hard cause still stops a park at once.
 for(int cause=0;cause<13;++cause){Fixture f;f.pose_run(4000);
  f.now+=250001;require(f.m.tick(f.now,f.in)==M::NONE && f.m.phase==M::PARKING,"park cause setup");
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
 {Fixture f;f.pose_run(4000);f.now+=250001;f.m.tick(f.now,f.in);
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
  if(cause==0){f.now+=250001;a=f.m.tick(f.now,f.in);}
  if(cause==1){f.estop();if(mode<3)f.in.pulse=false;a=f.m.tick(f.now,f.in);}
  if(cause==2)a=f.m.abort(f.in);
  require(a==M::STOP && f.m.phase==M::FAULT && !f.m.referenced,"old-rule phase did not fault");}
 // Host lost while armed at the reference: clean disarm. COM:STOP while idle changes nothing.
 {Fixture f;f.ref();f.arm();f.now+=250001;
  require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::OFF && f.m.referenced &&
          !std::strcmp(f.m.reason,"HOST_LOST_DISARMED_REFERENCE_KEPT"),"armed host loss at the reference");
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
  // Host lost armed away: held again, not a clean disarm.
  f.now+=250001;require(f.m.tick(f.now,f.in)==M::STOP && f.m.phase==M::HELD && f.m.referenced &&
          !std::strcmp(f.m.reason,"HOST_LOST_HELD"),"armed-away host loss");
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
 std::printf("PASS axis-0 commissioning model: %d checks; finite counts, direction, caps, stale commands, health faults, timeouts, streamed-target tracking, IK pose mode, parking, held stops and re-arm\n",checks);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"FAIL %s\n",e.what());return 1;}}
