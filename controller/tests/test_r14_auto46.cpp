// Build 46 host tests (pure logic, no firmware glue):
//   A  walk home on silence (R14PoseStage.h home_after_ms, Silence): HOLD -> WALKING_HOME at the set time -> WAITING_HOME;
//      packets back at home, during the walk, at once; 0 = never; 10 minutes waiting; a park over a walk; a jump hold.
//   B  auto-home (R14AutoHome.h): settings store, the drive power watch (debounce, settle, stagger, partial, boot), every
//      pre refusal, the post decision table (unloaded / loaded x sensors x guard x torque history), the reboot guard.
//   D  the play-out (R14FixTick.h PlayOut) with the fixed-tick Ticker on iRacing's burst timing: the newest-sample hold
//      (build 44) against the play-out: samples used, order, added lag; jitter; pauses (resync).
#include "R14PoseStage.h"
#include "R14AutoHome.h"
#include "R14FixTick.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace {
int failures=0,checks=0;
void check(bool ok,const std::string& what){++checks;if(!ok){++failures;std::printf("FAIL: %s\n",what.c_str());}}
int fake_ik(const float* pose,int32_t* c){for(int i=0;i<6;++i)c[i]=int32_t(lroundf(pose[i]*1000.0f));return 0;}

// ---------------- A: walk home on silence ----------------
struct Sim {
    r14::PoseStage st;r14::PoseInput in;int64_t now=0;uint32_t seq=0;double phase=0;
    int32_t prev[6]={};int64_t maxstep=0;   // the largest change of want per evaluation since the last reset_step()
    void start(int32_t home_after) {
        r14::PoseTune t;t.in_ms=3000;t.out_ms=3000;t.gap_ms=100;t.div=2;t.window=10500;
        st=r14::PoseStage{};st.live=true;st.home_after_ms=home_after;
        const int32_t zero[6]={};st.start(t,zero,63);in=r14::PoseInput{};now=0;seq=0;phase=0;
    }
    void packet() {
        for(int i=0;i<6;++i){in.from[i]=in.in[i];in.in[i]=float((i<3?2.0:0.02)*std::sin(phase+0.7*i));}
        phase+=0.05;in.t0=now;in.dur=1;if(!++seq)++seq;in.seq=seq;
    }
    void eval() {
        st.evaluate(in,now,fake_ik,63);
        for(int i=0;i<6;++i){const int64_t d=std::llabs(int64_t(st.want[i])-prev[i]);if(d>maxstep)maxstep=d;prev[i]=st.want[i];}
        now+=1000;   // div 2 x 500 us
    }
    // ms of time with a packet every 10 ms (data) or none (silence)
    void run(int ms,bool data){for(int k=0;k<ms;++k){if(data && k%10==0)packet();eval();}}
    bool home() const {for(int i=0;i<6;++i)if(st.want[i]!=0 || st.last[i]!=0)return false;return true;}
    int64_t far() const {int64_t m=0;for(int i=0;i<6;++i)m=std::max<int64_t>(m,std::llabs(int64_t(st.want[i])));return m;}
};
using PS=r14::PoseStage;
void test_silence() {
    // A1: silence -> HOLD -> walk at 3000 ms -> waiting at home; 10 minutes waiting; data back at home ramps in.
    {
        Sim s;s.start(3000);s.run(5000,true);
        check(s.st.eng==PS::RUN && s.far()>500,"A1 running before the silence");
        s.maxstep=0;s.run(1000,true);const int64_t steady=s.maxstep;
        s.run(150,false);
        check(s.st.eng==PS::HOLD && s.st.silence()==PS::SIL_HOLD,"A1 HOLD after 150 ms");
        int32_t held[6];for(int i=0;i<6;++i)held[i]=s.st.want[i];
        s.run(2840,false);   // 2.99 s of silence
        bool still=true;for(int i=0;i<6;++i)still=still && s.st.want[i]==held[i];
        check(s.st.eng==PS::HOLD && still,"A1 HOLD and targets still up to 2.99 s");
        s.run(20,false);     // 3.01 s
        check(s.st.eng==PS::RAMP_OUT && s.st.walking && s.st.silence()==PS::SIL_WALKING_HOME && s.st.walks==1,"A1 WALKING_HOME at 3.0 s");
        int ms=0;s.maxstep=0;
        while(!(s.st.eng==PS::PARKED) && ms<10000){s.run(1,false);++ms;}
        const int64_t walkstep=s.maxstep;
        check(s.st.eng==PS::PARKED && s.st.waiting && s.st.silence()==PS::SIL_WAITING_HOME && s.home() && s.st.walks_home==1,"A1 WAITING_HOME at home");
        check(ms>=2500 && ms<=3600,"A1 the walk takes about out_ms ("+std::to_string(ms)+" ms)");
        std::printf("A1: walk home %d ms, largest target step %lld counts/ms (steady signal %lld)\n",ms,(long long)walkstep,(long long)steady);
        check(walkstep<=steady+2,"A1 the walk is no faster than the game's own motion per ms");
        for(int m=0;m<10;++m){s.run(60000,false);check(s.st.silence()==PS::SIL_WAITING_HOME && s.home(),"A1 waiting at home after "+std::to_string(m+1)+" min");}
        // data back at home: three good packets, RAMP_IN from home over in_ms
        s.maxstep=0;s.run(25,true);
        check(s.st.eng==PS::RAMP_IN && s.st.back_home==1 && !s.st.waiting,"A1 data back at home: RAMP_IN");
        s.run(3500,true);
        check(s.st.eng==PS::RUN && s.st.silence()==PS::SIL_NONE,"A1 RUN after the ramp-in");
        check(s.maxstep<=steady+2,"A1 the ramp-in from home without a jerk (step "+std::to_string(s.maxstep)+")");
    }
    // A2: data back during the walk: BRAKE where it is, rebase, RAMP_IN; no jump.
    {
        Sim s;s.start(3000);s.run(5000,true);s.maxstep=0;s.run(1000,true);const int64_t steady=s.maxstep;
        s.run(3000+1000,false);   // 1 s into the walk
        check(s.st.eng==PS::RAMP_OUT && s.st.walking,"A2 walking");
        const int64_t mid=s.far();
        s.maxstep=0;s.run(40,true);
        check((s.st.eng==PS::BRAKE || s.st.eng==PS::RAMP_IN) && s.st.back_walk==1 && !s.st.walking,"A2 data during the walk: BRAKE / RAMP_IN");
        s.run(6000,true);   // the brake (up to out_ms / 2) and the ramp-in (in_ms)
        check(s.st.eng==PS::RUN && s.st.rejoins==1,"A2 RUN after the rejoin (eng "+std::to_string(int(s.st.eng))+" rejoins "+std::to_string(s.st.rejoins)+")");
        check(s.maxstep<=steady+2,"A2 no jerk at the rejoin during the walk (step "+std::to_string(s.maxstep)+")");
        std::printf("A2: data back 1 s into the walk at %lld counts from home: rejoined, largest step %lld (steady %lld)\n",(long long)mid,(long long)s.maxstep,(long long)steady);
    }
    // A3: data back at once (200 ms): HOLD and rejoin, no walk.
    {
        Sim s;s.start(3000);s.run(5000,true);s.run(200,false);s.run(4000,true);
        check(s.st.eng==PS::RUN && s.st.walks==0 && s.st.rejoins==1,"A3 a short pause: no walk");
    }
    // A4: 0 = never (build 41): 10 minutes of HOLD, targets still.
    {
        Sim s;s.start(0);s.run(5000,true);s.run(200,false);
        int32_t held[6];for(int i=0;i<6;++i)held[i]=s.st.want[i];
        s.run(600000,false);
        bool still=true;for(int i=0;i<6;++i)still=still && s.st.want[i]==held[i];
        check(s.st.eng==PS::HOLD && still && s.st.walks==0,"A4 home_after 0: HOLD for 10 minutes, nothing moved");
    }
    // A5: a park takes over a walk (it ends at home as a park); A6: a refused jump with data flowing never walks.
    {
        Sim s;s.start(3000);s.run(5000,true);s.run(3500,false);
        check(s.st.walking,"A5 walking");
        s.in.park=true;s.run(1,false);
        check(s.st.eng==PS::RAMP_OUT && !s.st.walking,"A5 a park takes the walk over");
        s.run(5000,false);check(s.st.eng==PS::PARKED && !s.st.waiting,"A5 parked (not a silence wait)");
    }
    {
        Sim s;s.start(500);s.run(5000,true);
        // jump packets every 10 ms for 2 s: each refused (HOLD), data flowing: silence never reaches 500 ms
        for(int k=0;k<200;++k){s.packet();for(int i=0;i<3;++i)s.in.in[i]+=(k%2?30.0f:-30.0f);for(int j=0;j<10;++j)s.eval();}
        check(s.st.walks==0,"A6 refused jumps with data flowing: no walk");
    }
    // A7: the setting's bounds.
    check(PS::home_after_ok(0) && PS::home_after_ok(500) && PS::home_after_ok(600000) && !PS::home_after_ok(499) && !PS::home_after_ok(600001) && !PS::home_after_ok(-1),"A7 bounds");
}

// ---------------- B: auto-home ----------------
std::map<std::string,int32_t> nv;
bool g(const char* k,int32_t* v){auto it=nv.find(k);if(it==nv.end())return false;*v=it->second;return true;}
bool s_(const char* k,int32_t v){nv[k]=v;return true;}
void test_settings() {
    nv.clear();r14auto::Settings a;
    check(r14auto::load(g,a)==r14auto::ST_NONE && !a.on_power && !a.at_boot && a.rig_load==r14auto::RL_UNSET && !a.have_params,"B1 blank store: all off");
    r14auto::Settings w;w.on_power=true;w.rig_load=r14auto::RL_LOADED;w.have_params=true;w.p.speed=6000;w.p.approach=500;w.p.travel=110000;w.p.reps=2;w.p.timeout_s=300;w.p.far=true;
    check(r14auto::save(s_,w),"B1 save");
    r14auto::Settings b;check(r14auto::load(g,b)==r14auto::ST_OK && b.on_power && !b.at_boot && b.rig_load==2 && b.have_params && b.p.reps==2 && b.p.timeout_s==300 && b.p.far,"B1 round trip");
    nv["ah_speed"]=50;r14auto::Settings c;check(r14auto::load(g,c)==r14auto::ST_BAD && !c.on_power && !c.have_params,"B1 a bad value: all off");
    nv["ah_speed"]=6000;nv["ah_flags"]=0x1000;check(r14auto::load(g,c)==r14auto::ST_BAD && !c.on_power,"B1 foreign flags: all off");
    r14auto::Params p;p.approach=7000;check(!p.valid(),"B1 approach above speed refused");
}
void test_power() {
    using PW=r14auto::PowerWatch;
    auto run=[](PW& w,uint64_t& t,uint8_t m,uint64_t ms,std::vector<int>* ev){for(uint64_t k=0;k<ms;k+=5){const int e=w.step(t,m);if(e && ev)ev->push_back(e);t+=5000;}};
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x00,3000,&ev);check(ev.size()==1 && ev[0]==r14auto::E_BOOT_ON,"B2 boot with all six on: BOOT_ON once");
     run(w,t,0x00,600000,&ev);check(ev.size()==1,"B2 no second trigger while on");}
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x3f,1000,&ev);check(ev.empty() && w.armed && w.state==r14auto::P_OFF,"B3 boot off: armed");
     run(w,t,0x00,1900,&ev);check(ev.empty(),"B3 not before the 2 s settle");
     run(w,t,0x00,200,&ev);check(ev.size()==1 && ev[0]==r14auto::E_POWER_ON && !w.armed,"B3 POWER_ON after 2 s");
     run(w,t,0x00,60000,&ev);check(ev.size()==1,"B3 once per power-on");
     run(w,t,0x3f,300,&ev);run(w,t,0x00,3000,&ev);check(ev.size()==1,"B3 a 300 ms dip (not a stable OFF) is not a new power-on");
     run(w,t,0x3f,600,&ev);run(w,t,0x00,3000,&ev);check(ev.size()==2 && ev[1]==r14auto::E_POWER_ON,"B3 a real off/on: the second trigger");}
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x3f,1000,&ev);
     // staggered: one drive every 1.5 s (7.5 s) then all on: a power-on
     for(int k=1;k<=6;++k)run(w,t,uint8_t(0x3f>>k),1500,&ev);
     run(w,t,0x00,2500,&ev);check(ev.size()==1 && ev[0]==r14auto::E_POWER_ON,"B4 staggered within 10 s: POWER_ON");}
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x3f,1000,&ev);run(w,t,0x38,15000,&ev);
     check(ev.size()==1 && ev[0]==r14auto::E_PARTIAL && !w.armed,"B5 only three drives on: PARTIAL, disarmed");
     run(w,t,0x00,3000,&ev);check(ev.size()==1,"B5 the rest later: no trigger (needs a full off first)");
     run(w,t,0x3f,600,&ev);run(w,t,0x00,3000,&ev);check(ev.size()==2 && ev[1]==r14auto::E_POWER_ON,"B5 after a full off: triggers");}
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x01,3000,&ev);check(ev.size()==1 && ev[0]==r14auto::E_PARTIAL,"B6 boot with one alarm line high: PARTIAL, nothing");}
    {PW w;uint64_t t=0;std::vector<int> ev;run(w,t,0x00,3000,&ev);run(w,t,0x04,5000,&ev);run(w,t,0x00,5000,&ev);check(ev.size()==1,"B7 one drive alarm while on, cleared: no trigger");}
}
void test_decide() {
    using namespace r14auto;
    Pre base;base.s.on_power=base.s.at_boot=true;base.s.rig_load=RL_UNLOADED;base.s.have_params=true;base.gear=2;base.gear_cf=2;base.alarms=0;base.idle=true;
    struct Row{const char* name;Pre q;const char* want;};
    std::vector<Row> rows;
    auto add=[&](const char* n,void(*f)(Pre&),const char* want){Pre q=base;f(q);rows.push_back({n,q,want});};
    add("boot ok",[](Pre& q){q.trigger=T_BOOT;},nullptr);
    add("power ok",[](Pre& q){q.trigger=T_POWER;},nullptr);
    add("boot switch off",[](Pre& q){q.trigger=T_BOOT;q.s.at_boot=false;},"SETTING_OFF");
    add("power switch off",[](Pre& q){q.trigger=T_POWER;q.s.on_power=false;},"SETTING_OFF");
    add("blank board",[](Pre& q){q.trigger=T_BOOT;q.s=Settings{};},"SETTING_OFF");
    add("blank board power",[](Pre& q){q.trigger=T_POWER;q.s=Settings{};},"SETTING_OFF");
    add("no trigger",[](Pre& q){q.trigger=T_NONE;},"NO_TRIGGER");
    add("boot guard",[](Pre& q){q.trigger=T_BOOT;q.guard="BOOT_GUARD_RESET";},"BOOT_GUARD_RESET");
    add("guard ignored on power",[](Pre& q){q.trigger=T_POWER;q.guard="BOOT_GUARD_RESET";},nullptr);
    add("rig_load unset",[](Pre& q){q.trigger=T_POWER;q.s.rig_load=RL_UNSET;},"RIG_LOAD_UNSET");
    add("params unset",[](Pre& q){q.trigger=T_POWER;q.s.have_params=false;},"PARAMS_UNSET");
    add("gear invalid",[](Pre& q){q.trigger=T_POWER;q.gear=0;},"GEAR_INVALID");
    add("gear never confirmed",[](Pre& q){q.trigger=T_POWER;q.gear_cf=0;},"GEAR_NEVER_CONFIRMED");
    add("gear mismatch",[](Pre& q){q.trigger=T_POWER;q.gear=1;q.gear_cf=2;},"GEAR_MISMATCH");
    add("estop",[](Pre& q){q.trigger=T_POWER;q.estop=true;},"ESTOP");
    add("drives off",[](Pre& q){q.trigger=T_POWER;q.alarms=0x3f;},"DRIVES_OFF");
    add("drive alarm",[](Pre& q){q.trigger=T_POWER;q.alarms=0x02;},"DRIVE_ALARM");
    add("busy",[](Pre& q){q.trigger=T_POWER;q.idle=false;},"BOARD_BUSY");
    add("already homed",[](Pre& q){q.trigger=T_POWER;q.homed=0x3f;},"ALREADY_HOMED");
    for(const Row& r:rows){const char* w=pre_refusal(r.q);check((w==nullptr)==(r.want==nullptr) && (!w || !std::strcmp(w,r.want)),std::string("B8 pre ")+r.name+" -> "+(w?w:"go"));}
    // post: unloaded = the plain request or the guard's refusal; loaded = plain U / BELOW (fell) / DROP
    struct P{const char* name;int load;uint8_t hall;const char* params;const char* plan;bool all_u;bool toff;uint64_t off;int act;const char* why;};
    const P ps[]={
        {"unloaded plain",RL_UNLOADED,0x00,nullptr,nullptr,false,false,0,A_PLAIN,nullptr},
        {"unloaded CLOSED_NO_HINT",RL_UNLOADED,0x3f,nullptr,"CLOSED_NO_HINT",false,true,9000000,A_NONE,"CLOSED_NO_HINT"},
        {"unloaded ABOVE_NEEDS_CONFIRM",RL_UNLOADED,0x3f,nullptr,"ABOVE_NEEDS_CONFIRM",false,false,0,A_NONE,"ABOVE_NEEDS_CONFIRM"},
        {"unloaded CLOSED_HINT_STALE",RL_UNLOADED,0x3f,nullptr,"CLOSED_HINT_STALE",false,false,0,A_NONE,"CLOSED_HINT_STALE"},
        {"unloaded HINT_LEFT_MAGNET",RL_UNLOADED,0x01,nullptr,"HINT_LEFT_MAGNET",false,false,0,A_NONE,"HINT_LEFT_MAGNET"},
        {"unloaded HINT_BELOW_BUT_OPEN",RL_UNLOADED,0x00,nullptr,"HINT_BELOW_BUT_OPEN",false,false,0,A_NONE,"HINT_BELOW_BUT_OPEN"},
        {"unloaded no calibration",RL_UNLOADED,0x00,"NO_CALIBRATION",nullptr,false,false,0,A_NONE,"NO_CALIBRATION"},
        {"loaded no max steps",RL_LOADED,0x3f,"NO_MAX_STEPS",nullptr,false,true,9000000,A_NONE,"NO_MAX_STEPS"},
        {"loaded far required",RL_LOADED,0x3f,"FAR_REQUIRED",nullptr,false,true,9000000,A_NONE,"FAR_REQUIRED"},
        {"loaded all U",RL_LOADED,0x3f,nullptr,nullptr,true,false,0,A_PLAIN,nullptr},
        {"loaded fell 3 s",RL_LOADED,0x3f,nullptr,"CLOSED_NO_HINT",false,true,3000000,A_BELOW,nullptr},
        {"loaded fell 2.9 s",RL_LOADED,0x3f,nullptr,"CLOSED_NO_HINT",false,true,2900000,A_DROP,nullptr},
        {"loaded open arms",RL_LOADED,0x0f,nullptr,nullptr,false,true,9000000,A_DROP,nullptr},
        {"loaded torque on",RL_LOADED,0x3f,nullptr,"ABOVE_NEEDS_CONFIRM",false,false,0,A_DROP,nullptr},
        {"unset",RL_UNSET,0x00,nullptr,nullptr,false,false,0,A_NONE,"RIG_LOAD_UNSET"},
    };
    for(const P& p:ps) {
        Post q;q.rig_load=p.load;q.hall_closed=p.hall;q.params_refusal=p.params;q.plan_refusal=p.plan;q.plain_all_u=p.all_u;q.torque_off=p.toff;q.off_us=p.off;
        const Decision d=post_decide(q);
        check(d.action==p.act && ((d.why==nullptr)==(p.why==nullptr)) && (!d.why || !std::strcmp(d.why,p.why)),std::string("B9 post ")+p.name+" -> "+action_name(d.action)+" "+(d.why?d.why:""));
        if(d.action==A_BELOW)check(d.below==0x3f,"B9 BELOW 63");
        if(d.action==A_DROP)check(d.drop_ms==3000,"B9 DROP 3000");
    }
    // the drop not built in: loaded falls back to a refusal, never something else
    {Post q;q.rig_load=RL_LOADED;q.hall_closed=0x0f;q.drop_caps=false;const Decision d=post_decide(q);check(d.action==A_NONE && d.why && !std::strcmp(d.why,"DROP_NOT_SUPPORTED"),"B9 no drop=1");}
    // 48-gov-c: the power-on rule (unloaded): a plan refused only because positions are not known -> BELOW for those arms, 70 degrees.
    {Post q;q.rig_load=RL_UNLOADED;q.hall_closed=0x3f;q.plan_refusal="HINT_LEFT_MAGNET";q.plan_axis=0;q.refused=0x01;q.unknown=0x01;q.power_rule=true;const Decision d=post_decide(q);
     check(d.action==A_BELOW && !d.why && d.below==0x01 && d.rule,"rule: HINT_LEFT_MAGNET on a power trigger homes up, bounded");}
    {Post q;q.rig_load=RL_UNLOADED;q.hall_closed=0x3f;q.plan_refusal="CLOSED_NO_HINT";q.plan_axis=0;q.refused=0x3f;q.unknown=0x3f;q.power_rule=true;const Decision d=post_decide(q);
     check(d.action==A_BELOW && d.below==0x3f && d.rule,"rule: all six unknown");}
    {Post q;q.rig_load=RL_UNLOADED;q.hall_closed=0x3f;q.plan_refusal="HINT_LEFT_MAGNET";q.plan_axis=0;q.refused=0x01;q.unknown=0x01;q.power_rule=false;const Decision d=post_decide(q);
     check(d.action==A_NONE && d.why && !std::strcmp(d.why,"HINT_LEFT_MAGNET") && !d.rule,"rule: not on another trigger");}
    {Post q;q.rig_load=RL_UNLOADED;q.hall_closed=0x3e;q.plan_refusal="ABOVE_NEEDS_CONFIRM";q.plan_axis=1;q.refused=0x03;q.unknown=0x01;q.power_rule=true;const Decision d=post_decide(q);
     check(d.action==A_NONE && d.why && !std::strcmp(d.why,"ABOVE_NEEDS_CONFIRM"),"rule: a known-above arm still refuses");}
    {Post q;q.rig_load=RL_UNLOADED;q.hall_closed=0x3f;q.power_rule=true;const Decision d=post_decide(q);check(d.action==A_PLAIN && !d.rule,"rule: a good plan stays the plain one");}
    check(unknown_position("HINT_LEFT_MAGNET") && unknown_position("CLOSED_NO_HINT") && unknown_position("CLOSED_HINT_STALE") && unknown_position("CLOSED_HINT_GEAR") &&
          !unknown_position("ABOVE_NEEDS_CONFIRM") && !unknown_position("HINT_BELOW_BUT_OPEN") && !unknown_position(nullptr),"rule: which refusals mean not known");
    // reboot guard
    check(boot_guard(false,false,false)==nullptr && boot_guard(false,false,true)==nullptr,"B10 no flags: allowed");
    check(!std::strcmp(boot_guard(true,false,true),"BOOT_GUARD_UNFINISHED") && !std::strcmp(boot_guard(true,true,false),"BOOT_GUARD_UNFINISHED"),"B10 unfinished");
    check(!std::strcmp(boot_guard(false,true,false),"BOOT_GUARD_RESET") && boot_guard(false,true,true)==nullptr,"B10 recent boot attempt: refused after a non-power-on reset only");
}

// ---------------- D: play-out ----------------
// iRacing: 60 rows a second, each carries six 360/s sub-samples; a row arrives at the end of its 16.67 ms (plus jitter) and
// its six samples within ~1 ms. Ticks at 500 Hz.
// The order and every-sample check needs the tick-by-tick sequence: replay with a recording ring reader.
struct OrderCheck { uint32_t used=0,skipped=0,backwards=0; double mean_delay_ms=0; };
OrderCheck order_d(bool play,double jitter_ms,int seconds) {
    r14::fixtick::Ring ring;r14::fixtick::PlayOut po;po.start();
    OrderCheck o;uint32_t last=0;int64_t next_tick=0;std::srand(4646);
    std::vector<int64_t> src;double dsum=0;uint32_t dn=0;
    auto tick=[&](int64_t at){r14::fixtick::Sample x;if(ring.newest_at(at,x)){if(x.seq!=last){if(last && x.seq<last)++o.backwards;if(last && x.seq>last+1)o.skipped+=x.seq-last-1;++o.used;
                                 dsum+=double(at-src[x.seq-1])/1000.0;++dn;last=x.seq;}}};
    for(int row=0;row<seconds*60;++row) {
        const int64_t row_t=int64_t(row)*16667;
        const double j=jitter_ms>0?(double(std::rand()%1000)/1000.0)*jitter_ms*1000.0:0.0;
        const int64_t arrive=row_t+16667+1500+int64_t(j);
        for(int k=0;k<6;++k) {
            const int64_t rx=arrive+k*150;
            while(next_tick<rx){tick(next_tick);next_tick+=2000;}
            float pct[6]={};src.push_back(row_t+int64_t(k)*2778);
            ring.put(play?po.play(rx,2778):rx,pct);
        }
    }
    for(int k=0;k<50;++k){tick(next_tick);next_tick+=2000;}
    o.mean_delay_ms=dn?dsum/dn:0;
    return o;
}
void test_playout() {
    const int secs=60;
    const uint32_t n=uint32_t(secs*60*6);
    for(double jit:{0.0,1.0,3.0,6.0}) {
        const OrderCheck z=order_d(false,jit,secs),p=order_d(true,jit,secs);
        std::printf("D: jitter %.0f ms: newest-sample hold used %u of %u (%.1f %%), source-to-tick %.2f ms; play-out used %u (%.1f %%), skipped %u, backwards %u, source-to-tick %.2f ms (+%.2f ms)\n",
            jit,z.used,n,100.0*z.used/n,z.mean_delay_ms,p.used,100.0*p.used/n,p.skipped,p.backwards,p.mean_delay_ms,p.mean_delay_ms-z.mean_delay_ms);
        check(p.backwards==0,"D play-out never goes backwards (jitter "+std::to_string(jit)+")");
        if(jit<=3.0)check(p.used==n && p.skipped==0,"D play-out uses every sub-sample in order (jitter "+std::to_string(jit)+" ms)");
        if(jit==0.0)check(z.used<n*40/100,"D the newest-sample hold uses well under half (build 44 measured ~29 %)");
    }
    // PlayOut: a pause re-anchors (resync), never plays before arrival, never out of order.
    {
        r14::fixtick::PlayOut po;po.start();int64_t prev=-1;bool before_rx=false,back=false;
        for(int i=0;i<1000;++i){const int64_t rx=int64_t(i)*2778+(i>=500?700000:0);const int64_t t=po.play(rx,2778);if(t<rx)before_rx=true;if(t<prev)back=true;prev=t;}
        check(!before_rx && !back && po.resyncs==1,"D a 0.7 s pause: one resync, order kept, never before arrival (resyncs "+std::to_string(po.resyncs)+")");
        check(po.lag_max<=r14::fixtick::kPlayDelayUs,"D the added delay is at most kPlayDelayUs");
    }
    // the cue mode 2 is valid at 250 / 500 and is a ticked mode
    {r14::CueTune t;t.mode=2;t.tick_hz=500;check(t.valid() && t.ticked() && t.run_hz()==500,"D mode 2 valid");t.tick_hz=300;check(!t.valid(),"D mode 2 at 300 Hz refused");}
}
}  // namespace

int main() {
    test_silence();
    test_settings();
    test_power();
    test_decide();
    test_playout();
    std::printf("auto46: %d checks, %d failed\n",checks,failures);
    return failures?1:0;
}
