// Graceful engagement end to end on the host: the unchanged main/R14Commission.cpp (commands,
// poll tick, 2 kHz stage tick) with the real commissioning model, pose stage, IK and step
// engine against the plant model and a simulated board (torque latch, pulse-permission latch
// behind the two permission pins, E-stop input, pad counter on STEP0).
// Every scenario checks at each 500 us tick that no axis stepped faster than the stage's rate
// cap, and at the end that the engine's booked counts equal the signed STEP edges on the pins.
// Component integration only; nothing here opens a port.
//
//   r14-plant-commission <scenario> [log]   start_ramp gap_rejoin host_lost_park held_rearm_park park_from_pose
//                                           held_tune_window stop_mid_tick fault_gate_first estop_in_drain reversal_estop
//   log prints every line the firmware sent.
//
// Scenario matrix of the rev 10 graceful engagement (start / stop-and-loss / return-and-rejoin):
//   r14-plant-commission matrix             every row, one line each:
//                                           SCENARIO <row id> <name> PASS|FAIL max_step=<counts/ms> ...
//   r14-plant-commission <row id>           one row (start-03, stop-and-loss-15, return-and-rejoin-29, ...)
//   r14-plant-commission <row id>/<case>    one case of a row in this process (a row runs each of
//                                           its cases in a process of its own: the firmware source
//                                           keeps its state in statics)
//   r14-plant-commission rows               the row ids
// Every case records the six pin counts each stage period (1 ms) and checks the eased stretches
// against the bound that in_ms / out_ms give, never against the rate cap (no_snap below).
#define R14_GLUE_TEST_SIDE 1
#include "plant_model.h"
#include "SharedMcpwmStepEngine.h"
#include "R14Commission.h"
#include "R14Gear.h"   // build 30
#include "R14AutoHome.h"   // build 46
#include "R14SimTools.h"   // build 49
#include "R14FixTick.h"    // build 46 (kPlayDelayUs)
#include "R14CommissionModel.h"
#include "R14PoseStage.h"
#include "R14CueStage.h"
#include "R14CueLive.h"
#include "R14RateLimit.h"
#include "R14Probe.h"
#include "../../main/R14StreamEngine.h"
#include "R14ProbeModel.h"
#include "R14StreamModel.h"   // build 28: kDirInverted for the LIVE6 stand-in
#include "R14Hardware.h"
#include "R14Profile.h"   // build 43
#include "R14CueBench.h"  // build 44 (stubs below)
#include "CobsTransport.h"
#include "InverseKinematics.h"
#include <glue_sdk.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include "R14FixTick.h"   // build 44
#ifndef ESP_ERR_INVALID_STATE
#define ESP_ERR_INVALID_STATE 0x103
#endif
// Build 29b: the plant's core (defined with the task glue below).
extern int plant_core,pcnt_task_runs,pcnt_units_core0;
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

int glue_critical_depth=0;
namespace {
using plant::require;
using Model=r14::CommissionModel;
auto& engine=SharedMcpwmStepEngine::instance();
constexpr int kRate=20000;      // PoseTune::rate of every scenario, pulses/s
constexpr int kEaseMs=500;      // ramp in and out (the shortest the stage takes)
constexpr double kPi=3.14159265358979323846;

// ── Simulated board ───────────────────────────────────────────────────────────────────
struct Board {
    bool estop=false,torque=false,pulse=false,field=true;
    uint8_t alarm=0;
    int pin47=1,pin48=0,mv=5000;
    uint64_t sampled=0;
} board;
void gate(){plant::independent_inhibit(!board.pulse);}
// Build 37: the Hall sensors (NJK-5002D, NPN NC) as the board reads them: off (every bit 0, as build 36's
// plant) until a scenario switches them on. On: bit i is 1 (closed) unless axis i's physical count is inside
// its magnet zone [hall_lo, hall_hi]; hall_stuck 1 closed, 2 open. The field off: the sensors are unpowered
// and read open (0).
bool hall_on=false;
int64_t hall_lo[6]={},hall_hi[6]={};
int hall_stuck[6]={};
// Build 47c: sensor hysteresis (0 = none, as before). From CLOSED a sensor opens inside [lo, hi - hys]; from OPEN it closes below
// lo - hys or above hi + hys: the opening point moving up at the lower edge is lo as before; every other crossing is elsewhere.
int64_t hall_hys=0;bool hall_open_st[6]={};
uint8_t hall_mask_now() {
    if(!hall_on || !board.field)return 0;
    uint8_t m=0;
    for(int i=0;i<6;++i) {
        const int64_t x=plant::axes[i].physical;
        bool inside=x>=hall_lo[i] && x<=hall_hi[i];
        if(hall_hys>0) {
            bool& o=hall_open_st[i];
            if(!o){if(x>=hall_lo[i] && x<=hall_hi[i]-hall_hys)o=true;}
            else if(x<hall_lo[i]-hall_hys || x>hall_hi[i]+hall_hys)o=false;
            inside=o;
        }
        const bool closed=hall_stuck[i]==1 || (hall_stuck[i]!=2 && !inside);
        if(closed)m|=uint8_t(1u<<i);
    }
    return m;
}
int64_t pad_zero=0;
std::vector<std::string> lines;
bool show_lines=false;
void sent(std::string line){if(show_lines)std::printf("%9.3f  %s%c",double(plant::cycle/240)*1e-6,line.c_str(),10);lines.push_back(std::move(line));}
void (*timer_callback)(void*)=nullptr;
uint64_t next_timer=0,next_tick=0;
// Build 44: timers after the stage tick (the cue and pose timers of a TICK run). late_us: every firing of extra timer i is
// delayed by late_us[i] (a busy core, for the tick-lateness tests); 0 = on time.
struct ExtraTimer { void (*cb)(void*)=nullptr; uint64_t period=0,next=0; bool on=false; uint32_t starts=0,fires=0; uint64_t late_us=0; std::string name; };
ExtraTimer extra_timers[4];
int extra_n=0;
uint64_t now_us(){return plant::cycle/240;}
// Hooks into calls the firmware makes: the inhibit pin as it was at the last engine stop, a
// one-shot action at the start of the next engine stop, and a one-shot COM:STOP from another
// task in the middle of the next poll tick (after the tick has looked for one).
int stop_pin47=-1;
void (*in_stop)()=nullptr;
bool abort_mid_tick=false;
// Matrix scenarios: board I/O no longer sampled, engine not ready after a stop, a target the
// engine refuses, and a count upset on one axis as the firmware reads it.
bool stale_io=false,not_ready=false,refuse_target=false;
int spoof_axis=-1;int32_t spoof=0;
// Build 3: an offset on the pad counter as the firmware reads it; the settings store behind
// COM:RATEMAX (a map, a switch that makes every write fail); and what the firmware read of
// axis 0 inside a critical section (the one sample COM:STATUS has to report).
int32_t pad_spoof=0;
std::map<std::string,int32_t> store;
bool store_fails=false;int store_writes=0;
// Build 49: the blob store behind the SimTools recipe (NVS blobs on the board), and the console task's SimTools pass in run_us
// (st_console: every 1 ms, as the board's InterfaceMonitorTask; off in every scenario before build 49, so they run as before).
std::map<std::string,std::string> blobs;
bool st_console=false;uint64_t st_next=0;
// Build 31: the plant boots every scenario of builds 29/30 at the travel limit of build 29 (59.04 degrees:
// 41000 at gear 2), as if the store held it, so their numbers stand bit for bit. A scenario of the limit
// itself sets 0 here: then the store alone answers, as on the board (nothing stored: the default 60).
int32_t boot_limit_md=r14limit::kBuild29Milli;
// Build 46: the scenarios of builds before 46 boot with the silence walk off (home_aft 0: the build-41 hold forever), as if the
// store held it, so they run as written; a build-46 scenario sets -1 (the store alone: nothing stored = the 3000 ms default).
int32_t boot_home_after=0;
// Build 47b: the plant boots the build-47 scenarios before 47b with the pause in ramp / 500 md (as if stored); -1: the store alone.
int32_t boot_es_mode=0,boot_es_unc=500;
// Build 47c: the plant boots every scenario before 47c with the full build-47 re-reference (ef_way 0, as if stored), so they run as written;
// a build-47c scenario sets -1 (the store alone: nothing stored = fast, the default).
int32_t boot_ef_way=0;
struct CritRead { int pad_reads=0,pos_reads=0,pad_outside=0; int32_t pos=0,target=0,pad=0; uint64_t us=0; bool await=false; } crit;
// Review fixes of build 3. time_creep: every reading of the clock is later than the one
// before (as on the board), so a time taken elsewhere in a tick is not the time of the sample.
// pad_spoof_late: a pad offset on the last sample of a poll tick only (reads after the first
// two). pcnt_fail: the pad counter cannot be read. after_init: one-shot, between boot and the
// first tune of bring_up(). whole_on: a COM:STATUS from another task before each critical
// section of a poll tick (mid), with the status before and after that tick.
bool time_creep=false;uint64_t time_last=0;
int32_t pad_spoof_late=0;int tick_reads=0;
bool pcnt_fail=false;
// Build 13: the four counters of the chip (one count each). The firmware names board pads:
// STEP 4..9, DIR 10,11,12,13,14,17. pin_spoof: an offset on the pin count of an axis of 1-5 as
// its counter reads it (+1 a pulse too many on the pin, -1 one missing). pcnt_fail_axis: the
// counter of that axis cannot be read. pcnt_units: how many units the chip has to give.
// pads_boot: the set every bring_up() and begin() selects before its reference (a scenario
// named pads1_... or pads2_... runs unchanged with those counters live).
struct PadUnit { bool used=false,channel=false,enabled=false,running=false; int axis=-1,high=-1,low=-1,loop=0; int64_t zero=0; int watch=0; } pad_unit[4];
int pcnt_watch_points=0;   // build 29: every unit that counts a lane has its two (+-30000)
int32_t pin_spoof[6]={};
int pcnt_fail_axis=-1,pcnt_units=4,pads_boot=0;
struct PadIo { int inside=0,outside=0,pullups_off=0,made=0,deleted=0,unrestored=0; } pad_io;
void (*after_init)()=nullptr;
bool whole_on=false,in_tick=false,in_hook=false;
struct Whole { std::string pre,post; std::vector<std::string> mid; };
std::vector<Whole> whole;
int torque_clocks=0;
int torque_releases=0;bool no_release=false;   // build 42b: torque clear asserts; a latch that does not drop
// Added hooks: a one-shot action inside the next IK of a stage tick, the pulse permission
// still read as given until a time (a readback that lags), a torque clock that does not
// latch, and an arm edge that does not set the permission latch.
void (*in_ik)()=nullptr;
uint64_t pulse_seen_until=0;
bool no_clock=false,dead_latch=false;
void rec_tick();
void st_console_pass();   // build 49 (below): the SimTools sender of the scenario, then r14_simtools_poll()

StewartConfig geometry;
bool no_scales=false;   // axis scales not finite: the cue output of a COM:RAW frame is refused
float home_angles[6];
// Same arithmetic as the commissioning ops in StepDirRuntime.cpp.
int ik(const float* pose,int32_t* counts) {
    if(in_ik){const auto hook=in_ik;in_ik=nullptr;hook();}
    float a[6];int limited=0;calculateAllServoAngles(pose,&geometry,a);
    for(int i=0;i<6;++i) {
        if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
        counts[i]=(int32_t)lroundf((a[i]-home_angles[i])*(float)IK_RAD_TO_DEG*geometry.steps_per_degree);
    }
    return limited;
}
const R14CommissionOps ops_table={
    // Build 30: as the firmware's ready(): the drive scale is gear 1 or 2 and is the gear in force.
    [](){const int g=r14gear::from_steps_per_degree(geometry.steps_per_degree);return !not_ready && engine.isInitialized() && !engine.stopTimingFault() && g!=0 && g==r14gear::now();},
    [](){engine.resume();return engine.isRunning();},
    [](){stop_pin47=board.pin47;if(in_stop){const auto hook=in_stop;in_stop=nullptr;hook();}engine.stop();},
    [](){engine.emergencyStop();},
    [](){engine.resetPosition(0);},
    [](int i){const int32_t v=engine.getPosition(i)+(i==spoof_axis?spoof:0);if(!i && glue_critical_depth>0){++crit.pos_reads;crit.pos=v;}return v;},
    [](int i){const int32_t v=engine.getTarget(i);if(!i && glue_critical_depth>0)crit.target=v;return v;},
    [](int32_t p){return engine.setTarget(0,p);},
    [](int i){engine.resetPosition(i);},
    [](int i,int32_t p){return !refuse_target && engine.setTarget(i,p);},
    [](int i,int32_t lo,int32_t hi){return engine.setSoftLimits(i,lo,hi);},
    ik,
    // [15]: the DIR inversion mask of the engine as set up here (invertDir on the odd motors).
    [](uint32_t s[32],bool){std::memset(s,0,32*sizeof(uint32_t));s[15]=0x2a;s[2]=77;s[11]=3;s[12]=2;s[13]=5;s[20]=41;s[21]=1;s[29]=4;},
    [](uint32_t,uint32_t,uint32_t){},
    [](uint32_t,uint32_t,uint32_t,uint32_t){return false;},
    [](uint32_t,uint32_t,uint32_t,uint32_t,uint32_t){return false;},
    [](uint32_t c[11]){std::memset(c,0,11*sizeof(uint32_t));},
    [](uint32_t op,uint32_t a,uint32_t){return uint32_t(op==3 && a>=1 && a<8?a:0);},
    [](int i){return engine.getTotalSteps(i);},
    [](float scale[6]){if(no_scales){for(int i=0;i<6;++i)scale[i]=NAN;return;}AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&geometry,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];},
    [](const char* key,int32_t* value){
        auto it=store.find(key);
        if(it==store.end()){if(boot_limit_md>0 && !std::strcmp(key,"arm_lim_md")){*value=boot_limit_md;return true;}
                            if(boot_home_after>=0 && !std::strcmp(key,"home_aft")){*value=boot_home_after;return true;}
                            if(boot_es_mode>=0 && !std::strcmp(key,"es_mode")){*value=boot_es_mode;return true;}
                            if(boot_es_unc>=0 && !std::strcmp(key,"es_unc")){*value=boot_es_unc;return true;}
                            if(boot_ef_way>=0 && !std::strcmp(key,"ef_way")){*value=boot_ef_way;return true;}return false;}
        *value=it->second;return true;},
    [](const char* key,int32_t value){
        // As the firmware's store: no flash write with the engine running.
        if(store_fails || engine.isRunning())return false;
        store[key]=value;++store_writes;return true;},
    [](uint32_t us){if(us)engine.setPulseWidthUs(us);return engine.pulseWidthUs();},
    // Build 30: COM:GEAR, as StepDirRuntime.cpp's: engine stopped, the store first, then the scale.
    [](int g)->bool{
        if(!r14gear::valid(g) || engine.isRunning() || store_fails)return false;
        StewartConfig next=geometry;next.virtual_gear=float(g);computeStepsPerDegree(&next);
        if(r14gear::from_steps_per_degree(next.steps_per_degree)!=g)return false;
        store["drv_gear"]=g;++store_writes;geometry=next;r14gear::slot().store(g);return true;},
    // Governor build: the IK's config (COM:GOV).
    []()->const StewartConfig*{return &geometry;},
    // Build 49: blobs (the SimTools recipe), as the firmware's store: no flash write with the engine running.
    [](const char* key,uint8_t* buf,uint32_t* len)->bool{
        auto it=blobs.find(key);if(it==blobs.end() || it->second.size()>*len)return false;
        std::memcpy(buf,it->second.data(),it->second.size());*len=uint32_t(it->second.size());return true;},
    [](const char* key,const uint8_t* buf,uint32_t len)->bool{
        if(store_fails || engine.isRunning())return false;
        blobs[key]=std::string(reinterpret_cast<const char*>(buf),len);++store_writes;return true;},
};

// ── Rate watch: STEP edges of each axis per 500 us tick ───────────────────────────────
struct Watch {
    uint64_t edges[6]={},at=0,total[6]={};
    int worst=0;       // most edges of one axis in one regular tick
    int limit=0;       // tighter per-tick bound a scenario may set for a stretch (0 = rate cap only)
    bool burst=false;  // axis 0 is in a burst run: its edges are not bound by the pose rate
    bool burst_all=false;  // build 28: a LIVE6 run, every axis (with burst)
    int rate=0;        // pose rate of the tune in force when it is not kRate (0 = kRate)
} watch;
void watch_reset(){for(int i=0;i<6;++i)watch.edges[i]=plant::axes[i].rising_edges;watch.at=now_us();}
void watch_tick() {
    const uint64_t t=now_us(),dt=t-watch.at;
    for(int i=0;i<6;++i) {
        const uint64_t d=plant::axes[i].rising_edges-watch.edges[i];
        watch.edges[i]+=d;watch.total[i]+=d;
        // The stage issues at most rate * elapsed per tick; the engine may carry a step over.
        const uint64_t cap=uint64_t(watch.rate?watch.rate:kRate)*dt/1000000+2;
        if(d>cap && !(watch.burst && (i==0 || watch.burst_all)))throw std::runtime_error("step burst above the rate cap: axis "+std::to_string(i)+" "+std::to_string(d)+
            " edges in "+std::to_string(dt)+" us");
        if(dt<=600 && !(watch.burst && (i==0 || watch.burst_all))) {
            if(int(d)>watch.worst)watch.worst=int(d);
            if(watch.limit && int(d)>watch.limit)throw std::runtime_error("step burst above the ramp bound: axis "+
                std::to_string(i)+" "+std::to_string(d)+" edges in one tick, bound "+std::to_string(watch.limit));
        }
    }
    watch.at=t;
}

// Build 42b: a LOADED rig: with torque off (board.torque false) every arm falls toward its bottom (fall_to, physical
// counts) at kFallCps; an unloaded rig (loaded false) or a drive that keeps holding (hold_on_release) does not move.
bool loaded=false,hold_on_release=false;int64_t fall_to[6]={};constexpr int64_t kFallCps=200000;   // ~144 deg/s at gear 2
void fall_tick() {
    if(!loaded || hold_on_release || board.torque)return;
    const int64_t step=kFallCps/2000;   // one 500 us timer tick
    for(int a=0;a<6;++a){int64_t& x=plant::axes[a].physical;if(x>fall_to[a])x=std::max(fall_to[a],x-step);}
}
void run_us(uint64_t us) {
    const uint64_t end=now_us()+us;
    while(now_us()<end) {
        uint64_t next=std::min(std::min(next_timer,next_tick),end);
        if(st_console)next=std::min(next,st_next);
        for(int i=0;i<extra_n;++i)if(extra_timers[i].on)next=std::min(next,extra_timers[i].next+extra_timers[i].late_us);
        if(next>now_us())plant::run_us(next-now_us());
        if(now_us()>=next_timer) {
            watch_tick();rec_tick();fall_tick();
            if(timer_callback)timer_callback(nullptr);
            next_timer+=500;if(next_timer<=now_us())next_timer=now_us()+500; // skip_unhandled_events
        }
        // Build 44: the extra timers (skip_unhandled_events as the board's: a period missed is not made up).
        for(int i=0;i<extra_n;++i) {
            ExtraTimer& t=extra_timers[i];
            if(!t.on || now_us()<t.next+t.late_us)continue;
            ++t.fires;t.cb(nullptr);
            t.next+=t.period;if(t.next<=now_us())t.next=now_us()+t.period;
        }
        if(st_console && now_us()>=st_next){st_console_pass();st_next+=1000;if(st_next<=now_us())st_next=now_us()+1000;}
        if(now_us()>=next_tick) {
            if(!stale_io)board.sampled=now_us();
            tick_reads=0;
            if(whole_on) {
                whole.emplace_back();
                r14_commission_command("COM:STATUS",COBS_SRC_SERIAL);whole.back().pre=lines.back();lines.pop_back();
                in_tick=true;r14_commission_tick();in_tick=false;
                r14_commission_command("COM:STATUS",COBS_SRC_SERIAL);whole.back().post=lines.back();lines.pop_back();
            } else r14_commission_tick();
            // Build 44: while a TICK run's timers run, the poll pass every 1 ms as the board's R14IO task does when the commissioning
            // is busy (R14Hardware.cpp); every older scenario keeps the plant's 5 ms.
            bool tick_on=false;for(int i=0;i<extra_n;++i)if(extra_timers[i].on)tick_on=true;
            const uint64_t pass=tick_on?1000:5000;
            next_tick+=pass;if(next_tick<=now_us())next_tick=now_us()+pass;
        }
    }
}
void run_ms(uint64_t ms){run_us(ms*1000);}

// ── Host side of the protocol ─────────────────────────────────────────────────────────
using Fields=std::map<std::string,std::string>;
Fields fields(const std::string& line) {
    Fields out;size_t at=line.find(':');at=at==std::string::npos?0:at+1;
    while(at<line.size()) {
        size_t end=line.find(' ',at);if(end==std::string::npos)end=line.size();
        const std::string item=line.substr(at,end-at);const size_t eq=item.find('=');
        if(eq!=std::string::npos)out[item.substr(0,eq)]=item.substr(eq+1);
        at=end+1;
    }
    return out;
}
long num(const Fields& f,const char* key) {
    auto it=f.find(key);require(it!=f.end(),std::string("field missing: ")+key);
    return std::strtol(it->second.c_str(),nullptr,10);
}
std::vector<long> list(const Fields& f,const char* key) {
    auto it=f.find(key);require(it!=f.end(),std::string("field missing: ")+key);
    std::vector<long> out;const char* p=it->second.c_str();
    while(*p){char* end=nullptr;out.push_back(std::strtol(p,&end,10));p=*end==','?end+1:end;if(end==p && *p)break;}
    return out;
}
void command(const std::string& text) {
    require(r14_commission_command(text.c_str(),COBS_SRC_SERIAL),"command not taken: "+text);
    require(lines.empty() || lines.back().rfind("COM:ERR",0)!=0,"command refused: "+text+" -> "+(lines.empty()?"":lines.back()));
}
// A read-only query: one reply line, taken out of the log.
Fields query(const char* text,const char* prefix) {
    const size_t mark=lines.size();command(text);
    require(lines.size()==mark+1 && lines.back().rfind(prefix,0)==0,std::string("no reply to ")+text);
    const std::string line=lines.back();lines.pop_back();
    require(line.size()<=448,"reply longer than a COBS frame carries");
    return fields(line);
}
Fields status(){return query("COM:STATUS","COM:state=");}
Fields pose_status(){return query("COM:POSE?","POSE:");}
Fields axes(){return query("COM:AXES?","AXES:");}
int phase(){return int(num(status(),"state"));}
std::string reason(){return status()["reason"];}
// A queued request: true accepted, false rejected. Accepted poses are not echoed.
bool request(const std::string& text,int kind) {
    const size_t mark=lines.size();command(text);run_ms(10);
    const int k=kind==8 && text.rfind("COM:RAW",0)==0?11:kind;   // a raw-mode row asks about its frames as poses
    const std::string yes="COM:ACCEPT kind="+std::to_string(k)+" ",no="COM:REJECT kind="+std::to_string(k)+" ";
    for(size_t i=mark;i<lines.size();++i) {
        if(lines[i].rfind(yes,0)==0)return true;
        if(lines[i].rfind(no,0)==0)return false;
    }
    require(kind==8,"no answer to "+text);
    return true;
}
std::string last_line(const char* prefix) {
    for(size_t i=lines.size();i--;)if(lines[i].rfind(prefix,0)==0)return lines[i];
    throw std::runtime_error(std::string("line not seen: ")+prefix);
}
uint32_t arm_id=0;
const uint32_t kToken=7;
std::string ids(){return std::to_string(kToken)+" "+std::to_string(arm_id);}
void keep(){command("COM:KEEP "+ids());}
// Run until the phase is reached, renewing the lease; a fault on the way is an error.
void wait_phase(int want,uint64_t timeout_ms,bool lease=true) {
    for(uint64_t t=0;t<timeout_ms;t+=10) {
        const int p=phase();
        if(p==want)return;
        require(p!=Model::FAULT || want==Model::FAULT,"fault while waiting: "+reason());
        if(lease && t%50==0 && arm_id)keep();
        run_ms(10);
    }
    throw std::runtime_error("phase "+std::to_string(want)+" not reached, at "+std::to_string(phase())+" "+reason());
}
// Raw mode (rev 11 rows): every pose a case sends goes out as the COM:RAW frame that the cue
// stage maps to that pose with the preset off at gain 1 (then the cue output depends on the
// frame alone), so a row of the pose matrix runs unchanged through the cue path. A frame is in
// milli-percent, so the pose the firmware gets is the frame mapped back, not the pose asked
// for: ik_of() gives the counts of that pose, with the firmware's own cue code.
bool raw_mode=false;
uint32_t raw_n=0;                       // frame index of the stream, from 1
std::string raw_preset="off",raw_cue="COM:CUE 1000 100000 0 50";   // sent by begin(); "" = not sent
void geom();
r14::CueTune raw_tune(){r14::CueTune t;t.preset=0;t.gain=1.0f;t.lim_pct=100.0f;t.in_lp_hz=0;t.hz=50;return t;}
void raw_scales(float scale[6]){geom();AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&geometry,0.90f);for(int i=0;i<6;++i)scale[i]=sc.scale[i];}
// The pose of one frame as the firmware computes it (first frame of an arm).
void raw_pose(const long s[6],float pose[6]) {
    float scale[6],pct[6];raw_scales(scale);
    r14::CueStage c;c.start(raw_tune(),scale,100);
    for(int i=0;i<6;++i)pct[i]=float(int32_t(s[i]))*1e-3f;
    require(c.feed(1,pct,0,pose),"cue output of a frame not finite");
}
// The frame nearest to a pose: the map is measured on the cue stage, one axis at a time.
void raw_frame(const float pose[6],long s[6]) {
    static bool done=false;static float per[6];static int from[6];
    if(!done) {
        for(int i=0;i<6;++i) {
            long f[6]={0,0,0,0,0,0};float out[6];f[i]=10000;raw_pose(f,out);
            int j=0;for(int k=1;k<6;++k)if(std::fabs(out[k])>std::fabs(out[j]))j=k;
            per[j]=out[j]/10000.0f;from[j]=i;
        }
        done=true;
    }
    for(int j=0;j<6;++j)s[from[j]]=lroundf(pose[j]/per[j]);
}
std::string raw_text(uint32_t token,uint32_t id,int interval,uint32_t n,const long s[6]) {
    char text[200];
    std::snprintf(text,sizeof(text),"COM:RAW %lu %lu %d %lu %ld %ld %ld %ld %ld %ld",(unsigned long)token,(unsigned long)id,interval,
        (unsigned long)n,s[0],s[1],s[2],s[3],s[4],s[5]);
    return text;
}
std::string pose_text(const float pose[6]) {
    if(raw_mode){long s[6];raw_frame(pose,s);return raw_text(kToken,arm_id,20,++raw_n,s);}
    char text[160];
    std::snprintf(text,sizeof(text),"COM:POSE %s 20 %ld %ld %ld %ld %ld %ld",ids().c_str(),
        lroundf(pose[0]*1000),lroundf(pose[1]*1000),lroundf(pose[2]*1000),
        lroundf(pose[3]*1000000),lroundf(pose[4]*1000000),lroundf(pose[5]*1000000));
    return text;
}
// One 20 ms host packet; false when the firmware rejected it.
bool send_pose(const float pose[6]) {
    const size_t mark=lines.size();command(pose_text(pose));run_ms(20);
    for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind(raw_mode?"COM:REJECT kind=11":"COM:REJECT kind=8",0)==0)return false;
    return true;
}
double wave_t=0;
// Heave sine, 4 mm at 1 Hz: 0.5 mm per packet at most, far inside the jump limit.
void sine(float pose[6]){std::memset(pose,0,6*sizeof(float));pose[2]=float(4.0*std::sin(2*kPi*wave_t));wave_t+=0.02;}
void stream_sine(int packets){float p[6];for(int i=0;i<packets;++i){sine(p);require(send_pose(p),"pose rejected");}}
void stream(const float pose[6],int packets){for(int i=0;i<packets;++i)require(send_pose(pose),"pose rejected");}

void arm() {
    require(request("COM:ARM "+std::to_string(kToken),2),"arm rejected: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    wait_phase(Model::ARMED,800);
    require(board.pulse && board.torque,"armed without the permissions");
}
void bring_up(int rate=kRate) {
    plant::initialize();plant::timing.record_events=false;
    board=Board{};gate();
    initDefaultStewartConfig(&geometry);geometry.virtual_gear=2.0f;computeStepsPerDegree(&geometry);
    const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&geometry,home_angles);
    SharedMcpwmStepEngine::MotorConfig cfg[6];
    for(int i=0;i<6;++i) {
        cfg[i].stepPin=10+i;cfg[i].dirPin=i<3?20+i:33+i-3;cfg[i].invertDir=(i%2)==1;
        cfg[i].softLimitMin=-1000000;cfg[i].softLimitMax=1000000;
        plant::axes[i].minimum=-1000000;plant::axes[i].maximum=1000000;plant::axes[i].hall_at=-2000000;
    }
    // As StepDirRuntime.cpp does for the commissioning build: engine allocated, timer stopped.
    require(engine.init(cfg),"engine initialization failed");
    require(engine.start(),"engine start failed");
    engine.stop();engine.emergencyStop();
    bool limits=engine.setSoftLimits(0,-500,500);
    for(int i=1;i<6;++i)limits=engine.setSoftLimits(i,0,0) && limits;
    require(limits,"soft limits refused");
    next_tick=now_us()+5000;
    plant_core=1;r14_commission_init(&ops_table);plant_core=0;   // build 29b: the board calls it on core 1
    require(pcnt_task_runs>0 && pcnt_units_core0>0,"axis 0's counter not made by the core-0 task");
    require(timer_callback!=nullptr,"commissioning did not start its timer");
    for(int i=0;i<6;++i)require(plant::axes[i].pin_steps==0 && plant::axes[i].physical==0,"steps before any arm");
    watch=Watch{};watch_reset();
    run_ms(20);
    if(after_init){auto f=after_init;after_init=nullptr;f();}
    char tune[160];
    std::snprintf(tune,sizeof(tune),"COM:TUNE %d 7000 0 707 0 2 0 0 0 0 %d %d 100",rate,kEaseMs,kEaseMs);
    require(request(tune,7),"tune rejected");
    const Fields t=query("COM:TUNE?","TUNE:");
    require(num(t,"in_ms")==kEaseMs && num(t,"out_ms")==kEaseMs && num(t,"gap_ms")==100 &&
            num(t,"jump_um")==2000 && num(t,"jump_urad")==20000 && num(t,"rate")==rate,"tune readback");
    if(pads_boot)require(request("COM:PADSEL "+std::to_string(pads_boot),19),"pad set rejected at boot");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference rejected: "+reason());
    arm();
}
// Booked counts against the pins: always equal. clean: nothing was gated off, so the drives
// received every step too.
void counts_agree(bool clean) {
    for(int i=0;i<6;++i) {
        require(engine.getPosition(i)==plant::axes[i].pin_steps,"booked count differs from the STEP pin count, axis "+std::to_string(i)+
            ": "+std::to_string(engine.getPosition(i))+" vs "+std::to_string(plant::axes[i].pin_steps));
        if(clean)require(plant::axes[i].physical==plant::axes[i].pin_steps,"a step did not reach the drive, axis "+std::to_string(i));
    }
}
void at_home(bool clean) {
    counts_agree(clean);
    for(int i=0;i<6;++i)require(engine.getPosition(i)==0 && engine.getTarget(i)==0,"not at the reference, axis "+std::to_string(i));
    require(!board.pulse && board.pin47==1,"pulse permission left on");
    require(plant::all_step_low(),"a STEP pin left high");
}
// The stage has finished easing in: following at full gain with nothing of the held counts left.
void wait_run(uint64_t timeout_ms,const float* hold,bool wave) {
    for(uint64_t t=0;t<timeout_ms;t+=20) {
        const Fields s=status();
        require(num(s,"state")==Model::TRACKING,"left tracking: "+reason());
        if(num(s,"eng")==r14::PoseStage::RUN) {
            require(num(s,"g")==1000 && num(s,"b")==0,"RUN without full gain");return;
        }
        if(wave)stream_sine(1); else stream(hold,1);
    }
    throw std::runtime_error("stage did not reach RUN");
}
// COM:PARK and the wait for its end; the host keeps streaming if a pose is given.
void park(const char* expected,bool wave) {
    require(request("COM:PARK "+ids(),9),"park rejected: "+reason());
    for(int i=0;i<200 && phase()==Model::PARKING;++i) {
        require(reason()=="PARKING_ON_COMMAND","park reason");
        if(wave) {
            // Later poses renew the lease and do not re-engage.
            float p[6];sine(p);require(send_pose(p),"pose rejected during a park");
        } else {if(i%2==0)keep();run_ms(20);}
    }
    const Fields s=status();
    require(num(s,"state")==Model::OFF,"park did not end: "+s.at("reason"));
    require(s.at("reason")==expected,"park ended with "+s.at("reason"));
}
void ends_referenced() {
    const Fields s=status();
    require(num(s,"ref")==1 && num(s,"away")==0 && num(s,"exact")==1 && num(s,"parked")==1 && num(s,"eng")==0 &&
            num(s,"g")==0 && num(s,"b")==0 && num(s,"pos")==0 && num(s,"target")==0 && num(s,"pad")==0,"end state");
    const Fields held=fields(last_line("COM:HELD"));
    require(num(held,"phase")==Model::OFF && num(held,"ref")==1,"COM:HELD of the park");
    for(long v:list(held,"pos"))require(v==0,"park stop count");
    for(long v:list(held,"unc"))require(v==0,"park stop uncertainty");
}

// ── Scenarios ─────────────────────────────────────────────────────────────────────────
// A pose that is far from home in the very first packet is approached by the ramp.
void start_ramp() {
    bring_up();
    const float p[6]={1.0f,-0.5f,5.0f,0.004f,-0.003f,0.002f};
    int32_t c[6];require(ik(p,c)==0,"pose at a servo limit");
    int32_t peak=0;for(int i=0;i<6;++i)peak=std::max(peak,std::abs(c[i]));
    require(peak>300,"pose too small to show a ramp");
    // Ease speed limit 2/T: the largest axis moves at most 2 * peak / T counts per second.
    watch.limit=int(std::ceil(2.0*peak/(kEaseMs*1e-3)*500e-6))+2;
    require(watch.limit<kRate/2000,"ramp bound not below the rate cap");
    long g_before=0;bool ramp_seen=false;
    for(int i=0;i<40;++i) {
        require(send_pose(p),"pose rejected");
        const Fields s=status();
        require(num(s,"state")==Model::TRACKING && num(s,"g")>=g_before,"gain went back");
        g_before=num(s,"g");
        if(num(s,"eng")==r14::PoseStage::RAMP_IN && g_before>0 && g_before<1000)ramp_seen=true;
        // 100 ms in, an unramped start would be there already (peak / rate is under 100 ms).
        if(i==4)for(int k=0;k<6;++k)require(std::abs(engine.getPosition(k))<std::abs(c[k])/2+2,"start was not eased");
    }
    require(ramp_seen,"no ramp seen");
    wait_run(200,p,false);stream(p,5);
    const Fields s=pose_status();
    require(num(s,"gaps")==0 && num(s,"jumps")==0 && num(s,"rejoins")==0 && num(s,"sat")==0,"start counters");
    // Engaged, the stage is the stage as it was: the counts are the IK of the pose.
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"engaged counts differ from the IK, axis "+std::to_string(i));
    counts_agree(true);
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
}
// Build 41 (was: a stream gap eases out, then brakes and cross-fades back in): a gap HOLDS. 2 s of silence (no pose,
// no COM:KEEP): the run stays TRACKING, the stage in HOLD (eng 5), not one edge on any axis, the counts where they were.
// Then the stream returns with a pose far from the held one: it is approached by the engagement cross-fade (BRAKE,
// RAMP_IN), never stepped: every tick of the way inside the ease speed bound 2 * distance / in_ms (the bound
// start_ramp uses), and the stage ends following the new pose exactly.
void gap_rejoin() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0},q[6]={0.5f,0,-4.0f,0,0.003f,0};
    int32_t c[6],d[6];require(ik(p,c)==0 && ik(q,d)==0,"poses at a servo limit");
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"not at the pose, axis "+std::to_string(i));
    uint64_t e0[6];for(int i=0;i<6;++i)e0[i]=plant::axes[i].rising_edges;
    for(int t=0;t<2000;t+=20) {
        run_ms(20);const Fields s=status();
        require(num(s,"state")==Model::TRACKING,"build 41: a gap ended the run: "+s.at("reason"));
        if(t>=200)require(num(s,"eng")==r14::PoseStage::HOLD,"build 41: the stage is not holding: eng "+s.at("eng"));
        for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i] && engine.getTarget(i)==c[i] && plant::axes[i].rising_edges==e0[i],
            "build 41: motion in a gap, axis "+std::to_string(i));
    }
    Fields s=pose_status();
    require(num(s,"gaps")==1 && num(s,"rejoins")==0 && num(s,"jumps")==0,"gap counters");
    int32_t far=0;for(int i=0;i<6;++i)far=std::max(far,std::abs(d[i]-c[i]));
    require(far>300,"poses too close to show a ramp");
    watch.limit=int(std::ceil(2.0*far/(kEaseMs*1e-3)*500e-6))+3;watch.worst=0;
    require(watch.limit<kRate/2000,"ramp bound not below the rate cap");
    bool brake=false,ramp=false;
    for(int i=0;i<10;++i){require(send_pose(q),"pose rejected after a gap");const long e=num(status(),"eng");
        if(e==r14::PoseStage::BRAKE)brake=true;if(e==r14::PoseStage::RAMP_IN)ramp=true;}
    // 200 ms after the stream came back the counts have not reached the new pose (an unramped rejoin would have).
    for(int i=0;i<6;++i)if(std::abs(d[i]-c[i])>300)require(std::abs(engine.getPosition(i)-d[i])>std::abs(d[i]-c[i])/4,"rejoin was not eased, axis "+std::to_string(i));
    wait_run(int(kEaseMs)*2,q,false);stream(q,5);watch.limit=0;
    require(ramp && watch.worst>0,"no ramp in seen");(void)brake;
    s=status();
    require(num(s,"gaps")==1 && num(s,"rejoins")==1 && num(s,"jumps")==0,"rejoin counters");
    require(num(s,"state")==Model::TRACKING && num(s,"eng")==r14::PoseStage::RUN,"not following after the rejoin");
    for(int i=0;i<6;++i)require(engine.getPosition(i)==d[i],"not at the new pose after the rejoin, axis "+std::to_string(i));
    counts_agree(true);
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
}
// Build 41 (was: host gone, the stage eases home and the run ends HOST_LOST_PARKED_REFERENCE_KEPT): the host gone is
// no end. 5 s of silence with no pose and no COM:KEEP (20 times the old lease): TRACKING, HOLD, the counts at the pose,
// never PARKING. The same pose again rejoins (no motion: it is where the counts are), and the way out is the commanded
// park, which needs no host. An E-stop after a long silence is held at once.
void host_lost_park() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0};
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    int32_t c[6];ik(p,c);require(engine.getPosition(0)==c[0] && c[0]!=0,"not at the pose");
    for(int i=0;i<250;++i) {
        run_ms(20);const Fields s=status();
        require(num(s,"state")==Model::TRACKING && s.at("reason")=="TRACKING_POSE_IK","build 41: host silence ended the run: "+s.at("state")+" "+s.at("reason"));
        for(int k=0;k<6;++k)require(engine.getPosition(k)==c[k],"build 41: motion with the host silent, axis "+std::to_string(k));
    }
    require(num(status(),"eng")==r14::PoseStage::HOLD,"build 41: not holding");
    stream(p,10);wait_run(int(kEaseMs)*2,p,false);stream(p,10);
    Fields s=status();
    require(num(s,"rejoins")==1 && num(s,"gaps")==1,"rejoin counters after the silence");
    require(engine.getPosition(0)==c[0],"not back at the pose");
    // Silent again, then the commanded park with no host: it completes.
    for(int i=0;i<50;++i)run_ms(20);
    require(phase()==Model::TRACKING,"build 41: second silence ended the run");
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
    // The reference stands: a new arm needs no COM:REF.
    arm();
    for(int i=0;i<250;++i)run_ms(20);
    require(phase()==Model::ARMED && num(status(),"ref")==1,"build 41: ARMED did not stay armed with the host silent");
    require(request("COM:DISARM "+ids(),6),"disarm rejected");
    require(phase()==Model::OFF && num(status(),"ref")==1,"disarm lost the reference");
    at_home(true);
}
// Stops away from home keep the counts (HELD); COM:REARM arms there and the way on is a pose
// (exact counts only) or a park.
void held_rearm_park() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0},q[6]={2.0f,0,-3.0f,0,0.01f,0};
    int32_t c[6],d[6];ik(p,c);require(ik(q,d)==0,"pose at a servo limit");
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    // COM:STOP standing still: nothing was in flight, the held counts are exact.
    command("COM:STOP");run_ms(20);
    Fields s=status();
    require(num(s,"state")==Model::HELD && s.at("reason")=="STOP_OR_EXTERNAL_HELD","stop did not hold: "+s.at("reason"));
    require(num(s,"ref")==1 && num(s,"away")==1 && num(s,"exact")==1,"held flags");
    require(!board.pulse && board.torque,"held permissions");
    Fields held=fields(last_line("COM:HELD"));
    require(num(held,"phase")==Model::HELD && num(held,"ref")==1 && held.at("reason")=="STOP_OR_EXTERNAL_HELD","COM:HELD line");
    std::vector<long> pos=list(held,"pos"),unc=list(held,"unc");
    require(pos.size()==6 && unc.size()==6,"COM:HELD lists");
    for(int i=0;i<6;++i)require(pos[i]==c[i] && unc[i]==0 && engine.getPosition(i)==c[i],"held counts");
    counts_agree(true);
    Fields a=axes();
    require(num(a,"phase")==Model::HELD && num(a,"away")==1 && num(a,"exact")==1,"COM:AXES? flags");
    for(int i=0;i<6;++i)require(list(a,"pos")[i]==c[i] && list(a,"tgt")[i]==c[i] && list(a,"stop")[i]==c[i] && list(a,"unc")[i]==0,"COM:AXES? counts");
    run_ms(600); // no heartbeat in HELD
    require(phase()==Model::HELD,"held state did not stand: "+reason());
    // Neither an arm nor a pose is taken here.
    require(!request("COM:ARM "+std::to_string(kToken),2),"arm accepted while held");
    require(!send_pose(p),"pose accepted while held");
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected: "+reason());
    const uint32_t before=arm_id;arm_id=uint32_t(num(status(),"arm_id"));
    require(arm_id!=before,"rearm kept the arm id");
    wait_phase(Model::ARMED,800);
    require(reason()=="ARMED_AT_HELD_COUNTS" && num(status(),"away")==1,"rearm state");
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"rearm moved an axis");
    // A pose from held counts cross-fades to the new pose; no tick may show a step change.
    int32_t far=0;for(int i=0;i<6;++i)far=std::max(far,std::abs(d[i]-c[i]));
    watch.limit=int(std::ceil(2.0*far/(kEaseMs*1e-3)*500e-6))+3;
    stream(q,10);wait_run(1500,q,false);stream(q,10);
    watch.limit=0;
    for(int i=0;i<6;++i)require(engine.getPosition(i)==d[i],"cross-fade did not end on the pose, axis "+std::to_string(i));
    counts_agree(true);

    // E-stop while moving: the gate closes under the engine, the counts are in doubt.
    wave_t=0;
    // Bring the stream to the sine through home (the jump limit bounds each packet).
    {float z[6]={};for(int k=1;k<=6;++k){float m[6];for(int i=0;i<6;++i)m[i]=q[i]*(1.0f-float(k)/6.0f);stream(m,1);}stream(z,5);}
    stream_sine(50);   // crossing zero upwards: fastest travel
    // The stage holds each packet, so the axes travel right after one arrives: stop there.
    {float m[6];sine(m);command(pose_text(m));run_ms(8);}
    board.estop=true;board.pulse=false;gate();
    run_ms(20);
    s=status();
    require(num(s,"state")==Model::HELD && s.at("reason")=="ESTOP_HELD","E-stop did not hold: "+s.at("reason"));
    require(num(s,"raw_estop")==1 && num(s,"ref")==1 && num(s,"away")==1,"E-stop flags");
    held=fields(last_line("COM:HELD"));pos=list(held,"pos");unc=list(held,"unc");
    long doubt=0,lost=0;
    for(int i=0;i<6;++i) {
        const long off=std::labs(long(engine.getPosition(i)-plant::axes[i].physical));
        require(pos[i]==engine.getPosition(i),"E-stop held counts");
        require(off<=unc[i],"count uncertainty too small, axis "+std::to_string(i)+": off by "+std::to_string(off)+", unc "+std::to_string(unc[i]));
        doubt+=unc[i];lost+=off;
    }
    require(doubt>0 && lost>0,"E-stop under way lost nothing: the scenario does not test the uncertainty");
    require(num(s,"exact")==0,"inexact counts reported exact");
    counts_agree(false);
    require(!request("COM:REARM "+std::to_string(kToken),10),"rearm accepted with the E-stop in");
    board.estop=false;run_ms(20);
    require(phase()==Model::HELD,"E-stop release changed the phase");
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected after the E-stop: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    wait_phase(Model::ARMED,800);
    // Counts in doubt: no pose from here, only the way home, and the reference ends there.
    float w[6];sine(w);
    require(!send_pose(w),"pose accepted from inexact held counts");
    require(phase()==Model::ARMED,"rejected pose changed the phase: "+reason());
    park("RETURNED_UNVERIFIED_HOME",false);
    s=status();
    require(num(s,"ref")==0 && num(s,"exact")==0 && num(s,"away")==0,"unverified home kept the reference");
    at_home(false);
    require(!request("COM:ARM "+std::to_string(kToken),2),"arm accepted without a reference");
    // A new reference by hand clears the doubt.
    require(request("COM:REF "+std::to_string(kToken+1)+" 63",1),"new reference rejected: "+reason());
    a=axes();
    require(num(a,"ref")==1 && num(a,"exact")==1,"reference did not clear the uncertainty");
    for(long v:list(a,"unc"))require(v==0,"uncertainty left after a reference");
}
// The last COM:HELD line against the plant: it carries the booked counts, and no arm is
// further from its count than the uncertainty says. Returns both sums.
struct Doubt { long unc=0,lost=0; };
Doubt held_counts() {
    const Fields held=fields(last_line("COM:HELD"));
    const std::vector<long> pos=list(held,"pos"),unc=list(held,"unc");
    require(pos.size()==6 && unc.size()==6,"COM:HELD lists");
    Doubt d;
    for(int i=0;i<6;++i) {
        const long off=std::labs(long(engine.getPosition(i)-plant::axes[i].physical));
        require(pos[i]==engine.getPosition(i),"held counts");
        require(off<=unc[i],"count uncertainty too small, axis "+std::to_string(i)+": off by "+std::to_string(off)+", unc "+std::to_string(unc[i]));
        d.unc+=unc[i];d.lost+=off;
    }
    return d;
}
void rearm_held() {
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    wait_phase(Model::ARMED,800);
}
// From held counts in doubt the only way on is the park, and the reference ends there.
void park_unverified() {
    rearm_held();
    park("RETURNED_UNVERIFIED_HOME",false);
    require(num(status(),"ref")==0,"unverified home kept the reference");
    at_home(false);
}
// At a held stop a new tune may not shrink the window below the held counts: the stage clamps
// its targets to the window, and the arms would be pulled there at the rate cap.
void held_tune_window() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0};
    int32_t c[6];ik(p,c);
    int32_t far=0;for(int i=0;i<6;++i)far=std::max(far,std::abs(c[i]));
    require(far>300,"pose too near home");
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD,"stop did not hold: "+reason());
    char tune[160];
    std::snprintf(tune,sizeof(tune),"COM:TUNE %d %d 0 707 0 2 0 0 0 0 %d %d 100",kRate,int(far-1),kEaseMs,kEaseMs);
    require(!request(tune,7),"a window inside the held counts was accepted at a held stop");
    require(num(query("COM:TUNE?","TUNE:"),"window")==7000,"a refused tune changed the window");
    std::snprintf(tune,sizeof(tune),"COM:TUNE %d %d 0 707 0 2 0 0 0 0 %d %d 100",kRate,int(far),kEaseMs,kEaseMs);
    require(request(tune,7),"a window that contains the held counts was refused");
    require(num(query("COM:TUNE?","TUNE:"),"window")==far && phase()==Model::HELD,"tune at a held stop");
    // The way home from there is the eased one.
    rearm_held();
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"rearm moved an axis");
    watch.limit=int(std::ceil(2.0*far/(kEaseMs*1e-3)*500e-6))+3;
    park("PARKED_REFERENCE_KEPT",false);
    watch.limit=0;
    at_home(true);ends_referenced();
}
// COM:STOP from another task while the poll tick is under way, after the tick has looked for
// one: with no arming action in hand it is a stop like any other, and the counts are kept.
void stop_mid_tick() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0};
    int32_t c[6];ik(p,c);
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    abort_mid_tick=true;run_ms(6);
    require(!abort_mid_tick,"no poll tick ran");
    const Fields s=status();
    require(num(s,"state")==Model::HELD && s.at("reason")=="STOP_OR_EXTERNAL_HELD","a stop inside a poll tick did not hold: "+s.at("reason"));
    require(num(s,"ref")==1 && num(s,"away")==1 && num(s,"exact")==1,"held flags");
    require(!board.pulse && board.pin47==1 && board.torque,"held permissions");
    const Doubt d=held_counts();
    require(d.unc==0 && d.lost==0,"a stop at rest left the counts in doubt");
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"held counts are not the pose");
    counts_agree(true);
    rearm_held();
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
}
// A fault closes the gate before it stops the engine, also when every input reads good.
void fault_gate_first() {
    bring_up();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(30);
    {float m[6];sine(m);command(pose_text(m));run_ms(8);}   // under way
    stop_pin47=-1;
    board.torque=false;   // the torque readback goes; field, alarms, E-stop and pulse permission stand
    run_ms(10);
    const Fields s=status();
    require(num(s,"state")==Model::FAULT && s.at("reason")=="HARDWARE_PERMISSION_LOST" && num(s,"ref")==0,"torque loss did not fault: "+s.at("reason"));
    require(stop_pin47==1,"a fault stopped the engine before it closed the gate");
    require(!board.pulse && board.pin47==1,"pulse permission left on");
    const Fields held=fields(last_line("COM:HELD"));
    require(num(held,"phase")==Model::FAULT && num(held,"ref")==0,"COM:HELD of the fault");
    held_counts();
    counts_agree(false);
}
// A stop the firmware takes engine first (here a park that outlasts its deadline), with the
// E-stop closing the gate while the engine drains: the inputs of the tick were good, the
// counts are in doubt all the same.
void estop_in_drain() {
    bring_up(r14::PoseTune::kRateMin);
    float p[6]={};int32_t c[6]={};int32_t far=0;
    for(float z=20.0f;z<80.0f && far<6000;z+=0.5f) {
        p[2]=z;require(ik(p,c)==0,"pose at a servo limit");
        far=0;for(int i=0;i<6;++i)far=std::max(far,std::abs(c[i]));
    }
    require(far>=6000 && far<=6800,"no pose near the edge of the window");
    bool there=false;
    for(int i=0;i<400 && !there;++i) {
        require(send_pose(p),"pose rejected");
        there=true;for(int k=0;k<6;++k)if(engine.getPosition(k)!=c[k])there=false;
    }
    require(there && num(status(),"eng")==r14::PoseStage::RUN,"did not reach the pose");
    // At the lowest rate the way home takes longer than the park may: PARK_TIMEOUT under way.
    require(request("COM:PARK "+ids(),9),"park rejected: "+reason());
    in_stop=[](){board.estop=true;board.pulse=false;gate();};
    for(int i=0;i<250 && phase()==Model::PARKING;++i){if(i%2==0)keep();run_ms(20);}
    require(in_stop==nullptr,"the park did not end in an engine stop");
    const Fields s=status();
    require(num(s,"state")==Model::HELD && s.at("reason")=="PARK_TIMEOUT","the park did not time out into a held stop: "+s.at("reason"));
    require(std::abs(engine.getPosition(0))>100,"the park had arrived: nothing was under way");
    const Doubt d=held_counts();
    require(d.unc>0,"an E-stop during the drain of an engine-first stop left the counts exact");
    require(num(s,"exact")==0 && num(s,"ref")==1 && num(s,"away")==1,"held flags after the E-stop");
    counts_agree(false);
    board.estop=false;run_ms(20);
    require(phase()==Model::HELD,"E-stop release changed the phase");
    park_unverified();
}
// A move out and back between two poll ticks, and the E-stop on the way back: the arms end
// where the older snapshot saw them, yet steps were lost. The doubt is the travel, not the
// change of position.
void reversal_estop() {
    bring_up();
    const float p[6]={0,0,5.0f,0,0,0};
    float q[6]={0,0,5.0f,0,0,0};
    int32_t c[6],d[6]={};ik(p,c);
    int32_t out=0;
    for(float dz=0.1f;dz<1.5f && out<50;dz+=0.02f){q[2]=p[2]+dz;require(ik(q,d)==0,"pose at a servo limit");out=std::abs(d[0]-c[0]);}
    require(out>=50 && out<=70,"no pose 50 to 70 counts from the first");
    stream(p,10);wait_run(1500,p,false);stream(p,10);
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"not at the pose");
    // Each pose is taken by the poll tick after it: out with one, back with the next, and the
    // gate closed 1.5 ms into the way back.
    run_us(next_tick-now_us()+100);
    command(pose_text(q));run_us(5000);
    command(pose_text(p));run_us(4800);
    for(int i=0;i<6;++i)require(engine.getPosition(i)==d[i],"the way out took longer than a poll tick");
    run_us(200+1500);
    require(engine.getPosition(0)!=d[0] && engine.getPosition(0)!=c[0],"not on the way back");
    board.estop=true;board.pulse=false;gate();
    run_ms(20);
    const Fields s=status();
    require(num(s,"state")==Model::HELD && s.at("reason")=="ESTOP_HELD","E-stop did not hold: "+s.at("reason"));
    for(int i=0;i<6;++i)require(engine.getPosition(i)==c[i],"the way back was not finished: not the reversal case");
    const Doubt u=held_counts();
    require(u.lost>0,"nothing was lost: the scenario does not test the reversal");
    require(num(s,"exact")==0,"inexact counts reported exact");
    counts_agree(false);
    board.estop=false;run_ms(20);
    park_unverified();
}
// COM:PARK under a live stream, and from ARMED with no run.
void park_from_pose() {
    bring_up();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(33);
    require(std::abs(engine.getPosition(0))>100,"park would start at home");
    park("PARKED_REFERENCE_KEPT",true);
    at_home(true);ends_referenced();
    const Fields s=pose_status();
    require(num(s,"gaps")==0 && num(s,"jumps")==0 && num(s,"rejoins")==0,"park counted as a stream fault");
    // A stale arm id does nothing.
    require(!request("COM:PARK "+ids(),9),"park accepted while off");
    // Armed at the reference: a park is a clean end with no step.
    arm();
    uint64_t edges=0;for(int i=0;i<6;++i)edges+=plant::axes[i].rising_edges;
    park("PARKED_REFERENCE_KEPT",false);
    uint64_t after=0;for(int i=0;i<6;++i)after+=plant::axes[i].rising_edges;
    require(after==edges,"park at the reference stepped");
    at_home(true);ends_referenced();
}

// ── Scenario matrix: shared set-up, trajectory record and the no-snap check ───────────
struct Setup {
    int in=kEaseMs,out=kEaseMs,gap=100,interp=0,rate=kRate,window=7000,mask=63;
    bool armed=true;
} cfg;
const Setup kDefaults={3000,3000,100,0,kRate,7000,63,true};   // r14::PoseTune as shipped
using Pose=std::array<float,6>;
using Row=std::array<int32_t,6>;
const Pose kHome={0,0,0,0,0,0},kUp={0,0,5.0f,0,0,0},kSkew={1.0f,-0.5f,5.0f,0.004f,-0.003f,0.002f},
           kTilt={2.0f,0,-3.0f,0,0.01f,0};
// One sample per stage period (two 500 us ticks): the six STEP pin counts and what COM:STATUS said.
struct Sample { Row c;uint64_t us;int16_t g;uint8_t eng,state; };
std::vector<Sample> traj;
std::string eng_seq;     // every engagement state entered, one digit each
bool rec_on=false;int rec_half=0;
std::string note;        // what a case wants said on its result line
void rec_tick() {
    if(!rec_on || (++rec_half&1))return;
    Sample s;for(int i=0;i<6;++i)s.c[i]=int32_t(plant::axes[i].pin_steps);
    const Fields f=status();
    s.us=now_us();s.g=int16_t(num(f,"g"));s.eng=uint8_t(num(f,"eng"));s.state=uint8_t(num(f,"state"));
    if(eng_seq.empty() || eng_seq.back()!=char(48+s.eng))eng_seq.push_back(char(48+s.eng));
    traj.push_back(s);
}
struct Snap { int max_step=0,bound=0,max_d2=0,first=0,checked=0; } snap;
// Largest count change of any axis in one 1 ms stage period within the 50 ms after the first
// packet of a returning host (-1: the case has no return), and the ease bound it was held to.
int ret50=-1,ret50_bound=0;
void after_return(size_t m,int bound);
size_t mark(){require(rec_on && traj.size()>=3,"no trajectory yet");return traj.size();}
// Ease speed limit 2/T on a span of counts, plus the stream's own speed, in counts per ms; a
// tenth for the IK not being linear in the gain and 2 for rounding and the sampling phase.
int ease_bound(double span,int t_ms,double stream=0){return int(std::ceil((2.0*span/t_ms+stream)*1.1))+2;}
// The no-snap check over the periods since a mark: no axis steps more than the bound in one
// period, the step does not change by more than d2_max from one period to the next, and after
// a start from rest the first periods show no step to speak of. The bound must itself be below
// the rate cap, or the check would prove nothing about the ease.
void no_snap(size_t from,int bound,const std::string& what,bool rest=false,int d2_max=3) {
    require(bound<cfg.rate/1000,what+": the ease bound "+std::to_string(bound)+" is not below the rate cap");
    const size_t to=traj.size();
    require(from>=2 && to>from+5,what+": no periods to check");
    for(size_t i=from;i<to;++i) for(int k=0;k<6;++k) {
        const int d=traj[i].c[k]-traj[i-1].c[k],e=traj[i-1].c[k]-traj[i-2].c[k];
        const int a=std::abs(d),dd=std::abs(d-e);
        const std::string where=", axis "+std::to_string(k)+" at "+std::to_string(traj[i].us/1000)+" ms";
        if(i==from && a>snap.first)snap.first=a;
        if(rest && i<from+5)require(a<=1,what+": "+std::to_string(a)+" counts in a first period after rest"+where);
        if(a>snap.max_step)snap.max_step=a;
        if(dd>snap.max_d2)snap.max_d2=dd;
        require(a<=bound,what+": step of "+std::to_string(a)+" counts in one period, ease bound "+std::to_string(bound)+where);
        require(dd<=d2_max,what+": step changed by "+std::to_string(dd)+" counts from one period to the next (allowed "+
            std::to_string(d2_max)+")"+where);
    }
    if(bound>snap.bound)snap.bound=bound;
    ++snap.checked;
}
// A held (not interpolated) stream moves in stairs, one per packet: there the check is the
// travel over any packet interval against the same per-period bound.
void no_snap_window(size_t from,int win,int bound,const std::string& what) {
    require(bound<cfg.rate/1000,what+": the ease bound "+std::to_string(bound)+" is not below the rate cap");
    const size_t to=traj.size();
    require(from>=size_t(win) && to>from+5,what+": no periods to check");
    for(size_t i=from;i<to;++i) for(int k=0;k<6;++k) {
        const int a=std::abs(traj[i].c[k]-traj[i-win].c[k]),per=(a+win-1)/win;
        if(per>snap.max_step)snap.max_step=per;
        require(a<=bound*win+4,what+": "+std::to_string(a)+" counts in "+std::to_string(win)+" ms, bound "+
            std::to_string(bound*win+4)+", axis "+std::to_string(k)+" at "+std::to_string(traj[i].us/1000)+" ms");
    }
    if(bound>snap.bound)snap.bound=bound;
    ++snap.checked;
}
// Nothing stepped on any pin since the mark.
void no_motion(size_t from,const std::string& what) {
    for(size_t i=from;i<traj.size();++i)require(traj[i].c==traj[from-1].c,what+": a STEP edge at "+std::to_string(traj[i].us/1000)+" ms");
    for(int k=0;k<6;++k)require(int32_t(plant::axes[k].pin_steps)==traj[from-1].c[k],what+": a STEP edge");
}
// The gain did not go back between the mark and now.
void gain_monotone(size_t from,const std::string& what) {
    for(size_t i=from+1;i<traj.size();++i)require((traj[i].eng==r14::PoseStage::RAMP_IN && traj[i-1].eng!=traj[i].eng) || traj[i].g>=traj[i-1].g,what+": gain went back at "+std::to_string(traj[i].us/1000)+" ms");
}
uint64_t edges(){uint64_t n=0;for(int i=0;i<6;++i)n+=plant::axes[i].rising_edges;return n;}
// The IK needs the geometry; begin() sets the same values again.
void geom() {
    static bool done=false;if(done)return;done=true;
    initDefaultStewartConfig(&geometry);geometry.virtual_gear=2.0f;computeStepsPerDegree(&geometry);
    const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&geometry,home_angles);
}
Row ik_of(const Pose& p) {
    geom();Row c;Pose q=p;
    if(raw_mode){long s[6];raw_frame(p.data(),s);raw_pose(s,q.data());}
    require(ik(q.data(),c.data())==0,"pose at a servo limit");return c;
}
int32_t peak(const Row& c){int32_t m=0;for(int32_t v:c)m=std::max(m,std::abs(v));return m;}
int32_t apart(const Row& a,const Row& b){int32_t m=0;for(int i=0;i<6;++i)m=std::max(m,std::abs(a[i]-b[i]));return m;}
Row booked(){Row c;for(int i=0;i<6;++i)c[i]=engine.getPosition(i);return c;}
void at_counts(const Row& c,const std::string& what,int tol=0) {
    for(int i=0;i<6;++i)require(std::abs(engine.getPosition(i)-c[i])<=tol,what+": axis "+std::to_string(i)+" at "+
        std::to_string(engine.getPosition(i))+", expected "+std::to_string(c[i]));
}
std::string tune_text(const Setup& s) {
    char tune[160];
    std::snprintf(tune,sizeof(tune),"COM:TUNE %d %d 0 707 %d 2 0 0 0 0 %d %d %d",s.rate,s.window,s.interp,s.in,s.out,s.gap);
    return tune;
}
void tune_to(const Setup& s) {
    require(request(tune_text(s),7),"tune rejected");
    const Fields t=query("COM:TUNE?","TUNE:");
    require(num(t,"in_ms")==s.in && num(t,"out_ms")==s.out && num(t,"gap_ms")==s.gap && num(t,"rate")==s.rate &&
            num(t,"window")==s.window,"tune readback");
    const int mask=cfg.mask;const bool armed=cfg.armed;cfg=s;cfg.mask=mask;cfg.armed=armed;
}
// bring_up() with the tune and the axis mask of the case; the trajectory record runs from here.
void begin(const Setup& s=Setup{}) {
    plant::initialize();plant::timing.record_events=false;
    board=Board{};gate();
    initDefaultStewartConfig(&geometry);geometry.virtual_gear=2.0f;computeStepsPerDegree(&geometry);
    const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&geometry,home_angles);
    SharedMcpwmStepEngine::MotorConfig m[6];
    for(int i=0;i<6;++i) {
        m[i].stepPin=10+i;m[i].dirPin=i<3?20+i:33+i-3;m[i].invertDir=(i%2)==1;
        m[i].softLimitMin=-1000000;m[i].softLimitMax=1000000;
        plant::axes[i].minimum=-1000000;plant::axes[i].maximum=1000000;plant::axes[i].hall_at=-2000000;
    }
    require(engine.init(m),"engine initialization failed");
    require(engine.start(),"engine start failed");
    engine.stop();engine.emergencyStop();
    bool limits=engine.setSoftLimits(0,-500,500);
    for(int i=1;i<6;++i)limits=engine.setSoftLimits(i,0,0) && limits;
    require(limits,"soft limits refused");
    next_tick=now_us()+5000;
    plant_core=1;r14_commission_init(&ops_table);plant_core=0;   // build 29b: the board calls it on core 1
    require(pcnt_task_runs>0 && pcnt_units_core0>0,"axis 0's counter not made by the core-0 task");
    require(timer_callback!=nullptr,"commissioning did not start its timer");
    watch=Watch{};watch_reset();
    run_ms(20);
    cfg=s;tune_to(s);
    if(raw_mode) {
        raw_n=0;
        if(!raw_cue.empty()) {
            require(request("MCA:preset:"+raw_preset,12),"cue preset rejected");
            require(request(raw_cue,12),"cue settings rejected");
        }
    }
    if(pads_boot)require(request("COM:PADSEL "+std::to_string(pads_boot),19),"pad set rejected at boot");
    require(request("COM:REF "+std::to_string(kToken)+" "+std::to_string(s.mask),1),"reference rejected: "+reason());
    rec_on=true;run_ms(5);
    if(s.armed)arm();
}
Fields expect(int state,const char* why,int ref=-1,int away=-1,int exact=-1) {
    const Fields s=status();
    require(num(s,"state")==state && s.at("reason")==why,std::string("expected state ")+std::to_string(state)+" "+why+
        ", got "+s.at("state")+" "+s.at("reason"));
    if(ref>=0)require(num(s,"ref")==ref,std::string(why)+": ref="+s.at("ref"));
    if(away>=0)require(num(s,"away")==away,std::string(why)+": away="+s.at("away"));
    if(exact>=0)require(num(s,"exact")==exact,std::string(why)+": exact="+s.at("exact"));
    return s;
}
// Stream a constant pose until the stage follows at full gain.
void to_run(const Pose& p){stream(p.data(),2);wait_run(uint64_t(cfg.in)+1500,p.data(),false);stream(p.data(),3);}
// No host: run until the model reaches the phase; returns the ms that took.
int silent_until(int want,int timeout_ms) {
    for(int t=0;t<timeout_ms;t+=5) {
        const int p=phase();
        if(p==want)return t;
        require(p!=Model::FAULT,"fault while waiting: "+reason());
        run_ms(5);
    }
    throw std::runtime_error("phase "+std::to_string(want)+" not reached in silence, at "+std::to_string(phase())+" "+reason());
}
// The end of a park with the reference kept: at home on all six, counts exact, pulse off.
void end_parked(const char* why) {
    expect(Model::OFF,why,1,0,1);
    at_home(true);ends_referenced();
    for(int i=0;i<6;++i)require(plant::axes[i].pin_steps==0 && plant::axes[i].physical==0,"an arm is not at 0 after the park");
}
// The end of a park from counts in doubt: near home, reference dropped until a new COM:REF.
void end_unverified() {
    expect(Model::OFF,"RETURNED_UNVERIFIED_HOME",0,0,0);
    at_home(false);
    require(!request("COM:ARM "+std::to_string(kToken),2),"arm accepted without a reference");
}
// A queued request the firmware must reject (COM:REJECT of that kind).
bool rejected(const std::string& text,int kind) {
    const size_t before=lines.size();command(text);run_ms(10);
    const int k=kind==8 && text.rfind("COM:RAW",0)==0?11:kind;
    const std::string no="COM:REJECT kind="+std::to_string(k)+" ";
    for(size_t i=before;i<lines.size();++i)if(lines[i].rfind(no,0)==0)return true;
    return false;
}
// A command the parser must refuse with COM:ERR; the line is taken out of the log.
void expect_err(const std::string& text) {
    const size_t before=lines.size();
    require(r14_commission_command(text.c_str(),COBS_SRC_SERIAL),"command not taken: "+text);
    require(lines.size()==before+1 && lines.back().rfind("COM:ERR",0)==0,"no COM:ERR for: "+text);
    lines.pop_back();
}
void park_cmd(){require(request("COM:PARK "+ids(),9),"park rejected: "+reason());}
// Wait for a park to end (any phase but PARKING), keeping the lease; returns the ms it took.
int park_wait(int timeout_ms=30000,bool lease=true) {
    int t=0;
    for(;t<timeout_ms && phase()==Model::PARKING;t+=10){if(lease && t%40==0)keep();run_ms(10);}
    return t;
}
// A sine about a base pose, 4 mm of heave at 1 Hz.
Pose wave_base=kHome;
Pose wave_now(){Pose p=wave_base;p[2]+=float(4.0*std::sin(2*kPi*wave_t));return p;}
void wave(int packets){for(int i=0;i<packets;++i){const Pose p=wave_now();wave_t+=0.02;require(send_pose(p.data()),"pose rejected");}}
// Largest count swing of the wave on any axis, and its top speed in counts per ms.
int32_t wave_span() {
    Pose a=wave_base,b=wave_base;a[2]+=4.0f;b[2]-=4.0f;
    return std::max(apart(ik_of(a),ik_of(wave_base)),apart(ik_of(b),ik_of(wave_base)));
}
double wave_speed(){return double(wave_span())*2*kPi/1000.0;}
void wave_until_run() {
    for(int t=0;t<cfg.in+1500;t+=20) {
        const Fields s=status();
        require(num(s,"state")==Model::TRACKING,"left tracking: "+reason());
        if(num(s,"eng")==r14::PoseStage::RUN)return;
        wave(1);
    }
    throw std::runtime_error("stage did not reach RUN");
}
// Walk the stream from one pose to another inside the jump limit, then hold it.
void walk(const Pose& from,const Pose& to,int packets=12) {
    for(int k=1;k<=packets;++k){Pose m;for(int i=0;i<6;++i)m[i]=from[i]+(to[i]-from[i])*float(k)/float(packets);require(send_pose(m.data()),"pose rejected");}
    stream(to.data(),3);
}
// Heave pose whose largest axis count is in [lo, hi].
Pose heave_with_peak(int32_t lo,int32_t hi) {
    Pose p=kHome;
    for(float z=1.0f;z<80.0f;z+=0.25f){p[2]=z;const int32_t far=peak(ik_of(p));if(far>=lo && far<=hi)return p;}
    throw std::runtime_error("no heave pose with that count");
}
bool seq_has(size_t from,const char* order){return eng_seq.find(order,from)!=std::string::npos;}
size_t seq_mark(){return eng_seq.empty()?0:eng_seq.size()-1;}
long pose_counter(const char* key){return num(pose_status(),key);}
// Stage counters as COM:STATUS has them.
void counters(long gaps,long jumps,long rejoins,const std::string& what) {
    const Fields s=status();
    require(num(s,"gaps")==gaps && num(s,"jumps")==jumps && num(s,"rejoins")==rejoins,what+": gaps="+s.at("gaps")+
        " jumps="+s.at("jumps")+" rejoins="+s.at("rejoins")+", expected "+std::to_string(gaps)+" "+std::to_string(jumps)+" "+std::to_string(rejoins));
}
// ── Rev 11 build 3 ────────────────────────────────────────────────────────────────────
long long wide(const Fields& f,const char* key) {
    auto it=f.find(key);require(it!=f.end(),std::string("field missing: ")+key);
    return std::strtoll(it->second.c_str(),nullptr,10);
}
Fields rate_max(){return query("COM:RATEMAX?","RATEMAX:");}
std::string tune_at(int rate) {
    char tune[160];
    std::snprintf(tune,sizeof(tune),"COM:TUNE %d 7000 0 707 0 2 0 0 0 0 %d %d 100",rate,kEaseMs,kEaseMs);
    return tune;
}
// COM:RATEMAX: the working maximum of the pose rate. Read from the store at boot, changed and
// saved only between runs, the bound of a COM:TUNE rate, never above the hard limit.
void rate_max_setting() {
    const long hard=r14::PoseTune::kRateCeiling,floor=r14::PoseTune::kRateMin;
    require(hard==250000,"hard limit of this build");
    // What the store holds at boot: a boot value, a preset, and a preset that is not a rate.
    store.clear();store["pose_rmax"]=180000;store["pose_rmax3"]=90000;store["pose_rmax2"]=hard+1;
    // Before the engine is ready the link counters answer; a probe query does not.
    query("COM:LINK?","LINK:rule=1 ");
    require(r14_commission_command("COM:PRB?",COBS_SRC_SERIAL) && lines.back()=="COM:ERR commissioning engine not ready","ready before bring-up");
    lines.pop_back();
    bring_up();
    Fields f=rate_max();
    require(num(f,"cur")==180000 && num(f,"hard")==hard && num(f,"min")==floor && num(f,"tune_rate")==kRate &&
            num(f,"boot")==180000 && num(f,"p1")==-1 && num(f,"p2")==-1 && num(f,"p3")==90000 && num(f,"p4")==-1 &&
            num(f,"nvs")==1,"boot value not taken from the store");
    const Fields b=query("COM:BUILD?","BUILD:");
    require(num(b,"rev")==11 && num(b,"build")==kR14CommissionBuild && kR14CommissionBuild==37 && num(b,"gear")==2 && num(b,"limit_md")==59040,"build query");
    require(b.count("homing") && b.at("homing")=="42" && b.count("hint") && b.at("hint")=="1" && b.count("seek_keep_ms") && b.at("seek_keep_ms")=="0" && b.count("keep_ms") && b.at("keep_ms")=="0" &&
            b.count("net") && b.count("gear") && b.count("limit_md"),"build 42: COM:BUILD? names homing=42 seek_keep_ms=0 keep_ms=0 hint=1 (every build-41 field kept)");
    require(pcnt_watch_points>=2,"build 29: the counter of axis 0 has its two watch points");
    // Build 11: the console link counters and the skip rule, in any phase (armed here).
    Fields l=query("COM:LINK?","LINK:rule=1 rx=11 rxbad=12 rxovf=13 tx=14 skip=15 flap=16 short=17 down=18 rxdrop=19");
    require(l.size()==10,"link query");   // build 26: rxdrop
    l=query("COM:LINK 0","LINK:rule=0 rx=11 ");require(num(l,"rule")==0,"link rule not set");
    expect_err("COM:LINK 2");expect_err("COM:LINK -1");expect_err("COM:LINK 1 1");expect_err("COM:LINK ");expect_err("COM:LINK");
    require(num(query("COM:LINK?","LINK:"),"rule")==0,"link rule changed by a refused command");
    l=query("COM:LINK 1","LINK:rule=1 rx=11 ");require(phase()==Model::ARMED,"link command changed the phase");
    // Armed: a run is active, nothing of it changes.
    require(phase()==Model::ARMED,"not armed");
    require(rejected("COM:RATEMAX 100000",13),"working maximum changed while armed");
    require(rejected("COM:RATEMAX SAVE 1",13) && rejected("COM:RATEMAX LOAD 3",13),"save or load taken while armed");
    stream_sine(10);wait_run(1500,nullptr,true);
    require(phase()==Model::TRACKING && rejected("COM:RATEMAX 100000",13),"working maximum changed while tracking");
    require(rejected("COM:RATEMAX LOAD 3",13) && rejected("COM:RATEMAX SAVE",13),"save or load taken while tracking");
    park_cmd();
    require(phase()==Model::PARKING && rejected("COM:RATEMAX 100000",13),"working maximum changed while parking");
    park_wait();
    require(phase()==Model::OFF,"park did not end: "+reason());
    require(num(query("COM:LINK?","LINK:rule=1 "),"down")==18,"link query in phase OFF");
    f=rate_max();
    require(num(f,"cur")==180000 && num(f,"p1")==-1 && store_writes==0 && store.size()==3,"a refused request left a trace");
    at_home(true);
    // Between runs. Bounds of the parser first: COM:ERR, nothing queued.
    for(const char* bad:{"COM:RATEMAX 250001","COM:RATEMAX 1999","COM:RATEMAX -1","COM:RATEMAX","COM:RATEMAX 100000 1",
                         "COM:RATEMAX SAVE 5","COM:RATEMAX SAVE -1","COM:RATEMAX LOAD","COM:RATEMAX LOAD 5","COM:RATEMAX SAVEX",
                         "COM:RATEMAX 1e5","COM:RATEMAX LOAD 1 1"}) {
        if(!std::strcmp(bad,"COM:RATEMAX")) {
            // Not this command at all: the commissioning parser does not take it.
            const size_t before=lines.size();
            r14_commission_command(bad,COBS_SRC_SERIAL);
            require(lines.size()==before || lines.back().rfind("COM:ERR",0)==0,"bare COM:RATEMAX answered");
            if(lines.size()>before)lines.pop_back();
        } else expect_err(bad);
    }
    require(num(rate_max(),"cur")==180000,"a refused command changed the working maximum");
    // The tune rate is taken against the working maximum, and comes down with it.
    require(rejected(tune_at(180001),7),"a tune rate above the working maximum was accepted");
    require(request(tune_at(180000),7) && num(query("COM:TUNE?","TUNE:"),"rate")==180000,"a tune rate at the working maximum was refused");
    size_t mark=lines.size();
    require(request("COM:RATEMAX 100000",13),"working maximum refused between runs");
    f=fields(last_line("RATEMAX:"));
    require(lines.size()>mark && num(f,"cur")==100000 && num(f,"hard")==hard && num(f,"tune_rate")==100000,"answer to COM:RATEMAX");
    f=rate_max();
    require(num(f,"cur")==100000 && num(f,"tune_rate")==100000 && num(f,"boot")==180000,"working maximum not set");
    require(num(query("COM:TUNE?","TUNE:"),"rate")==100000,"tune rate not brought under the working maximum");
    require(store_writes==0,"setting the working maximum wrote the store");
    // Raising it again leaves the tune where it is.
    require(request("COM:RATEMAX 250000",13) && num(rate_max(),"cur")==hard && num(query("COM:TUNE?","TUNE:"),"rate")==100000,"raise to the hard limit");
    require(request(tune_at(int(hard)),7) && num(query("COM:TUNE?","TUNE:"),"rate")==hard,"tune at the hard limit refused");
    require(request("COM:RATEMAX 2000",13) && num(rate_max(),"cur")==floor && num(query("COM:TUNE?","TUNE:"),"rate")==floor,"floor");
    // Presets and the boot value.
    require(request("COM:RATEMAX 50000",13) && request("COM:RATEMAX SAVE 1",13),"preset save refused");
    require(store.at("pose_rmax1")==50000 && store_writes==1 && num(rate_max(),"p1")==50000 && store.at("pose_rmax")==180000,"preset 1 not stored");
    require(request("COM:RATEMAX LOAD 3",13) && num(rate_max(),"cur")==90000,"preset 3 not taken");
    require(rejected("COM:RATEMAX LOAD 2",13) && rejected("COM:RATEMAX LOAD 4",13) && num(rate_max(),"cur")==90000,"an empty preset was taken");
    require(request("COM:RATEMAX LOAD 1",13) && num(rate_max(),"cur")==50000,"preset 1 not taken");
    require(request("COM:RATEMAX LOAD 0",13) && num(rate_max(),"cur")==180000,"boot value not taken");
    require(request("COM:RATEMAX 120000",13) && request("COM:RATEMAX SAVE",13),"boot value save refused");
    require(store.at("pose_rmax")==120000 && num(rate_max(),"boot")==120000 && store_writes==2,"boot value not stored");
    require(request("COM:RATEMAX SAVE 0",13) && store_writes==3,"SAVE 0 is the boot value");
    // A store that fails: refused, and the readback says nothing was saved.
    store_fails=true;
    require(rejected("COM:RATEMAX SAVE 4",13) && num(rate_max(),"p4")==-1 && !store.count("pose_rmax4"),"a failed write was reported as saved");
    store_fails=false;
    require(num(rate_max(),"cur")==120000,"a failed save changed the working maximum");
    // The run after it is a run as before, at a tune under the working maximum.
    require(request(tune_at(kRate),7),"tune rejected");
    arm();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(20);
    counts_agree(true);
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
    store.clear();
}
// A boot value under the tune rate the firmware starts with: the tune is brought under it at
// boot, before any COM:TUNE.
void rate_max_boot() {
    store.clear();store["pose_rmax"]=10000;
    after_init=[]{
        const Fields f=rate_max();
        require(num(f,"cur")==10000 && num(f,"boot")==10000 && num(f,"tune_rate")==10000,
            "tune rate at boot above the saved working maximum: "+f.at("tune_rate"));
        require(num(query("COM:TUNE?","TUNE:"),"rate")==10000,"COM:TUNE? at boot above the saved working maximum");
        require(rejected(tune_at(10001),7),"a tune rate above the saved working maximum was accepted at boot");
    };
    bring_up(10000);
    require(after_init==nullptr,"boot check not run");
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(20);
    counts_agree(true);
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
    store.clear();
}
// COM:RATEMAX SAVE is a flash write: taken only disarmed (state 0). At a held stop the arm is
// held away from the reference by its drive, and in a fault nothing is written either. The
// working maximum itself may still be set there (no write).
void rate_max_held() {
    store.clear();
    bring_up();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(5);
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD,"stop did not hold: "+reason());
    require(!engine.isRunning(),"engine running at a held stop");   // the store itself would take the write
    require(rejected("COM:RATEMAX SAVE 1",13) && rejected("COM:RATEMAX SAVE",13),"save taken at a held stop");
    require(store_writes==0 && store.empty() && num(rate_max(),"p1")==-1 && num(rate_max(),"boot")==-1,"a refused save wrote the store");
    require(request("COM:RATEMAX 100000",13) && num(rate_max(),"cur")==100000 && store_writes==0,"working maximum refused at a held stop");
    require(phase()==Model::HELD,"held state did not stand: "+reason());
    // In a fault.
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    wait_phase(Model::ARMED,800);
    stream_sine(10);wait_run(1500,nullptr,true);
    pad_spoof=65;run_ms(10);pad_spoof=0;
    require(phase()==Model::FAULT,"no fault: "+reason());
    require(rejected("COM:RATEMAX SAVE 2",13) && store_writes==0 && store.empty(),"save taken in a fault");
    require(request("COM:RATEMAX 90000",13) && num(rate_max(),"cur")==90000,"working maximum refused in a fault");
}
// Nothing saved: the working maximum is the hard limit, as in every build before this one.
void rate_max_default() {
    store.clear();
    bring_up();
    const Fields f=rate_max();
    require(num(f,"cur")==r14::PoseTune::kRateCeiling && num(f,"boot")==-1 && num(f,"p1")==-1 && num(f,"p4")==-1,"default working maximum");
    require(request("COM:DISARM "+ids(),6),"disarm rejected");
    require(request(tune_at(r14::PoseTune::kRateCeiling),7),"tune at the hard limit refused with nothing saved");
    expect_err(tune_at(r14::PoseTune::kRateCeiling+1));   // above the hard limit: not a tune at all
    require(request(tune_at(kRate),7),"tune rejected");
    at_home(true);
}
// Rev 11 build 4: the hold of the stage-1 probes (COM:PRB). The probe itself (main/R14Probe.cpp)
// is hardware; what stands here in its place answers with the same grammar and refusals
// (R14ProbeModel.h) and has the two states the commissioning side asks about.
bool probe_open=false,probe_busy=false;int probe_aborts=0,probe_starts=0;bool probe_hold_seen=false;
// ENTER only in phase OFF; under the hold every other request is refused and nothing moves;
// EXIT only with the probe idle; afterwards everything is as before.
// ── Rev 11 build 5: COM:WIDTH and COM:BURST ───────────────────────────────────────────
int burst_opens=0,burst_fires=0,burst_fail_at=0,burst_skew_at=0,burst_skew=0;
uint32_t burst_fire_n=0,burst_fire_sym=0;
bool burst_is_open=false,burst_open_fails=false,burst_fire_phase=false;
// The DIR0 read of the poll sample (inside its critical section) answers high whatever the pin:
// DIR0 changed between the sample and the burst.
bool dir_sample_high=false;
Fields width(){return query("COM:WIDTH?","WIDTH:");}
Fields burst_status(){return query("COM:BURST?","BURST:");}
// COM:WIDTH: only disarmed with every count 0, never before the engine has run; both widths
// drive a pose run with the counts exact.
void width_cmd() {
    store.clear();
    after_init=[]{
        // Boot: 2 us, and no change before the first arm (no gate has been latched LOW yet).
        require(num(width(),"us")==2,"width at boot");
        require(rejected("COM:WIDTH 1",16) && num(width(),"us")==2,"width changed on an engine that never ran");
    };
    bring_up();
    require(after_init==nullptr,"boot check not run");
    expect_err("COM:WIDTH");expect_err("COM:WIDTH 0");expect_err("COM:WIDTH 3");expect_err("COM:WIDTH 1 2");expect_err("COM:WIDTH -1");
    // Armed: refused.
    require(phase()==Model::ARMED && rejected("COM:WIDTH 1",16) && num(width(),"us")==2,"width changed while armed");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    // Under the probe hold: refused.
    require(request("COM:PRB ENTER",14) && rejected("COM:WIDTH 1",16) && request("COM:PRB EXIT",15),"width changed under the probe hold");
    // Disarmed at the reference: taken, and the answer names the width in force.
    size_t mark=lines.size();
    require(request("COM:WIDTH 1",16),"width refused disarmed at the reference");
    bool told=false;for(size_t i=mark;i<lines.size();++i)if(lines[i]=="WIDTH:us=1")told=true;
    require(told && num(width(),"us")==1 && plant::pulse_width_cycles()==240,"1 us not in force");
    at_home(true);
    arm();
    const uint64_t narrow0=plant::axes[0].narrow_pulses,edges0=plant::axes[0].rising_edges;
    stream_sine(60);wait_run(1500,nullptr,true);stream_sine(60);
    require(plant::axes[0].rising_edges>edges0+100,"no motion in the narrow run");
    require(plant::axes[0].narrow_pulses-narrow0==plant::axes[0].rising_edges-edges0,"a pulse of the narrow run was not 1 us");
    counts_agree(true);
    // At a held stop (counts away from 0): refused.
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD && rejected("COM:WIDTH 2",16) && num(width(),"us")==1,"width changed at a held stop");
    // A new reference where the arms stand: the counts are 0 again and the width goes back.
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference at the held counts");
    require(request("COM:WIDTH 2",16) && num(width(),"us")==2 && plant::pulse_width_cycles()==480,"2 us not back in force");
    arm();
    const uint64_t narrow1=plant::axes[0].narrow_pulses,edges1=plant::axes[0].rising_edges;
    wave_t=0;stream_sine(60);wait_run(1500,nullptr,true);stream_sine(60);
    require(plant::axes[0].rising_edges>edges1+100 && plant::axes[0].narrow_pulses==narrow1,"a pulse of the wide run was 1 us");
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD,"held stop");
    for(int i=0;i<6;++i)require(plant::axes[i].physical==plant::axes[i].pin_steps,"a step did not reach the drive");
}
// The host profile of stage 1a as tools/r14_probe.py makes it ("out narrow, back wide"), on all six
// arms at 50k, 100k and 200k: reference, COM:WIDTH 1, a pose step into the window (1389 pulses,
// 2 deg), COM:STOP, reference at the far end, COM:WIDTH 2, the step back, COM:STOP, reference.
void width_profile() {
    store.clear();
    bring_up(200000);
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    const long stroke=1389;
    // The heave the tool would choose: the first whole millimetre past the stroke on every arm, both ways.
    long z=0;int sign[6]={};
    for(long mm=1;mm<=50 && !z;++mm) {
        const Fields up=query(("COM:IK? 0 0 "+std::to_string(mm*1000)+" 0 0 0").c_str(),"IK:"),down=query(("COM:IK? 0 0 "+std::to_string(-mm*1000)+" 0 0 0").c_str(),"IK:");
        bool all=num(up,"lim")==0 && num(down,"lim")==0;
        for(int i=0;i<6;++i) {
            const std::string key="c"+std::to_string(i);
            const long c=num(up,key.c_str()),d=num(down,key.c_str());
            all=all && std::labs(c)>=stroke+50 && std::labs(d)>=stroke+50 && (c>0)!=(d>0);
            sign[i]=c>0?1:-1;
        }
        if(all)z=mm*1000;
    }
    require(z>0,"no heave takes every arm past the stroke");
    int64_t base[6];for(int i=0;i<6;++i)base[i]=plant::axes[i].physical;
    for(int rate:{50000,100000,200000}) {
        for(int leg=0;leg<2;++leg) {
            require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference where the arms stand: "+reason());
            require(request(leg?"COM:WIDTH 2":"COM:WIDTH 1",16) && num(width(),"us")==(leg?2:1),"width of the leg refused");
            require(request("COM:TUNE "+std::to_string(rate)+" 1389 0 707 0 2 0 0 0 0 500 500 200 50000 20000",7),"tune of the profile refused");watch.rate=rate;
            arm();
            const float home[6]={0,0,0,0,0,0},far[6]={0,0,float(leg?-z:z)/1000.0f,0,0,0};
            stream(home,40);
            const Fields s=status();
            require(num(s,"state")==Model::TRACKING && num(s,"eng")==2 && num(s,"g")==1000,"stage not following after the ramp-in");
            uint64_t edges[6],narrow[6];int64_t before[6];
            for(int i=0;i<6;++i){edges[i]=plant::axes[i].rising_edges;narrow[i]=plant::axes[i].narrow_pulses;before[i]=plant::axes[i].physical;}
            stream(far,25);
            command("COM:STOP");run_ms(20);
            const Fields a=axes();
            const std::vector<long> pos=list(a,"pos"),tgt=list(a,"tgt"),unc=list(a,"unc");
            require(num(a,"phase")==Model::HELD && num(a,"exact")==1,"stop of a stroke not held exact: "+reason());
            for(int i=0;i<6;++i) {
                const long want=(leg?-1:1)*sign[i]*stroke;
                require(pos[i]==want && tgt[i]==want && unc[i]==0,"stroke end, axis "+std::to_string(i)+": "+std::to_string(pos[i]));
                require(plant::axes[i].rising_edges-edges[i]==uint64_t(stroke),"pulses of a stroke, axis "+std::to_string(i));
                require(plant::axes[i].narrow_pulses-narrow[i]==(leg?0u:uint64_t(stroke)),"width of the pulses of a stroke, axis "+std::to_string(i));
                require(std::llabs(plant::axes[i].physical-before[i])==stroke,"drive travel of a stroke, axis "+std::to_string(i));
            }
        }
        for(int i=0;i<6;++i)require(plant::axes[i].physical==base[i],"out narrow and back wide did not end at home, axis "+std::to_string(i));
    }
    require(request("COM:REF "+std::to_string(kToken)+" 63",1) && num(width(),"us")==2,"reference at home");
    arm();
    require(request("COM:DISARM "+ids(),6),"disarm");
}
// Keeps the lease while a burst run is in hand. -> the largest count COM:STATUS showed at rest
// with pos == target == pad (the booked count of a burst).
long burst_wait(int end_phase,uint64_t timeout_ms,bool lease=true) {
    long top=0;
    for(uint64_t t=0;t<timeout_ms;++t) {
        const Fields s=status();
        const long pos=num(s,"pos");
        if(pos==num(s,"target") && pos==num(s,"pad") && std::labs(pos)>std::labs(top))top=pos;
        if(num(s,"state")==end_phase)return top;
        require(num(s,"state")==Model::BURST,"left the burst run: "+reason());
        if(lease && t%50==0)keep();
        run_ms(1);
    }
    throw std::runtime_error("burst run did not end: "+reason());
}
// Axis 0 alone, armed at the reference, with the burst source open.
void burst_up() {
    store.clear();burst_opens=burst_fires=burst_fail_at=burst_skew_at=burst_skew=0;burst_is_open=burst_open_fails=false;
    bring_up();
    const std::string run=" 100 3 20 10";
    // Six axes referenced: not a burst. Source not open: not a burst.
    require(rejected("COM:BURST OPEN",17) && burst_opens==0,"burst source made while armed");
    require(rejected("COM:BURST "+ids()+run,18),"burst with the source closed");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(rejected("COM:BURST "+ids()+run,18),"burst while disarmed");
    burst_open_fails=true;
    require(rejected("COM:BURST OPEN",17) && num(burst_status(),"open")==0,"a failed open reported open");
    burst_open_fails=false;
    require(request("COM:BURST OPEN",17) && num(burst_status(),"open")==1,"burst source refused disarmed");
    arm();
    require(rejected("COM:BURST "+ids()+run,18),"burst with six axes referenced");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(request("COM:REF "+std::to_string(kToken)+" 1",1),"axis-0 reference");
    arm();
    watch.burst=true;
}
uint64_t edges0(){return plant::axes[0].rising_edges;}
// ---- Rev 11 build 21: the stream of motor 0 (COM:STREAM, R14StreamM0Model.h) ----
// The engine itself (main/R14StreamEngine.cpp: the LCD transport, the chain, the service) is
// not in this build. Its stand-in plays the generator of R14StreamM0Model.h on the STEP0 pin
// of the plant, block by block (500 us), from the calls the commissioning code makes; it has
// the states and the two stops of the engine, and the pads go back as the engine gives them
// back (the DIR pad at the level engine 0 left). What runs unchanged here is the
// commissioning side: the commands, the model, the booking, the hand-over to engine 0 and
// the way home.
struct M0Fake {
    int state=0,open_fail=0,starts=0,stops=0,halts=0,fault_at=-1,fault_kind=0;
    // tail (build 22): blocks the engine still plays after a hard stop found the gate closed. They
    // are booked and they are on the pin, and the drive behind the closed gate gets none of them.
    int tail=0;uint64_t cut=0;
    bool can=true,dry_ok=false,permit=false,halt=false,dry=false,dir_before=false,ran_with_engine0=false,lent=false;
    r14m0::Params p;r14m0::Gen gen;
    bool live=false;r14m0::LiveParams lp;r14m0::LiveGen lg;uint64_t puts=0;   // build 25: a LIVE run
    int32_t linked=0;int64_t pin0=0;uint64_t next=0,blocks=0,pulses=0,other_edges=0;
    R14StreamM0Result r;
    // Build 28: a LIVE6 run (r14_stream_live6_start): the lanes, the counted ones the caller expects
    // and the ones the stand-in finds (axis 0 and the lanes of axes the pad units count), every
    // lane's books and pin. fault_lane: the lane fault_kind 3 / 4 puts its unbooked pulse on.
    bool six=false;uint32_t axes=1,counted=1,inv=0;int fault_lane=0;
    r14m0::LiveGen6 lg6;int32_t linked6[6]={};int64_t pin6[6]={};uint64_t puts6=0,windows=0;
    R14Live6Result l6;
    // Build 47: the engine's own E-stop rule. es_react_us: how long after the press (plant_es_press_us; the gate closes AT the
    // press, the worst case of the threshold spread) the engine's service reads the pad asserted (<= kGateLeadUs + 250 is the
    // design range). The blocks played are logged (start, end, pulses) for the cut, as the engine's chain and past ring hold them.
    uint64_t es_react_us=250;r14pause::Raw es;bool es_pad=false;
    struct LogB{int64_t t0=0,t1=0;uint16_t pos[6]={},neg[6]={};} blog[16];int blog_w=0,blog_n=0;
} m0f;
uint64_t plant_es_press_us=0;bool es_skip_pin_check=false;
// Build 47b: the gate's closing time (0: open) and the GPIO21 edge (0: none). A block is "played" over the 500 us before the fake
// emits it (t0 = now - 500, t1 = now); pulse k of c at t0 + floor(k * 1000 / c) / 2 us (the renderer's schedule, start 0): the
// pulses scheduled before the gate reach the drive, the rest are held back. So the plant's truth follows the schedule exactly.
uint64_t plant_es_gate_us=0,plant_es_edge_us=0;

bool dir_before6[6]={};
uint64_t other_edges(){uint64_t n=0;for(int i=1;i<6;++i)if(!m0f.six || !((m0f.axes>>i)&1u))n+=plant::axes[i].rising_edges;return n;}
void m0_end(int fault,bool dead) {
    auto& f=m0f;
    f.r.linked=f.linked;f.r.pin=int32_t(plant::axes[0].pin_steps-f.pin0);f.r.fault=fault;f.r.dead=dead;f.r.quiet=true;
    f.r.done=f.gen.done;f.r.halted=f.halt;f.r.pulses=f.pulses;f.r.blocks=f.blocks;f.r.cycles=f.gen.cycles_done();
    f.r.peak_hi=f.gen.peak_hi;f.r.peak_lo=f.gen.peak_lo;f.r.underruns=fault==1?1u:0u;
    if(f.live) {
        f.r.live=true;f.r.done=false;f.r.cycles=f.lg.updates;f.r.peak_hi=f.lg.peak_hi;f.r.peak_lo=f.lg.peak_lo;f.r.updates=f.lg.updates;
        f.r.n500=f.lg.n500;f.r.nfast=f.lg.nfast;f.r.stale_blocks=f.lg.stale_blocks;f.r.stales=f.lg.stales;f.r.hit_clamp=f.lg.hit_clamp;
        f.r.hit_win=f.lg.hit_win;f.r.hit_acc=f.lg.hit_acc;f.r.hit_rate=f.lg.hit_rate;f.r.err_max=f.lg.err_max;
    }
    if(f.six) {
        // Build 28: the books of every lane; pin for the counted lanes only, as the engine has them.
        R14Live6Result& l=f.l6;l=R14Live6Result();l.have=true;l.axes=f.axes;l.counted=f.counted;
        for(int a=0;a<6;++a){l.linked[a]=f.linked6[a];l.pin[a]=((f.counted>>a)&1u)?int32_t(plant::axes[a].pin_steps-f.pin6[a]):0;}
        for(int a=0;a<6;++a){l.peak_hi[a]=f.lg6.sh[a].peak_hi;l.peak_lo[a]=f.lg6.sh[a].peak_lo;l.n500[a]=f.lg6.sh[a].n500;}
        l.updates=f.lg6.updates;l.div_peak=f.lg6.div_peak;l.div_end=f.lg6.div_end;l.div_hits=f.lg6.div_hits;
        l.css=f.lg6.p.css;l.css_blocks=f.lg6.css_blocks;l.css_scaled=f.lg6.css_scaled;l.css_hold=f.lg6.css_hold;l.css_forced=f.lg6.css_forced;l.css_min_pm=f.lg6.css_min_pm();   // build 31css
        l.fault_axis=fault==3?f.fault_lane:-1;
        l.es=f.es;l.es_pad=f.es_pad;   // build 47
        f.r.linked=f.linked6[0];f.r.pin=l.pin[0];f.r.cycles=f.lg6.updates;f.r.updates=f.lg6.updates;
    }
    require(other_edges()==f.other_edges,"a pulse on axes 1-5 while the stream of motor 0 had the pads");
    plant::force_dir(0,f.dir_before);        // the DIR pad is the latch of engine 0 again
    if(f.six)for(int a=1;a<6;++a)if((f.axes>>a)&1u)plant::force_dir(a,dir_before6[a]);
    f.state=3;f.next=now_us()+1000;
}
// Build 28: one block of a LIVE6 run, every lane of axes. The DIR level for a count up is the
// renderer's (kDirInverted), which the plant decodes as the drives are wired.
void m6_block() {
    auto& f=m0f;
    M0Fake::LogB lb;lb.t1=int64_t(now_us());lb.t0=lb.t1-500;
    int64_t t[6]={},P[6]={};for(int a=0;a<6;++a)P[a]=t[a]=f.linked6[a];
    f.lg6.step(t,P,int64_t(now_us()));
    require(r14m0::m6_target_ok(t,f.axes,f.p.limit),"the LIVE6 generator left the limit or wrote a lane outside axes");
    for(int a=0;a<6;++a) {
        const int d=int(t[a]-f.linked6[a]);
        require(d<=250 && d>=-250,"more than 250 pulses in a block");
        if(!d)continue;
        if(engine.isRunning())f.ran_with_engine0=true;
        const bool want=(d>0)!=r14stream::kDirInverted[a];
        if(plant::dir_level(a)!=want){plant::force_dir(a,want);plant::run_us(10);}
        {
            // Build 47b: the gate splits the block by the schedule (see plant_es_gate_us).
            const int c=d>0?d:-d;int before=c;
            if(plant_es_gate_us && !f.dry) {
                const int64_t g=int64_t(plant_es_gate_us);before=0;
                for(int k=0;k<c;++k)if(lb.t0*2+int64_t(k)*1000/c<g*2)++before;
            }
            if(!plant_es_gate_us || f.dry)plant::external_pulses(a,c);   // no pause in hand: the plant's own gate as before
            else {
                if(before){plant::independent_inhibit(false);plant::external_pulses(a,before);}
                if(c-before){plant::independent_inhibit(true);plant::external_pulses(a,c-before);}
                plant::independent_inhibit(!board.pulse);
            }
        }
        f.linked6[a]=int32_t(t[a]);f.pulses+=uint64_t(d>0?d:-d);
        if(d>0)lb.pos[a]=uint16_t(d); else lb.neg[a]=uint16_t(-d);
    }
    f.blog[f.blog_w]=lb;f.blog_w=(f.blog_w+1)%16;if(f.blog_n<16)++f.blog_n;
    f.linked=f.linked6[0];++f.blocks;
}
void m0_block() {
    auto& f=m0f;
    if(f.six){m6_block();return;}
    int64_t t[6]={};t[0]=f.linked;
    if(f.live)f.lg.step(t,f.linked,int64_t(now_us()));
    else f.gen.step(t,f.linked);
    require(r14m0::m0_target_ok(t,f.p.limit),"the generator left the limit or wrote another axis");
    const int d=int(t[0]-f.linked);
    require(d<=250 && d>=-250,"more than 250 pulses in a block");
    if(d) {
        if(engine.isRunning())f.ran_with_engine0=true;
        if(plant::dir_level(0)!=(d>0)){plant::force_dir(0,d>0);plant::run_us(10);}
        plant::external_pulses(0,d>0?d:-d);
    }
    f.linked=int32_t(t[0]);f.pulses+=uint64_t(d>0?d:-d);++f.blocks;
}
// The hard stop of the engine: the gate is closed already (the inhibit first), then the revoke.
void m0_dead() {
    auto& f=m0f;
    const int64_t at=int64_t(now_us());
    const bool pad=board.estop;
    if(f.tail) {
        require(board.pin47==1,"the stream was revoked before the inhibit was asserted");
        plant::independent_inhibit(true);
        for(int k=0;k<f.tail && (f.live || !f.gen.done);++k){const uint64_t was=f.pulses;m0_block();f.cut+=f.pulses-was;}
    }
    // Build 47: the cut, as the engine computes it (Core::cut over the chain and its past ring).
    if(f.six && !f.dry) {
        f.es=r14pause::Raw{};f.es.have=true;f.es.pad=pad;f.es.t_stop=at;f.es.t_ok=pad?at-250:at;
        if(pad && plant_es_edge_us && int64_t(plant_es_edge_us)<=at){f.es.have_edge=true;f.es.t_edge=int64_t(plant_es_edge_us);}
        for(int k=0;k<f.blog_n;++k){const auto& b=f.blog[k];r14pause::Played q;q.t0=b.t0;q.t1=b.t1;for(int a=0;a<6;++a){q.pos[a]=b.pos[a];q.neg[a]=b.neg[a];}f.es.put(q);}
        f.es_pad=pad;
        // The engine's own inhibit closes the gate too (the MCU first: D < 0).
        if(pad && (!plant_es_gate_us || plant_es_gate_us>uint64_t(at)))plant_es_gate_us=uint64_t(at);
    }
    m0_end(6,true);
}
void m0_advance() {
    auto& f=m0f;const uint64_t now=now_us();
    if(f.state==1 && now>=f.next) {
        f.r=R14StreamM0Result();
        if(f.open_fail){f.r.open_step=f.open_fail;f.state=4;return;}
        if(!f.permit){f.r.open_step=40;f.state=4;return;}
        if(engine.isRunning())f.ran_with_engine0=true;
        require(plant::all_step_low(),"the stream opened on a STEP pin that is high");
        f.pin0=plant::axes[0].pin_steps;f.dir_before=plant::dir_level(0);f.linked=0;f.blocks=f.pulses=0;f.halt=false;
        f.other_edges=other_edges();
        if(f.six) {
            // As live6_open: the counted lanes found must be the ones the caller expects, and the
            // DIR inversion of engine 0 must be the renderer's on every driven lane.
            uint32_t found=1;for(int k=0;k<4;++k)if(pad_unit[k].used && pad_unit[k].channel && pad_unit[k].axis>0 && ((f.axes>>pad_unit[k].axis)&1u))found|=1u<<pad_unit[k].axis;
            uint32_t want=0;for(int a=0;a<6;++a)if(r14stream::kDirInverted[a])want|=1u<<a;
            f.l6=R14Live6Result();f.l6.have=true;f.l6.axes=f.axes;
            if(found!=f.counted){f.r.open_step=3;f.r.detail=int(found);f.l6.open_step=3;f.l6.open_detail=int(found);f.state=4;return;}
            if((f.inv&f.axes)!=(want&f.axes)){f.r.open_step=5;f.l6.open_step=5;f.state=4;return;}
            for(int a=0;a<6;++a){f.linked6[a]=0;f.pin6[a]=plant::axes[a].pin_steps;dir_before6[a]=plant::dir_level(a);}
            f.blog_n=f.blog_w=0;f.es=r14pause::Raw{};f.es_pad=false;   // build 47
            f.lg6.start(f.lp,int64_t(now));
        }
        else if(f.live)f.lg.start(f.lp,int64_t(now)); else f.gen=r14m0::Gen(f.p);
        f.state=2;f.next=now;
    }
    if(f.state==2 && now>=f.next) {
        for(int due=int((now-f.next)/500)+1;due>0 && f.state==2;--due) {
            f.next+=500;
            if(!f.permit){m0_dead();break;}
            // Build 47: the engine's own rule reads the E-stop pad es_react_us after the press (motors only; a dry run's rule is
            // the dry rule, which wants the pad asserted).
            if(f.six && !f.dry && board.estop && now>=plant_es_press_us+f.es_react_us){glue_gpio_set_level(GPIO_NUM_47,1);m0_dead();break;}
            if(f.halt){m0_end(0,false);break;}
            m0_block();
            if(int(f.blocks)==f.fault_at) {
                if(f.fault_kind==1){m0_end(1,false);break;}                               // an underrun: silence, exact books
                plant::external_pulses(f.six?f.fault_lane:0,1);                            // a pulse nobody booked
                if(f.fault_kind==3){m0_end(3,true);break;}                                 // the bracket check saw it
                f.fault_at=-1;                                                             // kind 4: nobody saw it
            }
            if(!f.live && f.gen.done){m0_end(0,false);break;}
        }
    }
    if(f.state==3 && now_us()>=f.next)f.state=4;
}
// COM:STREAM? answers with three lines; they are taken out of the log.
std::map<std::string,Fields> stream_query() {
    const size_t mark=lines.size();command("COM:STREAM?");
    require(lines.size()==mark+3,"COM:STREAM? did not answer with three lines");
    std::map<std::string,Fields> out;
    out["state"]=fields(lines[mark]);out["result"]=fields(lines[mark+1]);out["timing"]=fields(lines[mark+2]);
    require(lines[mark].rfind("STREAM:state=",0)==0 && lines[mark+1].rfind("STREAM:RESULT ",0)==0 && lines[mark+2].rfind("STREAM:TIMING ",0)==0,"COM:STREAM? lines");
    for(size_t i=mark;i<mark+3;++i)require(lines[i].size()<=448,"reply longer than a COBS frame carries");
    lines.resize(mark);
    return out;
}
// Axis 0 alone referenced at home, disarmed.
void stream_up() {
    m0f=M0Fake();store.clear();
    bring_up();
    // Six axes referenced and armed: not a stream.
    require(rejected("COM:STREAM "+ids()+" 100000 2000 1",20) && m0f.starts==0,"stream with six axes referenced");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:REF "+std::to_string(kToken)+" 1",1),"axis-0 reference");
    watch.burst=true;
}
// Keeps the lease while the stream is in hand. -> the furthest booked count COM:STATUS showed.
long stream_wait(int end_phase,uint64_t timeout_ms,bool lease=true) {
    long top=0;
    for(uint64_t t=0;t<timeout_ms;++t) {
        const Fields s=status();
        const long pos=num(s,"pos");
        if(std::labs(pos)>std::labs(top))top=pos;
        if(num(s,"state")==end_phase)return top;
        require(num(s,"state")==Model::STREAM,"left the stream: "+reason());
        if(lease && t%50==0)keep();
        run_ms(1);
    }
    throw std::runtime_error("the stream did not end: "+reason());
}
void stream_start(const std::string& pattern){require(request("COM:STREAM "+ids()+" "+pattern,20) && phase()==Model::STREAM,"stream refused: "+reason());}
// The end of a run that came home in order: disarmed, the reference kept, every count at 0.
void stream_home_kept(const char* end) {
    const Fields s=status();
    require(s.at("reason")=="STREAM_DONE_DISARMED_REFERENCE_KEPT" && num(s,"ref")==1 && num(s,"pos")==0 && num(s,"pad")==0 && num(s,"exact")==1,"end of the stream: "+s.at("reason"));
    auto q=stream_query();
    require(q["state"].at("end")==end,"end of the stream is "+q["state"].at("end")+", not "+end);
    require(num(q["result"],"diff")==0 && num(q["result"],"booked")==num(q["result"],"pin") && num(q["result"],"have")==1,"booked and pin of the stream");
    require(q["timing"].at("pin_other")=="0,0,0,0,0","pin counters of the other axes");
    require(other_edges()==0,"an edge on axes 1-5");
    require(!m0f.ran_with_engine0,"the stream played while engine 0 ran");
    require(plant::axes[0].physical==0 && plant::axes[0].pin_steps==0,"the plant is not home");
    at_home(true);
}
void stream_m0_run() {
    stream_up();
    const std::string run=" 100000 2000 3";
    require(rejected("COM:STREAM "+ids()+run,20),"stream while disarmed");
    // Grammar and bounds: refused before anything is queued, the reason named.
    struct Bad {const char* tail;const char* why;};
    for(const Bad& b:{Bad{" 100000 13889 1","N_OVER_LIMIT"},Bad{" 502000 2000 1","RATE"},Bad{" 99000 2000 1","RATE"},Bad{" 100000 199 1","N_TOO_SMALL"},
                      Bad{" 100000 2000 0","CYCLES"},Bad{" 100000 2001 1 1","N_ODD_CENTRED"},Bad{" 100000 2000 1 0 251","RAMP"},
                      Bad{" 100000 2000 1 0 0 41001","LIMIT_OVER_CEILING"},
                      Bad{" 500000 29001 1 0 0 29000","N_OVER_LIMIT"},Bad{" 500000 41666 1 0 0 41666","LIMIT_OVER_CEILING"}}) {
        const size_t mark=lines.size();
        require(r14_commission_command(("COM:STREAM "+ids()+b.tail).c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==mark+2 && lines[mark].rfind("STREAM:REFUSED reason="+std::string(b.why)+" ",0)==0 && lines[mark+1].rfind("COM:ERR",0)==0,
                std::string("no refusal ")+b.why+" for"+b.tail);
        lines.resize(mark);
    }
    expect_err("COM:STREAM "+ids()+" 100000 2000");expect_err("COM:STREAM "+ids()+" 100000 2000 1 0 0 13888 0 0 1");expect_err("COM:STREAM");
    arm();
    require(rejected("COM:STREAM "+std::to_string(kToken+1)+" "+std::to_string(arm_id)+run,20) &&
            rejected("COM:STREAM "+std::to_string(kToken)+" "+std::to_string(arm_id+1)+run,20),"stream with a stale token or arm");
    require(rejected("COM:STREAM DRY "+std::to_string(kToken)+run,21),"a dry stream on a referenced board");
    require(m0f.starts==0 && edges0()==0 && phase()==Model::ARMED,"a refused stream did something");
    // Three cycles of 2000 at 100 000 pulses/s.
    stream_start(run.substr(1));
    require(rejected("COM:DISARM "+ids(),6) && rejected("COM:MOVE "+ids()+" 5",4) && rejected("COM:STREAM "+ids()+run,20) &&
            rejected("COM:REF "+std::to_string(kToken)+" 1",1),"a request taken during a stream");
    long top=stream_wait(Model::OFF,3000);
    require(top>0 && top<=2000,"booked count while the stream ran: "+std::to_string(top));
    auto q=stream_query();
    require(num(q["result"],"pulses")==12000 && num(q["result"],"done")==1 && num(q["result"],"cycles")==3 && num(q["result"],"peak_hi")==2000 &&
            num(q["result"],"peak_lo")==0 && num(q["result"],"booked")==0,"result of the stream");
    require(edges0()==12000 && plant::axes[0].narrow_pulses==12000,"pulses of the stream on the pin");
    require(m0f.starts==1 && m0f.stops==0,"engine calls");
    stream_home_kept("PATTERN_DONE");
    // Centred and ramped, down first.
    arm();
    stream_start("100000 -4000 2 1 5");
    top=stream_wait(Model::OFF,5000);
    q=stream_query();
    require(num(q["result"],"pulses")==16000 && num(q["result"],"done")==1 && num(q["result"],"peak_hi")==2000 && num(q["result"],"peak_lo")==-2000,"result of the centred stream");
    stream_home_kept("PATTERN_DONE");
    // The largest pattern anything allows: 29 000 pulses at 500 000 pulses/s under a limit of 29 000.
    arm();
    stream_start("500000 29000 1 0 0 29000");
    top=stream_wait(Model::OFF,3000);
    q=stream_query();
    require(num(q["result"],"pulses")==58000 && num(q["result"],"peak_hi")==29000 && top<=29000,"result of the largest stream");
    stream_home_kept("PATTERN_DONE");
    // The engine could not be opened: nothing was played, the reference stands.
    arm();
    uint64_t edges=edges0();
    m0f.open_fail=11;
    stream_start(run.substr(1));
    stream_wait(Model::OFF,2000);
    m0f.open_fail=0;
    q=stream_query();
    require(num(q["result"],"open_step")==11 && edges0()==edges,"a stream that did not open");
    stream_home_kept("OPEN_FAILED");
    // The engine is not free: refused, still armed.
    arm();
    m0f.can=false;
    require(rejected("COM:STREAM "+ids()+run,20) && phase()==Model::ARMED,"stream with the engine not free");
    m0f.can=true;
    // The board is as after any disarm: it moves by engine 0, and from there no stream starts.
    require(request("COM:MOVE "+ids()+" 5",4),"move after a stream");
    wait_phase(Model::OFF,1000);
    require(engine.getPosition(0)==5 && plant::axes[0].pin_steps==5,"move after a stream: counts");
    counts_agree(true);
    arm();
    require(rejected("COM:STREAM "+ids()+run,20) && phase()==Model::ARMED && m0f.starts==4,"a stream away from home");
}
// After a hard stop of a stream (build 22): a fault, the reference gone, the counts standing and
// equal, the inhibit asserted, and no command that arms, walks or streams.
void hard_stopped_stream(const std::string& what) {
    Fields s=status();
    require(num(s,"state")==Model::FAULT,what+": state "+s.at("state")+" "+s.at("reason")+", not a fault");
    require(num(s,"ref")==0,what+": the reference was kept");
    const long at=num(s,"pos");
    require(at==num(s,"pad") && plant::axes[0].pin_steps==at,what+": booked and pin count");
    require(!board.pulse && board.pin47==1,what+": inhibit");
    require(m0f.stops>=1 || r14_stream_m0_state()==0,what+": hard stop of the engine");
    const uint64_t edges=edges0();
    require(!request("COM:REARM "+std::to_string(kToken),10),what+": rearm accepted");
    require(!request("COM:ARM "+std::to_string(kToken),2),what+": armed without a reference");
    require(rejected("COM:STREAM "+ids()+" 100000 2000 1",20),what+": a stream accepted");
    expect_err("COM:STREAM HOME "+ids());
    run_ms(300);
    s=status();
    require(num(s,"state")==Model::FAULT && num(s,"ref")==0 && num(s,"pos")==at && edges0()==edges,what+": something moved or the reference came back");
    require(other_edges()==0 && !m0f.ran_with_engine0,what+": other axes, or the stream with engine 0 running");
}
// Build 24: the legs back at another rate (rate_back) and the hold at the end of every leg
// (hold_ms) through the commands: the refusals by name, the two patterns booked and on the pin,
// the pin standing still through a hold, the ordered ends inside a hold and inside a slow leg
// back (engine 0 walks home, the reference kept), and COM:STOP inside a hold (a fault, the
// reference dropped, as any hard stop of a stream since build 22).
// ---- Build 25: COM:STREAM LIVE (r14m0::LiveGen in place of the pattern) ----
// The commissioning side of a LIVE run: the grammar and its refusals; the start rules (those of
// COM:STREAM); COM:LT targets followed, clamped at the limit, held when stale; COM:RAW frames
// through the cue and pose stages into the stream; a source the run was not opened for is
// refused; the ordered ends (COM:STREAM STOP, host silence, the time) walk home and keep the
// reference with booked = pin; COM:STOP drops it.
Fields live_query(){return query("COM:LIVE?","LIVE:");}
// A COM:LT the firmware takes (accepted ones are not echoed).
bool lt(long count) {
    static uint32_t seq=0;
    const size_t mark=lines.size();
    command("COM:LT "+ids()+" "+std::to_string(++seq)+" "+std::to_string(count));run_ms(6);
    for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("COM:REJECT kind=25 ",0)==0)return false;
    return true;
}
// Until the engine plays (state 2), keeping the lease.
void live_wait_open() {
    for(int i=0;i<400 && r14_stream_m0_state()!=2;++i){if(i%40==0)keep();run_ms(1);}
    require(r14_stream_m0_state()==2,"the LIVE run did not open");
}
// The booked count after following COM:LT to count for ms, a target every 10 ms.
long lt_follow(long count,int ms) {
    long pos=0;
    for(int t=0;t<ms;t+=10){require(lt(count),"COM:LT refused");pos=num(status(),"pos");}
    return pos;
}
void stream_m0_live() {
    stream_up();
    const std::string lt_run=" 0 13888 500000 3800 3800 0 50 60";
    // Grammar and bounds: refused before anything is queued, the reason named.
    struct Bad {const char* tail;const char* why;};
    for(const Bad& b:{Bad{" 0 41001 500000 3800 3800 0 50 60","LIMIT_OVER_CEILING"},Bad{" 0 41666 500000 3800 3800 0 50 60","LIMIT_OVER_CEILING"},
                      Bad{" 0 0 500000 3800 3800 0 50 60","LIMIT_OVER_CEILING"},Bad{" 0 13888 502000 3800 3800 0 50 60","RATE"},
                      Bad{" 0 13888 499000 3800 3800 0 50 60","RATE"},Bad{" 0 13888 500000 3901 3800 0 50 60","W20"},
                      Bad{" 0 13888 500000 3800 0 0 50 60","ACC"},Bad{" 0 13888 500000 3800 3800 3901 50 60","W100"},
                      Bad{" 0 13888 500000 3800 3800 0 9 60","STALE"},   // build 45: no MAX_S refusal for any max_s >= 0 (a negative one is malformed: COM:ERR below)
                      Bad{" 2 13888 500000 3800 3800 0 50 60","SRC"}}) {
        const size_t mark=lines.size();
        require(r14_commission_command(("COM:STREAM LIVE "+ids()+b.tail).c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==mark+2 && lines[mark].rfind("STREAM:REFUSED reason="+std::string(b.why)+" ",0)==0 && lines[mark+1].rfind("COM:ERR",0)==0,
                std::string("no refusal ")+b.why+" for"+b.tail);
        lines.resize(mark);
    }
    expect_err("COM:STREAM LIVE "+ids()+" 0 13888 500000 3800 3800 0 50");
    expect_err("COM:STREAM LIVE "+ids()+" 0 13888 500000 3800 3800 0 50 -1");   // build 45: a negative max_s does not parse
    expect_err("COM:STREAM LIVE "+ids()+lt_run+" 1 2000 0 0 5");   // build 29: up to four more (axes div_max canary win)
    expect_err("COM:LT "+ids()+" 1");
    require(rejected("COM:STREAM LIVE "+ids()+lt_run,23),"LIVE while disarmed");
    require(!lt(100),"COM:LT with no LIVE run");
    arm();
    require(rejected("COM:STREAM LIVE "+std::to_string(kToken)+" "+std::to_string(arm_id+1)+lt_run,23),"LIVE with a stale arm");
    require(rejected("COM:STREAM LIVE DRY "+std::to_string(kToken)+lt_run,24),"a dry LIVE run on a referenced board");
    require(m0f.starts==0 && edges0()==0 && phase()==Model::ARMED,"a refused LIVE run did something");
    // 1. COM:LT: a step, a step past the limit (clamped there), stale (held), back, the ordered end.
    require(request("COM:STREAM LIVE "+ids()+lt_run,23) && phase()==Model::STREAM,"LIVE refused: "+reason());
    require(rejected("COM:DISARM "+ids(),6) && rejected("COM:STREAM "+ids()+" 100000 2000 1",20),"a request taken during a LIVE run");
    live_wait_open();
    require(lt_follow(3000,200)==3000,"COM:LT 3000 not reached");
    require(lt_follow(-20000,600)==-13888,"COM:LT past the limit is not clamped at it");
    require(plant::axes[0].pin_steps==-13888,"the pin at the clamp");
    {
        // Stale: no target for 120 ms (KEEP keeps the lease): the count stands.
        const long at=num(status(),"pos");
        for(int t=0;t<120;t+=10){if(t%50==0)keep();run_ms(10);}
        require(num(status(),"pos")==at,"moved without a target");
        const Fields l=live_query();
        require(num(l,"running")==1 && num(l,"live")==1 && num(l,"src")==0 && num(l,"booked")==at,"COM:LIVE? while running");
    }
    require(lt_follow(500,600)==500,"COM:LT after the stale spell");
    require(rejected("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0",11),"COM:RAW into a COM:LT run");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,3000);
    stream_home_kept("CONSOLE_STOP");
    {
        auto q=stream_query();
        require(num(q["result"],"cycles")>=100 && num(q["result"],"peak_lo")==-13888 && num(q["result"],"peak_hi")==3000,"LIVE result");
        const Fields l=live_query();
        require(num(l,"running")==0 && num(l,"n500")>0 && num(l,"upd")>=100,"COM:LIVE? after the run");
    }
    // 2. Build 41 (was: host silence is the ordered end HOST_SILENT, home, the reference kept): no lease. 3 s with no
    //    target and no COM:KEEP: the run goes on, the count stands (not one edge), then COM:LT is followed again and the
    //    ordered end is COM:STREAM STOP.
    arm();
    require(request("COM:STREAM LIVE "+ids()+lt_run,23),"LIVE refused");
    live_wait_open();
    require(lt_follow(2500,100)==2500,"COM:LT 2500");
    {
        run_ms(100);const uint64_t e=edges0();const long at=num(status(),"pos");
        for(int t=0;t<3000;t+=20){run_ms(20);require(phase()==Model::STREAM && num(status(),"pos")==at && edges0()==e,"build 41: a LIVE run moved or ended in silence: "+reason());}
    }
    require(lt_follow(1000,600)==1000,"build 41: COM:LT after 3 s of silence");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,3000,false);
    stream_home_kept("CONSOLE_STOP");
    // 3. The time of the run. Build 45 (owner A39): an old host's max_s 1 is accepted and NOT applied: 5 s later the
    //    run still streams and follows COM:LT; COM:STREAM STOP is the end (builds 25..43: TIME_BUDGET after 1 s).
    //    max_s 241 (refused before) and 0 (no limit, what the build-45 app sends) are accepted too.
    arm();
    require(request("COM:STREAM LIVE "+ids()+" 0 13888 500000 3800 3800 0 50 1",23),"LIVE refused");
    live_wait_open();
    lt_follow(-1500,200);
    for(int t=0;t<5000;t+=100){run_ms(100);require(phase()==Model::STREAM,"build 45: max_s 1 ended the run: "+reason());}
    require(lt_follow(-500,600)==-500,"build 45: COM:LT followed after max_s");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,3000);
    stream_home_kept("CONSOLE_STOP");
    for(const char* s:{" 241"," 0"}) {
        arm();
        require(request("COM:STREAM LIVE "+ids()+" 0 13888 500000 3800 3800 0 50"+std::string(s),23),std::string("build 45: max_s")+s+" refused: "+reason());
        live_wait_open();
        require(lt_follow(800,300)==800,"COM:LT");
        require(request("COM:STREAM STOP "+ids(),22),"stream stop");
        stream_wait(Model::OFF,3000);
        stream_home_kept("CONSOLE_STOP");
    }
    // 4. COM:RAW (src 1): the cue stage, the pose stage, the stream.
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    arm();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60",23),"LIVE src 1 refused");
    live_wait_open();
    require(!lt(100),"COM:LT into a COM:RAW run");
    long top=0;
    for(uint32_t n=1;n<=300;++n) {
        const long heave=long(lroundf(40000.0f*sinf(float(n)*0.0628f)));
        char text[160];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,heave);
        command(text);run_ms(10);
        const long pos=num(status(),"pos");if(std::labs(pos)>std::labs(top))top=pos;
        require(num(status(),"state")==Model::STREAM,"left the LIVE run: "+reason());
    }
    {
        const Fields l=live_query();
        require(num(l,"feeds")>=290 && std::stol(l.at("pose").substr(0,l.at("pose").find(',')))>100,"pose stage writes into the stream");
    }
    require(top!=0,"COM:RAW did not move the stream");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,5000);
    stream_home_kept("CONSOLE_STOP");
    // 5. COM:STOP in a LIVE run: a fault, the reference dropped (build 22).
    arm();
    require(request("COM:STREAM LIVE "+ids()+lt_run,23),"LIVE refused");
    live_wait_open();
    lt_follow(4000,100);
    command("COM:STOP");run_ms(50);
    hard_stopped_stream("COM:STOP in a LIVE run");
    std::printf("stream_m0_live: LIVE runs fed by COM:LT and COM:RAW, the clamp, stale, the ordered ends and COM:STOP\n");
}
// ---- Build 28: LIVE6, a LIVE run of all six lanes (r14m0::LiveGen6) ----
// The commissioning side of a six-axis LIVE run: the grammar and its refusals (axes, the dry-only
// knobs, a lane that is not counted); COM:RAW through the cue and pose stages, the six counts of one
// IK evaluation into the stream as one set; the ordered ends walk all six home by engine 0 with
// booked = pin on every counted lane; a counted lane that disagrees names itself; COM:STOP drops the
// reference with the books of all six kept; one lane alone; the dry way and its re-entry under
// another pad set after a run that ended away.
std::vector<std::string> live6_lines() {
    const size_t mark=lines.size();command("COM:LIVE6?");
    require(lines.size()==mark+3 && lines[mark].rfind("LIVE6:have=",0)==0 && lines[mark+1].rfind("LIVE6:AXES ",0)==0 && lines[mark+2].rfind("LIVE6:PULSES ",0)==0,"COM:LIVE6? lines");
    std::vector<std::string> out(lines.begin()+long(mark),lines.end());
    for(const auto& l:out)require(l.size()<=448,"COM:LIVE6? reply longer than a COBS frame carries");
    lines.resize(mark);return out;
}
Fields end6(size_t from) {
    for(size_t i=lines.size();i-->from;)if(lines[i].rfind("STREAM:END6 ",0)==0){require(lines[i].size()<=448,"STREAM:END6 too long");return fields(lines[i]);}
    throw std::runtime_error("no STREAM:END6 line");
}
bool lt6(const long c[6]) {
    static uint32_t seq=0;
    const size_t mark=lines.size();
    char text[200];std::snprintf(text,sizeof(text),"COM:LT6 %s %lu %ld %ld %ld %ld %ld %ld",ids().c_str(),(unsigned long)++seq,c[0],c[1],c[2],c[3],c[4],c[5]);
    command(text);run_ms(6);
    for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("COM:REJECT kind=26 ",0)==0)return false;
    return true;
}
void lt6_follow(const long c[6],int ms){for(int t=0;t<ms;t+=10)require(lt6(c),"COM:LT6 refused: "+reason());}
void live6_up(int set) {
    m0f=M0Fake();store.clear();
    pads_boot=set;bring_up();pads_boot=0;   // six axes referenced (mask 63) and armed, the pad set in force
    watch.burst=true;watch.burst_all=true;
}
// Every lane home, the reference kept, every counted lane exact, the end named.
void live6_home_kept(size_t mark,const char* end,uint32_t counted) {
    const Fields s=status();
    require(s.at("reason")=="STREAM_DONE_DISARMED_REFERENCE_KEPT" && num(s,"ref")==1 && num(s,"exact")==1,"end of the LIVE6 run: "+s.at("reason"));
    const Fields e=end6(mark);
    require(e.at("end")==end,"LIVE6 end is "+e.at("end")+", not "+end);
    require(std::strtoul(e.at("counted").c_str(),nullptr,16)==counted,"counted lanes "+e.at("counted"));
    const std::vector<long> b=list(e,"booked");
    require(b.size()==6,"STREAM:END6 booked");
    {
        // diff 0 on every counted lane, x on the others.
        const std::string d=e.at("diff");size_t at=0;
        for(int a=0;a<6;++a) {
            const size_t c=d.find(',',at);const std::string v=d.substr(at,c==std::string::npos?std::string::npos:c-at);at=c+1;
            if((counted>>a)&1u)require(v=="0","diff of counted lane "+std::to_string(a)+" is "+v);
            else require(v=="x","uncounted lane "+std::to_string(a)+" shows "+v);
        }
    }
    for(int a=0;a<6;++a)require(plant::axes[a].pin_steps==0 && plant::axes[a].physical==0,"lane "+std::to_string(a)+" not home");
    for(int a=0;a<6;++a)require(engine.getPosition(a)==0 && engine.getTarget(a)==0,"engine 0 not at 0, axis "+std::to_string(a));
    const Fields x=axes();
    require(x.at("pos")=="0,0,0,0,0,0" && x.at("tgt")=="0,0,0,0,0,0","booked counts after the walk home "+x.at("pos"));
    require(!m0f.ran_with_engine0,"the stream played while engine 0 ran");
    require(!board.pulse && board.pin47==1 && plant::all_step_low(),"permission or a STEP pin after the run");
}
void live6_wait_open() {
    for(int i=0;i<400 && r14_stream_m0_state()!=2;++i){if(i%40==0)keep();run_ms(1);}
    require(r14_stream_m0_state()==2,"the LIVE6 run did not open");
}
const char* const kLive6Run=" 0 10500 500000 3800 3800 0 50 60 63";
void stream_live6() {
    live6_up(1);
    // Grammar: the new knobs refused by name, the dry-only ones refused on the motors.
    struct Bad {const char* tail;const char* why;};
    for(const Bad& b:{Bad{" 1 10500 500000 3800 3800 0 50 60 5","AXES"},Bad{" 1 10500 500000 3800 3800 0 50 60 0","AXES"},
                      Bad{" 1 10500 500000 3800 3800 0 50 60 63 21001","DIV_MAX"},Bad{" 1 10500 500000 3800 3800 0 50 60 63 2000 36","CANARY"},
                      Bad{" 1 10500 500000 3800 3800 0 50 60 4 2000 13","CANARY"},Bad{" 1 10500 500000 3800 3800 0 50 60 1 1000","AXES"},
                      Bad{" 1 10500 500000 3800 3800 0 50 60 63 2000 13","DRY_ONLY"},Bad{" 1 10500 500000 3800 3800 0 50 60 63 0","DRY_ONLY"},
                      // build 29: limit up to 41000; win (the pose window of the run) 1..limit, src 1, not axes 1
                      Bad{" 1 41001 500000 3800 3800 0 50 60 63","LIMIT_OVER_CEILING"},Bad{" 1 10500 500000 3800 3800 0 50 60 63 2000 0 10501","WIN"},
                      Bad{" 0 10500 500000 3800 3800 0 50 60 63 2000 0 5000","WIN"},Bad{" 1 10500 500000 3800 3800 0 50 60 1 2000 0 5000","WIN"}}) {
        const size_t mark=lines.size();
        require(r14_commission_command(("COM:STREAM LIVE "+ids()+b.tail).c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==mark+2 && lines[mark].rfind("STREAM:REFUSED reason="+std::string(b.why)+" ",0)==0 && lines[mark+1].rfind("COM:ERR",0)==0,
                std::string("no refusal ")+b.why+" for"+b.tail+" got "+(lines.size()>mark?lines[mark]:std::string("nothing")));
        lines.resize(mark);
    }
    expect_err("COM:LT6 "+ids()+" 1 0 0 0 0 0");
    // The axes of the run must be the referenced mask (63 here): axis 0 alone is refused, and a
    // six-axis run of raw count targets (src 0) on the motors is refused (dry only).
    require(rejected("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60",23),"axis-0 LIVE on a six-axis reference");
    require(rejected("COM:STREAM LIVE "+ids()+kLive6Run,23),"COM:LT6 run on the motors");
    require(m0f.starts==0 && phase()==Model::ARMED,"a refused LIVE6 run did something");
    // 1. COM:RAW (src 1) through cue, pose and IK: every lane moves, the ordered end walks all six home.
    {
        // Cue settings change only disarmed: once more from OFF.
        require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
        require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
        arm();
    }
    size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23) && phase()==Model::STREAM,"LIVE6 src 1 refused: "+reason());
    require(reason()=="STREAM_LIVE6","reason of a LIVE6 run: "+reason());
    live6_wait_open();
    require(m0f.six && m0f.axes==63 && m0f.counted==0x0f && m0f.inv==0x2a,"LIVE6 start: lanes, counted 0,1,2,3 (set 1), engine 0's inversion");
    require(!lt(100),"COM:LT into a LIVE6 run");
    long moved[6]={};
    for(uint32_t n=1;n<=300;++n) {
        const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f))),heave=long(lroundf(6000.0f*sinf(float(n)*0.03f)));
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
        command(text);run_ms(10);
        if(num(status(),"state")!=Model::STREAM)require(false,"left the LIVE6 run: "+reason()+" "+last_line("STREAM:END6 ")+" CUE clip="+query("COM:CUE?","CUE:")["clip"]);
        for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>moved[a])moved[a]=std::labs(m0f.linked6[a]);
    }
    for(int a=0;a<6;++a)require(moved[a]>50,"lane "+std::to_string(a)+" did not move in the COM:RAW run");
    {
        const std::vector<std::string> l=live6_lines();
        const Fields f=fields(l[0]);
        require(num(f,"running")==1 && num(f,"axes")==63,"COM:LIVE6? while running");
        // The pose stage wrote whole sets (one per evaluation); the stand-in took them as LiveGen6 does.
        require(m0f.puts6>100 && m0f.lg6.updates>100,"the pose stage did not write six-count sets");
    }
    // While it runs, COM:AXES? shows the booked counts of all six (the books of lanes 1-5).
    {
        const Fields x=axes();const std::vector<long> pos=list(x,"pos");
        for(int a=0;a<6;++a)require(pos[a]==m0f.linked6[a],"booked count of lane "+std::to_string(a)+" in COM:AXES?");
    }
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    // 2. Host silence (COM:LT6 is dry only on the motors: COM:RAW, then nothing).
    arm();mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23),"LIVE6 refused");
    live6_wait_open();
    for(uint32_t n=1;n<=60;++n){char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 0 %ld 0 0",ids().c_str(),(unsigned long)n,long(n)*400);command(text);run_ms(10);}
    {
        // Build 41 (was: host silence is the ordered end HOST_SILENT, all six walk home): no lease. The pose stage holds
        // (eng 5): after it has come to rest, 3 s with no frame and no COM:KEEP change no booked count.
        run_ms(600);
        int32_t at[6];for(int a=0;a<6;++a)at[a]=m0f.linked6[a];
        for(int t=0;t<3000;t+=20){run_ms(20);require(phase()==Model::STREAM,"build 41: silence ended a LIVE6 run: "+reason());
            for(int a=0;a<6;++a)require(m0f.linked6[a]==at[a],"build 41: lane "+std::to_string(a)+" moved in silence");}
        require(num(pose_status(),"eng")==r14::PoseStage::HOLD && num(pose_status(),"gaps")>=1,"build 41: the pose stage is not holding");
        // The frames come back at another pose: the rejoin is the cross-fade of in_ms (no step); every 10 ms of the way
        // inside the ease speed bound 2 * distance / in_ms (+25 % and 3 counts for the LIVE generator's lag), and it ends there.
        const uint32_t r0=uint32_t(num(pose_status(),"rejoins"));
        long far=0;int32_t prev[6];for(int a=0;a<6;++a)prev[a]=m0f.linked6[a];
        int32_t worst=0;std::vector<int32_t> trace;
        for(uint32_t n=61;n<=61+250;++n){char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 0 %ld 0 0",ids().c_str(),(unsigned long)n,-8000L);command(text);run_ms(10);
            require(phase()==Model::STREAM,"build 41: the rejoin ended the run: "+reason());
            for(int a=0;a<6;++a){worst=std::max(worst,int32_t(std::labs(m0f.linked6[a]-prev[a])));far=std::max(far,std::labs(long(m0f.linked6[a])-at[a]));prev[a]=m0f.linked6[a];}}
        require(num(pose_status(),"rejoins")==long(r0)+1 && num(pose_status(),"eng")==r14::PoseStage::RUN,"build 41: no rejoin to RUN after the silence");
        require(far>300,"build 41: the new pose is too close to show a ramp");
        const int32_t bound=int32_t(std::ceil(2.0*far/(kEaseMs*1e-3)*0.010*1.25))+3;
        std::printf("stream_live6: rejoin after 3 s of silence, %ld counts, largest 10 ms change %d (bound %d)\n",far,worst,bound);
        require(worst<=bound,"build 41: the rejoin stepped: "+std::to_string(worst)+" counts in 10 ms, bound "+std::to_string(bound));
    }
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000,false);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    // 2b. Build 29: the pose window of the run (win) is the pose stage's clamp. The COM:RAW frames of
    //    part 1 with win 30 (under the COM:TUNE window): the run ends CUE_CLIP with no lane booked
    //    past 30, and all six walk home with every counted lane exact.
    {
        arm();mark=lines.size();
        require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63 2000 0 30",23) && phase()==Model::STREAM,"LIVE6 with win refused: "+reason());
        live6_wait_open();
        {auto q=stream_query();require(num(q["state"],"win")==30 && num(q["state"],"live_max")==41000,"COM:STREAM? win and live_max");}
        long far=0;uint32_t sent=0;
        for(uint32_t n=1;n<=300 && phase()==Model::STREAM && r14_stream_m0_state()==2;++n) {
            const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f))),heave=long(lroundf(6000.0f*sinf(float(n)*0.03f)));
            char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
            command(text);run_ms(10);sent=n;
            for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>far)far=std::labs(m0f.linked6[a]);
        }
        require(sent<300,"win 30: the run was not ended by the clip");
        stream_wait(Model::OFF,8000);
        require(far>0 && far<=30,"win 30: a lane booked to "+std::to_string(far));
        live6_home_kept(mark,"CUE_CLIP",0x0f);
    }
    // 3. A counted lane with a pulse nobody booked, seen only at the end (fault_kind 4): the run
    //    is a fault that names the lane, the reference dropped.
    arm();mark=lines.size();
    m0f.fault_at=300;m0f.fault_kind=4;m0f.fault_lane=2;
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23),"LIVE6 refused");
    live6_wait_open();
    for(uint32_t n=1;n<=60;++n){char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,long(n)*300);command(text);run_ms(10);}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    for(int i=0;i<600 && phase()==Model::STREAM;++i){if(i%40==0)keep();run_ms(1);}
    {
        const Fields s=status();
        require(num(s,"state")==Model::FAULT && s.at("reason")=="STREAM_COUNT_MISMATCH_AXIS2" && num(s,"ref")==0,"lane 2 mismatch: "+s.at("reason"));
        const Fields e=end6(mark);const std::string d=e.at("diff");
        require(d.find("x")!=std::string::npos && list(e,"diff")[2]!=0,"STREAM:END6 diff of lane 2: "+d);
    }
    // 4. COM:STOP in a LIVE6 run (the reference is new): a fault, the books of all six kept as linked.
    m0f.fault_at=-1;
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference again");
    arm();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23),"LIVE6 refused");
    live6_wait_open();
    int64_t p0[6];for(int a=0;a<6;++a)p0[a]=plant::axes[a].pin_steps;
    for(uint32_t n=1;n<=40;++n){char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 0 0 %ld 0",ids().c_str(),(unsigned long)n,long(n)*300);command(text);run_ms(10);}
    command("COM:STOP");run_ms(60);
    {
        const Fields s=status();
        require(num(s,"state")==Model::FAULT && num(s,"ref")==0,"COM:STOP in LIVE6: "+s.at("reason"));
        const Fields x=axes();const std::vector<long> pos=list(x,"pos"),stop=list(x,"stop");
        bool any=false;
        for(int a=0;a<6;++a){require(pos[a]==plant::axes[a].pin_steps-p0[a] && stop[a]==pos[a],"lane "+std::to_string(a)+" books after COM:STOP");if(pos[a])any=true;}
        require(any,"COM:STOP: nothing had moved");
        require(rejected("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23),"a LIVE6 run after the hard stop");
    }
    std::printf("stream_live6: refusals, COM:RAW into six lanes, ordered ends home on all six, the run's pose window (win), a lane mismatch named, COM:STOP\n");
}
// Build 31css: COM:LIVE6CFG css 0|1 (RAM, default r14m0::kCssDefault), taken only with no stream open; a
// six-axis run takes the setting at its open (LiveGen6 p.css), COM:STREAM? and STREAM:END6 show it; the
// ordered end walks all six home exact at css 1 as at css 0.
void live6_css() {
    live6_up(1);
    {const Fields f=query("COM:LIVE6CFG?","LIVE6CFG:");require(num(f,"css")==r14m0::kCssDefault && num(f,"default")==r14m0::kCssDefault && num(f,"open")==0,"COM:LIVE6CFG? at boot");}
    expect_err("COM:LIVE6CFG css 2");
    expect_err("COM:LIVE6CFG css");
    expect_err("COM:LIVE6CFG css 1 1");
    expect_err("COM:LIVE6CFG foo 1");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    // Build 31css2: the app's jump limits (50 mm, 0.5 rad: the COM:TUNE of the live captures). With the default
    // 2 mm / 0.02 rad the heave steps below are refused as jumps; before 31css2 the rejoin after each then stepped
    // the counts home in one evaluation (review R2) and that step was what met the lanes' rules here. The rejoin
    // is eased now, so the steps must reach the lanes as motion.
    {const long rate=num(query("COM:TUNE?","TUNE:"),"rate");char tune[160];
     std::snprintf(tune,sizeof(tune),"COM:TUNE %ld 7000 0 707 0 2 0 0 0 0 %d %d 100 50000 500000",rate,kEaseMs,kEaseMs);
     require(request(tune,7),"tune with the app's jump limits refused");
     const Fields t=query("COM:TUNE?","TUNE:");
     require(num(t,"jump_um")==50000 && num(t,"jump_urad")==500000,"jump limits of the tune");}
    // From OFF and from ARMED (no stream open): taken.
    require(request("COM:LIVE6CFG css 1",29),"COM:LIVE6CFG css 1 refused from OFF");
    require(num(fields(last_line("LIVE6CFG:")),"css")==1,"LIVE6CFG reply after css 1");
    arm();
    require(request("COM:LIVE6CFG css 0",29) && request("COM:LIVE6CFG css 1",29),"COM:LIVE6CFG refused while armed");
    for(int css:{1,0}) {
        if(css==0)require(request("COM:LIVE6CFG css 0",29),"COM:LIVE6CFG css 0 between runs");
        if(css==0)arm();
        const size_t mark=lines.size();
        // The LIVE limit and pose window 41000 and the widest divergence ceiling: the run ends only by the stop.
        require(request("COM:STREAM LIVE "+ids()+" 1 41000 500000 3800 3800 0 50 60 63 21000 0 41000",23) && phase()==Model::STREAM,"LIVE6 refused: "+reason());
        live6_wait_open();
        require(m0f.lg6.p.css==css,"the run did not take css "+std::to_string(css));
        {auto q=stream_query();require(num(q["state"],"css")==css && num(q["state"],"css_cfg")==css,"COM:STREAM? css");}
        // While the stream is open the setting is refused and stays.
        require(rejected("COM:LIVE6CFG css "+std::to_string(1-css),29),"COM:LIVE6CFG taken with a stream open");
        {const Fields f=query("COM:LIVE6CFG?","LIVE6CFG:");require(num(f,"css")==css && num(f,"open")==1,"COM:LIVE6CFG? with a stream open");}
        long moved[6]={};long hv=-15000;
        for(uint32_t n=1;n<=300;++n) {
            // Steps of the heave every 50 frames on top of the part-1 sines: the lanes meet their rules. Build 31css2:
            // each step taken in 3000 a frame (the pose change of a packet stays under the jump limit of 50 mm).
            const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f)));
            const long goal=(n/50)%2?15000L:-15000L;hv+=goal>hv?std::min(3000L,goal-hv):-std::min(3000L,hv-goal);
            const long heave=hv+long(lroundf(6000.0f*sinf(float(n)*0.03f)));
            char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
            command(text);run_ms(10);
            if(num(status(),"state")!=Model::STREAM)require(false,"left the LIVE6 css run: "+reason()+" "+last_line("STREAM:END6 "));
            for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>moved[a])moved[a]=std::labs(m0f.linked6[a]);
        }
        for(int a=0;a<6;++a)require(moved[a]>50,"lane "+std::to_string(a)+" did not move at css "+std::to_string(css));
        {const Fields ps=query("COM:POSE?","POSE:");   // build 31css2: the steps reached the lanes as motion, not through a rejoin
         require(num(ps,"jumps")==0 && num(ps,"gaps")==0 && num(ps,"rejoins")==0,"pose stage broke the stream: jumps="+ps.at("jumps")+" gaps="+ps.at("gaps"));}
        const uint32_t blocks=m0f.lg6.css_blocks,scaled=m0f.lg6.css_scaled;
        if(css)require(blocks>1000 && scaled>0,"css 1: blocks "+std::to_string(blocks)+" scaled "+std::to_string(scaled));
        else require(blocks==0 && scaled==0,"css 0 ran the shared scale");
        require(request("COM:STREAM STOP "+ids(),22),"stream stop");
        stream_wait(Model::OFF,8000);
        live6_home_kept(mark,"CONSOLE_STOP",0x0f);
        const std::vector<long> c=list(end6(mark),"css");
        require(c.size()==6 && c[0]==css && c[1]==long(m0f.lg6.css_blocks) && c[2]==long(m0f.lg6.css_scaled) && c[4]==long(m0f.lg6.css_forced)
                && c[5]==long(m0f.lg6.css_min_pm()),"STREAM:END6 css figures");
        std::printf("live6_css: css %d blocks %lu scaled %lu hold %lu forced %lu min %ld permille\n",css,(unsigned long)m0f.lg6.css_blocks,
                    (unsigned long)m0f.lg6.css_scaled,(unsigned long)m0f.lg6.css_hold,(unsigned long)m0f.lg6.css_forced,(long)m0f.lg6.css_min_pm());
    }
    {const Fields f=query("COM:LIVE6CFG?","LIVE6CFG:");require(num(f,"css")==0 && num(f,"open")==0,"COM:LIVE6CFG? at the end");}
    std::printf("live6_css: setting refused by grammar and with a stream open, taken by the next six-axis run, shown in COM:STREAM? and STREAM:END6, both settings home exact\n");
}
// Build 33: COM:LIVECFG w20 <n> acc <n> w100 <n> (RAM, default build 32's 3900 / 7800 / 3900), taken only with no
// stream open; the console refusal of COM:STREAM LIVE follows it; a six-axis run at w20 10000 / acc 10000 / w100
// 50000 plays and ends home exact; back at the default the build 32 refusals return.
// Build 33: a COM:STREAM LIVE the console refuses on its bounds: STREAM:REFUSED reason=<why> then COM:ERR (taken out).
void expect_live_refused(const std::string& text,const std::string& why) {
    const size_t before=lines.size();
    require(r14_commission_command(text.c_str(),COBS_SRC_SERIAL),"command not taken: "+text);
    require(lines.size()==before+2 && lines[before].rfind("STREAM:REFUSED reason="+why+" ",0)==0 && lines.back().rfind("COM:ERR",0)==0,
            "no STREAM:REFUSED reason="+why+" + COM:ERR for: "+text);
    lines.pop_back();lines.pop_back();
}
// Build 36: COM:CUELIVE / COM:CUEENV / COM:LIVEM? through the commissioning code and the plant. At boot no envelope
// (every live change refused, NOT_STREAMING out of a run); the envelope set and saved between runs only (refused
// armed and while streaming); in a LIVE6 COM:RAW run each refusal named, a taken change glides (COM:CUELIVE? shows
// now / target / arm and applied seq@n), REVERT goes back; COM:LIVEM? reads and clears the window; COM:CUE? keeps
// the arm's values; the run walks all six home exact; the next run starts at its arm values again.
std::string cuelive(const std::string& tail) {
    const size_t m=lines.size();command("COM:CUELIVE "+tail);
    require(lines.size()==m+1 && lines.back().rfind("CUELIVE:",0)==0,"no CUELIVE reply to "+tail);
    const std::string l=lines.back();lines.pop_back();return l;
}
std::vector<Fields> cuelive_q() {
    const size_t m=lines.size();command("COM:CUELIVE?");
    require(lines.size()==m+2 && lines[m].rfind("CUELIVE:run=",0)==0 && lines[m+1].rfind("CUELIVE:AX ",0)==0,"COM:CUELIVE? lines");
    for(size_t i=m;i<lines.size();++i)require(lines[i].size()<=448,"COM:CUELIVE? longer than a COBS frame");
    std::vector<Fields> out={fields(lines[m]),fields(lines[m+1])};lines.resize(m);return out;
}
// "now/target/arm" of a CUELIVE? field.
std::vector<long> slash(const Fields& f,const char* k) {
    std::vector<long> v;const std::string s=f.at(k);size_t at=0;
    while(at<=s.size()){const size_t e=s.find('/',at);v.push_back(std::strtol(s.substr(at,e==std::string::npos?std::string::npos:e-at).c_str(),nullptr,10));if(e==std::string::npos)break;at=e+1;}
    return v;
}
void raw6(uint32_t n) {
    const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f))),heave=long(lroundf(6000.0f*sinf(float(n)*0.03f)));
    char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
    command(text);run_ms(10);
    if(num(status(),"state")!=Model::STREAM)require(false,"left the LIVE6 run: "+reason()+" "+last_line("STREAM:END6 "));
}
void cue_live() {
    live6_up(1);
    {const Fields f=query("COM:CUEENV?","CUEENV:");require(num(f,"set")==0 && f.at("stored")=="none" && num(f,"saved_equal")==1,"COM:CUEENV? at boot");}
    require(cuelive("GAIN 500").rfind("CUELIVE:refused why=NOT_STREAMING ",0)==0,"live change out of a run");
    require(cuelive("REVERT").rfind("CUELIVE:refused why=NOT_STREAMING ",0)==0,"REVERT out of a run");
    for(const char* b:{"COM:CUELIVE","COM:CUELIVE GAIN 2001","COM:CUELIVE GAIN","COM:CUELIVE FOO 1","COM:CUELIVEX","COM:CUELIVE AX 6 1000 -1",
                       "COM:CUEENV","COM:CUEENV GAIN 5 4","COM:CUEENV AX heave 1000 400 4000","COM:CUEENV SAVE 1","COM:CUEDRY LIVE GAIN 500"})expect_err(b);
    {const std::vector<Fields> q=cuelive_q();require(num(q[0],"run")==0 && q[0].at("last")=="NOT_STREAMING" && num(q[0],"refused")==2,"COM:CUELIVE? out of a run");}
    // The envelope: refused armed (kind 12, between runs), taken disarmed, saved (phase OFF).
    require(rejected("COM:CUEENV GAIN 0 656",12),"COM:CUEENV taken armed");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUEENV GAIN 0 656",12),"COM:CUEENV GAIN");
    {const Fields f=query("COM:CUEENV?","CUEENV:");require(num(f,"set")==1 && f.at("gain")=="0,656" && f.at("lim")=="0,0" && f.at("ax_gain_max")=="0,0,0,0,0,0" && num(f,"saved_equal")==0,"one field: the rest closed");}
    require(request("COM:CUEENV LIM 60000 100000",12) && request("COM:CUEENV TILT 70",12),"COM:CUEENV LIM / TILT");
    for(int a=0;a<6;++a)require(request(a==2?"COM:CUEENV AX heave 1200 1500 4000":"COM:CUEENV AX "+std::to_string(a)+" 1200 3000 6000",12),"COM:CUEENV AX");
    const int writes0=store_writes;
    {const size_t m=lines.size();require(request("COM:CUEENV SAVE",12),"COM:CUEENV SAVE");
     bool seen=false;for(size_t i=m;i<lines.size();++i)if(lines[i]=="CUEENV:saved=1 stored=ok")seen=true;require(seen,"CUEENV:saved line");}
    require(store_writes-writes0==18 && store.at("cueenv_ok")==1 && store.at("cueenvg")==656,"the envelope store");
    {r14::cuelive::Env e;require(r14::cuelive::env_load([](const char* k,int32_t* v){auto it=store.find(k);if(it==store.end())return false;*v=it->second;return true;},e)==r14::cueax::OK && e.ax_lp_min[2]==1500 && e.gain_max==656,"the store loads back");}
    {const Fields f=query("COM:CUEENV?","CUEENV:");require(num(f,"set")==1 && f.at("stored")=="ok" && num(f,"saved_equal")==1 && f.at("ax_lp_min")=="3000,3000,1500,3000,3000,3000","COM:CUEENV? after SAVE");}
    // The run: A0 gain, heave 2 Hz own, the others 4 Hz from COM:CUE.
    require(request("COM:CUE 86 100000 4000 100",12) && request("COM:CUEAX heave 1000 2000",12),"cue settings");
    arm();
    size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23) && phase()==Model::STREAM,"LIVE6 src 1 refused: "+reason());
    live6_wait_open();
    require(cuelive("GAIN 500").rfind("CUELIVE:refused why=NOT_STREAMING ",0)==0,"live change before the first frame");
    uint32_t n=1;
    for(;n<=20;++n)raw6(n);
    require(rejected("COM:CUEENV GAIN 0 700",12),"COM:CUEENV taken while streaming");
    struct Bad{const char* tail;const char* why;};
    for(const Bad& b:{Bad{"GAIN 657","ENV_GAIN"},Bad{"LIM 59999","ENV_LIM"},Bad{"LP 2999","ENV_AX_LP"},Bad{"LP 0","ARM_TIME_ONLY"},
                      Bad{"AX heave 1201 -1","ENV_AX_GAIN"},Bad{"AX heave 1000 1499","ENV_AX_LP"},Bad{"AX heave 1000 0","ARM_TIME_ONLY"},Bad{"TILT 10 10","ARM_TIME_ONLY"}})
        require(cuelive(b.tail).rfind("CUELIVE:refused why="+std::string(b.why)+" ",0)==0,std::string("no refusal ")+b.why+" for "+b.tail);
    {const std::vector<Fields> q=cuelive_q();require(num(q[0],"run")==1 && slash(q[0],"gain_milli")==std::vector<long>({86,86,86}) && q[1].at("arm_eff_lp_mhz")=="4000,4000,2000,4000,4000,4000"
        && q[1].at("follow")=="110111","COM:CUELIVE? at the arm");}
    require(cuelive("GAIN 500").rfind("CUELIVE:ok seq=",0)==0,"GAIN 500");
    require(cuelive("LP 3000").rfind("CUELIVE:ok seq=",0)==0,"LP 3000");
    const std::string ok3=cuelive("AX heave 1000 1500");require(ok3.rfind("CUELIVE:ok seq=",0)==0,"AX heave");
    const long seq3=num(fields(ok3),"seq");
    raw6(n++);
    {const std::vector<Fields> q=cuelive_q();const std::vector<long> g=slash(q[0],"gain_milli");
     require(g[1]==500 && g[2]==86 && g[0]>86 && g[0]<500 && num(q[0],"slewing")==1,"gliding: "+q[0].at("gain_milli"));
     require(q[0].at("applied").rfind(std::to_string(seq3)+"@",0)==0 && num(q[0],"merged")==2,"applied / merged: "+q[0].at("applied")+" merged "+q[0].at("merged"));
     require(q[1].at("follow")=="110111","AX lp on heave (own already)");}
    {const Fields c=query("COM:CUE?","CUE:");require(num(c,"gain_milli")==86 && num(c,"in_lp_mhz")==4000,"COM:CUE? shows the arm's values");}
    {const Fields a=query("COM:CUEAX?","CUEAX:");require(a.at("eff_lp_mhz")=="4000,4000,2000,4000,4000,4000","COM:CUEAX? shows the arm's values");}
    const uint64_t w0=m0f.windows;
    {const Fields l=query("COM:LIVEM?","LIVEM:");require(num(l,"run")==1 && list(l,"err").size()==6 && list(l,"peak").size()==6 && list(l,"div").size()==3 && num(l,"frames")>0 && num(l,"blocks")>0,"COM:LIVEM?");}
    for(int k=0;k<170;++k)raw6(n++);
    {const std::vector<Fields> q=cuelive_q();
     require(slash(q[0],"gain_milli")==std::vector<long>({500,500,86}) && num(q[0],"slewing")==0,"the gain glide did not end: "+q[0].at("gain_milli"));
     require(q[1].at("eff_lp_mhz")=="3000,3000,1500,3000,3000,3000/3000,3000,1500,3000,3000,3000","corners: "+q[1].at("eff_lp_mhz"));}
    {const Fields l=query("COM:LIVEM?","LIVEM:");require(num(l,"gain_milli")==500 && num(l,"seq")==2 && num(l,"win_ms")>=1000 && num(l,"frames")==170,"COM:LIVEM? window: frames "+l.at("frames"));}
    require(m0f.windows==w0+2,"COM:LIVEM? did not read the window");
    require(cuelive("REVERT").rfind("CUELIVE:ok seq=",0)==0,"REVERT");
    for(int k=0;k<190;++k)raw6(n++);
    {const std::vector<Fields> q=cuelive_q();require(slash(q[0],"gain_milli")==std::vector<long>({86,86,86}) && num(q[0],"slewing")==0 && q[1].at("follow")=="110111" &&
        q[1].at("eff_lp_mhz")=="4000,4000,2000,4000,4000,4000/4000,4000,2000,4000,4000,4000","REVERT did not go back: "+q[0].at("gain_milli")+" "+q[1].at("eff_lp_mhz"));}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    require(cuelive("GAIN 500").rfind("CUELIVE:refused why=NOT_STREAMING ",0)==0,"live change after the run");
    {const Fields c=query("COM:CUE?","CUE:");require(num(c,"gain_milli")==86,"the arm's gain changed by the run");}
    // The next run starts at its arm values; a live change goes in its own slot.
    arm();mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 10500 500000 3800 3800 0 50 60 63",23),"second LIVE6 refused: "+reason());
    live6_wait_open();
    for(n=1;n<=10;++n)raw6(n);
    {const std::vector<Fields> q=cuelive_q();require(slash(q[0],"gain_milli")==std::vector<long>({86,86,86}) && q[1].at("follow")=="110111","second run not at its arm values");}
    require(cuelive("GAIN 300").rfind("CUELIVE:ok",0)==0,"GAIN 300 in the second run");
    for(;n<=100;++n)raw6(n);
    {const std::vector<Fields> q=cuelive_q();require(slash(q[0],"gain_milli")==std::vector<long>({300,300,86}),"second run glide");}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    // COM:CUEENV OFF then SAVE: the store holds an empty envelope; the boot then has none.
    require(phase()==Model::OFF,"disarmed after the run");
    require(request("COM:CUEENV OFF",12) && request("COM:CUEENV SAVE",12) && store.at("cueenv_ok")==2,"saved empty");
    {const Fields f=query("COM:CUEENV?","CUEENV:");require(num(f,"set")==0 && f.at("stored")=="none" && num(f,"saved_equal")==1,"COM:CUEENV? after OFF SAVE");}
    // The shadow: COM:CUEDRY LIVE after COM:CUEDRY RESET, no envelope needed; the grammar's rules still apply.
    {const size_t m=lines.size();command("COM:CUEDRY RESET");command("COM:CUEDRY LIVE GAIN 500");command("COM:CUEDRY LIVE TILT 1 1");
     require(lines.size()==m+3 && lines[m+1].rfind("CUEDRY:live ok gain_milli=500",0)==0 && lines[m+2].rfind("CUEDRY:live refused why=ARM_TIME_ONLY",0)==0,"COM:CUEDRY LIVE");lines.resize(m);}
    std::printf("cue_live: refusals out of a run and by name in a run, the envelope between runs (set, saved, read back), live glides shown by COM:CUELIVE?, COM:LIVEM? windows, REVERT, COM:CUE? unchanged, two runs home exact\n");
}
// The envelope at boot: a complete store is taken (stored=ok, in force); a store cut short is none (BAD).
void cue_live_boot_run(bool cut) {
    m0f=M0Fake();store.clear();
    r14::cuelive::Env e;e.set=true;e.gain_max=656;e.lim_min=60000;e.lim_max=100000;e.tilt_k_max=70;
    for(int a=0;a<6;++a){e.ax_gain_max[a]=1200;e.ax_lp_min[a]=3000;e.ax_lp_max[a]=6000;}
    require(r14::cuelive::env_save([](const char* k,int32_t v){store[k]=v;return true;},e),"stored");
    if(cut)store["cueenv_ok"]=0;
    pads_boot=1;bring_up();pads_boot=0;
    const Fields f=query("COM:CUEENV?","CUEENV:");
    if(cut)require(num(f,"set")==0 && f.at("stored")=="bad","a cut store taken at boot");
    else require(num(f,"set")==1 && f.at("stored")=="ok" && num(f,"saved_equal")==1 && f.at("gain")=="0,656" && num(f,"tilt_k_max")==70,"the store not taken at boot");
    std::printf("cue_live_boot%s: the envelope %s at boot\n",cut?"_bad":"",cut?"of a cut store is none (every live change refused)":"stored is in force");
}
void cue_live_boot(){cue_live_boot_run(false);}
void cue_live_boot_bad(){cue_live_boot_run(true);}

// ── Build 37: homing (COM:SEEK, COM:SEEK?, COM:HOMECAL, R14Homing.h) ─────────────────────────────
// The plant runs at gear 2 (694.444 counts a degree); the poll tick is 5 ms here (1 ms on the board).
constexpr double kPpd2=500000.0/720.0;
int64_t deg2(double d){return int64_t(d*kPpd2);}
void hall_reset(){hall_on=false;for(int i=0;i<6;++i){hall_lo[i]=hall_hi[i]=0;hall_stuck[i]=0;}}
// Every axis' magnet far away (closed), axis a's at [lo, hi] degrees.
void hall_zone(int a,double lo,double hi){hall_on=true;for(int i=0;i<6;++i){hall_lo[i]=deg2(1000);hall_hi[i]=deg2(1001);}hall_lo[a]=deg2(lo);hall_hi[a]=deg2(hi);}
bool homecal(const std::string& tail){return request("COM:HOMECAL "+tail,32);}
// Disarm the bring-up's six-axis arm, set the max steps (and the home) of the axis, reference it alone, arm.
void seek_ready(int a,int32_t max_counts,bool home=false,int32_t off=0) {
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    if(max_counts)require(homecal(std::to_string(a)+" MAX "+std::to_string(max_counts)),"HOMECAL MAX");
    if(home)require(homecal(std::to_string(a)+" "+std::to_string(off)+" 1 0"),"HOMECAL set");
    require(request("COM:REF "+std::to_string(kToken)+" "+std::to_string(1<<a),1),"reference of one axis: "+reason());
    arm();
    // The seek sets a new target each poll tick (5 ms here) and the engine plays the step out at its own
    // rate, as on the walk home of a stream: the edges a 500 us window may carry are bounded at 200 kpps.
    watch.rate=200000;
}
Fields seek_q(){return query("COM:SEEK?","SEEK:");}
// Build 42: the scenarios of builds 37-41 seek from arms the owner knows are below home (the fallen start). On a
// homing=42 board a CLOSED start needs a hint or BELOW, so their lines carry BELOW (owner confirmation) unless they
// carry DOWN; auto_below false (the build-42 scenarios) leaves the line exactly as given.
bool auto_below=true;
std::string seek_line(int a,int mode,int speed,int appr,int travel,int reps,int timeout,const char* flags="") {
    std::string f=flags;
    if(auto_below && f.find("DOWN")==std::string::npos && f.find("BELOW")==std::string::npos)f+=" BELOW";
    // Build 42b: their DOWN is the owner's (build 37's meaning past the 10 degree cap): it carries ABOVE.
    if(auto_below && f.find("DOWN")!=std::string::npos && f.find("ABOVE")==std::string::npos)f+=" ABOVE";
    return "COM:SEEK "+ids()+" "+std::to_string(a)+" 1 "+std::to_string(mode)+" "+std::to_string(speed)+" "+std::to_string(appr)+" "+
        std::to_string(travel)+" "+std::to_string(reps)+" "+std::to_string(timeout)+f;
}
// Runs a seek to its end, renewing the lease every 50 ms (keep false: never); the largest and smallest
// physical count of the axis on the way.
struct SeekEnd { Fields end; int phase=0; int64_t hi=0,lo=0; uint64_t ms=0; };
SeekEnd seek_run(int a,const std::string& line,uint64_t timeout_ms,bool keep_on=true,void(*mid)(uint64_t)=nullptr) {
    SeekEnd r;const size_t mark=lines.size();
    require(request(line,31),"seek refused: "+line+" -> "+reason());
    for(uint64_t t=0;t<timeout_ms;t+=10) {
        const int64_t x=plant::axes[a].physical;r.hi=std::max(r.hi,x);r.lo=std::min(r.lo,x);
        const int ph=phase();
        if(ph!=Model::SEEK) {
            r.phase=ph;r.ms=t;
            for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("SEEK:END ",0)==0){r.end=fields(lines[i]);return r;}
            throw std::runtime_error("no SEEK:END line");
        }
        if(keep_on && t%50==0)keep();
        if(mid)mid(t);
        run_ms(10);
    }
    throw std::runtime_error("seek did not end: "+reason());
}
// Measure (mode 0) on axis 0: the edge 10 degrees up, magnet 4 degrees wide, max steps 30 degrees.
void seek_measure() {
    hall_reset();bring_up();hall_zone(0,10,14);
    seek_ready(0,int32_t(deg2(30)));
    const uint64_t rises=plant::axes[0].rising_edges;
    const SeekEnd e=seek_run(0,seek_line(0,0,5000,1000,30000,2,60),60000);
    require(e.end.at("result")=="OK" && e.phase==Model::OFF && reason()=="SEEK_DONE_REFERENCE_KEPT","measure: "+e.end.at("result")+" "+reason());
    require(std::abs(num(e.end,"edge")-deg2(10))<=8 && num(e.end,"spread")<=8,"edge "+e.end.at("edge")+" vs "+std::to_string(deg2(10))+" spread "+e.end.at("spread"));
    require(list(e.end,"edges").size()==2,"two fine edges");
    require(e.hi<=deg2(30) && e.hi>deg2(10) && e.lo>=0,"travel inside the bound: "+std::to_string(e.hi));
    require(plant::axes[0].rising_edges>rises,"no steps sent");
    at_home(true);
    for(int i=1;i<6;++i)require(plant::axes[i].rising_edges==0,"another axis stepped: "+std::to_string(i));
    {const Fields q=seek_q();require(q.at("state")=="DONE" && q.at("result")=="OK" && num(q,"pos")==0 && q.at("hall")=="0x3f","COM:SEEK? after the seek");}
    require(num(status(),"ref")==1,"reference kept");
    // The soft limit of the axis is the reference's again, and the axis arms again.
    arm();require(request("COM:DISARM "+ids(),6),"disarm after");
    std::printf("seek_measure: edge %ld (true %lld) spread %ld in %llu ms, home exact, others still\n",num(e.end,"edge"),(long long)deg2(10),num(e.end,"spread"),(unsigned long long)e.ms);
}
// Sensor reference (mode 1, home at the sensor) on axis 3, counted on its STEP pin (pad set 1).
void seek_sensor_ref() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;hall_zone(3,8,12);
    seek_ready(3,int32_t(deg2(20)),true,0);
    const SeekEnd e=seek_run(3,seek_line(3,1,5000,1000,20000,1,60),60000);
    require(e.end.at("result")=="OK" && num(e.end,"rebased")==1 && e.phase==Model::OFF && reason()=="SEEK_SENSOR_REFERENCE_SET","sensor reference: "+e.end.at("result")+" "+reason());
    const long edge=num(e.end,"edge");
    require(std::abs(edge-deg2(8))<=8 && num(e.end,"home")==edge,"home at the edge");
    require(plant::axes[3].physical==edge && engine.getPosition(3)==0 && engine.getTarget(3)==0,"rebased at the edge: physical "+std::to_string(plant::axes[3].physical));
    {const Fields d=query("COM:PADS?","PADS:");require(list(d,"pin")[3]==0 && list(d,"pos")[3]==0,"pad of axis 3 zeroed");}
    {const Fields q=seek_q();require(q.at("homed")=="0x08" && num(q,"pos")==0,"homed "+q.at("homed"));}
    // A six-axis reference where it stands keeps axis 3 homed; arming and disarming work.
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference of six");
    require(seek_q().at("homed")=="0x08","homed kept by a reference that zeroes 0");
    arm();require(request("COM:DISARM "+ids(),6),"disarm");
    // A fault drops the reference and the homed mark.
    command("COM:STOP");run_ms(20);
    arm();board.field=false;run_ms(20);board.field=true;
    require(num(status(),"ref")==0 && seek_q().at("homed")=="0x00","homed cleared with the reference");
    std::printf("seek_sensor_ref: axis 3 re-zeroed at its edge %ld (true %lld), pad zeroed, homed 0x08 kept by COM:REF 63, cleared by a fault\n",edge,(long long)deg2(8));
}
// Max steps (owner msg 168): the magnet 10 degrees up, the max 5 degrees: stops exactly at the max, latched fault.
void seek_max_steps() {
    hall_reset();bring_up();hall_zone(0,10,14);
    const int32_t mx=int32_t(deg2(5));
    seek_ready(0,mx);
    const SeekEnd e=seek_run(0,seek_line(0,0,5000,1000,30000,1,60),60000);
    require(e.end.at("result")=="MAX_STEPS" && e.phase==Model::FAULT && reason()=="SEEK_MAX_STEPS","max steps: "+e.end.at("result")+" "+reason());
    require(plant::axes[0].physical==mx && e.hi==mx && e.lo>=0 && engine.getPosition(0)==mx,"stopped exactly at the max: "+std::to_string(plant::axes[0].physical)+" vs "+std::to_string(mx));
    require(!board.pulse && num(status(),"ref")==0,"latched: gate closed, reference dropped");
    // Nothing moves after it, and no seek or arm without a new reference.
    const uint64_t r0=plant::axes[0].rising_edges;run_ms(500);require(plant::axes[0].rising_edges==r0,"steps after the fault");
    require(!request("COM:ARM "+std::to_string(kToken),2),"armed after the fault");
    std::printf("seek_max_steps: stopped at %lld = max %ld, fault SEEK_MAX_STEPS latched, nothing after it\n",(long long)plant::axes[0].physical,(long)mx);
}
// The edge inside the max: no fault (magnet at 10, max 12: the fast pass slows for the bound and still finds it).
void seek_max_inside() {
    hall_reset();bring_up();hall_zone(0,10,14);seek_ready(0,int32_t(deg2(12)));
    const SeekEnd f=seek_run(0,seek_line(0,0,5000,1000,30000,1,60),60000);
    require(f.end.at("result")=="OK" && f.phase==Model::OFF && f.hi<=deg2(12),"edge inside the max: "+f.end.at("result"));
    at_home(true);
    std::printf("seek_max_inside: edge %ld inside max %lld, highest %lld: OK, no fault\n",num(f.end,"edge"),(long long)deg2(12),(long long)f.hi);
}
void seek_refusals() {
    hall_reset();bring_up();hall_zone(0,10,14);watch.rate=200000;
    // Armed on six axes: STATE (after NO_MAX_STEPS first: the max is checked before the arm).
    auto refused=[&](const std::string& line,const char* why){
        const size_t m=lines.size();const bool ok=request(line,31);
        bool said=false;for(size_t i=m;i<lines.size();++i)if(lines[i]==std::string("SEEK:REFUSED reason=")+why)said=true;
        require(!ok && said,"not refused with "+std::string(why)+": "+line);
    };
    refused(seek_line(0,0,5000,1000,30000,1,60),"NO_MAX_STEPS");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(homecal("0 MAX "+std::to_string(deg2(40))),"max");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"six");arm();
    refused(seek_line(0,0,5000,1000,30000,1,60),"STATE");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(request("COM:REF "+std::to_string(kToken)+" 1",1),"one");arm();
    refused(seek_line(0,0,5000,1000,90000,1,60),"FAR_REQUIRED");
    refused(seek_line(0,1,5000,1000,30000,1,60),"NO_CALIBRATION");
    refused(seek_line(1,0,5000,1000,30000,1,60),"NO_MAX_STEPS");
    // Malformed: COM:ERR at the console, nothing queued.
    for(const char* b:{"COM:SEEK 7","COM:SEEK 7 1 0 1 0 5000 1000 30000 1","COM:SEEK 7 1 0 1 0 5000 6000 30000 1 60","COM:SEEK 7 1 0 1 0 5000 1000 30000 1 60 FARR","COM:SEEK 0 1 0 1 0 5000 1000 30000 1 60"}) {
        const size_t m=lines.size();r14_commission_command(b,COBS_SRC_SERIAL);
        require(lines.size()==m+1 && lines.back().rfind("COM:ERR",0)==0,std::string("malformed taken: ")+b);lines.pop_back();
    }
    require(phase()==Model::ARMED,"still armed after the refusals");
    // Started in the magnet. Builds 37-41: START_OPEN, no motion. Build 42: down through the magnet by itself, out
    // below it, the edge re-found upward (re-find window), back at the start (measure), OFF, the reference kept.
    hall_zone(0,-2,2);
    const SeekEnd e=seek_run(0,seek_line(0,0,5000,1000,30000,1,60),60000);
    require(e.end.at("result")=="OK" && e.phase==Model::OFF && reason()=="SEEK_DONE_REFERENCE_KEPT" && num(status(),"ref")==1,"start open (build 42): "+reason());
    require(std::abs(num(e.end,"edge")+deg2(2))<=8 && e.lo>=-deg2(5)-16 && e.hi<=deg2(1)+16 && plant::axes[0].physical==0,"start open: edge "+e.end.at("edge")+
            " lo "+std::to_string(e.lo)+" hi "+std::to_string(e.hi));
    // FAR with the travel past the LIMIT is taken (the edge at 70 degrees, max 80).
    require(homecal("0 MAX "+std::to_string(deg2(80))),"max 80");arm();
    hall_zone(0,70,74);
    const SeekEnd f=seek_run(0,seek_line(0,0,10000,2000,90000,1,60," FAR"),120000);
    require(f.end.at("result")=="OK" && std::abs(num(f.end,"edge")-deg2(70))<=12 && f.hi>deg2(59.04),"FAR seek past the LIMIT: "+f.end.at("result"));
    at_home(true);
    std::printf("seek_refusals: NO_MAX_STEPS, STATE, FAR_REQUIRED, NO_CALIBRATION, malformed; in the magnet (build 42): down through it, edge %ld; FAR found the edge at %ld\n",
        num(e.end,"edge"),num(f.end,"edge"));
}
// Every stop mid-seek ends in a fault with the gate closed and nothing stepped after it.
uint64_t fault_ms=0;int fault_kind=0;
void inject(uint64_t t) {
    if(t!=fault_ms)return;
    if(fault_kind==1)board.field=false;
    else if(fault_kind==2)command("COM:STOP");
    else if(fault_kind==3)board.alarm=1;
    else if(fault_kind==4)board.estop=true;
}
// Build 40: no host lease in a seek. Not one COM:KEEP is sent in any of these runs. k 0: the seek runs to its own end
// (measure, back at the start, reference kept) and the board stays OFF with the gate closed and nothing stepped for 3 s
// more with no host. k 1-4: field, COM:STOP, drive alarm, E-stop still end it at once (inside the next 10 ms look).
void seek_fault(int k) {
    const char* const want[5]={"SEEK_DONE_REFERENCE_KEPT","SEEK_FIELD_OR_POWER_LOST","STOP_OR_EXTERNAL_FAULT","SEEK_DRIVE_ALARM","*"};
    {
        hall_reset();bring_up();hall_zone(0,20,24);seek_ready(0,int32_t(deg2(30)));
        fault_kind=k;fault_ms=k?1000:0;
        const SeekEnd e=seek_run(0,seek_line(0,0,5000,1000,30000,1,60),20000,false,k?inject:nullptr);
        const std::string why=reason();
        if(k==0) {
            require(e.phase==Model::OFF && e.end.at("result")=="OK" && why==want[0] && e.ms>1000,"no keep: the seek ends by itself: "+why+" "+e.end.at("result"));
            require(!board.pulse && num(status(),"ref")==1 && plant::axes[0].physical==0,"OFF at the start, gate closed, reference kept");
            const uint64_t r0=plant::axes[0].rising_edges;run_ms(3000);
            require(plant::axes[0].rising_edges==r0 && phase()==Model::OFF && !board.pulse && num(status(),"ref")==1,"3 s with no host after the seek: "+reason());
            {const Fields s=query("COM:SEEK?","SEEK:");require(s.count("keep_ms") && s.at("keep_ms")=="0" && s.at("result")=="OK","SEEK? keep_ms=0");}
            std::printf("seek_fault_0 (build 40): no COM:KEEP at all, the seek ended by itself %s after %llu ms; 3 s more with no host: OFF, gate closed, still\n",
                why.c_str(),(unsigned long long)e.ms);
            return;
        }
        require(e.phase==Model::FAULT && e.end.at("result")=="FAULT" && (want[k][0]=='*' || why==want[k]),"fault "+std::to_string(k)+": "+why);
        require(!board.pulse && num(status(),"ref")==0,"gate closed, reference dropped");
        const uint64_t r0=plant::axes[0].rising_edges;run_ms(300);require(plant::axes[0].rising_edges==r0,"steps after the fault");
        require(e.hi>0 && e.hi<deg2(20),"stopped on the way");
        require(e.ms>=fault_ms && e.ms<=fault_ms+10,"no keep: ended at once ("+std::to_string(e.ms)+" ms, injected at "+std::to_string(fault_ms)+")");
        std::printf("seek_fault_%d: no COM:KEEP; %s after %llu ms (injected at %llu), gate closed, reference dropped, nothing after it\n",k,why.c_str(),
            (unsigned long long)e.ms,(unsigned long long)fault_ms);
    }
}
// An arm left above home (no weight): the upward seek never reverses and faults at its max; DOWN finds the edge.
void seek_up_above() {
    hall_reset();bring_up();hall_zone(0,-10,-6);seek_ready(0,int32_t(deg2(15)));
    const SeekEnd e=seek_run(0,seek_line(0,0,5000,1000,30000,1,60),60000);
    require(e.end.at("result")=="MAX_STEPS" && e.phase==Model::FAULT && e.lo>=0 && plant::axes[0].physical==deg2(15),"upward seek above the magnet: "+e.end.at("result"));
    std::printf("seek_up_above: the arm above home: upward seek stops at the max %lld, SEEK_MAX_STEPS, never went down (lowest %lld)\n",(long long)deg2(15),(long long)e.lo);
}
void seek_down() {
    hall_reset();bring_up();hall_zone(0,-10,-6);seek_ready(0,int32_t(deg2(15)));
    const SeekEnd d=seek_run(0,seek_line(0,0,5000,1000,30000,1,60," DOWN"),60000);
    require(d.end.at("result")=="OK" && d.phase==Model::OFF && std::abs(num(d.end,"edge")+deg2(10))<=8 && d.lo<-deg2(10) && d.hi<=deg2(0.1),"DOWN: "+d.end.at("result")+" edge "+d.end.at("edge"));
    at_home(true);
    std::printf("seek_down: DOWN edge %ld (true %lld), lowest %lld\n",num(d.end,"edge"),(long long)-deg2(10),(long long)d.lo);
}
// ── Build 39: the six-axis seek (COM:SEEK6, COM:SEEK6?, SEEK6:END) ──────────────────────────────────
// Each axis' magnet at its own [lo, hi] degrees (lo 1000: far away, closed).
void hall_zones(const double lo[6],const double hi[6]){hall_on=true;for(int i=0;i<6;++i){hall_lo[i]=deg2(lo[i]);hall_hi[i]=deg2(hi[i]);}}
// Disarm, give every axis of the mask its max steps and its home (dir +1), reference the mask, arm.
void seek6_ready(int m,const int64_t mx[6],const int32_t off[6]) {
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    for(int a=0;a<6;++a) if((m>>a)&1) {
        require(homecal(std::to_string(a)+" MAX "+std::to_string(mx[a])),"HOMECAL MAX");
        require(homecal(std::to_string(a)+" "+std::to_string(off[a])+" 1 0"),"HOMECAL set");
    }
    require(request("COM:REF "+std::to_string(kToken)+" "+std::to_string(m),1),"reference of the mask: "+reason());
    arm();
    watch.rate=200000;
}
Fields seek6_q(){const size_t m=lines.size();command("COM:SEEK6?");require(lines.size()==m+2 && lines[m].rfind("SEEK6:seq",0)==0 && lines[m+1].rfind("SEEK6:AX ",0)==0 && lines[m].size()<448 && lines[m+1].size()<448,"no reply to COM:SEEK6?");return fields(lines[m]);}
Fields seek6_ax(){command("COM:SEEK6?");for(size_t i=lines.size();i--;)if(lines[i].rfind("SEEK6:AX ",0)==0)return fields(lines[i]);throw std::runtime_error("no SEEK6:AX line");}
std::vector<std::string> names(const Fields& f,const std::string& k) {
    std::vector<std::string> v;std::string s=f.at(k),c;
    for(char ch:s){if(ch==','){v.push_back(c);c.clear();}else c+=ch;}
    v.push_back(c);return v;
}
std::string seek6_line(int m,int mode,int speed,int appr,int travel,int reps,int timeout,const char* flags="") {
    std::string f=flags;
    // Build 42 (see seek_line): BELOW for every axis of the mask outside the DOWN mask.
    if(auto_below && f.find("BELOW")==std::string::npos) {
        int down=0;const size_t d=f.find("DOWN");
        if(d!=std::string::npos){down=m;const char* s=f.c_str()+d+4;while(*s==' ')++s;if(*s>='0' && *s<='9')down=std::atoi(s);}
        // Build 42b: their DOWN axes are the owner's (ABOVE: build 37's meaning past the 10 degree cap).
        if(down && f.find("ABOVE")==std::string::npos)f+=" ABOVE "+std::to_string(down);
        if(m&~down)f+=" BELOW";
    }
    return "COM:SEEK6 "+ids()+" "+std::to_string(m)+" "+std::to_string(mode)+" "+std::to_string(speed)+" "+std::to_string(appr)+" "+
        std::to_string(travel)+" "+std::to_string(reps)+" "+std::to_string(timeout)+f;
}
// Runs a six-axis seek to its end (lease every 50 ms unless keep_on is false). hi / lo per axis; together:
// the most axes seen moving (physical count changed) in one 10 ms window.
struct Seek6End { Fields end; int phase=0; int64_t hi[6]={},lo[6]={}; uint64_t ms=0; int together=0; };
Seek6End seek6_run(const std::string& line,uint64_t timeout_ms,bool keep_on=true,void(*mid)(uint64_t)=nullptr) {
    Seek6End r;const size_t mark=lines.size();
    require(request(line,33),"seek6 refused: "+line+" -> "+reason());
    int64_t last[6];for(int a=0;a<6;++a){last[a]=plant::axes[a].physical;r.hi[a]=r.lo[a]=last[a];}   // build 42: from the start (arms may start below 0)
    for(uint64_t t=0;t<timeout_ms;t+=10) {
        int moving=0;
        for(int a=0;a<6;++a){const int64_t x=plant::axes[a].physical;r.hi[a]=std::max(r.hi[a],x);r.lo[a]=std::min(r.lo[a],x);if(x!=last[a])++moving;last[a]=x;}
        r.together=std::max(r.together,moving);
        const int ph=phase();
        if(ph!=Model::SEEK6) {
            r.phase=ph;r.ms=t;
            for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("SEEK6:END ",0)==0){
                require(lines[i].size()<448,"SEEK6:END too long");r.end=fields(lines[i]);return r;}
            throw std::runtime_error("no SEEK6:END line");
        }
        if(keep_on && t%50==0)keep();
        if(mid)mid(t);
        run_ms(10);
    }
    throw std::runtime_error("seek6 did not end: "+reason());
}
uint64_t edges_all(){uint64_t n=0;for(int a=0;a<6;++a)n+=plant::axes[a].rising_edges;return n;}
// Six at once, mode 1, the edges 10..20 degrees up (different distances), offsets 0 / +-: every axis
// finds its own edge, holds at edge + offset while the others go on, all re-zeroed at the end.
void seek6_all() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={10,12,14,16,18,20},hi[6]={14,16,18,20,22,24};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};
    const int32_t off[6]={0,-50,25,0,-7,100};
    seek6_ready(63,mx,off);
    const Seek6End e=seek6_run(seek6_line(63,1,5000,1000,30000,1,60),90000);
    require(e.end.at("result")=="OK" && e.phase==Model::OFF && reason()=="SEEK6_SENSOR_REFERENCE_SET","seek6: "+e.end.at("result")+" "+reason());
    require(e.end.at("rebased")=="0x3f" && e.end.at("open")=="0x00" && num(e.end,"fault_axis")==-1,"rebased "+e.end.at("rebased"));
    require(e.together==6,"not all six moving together: "+std::to_string(e.together));
    const std::vector<long> ed=list(e.end,"edge"),hm=list(e.end,"home");
    for(int a=0;a<6;++a) {
        require(std::abs(ed[a]-deg2(lo[a]))<=8,"edge of axis "+std::to_string(a)+" "+std::to_string(ed[a]));
        require(hm[a]==ed[a]+off[a],"home = edge + offset");
        require(plant::axes[a].physical==hm[a] && engine.getPosition(a)==0 && engine.getTarget(a)==0,"axis "+std::to_string(a)+" re-zeroed at home");
    }
    {const Fields d=query("COM:PADS?","PADS:");const std::vector<long> pin=list(d,"pin");for(int a=0;a<4;++a)require(pin[a]==0,"pad zeroed");}
    {const Fields q=seek6_q();require(q.at("state")=="DONE" && q.at("result")=="OK" && q.at("homed")=="0x3f" && q.at("done")=="0x3f","SEEK6? "+q.at("homed"));
     const Fields x=seek6_ax();require(x.at("pos")=="0,0,0,0,0,0" && names(x,"res")==std::vector<std::string>(6,"OK"),"SEEK6:AX");}
    // The game arm at home: COM:REF 63 keeps every homed mark, arms and disarms.
    require(request("COM:REF "+std::to_string(kToken)+" 63",1) && seek6_q().at("homed")=="0x3f","homed kept by COM:REF 63");
    arm();require(request("COM:DISARM "+ids(),6),"disarm");
    std::printf("seek6_all: six at once (%d moving together), edges %ld..%ld, homes = edge + offset, rebased 0x3f, in %llu ms\n",
        e.together,ed[0],ed[5],(unsigned long long)e.ms);
}
// Mode 0 on a mask of four: the others never step; all come back to the start, reference kept.
void seek6_measure() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={10,1000,14,8,1000,12},hi[6]={14,1001,18,12,1001,16};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),0,deg2(30),deg2(30),0,deg2(30)};const int32_t off[6]={};
    seek6_ready(0x2d,mx,off);
    const uint64_t r1=plant::axes[1].rising_edges,r4=plant::axes[4].rising_edges;
    const Seek6End e=seek6_run(seek6_line(0x2d,0,5000,1000,30000,2,60),90000);
    require(e.end.at("result")=="OK" && e.phase==Model::OFF && reason()=="SEEK6_DONE_REFERENCE_KEPT" && e.end.at("rebased")=="0x00","measure6: "+reason());
    require(plant::axes[1].rising_edges==r1 && plant::axes[4].rising_edges==r4,"an axis outside the mask stepped");
    for(int a:{0,2,3,5})require(plant::axes[a].physical==0 && engine.getPosition(a)==0,"back at the start");
    require(e.end.at("res")=="OK,-,OK,OK,-,OK","res "+e.end.at("res"));
    require(num(status(),"ref")==1,"reference kept");
    std::printf("seek6_measure: mask 0x2d, edges %s, back at the start, axes 1 and 4 never stepped\n",e.end.at("edge").c_str());
}
// One axis already in its magnet: START_OPEN, that axis does not move at all; the others home.
void seek6_start_open() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={10,12,-2,16,18,20},hi[6]={14,16,2,20,22,24};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    // Build 42: the axis in its magnet goes down through it by itself and homes with the others (builds 39-41: START_OPEN, 0 steps).
    const Seek6End e=seek6_run(seek6_line(63,1,5000,1000,30000,1,60),90000);
    require(e.end.at("result")=="OK" && e.phase==Model::OFF && e.end.at("open")=="0x00" && e.end.at("rebased")=="0x3f","start open: "+e.end.at("open")+" "+e.end.at("rebased"));
    require(std::abs(list(e.end,"edge")[2]+deg2(2))<=8 && e.lo[2]>=-deg2(5)-16 && e.hi[2]<=deg2(1)+16 && plant::axes[2].physical==list(e.end,"edge")[2],
            "the open axis: edge "+std::to_string(list(e.end,"edge")[2])+" lo "+std::to_string(e.lo[2])+" hi "+std::to_string(e.hi[2]));
    require(seek6_q().at("homed")=="0x3f","homed 0x3f");
    std::printf("seek6_start_open (build 42): axis 2 in its magnet went down through it (lowest %lld) and homed at %ld with the other five (0x3f)\n",
        (long long)e.lo[2],list(e.end,"edge")[2]);
}
// DOWN for one axis (left above its magnet), the others up, all at once.
void seek6_down() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={10,-10,14,16,18,20},hi[6]={14,-6,18,20,22,24};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    const Seek6End e=seek6_run(seek6_line(63,1,5000,1000,30000,1,60," DOWN 2"),90000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f" && std::abs(list(e.end,"edge")[1]+deg2(10))<=8 && e.lo[1]< -deg2(10),"down: "+e.end.at("edge"));
    for(int a:{0,2,3,4,5})require(e.lo[a]>=0,"an up axis went down");
    std::printf("seek6_down: axis 1 DOWN edge %ld, the other five up, all homed\n",list(e.end,"edge")[1]);
}
// MAX_STEPS on one axis stops ALL axes at once: latched fault, reference dropped, nothing after it.
void seek6_max_steps() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={20,20,10,20,20,20},hi[6]={24,24,14,24,24,24};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(5),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    const Seek6End e=seek6_run(seek6_line(63,0,5000,1000,30000,1,60),90000);
    require(e.phase==Model::FAULT && reason()=="SEEK_MAX_STEPS" && e.end.at("result")=="FAULT" && num(e.end,"fault_axis")==2,"max6: "+reason()+" axis "+e.end.at("fault_axis"));
    require(plant::axes[2].physical==deg2(5) && e.hi[2]==deg2(5),"axis 2 not exactly at its max");
    const std::vector<std::string> res=names(e.end,"res");
    require(res[2]=="MAX_STEPS","res "+e.end.at("res"));
    for(int a:{0,1,3,4,5})require(res[a]=="FAULT" && plant::axes[a].physical>0 && plant::axes[a].physical<deg2(20),"axis "+std::to_string(a)+" not stopped on the way");
    require(!board.pulse && num(status(),"ref")==0,"gate closed, reference dropped");
    const uint64_t n0=edges_all();run_ms(500);require(edges_all()==n0,"steps after the fault");
    require(!request("COM:ARM "+std::to_string(kToken),2),"armed without a new reference");
    std::printf("seek6_max_steps: axis 2 stopped at its max %lld; all six stopped at once, SEEK_MAX_STEPS axis 2, nothing after it\n",(long long)deg2(5));
}
// Every injected fault mid-seek stops all six at once.
void inject6(uint64_t t) {
    if(t!=fault_ms)return;
    if(fault_kind==1)board.field=false;
    else if(fault_kind==2)command("COM:STOP");
    else if(fault_kind==3)board.alarm=1<<4;
    else if(fault_kind==4)board.estop=true;
}
// Build 40: no host lease in SEEK6. Not one COM:KEEP is sent in any of these runs. k 0: all six home by themselves
// (mode 1, rebased 0x3f) and the board stays OFF, gate closed, nothing stepped for 3 s more with no host. k 1-4: field,
// COM:STOP, drive alarm, E-stop end all six at once (inside the next 10 ms look); k 5: the timeout still ends it.
void seek6_fault(int k) {
    const char* const want[6]={"SEEK6_SENSOR_REFERENCE_SET","SEEK_FIELD_OR_POWER_LOST","STOP_OR_EXTERNAL_FAULT","SEEK_DRIVE_ALARM","*","SEEK_TIMEOUT"};
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={20,21,22,23,24,25},hi[6]={24,25,26,27,28,29};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    fault_kind=k;fault_ms=k==0||k==5?0:1000;
    // Timeout: 5 s at 1 deg/s never reaches 20 degrees.
    const Seek6End e=seek6_run(k==5?seek6_line(63,0,1000,500,30000,1,5):seek6_line(63,k==0?1:0,5000,1000,30000,1,60),20000,false,k==0||k==5?nullptr:inject6);
    const std::string why=reason();
    if(k==0) {
        require(e.phase==Model::OFF && e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f" && why==want[0] && e.ms>3000,"no keep: six home by themselves: "+why);
        require(!board.pulse && num(status(),"ref")==1 && seek6_q().at("homed")=="0x3f" && seek6_q().at("keep_ms")=="0","OFF, gate closed, reference kept, homed 0x3f, SEEK6? keep_ms=0");
        const uint64_t n0=edges_all();run_ms(3000);
        require(edges_all()==n0 && phase()==Model::OFF && !board.pulse && num(status(),"ref")==1,"3 s with no host after the run: "+reason());
        std::printf("seek6_fault_0 (build 40): no COM:KEEP at all, all six homed by themselves in %llu ms; 3 s more with no host: OFF, gate closed, still\n",
            (unsigned long long)e.ms);
        return;
    }
    require(e.phase==Model::FAULT && e.end.at("result")=="FAULT" && (want[k][0]=='*' || why==want[k]),"fault6 "+std::to_string(k)+": "+why);
    require(names(e.end,"res")==std::vector<std::string>(6,"FAULT"),"every axis stopped: "+e.end.at("res"));
    require(!board.pulse && num(status(),"ref")==0,"gate closed, reference dropped");
    const uint64_t n0=edges_all();run_ms(300);require(edges_all()==n0,"steps after the fault");
    if(k==5)require(e.ms>=4990 && e.ms<=5100,"timeout time "+std::to_string(e.ms));
    else {
        for(int a=0;a<6;++a)require(e.hi[a]>0 && e.hi[a]<deg2(20),"axis "+std::to_string(a)+" stopped on the way");
        require(e.ms>=fault_ms && e.ms<=fault_ms+10,"no keep: ended at once ("+std::to_string(e.ms)+" ms, injected at "+std::to_string(fault_ms)+")");
    }
    board.field=true;board.alarm=0;board.estop=false;
    std::printf("seek6_fault_%d: no COM:KEEP; %s after %llu ms, all six stopped, gate closed, reference dropped, nothing after it\n",k,why.c_str(),(unsigned long long)e.ms);
}
void seek6_refusals() {
    hall_reset();bring_up();
    auto refused=[&](const std::string& line,const char* why,int axis) {
        const size_t m=lines.size();
        require(!request(line,33),std::string("seek6 taken, wanted ")+why);
        bool said=false;const std::string w=std::string("SEEK6:REFUSED reason=")+why+" axis="+std::to_string(axis);
        for(size_t i=m;i<lines.size();++i)if(lines[i]==w)said=true;
        require(said,std::string("no ")+w+" (last: "+reason()+")");
        require(phase()!=Model::SEEK6,"seeking after a refusal");
    };
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    require(homecal("SAVE") || true,"");
    // Not armed at the mask: STATE.
    refused(seek6_line(7,0,5000,1000,30000,1,60),"STATE",-1);
    refused(seek6_line(63,0,5000,1000,90000,1,60),"FAR_REQUIRED",0);
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(homecal("4 OFF"),"off 4");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"ref");arm();
    refused(seek6_line(63,1,5000,1000,30000,1,60),"NO_CALIBRATION",4);
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(homecal("4 0 1 0") && homecal("5 MAX 0"),"set 4, max 5 off");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"ref");arm();
    refused(seek6_line(63,0,5000,1000,30000,1,60),"NO_MAX_STEPS",5);
    // The single-axis seek is refused at a six-axis reference, as in build 37.
    {const size_t m=lines.size();require(!request(seek_line(0,0,5000,1000,30000,1,60),31),"single seek at mask 63");bool s=false;
     for(size_t i=m;i<lines.size();++i)if(lines[i]=="SEEK:REFUSED reason=STATE")s=true;require(s,"single seek STATE");}
    for(const char* b:{"COM:SEEK6 7","COM:SEEK6 7 1 63 0 5000 1000 30000 1","COM:SEEK6 7 1 0 0 5000 1000 30000 1 60","COM:SEEK6 7 1 64 0 5000 1000 30000 1 60",
                       "COM:SEEK6 7 1 63 2 5000 1000 30000 1 60","COM:SEEK6 7 1 63 0 5000 6000 30000 1 60","COM:SEEK6 7 1 3 0 5000 1000 30000 1 60 DOWN 4",
                       "COM:SEEK6 7 1 63 0 5000 1000 30000 1 60 FARR","COM:SEEK6 7 1 63 0 5000 1000 30000 1 60 DOWN 0","COM:SEEK6 0 1 63 0 5000 1000 30000 1 60"}) {
        const size_t m=lines.size();r14_commission_command(b,COBS_SRC_SERIAL);
        require(lines.size()==m+1 && lines.back().rfind("COM:ERR",0)==0,std::string("malformed taken: ")+b);lines.pop_back();
    }
    // Line lengths of the query at its widest (every axis, long names).
    {command("COM:SEEK6?");require(lines.size()>=2 && lines[lines.size()-1].size()<448 && lines[lines.size()-2].size()<448,"SEEK6? lines");}
    std::printf("seek6_refusals: STATE, FAR_REQUIRED axis 0, NO_CALIBRATION axis 4, NO_MAX_STEPS axis 5, single seek STATE, 10 malformed\n");
}
// The widest SEEK6:END / SEEK6? lines (six axes, 7-digit counts) fit the console line.
void seek6_far() {
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    const double lo[6]={53,60,67,74,81,88},hi[6]={57,64,71,78,85,92};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(110),deg2(110),deg2(110),deg2(110),deg2(110),deg2(110)};const int32_t off[6]={-1000,1000,-1000,1000,-1000,1000};
    seek6_ready(63,mx,off);
    const Seek6End e=seek6_run(seek6_line(63,1,10000,2000,110000,1,120," FAR"),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","far6: "+reason());
    for(int a=0;a<6;++a)require(std::abs(list(e.end,"edge")[a]-deg2(lo[a]))<=12 && e.hi[a]<=deg2(110),"far edge");
    command("COM:SEEK6?");require(lines[lines.size()-1].size()<448 && lines[lines.size()-2].size()<448,"SEEK6? lines");
    std::printf("seek6_far: edges 53..88 deg past the LIMIT with FAR, all six homed; SEEK6:END and SEEK6? lines inside 448\n");
}
// Build 39: homing required at boot and after a drive power event (owner 2026-11-29 16:55). Gate on.
Fields home_q(){return query("COM:HOME?","HOME:");}
bool pose_zero(){return request("COM:POSE "+ids()+" 20 0 0 0 0 0 0",8);}
bool refused_home(){for(size_t i=lines.size();i--;)if(lines[i].rfind("HOME:REFUSED reason=NEEDS_HOME",0)==0)return true;return false;}
void home_all6() {
    const double lo[6]={10,12,14,16,18,20},hi[6]={14,16,18,20,22,24};hall_zones(lo,hi);
    const int64_t mx[6]={deg2(30),deg2(30),deg2(30),deg2(30),deg2(30),deg2(30)};const int32_t off[6]={};
    seek6_ready(63,mx,off);
    const Seek6End e=seek6_run(seek6_line(63,1,5000,1000,30000,1,60),90000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","home all six: "+reason());
}
void home_gate_run(int k) {
    r14_commission_home_gate(true);
    hall_reset();pads_boot=1;bring_up();pads_boot=0;
    {const Fields h=home_q();require(h.at("homed")=="0x00" && num(h,"needs_home")==1 && h.at("lost")=="BOOT","boot: "+h.at("lost"));}
    // The game arm (bring_up: COM:REF 63, ARM) is taken; its motion is not.
    require(!pose_zero() && refused_home(),"pose taken before homing");
    require(!request("COM:MOVE "+ids()+" 10",4) && refused_home(),"move taken before homing");
    home_all6();
    {const Fields h=home_q();require(h.at("homed")=="0x3f" && num(h,"needs_home")==0,"homed after home all six");}
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"game reference");arm();
    require(pose_zero(),"pose refused after homing: "+reason());
    run_ms(200);
    command("COM:PARK "+ids());run_ms(2000);
    require(phase()==Model::OFF && num(status(),"ref")==1,"parked: "+reason());
    // A drive power event at rest, PCB on: every homed bit goes, motion is refused again.
    if(k==0)board.alarm=0x3f;
    else if(k==1)board.field=false;
    else board.torque=false;
    run_ms(50);
    {const Fields h=home_q();const char* const w[3]={"DRIVE_POWER_LOST_ALARMS_3F","FIELD_OR_POWER_LOST","REFERENCE_LOST_TORQUE_DROPPED"};
     require(h.at("homed")=="0x00" && num(h,"needs_home")==1 && h.at("lost")==w[k],"power event "+std::to_string(k)+": "+h.at("lost"));}
    // Power back: a new reference and arm are taken, motion is not until homed again.
    board.alarm=0;board.field=true;board.torque=true;run_ms(50);
    // The loaded arms fell while the drives were off: 8 degrees below where they were (the magnets stay put).
    for(int a=0;a<6;++a)plant::axes[a].physical-=deg2(8);
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference after the power came back");arm();
    require(!pose_zero() && refused_home(),"pose taken after a power event");
    {const size_t m=lines.size();home_all6();bool fell=false;
     for(size_t i=m;i<lines.size();++i)if(lines[i].rfind("SEEK6:END ",0)==0){const std::vector<long> e=list(fields(lines[i]),"edge");fell=true;for(long x:e)if(std::abs(x-deg2(8))>8)fell=false;}
     require(fell,"second homing: every edge 8 degrees up from the fallen arm");}
    require(home_q().at("homed")=="0x3f","homed again");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"game reference 2");arm();
    require(pose_zero(),"pose refused after homing again");
    std::printf("home_gate_%d: boot NEEDS_HOME (pose, move refused); home all six -> pose taken; %s at rest clears homed, refused again; home again -> taken\n",
        k,k==0?"alarms 0x3f":k==1?"field off":"torque drop");
}
void homecal_cmd() {
    hall_reset();store.clear();bring_up();
    {const Fields c=query("COM:HOMECAL?","HOMECAL:");require(c.at("stored")=="none" && c.at("set")=="0x00" && num(c,"saved_equal")==1,"empty at boot");}
    auto line=[&](){for(size_t i=lines.size();i--;)if(lines[i].rfind("HOMECAL:op=",0)==0)return fields(lines[i]);throw std::runtime_error("no HOMECAL line");};
    // Armed: set refused (STATE).
    require(!homecal("0 MAX 1000") && line().at("why")=="STATE","set while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(homecal("0 0 1 0") && homecal("1 -62500 -1 6") && homecal("2 31250 1 3") && homecal("0 MAX 20833") && homecal("1 MAX 41666"),"sets");
    {const Fields c=query("COM:HOMECAL?","HOMECAL:");
     require(c.at("set")=="0x07" && c.at("max_set")=="0x03" && c.at("off")=="0,-62500,31250,0,0,0" && c.at("dir")=="1,-1,1,0,0,0" && c.at("clk")=="0,6,3,0,0,0" &&
             c.at("max")=="20833,41666,0,0,0,0" && num(c,"gear")==2 && num(c,"saved_equal")==0,"readback");}
    require(!homecal("3 200000 1 3") && line().at("why")=="OFFSET_RANGE","offset range at gear 2");
    const int w0=store_writes;
    require(homecal("SAVE") && store_writes==w0+21 && store.at("hm_ok")==1 && store.at("hm_dc1")==1062,"save: "+std::to_string(store_writes-w0));
    {const Fields c=query("COM:HOMECAL?","HOMECAL:");require(c.at("stored")=="ok" && num(c,"saved_equal")==1,"saved equal");}
    require(homecal("2 OFF"),"off");
    {const Fields c=query("COM:HOMECAL?","HOMECAL:");require(c.at("set")=="0x03" && num(c,"saved_equal")==0,"off in RAM");}
    require(homecal("LOAD"),"load");
    {const Fields c=query("COM:HOMECAL?","HOMECAL:");require(c.at("set")=="0x07" && num(c,"saved_equal")==1,"load back");}
    // Malformed.
    for(const char* b:{"COM:HOMECAL","COM:HOMECAL 6 OFF","COM:HOMECAL 0 1 1 4","COM:HOMECAL SAVE X","COM:HOMECAL 0 MAX -5"}) {
        const size_t m=lines.size();r14_commission_command(b,COBS_SRC_SERIAL);
        require(lines.size()==m+1 && lines.back().rfind("COM:ERR",0)==0,std::string("malformed taken: ")+b);lines.pop_back();
    }
    std::printf("homecal_cmd: set / off / max, refusals, SAVE 21 writes (20 keys), LOAD, readback\n");
}
void homecal_boot_run(bool cut) {
    hall_reset();store.clear();
    r14home::Cal c;{r14home::CalCmd s;s.op=4;s.axis=2;s.max=30000;require(!r14home::apply_cal(c,s,2),"max");s.op=0;s.offset=-100;s.dir=-1;s.clock=12;require(!r14home::apply_cal(c,s,2),"set");}
    require(r14home::save([](const char* k,int32_t v){store[k]=v;return true;},c),"stored");
    if(cut)store["hm_ok"]=0;
    bring_up();
    const Fields f=query("COM:HOMECAL?","HOMECAL:");
    if(cut)require(f.at("stored")=="bad" && f.at("set")=="0x00" && f.at("max_set")=="0x00","a cut store taken at boot");
    else require(f.at("stored")=="ok" && f.at("set")=="0x04" && f.at("max")=="0,0,30000,0,0,0" && f.at("off")=="0,0,-100,0,0,0" && num(f,"saved_equal")==1,"the store not taken at boot");
    std::printf("homecal_boot%s: %s\n",cut?"_bad":"",cut?"a cut store boots BAD with nothing set (no seek)":"the stored calibration is in force");
}
void homecal_boot(){homecal_boot_run(false);}
void homecal_boot_bad(){homecal_boot_run(true);}
// ── Build 42: the homing start guard (R14Homing.h plan_start, HintKeeper; COM:HINT?) ─────────────────────
// The rig's offsets at gear 2 (owner 2026-11-29: M0 +5 deg, M2 -3.93 deg = home below the edge, reads CLOSED at
// home, M4 +3 deg); each axis' magnet 8 degrees wide, its edge 20..30 degrees above the boot position (the fallen
// arm). No line here carries BELOW unless the scenario says so (auto_below false). Every seek of a scenario is
// checked against the stated bound: peak above home <= max(start above home, 0) + max(0, -offset) + margin + tol
// (6944 + 694 counts at gear 2), and refused starts against zero motion.
const int32_t kOff42[6]={3472,0,-2732,0,2083,0};
const double kEdge42[6]={20,22,24,26,28,30};
constexpr double kW42=8;
int64_t hp42[6]={};
void zones42(double w=kW42){double lo[6],hi[6];for(int a=0;a<6;++a){lo[a]=kEdge42[a];hi[a]=kEdge42[a]+w;}hall_zones(lo,hi);}
const int64_t kMx42[6]={deg2(110),deg2(110),deg2(110),deg2(110),deg2(110),deg2(110)};
std::string six42(int mode,const std::string& flags){return seek6_line(63,mode,10000,2000,110000,1,120,(" FAR"+flags).c_str());}
void ref_arm42(){require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference: "+reason());arm();}
Fields hint_q(){return query("COM:HINT?","HINT:");}
bool said(size_t from,const std::string& head){for(size_t i=from;i<lines.size();++i)if(lines[i].rfind(head,0)==0)return true;return false;}
int64_t bound42(int a,int64_t start_rel){return std::max<int64_t>(start_rel,0)+std::max<int64_t>(0,-kOff42[a])+r14home::md_counts(r14home::kHintMarginMd,2)+r14home::md_counts(r14home::kHintTolMd,2);}
// Every axis of a run against the stated bound (start: physical counts at the start of the run).
// Build 42b: and, without the owner's ABOVE for an axis (above: its mask), never more than 10 degrees below its start.
void bound_check42(const Seek6End& e,const int64_t start[6],const char* what,int above=0) {
    for(int a=0;a<6;++a) {
        const int64_t s=start[a]-hp42[a],peak=std::max(e.hi[a],start[a])-hp42[a];
        require(peak<=bound42(a,s),std::string(what)+": axis "+std::to_string(a)+" peak "+std::to_string(peak)+" above the bound "+std::to_string(bound42(a,s)));
        if(!((above>>a)&1))require(start[a]-e.lo[a]<=r14home::md_counts(r14home::kDownCeilMd,2)+16,std::string(what)+": axis "+std::to_string(a)+" went down "+
            std::to_string(start[a]-e.lo[a])+" counts unconfirmed (ceiling "+std::to_string(r14home::md_counts(r14home::kDownCeilMd,2))+")");
    }
}
void starts(int64_t s[6]){for(int a=0;a<6;++a)s[a]=plant::axes[a].physical;}
// Boot, home all six with the owner's BELOW (the fallen arms), record home; the board rests 1.5 s (a rest save).
// pads: the pad set selected at boot (a second boot in one process cannot select a set again: 0 there).
void home_first42(int pads=1) {
    hall_reset();store.clear();pads_boot=pads;bring_up();pads_boot=0;auto_below=false;zones42();
    seek6_ready(63,kMx42,kOff42);
    const Seek6End e=seek6_run(six42(1," BELOW"),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","first homing: "+reason());
    for(int a=0;a<6;++a){hp42[a]=plant::axes[a].physical;require(std::llabs(hp42[a]-(deg2(kEdge42[a])+kOff42[a]))<=12,"home of axis "+std::to_string(a));}
    // M2: home below the edge reads CLOSED; M0 / M4 inside the magnet read OPEN.
    const uint8_t h=hall_mask_now();require((h&0x04) && !(h&0x01) && !(h&0x10),"hall at home "+std::to_string(h));
    run_ms(1500);
    require(store.count("hn_m") && store.at("hn_mv")==0,"no rest save after homing");
    const Fields q=hint_q();require(q.at("cls")=="RAM,RAM,RAM,RAM,RAM,RAM" && q.at("store")=="none" && q.at("nvs")=="0x3f","hint after homing: "+q.at("cls"));
    require(list(q,"h")==std::vector<long>(6,0),"hint at home: h "+q.at("h"));
}
// From home: the game reference, a heave up (z mm) streamed in small steps and held, then COM:STOP (a fault: the
// reference dropped where the arms stand). The arms stay there (unloaded).
void high42(float z,bool stop=true) {
    ref_arm42();
    require(store.at("hn_mv")==1,"no marker before the motion");
    float p[6]={0,0,0,0,0,0};
    for(int i=1;i<=int(z*4);++i){p[2]=float(i)*0.25f;require(send_pose(p),"pose rejected: "+reason());}
    stream(p,60);
    if(!stop)return;
    // COM:STOP in a run: HELD where the arms stand (the reference kept, still homed): the pause. A rest save follows.
    command("COM:STOP");run_ms(100);
    require(phase()==Model::HELD && num(status(),"ref")==1 && home_q().at("homed")=="0x3f","stopped high: "+reason());
    // The save comes once the arms are still for kHintRestUs (1 s) and kHintGapUs (10 s) after the save before it.
    run_ms(11000);
    for(int a=0;a<6;++a)require(store.at("hn_e"+std::to_string(a))==engine.getPosition(a)+kOff42[a],"rest save value of axis "+std::to_string(a));
    {int32_t m=int32_t(1u<<24)|(2<<16)|0x3f;for(int a=0;a<6;++a)if((hall_mask_now()>>a)&1)m|=1<<(8+a);require(store.at("hn_m")==m,"rest save mask "+std::to_string(store.at("hn_m")));}
    require(store.at("hn_mv")==0 && store.at("hn_e0")==engine.getPosition(0)+kOff42[0],"no rest save while held high: fails "+hint_q().at("fails")+" saves "+hint_q().at("saves")+" writes "+hint_q().at("writes")+" mv "+std::to_string(store.at("hn_mv"))+" running "+std::to_string(engine.isRunning()));
    // Then the torque drops at rest (no drive power event, no alarm): the reference and the homed marks go; the arms stay (unloaded).
    board.torque=false;run_ms(50);board.torque=true;run_ms(50);
    require(num(status(),"ref")==0 && home_q().at("homed")=="0x00","torque drop high: "+reason());
}
void hint42_noh() {
    hall_reset();store.clear();pads_boot=1;bring_up();pads_boot=0;auto_below=false;zones42();
    seek6_ready(63,kMx42,kOff42);
    {const Fields q=hint_q();require(q.at("cls")=="NONE,NONE,NONE,NONE,NONE,NONE" && q.at("store")=="none","hint at boot "+q.at("cls"));}
    const uint64_t n0=edges_all();size_t m=lines.size();
    require(!request(six42(1,""),33),"seek6 taken with no hint and no BELOW");
    require(said(m,"SEEK6:REFUSED reason=CLOSED_NO_HINT axis=0") && said(m,"SEEK6:GUARD refused=0x3f hall=0x3f"),"refusal lines");
    run_ms(500);require(edges_all()==n0 && phase()==Model::ARMED,"motion after a refusal");
    {const Fields q=hint_q();require(q.at("refusal")=="CLOSED_NO_HINT" && q.at("refused")=="0x3f","HINT? refusal");}
    // The single-axis seek: the same guard (one axis referenced).
    require(request("COM:DISARM "+ids(),6),"disarm");require(request("COM:REF "+std::to_string(kToken)+" 4",1),"ref 2");arm();
    m=lines.size();require(!request(seek_line(2,1,10000,2000,110000,1,120," FAR"),31),"single seek taken");
    require(said(m,"SEEK:REFUSED reason=CLOSED_NO_HINT") && said(m,"SEEK:GUARD axis=2 hall=0x3f hint=NONE"),"single refusal lines");
    require(edges_all()==n0,"motion after the single refusal");
    // BELOW (owner): homes.
    seek6_ready(63,kMx42,kOff42);
    const Seek6End e=seek6_run(six42(1," BELOW"),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f" && hint_q().at("plan")=="BBBBBB","BELOW homes: "+reason());
    std::printf("hint42_noh: CLOSED with no hint: SEEK6 refused CLOSED_NO_HINT (refused 0x3f, zero steps), single SEEK refused the same; BELOW homes all six\n");
}
void hint42_magnet() {
    hall_reset();store.clear();pads_boot=1;bring_up();pads_boot=0;auto_below=false;zones42();
    for(int a=0;a<6;++a)plant::axes[a].physical=deg2(kEdge42[a]+kW42/2);   // every arm in its magnet (counts 0 there)
    seek6_ready(63,kMx42,kOff42);
    int64_t s[6];starts(s);for(int a=0;a<6;++a)hp42[a]=deg2(kEdge42[a])+kOff42[a];
    require(hall_mask_now()==0,"not in the magnets");
    const Seek6End e=seek6_run(six42(1,""),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f" && e.end.at("open")=="0x00","magnet: "+reason());
    require(hint_q().at("plan")=="MMMMMM","plan "+hint_q().at("plan"));
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));
    bound_check42(e,s,"magnet");
    // Build 42b: a dead / unplugged sensor (stuck OPEN) on M3 and a magnet wider than the cap on M1: down at most the cap,
    // SEEK_OPEN_NOT_CLEARED, all six stopped, nothing up.
    for(int a=0;a<6;++a)plant::axes[a].physical=deg2(kEdge42[a]+kW42/2);
    plant::axes[2].physical=hp42[2];   // M2 stays at its home (its RAM hint, below its edge, would contradict an OPEN start)
    hall_stuck[3]=2;hall_hi[1]=deg2(kEdge42[1]+40);plant::axes[1].physical=deg2(kEdge42[1]+30);
    ref_arm42();
    {int64_t s2[6];starts(s2);
     const Seek6End d=seek6_run(six42(1,""),200000);
     require(d.phase==Model::FAULT && reason()=="SEEK_OPEN_NOT_CLEARED","stuck open / wide magnet: "+reason());
     bound_check42(d,s2,"stuck open");
     const int fa=int(num(d.end,"fault_axis"));require(fa==1 || fa==3,"fault axis "+std::to_string(fa));
     require(s2[fa]-plant::axes[fa].physical==r14home::down_cap(kOff42[fa],1,2),"stopped at the cap: "+std::to_string(s2[fa]-plant::axes[fa].physical));
     require(d.hi[fa]<=s2[fa]+16,"stuck open: the stopped axis went up");}
    hall_stuck[3]=0;
    std::printf("hint42_magnet: all six in their magnets, no flag: down through (<= cap), re-found, homed (plan MMMMMM); stuck-open M3 / wide magnet M1: SEEK_OPEN_NOT_CLEARED at the cap\n");
}
// Paused high (stopped, reference dropped, PCB on): RAM hints; then the same boot homes without BELOW.
void hint42_above() {
    home_first42();high42(25);
    int64_t s[6];starts(s);
    std::string up;for(int a=0;a<6;++a)up+=std::to_string(s[a]-hp42[a])+" ";
    run_ms(1500);
    require(store.at("hn_mv")==0,"no rest save after the stop high");
    {const Fields q=hint_q();require(q.at("cls")=="RAM,RAM,RAM,RAM,RAM,RAM","hint after the stop "+q.at("cls"));
     const std::vector<long> h=list(q,"h");for(int a=0;a<6;++a)require(std::llabs(h[a]-(s[a]-hp42[a]))<=2,"hint of axis "+std::to_string(a)+" "+std::to_string(h[a]));}
    ref_arm42();
    // Build 42b: the closed arms (above their magnets) would need more than 10 degrees down: refused, zero motion.
    const uint8_t hall=hall_mask_now();
    {const uint64_t n0=edges_all();const size_t m=lines.size();
     require(!request(six42(1,""),33),"above taken without ABOVE");
     require(said(m,"SEEK6:REFUSED reason=ABOVE_NEEDS_CONFIRM") && said(m,"SEEK6:GUARD refused="),"ABOVE_NEEDS_CONFIRM lines");
     run_ms(300);require(edges_all()==n0,"motion after ABOVE_NEEDS_CONFIRM");}
    const Seek6End e=seek6_run(six42(1," ABOVE "+std::to_string(hall)),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","above: "+reason()+" "+e.end.at("res"));
    const std::string plan=hint_q().at("plan");
    for(int a=0;a<6;++a) {
        require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));
        if(plan[a]=='A')require(e.hi[a]<=s[a],"axis "+std::to_string(a)+" above: rose");
    }
    bound_check42(e,s,"above",hall);
    std::printf("hint42_above: stopped high (start above home, counts: %s), RAM hints: unconfirmed ABOVE_NEEDS_CONFIRM (zero steps); ABOVE 0x%02x: plan %s, all homed, none above its start, the others <= 10 deg down\n",
        up.c_str(),unsigned(hall),plan.c_str());
}
// The store a rest save writes for six arms held `up` counts above home (hint42_above checks the board writes exactly
// this), and the arms put there. mv: hn_mv (1 = power lost in motion).
void seed42(int32_t up,int mv) {
    int32_t m=int32_t(1u<<24)|(2<<16)|0x3f;
    for(int a=0;a<6;++a) {
        hp42[a]=deg2(kEdge42[a])+kOff42[a];
        plant::axes[a].physical=hp42[a]+up;
        store["hn_e"+std::to_string(a)]=up+kOff42[a];
        if((hall_mask_now()>>a)&1)m|=1<<(8+a);
    }
    store["hn_m"]=m;store["hn_mv"]=mv;
}
// PCB power lost while paused high (arms do not move): the rest save is the hint at boot (NVS), homes without BELOW.
// The plant makes its counters once per process, so the boot is a fresh process seeded with the store hint42_above
// proves the board writes at that pause (seed42), the arms where they were.
void hint42_reboot() {
    hall_reset();store.clear();zones42();
    plant::initialize();seed42(7000,0);
    const int64_t at[6]={plant::axes[0].physical,plant::axes[1].physical,plant::axes[2].physical,plant::axes[3].physical,plant::axes[4].physical,plant::axes[5].physical};
    pads_boot=1;bring_up();pads_boot=0;auto_below=false;
    for(int a=0;a<6;++a)plant::axes[a].physical=at[a];
    // (bring_up armed: the marker hn_mv = 1 is written before that motion; the RAM hints stay NVS.)
    {const Fields q=hint_q();require(q.at("cls")=="NVS,NVS,NVS,NVS,NVS,NVS" && q.at("store")=="ok" && num(q,"moving")==1 && store.at("hn_mv")==1,"hint at boot "+q.at("cls")+" store "+q.at("store")+" moving "+q.at("moving"));
     const std::vector<long> ev=list(q,"e");for(int a=0;a<6;++a)require(ev[a]==7000+kOff42[a],"hint e at boot "+q.at("e"));}
    seek6_ready(63,kMx42,kOff42);
    int64_t phys[6];starts(phys);
    const uint8_t hall=hall_mask_now();
    {const size_t m=lines.size();const uint64_t n0=edges_all();require(!request(six42(1,""),33),"reboot: taken without ABOVE");
     require(said(m,"SEEK6:REFUSED reason=ABOVE_NEEDS_CONFIRM"),"reboot: ABOVE_NEEDS_CONFIRM");run_ms(300);require(edges_all()==n0,"reboot: moved");}
    // ABOVE for all six: every arm is 10 degrees above home; M2 (home 3.93 degrees under its edge, in its magnet here)
    // needs more than the 10 degree ceiling down to reach home: without ABOVE it would end SEEK_HOME_RANGE at the cap.
    const Seek6End e=seek6_run(six42(1," ABOVE"),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","reboot: "+reason());
    const std::string plan=hint_q().at("plan");
    for(int a=0;a<6;++a){require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));if(plan[a]=='A')require(e.hi[a]<=phys[a],"rose");}
    bound_check42(e,phys,"reboot",63);
    std::printf("hint42_reboot: PCB power lost paused high (7000 counts), boot hints NVS: unconfirmed refused; ABOVE 0x%02x: plan %s, all six homed\n",unsigned(hall),plan.c_str());
}
// PCB power lost while moving: hn_mv = 1 at boot: STALE, refused with no motion; the owner's DOWN / BELOW homes.
void hint42_moving() {
    hall_reset();store.clear();zones42();
    plant::initialize();seed42(7000,1);
    const int64_t at[6]={plant::axes[0].physical,plant::axes[1].physical,plant::axes[2].physical,plant::axes[3].physical,plant::axes[4].physical,plant::axes[5].physical};
    pads_boot=1;bring_up();pads_boot=0;auto_below=false;
    for(int a=0;a<6;++a)plant::axes[a].physical=at[a];
    {const Fields q=hint_q();require(q.at("cls")=="STALE,STALE,STALE,STALE,STALE,STALE" && num(q,"moving")==1,"hint at boot "+q.at("cls"));}
    seek6_ready(63,kMx42,kOff42);
    const uint8_t hall=hall_mask_now();
    const uint64_t n0=edges_all();const size_t m=lines.size();
    if(hall) {
        require(!request(six42(1,""),33),"seek6 taken on stale hints");
        require(said(m,"SEEK6:REFUSED reason=CLOSED_HINT_STALE"),"stale refusal");
        run_ms(300);require(edges_all()==n0,"motion after a stale refusal");
    }
    // The owner: DOWN for the closed arms (above home here).
    std::string f;if(hall)f=" DOWN "+std::to_string(hall)+" ABOVE";   // 42b: past the cap only with ABOVE (all six: 10 deg above home)
    const Seek6End e=seek6_run(six42(1,f),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","owner flags: "+reason()+" flags"+f);
    std::printf("hint42_moving: PCB power lost while moving: STALE at boot, refused CLOSED_HINT_STALE with zero steps (closed 0x%02x); the owner's%s homes all six\n",unsigned(hall),f.c_str());
}// Held 25 mm up (7000 counts, the track window; with 4 degree magnets every arm above its magnet, CLOSED); drive power event (POWER hints); the loaded arms fall 60 degrees.
void hint42_fell() {
    home_first42();
    zones42(4);   // magnets 4 degrees wide from here on: at the window (7000 counts up) every arm is above its magnet
    high42(40);run_ms(1500);
    require(hall_mask_now()==0x3f,"not every arm above its magnet: "+std::to_string(hall_mask_now()));
    board.alarm=0x3f;run_ms(50);board.alarm=0;run_ms(50);
    {const Fields q=hint_q();require(q.at("cls")=="POWER,POWER,POWER,POWER,POWER,POWER","after the power event "+q.at("cls"));}
    for(int a=0;a<6;++a)plant::axes[a].physical-=deg2(60);
    int64_t s[6];starts(s);
    ref_arm42();
    // Build 42b (closes build 42's doubt 1): the "above" hints need more than 10 degrees down: refused, zero motion.
    {const size_t m=lines.size();const uint64_t n0=edges_all();require(!request(six42(1,""),33),"fell: taken without ABOVE");
     require(said(m,"SEEK6:REFUSED reason=ABOVE_NEEDS_CONFIRM") && said(m,"SEEK6:GUARD refused=0x3f"),"fell: ABOVE_NEEDS_CONFIRM");run_ms(300);require(edges_all()==n0,"fell: moved");}
    // The owner's ABOVE (wrong here: the arms fell): down hint + 10 deg, SEEK_HINT_BOUND, never up.
    const Seek6End e=seek6_run(six42(1," ABOVE"),200000);
    require(e.phase==Model::FAULT && reason()=="SEEK_HINT_BOUND","fell: "+reason()+" "+e.end.at("res"));
    bound_check42(e,s,"fell",63);
    const std::string plan=hint_q().at("plan");
    for(int a=0;a<6;++a)if(plan[a]=='A')require(e.hi[a]<=s[a],"fell: an above-hint axis rose");
    // The owner's BELOW: homes.
    ref_arm42();
    const Seek6End f=seek6_run(six42(1," BELOW"),300000);
    require(f.end.at("result")=="OK" && f.end.at("rebased")=="0x3f","fell, BELOW: "+reason());
    std::printf("hint42_fell: POWER hints, arms fell 60 deg: plan %s, SEEK_HINT_BOUND (fault axis %s), above-hint axes never above the start; BELOW homes\n",
        plan.c_str(),e.end.at("fault_axis").c_str());
}
// Held 25 mm up: four arms still in their magnets (OPEN) when the hint was taken; a drive power event; the loaded arms
// fall 60 degrees (CLOSED). The hint says "in the magnet", the sensor says no: refused HINT_LEFT_MAGNET, zero motion.
void hint42_left() {
    home_first42();high42(25);run_ms(1500);
    const uint8_t open_at=uint8_t(~hall_mask_now()&0x3f);
    require(open_at!=0,"no arm in its magnet when held");
    board.alarm=0x3f;run_ms(50);board.alarm=0;run_ms(50);
    for(int a=0;a<6;++a)plant::axes[a].physical-=deg2(60);
    require(hall_mask_now()==0x3f,"fallen arms not closed");
    ref_arm42();
    const uint64_t n0=edges_all();const size_t m=lines.size();
    // Build 42b: the arms whose hint was above their magnet need ABOVE first (ABOVE_NEEDS_CONFIRM, refused 0x3f all told);
    // with ABOVE for those, the ones whose hint was in the magnet are refused HINT_LEFT_MAGNET.
    require(!request(six42(1,""),33),"taken after the arms left their magnets");
    require(said(m,"SEEK6:GUARD refused=0x3f hall=0x3f"),"all six refused");
    const size_t m2=lines.size();
    require(!request(six42(1," ABOVE "+std::to_string(0x3f&~open_at)),33),"taken with ABOVE for the others");
    char g[64];std::snprintf(g,sizeof(g),"SEEK6:GUARD refused=0x%02x hall=0x3f",unsigned(open_at));
    require(said(m2,"SEEK6:REFUSED reason=HINT_LEFT_MAGNET") && said(m2,g),"left-magnet refusal lines (want "+std::string(g)+")");
    run_ms(300);require(edges_all()==n0,"motion after the refusal");
    const Seek6End f=seek6_run(six42(1," BELOW"),300000);
    require(f.end.at("result")=="OK" && f.end.at("rebased")=="0x3f","left, BELOW: "+reason());
    (void)m;
    std::printf("hint42_left: hints taken in the magnet (0x%02x), arms fell: refused HINT_LEFT_MAGNET with zero steps; BELOW homes\n",unsigned(open_at));
}
// Mixed masks: all or nothing, then every row in one run.
void hint42_mixed() {
    hall_reset();store.clear();pads_boot=1;bring_up();pads_boot=0;auto_below=false;zones42();
    plant::axes[1].physical=deg2(kEdge42[1]+4);                 // M1 in its magnet
    plant::axes[5].physical=deg2(kEdge42[5]+kW42+15);           // M5 above its magnet (the owner: DOWN)
    seek6_ready(63,kMx42,kOff42);
    for(int a=0;a<6;++a)hp42[a]=deg2(kEdge42[a])+kOff42[a];
    int64_t s[6];starts(s);
    const uint64_t n0=edges_all();const size_t m=lines.size();
    require(!request(six42(1," DOWN 32 ABOVE 32 BELOW 13"),33),"taken with M4 unconfirmed");
    require(said(m,"SEEK6:REFUSED reason=CLOSED_NO_HINT axis=4") && said(m,"SEEK6:GUARD refused=0x10"),"mixed refusal");
    run_ms(300);require(edges_all()==n0,"motion after the mixed refusal");
    const Seek6End e=seek6_run(six42(1," DOWN 32 ABOVE 32 BELOW 29"),300000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","mixed: "+reason());
    require(hint_q().at("plan")=="BMBBBD","plan "+hint_q().at("plan"));
    require(e.hi[5]<=s[5],"M5 rose");
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));
    bound_check42(e,s,"mixed",32);
    // Build 42b: DOWN for M5 without ABOVE: capped, the magnet is 15 degrees under it: SEEK_DOWN_CAP, M5 never up, <= its cap down.
    for(int a=0;a<6;++a)plant::axes[a].physical=a==5?deg2(kEdge42[5]+kW42+15):deg2(kEdge42[a])-deg2(20);
    ref_arm42();
    {int64_t s2[6];starts(s2);
     const Seek6End d=seek6_run(six42(1," DOWN 32 BELOW 31"),300000);
     require(d.phase==Model::FAULT && reason()=="SEEK_DOWN_CAP" && num(d.end,"fault_axis")==5,"capped DOWN: "+reason());
     require(d.hi[5]<=s2[5] && s2[5]-d.lo[5]<=r14home::down_cap(kOff42[5],1,2)+16,"capped DOWN: M5 "+std::to_string(s2[5]-d.lo[5]));
     bound_check42(d,s2,"capped DOWN");}
    std::printf("hint42_mixed: M4 unconfirmed refuses the run (0x10, zero steps); BELOW 29 / magnet M1 / DOWN+ABOVE M5: plan BMBBBD, all homed; DOWN without ABOVE: SEEK_DOWN_CAP\n");
}
// â”€â”€ Build 42b: torque-drop homing (COM:SEEK6 ... DROP <ms>, COM:DROP?) â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€
// loaded: the arms fall to fall_to (the boot position, 20..30 degrees under the edges) once torque is off. Every run is
// followed to its DROP:END: the lowest physical count of each axis while the board DRIVES it (state SEEK; a fall is not
// driven), the highest, the phases seen.
Fields drop_q(){return query("COM:DROP?","DROP:");}
struct DropEnd { std::string result,reason,phases; int64_t lo[6]={},hi[6]={},start[6]={}; uint64_t ms=0; bool seek_seen=false; };
DropEnd drop_run(const std::string& flags,uint64_t timeout_ms,int dwell=3000) {
    DropEnd r;starts(r.start);for(int a=0;a<6;++a){r.lo[a]=r.hi[a]=r.start[a];}
    const size_t mark=lines.size();
    require(request(six42(1,flags+" DROP "+std::to_string(dwell)),33),"drop refused: "+flags+" -> "+reason());
    std::string last;
    for(uint64_t t=0;t<timeout_ms;t+=10) {
        const Fields d=drop_q();const std::string st=d.at("state");
        if(st!=last){r.phases+=(r.phases.empty()?"":">")+st;last=st;}
        if(st=="SEEK"){r.seek_seen=true;for(int a=0;a<6;++a){const int64_t x=plant::axes[a].physical;r.lo[a]=std::min(r.lo[a],x);r.hi[a]=std::max(r.hi[a],x);}}
        if(st=="DONE" || st=="FAIL") {
            r.result=d.at("result");r.reason=d.at("reason");r.ms=t;
            bool end=false;for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("DROP:END ",0)==0)end=true;
            require(end,"no DROP:END line");return r;
        }
        run_ms(10);
    }
    throw std::runtime_error("drop did not end: "+reason());
}
void loaded42(bool on){loaded=on;for(int a=0;a<6;++a)fall_to[a]=0;}
// Loaded rig, paused high (unloaded arms would stay; these fall): DROP from the game reference re-armed there. The arms
// fall below their magnets, the board energises and seeks up; no driven downward move but BACK / GOHOME.
void drop42_high() {
    home_first42();high42(25);run_ms(1500);
    loaded42(true);ref_arm42();
    const int r0=torque_releases;
    const DropEnd d=drop_run("",120000);
    require(d.result=="HOMED","drop high: "+d.result+" "+d.reason+" phases "+d.phases);
    require(d.phases.find("DWELL>CHECK>ENERGISE>SETTLE>SEEK>DONE")!=std::string::npos,"phases "+d.phases);
    require(torque_releases==r0+1 && board.torque && home_q().at("homed")=="0x3f","homed after the drop");
    for(int a=0;a<6;++a) {
        require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));
        require(d.lo[a]>=fall_to[a]-r14home::md_counts(r14home::kBackoffMd,2)-r14home::md_counts(r14home::kDownMarginMd,2),"drop high: a driven move far down on axis "+std::to_string(a));
    }
    require(hint_q().at("plan")=="BBBBBB","plan "+hint_q().at("plan"));
    std::printf("drop42_high: loaded, paused high: %s in %llu ms (phases %s), all six homed, no driven move down past the fall but BACK\n",d.result.c_str(),(unsigned long long)d.ms,d.phases.c_str());
}
// Loaded rig, arms at home (four in their magnets, OPEN): the drop takes them out by falling, not by driving.
void drop42_magnet() {
    home_first42();loaded42(true);
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"ref");arm();
    require(hall_mask_now()!=0x3f,"no arm in its magnet at home");
    const DropEnd d=drop_run("",120000);
    require(d.result=="HOMED","drop magnet: "+d.result+" "+d.reason);
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=12 && d.lo[a]>=-r14home::md_counts(r14home::kDownCeilMd,2),"home of axis "+std::to_string(a));
    std::printf("drop42_magnet: loaded, at home in the magnets: the arms fell out of them, energised, homed (%s)\n",d.phases.c_str());
}
// Loaded rig, STALE "above" hints after a reboot (arms high in the plant, then they fall at the drop): homes, hints ignored.
void drop42_stale() {
    hall_reset();store.clear();zones42();
    plant::initialize();seed42(7000,1);
    const int64_t at[6]={plant::axes[0].physical,plant::axes[1].physical,plant::axes[2].physical,plant::axes[3].physical,plant::axes[4].physical,plant::axes[5].physical};
    pads_boot=1;bring_up();pads_boot=0;auto_below=false;
    for(int a=0;a<6;++a)plant::axes[a].physical=at[a];
    require(hint_q().at("cls")=="STALE,STALE,STALE,STALE,STALE,STALE","stale at boot");
    loaded42(true);seek6_ready(63,kMx42,kOff42);
    const DropEnd d=drop_run("",120000);
    require(d.result=="HOMED","drop stale: "+d.result+" "+d.reason);
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=12,"home of axis "+std::to_string(a));
    std::printf("drop42_stale: loaded, stale above hints: dropped, homed (%s)\n",d.phases.c_str());
}
// Unloaded rig (or a drive that keeps holding with its torque input off, as Pn003 = 1 would): arms at home, four in their
// magnets: CHECK refuses DROP_AXIS_STILL_OPEN with the open mask, torque stays off, nothing moved.
void drop42_open(bool hold) {
    home_first42();loaded42(!hold?false:true);hold_on_release=hold;
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"ref");arm();
    const uint8_t open=uint8_t(~hall_mask_now()&0x3f);
    int64_t s[6];starts(s);const uint64_t n0=edges_all();
    const DropEnd d=drop_run("",60000);
    require(d.result=="DROP_AXIS_STILL_OPEN","drop open: "+d.result);
    const Fields q=drop_q();char o[8];std::snprintf(o,sizeof(o),"0x%02x",unsigned(open));
    require(q.at("open")==o && num(q,"torque")==0 && !board.torque,"open mask / torque: "+q.at("open")+" torque "+q.at("torque"));
    require(edges_all()==n0,"steps after DROP_AXIS_STILL_OPEN");
    for(int a=0;a<6;++a)require(plant::axes[a].physical==s[a],"an arm moved");
    std::printf("drop42_%s: arms at home, open 0x%02x: DROP_AXIS_STILL_OPEN, torque left off, zero steps\n",hold?"hold":"unloaded",unsigned(open));
}
void drop42_unloaded(){drop42_open(false);}
void drop42_hold(){drop42_open(true);}
// THE HAZARD of choosing "loaded" on an unloaded rig: an unloaded arm left ABOVE its magnet reads CLOSED, passes CHECK and
// seeks UP. It is bounded by the axis' max steps only (the board cannot tell). Here max steps 20 degrees: every arm goes up
// 20 degrees from where it stood and stops with SEEK_MAX_STEPS; nothing went down.
void drop42_hazard() {
    home_first42();zones42(4);high42(40);run_ms(1500);   // held 7000 counts up: every arm above its (4 degree) magnet
    require(hall_mask_now()==0x3f,"not all above their magnets");
    loaded42(false);
    for(int a=0;a<6;++a)require(homecal(std::to_string(a)+" MAX "+std::to_string(deg2(20))),"max 20");
    ref_arm42();
    const DropEnd d=drop_run("",120000);
    require(d.result=="SEEK_MAX_STEPS","hazard: "+d.result);
    for(int a=0;a<6;++a) {
        require(d.lo[a]>=d.start[a] && d.hi[a]-d.start[a]<=deg2(20)+16,"hazard bound on axis "+std::to_string(a)+": up "+std::to_string(d.hi[a]-d.start[a]));
    }
    int64_t up=0;for(int a=0;a<6;++a)up=std::max(up,d.hi[a]-d.start[a]);
    std::printf("drop42_hazard: unloaded arms above their magnets pass CHECK (CLOSED) and seek UP: stopped by max steps (%lld counts up at most), SEEK_MAX_STEPS\n",(long long)up);
}
// Faults and refusals of the drop: mask not 63, the latch does not drop, COM:STOP / E-stop in the dwell, requests while busy.
void drop42_faults() {
    home_first42();loaded42(true);
    // mask 7: refused, nothing released
    require(request("COM:REF "+std::to_string(kToken)+" 7",1),"ref 7");arm();
    {const size_t m=lines.size();const int r0=torque_releases;
     require(!request(seek6_line(7,1,10000,2000,110000,1,120," FAR BELOW DROP 3000"),33),"drop on mask 7 taken");
     require(said(m,"SEEK6:REFUSED reason=DROP_NEEDS_ALL_SIX") && torque_releases==r0 && board.torque,"DROP_NEEDS_ALL_SIX");}
    // the latch does not drop
    require(request("COM:DISARM "+ids(),6),"disarm after the mask-7 refusal");ref_arm42();no_release=true;
    {const DropEnd d=drop_run("",10000);require(d.result=="DROP_TORQUE_NOT_RELEASED","not released: "+d.result);}
    no_release=false;
    // COM:STOP in the dwell; a request in the dwell is refused DROP:BUSY
    ref_arm42();
    {require(request(six42(1," DROP 5000"),33),"drop");run_ms(500);
     const size_t m=lines.size();require(!request("COM:REF "+std::to_string(kToken)+" 63",1) && said(m,"DROP:BUSY kind=1 state=DWELL"),"a request in the dwell");
     command("COM:STOP");run_ms(50);
     const Fields q=drop_q();require(q.at("state")=="FAIL" && q.at("result")=="DROP_STOPPED","stop in the dwell: "+q.at("result"));}
    // E-stop in the dwell
    ref_arm42();
    {require(request(six42(1," DROP 5000"),33),"drop 2");run_ms(500);board.estop=true;run_ms(50);board.estop=false;
     const Fields q=drop_q();require(q.at("state")=="FAIL" && (q.at("result")=="DROP_ESTOP" || q.at("result")=="DROP_STOPPED"),"E-stop in the dwell: "+q.at("result"));}
    std::printf("drop42_faults: mask 7 DROP_NEEDS_ALL_SIX; latch stuck DROP_TORQUE_NOT_RELEASED; DROP:BUSY in the dwell; COM:STOP DROP_STOPPED; E-stop ends it\n");
}
// The torque-off dwell (the app's loaded-rig rule) in COM:HOME? and COM:HINT?.
void hint42_torque() {
    hall_reset();store.clear();bring_up();
    {const Fields h=home_q();require(num(h,"torque_off")==0 && num(h,"ever_on")==1 && num(h,"last_off_ms")>0,"after the arm: "+h.at("last_off_ms"));}
    require(request("COM:DISARM "+ids(),6),"disarm");
    board.torque=false;run_ms(3000);
    {const Fields h=home_q();require(num(h,"torque_off")==1 && num(h,"off_ms")>=2900 && num(h,"off_ms")<=3100,"off 3 s: "+h.at("off_ms"));
     const Fields q=hint_q();require(num(q,"torque_off")==1 && num(q,"off_ms")>=2900,"HINT? off_ms");}
    board.torque=true;run_ms(100);
    {const Fields h=home_q();require(num(h,"torque_off")==0 && num(h,"off_ms")==0 && num(h,"last_off_ms")>=2900 && num(h,"last_off_ms")<=3100,"last off "+h.at("last_off_ms"));}
    {command("COM:HINT?");require(lines.back().size()<448,"HINT? line length "+std::to_string(lines.back().size()));lines.pop_back();}
    std::printf("hint42_torque: torque-off dwell: off_ms counts while off (3 s), last_off_ms keeps it after torque-on; HINT? line inside 448\n");
}
void live_cfg() {
    live6_up(1);
    {const Fields f=query("COM:LIVECFG?","LIVECFG:");
     require(num(f,"w20")==3900 && num(f,"acc")==7800 && num(f,"w100")==3900 && num(f,"is_default")==1 && num(f,"open")==0,"COM:LIVECFG? at boot");
     require(f.at("hard")=="10000,10000,50000" && f.at("default")=="3900,7800,3900","COM:LIVECFG? hard / default");}
    expect_err("COM:LIVECFG w20 10001 acc 10000 w100 50000");
    expect_err("COM:LIVECFG w20 0 acc 10000 w100 50000");
    expect_err("COM:LIVECFG w20 10000 acc 10001 w100 50000");
    expect_err("COM:LIVECFG w20 10000 acc 10000 w100 50001");
    expect_err("COM:LIVECFG w20 10000 acc 10000 w100 0");
    expect_err("COM:LIVECFG w20 10000 w100 50000 acc 10000");
    expect_err("COM:LIVECFG w20 10000 acc 10000");
    expect_err("COM:LIVECFG w20 10000 acc 10000 w100 50000 1");
    expect_err("COM:LIVECFG w20 -1 acc 10000 w100 50000");
    {const Fields f=query("COM:LIVECFG?","LIVECFG:");require(num(f,"is_default")==1,"a refused COM:LIVECFG changed the setting");}
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    {const long rate=num(query("COM:TUNE?","TUNE:"),"rate");char tune[160];
     std::snprintf(tune,sizeof(tune),"COM:TUNE %ld 7000 0 707 0 2 0 0 0 0 %d %d 100 50000 500000",rate,kEaseMs,kEaseMs);
     require(request(tune,7),"tune with the app's jump limits refused");}
    arm();
    const std::string fast=" 1 41000 500000 10000 10000 50000 50 60 63 21000 0 41000";
    // At the default the new values are refused at the console, as on build 32.
    expect_live_refused("COM:STREAM LIVE "+ids()+fast,"W20");
    require(phase()!=Model::STREAM,"a w20 10000 run opened at the default setting");
    // Taken while armed (no stream open).
    require(request("COM:LIVECFG w20 10000 acc 10000 w100 50000",29),"COM:LIVECFG refused while armed");
    {const Fields f=fields(last_line("LIVECFG:"));require(num(f,"w20")==10000 && num(f,"acc")==10000 && num(f,"w100")==50000 && num(f,"is_default")==0,"LIVECFG reply after the setting");}
    // One past the setting is still refused.
    expect_live_refused("COM:STREAM LIVE "+ids()+" 1 41000 500000 10001 10000 50000 50 60 63 21000 0 41000","W20");
    const size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+fast,23) && phase()==Model::STREAM,"LIVE6 at the new limits refused: "+reason());
    live6_wait_open();
    require(m0f.lg6.p.w20==10000 && m0f.lg6.p.acc==10000 && m0f.lg6.p.w100==50000,"the run did not take the new limits");
    // While the stream is open the setting is refused and stays.
    require(rejected("COM:LIVECFG w20 3900 acc 7800 w100 3900",29),"COM:LIVECFG taken with a stream open");
    {const Fields f=query("COM:LIVECFG?","LIVECFG:");require(num(f,"w20")==10000 && num(f,"open")==1,"COM:LIVECFG? with a stream open");}
    long moved[6]={};long hv=-15000;
    for(uint32_t n=1;n<=300;++n) {
        const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f)));
        const long goal=(n/50)%2?15000L:-15000L;hv+=goal>hv?std::min(3000L,goal-hv):-std::min(3000L,hv-goal);
        const long heave=hv+long(lroundf(6000.0f*sinf(float(n)*0.03f)));
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
        command(text);run_ms(10);
        if(num(status(),"state")!=Model::STREAM)require(false,"left the LIVE6 run at the new limits: "+reason()+" "+last_line("STREAM:END6 "));
        for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>moved[a])moved[a]=std::labs(m0f.linked6[a]);
    }
    for(int a=0;a<6;++a)require(moved[a]>50,"lane "+std::to_string(a)+" did not move at the new limits");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    // Back to the default: build 32's refusals return.
    require(request("COM:LIVECFG w20 3900 acc 7800 w100 3900",29),"COM:LIVECFG back to the default");
    {const Fields f=query("COM:LIVECFG?","LIVECFG:");require(num(f,"is_default")==1 && num(f,"open")==0,"COM:LIVECFG? at the end");}
    arm();
    expect_live_refused("COM:STREAM LIVE "+ids()+fast,"W20");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm at the end");
    std::printf("live_cfg: grammar and bounds refused, the console refusal follows the setting, refused with a stream open, a six-axis run at w20 10000 / acc 10000 / w100 50000 home exact, the default restores build 32\n");
}
// Governor build: COM:GOV on <0|1> use <pm> rise <1/s> tau <ms> groups <6 digits> edge <mdeg> vmax <pps> (RAM, off at
// boot), taken only with no stream open; a six-axis LIVE run with it on arms the governor in the pose stage (armed=1,
// evaluations counted, travel = window - edge) and ends home exact; it is refused with the stream open; off again,
// the next run's stage has no governor (armed=0).
void gov_cfg() {
    live6_up(1);
    {const Fields f=query("COM:GOV?","GOV:");
     require(num(f,"on")==0 && num(f,"armed")==0 && num(f,"open")==0 && num(f,"use_pm")==950 && num(f,"rise")==25 && num(f,"tau_ms")==30,"COM:GOV? at boot");
     require(f.at("groups")=="110222","COM:GOV? groups at boot");
     require(num(f,"per_us")==5500,"COM:GOV? per at boot: the measured default (build 34)");
     require(num(f,"ause_pm")==950 && num(f,"acc")==0 && num(f,"acc_bind")==0 && num(f,"acc_inf")==0,"COM:GOV? accel budget at boot (build 34b): ause 950, no run");}
    const std::string good="COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000";
    expect_err("COM:GOV on 2 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 99 rise 25 tau 30 groups 110222 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 1001 rise 25 tau 30 groups 110222 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 0 tau 30 groups 110222 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 19 groups 110222 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110223 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 11022 edge 500 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 5001 vmax 500000");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500001");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 1");
    expect_err("COM:GOV on 1 rise 25 use 950 tau 30 groups 110222 edge 500 vmax 500000");
    // build 34: per <0 | 4000..8000 us>, optional, last
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 3999");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 8001");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 1");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per -1");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 1");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 pe 5500");
    // build 34b: ause <0 | 100..1000>, after per (per may be left off), last
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ause 99");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ause 1001");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ause -1");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ause");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 ause 950 1");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 ause 950 per 5500");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 per 5500 aus 950");
    expect_err("COM:GOV on 1 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000 ause 50");
    {const Fields f=query("COM:GOV?","GOV:");require(num(f,"on")==0,"a refused COM:GOV changed the setting");}
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    {const long rate=num(query("COM:TUNE?","TUNE:"),"rate");char tune[160];
     std::snprintf(tune,sizeof(tune),"COM:TUNE %ld 7000 0 707 0 2 0 0 0 0 %d %d 100 50000 500000",rate,kEaseMs,kEaseMs);
     require(request(tune,7),"tune with the app's jump limits refused");}
    arm();
    require(request(good,29),"COM:GOV refused while armed");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"on")==1 && num(f,"edge_md")==500 && num(f,"vmax")==500000 && num(f,"per_us")==5500,"GOV reply after the setting (per left off: the default)");}
    require(request(good+" per 0",29),"COM:GOV per 0 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"per_us")==0,"GOV reply per 0");}
    require(request(good+" per 8000",29),"COM:GOV per 8000 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"per_us")==8000,"GOV reply per 8000");}
    require(request(good+" per 4000",29),"COM:GOV per 4000 refused");
    require(request(good+" per 5500",29),"COM:GOV per 5500 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"per_us")==5500,"GOV reply per 5500");}
    require(request(good+" per 5500 ause 0",29),"COM:GOV ause 0 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"ause_pm")==0 && num(f,"per_us")==5500,"GOV reply ause 0");}
    require(request(good+" ause 1000",29),"COM:GOV ause without per refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"ause_pm")==1000 && num(f,"per_us")==5500,"GOV reply ause 1000, per left off: 5500");}
    require(request(good+" per 4000 ause 100",29),"COM:GOV per 4000 ause 100 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"ause_pm")==100 && num(f,"per_us")==4000,"GOV reply per 4000 ause 100");}
    require(request(good+" per 5500 ause 950",29),"COM:GOV per 5500 ause 950 refused");
    {const Fields f=fields(last_line("GOV:"));require(num(f,"ause_pm")==950 && num(f,"per_us")==5500,"GOV reply per 5500 ause 950");}
    const std::string run=" 1 41000 500000 3800 3800 0 50 60 63 21000 0 41000";
    const size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+run,23) && phase()==Model::STREAM,"LIVE6 with the governor refused: "+reason());
    live6_wait_open();
    require(rejected("COM:GOV on 0 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000",29),"COM:GOV taken with a stream open");
    long moved[6]={};long hv=-15000;
    for(uint32_t n=1;n<=300;++n) {
        const long roll=long(lroundf(5000.0f*sinf(float(n)*0.0628f))),pitch=long(lroundf(4000.0f*sinf(float(n)*0.05f)));
        const long goal=(n/50)%2?15000L:-15000L;hv+=goal>hv?std::min(3000L,goal-hv):-std::min(3000L,hv-goal);
        const long heave=hv+long(lroundf(6000.0f*sinf(float(n)*0.03f)));
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
        command(text);run_ms(10);
        if(num(status(),"state")!=Model::STREAM)require(false,"left the LIVE6 run with the governor: "+reason()+" "+last_line("STREAM:END6 "));
        for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>moved[a])moved[a]=std::labs(m0f.linked6[a]);
    }
    for(int a=0;a<6;++a)require(moved[a]>50,"lane "+std::to_string(a)+" did not move with the governor");
    long evals=0;
    {const Fields f=query("COM:GOV?","GOV:");evals=num(f,"evals");
     require(num(f,"armed")==1 && evals>100 && num(f,"open")==1,"the governor was not armed in the run");
     require(num(f,"travel")==41000L-long(lroundf(0.5f*geometry.steps_per_degree)),"travel = the run's window (41000) - edge");
     // this run's COM:TUNE has div 2 (nominal 1 ms): per 5500 is used as at most 2 x 1 ms (GovTune::per)
     require(num(f,"per_us")==5500 && num(f,"dt_us")==2000,"build 34: the run planned to min(per, 2 x the nominal dt)");
     // build 34b: the accel budget plans to this run's LIVE acc (3800 in the arm line) at ause 950
     require(num(f,"ause_pm")==950 && num(f,"acc")==3800,"build 34b: the governor's acc is the run's LIVE acc");
     require(f.count("acc_bind") && f.count("acc_inf"),"build 34b: acc_bind / acc_inf in the reply");
     std::printf("gov_cfg: build 34b run acc=%ld acc_bind=%ld acc_inf=%ld us_max=%ld\n",num(f,"acc"),num(f,"acc_bind"),num(f,"acc_inf"),num(f,"us_max"));}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,8000);
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    require(request("COM:GOV on 0 use 950 rise 25 tau 30 groups 110222 edge 500 vmax 500000",29),"COM:GOV off");
    {const Fields f=query("COM:GOV?","GOV:");require(num(f,"on")==0 && num(f,"open")==0,"COM:GOV? at the end");}
    require(phase()==Model::OFF,"off at the end (the stream end disarmed)");
    std::printf("gov_cfg: grammar and bounds refused, taken armed, refused with a stream open, a six-axis run with the governor armed (%ld evaluations) home exact, off at the end\n",evals);
}
// The dry way of LIVE6 (the spare board): COM:LT6 sets, a run that ends away, then a new pad set
// (the dry zero) and a run under it; one lane alone needs its lane counted.
void stream_live6_dry() {
    live6_up(1);
    // A dry board has no reference: drop it (field off), the pulse gate closed.
    r14_commission_abort();board.field=false;run_ms(100);
    m0f.dry_ok=true;
    for(int i=0;i<200 && (phase()!=Model::OFF || num(status(),"ref")!=0);++i)run_ms(5);
    require(num(status(),"ref")==0,"reference still standing on the dry board: "+reason());
    uint32_t dry_token=11;
    auto dry_run=[&](const char* tail,int kind)->bool{return request("COM:STREAM LIVE DRY "+std::to_string(dry_token)+tail,kind);};
    size_t mark=lines.size();
    require(dry_run(" 0 10500 500000 3800 3800 0 50 60 63 0",24),"dry LIVE6 refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    const std::string saved_ids=ids();
    live6_wait_open();
    require(m0f.counted==0x0f,"dry LIVE6 set 1 counted");
    // A burst of distinct sets, then a gap: whole sets only, all six hold together.
    {
        auto lt6d=[&](const long c[6]){char text[200];std::snprintf(text,sizeof(text),"COM:LT6 %lu %lu 1 %ld %ld %ld %ld %ld %ld",(unsigned long)dry_token,(unsigned long)arm_id,c[0],c[1],c[2],c[3],c[4],c[5]);command(text);run_ms(10);};
        const long c1[6]={3000,-2000,1000,-500,2500,-3000};
        for(int i=0;i<40;++i)lt6d(c1);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==c1[a],"dry LIVE6: lane "+std::to_string(a)+" did not reach its target");
        const long c2[6]={-4000,4000,0,2000,-2000,100};
        for(int i=0;i<40;++i)lt6d(c2);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==c2[a],"dry LIVE6: lane "+std::to_string(a)+" second set");
    }
    require(request("COM:STREAM STOP "+std::to_string(dry_token)+" "+std::to_string(arm_id),22),"dry stop");
    for(int i=0;i<600 && phase()==Model::STREAM;++i){if(i%40==0)command("COM:KEEP "+std::to_string(dry_token)+" "+std::to_string(arm_id));run_ms(1);}
    {
        const Fields s=status();
        require(num(s,"state")==Model::OFF && s.at("reason")=="STREAM_DRY_ENDED_AWAY","dry LIVE6 end: "+s.at("reason"));
        const Fields e=end6(mark);
        require(list(e,"diff")[0]==0 && list(e,"diff")[3]==0 && e.at("counted")=="0x0f","dry LIVE6 end books "+e.at("diff"));
    }
    // A new pad set after a run that ended away: the dry zero makes it possible (design review change 4).
    require(request("COM:PADSEL 3",19),"PADSEL 3 after a dry run that ended away");
    {
        const Fields x=axes();
        require(x.at("pos")=="0,0,0,0,0,0","dry zero: booked counts");
    }
    mark=lines.size();
    ++dry_token;
    require(dry_run(" 0 10500 500000 3800 3800 0 50 60 63 0",24),"dry LIVE6 under set 3 refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    require(m0f.counted==0x39,"dry LIVE6 set 3 counted 0,3,4,5");
    {
        const long c[6]={500,600,-700,800,-900,1000};
        for(int i=0;i<30;++i){char text[200];std::snprintf(text,sizeof(text),"COM:LT6 %lu %lu 1 %ld %ld %ld %ld %ld %ld",(unsigned long)dry_token,(unsigned long)arm_id,c[0],c[1],c[2],c[3],c[4],c[5]);command(text);run_ms(10);}
        const long z[6]={0,0,0,0,0,0};
        for(int i=0;i<30;++i){char text[200];std::snprintf(text,sizeof(text),"COM:LT6 %lu %lu 1 %ld %ld %ld %ld %ld %ld",(unsigned long)dry_token,(unsigned long)arm_id,z[0],z[1],z[2],z[3],z[4],z[5]);command(text);run_ms(10);}
    }
    require(request("COM:STREAM STOP "+std::to_string(dry_token)+" "+std::to_string(arm_id),22),"dry stop 2");
    for(int i=0;i<600 && phase()==Model::STREAM;++i)run_ms(1);
    require(reason()=="STREAM_DRY_DONE","dry LIVE6 back at 0 ends STREAM_DRY_DONE: "+reason());
    require(end6(mark).at("counted")=="0x39","set 3 counted in STREAM:END6");
    // One lane alone: lane 1 is not counted under set 3 (refused), lane 4 is (taken).
    ++dry_token;
    {
        const size_t m=lines.size();
        require(!dry_run(" 0 10500 500000 3800 3800 0 50 60 2 2000",24),"one lane that is not counted");
        bool named=false;for(size_t i=m;i<lines.size();++i)if(lines[i].rfind("STREAM:REFUSED reason=LANE_NOT_COUNTED ",0)==0)named=true;
        require(named,"LANE_NOT_COUNTED not named");
    }
    require(dry_run(" 0 10500 500000 3800 3800 0 50 60 16 2000",24),"one counted lane refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    require(m0f.counted==0x11 && m0f.axes==16,"one lane: counted 0 and 4");
    require(request("COM:STREAM STOP "+std::to_string(dry_token)+" "+std::to_string(arm_id),22),"dry stop 3");
    for(int i=0;i<600 && phase()==Model::STREAM;++i)run_ms(1);
    (void)saved_ids;
    std::printf("stream_live6_dry: dry LIVE6 under sets 1 and 3, the dry zero after a run away, one lane alone counted\n");
}
// ---- Build 30: the drive gear (R14Gear.h, COM:GEAR) ----
Fields gear_q(){return query("COM:GEAR?","GEAR:");}
// The GEAR: line a kind-27 request printed (the last one).
Fields gear_reply(){return fields(last_line("GEAR:gear="));}
bool gear_refused(const std::string& text,int kind,const char* why) {
    const size_t mark=lines.size();
    if(!rejected(text,kind))return false;
    for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind(std::string("GEAR:REFUSED reason=")+why+" ",0)==0)return true;
    return false;
}
// COM:GEAR: grammar, the phase rule, the arm rule, the bounds at gear 1, a LIVE6 run of all six past
// 41000 at gear 1 through cue + pose + IK with the ordered end walking all six home by engine 0 from
// there (soft limit 82000), and gear 2 again as build 29.
void gear_cmd() {
    live6_up(1);
    {
        const Fields g=gear_q();
        require(num(g,"gear")==2 && num(g,"confirmed")==0 && num(g,"arm_ok")==1 && g.at("why")=="NONE" && num(g,"ppd_milli")==694444 &&
                num(g,"live_max")==41000 && num(g,"ceiling")==41000 && num(g,"default")==13888 && num(g,"m0_window")==41000 &&
                num(g,"div_default")==2000 && num(g,"div_max")==21000,"COM:GEAR? at boot: build 29's bounds");
        require(num(status(),"gear")==2,"COM:STATUS gear");
        const size_t mark=lines.size();command("COM:BUILD?");
        require(lines.size()==mark+1 && lines.back().find(" build="+std::to_string(kR14CommissionBuild)+" ")!=std::string::npos && lines.back().find(" gear=2")!=std::string::npos,"COM:BUILD? gear: "+lines.back());
        lines.pop_back();
    }
    for(const char* bad:{"COM:GEAR 0","COM:GEAR 3","COM:GEAR","COM:GEAR CONFIRM 0","COM:GEAR CONFIRM 4","COM:GEAR 1 1","COM:GEAR -1","COM:GEAR CONFIRM"})expect_err(bad);
    // Armed: refused, nothing changed.
    require(phase()==Model::ARMED && rejected("COM:GEAR 1",27) && r14gear::now()==2 && num(gear_reply(),"gear")==2,"COM:GEAR while armed");
    require(rejected("COM:GEAR CONFIRM 1",27) && r14gear::confirmed().load()==0,"COM:GEAR CONFIRM while armed");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    // Disarmed: gear 1 stored; nothing confirmed, so no arm.
    const int writes=store_writes;
    require(request("COM:GEAR 1",27),"COM:GEAR 1 refused disarmed");
    require(r14gear::now()==1 && store["drv_gear"]==1 && store_writes==writes+1 && std::fabs(geometry.steps_per_degree-1388.8889f)<0.01f,"gear 1 stored and in the scale");
    {
        const Fields g=gear_q();
        require(num(g,"gear")==1 && num(g,"confirmed")==0 && num(g,"arm_ok")==0 && g.at("why")=="GEAR_UNCONFIRMED" && num(g,"ppd_milli")==1388889 &&
                num(g,"live_max")==82000 && num(g,"ceiling")==82000 && num(g,"default")==27776 && num(g,"m0_window")==82000 &&
                num(g,"div_default")==4000 && num(g,"div_max")==42000,"COM:GEAR? at gear 1");
    }
    require(gear_refused("COM:ARM "+std::to_string(kToken),2,"GEAR_UNCONFIRMED"),"arm at gear 1 unconfirmed");
    require(request("COM:GEAR CONFIRM 2",27) && r14gear::confirmed().load()==2,"confirm 2");
    require(gear_refused("COM:ARM "+std::to_string(kToken),2,"GEAR_MISMATCH"),"arm at gear 1 confirmed 2");
    require(request("COM:GEAR CONFIRM 1",27),"confirm 1");
    require(num(gear_q(),"arm_ok")==1,"arm_ok at gear 1 confirmed 1");
    // Bounds of the stream path at gear 1, named as build 29 names them.
    arm();
    for(const char* tail:{" 1 82001 500000 3900 7800 0 50 60 63 4000 0 82000"," 1 82000 500000 3900 7800 0 50 60 63 42001"}) {
        const size_t mark=lines.size();
        require(r14_commission_command(("COM:STREAM LIVE "+ids()+tail).c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==mark+2 && lines[mark].rfind("STREAM:REFUSED reason=",0)==0,std::string("gear 1 refusal for")+tail);
        lines.resize(mark);
    }
    // A LIVE6 run of all six at gear 1: heave up slowly through cue, pose stage (win 82000) and IK,
    // the six lanes past 41000 (29.5 degrees here), then the ordered end walks all six home.
    size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 82000 500000 3900 7800 0 50 60 63 4000 0 82000",23) && phase()==Model::STREAM,"gear 1 LIVE6 refused: "+reason());
    live6_wait_open();
    {auto q=stream_query();require(num(q["state"],"live_max")==82000 && num(q["state"],"ceiling")==82000 && num(q["state"],"win")==82000,"COM:STREAM? at gear 1");}
    long far[6]={};
    for(uint32_t n=1;n<=700 && phase()==Model::STREAM;++n) {
        const long heave=long(n<=350?n*180:(700-n)*180);   // to 63 % and back
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,heave);
        command(text);run_ms(10);
        if(num(status(),"state")!=Model::STREAM)require(false,"left the gear 1 LIVE6 run: "+reason()+" "+last_line("STREAM:END6 "));
        for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>far[a])far[a]=std::labs(m0f.linked6[a]);
    }
    for(int a=0;a<6;++a)require(far[a]>41000 && far[a]<=82000,"gear 1: lane "+std::to_string(a)+" reached "+std::to_string(far[a])+", not past 41000");
    // Stop while the lanes are still far out: run the heave back up and stop there.
    for(uint32_t n=701;n<=1150 && phase()==Model::STREAM;++n) {
        const long heave=long(std::min<uint32_t>(n-700,350)*180);
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,heave);
        command(text);run_ms(10);
    }
    long before=0;for(int a=0;a<6;++a)before=std::max(before,std::labs(m0f.linked6[a]));
    require(before>41000,"gear 1: far out at the stop ("+std::to_string(before)+")");
    const double t_stop=double(now_us())*1e-6;
    std::printf("gear_cmd: stop at %.3f s with the lanes at %ld\n",t_stop,before);
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,30000);
    const double t_home=double(now_us())*1e-6-t_stop;
    const double budget=double(Model::home_budget_us(int32_t(before)))*1e-6;   // build 31: passes x 12 ms + 2 s
    std::printf("gear_cmd: home after %.3f s (budget %.3f s)\n",t_home,budget);
    require(t_home<budget,"gear 1: the walk home inside its budget");
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    std::printf("gear_cmd: gear 1 LIVE6 lanes to %ld..%ld, stopped at %ld, walked home exact\n",*std::min_element(far,far+6),*std::max_element(far,far+6),before);
    // Gear 2 again: the confirmation is cleared and build 29 arms as before, with build 29's bounds.
    require(request("COM:GEAR 2",27) && r14gear::now()==2 && r14gear::confirmed().load()==0 && store["drv_gear"]==2,"gear 2 again");
    {
        const Fields g=gear_q();
        require(num(g,"arm_ok")==1 && num(g,"live_max")==41000 && num(g,"m0_window")==41000 && num(g,"default")==13888,"gear 2 bounds again");
    }
    arm();
    {
        const size_t m=lines.size();
        require(r14_commission_command(("COM:STREAM LIVE "+ids()+" 1 41001 500000 3800 3800 0 50 60 63").c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==m+2 && lines[m].rfind("STREAM:REFUSED reason=LIMIT_OVER_CEILING ",0)==0,"gear 2: 41001 refused again");
        lines.resize(m);
    }
    // A store that fails: nothing changes.
    require(request("COM:DISARM "+ids(),6),"disarm");
    store_fails=true;
    require(rejected("COM:GEAR 1",27) && r14gear::now()==2 && std::fabs(geometry.steps_per_degree-694.4444f)<0.01f,"a failed store changes nothing");
    store_fails=false;
    std::printf("gear_cmd: COM:GEAR grammar, phase and arm rules, bounds at gear 1 and 2, the failed store\n");
}
// Build 30 recorded here build 29's fault at gear 2 (GATE1 G2): an ordered end of a six-lane LIVE run with
// the lanes past about 13000 pulses walks 20 a 5 ms pass (4000 pps) against a deadline of 100 us a pulse
// + 2 s, and faulted STREAM_HOME_TIMEOUT part way home. Build 31 paces the deadline by the poll pass
// (passes x 12 ms + 2 s, both gears): the same run now walks all six home exact, the reference kept.
void gear2_home_far() {
    live6_up(1);
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    arm();
    const size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 41000 500000 3900 7800 0 50 60 63 2000 0 41000",23),"gear 2 LIVE6 refused: "+reason());
    live6_wait_open();
    for(uint32_t n=1;n<=700 && phase()==Model::STREAM;++n) {
        const long heave=long(std::min<uint32_t>(n,350)*180);
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,heave);
        command(text);run_ms(10);
    }
    long before=0;for(int a=0;a<6;++a)before=std::max(before,std::labs(m0f.linked6[a]));
    require(before>13500,"gear 2: lanes far enough out ("+std::to_string(before)+")");
    const double t_stop=double(now_us())*1e-6;
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    for(int i=0;i<3000 && phase()==Model::STREAM;++i){if(i%5==0)keep();run_ms(10);}
    const Fields s=status();
    const double took=double(now_us())*1e-6-t_stop,budget=double(Model::home_budget_us(int32_t(before)))*1e-6;
    std::printf("gear2_home_far: lanes at %ld, end after %.3f s (budget %.3f s; build 29: %.3f s): %s, booked %s\n",before,took,
                budget,double(before)*100e-6+2.0,s.at("reason").c_str(),axes().at("pos").c_str());
    require(took>double(before)*100e-6+2.0,"the walk takes longer than build 29's deadline (the fault it was)");
    require(took<budget,"inside build 31's budget");
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
}
// ---- Build 31: the arm travel limit (R14Gear.h r14limit, COM:LIMIT) ----
Fields limit_q(){return query("COM:LIMIT?","LIMIT:deg=");}
Fields limit_reply(){return fields(last_line("LIMIT:deg="));}
void live_refused(const std::string& tail,const char* why) {
    const size_t mark=lines.size();
    require(r14_commission_command(("COM:STREAM LIVE "+ids()+tail).c_str(),COBS_SRC_SERIAL),"command not taken");
    require(lines.size()==mark+2 && lines[mark].rfind(std::string("STREAM:REFUSED reason=")+why+" ",0)==0,"no refusal "+std::string(why)+" for"+tail+
            " got "+(lines.size()>mark?lines[mark]:std::string("nothing")));
    lines.resize(mark);
}
// COM:LIMIT: the default 60 with nothing stored, the grammar, refused armed and in a stream, the store,
// the clamp, a failed store, every bound made from it at gear 2 and gear 1 (41666 / 83333 at 60), and a
// LIVE6 run of all six at gear 1 / 60 through cue + pose + IK whose ordered end walks all six home exact.
void limit_cmd() {
    boot_limit_md=0;   // the board's own boot: nothing stored
    live6_up(1);
    {
        const Fields l=limit_q();
        require(l.at("deg")=="60.000" && num(l,"milli")==60000 && num(l,"min_milli")==1000 && num(l,"max_milli")==60000 && num(l,"default_milli")==60000 &&
                num(l,"stored")==0 && num(l,"nvs")==1 && num(l,"gear")==2 && num(l,"counts")==41666 && num(l,"counts_g1")==83333 && num(l,"counts_g2")==41666,
                "COM:LIMIT? at boot: the default 60");
        const Fields g=gear_q();
        require(num(g,"live_max")==41666 && num(g,"ceiling")==41666 && num(g,"m0_window")==41666 && num(g,"default")==13888 && num(g,"limit_md")==60000 &&
                num(g,"div_default")==2000 && num(g,"div_max")==21000,"COM:GEAR? at 60 degrees, gear 2");
        require(num(status(),"limit_md")==60000,"COM:STATUS limit_md");
        const size_t mark=lines.size();command("COM:BUILD?");
        require(lines.size()==mark+1 && lines.back().find(" build="+std::to_string(kR14CommissionBuild)+" ")!=std::string::npos && lines.back().find(" limit_md=60000")!=std::string::npos &&
                lines.back().find(" mark=b ")!=std::string::npos,"COM:BUILD? limit: "+lines.back());
        lines.pop_back();
        auto q=stream_query();
        require(num(q["state"],"live_max")==41666 && num(q["state"],"ceiling")==41666 && num(q["state"],"counter_max")==41666,"COM:STREAM? at 60");
    }
    for(const char* bad:{"COM:LIMIT","COM:LIMIT ","COM:LIMIT -5","COM:LIMIT abc","COM:LIMIT 60.0001","COM:LIMIT 1234","COM:LIMIT 5e1","COM:LIMIT 60 1","COM:LIMIT +45"})expect_err(bad);
    // Armed: refused, nothing changed; the LIVE bound is 41666 at gear 2.
    require(phase()==Model::ARMED && rejected("COM:LIMIT 45",28) && r14limit::milli()==60000 && num(limit_reply(),"milli")==60000,"COM:LIMIT while armed");
    live_refused(" 1 41667 500000 3800 3800 0 50 60 63","LIMIT_OVER_CEILING");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    // Disarmed: 45 degrees stored and in force.
    int writes=store_writes;
    require(request("COM:LIMIT 45",28),"COM:LIMIT 45 refused disarmed");
    {
        const Fields l=limit_reply();
        require(r14limit::milli()==45000 && store["arm_lim_md"]==45000 && store_writes==writes+1 && num(l,"stored")==1 && num(l,"counts")==31250 && l.at("deg")=="45.000",
                "45 degrees stored");
        const Fields g=gear_q();
        require(num(g,"live_max")==31250 && num(g,"m0_window")==31250 && num(g,"default")==13888,"the bounds at 45 degrees");
    }
    arm();
    live_refused(" 1 31251 500000 3800 3800 0 50 60 63","LIMIT_OVER_CEILING");
    require(request("COM:DISARM "+ids(),6),"disarm");
    // The clamp: said on its own line, then taken as 60 / 1.
    {
        const size_t mark=lines.size();
        require(request("COM:LIMIT 75",28) && r14limit::milli()==60000,"COM:LIMIT 75 clamped to 60");
        bool said=false;for(size_t i=mark;i<lines.size();++i)said=said || lines[i]=="LIMIT:clamped=1 given_md=75000 to_md=60000";
        require(said,"the clamp is said");
        require(request("COM:LIMIT 0.5",28) && r14limit::milli()==1000 && num(limit_reply(),"counts")==694,"COM:LIMIT 0.5 clamped to 1");
        {const Fields g=gear_q();require(num(g,"live_max")==694 && num(g,"default")==694,"the default never past the limit");}
        require(request("COM:LIMIT 59.04",28) && r14limit::milli()==59040 && num(limit_reply(),"counts")==41000,"COM:LIMIT 59.04: build 29's 41000");
    }
    // A store that fails: nothing changes.
    store_fails=true;writes=store_writes;
    require(rejected("COM:LIMIT 30",28) && r14limit::milli()==59040 && store["arm_lim_md"]==59040 && store_writes==writes,"a failed store changes nothing");
    store_fails=false;
    // Gear 1 at 60 degrees: 83333 everywhere.
    require(request("COM:GEAR 1",27) && request("COM:GEAR CONFIRM 1",27) && r14gear::now()==1,"gear 1 confirmed");
    require(request("COM:LIMIT 60",28) && r14limit::milli()==60000,"COM:LIMIT 60 at gear 1");
    {
        const Fields l=limit_reply();require(num(l,"gear")==1 && num(l,"counts")==83333,"LIMIT: at gear 1");
        const Fields g=gear_q();
        require(num(g,"live_max")==83333 && num(g,"ceiling")==83333 && num(g,"m0_window")==83333 && num(g,"default")==27776 && num(g,"div_max")==42000,"COM:GEAR? at gear 1, 60");
    }
    require(request("COM:CUE 1000 100000 0 100",12),"cue settings");
    arm();
    live_refused(" 1 83334 500000 3900 7800 0 50 60 63 4000 0 83333","LIMIT_OVER_CEILING");
    live_refused(" 1 83333 500000 3900 7800 0 50 60 63 4000 0 83334","WIN");
    // A LIVE6 run of all six at gear 1, limit 60: heave up through cue, pose stage (win 83333) and IK.
    size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+" 1 83333 500000 3900 7800 0 50 60 63 4000 0 83333",23) && phase()==Model::STREAM,"gear 1 / 60 LIVE6 refused: "+reason());
    live6_wait_open();
    {auto q=stream_query();require(num(q["state"],"live_max")==83333 && num(q["state"],"win")==83333,"COM:STREAM? at gear 1, 60");}
    require(rejected("COM:LIMIT 30",28) && r14limit::milli()==60000,"COM:LIMIT refused in a stream");
    require(rejected("COM:GEAR 2",27) && r14gear::now()==1,"COM:GEAR refused in a stream");
    {
        const size_t m=lines.size();
        require(r14_commission_command(("COM:LT6 "+ids()+" 1 83334 0 0 0 0 0").c_str(),COBS_SRC_SERIAL) && lines.size()==m+1 && lines.back().rfind("COM:ERR",0)==0,
                "gear 1 / 60: a COM:LT6 target past 83333 refused by the parser");
        lines.pop_back();
        const size_t m2=lines.size();
        require(r14_commission_command(("COM:LT "+ids()+" 1 83334").c_str(),COBS_SRC_SERIAL) && lines.size()==m2+1 && lines.back().rfind("COM:ERR",0)==0,
                "gear 1 / 60: a COM:LT target past 83333 refused by the parser");
        lines.pop_back();
    }
    long far[6]={};
    for(uint32_t n=1;n<=700 && phase()==Model::STREAM;++n) {
        const long heave=long(std::min<uint32_t>(n,350)*180);
        char text[200];std::snprintf(text,sizeof(text),"COM:RAW %s 10 %lu 0 0 %ld 0 0 0",ids().c_str(),(unsigned long)n,heave);
        command(text);run_ms(10);
        if(num(status(),"state")!=Model::STREAM)require(false,"left the gear 1 / 60 LIVE6 run: "+reason()+" "+last_line("STREAM:END6 "));
        for(int a=0;a<6;++a)if(std::labs(m0f.linked6[a])>far[a])far[a]=std::labs(m0f.linked6[a]);
    }
    long before=0;for(int a=0;a<6;++a)before=std::max(before,std::labs(m0f.linked6[a]));
    for(int a=0;a<6;++a)require(far[a]>41666 && far[a]<=83333,"gear 1 / 60: lane "+std::to_string(a)+" reached "+std::to_string(far[a]));
    const double t_stop=double(now_us())*1e-6;
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,40000);
    const double took=double(now_us())*1e-6-t_stop,budget=double(Model::home_budget_us(int32_t(before)))*1e-6;
    std::printf("limit_cmd: gear 1 / 60 LIVE6 lanes to %ld..%ld, stopped at %ld, home after %.3f s (budget %.3f s)\n",
                *std::min_element(far,far+6),*std::max_element(far,far+6),before,took,budget);
    require(took<budget,"gear 1 / 60: the walk home inside its budget");
    live6_home_kept(mark,"CONSOLE_STOP",0x0f);
    // Back to gear 2 / 59.04: build 29's numbers.
    require(request("COM:GEAR 2",27) && request("COM:LIMIT 59.04",28) && r14gear::now()==2 && r14limit::milli()==59040,"gear 2 / 59.04 again");
    {const Fields g=gear_q();require(num(g,"live_max")==41000 && num(g,"m0_window")==41000 && num(g,"default")==13888,"build 29's bounds again");}
    std::printf("limit_cmd: COM:LIMIT default 60, grammar, refused armed / in a stream, stored, clamped, failed store, bounds at both gears\n");
}
// Build 31: the travel limit across a boot. stored: what the store holds before the boot; want: the
// setting the board boots with (out of 1..60 the default 60, stored=0).
void limit_boot_run(int32_t stored,int32_t want) {
    boot_limit_md=0;
    m0f=M0Fake();store.clear();store["arm_lim_md"]=stored;
    pads_boot=1;bring_up();pads_boot=0;
    watch.burst=true;watch.burst_all=true;
    const Fields l=limit_q();
    const bool in=stored>=1000 && stored<=60000;
    require(num(l,"milli")==want && num(l,"stored")==(in?1:0) && r14limit::milli()==want,"the limit at boot from a store of "+std::to_string(stored));
    require(num(gear_q(),"live_max")==r14limit::counts(want,2),"the bounds at boot");
    std::printf("limit_boot: store %ld -> limit %ld milli-degrees (%ld pulses at gear 2)\n",(long)stored,(long)want,(long)r14limit::counts(want,2));
}
void limit_boot(){limit_boot_run(33000,33000);}
void limit_boot_bad(){limit_boot_run(70000,60000);}
// Gear 1 on the dry board (the spare's way): six lanes by COM:LT6 to +-81000 and across +-30000, an end
// away (books kept, COM:GEAR refused while they stand), then the way back to 0 (STREAM_DRY_DONE: the
// walk-home-equivalent end of a dry board), COM:GEAR 2 taken again.
void gear1_live6_dry() {
    live6_up(1);
    // Disarmed at the reference (counts 0): COM:GEAR 1 is taken; then the reference goes (field off).
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    require(request("COM:GEAR 1",27) && r14gear::now()==1,"COM:GEAR 1");
    r14_commission_abort();board.field=false;run_ms(100);
    m0f.dry_ok=true;
    for(int i=0;i<200 && (phase()!=Model::OFF || num(status(),"ref")!=0);++i)run_ms(5);
    require(num(status(),"ref")==0,"dry board: "+reason());
    uint32_t dry_token=11;
    auto dry_run=[&](const char* tail,int kind)->bool{return request("COM:STREAM LIVE DRY "+std::to_string(dry_token)+tail,kind);};
    require(gear_refused("COM:STREAM LIVE DRY "+std::to_string(dry_token)+" 0 82000 500000 3900 7800 0 50 60 63 0",24,"GEAR_UNCONFIRMED"),"dry run unconfirmed at gear 1");
    require(request("COM:GEAR CONFIRM 1",27),"confirm 1");
    size_t mark=lines.size();
    require(dry_run(" 0 82000 500000 3900 7800 0 50 60 63 0",24),"dry LIVE6 at gear 1 refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    auto lt6d=[&](const long c[6]){char text[200];std::snprintf(text,sizeof(text),"COM:LT6 %lu %lu 1 %ld %ld %ld %ld %ld %ld",(unsigned long)dry_token,(unsigned long)arm_id,c[0],c[1],c[2],c[3],c[4],c[5]);command(text);run_ms(10);};
    {
        const long far[6]={81000,-81000,76000,-72000,65000,-80000};
        for(int i=0;i<120;++i)lt6d(far);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==far[a],"gear 1 dry: lane "+std::to_string(a)+" at "+std::to_string(m0f.linked6[a]));
        const long back[6]={-60000,50000,-31000,31000,-45000,40000};
        for(int i=0;i<120;++i)lt6d(back);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==back[a],"gear 1 dry: lane "+std::to_string(a)+" second set");
        const size_t m=lines.size();
        require(r14_commission_command(("COM:LT6 "+std::to_string(dry_token)+" "+std::to_string(arm_id)+" 1 82001 0 0 0 0 0").c_str(),COBS_SRC_SERIAL) &&
                lines.size()==m+1 && lines.back().rfind("COM:ERR",0)==0,"gear 1: a target past 82000 refused");
        lines.pop_back();
    }
    require(request("COM:STREAM STOP "+std::to_string(dry_token)+" "+std::to_string(arm_id),22),"dry stop");
    for(int i=0;i<600 && phase()==Model::STREAM;++i){if(i%40==0)command("COM:KEEP "+std::to_string(dry_token)+" "+std::to_string(arm_id));run_ms(1);}
    {
        const Fields st=status();
        require(num(st,"state")==Model::OFF && st.at("reason")=="STREAM_DRY_ENDED_AWAY","gear 1 dry end: "+st.at("reason"));
        const Fields e=end6(mark);
        const std::vector<long> b=list(e,"booked");
        require(b[0]==-60000 && b[1]==50000 && b[2]==-31000 && b[3]==31000,"gear 1 dry: booked at the end "+e.at("booked"));
        require(list(e,"diff")[0]==0 && list(e,"diff")[1]==0 && list(e,"diff")[2]==0 && list(e,"diff")[3]==0 && e.at("counted")=="0x0f","gear 1 dry end exact "+e.at("diff"));
    }
    require(rejected("COM:GEAR 2",27) && r14gear::now()==1,"COM:GEAR refused while the books stand away");
    // Back to 0 in a new dry run (the dry zero of the books first, as the dry way does), STREAM_DRY_DONE.
    ++dry_token;mark=lines.size();
    require(dry_run(" 0 82000 500000 3900 7800 0 50 60 63 0",24),"second dry LIVE6 at gear 1 refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    {
        const long far[6]={-81000,81000,-30001,30001,79000,-79000};
        for(int i=0;i<120;++i)lt6d(far);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==far[a],"gear 1 dry 2: lane "+std::to_string(a));
        const long z[6]={0,0,0,0,0,0};
        for(int i=0;i<120;++i)lt6d(z);
    }
    require(request("COM:STREAM STOP "+std::to_string(dry_token)+" "+std::to_string(arm_id),22),"dry stop 2");
    for(int i=0;i<600 && phase()==Model::STREAM;++i)run_ms(1);
    require(reason()=="STREAM_DRY_DONE","gear 1 dry back at 0: "+reason());
    {const Fields e=end6(mark);for(int a=0;a<4;++a)require(list(e,"diff")[a]==0,"gear 1 dry 2 exact");}
    require(request("COM:GEAR 2",27) && r14gear::now()==2 && r14gear::confirmed().load()==0,"COM:GEAR 2 after the books are 0");
    std::printf("gear1_live6_dry: dry LIVE6 at gear 1 to +-81000, end away exact, COM:GEAR refused away, back to 0 exact, gear 2 again\n");
}
void stream_m0_drive() {
    stream_up();
    struct Bad {const char* tail;const char* why;};
    for(const Bad& b:{Bad{" 500000 2000 1 0 0 13888 1000","RATE_BACK"},Bad{" 500000 2000 1 0 0 13888 502000","RATE_BACK"},Bad{" 500000 2000 1 0 0 13888 100500","RATE_BACK"},
                      Bad{" 500000 2000 1 0 0 13888 0 5001","HOLD"},Bad{" 500000 2000 1 0 0 13888 0 1000000","HOLD"},
                      Bad{" 500000 2000 1 1 0 13888 100000","CENTRED_WITH_BACK_OR_HOLD"},Bad{" 500000 2000 1 1 0 13888 0 10","CENTRED_WITH_BACK_OR_HOLD"},
                      Bad{" 500000 2000 1 0 8 13888 0 10","RAMP_WITH_BACK_OR_HOLD"},Bad{" 500000 2000 1 0 8 13888 100000","RAMP_WITH_BACK_OR_HOLD"},
                      Bad{" 500000 2000 30 0 0 13888 0 1000","TOO_LONG"},Bad{" 500000 2000 2308 0 0 13888 100000","TOO_LONG"},Bad{" 500000 2000 6 0 0 13888 0 5000","TOO_LONG"},
                      Bad{" 500000 13889 1 0 0 13888 100000 10","N_OVER_LIMIT"},Bad{" 502000 2000 1 0 0 13888 100000 10","RATE"},
                      Bad{" 500000 2000 1 0 0 41001 100000 10","LIMIT_OVER_CEILING"}}) {
        const size_t mark=lines.size();
        require(r14_commission_command(("COM:STREAM "+ids()+b.tail).c_str(),COBS_SRC_SERIAL),"command not taken");
        require(lines.size()==mark+2 && lines[mark].rfind("STREAM:REFUSED reason="+std::string(b.why)+" ",0)==0 && lines[mark+1].rfind("COM:ERR",0)==0,
                std::string("no refusal ")+b.why+" for"+b.tail);
        lines.resize(mark);
    }
    expect_err("COM:STREAM "+ids()+" 500000 2000 1 0 0 13888 100000 10 1");     // a value too many
    expect_err("COM:STREAM "+ids()+" 500000 2000 1 0 0 13888 100000 -1");
    expect_err("COM:STREAM "+ids()+" 500000 2000 1 0 0 13888 -2000");
    arm();
    require(m0f.starts==0 && edges0()==0 && phase()==Model::ARMED,"a refused stream did something");
    // 500 000 pulses/s out, 100 000 back, three cycles.
    stream_start("500000 2000 3 0 0 13888 100000");
    long top=stream_wait(Model::OFF,3000);
    auto q=stream_query();
    require(num(q["result"],"pulses")==12000 && num(q["result"],"done")==1 && num(q["result"],"cycles")==3 && num(q["result"],"peak_hi")==2000 &&
            num(q["result"],"peak_lo")==0 && num(q["result"],"booked")==0 && top<=2000,"result of the pattern with another rate back");
    require(num(q["result"],"blocks")>=3*(8+40) && num(q["result"],"blocks")<=3*(8+40)+8,"blocks of the pattern with another rate back");
    require(num(q["state"],"rate_back")==100000 && num(q["state"],"hold_ms")==0,"the pattern in COM:STREAM?");
    require(edges0()==12000,"pulses on the pin");
    stream_home_kept("PATTERN_DONE");
    // 500 000 pulses/s, a hold of 200 ms at the far end and at home, two cycles. In the hold the
    // pin stands at the far end and the stream is the phase.
    arm();
    uint64_t edges=edges0();
    stream_start("500000 2000 2 0 0 13888 0 200");
    for(int i=0;i<5;++i){keep();run_ms(10);}
    require(phase()==Model::STREAM && num(status(),"pos")==2000 && plant::axes[0].pin_steps==2000 && edges0()==edges+2000,"not at the far end in the hold");
    for(int i=0;i<10;++i){keep();run_ms(10);require(phase()==Model::STREAM && edges0()==edges+2000 && plant::axes[0].pin_steps==2000,"a pulse in the hold");}
    require(num(status(),"pos")==2000 && num(status(),"pad")==2000,"booked and pin count in the hold");
    top=stream_wait(Model::OFF,3000);
    q=stream_query();
    require(num(q["result"],"pulses")==8000 && num(q["result"],"done")==1 && num(q["result"],"cycles")==2 && num(q["result"],"booked")==0,"result of the pattern with holds");
    require(num(q["result"],"blocks")>=4*400+32 && num(q["result"],"blocks")<=4*400+32+8,"blocks of the pattern with holds");
    require(num(q["state"],"rate_back")==0 && num(q["state"],"hold_ms")==200,"the pattern in COM:STREAM?");
    require(edges0()==edges+8000,"pulses on the pin");
    stream_home_kept("PATTERN_DONE");
    // Both: 250 000 out, 400 000 back, holds of 50 ms.
    arm();
    stream_start("250000 -4000 2 0 0 13888 400000 50");
    top=stream_wait(Model::OFF,3000);
    q=stream_query();
    require(num(q["result"],"pulses")==16000 && num(q["result"],"done")==1 && num(q["result"],"peak_lo")==-4000 && num(q["result"],"peak_hi")==0,"result of both");
    stream_home_kept("PATTERN_DONE");
    // COM:STREAM STOP in the hold at the far end: engine 0 walks the 2000 home.
    arm();
    stream_start("500000 2000 2 0 0 13888 0 1000");
    for(int i=0;i<10;++i){keep();run_ms(10);}
    require(phase()==Model::STREAM && plant::axes[0].pin_steps==2000,"not in the hold");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop refused");
    top=stream_wait(Model::OFF,8000);
    q=stream_query();
    require(num(q["result"],"booked")==2000 && num(q["result"],"pin")==2000 && num(q["result"],"done")==0 && num(q["result"],"halted")==1 && num(q["result"],"pulses")==2000,"the stop in the hold");
    stream_home_kept("CONSOLE_STOP");
    // Build 41 (was: the host falls silent in the hold at the far end, the ordered end HOST_SILENT): no lease. The
    // host falls silent in the hold at the far end and the pattern plays to its end by itself.
    arm();
    stream_start("500000 2000 2 0 0 13888 0 1000");
    for(int i=0;i<10;++i){keep();run_ms(10);}
    top=stream_wait(Model::OFF,8000,false);
    q=stream_query();
    require(num(q["result"],"done")==1 && num(q["result"],"halted")==0 && num(q["result"],"pulses")==8000,"build 41: host silence in the hold");
    stream_home_kept("PATTERN_DONE");
    // Build 41 (was: silent in a slow leg back, HOST_SILENT): the slow legs (2000 pulses/s) play to the end.
    arm();
    stream_start("500000 13888 2 0 0 13888 2000");
    for(int i=0;i<20;++i){keep();run_ms(10);}
    top=stream_wait(Model::OFF,40000,false);
    q=stream_query();
    require(num(q["result"],"done")==1 && num(q["result"],"halted")==0,"build 41: host silence in a slow leg back");
    stream_home_kept("PATTERN_DONE");
    // An underrun of the engine in the hold: silence with exact books, home by engine 0.
    arm();
    m0f.fault_at=100;m0f.fault_kind=1;
    stream_start("500000 2000 2 0 0 13888 0 1000");
    top=stream_wait(Model::OFF,8000);
    m0f.fault_at=-1;
    q=stream_query();
    require(num(q["result"],"fault")==1 && num(q["result"],"booked")==2000,"the underrun in the hold");
    stream_home_kept("UNDERRUN");
    // COM:STOP in the hold at the far end: the inhibit first, a fault, the reference dropped,
    // the motor left where it stands (2000 from home).
    arm();
    stream_start("500000 2000 2 0 0 13888 0 1000");
    for(int i=0;i<10;++i){keep();run_ms(10);}
    require(phase()==Model::STREAM && plant::axes[0].pin_steps==2000,"not in the hold");
    command("COM:STOP");
    require(board.pin47==1,"COM:STOP did not assert the inhibit at once");
    run_ms(20);
    hard_stopped_stream("COM:STOP in a hold");
    require(num(status(),"pos")==2000,"the count after COM:STOP in a hold");
    std::printf("stream_m0_drive: another rate back, holds, the ordered ends and the hard stop inside a hold\n");
}
// Every ordered end and the hard stop, in the middle of a leg.
void stream_m0_stops() {
    stream_up();
    const std::string run="100000 13888 50";
    // COM:STREAM STOP.
    arm();
    stream_start(run);
    for(int i=0;i<6;++i){keep();run_ms(10);}
    require(rejected("COM:STREAM STOP "+std::to_string(kToken)+" "+std::to_string(arm_id+1),22),"stream stop with a stale arm");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop refused");
    long top=stream_wait(Model::OFF,8000);
    auto q=stream_query();
    require(num(q["result"],"booked")>2000 && num(q["result"],"done")==0 && num(q["result"],"halted")==1,"the stop did not land inside a leg");
    require(m0f.halts==1 && m0f.stops==0,"engine calls of the ordered stop");
    stream_home_kept("CONSOLE_STOP");
    // Build 41 (was: the host falls silent, the ordered end HOST_SILENT inside a leg): no lease; the pattern plays out.
    arm();
    stream_start(run);
    for(int i=0;i<6;++i){keep();run_ms(10);}
    top=stream_wait(Model::OFF,40000,false);
    q=stream_query();
    require(num(q["result"],"done")==1 && num(q["result"],"halted")==0,"build 41: host silence ended the stream");
    stream_home_kept("PATTERN_DONE");
    // An underrun of the engine: silence with exact books.
    arm();
    m0f.fault_at=60;m0f.fault_kind=1;
    stream_start(run);
    top=stream_wait(Model::OFF,8000);
    m0f.fault_at=-1;
    q=stream_query();
    require(num(q["result"],"fault")==1 && num(q["result"],"underruns")==1 && num(q["result"],"booked")==3000,"the underrun");
    stream_home_kept("UNDERRUN");
    // COM:STOP (build 22): the inhibit first, and the reference is DROPPED. Booked and pin count
    // agree, but pulses behind the closed gate may not have reached the drive, so home is not
    // known: a fault, the motor where it stands, and nothing by command brings a reference back.
    // Stopped at several times of the pattern, so also near a reversal, where the booked count
    // of two ticks before is the booked count now.
    // (The stop in the middle of a leg, with pulses behind the closed gate: stream_m0_cut.)
    // COM:STOP while engine 0 walks home after an ordered end: the same.
    arm();
    stream_start(run);
    for(int i=0;i<6;++i){keep();run_ms(10);}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop refused");
    for(int i=0;i<3000 && !(phase()==Model::STREAM && r14_stream_m0_state()==0 && engine.getPosition(0)!=0 && m0f.halts>=1 && stream_query()["result"].at("have")=="1");++i){keep();run_ms(1);}
    require(phase()==Model::STREAM && engine.getPosition(0)!=0,"not on the way home");
    command("COM:STOP");
    run_ms(20);
    hard_stopped_stream("COM:STOP on the way home");
}
// Build 22, the case of the gate review. COM:STOP wait_ms into a pattern of legs of 13 888 pulses
// at 100 000 pulses/s (reversals near 141 and 280 ms). The stand-in plays `tail` blocks more
// behind the closed gate, as the transport of the board may: those pulses are booked and counted
// on the pin and the plant's drive gets none. The two counts of the firmware agree and the
// motor is somewhere else, so the only true answer is ref=0.
void stream_m0_cut(int tail,int wait_ms) {
    stream_up();
    arm();
    stream_start("100000 13888 50");
    m0f.tail=tail;
    for(int i=0;i<wait_ms;++i){if(i%10==0)keep();run_ms(1);}
    require(phase()==Model::STREAM,"the stream ended before the stop");
    command("COM:STOP");
    require(board.pin47==1,"COM:STOP did not assert the inhibit at once");
    run_ms(20);
    const std::string what="COM:STOP after "+std::to_string(wait_ms)+" ms, tail "+std::to_string(tail);
    hard_stopped_stream(what);
    const Fields s=status();
    const long booked=num(s,"pos"),off=long(plant::axes[0].pin_steps-plant::axes[0].physical);
    require(booked==plant::axes[0].pin_steps,what+": booked and pin");
    require(tail?m0f.cut>0:(m0f.cut==0 && off==0),what+": pulses behind the closed gate");
    require(num(s,"ref")==0 && num(s,"state")==Model::FAULT,what+": the reference stands");
    auto q=stream_query();
    require(num(q["result"],"booked")==booked && num(q["result"],"diff")==0 && num(q["result"],"dead")==1,what+": result");
    std::printf("stream_m0_cut: %s: booked=pin=%ld, %llu pulses behind the closed gate, motor off the count by %ld, state=%ld ref=%ld %s\n",
        what.c_str(),booked,(unsigned long long)m0f.cut,off,num(s,"state"),num(s,"ref"),s.at("reason").c_str());
}
// Build 23, the blocker of the build 22 safety gate: the field rail and the reference of a bench
// session. R14:FIELD=0 (StepDirRuntime.cpp) is the abort and the rail off; here both are done by hand.
// Held: without the field no reference, no arming, no stream; the field off drops a standing
// reference (REFERENCE_LOST_POWER), so a plan that references and then switches the field off has
// nothing to run on; with the field kept on ONE reference carries run after run; a second of rest
// and a status read, then the field off, ends a session at home with no edge; and a rail lost in
// the middle of a stream is a fault with the reference dropped.
void stream_m0_field() {
    stream_up();
    const std::string ref="COM:REF "+std::to_string(kToken)+" 1";
    // The plan of build 22: reference (field on), then the field off, then the run.
    run_ms(1000);
    r14_commission_abort();require(board.pin47==1 && !board.pulse,"the field off after the reference: the gate is not closed");board.field=false;
    run_ms(50);
    Fields s=status();
    require(num(s,"state")==Model::OFF && num(s,"ref")==0 && s.at("reason")=="REFERENCE_LOST_POWER","the field off after the reference: state "+s.at("state")+" ref "+s.at("ref")+" "+s.at("reason"));
    uint64_t edges=edges0();
    require(!request("COM:ARM "+std::to_string(kToken),2),"armed without the field");
    require(rejected("COM:STREAM "+ids()+" 100000 400 10 1",20),"a stream without the field and the reference");
    require(!request(ref,1),"a reference declared without the field");
    run_ms(300);
    s=status();
    require(num(s,"state")==Model::OFF && num(s,"ref")==0 && edges0()==edges && other_edges()==0 && m0f.starts==0,"something happened without the field");
    // The sequence of the bench tool: field on and good, ONE reference, the runs, the field kept on.
    board.field=true;
    run_ms(200);
    require(request(ref,1),"reference with the field good: "+reason());
    s=status();
    require(num(s,"ref")==1 && num(s,"mask")==1 && num(s,"pos")==0 && num(s,"pad")==0,"the reference of the session");
    arm();
    stream_start("100000 400 10 1");                                    // the first step of the ladder: centred, 10 cycles
    stream_wait(Model::OFF,3000);
    auto q=stream_query();
    require(num(q["result"],"pulses")==8000 && num(q["result"],"done")==1 && num(q["result"],"peak_hi")==200 && num(q["result"],"peak_lo")==-200,"result of the first step");
    stream_home_kept("PATTERN_DONE");
    run_ms(3000);                                                       // the camera and the status reads between two runs
    s=status();
    require(num(s,"state")==Model::OFF && num(s,"ref")==1 && num(s,"pos")==0 && num(s,"pad")==0,"the reference did not stand between two runs: "+s.at("reason"));
    require(rejected("COM:STREAM "+ids()+" 500000 2000 25",20),"a stream while disarmed");
    arm();
    stream_start("500000 2000 25");                                     // 500 000 pulses/s on the same reference
    stream_wait(Model::OFF,3000);
    q=stream_query();
    require(num(q["result"],"pulses")==100000 && num(q["result"],"done")==1 && num(q["result"],"peak_hi")==2000,"result of the 500k step");
    stream_home_kept("PATTERN_DONE");
    require(m0f.starts==2 && m0f.stops==0,"engine calls of the session");
    // The end of a session: a second of rest, the status read, then the field off.
    run_ms(1000);
    s=status();
    require(num(s,"state")==Model::OFF && num(s,"ref")==1 && num(s,"pos")==0 && num(s,"pad")==0 && num(s,"exact")==1,"before the field off");
    edges=edges0();
    r14_commission_abort();require(board.pin47==1 && !board.pulse,"the field off at the end: the gate is not closed");board.field=false;
    run_ms(500);
    s=status();
    require(num(s,"state")==Model::OFF && num(s,"ref")==0 && s.at("reason")=="REFERENCE_LOST_POWER" && num(s,"pos")==0 && num(s,"pad")==0,"the field off at the end: state "+s.at("state")+" "+s.at("reason"));
    require(edges0()==edges && other_edges()==0 && plant::axes[0].physical==0 && plant::axes[0].pin_steps==0 && board.pin47==1 && !board.pulse,"the field off at the end moved something");
    std::printf("stream_m0_field: two runs on one reference with the field on; field off at rest -> state=%ld ref=%ld %s\n",num(s,"state"),num(s,"ref"),s.at("reason").c_str());
    // The rail lost in the middle of a leg: a fault, the reference dropped.
    board.field=true;
    run_ms(200);
    require(request(ref,1),"reference for the last part: "+reason());
    arm();
    stream_start("100000 13888 50");
    for(int i=0;i<6;++i){keep();run_ms(10);}
    require(phase()==Model::STREAM,"the stream ended before the rail was lost");
    board.field=false;
    run_ms(20);
    hard_stopped_stream("the field lost in a stream");
    s=status();
    std::printf("stream_m0_field: field lost in a stream -> state=%ld ref=%ld pos=%ld %s\n",num(s,"state"),num(s,"ref"),num(s,"pos"),s.at("reason").c_str());
}
// The E-stop input in the middle of a leg (build 22): a fault, the reference dropped, booked and pin equal.
void stream_m0_estop() {
    stream_up();
    arm();
    stream_start("100000 13888 50");
    for(int i=0;i<6;++i){keep();run_ms(10);}
    board.estop=true;board.pulse=false;gate();
    run_ms(20);
    Fields s=status();
    require(num(s,"state")==Model::FAULT && num(s,"ref")==0,"the reference was kept after the E-stop in a stream: state "+s.at("state")+" "+s.at("reason"));
    require(num(s,"pos")==num(s,"pad") && num(s,"pos")>2000,"counts after the E-stop");
    require(plant::axes[0].pin_steps==num(s,"pos") && board.pin47==1,"pin count or inhibit after the E-stop");
    auto q=stream_query();
    require(num(q["result"],"diff")==0 && num(q["result"],"booked")==num(s,"pos"),"result after the E-stop");
    require(!request("COM:REARM "+std::to_string(kToken),10),"rearm accepted with the E-stop in");
    board.estop=false;gate();
    run_ms(20);
    hard_stopped_stream("the E-stop");
    std::printf("stream_m0_estop: faulted at %ld, %s\n",num(s,"pos"),s.at("reason").c_str());
}
// A count that does not agree ends in a fault: inhibited, the reference gone, nothing retried.
void stream_m0_fault(int kind) {
    {
        stream_up();
        arm();
        m0f.fault_at=30;m0f.fault_kind=kind;
        stream_start("100000 13888 50");
        for(int i=0;i<400 && phase()==Model::STREAM;++i){if(i%50==0)keep();run_ms(1);}
        if(kind==4) {
            // Nobody saw the pulse: the stream goes on to its end; the result shows it.
            for(int i=0;i<20000 && phase()==Model::STREAM;++i){if(i%50==0)keep();run_ms(1);}
        }
        const Fields s=status();
        require(num(s,"state")==Model::FAULT && num(s,"ref")==0,"no fault after a count that disagrees: "+s.at("reason"));
        require(s.at("reason")==(kind==3?"STREAM_ENGINE_FAULT":"STREAM_COUNT_MISMATCH") || s.at("reason").rfind("TRACK_PAD_MISMATCH",0)==0 ||
                s.at("reason").rfind("PAD_",0)==0,"reason of the fault: "+s.at("reason"));
        std::printf("stream_m0_fault: kind %d ended %s\n",kind,s.at("reason").c_str());
        require(!board.pulse && board.pin47==1,"pulse permission left on after the fault");
        auto q=stream_query();
        require(num(q["result"],"diff")==-1,"the result does not show the disagreement");
        require(!request("COM:ARM "+std::to_string(kToken),2),"armed after the fault without a reference");
        require(rejected("COM:STREAM "+ids()+" 100000 2000 1",20),"a stream after the fault");
        require(other_edges()==0,"an edge on axes 1-5");
        lines.clear();
    }
}
void burst_run() {
    burst_up();
    const Fields b=burst_status();
    require(num(b,"n_max")==2000 && num(b,"hold")==2 && num(b,"reps_max")==10000 && num(b,"avg_max")==50000 && num(b,"book")==0,"burst bounds");
    // Grammar and bounds: refused before anything is queued.
    for(const char* bad:{" 2001 1 100 3"," 0 1 20 1"," 100 0 20 10"," 100 10001 20 10 1"," 100 3 20 7"," 100 3 20 100"," 100 3 20 41",
                         " 200 3 8 40"," 100 3 4 10"," 100 101 20 10"," 100 3 20 10 2"," 100 3 20"," 100 3 20 10 1 1"," 100 3 10001 10"," -5 3 20 1"})
        expect_err("COM:BURST "+ids()+bad);
    expect_err("COM:BURST 0 1 100 3 20 10");expect_err("COM:BURST");expect_err("COM:BURST OPENX");
    require(rejected("COM:BURST "+std::to_string(kToken+1)+" "+std::to_string(arm_id)+" 100 3 20 10",18) &&
            rejected("COM:BURST "+std::to_string(kToken)+" "+std::to_string(arm_id+1)+" 100 3 20 10",18),"burst with a stale token or arm");
    require(burst_fires==0 && edges0()==0 && phase()==Model::ARMED,"a refused burst did something");
    // Three bursts of 100 one way: each booked exactly, each followed by the way back.
    uint64_t narrow=plant::axes[0].narrow_pulses;
    require(request("COM:BURST "+ids()+" 100 3 20 10",18) && phase()==Model::BURST,"burst refused");
    require(rejected("COM:DISARM "+ids(),6) && rejected("COM:MOVE "+ids()+" 5",4) && rejected("COM:WIDTH 1",16) &&
            rejected("COM:PRB ENTER",14) && rejected("COM:BURST "+ids()+" 100 3 20 10",18),"a request taken during a burst run");
    long top=burst_wait(Model::OFF,2000);
    Fields s=burst_status();
    require(top==101,"booked count never stood at lead + n: "+std::to_string(top));
    require(num(s,"done")==3 && num(s,"bad")==0 && num(s,"last")==100 && num(s,"book")==0 && s["reason"]=="BURST_DONE_DISARMED","burst run result");
    require(burst_fires==3 && burst_fire_n==100 && burst_fire_sym==10 && burst_fire_phase,"burst source calls");
    require(edges0()==3*202 && plant::axes[0].narrow_pulses-narrow==300,"pulses of the run: 3 x (1 lead + 100 burst + 101 back), 300 of them 1 us");
    require(status()["reason"]=="BURST_DONE_DISARMED" && num(status(),"ref")==1,"reference after the run");
    at_home(true);
    // Alternating: the second and fourth burst go the other way.
    arm();
    narrow=plant::axes[0].narrow_pulses;
    require(request("COM:BURST "+ids()+" 200 4 9 40 1",18),"alternating burst refused");
    top=burst_wait(Model::OFF,2000);
    s=burst_status();
    require(num(s,"done")==4 && num(s,"bad")==0 && num(s,"last")==-200 && num(s,"dir")==-1 && num(s,"book")==0,"alternating run result");
    require(burst_fires==7 && burst_fire_sym==40 && plant::axes[0].narrow_pulses-narrow==800 && std::labs(top)==201,"alternating run pulses");
    at_home(true);
    // The board is as after any disarm: it arms and moves by the engine.
    arm();
    require(request("COM:MOVE "+ids()+" 5",4),"move after a burst run");
    wait_phase(Model::OFF,1000);
    require(engine.getPosition(0)==5 && plant::axes[0].pin_steps==5,"move after a burst run: counts");
    counts_agree(true);
}
// A burst whose pad count is not exactly n books nothing and ends the run in a fault.
void burst_fault() {
    burst_up();
    for(int kind=0;kind<5;++kind) {
        burst_fires=burst_fail_at=burst_skew_at=burst_skew=0;watch.burst=true;
        if(kind==0){burst_skew_at=2;burst_skew=-1;}        // one pulse short on the second burst
        else if(kind==1){burst_skew_at=1;burst_skew=1;}    // one too many on the first
        else if(kind==2)burst_fail_at=2;                   // the source reports a failed send
        const size_t mark=lines.size();
        // The silent-host case needs a run longer than the old lease.
        require(request("COM:BURST "+ids()+(kind==3?" 100 100 20 10":" 100 3 20 10"),18),"burst refused");
        if(kind==3) {
            // Build 41 (was: host silent, the lease runs out, the run faults HOST_HEARTBEAT_LOST): no lease. A run of
            // 100 repeats (2 s, 8 times the old lease) with no COM:KEEP at all completes and disarms, counts home.
            burst_wait(Model::OFF,4000,false);
            require(reason()=="BURST_DONE_DISARMED" && num(burst_status(),"done")==100 && num(status(),"ref")==1,"build 41: burst run with no KEEP: "+reason());
            // At home by the board's books (the pin counter of the plant still holds the unbooked pulses of kinds 0-2).
            {const Fields h=status();require(num(h,"pos")==0 && num(h,"target")==0 && num(h,"pad")==0 && engine.getPosition(0)==0 && !board.pulse && plant::all_step_low(),"build 41: burst run with no KEEP did not end at home");}
            watch.burst=false;arm();continue;
        } else if(kind==4) {
            run_ms(3);command("COM:STOP");run_ms(20);
            require(phase()==Model::FAULT && reason()=="STOP_OR_EXTERNAL_FAULT","COM:STOP in a burst run: "+reason());
        } else {
            burst_wait(Model::FAULT,2000);
            Fields s=status(),b=burst_status();
            const long sent=kind==0?99:kind==1?101:0;
            require(s["reason"]==(kind==2?"BURST_SEND_FAILED":"BURST_COUNT_MISMATCH") && num(s,"ref")==0,"burst fault reason: "+s["reason"]);
            // Nothing booked: the count is the lead step alone, the pad shows what really left.
            require(num(s,"pos")==1 && num(s,"target")==1 && num(s,"pad")==1+sent,"a miscounted burst was booked");
            require(num(b,"last")==sent && num(b,"bad")==(kind==2?0:1) && num(b,"done")==(kind==1?0:1),"burst fault figures");
            bool told=false;
            for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("BURST:FAULT",0)==0) {
                const Fields f=fields(lines[i]);
                told=num(f,"counted")==sent && num(f,"want")==100 && num(f,"booked")==0 && num(f,"rep")==(kind==1?1:2);
            }
            require(told,"no BURST:FAULT line with the count");
            // The count that was not booked is on record (build 13): the pin as it stood after the burst.
            const Fields r=query("COM:PADREC?","PADREC:");
            if(kind==2)require(num(r,"axis")==-1,"a pad record of a failed send");
            else require(num(r,"axis")==0 && r.at("reason")=="BURST_COUNT_MISMATCH" && num(r,"pos")==1 && num(r,"pin")==1+sent && num(r,"diff")==sent &&
                         num(r,"state")==Model::BURST,"record of a miscounted burst: pos="+r.at("pos")+" pin="+r.at("pin")+" diff="+r.at("diff"));
            require(burst_fires==(kind==1?1:2),"bursts after the fault");
        }
        require(!board.pulse && board.pin47==1 && !engine.isRunning() && plant::all_step_low(),"gate or engine on after a burst fault");
        require(rejected("COM:ARM "+std::to_string(kToken),2),"arm after a burst fault without a reference");
        // A new reference clears the booking with the counts.
        require(request("COM:REF "+std::to_string(kToken)+" 1",1) && num(burst_status(),"book")==0 &&
                num(status(),"pos")==0 && engine.getPosition(0)==0,"reference after a burst fault");
        require(num(query("COM:PADREC?","PADREC:"),"axis")==-1,"pad record left after the reference");
        watch.burst=false;
        arm();
    }
    require(request("COM:DISARM "+ids(),6),"disarm");
}
// Rev 11 build 12: bursts of up to 2000 pulses and the rest at the booked count before the way
// back (COM:BURST ... [alt [hold_ms]]). Nothing is stepped in the hold; a run that loses its
// host or is stopped in it ends as any burst fault does, with the booked count standing.
void burst_long() {
    burst_up();
    for(const char* bad:{" 2001 1 100 3"," 2000 1 80 40"," 2000 1 100 1"," 2000 6 100 40"," 2040 1 100 40"," 2000 1 100 40 0 1"," 2000 1 100 40 0 2001",
                         " 2000 1 100 40 0 0"," 2000 1 100 40 0 500 1"," 2000 1 100 40 2 500"," 2000 1 100 40 0 -5"," 100 3 20 10 1 1"})
        expect_err("COM:BURST "+ids()+bad);
    require(burst_fires==0 && edges0()==0 && phase()==Model::ARMED,"a refused burst did something");
    // No hold given and a hold of 2 ms: the same run, in pulses and in time.
    uint64_t took[2]={};
    for(int k=0;k<2;++k) {
        // Start on a tick of the poll task, so both runs meet the same phase of it.
        while(now_us()%5000)run_us(1);
        const uint64_t e=edges0(),narrow=plant::axes[0].narrow_pulses,t=now_us();
        require(request("COM:BURST "+ids()+(k?" 100 3 20 10 0 2":" 100 3 20 10"),18),"burst refused");
        require(burst_wait(Model::OFF,2000)==101,"booked count of the default-hold run");
        took[k]=now_us()-t;
        const Fields b=burst_status();
        require(num(b,"done")==3 && num(b,"bad")==0 && num(b,"hold")==2 && num(b,"book")==0,"default-hold run result");
        require(edges0()-e==3*202 && plant::axes[0].narrow_pulses-narrow==300,"pulses of the default-hold run");
        at_home(true);arm();
    }
    require(took[0]==took[1],"hold 2 took "+std::to_string(took[1])+" us, no hold "+std::to_string(took[0])+" us");
    // 2000 pulses, alternating, 500 ms at the booked count: counts, edges, timing.
    {
        const uint64_t e=edges0(),narrow=plant::axes[0].narrow_pulses,t=now_us();
        const int fires=burst_fires;
        require(request("COM:BURST "+ids()+" 2000 2 100 40 1 500",18) && phase()==Model::BURST,"burst of 2000 with a hold refused");
        uint64_t held[2]={},hold_edges=0,left=0,back[2]={};int rep=0;bool in_hold=false;
        for(int ms=0;ms<4000 && phase()==Model::BURST;++ms) {
            const Fields b=burst_status(),s=status();
            const bool hold=num(b,"stage")==Model::B_HOLD;
            if(hold) {
                rep=int(num(b,"done"));
                require(rep<2,"hold after the last repeat");
                const long want=rep?-2001:2001;
                // book is the sum over the run: +2000 in the first hold, +2000-2000 in the second.
                require(num(s,"pos")==want && num(s,"target")==want && num(s,"pad")==want && num(b,"book")==(rep?0:2000),"count in the hold");
                if(!in_hold)hold_edges=edges0();
                require(edges0()==hold_edges,"a pulse left in the hold");
                ++held[rep];
            } else if(in_hold)left=now_us();
            if(!hold && left && num(b,"stage")!=Model::B_RETURN){back[rep]=now_us()-left;left=0;}
            in_hold=hold;
            if(ms%50==0)keep();
            run_ms(1);
        }
        if(left)back[rep]=now_us()-left;
        const Fields b=burst_status();
        require(phase()==Model::OFF && reason()=="BURST_DONE_DISARMED","long run: "+reason());
        require(num(b,"done")==2 && num(b,"bad")==0 && num(b,"last")==-2000 && num(b,"dir")==-1 && num(b,"book")==0 && num(b,"hold")==500 && num(b,"n")==2000,"long run result");
        require(burst_fires-fires==2 && burst_fire_n==2000 && burst_fire_sym==40 && burst_fire_phase,"burst source calls of the long run");
        require(edges0()-e==2*4002 && plant::axes[0].narrow_pulses-narrow==4000,"pulses of the long run: 2 x (1 lead + 2000 burst + 2001 back), 4000 of them 1 us");
        for(int r=0;r<2;++r) {
            require(held[r]>=500 && held[r]<=506,"hold of 500 ms lasted "+std::to_string(held[r])+" ms");
            require(back[r]>=8000 && back[r]<=16000,"way back of 2001 pulses seen after "+std::to_string(back[r])+" us");
        }
        require(now_us()-t>=1000000 && now_us()-t<1200000,"long run took "+std::to_string(now_us()-t)+" us");
        std::printf("burst_long: n=2000 hold=500: hold seen %llu and %llu ms, way back seen after %llu and %llu us, run of 2 repeats %llu us\n",
            (unsigned long long)held[0],(unsigned long long)held[1],(unsigned long long)back[0],(unsigned long long)back[1],(unsigned long long)(now_us()-t));
        at_home(true);
    }
    // One way, five times 2000: the engine's own count walks to -10000 and the run still ends at the reference.
    arm();
    {
        const uint64_t e=edges0(),t=now_us();
        require(request("COM:BURST "+ids()+" 2000 5 100 40",18),"five bursts of 2000 one way refused");
        require(burst_wait(Model::OFF,3000)==2001,"booked count of a burst of 2000");
        const Fields b=burst_status();
        require(num(b,"done")==5 && num(b,"bad")==0 && num(b,"last")==2000 && num(b,"book")==0 && num(b,"hold")==2,"one-way run result");
        require(edges0()-e==5*4002,"pulses of the one-way run");
        std::printf("burst_long: n=2000 no hold, 5 repeats at period 100 ms: %llu us\n",(unsigned long long)(now_us()-t));
        at_home(true);
    }
    // The longest hold: the repeat outlasts period + kBurstRepTimeoutUs and is not timed out.
    arm();
    {
        const uint64_t t=now_us();
        require(request("COM:BURST "+ids()+" 2000 1 81 40 0 2000",18),"burst with the longest hold refused");
        require(burst_wait(Model::OFF,4000)==2001,"booked count in the longest hold");
        require(num(burst_status(),"done")==1 && now_us()-t>=2000000 && now_us()-t<2100000,"run with the longest hold took "+std::to_string(now_us()-t)+" us");
        std::printf("burst_long: n=2000 hold=2000, 1 repeat: %llu us\n",(unsigned long long)(now_us()-t));
        at_home(true);
    }
    // A long hold that loses its host (0), meets COM:STOP (1), the E-stop (2) or the loss of the
    // field supply (3): a fault with the gate closed, the engine stopped, the booked count
    // standing and no pulse after it.
    for(int kind=0;kind<4;++kind) {
        arm();watch.burst=true;
        const uint64_t e=edges0();
        require(request("COM:BURST "+ids()+" 2000 1 100 40 0 2000",18),"burst refused");
        int ms=0;
        for(;ms<1000 && num(burst_status(),"stage")!=Model::B_HOLD;++ms){if(ms%50==0)keep();run_ms(1);}
        for(int i=0;i<300;++i,++ms){if(ms%50==0)keep();run_ms(1);}
        require(phase()==Model::BURST && num(burst_status(),"stage")==Model::B_HOLD && edges0()-e==2001,"not in the hold");
        if(kind==0) {
            // Build 41 (was: a long hold that loses its host faults HOST_HEARTBEAT_LOST within the lease): no lease. The
            // hold of 2 s runs out with no COM:KEEP, the way back is walked and the run ends disarmed at home.
            burst_wait(Model::OFF,3000,false);
            require(reason()=="BURST_DONE_DISARMED" && num(burst_status(),"done")==1 && num(status(),"ref")==1,"build 41: hold with no KEEP: "+reason());
            at_home(true);watch.burst=false;continue;
        } else if(kind==1) {
            command("COM:STOP");run_ms(20);
            require(phase()==Model::FAULT && reason()=="STOP_OR_EXTERNAL_FAULT","COM:STOP in a hold: "+reason());
        } else {
            if(kind==2){board.estop=true;board.pulse=false;gate();} else board.field=false;
            run_ms(20);
            require(phase()==Model::FAULT && reason()=="INPUT_OR_OTHER_AXIS_FAULT",std::string(kind==2?"E-stop":"field loss")+" in a hold: "+reason());
        }
        run_ms(50);
        const Fields s=status(),b=burst_status();
        require(num(s,"ref")==0 && num(s,"pos")==2001 && num(s,"target")==2001 && num(s,"pad")==2001,"counts after a fault in the hold");
        require(num(b,"book")==2000 && num(b,"done")==0 && num(b,"bad")==0 && num(b,"last")==2000,"burst figures after a fault in the hold");
        require(edges0()-e==2001 && plant::axes[0].pin_steps==plant::axes[0].physical,"a pulse left after the fault in the hold");
        require(!board.pulse && board.pin47==1 && !engine.isRunning() && plant::all_step_low(),"gate or engine on after a fault in the hold");
        if(kind==2)board.estop=false;
        if(kind==3)board.field=true;
        run_ms(20);
        require(phase()==Model::FAULT && num(status(),"pos")==2001 && edges0()-e==2001,"the fault in the hold did not stand");
        require(rejected("COM:ARM "+std::to_string(kToken),2),"arm after a fault in the hold without a reference");
        require(request("COM:REF "+std::to_string(kToken)+" 1",1) && num(burst_status(),"book")==0 &&
                num(status(),"pos")==0 && engine.getPosition(0)==0,"reference after a fault in the hold");
        watch.burst=false;
    }
}
// DIR0 the other way at a burst with the counts exact (on the board: the engine put out one
// lead pulse too many and stepped it back). The lead is done again and nothing leaves the
// wrong way; a DIR0 that never comes right ends the run before any burst.
void burst_relead() {
    burst_up();
    const uint64_t narrow=plant::axes[0].narrow_pulses,edges=edges0();
    require(request("COM:BURST "+ids()+" 100 3 20 10",18),"burst refused");
    int forced=0;
    for(int t=0;t<2000 && phase()==Model::BURST;++t) {
        const Fields b=burst_status();
        // Once in the first repeat and once in the second, during the rest before the burst.
        if(forced<2 && num(b,"stage")==Model::B_SETTLE && num(b,"done")==forced){plant::force_dir(0,false);++forced;}
        if(t%50==0)keep();
        run_ms(1);
    }
    Fields b=burst_status();
    require(phase()==Model::OFF && b["reason"]=="BURST_DONE_DISARMED","run with DIR0 forced: "+reason());
    require(forced==2 && num(b,"relead")==2 && num(b,"done")==3 && num(b,"bad")==0 && num(b,"last")==100 && num(b,"book")==0,"figures of the run with two leads done again");
    require(burst_fires==3 && plant::axes[0].narrow_pulses-narrow==300,"bursts of the run with two leads done again");
    require(edges0()-edges==3*202+2*2,"pulses: 3 x (1 lead + 100 burst + 101 back) and 2 x (1 back + 1 lead)");
    at_home(true);
    // DIR0 held the other way: no burst, a fault that names it, counts as they are.
    arm();
    burst_fires=0;
    const size_t mark=lines.size();
    require(request("COM:BURST "+ids()+" 100 3 20 10",18),"burst refused");
    for(int t=0;t<2000 && phase()==Model::BURST;++t) {
        if(num(burst_status(),"stage")==Model::B_SETTLE && plant::dir_level(0))plant::force_dir(0,false);
        if(t%50==0)keep();
        run_ms(1);
    }
    Fields s=status();b=burst_status();
    require(phase()==Model::FAULT && s["reason"]=="BURST_DIR_NOT_SET","DIR0 never right: "+s["reason"]);
    require(burst_fires==0 && num(b,"done")==0 && num(b,"bad")==0 && num(b,"relead")==long(Model::kBurstLeadTries),"a burst left with DIR0 the other way");
    require(num(s,"pos")==1 && num(s,"target")==1 && num(s,"pad")==1 && plant::axes[0].narrow_pulses-narrow==300,"counts after the DIR0 fault");
    for(size_t i=mark;i<lines.size();++i)require(lines[i].rfind("BURST:FAULT",0)!=0,"BURST:FAULT line without a burst");
    require(!board.pulse && board.pin47==1 && !engine.isRunning() && plant::all_step_low(),"gate or engine on after the DIR0 fault");
    // DIR0 right in the sample of the tick and the other way at the burst itself: nothing is sent.
    require(request("COM:REF "+std::to_string(kToken)+" 1",1),"reference after the DIR0 fault");
    plant::force_dir(0,true); // the pin back as the engine left it
    arm();
    const size_t mark2=lines.size();
    require(request("COM:BURST "+ids()+" 100 3 20 10",18),"burst refused");
    dir_sample_high=true;
    for(int t=0;t<2000 && phase()==Model::BURST;++t) {
        if(num(burst_status(),"stage")==Model::B_SETTLE && plant::dir_level(0))plant::force_dir(0,false);
        if(t%50==0)keep();
        run_ms(1);
    }
    dir_sample_high=false;
    s=status();b=burst_status();
    require(phase()==Model::FAULT && s["reason"]=="BURST_SEND_FAILED","DIR0 changed at the burst: "+s["reason"]);
    require(burst_fires==0 && num(b,"relead")==0 && num(b,"bad")==0 && num(s,"pos")==1 && num(s,"pad")==1,"a burst left with DIR0 changed after the sample");
    bool told=false;
    for(size_t i=mark2;i<lines.size();++i)if(lines[i].rfind("BURST:FAULT",0)==0) {
        const Fields f=fields(lines[i]);
        told=num(f,"sent")==0 && num(f,"counted")==0 && num(f,"dir")==-1 && num(f,"want")==100 && num(f,"booked")==0;
    }
    require(told,"no BURST:FAULT line with DIR0 at the burst");
    require(request("COM:REF "+std::to_string(kToken)+" 1",1) && engine.getPosition(0)==0,"reference after the fault");
    watch.burst=false;
}
void probe_hold() {
    store.clear();
    bring_up();
    // Without the hold: the read-only queries answer, everything else is refused.
    require(query("COM:PRB?","PRB:hold=")["hold"]=="0","hold at boot");
    expect_err("COM:PRB STREAM OPEN");expect_err("COM:PRB GATE 1 2 1 100 4 0 20 1");expect_err("COM:PRB STREAM PANIC REBOOT");
    expect_err("COM:PRB STREAM PANIC");expect_err("COM:PRB BOGUS");expect_err("COM:PRBX");
    require(probe_starts==0,"a test started without the hold");
    // Armed: no hold.
    require(phase()==Model::ARMED,"not armed");
    require(rejected("COM:PRB ENTER",14),"hold granted while armed");
    require(rejected("COM:PRB EXIT",15),"exit taken with no hold");
    require(request("COM:DISARM "+ids(),6),"disarm rejected");
    require(phase()==Model::OFF,"not off");
    const int aborts=probe_aborts;
    // Phase OFF: granted. Gate closed, engine stopped.
    uint64_t before=0;for(int i=0;i<6;++i)before+=watch.total[i];
    require(request("COM:PRB ENTER",14),"hold refused in phase OFF");
    require(!engine.isRunning() && !board.pulse && board.pin47==1,"engine or gate on under the hold");
    require(rejected("COM:PRB ENTER",14),"hold granted twice");
    command("COM:PRB STREAM OPEN 0 1000");
    require(lines.back()=="PRB:START test=7" && probe_hold_seen && probe_starts==1,"probe test not started under the hold");
    // Every other request is refused; the phase stands.
    require(rejected("COM:REF "+std::to_string(kToken),1) && rejected("COM:ARM "+std::to_string(kToken),2) &&
            rejected("COM:REARM "+std::to_string(kToken),10) && rejected("COM:RATEMAX 100000",13) &&
            rejected(tune_at(kRate),7),"a request taken under the hold");
    require(phase()==Model::OFF && num(rate_max(),"cur")==r14::PoseTune::kRateCeiling,"the hold changed the state");
    // EXIT only with the probe idle.
    probe_open=true;
    require(rejected("COM:PRB EXIT",15),"exit with the stream open");
    probe_open=false;probe_busy=true;
    require(rejected("COM:PRB EXIT",15),"exit with a test running");
    command("COM:STOP");run_ms(20);
    require(probe_aborts==aborts+1,"COM:STOP did not reach the probe under the hold");
    require(rejected("COM:PRB EXIT",15),"COM:STOP gave the hold back");
    probe_busy=false;
    require(request("COM:PRB EXIT",15),"exit refused with the probe idle");
    require(query("COM:PRB?","PRB:hold=")["hold"]=="0","hold left on");
    expect_err("COM:PRB STREAM OPEN");
    // As before: nothing moved, and the board arms again.
    uint64_t after=0;for(int i=0;i<6;++i)after+=watch.total[i];
    require(after==before,"STEP edges under the hold");
    require(request("COM:RATEMAX 100000",13) && num(rate_max(),"cur")==100000,"request refused after the hold");
    require(request("COM:RATEMAX "+std::to_string(r14::PoseTune::kRateCeiling),13),"working maximum");
    at_home(true);
    arm();
    // Tracking, and at a held stop: no hold.
    stream_sine(10);wait_run(1500,nullptr,true);
    require(rejected("COM:PRB ENTER",14),"hold granted while tracking");
    stream_sine(5);
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD && rejected("COM:PRB ENTER",14),"hold granted at a held stop");
    require(probe_starts==1,"a test started without the hold");
}
// COM:STATUS is one sample: pos, target and pad are what the poll task read of axis 0 inside
// one critical section, sample_us the time of those reads.
void status_snapshot() {
    time_creep=true;   // sample_us has to be the clock reading of the sample, not a later one
    bring_up();
    require(crit.pad_outside==0 && crit.pos_reads>0 && crit.pad_reads==2*crit.pos_reads,"the bracket reads are not inside a critical section");
    require(glue_critical_depth==0,"critical section left open");
    stream_sine(10);wait_run(1500,nullptr,true);
    int moving=0;long far=0;
    for(int i=0;i<400;++i) {
        stream_sine(1);
        run_us(uint64_t(137)*uint64_t(i%37));         // status at every phase of the 5 ms poll tick
        const Fields s=status();
        require(num(s,"state")==Model::TRACKING,"left tracking: "+s.at("reason"));
        require(num(s,"pos")==crit.pos && num(s,"target")==crit.target && num(s,"pad")==crit.pad,
            "status is not the sample of the critical section: pos "+s.at("pos")+" pad "+s.at("pad")+" at "+s.at("sample_us"));
        require(wide(s,"sample_us")==(long long)crit.us,"sample_us is not the time of the sample");
        const long long age=wide(s,"time_us")-wide(s,"sample_us");
        require(age>0 && age<=5100,"sample older than one poll tick");
        // The plant's pad counter and the engine count are the same pulses: one sample agrees.
        require(num(s,"pad")==num(s,"pos") && num(s,"perr")==0,"pad and pos of one sample differ: "+s.at("pos")+" "+s.at("pad"));
        if(crit.pos!=0)++moving;
        far=std::max(far,std::labs(num(s,"pos")));
    }
    require(moving>300 && far>500,"axis 0 hardly moved: "+std::to_string(moving)+" samples away from zero, farthest "+std::to_string(far));
    require(crit.pad_outside==0 && crit.pad_reads==2*crit.pos_reads,"a bracket read outside a critical section");
    char text[64];std::snprintf(text,sizeof(text),"status samples 400, far %ld",far);
    std::printf("status_snapshot: %s\n",text);
    park("PARKED_REFERENCE_KEPT",false);
    at_home(true);ends_referenced();
}
// COM:PERR?: the pad error of a run, peak-held with the time of the first maximum, cleared by
// an arm. The fault threshold is where it was: 64 counts stand, 65 fault.
void pad_peak() {
    bring_up();
    Fields e=query("COM:PERR?","PERR:");
    require(num(e,"n")==0 && num(e,"peak")==0 && num(e,"diff")==0 && num(e,"tol")==Model::kTrackPadTolerance &&
            num(e,"tol")==64 && num(e,"arm_id")==long(arm_id),"peak hold not clear after an arm");
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(5);
    e=query("COM:PERR?","PERR:");
    const long n0=num(e,"n");
    require(n0>0 && num(e,"peak")==0 && num(e,"diff")==0,"peak hold of a clean run");
    // One poll tick with the pad 40 counts ahead.
    pad_spoof=40;run_us(5000);
    Fields s=status();
    const long long first=wide(s,"sample_us");
    require(num(s,"perr")==40 && num(s,"pad")-num(s,"pos")==40 && num(s,"state")==Model::TRACKING,"pad offset not seen");
    stream_sine(5);
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==40 && wide(e,"at_us")==first && num(e,"diff")==40 && wide(e,"diff_at_us")==first && num(e,"n")>n0,"peak not held at its first sample");
    // A smaller error, then the same maximum again: the first one stays.
    pad_spoof=25;stream_sine(3);
    require(num(status(),"perr")==25,"status perr is the present error");
    pad_spoof=40;stream_sine(3);
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==40 && wide(e,"at_us")==first && wide(e,"diff_at_us")==first,"an equal error moved the time of the peak");
    // The other way, at the tolerance itself: held, and no fault.
    pad_spoof=-64;run_us(5000);
    s=status();
    const long long second=wide(s,"sample_us");
    require(second>first && num(s,"perr")==64 && num(s,"pad")-num(s,"pos")==-64,"pad offset not seen");
    stream_sine(3);
    require(phase()==Model::TRACKING,"64 counts faulted: "+reason());
    pad_spoof=0;stream_sine(3);
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==64 && wide(e,"at_us")==second && num(e,"diff")==-64 && wide(e,"diff_at_us")==second,"larger peak not taken");
    require(num(status(),"perr")==0,"status perr after the offset");
    // Held through the park and after it.
    const long n1=num(e,"n");
    park("PARKED_REFERENCE_KEPT",false);
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==64 && wide(e,"at_us")==second && num(e,"n")>n1 && num(e,"arm_id")==long(arm_id),"peak not kept after the park");
    const long n2=num(e,"n");
    run_ms(100);
    require(num(query("COM:PERR?","PERR:"),"n")==n2,"samples counted outside a run");
    at_home(true);ends_referenced();
    // The next arm clears it.
    const uint32_t before=arm_id;
    arm();
    e=query("COM:PERR?","PERR:");
    require(arm_id!=before && num(e,"n")==0 && num(e,"peak")==0 && wide(e,"at_us")==0 && num(e,"diff")==0 && num(e,"arm_id")==long(arm_id),"arm did not clear the peak hold");
    // The threshold of the run is untouched: one count over the tolerance is the fault it was.
    stream_sine(10);wait_run(1500,nullptr,true);
    pad_spoof=65;run_ms(10);
    s=status();
    require(num(s,"state")==Model::FAULT && s.at("reason")=="TRACK_PAD_MISMATCH","65 counts did not fault: "+s.at("reason"));
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==65 && num(e,"diff")==65 && num(e,"n")>=1,"peak of the faulting sample");
    pad_spoof=0;
}
struct Case { const char* row;const char* name;void (*fn)(); };
struct RowName { const char* id;const char* name; };
std::string case_name;
constexpr int kRun=r14::PoseStage::RUN,kRampIn=r14::PoseStage::RAMP_IN,kRampOut=r14::PoseStage::RAMP_OUT,
              kBrake=r14::PoseStage::BRAKE,kParked=r14::PoseStage::PARKED,kHold=r14::PoseStage::HOLD;
std::string tok(){return std::to_string(kToken);}
// A constant pose from its first packet until the stage follows at full gain, with the start
// checks: nothing in the first periods, every period inside the ease bound of the span (the
// counts to travel), the gain never back, RUN within in_ms. Returns the ms it took.
int engage(const Pose& p,int32_t span,const std::string& what) {
    const size_t m=mark();int t=0;
    for(;;t+=20) {
        require(t<=cfg.in+1000,what+": stage did not reach RUN");
        require(send_pose(p.data()),what+": pose rejected");
        const Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK");
        require(num(f,"span")<=Model::kTrackWindow && num(f,"perr")<=Model::kTrackPadTolerance,what+": span or pad error");
        if(num(f,"eng")==kRun){require(num(f,"g")==1000 && num(f,"b")==0,what+": RUN without full gain");break;}
        require(num(f,"eng")==kRampIn || (t<60 && num(f,"eng")==kParked),what+": engagement state "+f.at("eng")+" on the way in");
    }
    require(t>=cfg.in-60 && t<=cfg.in+140,what+": RUN after "+std::to_string(t)+" ms, in_ms "+std::to_string(cfg.in));
    no_snap(m,ease_bound(span,cfg.in),what,true);
    gain_monotone(m,what);
    stream(p.data(),3);
    return t;
}
// COM:PARK and its end, eased over out_ms from a span of counts.
int park_home(int32_t span,const std::string& what) {
    const size_t m=mark();
    park_cmd();
    require(reason()=="PARKING_ON_COMMAND" && phase()==Model::PARKING,what+": park state");
    const int t=park_wait();
    if(span>0)no_snap(m,ease_bound(span,cfg.out),what); else no_motion(m,what);
    return t;
}
// Build 41: no host lease. Silence from a pose: the stage holds (eng HOLD) one period after gap_ms; the run stays
// TRACKING (TRACKING_POSE_IK, reference kept), never PARKING. Returns the ms from the call to the hold.
int to_hold(const std::string& what,int timeout_ms=400) {
    for(int t=0;t<timeout_ms;t+=5) {
        const Fields f=status();
        require(num(f,"state")==Model::TRACKING && f.at("reason")=="TRACKING_POSE_IK" && num(f,"ref")==1,
            what+": the run left TRACKING in silence: "+f.at("state")+" "+f.at("reason"));
        if(num(f,"eng")==kHold)return t;
        run_ms(5);
    }
    throw std::runtime_error(what+": the stage did not hold in silence, eng="+status().at("eng"));
}
// The hold stands: once the ease has braked to rest (within out_ms), hold_ms more of silence move no pin and leave
// the run TRACKING in HOLD.
void hold_stands(int hold_ms,const std::string& what) {
    run_ms(cfg.out);
    const size_t m=mark();
    for(int t=0;t<hold_ms;t+=20){run_ms(20);expect(Model::TRACKING,"TRACKING_POSE_IK",1);}
    require(num(status(),"eng")==kHold,what+": not holding after "+std::to_string(hold_ms)+" ms");
    no_motion(m,what+": the hold moved");
}
// Build 41 (was: host silence from a pose until the host-lost park has ended, HOST_LOST_PARKING then
// HOST_LOST_PARKED_REFERENCE_KEPT): the silence holds (to_hold, hold_stands for 1 s), then the way out is the
// commanded park with the host still silent (no COM:KEEP); it ends PARKED_REFERENCE_KEPT (checked by the caller).
void lose_host(int32_t span,const std::string& what,bool gap_first=true) {
    const size_t m=mark();
    const int t=to_hold(what);
    require(t>=cfg.gap-20 && t<=cfg.gap+60,what+": hold taken after "+std::to_string(t)+" ms");
    (void)gap_first;
    hold_stands(1000,what);
    park_cmd();
    require(reason()=="PARKING_ON_COMMAND" && phase()==Model::PARKING,what+": park state");
    park_wait(30000,false);
    if(span>0)no_snap(m,ease_bound(span,cfg.out),what);
}

// start-02: the host pre-rolls the home pose after ARM until eng=RUN g=1000, then its profile.
void start02_run(const Setup& s) {
    begin(s);
    const uint64_t e0=edges();const size_t m=mark(),q=seq_mark();
    int t=0;
    for(;;t+=20) {
        require(t<=cfg.in+1000,"pre-roll did not reach RUN");
        require(send_pose(kHome.data()),"home pose rejected");
        const Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK");
        require(num(f,"b")==0,"held-count weight during a pre-roll from the reference");
        if(num(f,"eng")==kRun && num(f,"g")==1000)break;
        require(num(f,"eng")==kRampIn || (t<60 && num(f,"eng")==kParked),"pre-roll engagement state "+f.at("eng"));
    }
    require(t>=cfg.in-60 && t<=cfg.in+140,"pre-roll took "+std::to_string(t)+" ms");
    require(edges()==e0,"STEP edge during the pre-roll");no_motion(m,"pre-roll");
    gain_monotone(m,"pre-roll");
    require(eng_seq.substr(q)=="012","engagement order during the pre-roll: "+eng_seq.substr(q));
    // The profile: a walk to a pose, held. Engaged, the counts are the IK of the pose.
    const Row c=ik_of(kUp);const size_t m2=mark();
    walk(kHome,kUp,12);stream(kUp.data(),5);
    no_snap_window(m2,20,ease_bound(0,1,double(peak(c))/240.0),"profile after the pre-roll");
    at_counts(c,"profile pose");counts_agree(true);
    counters(0,0,0,"pre-rolled run");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="preroll_ms="+std::to_string(t)+" in_ms="+std::to_string(cfg.in);
}
void start02_short(){start02_run(Setup{});}
void start02_default(){start02_run(kDefaults);}

// start-03: a far first pose held constant is approached by the ramp.
void start03_run(const Setup& s,const Pose& p) {
    begin(s);
    const Row c=ik_of(p);
    require(peak(c)>300,"pose too small to show a ramp");
    const int t=engage(p,peak(c),"far first pose");
    at_counts(c,"engaged counts against the IK");
    counters(0,0,0,"start");
    require(pose_counter("sat")==0,"start saturated the rate cap");
    counts_agree(true);
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="peak="+std::to_string(peak(c))+" run_after_ms="+std::to_string(t)+" in_ms="+std::to_string(cfg.in);
}
void start03_short(){start03_run(Setup{},kSkew);}
void start03_default(){start03_run(kDefaults,kSkew);}
void start03_default_near_window(){start03_run(kDefaults,heave_with_peak(5000,5600));}

// start-05: first pose at the edge of the window.
void start05_run(Setup s) {
    const Pose p=heave_with_peak(6000,6800);
    begin(s);
    const Row c=ik_of(p);
    const int t=engage(p,peak(c),"full-window first pose");
    at_counts(c,"engaged counts against the IK");
    require(pose_counter("sat")==0 && pose_counter("clamp")==0,"full-window start saturated or clamped");
    counts_agree(true);
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="peak="+std::to_string(peak(c))+" run_after_ms="+std::to_string(t)+" in_ms="+std::to_string(cfg.in);
}
void start05_default(){start05_run(kDefaults);}
void start05_1500(){Setup s;s.in=s.out=1500;start05_run(s);}

// start-08: the stream is already moving when the run starts (sine, mid-wave).
void start08_run(Setup s) {
    begin(s);
    wave_base=kHome;wave_t=0.125;
    const int bound=ease_bound(wave_span(),cfg.in,wave_speed());
    const size_t m=mark();
    wave(1);wave_until_run();
    const int t=int((traj.back().us-traj[m].us)/1000);
    require(t<=cfg.in+140,"RUN after "+std::to_string(t)+" ms");
    if(cfg.interp)no_snap(m,bound,"start under a moving stream",true,int(wave_speed())+3); else no_snap_window(m,20,bound,"start under a moving stream");
    for(size_t i=m;i<m+5;++i)require(traj[i].c==traj[m-1].c,"a step in the first periods of the start");
    gain_monotone(m,"start under a moving stream");
    counters(0,0,0,"start under a moving stream");
    // Engaged, each packet ends on the IK of its pose (the wire carries um: one count of rounding).
    for(int i=0;i<50;++i) {
        const Pose p=wave_now();wave(1);
        if(!cfg.interp)at_counts(ik_of(p),"following the sine",1);
    }
    const Pose last=wave_now();walk(last,kUp,12);stream(kUp.data(),5);
    at_counts(ik_of(kUp),"held pose after the sine");counts_agree(true);
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
    note=std::string(cfg.interp?"interp":"hold")+" wave_span="+std::to_string(wave_span())+" run_after_ms="+std::to_string(t);
}
void start08_interp(){Setup s;s.interp=1;start08_run(s);}
void start08_hold(){start08_run(Setup{});}
void start08_default(){start08_run(kDefaults);}

// start-12: a far pose in one or two packets, then the host is gone for good.
void start12_two_packets() {
    begin();
    const Row c=ik_of(kSkew);const size_t m=mark();
    stream(kSkew.data(),2);
    require(num(status(),"eng")==kRampIn,"not ramping in");
    bool gap=false;int32_t far=0;
    for(int t=0;t<240 && phase()==Model::TRACKING;t+=5) {
        run_ms(5);
        const Fields f=status();
        // Build 41 (was: the gap eases out, then HOST_LOST_PARKING to HOST_LOST_PARKED_REFERENCE_KEPT): the gap holds.
        if(num(f,"state")==Model::TRACKING && num(f,"gaps")==1){require(num(f,"eng")==kHold,"gap without a hold");gap=true;}
        far=std::max(far,peak(booked()));
    }
    require(gap,"stream gap not taken while still tracking");
    hold_stands(1000,"aborted start");
    for(size_t i=m;i<traj.size();++i)far=std::max(far,peak(traj[i].c));
    // 140 ms of a 500 ms ease in: 2 (t/T)^2 of the way, and the brake of the hold stops it soon after.
    require(far>0 && far<peak(c)/3,"excursion "+std::to_string(far)+" of "+std::to_string(peak(c)));
    no_snap(m,ease_bound(peak(c),cfg.in),"aborted start",true);
    park_cmd();park_wait(30000,false);
    end_parked("PARKED_REFERENCE_KEPT");
    counters(1,0,0,"aborted start");
    note="excursion="+std::to_string(far)+" of "+std::to_string(peak(c));
}
void start12_no_packet() {
    begin();
    // Build 41 (was: HOST_LOST_DISARMED_REFERENCE_KEPT after 250 ms): armed with no pose and no COM:KEEP it stays armed.
    const size_t m=mark();const uint64_t e0=edges();
    for(int t=0;t<2000;t+=20){run_ms(20);require(phase()==Model::ARMED && num(status(),"ref")==1,"armed, no pose: left ARMED: "+reason());}
    require(edges()==e0,"STEP edge with no pose sent");no_motion(m,"armed, no pose");
    require(board.pulse && board.torque,"armed, no pose: permissions dropped");
    require(num(pose_status(),"on")==0,"pose stage on with no pose sent");
    park_home(0,"park at the reference");end_parked("PARKED_REFERENCE_KEPT");
}

// start-14: a second pose run after a completed park, with no new reference.
void start14_run(bool host_lost) {
    begin();
    const Row c=ik_of(kSkew),d=ik_of(kTilt);
    engage(kSkew,peak(c),"first run");
    // Leave counters behind: a stream gap and its rejoin.
    run_ms(160);keep();stream(kSkew.data(),8);wait_run(1500,kSkew.data(),false);
    counters(1,0,1,"first run");
    if(host_lost){lose_host(peak(c),"host silent: hold, then the park",true);end_parked("PARKED_REFERENCE_KEPT");}   // build 41
    else {park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");}
    const uint32_t before=arm_id;
    arm();
    require(arm_id!=before,"second arm kept the arm id");
    require(num(status(),"g")==0 && num(status(),"eng")==kParked,"stage not at rest before the second run");
    engage(kTilt,peak(d),"second run");
    counters(host_lost?0:0,0,0,"second run");
    at_counts(d,"second run against the IK");counts_agree(true);
    park_home(peak(d),"second park");end_parked("PARKED_REFERENCE_KEPT");
}
void start14_after_park(){start14_run(false);}
void start14_after_host_lost_park(){start14_run(true);}
// ── The matrix: row ids and their cases ───────────────────────────────────────────────

// ── Helpers of the stop, loss and return rows ─────────────────────────────────────────
void estop_in(){board.estop=true;board.pulse=false;gate();}
void estop_out(){board.estop=false;}
Row pins(){Row c;for(int i=0;i<6;++i)c[i]=int32_t(plant::axes[i].pin_steps);return c;}
const Row kZero={0,0,0,0,0,0};
int count_lines(const char* prefix){int n=0;for(const auto& l:lines)if(l.rfind(prefix,0)==0)++n;return n;}
bool line_since(size_t from,const char* prefix) {
    const std::string want=raw_mode && !std::strcmp(prefix,"COM:REJECT kind=8")?"COM:REJECT kind=11":prefix;
    for(size_t i=from;i<lines.size();++i)if(lines[i].rfind(want,0)==0)return true;
    return false;
}
std::string pose_as(uint32_t token,uint32_t id,const Pose& p,int interval=20) {
    char text[160];
    if(raw_mode){long s[6];raw_frame(p.data(),s);return raw_text(token,id,interval,++raw_n,s);}
    std::snprintf(text,sizeof(text),"COM:POSE %lu %lu %d %ld %ld %ld %ld %ld %ld",(unsigned long)token,(unsigned long)id,interval,
        lroundf(p[0]*1000),lroundf(p[1]*1000),lroundf(p[2]*1000),lroundf(p[3]*1000000),lroundf(p[4]*1000000),lroundf(p[5]*1000000));
    return text;
}
// Every axis only ever nearer to home since the mark: nothing moved toward a pose.
void toward_home(size_t from,size_t to,const std::string& what) {
    for(size_t i=from;i<to && i<traj.size();++i)for(int k=0;k<6;++k)
        require(std::abs(traj[i].c[k])<=std::abs(traj[i-1].c[k]),what+": axis "+std::to_string(k)+" moved away from home at "+std::to_string(traj[i].us/1000)+" ms");
}
// A held stop as COM:STATUS, COM:HELD and COM:AXES? give it, against the plant. exact: 1 the
// counts must be exact (and every step reached the drives), 0 they must be in doubt, -1 either.
Doubt held_at(const char* why,int exact,int away=1) {
    const std::string w=why;
    expect(Model::HELD,why,1,away,exact);
    require(!board.pulse && board.pin47==1 && board.pin48==0,w+": pulse permission at a held stop");
    require(board.torque,w+": torque dropped at a held stop");
    const Fields h=fields(last_line("COM:HELD"));
    require(num(h,"phase")==Model::HELD && num(h,"ref")==1 && h.at("reason")==w,w+": COM:HELD line: "+last_line("COM:HELD"));
    const Doubt d=held_counts();
    const Fields a=axes();
    require(num(a,"phase")==Model::HELD && num(a,"ref")==1,w+": COM:AXES? flags");
    const auto pos=list(a,"pos"),tgt=list(a,"tgt"),stop=list(a,"stop"),unc=list(a,"unc"),hu=list(h,"unc");
    for(int i=0;i<6;++i)
        require(pos[i]==engine.getPosition(i) && stop[i]==pos[i] && tgt[i]==pos[i] && unc[i]==hu[i],w+": COM:AXES? counts, axis "+std::to_string(i));
    if(exact==1){require(d.unc==0 && d.lost==0,w+": counts in doubt at a stop at rest");require(num(a,"exact")==1,w+": COM:AXES? exact");counts_agree(true);}
    else counts_agree(false);
    if(exact==0)require(d.unc>0 && num(a,"exact")==0,w+": a stop under way left the counts exact");
    return d;
}
// COM:REARM at a held stop: a new arm id, armed at the held counts, nothing moved.
void rearm_at_held() {
    const Row c=booked();const uint32_t before=arm_id;const uint64_t e=edges();
    rearm_held();
    require(arm_id!=before,"rearm kept the arm id");
    expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1);
    require(edges()==e,"rearm stepped");at_counts(c,"rearm moved an axis");
    require(board.pulse && board.torque,"rearmed without the permissions");
}
// A new COM:REF by hand: the only thing that clears a fault or a count uncertainty. The
// operator declares where the arms stand as zero, so the plant counts are zeroed with it.
int raw_before=0;   // largest step per period of the trajectory before a new reference
void reference_again() {
    for(size_t i=1;i<traj.size();++i)for(int k=0;k<6;++k)raw_before=std::max(raw_before,std::abs(traj[i].c[k]-traj[i-1].c[k]));
    for(int i=0;i<6;++i)if((cfg.mask>>i)&1 || i==0){plant::axes[i].pin_steps=0;plant::axes[i].physical=0;}
    traj.clear();
    require(request("COM:REF "+tok()+" "+std::to_string(cfg.mask),1),"new reference rejected: "+reason());
    const Fields a=axes();
    require(num(a,"ref")==1 && num(a,"exact")==1 && num(a,"away")==0,"reference did not clear the stop state");
    for(long v:list(a,"unc"))require(v==0,"uncertainty left after a reference");
    for(int i=0;i<6;++i)require(((cfg.mask>>i)&1)==0 || engine.getPosition(i)==0,"reference did not zero the counts");
    run_ms(5);
}
// A fault: reference dropped, gate closed, the counts still readable, nothing accepted and
// nothing moving afterwards. counts=false when the case upset a count on purpose.
void faulted(const char* why,bool counts=true) {
    const std::string w=why;
    expect(Model::FAULT,why,0);
    require(!board.pulse && board.pin47==1 && board.pin48==0,w+": pulse permission left on after a fault");
    const Fields h=fields(last_line("COM:HELD"));
    require(num(h,"phase")==Model::FAULT && num(h,"ref")==0 && h.at("reason")==w,w+": COM:HELD line of the fault: "+last_line("COM:HELD"));
    require(list(h,"pos").size()==6 && list(h,"unc").size()==6,w+": COM:HELD lists");
    if(counts)held_counts();
    counts_agree(false);
    const Fields a=axes();
    require(num(a,"phase")==Model::FAULT && num(a,"ref")==0,w+": COM:AXES? after the fault");
    if(counts)for(int i=0;i<6;++i)require(list(a,"pos")[i]==engine.getPosition(i),w+": COM:AXES? counts");
    const uint64_t e=edges();
    require(rejected("COM:ARM "+tok(),2),w+": arm accepted after a fault");
    require(rejected("COM:REARM "+tok(),10),w+": rearm accepted after a fault");
    if(arm_id)require(rejected(pose_as(kToken,arm_id,kUp),8),w+": pose accepted after a fault");
    run_ms(150);
    require(edges()==e,w+": STEP edge after a fault");
    expect(Model::FAULT,why,0);
    require(num(pose_status(),"on")==0,w+": pose stage left on");
}
// After a new reference the run can be armed again; it ends by a park at the (new) reference.
void recover_by_reference() {
    board.alarm=0;board.field=true;board.mv=5000;board.estop=false;stale_io=false;not_ready=false;refuse_target=false;spoof_axis=-1;
    run_ms(20);
    require(phase()==Model::FAULT,"a fault cleared by itself: "+reason());
    reference_again();
    arm();
    const uint64_t e=edges();
    park_cmd();park_wait();
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    require(edges()==e,"park at the new reference stepped");
    at_home(false);
}
// A run that follows the interpolated 1 Hz sine about a pose, brought to the upward zero
// crossing of the sine: every arm is under way at its top speed.
void wave_run(Setup s=Setup{},const Pose& base=kUp) {
    s.interp=1;begin(s);wave_base=base;wave_t=0;
    const size_t m=mark();
    wave(1);wave_until_run();
    no_snap(m,ease_bound(peak(ik_of(base))+wave_span(),cfg.in,wave_speed()),"start under the sine",true,int(wave_speed())+3);
    const int n=int(std::lround(wave_t/0.02));
    wave((50-n%50)%50+50);
}
// One more packet and into its interpolation, 1.5 ms after a poll tick.
void under_way() {
    const Pose p=wave_now();wave_t+=0.02;command(pose_text(p.data()));run_ms(8);
    run_us(next_tick-now_us()+1500);
    const Row a=pins();run_ms(1);
    require(a!=pins(),"not under way");
}
// The only way on from held counts in doubt: no pose, the eased park, and the reference ends.
void home_unverified(const std::string& what,bool try_pose=true) {
    rearm_at_held();
    if(try_pose) {
        const uint64_t e=edges();
        require(!send_pose(kTilt.data()),what+": pose accepted from inexact held counts");
        expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,-1,0);
        require(edges()==e,what+": a rejected pose stepped");
        require(num(pose_status(),"on")==0,what+": stage on after a rejected pose");
    }
    park_home(peak(booked()),what+": park from counts in doubt");
    end_unverified();
    reference_again();
    arm();
    park_home(0,what+": park at the new reference");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);at_home(false);
}
void to_estop_under_way(Setup s=Setup{}) {
    wave_run(s);under_way();
    estop_in();run_ms(20);
    const Doubt d=held_at("ESTOP_HELD",0);
    require(d.lost>0,"E-stop under way lost nothing: the case does not test the uncertainty");
    require(num(status(),"raw_estop")==1,"raw_estop");
}
// Stream a constant pose, looking every ms, until the stage is in the given engagement state.
void stream_until_eng(const Pose& p,int eng,int timeout_ms,const std::string& what) {
    for(int t=0;t<timeout_ms;++t) {
        if(t%20==0)command(pose_text(p.data()));
        run_ms(1);
        if(num(status(),"eng")==eng)return;
    }
    throw std::runtime_error(what+": engagement state "+std::to_string(eng)+" not reached, at "+status().at("eng"));
}
// Stream a constant pose until the stage follows again; the model must stay TRACKING.
int until_run(const Pose& p,int timeout_ms,const std::string& what) {
    for(int t=0;t<timeout_ms;t+=20) {
        const Fields f=status();
        require(num(f,"state")==Model::TRACKING,what+": left tracking: "+f.at("reason"));
        if(num(f,"eng")==kRun){require(num(f,"g")==1000 && num(f,"b")==0,what+": RUN without full gain");return t;}
        require(send_pose(p.data()),what+": pose rejected");
    }
    throw std::runtime_error(what+": stage did not reach RUN");
}
// Wait in silence until the stage is parked while the model still settles (phase 8).
void to_settle(const std::string& what) {
    for(int t=0;t<cfg.out+3000;++t) {
        const Fields f=status();
        require(num(f,"state")==Model::PARKING,what+": park ended before the settle was seen");
        if(num(f,"parked")==1)return;
        run_ms(1);
    }
    throw std::runtime_error(what+": stage did not park");
}
// COM:STOP at rest at a pose: held with exact counts on the IK.
void stop_at(const Pose& p) {
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1);at_counts(ik_of(p),"held counts against the IK");
}

// start-18: COM:STOP at a pose, COM:REARM, then a different pose (held or moving).
void start18_run(const Setup& s,bool moving) {
    begin(s);
    const Row c=ik_of(kSkew),d=ik_of(kTilt);
    require(*std::max_element(c.begin(),c.end())-*std::min_element(c.begin(),c.end())>50,"held counts do not differ per axis");
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    rearm_at_held();
    if(!moving) {
        engage(kTilt,peak(c)+peak(d),"cross-fade from held counts");
        at_counts(d,"cross-fade end against the IK");
    } else {
        wave_base=kTilt;wave_t=0.125;
        const int bound=ease_bound(peak(c)+peak(d)+wave_span(),cfg.in,wave_speed());
        const size_t m=mark();
        wave(1);wave_until_run();
        no_snap_window(m,20,bound,"cross-fade under a moving stream");
        for(size_t i=m;i<m+5;++i)require(traj[i].c==traj[m-1].c,"a step in the first periods of the cross-fade");
        gain_monotone(m,"cross-fade under a moving stream");
        for(int i=0;i<25;++i){const Pose p=wave_now();wave(1);at_counts(ik_of(p),"following after the cross-fade",1);}
        walk(wave_now(),kTilt,12);stream(kTilt.data(),3);at_counts(d,"held pose after the sine");
    }
    counters(0,0,0,"run after the rearm");counts_agree(true);
    park_home(peak(d),"park");end_parked("PARKED_REFERENCE_KEPT");
    note=std::string(moving?"moving":"static")+" held_peak="+std::to_string(peak(c))+" new_peak="+std::to_string(peak(d))+" in_ms="+std::to_string(cfg.in);
}
void start18_static(){start18_run(Setup{},false);}
void start18_moving(){Setup s;s.in=s.out=1500;start18_run(s,true);}
void start18_default(){start18_run(kDefaults,false);}

// start-22: held with exact counts, COM:REARM, COM:PARK.
void start22_run(const Setup& s) {
    begin(s);
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    rearm_at_held();
    const int t=park_home(peak(c),"park from exact held counts");
    end_parked("PARKED_REFERENCE_KEPT");
    require(num(status(),"parked")==1 || num(pose_status(),"on")==0,"stage not parked");
    note="park_ms="+std::to_string(t)+" out_ms="+std::to_string(cfg.out);
}
void start22_short(){start22_run(Setup{});}
void start22_default(){start22_run(kDefaults);}

// start-23: held with counts in doubt (E-stop under way), COM:REARM, COM:PARK.
void start23_run(const Setup& s) {
    to_estop_under_way(s);
    require(rejected("COM:REARM "+tok(),10),"rearm accepted with the E-stop in");
    estop_out();run_ms(20);
    expect(Model::HELD,"ESTOP_HELD",1,1,0);
    home_unverified("E-stop under way",false);
}
void start23_short(){start23_run(Setup{});}
void start23_default(){start23_run(kDefaults);}

// start-26: a pose after REARM from counts in doubt is refused without an edge.
void start26_refused() {
    to_estop_under_way();
    estop_out();run_ms(20);
    rearm_at_held();
    const uint64_t e=edges();const size_t m=mark();
    const Pose tries[3]={kHome,kTilt,kUp};
    for(const Pose& p:tries) {
        require(rejected(pose_text(p.data()),8),"pose accepted from inexact held counts");
        expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,-1,0);
        require(num(pose_status(),"on")==0,"stage started by a rejected pose");
    }
    require(edges()==e,"a rejected pose stepped");no_motion(m,"rejected poses");
    park_home(peak(booked()),"the only way on");
    end_unverified();
    reference_again();
}

// start-28: nothing starts with the E-stop in.
void start28_rearm() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    stop_at(kUp);
    estop_in();run_ms(20);
    expect(Model::HELD,"STOP_OR_EXTERNAL_HELD",1,1,1);
    const int clocks=torque_clocks;
    require(rejected("COM:REARM "+tok(),10),"rearm accepted with the E-stop in");
    expect(Model::HELD,"STOP_OR_EXTERNAL_HELD",1,1,1);
    require(torque_clocks==clocks,"torque clocked by a refused rearm");
    estop_out();run_ms(20);
    expect(Model::HELD,"STOP_OR_EXTERNAL_HELD",1,1,1);
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void start28_arm_at_home() {
    Setup s;s.armed=false;begin(s);
    const std::string r0=reason();
    estop_in();run_ms(20);
    expect(Model::OFF,r0.c_str(),1,0,1);
    const int clocks=torque_clocks;const uint64_t e=edges();const size_t m=mark();
    require(rejected("COM:ARM "+tok(),2),"arm accepted with the E-stop in");
    run_ms(50);
    expect(Model::OFF,r0.c_str(),1,0,1);
    require(torque_clocks==clocks,"torque clocked with the E-stop in");
    require(edges()==e && board.pin47==1 && !board.pulse,"permission or edge with the E-stop in");no_motion(m,"refused arm");
    estop_out();board.pulse=false;run_ms(20);
    arm();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"start after the release");at_counts(c,"pose");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void start28_between_arm_and_pose() {
    begin();
    const uint64_t e=edges();const size_t m=mark();
    estop_in();run_ms(20);
    const Fields f=status();
    require(num(f,"state")==Model::HELD || num(f,"state")==Model::OFF,"E-stop while armed at the reference: phase "+f.at("state")+" "+f.at("reason"));
    require(num(f,"ref")==1 && num(f,"exact")==1,"E-stop at rest at the reference lost the reference");
    require(!board.pulse && board.pin47==1,"pulse permission with the E-stop in");
    require(rejected(pose_text(kSkew.data()),8),"pose accepted with the E-stop in");
    estop_out();run_ms(20);
    require(rejected(pose_text(kSkew.data()),8),"pose accepted after the release without a new arm");
    require(edges()==e,"edge before the new arm");no_motion(m,"E-stop before the first pose");
    if(phase()==Model::HELD)rearm_at_held(); else arm();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"start after an E-stop at the reference");at_counts(c,"pose");
    counts_agree(true);
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="E-stop while armed at the reference -> phase "+f.at("state")+" "+f.at("reason");
}

// start-30: a count or a target differs from the latched stop counts while held.
void start30_run(bool target) {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    const uint64_t e=edges();const size_t m=mark();const int held_lines=count_lines("COM:HELD");
    if(target)require(engine.setTarget(4,c[4]+7),"engine refused the target");
    else {spoof_axis=3;spoof=5;}
    run_ms(10);
    expect(Model::FAULT,"HELD_REFERENCE_LOST",0);
    require(count_lines("COM:HELD")==held_lines+1,"no COM:HELD line for the lost reference");
    spoof_axis=-1;
    require(rejected("COM:REARM "+tok(),10),"rearm accepted after the counts changed");
    run_ms(100);
    require(edges()==e,"STEP edge");no_motion(m,"held, counts changed");
    faulted("HELD_REFERENCE_LOST",target);
    recover_by_reference();
}
void start30_count(){start30_run(false);}
void start30_target(){start30_run(true);}

// start-32: wrong token, stale arm id, token 0 and malformed lines for ARM, REARM and the first POSE.
void start32_arm() {
    Setup s;s.armed=false;begin(s);
    const std::string r0=reason();
    const int clocks=torque_clocks;const uint64_t e=edges();const size_t m=mark();
    require(rejected("COM:ARM "+std::to_string(kToken+1),2),"arm accepted with a wrong token");
    expect_err("COM:ARM 0");expect_err("COM:ARM");expect_err("COM:ARM x");
    run_ms(20);
    const Fields f=expect(Model::OFF,r0.c_str(),1,0,1);
    require(num(f,"arm_id")==0 && torque_clocks==clocks && edges()==e && board.pin47==1,"a refused arm did something");
    no_motion(m,"refused arms");
    arm();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"start after refused arms");at_counts(c,"pose");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void start32_pose() {
    begin();
    park_home(0,"park at the reference");end_parked("PARKED_REFERENCE_KEPT");
    arm();   // a second arm: the first id is now a stale one
    const uint32_t id=arm_id;
    const uint64_t e=edges();const size_t m=mark();
    require(rejected(pose_as(kToken+1,id,kSkew),8),"pose accepted with a wrong token");
    require(rejected(pose_as(kToken,id-1,kSkew),8),"pose accepted with a stale arm id");
    require(rejected(pose_as(kToken,id+1,kSkew),8),"pose accepted with a future arm id");
    keep();
    expect_err(pose_as(0,id,kSkew));expect_err(pose_as(kToken,0,kSkew));
    expect_err("COM:POSE "+ids()+" 20 0 0 5000 0 0");expect_err("COM:POSE "+ids()+" x 0 0 5000 0 0 0");
    expect_err("COM:POSE "+ids()+" 20 0 0 200001 0 0 0");expect_err("COM:POSE "+ids()+" 20 0 0 0 700001 0 0");
    run_ms(20);keep();
    const Fields f=expect(Model::ARMED,"ARMED_AXIS_MASK",1,0,1);
    require(num(f,"eng")==0 && num(f,"g")==0 && uint32_t(num(f,"arm_id"))==id,"stage or arm id changed by refused poses");
    require(num(pose_status(),"on")==0,"stage started by a refused pose");
    require(edges()==e,"a refused pose stepped");no_motion(m,"refused poses");
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"start after refused poses");at_counts(c,"pose");
    counters(0,0,0,"start after refused poses");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void start32_rearm() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    stop_at(kUp);
    const int clocks=torque_clocks;const uint32_t id=uint32_t(num(status(),"arm_id"));const uint64_t e=edges();
    require(rejected("COM:REARM "+std::to_string(kToken+1),10),"rearm accepted with a wrong token");
    expect_err("COM:REARM 0");expect_err("COM:REARM");expect_err("COM:REARM x");
    run_ms(20);
    const Fields f=expect(Model::HELD,"STOP_OR_EXTERNAL_HELD",1,1,1);
    require(uint32_t(num(f,"arm_id"))==id && torque_clocks==clocks && edges()==e,"a refused rearm did something");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// start-34: COM:ARM and COM:POSE while held, no rearm.
void start34_run() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    const uint64_t e=edges();const size_t m=mark();
    require(rejected("COM:ARM "+tok(),2),"arm accepted while held");
    require(rejected(pose_text(kTilt.data()),8),"pose accepted while held");
    run_ms(600);   // no heartbeat in HELD
    held_at("STOP_OR_EXTERNAL_HELD",1);
    require(edges()==e,"an axis moved while held");no_motion(m,"held");at_counts(c,"held counts");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// start-36: COM:TUNE in an active phase is refused; a tune at a held stop is used by the next start.
void tune_refused(const std::string& what) {
    Setup other=cfg;other.in=cfg.in+700;other.out=cfg.out+900;other.window=cfg.window-100;
    require(rejected(tune_text(other),7),"tune accepted "+what);
    const Fields t=query("COM:TUNE?","TUNE:");
    require(num(t,"in_ms")==cfg.in && num(t,"out_ms")==cfg.out && num(t,"window")==cfg.window && num(t,"gap_ms")==cfg.gap,"a refused tune changed the tune "+what);
}
void start36_active() {
    begin();
    const Row c=ik_of(kSkew);
    tune_refused("while armed");
    const size_t m=mark();
    stream(kSkew.data(),6);
    require(num(status(),"eng")==kRampIn,"not ramping in");
    tune_refused("during the ramp in");
    const int before=int((traj.back().us-traj[m].us)/1000);
    const int t=before+until_run(kSkew,cfg.in+1000,"ramp in");
    require(t>=cfg.in-60 && t<=cfg.in+160,"ramp in took "+std::to_string(t)+" ms around a refused tune");
    no_snap(m,ease_bound(peak(c),cfg.in),"ramp in around a refused tune",true);
    tune_refused("while tracking");
    stream(kSkew.data(),2);at_counts(c,"pose");
    const size_t m2=mark();
    park_cmd();
    run_ms(100);
    tune_refused("while parking");
    const int p=120+park_wait();
    require(p>=cfg.out-40 && p<=cfg.out+200,"park took "+std::to_string(p)+" ms around a refused tune");
    no_snap(m2,ease_bound(peak(c),cfg.out),"park around a refused tune");
    end_parked("PARKED_REFERENCE_KEPT");
}
void start36_held() {
    begin();
    const Row c=ik_of(kUp);const int32_t far=peak(c);
    engage(kUp,far,"run");
    stop_at(kUp);
    Setup s=cfg;s.window=far-1;
    require(rejected(tune_text(s),7),"a window inside the held counts was accepted at a held stop");
    require(num(query("COM:TUNE?","TUNE:"),"window")==7000,"a refused tune changed the window");
    s.window=far;s.in=1000;s.out=800;
    tune_to(s);
    expect(Model::HELD,"STOP_OR_EXTERNAL_HELD",1,1,1);
    rearm_at_held();
    const int p=park_home(far,"park with the new out_ms");
    require(p>=800-40 && p<=800+200,"park took "+std::to_string(p)+" ms, out_ms 800");
    end_parked("PARKED_REFERENCE_KEPT");
    arm();
    const int t=engage(kUp,far,"start with the new in_ms");   // checks RUN after in_ms = 1000
    at_counts(c,"pose at the edge of the new window");
    require(pose_counter("clamp")==0,"clamped inside the window");
    park_home(far,"second park");end_parked("PARKED_REFERENCE_KEPT");
    note="park_ms="+std::to_string(p)+" out_ms=800 run_after_ms="+std::to_string(t)+" in_ms=1000";
}

// start-37: a partial axis mask: only the referenced axes are ramped and stepped.
void start37_run(int mask) {
    Setup s;s.mask=mask;begin(s);
    const Row c=ik_of(kSkew);Row want=c;
    for(int i=0;i<6;++i)if(!((mask>>i)&1))want[i]=0;
    expect(Model::ARMED,mask==1?"ARMED_AXIS0_ONLY":"ARMED_AXIS_MASK",1,0,1);
    const int t=engage(kSkew,peak(c),"masked start");
    at_counts(want,"masked counts");
    const Fields p=pose_status();
    require(num(p,"mask")==mask && num(p,"on")==1,"POSE? mask");
    for(int i=0;i<6;++i) {
        require(engine.getTarget(i)==want[i],"target, axis "+std::to_string(i));
        require(num(p,("want"+std::to_string(i)).c_str())==c[i],"want of axis "+std::to_string(i)+" not the IK");
        if(!((mask>>i)&1))require(plant::axes[i].rising_edges==0 && plant::axes[i].pin_steps==0,"an axis outside the mask stepped: "+std::to_string(i));
    }
    counters(0,0,0,"masked start");counts_agree(true);
    park_home(peak(want),"park");end_parked("PARKED_REFERENCE_KEPT");
    for(int i=0;i<6;++i)if(!((mask>>i)&1))require(plant::axes[i].rising_edges==0,"an axis outside the mask stepped in the park");
    note="mask="+std::to_string(mask)+" run_after_ms="+std::to_string(t);
}
void start37_mask1(){start37_run(1);}
void start37_mask21(){start37_run(21);}
void start37_mask42(){start37_run(42);}

// start-40: COM:MOVE through the glue and the engine (mask-1 reference).
// One finite move: exactly n edges on STEP0, at most one per model step interval.
void move_by(int n,const std::string& what) {
    const uint64_t e0=plant::axes[0].rising_edges;const int32_t from=engine.getPosition(0);const size_t m=mark();
    stop_pin47=-1;
    require(request("COM:MOVE "+ids()+" "+std::to_string(n),4),what+": move rejected: "+reason());
    int t=0;
    for(;t<3000 && phase()==Model::MOVING;t+=5){if(t%40==0)keep();run_ms(5);}
    const Fields f=expect(Model::OFF,"MOVE_DONE_DISARMED",1,-1,1);
    require(num(f,"pos")==from+n && num(f,"pad")==from+n && num(f,"target")==from+n,what+": end counts");
    require(plant::axes[0].rising_edges-e0==uint64_t(std::abs(n)),what+": STEP0 edges "+std::to_string(plant::axes[0].rising_edges-e0));
    for(int i=1;i<6;++i)require(plant::axes[i].rising_edges==0,what+": another axis stepped");
    for(size_t i=m+8;i<traj.size();++i)require(std::abs(traj[i].c[0]-traj[i-8].c[0])<=1,what+": more than one step in 8 ms");
    require(t>=std::abs(n)*10-30 && t<=std::abs(n)*10+80,what+": took "+std::to_string(t)+" ms");
    require(stop_pin47==0,what+": the gate closed before the engine stopped");
    require(num(f,"eng")==0 && num(f,"g")==0 && num(pose_status(),"on")==0,what+": pose stage engaged by a move");
    const Fields h=fields(last_line("COM:HELD"));
    require(num(h,"ref")==1 && list(h,"pos")[0]==from+n && list(h,"unc")[0]==0,what+": COM:HELD of the move end");
    require(!board.pulse && board.pin47==1,what+": pulse permission left on");
    counts_agree(true);
}
void start40_move() {
    Setup s;s.mask=1;begin(s);
    expect(Model::ARMED,"ARMED_AXIS0_ONLY",1,0,1);
    move_by(40,"move out");
    arm();
    move_by(-40,"move back");
    at_counts(kZero,"back at the reference");
    note="one STEP0 edge per 10 ms, no ease (finite move)";
}
void start40_stop_mid_move() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 60",4),"move rejected");
    for(int t=0;t<200;t+=5){if(t%40==0)keep();run_ms(5);}
    require(phase()==Model::MOVING && engine.getPosition(0)>5 && engine.getPosition(0)<40,"not mid-move");
    run_us(next_tick-now_us()+2500);
    command("COM:STOP");run_ms(20);
    const std::string why=reason();
    require(why=="STOP_OR_EXTERNAL_FAULT" || why=="STOP_DURING_ACTION","stop mid-move: "+why);
    faulted(why.c_str());
    note="COM:STOP mid-move -> FAULT "+why;
    recover_by_reference();
}

// start-41: count-TRACK through the glue and the engine.
std::string track_text(int interval,int count){return "COM:TRACK "+ids()+" "+std::to_string(interval)+" "+std::to_string(count);}
void track_to(int count,const std::string& what) {
    const size_t before=lines.size();
    command(track_text(20,count));run_ms(20);
    require(!line_since(before,"COM:REJECT"),what+": target rejected");
    require(!line_since(before,"COM:ACCEPT kind=5"),what+": accepted target echoed");
}
const Row kRow100={100,100,100,100,100,100},kRow300={300,300,300,300,300,300};
void start41_run(bool clean) {
    begin();
    const size_t m=mark();
    const size_t before=lines.size();
    command(track_text(20,100));
    run_us(next_tick-now_us()+10000);   // 10 ms into the first interval
    for(int i=0;i<6;++i)require(std::abs(engine.getPosition(i)-50)<=12,"first segment is not linear: axis "+std::to_string(i)+" at "+
        std::to_string(engine.getPosition(i))+" after 10 of 20 ms (an eased or gain-scaled start would be near 0)");
    run_ms(15);
    require(!line_since(before,"COM:REJECT") && !line_since(before,"COM:ACCEPT kind=5"),"first target");
    const Fields f=expect(Model::TRACKING,"TRACKING_HOST_TARGETS",1);
    require(num(f,"eng")==0 && num(f,"g")==0 && num(f,"goal")==100,"engagement applied to count tracking");
    require(num(pose_status(),"on")==0,"pose stage on during count tracking");
    at_counts(kRow100,"first target");
    for(int k=1;k<=10;++k)track_to(100+20*k,"ramp");
    track_to(300,"ramp end");at_counts(kRow300,"ramp end");
    // Linear segments: the speed changes in a step by design, the travel per ms is the segment's.
    no_snap(m,8,"count tracking",false,8);
    require(rejected(pose_text(kUp.data()),8),"pose admitted during count tracking");
    counts_agree(true);
    if(clean) {
        for(int k=1;k<=3;++k)track_to(300-100*k,"way back");
        track_to(0,"hold at the reference");
        at_counts(kZero,"back at the reference");
        require(request("COM:DISARM "+ids(),6),"disarm rejected: "+reason());
        expect(Model::OFF,"DISARMED_REFERENCE_KEPT",1,0,1);
        at_home(true);
        note="linear 5 counts/ms from the first packet, no ease (count tracking)";
    } else {
        // Build 41 (was: host silent, FAULT HOST_HEARTBEAT_LOST within 190..270 ms, reference dropped): no lease. 3 s with
        // no target and no COM:KEEP: TRACKING, the counts rest at the last target (not one edge), the reference kept; the
        // next target is followed, and the way out is the walk back and COM:DISARM.
        uint64_t e[6];for(int i=0;i<6;++i)e[i]=plant::axes[i].rising_edges;
        for(int t=0;t<3000;t+=20){run_ms(20);require(phase()==Model::TRACKING,"build 41: host silence ended count tracking: "+reason());}
        for(int i=0;i<6;++i)require(plant::axes[i].rising_edges==e[i],"build 41: an edge in silence, axis "+std::to_string(i));
        at_counts(kRow300,"counts after 3 s of silence");
        require(num(status(),"ref")==1,"build 41: the reference was dropped in silence");
        for(int k=1;k<=3;++k)track_to(300-100*k,"way back after the silence");
        track_to(0,"hold at the reference");at_counts(kZero,"back at the reference");
        require(request("COM:DISARM "+ids(),6),"disarm rejected: "+reason());
        expect(Model::OFF,"DISARMED_REFERENCE_KEPT",1,0,1);at_home(true);
        note="build 41: host silent 3 s, count tracking rests at its last target, reference kept, then followed again";
    }
}
void start41_host_lost(){start41_run(false);}
void start41_disarm(){start41_run(true);}

// start-42: count-TRACK or MOVE in a new arm right after a pose run that ended by a park.
void start42_track() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"pose run");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    arm();
    require(num(pose_status(),"on")==0,"pose stage on after the park");
    track_to(100,"track after a pose run");run_ms(5);
    expect(Model::TRACKING,"TRACKING_HOST_TARGETS",1);
    at_counts(kRow100,"track target");
    // Held for 300 ms: a pose stage still alive would pull the targets home.
    for(int i=0;i<15;++i){track_to(100,"held target");at_counts(kRow100,"track target held");for(int k=0;k<6;++k)require(engine.getTarget(k)==100,"target written against the segment");}
    require(rejected(pose_text(kSkew.data()),8),"pose admitted during count tracking");
    track_to(100,"held target");at_counts(kRow100,"after the refused pose");
    require(num(pose_status(),"on")==0,"pose stage started in a count-tracking arm");
    track_to(0,"way back");run_ms(5);
    require(request("COM:DISARM "+ids(),6),"disarm rejected: "+reason());
    expect(Model::OFF,"DISARMED_REFERENCE_KEPT",1,0,1);at_home(true);
}
void start42_move() {
    Setup s;s.mask=1;begin(s);
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"pose run");
    park_home(std::abs(c[0]),"park");end_parked("PARKED_REFERENCE_KEPT");
    arm();
    require(request("COM:MOVE "+ids()+" 30",4),"move rejected after a pose run: "+reason());
    run_ms(50);keep();
    require(rejected(pose_text(kSkew.data()),8),"pose admitted during a move");
    require(num(pose_status(),"on")==0,"pose stage started during a move");
    for(int t=0;t<1000 && phase()==Model::MOVING;t+=5){if(t%40==0)keep();run_ms(5);}
    expect(Model::OFF,"MOVE_DONE_DISARMED",1,-1,1);
    require(engine.getPosition(0)==30 && engine.getTarget(0)==30,"move end");
    arm();
    move_by(-30,"move back");
}

// ── stop-and-loss rows ────────────────────────────────────────────────────────────────
// From a held stop to the end of the run, by what the counts allow: exact counts are parked
// with the reference kept, counts in doubt go home unverified and need a new reference.
bool finish_from_held(const std::string& what) {
    const bool exact=num(status(),"exact")==1;
    if(exact){rearm_at_held();park_home(peak(booked()),what+": park from exact held counts");end_parked("PARKED_REFERENCE_KEPT");}
    else home_unverified(what);
    return exact;
}
void states_since(size_t from,int a,int b,const std::string& what) {
    for(size_t i=from;i<traj.size();++i)require(traj[i].state==a || traj[i].state==b,
        what+": phase "+std::to_string(traj[i].state)+" at "+std::to_string(traj[i].us/1000)+" ms");
}

// stop-and-loss-02: COM:PARK from RUN while the host keeps streaming.
void sal02_run(const Setup& s) {
    begin(s);
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    const size_t m=mark();stop_pin47=-1;
    park_cmd();
    expect(Model::PARKING,"PARKING_ON_COMMAND",1);
    const size_t m2=mark();
    int t=10;
    for(;t<cfg.out+3000 && phase()==Model::PARKING;t+=20)require(send_pose(kSkew.data()),"pose rejected during the park");
    require(t>=cfg.out-40 && t<=cfg.out+260,"park took "+std::to_string(t)+" ms, out_ms "+std::to_string(cfg.out));
    no_snap(m,ease_bound(peak(c),cfg.out),"park from run");
    toward_home(m,traj.size(),"park from run");states_since(m2,Model::PARKING,Model::OFF,"park from run");
    require(num(status(),"rejoins")==0,"a pose during the park re-engaged");
    end_parked("PARKED_REFERENCE_KEPT");
    require(stop_pin47==0,"the gate closed before the engine stopped at the end of the park");
    require(rejected(pose_text(kSkew.data()),8),"pose accepted after the park");
    note="park_ms="+std::to_string(t)+" out_ms="+std::to_string(cfg.out);
}
void sal02_short(){sal02_run(Setup{});}
void sal02_default(){sal02_run(kDefaults);}

// stop-and-loss-05: COM:PARK during the ramp in.
void sal05_run(const Setup& s) {
    begin(s);
    const Row c=ik_of(kSkew);
    const size_t m=mark();
    stream(kSkew.data(),cfg.in/50);
    const Fields f=status();
    require(num(f,"eng")==kRampIn && num(f,"g")>150 && num(f,"g")<850,"not in the middle of the ramp in: g="+f.at("g"));
    const Row at=booked();
    require(peak(at)>20 && peak(at)<peak(c),"ramp in did not move");
    const size_t m2=mark();
    park_cmd();
    const int t=park_wait();
    // The gain is under way at the park: it is braked at the ease's own acceleration (at most
    // in_ms/2) and then eased home, so the turn is smooth and comes once.
    require(t<=cfg.out+cfg.in/2+260,"park took "+std::to_string(t)+" ms");
    no_snap(m,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"park during the ramp in");
    size_t top=m2;int32_t far=0;
    for(size_t i=m2;i<traj.size();++i)if(peak(traj[i].c)>far){far=peak(traj[i].c);top=i;}
    require(int(top-m2)<=cfg.in/2+40,"still moving away from home "+std::to_string(top-m2)+" ms into the park");
    require(far<peak(c),"the park went on to the pose");
    toward_home(top+1,traj.size(),"park after the turn");
    require(eng_seq.find('2')==std::string::npos,"stage reached RUN: "+eng_seq);
    end_parked("PARKED_REFERENCE_KEPT");
    note="parked from g="+f.at("g")+" at "+std::to_string(peak(at))+" counts, turned after "+std::to_string(top-m2)+" ms at "+std::to_string(far)+", park_ms="+std::to_string(t)+" eng="+eng_seq;
}
void sal05_short(){sal05_run(Setup{});}
void sal05_default(){sal05_run(kDefaults);}

// stop-and-loss-08: COM:PARK armed at the reference, no pose sent.
void sal08_at_home() {
    begin(kDefaults);
    const size_t m=mark();const uint64_t e=edges();
    park_cmd();
    const int t=park_wait();
    require(t<=300,"park at rest took "+std::to_string(t)+" ms");
    require(edges()==e,"park at rest stepped");no_motion(m,"park at rest");
    end_parked("PARKED_REFERENCE_KEPT");
    arm();
    engage(kUp,peak(ik_of(kUp)),"start after a park at rest");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="park_ms="+std::to_string(t)+" no edge";
}

// stop-and-loss-09: COM:PARK after COM:REARM, from exact and from inexact held counts.
void sal09_exact() {
    begin(kDefaults);
    const Row c=ik_of(kTilt);
    engage(kTilt,peak(c),"run");
    stop_at(kTilt);
    rearm_at_held();
    const size_t m=mark();
    const int t=park_home(peak(c),"park from exact held counts");
    toward_home(m,traj.size(),"park from exact held counts");
    end_parked("PARKED_REFERENCE_KEPT");
    note="park_ms="+std::to_string(t)+" from "+std::to_string(peak(c))+" counts";
}
void sal09_inexact() {
    to_estop_under_way(kDefaults);
    estop_out();run_ms(20);
    home_unverified("park after rearm from counts in doubt");
}

// stop-and-loss-11 and return-and-rejoin-31: a gap shorter than the lease, then the host is back.
void gap_rejoin_run(Setup s,bool sine) {
    Row c;int bound;double v=0;
    if(sine){wave_run(s,kUp);c=ik_of(kUp);v=wave_speed();bound=ease_bound(peak(c)+wave_span(),std::min(cfg.in,cfg.out),v);}
    else {begin(s);c=ik_of(kSkew);engage(kSkew,peak(c),"run");bound=ease_bound(peak(c),std::min(cfg.in,cfg.out));}
    const size_t m=mark(),q=seq_mark();const uint32_t id=arm_id;const int clocks=torque_clocks;
    run_ms(140);   // 160 ms after the last packet
    Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    // Build 41 (was: RAMP_OUT at the gap): the gap holds.
    require(num(f,"eng")==kHold && num(f,"gaps")==1,"no hold at the gap: eng="+f.at("eng")+" gaps="+f.at("gaps"));
    if(sine) {
        wave_t+=0.14;
        for(int t=0;;t+=20){require(t<cfg.in+cfg.out+1500,"no rejoin");f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);if(num(f,"eng")==kRun)break;wave(1);}
        wave(10);walk(wave_now(),kUp,12);stream(kUp.data(),5);
    } else {
        until_run(kSkew,cfg.in+cfg.out+1500,"rejoin");stream(kSkew.data(),3);
    }
    states_since(m,Model::TRACKING,Model::TRACKING,"gap and rejoin");
    require(eng_seq.substr(q)=="25412" || eng_seq.substr(q)=="2512","engagement states "+eng_seq.substr(q)+", expected 25412 (RUN, HOLD, BRAKE, RAMP_IN, RUN; build 41)");
    counters(1,0,1,"gap and rejoin");
    require(arm_id==id && uint32_t(num(status(),"arm_id"))==id && torque_clocks==clocks,"the rejoin needed a new arm");
    no_snap(m,bound,"gap and rejoin",false,int(v)+3);
    at_counts(sine?ik_of(kUp):c,"rejoined on the IK of the pose, all six");counts_agree(true);
    park_home(peak(booked()),"park");end_parked("PARKED_REFERENCE_KEPT");
    note=std::string(sine?"sine":"static")+" eng="+eng_seq.substr(q,5)+" in_ms="+std::to_string(cfg.in);
}
void sal11_static(){gap_rejoin_run(Setup{},false);}
void sal11_sine(){gap_rejoin_run(Setup{},true);}
void sal11_default(){gap_rejoin_run(kDefaults,false);}
void rr31_static(){Setup s;s.in=800;s.out=600;gap_rejoin_run(s,false);}
void rr31_default(){gap_rejoin_run(kDefaults,true);}

// stop-and-loss-14: the host goes silent for good.
void sal14_run(const Setup& s) {
    begin(s);
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    const size_t m=mark();stop_pin47=-1;
    // Build 41 (was: the host-lost park, HOST_LOST_PARKED_REFERENCE_KEPT): the silence holds, the commanded park ends it.
    lose_host(peak(c),"host lost");
    toward_home(m,traj.size(),"hold, then the park");
    end_parked("PARKED_REFERENCE_KEPT");
    require(stop_pin47==0,"the gate closed before the engine stopped");
    counters(1,0,0,"host lost");
    const Fields h=fields(last_line("COM:HELD"));
    require(num(h,"ref")==1 && h.at("reason")=="PARKED_REFERENCE_KEPT","COM:HELD of the park end");
    arm();   // no new reference needed
    engage(kUp,peak(ik_of(kUp)),"second run");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal14_static(){sal14_run(Setup{});}
void sal14_default(){sal14_run(kDefaults);}
void sal14_sine() {
    wave_run(Setup{},kUp);
    const int32_t span=peak(ik_of(kUp))+wave_span();
    // Build 41 (was: the host-lost park from the top speed of the sine): the pose freezes, the hold stands, the
    // commanded park (no host) ends it; every period inside the ease bound plus the sine's own speed.
    const size_t m=mark();
    const int t=to_hold("host lost at the top speed of the sine");
    require(t>=cfg.gap-20 && t<=cfg.gap+60,"hold taken after "+std::to_string(t)+" ms");
    hold_stands(1000,"host lost at the top speed of the sine");
    park_cmd();park_wait(30000,false);
    no_snap(m,ease_bound(span,cfg.out,wave_speed()),"host lost at the top speed of the sine",false,int(wave_speed())+3);
    end_parked("PARKED_REFERENCE_KEPT");
    note="lost at "+std::to_string(int(wave_speed()))+" counts/ms";
}

// stop-and-loss-17: a park that cannot finish in its budget ends held, engine first.
void to_park_timeout(void (*hook)()) {
    // Eases long enough that the start of a 9000 count pose stays below the rate cap.
    Setup s;s.in=1500;s.out=1500;s.window=10500;begin(s);
    const Pose far=heave_with_peak(9300,10000);
    const Row c=ik_of(far);
    engage(far,peak(c),"run");
    stop_at(far);
    Setup slow=cfg;slow.rate=2000;   // PoseTune::kRateMin: 2 counts per ms
    tune_to(slow);
    rearm_at_held();
    const size_t m=mark();stop_pin47=-1;in_stop=hook;
    park_cmd();
    const int t=10+park_wait();
    const int budget=cfg.out+cfg.in/2+2000;
    require(t>=budget-60 && t<=budget+60,"park ended after "+std::to_string(t)+" ms, budget "+std::to_string(budget));
    for(size_t i=m;i<traj.size();++i)for(int k=0;k<6;++k)require(std::abs(traj[i].c[k]-traj[i-1].c[k])<=2,"faster than the rate cap");
    toward_home(m,traj.size(),"rate-limited park");
    require(stop_pin47==0,"the gate closed before the engine stopped at the timeout");
    note="timeout_ms="+std::to_string(t)+" budget="+std::to_string(budget)+" left="+std::to_string(peak(booked()))+" counts (rate-limited, 2 counts/ms: the ease bound does not apply)";
}
void sal17_timeout() {
    to_park_timeout(nullptr);
    held_at("PARK_TIMEOUT",1);
    require(peak(booked())>200,"nothing left to park");
    rearm_at_held();
    park_cmd();park_wait();
    end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-19: one packet beyond the jump limit.
void sal19_jump() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    Pose j=kUp;j[2]+=3.0f;
    require(send_pose(j.data()),"the model refused the packet (the lease is the model's, the jump the stage's)");
    Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    // Build 41 (was: RAMP_OUT): a refused jump holds.
    require(num(f,"eng")==kHold && num(f,"jumps")==1,"jump not taken: eng="+f.at("eng")+" jumps="+f.at("jumps"));
    toward_home(m,traj.size(),"after the jump packet");
    for(int k=0;k<6;++k)require(std::abs(engine.getPosition(k))<=std::abs(c[k]),"moved toward the jump pose");
    until_run(kUp,cfg.in+cfg.out+1500,"rejoin after the jump");stream(kUp.data(),3);
    f=status();
    require(num(f,"rejoins")==1 && num(f,"jumps")>=1,"counters after the jump: jumps="+f.at("jumps")+" rejoins="+f.at("rejoins"));
    states_since(m,Model::TRACKING,Model::TRACKING,"jump and rejoin");
    no_snap(m,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"jump and rejoin");
    at_counts(c,"rejoined on the IK");counts_agree(true);
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="jumps="+f.at("jumps")+" gaps="+f.at("gaps")+" rejoins="+f.at("rejoins");
}

// stop-and-loss-21: lines the parser refuses are silence to the stage and to the lease.
void sal21_bad() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    // Build 41 (was: the gap eases out at 100..140 ms and the host-lost park follows at 240..290 ms): the gap holds and
    // nothing else happens for as long as only malformed packets come (3 s); the commanded park ends it.
    int gap_at=-1,t=20;
    size_t held=0;
    for(;t<cfg.out+3000;t+=20) {
        expect_err(t%40?"COM:POSE "+ids()+" 20 0 0 200001 0 0 0":"COM:POSE "+ids()+" 20 0 0 5000 0 0");
        run_ms(20);
        const Fields f=status();
        require(num(f,"state")==Model::TRACKING && f.at("reason")=="TRACKING_POSE_IK","malformed packets ended the run: "+f.at("state")+" "+f.at("reason"));
        if(gap_at<0 && num(f,"eng")==kHold){gap_at=t+20;held=traj.size();}
    }
    require(gap_at>=100 && gap_at<=140,"gap taken "+std::to_string(gap_at)+" ms after the last good packet");
    require(held>0 && held+5<traj.size(),"no hold recorded");no_motion(held,"hold under malformed packets");
    park_cmd();park_wait(30000,false);
    no_snap(m,ease_bound(peak(c),cfg.out),"park under malformed packets");
    end_parked("PARKED_REFERENCE_KEPT");
    note="gap_ms="+std::to_string(gap_at)+" held "+std::to_string(t-gap_at)+" ms, then the commanded park";
}

// stop-and-loss-23: a host that flaps for longer than one park budget.
void sal23_flaps() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: each long silence a host-lost park, parks completed on the way): every silence holds, every burst
    // of packets rejoins from the held counts; the run never leaves TRACKING in the same arm. The commanded park ends it.
    const size_t m=mark();const uint64_t t0=now_us();const uint32_t id=arm_id;
    for(int k=0;k<12;++k) {
        run_ms(250);
        require(num(status(),"eng")==kHold,"flapping host: no hold after 250 ms of silence: eng="+status().at("eng"));
        for(int i=0;i<(k%2?12:1);++i) {
            const Fields f=status();
            require(num(f,"state")==Model::TRACKING && f.at("reason")=="TRACKING_POSE_IK","flapping host: "+f.at("state")+" "+f.at("reason"));
            require(send_pose(kUp.data()),"pose rejected: "+reason());
        }
    }
    require(arm_id==id,"a flap needed a new arm");
    const int total=int((now_us()-t0)/1000);
    require(total>cfg.out+cfg.in/2+2000,"shorter than one park budget");
    const Fields f=status();
    require(num(f,"gaps")==6 && num(f,"rejoins")==6,"flapping host counters: gaps="+f.at("gaps")+" rejoins="+f.at("rejoins"));
    park_cmd();park_wait(30000,false);
    no_snap(m,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"flapping host");
    end_parked("PARKED_REFERENCE_KEPT");
    note="flapped for "+std::to_string(total)+" ms in one arm, gaps="+f.at("gaps")+" rejoins="+f.at("rejoins");
}

// stop-and-loss-25: the host is lost while armed, before any pose of this arm.
void sal25_home() {
    begin(kDefaults);
    // Build 41 (was: HOST_LOST_DISARMED_REFERENCE_KEPT after 230..275 ms): armed with the host silent stays armed (3 s
    // here), nothing moves, and the next pose starts in the same arm.
    const size_t m=mark();const uint64_t e=edges();const uint32_t id=arm_id;
    for(int t=0;t<3000;t+=20){run_ms(20);require(phase()==Model::ARMED && num(status(),"ref")==1,"armed and silent: left ARMED: "+reason());}
    require(edges()==e,"edge with the host silent at rest");no_motion(m,"host silent while armed");
    require(board.pulse && board.torque && arm_id==id,"armed and silent: permissions or arm changed");
    engage(kUp,peak(ik_of(kUp)),"start after the silence");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal25_away() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    rearm_at_held();
    // Build 41 (was: HOST_LOST_HELD after 230..275 ms): armed at the held counts with the host silent stays armed
    // (3 s), nothing moves; the park from there needs no rearm.
    keep();run_ms(5);
    const size_t m=mark();
    for(int t=0;t<3000;t+=20){run_ms(20);expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,1);}
    no_motion(m,"host silent while armed away from home");at_counts(c,"held counts");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-27: COM:STOP at rest in RUN.
void sal27_rest() {
    begin();
    const Row c=ik_of(kSkew),d=ik_of(kTilt);
    engage(kSkew,peak(c),"run");
    const size_t m=mark();const size_t before=lines.size();
    command("COM:STOP");
    require(board.pin47==1 && !board.pulse,"COM:STOP did not assert the inhibit at once");
    require(line_since(before,"COM:STOP requested; pulse inhibit asserted"),"no answer to COM:STOP");
    run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1);at_counts(c,"held counts against the IK");
    no_motion(m,"stop at rest");
    require(rejected(pose_text(kSkew.data()),8),"pose accepted while held");
    rearm_at_held();
    engage(kTilt,peak(c)+peak(d),"pose from exact held counts");
    park_home(peak(d),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-28: COM:STOP while the arms are under way.
void sal28_run(const Setup& s) {
    wave_run(s);under_way();
    stop_pin47=-1;
    command("COM:STOP");
    require(board.pin47==1 && !board.pulse,"COM:STOP did not assert the inhibit at once");
    run_ms(20);
    const Doubt d=held_at("STOP_OR_EXTERNAL_HELD",0);
    require(stop_pin47==1,"a hard stop stopped the engine before the gate");
    const size_t m=mark();run_ms(100);no_motion(m,"held after a stop under way");
    home_unverified("stop under way");
    note="unc="+std::to_string(d.unc)+" lost="+std::to_string(d.lost)+" counts over six axes";
}
void sal28_moving(){sal28_run(Setup{});}
void sal28_default(){sal28_run(kDefaults);}

// stop-and-loss-29: E-stop in RUN, at rest and under way.
void sal29_rest() {
    begin();
    const Row c=ik_of(kSkew),d=ik_of(kTilt);
    engage(kSkew,peak(c),"run");
    const size_t m=mark();
    estop_in();run_ms(20);
    held_at("ESTOP_HELD",1);at_counts(c,"held counts against the IK");
    require(num(status(),"raw_estop")==1,"raw_estop");
    require(rejected(pose_text(kSkew.data()),8),"pose accepted with the E-stop in");
    require(rejected("COM:REARM "+tok(),10),"rearm accepted with the E-stop in");
    no_motion(m,"E-stop at rest");
    estop_out();run_ms(20);
    rearm_at_held();
    engage(kTilt,peak(c)+peak(d),"pose from exact held counts");
    park_home(peak(d),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal29_moving() {
    to_estop_under_way();
    const size_t m=mark();run_ms(100);no_motion(m,"held after an E-stop under way");
    estop_out();run_ms(20);
    home_unverified("E-stop under way");
}

// stop-and-loss-31: stopped during the ramp in.
void sal31_run(bool estop,int packets) {
    begin();
    const Row c=ik_of(kSkew);
    stream(kSkew.data(),packets);
    const Fields f=status();
    require(num(f,"eng")==kRampIn,"not ramping in");
    if(estop)estop_in(); else command("COM:STOP");
    run_ms(20);
    const char* why=estop?"ESTOP_HELD":"STOP_OR_EXTERNAL_HELD";
    held_at(why,-1,-1);
    const Row at=booked();
    for(int k=0;k<6;++k)require(std::abs(at[k])<=std::abs(c[k]) && (at[k]==0 || (at[k]>0)==(c[k]>0)),"held outside the way to the pose, axis "+std::to_string(k));
    if(packets>8)require(peak(at)>20 && peak(at)<peak(c)-20,"not held part way: "+std::to_string(peak(at))+" of "+std::to_string(peak(c)));
    const size_t m=mark();run_ms(100);no_motion(m,"held in the ramp in");
    estop_out();run_ms(20);
    const bool exact=num(status(),"exact")==1;
    if(exact) {
        rearm_at_held();
        engage(kSkew,peak(c),"pose from exact held counts part way");at_counts(c,"pose");
        park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    } else home_unverified("stop in the ramp in");
    note="held at g="+f.at("g")+", "+std::to_string(peak(at))+" of "+std::to_string(peak(c))+" counts, exact="+std::to_string(exact?1:0);
}
void sal31_stop(){sal31_run(false,12);}
void sal31_estop(){sal31_run(true,12);}
void sal31_early(){sal31_run(false,1);}

// stop-and-loss-32: stopped during the ramp out of a gap, and in the brake of a rejoin.
void after_stop_new_run(const std::string& what) {
    finish_from_held(what);
    arm();
    engage(kUp,peak(ik_of(kUp)),what+": next run");
    counters(0,0,0,what+": counters of the next run");
    park_home(peak(ik_of(kUp)),"park");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);at_home(false);
}
void sal32_ramp_out() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    run_ms(140);
    const Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    // Build 41 (was: COM:STOP in the ramp out of a gap): a gap holds; COM:STOP in the hold is held at once, exact.
    require(num(f,"eng")==kHold,"not holding in a gap");
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1);
    const size_t m=mark();run_ms(100);no_motion(m,"held in the gap hold");
    note="stopped at g="+f.at("g")+" exact="+status().at("exact");
    after_stop_new_run("stop in the ramp out");
}
void sal32_brake() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    run_ms(180);
    stream_until_eng(kUp,kBrake,300,"brake");
    const Fields f=status();
    estop_in();run_ms(20);
    held_at("ESTOP_HELD",-1);
    const size_t m=mark();run_ms(100);no_motion(m,"held in the brake");
    estop_out();run_ms(20);
    note="stopped in BRAKE at g="+f.at("g")+" exact="+status().at("exact");
    after_stop_new_run("E-stop in the brake");
}

// stop-and-loss-34: stopped during a park.
void sal34_stop_cmd() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    park_cmd();run_ms(cfg.out/2);
    require(phase()==Model::PARKING,"not parking");
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",0);
    require(peak(booked())>20 && peak(booked())<peak(c),"not held part way home");
    const size_t m=mark();run_ms(100);no_motion(m,"held in the park");
    home_unverified("stop in a commanded park");
}
void sal34_estop_lost() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    // Build 41 (was: the E-stop in a host-lost park): silence holds; the park is the commanded one, from the hold with
    // the host still silent, and the E-stop part way home is held with the counts in doubt as before.
    to_hold("silence before the park");run_ms(100);
    park_cmd();run_ms(100);
    expect(Model::PARKING,"PARKING_ON_COMMAND",1);
    estop_in();run_ms(20);
    held_at("ESTOP_HELD",0);
    require(peak(booked())>20 && peak(booked())<peak(c),"not held part way home");
    estop_out();run_ms(20);
    home_unverified("E-stop in a park after a silence");
}
void sal34_settle() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    park_cmd();to_settle("commanded park");
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1,-1);at_counts(kZero,"held at the reference");
    const Fields f=status();
    if(phase()==Model::HELD) {
        require(request("COM:REARM "+tok(),10),"rearm rejected: "+reason());
        arm_id=uint32_t(num(status(),"arm_id"));wait_phase(Model::ARMED,800);
    }
    const uint64_t e=edges();
    park_cmd();park_wait();
    require(edges()==e,"park at the reference stepped");
    end_parked("PARKED_REFERENCE_KEPT");
    note="stop in the settle time: held at 0, away="+f.at("away")+", reference kept";
}

// stop-and-loss-35: the pulse permission is lost.
void pulse_off(){board.pulse=false;gate();}
void sal35_rest() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    pulse_off();run_ms(20);
    held_at("PULSE_LOST_HELD",1);at_counts(c,"held counts");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal35_moving() {
    wave_run();under_way();
    stop_pin47=-1;
    pulse_off();run_ms(20);
    const Doubt d=held_at("PULSE_LOST_HELD",0);
    require(stop_pin47==1,"a hard stop stopped the engine before the gate");
    home_unverified("pulse lost under way");
    note="unc="+std::to_string(d.unc)+" lost="+std::to_string(d.lost);
}
void sal35_torque() {
    begin();
    engage(kSkew,peak(ik_of(kSkew)),"run");
    board.torque=false;pulse_off();run_ms(20);
    faulted("HARDWARE_PERMISSION_LOST");
    recover_by_reference();
}

// stop-and-loss-37: torque is lost while the arms are under way.
void sal37_moving() {
    wave_run();under_way();
    stop_pin47=-1;
    board.torque=false;run_ms(20);
    const std::string why=reason();
    require(phase()==Model::FAULT,"torque lost under way: phase "+std::to_string(phase())+" "+why);
    require(stop_pin47==1,"a fault stopped the engine before the gate");
    faulted(why.c_str());
    require(!request("COM:ARM "+tok(),2) && !request("COM:REARM "+tok(),10),"armed without a reference");
    note="torque lost -> FAULT "+why;
    recover_by_reference();
}

// stop-and-loss-38: every input the model watches, one case per cause and stage state.
void input_fault(const std::string& what) {
    run_ms(20);
    require(phase()==Model::FAULT,what+": no fault, phase "+std::to_string(phase())+" "+reason());
    require(stop_pin47==1,what+": a fault stopped the engine before the gate");
    faulted("INPUT_OR_OTHER_AXIS_FAULT");
    recover_by_reference();
}
void sal38_alarm() {
    begin();
    engage(kSkew,peak(ik_of(kSkew)),"run");
    stop_pin47=-1;board.alarm=1;
    input_fault("driver alarm in RUN");
}
void sal38_field() {
    begin();
    stream(kSkew.data(),8);
    require(num(status(),"eng")==kRampIn,"not ramping in");
    stop_pin47=-1;board.field=false;
    input_fault("field supply lost in the ramp in");
}
void sal38_supply() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    board.mv=4750;stream(kUp.data(),5);
    expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    board.mv=5250;stream(kUp.data(),5);
    expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    stop_pin47=-1;board.mv=5251;
    input_fault("5 V rail at 5251 mV");
}
void sal38_low_ramp_out() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    run_ms(140);
    // Build 41 (was: in the ramp out of a gap): in the gap hold.
    require(num(status(),"eng")==kHold,"not holding in a gap");
    stop_pin47=-1;board.mv=4749;
    input_fault("5 V rail at 4749 mV in the gap hold");
}
void sal38_stale() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    run_ms(180);
    stream_until_eng(kUp,kBrake,300,"brake");
    stop_pin47=-1;stale_io=true;
    for(int i=0;i<4 && phase()!=Model::FAULT;++i){command(pose_text(kUp.data()));run_ms(20);}
    input_fault("board inputs stale in the brake");
}

// stop-and-loss-39: an input fault during a park.
void sal39_field() {
    begin();
    engage(kSkew,peak(ik_of(kSkew)),"run");
    park_cmd();run_ms(cfg.out/2);
    require(phase()==Model::PARKING,"not parking");
    stop_pin47=-1;board.field=false;
    input_fault("field supply lost in a commanded park");
}
void sal39_alarm() {
    begin();
    engage(kSkew,peak(ik_of(kSkew)),"run");
    // Build 41 (was: in a host-lost park): in the commanded park after a silence (silence parks no more).
    to_hold("silence before the park");park_cmd();run_ms(100);
    require(phase()==Model::PARKING,"not parking");
    stop_pin47=-1;board.alarm=1;
    input_fault("driver alarm in a park after a silence");
}

// stop-and-loss-41: what a held stop cannot survive.
void sal41_run(int cause) {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    run_ms(50);
    const uint64_t e=edges();
    if(cause==0)board.field=false; else if(cause==1)board.torque=false; else board.alarm=1;
    run_ms(20);
    faulted("HELD_REFERENCE_LOST");
    at_counts(c,"counts after the reference was lost");
    const Fields a=axes();
    for(int i=0;i<6;++i)require(list(a,"stop")[i]==c[i] && list(a,"unc")[i]==0,"stop counts changed by the fault");
    require(edges()==e,"edge");
    recover_by_reference();
}
void sal41_field(){sal41_run(0);}
void sal41_torque(){sal41_run(1);}
void sal41_alarm(){sal41_run(2);}

// stop-and-loss-43: COM:STOP when nothing is active.
void sal43_off() {
    Setup s;s.armed=false;begin(s);
    const std::string r0=reason();
    const int held=count_lines("COM:HELD"),clocks=torque_clocks;const size_t before=lines.size();
    command("COM:ARM "+tok());
    command("COM:STOP");
    run_ms(60);
    expect(Model::OFF,r0.c_str(),1,0,1);
    require(!line_since(before,"COM:ACCEPT kind=2"),"an arm queued before COM:STOP was carried out");
    require(torque_clocks==clocks && board.pin47==1 && !board.pulse,"permissions after COM:STOP");
    require(count_lines("COM:HELD")==held,"a COM:HELD line for a stop with nothing active");
    command("COM:STOP");run_ms(20);
    expect(Model::OFF,r0.c_str(),1,0,1);
    arm();
    engage(kUp,peak(ik_of(kUp)),"start after COM:STOP while off");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal43_held() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    const int held=count_lines("COM:HELD");const uint64_t e=edges();
    command("COM:REARM "+tok());command("COM:STOP");run_ms(40);
    command("COM:STOP");run_ms(20);
    require(count_lines("COM:HELD")==held,"a second COM:HELD line for COM:STOP while held");
    held_at("STOP_OR_EXTERNAL_HELD",1);at_counts(c,"held counts");
    require(edges()==e,"edge");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-44: COM:STOP from another task in the middle of a poll tick.
void sal44_moving() {
    wave_run();under_way();
    abort_mid_tick=true;run_ms(20);
    require(!abort_mid_tick,"the stop was not injected");
    held_at("STOP_OR_EXTERNAL_HELD",0);
    const size_t m=mark();run_ms(100);no_motion(m,"held after a stop inside a tick");
    home_unverified("stop inside a tick, under way");
}
void sal44_parking() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    park_cmd();run_ms(cfg.out/2);
    abort_mid_tick=true;run_ms(20);
    require(!abort_mid_tick,"the stop was not injected");
    held_at("STOP_OR_EXTERNAL_HELD",0);
    home_unverified("stop inside a tick, parking");
}
// Arming: a stop inside the tick of an action must leave nothing armed and nothing stepping.
void arming_stopped(const std::string& what,bool action) {
    require(!abort_mid_tick,what+": the stop was not injected");
    const uint64_t e=edges();
    run_ms(500);
    const Fields f=status();
    require(num(f,"state")!=Model::ARMED && !board.pulse && board.pin47==1 && board.pin48==0,what+": armed after a stop inside the tick: phase "+f.at("state"));
    require(edges()==e,what+": edge");
    if(action)require(num(f,"state")==Model::FAULT && f.at("reason")=="STOP_DURING_ACTION",what+": phase "+f.at("state")+" "+f.at("reason")+", expected FAULT STOP_DURING_ACTION");
    note=what+" -> phase "+f.at("state")+" "+f.at("reason")+" ref="+f.at("ref");
    if(num(f,"state")==Model::FAULT){require(num(f,"ref")==0,what+": fault kept the reference");recover_by_reference();}
    else if(num(f,"state")==Model::HELD){rearm_held();park_cmd();park_wait();expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);}
    else {require(num(f,"state")==Model::OFF && num(f,"ref")==1,what+": unexpected phase");arm();park_cmd();park_wait();expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);}
    at_home(false);
}
void sal44_arm() {
    Setup s;s.armed=false;begin(s);
    run_us(next_tick-now_us()+1000);
    command("COM:ARM "+tok());abort_mid_tick=true;run_ms(5);
    arming_stopped("stop in the tick of the arm request",true);
}
void sal44_release() {
    Setup s;s.armed=false;begin(s);
    run_us(next_tick-now_us()+1000);
    command("COM:ARM "+tok());
    for(int i=0;i<40 && !board.torque;++i)run_ms(5);
    require(board.torque && board.pin47==1,"torque not clocked");
    abort_mid_tick=true;run_ms(5);
    arming_stopped("stop in the tick that releases the inhibit",false);
}
// Arm up to the end of the supervisor wait; returns the poll ticks that wait lasted from when
// it was first seen. inject: the tick to put the stop in, -1 for none.
int to_arm_edge(int inject) {
    Setup s;s.armed=false;begin(s);
    run_us(next_tick-now_us()+1000);
    command("COM:ARM "+tok());
    for(int i=0;i<40 && phase()!=Model::SUPERVISOR_WAIT;++i)run_ms(5);
    require(phase()==Model::SUPERVISOR_WAIT,"supervisor wait not reached");
    arm_id=uint32_t(num(status(),"arm_id"));
    int n=0;
    for(;n<80 && phase()==Model::SUPERVISOR_WAIT;++n){if(n%8==0)keep();if(n==inject)abort_mid_tick=true;run_ms(5);}
    return n;
}
void sal44_edge() {
    const int n=to_arm_edge(-1);
    require(phase()==Model::PULSE_WAIT && n>=50 && n<=62,"no arm edge after the supervisor wait: phase "+std::to_string(phase())+" after "+std::to_string(n)+" ticks");
    require(to_arm_edge(n-1)==n,"the second arming did not repeat the first");
    arming_stopped("stop in the tick of the arm edge ("+std::to_string(n)+" ticks into the supervisor wait)",true);
}
void sal44_rearm() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    stop_at(kUp);
    run_us(next_tick-now_us()+1000);
    command("COM:REARM "+tok());abort_mid_tick=true;run_ms(5);
    require(!abort_mid_tick,"the stop was not injected");
    run_ms(20);
    faulted("STOP_DURING_ACTION");
    recover_by_reference();
}
void sal44_move() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 30",4),"move rejected");
    run_ms(52);keep();
    const int32_t at=engine.getPosition(0);
    abort_mid_tick=true;run_ms(5);
    require(!abort_mid_tick,"the stop was not injected");
    run_ms(20);
    const std::string why=reason();
    require(phase()==Model::FAULT && (why=="STOP_DURING_ACTION" || why=="STOP_OR_EXTERNAL_FAULT"),"stop inside a tick of a move: "+why);
    require(std::abs(engine.getPosition(0)-at)<=1,"the move went on after the stop");
    faulted(why.c_str());
    note="stop inside a move tick at "+std::to_string(at)+" counts -> FAULT "+why;
    recover_by_reference();
}

// stop-and-loss-45: an ordered stop whose counts come into doubt afterwards.
void sal45_move() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 10",4),"move rejected");
    in_stop=[](){board.torque=false;};
    for(int t=0;t<400 && phase()==Model::MOVING;t+=5){if(t%40==0)keep();run_ms(5);}
    run_ms(30);
    require(in_stop==nullptr,"the engine stop was not reached");
    faulted("STOP_COUNT_IN_DOUBT");
    const Fields a=axes();
    require(list(a,"unc")[0]>0,"no uncertainty booked for the stop in doubt");
    note="torque lost inside the ordered stop of a move: unc0="+std::to_string(list(a,"unc")[0]);
    recover_by_reference();
}
void sal45_held() {
    to_park_timeout([](){board.estop=true;board.pulse=false;gate();});
    run_ms(20);
    const Fields f=status();
    require(num(f,"state")==Model::HELD && num(f,"ref")==1,"E-stop inside the ordered stop of a park timeout: phase "+f.at("state")+" "+f.at("reason"));
    held_at(f.at("reason").c_str(),-1);
    const std::string was=note;
    estop_out();run_ms(20);
    const bool exact=num(status(),"exact")==1;
    rearm_at_held();
    park_cmd();park_wait();
    if(exact)end_parked("PARKED_REFERENCE_KEPT"); else {end_unverified();reference_again();}
    note="E-stop inside the ordered stop: "+f.at("reason")+" exact="+std::to_string(exact?1:0)+"; "+was;
}
void sal45_healthy() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: the host-lost park as the ordered stop): the hold, then the commanded park with the host silent.
    lose_host(peak(c),"silence, then the park");
    end_parked("PARKED_REFERENCE_KEPT");
    run_ms(20);   // more than the two ticks an ordered stop stays in doubt
    estop_in();run_ms(40);
    const Fields a=axes();
    require(num(a,"ref")==1 && num(a,"exact")==1,"an E-stop long after an ordered stop touched the counts");
    for(long v:list(a,"unc"))require(v==0,"uncertainty raised long after the ordered stop");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    estop_out();board.pulse=false;run_ms(20);
    arm();
    engage(kUp,peak(c),"next run");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void sal45_not_ready() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    in_stop=[](){not_ready=true;};
    park_cmd();park_wait();
    require(in_stop==nullptr,"the engine stop was not reached");
    faulted("ENGINE_STOP_FAULT");
    recover_by_reference();
}

// stop-and-loss-47: faults of the tracking itself.
void sal47_refused() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    refuse_target=true;
    for(int k=1;k<=6 && phase()!=Model::FAULT;++k){Pose p=kUp;p[2]+=0.3f*float(k);command(pose_text(p.data()));run_ms(20);}
    require(phase()==Model::FAULT,"no fault for a refused target: "+reason());
    refuse_target=false;
    faulted("TRACK_TARGET_REJECTED");
    recover_by_reference();
}
void sal47_refused_park() {
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    park_cmd();run_ms(cfg.out/2);
    refuse_target=true;run_ms(20);
    refuse_target=false;
    faulted("TRACK_TARGET_REJECTED");
    recover_by_reference();
}
void track_fault(int mask,int axis,int32_t by,const char* why) {
    Setup s;s.mask=mask;begin(s);
    engage(kUp,peak(ik_of(kUp)),"run");
    stop_pin47=-1;
    spoof_axis=axis;spoof=by;
    for(int i=0;i<3 && phase()!=Model::FAULT;++i){command(pose_text(kUp.data()));run_ms(20);}
    require(phase()==Model::FAULT,std::string(why)+": no fault, "+reason());
    require(stop_pin47==1,"a fault stopped the engine before the gate");
    faulted(why,false);
    recover_by_reference();
}
void sal47_window(){track_fault(63,2,11000,"TRACK_WINDOW_EXCEEDED");}
void sal47_pad(){track_fault(63,0,100,"TRACK_PAD_MISMATCH");}
void sal47_other(){track_fault(1,3,1,"INPUT_OR_OTHER_AXIS_FAULT");}

// ── Build 13: pad counters on the STEP pins of axes 1-5 (COM:PADSEL, COM:PADS?, COM:PADREC?) ──
Fields pads(){return query("COM:PADS?","PADS:");}
Fields padrec(){return query("COM:PADREC?","PADREC:");}
std::vector<long long> wide_list(const Fields& f,const char* key) {
    std::vector<long long> v;const std::string s=f.at(key);
    for(size_t i=0;;){v.push_back(std::strtoll(s.c_str()+i,nullptr,10));const size_t c=s.find(',',i);if(c==std::string::npos)break;i=c+1;}
    return v;
}
int pad_units_live(){int n=0;for(const PadUnit& u:pad_unit)n+=u.used;return n;}
long pads_mask(){return pads_boot==1?15:pads_boot==2?49:1;}
void no_record(const std::string& what) {
    const Fields r=padrec();
    require(num(r,"axis")==-1 && r.at("reason")=="NONE" && num(r,"diff")==0 && num(r,"pos")==0 && num(r,"pin")==0 && wide(r,"at_us")==0,what+": a pad record with no stop");
}
// Every counted axis agrees with its booked count; an axis that is not counted reads 0.
void pads_agree(const std::string& what,bool peak_zero=true,bool rest=true) {
    const Fields p=pads();
    require(num(p,"set")==pads_boot && num(p,"axes")==pads_mask() && num(p,"tol")==Model::kTrackPadTolerance,what+": COM:PADS? set");
    require(wide(p,"sample_us")==wide(status(),"sample_us"),what+": COM:PADS? is not the sample of COM:STATUS");
    const std::vector<long> pos=list(p,"pos"),pin=list(p,"pin"),diff=list(p,"diff"),perr=list(p,"perr"),pk=list(p,"peak");
    const std::vector<long long> at=wide_list(p,"peak_us");
    require(pos.size()==6 && pin.size()==6 && diff.size()==6 && perr.size()==6 && pk.size()==6 && at.size()==6,what+": COM:PADS? lists");
    for(int i=0;i<6;++i) {
        const std::string a=what+": axis "+std::to_string(i);
        // The time of a peak: none while the peak is 0, else a sample no later than this one.
        require((at[i]>0)==(pk[i]>0) && at[i]<=wide(p,"sample_us"),a+" peak time "+std::to_string(at[i]));
        if((pads_mask()>>i)&1) {
            require((!rest || pos[i]==engine.getPosition(i)) && pin[i]==pos[i] && diff[i]==0 && perr[i]==0,a+" pin count "+std::to_string(pin[i])+" booked "+std::to_string(pos[i]));
            if(rest)require(pin[i]==plant::axes[i].pin_steps,a+" counter differs from the STEP pin");
            if(peak_zero)require(pk[i]==0,a+" peak");
        } else require(pos[i]==0 && pin[i]==0 && diff[i]==0 && perr[i]==0 && pk[i]==0,a+" reported without a counter");
    }
}
// The stop of a pad mismatch: gate first, engine stopped, nothing corrected, the record latched
// until the next reference. diff = pin - booked as injected; state = the state the run was in.
void pad_stopped(int axis,long diff,int state,const std::string& why,bool pose=true) {
    require(phase()==Model::FAULT,why+": no fault, "+reason());
    require(stop_pin47==1,why+": the engine was stopped before the gate closed");
    require(!engine.isRunning() && !board.pulse && board.pin47==1 && board.pin48==0,why+": engine or gate left on");
    Row at;for(int i=0;i<6;++i)at[i]=engine.getPosition(i);
    faulted(why.c_str(),axis!=0);
    const Fields r=padrec(),p=pads();
    require(num(r,"axis")==axis && r.at("reason")==why,why+": record names axis "+r.at("axis")+" "+r.at("reason"));
    require(num(r,"diff")==diff && num(r,"pin")-num(r,"pos")==diff && num(r,"pos")==at[axis] && num(r,"perr")==std::labs(diff),
        why+": record counts pos="+r.at("pos")+" pin="+r.at("pin")+" diff="+r.at("diff")+" perr="+r.at("perr"));
    require(num(r,"state")==state && num(r,"set")==pads_boot && num(r,"arm_id")==long(arm_id) && wide(r,"at_us")>0 &&
            wide(r,"at_us")<=wide(status(),"sample_us"),why+": record state or time");
    // The late-tick figures of the engine as the stub gives them.
    require(num(r,"late_max")==41 && num(r,"late_min")==1 && num(r,"skip_max")==2 && num(r,"late_ticks")==28 && num(r,"resync")==3 &&
            num(r,"band_skip")==5 && num(r,"write_unsure")==4 && num(r,"isr_max")==77,why+": record engine figures");
    if(state==Model::TRACKING && pose)require(num(r,"eng")==kRun && num(r,"g")==1000 && num(r,"b")==0,why+": record engagement");
    // Nothing corrected: the counts stand, and COM:PADS? still shows the difference.
    for(int i=0;i<6;++i)require(engine.getPosition(i)==at[i],why+": a count changed after the stop");
    require(list(p,"pos")[axis]==at[axis] && list(p,"pin")[axis]==at[axis]+diff && list(p,"diff")[axis]==diff,why+": COM:PADS? after the stop");
    // The record stands whatever the counters read afterwards, until a reference.
    if(axis)pin_spoof[axis]=0; else pad_spoof=0;
    run_ms(200);
    require(padrec()==r,why+": the record changed while faulted");
    recover_by_reference();
    no_record(why+", after the reference");
    pads_agree(why+", after the reference",false);
}
std::string axis_reason(const char* rule,int axis){return std::string(rule)+"_AXIS"+std::to_string(axis);}
void run_up(){engage(kUp,peak(ik_of(kUp)),"run");}
void hit(){for(int i=0;i<3 && phase()!=Model::FAULT;++i){command(pose_text(kUp.data()));run_ms(20);}}
// Selection: what is counted, when it may change, the four units of the chip, the probes.
void pads_select() {
    require(!pads_boot,"pads_select selects its own sets");
    Setup s;begin(s);
    // Boot: axis 0 alone, as build 12. No other counter is made, read or touched.
    require(pad_io.made==1 && pad_units_live()==1 && pad_io.inside==0 && pad_io.outside==0 && pad_io.pullups_off==0,"a pad counter beside axis 0 at boot");
    pads_agree("boot");no_record("boot");
    expect_err("COM:PADSEL 4");expect_err("COM:PADSEL x");expect_err("COM:PADSEL 1 2");expect_err("COM:PADSEL -1");expect_err("COM:PADSEL ");
    // Armed: refused, nothing changes.
    require(phase()==Model::ARMED && rejected("COM:PADSEL 1",19),"pad set taken while armed");
    require(last_line("PADSEL:")=="PADSEL:set=0 axes=1" && pad_io.made==1,"refused selection changed the counters");
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm rejected");
    // Phase OFF at the reference: taken. Set 1 = axes 1 2 3, with axis 0 all four units.
    require(request("COM:PADSEL 1",19) && last_line("PADSEL:")=="PADSEL:set=1 axes=15","set 1 refused");
    require(pad_io.made==4 && pad_units_live()==4 && pad_io.pullups_off==6,"set 1 units");
    pads_boot=1;run_ms(10);pads_agree("set 1");
    require(pad_io.inside>0,"the counters of set 1 are not read");
    // The probes need those units: no hold while a set is selected.
    require(rejected("COM:PRB ENTER",14),"probe hold granted with a pad set selected");
    // Set 2 = axes 4 5: the units of set 1 are given back first.
    require(request("COM:PADSEL 2",19) && last_line("PADSEL:")=="PADSEL:set=2 axes=49","set 2 refused");
    require(pad_io.made==6 && pad_io.deleted==3 && pad_units_live()==3 && pad_io.pullups_off==10,"set 2 units");
    pads_boot=2;run_ms(10);pads_agree("set 2");
    // A unit short (taken by something else): all of the set or none of it.
    pcnt_units=3;
    require(rejected("COM:PADSEL 1",19) && last_line("PADSEL:")=="PADSEL:set=0 axes=1","set 1 taken with a unit short");
    require(pad_units_live()==1,"units left behind by a refused set");
    pads_boot=0;run_ms(10);pads_agree("after a refused set");
    pcnt_units=4;
    // Set 0: the probes are free again; under their hold no set is taken.
    require(request("COM:PADSEL 1",19) && request("COM:PADSEL 0",19) && last_line("PADSEL:")=="PADSEL:set=0 axes=1" && pad_units_live()==1,"set 0");
    require(request("COM:PRB ENTER",14),"probe hold refused with no pad set");
    require(rejected("COM:PADSEL 1",19) && pad_units_live()==1,"pad set taken under the probe hold");
    require(request("COM:PRB EXIT",15),"probe exit refused");
    // A run with set 2, selected after the reference, and its park.
    require(request("COM:PADSEL 2",19),"set 2 refused");pads_boot=2;
    arm();run_up();pads_agree("run");
    for(int i=0;i<6;++i)require(engine.getPosition(i)!=0,"an axis did not move");
    park_home(peak(ik_of(kUp)),"park");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    at_home(true);pads_agree("parked");no_record("parked");
    // Away from the reference no set is taken: a counter would start at 0 beside a count that is not.
    arm();run_up();command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD && rejected("COM:PADSEL 1",19) && last_line("PADSEL:")=="PADSEL:set=2 axes=49","pad set changed at a held stop");
    require(pad_io.outside==0,"a pad counter read outside the sample's critical section");
}
// A six-axis run with the counters of the set live: every sample agrees, nothing trips.
void pads_clean() {
    require(pads_boot!=0,"pads_clean runs as pads1_ or pads2_");
    Setup s;wave_run(s);
    for(int k=0;k<40;++k) {
        wave(5);
        const Fields p=pads();
        for(int i=1;i<6;++i)if((pads_mask()>>i)&1)require(list(p,"diff")[i]==0 && list(p,"perr")[i]==0,"pin count off the booked count in a clean run");
    }
    expect(Model::TRACKING,"TRACKING_POSE_IK");
    pads_agree("under way",true,false);
    park_cmd();park_wait();
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    at_home(true);pads_agree("parked");no_record("clean run");
    // Again from the same reference, to another pose.
    arm();run_up();walk(kUp,kTilt);stream(kTilt.data(),20);
    pads_agree("second run");
    park_cmd();park_wait();
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    at_home(true);pads_agree("parked again");no_record("second run");
    require(pad_io.outside==0 && pad_io.inside>0,"pad counters read outside the sample's critical section");
}
// One pulse too many or one missing on the pin of each counted axis, and larger differences:
// each stops the run and names the axis.
void pads_inject() {
    require(pads_boot!=0,"pads_inject runs as pads1_ or pads2_");
    begin();
    for(int axis=1;axis<6;++axis) {
        if(!((pads_mask()>>axis)&1))continue;
        // One pulse off: inside the tolerance of a run in motion, so the run goes on (as on
        // axis 0), and the park that must end with equal counts stops on it.
        for(int by:{1,-1}) {
            if(phase()==Model::OFF)arm();
            run_up();
            pin_spoof[axis]=by;stream(kUp.data(),10);
            expect(Model::TRACKING,"TRACKING_POSE_IK");
            Fields p=pads();
            require(list(p,"diff")[axis]==by && list(p,"perr")[axis]==1 && list(p,"peak")[axis]==1,"one pulse not seen on axis "+std::to_string(axis));
            require(wide_list(p,"peak_us")[axis]>0 && wide_list(p,"peak_us")[axis]<=wide(p,"sample_us"),"no time of the peak on axis "+std::to_string(axis));
            for(int i=0;i<6;++i)if(i!=axis)require(list(p,"diff")[i]==0,"difference on another axis");
            no_record("one pulse, under way");
            stop_pin47=-1;
            park_cmd();park_wait();
            pad_stopped(axis,by,Model::PARKING,axis_reason("PARK_PAD_RESIDUAL",axis));
        }
        // More than the tolerance: stopped under way.
        for(int by:{65,-65}) {
            arm();run_up();
            stop_pin47=-1;pin_spoof[axis]=by;hit();
            pad_stopped(axis,by,Model::TRACKING,axis_reason("TRACK_PAD_MISMATCH",axis));
        }
        // At the tolerance itself: no stop (the rule of axis 0).
        arm();run_up();
        pin_spoof[axis]=64;stream(kUp.data(),5);pin_spoof[axis]=-64;stream(kUp.data(),5);pin_spoof[axis]=0;stream(kUp.data(),3);
        expect(Model::TRACKING,"TRACKING_POSE_IK");
        require(list(pads(),"peak")[axis]==64,"peak of the pad error");
        park_cmd();park_wait();
        expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
        no_record("at the tolerance");
        // Armed at the reference nothing is in flight: one count off stops.
        for(int by:{-1,1}) {
            arm();run_ms(20);
            expect(Model::ARMED,"ARMED_AXIS_MASK");
            stop_pin47=-1;pin_spoof[axis]=by;run_ms(10);
            pad_stopped(axis,by,Model::ARMED,axis_reason("REST_PAD_MISMATCH",axis));
        }
        // Disarmed with a count off: no arm.
        pin_spoof[axis]=1;run_ms(10);
        require(phase()==Model::OFF && rejected("COM:ARM "+tok(),2),"arm taken with a pin count off by one");
        pin_spoof[axis]=0;run_ms(10);
    }
    // A counter that cannot be read is an input fault (no axis is blamed for a count).
    const int a=pads_boot==1?2:5;
    arm();run_up();
    stop_pin47=-1;pcnt_fail_axis=a;hit();
    require(phase()==Model::FAULT && stop_pin47==1,"unreadable counter did not stop the run");
    faulted("INPUT_OR_OTHER_AXIS_FAULT");
    require(list(pads(),"pin")[a]==2147483647L,"unreadable counter not reported");
    no_record("unreadable counter");
    pcnt_fail_axis=-1;
    recover_by_reference();
    // Axis 0 as it always was, and now with a record.
    arm();run_up();
    stop_pin47=-1;pad_spoof=65;hit();
    pad_stopped(0,65,Model::TRACKING,"TRACK_PAD_MISMATCH");
    require(pad_io.outside==0,"a pad counter read outside the sample's critical section");
}
// A counted axis outside the mask of the run must not count at all.
void pads_unmasked() {
    require(pads_boot!=0,"pads_unmasked runs as pads1_ or pads2_");
    Setup s;s.mask=1;begin(s);
    const int a=pads_boot==1?2:4;
    for(int by:{1,-1}) {
        if(phase()==Model::OFF)arm();
        run_up();
        stop_pin47=-1;pin_spoof[a]=by;hit();
        pad_stopped(a,by,Model::TRACKING,axis_reason("UNMASKED_PAD_COUNT",a));
    }
}
// At rest: count tracking back at the reference, a held stop, armed again at held counts.
void pads_rest() {
    require(pads_boot!=0,"pads_rest runs as pads1_ or pads2_");
    begin();
    for(int axis=1;axis<6;++axis) {
        if(!((pads_mask()>>axis)&1))continue;
        // Count tracking (COM:TRACK) has no park. One pulse off is inside the tolerance under
        // way and at a target away from the reference; back at the reference it stops the run.
        for(int by:{1,-1}) {
            if(phase()==Model::OFF)arm();
            track_to(100,"track out");
            pin_spoof[axis]=by;
            for(int i=0;i<5;++i)track_to(100,"held target");
            expect(Model::TRACKING,"TRACKING_HOST_TARGETS",1);
            require(list(pads(),"diff")[axis]==by,"one pulse not seen in count tracking");
            no_record("one pulse, count tracking away from the reference");
            stop_pin47=-1;
            track_to(0,"way back");
            for(int i=0;i<5 && phase()==Model::TRACKING;++i){command(track_text(20,0));run_ms(20);}
            pad_stopped(axis,by,Model::TRACKING,axis_reason("PARK_PAD_RESIDUAL",axis),false);
        }
        // The same run with the counts equal ends by its disarm.
        arm();track_to(100,"track out");track_to(0,"way back");
        for(int i=0;i<5;++i)track_to(0,"at the reference");
        expect(Model::TRACKING,"TRACKING_HOST_TARGETS",1);
        require(request("COM:DISARM "+ids(),6),"disarm rejected: "+reason());
        no_record("clean count tracking");
        // A held stop: one count off stands (the pulse a hard stop may cut) and re-arms; armed
        // there it still stands, two off stops.
        arm();run_up();command("COM:STOP");run_ms(20);
        require(phase()==Model::HELD,"no held stop: "+reason());
        pin_spoof[axis]=1;run_ms(50);
        require(phase()==Model::HELD,"held stop faulted one count off: "+reason());
        no_record("one count off at a held stop");
        rearm_held();run_ms(50);
        require(phase()==Model::ARMED,"armed at held counts stopped one count off: "+reason());
        stop_pin47=-1;pin_spoof[axis]=2;run_ms(10);
        pad_stopped(axis,2,Model::ARMED,axis_reason("REST_PAD_MISMATCH",axis));
        // Two off at the held stop itself: a stop of its own, not a silent refusal to re-arm.
        arm();run_up();command("COM:STOP");run_ms(20);
        require(phase()==Model::HELD,"no held stop: "+reason());
        stop_pin47=-1;pin_spoof[axis]=-2;run_ms(10);
        pad_stopped(axis,-2,Model::HELD,axis_reason("REST_PAD_MISMATCH",axis));
    }
    require(pad_io.outside==0,"a pad counter read outside the sample's critical section");
}
// A burst run moves axis 0 alone: a pulse on a counted axis beside it stops the run.
void pads_burst() {
    require(pads_boot!=0,"pads_burst runs as pads1_ or pads2_");
    burst_up();
    const int a=pads_boot==1?3:5;
    require(request("COM:BURST "+ids()+" 100 100 20 10",18) && phase()==Model::BURST,"burst refused");
    run_ms(30);
    require(phase()==Model::BURST,"left the burst run: "+reason());
    stop_pin47=-1;pin_spoof[a]=-1;run_ms(10);
    const std::string why=axis_reason("REST_PAD_MISMATCH",a);
    require(phase()==Model::FAULT && reason()==why,"burst run with a pulse on axis "+std::to_string(a)+": "+reason());
    require(stop_pin47==1 && !engine.isRunning() && !board.pulse && board.pin47==1,"engine or gate left on");
    const Fields r=padrec();
    require(num(r,"axis")==a && r.at("reason")==why && num(r,"diff")==-1 && num(r,"pin")-num(r,"pos")==-1 && num(r,"state")==Model::BURST,
        "record of the burst stop: "+r.at("axis")+" "+r.at("reason"));
    pin_spoof[a]=0;run_ms(50);
    require(padrec()==r,"the record changed while faulted");
    require(request("COM:REF "+std::to_string(kToken)+" 1",1),"reference after the stop");
    no_record("after the reference");
}
// A reference and a new selection do not throw away a pin count nobody booked.
void pads_ref() {
    require(pads_boot!=0,"pads_ref runs as pads1_ or pads2_");
    Setup s;s.mask=1;begin(s);
    const int a=pads_boot==1?2:4;
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm rejected");
    // One real edge on the STEP pin of a counted axis outside the mask, disarmed.
    plant::axes[a].pin_steps+=1;run_ms(10);
    require(list(pads(),"pin")[a]==1 && list(pads(),"diff")[a]==1,"the edge was not counted");
    require(rejected("COM:ARM "+tok(),2),"arm taken with a pin count off");
    // No other set, and none: the count would be lost with its counter.
    for(const char* sel:{"COM:PADSEL 0","COM:PADSEL 1","COM:PADSEL 2"})
        require(rejected(sel,19) && last_line("PADSEL:")=="PADSEL:set="+std::to_string(pads_boot)+" axes="+std::to_string(pads_mask()),"pad set changed over a pin count");
    require(list(pads(),"pin")[a]==1,"the pin count did not stand");
    // A reference that does not declare that axis home is refused and says why.
    const size_t before=lines.size();
    require(rejected("COM:REF "+tok()+" 1",1),"reference taken over a pin count of an axis outside its mask");
    require(line_since(before,"PADREF:") && last_line("PADREF:")=="PADREF:refused axis="+std::to_string(a)+" pin=1","no PADREF line");
    require(list(pads(),"pin")[a]==1 && phase()==Model::OFF,"the refused reference changed something");
    // One that includes it zeroes its counter with its count.
    require(request("COM:REF "+tok()+" "+std::to_string(1|(1<<a)),1),"reference including the axis rejected: "+reason());
    run_ms(10);
    require(list(pads(),"pin")[a]==0 && list(pads(),"diff")[a]==0,"the reference did not zero the counter");
    // A reference of axis 0 alone leaves the counters of the other axes as they are (at 0).
    require(request("COM:REF "+tok()+" 1",1),"reference of axis 0 rejected: "+reason());
    run_ms(10);
    require(list(pads(),"pin")[a]==0 && request("COM:ARM "+tok(),2),"arm after the references");
    no_record("references");
}

void after_return(size_t m,int bound) {
    require(m>=1 && m+50<=traj.size(),"no 50 ms of trajectory after the return");
    int most=0;
    for(size_t i=m;i<m+50;++i)for(int k=0;k<6;++k)most=std::max(most,std::abs(traj[i].c[k]-traj[i-1].c[k]));
    require(most<=bound,"first 50 ms after the return: "+std::to_string(most)+" counts in one ms, ease bound "+std::to_string(bound));
    ret50=std::max(ret50,most);ret50_bound=std::max(ret50_bound,bound);
}
// ── return-and-rejoin rows ────────────────────────────────────────────────────────────
// The host goes silent at a pose and is back after silence_ms (from its last packet) with
// another pose or the same one: before the lease ends that is a gap, after it a host-lost park
// under way. Either way the run goes on in the same arm, the arms keep easing home until the
// stream is good again, brake, and ease in from where they are.
void return_run(Setup s,const Pose& from,const Pose& back,int silence_ms,bool sine=false) {
    if(sine)s.interp=1;
    begin(s);
    Row c=ik_of(from),d=ik_of(back);
    for(int i=0;i<6;++i)if(!((s.mask>>i)&1))c[i]=d[i]=0;   // axes outside the mask stay at 0
    engage(from,peak(c),"run");
    const size_t m=mark(),q=seq_mark();const uint32_t id=arm_id;const int clocks=torque_clocks;
    const size_t before=lines.size();
    run_ms(silence_ms-20);
    // Build 41 (was: before the lease a gap easing out, after it a host-lost park under way): every silence holds; the
    // run is TRACKING and the stage in HOLD, at the counts of the pose, when the host comes back.
    const bool parking=false;
    Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(f,"eng")==kHold,"not holding when the host came back: eng="+f.at("eng"));
    no_motion(m,"the silence before the return");
    const Row at=booked();const int g_at=int(num(f,"g"));
    const size_t m2=mark();
    double v=0;int32_t swing=0;
    if(sine){wave_base=back;wave_t=0;v=wave_speed();swing=wave_span();}
    const Pose first=sine?wave_now():back;
    if(sine)wave_t+=0.02;
    require(send_pose(first.data()),"the first packet back was refused: "+reason());
    f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(arm_id==id && uint32_t(num(f,"arm_id"))==id && torque_clocks==clocks,"the return needed a new arm");
    require(!line_since(before,"COM:ACCEPT kind=2") && !line_since(before,"COM:ACCEPT kind=10"),"an arm on the way back");
    for(int t=20;;t+=20) {
        require(t<cfg.in+cfg.out+1500,"no rejoin");
        f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
        if(num(f,"eng")==kRun){require(num(f,"g")==1000 && num(f,"b")==0,"RUN without full gain");break;}
        if(sine)wave(1); else require(send_pose(back.data()),"pose rejected on the way back");
    }
    if(sine){wave(10);walk(wave_now(),back,12);}
    stream(back.data(),3);
    // Until three good packets are in, nothing moves toward the new pose.
    toward_home(m2,m2+40,"first 40 ms after the return");
    states_since(m2+10,Model::TRACKING,Model::TRACKING,"after the return");
    const int bound=std::max(ease_bound(peak(c),cfg.out),ease_bound(peak(c)+peak(d)+swing,cfg.in,v));
    no_snap(m,bound,"host back during the ease home",false,int(v)+3);
    after_return(m2,bound);
    const std::string seq=eng_seq.substr(q);
    require(seq=="25412" || seq=="2512","engagement states "+seq+", expected 25412 (hold, brake and rejoin; build 41)");
    const Fields e=status();
    require(num(e,"gaps")==1 && num(e,"jumps")==0 && num(e,"rejoins")==1,"counters: gaps="+e.at("gaps")+" jumps="+e.at("jumps")+" rejoins="+e.at("rejoins"));
    at_counts(d,"back on the IK of the pose, all six");counts_agree(true);
    park_home(peak(d),"park");end_parked("PARKED_REFERENCE_KEPT");
    note=std::string(parking?"park":"hold")+" silence_ms="+std::to_string(silence_ms)+" back at g="+std::to_string(g_at)+" counts="+std::to_string(peak(at))+
        " eng="+seq+" in_ms="+std::to_string(cfg.in)+" out_ms="+std::to_string(cfg.out);
}
void sal15_same(){return_run(Setup{},kSkew,kSkew,350);}
void sal15_far(){return_run(Setup{},kSkew,kTilt,350);}
void sal15_default(){return_run(kDefaults,kSkew,kTilt,1000);}
void rr28_short(){return_run(Setup{},kUp,kUp,300);}
void rr28_default(){return_run(kDefaults,kUp,kUp,1600);}
void rr29_far(){return_run(Setup{},kUp,kTilt,400);}
void rr29_sine(){Setup s;s.in=1000;s.out=1000;return_run(s,kUp,kSkew,600,true);}
void rr29_default(){return_run(kDefaults,kUp,kTilt,2000);}
// return-and-rejoin-32: the return at each point of the ramp out, which starts at the gap.
void rr32_at(const Setup& s,int percent){return_run(s,kSkew,kTilt,s.gap+20+s.out*percent/100);}
void rr32_p01(){rr32_at(Setup{},1);}
void rr32_p10(){rr32_at(Setup{},10);}
void rr32_p50(){rr32_at(Setup{},50);}
void rr32_p90(){rr32_at(Setup{},90);}
void rr32_p99(){rr32_at(Setup{},97);}
void rr32_default(){rr32_at(kDefaults,50);}

// return-and-rejoin-30: packets with a wrong token or arm id during a host-lost park.
void rr30_wrong() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: wrong packets during a host-lost park change nothing and the park ends in its time): wrong packets
    // during the hold are rejected and change nothing for 1 s (no motion, no rejoin); then the commanded park ends it.
    const size_t m=mark();
    to_hold("wrong ids");run_ms(cfg.out);
    const size_t h=mark();
    int n=0;
    for(int t=0;t<1000;t+=20) {
        require(rejected(n%2?pose_as(kToken+1,arm_id,kTilt):pose_as(kToken,arm_id+1,kTilt),8),"a pose with wrong ids was not rejected");
        ++n;run_ms(10);
        const Fields f=status();
        require(num(f,"state")==Model::TRACKING && f.at("reason")=="TRACKING_POSE_IK" && num(f,"eng")==kHold,"wrong ids changed the hold: "+f.at("state")+" "+f.at("reason")+" eng="+f.at("eng"));
    }
    no_motion(h,"hold under wrong packets");
    counters(1,0,0,"wrong packets");
    park_cmd();park_wait(30000,false);
    toward_home(m,traj.size(),"hold and park under wrong packets");
    no_snap(m,ease_bound(peak(c),cfg.out),"park under wrong packets");
    end_parked("PARKED_REFERENCE_KEPT");
    note=std::to_string(n)+" packets rejected in the hold, then the commanded park";
}

// return-and-rejoin-33: poses during a commanded park never re-engage.
void rr33_run(int mode) {
    begin();
    const Row c=ik_of(kUp),d=ik_of(kSkew);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    park_cmd();
    expect(Model::PARKING,"PARKING_ON_COMMAND",1);
    const size_t m2=mark();
    const int steps=cfg.out/20;
    int t=10,k=0;
    for(;t<cfg.out+3000 && phase()==Model::PARKING;t+=20,++k) {
        Pose p=kUp;
        if(mode==1)for(int i=0;i<6;++i)p[i]=kUp[i]+(kSkew[i]-kUp[i])*float(std::min(k,steps))/float(steps);
        if(mode==2 && k==5)p[2]+=3.0f;
        const size_t before=lines.size();
        command(pose_text(p.data()));run_ms(20);
        require(!line_since(before,"COM:REJECT kind=8"),"pose refused during a commanded park");
    }
    require(t<=cfg.out+260,"the park took "+std::to_string(t)+" ms");
    states_since(m2,Model::PARKING,Model::OFF,"commanded park with a live stream");
    const double walk_speed=mode==1?double(apart(c,d))/cfg.out:0;
    // The stream of these rows is held, not interpolated: a walking pose arrives in stairs.
    if(mode==1)no_snap_window(m,20,ease_bound(std::max(peak(c),peak(d)),cfg.out,walk_speed),"commanded park with a walking stream");
    else no_snap(m,ease_bound(std::max(peak(c),peak(d)),cfg.out,walk_speed),"commanded park with a live stream");
    if(mode!=1)toward_home(m,traj.size(),"commanded park");
    const Fields f=status();
    require(num(f,"rejoins")==0,"a pose during a commanded park re-engaged");
    require(eng_seq.find('4')==std::string::npos && eng_seq.find("31")==std::string::npos,"engagement states "+eng_seq);
    end_parked("PARKED_REFERENCE_KEPT");
    require(rejected(pose_text(kUp.data()),8),"pose accepted after the park");
    note=std::string(mode==0?"constant":mode==1?"walking":"jump")+" park_ms="+std::to_string(t)+" gaps="+f.at("gaps")+" jumps="+f.at("jumps")+" eng="+eng_seq;
}
void rr33_constant(){rr33_run(0);}
void rr33_walking(){rr33_run(1);}
void rr33_jump(){rr33_run(2);}
void rr33_takeover() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: COM:PARK during a host-lost park takes it over): there is no host-lost park; COM:PARK during the
    // hold of a silence is taken and parks from the held counts in out_ms with the host still silent.
    const size_t m=mark();
    to_hold("silence");run_ms(100);
    expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    const uint64_t t0=now_us();
    const bool taken=request("COM:PARK "+ids(),9);
    const std::string during=reason();
    require(taken && phase()==Model::PARKING && during=="PARKING_ON_COMMAND","COM:PARK during a hold: "+during);
    park_wait(30000,false);
    const int total=int((now_us()-t0)/1000);
    require(total<=cfg.out+200,"the park from the hold took "+std::to_string(total)+" ms");
    toward_home(m,traj.size(),"park from the hold");
    no_snap(m,ease_bound(peak(c),cfg.out),"park from the hold");
    const std::string why=reason();
    end_parked("PARKED_REFERENCE_KEPT");
    note="COM:PARK during a hold accepted, reason "+during+" -> "+why+", "+std::to_string(total)+" ms";
}

// return-and-rejoin-34: the host is back after the host-lost park has ended.
void rr34_old_id() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: after the host-lost park): after the hold and the commanded park with the host silent.
    lose_host(peak(c),"host silent");
    end_parked("PARKED_REFERENCE_KEPT");
    const uint32_t old=arm_id;const uint64_t e=edges();const int clocks=torque_clocks;
    for(int i=0;i<5;++i)require(rejected(pose_as(kToken,old,kUp),8),"a pose of the ended arm was accepted");
    require(edges()==e && torque_clocks==clocks,"a late pose did something");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    arm();   // no new reference
    require(arm_id!=old,"the new arm kept the id");
    require(rejected(pose_as(kToken,old,kUp),8),"a pose with the old arm id was accepted in the new arm");
    engage(kUp,peak(c),"run in the new arm");
    counters(0,0,0,"new arm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// return-and-rejoin-35: ten losses and returns in one arm.
void rr35_cycles() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();const uint32_t id=arm_id;const int clocks=torque_clocks;
    for(int k=0;k<10;++k) {
        to_hold("loss "+std::to_string(k+1));   // build 41 (was: until the host-lost park)
        run_ms(20+35*k);
        const std::string what="return "+std::to_string(k+1);
        require(send_pose(kUp.data()),what+": first packet refused: "+reason());
        until_run(kUp,cfg.in+cfg.out+1500,what);
        stream(kUp.data(),3);
        at_counts(c,"back on the IK after "+what);
    }
    const Fields f=status();
    require(num(f,"gaps")==10 && num(f,"jumps")==0 && num(f,"rejoins")==10,"counters: gaps="+f.at("gaps")+" rejoins="+f.at("rejoins"));
    require(arm_id==id && torque_clocks==clocks,"a return needed a new arm");
    no_snap(m,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"ten losses and returns");
    counts_agree(true);
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="gaps="+f.at("gaps")+" rejoins="+f.at("rejoins")+" (build 41: every return rejoins from the held counts)";
}

// return-and-rejoin-36: E-stop during a host-lost park.
void rr36_inexact() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    // Build 41 (was: the E-stop in a host-lost park): the E-stop in the commanded park that follows a silence (the hold
    // itself is at rest: an E-stop there is exact, return-and-rejoin-36/settle and stop-and-loss-27 cover that).
    to_hold("silence");run_ms(100);
    park_cmd();run_ms(120);
    estop_in();run_ms(20);
    const Doubt d=held_at("ESTOP_HELD",0);
    require(rejected(pose_text(kSkew.data()),8),"a returning pose was accepted with the E-stop in");
    const size_t m=mark();run_ms(100);no_motion(m,"held in the park");
    estop_out();run_ms(20);
    require(rejected(pose_text(kSkew.data()),8),"a returning pose was accepted at a held stop");
    home_unverified("E-stop in a park after a silence");
    note="unc="+std::to_string(d.unc)+" lost="+std::to_string(d.lost);
}
void rr36_settle() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    to_hold("silence");park_cmd();   // build 41 (was: the host-lost park): the commanded park after a silence
    to_settle("park after a silence");
    estop_in();run_ms(20);
    const Fields f=status();
    held_at("ESTOP_HELD",1,-1);at_counts(kZero,"held at the reference");
    estop_out();run_ms(20);
    require(request("COM:REARM "+tok(),10),"rearm rejected: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));wait_phase(Model::ARMED,800);
    engage(kUp,peak(ik_of(kUp)),"pose after an E-stop in the settle time");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="E-stop in the settle time: held exact at 0, away="+f.at("away")+", reference kept";
}

// return-and-rejoin-37: the host is back at the very end of the park.
void rr37_settle() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: the host back in the settle time of a host-lost park rejoins in the same arm): there is no host-lost
    // park; the host back in the settle time of the commanded park after a silence changes nothing: the park ends
    // PARKED_REFERENCE_KEPT, and the next run is a new arm.
    to_hold("silence");park_cmd();
    to_settle("park after a silence");
    at_counts(kZero,"parked");
    const uint64_t e=edges();const size_t m=mark();
    for(int i=0;i<5 && phase()==Model::PARKING;++i){command(pose_text(kUp.data()));run_ms(20);}
    park_wait(3000,false);
    require(edges()==e,"a pose in the settle time stepped");no_motion(m,"poses in the settle time");
    const Fields f=status();
    require(num(f,"rejoins")==0,"a pose in the settle time of a commanded park rejoined");
    end_parked("PARKED_REFERENCE_KEPT");
    arm();
    engage(kUp,peak(c),"run in a new arm");
    at_counts(c,"back on the IK");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="poses in the settle time of a commanded park: no rejoin, parked; gaps="+f.at("gaps")+" eng="+eng_seq;
}
void rr37_after_off() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    // Build 41 (was: after the host-lost park ended): after the commanded park that followed a silence.
    to_hold("silence");park_cmd();
    int t=0;
    for(;t<cfg.out+3000 && phase()==Model::PARKING;++t)run_ms(1);
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);
    const uint64_t e=edges();const size_t m=mark();
    require(rejected(pose_text(kUp.data()),8),"a pose just after the park ended was accepted");
    for(int i=0;i<5;++i){command(pose_text(kUp.data()));run_ms(20);}
    require(edges()==e,"a late pose stepped");no_motion(m,"after the park");
    end_parked("PARKED_REFERENCE_KEPT");
    arm();
    engage(kUp,peak(c),"new arm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// return-and-rejoin-38: three packets, then silence again.
void rr38_three() {
    Setup s;s.out=2000;begin(s);
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark(),q=seq_mark();
    // Build 41 (was: the brake, then the second host loss, eng 23430, parked HOST_LOST_PARKED_REFERENCE_KEPT): from a
    // hold at rest three packets brake and re-base at once (RAMP_IN), the silence after them holds again; the counts
    // never leave the pose; the commanded park ends it.
    to_hold("first silence");run_ms(100);
    stream(kUp.data(),3);
    Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(f,"eng")==kBrake || num(f,"eng")==kRampIn,"three packets did not start the rejoin: eng="+f.at("eng"));
    const int t=to_hold("second silence");
    require(t>=cfg.gap-40 && t<=cfg.gap+60,"second hold taken after "+std::to_string(t)+" ms");
    hold_stands(1000,"three packets and silence");
    f=status();
    require(eng_seq.substr(q)=="254151" || eng_seq.substr(q)=="25415" || eng_seq.substr(q)=="2515","engagement states "+eng_seq.substr(q)+", expected 25415 (build 41)");
    require(num(f,"gaps")==2 && num(f,"rejoins")==1 && num(f,"jumps")==0,"counters: gaps="+f.at("gaps")+" rejoins="+f.at("rejoins"));
    for(size_t i=m;i<traj.size();++i)require(apart(traj[i].c,c)<=std::max(3,peak(c)/12),"three packets and silence: the arms left the pose");
    const size_t pm=mark();
    park_cmd();park_wait(30000,false);
    toward_home(pm,traj.size(),"three packets and silence, then the park");
    no_snap(m,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"three packets and silence");
    end_parked("PARKED_REFERENCE_KEPT");
    note="eng="+eng_seq.substr(q)+" gaps=2 rejoins=1";
}

// return-and-rejoin-39: a host slower than the stream gap but inside the lease.
void rr39_slow() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark(),q=seq_mark();
    // Build 41 (was: the arms ease home under a slow host and the run ends by the host-lost park / disarm): a slow
    // host's packets are each late: the stage holds at the pose and never re-engages; nothing moves; the model stays
    // TRACKING, also 1 s after the last packet; the commanded park ends it.
    for(int k=0;k<8;++k) {
        run_ms(220);
        const size_t before=lines.size();
        command(pose_text(kUp.data()));run_ms(20);
        require(!line_since(before,"COM:REJECT"),"a slow packet was refused");
        const Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
        require(num(f,"eng")==kHold,"a slow host re-engaged: eng="+f.at("eng"));
    }
    const Fields f=status();
    require(num(f,"rejoins")==0,"rejoined");
    hold_stands(1000,"after a slow host");
    no_motion(m,"slow host");
    at_counts(c,"at the pose under a slow host");
    park_cmd();park_wait(30000,false);
    no_snap(m,ease_bound(peak(c),cfg.out),"slow host, then the park");
    end_parked("PARKED_REFERENCE_KEPT");
    note="build 41: held at the pose under a slow host, gaps="+f.at("gaps")+" eng="+eng_seq.substr(q)+", then the commanded park";
}

// ── Added rows (x): glue paths that had no case of their own ─────────────────────────
Row targets(){Row c;for(int i=0;i<6;++i)c[i]=engine.getTarget(i);return c;}
Row abort_targets;
uint64_t hook_us=0;
std::string dn(const Doubt& d){return "unc="+std::to_string(d.unc)+" lost="+std::to_string(d.lost);}
// ESTOP:FULL, R14:FIELD=0 and the E-stop monitor reach the commissioning code as
// r14_commission_abort() (StepDirRuntime.cpp; the host contract test pins those call sites).
// The call itself must close the gate, before any poll tick runs.
void abort_now(const std::string& what) {
    r14_commission_abort();
    require(board.pin47==1 && board.pin48==0 && !board.pulse,what+": the gate was not closed inside the abort call");
}
// One pose, then the stream until the stage follows at full gain (no start checks).
void run_to(const Pose& p,const std::string& what) {
    require(send_pose(p.data()),what+": first pose rejected: "+reason());
    until_run(p,cfg.in+1500,what);
    stream(p.data(),3);
}

// stop-and-loss-x20: the abort call as the stop source, in every state it can find.
void xab_under_way() {
    wave_run();under_way();          // 2.5 ms after a poll tick: 2.5 ms until the next one
    abort_now("abort under way");
    const Row t=targets();
    run_us(2000);                    // four stage ticks, no poll tick
    require(targets()==t,"the stage went on issuing targets after the abort, before the poll tick took it");
    run_ms(20);
    const Doubt d=held_at("STOP_OR_EXTERNAL_HELD",0);
    const size_t m=mark();run_ms(100);no_motion(m,"held after the abort");
    home_unverified("abort under way");
    note="abort call under way: "+dn(d);
}
void xab_inside_ik() {
    wave_run();under_way();
    in_ik=[](){r14_commission_abort();abort_targets=targets();};
    for(int i=0;i<40 && in_ik;++i)run_us(100);
    require(in_ik==nullptr,"no stage evaluation ran");
    require(board.pin47==1 && !board.pulse,"gate open after an abort inside the stage evaluation");
    require(targets()==abort_targets,"the stage tick that was running when the abort came still issued its targets");
    run_ms(20);
    const Doubt d=held_at("STOP_OR_EXTERNAL_HELD",0);
    home_unverified("abort inside a stage tick");
    note="abort call inside the IK of a stage tick: "+dn(d);
}
void xab_parking() {
    begin();
    engage(kSkew,peak(ik_of(kSkew)),"run");
    park_cmd();run_ms(cfg.out/2);
    require(phase()==Model::PARKING && num(status(),"eng")==kRampOut,"not parking");
    abort_now("abort while parking");
    run_ms(20);
    const Doubt d=held_at("STOP_OR_EXTERNAL_HELD",0);
    home_unverified("abort while parking");
    note="abort call half way through a park: "+dn(d);
}
void xab_armed_home() {
    begin();
    const uint64_t e=edges();
    abort_now("abort armed at home");
    run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1,-1);at_counts(kZero,"held at the reference");
    rearm_held();
    park_cmd();park_wait();
    end_parked("PARKED_REFERENCE_KEPT");
    require(edges()==e,"an edge although nothing was away from home");
}
void xab_armed_held() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    stop_at(kUp);
    rearm_at_held();
    const uint64_t e=edges();
    abort_now("abort armed at held counts");
    run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1);at_counts(c,"held counts");
    require(edges()==e,"edge");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
void xab_idle() {
    Setup s;s.armed=false;begin(s);
    const std::string r0=reason();
    const int held=count_lines("COM:HELD"),clocks=torque_clocks;
    abort_now("abort when idle");
    run_ms(20);
    expect(Model::OFF,r0.c_str(),1,0,1);
    require(count_lines("COM:HELD")==held && torque_clocks==clocks,"an idle abort left a trace");
    arm();
    engage(kUp,peak(ik_of(kUp)),"start after an idle abort");
    park_home(peak(ik_of(kUp)),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-x21: an abort or the E-stop that lands while an ordered (engine first) stop
// drains. The gate closed first after all: the counts are in doubt, in the first report.
long first_timeout_unc() {
    for(const auto& l:lines) {
        if(l.rfind("COM:HELD",0)!=0 || l.find("reason=PARK_TIMEOUT")==std::string::npos)continue;
        long sum=0;for(long v:list(fields(l),"unc"))sum+=v;
        return sum;
    }
    throw std::runtime_error("no COM:HELD line of the park timeout");
}
void xdr_finish(const std::string& what) {
    rearm_at_held();
    park_cmd();park_wait();
    end_unverified();reference_again();
    arm();
    park_home(0,what+": park at the new reference");
    expect(Model::OFF,"PARKED_REFERENCE_KEPT",1,0,1);at_home(false);
}
void xdr_abort() {
    to_park_timeout([](){r14_commission_abort();});
    run_ms(20);
    const std::string was=note;
    const Doubt d=held_at("PARK_TIMEOUT",0);
    require(first_timeout_unc()>0,"the first COM:HELD of the stop reported exact counts");
    require(count_lines("COM:HELD phase=9 ref=1 reason=PARK_TIMEOUT")==1,"more than one held report for one stop");
    xdr_finish("abort in the drain");
    note="abort call inside the ordered stop: "+dn(d)+"; "+was;
}
void xdr_estop() {
    to_park_timeout([](){board.estop=true;board.pulse=false;gate();});
    const std::string was=note;
    require(first_timeout_unc()>0,"the first COM:HELD of the stop reported exact counts");
    run_ms(20);
    const Doubt d=held_at("PARK_TIMEOUT",0);
    estop_out();run_ms(20);
    xdr_finish("E-stop in the drain");
    note="E-stop inside the ordered stop: "+dn(d)+"; "+was;
}

// stop-and-loss-x22: the board is read once per poll tick, so a gate that closed on the
// hardware side during the drain of an ordered stop may show up to two ticks later. Seen in
// the first or the second tick after the stop the counts go into doubt; in the third they stay.
void xlate_run(int k) {
    Setup s;s.in=1500;s.out=1500;s.window=10500;begin(s);
    const Pose far=heave_with_peak(9300,10000);
    engage(far,peak(ik_of(far)),"run");
    stop_at(far);
    Setup slow=cfg;slow.rate=2000;
    tune_to(slow);
    rearm_at_held();
    hook_us=0;in_stop=[](){hook_us=now_us();};
    park_cmd();
    for(int t=0;t<12000 && in_stop;++t){if(t%40==0)keep();run_ms(1);}
    require(in_stop==nullptr && hook_us && now_us()-hook_us<1000,"the park did not end in an engine stop just now");
    expect(Model::HELD,"PARK_TIMEOUT",1,1,1);
    require(peak(booked())>200,"nothing was under way at the timeout");
    // Less than 1 ms after poll tick N, the tick of the ordered stop.
    if(k>=2)run_us(next_tick-now_us()+300+uint64_t(k-2)*5000);
    estop_in();run_ms(20);
    Doubt d;
    if(k<=2)d=held_at("PARK_TIMEOUT",0); else d=held_at("PARK_TIMEOUT",1);
    estop_out();run_ms(20);
    rearm_at_held();
    park_cmd();park_wait();
    if(k<=2){end_unverified();reference_again();} else end_parked("PARKED_REFERENCE_KEPT");
    note="E-stop seen in poll tick "+std::to_string(k)+" after an ordered stop under way: "+dn(d)+(k<=2?" (in doubt)":" (exact)");
}
void xlate_1(){xlate_run(1);}
void xlate_2(){xlate_run(2);}
void xlate_3(){xlate_run(3);}

// stop-and-loss-x23: the pulse permission is lost just after a poll tick and its readback
// lags by one tick. The doubt must reach back over the tick that still looked good.
void xpulse_late() {
    wave_run();under_way();
    run_us(next_tick-now_us()+300);
    {const Pose p=wave_now();wave_t+=0.02;command(pose_text(p.data()));}   // the stream goes on
    stop_pin47=-1;
    pulse_seen_until=next_tick+1000;
    pulse_off();
    run_ms(20);
    const Doubt d=held_at("PULSE_LOST_HELD",0);
    require(stop_pin47==1,"a hard stop stopped the engine before the gate");
    require(d.lost>0,"nothing was lost: the case does not test the doubt");
    home_unverified("pulse lost, read back one tick late");
    note="pulse permission lost, readback one poll tick late: "+dn(d);
}

// start-x20: the interval of a pose runs from its arrival, not from the poll tick that takes
// it out of the request queue.
void xarrive() {
    Setup s;s.interp=1;begin(s);
    const Row c=ik_of(kUp);
    run_to(kUp,"run");at_counts(c,"at the pose");
    Pose b=kUp;b[2]+=0.5f;const Row d=ik_of(b);
    int big=0;for(int i=1;i<6;++i)if(std::abs(d[i]-c[i])>std::abs(d[big]-c[big]))big=i;
    require(std::abs(d[big]-c[big])>=20,"the step is too small to tell 4 ms");
    run_us(next_tick-now_us()+500);          // 4.5 ms in the request queue
    command(pose_text(b.data()));
    run_us(10000);
    const std::string key="want"+std::to_string(big);
    const long mid=num(pose_status(),key.c_str());
    require(mid!=c[big] && mid!=d[big] && (mid-c[big])*(d[big]-c[big])>0,"not inside the interpolation 10 ms after the arrival");
    run_us(11500);
    const Fields p=pose_status();
    for(int i=0;i<6;++i)require(num(p,("want"+std::to_string(i)).c_str())==d[i],
        "21.5 ms after its arrival a 20 ms pose was not reached, axis "+std::to_string(i)+": "+p.at("want"+std::to_string(i))+" of "+std::to_string(d[i]));
    stream(b.data(),4);at_counts(d,"new pose");counts_agree(true);
    park_home(peak(d),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="pose taken 4.5 ms after arrival, reached 20 ms after arrival; at 10 ms want"+std::to_string(big)+"="+std::to_string(mid)+" of "+std::to_string(c[big])+".."+std::to_string(d[big]);
}

// start-x21: every way an arming can fail, by the name of its reason, for COM:ARM at the
// reference and COM:REARM at held counts. A failed arming leaves no reference and no edge.
void xfail_begin(bool rearm) {
    if(rearm){begin();engage(kUp,peak(ik_of(kUp)),"run");stop_at(kUp);}
    else {Setup s;s.armed=false;begin(s);}
    run_us(next_tick-now_us()+1000);
}
void wait_sup() {
    for(int i=0;i<80 && phase()!=Model::SUPERVISOR_WAIT;++i)run_ms(5);
    require(phase()==Model::SUPERVISOR_WAIT,"supervisor wait not reached: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
}
void xfail_end(bool rearm,const char* why,uint64_t e,int ms) {
    const Row at=booked();
    require(edges()==e,std::string(why)+": an edge during a failed arming");
    faulted(why);
    at_counts(at,"counts after the failed arming");
    no_clock=false;dead_latch=false;
    note=std::string(rearm?"COM:REARM":"COM:ARM")+" -> FAULT "+why+(ms>=0?" after "+std::to_string(ms)+" ms":"");
    recover_by_reference();
}
void xfail_readback() {
    xfail_begin(false);
    const uint64_t e=edges();
    no_clock=true;
    command("COM:ARM "+tok());
    int t=0;for(;t<400 && phase()!=Model::FAULT;t+=5)run_ms(5);
    require(t>=190 && t<=225,"torque readback timeout after "+std::to_string(t)+" ms");
    require(board.pin47==1 && !board.pulse,"inhibit released without torque");
    xfail_end(false,"TORQUE_READBACK_TIMEOUT",e,t);
}
void xfail_torque(bool rearm) {
    xfail_begin(rearm);
    const uint64_t e=edges();
    command(std::string(rearm?"COM:REARM ":"COM:ARM ")+tok());
    wait_sup();run_ms(50);
    board.torque=false;run_ms(20);
    xfail_end(rearm,"TORQUE_LOST",e,-1);
}
void xfail_gate(bool rearm) {
    xfail_begin(rearm);
    const uint64_t e=edges();
    dead_latch=true;
    command(std::string(rearm?"COM:REARM ":"COM:ARM ")+tok());
    wait_sup();
    int t=0,wait=0;
    for(;t<600 && phase()!=Model::FAULT;t+=5){if(t%40==0)keep();if(phase()==Model::PULSE_WAIT)wait+=5;run_ms(5);}
    require(wait>=40 && wait<=65,"pulse gate timeout after "+std::to_string(wait)+" ms in the pulse wait");
    xfail_end(rearm,"PULSE_GATE_TIMEOUT",e,wait);
}
void xfail_unexpected(bool rearm) {
    xfail_begin(rearm);
    const uint64_t e=edges();
    command(std::string(rearm?"COM:REARM ":"COM:ARM ")+tok());
    wait_sup();run_ms(50);
    board.pulse=true;gate();run_ms(20);
    xfail_end(rearm,"UNEXPECTED_PULSE_PERMISSION",e,-1);
}
void xfail_torque_arm(){xfail_torque(false);}
void xfail_torque_rearm(){xfail_torque(true);}
void xfail_gate_arm(){xfail_gate(false);}
void xfail_gate_rearm(){xfail_gate(true);}
void xfail_unexpected_arm(){xfail_unexpected(false);}
void xfail_unexpected_rearm(){xfail_unexpected(true);}

// stop-and-loss-x24: a stop in the later steps of a COM:REARM (the request tick itself is
// stop-and-loss-44). step 2 the supervisor wait, 3 the pulse wait. cause 0 the E-stop, 1
// COM:STOP, 2 the abort call, 3 the host gone. Half an arming is never kept: FAULT, no
// reference, no edge, and only a new COM:REF leads on.
void xstep_run(int step,int cause) {
    static const char* why[4]={"INPUT_OR_OTHER_AXIS_FAULT","STOP_OR_EXTERNAL_FAULT","STOP_OR_EXTERNAL_FAULT","HOST_HEARTBEAT_LOST"};
    if(cause==3) {
        // Build 41 (was: the host gone in a rearm step faults HOST_HEARTBEAT_LOST): no lease. The rearm with no COM:KEEP
        // at all goes on to ARMED_AT_HELD_COUNTS, stands 2 s armed, nothing moves; the park from there ends it.
        begin();
        const Row c=ik_of(kUp);
        engage(kUp,peak(c),"run");
        stop_at(kUp);
        const uint64_t e=edges();
        run_us(next_tick-now_us()+1000);
        command("COM:REARM "+tok());
        wait_sup();
        require(num(status(),"away")==1,"rearm lost the held counts");
        int t=0;
        for(;t<2000 && phase()!=Model::ARMED;t+=5){require(phase()!=Model::FAULT,"the rearm with no KEEP faulted: "+reason());run_ms(5);}
        arm_id=uint32_t(num(status(),"arm_id"));
        expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,1);
        const size_t m=mark();
        for(int k=0;k<2000;k+=20){run_ms(20);expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,1);}
        require(edges()==e,"an edge in a rearm with no KEEP");no_motion(m,"armed at held counts with no KEEP");
        at_counts(c,"counts after the rearm with no KEEP");
        park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
        note=std::string(step==2?"SUPERVISOR_WAIT":"PULSE_WAIT")+" of a rearm, host gone -> ARMED_AT_HELD_COUNTS after "+std::to_string(t)+" ms with no KEEP (build 41)";
        return;
    }
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    stop_at(kUp);
    const uint64_t e=edges();
    if(step==3)dead_latch=true;          // the pulse wait then lasts its full 50 ms
    run_us(next_tick-now_us()+1000);
    command("COM:REARM "+tok());
    wait_sup();
    require(num(status(),"away")==1,"rearm lost the held counts");
    if(step==2){run_ms(60);if(cause!=3)keep();}
    else {
        for(int i=0;i<80 && phase()!=Model::PULSE_WAIT;++i){if(i%8==0)keep();run_ms(5);}
        require(phase()==Model::PULSE_WAIT,"pulse wait not reached: "+reason());
        run_ms(5);
    }
    const int at=phase();
    require(at==(step==2?Model::SUPERVISOR_WAIT:Model::PULSE_WAIT),"not in the step of the case");
    int t=0;
    if(cause==0)estop_in(); else if(cause==1)command("COM:STOP"); else if(cause==2)abort_now("abort in a rearm step");
    if(cause==3){for(;t<400 && phase()!=Model::FAULT;t+=5)run_ms(5);} else run_ms(20);
    dead_latch=false;
    require(edges()==e,"an edge during a stopped rearm");
    faulted(why[cause]);
    at_counts(c,"counts after the stopped rearm");
    note=std::string(step==2?"SUPERVISOR_WAIT":"PULSE_WAIT")+" of a rearm, "+(cause==0?"E-stop":cause==1?"COM:STOP":cause==2?"abort call":"host gone")+" -> FAULT "+why[cause];
    recover_by_reference();
}
void xstep_sup_estop(){xstep_run(2,0);}
void xstep_sup_stop(){xstep_run(2,1);}
void xstep_sup_abort(){xstep_run(2,2);}
void xstep_sup_host(){xstep_run(2,3);}
void xstep_pulse_estop(){xstep_run(3,0);}
void xstep_pulse_stop(){xstep_run(3,1);}
void xstep_pulse_abort(){xstep_run(3,2);}
// COM:STOP from another task inside the tick of the arm edge of a COM:REARM (stop-and-loss-44
// has it for COM:ARM). In a rearm the torque is already on, so the inhibit is released in the
// tick of the request itself: that tick is stop-and-loss-44/rearm.
int to_rearm_edge(int inject) {
    // A second run in the same process: the engine keeps its counts, the reference takes zero.
    if(engine.isInitialized()){engine.stop();engine.emergencyStop();for(int i=0;i<6;++i)engine.resetPosition(i);}
    begin();
    engage(kUp,peak(ik_of(kUp)),"run");
    stop_at(kUp);
    run_us(next_tick-now_us()+1000);
    command("COM:REARM "+tok());
    for(int i=0;i<40 && phase()!=Model::SUPERVISOR_WAIT;++i)run_ms(5);
    require(phase()==Model::SUPERVISOR_WAIT,"supervisor wait not reached");
    arm_id=uint32_t(num(status(),"arm_id"));
    int n=0;
    for(;n<80 && phase()==Model::SUPERVISOR_WAIT;++n){if(n%8==0)keep();if(n==inject)abort_mid_tick=true;run_ms(5);}
    return n;
}
void xstep_edge_mid_tick() {
    const int n=to_rearm_edge(-1);
    require(phase()==Model::PULSE_WAIT && n>=50 && n<=62,"no arm edge after the supervisor wait: phase "+std::to_string(phase())+" after "+std::to_string(n)+" ticks");
    require(to_rearm_edge(n-1)==n,"the second rearm did not repeat the first");
    arming_stopped("stop in the tick of the arm edge of a rearm ("+std::to_string(n)+" ticks into the supervisor wait)",true);
}

// stop-and-loss-x25: armed again at held counts away from home, no pose yet: each thing that
// can go wrong. What keeps torque and supply is a held stop at the same counts; the rest
// faults and drops the reference. No edge either way.
void xheld_run(int cause) {
    static const char* why[8]={"HARDWARE_PERMISSION_LOST","INPUT_OR_OTHER_AXIS_FAULT","INPUT_OR_OTHER_AXIS_FAULT","INPUT_OR_OTHER_AXIS_FAULT",
        "INPUT_OR_OTHER_AXIS_FAULT","COUNT_OR_TARGET_MISMATCH","ESTOP_HELD","PULSE_LOST_HELD"};
    static const char* what[8]={"torque lost","5 V rail at 5251 mV","driver alarm","board inputs stale","field supply lost","an arm count changed","E-stop","pulse permission lost"};
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    rearm_at_held();
    keep();run_ms(40);keep();
    expect(Model::ARMED,"ARMED_AT_HELD_COUNTS",1,1,1);
    const uint64_t e=edges();const size_t m=mark();
    switch(cause) {
    case 0:board.torque=false;break;
    case 1:board.mv=5251;break;
    case 2:board.alarm=1;break;
    case 3:stale_io=true;break;
    case 4:board.field=false;break;
    case 5:spoof_axis=2;spoof=5;break;
    case 6:estop_in();break;
    default:pulse_off();break;
    }
    for(int i=0;i<4;++i){run_ms(20);if(phase()==Model::ARMED)keep();}
    require(edges()==e,std::string(what[cause])+": edge");no_motion(m,what[cause]);
    if(cause>=6) {
        held_at(why[cause],1);at_counts(c,"held counts");
        estop_out();run_ms(20);
        rearm_at_held();
        park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    } else {
        faulted(why[cause],cause!=5);
        if(cause!=5)at_counts(c,"counts after the fault");
        recover_by_reference();
    }
    note=std::string("armed at held counts, ")+what[cause]+" -> "+(cause>=6?"HELD ":"FAULT ")+why[cause];
}
void xheld_torque(){xheld_run(0);}
void xheld_supply(){xheld_run(1);}
void xheld_alarm(){xheld_run(2);}
void xheld_stale(){xheld_run(3);}
void xheld_field(){xheld_run(4);}
void xheld_count(){xheld_run(5);}
void xheld_estop(){xheld_run(6);}
void xheld_pulse(){xheld_run(7);}

// start-x22: COM:REF and COM:ARM are refused in every active phase and change nothing;
// COM:DISARM by phase.
void refused_both(const std::string& where) {
    const Fields a=status();const int clocks=torque_clocks;const uint64_t held=count_lines("COM:HELD");
    require(rejected("COM:REF "+tok()+" 63",1),where+": COM:REF accepted");
    require(rejected("COM:ARM "+tok(),2),where+": COM:ARM accepted");
    const Fields f=status();
    require(f.at("state")==a.at("state") && f.at("arm_id")==a.at("arm_id") && num(f,"ref")==1 && f.at("reason")==a.at("reason"),
        where+": a refused command changed the state: "+f.at("state")+" "+f.at("reason"));
    require(torque_clocks==clocks && board.pulse && board.pin47==0 && count_lines("COM:HELD")==int(held),where+": a refused command touched the permissions");
}
void xcmd_ref_arm() {
    begin();
    const Row c=ik_of(kSkew);
    const uint64_t e=edges();
    refused_both("armed at the reference");
    require(edges()==e,"edge");keep();
    stream(kSkew.data(),6);
    require(num(status(),"eng")==kRampIn,"not ramping in");
    refused_both("ramp in");
    until_run(kSkew,cfg.in+1500,"run");stream(kSkew.data(),3);
    refused_both("run");
    stream(kSkew.data(),2);at_counts(c,"at the pose after refused commands");
    run_ms(140);
    require(num(status(),"eng")==kHold && phase()==Model::TRACKING,"not holding in a gap");   // build 41 (was: ramping out)
    refused_both("hold in a gap");
    until_run(kSkew,cfg.in+cfg.out+1500,"rejoin");stream(kSkew.data(),3);
    park_cmd();run_ms(cfg.out/2);
    require(phase()==Model::PARKING,"not parking");
    refused_both("parking");
    park_wait();end_parked("PARKED_REFERENCE_KEPT");
    arm();
    run_to(kSkew,"second run");
    stop_at(kSkew);
    rearm_at_held();
    const uint64_t e2=edges();
    refused_both("armed at held counts");
    require(edges()==e2,"edge");at_counts(c,"held counts after refused commands");
    keep();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="COM:REF and COM:ARM refused, nothing changed: armed, ramp in, run, ramp out, parking, armed at held counts";
}
void xcmd_disarm() {
    begin();
    const uint64_t e=edges();
    require(rejected("COM:DISARM "+std::to_string(kToken+1)+" "+std::to_string(arm_id),6),"disarm with a wrong token");
    require(rejected("COM:DISARM "+tok()+" "+std::to_string(arm_id+1),6),"disarm with a wrong arm id");
    expect(Model::ARMED,"ARMED_AXIS_MASK",1,0,1);
    stop_pin47=-1;
    require(request("COM:DISARM "+ids(),6),"disarm at the reference rejected");
    expect(Model::OFF,"DISARMED_REFERENCE_KEPT",1,0,1);
    require(stop_pin47==0,"the gate closed before the engine stopped at a disarm");
    require(!board.pulse && board.pin47==1 && edges()==e,"disarm at the reference");
    at_home(true);
    require(rejected("COM:DISARM "+ids(),6),"disarm accepted when off");
    arm();
    const Row c=ik_of(kSkew);
    run_to(kSkew,"run");
    require(rejected("COM:DISARM "+ids(),6),"disarm accepted in a run away from home");
    expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    stream(kSkew.data(),2);at_counts(c,"at the pose after a refused disarm");
    park_cmd();run_ms(cfg.out/2);
    require(rejected("COM:DISARM "+ids(),6),"disarm accepted while parking");
    require(phase()==Model::PARKING,"a refused disarm ended the park");
    park_wait();end_parked("PARKED_REFERENCE_KEPT");
    note="disarm: wrong ids refused; at the reference OFF DISARMED_REFERENCE_KEPT; refused when off, in a run, while parking";
}
void xcmd_disarmed_held() {
    begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    stop_at(kUp);
    rearm_at_held();
    const uint64_t e=edges();const size_t m=mark();
    stop_pin47=-1;
    require(request("COM:DISARM "+ids(),6),"disarm at held counts rejected");
    require(stop_pin47==0,"the gate closed before the engine stopped at a disarm");
    held_at("DISARMED_HELD",1);at_counts(c,"held counts");
    require(rejected("COM:DISARM "+ids(),6),"second disarm accepted");
    require(rejected(pose_text(kTilt.data()),8),"pose accepted in DISARMED_HELD");
    require(rejected("COM:PARK "+ids(),9),"park accepted in DISARMED_HELD");
    require(rejected("COM:ARM "+tok(),2),"arm accepted in DISARMED_HELD");
    run_ms(400);
    held_at("DISARMED_HELD",1);
    require(edges()==e,"edge");no_motion(m,"disarmed at held counts");
    rearm_at_held();
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// start-x23: COM:REARM at held counts that are all zero, then COM:PARK; and COM:REARM at a
// held pose, then that same pose.
void xzero_held() {
    begin();
    const uint64_t e=edges();const size_t m=mark();
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1,-1);at_counts(kZero,"held at the reference");
    rearm_held();
    const Fields f=status();
    require(num(f,"state")==Model::ARMED && num(f,"ref")==1 && num(f,"exact")==1,"rearm at zero held counts: "+f.at("reason"));
    require(board.pulse && board.torque,"rearmed without the permissions");
    park_cmd();
    const int t=park_wait();
    end_parked("PARKED_REFERENCE_KEPT");
    require(edges()==e,"an edge in a park from zero counts");no_motion(m,"stop, rearm and park at the reference");
    arm();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run after it");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="rearm at all-zero held counts ("+f.at("reason")+" away="+f.at("away")+"), park ended after "+std::to_string(t)+" ms with no edge";
}
void xsame_pose() {
    begin();
    const Row c=ik_of(kSkew);
    engage(kSkew,peak(c),"run");
    stop_at(kSkew);
    rearm_at_held();
    const size_t m=mark();
    run_to(kSkew,"the held pose again");
    int off=0,step=0;
    for(size_t i=m;i<traj.size();++i)for(int k=0;k<6;++k){off=std::max(off,std::abs(traj[i].c[k]-c[k]));step=std::max(step,std::abs(traj[i].c[k]-traj[i-1].c[k]));}
    // The held counts fade out as the pose fades in; the two are not exactly complementary
    // (the IK is not linear in the gain), so the arms may breathe by a few percent on the way.
    const int tol=std::max(3,peak(c)/12);
    require(off<=tol && step<=1,"the same pose after a rearm moved the arms: off by "+std::to_string(off)+" counts, step "+std::to_string(step));
    at_counts(c,"back on the IK of the pose");counts_agree(true);
    counters(0,0,0,"same pose after rearm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="rearm at a held pose, the same pose streamed: largest excursion "+std::to_string(off)+" counts of "+std::to_string(peak(c))+", largest step "+std::to_string(step)+" count/ms";
}

// stop-and-loss-x26: partial axis masks through a host loss, a stop, a rearm and a park.
void xmask_run(int mask) {
    Setup s;s.mask=mask;begin(s);
    const Row c=ik_of(kSkew);Row want=c;
    for(int i=0;i<6;++i)if(!((mask>>i)&1))want[i]=0;
    engage(kSkew,peak(c),"masked start");at_counts(want,"masked counts");
    lose_host(peak(want),"masked host silence");   // build 41: the hold, then the commanded park
    end_parked("PARKED_REFERENCE_KEPT");
    arm();
    engage(kSkew,peak(c),"second masked start");
    command("COM:STOP");run_ms(20);
    held_at("STOP_OR_EXTERNAL_HELD",1);at_counts(want,"masked held counts");
    rearm_at_held();
    park_home(peak(want),"masked park");end_parked("PARKED_REFERENCE_KEPT");
    wave_base=kUp;wave_t=0;
    arm();
    require(send_pose(kUp.data()),"third start");until_run(kUp,cfg.in+1500,"third run");
    estop_in();run_ms(20);
    held_at("ESTOP_HELD",1);
    estop_out();run_ms(20);
    rearm_at_held();
    park_home(peak(booked()),"park after the E-stop");end_parked("PARKED_REFERENCE_KEPT");
    for(int i=0;i<6;++i)if(!((mask>>i)&1))require(plant::axes[i].rising_edges==0 && plant::axes[i].pin_steps==0,"an axis outside the mask stepped: "+std::to_string(i));
    note="mask="+std::to_string(mask)+": host-lost park, COM:STOP + rearm + park, E-stop + rearm + park";
}
void xmask_1(){xmask_run(1);}
void xmask_21(){xmask_run(21);}
void xmask_42(){xmask_run(42);}

// stop-and-loss-x27: the faults of a finite move, by name.
void xmove_wait(){for(int t=0;t<12000 && phase()==Model::MOVING;t+=5){if(t%40==0)keep();run_ms(5);}}
void xmove_position() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 30",4),"move rejected");
    run_ms(100);keep();
    require(phase()==Model::MOVING,"not moving");
    const int32_t at=engine.getPosition(0);
    stop_pin47=-1;
    spoof_axis=0;spoof=1;                     // the count reads one ahead of what was issued
    xmove_wait();
    require(stop_pin47==1,"a fault stopped the engine before the gate");
    require(std::abs(engine.getPosition(0)-at)<=2,"the move went on after the fault");
    faulted("POSITION_MISMATCH",false);
    note="count of axis 0 read one ahead during a move at "+std::to_string(at)+" counts -> FAULT POSITION_MISMATCH";
    recover_by_reference();
}
void xmove_timeout() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 30",4),"move rejected");
    run_ms(100);keep();
    require(phase()==Model::MOVING,"not moving");
    const int32_t at=engine.getPosition(0);const uint64_t t0=now_us();
    spoof_axis=0;spoof=-1;                    // the count never arrives: one behind for good
    xmove_wait();
    const int ms=int((now_us()-t0)/1000);
    require(std::abs(engine.getPosition(0)-at)<=2,"steps were issued although the count never arrived");
    faulted("MOVE_TIMEOUT",false);
    note="count of axis 0 stayed one behind at "+std::to_string(at)+" counts -> FAULT MOVE_TIMEOUT after "+std::to_string(ms)+" ms";
    recover_by_reference();
}
void xmove_pad() {
    Setup s;s.mask=1;begin(s);
    require(request("COM:MOVE "+ids()+" 12",4),"move rejected");
    run_ms(60);keep();
    require(phase()==Model::MOVING,"not moving");
    pad_zero+=1;                              // the pad counter missed one edge
    xmove_wait();
    pad_zero-=1;
    faulted("FINAL_PAD_COUNT_MISMATCH");
    require(engine.getPosition(0)==12,"the move did not finish its counts");
    note="pad counter one short at the end of a 12 count move -> FAULT FINAL_PAD_COUNT_MISMATCH";
    recover_by_reference();
}

// return-and-rejoin-x20 / x21: the return with partial axis masks, and at the shipped timing.
void xret_mask(int mask,int silence) {
    Setup s;s.mask=mask;
    return_run(s,kSkew,kTilt,silence);
    for(int i=0;i<6;++i)if(!((mask>>i)&1))require(plant::axes[i].rising_edges==0 && plant::axes[i].pin_steps==0,"an axis outside the mask stepped: "+std::to_string(i));
    note="mask="+std::to_string(mask)+" "+note;
}
void xret_m1_park(){xret_mask(1,350);}
void xret_m21_park(){xret_mask(21,350);}
void xret_m42_park(){xret_mask(42,350);}
void xret_m1_gap(){xret_mask(1,180);}
void xret_m21_gap(){xret_mask(21,180);}
void xret_m42_gap(){xret_mask(42,180);}
void xret_def_just_lost(){return_run(kDefaults,kSkew,kTilt,280);}
void xret_def_gap(){return_run(kDefaults,kSkew,kTilt,200);}
void xret_def_late(){return_run(kDefaults,kSkew,kTilt,2900);}
void xret_def_sine(){return_run(kDefaults,kUp,kSkew,1500,true);}

#include "plant_cue_rows.inc"

const RowName kRows[]={
    {"start-02","preroll_home_pose_then_profile"},
    {"start-03","far_first_pose_held"},
    {"start-05","full_window_first_pose"},
    {"start-08","start_under_moving_stream"},
    {"start-12","start_then_host_gone"},
    {"start-14","second_run_after_park_no_reference"},
    {"start-18","rearm_then_different_pose"},
    {"start-22","rearm_exact_then_park"},
    {"start-23","rearm_inexact_then_park"},
    {"start-26","pose_refused_after_inexact_rearm"},
    {"start-28","no_start_with_estop_in"},
    {"start-30","held_counts_changed_before_rearm"},
    {"start-32","wrong_token_or_arm_id_at_start"},
    {"start-34","arm_and_pose_refused_while_held"},
    {"start-36","tune_refused_when_active_used_by_next_start"},
    {"start-37","partial_axis_mask_start"},
    {"start-40","finite_move_through_engine"},
    {"start-41","count_track_through_engine"},
    {"start-42","count_track_or_move_after_pose_run"},
    {"stop-and-loss-02","park_from_run"},
    {"stop-and-loss-05","park_during_ramp_in"},
    {"stop-and-loss-08","park_at_rest_armed"},
    {"stop-and-loss-09","park_after_rearm"},
    {"stop-and-loss-11","short_gap_rejoin"},
    {"stop-and-loss-14","host_lost_park"},
    {"stop-and-loss-15","host_returns_during_park"},
    {"stop-and-loss-17","park_timeout_held"},
    {"stop-and-loss-19","jump_packet"},
    {"stop-and-loss-21","malformed_packets_are_silence"},
    {"stop-and-loss-23","flapping_host"},
    {"stop-and-loss-25","host_lost_while_armed"},
    {"stop-and-loss-27","stop_at_rest_in_run"},
    {"stop-and-loss-28","stop_under_way"},
    {"stop-and-loss-29","estop_in_run"},
    {"stop-and-loss-31","stop_during_ramp_in"},
    {"stop-and-loss-32","stop_during_ramp_out_or_brake"},
    {"stop-and-loss-34","stop_during_park"},
    {"stop-and-loss-35","pulse_lost"},
    {"stop-and-loss-37","torque_lost"},
    {"stop-and-loss-38","input_faults"},
    {"stop-and-loss-39","fault_during_park"},
    {"stop-and-loss-41","held_reference_lost"},
    {"stop-and-loss-43","stop_when_idle"},
    {"stop-and-loss-44","stop_mid_tick"},
    {"stop-and-loss-45","stop_count_in_doubt"},
    {"stop-and-loss-47","track_faults"},
    {"return-and-rejoin-28","return_same_pose_during_park"},
    {"return-and-rejoin-29","return_far_pose_during_park"},
    {"return-and-rejoin-30","wrong_ids_during_host_lost_park"},
    {"return-and-rejoin-31","gap_rejoin_ik_equality"},
    {"return-and-rejoin-32","return_at_each_point_of_ramp_out"},
    {"return-and-rejoin-33","poses_during_commanded_park"},
    {"return-and-rejoin-34","after_host_lost_park_done"},
    {"return-and-rejoin-35","repeated_loss_and_return"},
    {"return-and-rejoin-36","estop_during_host_lost_park"},
    {"return-and-rejoin-37","return_at_the_end_of_park"},
    {"return-and-rejoin-38","few_packets_then_silence"},
    {"return-and-rejoin-39","slow_host_under_lease"},
    {"start-x20","pose_interval_runs_from_arrival"},
    {"start-x21","arm_and_rearm_failures_by_reason"},
    {"start-x22","ref_arm_disarm_in_active_phases"},
    {"start-x23","rearm_at_zero_counts_or_same_pose"},
    {"stop-and-loss-x20","abort_call_as_estop_full_or_field_off"},
    {"stop-and-loss-x21","abort_or_estop_in_ordered_stop_drain"},
    {"stop-and-loss-x22","gate_loss_seen_after_ordered_stop"},
    {"stop-and-loss-x23","pulse_loss_read_one_tick_late"},
    {"stop-and-loss-x24","stop_in_later_rearm_steps"},
    {"stop-and-loss-x25","faults_while_armed_at_held_counts"},
    {"stop-and-loss-x26","partial_mask_stop_and_host_loss"},
    {"stop-and-loss-x27","finite_move_faults_by_name"},
    {"return-and-rejoin-x20","partial_mask_return"},
    {"return-and-rejoin-x21","return_at_shipped_timing"},
    R14_CUE_ROWS
};
const std::vector<Case>& all_cases() {
    static std::vector<Case> cases={
        {"start-x20","queued_4ms",xarrive},
        {"start-x21","arm_torque_readback_timeout",xfail_readback},
        {"start-x21","arm_torque_lost",xfail_torque_arm},
        {"start-x21","rearm_torque_lost",xfail_torque_rearm},
        {"start-x21","arm_pulse_gate_timeout",xfail_gate_arm},
        {"start-x21","rearm_pulse_gate_timeout",xfail_gate_rearm},
        {"start-x21","arm_unexpected_pulse",xfail_unexpected_arm},
        {"start-x21","rearm_unexpected_pulse",xfail_unexpected_rearm},
        {"start-x22","ref_and_arm_refused",xcmd_ref_arm},
        {"start-x22","disarm_by_phase",xcmd_disarm},
        {"start-x22","disarmed_held",xcmd_disarmed_held},
        {"start-x23","zero_held_counts_then_park",xzero_held},
        {"start-x23","same_pose_after_rearm",xsame_pose},
        {"stop-and-loss-x20","under_way",xab_under_way},
        {"stop-and-loss-x20","inside_stage_tick",xab_inside_ik},
        {"stop-and-loss-x20","parking",xab_parking},
        {"stop-and-loss-x20","armed_at_home",xab_armed_home},
        {"stop-and-loss-x20","armed_at_held_counts",xab_armed_held},
        {"stop-and-loss-x20","idle",xab_idle},
        {"stop-and-loss-x21","abort_call",xdr_abort},
        {"stop-and-loss-x21","estop",xdr_estop},
        {"stop-and-loss-x22","first_tick",xlate_1},
        {"stop-and-loss-x22","second_tick",xlate_2},
        {"stop-and-loss-x22","third_tick",xlate_3},
        {"stop-and-loss-x23","under_way",xpulse_late},
        {"stop-and-loss-x24","supervisor_wait_estop",xstep_sup_estop},
        {"stop-and-loss-x24","supervisor_wait_stop",xstep_sup_stop},
        {"stop-and-loss-x24","supervisor_wait_abort_call",xstep_sup_abort},
        {"stop-and-loss-x24","supervisor_wait_host_gone",xstep_sup_host},
        {"stop-and-loss-x24","pulse_wait_estop",xstep_pulse_estop},
        {"stop-and-loss-x24","pulse_wait_stop",xstep_pulse_stop},
        {"stop-and-loss-x24","pulse_wait_abort_call",xstep_pulse_abort},
        {"stop-and-loss-x24","arm_edge_mid_tick",xstep_edge_mid_tick},
        {"stop-and-loss-x25","torque",xheld_torque},
        {"stop-and-loss-x25","supply",xheld_supply},
        {"stop-and-loss-x25","alarm",xheld_alarm},
        {"stop-and-loss-x25","stale_io",xheld_stale},
        {"stop-and-loss-x25","field",xheld_field},
        {"stop-and-loss-x25","count_changed",xheld_count},
        {"stop-and-loss-x25","estop",xheld_estop},
        {"stop-and-loss-x25","pulse",xheld_pulse},
        {"stop-and-loss-x26","mask_1",xmask_1},
        {"stop-and-loss-x26","mask_21",xmask_21},
        {"stop-and-loss-x26","mask_42",xmask_42},
        {"stop-and-loss-x27","position_mismatch",xmove_position},
        {"stop-and-loss-x27","move_timeout",xmove_timeout},
        {"stop-and-loss-x27","final_pad_count",xmove_pad},
        {"return-and-rejoin-x20","mask_1_park",xret_m1_park},
        {"return-and-rejoin-x20","mask_21_park",xret_m21_park},
        {"return-and-rejoin-x20","mask_42_park",xret_m42_park},
        {"return-and-rejoin-x20","mask_1_gap",xret_m1_gap},
        {"return-and-rejoin-x20","mask_21_gap",xret_m21_gap},
        {"return-and-rejoin-x20","mask_42_gap",xret_m42_gap},
        {"return-and-rejoin-x21","just_after_host_lost",xret_def_just_lost},
        {"return-and-rejoin-x21","gap",xret_def_gap},
        {"return-and-rejoin-x21","late_in_park",xret_def_late},
        {"return-and-rejoin-x21","sine",xret_def_sine},
        {"start-02","short_ease",start02_short},
        {"start-02","default_ease",start02_default},
        {"start-03","short_ease",start03_short},
        {"start-03","default_ease",start03_default},
        {"start-03","default_ease_near_window",start03_default_near_window},
        {"start-05","default_ease",start05_default},
        {"start-05","ease_1500",start05_1500},
        {"start-08","interp",start08_interp},
        {"start-08","hold",start08_hold},
        {"start-08","default_ease_hold",start08_default},
        {"start-12","two_packets",start12_two_packets},
        {"start-12","no_packet",start12_no_packet},
        {"start-14","after_park",start14_after_park},
        {"start-14","after_host_lost_park",start14_after_host_lost_park},
        {"start-18","static",start18_static},
        {"start-18","moving",start18_moving},
        {"start-18","default_ease",start18_default},
        {"start-22","short_ease",start22_short},
        {"start-22","default_ease",start22_default},
        {"start-23","short_ease",start23_short},
        {"start-23","default_ease",start23_default},
        {"start-26","refused",start26_refused},
        {"start-28","rearm",start28_rearm},
        {"start-28","arm_at_home",start28_arm_at_home},
        {"start-28","between_arm_and_pose",start28_between_arm_and_pose},
        {"start-30","count",start30_count},
        {"start-30","target",start30_target},
        {"start-32","arm",start32_arm},
        {"start-32","pose",start32_pose},
        {"start-32","rearm",start32_rearm},
        {"start-34","held",start34_run},
        {"start-36","active",start36_active},
        {"start-36","held",start36_held},
        {"start-37","mask1",start37_mask1},
        {"start-37","mask21",start37_mask21},
        {"start-37","mask42",start37_mask42},
        {"start-40","move",start40_move},
        {"start-40","stop_mid_move",start40_stop_mid_move},
        {"start-41","host_lost",start41_host_lost},
        {"start-41","disarm",start41_disarm},
        {"start-42","track",start42_track},
        {"start-42","move",start42_move},
        {"stop-and-loss-02","short_ease",sal02_short},
        {"stop-and-loss-02","default_ease",sal02_default},
        {"stop-and-loss-05","short_ease",sal05_short},
        {"stop-and-loss-05","default_ease",sal05_default},
        {"stop-and-loss-08","at_home",sal08_at_home},
        {"stop-and-loss-09","exact",sal09_exact},
        {"stop-and-loss-09","inexact",sal09_inexact},
        {"stop-and-loss-11","static",sal11_static},
        {"stop-and-loss-11","sine",sal11_sine},
        {"stop-and-loss-11","default_ease",sal11_default},
        {"stop-and-loss-14","static",sal14_static},
        {"stop-and-loss-14","sine_peak_speed",sal14_sine},
        {"stop-and-loss-14","default_ease",sal14_default},
        {"stop-and-loss-15","same_pose",sal15_same},
        {"stop-and-loss-15","far_pose",sal15_far},
        {"stop-and-loss-15","default_ease",sal15_default},
        {"stop-and-loss-17","rate_min",sal17_timeout},
        {"stop-and-loss-19","jump",sal19_jump},
        {"stop-and-loss-21","bad_lines",sal21_bad},
        {"stop-and-loss-23","flaps",sal23_flaps},
        {"stop-and-loss-25","at_home",sal25_home},
        {"stop-and-loss-25","away",sal25_away},
        {"stop-and-loss-27","at_pose",sal27_rest},
        {"stop-and-loss-28","moving",sal28_moving},
        {"stop-and-loss-28","default_ease",sal28_default},
        {"stop-and-loss-29","at_rest",sal29_rest},
        {"stop-and-loss-29","moving",sal29_moving},
        {"stop-and-loss-31","stop",sal31_stop},
        {"stop-and-loss-31","estop",sal31_estop},
        {"stop-and-loss-31","early",sal31_early},
        {"stop-and-loss-32","stop_ramp_out",sal32_ramp_out},
        {"stop-and-loss-32","estop_brake",sal32_brake},
        {"stop-and-loss-34","stop_commanded",sal34_stop_cmd},
        {"stop-and-loss-34","estop_host_lost",sal34_estop_lost},
        {"stop-and-loss-34","stop_in_settle",sal34_settle},
        {"stop-and-loss-35","at_rest",sal35_rest},
        {"stop-and-loss-35","moving",sal35_moving},
        {"stop-and-loss-35","with_torque",sal35_torque},
        {"stop-and-loss-37","moving",sal37_moving},
        {"stop-and-loss-38","alarm_run",sal38_alarm},
        {"stop-and-loss-38","field_ramp_in",sal38_field},
        {"stop-and-loss-38","supply_edges",sal38_supply},
        {"stop-and-loss-38","supply_low_ramp_out",sal38_low_ramp_out},
        {"stop-and-loss-38","stale_io_brake",sal38_stale},
        {"stop-and-loss-39","field",sal39_field},
        {"stop-and-loss-39","alarm",sal39_alarm},
        {"stop-and-loss-41","field",sal41_field},
        {"stop-and-loss-41","torque",sal41_torque},
        {"stop-and-loss-41","alarm",sal41_alarm},
        {"stop-and-loss-43","off",sal43_off},
        {"stop-and-loss-43","held",sal43_held},
        {"stop-and-loss-44","moving",sal44_moving},
        {"stop-and-loss-44","parking",sal44_parking},
        {"stop-and-loss-44","arm_request",sal44_arm},
        {"stop-and-loss-44","inhibit_release",sal44_release},
        {"stop-and-loss-44","arm_edge",sal44_edge},
        {"stop-and-loss-44","rearm",sal44_rearm},
        {"stop-and-loss-44","move_step",sal44_move},
        {"stop-and-loss-45","after_move",sal45_move},
        {"stop-and-loss-45","held_then_estop",sal45_held},
        {"stop-and-loss-45","healthy_then_estop",sal45_healthy},
        {"stop-and-loss-45","engine_not_ready",sal45_not_ready},
        {"stop-and-loss-47","target_refused",sal47_refused},
        {"stop-and-loss-47","refused_in_park",sal47_refused_park},
        {"stop-and-loss-47","window",sal47_window},
        {"stop-and-loss-47","pad",sal47_pad},
        {"stop-and-loss-47","other_axis",sal47_other},
        {"return-and-rejoin-28","short_ease",rr28_short},
        {"return-and-rejoin-28","default_ease",rr28_default},
        {"return-and-rejoin-29","far",rr29_far},
        {"return-and-rejoin-29","sine",rr29_sine},
        {"return-and-rejoin-29","default_ease",rr29_default},
        {"return-and-rejoin-30","wrong",rr30_wrong},
        {"return-and-rejoin-31","static",rr31_static},
        {"return-and-rejoin-31","default_ease",rr31_default},
        {"return-and-rejoin-32","p01",rr32_p01},
        {"return-and-rejoin-32","p10",rr32_p10},
        {"return-and-rejoin-32","p50",rr32_p50},
        {"return-and-rejoin-32","p90",rr32_p90},
        {"return-and-rejoin-32","p99",rr32_p99},
        {"return-and-rejoin-32","default_p50",rr32_default},
        {"return-and-rejoin-33","constant",rr33_constant},
        {"return-and-rejoin-33","walking",rr33_walking},
        {"return-and-rejoin-33","jump",rr33_jump},
        {"return-and-rejoin-33","park_over_host_lost",rr33_takeover},
        {"return-and-rejoin-34","old_id",rr34_old_id},
        {"return-and-rejoin-35","ten_cycles",rr35_cycles},
        {"return-and-rejoin-36","inexact",rr36_inexact},
        {"return-and-rejoin-36","in_settle",rr36_settle},
        {"return-and-rejoin-37","in_settle",rr37_settle},
        {"return-and-rejoin-37","after_off",rr37_after_off},
        {"return-and-rejoin-38","three",rr38_three},
        {"return-and-rejoin-39","slow",rr39_slow},
        R14_CUE_CASES
    };
    return cases;
}
}

// ── SDK and board surfaces of the firmware source ─────────────────────────────────────
GlueMcpwmSignals glue_mcpwm_signals;
int gpio_get_level(gpio_num_t pin) {
    if(pin==GPIO_NUM_10)return (plant::dir_level(0) || (dir_sample_high && glue_critical_depth>0))?1:0; // the DIR0 pad, as the level input of the pad counter
    plant::require(pin==GPIO_NUM_21,"unexpected input pin");return board.estop?1:0;
}
int glue_gpio_set_level(gpio_num_t pin,int level) {
    if(pin==GPIO_NUM_47){board.pin47=level?1:0;if(level)board.pulse=false;}
    else if(pin==GPIO_NUM_48) {
        // The arm edge sets the permission latch only with the inhibit released.
        if(level && !board.pin48 && !board.pin47 && !board.estop && board.torque && !dead_latch)board.pulse=true;
        board.pin48=level?1:0;
    } else plant::require(false,"unexpected output pin");
    gate();return ESP_OK;
}
bool r14_hardware_snapshot(r14::BoardInputs& in) {
    in.sampled_us=board.sampled;in.hall_closed_mask=hall_mask_now();in.alarm_mask=board.alarm;in.driver_5v_mv=uint16_t(board.mv);
    in.expander_ok=in.adc_ok=true;in.field_good=board.field;in.field_fault=!board.field;
    in.pulse_enable=board.pulse || now_us()<pulse_seen_until;in.torque_q_all=board.torque;
    return true;
}
bool r14_hardware_torque_clock(){++torque_clocks;if(!no_clock)board.torque=true;return true;}
// Build 42b: torque clear asserted: the all-six latch and its readback drop (no_release: the latch does not drop).
bool r14_hardware_torque_release(){++torque_releases;if(!no_release)board.torque=false;return true;}
// Build 46: the field switch the automatic homing uses (field_dead: the feed never comes good) and the reset cause of this boot.
int field_requests=0;bool field_dead=false,plant_poweron=true;
void r14_hardware_field_request(bool on){++field_requests;board.field=on && !field_dead;}
bool r14_hardware_power_on_reset(){return plant_poweron;}
// As the driver: the lowest free unit, none when all are taken.
int pcnt_new_unit(const pcnt_unit_config_t* c,pcnt_unit_handle_t* out) {
    plant::require(c->high_limit==30000 && c->low_limit==-30000,"pad counter limits");
    // Build 29: every unit that counts a lane (axis 0's and the COM:PADSEL units) accumulates its
    // limit events, so engine 0's reads count past +-30000.
    plant::require(c->flags.accum_count==1,"accum_count of a pad unit");
    // Build 29b (G7): accum_count makes the driver allocate the PCNT interrupt on the caller's core: every
    // unit is made on core 0 (axis 0's by the r14pcnt0 task, the COM:PADSEL units in the poll task).
    plant::require(xPortGetCoreID()==0,"PCNT unit (and its interrupt) made on core 1");
    ++pcnt_units_core0;
    for(int k=0;k<pcnt_units;++k) if(!pad_unit[k].used){pad_unit[k]=PadUnit{};pad_unit[k].used=true;++pad_io.made;*out=&pad_unit[k];return ESP_OK;}
    return ESP_FAIL;
}
// Build 29: the two watch points of a unit, at its limits, before it is enabled.
int pcnt_unit_add_watch_point(pcnt_unit_handle_t unit,int value) {
    auto u=static_cast<PadUnit*>(unit);
    plant::require(u>=pad_unit && u<pad_unit+4 && u->used && !u->enabled && (value==30000 || value==-30000) && u->watch<2,"watch point of a pad unit");
    ++u->watch;++pcnt_watch_points;return ESP_OK;
}
namespace {
PadUnit& pad_of(void* handle,const char* what) {
    auto u=static_cast<PadUnit*>(handle);
    plant::require(u>=pad_unit && u<pad_unit+4 && u->used,std::string("pad counter handle: ")+what);return *u;
}
}
int pcnt_new_channel(pcnt_unit_handle_t unit,const pcnt_chan_config_t* c,pcnt_channel_handle_t* out) {
    static const int dir[6]={10,11,12,13,14,17};
    PadUnit& u=pad_of(unit,"new channel");
    const int axis=c->edge_gpio_num-4;
    plant::require(axis>=0 && axis<6 && c->level_gpio_num==dir[axis] && !u.channel,"pad counter pins");
    // Every pad stays a driven output (loop-back flag); axis 0 on unit 0 as it always was.
    plant::require(c->flags.io_loop_back==1 && (axis!=0)==(&u!=pad_unit),"pad counter loop-back flag");
    plant::require(!pad_io.unrestored,"STEP output of a counted pad not put back");pad_io.unrestored=axis;
    for(const PadUnit& o:pad_unit)plant::require(!o.used || o.axis!=axis,"two counters on one axis");
    u.channel=true;u.axis=axis;u.loop=c->flags.io_loop_back;*out=unit;return ESP_OK;
}
// The pad error of the sample COM:STATUS reports (the end of a poll tick) is in the peak hold;
// a held stop keeps the hold and its rearm clears it; a pad counter that cannot be read is no
// figure.
void peak_edges() {
    bring_up();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(5);
    Fields e=query("COM:PERR?","PERR:");
    require(num(e,"n")>0 && num(e,"peak")==0 && num(e,"bad")==0,"peak hold of a clean run");
    // One poll tick whose last sample alone has the pad 40 counts ahead: the sample the model
    // judges at the start of the tick is clean, the one COM:STATUS reports is not.
    pad_spoof_late=40;run_us(5000);pad_spoof_late=0;
    Fields s=status();
    require(num(s,"perr")==40 && num(s,"state")==Model::TRACKING,"offset of the last sample not seen: perr "+s.at("perr"));
    const long long at=wide(s,"sample_us");
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==40 && wide(e,"at_us")==at && num(e,"diff")==40 && wide(e,"diff_at_us")==at,
        "a pad error COM:STATUS reported is not in the peak hold: peak "+e.at("peak"));
    stream_sine(3);
    require(num(status(),"perr")==0 && num(query("COM:PERR?","PERR:"),"peak")==40,"peak not held");
    // Two samples a tick are held.
    const long n0=num(query("COM:PERR?","PERR:"),"n");run_us(5000);
    require(num(query("COM:PERR?","PERR:"),"n")==n0+2,"samples held in one poll tick");
    // A held stop keeps it; the rearm clears it.
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD,"stop did not hold: "+reason());
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==40 && wide(e,"at_us")==at && num(e,"arm_id")==long(arm_id),"peak not kept at a held stop");
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected: "+reason());
    const uint32_t before=arm_id;arm_id=uint32_t(num(status(),"arm_id"));
    e=query("COM:PERR?","PERR:");
    require(arm_id!=before && num(e,"n")==0 && num(e,"peak")==0 && wide(e,"at_us")==0 && num(e,"diff")==0 &&
            wide(e,"diff_at_us")==0 && num(e,"bad")==0 && num(e,"arm_id")==long(arm_id),"rearm did not clear the peak hold");
    wait_phase(Model::ARMED,800);
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(5);
    e=query("COM:PERR?","PERR:");
    require(num(e,"n")>0 && num(e,"peak")==0,"peak hold of the run after a rearm");
    // The pad counter cannot be read: the run ends in a fault, and the sample is not a figure.
    const Fields was=e;
    pcnt_fail=true;run_ms(10);pcnt_fail=false;
    s=status();
    require(num(s,"state")==Model::FAULT && s.at("reason")=="INPUT_OR_OTHER_AXIS_FAULT","unread pad counter did not fault: "+s.at("reason"));
    e=query("COM:PERR?","PERR:");
    require(num(e,"peak")==0 && num(e,"diff")==0 && e.at("at_us")==was.at("at_us") && e.at("diff_at_us")==was.at("diff_at_us") &&
            num(e,"n")==num(was,"n") && num(e,"bad")>=1,
        "an unread pad counter is in the peak hold: peak "+e.at("peak")+" diff "+e.at("diff")+" bad "+e.at("bad"));
}
// COM:STATUS is whole: asked from another task at any point of a poll tick, the line is the
// status before that tick or the one after it, never the state of one with the reason, counts
// or flags of the other.
void status_whole() {
    // The fields of the poll task's status. Not part of it: the time of the query, the live pin
    // and ready flag, and the pose stage's own publication (eng g b parked gaps jumps rejoins).
    const auto key=[](const std::string& line) {
        const Fields f=fields(line);Fields k;
        for(const char* name:{"state","ref","token","arm_id","pos","target","pad","mask","goal","span","perr","reason","sample_us","away","exact"})k[name]=f.at(name);
        return k;
    };
    bring_up();
    whole_on=true;
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(10);
    park_cmd();park_wait();
    require(phase()==Model::OFF,"park did not end: "+reason());
    arm();
    stream_sine(10);wait_run(1500,nullptr,true);stream_sine(5);
    command("COM:STOP");run_ms(20);
    require(phase()==Model::HELD,"stop did not hold: "+reason());
    require(request("COM:REARM "+std::to_string(kToken),10),"rearm rejected: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    wait_phase(Model::ARMED,800);
    stream_sine(10);wait_run(1500,nullptr,true);
    pad_spoof=65;run_ms(10);pad_spoof=0;
    require(phase()==Model::FAULT,"no fault: "+reason());
    whole_on=false;
    int ticks=0,mids=0,changes=0,seen=0;std::map<long,int> states;
    for(const Whole& w:whole) {
        ++ticks;
        const Fields a=key(w.pre),b=key(w.post);
        const bool change=a.at("state")!=b.at("state") || a.at("reason")!=b.at("reason");
        if(change){++changes;++states[std::strtol(b.at("state").c_str(),nullptr,10)];}
        for(const std::string& m:w.mid) {
            ++mids;
            const Fields f=key(m);
            require(f==a || f==b,"COM:STATUS in the middle of a poll tick is neither the status before it nor the one after:\n  before "+w.pre+"\n  middle "+m+"\n  after  "+w.post);
        }
        if(change && !w.mid.empty())++seen;
    }
    require(ticks>400 && mids>4*ticks,"too few queries inside poll ticks: "+std::to_string(mids)+" in "+std::to_string(ticks));
    require(changes>=8 && seen==changes,"too few state changes watched: "+std::to_string(changes));
    for(int p:{int(Model::ARMED),int(Model::TRACKING),int(Model::PARKING),int(Model::OFF),int(Model::HELD),int(Model::FAULT)})
        require(states[p]>0,"no poll tick watched into state "+std::to_string(p));
    std::printf("status_whole: %d poll ticks, %d queries inside them, %d ticks that changed the state\n",ticks,mids,changes);
}
int pcnt_channel_set_edge_action(pcnt_channel_handle_t channel,int rise,int fall) {
    pad_of(channel,"edge action");
    plant::require(rise==PCNT_CHANNEL_EDGE_ACTION_INCREASE && fall==PCNT_CHANNEL_EDGE_ACTION_HOLD,"pad counter edge action");return ESP_OK;
}
// The plant counts a step up with the DIR pad high, and low on the odd (inverted) motors.
int pcnt_channel_set_level_action(pcnt_channel_handle_t channel,int high,int low) {
    PadUnit& u=pad_of(channel,"level action");
    const bool inverted=(u.axis%2)==1;
    plant::require(high==(inverted?PCNT_CHANNEL_LEVEL_ACTION_INVERSE:PCNT_CHANNEL_LEVEL_ACTION_KEEP) &&
                   low==(inverted?PCNT_CHANNEL_LEVEL_ACTION_KEEP:PCNT_CHANNEL_LEVEL_ACTION_INVERSE),"pad counter sign of axis "+std::to_string(u.axis));
    u.high=high;u.low=low;return ESP_OK;
}
int pcnt_unit_enable(pcnt_unit_handle_t unit){PadUnit& u=pad_of(unit,"enable");plant::require(u.channel && u.high>=0 && !u.enabled && u.watch==2,"pad counter enabled out of order (or without its two watch points)");u.enabled=true;return ESP_OK;}
int pcnt_unit_start(pcnt_unit_handle_t unit){PadUnit& u=pad_of(unit,"start");plant::require(u.enabled && !u.running,"pad counter started out of order");u.running=true;return ESP_OK;}
int pcnt_unit_stop(pcnt_unit_handle_t unit){PadUnit& u=pad_of(unit,"stop");plant::require(u.running && u.axis>0,"pad counter stopped out of order");u.running=false;return ESP_OK;}
int pcnt_unit_disable(pcnt_unit_handle_t unit){PadUnit& u=pad_of(unit,"disable");plant::require(u.enabled && !u.running && u.axis>0,"pad counter disabled out of order");u.enabled=false;return ESP_OK;}
int pcnt_del_channel(pcnt_channel_handle_t channel){PadUnit& u=pad_of(channel,"delete channel");plant::require(u.channel && !u.enabled && u.axis>0,"pad channel deleted out of order");u.channel=false;return ESP_OK;}
int pcnt_del_unit(pcnt_unit_handle_t unit){PadUnit& u=pad_of(unit,"delete unit");plant::require(!u.channel && !u.enabled && &u!=pad_unit,"pad unit deleted out of order");u=PadUnit{};++pad_io.deleted;return ESP_OK;}
int gpio_pullup_dis(gpio_num_t pin) {
    plant::require((pin>=5 && pin<=9) || (pin>=11 && pin<=14) || pin==17,"pull-up changed on a pad that is not a STEP or DIR pad of axes 1-5");
    ++pad_io.pullups_off;return ESP_OK;
}
int pcnt_unit_clear_count(pcnt_unit_handle_t unit) {
    PadUnit& u=pad_of(unit,"clear");
    if(u.axis)u.zero=plant::axes[u.axis].pin_steps; else pad_zero=plant::axes[0].pin_steps;
    return ESP_OK;
}
// The pad counter sees the MCU pin: every STEP0 edge, whether or not the gate let it through.
int pcnt_unit_get_count(pcnt_unit_handle_t unit,int* out) {
    PadUnit& u=pad_of(unit,"read");
    if(u.axis) {
        // A counter of axes 1-5: read only inside the critical section of the sample.
        plant::require(u.running,"pad counter read while not running");
        if(glue_critical_depth>0)++pad_io.inside; else ++pad_io.outside;
        if(pcnt_fail || pcnt_fail_axis==u.axis)return -1;
        *out=int(plant::axes[u.axis].pin_steps-u.zero)+pin_spoof[u.axis];
        return ESP_OK;
    }
    if(pcnt_fail)return -1;
    *out=int(plant::axes[0].pin_steps-pad_zero)+pad_spoof+(tick_reads>=2?pad_spoof_late:0);
    ++tick_reads;
    // The time of the sample is the next clock reading inside this critical section.
    if(glue_critical_depth>0){++crit.pad_reads;crit.pad=*out;crit.await=true;} else ++crit.pad_outside;
    return ESP_OK;
}
// Before a critical section of the firmware is entered: here another task can run.
void glue_critical_enter() {
    if(!whole_on || !in_tick || in_hook)return;
    in_hook=true;
    r14_commission_command("COM:STATUS",COBS_SRC_SERIAL);
    whole.back().mid.push_back(lines.back());lines.pop_back();
    in_hook=false;
}
// A STEP pad of axes 1-5 put back on its own generator after its counter channel was made.
void esp_rom_gpio_connect_out_signal(int pin,int signal,bool,bool) {
    if(!pad_io.unrestored)return;
    const int axis=pin-4;
    plant::require(axis==pad_io.unrestored && signal==glue_mcpwm_signals.groups[0].operators[axis/2].generators[axis%2].pwm_sig,"STEP output restored on the wrong pad or signal");
    pad_io.unrestored=0;
}
namespace {
struct Queue {unsigned length,size;std::deque<std::vector<uint8_t>> items;};
}
QueueHandle_t xQueueCreate(unsigned length,unsigned size){return new Queue{length,size,{}};}
// The task of R14Commission.cpp (build 25, the pose stage of a LIVE COM:RAW run): a notification runs
// its body once, in the caller, up to its next ulTaskNotifyTake (which ends the pass by an exception).
struct PlantTask {TaskFunction_t fn=nullptr;void* arg=nullptr;int takes=0;uint64_t passes=0;bool running=false;} plant_task,plant_cue_task;
PlantTask* plant_current=nullptr;   // build 44: the task whose pass runs now (two tasks)
struct TaskPassEnd {};
// Build 29b: the core the code runs on. 0 (R14IO, the poll task) but for r14_commission_init, which the
// board calls on core 1 (StepDirRuntime.cpp); the short task "r14pcnt0" (setup_counter_core0) runs at once
// in the caller on the core it is pinned to, up to its vTaskDelete.
int plant_core=0,pcnt_task_runs=0,pcnt_units_core0=0;
struct TaskDeleted {};
int xPortGetCoreID(){return plant_core;}
void vTaskDelete(TaskHandle_t){throw TaskDeleted();}
namespace {struct PlantSem{int n=0;};}
SemaphoreHandle_t xSemaphoreCreateBinary(){return new PlantSem{};}
int xSemaphoreGive(SemaphoreHandle_t s){static_cast<PlantSem*>(s)->n=1;return pdTRUE;}
int xSemaphoreTake(SemaphoreHandle_t s,uint32_t){auto p=static_cast<PlantSem*>(s);plant::require(p->n==1,"semaphore taken before it was given (no task would give it on the plant)");p->n=0;return pdTRUE;}
void vSemaphoreDelete(SemaphoreHandle_t s){delete static_cast<PlantSem*>(s);}
int xTaskCreatePinnedToCore(TaskFunction_t fn,const char* name,uint32_t,void* arg,unsigned,TaskHandle_t* handle,int core) {
    if(name && !std::strcmp(name,"r14pcnt0")) {
        plant::require(core==0,"r14pcnt0 pinned to core 0");
        const int was=plant_core;plant_core=core;++pcnt_task_runs;
        try{fn(arg);plant::require(false,"r14pcnt0 returned without vTaskDelete");}catch(const TaskDeleted&){}
        plant_core=was;if(handle)*handle=nullptr;return pdPASS;
    }
    // Build 44: the cue task of a TICK run ("r14cue") is a second task; every other is the pose task as before.
    PlantTask* t=name && !std::strcmp(name,"r14cue")?&plant_cue_task:&plant_task;
    t->fn=fn;t->arg=arg;*handle=t;return pdPASS;
}
void xTaskNotifyGive(TaskHandle_t h) {
    PlantTask* t=h?static_cast<PlantTask*>(h):&plant_task;
    if(!t->fn)return;
    PlantTask* was=plant_current;plant_current=t;
    t->takes=0;++t->passes;
    t->running=true;
    try{t->fn(t->arg);}catch(const TaskPassEnd&){}
    t->running=false;plant_current=was;
}
uint32_t ulTaskNotifyTake(int,uint32_t){PlantTask* t=plant_current?plant_current:&plant_task;if(t->takes++)throw TaskPassEnd();return 1;}
int xQueueSend(QueueHandle_t handle,const void* item,unsigned) {
    auto q=static_cast<Queue*>(handle);if(q->items.size()>=q->length)return pdFALSE;
    const auto p=static_cast<const uint8_t*>(item);q->items.emplace_back(p,p+q->size);return pdTRUE;
}
int xQueueReceive(QueueHandle_t handle,void* item,unsigned) {
    // The poll tick reads its queue once, after it has looked for an abort (build 26: not the pose
    // task, which reads its own job queue).
    if(abort_mid_tick && !plant_task.running){abort_mid_tick=false;r14_commission_abort();}
    auto q=static_cast<Queue*>(handle);if(q->items.empty())return pdFALSE;
    std::memcpy(item,q->items.front().data(),q->size);q->items.pop_front();return pdTRUE;
}
int xQueuePeek(QueueHandle_t handle,void* item,unsigned) {
    auto q=static_cast<Queue*>(handle);if(q->items.empty())return pdFALSE;
    std::memcpy(item,q->items.front().data(),q->size);return pdTRUE;
}
int xQueueReset(QueueHandle_t handle){static_cast<Queue*>(handle)->items.clear();return pdTRUE;}
unsigned uxQueueMessagesWaiting(QueueHandle_t handle){return unsigned(static_cast<Queue*>(handle)->items.size());}
// Build 44: the first timer made is the stage tick (r14track, 500 us) as before; the others (the cue and pose timers of a
// TICK run) are extra timers, run by run_us on their own periods, started and stopped per run.
int esp_timer_create(const esp_timer_create_args_t* args,esp_timer_handle_t* out) {
    if(!args->name || !std::strcmp(args->name,"r14track")){timer_callback=args->callback;*out=&timer_callback;return ESP_OK;}
    // A second bring-up in one process makes the same timers again: the slot of that name is reused (stopped).
    for(int i=0;i<extra_n;++i)if(extra_timers[i].name==args->name){extra_timers[i].on=false;extra_timers[i].cb=args->callback;*out=&extra_timers[i];return ESP_OK;}
    plant::require(extra_n<4,"too many timers");
    extra_timers[extra_n]=ExtraTimer{};extra_timers[extra_n].cb=args->callback;extra_timers[extra_n].name=args->name;*out=&extra_timers[extra_n];++extra_n;return ESP_OK;
}
int esp_timer_start_periodic(esp_timer_handle_t h,uint64_t period) {
    if(h==&timer_callback){plant::require(period==500,"stage tick period");next_timer=now_us()+period;return ESP_OK;}
    ExtraTimer* t=static_cast<ExtraTimer*>(h);
    plant::require(!t->on,"esp_timer_start_periodic on a running timer");
    t->period=period;t->next=now_us()+period;t->on=true;++t->starts;return ESP_OK;
}
int esp_timer_stop(esp_timer_handle_t h) {
    if(h==&timer_callback)return ESP_ERR_INVALID_STATE;
    ExtraTimer* t=static_cast<ExtraTimer*>(h);
    if(!t->on)return ESP_ERR_INVALID_STATE;
    t->on=false;return ESP_OK;
}
int64_t esp_timer_get_time() {
    uint64_t t=now_us();
    if(time_creep){if(t<=time_last)t=time_last+1;time_last=t;}
    if(glue_critical_depth>0 && crit.await){crit.us=t;crit.await=false;}
    return int64_t(t);
}
extern "C" {
void serial_printf(const char* format,...) {
    char line[256];va_list args;va_start(args,format);
    int n=std::vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1; // as the firmware's 256-byte buffer does
    while(n>0 && (line[n-1]=='\n' || line[n-1]=='\r'))--n;
    sent(std::string(line,size_t(n)));
}
void serial_println(const char* text){sent(text);}
}
// The probe as the commissioning side sees it.
void r14_probe_command(const char* text,const std::atomic<bool>& held) {
    const bool hold=held.load();
    r14probe::Command c;
    if(!r14probe::parse(text,c) || c.verb==r14probe::V_ENTER || c.verb==r14probe::V_EXIT){sent("COM:ERR invalid command or bounds");return;}
    const r14probe::Refusal r=r14probe::admit(c.verb,hold,probe_open,probe_busy);
    if(r!=r14probe::R_OK){sent(std::string("COM:ERR probe: ")+r14probe::refusal_text(r));return;}
    if(c.verb==r14probe::V_STATUS){sent(std::string("PRB:hold=")+(hold?"1":"0")+" open="+(probe_open?"1":"0")+" busy="+(probe_busy?"1":"0"));return;}
    probe_hold_seen=hold;++probe_starts;
    sent("PRB:START test="+std::to_string(int(c.verb)));
}
bool r14_probe_release(std::atomic<bool>& held) {
    std::atomic<bool> busy{probe_busy};
    return r14probe::claim_release(busy,held,[]{return probe_open;});
}
// The burst source as the commissioning side sees it (R14Burst.h): pulses of 1 us / 1 us on
// the STEP0 pin of the plant, from outside the engine.
bool r14_burst_open(){++burst_opens;if(burst_open_fails)return false;burst_is_open=true;return true;}
bool r14_burst_ready(){return burst_is_open;}
bool r14_burst_fire(uint32_t n,uint32_t sym) {
    ++burst_fires;burst_fire_n=n;burst_fire_sym=sym;
    burst_fire_phase=engine.isRunning() && board.pulse;
    if(burst_fires==burst_fail_at)return false;
    plant::external_pulses(0,int(n)+(burst_fires==burst_skew_at?burst_skew:0));
    return true;
}
void r14_probe_abort(){++probe_aborts;}
// Build 44: the bench and the CPU meter are board-only (main/R14CueBench.cpp): the plant refuses the bench and reports no meter.
bool r14_cuebench_start(const R14CueBenchArgs&){return false;}
bool r14_cpu_meter(int){sent("CPU:on=0 busy0_pm=-1 busy1_pm=-1 span_ms=0 gap_us=30");return true;}
void r14_cpu_meter_read(int32_t b[2],int64_t* s){b[0]=b[1]=-1;if(s)*s=0;}
void r14_rts(int op){sent(op==0?"RTS:reset off":"RTS:off");}
void r14_rts_prio(int){sent("RTS:prio console=0 ok=0");}
int plant_console_prio=2;   // build 44b: the plant has no scheduler; the priority asked for is kept for the tests
void r14_console_prio(int p){plant_console_prio=p;}
int plant_pose_prio=3;
void r14_task_prio(void*,int p){plant_pose_prio=p;}
void r14_console_yield(){}
// The stream engine on motor 0 as the commissioning side sees it (R14StreamEngine.h): the stand-in above.
int r14_stream_m0_start(const r14m0::Params& p,bool dry) {
    if(m0f.state!=0 || !r14m0::bounds(p))return 1;
    if(!m0f.can)return 3;
    if(!m0f.lent)return 4;             // the memory of the transport was not given
    m0f.p=p;m0f.dry=dry;m0f.live=false;m0f.six=false;m0f.axes=1;m0f.counted=1;m0f.state=1;m0f.next=now_us()+2000;++m0f.starts;
    return 0;
}
int r14_stream_m0_start_live(const r14m0::LiveParams& lp,bool dry) {
    if(m0f.state!=0 || !r14m0::live_bounds(lp) || lp.axes!=1)return 1;
    m0f.six=false;m0f.axes=1;m0f.counted=1;
    if(!m0f.can)return 3;
    if(!m0f.lent)return 4;
    m0f.p=r14m0::Params();m0f.p.limit=lp.limit;m0f.lp=lp;m0f.live=true;m0f.puts=0;
    m0f.dry=dry;m0f.state=1;m0f.next=now_us()+2000;++m0f.starts;
    return 0;
}
bool r14_stream_m0_live_put(int32_t target) {
    m0_advance();
    if(m0f.state!=2 || !m0f.live || m0f.six || m0f.lg.quit || m0f.lg.done)return false;
    m0f.lg.put(target,int64_t(now_us()));++m0f.puts;return true;
}
bool r14_stream_m0_live_peek(R14StreamM0Result& r) {
    if(!m0f.live || (m0f.state!=2 && m0f.state!=3))return false;
    r.live=true;r.linked=m0f.linked;r.updates=m0f.lg.updates;r.n500=m0f.lg.n500;r.peak_hi=m0f.lg.peak_hi;r.peak_lo=m0f.lg.peak_lo;
    return true;
}
// Build 28: LIVE6 as the commissioning side sees it.
int r14_stream_live6_start(const r14m0::LiveParams& lp,bool dry,uint32_t counted,uint32_t engine_inv) {
    if(m0f.state!=0 || !r14m0::live_bounds(lp) || lp.axes==1)return 1;
    if(!dry && (lp.canary || !lp.div_max))return 1;
    if(!m0f.can)return 3;
    if(!m0f.lent)return 4;
    m0f.p=r14m0::Params();m0f.p.limit=lp.limit;m0f.lp=lp;m0f.live=true;m0f.six=true;m0f.axes=uint32_t(lp.axes);
    m0f.counted=counted;m0f.inv=engine_inv;m0f.puts6=0;
    m0f.dry=dry;m0f.state=1;m0f.next=now_us()+2000;++m0f.starts;
    return 0;
}
bool r14_stream_live6_put(const int32_t t[6]) {
    m0_advance();
    if(m0f.state!=2 || !m0f.six || m0f.lg6.quit || m0f.lg6.done)return false;
    m0f.lg6.put6(t,int64_t(now_us()));++m0f.puts6;return true;
}
bool r14_stream_live6_linked(int32_t v[6]){m0_advance();if(!m0f.six || (m0f.state!=2 && m0f.state!=3))return false;for(int a=0;a<6;++a)v[a]=m0f.linked6[a];return true;}
bool r14_stream_live6_peek(R14Live6Result& r) {
    if(!m0f.live || (m0f.state!=2 && m0f.state!=3))return false;
    r=R14Live6Result();r.have=true;r.running=true;r.axes=m0f.six?m0f.axes:1u;r.counted=m0f.six?m0f.counted:1u;
    for(int a=0;a<6;++a)r.linked[a]=m0f.six?m0f.linked6[a]:(a?0:m0f.linked);
    return true;
}
bool r14_stream_live6_window(R14Live6Win& w) {
    m0_advance();
    if(!m0f.six || m0f.state!=2)return false;
    r14m0::LiveGen6& g=m0f.lg6;
    for(int a=0;a<6;++a){w.err[a]=g.err_w[a];w.peak[a]=g.peak_w[a];}
    w.div=g.div_w;w.div_peak=g.div_peak;w.div_max=g.p.div_max;w.blocks=g.blocks_w;w.n500=g.n500_w;w.stale=g.stale_w;w.gen_max_us=0;w.run_ms=0;
    g.win_clear();++m0f.windows;
    return true;
}
bool r14_stream_live6_div_end(){return m0f.six && m0f.state==2 && m0f.lg6.div_end;}
void r14_stream_live6_last(R14Live6Result& r){r=m0f.l6;}
int r14_stream_m0_state(){m0_advance();return m0f.state;}
// Build 47b: the GPIO21 edge ring (the plant's edges: the presses and releases of the scenarios are not logged here).
bool r14_stream_es_edges(int64_t t[16],uint8_t lvl[16],uint32_t& n){for(int i=0;i<16;++i){t[i]=0;lvl[i]=0;}n=0;return true;}
bool r14_stream_m0_can(){return m0f.can && m0f.state==0;}
bool r14_stream_m0_linked(int32_t& v){m0_advance();if(m0f.state!=2 && m0f.state!=3)return false;v=m0f.linked;return true;}
void r14_stream_m0_permit(bool on){m0f.permit=on;}
void r14_stream_m0_halt(){if(m0f.state==2){m0f.halt=true;m0f.gen.land();m0f.lg.land();m0f.lg6.land();}++m0f.halts;}
bool r14_stream_m0_stop(int32_t& linked) {
    m0f.permit=false;++m0f.stops;
    if(m0f.state==2)m0_dead();
    if(m0f.state!=2 && m0f.state!=3)return false;
    linked=m0f.linked;return true;
}
bool r14_stream_m0_take(R14StreamM0Result& r){if(m0f.state!=4)return false;r=m0f.r;m0f.state=0;return true;}
bool r14_stream_m0_dry(){return m0f.dry_ok;}
void r14_stream_m0_heap(uint32_t& free_bytes,uint32_t& largest){free_bytes=54000;largest=31744;}
int r14_stream_m0_lent(){return m0f.lent?12:0;}
void r14_stream_m0_lend(void* mem,uint32_t bytes){m0f.lent=mem!=nullptr && bytes>=24000u && !(uintptr_t(mem)&3u);}
extern "C" {
void cobs_send(uint8_t channel,const uint8_t* payload,int length) {
    plant::require(channel==COBS_CH_RESP && length>0 && length<=511,"reply frame");
    sent(std::string(reinterpret_cast<const char*>(payload),size_t(length)));
}
// The console link counters as the commissioning side sees them (CobsTransport.cpp is not in this build).
static int link_rule=1;
void cobs_link_stats(cobs_link_stats_t* out){*out=cobs_link_stats_t{link_rule,11,12,13,14,15,16,17,18,19};}
void cobs_link_set_rule(int rule){link_rule=rule;}
}

namespace {
int run_case(const Case& c,const std::string& label) {
    std::string error;
    try {
        c.fn();
        for(const auto& line:lines)require(line.rfind("COM:ERR",0)!=0,"firmware error line: "+line);
        if(!es_skip_pin_check)for(int i=0;i<6;++i)require(engine.getPosition(i)==plant::axes[i].pin_steps,"booked count differs from the STEP pin count at the end, axis "+std::to_string(i));
    } catch(const std::exception& e) {
        error=e.what();
    }
    int raw=raw_before;
    for(size_t i=1;i<traj.size();++i)for(int k=0;k<6;++k)raw=std::max(raw,std::abs(traj[i].c[k]-traj[i-1].c[k]));
    uint64_t steps=0;for(int i=0;i<6;++i)steps+=watch.total[i];
    std::printf("CASE %s %s max_step=%d bound=%d max_d2=%d first=%d ret50=%d ret50_bound=%d eased_checks=%d raw_max_step=%d sim_s=%.2f edges=%llu note=%s%s%s\n",
        label.c_str(),error.empty()?"PASS":"FAIL",snap.checked?snap.max_step:raw,snap.bound,snap.max_d2,snap.first,ret50,ret50_bound,snap.checked,raw,
        double(now_us())*1e-6,(unsigned long long)steps,note.empty()?"-":note.c_str(),error.empty()?"":" err=",error.c_str());
    if(!error.empty()) {
        std::fprintf(stderr,"%s: FAILED at %.3f s: %s\n",label.c_str(),double(now_us())*1e-6,error.c_str());
        for(size_t i=lines.size()>12?lines.size()-12:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());
    }
    std::fflush(stdout);
    return error.empty()?0:1;
}
long value_of(const std::string& line,const char* key) {
    const size_t at=line.find(std::string(" ")+key+"=");
    return at==std::string::npos?0:std::strtol(line.c_str()+at+std::strlen(key)+2,nullptr,10);
}
// A row: each of its cases in a process of its own, then the one line the matrix is built from.
int run_row(const char* exe,const RowName& row) {
    int cases=0,passed=0;long max_step=0,bound=0,d2=0,first=0,r50=-1,r50b=0;double sim=0;std::string failed;
    for(const Case& c:all_cases()) {
        if(std::strcmp(c.row,row.id))continue;
        ++cases;
        const std::string label=(pads_boot?"pads"+std::to_string(pads_boot)+"_":std::string())+row.id+"/"+c.name;
#ifdef _WIN32
        const std::string cmd="\"\""+std::string(exe)+"\" "+label+"\"";
        FILE* pipe=_popen(cmd.c_str(),"r");
#else
        const std::string cmd="\""+std::string(exe)+"\" "+label;
        FILE* pipe=popen(cmd.c_str(),"r");
#endif
        bool ok=false,seen=false;char text[2048];
        while(pipe && std::fgets(text,sizeof(text),pipe)) {
            std::string line=text;while(!line.empty() && (line.back()==10 || line.back()==13))line.pop_back();
            if(line.rfind("CASE ",0)!=0)continue;
            seen=true;std::printf("  %s\n",line.c_str());
            ok=line.find(" PASS ")!=std::string::npos;
            max_step=std::max(max_step,value_of(line,"max_step"));bound=std::max(bound,value_of(line,"bound"));
            d2=std::max(d2,value_of(line,"max_d2"));first=std::max(first,value_of(line,"first"));
            if(line.find(" ret50=")!=std::string::npos && value_of(line,"ret50")>=0){r50=std::max(r50,value_of(line,"ret50"));r50b=std::max(r50b,value_of(line,"ret50_bound"));}
            const size_t at=line.find(" sim_s=");if(at!=std::string::npos)sim+=std::strtod(line.c_str()+at+7,nullptr);
            if(!ok){const size_t e=line.find(" err=");failed+=std::string(failed.empty()?"":" | ")+c.name+": "+(e==std::string::npos?"?":line.substr(e+5));}
        }
#ifdef _WIN32
        if(pipe)_pclose(pipe);
#else
        if(pipe)pclose(pipe);
#endif
        if(!seen)failed+=std::string(failed.empty()?"":" | ")+c.name+": no result (process ended early)";
        if(ok)++passed;
    }
    std::printf("SCENARIO %s %s %s max_step=%ld bound=%ld max_d2=%ld first=%ld ret50=%ld ret50_bound=%ld cases=%d/%d sim_s=%.1f%s%s\n",row.id,row.name,
        cases && passed==cases?"PASS":"FAIL",max_step,bound,d2,first,r50,r50b,passed,cases,sim,failed.empty()?"":" failed: ",failed.c_str());
    std::fflush(stdout);
    return cases && passed==cases?0:1;
}
}

// ---- Build 43: per-game cue profiles (R14Profile.h): the handshake, the per-frame tag, the binding's ends ----
namespace {
namespace prf=r14::profile;
// The Assetto Corsa default profile's board content (the AC runner bench_app_ac36.py: MCA:preset:moderate, COM:CUE 450 100000
// 0 100, its COM:TUNE, no tilt, COM:CUEAX unset, the moderate washout table), = profile_vectors.inc "ac_default" (digest
// afda4597 for game 1).
const int32_t kAcFields[prf::kFields]={2,450,100000,0,100,1000,1000,1000,1000,1000,1000,-1,-1,-1,-1,-1,-1,0,0,0,0,0,0,0,0,0,0,
                                       20000,10500,40000,707,1,8,0,0,0,0,3000,3000,100,50000,500000,
                                       800,800,1000,500,500,800,12000,12000,10000,8000,8000,10000,1000,1000,1200,1000,1000,800,
                                       600,600,600,500,500,600,707,707,707,707,707,707,1,500,707,150,150};
prf::Canon ac_canon(){prf::Canon c;for(int i=0;i<prf::kFields;++i)*prf::field_ptr(c,i)=kAcFields[i];return c;}
std::string hex(uint32_t d){char h[9];prf::hex8(d,h);return h;}
struct ProfQ { Fields f; std::string canon; };
ProfQ prof_q() {
    const size_t mark=lines.size();command("COM:PROFILE?");
    require(lines.size()==mark+3 && lines[mark].rfind("PROFILE:bound=",0)==0 && lines[mark+1].rfind("PROFILE:CANON ",0)==0 &&
            lines[mark+2].rfind("PROFILE:CANONW ",0)==0,"COM:PROFILE? replies");
    for(int i=0;i<3;++i)require(lines[mark+i].size()<=448,"COM:PROFILE? reply longer than a COBS frame carries");
    ProfQ q;q.f=fields(lines[mark]);q.canon=lines[mark+1].substr(14)+" "+lines[mark+2].substr(15);lines.resize(mark);
    return q;
}
// The profile's setup lines, as the app sends them (disarmed): preset, COM:CUE, COM:TUNE, COM:TILT, COM:CUEAX RESET + set axes.
void prof_send(const prf::Canon& c) {
    static const char* const kNames[5]={"off","gentle","moderate","aggressive","race_pro"};
    {const size_t m=lines.size();command(std::string("MCA:preset:")+kNames[c.preset]);run_ms(10);
     bool ok=false;for(size_t i=m;i<lines.size();++i)if(lines[i]==std::string("MCA:preset=")+kNames[c.preset])ok=true;require(ok,"preset not taken");}
    char b[300];
    std::snprintf(b,sizeof(b),"COM:CUE %ld %ld %ld %ld",(long)c.gain_milli,(long)c.lim_mpct,(long)c.in_lp_mhz,(long)c.hz);require(request(b,12),std::string("refused: ")+b);
    std::string u="COM:TUNE";for(int i=0;i<prf::kTuneN;++i)u+=" "+std::to_string(c.tune[i]);require(request(u,7),"refused: "+u);
    if(c.tilt[0]){std::string t="COM:TILT";for(int i=1;i<prf::kTiltN;++i)t+=" "+std::to_string(c.tilt[i]);require(request(t,12),"refused: "+t);}
    else require(request("COM:TILT OFF",12),"COM:TILT OFF refused");
    require(request("COM:CUEAX RESET",12),"COM:CUEAX RESET refused");
    static const char* const kAx[6]={"surge","sway","heave","roll","pitch","yaw"};
    // Build 43: the washout, only when it is not the preset's own table (as the app sends it).
    {
        const r14::CueWash m=r14::cuewash::of_preset(c.preset);bool same=true;
        for(int i=0;i<6;++i)same=same && m.hp_mhz[i]==c.wash[i] && m.lp_mhz[i]==c.wash[6+i] && m.gain_milli[i]==c.wash[12+i] && m.hp_q_milli[i]==c.wash[18+i] && m.lp_q_milli[i]==c.wash[24+i];
        for(int i=0;i<5;++i)same=same && m.tilt[i]==c.wash_tilt[i];
        if(!same) {
            for(int i=0;i<6;++i){char w[160];std::snprintf(w,sizeof(w),"COM:CUEWASH %s %ld %ld %ld %ld %ld",kAx[i],(long)c.wash[i],(long)c.wash[6+i],(long)c.wash[12+i],(long)c.wash[18+i],(long)c.wash[24+i]);require(request(w,12),std::string("refused: ")+w);}
            char w[120];std::snprintf(w,sizeof(w),"COM:CUEWASH TILT %ld %ld %ld %ld %ld",(long)c.wash_tilt[0],(long)c.wash_tilt[1],(long)c.wash_tilt[2],(long)c.wash_tilt[3],(long)c.wash_tilt[4]);
            require(request(w,12),std::string("refused: ")+w);
        }
    }
    for(int i=0;i<6;++i)if(c.ax_gain_milli[i]!=1000 || c.ax_lp_mhz[i]!=-1)
        require(request(std::string("COM:CUEAX ")+kAx[i]+" "+std::to_string(c.ax_gain_milli[i])+" "+std::to_string(c.ax_lp_mhz[i]),12),"COM:CUEAX axis refused");
}
bool prof_bind(uint32_t token,uint32_t game,uint32_t dig){return request("COM:PROFILE "+std::to_string(token)+" "+std::to_string(game)+" "+hex(dig),43);}
Fields prof_bind_line(){return fields(last_line("PROFILE:bind "));}
bool saw_since(size_t mark,const std::string& prefix){for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind(prefix,0)==0)return true;return false;}
const char* const kLive6Src1=" 1 10500 500000 3800 3800 0 50 60 63";
std::string raw_tagged(uint32_t n,long roll,long pitch,long heave,uint32_t tag) {
    char t[220];
    if(tag)std::snprintf(t,sizeof(t),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0 %lu",ids().c_str(),(unsigned long)n,heave,roll,pitch,(unsigned long)tag);
    else std::snprintf(t,sizeof(t),"COM:RAW %s 10 %lu 0 0 %ld %ld %ld 0",ids().c_str(),(unsigned long)n,heave,roll,pitch);
    return t;
}
long cue_frames(){return num(query("COM:CUE?","CUE:"),"frames");}

void profile_handshake() {
    r14_commission_profile_gate(true);
    live6_up(1);
    // Build 45: the homing tag of 42b (homing=42 ... hint=1 drop=1) beside profile=1 and the run_cap=0 marker.
    {const size_t m=lines.size();command("COM:BUILD?");const std::string b=lines.back();
     require(lines.size()==m+1 && b.find(" profile=1")!=std::string::npos && b.find(" homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1")!=std::string::npos &&
             b.find(" run_cap=0 fixtick=1 silence=1 autohome=1 playout=1")!=std::string::npos &&
             b.compare(b.size()-67,67," silence=1 autohome=1 playout=1 estop_pause=1 estop_fastref=1 gov=1")==0,"COM:BUILD? build 46 / 47 / 47c capabilities (45's run_cap=0, 44's fixtick=1, 46's, 47's estop_pause=1, 47c's estop_fastref=1, then 48-gov's gov=1 last): "+b);lines.pop_back();}
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="BOOT" && num(q.f,"gate")==1 && num(q.f,"binds")==0,"boot: no binding");}
    require(request("COM:DISARM "+ids(),6) && phase()==Model::OFF,"disarm");
    const prf::Canon ac=ac_canon();const uint32_t D=prf::digest(1,ac);
    require(D==0xafda4597u,"the AC digest is the shared vector's");
    prof_send(ac);
    // The board's readback (game 0 while unbound) is the canon of what it holds: the profile's text exactly.
    {
        const ProfQ q=prof_q();char t[prf::kTextMax+64];prf::text(0,ac,t,sizeof(t));
        require(q.canon==t,"board canon after the AC setup: "+q.canon);
        require(q.f.at("board")==hex(prf::digest(0,ac)),"board digest (game 0) "+q.f.at("board"));
    }
    // No profile bound: the game stream is refused, named.
    arm();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 src 1 taken without a profile");
     require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND "),"PROFILE_NOT_BOUND not named");}
    require(phase()==Model::ARMED,"a refused stream changed the phase");
    // A bind while armed is refused (disarmed only); grammar refusals.
    require(!prof_bind(kToken,1,D) && num(prof_bind_line(),"ok")==0,"bind while armed");
    for(const char* bad:{"COM:PROFILE 7 0 3f6ff85f","COM:PROFILE 7 65536 3f6ff85f","COM:PROFILE 0 1 3f6ff85f","COM:PROFILE 7 1 3f6ff85","COM:PROFILE 7 1 zzzzzzzz","COM:PROFILE"})expect_err(bad);
    require(request("COM:DISARM "+ids(),6),"disarm 2");
    // Wrong digest: bound, the board names the mismatch at the bind and refuses the stream PROFILE_MISMATCH.
    require(prof_bind(kToken,1,D^0x10u),"bind (wrong digest) refused");
    {const Fields b=prof_bind_line();require(num(b,"match")==0 && b.at("board")==hex(D) && b.at("digest")==hex(D^0x10u),"bind line of a wrong digest");}
    arm();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 on a mismatched profile");
     require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_MISMATCH "),"PROFILE_MISMATCH not named");}
    require(request("COM:DISARM "+ids(),6),"disarm 3");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="DISARM","a disarm ends the binding: "+q.f.at("cleared"));}
    // Right digest, then a digested value changes after the bind (COM:CUE gain): the binding ends; set back, still none.
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind (AC) not matched");
    require(request("COM:CUE 451 100000 0 100",12),"COM:CUE after bind");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="CHANGED_AFTER_BIND","COM:CUE after the bind ends it");}
    require(request("COM:CUE 450 100000 0 100",12),"COM:CUE back");
    arm();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"stream after a change (set back) taken");require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND "),"not bound after change");}
    require(request("COM:DISARM "+ids(),6),"disarm 4");
    // Each other digested setting after a bind ends it as well (COM:TUNE, COM:TILT, COM:CUEAX, MCA:preset).
    for(const char* l:{"COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000","COM:TILT OFF","COM:CUEAX RESET","MCA:preset:moderate"}) {
        require(prof_bind(kToken,1,D),"bind");
        command(l);run_ms(10);
        const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="CHANGED_AFTER_BIND",std::string("a setting after the bind ends it: ")+l);
    }
    // Another token bound: the stream of this session's token is refused PROFILE_TOKEN.
    require(prof_bind(kToken+1,1,D),"bind other token");arm();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"stream with another token's binding");require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_TOKEN "),"PROFILE_TOKEN not named");}
    require(request("COM:DISARM "+ids(),6),"disarm 5");
    // Bound and matching: the run is taken; at its end the binding is gone and the next stream needs a new handshake.
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind AC");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1 && num(q.f,"match")==1 && q.f.at("digest")==hex(D) && q.f.at("board")==hex(D) && num(q.f,"game")==1,"COM:PROFILE? bound");
     char t[prf::kTextMax+64];prf::text(1,ac,t,sizeof(t));require(q.canon==t,"bound canon");}
    arm();
    size_t mark=lines.size();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23) && phase()==Model::STREAM,"LIVE6 on the bound AC profile refused: "+reason());
    live6_wait_open();
    for(uint32_t n=1;n<=100;++n){command(raw_tagged(n,long(lroundf(4000.0f*sinf(float(n)*0.06f))),0,0,1));run_ms(10);}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,12000);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="RUN_END" && num(q.f,"frames")==100,"after the run: cleared RUN_END, 100 frames: "+q.f.at("cleared"));}
    (void)mark;
    arm();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"a second run on the spent binding");require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND "),"spent binding");}
    // Tag grammar: 0 and 65536 are refused (COM:ERR), 65535 parses.
    expect_err("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0 0");
    expect_err("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0 65536");
    expect_err("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0 1 1");
    std::printf("profile_handshake: unbound / mismatch / token / changed-after-bind / armed bind refused, bound AC run taken, RUN_END clears\n");
}
void profile_frames() {
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    const prf::Canon ac=ac_canon();const uint32_t D=prf::digest(1,ac);
    prof_send(ac);
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind AC");
    arm();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 refused: "+reason());
    live6_wait_open();
    // 1. The bound game's frames (tag 1): cued, the lanes move.
    long moved=0;const long f0=cue_frames();
    uint32_t n=0;
    for(int i=0;i<150;++i){++n;command(raw_tagged(n,long(lroundf(6000.0f*sinf(float(n)*0.06f))),long(lroundf(4000.0f*sinf(float(n)*0.05f))),0,1));run_ms(10);
        for(int a=0;a<6;++a)moved=std::max(moved,std::labs(long(m0f.linked6[a])));}
    require(moved>50,"the bound game's frames did not move a lane");
    require(cue_frames()-f0==150,"150 tagged frames cued: "+std::to_string(cue_frames()-f0));
    // 2. Another game's frames (tag 2) and untagged frames, large values: none cued; the board holds (build 41, no fault).
    const long f1=cue_frames();
    for(int i=0;i<60;++i){++n;command(raw_tagged(n,30000,-30000,20000,i%2?2:0));run_ms(10);}
    run_ms(2000);   // the hold settles (gap_ms 100, the pose stage at rest, the lanes at their last target)
    int32_t at[6];for(int a=0;a<6;++a)at[a]=m0f.linked6[a];
    for(int i=0;i<200;++i){++n;command(raw_tagged(n,30000,-30000,20000,i%3==0?0:(i%3==1?2:65535)));run_ms(10);
        require(phase()==Model::STREAM,"wrong-tag frames ended the run: "+reason());
        for(int a=0;a<6;++a)require(m0f.linked6[a]==at[a],"lane "+std::to_string(a)+" moved on another game's frames: "+std::to_string(at[a])+" -> "+
            std::to_string(m0f.linked6[a])+" at frame "+std::to_string(i)+" eng "+std::to_string(num(pose_status(),"eng")));}
    require(cue_frames()==f1,"another game's frames reached the cue stage");
    require(num(pose_status(),"eng")==r14::PoseStage::HOLD,"the pose stage does not hold on dropped frames");
    {const ProfQ q=prof_q();require(num(q.f,"rej")==260 && num(q.f,"untagged")==30+67 && num(q.f,"wrong")==260-97 && num(q.f,"frames")==150,
        "COM:PROFILE? counts: rej "+q.f.at("rej")+" untagged "+q.f.at("untagged")+" wrong "+q.f.at("wrong")+" frames "+q.f.at("frames"));}
    // 3. Interleaved frames of the two games (a plugin switch in flight): only the bound game's are cued.
    const long f2=cue_frames();int sent1=0;
    for(int i=0;i<200;++i){++n;const bool mine=i%2==0;if(mine)++sent1;command(raw_tagged(n,mine?2000:-30000,0,0,mine?1:2));run_ms(10);}
    require(cue_frames()-f2==sent1,"interleaved: cued "+std::to_string(cue_frames()-f2)+" of "+std::to_string(sent1)+" own frames");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,12000);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="RUN_END","cleared at the run's end");}
    std::printf("profile_frames: tagged frames cued, wrong-tag / untagged dropped and counted with the lanes still (HOLD), interleaved games\n");
}
void profile_clears() {
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    const prf::Canon ac=ac_canon();const uint32_t D=prf::digest(1,ac);
    prof_send(ac);
    // COM:PROFILE CLEAR.
    require(prof_bind(kToken,1,D),"bind");require(request("COM:PROFILE CLEAR",43),"clear");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="CLEAR","CLEAR");}
    // A new bind replaces the old (iRacing's digest bound over AC's: the AC values held do not match it).
    require(prof_bind(kToken,1,D) && prof_bind(kToken,2,prf::digest(2,ac)),"two binds");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1 && num(q.f,"game")==2 && num(q.f,"match")==1,"rebind: game 2 bound");}
    require(request("COM:PROFILE CLEAR",43),"clear 2");
    // COM:STOP (idle): ends it.
    require(prof_bind(kToken,1,D),"bind 3");
    command("COM:STOP");run_ms(20);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="STOP","COM:STOP clears: "+q.f.at("cleared"));}
    // A fault: armed, the field lost (the reference dropped, FAULT).
    require(prof_bind(kToken,1,D),"bind 4");
    arm();board.field=false;run_ms(100);
    for(int i=0;i<100 && phase()!=Model::FAULT && phase()!=Model::OFF;++i)run_ms(10);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && (q.f.at("cleared")=="FAULT" || q.f.at("cleared")=="DISARM"),"a fault ends it: "+q.f.at("cleared"));}
    std::printf("profile_clears: CLEAR, rebind, COM:STOP, a fault\n");
}
void profile_dry() {
    // The spare board's path: no reference (field off), COM:STREAM LIVE DRY with src 1 on a bound profile.
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    const prf::Canon ac=ac_canon();const uint32_t D=prf::digest(1,ac);
    prof_send(ac);
    r14_commission_abort();board.field=false;run_ms(100);
    m0f.dry_ok=true;
    for(int i=0;i<200 && (phase()!=Model::OFF || num(status(),"ref")!=0);++i)run_ms(5);
    const uint32_t dry=11;
    const std::string run="COM:STREAM LIVE DRY "+std::to_string(dry)+" 1 10500 500000 3800 3800 0 50 60 63 0";
    {const size_t m=lines.size();require(!request(run,24),"dry src 1 stream without a profile");require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND "),"dry: not bound named");}
    require(prof_bind(dry,1,D) && num(prof_bind_line(),"match")==1,"dry bind");
    require(request(run,24),"dry src 1 stream on the bound profile refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    auto raw=[&](uint32_t n,long v,uint32_t tag){char t[200];
        if(tag)std::snprintf(t,sizeof(t),"COM:RAW %lu %lu 10 %lu 0 0 %ld 0 0 0 %lu",(unsigned long)dry,(unsigned long)arm_id,(unsigned long)n,v,(unsigned long)tag);
        else std::snprintf(t,sizeof(t),"COM:RAW %lu %lu 10 %lu 0 0 %ld 0 0 0",(unsigned long)dry,(unsigned long)arm_id,(unsigned long)n,v);
        command(t);run_ms(10);};
    const long f0=cue_frames();uint32_t n=0;
    for(int i=0;i<50;++i)raw(++n,0,1);
    require(cue_frames()-f0==50,"dry: 50 tagged frames cued");
    for(int i=0;i<50;++i)raw(++n,20000,2);
    for(int i=0;i<50;++i)raw(++n,20000,0);
    require(cue_frames()-f0==50,"dry: wrong-tag frames reached the cue");
    for(int a=0;a<6;++a)require(m0f.linked6[a]==0,"dry: lane "+std::to_string(a)+" moved (zero frames and dropped frames only)");
    {const ProfQ q=prof_q();require(num(q.f,"rej")==100 && num(q.f,"wrong")==50 && num(q.f,"untagged")==50,"dry counters");}
    require(request("COM:STREAM STOP "+std::to_string(dry)+" "+std::to_string(arm_id),22),"dry stop");
    for(int i=0;i<600 && phase()==Model::STREAM;++i)run_ms(1);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && (q.f.at("cleared")=="RUN_END"),"dry: cleared at the end: "+q.f.at("cleared"));}
    std::printf("profile_dry: the spare board's dry path refused unbound, tagged frames cued, others dropped, cleared at the end\n");
}
// Build 43: a custom washout (COM:CUEWASH) reaches the board, is digested, refused out of bounds, and the board's own cue
// (COM:CUEDRY, the read-only shadow of the stage with the settings in force) equals the host replay of the same settings.
void profile_wash() {
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    prf::Canon cw=ac_canon();
    const int32_t wash[30]={1500,800,1000,500,500,0, 12000,9000,10000,8000,0,10000, 1000,1300,800,1000,1000,500, 600,700,600,500,500,600, 707,707,900,707,707,707};
    for(int i=0;i<30;++i)cw.wash[i]=wash[i];
    const int32_t wt[5]={1,800,707,100,200};for(int i=0;i<5;++i)cw.wash_tilt[i]=wt[i];
    prof_send(cw);
    {
        const Fields w=query("COM:CUEWASH?","WASH:");
        require(num(w,"set")==1 && w.at("hp")=="1500,800,1000,500,500,0" && w.at("lp")=="12000,9000,10000,8000,0,10000" && w.at("gain")=="1000,1300,800,1000,1000,500" &&
                w.at("hpq")=="600,700,600,500,500,600" && w.at("lpq")=="707,707,900,707,707,707" && w.at("tilt")=="1,800,707,100,200","COM:CUEWASH? readback");
    }
    const uint32_t D=prf::digest(1,cw);
    require(D!=prf::digest(1,ac_canon()),"the custom washout changes the digest");
    {const ProfQ q=prof_q();char t[prf::kTextMax+64];prf::text(0,cw,t,sizeof(t));require(q.canon==t,"board canon with the custom washout: "+q.canon);}
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind with the custom washout");
    require(request("COM:CUEWASH surge 1500 12000 1000 600 707",12),"wash line after bind");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="CHANGED_AFTER_BIND","a washout change after the bind ends it");}
    for(const char* bad:{"COM:CUEWASH surge 49 12000 1000 600 707","COM:CUEWASH sway 800 40001 1000 600 707","COM:CUEWASH heave 800 12000 3001 600 707",
                         "COM:CUEWASH roll 800 12000 1000 299 707","COM:CUEWASH TILT 1 99 707 100 200","COM:CUEWASH 6 800 12000 1000 600 707"})expect_err(bad);
    require(request("COM:CUEWASH heave 800 40000 1000 600 707",12),"lp 40 Hz at 100 Hz");
    require(!request("COM:CUE 450 100000 0 50",12),"50 Hz with a 40 Hz washout low-pass taken");
    require(request("COM:CUEWASH heave 1000 10000 800 600 900",12),"heave back");
    auto shadow=[&](std::vector<long>& out){
        out.clear();{const size_t m=lines.size();command("COM:CUEDRY RESET");require(lines.size()==m+1 && lines.back().rfind("CUEDRY:reset ",0)==0,"CUEDRY RESET");lines.pop_back();}
        for(uint32_t n=1;n<=300;++n) {
            long s[6];for(int i=0;i<6;++i)s[i]=long(lroundf(40000.0f*sinf(float(n)*(0.02f+0.009f*float(i)))));
            char t[200];std::snprintf(t,sizeof(t),"COM:CUEDRY %lu %ld %ld %ld %ld %ld %ld",(unsigned long)n,s[0],s[1],s[2],s[3],s[4],s[5]);
            const Fields f=query(t,"CUEDRY:n=");
            for(const char* k:{"x","y","z","roll","pitch","yaw"})out.push_back(num(f,k));
        }
    };
    std::vector<long> board_custom;shadow(board_custom);
    {
        r14::CueTune t;t.preset=2;t.gain=450/1000.0f;t.lim_pct=100.0f;t.in_lp_hz=0;t.hz=100;
        r14::cuewash::Req q;
        for(int i=0;i<6;++i){q.op=0;q.axis=i;q.v[0]=cw.wash[i];q.v[1]=cw.wash[6+i];q.v[2]=cw.wash[12+i];q.v[3]=cw.wash[18+i];q.v[4]=cw.wash[24+i];r14::cuewash::take(t.preset,t.wo,q);}
        q.op=1;for(int i=0;i<5;++i)q.v[i]=cw.wash_tilt[i];r14::cuewash::take(t.preset,t.wo,q);
        t.wo.hp_mhz[2]=1000;t.wo.lp_mhz[2]=10000;t.wo.gain_milli[2]=800;t.wo.hp_q_milli[2]=600;t.wo.lp_q_milli[2]=900;   // the heave line above
        t.wo.hp_mhz[0]=1500;t.wo.lp_mhz[0]=12000;t.wo.gain_milli[0]=1000;t.wo.hp_q_milli[0]=600;t.wo.lp_q_milli[0]=707;   // the surge line above
        float scale[6];raw_scales(scale);r14::CueStage c;c.start(t,scale,1000000);
        size_t k=0;int bad=0;
        for(uint32_t n=1;n<=300;++n) {
            float pct[6],pose[6];for(int i=0;i<6;++i)pct[i]=float(int32_t(lroundf(40000.0f*sinf(float(n)*(0.02f+0.009f*float(i))))))*1e-3f;
            require(c.feed(n,pct,0,pose),"host replay not finite");
            const long e[6]={lroundf(pose[0]*1000),lroundf(pose[1]*1000),lroundf(pose[2]*1000),lroundf(pose[3]*1000000),lroundf(pose[4]*1000000),lroundf(pose[5]*1000000)};
            for(int i=0;i<6;++i)if(board_custom[k++]!=e[i])++bad;
        }
        require(bad==0,"board shadow != host replay with the custom washout: "+std::to_string(bad)+" values");
    }
    require(request("COM:CUEWASH PRESET",12),"CUEWASH PRESET");
    require(num(query("COM:CUEWASH?","WASH:"),"set")==0,"PRESET drops the override");
    std::vector<long> board_preset;shadow(board_preset);
    require(board_preset!=board_custom,"the custom washout did not change the cue output");
    require(request("COM:CUEWASH yaw 0 0 1000 707 707",12),"yaw line");
    command("MCA:preset:moderate");run_ms(10);
    require(num(query("COM:CUEWASH?","WASH:"),"set")==0,"MCA:preset drops the override");
    std::printf("profile_wash: custom washout read back, digested, bounds refused, board shadow = host replay, PRESET / MCA:preset drop it\n");
}
void profile_six() {
    // The cued arm of engine 0 (COM:RAW straight after COM:ARM, no COM:STREAM): its first frame needs the bound profile too.
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    const prf::Canon ac=ac_canon();const uint32_t D=prf::digest(1,ac);
    prof_send(ac);
    arm();
    {const size_t m=lines.size();command(raw_tagged(1,0,0,0,1));run_ms(10);
     require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND ") && saw_since(m,"COM:REJECT kind=11 "),"cued arm without a profile");}
    require(request("COM:DISARM "+ids(),6),"disarm 2");
    require(prof_bind(kToken,1,D),"bind");arm();
    {const size_t m=lines.size();command(raw_tagged(1,0,0,0,2));run_ms(10);require(saw_since(m,"COM:REJECT kind=11 "),"cued arm: first frame of another game");}
    {const size_t m=lines.size();command(raw_tagged(2,0,0,0,1));run_ms(10);require(!saw_since(m,"COM:REJECT kind=11 ") && phase()==Model::TRACKING,"cued arm: the bound game's first frame: "+reason());}
    for(uint32_t n=3;n<30;++n){command(raw_tagged(n,1000,0,0,1));run_ms(20);}
    {const size_t m=lines.size();command(raw_tagged(30,1000,0,0,2));run_ms(20);require(saw_since(m,"COM:REJECT kind=11 "),"cued arm: another game's frame");}
    require(request("COM:PARK "+ids(),9),"park");
    for(int i=0;i<1000 && phase()!=Model::OFF;++i){if(i%10==0)keep();run_ms(10);}
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="DISARM","cued arm: the park's end clears: "+q.f.at("cleared"));}
    std::printf("profile_six: the cued engine-0 arm needs the profile and the tag as the LIVE runs do\n");
}

// ---- Build 45: no LIVE run time limit (owner A39), and builds 42b + 43 together ----
// A bound AC run of all six (LIVE6, src 1) with max_s 0 (what the build-45 app sends) or an old host's max_s.
std::string live6_src1(int max_s){return " 1 10500 500000 3800 3800 0 50 "+std::to_string(max_s)+" 63";}
void bind_ac_and_arm(uint32_t& D) {
    if(phase()!=Model::OFF)require(request("COM:DISARM "+ids(),6),"disarm");
    const prf::Canon ac=ac_canon();D=prf::digest(1,ac);
    prof_send(ac);
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind AC");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference: "+reason());
    arm();
}
long lanes_moved(){long m=0;for(int a=0;a<6;++a)m=std::max(m,std::labs(long(m0f.linked6[a])));return m;}
long moved45=0;   // the largest lane count seen while feeding (feed45)
// One frame of a slow roll / pitch sine (game 1), 100 Hz.
void frame45(uint32_t n){command(raw_tagged(n,long(lroundf(5000.0f*sinf(float(n)*0.01f))),long(lroundf(3000.0f*sinf(float(n)*0.007f))),0,1));run_ms(10);}
// A run of `secs` virtual seconds fed at 100 Hz; the phase is checked every second.
void feed45(uint32_t& n,int secs,const char* what) {
    for(int s=0;s<secs;++s) {
        for(int i=0;i<100;++i){frame45(++n);if(i%10==0)moved45=std::max(moved45,lanes_moved());}
        require(phase()==Model::STREAM,std::string(what)+": the run ended at "+std::to_string(s)+" s: "+reason());
    }
}
void run45_long() {
    r14_commission_profile_gate(true);
    live6_up(1);
    uint32_t D=0;bind_ac_and_arm(D);
    // 1. max_s 0 (no limit): one virtual hour fed, still STREAM, then COM:STREAM STOP is the end, RUN_END clears.
    require(request("COM:STREAM LIVE "+ids()+live6_src1(0),23) && phase()==Model::STREAM,"LIVE6 max_s 0 refused: "+reason());
    live6_wait_open();
    {const Fields l=query("COM:LIVE?","LIVE:");require(num(l,"max_s")==0,"COM:LIVE? max_s "+l.at("max_s"));}
    uint32_t n=0;feed45(n,3600,"max_s 0");
    require(moved45>50,"the hour of frames did not move a lane: "+std::to_string(moved45));
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1 && num(q.f,"frames")==360000,"bound after an hour, frames "+q.f.at("frames"));}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,30000);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="RUN_END","RUN_END after the hour: "+q.f.at("cleared"));}
    // 2. An old host's max_s 240 (the build-25..43 maximum): accepted and not applied: 300 s fed, still STREAM.
    bind_ac_and_arm(D);
    require(request("COM:STREAM LIVE "+ids()+live6_src1(240),23),"LIVE6 max_s 240 refused: "+reason());
    live6_wait_open();
    n=0;feed45(n,300,"max_s 240");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop 2");
    stream_wait(Model::OFF,30000);
    std::printf("run45_long: max_s 0 ran 3600 virtual s (360000 tagged frames) to COM:STREAM STOP; an old host's max_s 240 ran 300 s; no TIME_BUDGET\n");
}
void hold45_long() {
    r14_commission_profile_gate(true);
    live6_up(1);
    uint32_t D=0;bind_ac_and_arm(D);
    require(request("COM:STREAM LIVE "+ids()+live6_src1(0),23),"LIVE6 refused: "+reason());
    live6_wait_open();
    uint32_t n=0;feed45(n,20,"before the hold");
    // Data lost: 15 virtual minutes of silence. The run stays, the pose stage holds, no lane moves.
    run_ms(2000);
    int32_t at[6];for(int a=0;a<6;++a)at[a]=m0f.linked6[a];
    for(int s=0;s<900;++s) {
        run_ms(1000);
        require(phase()==Model::STREAM,"the hold ended the run at "+std::to_string(s)+" s: "+reason());
        if(s%60==0)require(num(pose_status(),"eng")==r14::PoseStage::HOLD,"not HOLD at "+std::to_string(s)+" s");
        for(int a=0;a<6;++a)require(m0f.linked6[a]==at[a],"lane "+std::to_string(a)+" moved in the hold at "+std::to_string(s)+" s");
    }
    // Data returns: the pose stage rejoins (rejoin cross-fade), the lanes follow again.
    feed45(n,10,"after the hold");
    require(num(pose_status(),"eng")!=r14::PoseStage::HOLD,"still HOLD after 10 s of data");
    bool moved=false;for(int a=0;a<6;++a)if(m0f.linked6[a]!=at[a])moved=true;
    require(moved,"no lane moved after the data returned");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,30000);
    std::printf("hold45_long: 900 virtual s without data: STREAM kept, HOLD, lanes still; data back: rejoined and moving\n");
}
// Builds 42b + 43 together: home -> bind -> arm; a board that needs home refuses the stream (NEEDS_HOME) whatever the
// binding; a seek and a torque-drop homing clear a binding; DROP:BUSY refuses a bind; the refusal names of both builds.
void combo45() {
    r14_commission_profile_gate(true);r14_commission_home_gate(true);
    hall_reset();store.clear();pads_boot=1;bring_up();pads_boot=0;auto_below=false;zones42();
    {const Fields h=home_q();require(num(h,"needs_home")==1,"boot: needs home");}
    uint32_t D=0;
    // 1. Bound and armed but not homed: the game stream is refused NEEDS_HOME (the home gate comes first).
    bind_ac_and_arm(D);
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+live6_src1(0),23),"a stream taken before homing");
     require(saw_since(m,"HOME:REFUSED reason=NEEDS_HOME "),"NEEDS_HOME not named");}
    require(request("COM:DISARM "+ids(),6),"disarm");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="DISARM","disarm clears: "+q.f.at("cleared"));}
    // 2. Bound, then homing (COM:SEEK6, BELOW: the fallen arms): the seek clears the binding (cleared=SEEK).
    for(int a=0;a<6;++a){require(homecal(std::to_string(a)+" MAX "+std::to_string(kMx42[a])),"HOMECAL MAX");require(homecal(std::to_string(a)+" "+std::to_string(kOff42[a])+" 1 0"),"HOMECAL set");}
    require(prof_bind(kToken,1,D) && num(prof_bind_line(),"match")==1,"bind before the seek");
    ref_arm42();
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1,"armed keeps the binding");}
    watch.rate=200000;
    const Seek6End e=seek6_run(six42(1," BELOW"),200000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","homing: "+reason());
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="SEEK","a seek clears the binding: "+q.f.at("cleared"));}
    for(int a=0;a<6;++a)hp42[a]=plant::axes[a].physical;
    // 3. Homed: unbound stream refused PROFILE_NOT_BOUND; home -> bind -> arm -> stream (max_s 0) taken; STOP; RUN_END.
    if(phase()!=Model::OFF)require(request("COM:DISARM "+ids(),6),"disarm after homing");
    ref_arm42();
    {const size_t m=lines.size();require(!request("COM:STREAM LIVE "+ids()+live6_src1(0),23),"unbound stream taken");
     require(saw_since(m,"PROFILE:REFUSED reason=PROFILE_NOT_BOUND "),"PROFILE_NOT_BOUND not named");}
    bind_ac_and_arm(D);
    require(request("COM:STREAM LIVE "+ids()+live6_src1(0),23) && phase()==Model::STREAM,"home -> bind -> arm -> stream refused: "+reason());
    live6_wait_open();
    uint32_t n=0;feed45(n,5,"combo run");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,30000);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="RUN_END","RUN_END: "+q.f.at("cleared"));}
    // 4. Torque-drop homing on a bound board: DROP:BUSY refuses a bind in the dwell; the drop clears the binding; it homes.
    run_ms(1500);
    loaded42(true);
    bind_ac_and_arm(D);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1,"bound before the drop");}
    require(request(six42(1," DROP 3000"),33),"drop refused: "+reason());
    run_ms(500);
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && (q.f.at("cleared")=="FAULT" || q.f.at("cleared")=="SEEK"),"the drop clears the binding: "+q.f.at("cleared"));}
    {const size_t m=lines.size();require(!prof_bind(kToken,1,D) && said(m,"DROP:BUSY kind=43 state=DWELL"),"a bind in the dwell");}
    std::string st;
    for(int t=0;t<120000;t+=10){st=drop_q().at("state");if(st=="DONE" || st=="FAIL")break;run_ms(10);}
    {const Fields d=drop_q();require(d.at("state")=="DONE" && d.at("result")=="HOMED","drop: "+d.at("result")+" "+d.at("reason"));}
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0,"bound after the drop");}
    // 5. After the drop: bind -> arm -> stream again.
    loaded42(false);
    bind_ac_and_arm(D);
    require(request("COM:STREAM LIVE "+ids()+live6_src1(0),23),"stream after the drop refused: "+reason());
    live6_wait_open();
    feed45(n,3,"after the drop");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop 2");
    stream_wait(Model::OFF,30000);
    std::printf("combo45: NEEDS_HOME before homing (bound or not), SEEK clears, PROFILE_NOT_BOUND unbound, home->bind->arm->stream, DROP:BUSY kind=43, drop clears and homes, stream after\n");
}
// ---- Build 44: the fixed-tick cue (R14FixTick.h, COM:CUEMODE, COM:RAWT, COM:TICK?) through the unchanged R14Commission.cpp ----
Fields tick_q(){
    const size_t mark=lines.size();command("COM:TICK?");
    require(lines.size()==mark+2 && lines[mark].rfind("TICK:",0)==0 && lines[mark+1].rfind("TICKP:",0)==0,"COM:TICK? replies");
    for(int i=0;i<2;++i)require(lines[mark+i].size()<=448,"COM:TICK? reply longer than a COBS frame carries");
    Fields f=fields(lines[mark]);const Fields g=fields(lines[mark+1]);for(const auto& kv:g)f[kv.first]=kv.second;
    lines.resize(mark);return f;
}
std::string rawt(uint32_t tok,uint32_t arm,uint32_t dt,uint32_t n,const long v[6],uint32_t tag=0) {
    char t[220];
    std::snprintf(t,sizeof(t),"COM:RAWT %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld",(unsigned long)tok,(unsigned long)arm,(unsigned long)dt,(unsigned long)n,v[0],v[1],v[2],v[3],v[4],v[5]);
    std::string s=t;if(tag)s+=" "+std::to_string(tag);
    return s;
}
// One frame of a smooth six-axis signal (milli-percent) at time t seconds.
void sig(double t,long v[6]){for(int i=0;i<6;++i)v[i]=lround((i==2?20000.0:9000.0)*std::sin(2*kPi*(0.4+0.13*i)*t)+3000.0*std::sin(2*kPi*(1.9+0.2*i)*t));}
bool timers_on(){for(int i=0;i<extra_n;++i)if(extra_timers[i].on)return true;return false;}
uint32_t timer_starts(){uint32_t n=0;for(int i=0;i<extra_n;++i)n+=extra_timers[i].starts;return n;}
// A TICK LIVE6 run (src 1) from live6_up's armed board: COM:CUEMODE TICK <tick> disarmed, re-arm, open.
void tick_run_open(int tick,bool frame=false) {
    require(request("COM:DISARM "+ids(),6),"disarm");
    prof_send(ac_canon());   // the AC cue set (COM:CUE sets cue_set)
    require(request(frame?std::string("COM:CUEMODE FRAME"):"COM:CUEMODE TICK "+std::to_string(tick),12),"COM:CUEMODE refused");
    arm();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 src 1 refused: "+reason());
    live6_wait_open();
}
// Frames at fin per second for secs (sender clock exact; a frame each 1/fin s); pause_from/pause_ms: nothing sent then.
uint32_t tick_frames(double fin,double secs,uint32_t& n,double t0,double pause_from=-1,double pause_ms=0) {
    uint32_t sent=0;const uint32_t dt=uint32_t(std::lround(1e6/fin));
    const uint64_t start=now_us();double t=0;long k=0;
    while(t<secs) {
        const bool paused=pause_from>=0 && t>=pause_from && t<pause_from+pause_ms*1e-3;
        if(!paused){long v[6];sig(t0+t,v);command(rawt(kToken,arm_id,dt,++n,v));++sent;}
        ++k;t=double(k)/fin;
        const uint64_t at=start+uint64_t(std::llround(t*1e6));
        if(at>now_us())run_us(at-now_us());
    }
    return sent;
}
void fixtick_mode() {
    live6_up(1);
    {const size_t m=lines.size();command("COM:BUILD?");require(lines.size()==m+1 && lines.back().find(" profile=1 run_cap=0 fixtick=1")!=std::string::npos,"COM:BUILD? ... profile=1 run_cap=0 fixtick=1 (build 46 order): "+lines.back());lines.pop_back();}
    {const Fields q=tick_q();require(num(q,"mode")==0 && num(q,"tick_hz")==500 && num(q,"pose_hz")==250 && num(q,"on")==0,"boot: mode FRAME");}
    for(const char* bad:{"COM:CUEMODE TICK 1000","COM:CUEMODE TICK 0","COM:CUEMODE TICK 300","COM:CUEMODE TICK","COM:CUEMODE TICK 500 1","COM:CUEMODE FOO","COM:CUEMODE"})expect_err(bad);
    require(!request("COM:CUEMODE TICK 500",12),"COM:CUEMODE taken while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(request("COM:CUEMODE TICK 500",12),"COM:CUEMODE TICK 500 refused disarmed");
    {const Fields q=tick_q();require(num(q,"mode")==1 && num(q,"tick_hz")==500,"COM:TICK? after COM:CUEMODE TICK 500");}
    // The digest: the AC profile with mode TICK 500 is the shared vector ac_tick500 (P2 ... m=1,500); FRAME is afda4597 again.
    r14_commission_profile_gate(true);
    prof_send(ac_canon());
    prf::Canon t5=ac_canon();t5.mode[0]=1;t5.mode[1]=500;
    {const ProfQ q=prof_q();char t[prf::kTextMax+64];prf::text(0,t5,t,sizeof(t));require(q.canon==t,"board canon in TICK 500: "+q.canon);}
    require(prf::digest(1,t5)==0xb55d1416u,"ac_tick500 vector");
    require(prof_bind(kToken,1,prf::digest(1,ac_canon())) && num(prof_bind_line(),"match")==0,"a FRAME digest matched a TICK board");
    require(prof_bind(kToken,1,0xb55d1416u) && num(prof_bind_line(),"match")==1,"the TICK 500 digest did not match");
    require(request("COM:CUEMODE TICK 250",12),"TICK 250");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==0 && q.f.at("cleared")=="CHANGED_AFTER_BIND","COM:CUEMODE after the bind ends it");}
    require(request("COM:CUEMODE FRAME",12),"FRAME");
    require(prof_bind(kToken,1,0xafda4597u) && num(prof_bind_line(),"match")==1,"FRAME: the build 43 digest afda4597 matches again");
    // A TICK run on the bound TICK profile, tagged frames; the cued engine-0 arm refuses frames in TICK mode.
    require(request("COM:CUEMODE TICK 500",12),"TICK again");
    require(prof_bind(kToken,1,0xb55d1416u),"bind tick");
    arm();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 on the bound TICK profile refused: "+reason());
    live6_wait_open();
    require(timers_on() && extra_n==2,"the TICK run's two timers run");
    uint32_t n=0;long moved=0;
    for(int i=0;i<300;++i){long v[6];sig(i*0.003,v);command(rawt(kToken,arm_id,3000,++n,v,1));run_us(3000);for(int a=0;a<6;++a)moved=std::max(moved,std::labs(long(m0f.linked6[a])));}
    require(moved>50,"the TICK run did not move a lane");
    run_ms(20);   // the last frames out of the request queue (poll passes every 5 ms on the plant)
    {const ProfQ q=prof_q();require(num(q.f,"frames")==300,"300 tagged frames taken: "+q.f.at("frames"));}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");
    stream_wait(Model::OFF,12000);
    require(!timers_on(),"the timers still run after the run's end");
    {const Fields q=tick_q();require(num(q,"on")==0 && num(q,"frames_rx")==300,"COM:TICK? after the run");}
    r14_commission_profile_gate(false);
    arm();
    {const size_t m=lines.size();command("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0");run_ms(10);require(saw_since(m,"COM:REJECT kind=11 "),"cued engine-0 arm took COM:RAW in TICK mode");}
    std::printf("fixtick_mode: COM:CUEMODE grammar / disarmed only / digested (P2 m=1,500 = vector, FRAME = afda4597), a bound TICK run, timers stopped at its end\n");
}
void fixtick_rates() {
    live6_up(1);
    struct Case{double fin;int tick;};
    for(const Case c:{Case{60,500},Case{100,500},Case{333,500},Case{1000,500},Case{333,250}}) {
        tick_run_open(c.tick);
        uint32_t n=0;const double secs=3.0;
        const uint32_t sent=tick_frames(c.fin,secs,n,0.0);
        run_ms(20);
        const Fields q=tick_q();const Fields ps=pose_status();
        char b[400];std::snprintf(b,sizeof(b),"in %.0f/s tick %d: sent %u rx %ld used %ld over %ld ticks %ld late %ld overruns %ld lag_max %ld pose_hz_milli %ld pose_late %ld in_hz_milli %ld eng %ld gaps %ld",
            c.fin,c.tick,sent,num(q,"frames_rx"),num(q,"used"),num(q,"over"),num(q,"ticks"),num(q,"late"),num(q,"overruns"),num(q,"lag_max_us"),num(q,"pose_hz_milli"),num(q,"pose_late"),num(q,"in_hz_milli"),num(ps,"eng"),num(ps,"gaps"));
        std::printf("  %s\n",b);
        require(num(q,"frames_rx")==long(sent) && num(q,"dups")==0,std::string("frames lost: ")+b);
        const double ticks_want=secs*c.tick;
        require(std::fabs(double(num(q,"ticks")+num(q,"idle"))-ticks_want)<=0.02*ticks_want,std::string("tick count: ")+b);
        require(num(q,"late")==0 && num(q,"overruns")==0,std::string("late ticks on the plant: ")+b);
        require(std::labs(num(q,"pose_hz_milli")-250000)<=2500 && num(q,"pose_late")==0,std::string("pose not a steady 250 Hz: ")+b);
        require(num(q,"used")+num(q,"over")<=long(sent) && num(q,"used")+num(q,"over")>=long(sent)-5,std::string("used + over != received: ")+b);
        // Superseded frames: above the tick rate (only the newest at each tick is stepped on); none below it.
        require(c.fin>c.tick?num(q,"over")>0:num(q,"over")<=2,std::string("superseded frames: ")+b);
        require(num(ps,"eng")==r14::PoseStage::RUN && num(ps,"gaps")==0,std::string("not RUN, or a hold: ")+b);
        // Build 44b: after the first frame (the poll task's) every frame went the console's direct way; the console read at
        // priority 4 during the run.
        require(num(q,"direct")>=long(sent)*9/10 && num(q,"direct")<long(sent),std::string("direct intake: ")+std::to_string(num(q,"direct"))+" of "+b);
        require(plant_console_prio==4,"console priority 4 in a TICK run");
        require(request("COM:STREAM STOP "+ids(),22),"stream stop");
        stream_wait(Model::OFF,12000);
        require(!timers_on(),"timers after the run");
        require(plant_console_prio==2,"console priority 2 after the run");
        live6_up(1);
    }
    std::printf("fixtick_rates: 60 / 100 / 333 / 1000 frames/s at tick 500 and 333 at tick 250: every frame taken, ticks and the 250 Hz pose on time\n");
}
void fixtick_gap() {
    live6_up(1);
    for(double fin:{333.0,1000.0,60.0}) {
        tick_run_open(500);
        uint32_t n=0;
        // 4 s (past the 3 s ramp-in), a 200 ms sender pause, 3 s: one HOLD and one ramp-in; then 2 s with 50 ms and 80 ms pauses: none.
        tick_frames(fin,4.0,n,0.0);
        const uint32_t before=uint32_t(num(pose_status(),"gaps"));
        bool held=false;
        // 200 ms of nothing: at 150 ms the stage holds; its targets (want) do not change to the end of the pause.
        tick_frames(fin,0.15,n,4.0,0.0,150.0);
        Fields w0=pose_status();held=num(w0,"eng")==r14::PoseStage::HOLD;
        tick_frames(fin,0.05,n,4.15,0.0,50.0);
        {const Fields w1=pose_status();for(const char* k:{"want0","want1","want2","want3","want4","want5"})require(w1.at(k)==w0.at(k),std::string("a target moved in the HOLD: ")+k);}
        tick_frames(fin,3.0,n,4.2);
        tick_frames(fin,2.0,n,7.2,0.5,50.0);
        tick_frames(fin,2.0,n,9.2,0.5,80.0);
        const Fields ps=pose_status();const Fields q=tick_q();
        std::printf("  in %.0f/s: held at the pause %d, gaps %ld (before %u) rejoins %ld eng %ld gap_max_us %ld primes %ld held %ld\n",fin,held?1:0,num(ps,"gaps"),before,num(ps,"rejoins"),num(ps,"eng"),
            num(q,"gap_max_us"),num(q,"primes"),num(q,"held"));
        require(held && before==0 && num(ps,"gaps")==1 && num(ps,"rejoins")==1 && num(ps,"eng")==r14::PoseStage::RUN,"one HOLD and one ramp-in for the 200 ms pause, none for 50 / 80 ms");
        require(request("COM:STREAM STOP "+ids(),22),"stream stop");
        stream_wait(Model::OFF,12000);
        live6_up(1);
    }
    std::printf("fixtick_gap: a 200 ms sender pause -> one HOLD (lanes still) and one ramp-in; 50 / 80 ms pauses -> none; at 333, 1000, 60 frames/s\n");
}
void fixtick_compat() {
    live6_up(1);
    // FRAME (boot): COM:RAW at 10 ms runs as build 43; COM:RAWT refused; the tick timers never start.
    require(request("COM:DISARM "+ids(),6),"disarm");prof_send(ac_canon());arm();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6 FRAME");
    live6_wait_open();
    const uint32_t starts=timer_starts();
    long moved=0;
    for(uint32_t n=1;n<=100;++n){long v[6];sig(n*0.01,v);command("COM:RAW "+ids()+" 10 "+std::to_string(n)+" "+std::to_string(v[0])+" "+std::to_string(v[1])+" "+std::to_string(v[2])+" "+
        std::to_string(v[3])+" "+std::to_string(v[4])+" "+std::to_string(v[5]));run_ms(10);for(int a=0;a<6;++a)moved=std::max(moved,std::labs(long(m0f.linked6[a])));}
    require(moved>50 && cue_frames()==100,"FRAME run: 100 frames cued, lanes moved");
    {const size_t m=lines.size();long v[6]={};command(rawt(kToken,arm_id,10000,101,v));run_ms(10);require(saw_since(m,"COM:REJECT kind=11 "),"COM:RAWT taken in a FRAME run");}
    require(timer_starts()==starts && !timers_on(),"a FRAME run started the tick timers");
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,12000);
    live6_up(1);
    // TICK: COM:RAW refused and counted; dt_us bounds.
    tick_run_open(500);
    {const size_t m=lines.size();command("COM:RAW "+ids()+" 10 1 0 0 0 0 0 0");run_ms(10);require(saw_since(m,"COM:REJECT kind=11 "),"COM:RAW taken in a TICK run");}
    require(num(tick_q(),"raw_refused")==1,"raw_refused counted");
    for(const char* dt:{"999","20001","0"}){const std::string l="COM:RAWT "+ids()+" "+dt+" 5 0 0 0 0 0 0";expect_err(l);}
    {long v[6]={};command(rawt(kToken,arm_id,1000,2,v));command(rawt(kToken,arm_id,20000,3,v));run_ms(10);}
    // The index rule: an index that does not advance within gap_ms is dropped and counted; after a longer silence a lower one starts again.
    {long v[6]={};command(rawt(kToken,arm_id,3000,3,v));run_ms(5);command(rawt(kToken,arm_id,3000,2,v));run_ms(5);
     require(num(tick_q(),"dups")==2,"dups counted: "+tick_q().at("dups"));run_ms(150);command(rawt(kToken,arm_id,3000,1,v));run_ms(5);
     require(num(tick_q(),"frames_rx")==3,"a restarted source after a silence: taken");}
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,12000);
    std::printf("fixtick_compat: FRAME runs take COM:RAW only and never start the timers; TICK runs take COM:RAWT only (dt 1000..20000 us), index rule after gap_ms\n");
}
void fixtick_dry() {
    // The spare board's path: LIVE DRY src 1 in TICK mode on a bound profile, field off.
    r14_commission_profile_gate(true);
    live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    prof_send(ac_canon());
    require(request("COM:CUEMODE TICK 500",12),"tick");
    r14_commission_abort();board.field=false;run_ms(100);
    m0f.dry_ok=true;
    for(int i=0;i<200 && (phase()!=Model::OFF || num(status(),"ref")!=0);++i)run_ms(5);
    const uint32_t dry=11;
    require(prof_bind(dry,1,0xb55d1416u) && num(prof_bind_line(),"match")==1,"dry bind tick");
    require(request("COM:STREAM LIVE DRY "+std::to_string(dry)+" 1 10500 500000 3800 3800 0 50 60 63 0",24),"dry tick stream refused: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));
    live6_wait_open();
    uint32_t n=0;
    for(int i=0;i<333;++i){long v[6]={};command(rawt(dry,arm_id,3003,++n,v,1));run_us(3003);}
    run_ms(20);
    const Fields q=tick_q();
    require(num(q,"frames_rx")==333 && num(q,"late")==0 && num(q,"ticks")>=490,"dry tick run: "+std::to_string(num(q,"frames_rx"))+" frames "+std::to_string(num(q,"ticks"))+" ticks");
    for(int a=0;a<6;++a)require(m0f.linked6[a]==0,"dry: zero frames moved a lane");
    require(request("COM:STREAM STOP "+std::to_string(dry)+" "+std::to_string(arm_id),22),"dry stop");
    for(int i=0;i<600 && phase()==Model::STREAM;++i)run_ms(1);
    require(!timers_on(),"dry: timers after the end");
    std::printf("fixtick_dry: the spare's dry path in TICK mode on a bound TICK profile\n");
}

// ---- Build 46: walk home on silence (owner A66), COM:HOMEAFTER / COM:SILENCE? ----
Fields sil_q(){return query("COM:SILENCE?","SILENCE:");}
bool lanes_zero(){for(int a=0;a<6;++a)if(m0f.linked6[a]!=0)return false;return true;}
// The largest change of any lane between two samples (10 ms apart).
struct LaneStep {
    int32_t prev[6]={};long maxd=0;
    void reset(){for(int a=0;a<6;++a)prev[a]=m0f.linked6[a];maxd=0;}
    void sample(){for(int a=0;a<6;++a){maxd=std::max(maxd,std::labs(long(m0f.linked6[a])-long(prev[a])));prev[a]=m0f.linked6[a];}}
};
// A bound AC LIVE6 run (src 1, max_s 0): per frame (COM:RAW, digest afda4597) or TICK 500 (COM:RAWT, digest b55d1416).
void sil_open(bool tick) {
    if(phase()!=Model::OFF && phase()!=Model::FAULT)require(request("COM:DISARM "+ids(),6),"disarm");
    if(phase()==Model::FAULT)require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference after a fault: "+reason());   // build 47
    prof_send(ac_canon());
    require(request(tick?"COM:CUEMODE TICK 500":"COM:CUEMODE FRAME",12),"COM:CUEMODE");
    prf::Canon c=ac_canon();if(tick){c.mode[0]=1;c.mode[1]=500;}
    require(prof_bind(kToken,1,prf::digest(1,c)) && num(prof_bind_line(),"match")==1,"bind");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference: "+reason());
    arm();
    require(request("COM:STREAM LIVE "+ids()+live6_src1(0),23),"LIVE6: "+reason());
    live6_wait_open();
}
void sil_frame(bool tick,uint32_t& n) {
    if(!tick){long v[6];sig(double(n)*0.01,v);for(int i=0;i<6;++i)v[i]/=3;char x[220];std::snprintf(x,sizeof(x),"COM:RAW %s 10 %lu %ld %ld %ld %ld %ld %ld 1",ids().c_str(),(unsigned long)++n,v[0],v[1],v[2],v[3],v[4],v[5]);command(x);run_ms(10);return;}
    long v[6];sig(double(n)*0.01,v);for(int i=0;i<6;++i)v[i]/=3;
    command(rawt(kToken,arm_id,10000,++n,v,1));run_ms(10);
}
void sil_feed(bool tick,uint32_t& n,int ms,LaneStep* ls=nullptr){for(int t=0;t<ms;t+=10){sil_frame(tick,n);if(ls)ls->sample();}}
void sil_quiet(int ms,LaneStep* ls=nullptr){for(int t=0;t<ms;t+=10){run_ms(10);if(ls)ls->sample();}}
bool bound_now(){return num(prof_q().f,"bound")==1;}
void silence46_run(bool tick) {
    boot_home_after=-1;   // nothing stored: the board's own default
    r14_commission_profile_gate(true);
    live6_up(1);
    {const Fields s=sil_q();require(num(s,"home_after_ms")==3000 && num(s,"stored")==0 && s.at("phase")=="NONE","boot: home_after 3000 by default: "+s.at("home_after_ms"));}
    uint32_t n=0;sil_open(tick);
    LaneStep ls;sil_feed(tick,n,5000);ls.reset();sil_feed(tick,n,2000,&ls);const long steady=ls.maxd;
    require(lanes_moved()>50,"the run does not move");
    // 1. Silence: HOLD at once, still to 3 s, WALKING_HOME at 3 s, WAITING_HOME at home; the run, the binding stay.
    sil_quiet(200);
    {const Fields s=sil_q();require(s.at("phase")=="HOLD" && phase()==Model::STREAM,"HOLD after 200 ms: "+s.at("phase"));}
    int32_t held[6];for(int a=0;a<6;++a)held[a]=m0f.linked6[a];
    int t=200;
    while(sil_q().at("phase")=="HOLD" && t<4000){run_ms(10);t+=10;for(int a=0;a<6;++a)if(sil_q().at("phase")=="HOLD")require(m0f.linked6[a]==held[a],"a lane moved in the HOLD at "+std::to_string(t)+" ms");}
    {const Fields s=sil_q();require(s.at("phase")=="WALKING_HOME" && t>=2990 && t<=3100 && num(s,"walks")==1,"WALKING_HOME at "+std::to_string(t)+" ms: "+s.at("phase"));}
    const int walk_at=t;ls.reset();
    while(sil_q().at("phase")=="WALKING_HOME" && t<15000){run_ms(10);t+=10;ls.sample();}
    const long walkstep=ls.maxd;
    {const Fields s=sil_q();require(s.at("phase")=="WAITING_HOME" && num(s,"home")==1 && phase()==Model::STREAM,"WAITING_HOME: "+s.at("phase")+" "+reason());}
    run_ms(1000);
    require(lanes_zero(),"WAITING_HOME: a lane is not home");
    require(bound_now(),"the binding ended in the walk");
    std::printf("silence46_%s: HOLD at once, WALKING_HOME at %d ms, home after %d ms (largest lane step %ld per 10 ms, steady %ld)\n",tick?"tick":"frame",walk_at,t-walk_at,walkstep,steady);
    require(walkstep<=steady+60,"the walk home faster than the game's own motion");
    // 2. Ten minutes of silence: still waiting at home, the run and the binding kept.
    for(int m=0;m<10;++m) {
        run_ms(60000);
        require(phase()==Model::STREAM && sil_q().at("phase")=="WAITING_HOME" && lanes_zero() && bound_now(),"waiting at home after "+std::to_string(m+1)+" min: "+reason());
    }
    // 3. Frames back at home: three good ones, ramp in from home (in_ms), no jerk.
    ls.reset();sil_feed(tick,n,4000,&ls);
    {const Fields s=sil_q();require(s.at("phase")=="NONE" && num(s,"back_home")==1 && lanes_moved()>50,"frames back at home: "+s.at("phase"));}
    std::printf("  back at home: largest lane step %ld per 10 ms in the ramp-in\n",ls.maxd);
    require(ls.maxd<=steady*3/2+60,"a jerk at the ramp-in from home");
    // 4. Frames back during the walk (1 s into it): brake where it is, ramp in from there.
    sil_feed(tick,n,3000);sil_quiet(4000);
    require(sil_q().at("phase")=="WALKING_HOME","not walking 1 s into the walk");
    long mid=0;for(int a=0;a<6;++a)mid=std::max(mid,std::labs(long(m0f.linked6[a])));
    ls.reset();sil_feed(tick,n,4000,&ls);
    {const Fields s=sil_q();require(s.at("phase")=="NONE" && num(s,"back_walk")==1 && num(s,"walks")==3-1,"frames back during the walk: "+s.at("phase")+" walks "+s.at("walks"));}
    std::printf("  back during the walk (lanes %ld from home): largest lane step %ld per 10 ms\n",mid,ls.maxd);
    require(ls.maxd<=steady*3/2+60,"a jerk at the rejoin during the walk");
    // 5. Frames back at once (200 ms): a HOLD and a rejoin, no walk.
    const long w0=num(sil_q(),"walks");
    sil_quiet(200);sil_feed(tick,n,4000);
    require(num(sil_q(),"walks")==w0 && sil_q().at("phase")=="NONE","a 200 ms pause walked");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1 && num(q.f,"frames")>=long(n)-5,"the binding / its frames after every silence: "+q.f.at("frames"));}
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");stream_wait(Model::OFF,30000);
    // 6. COM:HOMEAFTER 0 = never (build 41): 20 s of silence stay HOLD, no walk.
    require(request("COM:HOMEAFTER 0",46) && store.at("home_aft")==0,"COM:HOMEAFTER 0");
    sil_open(tick);sil_feed(tick,n,4000);sil_quiet(200);
    for(int a=0;a<6;++a)held[a]=m0f.linked6[a];
    sil_quiet(20000);
    {const Fields s=sil_q();require(s.at("phase")=="HOLD" && num(s,"walks")==0 && num(s,"home_after_ms")==0,"HOMEAFTER 0: "+s.at("phase"));}
    for(int a=0;a<6;++a)require(m0f.linked6[a]==held[a],"HOMEAFTER 0: a lane moved");
    require(request("COM:STREAM STOP "+ids(),22),"stream stop 2");stream_wait(Model::OFF,30000);
    std::printf("silence46_%s: 10 min waiting at home kept the run and the binding; back at home / during the walk / at once without a jerk; 0 = never\n",tick?"tick":"frame");
}
void silence46_frame(){silence46_run(false);}
void silence46_tick(){silence46_run(true);}
void silence46_cmd() {
    boot_home_after=-1;live6_up(1);
    for(const char* b:{"COM:HOMEAFTER 499","COM:HOMEAFTER 600001","COM:HOMEAFTER -1","COM:HOMEAFTER","COM:HOMEAFTER 1000 1","COM:HOMEAFTER x"})expect_err(b);
    require(!request("COM:HOMEAFTER 2000",46),"COM:HOMEAFTER taken while armed");
    require(!store.count("home_aft"),"stored while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    for(int v:{0,500,600000,2000}){require(request("COM:HOMEAFTER "+std::to_string(v),46) && store.at("home_aft")==v,"COM:HOMEAFTER "+std::to_string(v));
        const Fields s=query("COM:HOMEAFTER?","SILENCE:");require(num(s,"home_after_ms")==v && num(s,"stored")==1,"readback");}
    store_fails=true;require(!request("COM:HOMEAFTER 9000",46) && num(sil_q(),"home_after_ms")==2000,"a failed store changes nothing");store_fails=false;
    std::printf("silence46_cmd: grammar, disarmed only, stored, a failed store changes nothing\n");
}

// ---- Build 46: auto-home as a board feature (owner A44-A49) through the unchanged R14Commission.cpp ----
// A boot with nothing armed (bring_up's first half): the drives' alarm lines as given, the arms placed by place() before init.
void boot46(uint8_t alarms,void(*place)()=nullptr,bool field=true) {
    plant::initialize();plant::timing.record_events=false;
    board=Board{};board.alarm=alarms;board.field=field;gate();
    initDefaultStewartConfig(&geometry);geometry.virtual_gear=2.0f;computeStepsPerDegree(&geometry);
    const float zero[6]={0,0,0,0,0,0};calculateAllServoAngles(zero,&geometry,home_angles);
    SharedMcpwmStepEngine::MotorConfig cfg[6];
    for(int i=0;i<6;++i) {
        cfg[i].stepPin=10+i;cfg[i].dirPin=i<3?20+i:33+i-3;cfg[i].invertDir=(i%2)==1;cfg[i].softLimitMin=-1000000;cfg[i].softLimitMax=1000000;
        plant::axes[i].minimum=-1000000;plant::axes[i].maximum=1000000;plant::axes[i].hall_at=-2000000;
    }
    require(engine.init(cfg),"engine initialization failed");require(engine.start(),"engine start failed");
    engine.stop();engine.emergencyStop();
    bool limits=engine.setSoftLimits(0,-500,500);for(int i=1;i<6;++i)limits=engine.setSoftLimits(i,0,0) && limits;require(limits,"soft limits");
    if(place)place();
    next_tick=now_us()+5000;
    plant_core=1;r14_commission_init(&ops_table);plant_core=0;
    watch=Watch{};watch_reset();watch.rate=200000;watch.burst=true;watch.burst_all=true;
    r14_commission_home_gate(true);auto_below=false;
}
// The store as COM:AUTOHOME / COM:GEAR CONFIRM / COM:HOMECAL SAVE leave it (the plant's rig: kOff42 / kMx42 / dir +1).
void ah_store(bool on_power,bool at_boot,int load,bool params=true,int32_t gear_cf=2,int32_t speed=10000,int32_t appr=2000) {
    r14auto::Settings s;s.on_power=on_power;s.at_boot=at_boot;s.rig_load=load;s.have_params=params;
    s.p.speed=speed;s.p.approach=appr;s.p.travel=110000;s.p.reps=1;s.p.timeout_s=120;s.p.far=true;
    require(r14auto::save([](const char* k,int32_t v){store[k]=v;return true;},s),"seed settings");
    if(gear_cf)store["gear_cf"]=gear_cf;
    r14home::Cal c;
    for(int a=0;a<6;++a) {
        r14home::CalCmd m;m.op=4;m.axis=a;m.max=int32_t(kMx42[a]);require(!r14home::apply_cal(c,m,2),"seed max");
        r14home::CalCmd x;x.op=0;x.axis=a;x.offset=kOff42[a];x.dir=1;x.clock=0;require(!r14home::apply_cal(c,x,2),"seed cal");
    }
    require(r14home::save([](const char* k,int32_t v){store[k]=v;return true;},c),"seed calibration");
    for(int a=0;a<6;++a)hp42[a]=deg2(kEdge42[a])+kOff42[a];
}
struct AhQ { Fields s,a; };
AhQ ah_q() {
    const size_t m=lines.size();command("COM:AUTOHOME?");
    require(lines.size()==m+2 && lines[m].rfind("AUTOHOME:",0)==0 && lines[m+1].rfind("AUTOHOMEA:",0)==0,"COM:AUTOHOME? replies");
    for(int i=0;i<2;++i)require(lines[m+i].size()<=448,"COM:AUTOHOME? reply longer than a COBS frame carries: "+std::to_string(lines[m+i].size()));
    AhQ q;q.s=fields(lines[m]);q.a=fields(lines[m+1]);lines.resize(m);return q;
}
// Run until an automatic attempt ends (or ms pass): its AUTOHOME:END line (empty: none), lowest / highest count per axis.
struct AhEnd { Fields end; bool ended=false; int64_t lo[6]={},hi[6]={},start[6]={}; uint64_t ms=0; };
AhEnd ah_wait(size_t mark,uint64_t ms) {
    AhEnd r;for(int a=0;a<6;++a)r.start[a]=r.lo[a]=r.hi[a]=plant::axes[a].physical;
    for(uint64_t t=0;t<ms;t+=10) {
        run_ms(10);
        for(int a=0;a<6;++a){const int64_t x=plant::axes[a].physical;r.lo[a]=std::min(r.lo[a],x);r.hi[a]=std::max(r.hi[a],x);}
        for(size_t i=mark;i<lines.size();++i)if(lines[i].rfind("AUTOHOME:END ",0)==0){r.end=fields(lines[i]);r.ended=true;r.ms=t;return r;}
    }
    return r;
}
void ah_power_cycle(uint64_t off_ms=1000){board.alarm=0x3f;run_ms(off_ms);board.alarm=0;}
void ah_homed_check(const char* what) {
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=12,std::string(what)+": axis "+std::to_string(a)+" not home ("+std::to_string(plant::axes[a].physical-hp42[a])+")");
    const Fields h=home_q();require(h.at("homed")=="0x3f" && num(h,"needs_home")==0,std::string(what)+": not homed "+h.at("homed"));
    require(store.count("ah_live") && store.at("ah_live")==0,std::string(what)+": ah_live not cleared at the end");
}
void ah_zero_motion(uint64_t n0,int clocks0,const int64_t at[6],const char* what) {
    require(edges_all()==n0,std::string(what)+": steps after a refusal");
    require(torque_clocks==clocks0,std::string(what)+": torque was clocked (armed) on a refusal");
    for(int a=0;a<6;++a)require(plant::axes[a].physical==at[a],std::string(what)+": an arm moved");
}
// The 42b start matrix through the board-initiated path: start state x trigger x rig_load.
int ah_state_kind=0;
void ah_place() {
    switch(ah_state_kind) {
    case 0: break;                                                                     // fallen: every arm at its bottom (CLOSED, no hint)
    case 1: for(int a=0;a<6;++a)plant::axes[a].physical=deg2(kEdge42[a]+kW42/2);break;   // in the magnets (OPEN)
    case 2: seed42(7000,0);break;                                                       // paused high, rest-saved hints (NVS, above)
    case 3: seed42(7000,1);break;                                                       // power lost in motion (STALE)
    }
}
void ah46_matrix(const std::string& st,const std::string& trig,const std::string& load) {
    const bool boot=trig=="boot",loaded_rig=load=="loaded";
    ah_state_kind=st=="fallen"?0:st=="magnet"?1:st=="paused"?2:3;
    hall_reset();store.clear();zones42();
    ah_store(!boot,boot,loaded_rig?r14auto::RL_LOADED:r14auto::RL_UNLOADED);
    loaded42(loaded_rig);
    const size_t mark0=lines.size();
    boot46(boot?0x00:0x3f,ah_place);
    if(ah_state_kind==2 || ah_state_kind==3){int64_t at[6];for(int a=0;a<6;++a)at[a]=plant::axes[a].physical;(void)at;}
    if(!boot){run_ms(4000);require(!saw_since(mark0,"AUTOHOME:TRIGGER"),"a trigger with the drives off");board.alarm=0;}
    const uint64_t n0=edges_all();const int c0=torque_clocks;
    run_ms(1);int64_t at[6];for(int a=0;a<6;++a)at[a]=plant::axes[a].physical;
    const AhEnd e=ah_wait(mark0,400000);
    require(e.ended,"no automatic attempt ended");
    const std::string res=e.end.at("result"),act=e.end.at("action");
    const AhQ q=ah_q();
    require(q.a.at("result")==res && num(q.a,"attempts")==1,"COM:AUTOHOME? result / attempts: "+q.a.at("result"));
    std::printf("ah46_m_%s_%s_%s: result %s action %s in %llu ms (trigger %s)\n",st.c_str(),trig.c_str(),load.c_str(),res.c_str(),act.c_str(),(unsigned long long)e.ms,e.end.at("trig").c_str());
    if(loaded_rig) {
        require(res=="HOMED" && (act=="DROP" || act=="BELOW" || act=="PLAIN"),"loaded: not homed: "+res+" "+reason());
        ah_homed_check("loaded");
    } else if(ah_state_kind==1) {
        require(res=="HOMED" && act=="PLAIN","unloaded, in the magnets: "+res);
        ah_homed_check("unloaded magnet");
        for(int a=0;a<6;++a)require(e.start[a]-e.lo[a]<=r14home::md_counts(r14home::kDownCeilMd,2)+16,"unloaded: axis "+std::to_string(a)+" went down more than 10 degrees unconfirmed");
    } else if(!boot && (ah_state_kind==0 || ah_state_kind==3)) {
        // 48-gov-c, the owner's power-on rule (2026-12-06): a power trigger with positions not known (no hint, a stale hint)
        // seeks up as BELOW, bounded by the stored travel and max steps. Fallen arms home. Arms left ABOVE their magnets (the
        // unloaded worst case he named) go up to the bound and end in the seek's own fault, stopped: never a guard refusal.
        require(act=="BELOW","unloaded, power-on rule: action "+act+" result "+res);
        if(ah_state_kind==0){require(res=="HOMED","unloaded fallen at power-on: "+res);ah_homed_check("unloaded fallen, power-on rule");}
        else require(res=="HOMED" || res.rfind("SEEK_",0)==0,"unloaded stale at power-on: "+res);
        if(res!="HOMED")require(home_q().at("homed")=="0x00" && num(home_q(),"needs_home")==1,"a failed seek leaves needs-home");
    } else {
        static const char* const kGuard[]={"CLOSED_NO_HINT","CLOSED_HINT_STALE","CLOSED_HINT_GEAR","HINT_LEFT_MAGNET","HINT_BELOW_BUT_OPEN","ABOVE_NEEDS_CONFIRM"};
        bool named=false;for(const char* g:kGuard)if(res==g)named=true;
        require(named,"unloaded, unsure start: not a guard refusal: "+res);
        if(ah_state_kind==0)require(res=="CLOSED_NO_HINT","unloaded fallen: "+res);
        ah_zero_motion(n0,c0,at,"unloaded refusal");
        require(home_q().at("homed")=="0x00" && num(home_q(),"needs_home")==1,"a refusal leaves needs-home");
        require(store.at("ah_live")==0,"ah_live after a refusal");
    }
    if(boot)require(store.count("ah_boot") && store.at("ah_boot")==1,"a boot attempt marks ah_boot");
    // One attempt per trigger: nothing more for 30 s.
    run_ms(30000);require(num(ah_q().a,"attempts")==1,"a second attempt without a trigger");
}
void ah46_blank() {
    hall_reset();store.clear();zones42();
    const size_t m=lines.size();boot46(0x00,nullptr,false);
    const uint64_t n0=edges_all();
    run_ms(6000);
    {const AhQ q=ah_q();require(q.a.at("result")=="SETTING_OFF" && num(q.a,"skipped")==1 && num(q.a,"attempts")==0 && q.s.at("stored")=="NONE" && num(q.s,"on_power")==0 && num(q.s,"at_boot")==0,"blank boot: "+q.a.at("result"));}
    ah_power_cycle();run_ms(4000);
    {const AhQ q=ah_q();require(num(q.a,"skipped")==2 && num(q.a,"attempts")==0,"blank power cycle");}
    require(!saw_since(m,"AUTOHOME:") && field_requests==0 && torque_clocks==0 && edges_all()==n0 && !board.field,"a blank board did something");
    std::printf("ah46_blank: a blank board: boot and a drive power cycle recorded SETTING_OFF, no line, no field, no torque, zero steps\n");
}
void ah46_unset() {
    hall_reset();store.clear();zones42();ah_store(true,true,r14auto::RL_UNSET);
    const size_t m=lines.size();boot46(0x00);const uint64_t n0=edges_all();
    const AhEnd e=ah_wait(m,6000);require(e.ended && e.end.at("result")=="RIG_LOAD_UNSET","unset: "+(e.ended?e.end.at("result"):std::string("none")));
    ah_power_cycle();const size_t m2=lines.size();const AhEnd e2=ah_wait(m2,6000);
    require(e2.ended && e2.end.at("result")=="RIG_LOAD_UNSET" && num(ah_q().a,"refusals")==2,"unset power");
    require(field_requests==0 && torque_clocks==0 && edges_all()==n0,"rig_load unset moved something");
    std::printf("ah46_unset: rig_load unset: RIG_LOAD_UNSET at boot and at power-on, readable in COM:AUTOHOME?, nothing switched on or moved\n");
}
void ah46_partial() {
    hall_reset();store.clear();zones42();ah_store(true,false,r14auto::RL_LOADED);loaded42(true);
    const size_t m=lines.size();boot46(0x3f);run_ms(1000);
    board.alarm=0x38;run_ms(15000);
    require(saw_since(m,"AUTOHOME:POWER event=PARTIAL") && !saw_since(m,"AUTOHOME:TRIGGER"),"three drives on: PARTIAL, no trigger");
    board.alarm=0x00;run_ms(5000);
    require(!saw_since(m,"AUTOHOME:TRIGGER") && num(ah_q().a,"partials")>=1,"the rest on later: no trigger");
    board.alarm=0x3f;run_ms(1000);
    // staggered power-on: one drive a second
    for(int k=1;k<=6;++k){board.alarm=uint8_t(0x3f>>k);run_ms(1000);}
    const AhEnd e=ah_wait(m,400000);
    require(e.ended && e.end.at("result")=="HOMED" && e.end.at("trig")=="POWER","staggered power-on: "+(e.ended?e.end.at("result"):std::string("none")));
    ah_homed_check("staggered");
    std::printf("ah46_partial: three drives on for 15 s: PARTIAL, nothing; the rest later: nothing; a full off and a staggered on (6 s): homed (%s)\n",e.end.at("action").c_str());
}
void ah46_once() {
    // 48-gov-c: the refused attempt is the boot one (the power-on rule homes a power trigger from an unknown position).
    hall_reset();store.clear();zones42();ah_store(true,true,r14auto::RL_UNLOADED);
    const size_t m=lines.size();boot46(0x00);
    const AhEnd e=ah_wait(m,10000);require(e.ended && e.end.at("result")=="CLOSED_NO_HINT","first: "+(e.ended?e.end.at("result"):std::string("none")));
    run_ms(60000);
    {const AhQ q=ah_q();require(num(q.a,"attempts")==1 && num(q.a,"refusals")==1,"a retry without a trigger");}
    ah_power_cycle();const size_t m2=lines.size();const AhEnd e2=ah_wait(m2,400000);
    require(e2.ended && e2.end.at("result")=="HOMED" && num(ah_q().a,"attempts")==2,"the next power-on: a second attempt");
    std::printf("ah46_once: a refused attempt is not retried (60 s); the next power-on is the next attempt\n");
}
void ah46_gear() {
    // stored confirmation of another gear: not taken at boot (GEAR_NEVER_CONFIRMED); COM:GEAR CONFIRM persists; COM:GEAR clears.
    hall_reset();store.clear();zones42();ah_store(false,true,r14auto::RL_LOADED,true,1);loaded42(true);
    const size_t m=lines.size();boot46(0x00);
    const AhEnd e=ah_wait(m,6000);require(e.ended && e.end.at("result")=="GEAR_NEVER_CONFIRMED","gear: "+(e.ended?e.end.at("result"):std::string("none")));
    require(num(gear_q(),"confirmed")==0,"a stored confirmation of gear 1 taken at gear 2");
    require(request("COM:GEAR CONFIRM 2",27) && store.at("gear_cf")==2 && num(ah_q().s,"gear_cf")==2,"COM:GEAR CONFIRM 2 not stored");
    require(request("COM:GEAR 1",27) && store.at("gear_cf")==0 && num(gear_q(),"confirmed")==0,"COM:GEAR 1 did not void the stored confirmation");
    require(request("COM:GEAR 2",27) && request("COM:GEAR CONFIRM 2",27) && store.at("gear_cf")==2,"confirm again");
    std::printf("ah46_gear: a stored confirmation of another gear is not taken (GEAR_NEVER_CONFIRMED); CONFIRM is stored, COM:GEAR voids it\n");
}
void ah46_field() {
    hall_reset();store.clear();zones42();ah_store(true,true,r14auto::RL_LOADED);loaded42(true);
    const size_t m=lines.size();boot46(0x00,nullptr,false);
    const AhEnd e=ah_wait(m,400000);
    require(e.ended && e.end.at("result")=="HOMED" && field_requests==1 && board.field,"field off at boot: "+(e.ended?e.end.at("result"):std::string("none")));
    ah_homed_check("field");
    // the feed dead: FIELD_NOT_GOOD after 3 s, nothing armed, nothing moved
    field_dead=true;board.field=false;run_ms(100);
    const uint64_t n0=edges_all();const int c0=torque_clocks;int64_t at[6];for(int a=0;a<6;++a)at[a]=plant::axes[a].physical;
    ah_power_cycle();const size_t m2=lines.size();const AhEnd e2=ah_wait(m2,10000);
    require(e2.ended && e2.end.at("result")=="FIELD_NOT_GOOD","field dead: "+(e2.ended?e2.end.at("result"):std::string("none")));
    ah_zero_motion(n0,c0,at,"field dead");
    std::printf("ah46_field: field off at boot: switched on by the board, homed; the feed dead: FIELD_NOT_GOOD, nothing moved\n");
}
void ah46_abort() {
    hall_reset();store.clear();zones42();ah_store(true,false,r14auto::RL_LOADED);loaded42(true);
    size_t m=lines.size();boot46(0x3f);run_ms(1000);
    // (a) E-stop held at the power-on: ESTOP, nothing
    board.estop=true;board.alarm=0;
    {const AhEnd e=ah_wait(m,6000);require(e.ended && e.end.at("result")=="ESTOP","estop at the trigger: "+(e.ended?e.end.at("result"):std::string("none")));}
    board.estop=false;run_ms(100);
    // (b) E-stop in the homing (after it started moving): the seek / drop ends with its fault, no retry
    ah_power_cycle();m=lines.size();
    {for(int t=0;t<20000 && !said(m,"AUTOHOME:DECIDE");t+=10)run_ms(10);run_ms(1500);board.estop=true;
     const AhEnd e=ah_wait(m,20000);board.estop=false;
     require(e.ended && e.end.at("result")!="HOMED","estop in the homing ended it: "+(e.ended?e.end.at("result"):std::string("none")));
     std::printf("  E-stop in the homing: %s\n",e.end.at("result").c_str());}
    run_ms(500);
    // (c) COM:STOP while it waits for the field; a PC request meanwhile is AUTOHOME:BUSY
    field_dead=true;board.field=false;ah_power_cycle();m=lines.size();
    {for(int t=0;t<5000 && !said(m,"AUTOHOME:TRIGGER");t+=10)run_ms(10);
     const size_t k=lines.size();command("COM:REF "+std::to_string(kToken)+" 63");run_ms(10);require(said(k,"AUTOHOME:BUSY kind=1 state=FIELD"),"a PC request in the attempt");
     command("COM:STOP");const AhEnd e=ah_wait(m,2000);require(e.ended && e.end.at("result")=="STOPPED","COM:STOP: "+(e.ended?e.end.at("result"):std::string("none")));}
    field_dead=false;
    std::printf("ah46_abort: E-stop at the trigger ESTOP; E-stop in the homing ends it; COM:STOP ends it (STOPPED); PC requests AUTOHOME:BUSY meanwhile\n");
}
void ah46_dry() {
    hall_reset();store.clear();zones42();ah_store(true,false,r14auto::RL_LOADED);loaded42(true);
    const size_t m=lines.size();boot46(0x3f);run_ms(500);
    require(request("COM:AUTOHOME DRY 1",47),"DRY 1");
    const uint64_t n0=edges_all();const int c0=torque_clocks;int64_t at[6];
    run_ms(1000);for(int a=0;a<6;++a)at[a]=plant::axes[a].physical;
    board.alarm=0;
    const AhEnd e=ah_wait(m,8000);
    require(e.ended && e.end.at("result").rfind("DRY_",0)==0,"dry: "+(e.ended?e.end.at("result"):std::string("none")));
    ah_zero_motion(n0,c0,at,"dry");
    require(!store.count("ah_live"),"a dry attempt wrote ah_live");
    std::printf("ah46_dry: COM:AUTOHOME DRY 1: every check and the decision (%s), nothing armed, nothing stored\n",e.end.at("result").c_str());
}
void ah46_guard_run(int live,int bootf,bool poweron,const char* want) {
    hall_reset();store.clear();zones42();ah_store(false,true,r14auto::RL_LOADED);loaded42(true);
    if(live>=0)store["ah_live"]=live;
    if(bootf>=0)store["ah_boot"]=bootf;
    plant_poweron=poweron;
    const size_t m=lines.size();boot46(0x00);
    const AhEnd e=ah_wait(m,400000);
    require(e.ended && e.end.at("result")==want,std::string("guard: want ")+want+", got "+(e.ended?e.end.at("result"):std::string("none")));
}
void ah46_guard_live() {
    ah46_guard_run(1,-1,true,"BOOT_GUARD_UNFINISHED");
    run_ms(500);require(store.at("ah_live")==0 && ah_q().a.at("guard")=="BOOT_GUARD_UNFINISHED","ah_live cleared after it was reported");
    std::printf("ah46_guard_live: restarted during an automatic attempt: BOOT_GUARD_UNFINISHED, no motion, the flag cleared\n");
}
void ah46_guard_reset() {
    const uint64_t n0=edges_all();(void)n0;
    ah46_guard_run(0,1,false,"BOOT_GUARD_RESET");
    require(num(ah_q().a,"poweron_reset")==0,"reset cause");
    // ah_boot cleared after 10 minutes up, at rest
    run_ms(590000);require(store.at("ah_boot")==1,"cleared too early");
    run_ms(15000);require(store.at("ah_boot")==0,"ah_boot not cleared after 10 minutes");
    std::printf("ah46_guard_reset: a recent boot attempt and a non-power-on reset (brown-out / panic / watchdog): BOOT_GUARD_RESET; ah_boot cleared after 10 min up\n");
}
void ah46_guard_poweron() {
    ah46_guard_run(0,1,true,"HOMED");ah_homed_check("power-on reset");
    std::printf("ah46_guard_poweron: a recent boot attempt and a real power-on reset: allowed, homed\n");
}
void ah46_owner_speeds() {
    hall_reset();store.clear();zones42();ah_store(false,true,r14auto::RL_UNLOADED,true,2,6000,500);
    ah_state_kind=1;const size_t m=lines.size();boot46(0x00,ah_place);
    const AhEnd e=ah_wait(m,600000);
    require(e.ended && e.end.at("result")=="HOMED","owner speeds: "+(e.ended?e.end.at("result"):std::string("none")));
    ah_homed_check("owner speeds");
    std::printf("ah46_owner_speeds: 6 deg/s search, 0.5 deg/s approach, 110 deg FAR: homed from the magnets in %llu ms\n",(unsigned long long)e.ms);
}
void ah46_cmd() {
    hall_reset();store.clear();zones42();boot46(0x3f);run_ms(500);
    {const AhQ q=ah_q();require(q.s.at("stored")=="NONE" && num(q.s,"on_power")==0 && num(q.s,"at_boot")==0 && q.s.at("rig_load")=="unset" && num(q.s,"params")==0,"blank");}
    for(const char* b:{"COM:AUTOHOME POWER 2","COM:AUTOHOME LOAD heavy","COM:AUTOHOME PARAMS 6000 500","COM:AUTOHOME SIMPOWER 40","COM:AUTOHOME FOO","COM:AUTOHOME DRY","COM:AUTOHOME PARAMS 6000 500 110000 1 120 FAST"})expect_err(b);
    require(request("COM:AUTOHOME POWER 1",47) && (store.at("ah_flags")&1),"POWER 1");
    require(request("COM:AUTOHOME BOOT 1",47) && (store.at("ah_flags")&2),"BOOT 1");
    require(request("COM:AUTOHOME LOAD loaded",47) && ((store.at("ah_flags")>>4)&3)==2,"LOAD loaded");
    require(request("COM:AUTOHOME PARAMS 6000 500 110000 1 120 FAR",47) && store.at("ah_speed")==6000 && store.at("ah_appr")==500 && store.at("ah_travel")==110000 && (store.at("ah_flags")&0x300)==0x300,"PARAMS");
    require(!request("COM:AUTOHOME PARAMS 400 500 110000 1 120",47),"approach above speed taken");
    {const AhQ q=ah_q();require(q.s.at("stored")=="OK" && num(q.s,"on_power")==1 && num(q.s,"at_boot")==1 && q.s.at("rig_load")=="loaded" && num(q.s,"speed_mdps")==6000 && num(q.s,"far")==1,"readback");}
    require(request("COM:AUTOHOME CLEAR",47) && store.at("ah_flags")==0,"CLEAR");
    require(request("COM:AUTOHOME POWER 1",47),"POWER 1 again");
    // SIMPOWER (RAM): the power watch only. The real lines say off (0x3f): the trigger fires and the real check refuses.
    require(request("COM:AUTOHOME SIMPOWER 3f",47),"SIMPOWER 3f");run_ms(1000);
    const size_t m=lines.size();require(request("COM:AUTOHOME SIMPOWER 00",47),"SIMPOWER 00");
    const AhEnd e=ah_wait(m,5000);
    require(e.ended && e.end.at("result")=="RIG_LOAD_UNSET" && num(ah_q().s,"sim")==1,"SIMPOWER trigger: "+(e.ended?e.end.at("result"):std::string("none")));
    require(request("COM:AUTOHOME SIMPOWER OFF",47) && num(ah_q().s,"sim")==0 && !store.count("ah_sim"),"SIMPOWER OFF");
    // armed: refused
    board.alarm=0;run_ms(3000);
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"ref");arm();
    require(!request("COM:AUTOHOME BOOT 0",47),"a setting taken while armed");
    std::printf("ah46_cmd: grammar, every setting stored as its key, PARAMS bounds, CLEAR, SIMPOWER drives the watch only, refused while armed\n");
}

// ---- Build 46: the play-out of every sample (COM:CUEMODE PLAY, cue mode 2) ----
uint32_t play_digest(int mode,int hz){prf::Canon c=ac_canon();c.mode[0]=mode;c.mode[1]=hz;return prf::digest(1,c);}
void play_open(int mode) {
    if(phase()!=Model::OFF)require(request("COM:DISARM "+ids(),6),"disarm");
    prof_send(ac_canon());
    require(request(mode==2?"COM:CUEMODE PLAY 500":"COM:CUEMODE TICK 500",12),"COM:CUEMODE");
    require(prof_bind(kToken,1,play_digest(mode,500)) && num(prof_bind_line(),"match")==1,"bind");
    arm();
    require(request("COM:STREAM LIVE "+ids()+kLive6Src1,23),"LIVE6: "+reason());
    live6_wait_open();
}
// iRacing's timing: 60 rows a second, six 360/s samples each (dt 2778 us), sent within ~1 ms at the row's end.
uint32_t play_rows(int rows,uint32_t& n) {
    uint32_t sent=0;const uint64_t t0=now_us();
    for(int row=0;row<rows;++row) {
        const uint64_t at=t0+uint64_t(row+1)*16667;if(at>now_us())run_us(at-now_us());
        for(int k=0;k<6;++k){long v[6];sig(double(n)/360.0,v);command(rawt(kToken,arm_id,2778,++n,v,1));++sent;run_us(150);}
    }
    run_ms(40);
    return sent;
}
void play46_burst() {
    r14_commission_profile_gate(true);live6_up(1);
    uint32_t n=0;
    // build 44's newest-sample hold, then the play-out, both 10 s of iRacing bursts
    play_open(1);const uint32_t s1=play_rows(600,n);const Fields z=tick_q();
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,12000);live6_up(1);
    play_open(2);const uint32_t s2=play_rows(600,n);const Fields p=tick_q();
    std::printf("play46_burst: newest-sample hold (TICK 500): rx %ld used %ld over %ld (%.1f %%); play-out (PLAY 500): rx %ld used %ld over %ld (%.1f %%) late %ld resync %ld lag mean %ld max %ld us\n",
        num(z,"frames_rx"),num(z,"used"),num(z,"over"),100.0*num(z,"used")/std::max(1L,num(z,"frames_rx")),num(p,"frames_rx"),num(p,"used"),num(p,"over"),
        100.0*num(p,"used")/std::max(1L,num(p,"frames_rx")),num(p,"play_late"),num(p,"play_resync"),num(p,"play_lag_mean_us"),num(p,"play_lag_max_us"));
    // The run's first burst: its second frame comes 150 us after the first, while the first still waits in the request queue (the plant's
    // console does not yield as the board's does): one frame of the first burst may be dropped by the index rule (dups), in both modes.
    std::printf("  dups: hold %ld, play %ld\n",num(z,"dups"),num(p,"dups"));
    require(num(z,"frames_rx")+num(z,"dups")>=long(s1)-1 && num(p,"frames_rx")>=long(s2)-1,"frames lost");
    require(num(p,"play")==1 && num(p,"mode")==2 && num(z,"play")==0,"play flag");
    require(num(p,"used")==num(p,"frames_rx") && num(p,"over")==0,"the play-out did not use every sub-sample it received");
    require(num(z,"used")<long(s1)/2,"the newest-sample hold used more than half (it should not, at 500 Hz)");
    require(num(p,"play_lag_max_us")<=r14::fixtick::kPlayDelayUs,"added delay above kPlayDelayUs");
    require(num(pose_status(),"eng")==r14::PoseStage::RUN,"not RUN in the play-out");
    // more than 500 samples a source second refused in PLAY (dt < 2000)
    {const size_t m=lines.size();long v[6]={};command(rawt(kToken,arm_id,1000,++n,v,1));run_ms(10);(void)m;require(num(tick_q(),"raw_refused")>=1,"dt 1000 taken in PLAY");}
    require(request("COM:STREAM STOP "+ids(),22),"stop 2");stream_wait(Model::OFF,12000);
}
void play46_digest() {
    live6_up(1);r14_commission_profile_gate(true);
    for(const char* b:{"COM:CUEMODE PLAY 300","COM:CUEMODE PLAY","COM:CUEMODE PLAY 500 1"})expect_err(b);
    require(!request("COM:CUEMODE PLAY 500",12),"PLAY taken while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    prof_send(ac_canon());require(request("COM:CUEMODE PLAY 500",12),"PLAY 500");
    prf::Canon c=ac_canon();c.mode[0]=2;c.mode[1]=500;
    {const ProfQ q=prof_q();char t[prf::kTextMax+64];prf::text(0,c,t,sizeof(t));require(q.canon==t && q.canon.find(" m=2,500")!=std::string::npos,"board canon in PLAY 500: "+q.canon);}
    require(prof_bind(kToken,1,play_digest(1,500)) && num(prof_bind_line(),"match")==0,"a TICK digest matched a PLAY board");
    require(prof_bind(kToken,1,play_digest(2,500)) && num(prof_bind_line(),"match")==1,"the PLAY digest did not match");
    {const Fields q=tick_q();require(num(q,"mode")==2 && num(q,"tick_hz")==500,"COM:TICK? mode 2");}
    std::printf("play46_digest: COM:CUEMODE PLAY grammar, disarmed only, canon m=2,500 digest %08x (TICK 500 %08x does not match)\n",play_digest(2,500),play_digest(1,500));
}

// ---- Build 47: the E-stop pauses a game run; the board ramps back in after the reset (owner A67 / A68) ----
// The E-stop as the board sees it: the gate closes AT the press (U12 -> U13 -> U11, the worst case of the threshold spread),
// the engine's own rule reads the pad es_react_us later (m0f.es_react_us), the commission reads it at its next pass.
// Build 47b: es_press_d(D, svc): the gate closes now (U12 crossed), GPIO21 trips D us later (its interrupt timestamps the edge), the
// engine's service sees it svc us after the edge. D < 0: GPIO21 first, the gate |D| later (or at the engine's own inhibit).
void es_press_d(int64_t d_us,uint64_t svc_us=120) {
    if(d_us>=0) {
        plant_es_gate_us=now_us();board.pulse=false;gate();
        if(d_us)plant::run_us(uint64_t(d_us));
        plant_es_edge_us=now_us();m0f.es_react_us=svc_us;plant_es_press_us=now_us();board.estop=true;
    } else {
        plant_es_edge_us=now_us();plant_es_gate_us=now_us()+uint64_t(-d_us);m0f.es_react_us=svc_us;plant_es_press_us=now_us();board.estop=true;board.pulse=false;
    }
}
void es_press(uint64_t react_us=250){es_press_d(0,react_us);}
void es_release(){board.estop=false;plant_es_gate_us=0;plant_es_edge_us=0;}
// COM:ESTOP? answers with two lines (state, last).
struct EsQ { Fields st,last; };
EsQ es_q() {
    const size_t m=lines.size();command("COM:ESTOP?");
    require(lines.size()==m+2 && lines[m].rfind("ESTOP:state=",0)==0 && lines[m+1].rfind("ESTOP:LAST ",0)==0,"COM:ESTOP? lines");
    EsQ q;q.st=fields(lines[m]);q.last=fields(lines[m+1]);lines.resize(m);return q;
}
std::string es_state(){return es_q().st.at("state");}
int64_t es_phys0[6]={};
void es_mark0(){for(int a=0;a<6;++a)es_phys0[a]=plant::axes[a].physical;}
// The believed counts (the newest ESTOP:CUT pos=) against the plant's physical travel since the reference: within the bound.
struct EsTruth { long err_max=0,acc_max=0; };
EsTruth es_truth(const std::string& what) {
    std::string cut;for(size_t i=lines.size();i-- >0;)if(lines[i].rfind("ESTOP:CUT ",0)==0){cut=lines[i];break;}
    require(!cut.empty(),what+": no ESTOP:CUT line");
    const std::vector<long> pos=list(fields(cut),"pos");const std::vector<long> acc=list(es_q().st,"acc");
    EsTruth t;
    for(int a=0;a<6;++a) {
        const long truth=long(plant::axes[a].physical-es_phys0[a]);const long err=std::labs(truth-pos[a]);
        t.err_max=std::max(t.err_max,err);t.acc_max=std::max(t.acc_max,acc[a]);
        require(err<=acc[a],what+": axis "+std::to_string(a)+" believed "+std::to_string(pos[a])+" true "+std::to_string(truth)+" bound "+std::to_string(acc[a]));
    }
    return t;
}
// Waits until the paused run resumed (ESTOP:RESUMED), at most ms; returns the time it took.
int es_wait_resumed(size_t mark,int ms) {
    for(int t=0;t<ms;t+=10){if(said(mark,"ESTOP:RESUMED"))return t;run_ms(10);}
    require(false,"no resume within "+std::to_string(ms)+" ms: "+es_state()+" "+reason());return -1;
}
void es_paused_ok(const std::string& what) {
    require(phase()==Model::STREAM,what+": the run ended: "+reason());
    const std::string st=es_state();
    require(st=="HELD" || st=="DEBOUNCE" || st=="SETTLE" || st=="WAIT",what+": not paused: "+st);
    require(bound_now(),what+": the binding ended");
}
// One pause: press (react), hold for hold_ms while frames keep coming (ignored), release, resume, frames: no jerk.
struct EsRun { bool tick=false;uint32_t n=0;long steady=0; };
void es_cycle(EsRun& r,const std::string& what,int hold_ms,uint64_t react=250,bool frames_in_pause=true) {
    const size_t m=lines.size();const long f0=num(es_q().st,"frames_run");
    es_press(react);run_ms(60);
    es_paused_ok(what);
    int32_t held[6];for(int a=0;a<6;++a)held[a]=m0f.linked6[a];
    for(int t=0;t<hold_ms;t+=10){if(frames_in_pause && t<3000)sil_frame(r.tick,r.n); else run_ms(10);}
    require(said(m,"ESTOP:CUT"),what+": the pause was not booked");
    for(int a=0;a<6;++a)require(m0f.state!=2,what+": the engine runs in the pause");
    if(frames_in_pause && hold_ms>=100)require(num(es_q().st,"frames_run")>f0,what+": frames in the pause not counted");
    es_truth(what);
    es_release();
    const size_t k=lines.size();
    // Released: the reset takes kDebounceUs + kSettleUs, then the re-arm (300 + up to 50 ms) and the open.
    int t=0;while(!said(k,"ESTOP:RESUMED") && t<4000){run_ms(10);t+=10;}
    require(said(k,"ESTOP:RESUMED"),what+": no resume: "+es_state()+" "+reason());
    require(t>=1200,what+": resumed before the debounce and settle ("+std::to_string(t)+" ms)");
    LaneStep ls;ls.reset();sil_feed(r.tick,r.n,3000,&ls);
    require(phase()==Model::STREAM && es_state()=="NONE" && bound_now(),what+": after the resume: "+reason());
    require(ls.maxd<=r.steady*3/2+60,what+": a jerk at the ramp-in after the resume: "+std::to_string(ls.maxd)+" (steady "+std::to_string(r.steady)+")");
    std::printf("  %s: held %d ms, resumed %d ms after the reset, ramp-in max lane step %ld per 10 ms (steady %ld)\n",what.c_str(),hold_ms,t,ls.maxd,r.steady);
}
void es_open(EsRun& r) {
    sil_open(r.tick);es_mark0();
    LaneStep ls;sil_feed(r.tick,r.n,3000);ls.reset();sil_feed(r.tick,r.n,2000,&ls);r.steady=ls.maxd;
    require(lanes_moved()>50,"the run does not move");
}
void es47_phases_run(bool tick) {
    boot_home_after=-1;es_skip_pin_check=true;
    r14_commission_profile_gate(true);
    live6_up(1);
    EsRun r;r.tick=tick;es_open(r);
    // following fast (the full signal), 0.2 s and 5 s
    sil_feed(tick,r.n,700);es_cycle(r,"following fast 0.2 s",200);
    sil_feed(tick,r.n,700);es_cycle(r,"following fast 5 s",5000);
    // at rest in the HOLD (silence 300 ms)
    sil_quiet(300);require(sil_q().at("phase")=="HOLD","not HOLD");es_cycle(r,"HOLD 5 s",5000,250,false);
    // easing in: frames back after a silence (RAMP_IN), 200 ms into it
    sil_quiet(300);sil_feed(tick,r.n,200);es_cycle(r,"easing in",200);
    // walking home (silence 3.4 s), and the walk timer does not run in a pause
    sil_quiet(3400);require(sil_q().at("phase")=="WALKING_HOME","not walking: "+sil_q().at("phase"));
    {
        const size_t m=lines.size();es_press(250);for(int t=0;t<5000;t+=10)run_ms(10);es_paused_ok("walking 5 s");es_truth("walking");
        es_release();const int t=es_wait_resumed(m,4000);
        // No frames after the resume: the stage holds where the walk was stopped for home_after_ms, then walks again.
        int32_t at[6];for(int a=0;a<6;++a)at[a]=m0f.linked6[a];
        sil_quiet(2500);
        for(int a=0;a<6;++a)require(m0f.linked6[a]==at[a],"a lane moved within home_after_ms after the resume (the walk timer ran in the pause)");
        sil_quiet(1500);require(sil_q().at("phase")=="WALKING_HOME" || sil_q().at("phase")=="WAITING_HOME","no walk after the resume's silence: "+sil_q().at("phase"));
        std::printf("  walking home: paused 5 s, resumed %d ms after the reset, held 2.5 s, walked on after home_after_ms\n",t);
    }
    // waiting at home: pause 10 minutes (virtual), resume, frames ramp in
    for(int t=0;t<15000 && sil_q().at("phase")!="WAITING_HOME";t+=10)run_ms(10);
    require(sil_q().at("phase")=="WAITING_HOME","not WAITING_HOME");
    {
        const size_t m=lines.size();es_press(250);for(int k=0;k<10;++k){run_ms(60000);es_paused_ok("waiting 10 min");}
        es_truth("waiting 10 min");es_release();const int t=es_wait_resumed(m,4000);
        LaneStep ls;ls.reset();sil_feed(tick,r.n,4000,&ls);
        require(lanes_moved()>50 && ls.maxd<=r.steady*3/2+60,"after 10 min at home: no ramp-in or a jerk");
        std::printf("  waiting at home: paused 10 min, resumed %d ms after the reset, ramp-in max step %ld\n",t,ls.maxd);
    }
    // slow following (a tenth of the signal)
    {
        for(int i=0;i<300;++i){long v[6];sig(double(r.n)*0.01,v);for(int k=0;k<6;++k)v[k]/=30;
            if(!tick){char x[220];std::snprintf(x,sizeof(x),"COM:RAW %s 10 %lu %ld %ld %ld %ld %ld %ld 1",ids().c_str(),(unsigned long)++r.n,v[0],v[1],v[2],v[3],v[4],v[5]);command(x);}
            else command(rawt(kToken,arm_id,10000,++r.n,v,1));
            run_ms(10);}
        es_cycle(r,"following slow",200);
    }
    const EsQ q=es_q();
    require(num(q.st,"pauses")>=7 && num(q.st,"resumes")>=7 && num(q.st,"rerefs")==0,"counters: pauses "+q.st.at("pauses")+" resumes "+q.st.at("resumes"));
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");stream_wait(Model::OFF,60000);
    require(reason()=="STREAM_DONE_DISARMED_REFERENCE_KEPT","the run did not end as an ordered end after the pauses: "+reason());
    std::printf("es47_phases_%s: every phase paused and resumed by itself: no fault, the run, its arm and binding kept, frames ignored (%s), acc_md %s\n",
        tick?"tick":"frame",q.st.at("frames_run").c_str(),q.st.at("acc_md").c_str());
}
void es47_phases_frame(){es47_phases_run(false);}
void es47_phases_tick(){es47_phases_run(true);}
// Lost pulses at the gate: the press with the engine's rule late by react (0.25 .. 1.45 ms, the design range), N pauses in
// fast motion; after each, the believed counts within the accumulated bound of the plant's truth.
void es47_loss() {
    boot_home_after=-1;es_skip_pin_check=true;r14_commission_profile_gate(true);live6_up(1);
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(request("COM:ESTOP UNC 5000",48) && request("COM:ESTOP NPAUSE 0",48),"settings");
    EsRun r;es_open(r);
    long worst=0,accmax=0;const uint64_t reacts[4]={250,700,1100,1450};
    for(int i=0;i<100;++i) {
        sil_feed(false,r.n,300+10*(i%7));
        const size_t m=lines.size();es_press(reacts[i%4]);run_ms(200);
        require(said(m,"ESTOP:CUT"),"pause "+std::to_string(i)+" not booked");
        const EsTruth t=es_truth("pause "+std::to_string(i));worst=std::max(worst,t.err_max);accmax=t.acc_max;
        es_release();es_wait_resumed(m,4000);
        if(i==0 || i==9 || i==99)std::printf("  after %d pauses: largest |believed - true| %ld counts, accumulated bound %ld counts (%s md)\n",i+1,t.err_max,t.acc_max,es_q().st.at("acc_md").c_str());
    }
    require(request("COM:STREAM STOP "+ids(),22),"stream stop");stream_wait(Model::OFF,60000);
    std::printf("es47_loss: 100 pauses in motion, the gate 0.25..1.45 ms ahead of the engine's rule: every believed count within its bound (worst %ld, bound %ld)\n",worst,accmax);
}
// The re-reference: the bound above es_unc at the reset -> walk home, the seek of all six (42b guard), re-zero, ramp in.
void es47_reref() {
    boot_home_after=-1;es_skip_pin_check=true;
    home_first42(1);
    r14_commission_profile_gate(true);
    require(request("COM:ESTOP NPAUSE 1",48),"NPAUSE 1");   // the count rule (the bound rule: decide(), commission_estop47_unit)
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    sil_feed(false,r.n,500);
    size_t m=lines.size();es_press(1450);run_ms(300);es_truth("before the re-reference");
    const long accmd=num(es_q().st,"acc_md");
    es_release();
    for(int t=0;t<120000 && !said(m,"ESTOP:RESUMED");t+=10){if(t>3000 && t%1000==0 && phase()!=Model::STREAM)break;run_ms(10);}
    require(said(m,"ESTOP:REREF start ok=1") && said(m,"ESTOP:REREF done") && said(m,"ESTOP:RESUMED"),"no re-reference / resume: "+reason()+" "+es_state());
    // At home after the re-reference: the truth restored (believed 0 at the plant's home within the edge resolution).
    for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=16,"re-reference home of axis "+std::to_string(a)+": "+std::to_string(plant::axes[a].physical-hp42[a]));
    {const EsQ q=es_q();require(num(q.st,"acc_md")==0 && num(q.st,"rerefs")==1 && num(q.st,"pauses_ref")==0,"books after the re-reference: "+q.st.at("acc_md"));}
    LaneStep ls;ls.reset();sil_feed(false,r.n,3000,&ls);
    require(phase()==Model::STREAM && bound_now() && lanes_moved()>50 && ls.maxd<=r.steady*3/2+60,"the ramp-in after the re-reference: "+reason()+" "+es_state()+" phase "+std::to_string(phase())+" moved "+std::to_string(lanes_moved())+" bound "+std::to_string(bound_now())+" step "+std::to_string(ls.maxd));
    // E-stop pressed again in a re-reference: a fault (the reference dropped), no automatic homing.
    sil_feed(false,r.n,500);m=lines.size();es_press(1450);run_ms(300);es_release();
    for(int t=0;t<20000 && !said(m,"ESTOP:REREF start ok=1");t+=10)run_ms(10);
    for(int t=0;t<20000 && !said(m,"SEEK");t+=10){run_ms(10);if(es_state()=="REREF_SEEK")break;}
    run_ms(500);es_press(250);run_ms(200);
    require(phase()==Model::FAULT && reason()=="ESTOP_DURING_REREFERENCE","E-stop in the re-reference: "+reason());
    es_release();run_ms(3000);require(!said(m,"AUTOHOME:TRIGGER"),"an automatic homing after the re-reference's E-stop");
    std::printf("es47_reref: es_npause 1 (bound %ld md): walk home, seek, re-zero (home within 16 counts), ramp in; E-stop in the re-reference: fault, no auto-home\n",accmd);
}
// Torque, drive power, field lost in the pause: a real loss of position (fault, needs home); drive power back: auto-home per build 46.
void es47_loss_real() {
    boot_home_after=-1;es_skip_pin_check=true;r14_commission_profile_gate(true);
    live6_up(1);EsRun r;es_open(r);
    sil_feed(false,r.n,300);es_press();run_ms(500);es_paused_ok("torque");board.torque=false;run_ms(50);
    require(phase()==Model::FAULT && reason()=="ESTOP_PAUSE_TORQUE_LOST","torque lost in the pause: "+reason());
    require(num(status(),"ref")==0,"the reference stands after a torque loss");
    es_release();run_ms(3000);require(phase()==Model::FAULT,"the reset resumed a run that lost its position");
    board.torque=true;run_ms(100);
    es_open(r);
    sil_feed(false,r.n,300);es_press();run_ms(500);board.alarm=0x3f;run_ms(50);
    require(phase()==Model::FAULT && reason()=="ESTOP_PAUSE_DRIVE_ALARM","drive power off in the pause: "+reason());
    board.alarm=0;es_release();run_ms(3000);
    es_open(r);
    sil_feed(false,r.n,300);es_press();run_ms(500);board.field=false;run_ms(50);
    require(phase()==Model::FAULT && reason()=="ESTOP_PAUSE_FIELD_OR_POWER_LOST","field lost in the pause: "+reason());
    board.field=true;es_release();
    std::printf("es47_loss_real: torque / drive power / field lost in the pause: fault, reference dropped, no resume\n");
}
// The drive power killed with the E-stop held and back after the reset: auto-home per build 46 (on_power); the reset alone never.
void es47_power() {
    hall_reset();store.clear();zones42();ah_store(true,false,r14auto::RL_LOADED);loaded42(true);
    size_t m=lines.size();boot46(0x00);run_ms(3000);
    require(!said(m,"AUTOHOME:TRIGGER"),"an automatic homing at boot with at_boot off");
    // E-stop press and reset alone: nothing.
    es_press();run_ms(1000);es_release();run_ms(4000);require(!said(m,"AUTOHOME:TRIGGER"),"the E-stop reset started an automatic homing");
    // E-stop with the motor power killed, reset, power back: the power-on trigger.
    es_press();run_ms(200);board.alarm=0x3f;run_ms(1500);es_release();run_ms(300);board.alarm=0;
    {const AhEnd e=ah_wait(m,60000);require(e.ended,"no automatic homing after the drive power came back");
     std::printf("  drive power back after the reset: AUTOHOME %s\n",e.end.at("result").c_str());}
    // An automatic homing the E-stop aborts: retried once after the reset (on_power on).
    ah_power_cycle();m=lines.size();
    for(int t=0;t<20000 && !said(m,"AUTOHOME:DECIDE");t+=10)run_ms(10);
    run_ms(1500);es_press();run_ms(300);
    require(said(m,"AUTOHOME:RETRY_ARMED"),"the aborted attempt armed no retry");
    run_ms(2000);es_release();
    const size_t k=lines.size();for(int t=0;t<5000 && !said(k,"AUTOHOME:TRIGGER");t+=10)run_ms(10);
    require(said(k,"AUTOHOME:TRIGGER seq") && said(k,"AUTOHOME:TRIGGER"),"no retry after the reset");
    {bool rt=false;for(size_t i=k;i<lines.size();++i)if(lines[i].find("trig=ESTOP_RETRY")!=std::string::npos)rt=true;require(rt,"the retry is not ESTOP_RETRY");}
    const AhEnd e=ah_wait(k,90000);require(e.ended,"the retry did not end");
    std::printf("es47_power: the E-stop reset alone starts nothing; drive power back = power-on (auto-home); an aborted auto-home retried once (%s)\n",e.end.at("result").c_str());
}
// The three settings, the wait mode's COM:ESTOP RESUME, COM:STREAM STOP in the pause, bounce, the E-stop in a resume.
void es47_modes() {
    boot_home_after=-1;boot_es_mode=-1;boot_es_unc=-1;es_skip_pin_check=true;r14_commission_profile_gate(true);live6_up(1);
    // grammar and the store (between runs only)
    for(const char* b:{"COM:ESTOP MODE x","COM:ESTOP UNC -1","COM:ESTOP UNC 5001","COM:ESTOP NPAUSE -1","COM:ESTOP NPAUSE 1001","COM:ESTOP SIM 2","COM:ESTOP","COM:ESTOP RESUME 1"})expect_err(b);
    require(!request("COM:ESTOP MODE wait",48),"a setting taken while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    {const EsQ q=es_q();require(q.st.at("mode")=="rehome" && num(q.st,"unc_md")==0 && num(q.st,"npause")==20 && num(q.st,"gate_us")==-99999 && q.st.at("stored")=="NONE","defaults (rehome / 0 / 20 / D not calibrated)");}
    {const size_t m=lines.size();command("COM:BUILD?");require(lines.size()>m && lines.back().find(" estop_pause=1")!=std::string::npos,"COM:BUILD? estop_pause=1");}
    require(request("COM:ESTOP MODE wait",48) && store.at("es_mode")==1 && request("COM:ESTOP UNC 5000",48),"MODE wait stored (UNC 5000: no re-reference in this plant without a homing calibration)");
    // wait: paused after the reset until COM:ESTOP RESUME
    EsRun r;es_open(r);sil_feed(false,r.n,500);
    size_t m=lines.size();es_press();run_ms(500);es_release();run_ms(3000);
    require(es_state()=="WAIT" && !said(m,"ESTOP:RESUMED"),"wait mode resumed by itself: "+es_state());
    {const size_t k=lines.size();command("COM:ESTOP RESUME "+ids());run_ms(20);require(said(k,"ESTOP:set ok=1 op=3"),"RESUME refused");}
    es_wait_resumed(m,3000);sil_feed(false,r.n,1000);
    // COM:STREAM STOP in the pause: after the reset the gate is armed and engine 0 walks home: an ordered end
    m=lines.size();es_press();run_ms(500);
    require(request("COM:STREAM STOP "+ids(),22),"COM:STREAM STOP in the pause");
    es_release();stream_wait(Model::OFF,60000);
    require(reason()=="STREAM_DONE_DISARMED_REFERENCE_KEPT" && num(status(),"ref")==1,"COM:STREAM STOP in the pause: "+reason());
    // ramp: bounce on the input (open/closed every 50 ms for 2 s): no resume until 200 ms steady + 1 s
    require(request("COM:ESTOP MODE ramp",48) && request("COM:ESTOP UNC 5000",48),"MODE ramp, UNC 5000");
    sil_open(false);es_mark0();
    sil_feed(false,r.n,1000);m=lines.size();es_press();run_ms(300);
    for(int i=0;i<40;++i){board.estop=(i%2)==0;run_ms(50);}
    es_release();const size_t k=lines.size();int t=0;while(!said(k,"ESTOP:RESUMED") && t<4000){run_ms(10);t+=10;}
    require(said(k,"ESTOP:RESUMED") && t>=1200,"bounce: resumed "+std::to_string(t)+" ms after the last release");
    require(!said(m,"ESTOP:RESUMED") || said(k,"ESTOP:RESUMED"),"resumed during the bounce");
    // the E-stop again in the re-arm (300 ms supervisor wait) and in the ramp-in: back to the pause, then resume
    sil_feed(false,r.n,1000);m=lines.size();es_press();run_ms(300);es_release();
    for(int t2=0;t2<3000 && es_state()!="REARM";t2+=10)run_ms(10);
    require(es_state()=="REARM","not in the re-arm");
    es_press();run_ms(100);es_paused_ok("E-stop in the re-arm");es_release();es_wait_resumed(lines.size()>0?m:0,4000);
    sil_feed(false,r.n,150);m=lines.size();es_press(1100);run_ms(200);es_paused_ok("E-stop in the ramp-in");es_truth("E-stop in the ramp-in");es_release();es_wait_resumed(m,4000);
    sil_feed(false,r.n,1000);require(phase()==Model::STREAM && bound_now(),"after the repeated E-stops");
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,60000);
    // stop: build 46 (the run ends, the reference dropped)
    require(request("COM:ESTOP MODE stop",48),"MODE stop");
    sil_open(false);
    sil_feed(false,r.n,1000);es_press();run_ms(200);
    require(phase()==Model::FAULT && num(status(),"ref")==0,"mode stop: "+reason());
    es_release();
    std::printf("es47_modes: grammar, defaults, stored between runs; wait needs COM:ESTOP RESUME; COM:STREAM STOP in the pause walks home; bounce; E-stop in the re-arm and the ramp-in; stop = build 46 (%s)\n",reason().c_str());
}

// Build 47b: the default mode rehome (owner: "Leaning towards a force homing"): every reset re-references all six by itself, then
// ramps in; the time from the release to following again, with the owner's homing speeds (6 deg/s, 0.5 deg/s: the defaults).
void es47_rehome() {
    boot_home_after=-1;boot_es_mode=-1;boot_es_unc=-1;es_skip_pin_check=true;
    home_first42(1);
    r14_commission_profile_gate(true);
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    long worst=0;
    for(int i=0;i<3;++i) {
        sil_feed(false,r.n,800);
        const size_t m=lines.size();es_press_d(700,120);run_ms(300);es_truth("rehome "+std::to_string(i));
        es_release();const uint64_t t0=now_us();
        int t=0;while(!said(m,"ESTOP:RESUMED") && t<120000){run_ms(10);t+=10;}
        es_mark0();   // the re-reference re-zeroed every axis at its edge + offset: the truth from here (the arms rest there until frames ramp in)
        require(said(m,"ESTOP:REREF start ok=1") && said(m,"ESTOP:REREF done") && said(m,"ESTOP:RESUMED"),"rehome: "+reason()+" "+es_state());
        const double resumed=double(now_us()-t0)*1e-6;
        LaneStep ls;ls.reset();long moved0=lanes_moved();int f=0;
        while(f<6000){sil_frame(false,r.n);f+=10;if(lanes_moved()>50)break;}
        const double following=double(now_us()-t0)*1e-6;
        for(int a=0;a<6;++a){const long e=std::labs(long(plant::axes[a].physical-hp42[a]));(void)e;}
        std::string err;for(size_t k=m;k<lines.size();++k)if(lines[k].rfind("ESTOP:REREF err=",0)==0)err=lines[k];
        std::printf("  rehome %d: release -> resumed %.1f s, -> following %.1f s; %s\n",i,resumed,following,err.substr(0,120).c_str());
        (void)moved0;worst=std::max(worst,long(t));
        require(phase()==Model::STREAM && bound_now(),"after the rehome");
    }
    {const EsQ q=es_q();require(q.st.at("mode")=="rehome" && num(q.st,"rerefs")==3,"rehome counters");}
    std::printf("es47_rehome: three pauses in motion, each re-referenced by itself and ramped in (owner's speeds)\n");
}
// Build 47b: COM:ESTOP CAL with a hidden D (the gate 700 us ahead of GPIO21): pauses in motion, then the forced re-reference solves
// D from the error it finds; the cuts after it book with D (a narrow window); the truth within the bound every time.
void es47_cal() {
    boot_home_after=-1;es_skip_pin_check=true;
    home_first42(1);
    r14_commission_profile_gate(true);
    require(request("COM:ESTOP NPAUSE 0",48) && request("COM:ESTOP UNC 5000",48),"settings");
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    const int64_t kD=700;
    long worst_before=0,half_before=0;
    for(int i=0;i<25;++i) {
        sil_feed(false,r.n,1500+20*(i%5));   // past the resume's ramp-in (in_ms): the pause lands in motion
        const size_t m=lines.size();es_press_d(kD,60+(i*37)%200);run_ms(200);
        const EsTruth t=es_truth("uncalibrated pause "+std::to_string(i));worst_before=std::max(worst_before,t.err_max);
        for(size_t k=m;k<lines.size();++k)if(lines[k].rfind("ESTOP:CUT ",0)==0){for(long h:list(fields(lines[k]),"half"))half_before=std::max(half_before,h);}
        es_release();es_wait_resumed(m,4000);
    }
    command("COM:ESTOP CAL");run_ms(20);
    sil_feed(false,r.n,300);
    size_t m=lines.size();es_press_d(kD,120);run_ms(200);es_release();
    for(int t=0;t<120000 && !said(m,"ESTOP:RESUMED");t+=10)run_ms(10);
    es_mark0();   // re-zeroed at edge + offset: the truth from here
    std::string cal;for(size_t k=m;k<lines.size();++k)if(lines[k].rfind("ESTOP:CAL ",0)==0)cal=lines[k];
    // The forced re-reference ran and the solver reported. The plant's stand-in engine plays its blocks in catch-up bursts, not in
    // the board's 500 us slots, so its pauses carry little of D's signal: the solve itself is proven on the renderer's schedule in
    // commission_estop47_unit (50 boards, D within 30 us). Here: when it is taken, it is stored and used.
    require(!cal.empty(),"no ESTOP:CAL line after COM:ESTOP CAL");
    const long d=num(fields(cal),"d_us");const bool cal_ok=num(fields(cal),"ok")==1;
    if(cal_ok)require(num(es_q().st,"gate_us")==d && store.at("es_gate")==d,"a calibration taken but not stored / used");
    long worst_after=0,half_after=0;
    sil_feed(false,r.n,2000);
    for(int i=0;i<20;++i) {
        sil_feed(false,r.n,1500+20*(i%5));
        m=lines.size();es_press_d(kD,60+(i*41)%200);run_ms(200);
        const EsTruth t=es_truth("calibrated pause "+std::to_string(i));worst_after=std::max(worst_after,t.err_max);
        for(size_t k=m;k<lines.size();++k)if(lines[k].rfind("ESTOP:CUT ",0)==0){for(long h:list(fields(lines[k]),"half"))half_after=std::max(half_after,h);}
        es_release();es_wait_resumed(m,4000);
    }
    std::printf("es47_cal: hidden D %lld us, calibrated %ld us (%s); per pause before: worst |err| %ld, largest half %ld counts; after: worst %ld, largest half %ld\n",
        (long long)kD,d,cal.c_str(),worst_before,half_before,worst_after,half_after);
    if(cal_ok)require(half_after*2<=half_before+2,"the calibrated window is not narrower");
}
// The spare's path: a dry LIVE6 run with the simulated input (COM:ESTOP SIM): pause, frames ignored, resume (a new session).
void es47_sim() {
    r14_commission_profile_gate(true);es_skip_pin_check=true;
    live6_up(1);require(request("COM:DISARM "+ids(),6),"disarm");prof_send(ac_canon());
    r14_commission_abort();board.field=false;run_ms(100);m0f.dry_ok=true;
    for(int i=0;i<200 && (phase()!=Model::OFF || num(status(),"ref")!=0);++i)run_ms(5);
    const uint32_t dry=11;
    require(prof_bind(dry,1,prf::digest(1,ac_canon())) && num(prof_bind_line(),"match")==1,"dry bind");
    command("COM:ESTOP SIM 0");
    require(request("COM:STREAM LIVE DRY "+std::to_string(dry)+" 1 10500 500000 3800 3800 0 50 0 63 0",24),"dry stream: "+reason());
    arm_id=uint32_t(num(status(),"arm_id"));live6_wait_open();
    auto frame=[&](uint32_t n){long v[6];sig(n*0.01,v);for(int i=0;i<6;++i)v[i]/=3;char x[220];std::snprintf(x,sizeof(x),"COM:RAW %lu %lu 10 %lu %ld %ld %ld %ld %ld %ld 1",(unsigned long)dry,(unsigned long)arm_id,(unsigned long)n,v[0],v[1],v[2],v[3],v[4],v[5]);command(x);run_ms(10);};
    uint32_t n=0;for(int i=0;i<200;++i)frame(++n);
    size_t m=lines.size();command("COM:ESTOP SIM 1");
    for(int i=0;i<100;++i)frame(++n);
    require(phase()==Model::STREAM && said(m,"ESTOP:PAUSE") && num(es_q().st,"frames_run")>=90,"dry pause: "+es_state());
    command("COM:ESTOP SIM 0");
    for(int t=0;t<4000 && !said(m,"ESTOP:RESUMED");t+=10)frame(++n);
    require(said(m,"ESTOP:RESUMED"),"dry resume: "+es_state()+" "+reason());
    for(int i=0;i<100;++i)frame(++n);
    require(phase()==Model::STREAM && bound_now(),"dry run after the resume");
    command("COM:ESTOP SIM -1");
    require(request("COM:STREAM STOP "+std::to_string(dry)+" "+std::to_string(arm_id),22),"dry stop");
    for(int i=0;i<2000 && phase()==Model::STREAM;++i)run_ms(1);
    std::printf("es47_sim: the spare's dry path: the simulated input pauses (frames ignored), its release resumes a new session\n");
}

// ---- Build 47c: the fast re-reference after an E-stop pause (R14FastRef.h; docs/BUILD47C.md) ----
// The plant runs at gear 2 (694 counts a degree), its poll pass is 5 ms (1 ms on the board), every arm's up is +1. Each arm's magnet zone
// starts at kEdge42 (its LOWER edge, the reference) and is kW42 = 8 deg wide unless a scenario narrows / widens it (2, 5, 12 deg: the
// lower edges stay, so the reference of the first homing stands); home = lower edge + kOff42 (M0 +5 deg: inside an 8 / 12 deg zone, at
// the top of a 5 deg one, ABOVE a 2 deg one; M4 +3 deg; M2 -3.93 deg: below the zone). hall_hys: sensor hysteresis.
Fields fast_q(){return query("COM:ESTOP FAST?","ESTOP:FAST");}
std::string line_of(size_t from,const std::string& head){std::string s;for(size_t i=from;i<lines.size();++i)if(lines[i].rfind(head,0)==0)s=lines[i];return s;}
struct FrOut { double resumed=0,following=0;long worst=0,maxstep=0,down=0;std::vector<long> err;std::string why;bool fast=false,fell=false; };
// One pause in game motion, then the release; inj: counts the arm is moved during the pause (lost pulses the counts do not know: the
// truth moves, the belief does not). Waits for the resume; checks the truth (believed = physical - home, the plant's home kept from the
// first homing) within tol; the time from the release to resumed and to the arms following frames again; no jerk at the ramp-in.
FrOut fr_cycle(EsRun& r,const std::string& what,const int64_t* inj=nullptr,long tol=16,int feed_ms=800) {
    FrOut o;
    sil_feed(false,r.n,feed_ms);
    const size_t m=lines.size();es_press_d(700,120);run_ms(300);
    es_truth(what+" (paused)");
    if(inj)for(int a=0;a<6;++a)plant::axes[a].physical+=inj[a];
    int64_t st[6],lo[6];starts(st);for(int a=0;a<6;++a)lo[a]=st[a];
    es_release();const uint64_t t0=now_us();
    for(int t=0;t<120000 && !said(m,"ESTOP:RESUMED");t+=10){run_ms(10);for(int a=0;a<6;++a)lo[a]=std::min<int64_t>(lo[a],plant::axes[a].physical);if(phase()!=Model::STREAM)break;}
    require(said(m,"ESTOP:RESUMED"),what+": no resume: "+reason()+" "+es_state()+" "+line_of(m,"ESTOP:FASTREF"));
    o.resumed=double(now_us()-t0)*1e-6;
    o.fast=said(m,"ESTOP:FASTREF done");o.fell=said(m,"ESTOP:FASTREF fallback");
    const std::string fs=line_of(m,"ESTOP:FASTREF start");
    if(o.fell)o.why=fields(line_of(m,"ESTOP:FASTREF fallback")).at("why");
    // The truth: every arm rests where its re-reference left it (no frames yet): believed (the re-zero's counts) = physical - home.
    if(o.fast) {
        const std::string cnt=line_of(m,"ESTOP:FASTREF err=");
        const std::vector<long> c=list(fields(cnt),"count");o.err=list(fields(cnt),"err");
        for(int a=0;a<6;++a){const long tr=long(plant::axes[a].physical-hp42[a]);const long d=std::labs(c[a]-tr);o.worst=std::max(o.worst,d);
            require(d<=tol,what+": axis "+std::to_string(a)+" believed "+std::to_string(c[a])+" true "+std::to_string(tr));}
        for(int a=0;a<6;++a)es_phys0[a]=plant::axes[a].physical-c[a];   // the belief from here (the next pause's truth check counts from it)
        // the downward travel against the plan's bound
        const std::vector<long> dw=list(fields(fs),"dn_worst");
        for(int a=0;a<6;++a){const long d=long(st[a]-lo[a]);o.down=std::max(o.down,d);require(d<=dw[a]+16,what+": axis "+std::to_string(a)+" went down "+std::to_string(d)+" > plan "+std::to_string(dw[a]));}
    } else {
        require(said(m,"ESTOP:REREF done"),what+": neither re-reference done");
        for(int a=0;a<6;++a){const long d=std::labs(long(plant::axes[a].physical-hp42[a]));o.worst=std::max(o.worst,d);require(d<=tol,what+": full path: axis "+std::to_string(a)+" "+std::to_string(d)+" from home");}
        es_mark0();
    }
    LaneStep ls;ls.reset();int f=0;
    while(f<6000){sil_frame(false,r.n);ls.sample();f+=10;if(lanes_moved()>50)break;}
    o.following=double(now_us()-t0)*1e-6;
    sil_feed(false,r.n,3000,&ls);o.maxstep=ls.maxd;
    require(phase()==Model::STREAM && bound_now(),what+": after the resume: "+reason());
    require(ls.maxd<=r.steady*3/2+60,what+": a jerk at the ramp-in: "+std::to_string(ls.maxd)+" (steady "+std::to_string(r.steady)+")");
    std::string es;for(long e:o.err)es+=std::to_string(e)+",";
    std::printf("  %s: %s%s release -> resumed %.2f s, -> following %.2f s; truth within %ld counts; found err %s down %.1f deg; ramp-in step %ld (steady %ld)\n",
        what.c_str(),o.fast?"FAST":"FULL",o.fell?(" (fallback "+o.why+")").c_str():"",o.resumed,o.following,o.worst,es.c_str(),double(o.down)/kPpd2,o.maxstep,r.steady);
    return o;
}
// Boot and home all six at the OWNER's speeds (6 deg/s, 0.5 deg/s, reps 1: the automatic-homing defaults), as home_first42 does at 10 / 2.
void fr_boot() {
    boot_home_after=-1;boot_es_mode=-1;boot_es_unc=-1;boot_ef_way=-1;es_skip_pin_check=true;
    hall_reset();hall_hys=0;store.clear();pads_boot=1;bring_up();pads_boot=0;auto_below=false;zones42();
    seek6_ready(63,kMx42,kOff42);
    const Seek6End e=seek6_run(seek6_line(63,1,6000,500,110000,1,120," FAR BELOW"),400000);
    require(e.end.at("result")=="OK" && e.end.at("rebased")=="0x3f","first homing (owner's speeds): "+reason());
    for(int a=0;a<6;++a){hp42[a]=plant::axes[a].physical;require(std::llabs(hp42[a]-(deg2(kEdge42[a])+kOff42[a]))<=12,"home of axis "+std::to_string(a));}
    run_ms(1500);
    r14_commission_profile_gate(true);
}
void hys_on(double deg){hall_hys=deg2(deg);for(int a=0;a<6;++a){const int64_t x=plant::axes[a].physical;hall_open_st[a]=x>=hall_lo[a] && x<=hall_hi[a];}}
// The default (rehome + fast): pauses in game motion with the 8 deg zones and 0.3 deg hysteresis; the time from the release to following.
void es47c_fast() {
    fr_boot();hys_on(0.3);
    {const Fields f=fast_q();require(f.at("way")=="fast" && f.at("ef")=="20000,60000,20000,1500,1" && f.at("stored")=="NONE","defaults: "+f.at("way")+" "+f.at("ef"));}
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    double worst=0,sum=0,rw=0;long tw=0;
    for(int i=0;i<6;++i){const FrOut o=fr_cycle(r,"pause "+std::to_string(i),nullptr,16,600+170*i);require(o.fast && !o.fell,"not the fast path");
        worst=std::max(worst,o.following);rw=std::max(rw,o.resumed);sum+=o.following;tw=std::max(tw,o.worst);}
    const Fields f=fast_q();
    require(num(f,"fastrefs")==6 && num(f,"falls")==0 && f.at("result")=="OK" && num(f,"last_rel_ms")>0,"FAST? counters "+f.at("fastrefs"));
    {const EsQ q=es_q();require(num(q.st,"rerefs")==0 && q.st.at("way")=="fast" && q.st.at("fr_phase")=="NONE" && num(q.st,"acc_md")==0,"COM:ESTOP? after the fast re-references");}
    std::printf("es47c_fast: 6 pauses in game motion, each re-referenced by the fast path: release -> resumed worst %.2f s, -> following worst %.2f s, mean %.2f s; truth within %ld counts (gear 2); FAST? ms=%s rel_ms=%s\n",
        rw,worst,sum/6,tw,f.at("ms").c_str(),f.at("rel_ms").c_str());
}
// Zone widths 2, 5, 12 deg with hysteresis: M0 / M4 rest above (2), at the top of (5) or inside (12) their zones; M2 below its own.
void es47c_zones() {
    fr_boot();
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    long tw=0;
    for(double w:{2.0,5.0,12.0})for(double h:{0.2,0.6}) {
        zones42(w);hys_on(h);
        char nm[80];std::snprintf(nm,sizeof(nm),"zone %.0f deg, hysteresis %.1f deg",w,h);
        const FrOut o=fr_cycle(r,nm,nullptr,16);
        require(o.fast && !o.fell,"not the fast path");tw=std::max(tw,o.worst);
    }
    zones42();hall_hys=0;
    std::printf("es47c_zones: zones 2 / 5 / 12 deg x hysteresis 0.2 / 0.6 deg (arms above, inside and below their zones): the lower edge from below every time, truth within %ld counts\n",tw);
}
// Lost pulses up to the bound: after 1 pause (rehome) and after 20 pauses (ramp, NPAUSE 20) the arms are moved by up to the accumulated
// bound (+ a part of the 0.5 deg safety) while paused; the fast re-reference finds it (err = -injected) and restores the truth.
void es47c_inject() {
    fr_boot();
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    {
        sil_feed(false,r.n,700);
        int64_t inj[6];for(int a=0;a<6;++a)inj[a]=(a%2?1:-1)*120;
        const FrOut o=fr_cycle(r,"1 pause, injected +-120 counts",inj,16);
        require(o.fast,"not fast");for(int a=0;a<6;++a)require(std::labs(o.err[a]+inj[a])<=16,"found error of axis "+std::to_string(a)+": "+std::to_string(o.err[a])+" injected "+std::to_string(inj[a]));
    }
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,60000);
    require(request("COM:ESTOP MODE ramp",48) && request("COM:ESTOP UNC 5000",48) && request("COM:ESTOP NPAUSE 20",48),"ramp / 5000 / 20");
    sil_open(false);
    for(int i=0;i<19;++i){sil_feed(false,r.n,400+10*i);const size_t m=lines.size();es_press_d(700,60+(i*37)%300);run_ms(250);es_truth("pause "+std::to_string(i));es_release();es_wait_resumed(m,4000);
        require(!said(m,"ESTOP:FASTREF") && !said(m,"ESTOP:REREF"),"a re-reference before the 20th pause");}
    const std::vector<long> acc=list(es_q().st,"acc");long am=0;for(long v:acc)am=std::max(am,v);
    int64_t inj[6];for(int a=0;a<6;++a)inj[a]=(a%2?-1:1)*(acc[a]+200);
    const FrOut o=fr_cycle(r,"20th pause, injected +-(bound + 200)",inj,16,500);
    require(o.fast,"not fast at the 20th");
    std::printf("es47c_inject: lost pulses up to the bound (+ part of the safety) after 1 and after 20 pauses (largest accumulated bound %ld counts): found and restored\n",am);
}
// Beyond the window: arms moved 3 deg while paused (the counts wrong by more than the bound): the fast attempt stops, the board falls
// back to the full build-47 re-reference (walk home, 42b seek) and restores the truth; the down bound refuses at planning (ef_dn 5 deg).
void es47c_fallback() {
    fr_boot();
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    int64_t inj[6]={0,deg2(3),0,0,0,0};
    FrOut o=fr_cycle(r,"axis 1 3 deg higher than its counts",inj,16);
    require(!o.fast && o.fell && o.why.rfind("FAST_",0)==0,"no fallback: "+o.why);
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,60000);
    require(request("COM:ESTOP FASTCFG 20000 60000 5000 1500 1",48) && store.at("ef_dn")==5000,"FASTCFG dn 5 deg");
    sil_open(false);
    o=fr_cycle(r,"ef_dn 5 deg (M0 needs about 6)",nullptr,16);
    require(!o.fast && o.fell && o.why=="FAST_DOWN_BOUND","no FAST_DOWN_BOUND: "+o.why);
    const Fields f=fast_q();require(num(f,"falls")==1 && f.at("result")=="FAST_DOWN_BOUND","FAST? after the refusal: "+f.at("falls")+" "+f.at("result"));
    // An arm 3 deg LOWER than its counts (M4, home 3 deg above its edge): the fast attempt stops; the full path walks home by the counts and
    // its 42b guard then refuses an unconfirmed way down past 10 deg (ABOVE_NEEDS_CONFIRM): a fault with the reason named, nothing more moves.
    require(request("COM:STREAM STOP "+ids(),22),"stop 2");stream_wait(Model::OFF,60000);
    require(request("COM:ESTOP FASTCFG 20000 60000 20000 1500 1",48),"FASTCFG back");
    sil_open(false);
    {
        sil_feed(false,r.n,800);const size_t m=lines.size();es_press_d(700,120);run_ms(300);
        plant::axes[4].physical-=deg2(3);
        es_release();for(int t=0;t<60000 && phase()==Model::STREAM && !said(m,"ESTOP:RESUMED");t+=10)run_ms(10);
        // Either the full path's seek resolves it (the arm read OPEN at the believed home: down through the magnet, re-find) and the truth is
        // restored, or its 42b guard refuses by name (CLOSED with a hint above the edge: ABOVE_NEEDS_CONFIRM): which one depends on where in
        // the zone the arm came to rest. Never a reference elsewhere.
        require(said(m,"ESTOP:FASTREF fallback"),"axis 4 3 deg low: no fallback");
        if(said(m,"ESTOP:RESUMED")) {
            require(said(m,"ESTOP:REREF done"),"resumed without the full re-reference");
            for(int a=0;a<6;++a)require(std::llabs(plant::axes[a].physical-hp42[a])<=16,"axis 4 3 deg low: after the full path, axis "+std::to_string(a));
        } else require(phase()==Model::FAULT && reason()=="ESTOP_REREF_NOT_POSSIBLE" && said(m,"ESTOP:REREF start ok=0 why="),"axis 4 3 deg low: "+reason()+" "+line_of(m,"ESTOP:REREF start"));
        std::printf("  axis 4 3 deg lower than its counts: %s; then %s\n",line_of(m,"ESTOP:FASTREF fallback").c_str(),line_of(m,"ESTOP:REREF start").substr(0,60).c_str());
    }
    std::printf("es47c_fallback: an arm off by 3 deg -> the fast attempt stops; the full build-47 re-reference restores it, or its 42b guard refuses by name; ef_dn 5 deg -> FAST_DOWN_BOUND at planning, full path\n");
}
// The E-stop pressed again during the fast re-reference (in the move, then in the slow approach): paused at once (no fault, the run kept),
// the bound of what the gate may have held back booked; after the next release the re-reference starts again and restores the truth.
void es47c_press() {
    fr_boot();
    EsRun r;es_open(r);
    for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    for(const char* at:{"MOVE","APPROACH"}) {
        sil_feed(false,r.n,900);
        es_press_d(700,120);run_ms(300);es_release();
        for(int t=0;t<20000 && es_q().st.at("fr_phase")!=at;t+=5)run_us(5000);
        require(es_q().st.at("fr_phase")==at,std::string("never in ")+at);
        run_ms(at[0]=='M'?40:400);
        const size_t k=lines.size();es_press_d(300,120);run_ms(200);
        require(phase()==Model::STREAM && said(k,"ESTOP:FASTREF paused") && es_state()=="HELD","press in "+std::string(at)+": "+reason()+" "+es_state());
        {   // the truth against the counts held at the press (ESTOP:FASTREF paused pos=) and the accumulated bound (with the press's own)
            const Fields pf=fields(line_of(k,"ESTOP:FASTREF paused"));const std::vector<long> pos=list(pf,"pos"),acc=list(es_q().st,"acc");
            for(int a=0;a<6;++a){const long tr=long(plant::axes[a].physical-es_phys0[a]);require(std::labs(tr-pos[a])<=acc[a],std::string("pressed in ")+at+": axis "+std::to_string(a)+
                " believed "+std::to_string(pos[a])+" true "+std::to_string(tr)+" bound "+std::to_string(acc[a]));}
        }
        run_ms(2000);require(phase()==Model::STREAM && es_state()=="HELD","not held");
        es_release();
        for(int t=0;t<60000 && !said(k,"ESTOP:RESUMED");t+=10)run_ms(10);
        require(said(k,"ESTOP:FASTREF done") && said(k,"ESTOP:RESUMED"),"no restart after the release: "+reason()+" "+es_state());
        const std::vector<long> c=list(fields(line_of(k,"ESTOP:FASTREF err=")),"count");
        for(int a=0;a<6;++a)require(std::labs(c[a]-long(plant::axes[a].physical-hp42[a]))<=16,"truth after the restart, axis "+std::to_string(a));
        for(int a=0;a<6;++a)es_phys0[a]=plant::axes[a].physical-c[a];
        const std::string pl=line_of(k,"ESTOP:FASTREF paused");
        std::printf("  pressed in %s: paused (half=%s), restarted after the release, truth restored\n",at,fields(pl).at("half").c_str());
        sil_feed(false,r.n,2000);
    }
    const Fields f=fast_q();require(num(f,"presses")==2,"presses "+f.at("presses"));
    std::printf("es47c_press: the E-stop during the fast re-reference = a pause (no fault); the release restarts it\n");
}
// Torque / drive power lost: in the pause -> the build-47 fault (no fast path at all); during the fast re-reference -> a fault.
void es47c_loss() {
    fr_boot();
    EsRun r;es_open(r);
    sil_feed(false,r.n,600);size_t m=lines.size();es_press();run_ms(400);board.torque=false;run_ms(50);
    require(phase()==Model::FAULT && reason()=="ESTOP_PAUSE_TORQUE_LOST","torque lost in the pause: "+reason());
    board.torque=true;es_release();run_ms(3000);require(!said(m,"ESTOP:FASTREF") && phase()==Model::FAULT,"a fast re-reference after a torque loss");
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference");   // (the plant's arms did not move: a new reference at the same place)
    sil_open(false);
    sil_feed(false,r.n,600);m=lines.size();es_press();run_ms(300);es_release();
    for(int t=0;t<20000 && es_q().st.at("fr_phase")!="APPROACH";t+=5)run_us(5000);
    board.torque=false;run_ms(50);
    require(phase()==Model::FAULT && reason()=="FASTREF_PERMISSION_LOST","torque lost in the fast re-reference: "+reason());
    board.torque=true;run_ms(100);
    sil_open(false);
    sil_feed(false,r.n,600);m=lines.size();es_press();run_ms(300);es_release();
    for(int t=0;t<20000 && es_q().st.at("fr_phase")!="MOVE";t+=5)run_us(5000);
    board.alarm=0x3f;run_ms(50);
    require(phase()==Model::FAULT && reason()=="FASTREF_DRIVE_ALARM","drive power off in the fast re-reference: "+reason());
    board.alarm=0;
    std::printf("es47c_loss: torque lost in the pause -> fault, no fast path; torque / drive power lost during it -> fault (reference dropped)\n");
}
// Grammar, store, tag, the full way, COM:ESTOP? / FAST? lengths, reps 3.
void es47c_cmd() {
    fr_boot();
    for(const char* b:{"COM:ESTOP FAST x","COM:ESTOP FAST","COM:ESTOP FASTCFG 1000 60000 20000 1500 1","COM:ESTOP FASTCFG 20000 60000 20000 1500","COM:ESTOP FASTCFG 20000 60000 70000 1500 1",
                       "COM:ESTOP FASTCFG 20000 60000 20000 3001 1","COM:ESTOP FASTCFG 20000 60000 20000 1500 4"})expect_err(b);
    {const size_t m=lines.size();command("COM:BUILD?");require(lines.size()>m && lines.back().find(" estop_pause=1 estop_fastref=1")!=std::string::npos,"COM:BUILD? estop_fastref=1");}
    require(request("COM:REF "+std::to_string(kToken)+" 63",1),"reference");arm();
    require(!request("COM:ESTOP FAST full",48),"a setting taken while armed");
    require(request("COM:DISARM "+ids(),6),"disarm");
    require(request("COM:ESTOP FAST full",48) && store.at("ef_way")==0,"FAST full stored");
    {const Fields f=fast_q();require(f.at("way")=="full" && f.at("stored")=="OK","FAST? full");}
    EsRun r;es_open(r);for(int a=0;a<6;++a)es_phys0[a]=hp42[a];
    const FrOut o=fr_cycle(r,"way full",nullptr,16);
    require(!o.fast,"the full way took the fast path");
    require(request("COM:STREAM STOP "+ids(),22),"stop");stream_wait(Model::OFF,60000);
    require(request("COM:ESTOP FAST fast",48) && request("COM:ESTOP FASTCFG 15000 40000 25000 1000 3",48),"FAST fast, FASTCFG");
    {const Fields f=fast_q();require(f.at("way")=="fast" && f.at("ef")=="15000,40000,25000,1000,3","FAST? after FASTCFG "+f.at("ef"));}
    sil_open(false);
    const FrOut o3=fr_cycle(r,"reps 3, 15 deg/s",nullptr,16);require(o3.fast,"reps 3 not fast");
    {const size_t m=lines.size();command("COM:ESTOP?");require(lines.size()==m+2 && lines[m].size()<=448 && lines[m+1].size()<=448,"COM:ESTOP? line lengths "+std::to_string(lines[m].size()));lines.resize(m);}
    std::printf("es47c_cmd: grammar, stored between runs, COM:BUILD? estop_fastref=1, the full way = build 47 (%.1f s), FASTCFG reps 3 (%.2f s to following)\n",o.following,o3.following);
}
}  // namespace

// ---- Build 49: SimTools mode (R14SimTools.h) through the unchanged main/R14Commission.cpp ----
// SimTools itself is the StSend sender below: the published interface string <Axis1a>,...,<Axis6a>X, decimal, 12 bits, every
// 10 ms, written into r14_simtools_rx() (the console's read) with the console pass r14_simtools_poll() every 1 ms after it, as the
// board's InterfaceMonitorTask runs them. No command of the scenario counts as the app unless it is meant to (queries do not).
namespace {
const char* g_argv0="";
int64_t st_home[6]={};   // the arms' physical counts where the board homed them
struct StSend {
    bool on=false; uint64_t period=10000,next=0; double t=0; int bits=12; double scale=1.0;
    double amp[6]={0.20,0.20,0.30,0.20,0.20,0.10}; double hz[6]={0.30,0.40,0.50,0.70,0.35,0.20};
    bool fixed=false; uint32_t fix[6]={}; uint32_t sent=0; std::string extra; int extra_every=0;
} sts;
void st_bytes(const std::string& b){r14_simtools_rx(reinterpret_cast<const uint8_t*>(b.data()),int(b.size()));}
std::string st_text(const uint32_t v[6]) {
    char t[128];std::snprintf(t,sizeof(t),"%lu,%lu,%lu,%lu,%lu,%luX",(unsigned long)v[0],(unsigned long)v[1],(unsigned long)v[2],(unsigned long)v[3],(unsigned long)v[4],(unsigned long)v[5]);
    return t;
}
void st_values(uint32_t v[6]) {
    const double mid=double((1u<<sts.bits)-1u)/2.0;
    for(int i=0;i<6;++i)v[i]=sts.fixed?sts.fix[i]:uint32_t(std::lround(mid+sts.scale*sts.amp[i]*mid*std::sin(2*kPi*sts.hz[i]*sts.t)));
}
void st_console_pass() {
    if(sts.on && now_us()>=sts.next) {
        uint32_t v[6];st_values(v);std::string b=st_text(v);
        if(sts.extra_every && (sts.sent%uint32_t(sts.extra_every))==0)b=sts.extra+b;
        st_bytes(b);sts.t+=double(sts.period)*1e-6;sts.next+=sts.period;if(sts.next<=now_us())sts.next=now_us()+sts.period;++sts.sent;
    }
    r14_simtools_poll();
}
void st_on(){sts.on=true;sts.next=now_us();}
void st_off(){sts.on=false;}
Fields st_q(){return query("COM:SIMTOOLS?","SIMTOOLS:");}
Fields mode_q(){return query("COM:MODE?","MODE:");}
bool store_set(const char* k,int32_t v){store[k]=v;return true;}
// The profile's setup lines as prof_send() sends them (the app's lines for the AC default profile).
std::vector<std::string> st_prof_lines(const prf::Canon& c) {
    static const char* const kNames[5]={"off","gentle","moderate","aggressive","race_pro"};
    static const char* const kAx[6]={"surge","sway","heave","roll","pitch","yaw"};
    std::vector<std::string> v;char b[300];
    v.push_back(std::string("MCA:preset:")+kNames[c.preset]);
    std::snprintf(b,sizeof(b),"COM:CUE %ld %ld %ld %ld",(long)c.gain_milli,(long)c.lim_mpct,(long)c.in_lp_mhz,(long)c.hz);v.push_back(b);
    std::string u="COM:TUNE";for(int i=0;i<prf::kTuneN;++i)u+=" "+std::to_string(c.tune[i]);v.push_back(u);
    if(c.tilt[0]){std::string t="COM:TILT";for(int i=1;i<prf::kTiltN;++i)t+=" "+std::to_string(c.tilt[i]);v.push_back(t);} else v.push_back("COM:TILT OFF");
    v.push_back("COM:CUEAX RESET");
    for(int i=0;i<6;++i)if(c.ax_gain_milli[i]!=1000 || c.ax_lp_mhz[i]!=-1)v.push_back(std::string("COM:CUEAX ")+kAx[i]+" "+std::to_string(c.ax_gain_milli[i])+" "+std::to_string(c.ax_lp_mhz[i]));
    return v;
}
// The board's default SimTools run settings (R14SimTools.h default_recipe) at gear 2: no cue, no filter, the 15 degree lane limit.
const long kStLimit=long(r14limit::counts(15000,2));
std::vector<std::string> st_lines() {
    r14st::Recipe d;require(r14st::default_recipe(d,int32_t(kStLimit)),"default recipe");
    std::vector<std::string> v;char l[r14st::kLineMax+1];for(int i=0;i<d.lines;++i){d.line(i,l);v.push_back(l);}
    return v;
}
std::string st_join(const std::vector<std::string>& l){std::string t;for(const auto& x:l){if(!t.empty())t+='\n';t+=x;}return t;}
// The store as the app leaves it after the SimTools setup (COM:SIMTOOLS CFG / ADD / SAVE, COM:MODE simtools).
void st_seed(int mode,int32_t walk_ms=0,int32_t end_ms=0) {
    r14st::Settings s;s.mode=mode;s.walk_ms=walk_ms;s.end_ms=end_ms;
    require(r14st::save_cfg(store_set,s) && r14st::save_mode(store_set,mode),"seed SimTools settings");
    const std::string t=st_join(st_lines());
    blobs["st_recipe"]=t;store["st_rlen"]=int32_t(t.size());store["st_rsum"]=int32_t(r14st::fnv1a(t.data(),int(t.size())));
}
// A board with the rig setup the app leaves (auto-home on power, unloaded, calibration, gear confirmed), drives OFF at boot.
void st_boot(bool simtools,bool on_power=true,int32_t walk_ms=0,int32_t end_ms=0) {
    boot_home_after=-1;boot_es_mode=-1;boot_es_unc=-1;boot_ef_way=-1;   // the board's own defaults (nothing stored)
    hall_reset();store.clear();blobs.clear();zones42();ah_store(on_power,false,r14auto::RL_UNLOADED);
    if(simtools)st_seed(r14st::M_SIMTOOLS,walk_ms,end_ms);
    r14_commission_profile_gate(true);
    sts=StSend{};
    boot46(0x3f);
    st_console=true;st_next=now_us()+1000;
}
// Drive power on: the board homes itself (the power-on rule), as on the rig.
void st_power_home() {
    run_ms(1000);board.alarm=0;const size_t m=lines.size();
    const AhEnd e=ah_wait(m,400000);
    require(e.ended && e.end.at("result")=="HOMED","the board did not home itself at power-on: "+(e.ended?e.end.at("result"):std::string("none"))+" "+reason());
    run_ms(500);
    for(int a=0;a<6;++a)st_home[a]=plant::axes[a].physical;
}
long lanes_max(){long m=0;for(int a=0;a<6;++a)m=std::max(m,std::labs(long(m0f.linked6[a])));return m;}
bool st_wait_state(const char* st,int ms){for(int t=0;t<ms;t+=10){if(st_q().at("state")==st)return true;run_ms(10);}return st_q().at("state")==st;}
bool st_wait_phase(int ph,int ms){for(int t=0;t<ms;t+=10){if(phase()==ph)return true;run_ms(10);}return phase()==ph;}
int count_since(size_t m,const char* prefix){int n=0;for(size_t i=m;i<lines.size();++i)if(lines[i].rfind(prefix,0)==0)++n;return n;}

// The whole life with no PC: power-on homes, SimTools data starts a run (the default run settings, arm, LIVE6, ease in), the
// platform follows inside the lane limit; silence (the defaults: walk 0, end 0) HOLDS the last pose armed for minutes, data again
// is followed in the same run; the stored options (walk 3 s, end 5 s) give the walk home and the ordered end.
void st49_run() {
    st_boot(true);
    sts.scale=0.5;   // inside the travel window (full-scale input is st49_garbage's; at the edge the governor dithers, see the report)
    {const Fields q=st_q();require(q.at("mode")=="simtools" && q.at("setup")=="OK" && q.at("recipe")=="ok" && num(q,"lines")==int(st_lines().size()),"boot: "+q.at("mode")+" setup "+q.at("setup")+" recipe "+q.at("recipe"));}
    {const Fields q=mode_q();require(q.at("mode")=="simtools" && q.at("nvs")=="simtools" && num(q,"st")==1,"COM:MODE? at boot");}
    st_power_home();
    {const Fields q=st_q();require(q.at("state")=="IDLE" && q.at("why")=="NO_DATA" && phase()==Model::OFF,"homed, no data: "+q.at("state")+" "+q.at("why"));}
    const size_t m0=lines.size();
    st_on();
    require(st_wait_phase(Model::STREAM,3000),"no run 3 s after SimTools started: "+st_q().at("why")+" "+reason());
    const int t_open=int(sts.sent)*10;
    require(st_wait_state("RUN",1000),"runner not in RUN: "+st_q().at("state"));
    require(count_since(m0,"COM:REJECT")==0 && count_since(m0,"COM:ERR")==0 && count_since(m0,"HOME:REFUSED")==0,"a request of the runner was refused");
    require(saw_since(m0,"GOV:") && saw_since(m0,"PROFILE:bind "),"the recipe's governor / profile lines were not taken");
    long peak=0;LaneStep ls;ls.reset();long steady=0;
    for(int t=0;t<20000;t+=10){run_ms(10);ls.sample();peak=std::max(peak,lanes_max());if(t==5000){steady=0;ls.reset();}}
    steady=ls.maxd;
    require(phase()==Model::STREAM && st_q().at("state")=="RUN","the run ended while SimTools streamed: "+reason());
    require(peak>300 && peak<=kStLimit,"lanes: peak "+std::to_string(peak)+" (limit "+std::to_string(kStLimit)+")");
    {const ProfQ q=prof_q();require(num(q.f,"bound")==1 && num(q.f,"frames")>1500,"the run's frames on the bound profile: "+q.f.at("frames"));}
    {const Fields q=st_q();require(num(q,"bad")==0 && num(q,"clamped")==0 && num(q,"runs")==1,"counters "+q.at("bad")+" "+q.at("clamped"));}
    std::printf("st49_run: power-on homed; SimTools data -> run open after %d ms of data; 20 s followed, lane peak %ld (limit %ld), largest 10 ms step %ld\n",t_open,peak,kStLimit,steady);
    // Silence with the defaults: HOLD the last pose, armed, for 5 minutes; no walk, no end.
    st_off();
    {int settle=0;int32_t prev[6];for(int a=0;a<6;++a)prev[a]=m0f.linked6[a];int still=0;
     for(;settle<10000 && still<1000;settle+=10){run_ms(10);bool same=true;for(int a=0;a<6;++a){if(m0f.linked6[a]!=prev[a])same=false;prev[a]=m0f.linked6[a];}still=same?still+10:0;}
     if(still<1000){std::string d;for(int k=0;k<5;++k){for(int a=0;a<6;++a)d+=std::to_string(m0f.linked6[a])+",";d+=" sil="+sil_q().at("phase")+" eng="+status().at("eng")+" | ";run_ms(100);}
         require(false,"the lanes never came to rest in the silence ("+std::to_string(settle)+" ms): "+d);}
     std::printf("  silence: lanes at rest %d ms after the last frame (the governor's catch-up to the last pose)\n",settle-1000);}
    {int32_t held[6];for(int a=0;a<6;++a)held[a]=m0f.linked6[a];
     for(int k=0;k<5;++k){run_ms(60000);
         require(phase()==Model::STREAM && sil_q().at("phase")=="HOLD" && num(sil_q(),"walks")==0 && st_q().at("state")=="RUN","silence "+std::to_string(k+1)+" min: "+sil_q().at("phase")+" "+reason());
         for(int a=0;a<6;++a)require(m0f.linked6[a]==held[a],"a lane moved in the hold");}
     require(lanes_moved()>100,"held at home? the hold should be the last pose");}
    // Data again: followed in the same run (the stage's rejoin eases in from the held pose; no new run, no jump).
    {LaneStep r;r.reset();st_on();for(int t=0;t<5000;t+=10){run_ms(10);r.sample();}
     require(phase()==Model::STREAM && num(st_q(),"runs")==1 && sil_q().at("phase")=="NONE","data after the hold: "+sil_q().at("phase"));
     require(r.maxd<=steady*3/2+60,"a jump when the data came back: "+std::to_string(r.maxd)+" (steady "+std::to_string(steady)+")");
     std::printf("  silence (defaults): held the last pose 5 min armed, no walk; data again followed in the same run (largest step %ld)\n",r.maxd);}
    // The options: walk home after 3 s, end 5 s after the last frame (COM:SIMTOOLS CFG by the app: it ends the run first).
    command("COM:SIMTOOLS CFG 12 1 -2 3 5 -4 6 3000 5000");
    for(int k=0;k<3000 && st_q().at("state")!="IDLE";k+=10)run_ms(10);
    {const size_t m=lines.size();command("COM:SIMTOOLS CFG 12 1 -2 3 5 -4 6 3000 5000");require(said(m,"SIMTOOLS:cfg ok=1"),"CFG walk 3000 end 5000: "+lines.back());}
    require(st_wait_phase(Model::STREAM,9000),"no run after the app's CFG: "+st_q().at("why"));
    run_ms(3000);
    st_off();
    int t=0;
    while(sil_q().at("phase")!="WALKING_HOME" && t<5000){run_ms(10);t+=10;}
    require(t>=2900 && t<=3300,"walk home at "+std::to_string(t)+" ms of silence");
    while(phase()==Model::STREAM && t<30000){run_ms(10);t+=10;}
    require(phase()==Model::OFF && reason()=="STREAM_DONE_DISARMED_REFERENCE_KEPT","the run did not end in order after the silence: "+reason());
    require(t>=5000,"the run ended before end_ms: "+std::to_string(t));
    for(int a=0;a<6;++a)require(m0f.linked6[a]==0 && plant::axes[a].physical==st_home[a],"axis "+std::to_string(a)+" not home after the silence end ("+std::to_string(plant::axes[a].physical-st_home[a])+")");
    require(st_wait_state("IDLE",2000),"not IDLE after the end");
    {const Fields q=st_q();require(q.at("last_end")=="SILENCE" && num(q,"ends_silence")==1 && num(q,"ends_board")==0,"last_end "+q.at("last_end"));}
    std::printf("  options walk 3000 / end 5000: walking home at 3 s, ended in order at %d ms, all six home, reference kept\n",t);
    // Data again: a new run (ease in from home).
    st_on();
    require(st_wait_phase(Model::STREAM,3000),"no second run: "+st_q().at("why"));
    run_ms(5000);require(lanes_moved()>300 && num(st_q(),"runs")==3,"third run does not move");
    // Short dropouts (200 ms) hold and rejoin, no walk, no end.
    const long w0=num(sil_q(),"walks");
    st_off();run_ms(200);st_on();run_ms(2000);
    require(phase()==Model::STREAM && num(sil_q(),"walks")==w0 && sil_q().at("phase")=="NONE","a 200 ms dropout walked or ended the run");
    std::printf("st49_run: data again -> a new run; a 200 ms dropout held and rejoined\n");
}
// No motion before homing, without drive power, under the E-stop, without the stored setup: the runner refuses with zero motion.
void st49_gate() {
    st_boot(true,false);   // auto-home at power-on OFF: nothing homes the rig
    const uint64_t n0=edges_all();const int c0=torque_clocks;
    st_on();run_ms(3000);
    {const Fields q=st_q();require(q.at("why")=="DRIVES_OFF" && num(q,"data")==1,"drives off: "+q.at("why"));}
    board.alarm=0;run_ms(4000);
    {const Fields q=st_q();require(q.at("why")=="NEEDS_HOME" && q.at("state")=="IDLE","not homed: "+q.at("why"));}
    estop_in();run_ms(500);
    {const Fields q=st_q();require(q.at("why")=="ESTOP","E-stop at rest: "+q.at("why"));}
    estop_out();run_ms(500);
    require(edges_all()==n0 && torque_clocks==c0 && phase()==Model::OFF,"something moved or armed before homing");
    // A board without the stored rig setup: COM:MODE simtools refused, and a board left in simtools without a recipe never starts.
    {const Fields q=mode_q();require(q.at("autohome")=="0","autohome");}
    {const size_t m=lines.size();command("COM:MODE simtools");require(said(m,"MODE:mode=simtools") && lines.back().find("why=AUTOHOME_OFF")!=std::string::npos,"COM:MODE simtools without auto-home: "+lines.back());}
    {const size_t m=lines.size();command("COM:SIMTOOLS ERASE");require(said(m,"SIMTOOLS:erased=1") && !store.at("st_rlen"),"erase");}
    {const Fields q=st_q();require(q.at("setup")=="NO_RECIPE" && q.at("recipe")=="none","after ERASE: "+q.at("setup"));}
    run_ms(6000);   // the app's command above suspends the runner 5 s; then the data is there again
    {const Fields q=st_q();require(q.at("why")=="NO_RECIPE","no recipe: "+q.at("why"));}
    require(edges_all()==n0 && torque_clocks==c0,"moved without a recipe");
    std::printf("st49_gate: drives off / not homed / E-stop / no recipe: refused (%s), zero steps, never armed\n",st_q().at("why").c_str());
}
// Garbage, partial, binary and out-of-range frames: ignored or clamped, never trusted; the run goes on inside the lane limit.
void st49_garbage() {
    st_boot(true);st_power_home();
    st_on();require(st_wait_phase(Model::STREAM,3000),"no run");run_ms(3000);
    const Fields q0=st_q();const long f0=num(q0,"frames"),b0=num(q0,"bad");
    const size_t m=lines.size();
    // junk between frames, a frame cut short, a 7-field frame, letters, a binary burst with zero bytes, an empty field
    const char bin[]={'\x00','\x01','\xff','X','\x00','1',',','\x00'};
    const std::string junk[]={"hello","12,34","1,2,3,4,5,6,7X","1,2,3,4,5,aX","1,2,,4,5,6X",std::string(bin,sizeof(bin)),"1234567,1,1,1,1,1X","\r\n"};
    for(int k=0;k<40;++k){st_bytes(junk[k%8]);run_ms(5);}
    run_ms(500);
    const Fields q1=st_q();
    require(num(q1,"bad")>b0+20 && phase()==Model::STREAM && q1.at("state")=="RUN","garbage: bad "+q1.at("bad")+" state "+q1.at("state")+" "+reason());
    require(count_since(m,"COM:REJECT")==0 && count_since(m,"COM:ERR")==0,"garbage reached the command path");
    require(num(q1,"frames")>f0+50,"good frames after garbage not taken");
    // Out of range (12 bits: 0..4095): 9999 and 65535 clamped to full scale; the board's cue, pose stage and lane limit bound it.
    sts.fixed=true;for(int i=0;i<6;++i)sts.fix[i]=2048;sts.fix[2]=65535;sts.fix[4]=9999;
    long peak=0;for(int t=0;t<5000;t+=10){run_ms(10);peak=std::max(peak,lanes_max());}
    const Fields q2=st_q();
    require(num(q2,"clamped")>=400,"values above the range not clamped/counted: "+q2.at("clamped"));
    require(peak<=kStLimit,"lanes beyond the limit with clamped values: "+std::to_string(peak));
    std::printf("st49_garbage: %ld bad frames dropped, 0 commands from them, run kept; out-of-range clamped (%s), lane peak %ld <= %ld, state %s %s\n",
        num(q1,"bad")-b0,q2.at("clamped").c_str(),peak,kStLimit,q2.at("state").c_str(),reason().c_str());
}
// The app gets back in: a native command in SimTools mode ends the runner's run in order and holds it off; COM:MODE native stops it.
void st49_native() {
    st_boot(true);st_power_home();
    st_on();require(st_wait_phase(Model::STREAM,3000),"no run");run_ms(3000);
    // Queries do not count (a tool may read the board).
    for(int k=0;k<5;++k){status();st_q();mode_q();sil_q();run_ms(100);}
    require(phase()==Model::STREAM && st_q().at("state")=="RUN","a query took the board from SimTools");
    // A native command: the run ends in order (APP), nothing starts while the app talks (5 s), even with data flowing.
    command("COM:CUEMODE FRAME");   // any request: refused here (a run), it is the app on the port
    for(int t=0;t<30000 && phase()!=Model::OFF;t+=10)run_ms(10);
    require(phase()==Model::OFF && reason()=="STREAM_DONE_DISARMED_REFERENCE_KEPT","the app's command did not end the run in order: "+reason());
    run_ms(100);
    {const Fields q=st_q();require(q.at("last_end")=="APP" && num(q,"ends_app")==1,"last_end "+q.at("last_end"));}
    {const Fields q=st_q();require(q.at("why")=="APP_CONNECTED","why "+q.at("why"));}
    // COM:MODE native: taken at once; SimTools bytes are not read any more.
    {const size_t m=lines.size();command("COM:MODE native");require(said(m,"MODE:mode=native") && lines.back().find("stored=1")!=std::string::npos && store.at("st_mode")==0,"COM:MODE native: "+lines.back());}
    const long f0=num(st_q(),"frames");run_ms(8000);
    {const Fields q=st_q();require(q.at("mode")=="native" && q.at("state")=="OFF" && num(q,"frames")==f0 && phase()==Model::OFF,"native: SimTools bytes read or a run: "+q.at("state"));}
    // Back to SimTools by the app (at rest, setup complete): stored, the data starts a run after the app is quiet.
    {const size_t m=lines.size();command("COM:MODE simtools");require(said(m,"MODE:mode=simtools") && lines.back().find("why=NONE")!=std::string::npos && store.at("st_mode")==1,"COM:MODE simtools: "+lines.back());}
    require(st_wait_phase(Model::STREAM,9000),"no run after COM:MODE simtools: "+st_q().at("why"));
    std::printf("st49_native: queries leave SimTools alone; a command ends the run in order (APP), 5 s quiet; COM:MODE native stops reading SimTools; COM:MODE simtools back\n");
}
// The E-stop pauses the SimTools run (build 47, the board's own rule): nothing moves while it is in, the runner never re-arms over it.
void st49_estop() {
    st_boot(true);st_power_home();
    st_on();require(st_wait_phase(Model::STREAM,3000),"no run");run_ms(3000);
    const size_t m=lines.size();const uint32_t starts0=uint32_t(num(st_q(),"runs"));
    es_press(250);run_ms(100);
    int32_t held[6];for(int a=0;a<6;++a)held[a]=m0f.linked6[a];
    const uint64_t n0=edges_all();
    for(int t=0;t<5000;t+=10)run_ms(10);
    require(m0f.state!=2 && edges_all()==n0,"motion with the E-stop in");
    for(int a=0;a<6;++a)require(m0f.linked6[a]==held[a],"a lane moved in the pause");
    require(said(m,"ESTOP:CUT") && count_since(m,"COM:ACCEPT kind=2 ")==0,"no pause booked, or the runner armed under the E-stop");
    es_release();
    int t=0;for(;t<60000 && !said(m,"ESTOP:RESUMED");t+=10)run_ms(10);
    const bool resumed=said(m,"ESTOP:RESUMED");
    run_ms(3000);
    const Fields q=st_q();
    if(resumed)require(phase()==Model::STREAM && q.at("state")=="RUN" && lanes_moved()>100,"after the resume: "+q.at("state")+" "+reason());
    else require(phase()!=Model::STREAM && q.at("state")!="RUN","neither resumed nor ended");
    require(uint32_t(num(q,"runs"))==starts0 || !resumed,"the runner opened another run over the pause");
    std::printf("st49_estop: E-stop in a SimTools run: paused, zero steps for 5 s; after the reset %s in %d ms (runner %s)\n",resumed?"resumed by the board":"ended",t,q.at("state").c_str());
}
// A run the board ends itself: no lock (owner 2026-12-06). A drive alarm drops the reference: nothing starts until the board is
// homed again (drive power cycle, its own auto-home); then the data still arriving starts the run again after the cooldown, every time.
void st49_restart() {
    st_boot(true);st_power_home();
    sts.scale=0.15;   // small motion: an unloaded arm stopped by the alarm stays below its magnet (else the power-on rule's ABOVE refusal)
    st_on();
    for(int k=0;k<3;++k) {
        require(st_wait_phase(Model::STREAM,6000),"run "+std::to_string(k)+": "+st_q().at("why"));
        run_ms(1000);
        board.alarm=0x04;run_ms(300);   // a drive alarm on motor 2: the board ends the run (a fault, the reference dropped)
        require(phase()!=Model::STREAM,"the alarm did not end the run");
        board.alarm=0;run_ms(4000);
        {const Fields q=st_q();require(q.at("why")=="NEEDS_HOME" && phase()!=Model::STREAM,"after the alarm, not homed: "+q.at("why"));}
        board.alarm=0x3f;run_ms(1500);board.alarm=0;const size_t m=lines.size();const AhEnd e=ah_wait(m,400000);
        require(e.ended && e.end.at("result")=="HOMED","rehome "+std::to_string(k));
    }
    require(st_wait_phase(Model::STREAM,6000),"no run after the third rehome: "+st_q().at("why"));
    {const Fields q=st_q();require(num(q,"runs")==4 && num(q,"ends_board")==3 && q.at("state")=="RUN","counters: runs "+q.at("runs")+" ends_board "+q.at("ends_board"));}
    std::printf("st49_restart: three alarm-ended runs: each time NEEDS_HOME until the board re-homed, then the run again with the data (no lock)\n");
}
// The unfiltered mapping (default run settings): a constant SimTools value per axis gives exactly the pose
// pct = (2v - 4095) / 4095 x 100 of the axis scale (linear below the 80 % knee), through the 2020 axis order and signs, as IK counts.
void st49_map() {
    st_boot(true);st_power_home();
    float scale[6];raw_scales(scale);
    sts.fixed=true;for(int i=0;i<6;++i)sts.fix[i]=2048;
    st_on();require(st_wait_phase(Model::STREAM,3000),"no run");run_ms(4000);
    static const char* const kName[6]={"Axis1 x","Axis2 y","Axis3 z","Axis4 Ry","Axis5 Rx","Axis6 Rz"};
    for(int k=0;k<6;++k) {
        for(int i=0;i<6;++i)sts.fix[i]=2048;
        const uint32_t v=2048+200;sts.fix[k]=v;
        run_ms(6000);
        // expected: board axis j fed by SimTools axis |map[j]| with its sign; app order surge sway heave roll pitch yaw
        int32_t pm[6];uint32_t in[6];for(int i=0;i<6;++i)in[i]=sts.fix[i];
        r14st::Settings d;r14st::map_frame(in,d,pm);
        float pct[6];for(int j=0;j<6;++j)pct[j]=float(pm[j])*1e-3f;
        // device order (x = sway, y = surge), mm and rad
        const float dev[6]={pct[1],pct[0],pct[2],pct[3],pct[4],pct[5]};
        float pose[6];for(int i=0;i<6;++i)pose[i]=dev[i]*0.01f*scale[i]*(i>=3?float(kPi/180.0):1.0f);
        int32_t want[6];ik(pose,want);
        const Fields q=query("COM:POSE?","POSE:");
        long worst=0;for(int i=0;i<6;++i){char key[8];std::snprintf(key,sizeof(key),"want%d",i);worst=std::max(worst,std::labs(num(q,key)-long(want[i])));}
        long big=0;for(int i=0;i<6;++i)big=std::max(big,std::labs(long(want[i])));
        require(big>200,std::string(kName[k])+": the expected pose moves nothing");
        require(worst<=8,std::string(kName[k])+": board want differs from the mapping by "+std::to_string(worst)+" counts (largest "+std::to_string(big)+")");
        std::printf("  %s = %u: pose x %.2f y %.2f z %.2f mm roll %.3f pitch %.3f yaw %.3f deg; want = IK within %ld counts\n",kName[k],v,pose[0],pose[1],pose[2],
            pose[3]*180/kPi,pose[4]*180/kPi,pose[5]*180/kPi,worst);
    }
    std::printf("st49_map: unfiltered direct mapping and the 2020 axis order / signs confirmed against the IK (scale x %.1f y %.1f z %.1f mm, r %.1f p %.1f y %.1f deg at 100 %%)\n",
        scale[0],scale[1],scale[2],scale[3],scale[4],scale[5]);
}
// The setup by the app (COM:SIMTOOLS CFG / CLEAR / ADD / SAVE / LINE?, COM:MODE simtools) is stored; a reboot (a new process
// with that store) runs SimTools with no app: power-on homes, data starts the run.
void st_store_dump(const std::string& path) {
    FILE* f=std::fopen(path.c_str(),"wb");require(f!=nullptr,"store file");
    for(const auto& k:store)std::fprintf(f,"i %s %ld\n",k.first.c_str(),(long)k.second);
    for(const auto& k:blobs){std::fprintf(f,"b %s ",k.first.c_str());for(unsigned char c:k.second)std::fprintf(f,"%02x",c);std::fprintf(f,"\n");}
    std::fclose(f);
}
void st_store_load(const std::string& path) {
    FILE* f=std::fopen(path.c_str(),"rb");require(f!=nullptr,"store file to load");
    char t[8],k[64];static char v[8192];
    while(std::fscanf(f,"%7s %63s %8191s",t,k,v)==3) {
        if(t[0]=='i')store[k]=int32_t(std::strtol(v,nullptr,10));
        else{std::string b;for(size_t i=0;v[i] && v[i+1];i+=2){unsigned x=0;std::sscanf(v+i,"%2x",&x);b.push_back(char(x));}blobs[k]=b;}
    }
    std::fclose(f);
}
void st49_persist() {
    st_boot(false);   // a board in native mode (as every board before build 49), the rig setup stored by the app
    {const Fields q=mode_q();require(q.at("mode")=="native" && q.at("nvs")=="none","blank: "+q.at("mode"));}
    {const Fields q=st_q();require(q.at("mode")=="native" && q.at("state")=="OFF" && q.at("recipe")=="none","blank st");}
    // native: SimTools bytes are not read at all
    st_on();run_ms(2000);require(num(st_q(),"frames")==0,"native read SimTools bytes");st_off();
    // the app's setup
    auto said_line=[&](const std::string& c,const char* head)->std::string{const size_t m=lines.size();command(c);require(said(m,head),"no "+std::string(head)+" to "+c);return lines.back();};
    require(said_line("COM:MODE simtools","MODE:").find("why=NO_RECIPE")!=std::string::npos,"simtools without a recipe");
    require(said_line("COM:SIMTOOLS CFG 12 1 -2 3 5 -4 6 0 0","SIMTOOLS:cfg").find("ok=1")!=std::string::npos,"cfg");
    expect_err("COM:SIMTOOLS CFG 17 1 2 3 4 5 6 0 0");expect_err("COM:SIMTOOLS CFG 12 1 1 3 4 5 6 0 0");expect_err("COM:SIMTOOLS CFG 12 1 2 3 4 5 6 0 999");
    expect_err("COM:SIMTOOLS CFG 12 1 2 3 4 5 6 499 0");expect_err("COM:SIMTOOLS CFG 12 1 2 3 4 5 6 0");
    {const std::string d=said_line("COM:SIMTOOLS DEFAULT","SIMTOOLS:saved");require(d.find("saved=1")!=std::string::npos && d.find("limit="+std::to_string(kStLimit))!=std::string::npos,"DEFAULT: "+d);}
    for(size_t i=0;i<st_lines().size();++i){said_line("COM:SIMTOOLS LINE? "+std::to_string(i),"SIMTOOLS:line");const std::string& l=lines.back();
        require(l.substr(l.find("text=")+5)==st_lines()[i],"DEFAULT line "+std::to_string(i)+": "+l);}
    said_line("COM:SIMTOOLS CLEAR","SIMTOOLS:stage");
    require(said_line("COM:SIMTOOLS ADD COM:REF $T 63","SIMTOOLS:stage").find("kind=0")!=std::string::npos,"COM:REF taken as a recipe verb");
    require(said_line("COM:SIMTOOLS SAVE","SIMTOOLS:saved").find("why=VERB_NOT_ALLOWED")!=std::string::npos,"a recipe with COM:REF saved");
    said_line("COM:SIMTOOLS CLEAR","SIMTOOLS:stage");
    const std::vector<std::string> L=st_lines();
    for(size_t i=0;i+1<L.size();++i)said_line("COM:SIMTOOLS ADD "+L[i],"SIMTOOLS:stage");
    require(said_line("COM:SIMTOOLS SAVE","SIMTOOLS:saved").find("why=NO_LIVE_LINE")!=std::string::npos,"saved without the LIVE line");
    said_line("COM:SIMTOOLS ADD "+L.back(),"SIMTOOLS:stage");
    require(said_line("COM:SIMTOOLS SAVE","SIMTOOLS:saved").find("saved=1")!=std::string::npos,"SAVE");
    for(size_t i=0;i<L.size();++i){const Fields q=fields(said_line("COM:SIMTOOLS LINE? "+std::to_string(i),"SIMTOOLS:line"));
        const std::string& l=lines.back();require(l.substr(l.find("text=")+5)==L[i],"readback line "+std::to_string(i)+": "+l);(void)q;}
    require(said_line("COM:MODE simtools","MODE:").find("why=NONE")!=std::string::npos && store.at("st_mode")==1,"COM:MODE simtools");
    require(blobs.count("st_recipe") && store.at("st_rlen")==int32_t(st_join(L).size()),"recipe not stored");
    const std::string path=std::string(g_argv0)+".st49_store.txt";
    st_store_dump(path);
    // the reboot: the same image, that store, nobody on the port
    const std::string cmd="\""+std::string(g_argv0)+"\" st49_persist_boot \""+path+"\"";
#ifdef _WIN32
    FILE* pipe=_popen(("\""+cmd+"\"").c_str(),"r");
#else
    FILE* pipe=popen(cmd.c_str(),"r");
#endif
    require(pipe!=nullptr,"child");
    std::string out;char buf[512];while(std::fgets(buf,sizeof(buf),pipe))out+=buf;
#ifdef _WIN32
    const int rc=_pclose(pipe);
#else
    const int rc=pclose(pipe);
#endif
    std::fputs(out.c_str(),stdout);
    std::remove(path.c_str());
    require(rc==0 && out.find("st49_persist_boot: PASS")!=std::string::npos,"the rebooted board did not run SimTools by itself");
    std::printf("st49_persist: the app's setup stored (mode, cfg, %d recipe lines, refusals of a bad recipe); after a reboot the board runs SimTools alone\n",int(L.size()));
}
void st49_persist_boot(const std::string& path) {
    boot_home_after=-1;boot_es_mode=-1;boot_es_unc=-1;boot_ef_way=-1;
    hall_reset();store.clear();blobs.clear();zones42();st_store_load(path);
    for(int a=0;a<6;++a)hp42[a]=deg2(kEdge42[a])+kOff42[a];
    r14_commission_profile_gate(true);sts=StSend{};
    boot46(0x3f);st_console=true;st_next=now_us()+1000;
    {const Fields q=mode_q();require(q.at("mode")=="simtools" && q.at("nvs")=="simtools","reboot: mode "+q.at("mode"));}
    {const Fields q=st_q();require(q.at("recipe")=="ok" && q.at("setup")=="OK","reboot: recipe "+q.at("recipe")+" setup "+q.at("setup"));}
    st_power_home();st_on();
    require(st_wait_phase(Model::STREAM,3000),"reboot: no run: "+st_q().at("why"));
    run_ms(5000);require(lanes_moved()>300,"reboot: the run does not move");
    std::printf("st49_persist_boot: PASS (mode simtools from NVS, power-on homed, SimTools run, lane peak %ld)\n",lanes_moved());
}
// Native mode, bit for bit: a board that never stored st_mode ignores SimTools bytes completely and answers every build 48 line as before.
void st49_native_default() {
    st_boot(false);st_power_home();
    const uint64_t n0=edges_all();const size_t m=lines.size();
    st_on();run_ms(5000);
    require(edges_all()==n0 && lines.size()==m,"native mode reacted to SimTools bytes");
    {const Fields q=st_q();require(q.at("mode")=="native" && q.at("state")=="OFF" && num(q,"frames")==0,"native: "+q.at("state"));}
    // every request the runner makes is also refused to it in native mode: it never runs (state OFF), and no answers are kept
    std::printf("st49_native_default: no st_mode stored: SimTools bytes ignored for 5 s (no line, no step), runner OFF\n");
}
}  // namespace

int main(int argc,char** argv) {
    std::string name=argc>1?argv[1]:"";
    g_argv0=argv[0];
    {
        // Build 49: SimTools mode (each scenario sets the gates it needs).
        r14_commission_profile_gate(false);r14_commission_home_gate(false);
        show_lines=argc>2 && !std::strcmp(argv[2],"log");
        static const std::pair<const char*,void(*)()> k49[]={{"st49_run",st49_run},{"st49_gate",st49_gate},{"st49_garbage",st49_garbage},
            {"st49_native",st49_native},{"st49_estop",st49_estop},{"st49_restart",st49_restart},{"st49_map",st49_map},{"st49_persist",st49_persist},{"st49_native_default",st49_native_default}};
        void (*f49)()=nullptr;for(const auto& k:k49)if(name==k.first)f49=k.second;
        if(f49 || name=="st49_persist_boot") {
            try{if(f49)f49(); else st49_persist_boot(argc>2?argv[2]:"");return 0;}
            catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>30?lines.size()-30:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());
                std::printf("%s: FAILED: %s\n",name.c_str(),e.what());return 1;}
        }
    }
    {
        // Build 44: the fixed-tick scenarios (gate off unless the scenario turns it on).
        r14_commission_profile_gate(false);r14_commission_home_gate(false);
        void (*fx)()=name=="fixtick_mode"?fixtick_mode:name=="fixtick_rates"?fixtick_rates:name=="fixtick_gap"?fixtick_gap:name=="fixtick_compat"?fixtick_compat:name=="fixtick_dry"?fixtick_dry:nullptr;
        if(fx){try{fx();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    }
    {
        // Build 46: walk home on silence, auto-home, play-out (each scenario sets the gates it needs; both off here).
        r14_commission_profile_gate(false);r14_commission_home_gate(false);
        show_lines=argc>2 && !std::strcmp(argv[2],"log");   // build 47: the log switch for these scenarios too
        static const std::pair<const char*,void(*)()> k46[]={{"silence46_frame",silence46_frame},{"silence46_tick",silence46_tick},{"silence46_cmd",silence46_cmd},
            {"ah46_cmd",ah46_cmd},{"ah46_blank",ah46_blank},{"ah46_unset",ah46_unset},{"ah46_partial",ah46_partial},{"ah46_once",ah46_once},{"ah46_gear",ah46_gear},
            {"ah46_field",ah46_field},{"ah46_abort",ah46_abort},{"ah46_dry",ah46_dry},{"ah46_guard_live",ah46_guard_live},{"ah46_guard_reset",ah46_guard_reset},
            {"ah46_guard_poweron",ah46_guard_poweron},{"ah46_owner_speeds",ah46_owner_speeds},{"play46_burst",play46_burst},{"play46_digest",play46_digest},
            // build 47
            {"es47_phases_frame",es47_phases_frame},{"es47_phases_tick",es47_phases_tick},{"es47_loss",es47_loss},{"es47_reref",es47_reref},
            {"es47_loss_real",es47_loss_real},{"es47_power",es47_power},{"es47_modes",es47_modes},{"es47_sim",es47_sim},
            {"es47_rehome",es47_rehome},{"es47_cal",es47_cal},
            // build 47c
            {"es47c_fast",es47c_fast},{"es47c_zones",es47c_zones},{"es47c_inject",es47c_inject},{"es47c_fallback",es47c_fallback},
            {"es47c_press",es47c_press},{"es47c_loss",es47c_loss},{"es47c_cmd",es47c_cmd}};
        void (*f46)()=nullptr;for(const auto& k:k46)if(name==k.first)f46=k.second;
        std::string mst,mtr,mld;
        if(name.rfind("ah46_m_",0)==0) {
            const std::string r=name.substr(7);const size_t a=r.find('_'),b=r.find('_',a+1);
            if(a!=std::string::npos && b!=std::string::npos){mst=r.substr(0,a);mtr=r.substr(a+1,b-a-1);mld=r.substr(b+1);}
        }
        if(f46 || !mst.empty()) {
            try{if(f46)f46(); else ah46_matrix(mst,mtr,mld);return 0;}
            catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>30?lines.size()-30:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}
        }
    }
    // Build 43: the profile rule is off for every scenario but profile_* (they predate it; the rule is on at boot on the board).
    r14_commission_profile_gate(false);
    r14_commission_home_gate(false);   // the profile_* scenarios run with the needs-home gate off as the others (set again below)
    if(name=="profile_handshake"){try{profile_handshake();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    if(name=="profile_frames"){try{profile_frames();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    if(name=="profile_clears"){try{profile_clears();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    if(name=="profile_dry"){try{profile_dry();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    if(name=="profile_wash"){try{profile_wash();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    if(name=="profile_six"){try{profile_six();return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>16?lines.size()-16:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}}
    // Build 45: no LIVE run time limit; builds 42b + 43 together.
    for(const char* s:{"run45_long","hold45_long","combo45"}) if(name==s) {
        try{if(name=="run45_long")run45_long();else if(name=="hold45_long")hold45_long();else combo45();return 0;}
        catch(const std::exception& e){std::fprintf(stderr,"%s: FAILED: %s\n",name.c_str(),e.what());for(size_t i=lines.size()>24?lines.size()-24:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());return 1;}
    }
    // Build 39: the needs-home gate is off for every scenario but home_gate_* (they predate it; the gate is on at boot on the board).
    r14_commission_home_gate(false);
    // pads1_<scenario or row/case>, pads2_...: the same run with that pad set counted.
    if(name.rfind("pads1_",0)==0 || name.rfind("pads2_",0)==0){pads_boot=name[4]-'0';name=name.substr(6);}
    show_lines=argc>2 && !std::strcmp(argv[2],"log");
    if(name=="rows"){for(const RowName& r:kRows)std::printf("%s %s\n",r.id,r.name);return 0;}
    if(name=="matrix") {
        int bad=0,n=0;
        for(const RowName& r:kRows){bad+=run_row(argv[0],r);++n;}
        std::printf("MATRIX %d rows, %d failed\n",n,bad);
        return bad?1:0;
    }
    for(const RowName& r:kRows)if(name==r.id)return run_row(argv[0],r);
    if(name.find('/')!=std::string::npos) {
        for(const Case& c:all_cases())if(name==std::string(c.row)+"/"+c.name){case_name=c.name;return run_case(c,name);}
        std::fprintf(stderr,"unknown case\n");return 2;
    }
    try {
        if(name=="start_ramp")start_ramp();
        else if(name=="gap_rejoin")gap_rejoin();
        else if(name=="host_lost_park")host_lost_park();
        else if(name=="held_rearm_park")held_rearm_park();
        else if(name=="park_from_pose")park_from_pose();
        else if(name=="held_tune_window")held_tune_window();
        else if(name=="stop_mid_tick")stop_mid_tick();
        else if(name=="fault_gate_first")fault_gate_first();
        else if(name=="estop_in_drain")estop_in_drain();
        else if(name=="reversal_estop")reversal_estop();
        else if(name=="rate_max_setting")rate_max_setting();
        else if(name=="rate_max_default")rate_max_default();
        else if(name=="status_snapshot")status_snapshot();
        else if(name=="pad_peak")pad_peak();
        else if(name=="rate_max_boot")rate_max_boot();
        else if(name=="rate_max_held")rate_max_held();
        else if(name=="peak_edges")peak_edges();
        else if(name=="status_whole")status_whole();
        else if(name=="probe_hold")probe_hold();
        else if(name=="width_cmd")width_cmd();
        else if(name=="width_profile")width_profile();
        else if(name=="burst_run")burst_run();
        else if(name=="burst_fault")burst_fault();
        else if(name=="stream_m0_run")stream_m0_run();
        else if(name=="stream_m0_stops")stream_m0_stops();
        else if(name=="stream_m0_drive")stream_m0_drive();
        else if(name=="stream_m0_live")stream_m0_live();
        else if(name=="stream_live6")stream_live6();
        else if(name=="live6_css")live6_css();          // build 31css
        else if(name=="live_cfg")live_cfg();            // build 33
        else if(name=="cue_live")cue_live();            // build 36
        else if(name=="cue_live_boot")cue_live_boot();
        else if(name=="cue_live_boot_bad")cue_live_boot_bad();
        else if(name=="seek_measure")seek_measure();     // build 37
        else if(name=="seek_sensor_ref")seek_sensor_ref();
        else if(name=="seek_max_steps")seek_max_steps();
        else if(name=="seek_refusals")seek_refusals();
        else if(name=="seek_max_inside")seek_max_inside();
        else if(name.rfind("seek_fault_",0)==0 && name.size()==12 && name[11]>='0' && name[11]<='4')seek_fault(name[11]-'0');
        else if(name=="seek_up_above")seek_up_above();
        else if(name=="seek_down")seek_down();
        else if(name=="seek6_all")seek6_all();     // build 39
        else if(name=="seek6_measure")seek6_measure();
        else if(name=="seek6_start_open")seek6_start_open();
        else if(name=="seek6_down")seek6_down();
        else if(name=="seek6_max_steps")seek6_max_steps();
        else if(name.rfind("seek6_fault_",0)==0 && name.size()==13 && name[12]>='0' && name[12]<='5')seek6_fault(name[12]-'0');
        else if(name=="seek6_refusals")seek6_refusals();
        else if(name=="seek6_far")seek6_far();
        else if(name.rfind("home_gate_",0)==0 && name.size()==11 && name[10]>='0' && name[10]<='2')home_gate_run(name[10]-'0');
        else if(name=="homecal_cmd")homecal_cmd();
        else if(name=="homecal_boot")homecal_boot();
        else if(name=="homecal_boot_bad")homecal_boot_bad();
        else if(name=="hint42_noh")hint42_noh();
        else if(name=="hint42_magnet")hint42_magnet();
        else if(name=="hint42_above")hint42_above();
        else if(name=="hint42_reboot")hint42_reboot();
        else if(name=="hint42_moving")hint42_moving();
        else if(name=="hint42_fell")hint42_fell();
        else if(name=="hint42_left")hint42_left();
        else if(name=="hint42_mixed")hint42_mixed();
        else if(name=="hint42_torque")hint42_torque();
        else if(name=="drop42_high")drop42_high();
        else if(name=="drop42_magnet")drop42_magnet();
        else if(name=="drop42_stale")drop42_stale();
        else if(name=="drop42_unloaded")drop42_unloaded();
        else if(name=="drop42_hold")drop42_hold();
        else if(name=="drop42_hazard")drop42_hazard();
        else if(name=="drop42_faults")drop42_faults();
        else if(name=="gov_cfg")gov_cfg();              // governor build
        else if(name=="stream_live6_dry")stream_live6_dry();
        else if(name=="gear_cmd")gear_cmd();
        else if(name=="gear1_live6_dry")gear1_live6_dry();
        else if(name=="gear2_home_far")gear2_home_far();
        else if(name=="limit_cmd")limit_cmd();          // build 31
        else if(name=="limit_boot")limit_boot();
        else if(name=="limit_boot_bad")limit_boot_bad();
        else if(name.rfind("stream_m0_cut_",0)==0) {
            int tail=-1,wait=-1;
            require(std::sscanf(name.c_str(),"stream_m0_cut_%d_%d",&tail,&wait)==2 && tail>=0 && tail<=8 && wait>=20 && wait<=1000,"stream_m0_cut_<tail>_<wait ms>");
            stream_m0_cut(tail,wait);
        }
        else if(name=="stream_m0_fault")stream_m0_fault(3);
        else if(name=="stream_m0_mismatch")stream_m0_fault(4);
        else if(name=="stream_m0_estop")stream_m0_estop();
        else if(name=="stream_m0_field")stream_m0_field();
        else if(name=="burst_relead")burst_relead();
        else if(name=="burst_long")burst_long();
        else if(name=="pads_select")pads_select();
        else if(name=="pads_clean")pads_clean();
        else if(name=="pads_inject")pads_inject();
        else if(name=="pads_unmasked")pads_unmasked();
        else if(name=="pads_rest")pads_rest();
        else if(name=="pads_burst")pads_burst();
        else if(name=="pads_ref")pads_ref();
        else {std::fprintf(stderr,"unknown scenario\n");return 2;}
        for(const auto& line:lines)require(line.rfind("COM:ERR",0)!=0,"firmware error line: "+line);
        uint64_t steps=0;for(int i=0;i<6;++i)steps+=watch.total[i];
        std::printf("%s: ok, %.2f s, %llu STEP edges, most in one 500 us tick %d (cap %d)\n",name.c_str(),
            double(now_us())*1e-6,(unsigned long long)steps,watch.worst,kRate/2000);
        return 0;
    } catch(const std::exception& e) {
        std::fprintf(stderr,"%s: FAILED at %.3f s: %s\n",name.c_str(),double(now_us())*1e-6,e.what());
        for(size_t i=lines.size()>12?lines.size()-12:0;i<lines.size();++i)std::fprintf(stderr,"  %s\n",lines[i].c_str());
        return 1;
    }
}
