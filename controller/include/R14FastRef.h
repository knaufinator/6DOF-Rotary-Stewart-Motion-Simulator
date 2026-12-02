#pragma once
// Build 47c: the FAST re-reference after an E-stop pause. A pause is not an error: all six stop as fast as possible; the
// count cannot be kept exact on this PCB, so every reset re-references all six (a forced homing), here the fast way.
//
// Used ONLY after a pause that ended normally: torque, drive power and the field were held throughout (any loss there is a fault in
// pause_tick, build 47), and the position is known to within the accumulated per-pause bound (r14pause::Books acc). Then, per arm,
// all six at the same time (docs/R14_FIRMWARE_BEHAVIOUR.md):
//   1. a brisk, bounded move (es_spd / es_acc: well below the lanes' game limits) to P = the expected lower edge - margin,
//      margin = max(1 deg, bound + 0.5 deg);
//   2. an arm that meets the magnet on the way DOWN (it started inside the zone or above it) goes on down until the sensor reads
//      "no magnet" again (detected by the sensor, not by a distance: the zone width is unknown, 2-5 deg per the owner) and a
//      clear-out further, then back up briskly to P; at P the sensor must read CLOSED (no magnet);
//   3. the slow approach (the homing approach speed, 0.5 deg/s by default) UP across the lower edge: the fine edge exactly as the
//      normal seek takes it (r14home::Seeker APPROACH: the first OPEN sample of a debounced run, moving up);
//   4. the count is re-zeroed there: count = (pos - edge) - offset (home = lower edge + offset), no slow move to home: the pose
//      stage's ramp-in cross-fade starts from the counts the arms are at.
//
// OWNER INVARIANT (2026-12-02, "the home needs to be found from the lower edge of the hall sensor pass ... only from coming upward.
// if its above, and going down, this will provide a significant dif position"): the reference is ONLY ever taken at the LOWER
// edge of the magnet zone, crossed moving UP, at the approach speed, from a start that read CLOSED (no magnet) below it. Never at
// the upper edge, never on a downward crossing, never from a reading taken while moving down. Readings on the way down only tell
// where the zone was left (reclose), which bounds the clear-out; they never set anything. Checked at run time in every build
// (R_DIR_FAULT: no reference) and asserted in host builds.
//
// Any surprise (the sensor opens on the way up to P, reads OPEN at P, no edge inside the window, the zone not left within the
// travel bound, an arm believed above the zone that never saw it): that attempt stops (every arm decelerates) and the board falls
// back to the full build-47 re-reference (walk home, the 42b-guarded seek) with its own rules.
// Pure: no IO. Integers only. Shared by the firmware (R14CommissionModel.h), the plant, the host tests and the app's simulated board.
#include <cstdint>
#include <cstring>
#include "R14Homing.h"
#if !defined(ESP_PLATFORM) && !defined(NDEBUG)
#include <cassert>
#define R14_FAST_ASSERT(c) assert(c)
#else
#define R14_FAST_ASSERT(c) ((void)0)
#endif

namespace r14fast {

using SettingGet=bool(*)(const char*,int32_t*);
using SettingSet=bool(*)(const char*,int32_t);

// ---- Settings (NVS; COM:ESTOP FAST / FASTCFG; a blank board has the defaults) ----
// ef_way   fast (1, default) or full (0: the build-47 re-reference, walk home + seek).
// ef_spd   the brisk speed, milli-deg/s of arm (default 20 deg/s = 27.8 kpps at gear 1; the game lanes run up to w20 3800 pulses in
//          20 ms = 190 kpps = 137 deg/s at gear 1: the brisk move is about a seventh of that).
// ef_acc   its acceleration, milli-deg/s^2 (default 60 deg/s^2; 20 deg/s stops in 3.3 deg).
// ef_dn    the most downward travel the fast path may make on one arm, milli-degrees (default 20 deg; see docs/R14_FIRMWARE_BEHAVIOUR.md: a move on a
//          KNOWN position with torque held; the build-42b 10 deg ceiling is for UNCONFIRMED moves). Over it: the full path.
// ef_unc   the largest accumulated bound for which the fast path is taken, milli-degrees (default 1.5 deg). Over it: the full path.
// ef_reps  slow approaches (1 default = the owner's homing reps; up to 3, the mean is taken).
enum Way : int { W_FULL=0, W_FAST=1 };
inline const char* way_name(int w){return w==W_FULL?"full":w==W_FAST?"fast":"?";}
inline int way_of(const char* s){return !std::strcmp(s,"full")?W_FULL:!std::strcmp(s,"fast")?W_FAST:-1;}
constexpr int32_t kSpdMinMdps=2000,kSpdMaxMdps=40000,kSpdDefaultMdps=20000;
constexpr int32_t kAccMinMdps2=10000,kAccMaxMdps2=200000,kAccDefaultMdps2=60000;
constexpr int32_t kDnMinMd=5000,kDnMaxMd=60000,kDnDefaultMd=20000;
constexpr int32_t kUncMinMd=0,kUncMaxMd=3000,kUncDefaultMd=1500;
constexpr int32_t kRepsMin=1,kRepsMax=3,kRepsDefault=1;
struct Settings {
    int way=W_FAST;
    int32_t spd=kSpdDefaultMdps,acc=kAccDefaultMdps2,dn=kDnDefaultMd,unc=kUncDefaultMd,reps=kRepsDefault;
    bool valid() const {
        return (way==W_FULL || way==W_FAST) && spd>=kSpdMinMdps && spd<=kSpdMaxMdps && acc>=kAccMinMdps2 && acc<=kAccMaxMdps2 &&
               dn>=kDnMinMd && dn<=kDnMaxMd && unc>=kUncMinMd && unc<=kUncMaxMd && reps>=kRepsMin && reps<=kRepsMax;
    }
};
constexpr const char* kKeys[6]={"ef_way","ef_spd","ef_acc","ef_dn","ef_unc","ef_reps"};
enum Stored : int { ST_NONE=0, ST_OK=1, ST_BAD=2 };
inline int load(SettingGet get,Settings& out) {
    out=Settings{};
    if(!get)return ST_NONE;
    Settings s;int32_t v=0;bool any=false;
    int32_t* f[6]={nullptr,&s.spd,&s.acc,&s.dn,&s.unc,&s.reps};
    for(int i=0;i<6;++i)if(get(kKeys[i],&v)){any=true;if(i==0)s.way=int(v); else *f[i]=v;}
    if(!any)return ST_NONE;
    if(!s.valid())return ST_BAD;   // a cut-short or bad store: the defaults
    out=s;return ST_OK;
}
inline bool save(SettingSet set,const Settings& s) {
    return set && s.valid() && set(kKeys[0],s.way) && set(kKeys[1],s.spd) && set(kKeys[2],s.acc) && set(kKeys[3],s.dn) &&
           set(kKeys[4],s.unc) && set(kKeys[5],s.reps);
}
// COM:BUILD? capability tag of build 47c (after estop_pause=1).
constexpr const char* kTag=" estop_fastref=1";

// ---- Fixed margins (milli-degrees of arm) ----
constexpr int32_t kMarginMinMd=1000;   // the slow approach covers at least the last degree below the expected edge
constexpr int32_t kSafetyMd=500;       // beyond the accumulated bound: the Hall edge's repeat and drift, the poll latency at the approach
constexpr int32_t kClearMd=1000;       // after the zone is left on the way down (sensor), this much further (the approach starts below)
constexpr int32_t kHystMaxMd=1000;     // the most the closing point on the way down may lie below the opening point on the way up
constexpr int32_t kRepBackMd=1000;     // reps > 1: back below the edge just found by this much, briskly
constexpr uint64_t kTimeoutUs=40000000;

// ---- The plan of one arm ----
// All counts in the axis' count frame (home = 0), u = count * dir (+ = up). The expected lower edge is E = -offset.
struct Plan {
    int axis=0,dir=1,reps=1;
    int32_t offset=0,start=0,edge=0,margin=0,clear=0,bound=0;
    int32_t p=0,w=0;          // the approach start (E - margin) and the window top (E + margin), counts
    int32_t ulo=0,uhi=0;      // every target lies in [ulo, uhi] (up counts): the lowest the zone exit may take it, the window top + a stop
    int32_t dn_cap=0;         // ef_dn in counts
    int32_t dn_worst=0;       // the most downward travel this plan may make (counts): start -> ulo, plus the reps' backs
    int32_t speed=0,accel=0,approach=0;   // counts/s, counts/s^2
    int32_t rep_back=0;       // reps > 1: kRepBackMd in counts
    bool above=false;         // believed above the window: the zone must be met on the way down (else the belief is wrong)
    bool outside(int64_t pos,int64_t slack) const {const int64_t u=pos*int64_t(dir);return u>int64_t(uhi)+slack || u<int64_t(ulo)-slack;}
};
// One arm. pos: its believed count; acc: its accumulated bound (pulses); approach_mdps: the homing approach speed in force.
// nullptr: o is set; else the reason the fast path cannot be planned (the full build-47 path is taken).
inline const char* plan_axis(Plan& o,int a,int32_t pos,const r14home::Cal& cal,int gear,int32_t acc,const Settings& s,int32_t approach_mdps) {
    if(a<0 || a>=r14home::kAxes)return "FAST_BAD_AXIS";
    if(gear!=1 && gear!=2)return "FAST_GEAR";
    if(!cal.ax[a].set)return "FAST_NO_CALIBRATION";
    if(cal.gear!=gear)return "FAST_CAL_GEAR";
    if(!s.valid())return "FAST_SETTINGS";
    if(acc<0)return "FAST_BOUND";
    auto md=[gear](int64_t m){return r14home::md_counts(m,gear);};
    Plan p;p.axis=a;p.dir=cal.ax[a].dir;p.offset=cal.ax[a].offset;p.start=pos;p.reps=int(s.reps);p.bound=acc;
    const int64_t m=md(kMarginMinMd)>int64_t(acc)+md(kSafetyMd)?md(kMarginMinMd):int64_t(acc)+md(kSafetyMd);
    p.margin=int32_t(m);p.clear=int32_t(md(kClearMd));
    p.edge=-p.offset;
    const int64_t uE=int64_t(p.edge)*p.dir,uS=int64_t(pos)*p.dir,uP=uE-m,uW=uE+m;
    p.p=int32_t(uP*p.dir);p.w=int32_t(uW*p.dir);
    // The zone is left on the way down no lower than E - margin - hysteresis (the true edge is within the bound); then the clear-out.
    const int64_t ulo=uE-m-md(kHystMaxMd)-p.clear;
    if(-ulo>md(r14home::kDownCeilMd))return "FAST_BELOW_HOME_CAP";   // never more than 10 deg below home (as the 42b seek)
    p.speed=int32_t(md(s.spd));p.accel=int32_t(md(s.acc));p.approach=int32_t(md(approach_mdps));
    if(p.approach<=0 || p.speed<=p.approach || p.accel<=0)return "FAST_SPEED";
    const int64_t stop=int64_t(p.speed)*p.speed/(2*int64_t(p.accel))+2;
    p.ulo=int32_t(ulo<uS?ulo:uS);
    p.uhi=int32_t((uS>uW?uS:uW)+stop);
    p.above=uS>uW;
    p.dn_cap=int32_t(md(s.dn));
    int64_t dw=uS>ulo?uS-ulo:0;
    p.rep_back=int32_t(md(kRepBackMd));
    if(s.reps>1)dw+=int64_t(s.reps-1)*(int64_t(p.rep_back)+int64_t(p.approach)*int64_t(p.approach)/(2*int64_t(p.accel))+16);
    p.dn_worst=int32_t(dw);
    o=p;
    if(dw>p.dn_cap)return "FAST_DOWN_BOUND";
    return nullptr;
}

// ---- The fast seeker of one arm ----
enum Stage : int { IDLE=0, DOWN, UP_TO_P, CHECK, APPROACH, STOPN, BACK, HOLDEND, STOPF, DONE };
inline const char* stage_name(int s) {
    static const char* const n[]={"IDLE","DOWN","UP_TO_P","CHECK","APPROACH","STOPN","BACK","HOLDEND","STOPF","DONE"};
    return s>=0 && s<=DONE?n[s]:"?";
}
// EDGE_EARLY: the sensor opened on the way UP to P (the edge is lower than the counts say by more than the margin).
// OPEN_AT_P: the sensor reads the magnet at the approach start (or after a rep's back). NO_EDGE: no edge up to the window top.
// OPEN_NOT_CLEARED: met the zone on the way down but did not leave it within the travel bound. ZONE_NOT_SEEN: believed above
// the zone, came down to P without meeting it. DIR_FAULT: an edge seen while not moving up (never taken: the invariant).
// ABORTED: stopped because another arm failed (or the E-stop).
enum Result : int { R_NONE=0, R_RUNNING, R_OK, R_EDGE_EARLY, R_OPEN_AT_P, R_NO_EDGE, R_OPEN_NOT_CLEARED, R_ZONE_NOT_SEEN, R_DIR_FAULT,
                    R_ABORTED, R_COUNT };
inline const char* result_name(int r) {
    static const char* const n[]={"NONE","RUNNING","OK","EDGE_EARLY","OPEN_AT_P","NO_EDGE","OPEN_NOT_CLEARED","ZONE_NOT_SEEN","DIR_FAULT","ABORTED"};
    return r>=0 && r<R_COUNT?n[r]:"?";
}
inline const char* fail_reason(int r) {
    static const char* const n[]={"FAST_FAULT","FAST_FAULT","FAST_FAULT","FAST_EDGE_EARLY","FAST_OPEN_AT_P","FAST_NO_EDGE","FAST_OPEN_NOT_CLEARED",
                                  "FAST_ZONE_NOT_SEEN","FAST_DIR_FAULT","FAST_ABORTED"};
    return r>=0 && r<R_COUNT?n[r]:"FAST_FAULT";
}
inline bool failed(int r){return r!=R_NONE && r!=R_RUNNING && r!=R_OK;}

class Seeker {
public:
    Plan p;
    int stage=IDLE,result=R_NONE;
    int32_t edge=0,spread=0,target=0,reclose=0;
    int32_t edges[kRepsMax]={};
    int n=0;
    bool seen_open=false,cleared=false;
    int64_t dn_total=0;      // downward travel of the targets so far (counts)
    uint32_t edge_up=0;      // edges accepted (each one on an upward crossing, checked)
    void begin(const Plan& q,uint64_t now) {
        p=q;stage=IDLE;result=R_RUNNING;edge=spread=0;reclose=0;n=0;seen_open=cleared=false;dn_total=0;edge_up=0;
        for(auto& e:edges)e=0;
        x_uc=int64_t(q.start)*1000000;v_mcs=0;goal=q.start;vmax=0;arrived=true;last=now;target=prev=q.start;
        closed_run=open_run=0;first_closed=first_open=0;first_open_up=false;check_t=now;
    }
    bool running() const {return result==R_RUNNING && stage!=DONE;}
    bool done() const {return stage==DONE;}
    // The error the counts held at the start (believed - true, counts): the edge found against the edge expected.
    int32_t err() const {return edge+p.offset;}
    // The count this arm's present position gets at the re-zero: (pos - edge) + E.
    int32_t rebased(int32_t pos) const {return pos-edge-p.offset;}
    int32_t speed_cps() const {const int64_t v=v_mcs<0?-v_mcs:v_mcs;return int32_t(v/1000);}
    int32_t max_tick_step() const {return int32_t(int64_t(p.speed)*int64_t(r14home::kMaxDtUs)/1000000)+2;}
    // Stop where it is (another arm failed, or the E-stop): decelerate, then DONE (ABORTED unless it already ended).
    void abort() {if(stage==DONE || result!=R_RUNNING)return;result=R_ABORTED;stop_here(STOPF);}
    // One tick: pos the axis' count at the sample, closed its Hall bit (1 = no magnet). Returns the target count.
    int32_t step(uint64_t now,int32_t pos,bool closed) {
        uint64_t dt=now>last?now-last:0;last=now;
        if(dt>r14home::kMaxDtUs)dt=r14home::kMaxDtUs;
        const bool moving_up=v_mcs*p.dir>0;
        if(closed){if(!closed_run++)first_closed=pos;open_run=0;}
        else {if(!open_run++){first_open=pos;first_open_up=moving_up && stage==APPROACH;}closed_run=0;}
        const bool is_open=open_run>=r14home::kDebounce,is_closed=closed_run>=r14home::kDebounce;
        const int64_t uP=int64_t(p.p)*p.dir,uS=int64_t(p.start)*p.dir;
        switch(stage) {
        case IDLE:
            if(uS>uP)go(DOWN,p.p,p.speed);
            else if(uS<uP)go(UP_TO_P,p.p,p.speed);
            else {stage=CHECK;check_t=now;}
            break;
        case DOWN:
            if(is_open && !seen_open) {
                // In the zone on the way down (or started in it): on down until the sensor reads no magnet again, at most to ulo.
                seen_open=true;go(DOWN,int64_t(p.ulo)*p.dir,p.speed);
            }
            if(seen_open && !cleared && is_closed) {
                // Left the zone (sensor): the clear-out below that point, never above P. A downward reading sets NOTHING else.
                cleared=true;reclose=first_closed;
                int64_t gu=int64_t(reclose)*p.dir-p.clear;if(gu>uP)gu=uP;if(gu<p.ulo)gu=p.ulo;
                const int64_t tu=int64_t(target)*p.dir;
                if(tu<=gu)stop_here(DOWN); else go(DOWN,gu*p.dir,p.speed);
            }
            if(arrived) {
                if(seen_open && !cleared){fail(R_OPEN_NOT_CLEARED);break;}
                if(p.above && !seen_open){fail(R_ZONE_NOT_SEEN);break;}
                if(int64_t(target)*p.dir<uP)go(UP_TO_P,p.p,p.speed);
                else {stage=CHECK;check_t=now;}
            }
            break;
        case UP_TO_P:
            if(is_open){fail(R_EDGE_EARLY);break;}   // the magnet below P: the counts are off by more than the margin
            if(arrived){stage=CHECK;check_t=now;}
            break;
        case CHECK:
            if(open_run>=r14home::kDebounce){fail(R_OPEN_AT_P);break;}
            if(pos==target && closed_run>=r14home::kDebounce)go(APPROACH,p.w,p.approach);
            break;
        case APPROACH:
            if(is_open) {
                // THE INVARIANT: the reference edge only on the lower edge, crossed moving up from a CLOSED start (this stage).
                R14_FAST_ASSERT(first_open_up);
                if(!first_open_up){fail(R_DIR_FAULT);break;}
                edges[n++]=first_open;++edge_up;stop_here(STOPN);
            } else if(arrived)fail(R_NO_EDGE);
            break;
        case STOPN:
            if(arrived) {
                if(n<p.reps)go(BACK,int64_t(edges[n-1])-int64_t(p.dir)*p.rep_back,p.speed);
                else finish();
            }
            break;
        case BACK:
            if(arrived){if(pos==target && is_closed)go(APPROACH,p.w,p.approach); else if(pos==target && is_open)fail(R_OPEN_AT_P);}
            break;
        case HOLDEND:
            if(pos==target){stage=DONE;}
            break;
        case STOPF:
            if(arrived && pos==target)stage=DONE;
            break;
        default:break;
        }
        if(stage!=DONE && stage!=HOLDEND)motion(dt);
        const int64_t t=x_uc>=0?(x_uc+500000)/1000000:-((-x_uc+500000)/1000000);
        target=int32_t(t);
        const int64_t du=(int64_t(target)-prev)*p.dir;if(du<0)dn_total+=-du;
        prev=target;
        return target;
    }
private:
    int64_t x_uc=0,v_mcs=0;
    int32_t goal=0,vmax=0,prev=0;
    bool arrived=true,first_open_up=false;
    uint64_t last=0,check_t=0;
    int closed_run=0,open_run=0;
    int32_t first_closed=0,first_open=0;
    int32_t clip(int64_t g) const {
        int64_t u=g*p.dir;
        if(u>p.uhi)u=p.uhi;
        if(u<p.ulo)u=p.ulo;
        return int32_t(u*p.dir);
    }
    void go(int s,int64_t g,int32_t v){stage=s;goal=clip(g);vmax=v;arrived=false;}
    void stop_here(int s) {
        const int64_t v=v_mcs<0?-v_mcs:v_mcs;
        const int sg=v_mcs>0?1:v_mcs<0?-1:0;
        const int64_t d_uc=v*v/(2*int64_t(p.accel));
        const int64_t at=x_uc+sg*d_uc;
        int64_t g;
        if(sg>0)g=at>=0?(at+999999)/1000000:-((-at)/1000000);
        else if(sg<0)g=at>=0?at/1000000:-((-at+999999)/1000000);
        else g=x_uc>=0?(x_uc+500000)/1000000:-((-x_uc+500000)/1000000);
        stage=s;goal=int32_t(g);arrived=false;   // a stop is never clipped (it is where the motion ends)
    }
    void fail(int r){result=r;stop_here(STOPF);}
    void finish() {
        int64_t sum=0;int32_t lo=edges[0],hi=edges[0];
        for(int i=0;i<n;++i){sum+=edges[i];if(edges[i]<lo)lo=edges[i];if(edges[i]>hi)hi=edges[i];}
        edge=int32_t(sum>=0?(sum+n/2)/n:-((-sum+n/2)/n));spread=hi-lo;
        result=R_OK;stage=HOLDEND;
    }
    void motion(uint64_t dt) {
        if(arrived)return;
        const int64_t g=int64_t(goal)*1000000,r=g-x_uc;
        if(r==0){v_mcs=0;arrived=true;return;}
        const int sg=r>0?1:-1;const int64_t ra=r>0?r:-r;
        // A reversal: decelerate to 0 first (at accel), then on toward the goal.
        int64_t vs=v_mcs*sg;
        const int64_t dv=int64_t(p.accel)*int64_t(dt)/1000;
        int64_t cap=r14home::isqrt64(2*int64_t(p.accel)*ra);
        const int64_t top=int64_t(vmax)*1000,creep=int64_t(vmax<r14home::kCreepCps?vmax:r14home::kCreepCps)*1000;
        if(cap>top)cap=top;
        if(cap<creep)cap=creep;
        if(vs<0){vs+=dv;if(vs>0)vs=0;}
        else if(vs<cap){vs+=dv;if(vs>cap)vs=cap;} else vs=cap;
        int64_t st=vs*int64_t(dt)/1000;
        if(vs>=0 && st>=ra){x_uc=g;v_mcs=0;arrived=true;return;}
        x_uc+=sg*st;v_mcs=sg*vs;
    }
};
// The bound of the pulses the hardware gate may have held back when the E-stop is pressed during the fast re-reference (engine 0
// moving at v counts/s): the gate leads the MCU by up to kGateLeadUs, the poll pass sees it within pass_us, the engine stops then.
inline int32_t press_bound(int32_t v_cps,uint64_t window_us){return v_cps<=0?0:int32_t((int64_t(v_cps)*int64_t(window_us)+999999)/1000000)+2;}
}
