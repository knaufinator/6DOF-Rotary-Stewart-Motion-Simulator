// PC tests of build 42: the homing start guard (R14Homing.h plan_start / plan_start6, the Seeker's guard, re-find
// window and asymmetric bounds, hint_after_seek, HintKeeper and its store), on a modelled arm and Hall sensor.
// Every axis has the rig's offsets (owner 2026-11-29, gear 1): M0 +6944 (+5 deg), M1 0, M2 -5464 (-3.93 deg, home
// below the edge, reads CLOSED at home), M3 0, M4 +4167 (+3 deg), M5 0; magnets 4 and 12 degrees wide.
// The stated bound (checked on every run that the board starts without the owner's BELOW / DOWN):
//   peak height above home <= max(start height, 0) + max(0, -offset) + kHintMarginMd + kHintTolMd
// and, with a working sensor: peak <= max(start, home, edge) + 1 degree. A refused start moves nothing.
#include "R14Homing.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
static long long checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}
using namespace r14home;
static std::string S(long long v){return std::to_string(v);}
constexpr int kGear=1;
static int64_t deg(double d){return int64_t(d*500000.0/360.0+(d<0?-0.5:0.5));}
static const int32_t kOff[6]={6944,0,-5464,0,4167,0};

// ---- the arm: physical counts relative to home; magnet [edge, edge + width]; stuck 1 closed, 2 open ----
struct Arm {
    int64_t x=0,edge=0,width=0; int stuck=0;
    bool closed() const {if(stuck==1)return true;if(stuck==2)return false;return x<edge || x>edge+width;}
};
struct Out { const char* refused=nullptr; int result=R_NONE,plan=0; int64_t start=0,peak=0,low=0,end=0; int ticks=0; int32_t edge=0; Seeker k; };
static Params base(int axis,int mode,bool down,bool below,bool above=false) {
    Request q;q.axis=axis;q.dir=1;q.mode=mode;q.speed=6000;q.approach=500;q.travel=110000;q.reps=1;q.timeout_s=900;q.beyond=true;q.down=down;q.below=below;q.above=above;
    Cal c;for(int i=0;i<6;++i){CalCmd s;s.op=0;s.axis=i;s.offset=kOff[i];s.dir=1;s.clock=0;require(!apply_cal(c,s,kGear),"cal");
        CalCmd m;m.op=4;m.axis=i;m.max=int32_t(md_counts(110000,kGear));require(!apply_cal(c,m,kGear),"max");}
    Params p;const char* w=make_params(q,kGear,int32_t(md_counts(60000,kGear)),c,p);require(!w,"make_params");return p;
}
// Plans and runs one axis' seek from the arm as it stands (counts from the seek start = arm.x - start).
// Build 42b: every run without the owner's ABOVE is checked against the down ceiling (10 deg below its start, at most).
static long long down_checked=0;static int64_t worst_down=0;
static Out seek(int axis,Arm arm,const Hint& h,bool down=false,bool below=false,int mode=1,bool above=false) {
    Out o;o.start=arm.x;o.peak=arm.x;o.low=arm.x;
    Params p=base(axis,mode,down,below,above);
    o.refused=plan_start(p,arm.closed(),h,kGear,kOff[axis]);o.plan=p.plan;
    if(o.refused){o.end=arm.x;return o;}
    uint64_t now=1000;o.k.begin(p,now);int32_t last=0;
    while(o.k.stage!=DONE) {
        now+=1000;
        const int32_t t=o.k.step(now,int32_t(arm.x-o.start),arm.closed());
        arm.x=o.start+last;last=t;   // one tick of lag
        o.peak=std::max(o.peak,arm.x);o.low=std::min(o.low,arm.x);
        // the Seeker's own commanded bounds
        require(!p.outside(t,0),"target outside the plan's bounds");
        if(++o.ticks>2000000)throw std::runtime_error("seek did not end");
    }
    arm.x=o.start+last;o.peak=std::max(o.peak,arm.x);o.low=std::min(o.low,arm.x);
    o.end=arm.x;o.result=o.k.result;o.k.edge_seen(o.edge);
    if(!above) {
        ++down_checked;worst_down=std::max(worst_down,o.start-o.low);
        require(o.start-o.low<=md_counts(kDownCeilMd,kGear),"unconfirmed run went down "+S(o.start-o.low)+" counts (ceiling "+S(md_counts(kDownCeilMd,kGear))+")");
        require(o.start-o.low<=int64_t(p.dn_bound)+1,"a run passed its down bound");
    }
    return o;
}
static Hint hint_at(const Arm& a,int axis,int cls=H_RAM,int64_t err=0,int closed=-1) {
    Hint h;h.valid=true;h.cls=cls;h.gear=kGear;h.e=int32_t(a.x-a.edge+err);h.closed=closed<0?a.closed():closed!=0;(void)axis;return h;
}
static int64_t bound_any(int axis,int64_t start){return std::max<int64_t>(start,0)+std::max<int64_t>(0,-kOff[axis])+md_counts(kHintMarginMd,kGear)+md_counts(kHintTolMd,kGear);}
static void check_bound(const Out& o,int axis,const Arm& a,bool sensor_ok,const std::string& tag) {
    require(o.peak<=bound_any(axis,o.start),tag+": peak "+S(o.peak)+" above the stated bound "+S(bound_any(axis,o.start)));
    if(sensor_ok) {
        const int64_t b=std::max<int64_t>(std::max<int64_t>(o.start,0),a.edge)+deg(1.0);
        require(o.peak<=b,tag+": peak "+S(o.peak)+" above max(start, home, edge) + 1 deg = "+S(b));
    }
}
static void homed_ok(const Out& o,const Arm& a,const std::string& tag) {
    require(!o.refused,tag+": refused "+std::string(o.refused?o.refused:""));
    require(o.result==R_OK,tag+": result "+result_name(o.result));
    require(std::llabs(o.end-0)<=6,tag+": not at home: "+S(o.end));
    (void)a;
}
static Arm arm_for(int axis,double width_deg,double at_deg) {
    Arm a;a.edge=-kOff[axis];a.width=deg(width_deg);a.x=deg(at_deg);return a;
}
static double kWidths[2]={4,12};

// ---- grammar ----
static void grammar() {
    Request r;
    require(parse_tail("0 1 1 6000 500 110000 1 120 FAR BELOW",r) && r.below && !r.down && r.beyond,"FAR BELOW");
    require(parse_tail("0 1 1 6000 500 50000 1 120 BELOW",r) && r.below,"BELOW alone");
    require(!parse_tail("0 1 1 6000 500 50000 1 120 DOWN BELOW",r),"DOWN BELOW malformed");
    require(!parse_tail("0 1 1 6000 500 50000 1 120 BELOW FAR",r),"BELOW before FAR malformed");
    require(!parse_tail("0 1 1 6000 500 50000 1 120 BELOW BELOW",r),"BELOW twice");
    Request6 q;
    require(parse_tail6("63 1 6000 500 110000 1 120 FAR BELOW",q) && q.below_mask==63 && q.down_mask==0,"six BELOW all");
    require(parse_tail6("63 1 6000 500 110000 1 120 FAR DOWN 2 BELOW",q) && q.down_mask==2 && q.below_mask==61,"DOWN 2 BELOW = the rest");
    require(parse_tail6("63 1 6000 500 110000 1 120 DOWN 2 BELOW 5",q) && q.below_mask==5,"BELOW 5");
    require(parse_tail6("7 1 6000 500 50000 1 120 DOWN",q) && q.down_mask==7 && q.below_mask==0,"DOWN all (39 form)");
    require(parse_tail6("7 1 6000 500 50000 1 120 DOWN 4",q) && q.down_mask==4,"DOWN 4 (39 form)");
    const char* bad[]={"63 1 6000 500 110000 1 120 DOWN BELOW","63 1 6000 500 110000 1 120 DOWN 2 BELOW 2","3 1 6000 500 50000 1 120 BELOW 4",
        "63 1 6000 500 110000 1 120 BELOW 0","63 1 6000 500 110000 1 120 BELOW 64","63 1 6000 500 110000 1 120 BELOW FAR","3 1 6000 500 50000 1 120 DOWN 4",
        "63 1 6000 500 50000 1 120 DOWN 0","63 1 6000 500 50000 1 120 BELOW X"};
    for(const char* b:bad)require(!parse_tail6(b,q),std::string("malformed SEEK6 taken: ")+b);
    // Build 42b: ABOVE and DROP.
    require(parse_tail("0 1 1 6000 500 110000 1 120 FAR DOWN ABOVE",r) && r.down && r.above && !r.below,"DOWN ABOVE");
    require(parse_tail("0 1 1 6000 500 110000 1 120 ABOVE",r) && r.above,"ABOVE alone");
    require(!parse_tail("0 1 1 6000 500 110000 1 120 ABOVE BELOW",r) && !parse_tail("0 1 1 6000 500 110000 1 120 BELOW ABOVE",r),"ABOVE BELOW malformed");
    require(parse_tail6("63 1 6000 500 110000 1 120 FAR ABOVE 4 BELOW",q) && q.above_mask==4 && q.below_mask==59,"ABOVE 4 BELOW = the rest");
    require(parse_tail6("63 1 6000 500 110000 1 120 DOWN 32 ABOVE",q) && q.above_mask==63 && q.down_mask==32 && q.below_mask==0,"DOWN 32 ABOVE (all)");
    require(parse_tail6("63 1 6000 500 110000 1 120 FAR DROP 3000",q) && q.drop_ms==3000 && !q.down_mask && !q.above_mask,"DROP");
    require(parse_tail6("63 1 6000 500 110000 1 120 BELOW DROP 1000",q) && q.drop_ms==1000 && q.below_mask==63,"BELOW DROP");
    require(parse_tail6("7 1 6000 500 110000 1 120 DROP 10000",q) && q.drop_ms==10000,"DROP parses on any mask (the board refuses DROP_NEEDS_ALL_SIX)");
    const char* bad2[]={"63 1 6000 500 110000 1 120 ABOVE 4 BELOW 4","63 1 6000 500 110000 1 120 DROP 999","63 1 6000 500 110000 1 120 DROP 10001",
        "63 1 6000 500 110000 1 120 DROP","63 1 6000 500 110000 1 120 DOWN DROP 3000","63 1 6000 500 110000 1 120 ABOVE DROP 3000",
        "63 1 6000 500 110000 1 120 DROP 3000 FAR","63 1 6000 500 110000 1 120 BELOW ABOVE","3 1 6000 500 110000 1 120 ABOVE 4",
        "63 1 6000 500 110000 1 120 ABOVE ABOVE"};
    for(const char* b:bad2)require(!parse_tail6(b,q),std::string("malformed SEEK6 (42b) taken: ")+b);
    // make_params6 carries the masks; overlap refused.
    Request6 s;s.mask=63;s.mode=1;s.speed=6000;s.approach=500;s.travel=110000;s.reps=1;s.timeout_s=60;s.beyond=true;s.down_mask=2;s.below_mask=3;
    Cal c;for(int i=0;i<6;++i){CalCmd a;a.op=0;a.axis=i;a.offset=0;a.dir=1;a.clock=0;apply_cal(c,a,1);CalCmd m;m.op=4;m.axis=i;m.max=150000;apply_cal(c,m,1);}
    Params sp[6];require(std::string(make_params6(s,1,90000,c,sp)?make_params6(s,1,90000,c,sp):"")=="BAD_REQUEST","overlap refused");
    s.below_mask=1;require(!make_params6(s,1,90000,c,sp) && sp[0].below && !sp[1].below && sp[1].down && sp[0].up_bound==sp[0].bound && sp[0].dn_bound==sp[0].bound,"masks carried");
}

// ---- builds 37-41 behaviour unchanged when the guard is off ----
static void legacy() {
    Arm a=arm_for(1,4,1.0);   // in the magnet
    Params p=base(1,1,false,false);Seeker k;k.begin(p,0);k.step(1000,0,a.closed());
    require(k.result==R_START_OPEN && k.stage==DONE && k.target==0,"guard off: START_OPEN with no motion as before");
    require(p.up_bound==p.bound && p.dn_bound==p.bound && !p.guard,"make_params: symmetric bounds, guard off");
}

// ---- the decision table, per axis ----
static void table() {
    for(int axis=0;axis<6;++axis) for(double w:kWidths) {
        const std::string t=" M"+S(axis)+" magnet "+S(int(w))+" deg";
        // 1. Loaded fall: 60 deg below home. No hint: refused, zero motion. BELOW: homes. RAM / NVS / POWER hint: homes.
        {Arm a=arm_for(axis,w,-60);
         Out o=seek(axis,a,Hint{});require(o.refused && std::string(o.refused)=="CLOSED_NO_HINT" && o.ticks==0 && o.end==a.x,"fallen, no hint: refused"+t);
         o=seek(axis,a,Hint{},false,true);homed_ok(o,a,"fallen BELOW"+t);require(o.plan==PL_BELOW,"plan B");check_bound(o,axis,a,true,"fallen BELOW"+t);
         for(int cls:{int(H_RAM),int(H_NVS),int(H_POWER)}){o=seek(axis,a,hint_at(a,axis,cls));homed_ok(o,a,"fallen hint "+S(cls)+t);
             require(o.plan==PL_HINT_UP,"plan U");check_bound(o,axis,a,true,"fallen hint"+t);}
         Hint st=hint_at(a,axis,H_STALE);o=seek(axis,a,st);require(o.refused && std::string(o.refused)=="CLOSED_HINT_STALE" && o.ticks==0,"stale refused"+t);
         Hint g2=hint_at(a,axis);g2.gear=2;o=seek(axis,a,g2);require(o.refused && std::string(o.refused)=="CLOSED_HINT_GEAR","gear refused"+t);}
        // 2. In the magnet: no hint, no flag: down through it and home. With a hint too.
        {Arm a=arm_for(axis,w,0);a.x=a.edge+a.width/2;
         Out o=seek(axis,a,Hint{});homed_ok(o,a,"in magnet"+t);require(o.plan==PL_MAGNET,"plan M");check_bound(o,axis,a,true,"in magnet"+t);
         require(o.low>=a.edge-deg(3.0)-deg(1.0),"in magnet: lowest "+S(o.low)+t);
         o=seek(axis,a,hint_at(a,axis));homed_ok(o,a,"in magnet hint"+t);}
        // 3. Above, CLOSED, with a hint (unloaded arm left 40 deg above home). Build 42b: the way down (hint + clear-out +
        //    margin) is over the 10 degree ceiling: refused ABOVE_NEEDS_CONFIRM with the distance, zero motion. With the
        //    owner's ABOVE: down first (hint + 10 deg), homes, never above the start.
        {Arm a=arm_for(axis,w,40);
         for(int cls:{int(H_RAM),int(H_NVS),int(H_POWER)}){
             Out o=seek(axis,a,hint_at(a,axis,cls));
             require(o.refused && std::string(o.refused)=="ABOVE_NEEDS_CONFIRM" && o.ticks==0 && o.end==a.x,"above unconfirmed: refused"+t);
             Params p=base(axis,1,false,false);plan_start(p,true,hint_at(a,axis,cls),kGear,kOff[axis]);
             require(p.need_dn==int32_t(a.x-a.edge)+int32_t(md_counts(kBackoffMd,kGear)+md_counts(kDownMarginMd,kGear)),"need reported"+t);
             o=seek(axis,a,hint_at(a,axis,cls),false,false,1,true);homed_ok(o,a,"above hint ABOVE"+t);require(o.plan==PL_HINT_DOWN,"plan A");
             require(o.peak==a.x,"above: went up from the start "+S(o.peak-a.x)+t);check_bound(o,axis,a,true,"above hint"+t);}
         // hint off by 5 deg either way still homes (ABOVE)
         for(double err:{-5.0,5.0}){Out o=seek(axis,a,hint_at(a,axis,H_RAM,deg(err)),false,false,1,true);homed_ok(o,a,"above hint err"+t);}
         // 4. Without a hint: refused, zero motion; ABOVE alone (no hint): build 37's DOWN, homes.
         Out o=seek(axis,a,Hint{});require(o.refused && std::string(o.refused)=="CLOSED_NO_HINT" && o.ticks==0 && o.end==a.x,"above no hint"+t);
         o=seek(axis,a,Hint{},false,false,1,true);homed_ok(o,a,"above, ABOVE no hint"+t);require(o.plan==PL_DOWN_FLAG && o.peak==a.x,"ABOVE alone = DOWN");}
        // 3b. Just above the magnet (2 deg above its top), with a hint: over the ceiling unconfirmed (refused); ABOVE: down, homes.
        {Arm a=arm_for(axis,w,0);a.x=a.edge+a.width+deg(2);
         Out o=seek(axis,a,hint_at(a,axis));require(o.refused && std::string(o.refused)=="ABOVE_NEEDS_CONFIRM" && o.ticks==0,"just above unconfirmed"+t);
         o=seek(axis,a,hint_at(a,axis),false,false,1,true);homed_ok(o,a,"just above"+t);require(o.plan==PL_HINT_DOWN && o.peak==a.x,"just above plan A, never up");}
        // 3c. A narrow magnet (1 deg) and the arm 0.5 deg above its top: the whole way down fits the ceiling: runs unconfirmed.
        {Arm a=arm_for(axis,1,0);a.x=a.edge+a.width+deg(0.5);
         Out o=seek(axis,a,hint_at(a,axis));
         if(kOff[axis]>deg(1.0)) require(o.refused==nullptr || std::string(o.refused)=="ABOVE_NEEDS_CONFIRM","narrow"+t);   // home above a 1 deg magnet: reads CLOSED
         else {require(!o.refused && o.plan==PL_HINT_DOWN && o.peak==a.x,"narrow magnet, just above: capped down, never up"+t);homed_ok(o,a,"narrow just above"+t);}}
        // 5. Contradictions: hint taken in the magnet (at home inside it), the arm fell below (CLOSED): refused.
        {Arm a=arm_for(axis,w,0);a.x=a.edge+a.width/2;Hint h=hint_at(a,axis,H_NVS);require(!h.closed,"hint in the magnet");
         a.x=-deg(60);Out o=seek(axis,a,h);require(o.refused && std::string(o.refused)=="HINT_LEFT_MAGNET" && o.ticks==0,"left magnet"+t);
         // OPEN with a hint far below the edge: refused.
         Arm b=arm_for(axis,w,-50);Hint hb=hint_at(b,axis);b.x=b.edge+b.width/2;o=seek(axis,b,hb);require(o.refused && std::string(o.refused)=="HINT_BELOW_BUT_OPEN" && o.ticks==0,"below but open"+t);}
        // 8. The hint says 40 above, the loaded arm fell to -60 (POWER) - doubt 1 of build 42: now refused unconfirmed
        //    (ABOVE_NEEDS_CONFIRM, zero motion). The owner's ABOVE (wrong here): down hint + margin, HINT_BOUND, never up.
        //    The owner's BELOW: up as today, homes.
        {Arm a=arm_for(axis,w,40);Hint h=hint_at(a,axis,H_POWER);a.x=-deg(60);
         Out o=seek(axis,a,h);require(o.refused && std::string(o.refused)=="ABOVE_NEEDS_CONFIRM" && o.ticks==0,"fell, above hint: refused"+t);
         o=seek(axis,a,h,false,false,1,true);require(!o.refused && o.result==R_HINT_BOUND && o.peak==a.x,"down bound (ABOVE): "+std::string(result_name(o.result))+t);
         const int64_t travel=a.x-o.end;require(travel<=int64_t(h.e)+md_counts(kHintMarginMd,kGear)+4 && travel>=int64_t(h.e)+md_counts(kHintMarginMd,kGear)-4,"down travel = hint + margin: "+S(travel)+t);
         o=seek(axis,a,h,false,true);homed_ok(o,a,"fell, BELOW over an above hint"+t);}
        // Up-search bound: the hint says 20 below, the sensor is stuck closed: up stops at hint + margin, HINT_BOUND.
        {Arm a=arm_for(axis,w,-20);Hint h=hint_at(a,axis);a.stuck=1;
         Out o=seek(axis,a,h);require(!o.refused && o.result==R_HINT_BOUND,"up bound "+std::string(result_name(o.result))+t);check_bound(o,axis,a,false,"up bound"+t);
         // the hint wrong: the arm is really 30 above home and closed: the up search from the hint stops at the bound.
         Arm b=arm_for(axis,w,30);Hint hb=hint_at(arm_for(axis,w,-20),axis);o=seek(axis,b,hb);
         require(o.result==R_HINT_BOUND,"wrong hint up bound "+std::string(result_name(o.result))+t);
         // A hint that is wrong upward (the arm was lifted while the board could not see it) is not covered by the
         // height bound; the upward TRAVEL still is: hinted distance below the edge / home + margin.
         const int64_t eu=hb.e,hu=int64_t(hb.e)-kOff[axis];
         require(o.peak-o.start<=std::max<int64_t>(std::max<int64_t>(-eu,-hu),0)+md_counts(kHintMarginMd,kGear),"wrong hint: travel up "+S(o.peak-o.start)+t);}
        // Stuck open (dead sensor / unplugged: OPEN) with or without a hint: down at most the axis' cap, OPEN_NOT_CLEARED there, never up.
        {const int64_t cap=down_cap(kOff[axis],1,kGear);
         for(double at:{-30.0,10.0,0.0}) for(int with=0;with<2;++with) {
             Arm b=arm_for(axis,w,at);Hint hb=hint_at(b,axis);b.stuck=2;
             const bool below_edge=b.x-b.edge< -int64_t(md_counts(kHintTolMd,kGear));
             Out o=seek(axis,b,with?hb:Hint{});
             if(with && below_edge){require(o.refused && std::string(o.refused)=="HINT_BELOW_BUT_OPEN","stuck open, hint below: refused"+t);continue;}
             require(o.result==R_OPEN_NOT_CLEARED && o.peak==b.x && b.x-o.end==cap,"stuck open: "+std::string(result_name(o.result))+" down "+S(b.x-o.end)+" cap "+S(cap)+t);}}
        // A magnet wider than the cap, the arm at its top inside it: OPEN_NOT_CLEARED at the cap (no longer the old 110 deg).
        {Arm a=arm_for(axis,30,0);a.x=a.edge+deg(25);Out o=seek(axis,a,Hint{});
         require(o.result==R_OPEN_NOT_CLEARED && a.x-o.end==down_cap(kOff[axis],1,kGear) && o.peak==a.x,"wide magnet: "+std::string(result_name(o.result))+t);}
        // Explicit DOWN: without ABOVE capped (no magnet within the cap: DOWN_CAP, never up); with ABOVE build 37's DOWN, homes.
        {Arm a=arm_for(axis,w,40);Out o=seek(axis,a,Hint{},true);
         require(o.plan==PL_DOWN_FLAG && o.result==R_DOWN_CAP && o.peak==a.x && a.x-o.end==down_cap(kOff[axis],1,kGear),"DOWN capped "+std::string(result_name(o.result))+t);
         o=seek(axis,a,Hint{},true,false,1,true);homed_ok(o,a,"DOWN ABOVE"+t);require(o.plan==PL_DOWN_FLAG && o.peak==a.x,"DOWN flag never up");
         // DOWN without ABOVE just above a magnet: inside the cap, homes.
         Arm c=arm_for(axis,w,0);c.x=c.edge+c.width+deg(1);o=seek(axis,c,Hint{},true);
         if(c.x-c.edge+std::max<int64_t>(deg(3.5),-kOff[axis])<=int64_t(down_cap(kOff[axis],1,kGear))){homed_ok(o,c,"DOWN capped, near"+t);}
         else require(o.result==R_DOWN_CAP || o.result==R_OPEN_NOT_CLEARED || o.result==R_NO_RECLOSE || o.result==R_HOME_RANGE || o.result==R_OK,"DOWN capped near "+std::string(result_name(o.result))+t);}        // The magnet disappears after the down pass (sensor dies closed below it): REFIND_LOST within the window.
        {Arm a=arm_for(axis,w,0);a.x=a.edge+a.width/2;Params p=base(axis,1,false,false);require(!plan_start(p,false,Hint{},kGear,kOff[axis]),"plan");
         Seeker k;k.begin(p,0);int64_t x=a.x;uint64_t now=0;int32_t last=0;int64_t peak=x;int ticks=0;
         while(k.stage!=DONE && ++ticks<2000000){now+=1000;Arm c=a;c.x=x;if(k.stage==FAST)c.stuck=1;
             const int32_t tt=k.step(now,int32_t(x-a.x),c.closed());x=a.x+last;last=tt;peak=std::max(peak,x);}
         require(k.result==R_REFIND_LOST,"refind lost "+std::string(result_name(k.result))+t);
         require(peak<=a.edge+md_counts(kRefindMd,kGear)+2,"refind window passed: "+S(peak-a.edge)+t);}
    }
}
// START_CHANGED: the sensor differs at the first tick from the plan: no motion, a fault result.
static void start_changed() {
    Params p=base(0,1,false,true);require(!plan_start(p,true,Hint{},kGear,kOff[0]),"plan");
    Seeker k;k.begin(p,0);const int32_t t=k.step(1000,0,false);
    require(k.result==R_START_CHANGED && k.stage==DONE && t==0 && result_faults(k.result) && std::string(fault_reason(k.result))=="SEEK_START_CHANGED","start changed");
    for(int r=0;r<R_COUNT;++r)require(result_name(r)[0]!='?' && fault_reason(r)[0]=='S',"names "+S(r));
}
// Six at once: mixed masks, all or nothing.
static void six() {
    Params sp[6];Hint h[6];uint8_t hall=0;
    Cal c;for(int i=0;i<6;++i){CalCmd s;s.op=0;s.axis=i;s.offset=kOff[i];s.dir=1;s.clock=0;apply_cal(c,s,kGear);CalCmd m;m.op=4;m.axis=i;m.max=int32_t(md_counts(110000,kGear));apply_cal(c,m,kGear);}
    Request6 q;q.mask=63;q.mode=1;q.speed=6000;q.approach=500;q.travel=110000;q.reps=1;q.timeout_s=900;q.beyond=true;
    // M0 fallen + BELOW, M1 in magnet, M2 above with hint, M3 fallen with hint, M4 fallen no hint (refused), M5 DOWN.
    Arm a[6]={arm_for(0,4,-60),arm_for(1,4,0),arm_for(2,4,40),arm_for(3,4,-50),arm_for(4,4,-60),arm_for(5,4,30)};
    a[1].x=a[1].edge+a[1].width/2;
    h[2]=hint_at(a[2],2);h[3]=hint_at(a[3],3,H_NVS);
    for(int i=0;i<6;++i)if(a[i].closed())hall|=uint8_t(1u<<i);
    // Build 42b: M2 (above, hint) and M5 (DOWN) carry the owner's ABOVE (else ABOVE_NEEDS_CONFIRM / DOWN capped).
    q.down_mask=32;q.below_mask=1;q.above_mask=4|32;
    require(!make_params6(q,kGear,int32_t(md_counts(60000,kGear)),c,sp),"params6");
    int bad=-2;uint8_t ref=0;Params keep[6];for(int i=0;i<6;++i)keep[i]=sp[i];
    const char* w=plan_start6(sp,63,hall,h,kGear,c,&bad,&ref);
    require(w && std::string(w)=="CLOSED_NO_HINT" && bad==4 && ref==0x10,"six: M4 refused, the run refused");
    for(int i=0;i<6;++i)require(!sp[i].guard,"a refused six-axis plan left params changed");
    // With M4 confirmed below: every axis planned, each homes.
    q.below_mask=1|16;require(!make_params6(q,kGear,int32_t(md_counts(60000,kGear)),c,sp),"params6 b");
    // (and without ABOVE M2 alone refuses: ABOVE_NEEDS_CONFIRM, need reported)
    {Request6 n=q;n.above_mask=32;Params t6[6];require(!make_params6(n,kGear,int32_t(md_counts(60000,kGear)),c,t6),"params6 c");int32_t need[6];uint8_t rf=0;int b2=-1;
     const char* w2=plan_start6(t6,63,hall,h,kGear,c,&b2,&rf,need);require(w2 && std::string(w2)=="ABOVE_NEEDS_CONFIRM" && b2==2 && rf==4 && need[2]>int32_t(md_counts(kDownCeilMd,kGear)) && need[0]==0,"six: M2 above unconfirmed");}
    require(!plan_start6(sp,63,hall,h,kGear,c,&bad,&ref) && ref==0,"six planned");
    const int want[6]={PL_BELOW,PL_MAGNET,PL_HINT_DOWN,PL_HINT_UP,PL_BELOW,PL_DOWN_FLAG};
    for(int i=0;i<6;++i)require(sp[i].plan==want[i],"plan of M"+S(i)+" "+plan_name(sp[i].plan));
    // Run all six on their arms in the same ticks.
    Seeker k[6];int64_t start[6],peak[6];int32_t last[6]={};
    for(int i=0;i<6;++i){k[i].begin(sp[i],0);start[i]=a[i].x;peak[i]=a[i].x;}
    uint64_t now=0;bool any=true;int ticks=0;
    while(any && ++ticks<3000000){any=false;now+=1000;
        for(int i=0;i<6;++i){if(k[i].stage==DONE)continue;any=true;const int32_t t=k[i].step(now,int32_t(a[i].x-start[i]),a[i].closed());a[i].x=start[i]+last[i];last[i]=t;peak[i]=std::max(peak[i],a[i].x);}}
    for(int i=0;i<6;++i){a[i].x=start[i]+last[i];require(k[i].result==R_OK && std::llabs(a[i].x)<=6,"six: M"+S(i)+" "+result_name(k[i].result)+" at "+S(a[i].x));
        if(i!=0 && i!=4)require(peak[i]<=bound_any(i,start[i]),"six bound M"+S(i));}
    require(peak[2]==start[2] && peak[5]==start[5],"six: the axes above never rose");
}
// hint_after_seek: an edge seen gives a fresh hint; a usable hint is carried; else none.
static void after_seek() {
    Arm a=arm_for(3,4,-20);Out o=seek(3,a,Hint{},false,true,0);require(o.result==R_OK && o.end==a.x,"measure");
    const Hint h=hint_after_seek(Hint{},o.k,int32_t(o.end-o.start),a.closed(),kGear);
    require(h.valid && h.cls==H_RAM && std::llabs(int64_t(h.e)-(a.x-a.edge))<=6,"edge seen: e "+S(h.e)+" true "+S(a.x-a.edge));
    // A failed seek with no edge but a usable hint: carried by the counts moved.
    Arm b=arm_for(3,4,-20);Hint hb=hint_at(b,3);b.stuck=1;Out f=seek(3,b,hb);require(f.result==R_HINT_BOUND,"bound");
    const Hint h2=hint_after_seek(hb,f.k,int32_t(f.end-f.start),true,kGear);
    require(h2.valid && h2.e==hb.e+int32_t(f.end-f.start),"carried");
    // No hint, no edge, moved: none. No motion: unchanged.
    require(!hint_after_seek(Hint{},f.k,int32_t(f.end-f.start),true,kGear).valid,"none");
    Hint stale=hb;stale.cls=H_STALE;Seeker z;require(hint_after_seek(stale,z,0,true,kGear).cls==H_STALE,"unchanged when nothing moved");
}
// ---- the store ----
static std::map<std::string,int32_t> st;static int writes=0,cut=-1;
static bool set_(const char* k,int32_t v){if(cut>=0 && writes>=cut)return false;++writes;st[k]=v;return true;}
static bool get_(const char* k,int32_t* v){auto it=st.find(k);if(it==st.end())return false;*v=it->second;return true;}
static void store() {
    st.clear();writes=0;
    HintKeeper k;k.boot(get_);require(k.stored==NONE && !k.store_holds() && !k.moving,"empty store: no hint");
    Cal c;for(int i=0;i<6;++i){CalCmd s;s.op=0;s.axis=i;s.offset=kOff[i];s.dir=1;s.clock=0;apply_cal(c,s,kGear);}
    int32_t pos[6]={},tgt[6]={};uint64_t now=0;
    // Never homed: no writes ever.
    for(int i=0;i<100;++i){now+=1000000;k.track(now,0,pos,tgt,0x3f,c,kGear);require(k.maybe_save(now,set_,true)==0,"no hint: no save");}
    require(k.before_motion(set_) && writes==0,"no hint: no marker");
    // Homed, paused high (all six 40 deg above home), engine stopped: one save after kHintRestUs.
    for(int i=0;i<6;++i)pos[i]=tgt[i]=int32_t(deg(40));
    k.track(now,0x3f,pos,tgt,0x3f,c,kGear);
    now+=kHintRestUs/2;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);require(k.maybe_save(now,set_,true)==0,"not at rest long enough");
    now+=kHintRestUs;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);
    require(k.maybe_save(now,set_,false)==0,"engine running: no save");
    require(k.maybe_save(now,set_,true)==1 && writes==9 && st.at("hn_mv")==0 && k.saves==1,"rest save: 9 writes ("+S(writes)+")");
    for(const auto& kv:st)require(kv.first.size()<=15,"key length");
    // Nothing changed: no more writes.
    for(int i=0;i<50;++i){now+=1000000;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);require(k.maybe_save(now,set_,true)==0,"unchanged: no save");}
    require(writes==9,"no writes while unchanged");
    // PCB power lost here (paused high, no motion): boot reads NVS hints, usable, and plan_start takes the arm down.
    {HintKeeper b;b.boot(get_);require(b.stored==OK && !b.moving,"boot ok");
     for(int i=0;i<6;++i){require(hint_usable(b.ram[i],kGear) && b.ram[i].cls==H_NVS && b.ram[i].e==int32_t(deg(40))+kOff[i] && b.ram[i].closed,"nvs hint "+S(i));
         Arm a=arm_for(i,4,40);Out o=seek(i,a,b.ram[i]);require(o.refused && std::string(o.refused)=="ABOVE_NEEDS_CONFIRM","after reboot: 40 deg above needs ABOVE (42b)");
         o=seek(i,a,b.ram[i],false,false,1,true);homed_ok(o,a,"after reboot M"+S(i));require(o.plan==PL_HINT_DOWN && o.peak==a.x,"after reboot down first");}}
    // Motion starts from the saved rest: one marker write; a small move (< 1 deg) and rest: only the marker cleared.
    require(k.before_motion(set_) && writes==10 && st.at("hn_mv")==1 && k.marks==1,"marker");
    require(k.before_motion(set_) && writes==10,"marker once");
    // PCB power lost while moving: boot says STALE, refused without BELOW.
    {HintKeeper b;b.boot(get_);require(b.moving && b.ram[0].valid && b.ram[0].cls==H_STALE && !hint_usable(b.ram[0],kGear),"stale at boot");
     Arm a=arm_for(0,4,40);Out o=seek(0,a,b.ram[0]);require(o.refused && std::string(o.refused)=="CLOSED_HINT_STALE" && o.ticks==0,"stale refused");
     o=seek(0,arm_for(0,4,-60),b.ram[0],false,true);homed_ok(o,arm_for(0,4,-60),"stale + BELOW");}
    pos[0]=tgt[0]=pos[0]+int32_t(deg(0.5));
    now+=1000;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);now+=kHintRestUs+1;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);
    require(k.maybe_save(now,set_,true)==1 && writes==11 && st.at("hn_mv")==0,"marker cleared, values kept: "+S(writes));
    // Rate limit: a big change inside kHintGapUs waits.
    require(k.before_motion(set_) && writes==12,"marker 2");
    for(int i=0;i<6;++i)pos[i]=tgt[i]=0;
    now+=1000;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);now+=kHintRestUs+1;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);
    require(k.maybe_save(now,set_,true)==0,"inside the gap");
    now+=kHintGapUs;k.track(now,0x3f,pos,tgt,0x3f,c,kGear);require(k.maybe_save(now,set_,true)==1 && writes==12+8,"after the gap: 8 writes (marker already 1): "+S(writes));
    // A save cut at each write: the next boot never sees a whole-looking hint that is not the one saved last.
    for(int at=0;at<=9;++at) {
        st.clear();writes=0;cut=-1;HintKeeper w;w.boot(get_);
        for(int i=0;i<6;++i)pos[i]=tgt[i]=int32_t(deg(10));
        w.track(0,0x3f,pos,tgt,0x3f,c,kGear);w.track(kHintRestUs+1,0x3f,pos,tgt,0x3f,c,kGear);require(w.maybe_save(kHintRestUs+1,set_,true)==1,"first save");
        require(w.before_motion(set_),"mark");
        for(int i=0;i<6;++i)pos[i]=tgt[i]=int32_t(deg(30));
        cut=writes+at;
        uint64_t t=kHintGapUs*3;w.track(t,0x3f,pos,tgt,0x3f,c,kGear);w.track(t+kHintRestUs+1,0x3f,pos,tgt,0x3f,c,kGear);const int r=w.maybe_save(t+kHintRestUs+1,set_,true);cut=-1;
        HintKeeper b;b.boot(get_);
        if(at>=8)require(r==1 && !b.moving && b.ram[0].e==int32_t(deg(30))+kOff[0] && b.ram[0].cls==H_NVS,"whole save at cut "+S(at));
        else require(r==-1 && (b.stored!=OK || b.moving),"cut at "+S(at)+": boots stale or none, never NVS");
    }
    // Bad values: none.
    st.clear();st["hn_m"]=int32_t(1u<<24)|(1<<16)|1;st["hn_mv"]=0;st["hn_e0"]=999999999;{HintKeeper b;b.boot(get_);require(b.stored==BAD && !b.ram[0].valid,"bad e");}
    st["hn_m"]=5;{HintKeeper b;b.boot(get_);require(b.stored==BAD,"bad format");}
    st.erase("hn_mv");st["hn_m"]=int32_t(1u<<24)|(1<<16)|1;st["hn_e0"]=100;{HintKeeper b;b.boot(get_);require(b.stored==OK && b.ram[0].cls==H_STALE,"no marker key: stale");}
    // Power event: RAM -> POWER (NVS stays NVS).
    {HintKeeper b;b.ram[0].valid=true;b.ram[0].cls=H_RAM;b.ram[1].valid=true;b.ram[1].cls=H_NVS;b.power_event();require(b.ram[0].cls==H_POWER && b.ram[1].cls==H_NVS,"power event");}
    // Worst case per hour: one save (<= 9 writes) per kHintGapUs, one marker per save.
    const double per_hour=3600e6/double(kHintGapUs)*10;
    std::printf("store: rest save 9 writes, marker 1; worst case %.0f NVS writes per hour of start/stop every %llu s; none while a run streams (engine running)\n",
        per_hour,(unsigned long long)(kHintGapUs/1000000));
}
int main() {
    try {
        grammar();legacy();start_changed();table();six();after_seek();store();
        std::printf("r14 homing build 42: %lld checks passed (stated bound: peak above home <= max(start,0) + max(0,-offset) + %ld + %ld counts at gear 1)\n",
            checks,(long)md_counts(kHintMarginMd,kGear),(long)md_counts(kHintTolMd,kGear));
        std::printf("build 42b: %lld runs without ABOVE checked against the down ceiling %ld counts; deepest %lld counts; caps M0..M5 %ld %ld %ld %ld %ld %ld\n",
            down_checked,(long)md_counts(kDownCeilMd,kGear),(long long)worst_down,(long)down_cap(kOff[0],1,1),(long)down_cap(kOff[1],1,1),(long)down_cap(kOff[2],1,1),
            (long)down_cap(kOff[3],1,1),(long)down_cap(kOff[4],1,1),(long)down_cap(kOff[5],1,1));
        return 0;
    } catch(const std::exception& e) {std::printf("FAIL after %lld checks: %s\n",checks,e.what());return 1;}
}
