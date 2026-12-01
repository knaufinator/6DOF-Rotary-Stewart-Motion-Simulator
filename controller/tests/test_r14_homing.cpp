// PC tests of build 37: the homing seek (R14Homing.h) and its place in the commissioning model.
//   - grammar: COM:SEEK tail and COM:HOMECAL, every bound +-1, malformed lines;
//   - the seeker on a modelled arm and Hall sensor (NJK-5002D: closed = no magnet, open in the magnet
//     zone; hysteresis and jitter): edge found from a fallen start, repeatability over reps, the edge
//     never found inside travel (NO_EDGE) or inside max steps (MAX_STEPS, stopped exactly at the
//     bound), started in the magnet (START_OPEN, no motion), DOWN from above home, stuck open / closed,
//     mode 1 home = edge + offset, HOME_RANGE, the motion bounds (speed, acceleration, the search
//     bound never passed, no reversal after a failure), gears 1 and 2, tick periods 1 ms / 5 ms / random;
//   - the calibration store: round trip, every key, a save cut at each write, out of range = BAD;
//   - Model::seek_start / seek_tick: every precondition, every fault (E-stop, field, alarm, IO,
//     permission, heartbeat, time, other axis, follow, pad, the hard bound), the latched fault of a
//     failed result, the end states (measure: OFF at 0, reference kept; sensor reference: rebase asked).
#include "R14Homing.h"
#include "R14CommissionModel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
static long long checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}
using namespace r14home;
static std::string S(long long v){return std::to_string(v);}

// ---- grammar ----
static void grammar() {
    Request r;
    require(parse_tail("0 1 0 5000 500 200000 3 120 FAR",r) && r.axis==0 && r.dir==1 && r.mode==0 && r.speed==5000 && r.approach==500 &&
            r.travel==200000 && r.reps==3 && r.timeout_s==120 && r.beyond && !r.down,"full line");
    require(parse_tail("5 -1 1 100 50 1000 1 5",r) && r.axis==5 && r.dir==-1 && r.mode==1 && !r.beyond && !r.down,"lowest bounds");
    require(parse_tail("2 +1 0 20000 2000 270000 5 900 FAR DOWN",r) && r.beyond && r.down && r.dir==1,"highest bounds, FAR DOWN");
    require(parse_tail("2 1 0 20000 2000 60000 5 900 DOWN",r) && !r.beyond && r.down,"DOWN alone");
    const char* bad[]={"","0","6 1 0 5000 500 20000 1 60","0 0 0 5000 500 20000 1 60","0 2 0 5000 500 20000 1 60","0 1 2 5000 500 20000 1 60",
        "0 1 0 99 50 20000 1 60","0 1 0 20001 500 20000 1 60","0 1 0 5000 49 20000 1 60","0 1 0 5000 2001 20000 1 60","0 1 0 1000 1001 20000 1 60",
        "0 1 0 5000 500 999 1 60","0 1 0 5000 500 270001 1 60","0 1 0 5000 500 20000 0 60","0 1 0 5000 500 20000 6 60","0 1 0 5000 500 20000 1 4",
        "0 1 0 5000 500 20000 1 901","0 1 0 5000 500 20000 1 60 far","0 1 0 5000 500 20000 1 60 DOWN FAR","0 1 0 5000 500 20000 1 60 FAR FAR",
        "0 1 0 5000 500 20000 1 60 X","0 1 0 5000.5 500 20000 1 60","0 1 0 5000 500 20000 1 60x","0 1 0 0x10 500 20000 1 60","- 1 0 5000 500 20000 1 60",
        "0 1 0 5000 500 20000 1","0 1 0 5000 500 20000 1 60 FARX","0 1 0 99999999999999999999 500 20000 1 60"};
    for(const char* b:bad)require(!parse_tail(b,r),std::string("malformed SEEK taken: ")+b);
    CalCmd c;
    require(parse_cal("SAVE",c) && c.op==2,"SAVE");require(parse_cal(" LOAD ",c) && c.op==3,"LOAD");
    require(parse_cal("3 OFF",c) && c.op==1 && c.axis==3,"OFF");
    require(parse_cal("4 MAX 125000",c) && c.op==4 && c.axis==4 && c.max==125000,"MAX");
    require(parse_cal("0 0 1 0",c) && c.op==0 && c.offset==0 && c.dir==1 && c.clock==0,"home at the sensor");
    require(parse_cal("1 -125000 -1 6",c) && c.offset==-125000 && c.dir==-1 && c.clock==6,"6 o'clock");
    require(parse_cal("2 62500 1 3",c) && c.clock==3,"3 o'clock");require(parse_cal("2 0 1 12",c) && c.clock==12,"12");
    const int64_t m1=md_counts(kOffsetMaxMd,1);
    require(parse_cal(("0 "+S(m1)+" 1 3").c_str(),c) && !parse_cal(("0 "+S(m1+1)+" 1 3").c_str(),c) && !parse_cal(("0 "+S(-m1-1)+" 1 3").c_str(),c),"offset bound");
    require(parse_cal(("0 MAX "+S(md_counts(kMaxStepsMaxMd,1))).c_str(),c) && !parse_cal(("0 MAX "+S(md_counts(kMaxStepsMaxMd,1)+1)).c_str(),c) && !parse_cal("0 MAX -1",c),"max bound");
    const char* badc[]={"","6 OFF","0","0 1","0 1 1","0 1 0 3","0 1 2 3","0 1 1 4","0 1 1 9","0 1 1 13","SAVE 1","0 OFF 1","0 MAX","0 MAX 1 2","save","0 1 1 3 X","-1 OFF"};
    for(const char* b:badc)require(!parse_cal(b,c),std::string("malformed HOMECAL taken: ")+b);
}

// ---- calibration ----
static int kClocks4(int i){static const int c[4]={0,12,3,6};return c[i%4];}
static Cal cal_with(int gear,int axis,int32_t off,int32_t dir,int32_t clock,int32_t max) {
    Cal c;CalCmd s;s.op=0;s.axis=axis;s.offset=off;s.dir=dir;s.clock=clock;
    require(!apply_cal(c,s,gear),"set");
    CalCmd m;m.op=4;m.axis=axis;m.max=max;require(!apply_cal(c,m,gear),"max");
    return c;
}
static void calibration() {
    std::map<std::string,int32_t> st;static std::map<std::string,int32_t>* sp;sp=&st;
    static int writes=0,cut_at=-1;
    Set set=[](const char* k,int32_t v){if(cut_at>=0 && writes>=cut_at)return false;++writes;(*sp)[k]=v;return true;};
    Get get=[](const char* k,int32_t* v){auto it=sp->find(k);if(it==sp->end())return false;*v=it->second;return true;};
    Cal c;require(load(get,c)==NONE && !c.any(),"empty store");
    Cal a;
    for(int i=0;i<6;++i){CalCmd s;s.op=0;s.axis=i;s.offset=(i-2)*20000;s.dir=i%2?-1:1;s.clock=kClocks4(i);require(!apply_cal(a,s,1),"set axis "+S(i));
        CalCmd m;m.op=4;m.axis=i;m.max=100000+i;require(!apply_cal(a,m,1),"max axis "+S(i));}
    writes=0;{const bool ok=save(set,a);require(ok,"save");require(writes==kKeys+1,"save writes "+S(writes));}   // hm_ok twice: 0 first, 1 last
    require(st.size()==size_t(kKeys) && st.at("hm_ok")==1 && st.at("hm_gear")==1 && st.at("hm_max5")==100005,"keys");
    for(const auto& kv:st)require(kv.first.size()<=15,"key length "+kv.first);
    require(load(get,c)==OK && c==a,"round trip");
    // A save cut at each write: the old store or BAD, never a mix.
    Cal old=cal_with(2,0,0,1,0,50000);
    for(int k=0;k<=kKeys+1;++k) {
        st.clear();cut_at=-1;writes=0;require(save(set,old),"old");
        cut_at=k;writes=0;const bool ok=save(set,a);cut_at=-1;
        Cal l;const int r=load(get,l);
        if(k>=kKeys+1)require(ok && r==OK && l==a,"complete save");
        else if(k==0)require(!ok && r==OK && l==old,"cut before the first write keeps the old store");
        else require(!ok && r==BAD && !l.any(),"cut at write "+S(k)+" boots BAD");
    }
    // Out of range or broken values: BAD.
    st.clear();require(save(set,a),"save");
    {auto b=st;st["hm_dc2"]=1999;require(load(get,c)==BAD,"bad dc");st=b;}
    {auto b=st;st["hm_dc2"]=1071;require(load(get,c)==BAD,"bad clock");st=b;}
    {auto b=st;st["hm_gear"]=3;require(load(get,c)==BAD,"bad gear");st=b;}
    {auto b=st;st["hm_max1"]=-1;require(load(get,c)==BAD,"negative max");st=b;}
    {auto b=st;st["hm_off0"]=int32_t(md_counts(kOffsetMaxMd,1)+1);require(load(get,c)==BAD,"offset out of range");st=b;}
    {auto b=st;st.erase("hm_off4");require(load(get,c)==BAD,"missing key");st=b;}
    {auto b=st;st["hm_ok"]=0;require(load(get,c)==BAD,"ok 0");st=b;}
    require(load(get,c)==OK,"restored");
    // Saved empty.
    st.clear();require(save(set,Cal{}) && st.size()==1 && st.at("hm_ok")==kSavedEmpty && load(get,c)==NONE,"saved empty");
    // apply_cal rules.
    Cal g2=cal_with(2,0,100,1,0,1000);
    {CalCmd s;s.op=0;s.axis=1;s.offset=5;s.dir=1;s.clock=3;Cal t=g2;require(apply_cal(t,s,1)==std::string("CAL_GEAR_DIFFERS") && t==g2,"mixed gears refused");}
    {CalCmd s;s.op=4;s.axis=0;s.max=7;Cal t=g2;require(apply_cal(t,s,1)==std::string("CAL_GEAR_DIFFERS"),"max at another gear while the home is set");}
    {CalCmd s;s.op=1;s.axis=0;Cal t=g2;require(!apply_cal(t,s,1) && t.max_steps[0]==1000 && !t.ax[0].set && t.gear==2,"OFF keeps the max steps");}
    {CalCmd s;s.op=4;s.axis=0;s.max=int32_t(md_counts(kMaxStepsMaxMd,2)+1);Cal t;require(apply_cal(t,s,2)==std::string("MAX_RANGE"),"max range at gear 2");}
    {CalCmd s;s.op=0;s.axis=0;s.offset=int32_t(md_counts(kOffsetMaxMd,2)+1);s.dir=1;s.clock=6;Cal t;require(apply_cal(t,s,2)==std::string("OFFSET_RANGE"),"offset range at gear 2");}
    {CalCmd s;s.op=0;s.axis=0;Cal t;require(apply_cal(t,s,0)==std::string("GEAR_INVALID"),"gear invalid");}
    {Cal t=g2;CalCmd s;s.op=1;s.axis=0;require(!apply_cal(t,s,2),"off");CalCmd m;m.op=4;m.axis=0;m.max=0;require(!apply_cal(t,m,2) && !t.any() && t.gear==0,"all cleared: no gear");}
}

// ---- the arm and its sensor ----
struct Arm {
    int64_t x=0;            // physical counts (follows the target, with lag ticks)
    int64_t lo=0,hi=0;      // magnet zone: open inside [lo,hi]
    int64_t hyst=0;         // the output stays open this far outside the zone once open
    int jitter=0;           // the thresholds move by up to +-jitter counts at each crossing
    int stuck=0;            // 1 stuck closed, 2 stuck open
    bool open=false;
    int64_t jl=0,jh=0;
    std::mt19937 rng{7};
    bool closed() {
        if(stuck==1)return true;
        if(stuck==2)return false;
        if(!open){if(x>=lo+jl && x<=hi+jh){open=true;roll();}}
        else if(x<lo-hyst+jl || x>hi+hyst+jh){open=false;roll();}
        return !open;
    }
    void roll(){if(jitter){std::uniform_int_distribution<int> d(-jitter,jitter);jl=d(rng);jh=d(rng);}}
};
struct Run {
    Seeker k; std::vector<int32_t> tgt; std::vector<uint64_t> at; std::vector<int> stg; int ticks=0; bool reversed_after_fail=false;
};
// Runs a seek to its end on the arm; dt_us 0 = random 700..3000 us.
static Run run(const Params& p,Arm& arm,uint64_t dt_us,int lag=1,int max_ticks=4000000) {
    Run r;uint64_t now=1000;r.k.begin(p,now);std::vector<int32_t> pending;
    std::mt19937 rng(11);std::uniform_int_distribution<int> dd(700,3000);
    int fail_dir=0;int32_t fail_at=0;bool failed=false;
    while(r.k.stage!=DONE) {
        now+=dt_us?dt_us:uint64_t(dd(rng));
        const int32_t pos=int32_t(arm.x);
        const int32_t t=r.k.step(now,pos,arm.closed());
        if(!failed && result_faults(r.k.result)) {failed=true;fail_at=t;fail_dir=0;}
        else if(failed && t!=fail_at) {
            const int d=t>fail_at?1:-1;
            if(fail_dir && d!=fail_dir)r.reversed_after_fail=true;
            fail_dir=d;fail_at=t;
        }
        r.tgt.push_back(t);r.at.push_back(now);r.stg.push_back(r.k.stage);
        pending.push_back(t);
        if(int(pending.size())>lag){arm.x=pending.front();pending.erase(pending.begin());}
        if(++r.ticks>max_ticks)throw std::runtime_error("seek did not end");
    }
    return r;
}
static Params params(int gear,int dir,int mode,int32_t speed_md,int32_t appr_md,int32_t travel_md,int reps,int32_t max_md,int32_t off=0,bool down=false) {
    Request q;q.axis=0;q.dir=dir;q.mode=mode;q.speed=speed_md;q.approach=appr_md;q.travel=travel_md;q.reps=reps;q.timeout_s=900;q.beyond=true;q.down=down;
    Cal c=cal_with(gear,0,off,dir,0,int32_t(md_counts(max_md,gear)));
    Params p;const char* why=make_params(q,gear,int32_t(md_counts(60000,gear)),c,p);
    require(!why,std::string("params refused: ")+(why?why:""));
    return p;
}
// Motion bounds over the whole run: speed, acceleration over 10 ms windows, the search bound.
static void motion_bounds(const Run& r,const Params& p,const std::string& what) {
    for(size_t i=1;i<r.tgt.size();++i) {
        const double dt=double(r.at[i]-r.at[i-1])*1e-6,dts=dt>kMaxDtUs*1e-6?kMaxDtUs*1e-6:dt;
        const double d=std::abs(double(r.tgt[i])-r.tgt[i-1]);
        require(d<=p.speed*dts+2.0,what+": speed above the bound at tick "+S(i)+": "+std::to_string(d));
        require(std::abs(r.tgt[i])<=p.bound,what+": past the search bound at tick "+S(i));
    }
    // Second difference over windows of w ticks: <= a w^2 + rounding.
    const size_t w=10;
    for(size_t i=0;i+2*w<r.tgt.size();i+=3) {
        const double t1=double(r.at[i+w]-r.at[i])*1e-6,t2=double(r.at[i+2*w]-r.at[i+w])*1e-6;
        const double v1=(double(r.tgt[i+w])-r.tgt[i])/t1,v2=(double(r.tgt[i+2*w])-r.tgt[i+w])/t2;
        const double tm=0.5*(t1+t2);
        require(std::abs(v2-v1)<=p.accel*tm*1.6+4.0/std::min(t1,t2)+kCreepCps*2,what+": acceleration above the bound near tick "+S(i)+": dv "+std::to_string(v2-v1));
    }
}
// Build 37b: every tick of GOHOME moves at most the approach speed (plus rounding), and the GOHOME
// move lasts at least its distance / approach (minus the ramp rounding).
static void gohome_slow(const Run& r,const Params& p,const std::string& what) {
    size_t first=0,last=0;bool any=false;
    for(size_t i=1;i<r.tgt.size();++i) {
        if(r.stg[i]!=GOHOME)continue;
        if(!any){first=i;any=true;}last=i;
        const double dts=std::min(double(r.at[i]-r.at[i-1]),double(kMaxDtUs))*1e-6;
        const double d=std::abs(double(r.tgt[i])-r.tgt[i-1]);
        require(d<=p.approach*dts+2.0,what+": GOHOME faster than the approach at tick "+S(int64_t(i))+": "+std::to_string(d));
    }
    const int32_t from=r.tgt[first?first-1:0],dist=std::abs(r.k.home-from);
    if(dist>0) {
        require(any,what+": a GOHOME move");
        const double secs=double(r.at[last]-r.at[first-1])*1e-6;
        require(secs+0.02>=double(dist)/double(p.approach)*0.98-double(kMaxDtUs)*1e-6,what+": GOHOME took "+std::to_string(secs)+" s for "+S(dist)+" counts");
    }
}
static void seeker() {
    for(int gear=1;gear<=2;++gear) {
        const double ppd=500000.0/(360.0*gear);
        for(uint64_t dt:{uint64_t(1000),uint64_t(5000),uint64_t(0)}) {
            const std::string tag=" gear "+S(gear)+" dt "+S(int64_t(dt));
            // Fallen 40 deg below the sensor (home at the sensor); edge at +40 deg, magnet 4 deg wide.
            {Arm a;a.lo=int64_t(40*ppd);a.hi=int64_t(44*ppd);a.hyst=int64_t(0.2*ppd);a.jitter=2;
             const Params p=params(gear,1,0,5000,500,200000,3,80000);
             Run r=run(p,a,dt);
             require(r.k.result==R_OK && r.k.n==3,"edge found"+tag+": "+result_name(r.k.result));
             require(std::abs(r.k.coarse-a.lo)<=int64_t(p.speed*0.016)+4,"coarse edge"+tag+": "+S(r.k.coarse)+" vs "+S(a.lo));
             const int64_t tol=int64_t(p.approach*double(dt?dt:3000)*1e-6*3)+6;
             for(int i=0;i<3;++i)require(std::abs(r.k.edges[i]-a.lo)<=tol,"fine edge "+S(i)+tag+": "+S(r.k.edges[i])+" vs "+S(a.lo)+" tol "+S(tol));
             require(r.k.spread<=2*tol,"spread"+tag+": "+S(r.k.spread));
             require(r.tgt.back()==0 && a.x==0,"measure ends at the start"+tag);
             motion_bounds(r,p,"edge found"+tag);}
            // Repeatability: 5 reps, no jitter: spread within the sample quantum.
            {Arm a;a.lo=int64_t(25*ppd);a.hi=int64_t(30*ppd);
             const Params p=params(gear,1,0,10000,200,100000,5,100000);
             Run r=run(p,a,dt);
             const int64_t q=int64_t(p.approach*double(dt?dt:3000)*1e-6*2)+2;
             require(r.k.result==R_OK && r.k.n==5 && r.k.spread<=q,"repeatability"+tag+": spread "+S(r.k.spread)+" q "+S(q));}
            // Direction -1 (up is decreasing counts).
            {Arm a;a.lo=-int64_t(33*ppd);a.hi=-int64_t(30*ppd);
             const Params p=params(gear,-1,0,5000,500,100000,2,100000);
             Run r=run(p,a,dt);
             require(r.k.result==R_OK && std::abs(r.k.edge-a.hi)<=int64_t(p.approach*0.01)+6,"dir -1"+tag+": edge "+S(r.k.edge)+" vs "+S(a.hi));
             motion_bounds(r,p,"dir -1"+tag);}
            // Max steps: magnet beyond the max (max 30 deg, magnet at 40): stops exactly at the bound, MAX_STEPS, no reversal.
            {Arm a;a.lo=int64_t(40*ppd);a.hi=int64_t(44*ppd);
             const Params p=params(gear,1,0,8000,500,200000,1,30000);
             Run r=run(p,a,dt);
             require(r.k.result==R_MAX_STEPS && result_faults(r.k.result),"max steps"+tag+": "+result_name(r.k.result));
             require(r.tgt.back()==p.max_steps && a.x==p.max_steps,"stopped exactly at max steps"+tag+": "+S(r.tgt.back())+" vs "+S(p.max_steps));
             int32_t mx=0;for(int32_t t:r.tgt)mx=std::max(mx,t);require(mx==p.max_steps,"never past max steps"+tag);
             for(size_t i=1;i<r.tgt.size();++i)require(r.tgt[i]>=r.tgt[i-1],"monotonic up to the bound (no reversal)"+tag);
             motion_bounds(r,p,"max steps"+tag);}
            // The edge just inside the max: found, no fault.
            {Arm a;a.lo=int64_t(29*ppd);a.hi=int64_t(33*ppd);
             const Params p=params(gear,1,0,8000,500,200000,1,30000+0*int(gear));
             Run r=run(p,a,dt);
             // The fast pass decelerates past the coarse edge (8 deg/s at 20 deg/s^2: 1.6 deg); a magnet 1 deg below the max still fits.
             require(r.k.result==R_OK,"edge inside the max"+tag+": "+result_name(r.k.result));}
            // NO_EDGE when travel is the smaller bound.
            {Arm a;a.lo=int64_t(70*ppd);a.hi=int64_t(74*ppd);
             const Params p=params(gear,1,0,8000,500,50000,1,100000);
             Run r=run(p,a,dt);
             require(r.k.result==R_NO_EDGE && r.tgt.back()==p.travel,"no edge inside travel"+tag+": "+result_name(r.k.result));}
            // Started in the magnet: START_OPEN, not a single count.
            {Arm a;a.lo=-int64_t(2*ppd);a.hi=int64_t(2*ppd);
             const Params p=params(gear,1,0,5000,500,100000,1,100000);
             Run r=run(p,a,dt);
             require(r.k.result==R_START_OPEN && !result_faults(r.k.result) && r.ticks==1 && r.tgt.back()==0 && a.x==0,"start open: no motion"+tag);}
            // Stuck closed: MAX_STEPS. Stuck open: START_OPEN (no motion).
            {Arm a;a.stuck=1;const Params p=params(gear,1,0,10000,500,100000,1,20000);Run r=run(p,a,dt);
             require(r.k.result==R_MAX_STEPS && r.tgt.back()==p.max_steps,"stuck closed"+tag);}
            {Arm a;a.stuck=2;const Params p=params(gear,1,0,10000,500,100000,1,20000);Run r=run(p,a,dt);
             require(r.k.result==R_START_OPEN && r.ticks==1,"stuck open"+tag);}
            // DOWN: the arm left 10 deg above home (no weight); the sensor at home with a 4 deg magnet below.
            {Arm a;a.lo=-int64_t(10*ppd);a.hi=-int64_t(6*ppd);a.hyst=int64_t(0.2*ppd);
             const Params p=params(gear,1,0,5000,500,100000,2,40000,0,true);
             Run r=run(p,a,dt);
             require(r.k.result==R_OK && std::abs(r.k.edge-a.lo)<=int64_t(p.approach*0.01)+8,"DOWN"+tag+": "+result_name(r.k.result)+" edge "+S(r.k.edge)+" vs "+S(a.lo));
             int32_t mn=0;for(int32_t t:r.tgt)mn=std::min(mn,t);
             require(mn<a.lo-int64_t(a.hyst) && mn>=a.lo-a.hyst-p.backoff-int64_t(p.speed*p.speed/(2.0*p.accel))-4,"DOWN goes below the magnet by the backoff"+tag);
             motion_bounds(r,p,"DOWN"+tag);}
            // DOWN started inside the magnet.
            {Arm a;a.lo=-int64_t(1*ppd);a.hi=int64_t(3*ppd);
             const Params p=params(gear,1,0,5000,500,100000,1,40000,0,true);
             Run r=run(p,a,dt);
             require(r.k.result==R_OK && std::abs(r.k.edge-a.lo)<=int64_t(p.approach*0.01)+8,"DOWN in the magnet"+tag);}
            // DOWN with the sensor stuck closed: MAX_STEPS on the way down, no reversal.
            {Arm a;a.stuck=1;const Params p=params(gear,1,0,5000,500,100000,1,15000,0,true);Run r=run(p,a,dt);
             require(r.k.result==R_MAX_STEPS && r.tgt.back()==-p.max_steps && !r.reversed_after_fail,"DOWN stuck closed"+tag);}
            // Mode 1: home = edge + offset (0 = at the sensor; -90 deg = 3 o'clock below a 12 o'clock sensor).
            for(int32_t off_deg:{0,-30}) {
                Arm a;a.lo=int64_t(20*ppd);a.hi=int64_t(24*ppd);
                const int32_t off=int32_t(off_deg*ppd);
                const Params p=params(gear,1,1,5000,500,100000,2,60000,off);
                Run r=run(p,a,dt);
                require(r.k.result==R_OK && r.k.home==r.k.edge+off && r.tgt.back()==r.k.home && a.x==r.k.home,"mode 1 offset "+S(off_deg)+tag);
                gohome_slow(r,p,"mode 1 offset "+S(off_deg)+tag);
                motion_bounds(r,p,"mode 1 offset "+S(off_deg)+tag);
            }
            // Build 37b fine-tune: home = edge + a few counts (+-1, +-10, +-100, +5 deg): the slow ramp ends exactly there.
            for(int32_t off:{1,-1,10,-10,100,-100,int32_t(5*ppd)}) {
                Arm a;a.lo=int64_t(20*ppd);a.hi=int64_t(24*ppd);a.hyst=int64_t(0.2*ppd);a.jitter=2;
                const Params p=params(gear,1,1,5000,500,100000,3,60000,off);
                Run r=run(p,a,dt);
                require(r.k.result==R_OK && r.k.home==r.k.edge+off && r.tgt.back()==r.k.home && a.x==r.k.home,"fine-tune offset "+S(off)+tag);
                gohome_slow(r,p,"fine-tune offset "+S(off)+tag);
                motion_bounds(r,p,"fine-tune offset "+S(off)+tag);
            }
            // Dir -1 fine-tune: home = edge + offset (the offset in counts as stored, either sign).
            for(int32_t off:{7,-7}) {
                Arm a;a.lo=-int64_t(33*ppd);a.hi=-int64_t(30*ppd);
                const Params p=params(gear,-1,1,5000,500,100000,2,100000,off);
                Run r=run(p,a,dt);
                require(r.k.result==R_OK && r.k.home==r.k.edge+off && r.tgt.back()==r.k.home && a.x==r.k.home,"dir -1 fine-tune "+S(off)+tag);
                gohome_slow(r,p,"dir -1 fine-tune "+S(off)+tag);
            }
            // Unchanged by 37b: a measure (mode 0) still RETURNs at `speed` (faster than the approach).
            {Arm a;a.lo=int64_t(20*ppd);a.hi=int64_t(24*ppd);
             const Params p=params(gear,1,0,5000,500,100000,1,60000);
             Run r=run(p,a,dt);
             double vmax=0;bool any=false;
             for(size_t i=1;i<r.tgt.size();++i)if(r.stg[i]==RETURN){any=true;const double dts=std::min(double(r.at[i]-r.at[i-1]),double(kMaxDtUs))*1e-6;vmax=std::max(vmax,std::abs(double(r.tgt[i])-r.tgt[i-1])/dts);}
             require(any && vmax>p.approach*2.0 && r.tgt.back()==0,"measure RETURN still at speed"+tag+": "+std::to_string(vmax));}
            // HOME_RANGE: the home outside the search bound; stopped, faults, no motion toward it.
            {Arm a;a.lo=int64_t(20*ppd);a.hi=int64_t(24*ppd);
             const Params p=params(gear,1,1,5000,500,100000,1,60000,int32_t(50*ppd));
             Run r=run(p,a,dt);
             require(r.k.result==R_HOME_RANGE && result_faults(r.k.result) && std::abs(r.tgt.back()-r.k.edges[0])<=int64_t(p.approach*0.02)+4,"home range"+tag);}
            // A sensor that does not re-close below the coarse edge (stuck open after the first opening).
            {Arm a;a.lo=int64_t(20*ppd);a.hi=int64_t(24*ppd);
             const Params p=params(gear,1,0,5000,500,100000,1,60000);
             Seeker k;uint64_t now=1000;k.begin(p,now);int32_t x=0;bool late=false;
             for(int i=0;i<2000000 && k.stage!=DONE;++i){now+=1000;if(k.stage==STOP1)late=true;x=k.step(now,x,late?false:(x<a.lo));}
             require(k.result==R_NO_RECLOSE && !result_faults(R_OK) && result_faults(k.result),"no reclose"+tag);}
        }
    }
}
// make_params refusals.
static void refusals() {
    Request q;q.axis=0;q.dir=1;q.mode=0;q.speed=5000;q.approach=500;q.travel=90000;q.reps=1;q.timeout_s=60;
    Cal c=cal_with(1,0,0,1,0,int32_t(md_counts(100000,1)));Params p;
    const int32_t lim=int32_t(md_counts(60000,1));
    require(make_params(q,1,lim,c,p)==std::string("FAR_REQUIRED"),"FAR required past LIMIT");
    q.beyond=true;require(!make_params(q,1,lim,c,p) && p.bound==p.travel,"FAR given");
    q.travel=60000;q.beyond=false;require(!make_params(q,1,lim,c,p),"at LIMIT without FAR");
    q.travel=60001;require(make_params(q,1,lim,c,p)==std::string("FAR_REQUIRED"),"just past LIMIT");
    q.travel=50000;
    {Cal e;require(make_params(q,1,lim,e,p)==std::string("NO_MAX_STEPS"),"no max steps");}
    require(make_params(q,2,lim,c,p)==std::string("CAL_GEAR_MISMATCH"),"gear mismatch");
    q.mode=1;{Cal m;CalCmd x;x.op=4;x.axis=0;x.max=1000;require(!apply_cal(m,x,1),"max");require(make_params(q,1,lim,m,p)==std::string("NO_CALIBRATION"),"no calibration");}
    q.dir=-1;require(make_params(q,1,lim,c,p)==std::string("CAL_DIR_MISMATCH"),"dir mismatch");
    q.dir=1;require(!make_params(q,1,lim,c,p) && p.home_offset==0,"mode 1");
    q.mode=0;q.approach=6000;require(make_params(q,1,lim,c,p)==std::string("SPEED_RANGE"),"approach above speed");
    q.approach=500;require(make_params(q,3,lim,c,p)==std::string("GEAR_INVALID"),"gear 3");
    q.travel=200000;q.beyond=true;require(!make_params(q,1,lim,c,p) && p.bound==p.max_steps && p.max_steps==int32_t(md_counts(100000,1)),"bound = max steps when smaller");
}

// ---- the model ----
using Model=r14::CommissionModel;
static Model::Inputs good() {
    Model::Inputs in;in.healthy=in.torque=in.pulse=in.io_ok=in.power_ok=true;in.exact=true;in.hall_closed=0x3f;return in;
}
static Model armed(uint8_t mask,uint64_t& now) {
    Model m;Model::Inputs in=good();in.pulse=false;
    require(m.reference(7,now,in,mask),"reference");
    require(m.arm(7,now,in),"arm");
    in.torque=true;m.keep(7,m.arm_id,now+1000);require(m.tick(now+=1000,in)==Model::INHIBIT_RELEASE,"torque");
    m.keep(7,m.arm_id,now+300000);require(m.tick(now+=300000,in)==Model::ARM_EDGE,"supervisor");
    in.pulse=true;m.keep(7,m.arm_id,now+1000);require(m.tick(now+=1000,in)==Model::RESUME && m.phase==Model::ARMED,"armed: "+std::string(m.reason));
    return m;
}
// Drives the model's seek on a perfect arm (count = target one tick later), with the Hall zone [lo,hi].
struct ModelRun { std::string end; int phase=0; int32_t pos=0; int ticks=0; bool rebase=false; };
static ModelRun drive(Model& m,int axis,int64_t lo,int64_t hi,uint64_t& now,int keep_every=50,int max_ticks=3000000,
                      int fault_at=-1,void(*inject)(Model::Inputs&)=nullptr) {
    ModelRun r;int32_t pos=0,tgt=0;
    for(int i=0;i<max_ticks;++i) {
        now+=1000;
        if(keep_every>0 && i%keep_every==0)m.keep(m.token,m.arm_id,now);
        Model::Inputs in=good();
        pos=tgt;in.pos6[axis]=pos;in.tgt6[axis]=tgt;
        if(axis==0){in.position=pos;in.target=tgt;in.pad_count=pos;}
        in.hall_closed=uint8_t(0x3f & ~((pos>=lo && pos<=hi)?(1u<<axis):0u));
        if(i==fault_at && inject)inject(in);
        const Model::Action a=m.tick(now,in);
        if(a==Model::SEEK_STEP)tgt=m.seek_target;
        if(m.phase!=Model::SEEK){r.end=m.reason;r.phase=m.phase;r.pos=pos;r.ticks=i;r.rebase=m.seek_rebase;return r;}
    }
    throw std::runtime_error("model seek did not end");
}
static r14home::Params mparams(int axis,int mode,int32_t max_md,int32_t off=0,int gear=2,int32_t timeout_s=600) {
    Request q;q.axis=axis;q.dir=1;q.mode=mode;q.speed=10000;q.approach=1000;q.travel=100000;q.reps=2;q.timeout_s=timeout_s;q.beyond=true;
    Cal c=cal_with(gear,axis,off,1,0,int32_t(md_counts(max_md,gear)));Params p;
    require(!make_params(q,gear,int32_t(md_counts(60000,gear)),c,p),"model params");return p;
}
static void model() {
    const double ppd=694.444;
    // Preconditions.
    {uint64_t now=1000;Model m=armed(1,now);Model::Inputs in=good();const Params p=mparams(0,0,60000);
     require(!m.seek_start(8,m.arm_id,p,now,in),"wrong token");
     require(!m.seek_start(7,m.arm_id+1,p,now,in),"wrong arm id");
     Params p3=mparams(3,0,60000);require(!m.seek_start(7,m.arm_id,p3,now,in),"axis outside the mask");
     {Model::Inputs b=in;b.pos6[2]=1;require(!m.seek_start(7,m.arm_id,p,now,b),"another axis off 0");}
     {Model::Inputs b=in;b.position=b.pos6[0]=1;b.target=b.tgt6[0]=1;b.pad_count=1;require(!m.seek_start(7,m.arm_id,p,now,b),"axis not at the reference");}
     {Model::Inputs b=in;b.healthy=false;require(!m.seek_start(7,m.arm_id,p,now,b),"unhealthy");}
     {Model::Inputs b=in;b.pulse=false;require(!m.seek_start(7,m.arm_id,p,now,b),"no pulse permission");}
     {Model::Inputs b=in;b.other_axes_zero=false;require(!m.seek_start(7,m.arm_id,p,now,b),"other axes");}
     {Model::Inputs b=in;b.pad_axes=2;b.pad_diff[1]=1;require(!m.seek_start(7,m.arm_id,p,now,b),"pad off");}
     require(m.seek_start(7,m.arm_id,p,now,in) && m.phase==Model::SEEK && m.active(),"seek accepted");
     require(!m.seek_start(7,m.arm_id,p,now,in),"a second seek");}
    {uint64_t now=1000;Model m;Model::Inputs in=good();require(!m.seek_start(7,1,mparams(0,0,60000),now,in),"not armed");}
    {uint64_t now=1000;Model m=armed(63,now);require(!m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"mask of six");}
    // Measure: ends OFF at 0, reference kept.
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     const ModelRun r=drive(m,0,int64_t(20*ppd),int64_t(24*ppd),now);
     require(r.phase==Model::OFF && r.end=="SEEK_DONE_REFERENCE_KEPT" && m.referenced && r.pos==0 && !r.rebase,"measure end: "+r.end);
     require(m.seek.result==R_OK && std::abs(m.seek.edge-int64_t(20*ppd))<=6,"measure edge "+S(m.seek.edge));
     {Model::Inputs in=good();in.pulse=false;require(m.arm(7,now,in),"arms again after a measure seek");}}
    // Each axis, sensor reference: OFF at home, rebase asked.
    for(int a=0;a<6;++a) {
        uint64_t now=1000;Model m=armed(uint8_t(1u<<a),now);require(m.seek_start(7,m.arm_id,mparams(a,1,60000),now,good()),"start axis "+S(a));
        const ModelRun r=drive(m,a,int64_t(15*ppd),int64_t(19*ppd),now);
        require(r.phase==Model::OFF && r.end=="SEEK_SENSOR_REFERENCE_SET" && r.rebase && m.referenced && r.pos==m.seek.home && m.seek.home==m.seek.edge,"sensor reference axis "+S(a)+": "+r.end);
    }
    // MAX_STEPS: the magnet past the max: latched fault, reference dropped, at the bound.
    {uint64_t now=1000;Model m=armed(1,now);const Params p=mparams(0,0,10000);require(m.seek_start(7,m.arm_id,p,now,good()),"start");
     const ModelRun r=drive(m,0,int64_t(20*ppd),int64_t(24*ppd),now);
     require(r.phase==Model::FAULT && r.end=="SEEK_MAX_STEPS" && !m.referenced && r.pos==p.max_steps && m.seek_reason==std::string("SEEK_MAX_STEPS"),"max steps fault: "+r.end+" at "+S(r.pos));
     {Model::Inputs in=good();in.pulse=false;require(!m.arm(7,now,in),"no arm after the fault without a new reference");}}
    // START_OPEN: no motion, OFF, reference kept.
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     const ModelRun r=drive(m,0,-100,100,now);
     require(r.phase==Model::OFF && r.end=="SEEK_START_OPEN_NO_MOTION" && m.referenced && r.pos==0 && r.ticks==0,"start open: "+r.end);}
    // Every fault mid-seek (at tick 3000: in the fast pass).
    struct F { const char* name; void(*f)(Model::Inputs&); const char* want; };
    const F faults[]={
        {"estop",[](Model::Inputs& i){i.healthy=false;i.estop=true;},"SEEK_ESTOP"},
        {"field",[](Model::Inputs& i){i.healthy=false;i.power_ok=false;},"SEEK_FIELD_OR_POWER_LOST"},
        {"alarm",[](Model::Inputs& i){i.healthy=false;i.alarm=true;},"SEEK_DRIVE_ALARM"},
        {"io",[](Model::Inputs& i){i.healthy=false;i.io_ok=false;},"SEEK_INPUT_FAULT"},
        {"torque",[](Model::Inputs& i){i.torque=false;},"SEEK_PERMISSION_LOST"},
        {"pulse",[](Model::Inputs& i){i.pulse=false;},"SEEK_PERMISSION_LOST"},
        {"other_axis",[](Model::Inputs& i){i.pos6[4]=1;},"SEEK_OTHER_AXIS_MOVED"},
        {"other_zero",[](Model::Inputs& i){i.other_axes_zero=false;},"SEEK_OTHER_AXIS_MOVED"},
        {"target",[](Model::Inputs& i){i.tgt6[0]+=1;i.target+=1;},"COUNT_OR_TARGET_MISMATCH"},
        {"follow",[](Model::Inputs& i){i.pos6[0]-=200;i.position-=200;i.pad_count-=200;},"SEEK_FOLLOW_LOST"},
        {"pad",[](Model::Inputs& i){i.pad_error=65;},"TRACK_PAD_MISMATCH"},
        {"unmasked_pad",[](Model::Inputs& i){i.pad_axes=0x04;i.pad_diff[2]=1;},"UNMASKED_PAD_COUNT_AXIS2"}};
    for(const F& f:faults) {
        uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
        const ModelRun r=drive(m,0,int64_t(40*ppd),int64_t(44*ppd),now,50,3000000,3000,f.f);
        require(r.phase==Model::FAULT && r.end==f.want && !m.referenced && m.seek.result==R_FAULT && r.ticks==3000,std::string("fault ")+f.name+": "+r.end);
    }
    // Build 40: no host lease in a seek. Not one keep (keep_every 0): the seek runs to its own end (measure and sensor
    // reference), the reference kept; every fault still ends it in its own tick with no keep at all.
    require(Model::kSeekLeaseUs==0,"build 40: no seek lease");
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     const ModelRun r=drive(m,0,int64_t(40*ppd),int64_t(44*ppd),now,0);
     require(r.phase==Model::OFF && r.end=="SEEK_DONE_REFERENCE_KEPT" && m.referenced && r.pos==0 && r.ticks>2000,"no keep, measure: "+r.end+" at "+S(r.ticks));}
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,1,60000),now,good()),"start");
     const ModelRun r=drive(m,0,int64_t(40*ppd),int64_t(44*ppd),now,0);
     require(r.phase==Model::OFF && r.end=="SEEK_SENSOR_REFERENCE_SET" && r.rebase && m.referenced,"no keep, sensor reference: "+r.end);
     // After the end, with no host: OFF has no lease; 5 s of ticks change nothing and ask for no motion.
     Model::Inputs in=good();in.pulse=false;
     for(int i=0;i<5000;++i)require(m.tick(now+=1000,in)==Model::NONE,"idle after the seek");
     require(m.phase==Model::OFF && m.referenced,"OFF, reference kept, 5 s with no host");}
    for(const F& f:faults) {
        uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
        const ModelRun r=drive(m,0,int64_t(40*ppd),int64_t(44*ppd),now,0,3000000,3000,f.f);
        require(r.phase==Model::FAULT && r.end==f.want && !m.referenced && r.ticks==3000,std::string("no keep, fault ")+f.name+": "+r.end);
    }
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     Model::Inputs in=good();require(m.abort(in)==Model::STOP && m.phase==Model::FAULT && m.seek.result==R_FAULT,"no keep, COM:STOP at once");}
    // Timeout.
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,200000,0,2,5),now,good()),"start");
     const ModelRun r=drive(m,0,int64_t(150*ppd),int64_t(154*ppd),now);
     require(r.phase==Model::FAULT && r.end=="SEEK_TIMEOUT" && r.ticks>=4999 && r.ticks<=5001,"timeout: "+r.end+" at "+S(r.ticks));}
    // STOP mid-seek (abort): fault, the seek marked.
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     Model::Inputs in=good();require(m.abort(in)==Model::STOP && m.phase==Model::FAULT && m.seek.result==R_FAULT && m.seek.stage==DONE,"abort");}
    // The hard bound behind the seeker: an axis count past bound + lag faults SEEK_MAX_STEPS.
    {uint64_t now=1000;Model m=armed(1,now);const Params p=mparams(0,0,10000);require(m.seek_start(7,m.arm_id,p,now,good()),"start");
     m.keep(7,m.arm_id,now);
     Model::Inputs in=good();in.pos6[0]=in.position=in.pad_count=p.bound+Model::kSeekLagMin+1;in.tgt6[0]=in.target=0;
     m.seek_target=0;
     // follow is judged first; set the target with the count to reach the bound check
     in.tgt6[0]=in.target=in.pos6[0];m.seek_target=in.pos6[0];
     require(m.tick(now+=1000,in)==Model::STOP && m.reason==std::string("SEEK_MAX_STEPS"),"hard bound: "+std::string(m.reason));}
    // Keep and disarm/park/move refused while seeking.
    {uint64_t now=1000;Model m=armed(1,now);require(m.seek_start(7,m.arm_id,mparams(0,0,60000),now,good()),"start");
     Model::Inputs in=good();
     require(m.keep(7,m.arm_id,now) && !m.disarm(7,m.arm_id,in) && !m.park(7,m.arm_id,now,in) && !m.move(7,m.arm_id,5,now,in) &&
             !m.track(7,m.arm_id,5,10,now,in) && !m.reference(9,now,in,1),"other requests while seeking");}
}

// ---- build 39: the six-axis seek ----
static Cal cal6(int gear,int32_t max_md,const int32_t off[6]) {
    Cal c;for(int a=0;a<6;++a){c.ax[a].set=true;c.ax[a].offset=off[a];c.ax[a].dir=1;c.ax[a].clock=0;c.max_steps[a]=int32_t(md_counts(max_md,gear));}
    c.gear=gear;return c;
}
struct Run6 { std::string end; int phase=0; int32_t pos[6]={}; int ticks=0; uint8_t rebase=0; int moving_max=0; };
// Six perfect arms (count = target one tick later); Hall zones [lo,hi] counts per axis. kick_axis: move that
// axis by one count once, after it is done and while others still seek.
static Run6 drive6(Model& m,const int64_t lo[6],const int64_t hi[6],uint64_t& now,int keep_every=50,int max_ticks=3000000,
                   int fault_at=-1,void(*inject)(Model::Inputs&)=nullptr,int kick_axis=-1) {
    Run6 r;int32_t pos[6]={},tgt[6]={};bool kicked=false;
    for(int i=0;i<max_ticks;++i) {
        now+=1000;
        if(keep_every>0 && i%keep_every==0)m.keep(m.token,m.arm_id,now);
        Model::Inputs in=good();int moving=0;uint8_t h=0x3f;
        for(int a=0;a<6;++a){if(pos[a]!=tgt[a])++moving;pos[a]=tgt[a];in.pos6[a]=pos[a];in.tgt6[a]=tgt[a];if(pos[a]>=lo[a] && pos[a]<=hi[a])h&=uint8_t(~(1u<<a));}
        r.moving_max=std::max(r.moving_max,moving);
        if(kick_axis>=0 && !kicked && ((m.seek6_done>>kick_axis)&1) && m.seek6_done!=0x3f){in.pos6[kick_axis]+=1;kicked=true;}
        in.position=in.pos6[0];in.target=in.tgt6[0];in.pad_count=in.pos6[0];in.hall_closed=h;
        if(i==fault_at && inject)inject(in);
        const Model::Action a=m.tick(now,in);
        if(a==Model::SEEK6_STEP)for(int k=0;k<6;++k)if((m.seek6_mask>>k)&1)tgt[k]=m.seek6_target[k];
        if(m.phase!=Model::SEEK6){r.end=m.reason;r.phase=m.phase;for(int k=0;k<6;++k)r.pos[k]=pos[k];r.ticks=i;r.rebase=m.seek6_rebase_mask;return r;}
    }
    throw std::runtime_error("model seek6 did not end");
}
static bool params6(int mode,int32_t max_md,const int32_t off[6],Params out[6],int32_t timeout_s=600,int gear=2,int down=0) {
    Request6 q;q.mask=63;q.mode=mode;q.speed=10000;q.approach=1000;q.travel=100000;q.reps=2;q.timeout_s=timeout_s;q.beyond=true;q.down_mask=down;
    return !make_params6(q,gear,int32_t(md_counts(60000,gear)),cal6(gear,max_md,off),out);
}
static void inj_estop(Model::Inputs& i){i.healthy=false;i.estop=true;}
static void inj_power(Model::Inputs& i){i.healthy=false;i.power_ok=false;}
static void inj_alarm(Model::Inputs& i){i.healthy=false;i.alarm=true;}
static void inj_io(Model::Inputs& i){i.healthy=false;i.io_ok=false;}
static void inj_torque(Model::Inputs& i){i.torque=false;}
static void inj_pulse(Model::Inputs& i){i.pulse=false;}
static void inj_target(Model::Inputs& i){i.tgt6[3]+=1;}
static void inj_follow(Model::Inputs& i){i.pos6[5]-=500;}
static void inj_pad0(Model::Inputs& i){i.pad_error=100;}
static void inj_other(Model::Inputs& i){i.other_axes_zero=false;}
static void inj_pad2(Model::Inputs& i){i.pad_axes=0x04;i.pad_err[2]=100;}
static void model6() {
    const double ppd=694.444;
    // Grammar.
    {Request6 r;
     require(parse_tail6("63 1 3000 500 110000 1 300 FAR",r) && r.mask==63 && r.mode==1 && r.beyond && !r.down_mask && r.travel==110000,"seek6 grammar");
     require(parse_tail6("63 0 3000 500 50000 1 300 DOWN",r) && r.down_mask==63 && !r.beyond,"DOWN all");
     require(parse_tail6("63 0 3000 500 50000 1 300 FAR DOWN 5",r) && r.down_mask==5 && r.beyond,"DOWN 5");
     for(const char* b:{"0 0 3000 500 50000 1 300","64 0 3000 500 50000 1 300","63 2 3000 500 50000 1 300","63 0 3000 3001 50000 1 300","63 0 3000 500 50000 6 300",
                        "63 0 3000 500 50000 1 4","3 0 3000 500 50000 1 300 DOWN 4","63 0 3000 500 50000 1 300 DOWN 0","63 0 3000 500 50000 1 300 DOWN FAR",
                        "63 0 3000 500 50000 1","63 0 3000 500 50000 1 300 X"})
         require(!parse_tail6(b,r),std::string("seek6 malformed taken: ")+b);}
    // Refusals naming the axis.
    {const int32_t off[6]={};Cal c=cal6(2,60000,off);Params p[6];Request6 q;q.mask=63;q.mode=1;q.speed=5000;q.approach=1000;q.travel=30000;q.reps=1;q.timeout_s=60;int bad=-2;
     c.ax[3]=AxisCal{};require(!std::strcmp(make_params6(q,2,41666,c,p,&bad),"NO_CALIBRATION") && bad==3,"NO_CALIBRATION axis 3");
     c=cal6(2,60000,off);c.max_steps[5]=0;require(!std::strcmp(make_params6(q,2,41666,c,p,&bad),"NO_MAX_STEPS") && bad==5,"NO_MAX_STEPS axis 5");
     c=cal6(2,60000,off);q.travel=90000;require(!std::strcmp(make_params6(q,2,41666,c,p,&bad),"FAR_REQUIRED") && bad==0,"FAR_REQUIRED");
     q.travel=30000;require(!make_params6(q,2,41666,c,p,&bad) && bad==-1 && p[4].axis==4 && p[4].mode==1,"ok");}
    // Preconditions: the reference mask must be the seek mask.
    {uint64_t now=1000;Model m=armed(1,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
     require(!m.seek6_start(7,m.arm_id,63,p,now,good()),"seek6 at mask 1");}
    // Six at once, different distances, mode 1 with offsets: all home, rebased 0x3f, all moving together.
    const int64_t lo[6]={int64_t(10*ppd),int64_t(15*ppd),int64_t(20*ppd),int64_t(25*ppd),int64_t(30*ppd),int64_t(35*ppd)};
    int64_t hi[6];for(int a=0;a<6;++a)hi[a]=lo[a]+int64_t(4*ppd);
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={0,-30,7,0,100,-1};Params p[6];require(params6(1,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"seek6 start");
     const Run6 r=drive6(m,lo,hi,now);
     require(r.phase==Model::OFF && r.end=="SEEK6_SENSOR_REFERENCE_SET" && r.rebase==0x3f && m.seek6_result()==R_OK,"six: "+r.end);
     require(r.moving_max==6,"all six moving together");
     for(int a=0;a<6;++a)require(std::abs(m.seek6[a].edge-lo[a])<=2 && m.seek6[a].home==m.seek6[a].edge+off[a] && r.pos[a]==m.seek6[a].home,"axis "+S(a)+" home");}
    // One axis already in its magnet: START_OPEN, no motion; the others home.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(1,60000,off,p),"p");
     int64_t l2[6],h2[6];for(int a=0;a<6;++a){l2[a]=lo[a];h2[a]=hi[a];}l2[4]=-100;h2[4]=100;
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");const Run6 r=drive6(m,l2,h2,now);
     require(r.phase==Model::OFF && r.rebase==0x2f && m.seek6[4].result==R_START_OPEN && m.seek6[4].peak==0 && r.pos[4]==0,"start open: "+r.end);}
    // MAX_STEPS on one axis ends ALL at once, in the tick it is seen; the others are stopped on the way.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
     p[1].max_steps=int32_t(5*ppd);p[1].bound=p[1].max_steps;p[1].up_bound=p[1].dn_bound=p[1].bound;   // build 42: the clip bounds (make_params sets them = bound)
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");const Run6 r=drive6(m,lo,hi,now);
     require(r.phase==Model::FAULT && r.end=="SEEK_MAX_STEPS" && m.seek6_fault_axis==1 && r.pos[1]==p[1].max_steps && !m.referenced,"max6: "+r.end);
     for(int a=0;a<6;++a)if(a!=1)require(m.seek6[a].result==R_FAULT && r.pos[a]>0 && r.pos[a]<lo[a],"axis "+S(a)+" stopped on the way");
     require(m.seek6_result()==R_FAULT,"result FAULT");}
    // Every injected fault mid-seek ends all six at once, latched, the reference dropped.
    struct Inj { void(*f)(Model::Inputs&); const char* want; };
    const Inj inj[]={{inj_estop,"SEEK_ESTOP"},{inj_power,"SEEK_FIELD_OR_POWER_LOST"},{inj_alarm,"SEEK_DRIVE_ALARM"},{inj_io,"SEEK_INPUT_FAULT"},
        {inj_torque,"SEEK_PERMISSION_LOST"},{inj_pulse,"SEEK_PERMISSION_LOST"},{inj_target,"COUNT_OR_TARGET_MISMATCH"},{inj_follow,"SEEK_FOLLOW_LOST"},
        {inj_pad0,"TRACK_PAD_MISMATCH"},{inj_other,"SEEK_OTHER_AXIS_MOVED"},{inj_pad2,"TRACK_PAD_MISMATCH_AXIS2"}};
    for(const Inj& j:inj) {
        uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
        require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");
        const Run6 r=drive6(m,lo,hi,now,50,3000000,1500,j.f);
        require(r.phase==Model::FAULT && r.end==j.want && r.ticks==1500 && !m.referenced,std::string("inject ")+j.want+": "+r.end);
        for(int a=0;a<6;++a)require(m.seek6[a].stage==DONE && m.seek6[a].result==R_FAULT,"all stopped");
        require(!m.arm(7,now,good()),"armed after a fault");
    }
    // Build 40: no host lease in SEEK6. Not one keep (keep_every 0): all six home (mode 1) and the run ends OFF, rebased;
    // every injected fault still ends all six in its own tick with no keep at all; a keep in the run is taken and harmless.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(1,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");const Run6 r=drive6(m,lo,hi,now,0);
     require(r.phase==Model::OFF && r.end=="SEEK6_SENSOR_REFERENCE_SET" && r.rebase==0x3f && m.referenced && r.ticks>2000,"no keep, six: "+r.end+" at "+S(r.ticks));}
    for(const Inj& j:inj) {
        uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
        require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");
        const Run6 r=drive6(m,lo,hi,now,0,3000000,1500,j.f);
        require(r.phase==Model::FAULT && r.end==j.want && r.ticks==1500 && !m.referenced,std::string("no keep, inject ")+j.want+": "+r.end);
    }
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");
     require(m.keep(7,m.arm_id,now+5000000) && m.phase==Model::SEEK6,"a keep in SEEK6 is taken and changes nothing");
     Model::Inputs in=good();require(m.abort(in)==Model::STOP && m.phase==Model::FAULT && m.seek6_result()==R_FAULT,"no keep, COM:STOP at once");}
    // Timeout.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p,5),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");
     int64_t far_lo[6],far_hi[6];for(int a=0;a<6;++a){far_lo[a]=int64_t(80*ppd);far_hi[a]=far_lo[a]+3000;}
     const Run6 r=drive6(m,far_lo,far_hi,now);
     require(r.phase==Model::FAULT && r.end=="SEEK_TIMEOUT","timeout: "+r.end);}
    // A done axis that moves while the others still seek: SEEK_HOLD_MOVED, all stop.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(1,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");const Run6 r=drive6(m,lo,hi,now,50,3000000,-1,nullptr,0);
     require(r.phase==Model::FAULT && r.end=="SEEK_HOLD_MOVED" && m.seek6_fault_axis==0,"hold: "+r.end);}
    // STOP (a fault from outside) mid-run: every axis R_FAULT, fault_axis -1.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");
     Model::Inputs in=good();require(m.abort(in)==Model::STOP && m.phase==Model::FAULT && m.seek6_fault_axis==-1 && m.seek6_result()==R_FAULT,"abort: "+std::string(m.reason));}
    // Requests refused while seeking.
    {uint64_t now=1000;Model m=armed(63,now);const int32_t off[6]={};Params p[6];require(params6(0,60000,off,p),"p");
     require(m.seek6_start(7,m.arm_id,63,p,now,good()),"start");Model::Inputs in=good();
     require(m.keep(7,m.arm_id,now) && !m.disarm(7,m.arm_id,in) && !m.park(7,m.arm_id,now,in) && !m.pose(7,m.arm_id,10,now,in) &&
             !m.track(7,m.arm_id,5,10,now,in) && !m.reference(9,now,in,63) && !m.seek_start(7,m.arm_id,mparams(0,0,60000),now,in),"other requests while seeking6");}
}

int main() {
    try {
        grammar();std::printf("grammar ok\n");
        calibration();std::printf("calibration ok\n");
        refusals();std::printf("refusals ok\n");
        seeker();std::printf("seeker ok\n");
        model();std::printf("model ok\n");
        model6();std::printf("model6 ok\n");
    } catch(const std::exception& e) {std::printf("FAIL after %lld checks: %s\n",checks,e.what());return 1;}
    std::printf("homing: %lld checks passed\n",checks);
    return 0;
}
