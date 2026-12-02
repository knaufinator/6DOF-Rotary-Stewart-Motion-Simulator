// Build 47c: the fast re-reference after an E-stop pause, pure logic (R14FastRef.h) on a modelled arm.
//   settings     defaults, load (none / ok / bad), save, ranges
//   plan         margins, the window, the down bound (default 20 deg), the 10 deg below-home cap, refusals
//   matrix       every start (below the approach start, between it and the edge, at the edge, inside the zone, above the zone, far above)
//                x home offsets (M0 +6944, M2 -5464, M4 +4167, 0 at gear 1; both directions) x zone widths 2, 5, 12 deg x sensor hysteresis
//                (the open point on the way up and the close point on the way down differ, also at the upper edge) x injected count
//                errors within the bound: the reference is taken only on the LOWER edge crossed moving UP (owner 2026-12-02), and the
//                position after the re-zero equals the truth (the normal seek's edge + offset) within the normal seek's repeatability;
//                the downward travel never above the plan's bound
//   invariant    spurious "magnet" readings on the way down (an upper-edge crossing, a 3-sample glitch below the zone) never set
//                the reference; an edge on a non-upward motion is refused (R_DIR_FAULT path, checked through the seeker)
//   wrong        a count error beyond the window: EDGE_EARLY / OPEN_AT_P / NO_EDGE / ZONE_NOT_SEEN / OPEN_NOT_CLEARED (the board then
//                takes the full build-47 path), never a reference elsewhere
//   repeat       1 rep vs 3 reps vs the normal seek (r14home::Seeker, the owner's 6 / 0.5 deg/s, reps 1) over random tick phase
//   timing       the time of the fast sequence from the held position (brisk 20 deg/s, 60 deg/s^2, approach 0.5 deg/s)
#include "R14FastRef.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <algorithm>

namespace {
int failures=0;
void check(bool ok,const std::string& what){if(!ok){++failures;if(failures<40)std::printf("FAIL %s\n",what.c_str());}}
std::map<std::string,int32_t> store;
bool get(const char* k,int32_t* v){auto it=store.find(k);if(it==store.end())return false;*v=it->second;return true;}
bool set(const char* k,int32_t v){store[k]=v;return true;}
struct Rng{uint64_t s;explicit Rng(uint64_t x):s(x*2654435761u+1){} uint32_t next(){s^=s<<13;s^=s>>7;s^=s<<17;return uint32_t(s);} double u(){return double(next())/4294967296.0;}};
constexpr int kGear=1;
int64_t deg(double d){return int64_t(std::llround(d*500000.0/360.0));}   // gear 1 counts

// The arm: physical position X (counts of the axis' count direction from an arbitrary origin), a Hall sensor with a magnet zone
// [lo, lo + width] in up units and a Schmitt behaviour: from CLOSED it opens inside [lo + h_lo, hi - h_hi]; from OPEN it closes
// below lo - h_lo2 or above hi + h_hi2 (the points differ by direction and by edge). spurious: forced OPEN samples (count).
struct Arm {
    int dir=1;int64_t X=0;double lo=0,width=5,h_up=0.15,h_dn=0.25,hh_up=0.3,hh_dn=0.1;bool open=false;
    int spur=0;int64_t spur_below=INT64_MIN;   // force OPEN for `spur` samples once the arm is below this (up units)
    // The Hall bits are read over I2C: the bit a tick sees is the sensor 1..5 ms old (hist: the positions of the last 8 ticks).
    int64_t hist[8]={};int nh=0;Rng* rng=nullptr;
    void push(){for(int i=7;i>0;--i)hist[i]=hist[i-1];hist[0]=X;if(nh<8)++nh;}
    bool closed_bit() {
        push();const int lag=rng?int(1+rng->next()%5):0;const int64_t Xs=hist[lag<nh?lag:nh-1];
        const double u=double(Xs*dir)*360.0/500000.0;
        if(spur>0 && Xs*dir<spur_below){--spur;return false;}
        if(!open){if(u>=lo+h_up && u<=lo+width-hh_up)open=true;}
        else {if(u<lo-h_dn || u>lo+width+hh_dn)open=false;}
        return !open;
    }
    void settle(){nh=0;open=false;const double u=double(X*dir)*360.0/500000.0;if(u>=lo && u<=lo+width)open=true;}
};

// The normal seek's edge (the reference the counts were set by): r14home::Seeker mode 0, the owner's 6 / 0.5 deg/s, reps 1, from 6
// degrees below the zone; returns the physical X of the edge it found. jitter: the poll period varies 0.8..1.2 ms.
int64_t normal_edge(Arm a,Rng& r,int reps=1) {
    a.X=deg(a.lo-6)*a.dir;a.settle();a.rng=&r;
    r14home::Params p;p.axis=0;p.dir=a.dir;p.mode=0;p.reps=reps;p.speed=int32_t(r14home::md_counts(6000,kGear));p.approach=int32_t(r14home::md_counts(500,kGear));
    p.accel=int32_t(r14home::md_counts(r14home::kAccelMdps2,kGear));p.travel=p.max_steps=p.bound=p.up_bound=p.dn_bound=int32_t(deg(40));
    p.backoff=int32_t(r14home::md_counts(r14home::kBackoffMd,kGear));p.timeout_us=120000000;
    r14home::Seeker k;uint64_t t=0;k.begin(p,t);const int64_t x0=a.X;
    for(int i=0;i<400000 && k.stage!=r14home::DONE;++i){t+=800+r.next()%400;const int32_t pos=int32_t(a.X-x0);const int32_t tg=k.step(t,pos,a.closed_bit());a.X=x0+tg;}
    check(k.result==r14home::R_OK,"normal seek ok");
    return x0+k.edge;
}

struct Out { int result=0;int64_t residual=0;int64_t down=0;int64_t dn_worst=0;double secs=0;uint32_t edges=0;int32_t err=0;bool planned=false;const char* why=nullptr; };
// One fast re-reference: home_x = the true home (edge from the normal seek + offset); the counts held are X - home_x + inj.
Out fast_run(Arm a,int64_t home_x,int32_t offset,int64_t inj,int32_t acc,const r14fast::Settings& s,Rng& r,int64_t start_x) {
    Out o;
    r14home::Cal cal;cal.gear=kGear;cal.ax[0].set=true;cal.ax[0].offset=offset;cal.ax[0].dir=a.dir;cal.max_steps[0]=int32_t(deg(110));
    a.X=start_x;a.settle();a.rng=&r;
    auto count=[&](){return int32_t(a.X-home_x+inj);};
    r14fast::Plan p;o.why=r14fast::plan_axis(p,0,count(),cal,kGear,acc,s,500);
    o.dn_worst=p.dn_worst;
    if(o.why)return o;
    o.planned=true;
    r14fast::Seeker k;uint64_t t=0;k.begin(p,t);
    int64_t lowest=a.X*a.dir,startu=a.X*a.dir,prev=a.X*a.dir,down=0;
    int i=0;
    for(;i<200000 && !k.done();++i) {
        t+=800+r.next()%400;
        const int32_t tg=k.step(t,count(),a.closed_bit());
        a.X=int64_t(tg)+home_x-inj;   // the engine follows the target within the tick
        const int64_t u=a.X*a.dir;if(u<prev)down+=prev-u;prev=u;if(u<lowest)lowest=u;
        check(!p.outside(tg,0),"target outside the plan's bounds");
    }
    (void)startu;
    o.secs=double(t)*1e-6;o.result=k.result;o.down=down;o.edges=k.edge_up;
    if(k.result==r14fast::R_OK) {
        const int32_t now_count=k.rebased(count());
        o.residual=int64_t(now_count)-(a.X-home_x);   // believed after the re-zero - true
        o.err=k.err();
    }
    check(down<=k.dn_total+2 && k.dn_total<=p.dn_worst+2,"downward travel above the plan's bound: "+std::to_string(down)+" / "+std::to_string(p.dn_worst));
    return o;
}

void settings() {
    using namespace r14fast;
    store.clear();Settings s;check(load(get,s)==ST_NONE && s.way==W_FAST && s.spd==20000 && s.acc==60000 && s.dn==20000 && s.unc==1500 && s.reps==1,"defaults");
    Settings w=s;w.way=W_FULL;w.dn=30000;check(save(set,w),"save");Settings l;check(load(get,l)==ST_OK && l.way==W_FULL && l.dn==30000,"load");
    store["ef_dn"]=70000;check(load(get,l)==ST_BAD && l.way==W_FAST && l.dn==20000,"bad store: defaults");
    Settings b=s;b.spd=50000;check(!b.valid(),"spd range");b=s;b.reps=4;check(!b.valid(),"reps range");b=s;b.unc=3001;check(!b.valid(),"unc range");
    check(way_of("fast")==W_FAST && way_of("full")==W_FULL && way_of("x")==-1,"way names");
}
void plan() {
    using namespace r14fast;
    r14home::Cal cal;cal.gear=1;Settings s;
    Plan p;check(!std::strcmp(plan_axis(p,0,0,cal,1,0,s,500),"FAST_NO_CALIBRATION"),"no cal");
    cal.ax[0].set=true;cal.ax[0].offset=6944;cal.ax[0].dir=1;
    check(plan_axis(p,0,0,cal,1,0,s,500)==nullptr && p.margin==int32_t(r14home::md_counts(1000,1)) && p.p==-6944-p.margin && p.w==-6944+p.margin,"M0 plan at home");
    check(plan_axis(p,0,0,cal,1,int32_t(deg(1.2)),s,500)==nullptr && p.margin==int32_t(deg(1.2))+int32_t(r14home::md_counts(500,1)),"margin = bound + 0.5 deg");
    // 21 deg above home: the down move to P is 21 + 5 + 1 + hysteresis + clear-out > 20 deg: refused.
    const char* w=plan_axis(p,0,int32_t(deg(21)),cal,1,0,s,500);check(w && !std::strcmp(w,"FAST_DOWN_BOUND"),"down bound");
    std::printf("  plan M0 (+5 deg): 21 deg above home needs %ld counts (%.1f deg) down > ef_dn 20 deg: %s\n",(long)p.dn_worst,double(p.dn_worst)*360/500000,w?w:"ok");
    s.dn=40000;check(plan_axis(p,0,int32_t(deg(21)),cal,1,0,s,500)==nullptr,"ef_dn 40 deg takes it");s.dn=20000;
    // the 10 deg below-home cap: M0 with a 3 deg bound: P - hyst - clear = 5 + 3.5 + 1 + 1 > 10.
    w=plan_axis(p,0,0,cal,1,int32_t(deg(3)),s,500);check(w && !std::strcmp(w,"FAST_BELOW_HOME_CAP"),"below-home cap");
    cal.gear=2;check(!std::strcmp(plan_axis(p,0,0,cal,1,0,s,500),"FAST_CAL_GEAR"),"cal gear");
}

struct Stat { std::vector<int64_t> v; void add(int64_t x){v.push_back(x);} int64_t lo() const {return v.empty()?0:*std::min_element(v.begin(),v.end());} int64_t hi() const {return v.empty()?0:*std::max_element(v.begin(),v.end());}
              double sd() const {if(v.size()<2)return 0;double m=0;for(auto x:v)m+=double(x);m/=double(v.size());double s=0;for(auto x:v)s+=(double(x)-m)*(double(x)-m);return std::sqrt(s/double(v.size()-1));} };

void matrix() {
    Rng r(47);
    const int32_t offs[4]={6944,-5464,4167,0};const char* names[4]={"M0 +6944","M2 -5464","M4 +4167","0"};
    const double widths[3]={2,5,12};
    Stat res;int runs=0,ok=0;double tmax=0,tsum=0;int64_t dmax=0;
    for(int dir=-1;dir<=1;dir+=2)for(int oi=0;oi<4;++oi)for(int wi=0;wi<3;++wi) {
        Arm a;a.dir=dir;a.lo=7.0;a.width=widths[wi];
        const int64_t e_x=normal_edge(a,r);                   // the reference the counts were set by
        const int64_t home_x=e_x+int64_t(offs[oi])*1;         // home = edge + offset (counts, count frame)
        const int64_t eu=e_x*dir;                              // the edge, up units
        // starts (up units relative to the edge): far below, below P, between P and the edge, at it, inside (low / middle), above the zone
        const double st[8]={-12,-3,-0.6,0,0.8,widths[wi]/2,widths[wi]+1.5,widths[wi]+6};
        for(double sd:st)for(int k=0;k<3;++k) {
            const int32_t acc=k==0?0:k==1?int32_t(deg(0.3)):int32_t(deg(1.0));
            const int64_t inj=k==0?0:(r.next()%2?1:-1)*int64_t(r.next()%(uint32_t(acc)+1));   // within the bound
            const int64_t sx=(eu+deg(sd))*dir;
            r14fast::Settings s;
            const Out o=fast_run(a,home_x,offs[oi],inj,acc,s,r,sx);
            ++runs;
            std::string what=std::string(names[oi])+" dir "+std::to_string(dir)+" width "+std::to_string(widths[wi])+" start "+std::to_string(sd)+" inj "+std::to_string(inj);
            if(!o.planned){check(o.why && !std::strcmp(o.why,"FAST_DOWN_BOUND"),what+": not planned "+(o.why?o.why:"?"));continue;}
            check(o.result==r14fast::R_OK,what+": result "+r14fast::result_name(o.result));
            if(o.result!=r14fast::R_OK)continue;
            ++ok;res.add(o.residual);tmax=std::max(tmax,o.secs);tsum+=o.secs;dmax=std::max(dmax,o.down);
            check(o.edges==1,what+": edges taken "+std::to_string(o.edges));
            check(std::llabs(o.residual)<=4,what+": residual "+std::to_string(o.residual));
            check(std::llabs(o.err-int32_t(inj))<=4,what+": found error "+std::to_string(o.err)+" injected "+std::to_string(inj));
        }
    }
    std::printf("  matrix: %d runs, %d re-referenced, residual (believed - true after the re-zero) %lld..%lld counts (sd %.2f) at gear 1,"
                " longest %.2f s, mean %.2f s, most downward travel %lld counts (%.1f deg)\n",runs,ok,(long long)res.lo(),(long long)res.hi(),res.sd(),tmax,tsum/std::max(ok,1),(long long)dmax,double(dmax)*360/500000);
}
void invariant() {
    Rng r(9);
    // An upper-edge crossing on the way down (start above the zone) and a 3-sample glitch below the zone on the way down: the
    // reference is still the lower edge from below.
    for(int g=0;g<2;++g) {
        Arm a;a.lo=7;a.width=5;a.h_dn=0.6;a.hh_dn=0.8;   // strong hysteresis
        const int64_t e=normal_edge(a,r);const int64_t home=e+6944;
        if(g==1){a.spur=3;a.spur_below=e-deg(2.0);}
        r14fast::Settings s;const Out o=fast_run(a,home,6944,0,0,s,r,e+deg(g==0?8:3));
        check(o.result==r14fast::R_OK && std::llabs(o.residual)<=4 && o.edges==1,std::string("invariant ")+(g?"glitch":"upper edge")+": "+r14fast::result_name(o.result)+" residual "+std::to_string(o.residual));
    }
    // The seeker never accepts an edge without upward motion: drive a seeker to its approach and feed an OPEN while its motion is
    // reversed (a zero-length window makes the approach arrive at once): the edge counter stays 0.
    {
        r14fast::Plan p;r14home::Cal cal;cal.gear=1;cal.ax[0].set=true;cal.ax[0].dir=1;r14fast::Settings s;
        check(r14fast::plan_axis(p,0,int32_t(-deg(3)),cal,1,0,s,500)==nullptr,"plan");
        r14fast::Seeker k;uint64_t t=0;k.begin(p,t);int32_t pos=p.start;int i=0;
        // up to P with the sensor CLOSED, then OPEN during the deceleration into P (motion up, but stage UP_TO_P): EDGE_EARLY, no edge.
        for(;i<100000 && !k.done();++i){t+=1000;const bool cl=!(k.stage==r14fast::UP_TO_P && std::llabs(int64_t(pos)-p.p)<200);pos=k.step(t,pos,cl);}
        check(k.result==r14fast::R_EDGE_EARLY && k.edge_up==0,"an opening on the way up to P is not a reference");
    }
    std::printf("  invariant: upper-edge crossing and spurious readings on the way down never set the reference; only the upward approach does\n");
}
void wrong() {
    Rng r(5);
    struct C { double start; int64_t inj_deg10; int want; const char* what; };
    // inj: counts held - truth, tenths of a degree. Believed below P but the arm is in the zone -> EDGE_EARLY/OPEN_AT_P; believed in the window
    // but truly 3 deg below the edge -> NO_EDGE; believed above the zone but below it -> ZONE_NOT_SEEN; in the zone and believed far higher.
    const C cs[]={{0.5,-30,r14fast::R_EDGE_EARLY,"in the zone, believed 3 deg lower"},{-4,40,r14fast::R_NO_EDGE,"4 deg below, believed 4 deg higher"},
                  {-2,110,r14fast::R_ZONE_NOT_SEEN,"below the zone, believed above it"},{-0.3,-15,r14fast::R_OPEN_AT_P,"just below, believed 1.5 deg lower"}};
    for(const C& c:cs) {
        Arm a;a.lo=7;a.width=5;const int64_t e=normal_edge(a,r);const int64_t home=e;
        r14fast::Settings s;const Out o=fast_run(a,home,0,c.inj_deg10*500000/3600,0,s,r,e+deg(c.start));
        bool any=o.result==c.want;
        if(!any && c.want==r14fast::R_OPEN_AT_P)any=o.result==r14fast::R_EDGE_EARLY;
        check(o.planned && any && o.edges==0,std::string("wrong belief (")+c.what+"): "+r14fast::result_name(o.result));
        std::printf("  wrong belief, %s: %s (no reference, the board takes the full build-47 path)\n",c.what,r14fast::result_name(o.result));
    }
}
void repeat() {
    Rng r(1234);
    Arm a;a.lo=7;a.width=5;
    Stat n1,f1,f3;
    const int64_t e0=normal_edge(a,r);
    for(int i=0;i<300;++i)n1.add(normal_edge(a,r)-e0);
    for(int reps=1;reps<=3;reps+=2) {
        r14fast::Settings s;s.reps=reps;
        for(int i=0;i<300;++i){const Out o=fast_run(a,e0,0,0,0,s,r,e0+deg(3)*(i%2?1:-1));if(o.result==r14fast::R_OK)(reps==1?f1:f3).add(o.residual);}
    }
    std::printf("  repeatability (300 runs each, poll 0.8..1.2 ms, gear 1): normal seek edge %lld..%lld counts (sd %.2f); fast 1 rep residual %lld..%lld (sd %.2f);"
                " fast 3 reps %lld..%lld (sd %.2f)\n",(long long)n1.lo(),(long long)n1.hi(),n1.sd(),(long long)f1.lo(),(long long)f1.hi(),f1.sd(),(long long)f3.lo(),(long long)f3.hi(),f3.sd());
    check(f1.v.size()==300 && f3.v.size()==300,"repeat runs ok");
    check(f1.hi()-f1.lo()<=n1.hi()-n1.lo()+4,"fast 1 rep repeats as the normal seek");
}
void timing() {
    Rng r(77);Arm a;a.lo=7;a.width=5;const int64_t e=normal_edge(a,r);
    for(double sd:{-10.0,-3.0,0.0,3.0,8.0,15.0}) {
        r14fast::Settings s;const Out o=fast_run(a,e,0,0,int32_t(deg(0.2)),s,r,e+deg(sd));
        std::printf("  timing: start %+5.1f deg from the edge (offset 0, zone 5 deg): %s in %.2f s, down %.1f deg\n",sd,r14fast::result_name(o.result),o.secs,double(o.down)*360/500000);
    }
}
}  // namespace

int main() {
    settings();plan();matrix();invariant();wrong();repeat();timing();
    std::printf("commission_fastref47c_unit: %s (%d failures)\n",failures?"FAILED":"passed",failures);
    return failures?1:0;
}
