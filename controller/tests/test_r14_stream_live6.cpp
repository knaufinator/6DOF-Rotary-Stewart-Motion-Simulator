// PC tests of build 28: LIVE6, the six-axis LIVE generator (R14StreamM0Model.h LiveShaper,
// LiveGen6, m6_ticket_ok, m6_target_ok) and the six-axis part of the commissioning model
// (R14CommissionModel.h stream_live_start with axes, stream_result6, stream_tick6).
//   The generator runs on the renderer the board runs (R14StreamModel.h), closed on the planned
//   counts as the firmware closes it; the words go to a model of the twelve pins that counts
//   every STEP rise of every lane by the level of its DIR and holds the pulse shape and DIR rules.
// What is tested:
//   - bounds: axes, div_max, canary; axes 1 is build 26c and takes none of the new knobs;
//   - per lane, block for block: LiveGen6 lane a == LiveGen given the same targets and the same
//     planned count P (the renderer's cuts in), for steps, sines, random targets, stale gaps, the
//     clamp, w100; every peak and hit counter the same;
//   - per lane, block for block, against the reference of GAME_MAP.md sim.py plan() (chase),
//     with independent targets on all six lanes (as test_r14_stream_m0_live.cpp does for axis 0);
//   - whole sets: random puts between blocks; every set the generator takes is one written set;
//   - stale: all six hold from the same block; a later write is followed by all six;
//   - clamp: no driven target past the limit on any lane, m6_target_ok never false, no pulse on a
//     lane outside axes, the pin count of every lane equal to its planned count;
//   - divergence: the spread above div_max holds all six from that block, div_end set; off with 0;
//   - the model: the start rules of a six-axis run, the end per lane (mismatch names the lane, the
//     limit per lane, a lane outside axes), the dry end away and the dry re-entry, the way home of
//     every axis (STEP6) with the bracket per counted lane, the settle residual per lane.
#include "R14StreamModel.h"
#include "R14StreamM0Model.h"
#include "R14CommissionModel.h"
#include "R14StreamEngineModel.h"   // build 29: fold_at, the read of a counted lane
#include "R14Gear.h"                // build 30: the drive gear
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
using namespace r14stream;
constexpr int N=kAxes;
static long long checks=0;
static inline void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

// The twelve pins (as test_r14_stream_m0_live.cpp): every lane counted by the level of its DIR.
struct Pins {
    static constexpr int64_t kNever=-(int64_t(1)<<40);
    uint16_t prev;int64_t t=0;
    int64_t count[N]={},rise_t[N],fall_t[N],dir_t[N];
    uint64_t rises[N]={},dir_changes[N]={};
    explicit Pins(uint16_t rest):prev(rest){for(int a=0;a<N;++a)rise_t[a]=fall_t[a]=dir_t[a]=kNever;}
    [[noreturn]] void fail(const char* rule,int a,int64_t v) const {
        throw std::runtime_error(std::string("pin: ")+rule+" (axis "+std::to_string(a)+", word "+std::to_string(t)+", "+std::to_string(v)+" words)");
    }
    void feed(const uint16_t* w,int n) {
        for(int i=0;i<n;++i,++t) {
            const uint16_t v=w[i];
            if(v==prev)continue;
            const uint16_t ch=uint16_t(v^prev);
            if(v&0xf000u)fail("a bit above the twelve",0,v);
            for(int a=0;a<N;++a) {
                const bool s0=(prev>>a)&1,s1=(v>>a)&1;
                if((ch>>(N+a))&1) {
                    if(s0 || s1)fail("DIR changed with STEP high",a,0);
                    const int64_t h=t-fall_t[a];
                    if(h<kDirHoldWords)fail("DIR hold",a,h);
                    dir_t[a]=t;++dir_changes[a];
                }
                if(s0==s1)continue;
                if(s1) {
                    const int64_t su=t-dir_t[a],low=t-fall_t[a];
                    if(su<kDirSetupWords)fail("DIR setup",a,su);
                    if(low<2)fail("a low under 1.0 us",a,low);
                    rise_t[a]=t;++rises[a];
                    count[a]+=(((v>>(N+a))&1)!=0)!=kDirInverted[a]?1:-1;
                } else {
                    const int64_t high=t-rise_t[a];
                    if(high<2 || high>4)fail("a high that is not 1.0, 1.5 or 2.0 us",a,high);
                    fall_t[a]=t;
                }
            }
            prev=v;
        }
    }
};
static uint16_t rest_word(){Renderer<N> r;for(int a=0;a<N;++a)r.lane[a].sign=1;return r.dir_word();}
static uint32_t rng_state=12345u;
static uint32_t rnd(){rng_state=rng_state*1664525u+1013904223u;return rng_state>>8;}

static r14m0::LiveParams lp6(int32_t limit=10500,int32_t vmax=500000,int32_t w20=3800,int32_t acc=3800,int32_t w100=0,int32_t stale=50,int32_t src=0,int32_t axes=63,int32_t div=0) {
    r14m0::LiveParams p;p.limit=limit;p.vmax=vmax;p.w20=w20;p.acc=acc;p.w100=w100;p.stale_ms=stale;p.max_s=60;p.src=src;p.axes=axes;p.div_max=div;return p;
}
// A source of six targets: true and the set when it writes the mailbox in block b.
struct Source6 {virtual bool at(uint64_t b,int32_t t[N])=0;virtual ~Source6(){}};

struct Run {uint64_t blocks=0,pulses[N]={};int64_t end[N]={};int32_t hi[N]={},lo[N]={};std::vector<std::array<int32_t,N>> s;uint64_t mism=0;};

// The firmware's loop for one LIVE6 run: the generator under the "lock", plan(), render, pins.
// With twin: six LiveGen (build 26c) fed lane by lane with the same targets and the same P; every
// block of every driven lane must be the same.
static Run play6(const r14m0::LiveParams& p,Source6& src,uint64_t blocks,const std::string& tag,bool twin=false,uint64_t land_at=0) {
    require(r14m0::live_bounds(p),tag+": bounds "+std::string(r14m0::live_refusal(p)?r14m0::live_refusal(p):""));
    Renderer<N> ren;ren.reset(rest_word());
    Chain<N> chain;
    for(int a=0;a<N;++a)chain.planned[a]=0;
    Pins pins(rest_word());
    r14m0::LiveGen6 gen;gen.start(p,0);
    std::vector<r14m0::LiveGen> one(N);
    r14m0::LiveParams q=p;q.axes=1;q.div_max=r14m0::kLiveDivDefault;q.canary=0;
    for(int a=0;a<N;++a)one[a].start(q,0);
    std::vector<uint16_t> block(kBlockWords);
    int64_t target[N]={};
    Run r;
    for(uint64_t b=0;b<blocks;++b) {
        const int64_t now=int64_t(b)*500;
        int32_t t[N]={};
        if(src.at(b,t)) {
            gen.put6(t,now);
            for(int a=0;a<N;++a)one[a].put(t[a],now);
        }
        if(land_at && b==land_at){gen.land();for(auto& g:one)g.land();}
        int64_t P[N];for(int a=0;a<N;++a)P[a]=chain.planned[a];
        gen.step(target,P,now);
        require(r14m0::m6_target_ok(target,uint32_t(p.axes),p.limit),tag+": a target outside the limit or on a lane outside axes");
        if(twin) {
            for(int a=0;a<N;++a) {
                if(!((p.axes>>a)&1))continue;
                int64_t tt[N]={};one[a].step(tt,P[a],now);
                if(tt[0]!=target[a])++r.mism;
            }
        }
        int32_t n[N];uint16_t pos[N],neg[N];
        plan<N>(target,chain,ren,n);
        require(r14m0::m6_ticket_ok(n,uint32_t(p.axes)),tag+": a block with a pulse on a lane outside axes");
        ren.render(block.data(),n,pos,neg);
        std::array<int32_t,N> row{};
        for(int a=0;a<N;++a) {
            chain.planned[a]+=n[a];
            const int32_t m=n[a]<0?-n[a]:n[a];
            require(m<=p.vmax/r14m0::kBlockRate,tag+": more pulses in a block than vmax allows");
            require(chain.planned[a]<=p.limit && chain.planned[a]>=-p.limit,tag+": a count past the limit");
            r.pulses[a]+=uint64_t(m);row[a]=n[a];
            if(chain.planned[a]>r.hi[a])r.hi[a]=int32_t(chain.planned[a]);
            if(chain.planned[a]<r.lo[a])r.lo[a]=int32_t(chain.planned[a]);
        }
        r.s.push_back(row);
        pins.feed(block.data(),kBlockWords);
        ++r.blocks;
    }
    for(int k=0;k<2;++k){int32_t n[N]={};uint16_t pos[N],neg[N];ren.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);}
    for(int a=0;a<N;++a) {
        require(pins.count[a]==chain.planned[a],tag+": pin count of lane "+std::to_string(a)+" is not its planned count");
        if(!((p.axes>>a)&1))require(pins.rises[a]==0 && pins.dir_changes[a]==0,tag+": a pin of a lane outside axes moved");
        r.end[a]=pins.count[a];
    }
    if(twin) {
        require(r.mism==0,tag+": LiveGen6 and LiveGen differ in "+std::to_string(r.mism)+" lane-blocks");
        for(int a=0;a<N;++a) {
            if(!((p.axes>>a)&1))continue;
            const r14m0::LiveShaper& h=gen.sh[a];const r14m0::LiveGen& g=one[a];
            require(h.peak_hi==g.peak_hi && h.peak_lo==g.peak_lo && h.err_max==g.err_max && h.n500==g.n500 && h.nfast==g.nfast &&
                    h.hit_rate==g.hit_rate && h.hit_acc==g.hit_acc && h.hit_win==g.hit_win && h.hit_w100==g.hit_w100 && h.hit_clamp==g.hit_clamp,
                    tag+": the counters of lane "+std::to_string(a)+" differ from LiveGen");
            require(gen.updates==g.updates && gen.stale_blocks==g.stale_blocks && gen.stales==g.stales,tag+": mailbox counters differ");
        }
    }
    return r;
}

void bounds() {
    using r14m0::live_refusal;
    r14m0::LiveParams p=lp6();p.div_max=2000;
    require(r14m0::live_bounds(p),"six axes default");
    auto why=[](r14m0::LiveParams q){const char* w=live_refusal(q);return std::string(w?w:"");};
    {r14m0::LiveParams q=p;q.axes=0;require(why(q)=="AXES","axes 0");}
    {r14m0::LiveParams q=p;q.axes=3;require(why(q)=="AXES","axes 3");}
    {r14m0::LiveParams q=p;q.axes=64;require(why(q)=="AXES","axes 64");}
    for(int k=0;k<6;++k){r14m0::LiveParams q=p;q.axes=1<<k;require(why(q)=="","one lane "+std::to_string(k));}
    {r14m0::LiveParams q=p;q.axes=1;q.div_max=1000;require(why(q)=="AXES","axes 1 with a div_max that is not the default");}
    {r14m0::LiveParams q=lp6(13888,500000,3800,3800,0,50,0,1,r14m0::kLiveDivDefault);require(why(q)=="","axes 1 as build 26c");}
    {r14m0::LiveParams q=p;q.div_max=-1;require(why(q)=="DIV_MAX","div -1");}
    {r14m0::LiveParams q=p;q.div_max=21001;require(why(q)=="DIV_MAX","div over");}
    {r14m0::LiveParams q=p;q.div_max=0;require(why(q)=="","div 0 is a bound the model takes on the dry board only");}
    {r14m0::LiveParams q=p;q.canary=13;require(why(q)=="","canary hold lane 3");}
    {r14m0::LiveParams q=p;q.canary=25;require(why(q)=="","canary moving lane 5");}
    {r14m0::LiveParams q=p;q.canary=36;require(why(q)=="CANARY","canary mode 3");}
    {r14m0::LiveParams q=p;q.canary=16;require(why(q)=="CANARY","canary lane 6");}
    {r14m0::LiveParams q=p;q.axes=4;q.canary=13;require(why(q)=="CANARY","canary on a lane outside axes");}
    {r14m0::LiveParams q=lp6(13888,500000,3800,3800,0,50,0,1,r14m0::kLiveDivDefault);q.canary=10;require(why(q)=="AXES","canary on axes 1");}
}

struct RandomSix:Source6 {
    int32_t span;uint64_t every;uint64_t gap_from=~0ull,gap_to=0;
    bool at(uint64_t b,int32_t t[N]) override {
        if(b>=gap_from && b<gap_to)return false;
        if(every>1 && b%every)return false;
        for(int a=0;a<N;++a)t[a]=int32_t(rnd()%uint32_t(2*span+1))-span;
        return true;
    }
};
struct SineSix:Source6 {
    double amp[N],hz[N],ph[N];uint64_t every=2;uint64_t stop_after=~0ull;
    bool at(uint64_t b,int32_t t[N]) override {
        if(b%every || b>=stop_after)return false;
        for(int a=0;a<N;++a)t[a]=int32_t(std::lround(amp[a]*std::sin(2*3.14159265358979*hz[a]*double(b)*0.0005+ph[a])));
        return true;
    }
};
struct StepsSix:Source6 {
    std::vector<std::pair<uint64_t,std::array<int32_t,N>>> at_b;uint64_t every=20;
    bool at(uint64_t b,int32_t t[N]) override {
        if(b%every)return false;
        for(int a=0;a<N;++a)t[a]=0;
        for(auto& x:at_b)if(b>=x.first)for(int a=0;a<N;++a)t[a]=x.second[a];
        return true;
    }
};

// LiveGen6 lane a against LiveGen (build 26c), block for block, with the renderer's cuts.
void twins() {
    for(uint32_t seed:{1u,2u,3u,4u,5u,6u,7u,8u}) {
        rng_state=seed*7919u;
        RandomSix s;s.span=seed%2?15000:4000;s.every=seed%3==0?1:seed%3==1?20:2;
        if(seed%4==3){s.gap_from=20000;s.gap_to=21000;}   // a stale spell of 500 ms
        r14m0::LiveParams p=lp6(seed%2?10500:29000,seed%4<2?500000:250000,seed%3?3800:900,seed%5?3800:200,seed%2?0:1900,seed%3?50:10);
        play6(p,s,60000,"twins seed="+std::to_string(seed),true);
    }
    SineSix w;
    const double amp[N]={9000,7000,5000,3000,8000,10000},hz[N]={0.7,1.3,2.1,3.0,5.0,0.4},ph[N]={0,1,2,3,4,5};
    for(int a=0;a<N;++a){w.amp[a]=amp[a];w.hz[a]=hz[a];w.ph[a]=ph[a];}
    w.stop_after=30000;
    play6(lp6(),w,40000,"twins sines",true);
    StepsSix st;st.at_b={{0,{0,0,0,0,0,0}},{40,{3000,-3000,10500,-10500,12000,-12000}},{4000,{-10500,10500,0,250,-250,1}},{8000,{0,0,0,0,0,0}}};
    play6(lp6(),st,12000,"twins steps",true);
    play6(lp6(),st,12000,"twins land",true,6000);
    // One lane alone (axes 1<<k): the other lanes never move.
    for(int k=1;k<N;++k){RandomSix s;s.span=8000;s.every=20;rng_state=100u+uint32_t(k);play6(lp6(10500,500000,3800,3800,0,50,0,1<<k),s,20000,"one lane "+std::to_string(k),true);}
}
// The reference of GAME_MAP.md sim.py plan(shape='chase') per lane, six independent target
// streams, no renderer (P is what the generator planned), exact integers both sides.
// Build 33b (REVIEW33 F3): plus the window look-ahead, written here from its rule: the sum of a window without
// the block that leaves next must stay within what the next block can mend (vb, or 234 behind a reversal).
static void ref_look(int64_t w,int64_t rest,int64_t vb,int dir,int64_t& lo,int64_t& hi){
    const int64_t room=vb<234?vb:234;
    if(-w-rest-room<=0)lo=-w-rest-room; else {lo=-w-rest-vb;const int64_t z=dir>0?0:1;if(lo<z)lo=z;}
    if(w-rest+room>=0)hi=w-rest+room; else {hi=w-rest+vb;const int64_t z=dir<0?0:-1;if(hi>z)hi=z;}
}
void reference() {
    for(uint32_t seed:{11u,12u,13u}) {
        rng_state=seed;
        const int32_t vb=250,wenv=3800,xenv=10500,acc=3800;
        r14m0::LiveParams p=lp6(xenv,500000,wenv,acc,seed==13u?3800:0,250);
        r14m0::LiveGen6 gen;gen.start(p,0);
        std::vector<int32_t> s_ref[N];std::vector<double> mref[N];
        int64_t P[N]={},Pr[N]={};int32_t win[N]={},win2[N]={};double mprev[N]={};int dir[N]={};
        int32_t tgt[N]={};uint64_t mism=0;const uint64_t nb=40000;
        for(uint64_t b=0;b<nb;++b) {
            if(b%20==0)for(int a=0;a<N;++a)tgt[a]=int32_t(rnd()%30001u)-15000;
            const int64_t now=int64_t(b)*500;
            gen.put6(tgt,now);
            int64_t t[N]={};gen.step(t,P,now);
            for(int a=0;a<N;++a) {
                const int32_t st=int32_t(t[a]-P[a]);P[a]=t[a];
                const int32_t old=b>=40?s_ref[a][b-40]:0;
                if(b>=40)win[a]-=old;
                if(p.w100 && b>=200)win2[a]-=s_ref[a][b-200];
                const int32_t T=tgt[a]>xenv?xenv:tgt[a]<-xenv?-xenv:tgt[a];
                const int64_t e=int64_t(T)-Pr[a];
                int64_t r=e>vb?vb:e<-vb?-vb:e;
                const double mr=b>=20?mref[a][b-20]:0.0,dm=double(acc)/40.0;
                const double alo=(mr-dm-mprev[a])*40+old,ahi=(mr+dm-mprev[a])*40+old;
                const int64_t alo_i=int64_t(std::ceil(alo-1e-9)),ahi_i=int64_t(std::floor(ahi+1e-9));
                if(r<alo_i)r=alo_i;
                if(r>ahi_i)r=ahi_i;
                int64_t hlo=-vb,hhi=vb;
                if(-wenv-win[a]>hlo)hlo=-wenv-win[a];
                if(wenv-win[a]<hhi)hhi=wenv-win[a];
                {int64_t l,h;ref_look(wenv,win[a]-(b>=39?s_ref[a][b-39]:0),vb,dir[a],l,h);if(l>hlo)hlo=l;if(h<hhi)hhi=h;}   // build 33b
                if(r<hlo)r=hlo;
                if(r>hhi)r=hhi;
                if(p.w100){int64_t dlo=-p.w100-win2[a],dhi=p.w100-win2[a];
                    {int64_t l,h;ref_look(p.w100,win2[a]-(b>=199?s_ref[a][b-199]:0),vb,dir[a],l,h);if(l>dlo)dlo=l;if(h<dhi)dhi=h;}   // build 33b
                    if(r<dlo)r=dlo;if(r>dhi)r=dhi;if(r<-vb)r=-vb;if(r>vb)r=vb;}
                if(r< -xenv-Pr[a])r=-xenv-Pr[a];
                if(r>xenv-Pr[a])r=xenv-Pr[a];
                s_ref[a].push_back(int32_t(r));Pr[a]+=r;win[a]+=int32_t(r);win2[a]+=int32_t(r);if(r)dir[a]=r>0?1:-1;
                mprev[a]=mprev[a]+double(int32_t(r)-old)/40.0;mref[a].push_back(mprev[a]);
                if(st!=int32_t(r))++mism;
            }
        }
        require(mism==0,"sim.py reference seed "+std::to_string(seed)+": "+std::to_string(mism)+" lane-blocks differ");
        for(int a=0;a<N;++a)require(P[a]==Pr[a],"sim.py reference: end of lane "+std::to_string(a));
    }
}
// Whole sets: a set taken is always one written set (the newest at the step), never a mix.
void whole_sets() {
    rng_state=777u;
    r14m0::LiveGen6 g;g.start(lp6(29000),0);
    int64_t P[N]={},t[N]={};
    int32_t last[N]={};bool any=false;uint64_t taken=0;
    for(uint64_t b=0;b<200000;++b) {
        const uint32_t puts=rnd()%4u;     // 0..3 sets written between two blocks
        for(uint32_t k=0;k<puts;++k) {
            const int32_t base=int32_t(rnd()%20001u)-10000;
            for(int a=0;a<N;++a)last[a]=base+a*1000-2500;   // one set: lane a = base + 1000 a - 2500
            g.put6(last,int64_t(b)*500);any=true;
        }
        const uint32_t before=g.updates;
        g.step(t,P,int64_t(b)*500);
        if(g.updates!=before) {
            ++taken;
            for(int a=1;a<N;++a)require(g.T[a]-g.T[0]==a*1000,"a set taken in parts at block "+std::to_string(b));
            for(int a=0;a<N;++a)require(g.T[a]==last[a],"the set taken is not the newest");
        }
        for(int a=0;a<N;++a)P[a]=t[a];
    }
    require(any && taken>100000,"whole sets: too few sets taken");
}
// Stale: one decision for the set. A far set written once: every lane holds from the same block.
void stale_all() {
    for(int32_t stale_ms:{10,50,250}) {
        struct Once:Source6{bool at(uint64_t b,int32_t t[N]) override{if(b)return false;const int32_t c[N]={-10000,9000,-8000,7000,-6000,5000};for(int a=0;a<N;++a)t[a]=c[a];return true;}} once;
        Run r=play6(lp6(10500,500000,3800,3800,0,stale_ms),once,4000,"stale "+std::to_string(stale_ms));
        const uint64_t last_ok=uint64_t(stale_ms)*2u;
        for(uint64_t b=last_ok+1;b<r.s.size();++b)for(int a=0;a<N;++a)require(r.s[b][a]==0,"stale: lane "+std::to_string(a)+" pulses at block "+std::to_string(b));
        // And every lane moved before (each held at its own place, not at 0).
        for(int a=0;a<N;++a)require(r.end[a]!=0,"stale: lane "+std::to_string(a)+" never moved");
    }
    // A gap of 300 ms in a stream of sets, then the stream again: all six hold, then all six follow.
    SineSix w;for(int a=0;a<N;++a){w.amp[a]=6000+500*a;w.hz[a]=1.0+0.2*a;w.ph[a]=a;}
    struct Gap:Source6{SineSix* in;bool at(uint64_t b,int32_t t[N]) override{if(b>=4000 && b<4600)return false;return in->at(b,t);}} g;g.in=&w;
    Run r=play6(lp6(),g,8000,"stale gap");
    for(uint64_t b=4000+100+1;b<4600;++b)for(int a=0;a<N;++a)require(r.s[b][a]==0,"stale gap: a pulse at block "+std::to_string(b));
    for(int a=0;a<N;++a){int64_t moved=0;for(uint64_t b=4600;b<5000;++b)moved+=std::abs(r.s[b][a]);require(moved>0,"stale gap: lane "+std::to_string(a)+" not followed after the gap");}
}
// The clamp on every lane, the far ends reached, nothing past them.
void clamp_all() {
    StepsSix st;st.at_b={{0,{40000,-40000,40000,-40000,40000,-40000}},{3000,{-40000,40000,-40000,40000,-40000,40000}}};
    for(int32_t limit:{2000,10500,29000}) {
        Run r=play6(lp6(limit),st,8000,"clamp "+std::to_string(limit));
        for(int a=0;a<N;++a)require(r.hi[a]==limit && r.lo[a]==-limit,"clamp "+std::to_string(limit)+": lane "+std::to_string(a)+" reach "+std::to_string(r.hi[a])+" "+std::to_string(r.lo[a]));
    }
    for(uint32_t seed:{21u,22u,23u}) {rng_state=seed;RandomSix s;s.span=40000;s.every=seed%2?1:20;play6(lp6(seed==21u?29000:10500),s,100000,"clamp fuzz "+std::to_string(seed));}
}
// Build 29: six lanes across the wrap of their pin counters. Each lane's register returns to 0 at
// +-30000 (r14m0::kPinCountLimit) and is read as the engine reads it (fold_at): every block, and
// with gaps of up to 18 blocks (a hard stop's play-out). The folded total of every lane equals its
// planned count and the pin count of the words, through the clamp at 41000 and reversals at 500k.
struct Wrap {
    int raw=0,last=0;int64_t total=0;
    void add(int32_t s){while(s>0){--s;if(++raw>=r14m0::kPinCountLimit)raw=0;}while(s<0){++s;if(--raw<=-r14m0::kPinCountLimit)raw=0;}}
    void read(){total+=r14engine::fold_at(raw,last,r14m0::kPinCountLimit);last=raw;}
};
static void wrap_check(const Run& r,const std::string& tag,uint32_t gap_seed,uint64_t min_each=2) {
    Wrap every[N],gaps[N];int64_t sum[N]={};uint64_t crossings[N]={};
    uint32_t s=gap_seed;uint64_t next=1;
    for(uint64_t b=0;b<r.s.size();++b) {
        for(int a=0;a<N;++a) {
            const int before=every[a].raw;
            every[a].add(r.s[b][a]);gaps[a].add(r.s[b][a]);sum[a]+=r.s[b][a];
            if((before>0 && every[a].raw==0 && r.s[b][a]>0) || (before<0 && every[a].raw==0 && r.s[b][a]<0) ||
               (r.s[b][a] && std::abs(every[a].raw-before)>250))++crossings[a];
            every[a].read();
            require(every[a].total==sum[a],tag+": the folded count of lane "+std::to_string(a)+" at block "+std::to_string(b));
        }
        if(b+1>=next) {
            for(int a=0;a<N;++a){gaps[a].read();require(gaps[a].total==sum[a],tag+": the folded count with gaps, lane "+std::to_string(a));}
            s=s*1664525u+1013904223u;next=b+1+1+(s>>8)%18u;
        }
    }
    for(int a=0;a<N;++a) {
        gaps[a].read();
        require(every[a].total==r.end[a] && gaps[a].total==r.end[a],tag+": lane "+std::to_string(a)+" folded total is not its pin count");
        require(crossings[a]>=min_each,tag+": lane "+std::to_string(a)+" crossed +-30000 too few times ("+std::to_string(crossings[a])+")");
    }
    uint64_t all=0;for(int a=0;a<N;++a)all+=crossings[a];
    require(all>=6,tag+": too few crossings of +-30000 in all ("+std::to_string(all)+")");
}
void wrap_six() {
    require(r14m0::kLiveLimitMax==41000 && r14m0::live_bounds(lp6(41000)),"LIVE limit 41000 allowed");
    {r14m0::LiveParams q=lp6(41001);require(std::string(r14m0::live_refusal(q))=="LIMIT_OVER_CEILING","41001 refused");}
    // Steps far past the clamp, both ways, on all six (out of phase): the far ends at +-41000.
    {
        StepsSix st;st.at_b={{0,{41000,-41000,41000,-41000,41000,-41000}},{2000,{-41000,41000,-41000,41000,-41000,41000}},
                             {4000,{35000,-35000,30000,-30000,30001,-29999}},{6000,{-30001,29999,-35000,35000,0,0}},{8000,{0,0,0,0,0,0}}};
        st.every=20;
        Run r=play6(lp6(41000,500000,3900,7800),st,10000,"wrap steps");
        for(int a=0;a<N;++a)require(r.hi[a]==41000 && r.lo[a]==-41000,"wrap steps: lane "+std::to_string(a)+" reach "+std::to_string(r.hi[a])+" "+std::to_string(r.lo[a]));
        wrap_check(r,"wrap steps",29u);
    }
    // Sines of 32000..40000 pulses on all six (different phases and rates): many crossings each way.
    {
        SineSix w;const double amp[N]={40000,38000,36000,34000,32500,39000},hz[N]={0.5,0.6,0.7,0.45,0.55,0.65};
        for(int a=0;a<N;++a){w.amp[a]=amp[a];w.hz[a]=hz[a];w.ph[a]=a*1.1;}
        Run r=play6(lp6(41000,500000,3900,7800),w,40000,"wrap sines");
        wrap_check(r,"wrap sines",31u);
        // Twins hold past the old ceiling too: lane a of LiveGen6 equals LiveGen (axis 0) block for block.
        Run t=play6(lp6(41000,500000,3900,7800),w,20000,"wrap twins",true);(void)t;
    }
    // Random targets across the whole window, written every block and every 20 blocks.
    for(uint32_t seed:{41u,42u}) {
        rng_state=seed;RandomSix s;s.span=41000;s.every=seed%2?2000:400;   // a new far target every 1 s / 200 ms
        Run r=play6(lp6(41000,500000,3900,7800),s,60000,"wrap random "+std::to_string(seed));
        wrap_check(r,"wrap random "+std::to_string(seed),seed,0);
    }
    // win: the pose window of a COM:RAW run, refused for src 0, for axes 1 and past limit.
    {
        r14m0::LiveParams q=lp6(41000,500000,3800,3800,0,50,1,63,2000);q.win=41000;require(r14m0::live_bounds(q),"win 41000 on src 1, six lanes");
        q.win=41001;require(std::string(r14m0::live_refusal(q))=="WIN" || std::string(r14m0::live_refusal(q))=="LIMIT_OVER_CEILING","win past the limit");
        q=lp6(20000,500000,3800,3800,0,50,1,63,2000);q.win=20001;require(std::string(r14m0::live_refusal(q))=="WIN","win past the run's limit");
        q=lp6(41000,500000,3800,3800,0,50,0,63,2000);q.win=1000;require(std::string(r14m0::live_refusal(q))=="WIN","win with src 0");
        q=lp6(13888,500000,3800,3800,0,50,1,1,r14m0::kLiveDivDefault);q.win=1000;require(std::string(r14m0::live_refusal(q))=="WIN","win with axes 1");
        q=lp6(13888,500000,3800,3800,0,50,1,4,2000);q.win=13888;require(r14m0::live_bounds(q),"win on one lane k > 0");
    }
}
// Build 30: the drive at gear 1 (Pn098=1/Pn102=1). Every position bound is the same arm angle, twice
// the pulses: LIVE limit and stream ceiling 82000 (59.04 degrees), div bound 42000, default 4000. Six
// lanes through LiveGen6, the renderer and the pins to +-82000, across the +-30000 register wrap many
// times (the fold every block and with gaps of up to 18 blocks), steps past the clamp both ways, sines,
// random far targets, the twins; the rate bounds unchanged (pulses). Then gear 2 again: build 29's
// bounds bit for bit.
struct GearAt {int was;explicit GearAt(int g):was(r14gear::now()){r14gear::slot().store(g);} ~GearAt(){r14gear::slot().store(was);}};
void gear1() {
    auto why=[](const r14m0::LiveParams& q){const char* w=r14m0::live_refusal(q);return std::string(w?w:"");};
    require(r14gear::now()==2,"the tests start at gear 2 (the default)");
    {
        GearAt g(1);
        require(r14m0::live_max_now()==82000 && r14m0::ceiling_now()==82000 && r14m0::counter_now()==82000 && r14m0::default_now()==27776,"gear 1 bounds");
        require(r14m0::div_default_now()==4000 && r14m0::div_max_now()==42000 && r14m0::limit_max()==82000,"gear 1 divergence bounds");
        require(r14m0::live_bounds(lp6(82000,500000,3900,7800)),"gear 1: LIVE limit 82000 allowed");
        require(why(lp6(82001))=="LIMIT_OVER_CEILING","gear 1: 82001 refused");
        {r14m0::LiveParams q=lp6(82000);q.div_max=42000;require(why(q)=="","gear 1: div 42000");q.div_max=42001;require(why(q)=="DIV_MAX","gear 1: div 42001");}
        {r14m0::LiveParams q=lp6(27776,500000,3800,3800,0,50,0,1,4000);require(why(q)=="","gear 1: axes 1 with the gear-1 default divergence");}
        {r14m0::LiveParams q=lp6(27776,500000,3800,3800,0,50,0,1,2000);require(why(q)=="AXES","gear 1: axes 1 with the gear-2 default is not the default");}
        // Rates, windows of time and ramps stay pulses at both gears.
        require(why(lp6(82000,502000))=="RATE" && why(lp6(82000,500000,3901))=="W20" && why(lp6(82000,500000,3800,7801))=="ACC","gear 1: rate bounds in pulses");
        {r14m0::LiveParams q=lp6(82000,500000,3800,3800,0,50,1,63,4000);q.win=82000;require(why(q)=="","gear 1: win 82000");q.win=82001;require(why(q)!="","gear 1: win past the limit");}
        // The pattern stream (COM:STREAM): its ceiling and default follow the gear too.
        {r14m0::Params q;q.rate=500000;q.n=2000;q.cycles=1;q.limit=82000;require(r14m0::refusal(q)==nullptr,"gear 1: pattern limit 82000");
         q.limit=82001;require(std::string(r14m0::refusal(q))=="LIMIT_OVER_CEILING","gear 1: pattern limit 82001");}
        // Steps far past the clamp, both ways, on all six: the far ends at +-82000.
        {
            StepsSix st;st.at_b={{0,{82000,-82000,82000,-82000,82000,-82000}},{2000,{-82000,82000,-82000,82000,-82000,82000}},
                                 {4000,{60000,-60000,30000,-30000,30001,-29999}},{6000,{-30001,29999,-75000,75000,0,0}},{8000,{0,0,0,0,0,0}}};
            st.every=20;
            // 164000 pulses a leg at 3900 per 20 ms (195k pps): 0.84 s; 2000 blocks (1 s) a leg.
            Run r=play6(lp6(82000,500000,3900,7800),st,10000,"gear 1 steps");
            for(int a=0;a<N;++a)require(r.hi[a]==82000 && r.lo[a]==-82000,"gear 1 steps: lane "+std::to_string(a)+" reach "+std::to_string(r.hi[a])+" "+std::to_string(r.lo[a]));
            for(int a=0;a<N;++a)require(r.end[a]==0,"gear 1 steps: lane "+std::to_string(a)+" back at 0 (the walk-home-equivalent end)");
            wrap_check(r,"gear 1 steps",29u);
        }
        // Sines of 65000..81000 pulses on all six: many crossings of +-30000 each way.
        {
            SineSix w;const double amp[N]={81000,78000,75000,72000,65000,80000},hz[N]={0.25,0.3,0.35,0.22,0.27,0.32};
            for(int a=0;a<N;++a){w.amp[a]=amp[a];w.hz[a]=hz[a];w.ph[a]=a*1.1;}
            Run r=play6(lp6(82000,500000,3900,7800),w,60000,"gear 1 sines");
            int32_t far=0;for(int a=0;a<N;++a){far=std::max(far,std::max(r.hi[a],-r.lo[a]));}
            require(far>=75000,"gear 1 sines: the lanes went past 75000 ("+std::to_string(far)+")");
            wrap_check(r,"gear 1 sines",31u);
            Run t=play6(lp6(82000,500000,3900,7800),w,20000,"gear 1 twins",true);(void)t;
        }
        for(uint32_t seed:{51u,52u}) {
            rng_state=seed;RandomSix s;s.span=82000;s.every=seed%2?2000:400;
            Run r=play6(lp6(82000,500000,3900,7800),s,60000,"gear 1 random "+std::to_string(seed));
            wrap_check(r,"gear 1 random "+std::to_string(seed),seed,0);
        }
        // The fold margin is per block, not per gear: 18 blocks at 250 is under 15000 at either gear.
        require(18*250<r14m0::kPinCountLimit/2,"the fold margin");
    }
    require(r14gear::now()==2,"gear 2 again");
    require(r14m0::live_max_now()==41000 && r14m0::ceiling_now()==41000 && r14m0::counter_now()==41000 && r14m0::default_now()==13888 &&
            r14m0::div_default_now()==2000 && r14m0::div_max_now()==21000 && r14m0::limit_max()==41000,"gear 2: build 29's numbers bit for bit");
    require(why(lp6(41001))=="LIMIT_OVER_CEILING" && why(lp6(41000))=="","gear 2: 41000 / 41001 as build 29");
    // Gear 0 (a drive scale that is neither): the bounds fall back to gear 2's (the smaller), nothing arms.
    {GearAt g(0);require(r14m0::live_max_now()==41000 && std::string(r14gear::arm_refusal())=="GEAR_INVALID","gear 0: smaller bounds, no arm");}
}
// Build 31: the arm travel limit (r14limit, COM:LIMIT) in force. The tests run at 59.04 degrees (build 29 /
// 30 bit for bit); limit60() at the owner's 60 degrees: 41666 at gear 2, 83333 at gear 1. Six lanes to
// +-83333 (steps past the clamp), sines to 83000, random far targets, the fold every block and with gaps.
struct LimitAt {int32_t was;explicit LimitAt(int32_t md):was(r14limit::milli()){r14limit::slot().store(md);} ~LimitAt(){r14limit::slot().store(was);}};
void limit60() {
    auto why=[](const r14m0::LiveParams& q){const char* w=r14m0::live_refusal(q);return std::string(w?w:"");};
    require(r14gear::now()==2 && r14limit::milli()==r14limit::kBuild29Milli,"the tests start at gear 2, limit 59.04");
    {
        LimitAt l(60000);
        require(r14m0::live_max_now()==41666 && r14m0::ceiling_now()==41666 && r14m0::counter_now()==41666 && r14m0::default_now()==13888 && r14m0::limit_max()==41666,"gear 2 at 60 degrees");
        require(why(lp6(41666))=="" && why(lp6(41667))=="LIMIT_OVER_CEILING","gear 2 at 60: 41666 / 41667");
        require(r14m0::div_default_now()==2000 && r14m0::div_max_now()==21000,"gear 2 at 60: the divergence bounds are not the limit");
        {
            StepsSix st;st.at_b={{0,{41666,-41666,41666,-41666,41666,-41666}},{1200,{-41666,41666,-41666,41666,-41666,41666}},{2400,{0,0,0,0,0,0}}};
            st.every=20;
            Run r=play6(lp6(41666,500000,3900,7800),st,4000,"gear 2 limit 60 steps");
            for(int a=0;a<N;++a)require(r.hi[a]==41666 && r.lo[a]==-41666 && r.end[a]==0,"gear 2 limit 60: lane "+std::to_string(a));
            wrap_check(r,"gear 2 limit 60 steps",61u);
        }
    }
    {
        GearAt g(1);LimitAt l(60000);
        require(r14m0::live_max_now()==83333 && r14m0::ceiling_now()==83333 && r14m0::counter_now()==83333 && r14m0::default_now()==27776 && r14m0::limit_max()==83333,"gear 1 at 60 degrees");
        require(why(lp6(83333,500000,3900,7800))=="" && why(lp6(83334))=="LIMIT_OVER_CEILING","gear 1 at 60: 83333 / 83334");
        {r14m0::LiveParams q=lp6(83333,500000,3800,3800,0,50,1,63,4000);q.win=83333;require(why(q)=="","gear 1 at 60: win 83333");q.win=83334;require(why(q)!="","gear 1 at 60: win past the limit");}
        {r14m0::Params q;q.rate=500000;q.n=2000;q.cycles=1;q.limit=83333;require(r14m0::refusal(q)==nullptr,"gear 1 at 60: pattern limit 83333");
         q.limit=83334;require(std::string(r14m0::refusal(q))=="LIMIT_OVER_CEILING","gear 1 at 60: pattern limit 83334");}
        {
            StepsSix st;st.at_b={{0,{90000,-90000,90000,-90000,90000,-90000}},{2000,{-90000,90000,-90000,90000,-90000,90000}},
                                 {4000,{83000,-83000,30000,-30000,30001,-29999}},{6000,{-83000,83000,-75000,75000,0,0}},{8000,{0,0,0,0,0,0}}};
            st.every=20;
            Run r=play6(lp6(83333,500000,3900,7800),st,10000,"gear 1 limit 60 steps");
            for(int a=0;a<N;++a)require(r.hi[a]==83333 && r.lo[a]==-83333,"gear 1 limit 60 steps: lane "+std::to_string(a)+" reach "+std::to_string(r.hi[a])+" "+std::to_string(r.lo[a]));
            for(int a=0;a<N;++a)require(r.end[a]==0,"gear 1 limit 60 steps: lane "+std::to_string(a)+" back at 0");
            wrap_check(r,"gear 1 limit 60 steps",63u);
        }
        {
            SineSix w;const double amp[N]={83000,82000,80000,78000,70000,83000},hz[N]={0.25,0.3,0.35,0.22,0.27,0.32};
            for(int a=0;a<N;++a){w.amp[a]=amp[a];w.hz[a]=hz[a];w.ph[a]=a*1.3;}
            Run r=play6(lp6(83333,500000,3900,7800),w,60000,"gear 1 limit 60 sines");
            int32_t far=0;for(int a=0;a<N;++a){far=std::max(far,std::max(r.hi[a],-r.lo[a]));}
            require(far>=78000 && far<=83333,"gear 1 limit 60 sines: the lanes went to "+std::to_string(far));
            wrap_check(r,"gear 1 limit 60 sines",65u);
        }
        for(uint32_t seed:{71u,72u}) {
            rng_state=seed;RandomSix s;s.span=83333;s.every=seed%2?2000:400;
            Run r=play6(lp6(83333,500000,3900,7800),s,60000,"gear 1 limit 60 random "+std::to_string(seed));
            wrap_check(r,"gear 1 limit 60 random "+std::to_string(seed),seed,0);
        }
    }
    {
        LimitAt l(10000);   // 10 degrees: 6944 at gear 2; the 20-degree default comes down to it
        require(r14m0::live_max_now()==6944 && r14m0::default_now()==6944 && why(lp6(6945))=="LIMIT_OVER_CEILING","gear 2 at 10 degrees");
        GearAt g(1);
        require(r14m0::live_max_now()==13888 && r14m0::default_now()==13888,"gear 1 at 10 degrees");
    }
    require(r14m0::live_max_now()==41000 && r14m0::default_now()==13888,"limit 59.04 again: build 29");
}
// Divergence: one lane far from the others. Above div_max every lane holds from the next block.
void divergence() {
    StepsSix st;st.at_b={{0,{0,0,0,0,0,0}},{40,{10000,0,0,0,0,0}}};
    for(int32_t div:{250,1000,2000}) {
        r14m0::LiveParams p=lp6(10500,500000,3800,3800,0,250,0,63,div);
        r14m0::LiveGen6 g;g.start(p,0);
        int64_t P[N]={},t[N]={};int64_t ended=-1;
        for(uint64_t b=0;b<4000;++b) {
            int32_t c[N]={};if(st.at(b,c))g.put6(c,int64_t(b)*500);
            g.step(t,P,int64_t(b)*500);
            if(ended<0 && g.div_end)ended=int64_t(b);
            if(ended>=0 && int64_t(b)>ended)for(int a=0;a<N;++a)require(t[a]==P[a],"divergence: lane "+std::to_string(a)+" moved after the end");
            for(int a=0;a<N;++a)P[a]=t[a];
        }
        require(ended>=0 && g.div_hits==1,"divergence "+std::to_string(div)+": not ended");
        // The spread at the end is |10000 - P0| - 0 > div: lane 0 stood more than div from its goal.
        require(10000-P[0]>div,"divergence: the end came late");
    }
    // Off (0): never ends; equal goals on all lanes never diverge.
    {
        r14m0::LiveParams p=lp6(10500,500000,3800,3800,0,250,0,63,0);
        r14m0::LiveGen6 g;g.start(p,0);int64_t P[N]={},t[N]={};
        for(uint64_t b=0;b<4000;++b){int32_t c[N]={};if(st.at(b,c))g.put6(c,int64_t(b)*500);g.step(t,P,int64_t(b)*500);for(int a=0;a<N;++a)P[a]=t[a];}
        require(!g.div_end && P[0]==10000,"divergence off");
        StepsSix eq;eq.at_b={{40,{8000,8000,8000,8000,8000,8000}}};
        r14m0::LiveGen6 h;h.start(lp6(10500,500000,3800,3800,0,250,0,63,50),0);int64_t Q[N]={};
        for(uint64_t b=0;b<4000;++b){int32_t c[N]={};if(eq.at(b,c))h.put6(c,int64_t(b)*500);h.step(t,Q,int64_t(b)*500);for(int a=0;a<N;++a)Q[a]=t[a];}
        require(!h.div_end && h.div_peak==0 && Q[5]==8000,"equal goals: spread 0");
        {uint32_t sum=0;for(int k=0;k<=N;++k)sum+=h.n500_k[k];require(sum==4000 && h.n500_k[6]>0,"n500_k: every active block once, six lanes at 500k together");}
    }
}

// ---- The model ----------------------------------------------------------------------------
using Model=r14::CommissionModel;
static Model::Inputs good() {Model::Inputs in;in.healthy=in.torque=in.io_ok=in.power_ok=true;in.other_axes_zero=true;in.pulse=true;return in;}
static Model armed6(uint64_t now) {
    Model m;Model::Inputs in=good();in.pulse=false;
    require(m.reference(7,now,in,63),"reference 63");
    require(m.arm(7,now,in),"arm 63");
    m.phase=Model::ARMED;
    return m;
}
void model() {
    uint64_t now=1000000;
    Model::Inputs in=good();
    const r14m0::LiveParams raw6=lp6(10500,500000,3800,3800,0,50,1,63,2000);
    // Start rules.
    {
        Model m=armed6(now);
        r14m0::LiveParams q=raw6;q.axes=1;q.div_max=r14m0::kLiveDivDefault;
        require(!m.stream_live_start(7,m.arm_id,q,now,in),"axes 1 on a reference of 63");
        q=raw6;q.src=0;require(!m.stream_live_start(7,m.arm_id,q,now,in),"COM:LT6 (src 0) on the motors");
        q=raw6;q.div_max=0;require(!m.stream_live_start(7,m.arm_id,q,now,in),"divergence off on the motors");
        q=raw6;q.canary=13;require(!m.stream_live_start(7,m.arm_id,q,now,in),"a canary on the motors");
        Model::Inputs away=in;away.pos6[4]=1;away.span=1;
        require(!m.stream_live_start(7,m.arm_id,raw6,now,away),"LIVE6 away from home");
        away=in;away.tgt6[2]=-3;require(!m.stream_live_start(7,m.arm_id,raw6,now,away),"LIVE6 with a target off home");
        require(m.stream_live_start(7,m.arm_id,raw6,now,in) && m.phase==Model::STREAM && m.stream_axes==63 && std::string(m.reason)=="STREAM_LIVE6","LIVE6 start");
        require(m.stream_feed(7,m.arm_id,1,now) && !m.stream_feed(7,m.arm_id,0,now),"feeds by source");
    }
    // One lane alone with COM:LT6 is allowed on the motors (bench ladder B1), with its reference.
    {
        Model m;Model::Inputs i0=good();i0.pulse=false;
        require(m.reference(7,now,i0,8) && m.arm(7,now,i0),"reference lane 3");m.phase=Model::ARMED;
        require(m.stream_live_start(7,m.arm_id,lp6(5000,100000,3800,3800,0,50,0,8,2000),now,in),"one lane src 0");
    }
    // The end: every counted lane exact, else the lane is named.
    const int32_t z[6]={};
    {
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        const int32_t L[6]={10,-20,30,-40,50,-60};int32_t pin[6]={10,-20,31,-40,0,0};
        bool taken=false;m.stream_stop(7,m.arm_id,now,taken);require(taken,"stop");
        require(m.stream_result6(L,pin,0x0f,true,"LIVE",now)==Model::STOP && std::string(m.reason)=="STREAM_COUNT_MISMATCH_AXIS2" && !m.referenced && m.stream_bad_axis==2,"lane 2 named");
    }
    {
        // An uncounted lane is not judged (its pin is not known): set 3 counts 0,3,4,5.
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        const int32_t L[6]={10,-20,30,-40,50,-60};const int32_t pin[6]={10,999,999,-40,50,-60};
        require(m.stream_result6(L,pin,0x39,true,"LIVE",now)==Model::RESUME && m.stream_stage==Model::S_HOME,"set 3 counted exact: home");
        for(int a=0;a<6;++a)require(m.issued6[a]==L[a] && m.stream_pin6[a]==((0x39>>a)&1?pin[a]:0),"issued6 and books");
    }
    {
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        const int32_t L[6]={0,0,0,0,10501,0};
        require(m.stream_result6(L,L,0x3f,true,"LIVE",now)==Model::STOP && std::string(m.reason)=="STREAM_LIMIT_EXCEEDED_AXIS4","limit of lane 4");
    }
    {
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        require(m.stream_result6(z,z,0x0f,false,"LIVE",now)==Model::STOP && std::string(m.reason)=="STREAM_ENGINE_FAULT","engine fault first (the canary's end)");
    }
    {
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        require(m.stream_result6(z,z,0x0f,true,"LIVE",now)==Model::NONE && m.stream_stage==Model::S_SETTLE,"all zero: settle");
    }
    {
        // A lane outside a one-lane run with a booked count: a fault.
        Model m;Model::Inputs i0=good();i0.pulse=false;
        require(m.reference(7,now,i0,8) && m.arm(7,now,i0),"reference lane 3");m.phase=Model::ARMED;
        require(m.stream_live_start(7,m.arm_id,lp6(5000,100000,3800,3800,0,50,0,8,2000),now,in),"one lane");
        const int32_t L[6]={0,1,0,0,0,0};
        require(m.stream_result6(L,L,0x01,true,"LIVE",now)==Model::STOP && std::string(m.reason)=="STREAM_LANE_OUTSIDE_AXES","lane outside axes");
    }
    // The way home of every axis (STEP6), the bracket per counted lane, the settle per lane.
    {
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        const int32_t L[6]={45,-30,0,61,-1,20};
        bool taken=false;m.stream_stop(7,m.arm_id,now,taken);
        require(m.stream_result6(L,L,0x0f,true,"CONSOLE_STOP",now)==Model::RESUME,"home");
        Model::Inputs h=in;h.pad_axes=0x0e;
        int32_t pos[6];for(int a=0;a<6;++a){pos[a]=L[a];}
        uint64_t t=now;int steps=0;
        for(int k=0;k<200 && m.phase==Model::STREAM;++k) {
            t+=1000;m.stream_feed(7,m.arm_id,1,t);
            for(int a=0;a<6;++a){h.pos6[a]=pos[a];h.tgt6[a]=m.issued6[a];}
            h.position=pos[0];h.target=m.issued6[0];h.pad_count=pos[0];
            int32_t span=0;for(int a=0;a<6;++a){const int32_t v=std::abs(pos[a])>std::abs(m.issued6[a])?std::abs(pos[a]):std::abs(m.issued6[a]);if(v>span)span=v;}
            h.span=span;
            const Model::Action a=m.tick(t,h);
            if(a==Model::STEP6){++steps;for(int i=0;i<6;++i)require(std::abs(m.issued6[i]-pos[i])<=Model::kStreamHomeStep,"a step over 20");}
            for(int i=0;i<6;++i)pos[i]=m.issued6[i];     // engine 0 reaches each target within the tick
        }
        require(m.phase==Model::OFF && std::string(m.reason)=="STREAM_DONE_DISARMED_REFERENCE_KEPT" && m.referenced,"home kept: "+std::string(m.reason));
        require(steps==4,"steps home: "+std::to_string(steps));
    }
    {
        // A counted lane off its bracket on the way home: the lane is named.
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        const int32_t L[6]={0,100,0,0,0,0};
        require(m.stream_result6(L,L,0x0f,true,"CONSOLE_STOP",now)==Model::RESUME,"home");
        Model::Inputs h=in;h.pad_axes=0x0e;h.pos6[1]=100;h.tgt6[1]=100;h.span=100;h.pad_err[1]=65;
        require(m.tick(now+1000,h)==Model::STOP && std::string(m.reason)=="TRACK_PAD_MISMATCH_AXIS1","bracket of lane 1 on the way home");
    }
    {
        // A residual at the settle on lane 3.
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        require(m.stream_result6(z,z,0x0f,true,"CONSOLE_STOP",now)==Model::NONE,"settle");
        Model::Inputs h=in;h.pad_axes=0x0e;h.pad_diff[3]=1;
        Model::Action a=Model::NONE;uint64_t t=now;
        while(a==Model::NONE && t<now+200000){t+=1000;m.stream_feed(7,m.arm_id,1,t);a=m.tick(t,h);}
        require(a==Model::STOP && std::string(m.reason)=="STREAM_HOME_PAD_RESIDUAL_AXIS3","residual of lane 3: "+std::string(m.reason));
    }
    {
        // A counted lane outside a one-lane run must stay exact; axis 0 not driven must stay at 0.
        Model m;Model::Inputs i0=good();i0.pulse=false;
        require(m.reference(7,now,i0,8) && m.arm(7,now,i0),"reference lane 3");m.phase=Model::ARMED;
        require(m.stream_live_start(7,m.arm_id,lp6(5000,100000,3800,3800,0,50,0,8,2000),now,in),"one lane");
        Model::Inputs h=in;h.pad_axes=0x0e;h.pad_diff[1]=1;
        require(m.tick(now+1000,h)==Model::STOP && std::string(m.reason)=="UNMASKED_PAD_COUNT_AXIS1","lane 1 outside the run");
        Model k;require(k.reference(7,now,i0,8) && k.arm(7,now,i0),"ref");k.phase=Model::ARMED;
        require(k.stream_live_start(7,k.arm_id,lp6(5000,100000,3800,3800,0,50,0,8,2000),now,in),"one lane");
        Model::Inputs h0=in;h0.pad_count=1;
        require(k.tick(now+1000,h0)==Model::STOP && std::string(k.reason)=="INPUT_OR_OTHER_AXIS_FAULT","axis 0 not driven moved");
    }
    {
        // Build 41 (was: 250 ms with no feed or KEEP is the ordered end HOST_SILENT): no lease. A six-axis LIVE run
        // with no feed and no KEEP runs on (the pose stage holds) until its own time; then the span limit.
        Model m=armed6(now);require(m.stream_live_start(7,m.arm_id,raw6,now,in),"start");
        require(m.tick(now+200000,in)==Model::NONE,"inside 200 ms");
        // Build 45 (owner A39): no run time limit either. raw6 still says max_s 60: it is not applied; one virtual hour
        // of silence (the pose stage holds) leaves the run in S_RUN.
        for(uint64_t t=260000;t<3600ull*1000000u;t+=250000)
            require(m.tick(now+t,in)==Model::NONE && m.stream_stage==Model::S_RUN,"build 45: silence or time ended a LIVE6 run");
        require(m.tick(now+uint64_t(raw6.max_s)*1000000u+1,in)==Model::NONE && m.stream_stage==Model::S_RUN,"build 45: max_s does not end it");
        Model k=armed6(now);require(k.stream_live_start(7,k.arm_id,raw6,now,in),"start");
        Model::Inputs h=in;h.span=10501;
        require(k.tick(now+1000,h)==Model::STOP && std::string(k.reason)=="STREAM_LIMIT_EXCEEDED","span past the limit");
    }
    // Dry: the mask is the run's axes; an end away is STREAM_DRY_ENDED_AWAY; the dry way in again
    // from there (the caller zeroes every count first) under another pad set.
    {
        Model e;Model::Inputs dry;dry.other_axes_zero=true;dry.dry=true;
        r14m0::LiveParams q=lp6(10500,500000,3800,3800,0,50,0,63,0);q.canary=13;
        require(e.stream_live_dry_start(9,q,now,dry) && e.mask==63 && e.stream_axes==63 && std::string(e.reason)=="STREAM_LIVE6_DRY","dry LIVE6 with a canary and no ceiling");
        const int32_t L[6]={5,0,0,7,0,0};
        bool taken=false;e.stream_stop(9,e.arm_id,now,taken);
        require(e.stream_result6(L,L,0x0f,true,"LIVE",now)==Model::STOP && e.phase==Model::OFF && std::string(e.reason)=="STREAM_DRY_ENDED_AWAY","dry away");
        Model::Inputs left=dry;left.pos6[3]=7;
        require(!e.stream_live_dry_start(10,q,now,left),"dry re-entry with a count standing (the caller must zero it)");
        require(e.stream_live_dry_start(10,q,now,dry),"dry re-entry after the zero");
        require(e.stream_result6(z,z,0x39,true,"LIVE",now)==Model::NONE && e.stream_stage==Model::S_SETTLE,"dry at 0");
        Model::Inputs d2=dry;d2.pad_axes=0x38;
        Model::Action a=Model::NONE;uint64_t t=now;while(a==Model::NONE && t<now+200000){t+=1000;e.stream_feed(10,e.arm_id,0,t);a=e.tick(t,d2);}
        require(std::string(e.reason)=="STREAM_DRY_DONE","dry done: "+std::string(e.reason));
    }
    // The 26c run (axes 1) still takes the 26c path: stream_result, mask 1.
    {
        Model m;Model::Inputs i0=good();i0.pulse=false;
        require(m.reference(7,now,i0,1) && m.arm(7,now,i0),"ref 1");m.phase=Model::ARMED;
        r14m0::LiveParams q=lp6(13888,500000,3800,3800,0,50,0,1,r14m0::kLiveDivDefault);
        require(m.stream_live_start(7,m.arm_id,q,now,in) && m.stream_axes==1 && std::string(m.reason)=="STREAM_LIVE_AXIS0","26c start");
        require(m.stream_result(5,5,true,"LIVE",now)==Model::RESUME && m.issued==5,"26c end");
    }
}
int main() {
    // Build 31: build 29's bounds are the travel limit at 59.04 degrees (r14limit::kBuild29Milli).
    r14limit::slot().store(r14limit::kBuild29Milli);
    try {
        bounds();
        whole_sets();
        stale_all();
        divergence();
        clamp_all();
        wrap_six();
        gear1();
        limit60();    // build 31: the travel limit at 60 degrees, both gears
        wrap_six();   // build 30: and once more after gear 1 and back (gear 2 bit for bit)
        reference();
        twins();
        model();
    } catch(const std::exception& x) {
        std::printf("FAIL: %s\n",x.what());return 1;
    }
    std::printf("r14 stream live6: %lld checks passed\n",checks);
    return 0;
}
