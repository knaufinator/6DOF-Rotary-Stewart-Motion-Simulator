// PC tests of build 25: the LIVE generator of the stream of motor 0 (R14StreamM0Model.h
// LiveGen) and the LIVE part of the commissioning model (R14CommissionModel.h).
//   The generator runs on the renderer the board runs (R14StreamModel.h), closed on the planned
//   count as the firmware closes it; the words go to a model of the twelve pins that counts
//   every STEP rise by the level of DIR and holds the pulse shape and the DIR rules.
// What is tested:
//   - live_refusal: every bound;
//   - per block, for steps, sines, fast reversals, random targets and the clamp: at most
//     vmax/2000 pulses, the count never past the limit, |net pulses in any 40 blocks| <= w20
//     (and in any 200 when w100 is set), m0_target_ok() always true, no pulse of axes 1-5, the
//     pin count equal to the planned count; a target is reached when the rules allow;
//   - stale: from the block after stale_ms without a write, no pulse; a later write is followed;
//   - before the first write and after land(): no pulse;
//   - the rules against a reference written from GAME_MAP.md sim.py plan() (chase), block for
//     block, with the renderer's cut left out (the reference has none);
//   - the model: the start rules of COM:STREAM LIVE, stream_feed by source, the ends.
#include "R14StreamModel.h"
#include "R14StreamM0Model.h"
#include "R14CommissionModel.h"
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
// The renderer cuts a block behind a reversal to room() (234 of 250 with 16 us + 16 us): a block
// the window rule needed in full can then leave the 40-block sum past w20 by that cut.
constexpr int32_t kCutMax=kCap-234;

static uint32_t rng_state=12345u;
static uint32_t rnd(){rng_state=rng_state*1664525u+1013904223u;return rng_state>>8;}

// A source of targets: called before every block with the block index and the time; returns
// true and the target when it writes the mailbox in this block.
struct Source {virtual bool at(uint64_t b,int64_t now_us,int32_t& target)=0;virtual ~Source(){}};

struct Result {uint64_t blocks=0,pulses=0;int64_t end=0;int32_t hi=0,lo=0;int32_t most=0;int32_t w40_max=0,w200_max=0;std::vector<int32_t> s;};

// The firmware's loop for one LIVE run: the generator under the "lock", plan(), render, pins.
static Result play(const r14m0::LiveParams& p,Source& src,uint64_t blocks,const std::string& tag,uint64_t land_at=0,bool keep_s=false) {
    require(r14m0::live_bounds(p),tag+": bounds");
    Renderer<N> ren;ren.reset(rest_word());
    Chain<N> chain;
    for(int a=0;a<N;++a)chain.planned[a]=0;
    Pins pins(rest_word());
    r14m0::LiveGen gen(p,0);
    std::vector<uint16_t> block(kBlockWords);
    int64_t target[N]={};
    Result r;
    std::vector<int32_t> hist;
    const int32_t vb=p.vmax/r14m0::kBlockRate;
    for(uint64_t b=0;b<blocks;++b) {
        const int64_t now=int64_t(b)*500;
        int32_t t=0;
        if(src.at(b,now,t))gen.put(t,now);
        if(land_at && b==land_at)gen.land();
        gen.step(target,chain.planned[0],now);
        require(r14m0::m0_target_ok(target,p.limit),tag+": a target outside the limit or on another axis");
        for(int a=1;a<N;++a)require(target[a]==0,tag+": a target of axes 1-5");
        int32_t n[N];uint16_t pos[N],neg[N];
        plan<N>(target,chain,ren,n);
        require(r14m0::m0_ticket_ok(n),tag+": a block with a pulse of axes 1-5");
        const int32_t m=n[0]<0?-n[0]:n[0];
        require(m<=vb,tag+": more pulses in a block than vmax allows");
        if(m>r.most)r.most=m;
        ren.render(block.data(),n,pos,neg);
        for(int a=0;a<N;++a)chain.planned[a]+=n[a];
        require(chain.planned[0]<=p.limit && chain.planned[0]>=-p.limit,tag+": the count past the limit");
        pins.feed(block.data(),kBlockWords);
        hist.push_back(n[0]);
        if(keep_s)r.s.push_back(n[0]);
        r.pulses+=uint64_t(m);
        // The windows on what was planned.
        {
            int32_t w=0;const size_t k=hist.size();
            for(size_t i=k>40?k-40:0;i<k;++i)w+=hist[i];
            if(std::abs(w)>r.w40_max)r.w40_max=std::abs(w);
            if(p.w100) {
                int32_t w2=0;for(size_t i=k>200?k-200:0;i<k;++i)w2+=hist[i];
                if(std::abs(w2)>r.w200_max)r.w200_max=std::abs(w2);
            }
        }
        if(chain.planned[0]>r.hi)r.hi=int32_t(chain.planned[0]);
        if(chain.planned[0]<r.lo)r.lo=int32_t(chain.planned[0]);
        ++r.blocks;
    }
    for(int k=0;k<2;++k){int32_t n[N]={};uint16_t pos[N],neg[N];ren.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);}
    require(pins.count[0]==chain.planned[0],tag+": pin count is not the planned count");
    for(int a=1;a<N;++a)require(pins.rises[a]==0 && pins.dir_changes[a]==0,tag+": a pin of axes 1-5 moved");
    r.end=pins.count[0];
    return r;
}

struct Steps:Source {
    std::vector<std::pair<uint64_t,int32_t>> at_b;   // from block, target
    uint64_t every=20;                                // a write every 10 ms
    bool at(uint64_t b,int64_t,int32_t& t) override {
        if(b%every)return false;
        t=0;for(auto& x:at_b)if(b>=x.first)t=x.second;
        return true;
    }
};
struct Sine:Source {
    double amp,hz;uint64_t every=20;uint64_t stop_after=~0ull;
    bool at(uint64_t b,int64_t,int32_t& t) override {
        if(b%every || b>=stop_after)return false;
        t=int32_t(std::lround(amp*std::sin(2*3.14159265358979*hz*double(b)*0.0005)));return true;
    }
};
struct Random:Source {
    int32_t span;uint64_t every;
    bool at(uint64_t b,int64_t,int32_t& t) override {
        if(every>1 && b%every)return false;
        t=int32_t(rnd()%uint32_t(2*span+1))-span;return true;
    }
};

static r14m0::LiveParams lp(int32_t limit=13888,int32_t vmax=500000,int32_t w20=3800,int32_t acc=3800,int32_t w100=0,int32_t stale=50,int32_t src=0) {
    r14m0::LiveParams p;p.limit=limit;p.vmax=vmax;p.w20=w20;p.acc=acc;p.w100=w100;p.stale_ms=stale;p.max_s=60;p.src=src;return p;
}

void bounds() {
    require(r14m0::live_bounds(lp()),"default");
    struct B{r14m0::LiveParams p;const char* why;};
    auto with=[](void(*f)(r14m0::LiveParams&)){r14m0::LiveParams p=lp();f(p);return p;};
    const B bad[]={
        {with([](r14m0::LiveParams& p){p.limit=0;}),"LIMIT_OVER_CEILING"},
        {with([](r14m0::LiveParams& p){p.limit=41001;}),"LIMIT_OVER_CEILING"},   // build 29: kLiveLimitMax 41000
        {with([](r14m0::LiveParams& p){p.limit=41666;}),"LIMIT_OVER_CEILING"},
        {with([](r14m0::LiveParams& p){p.win=100;}),"WIN"},                        // build 29: win is not for axis 0 alone
        {with([](r14m0::LiveParams& p){p.win=-1;}),"WIN"},
        {with([](r14m0::LiveParams& p){p.vmax=0;}),"RATE"},
        {with([](r14m0::LiveParams& p){p.vmax=502000;}),"RATE"},
        {with([](r14m0::LiveParams& p){p.vmax=3000;}),"RATE"},
        {with([](r14m0::LiveParams& p){p.w20=0;}),"W20"},
        {with([](r14m0::LiveParams& p){p.w20=3901;}),"W20"},
        {with([](r14m0::LiveParams& p){p.acc=0;}),"ACC"},
        {with([](r14m0::LiveParams& p){p.acc=7801;}),"ACC"},
        {with([](r14m0::LiveParams& p){p.w100=-1;}),"W100"},
        {with([](r14m0::LiveParams& p){p.w100=3901;}),"W100"},
        {with([](r14m0::LiveParams& p){p.stale_ms=9;}),"STALE"},
        {with([](r14m0::LiveParams& p){p.stale_ms=251;}),"STALE"},
        {with([](r14m0::LiveParams& p){p.max_s=-1;}),"MAX_S"},   // build 45: only a negative max_s is refused
        {with([](r14m0::LiveParams& p){p.src=2;}),"SRC"},
    };
    for(const B& b:bad){const char* w=r14m0::live_refusal(b.p);require(w && std::string(w)==b.why,std::string("refusal ")+b.why);}
    r14m0::LiveParams ok=lp(29000,2000,1,1,3900,250,1);ok.max_s=240;require(r14m0::live_bounds(ok),"the edges allowed");
    // Build 45 (owner A39): 0 = no limit (the build-45 host), and any positive value (an old host) is accepted.
    for(int32_t s:{0,1,240,241,3600,86400,2147483647}){r14m0::LiveParams x=ok;x.max_s=s;require(r14m0::live_bounds(x),"build 45: max_s "+std::to_string(s)+" accepted");}
    require(r14m0::LiveParams().max_s==0,"build 45: the default max_s is 0 (no limit)");
}

void steps() {
    for(int32_t vmax:{100000,250000,500000})
    for(int32_t w20:{1000,3800}) {
        const std::string tag="steps vmax="+std::to_string(vmax)+" w20="+std::to_string(w20);
        Steps s;s.at_b={{0,0},{40,3000},{1000,-3000},{2000,13888},{4000,-29000},{7000,0}};
        r14m0::LiveParams p=lp(13888,vmax,w20);
        Result r=play(p,s,9000,tag);
        require(r.end==0,tag+": does not come back to 0");
        require(r.hi==13888 && r.lo==-13888,tag+": clamp reach "+std::to_string(r.hi)+" "+std::to_string(r.lo));
        require(r.w40_max<=w20+kCutMax,tag+": window "+std::to_string(r.w40_max));
        if(vmax==500000 && w20==3800)require(r.most==250,tag+": never at 500k");
    }
}
void sines() {
    for(double hz:{0.5,2.0,5.0,12.0})
    for(double amp:{500.0,3000.0,12000.0}) {
        const std::string tag="sine hz="+std::to_string(hz)+" amp="+std::to_string(amp);
        Sine s;s.amp=amp;s.hz=hz;s.stop_after=2*2000*4;   // 4 s, then no more writes
        r14m0::LiveParams p=lp(13888,500000,3800,3800,0,50);
        Result r=play(p,s,2000*5,tag);
        require(r.w40_max<=3800+kCutMax,tag+": window "+std::to_string(r.w40_max));
        require(r.hi<=int32_t(amp)+3800 && r.lo>=-int32_t(amp)-3800,tag+": far past the asked amplitude");
    }
}
// Stale: the target stays and the writes stop; from the block after stale_ms no pulse.
void stale() {
    for(int32_t stale_ms:{10,50,250}) {
        const std::string tag="stale "+std::to_string(stale_ms);
        // A far target written once, at block 0; nothing after it.
        struct Once:Source{bool at(uint64_t b,int64_t,int32_t& t) override{if(b)return false;t=-13000;return true;}} once;
        r14m0::LiveParams p=lp(13888,500000,3800,3800,0,stale_ms);
        Result r=play(p,once,4000,tag,0,true);
        const uint64_t last_ok=uint64_t(stale_ms)*2u;   // blocks at 500 us: the block at stale_ms is still fresh
        for(uint64_t b=last_ok+1;b<r.s.size();++b)require(r.s[b]==0,tag+": a pulse after the stale time at block "+std::to_string(b));
        const int64_t reachable=-int64_t(3800)*int64_t(last_ok/40+1);
        require(r.end<0 && r.end>=reachable-250 && r.end>=-13000,tag+": the stale run stood at "+std::to_string(r.end));
    }
    // Writes stop for 300 ms in a sine, then come back: held, then followed.
    Sine s;s.amp=8000;s.hz=1.0;
    struct Gap:Source{Sine* in;bool at(uint64_t b,int64_t now,int32_t& t) override{if(b>=2000 && b<2600)return false;return in->at(b,now,t);}} g;g.in=&s;
    r14m0::LiveParams p=lp(13888,500000,3800,3800,0,50);
    Result r=play(p,g,6000,"stale gap",0,true);
    for(uint64_t b=2000+100+1;b<2600;++b)require(r.s[b]==0,"stale gap: a pulse at block "+std::to_string(b));
    int64_t moved=0;for(uint64_t b=2600;b<3000;++b)moved+=std::abs(r.s[b]);
    require(moved>0,"stale gap: not followed after the gap");
    // No write at all: nothing moves.
    struct None:Source{bool at(uint64_t,int64_t,int32_t&) override{return false;}} none;
    Result z=play(lp(),none,1000,"no write");
    require(z.pulses==0 && z.end==0,"no write: moved");
}
void land() {
    Steps s;s.at_b={{0,13000}};
    Result r=play(lp(),s,3000,"land",30,true);
    for(uint64_t b=31;b<r.s.size();++b)require(r.s[b]==0,"land: a pulse after land()");
    require(r.end>0 && r.end<=250*30,"land: stood at "+std::to_string(r.end));
}
void fuzz() {
    for(uint32_t seed:{1u,2u,3u,4u,5u,6u}) {
        rng_state=seed*7919u;
        Random s;s.span=20000;s.every=seed%3==0?1:seed%3==1?20:7;
        r14m0::LiveParams p=lp(seed%2?13888:29000,seed%4<2?500000:250000,seed%3?3800:900,seed%5?3800:200,seed%2?0:1900,50);
        const std::string tag="fuzz seed="+std::to_string(seed);
        Result r=play(p,s,200000,tag);
        require(r.w40_max<=p.w20+250 && (p.w100==0 || r.w200_max<=p.w100+250),tag+": window "+std::to_string(r.w40_max)+" "+std::to_string(r.w200_max));
    }
}
// The rules against a reference of GAME_MAP.md sim.py plan(shape='chase') for a target per
// block, with no renderer (P is what the generator planned). Exact integers both sides.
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
        const int32_t vb=250,wenv=3800,xenv=13888,acc=3800;
        r14m0::LiveParams p=lp(xenv,500000,wenv,acc,seed==13u?3800:0,250);
        r14m0::LiveGen gen(p,0);
        std::vector<int32_t> s_ref;std::vector<double> mref;
        int64_t P=0,Pr=0;int32_t win=0,win2=0;double mprev=0;int dir=0;
        int32_t tgt=0;uint64_t mism=0;uint64_t nb=60000;
        for(uint64_t b=0;b<nb;++b) {
            if(b%20==0)tgt=int32_t(rnd()%30001u)-15000;
            const int64_t now=int64_t(b)*500;
            gen.put(tgt,now);
            int64_t t[N]={};gen.step(t,P,now);
            const int32_t st=int32_t(t[0]-P);P=t[0];
            // sim.py plan(): rate cap, accel interval (soft), hard window/clamp.
            const int32_t old=b>=40?s_ref[b-40]:0;
            if(b>=40)win-=old;
            if(p.w100 && b>=200)win2-=s_ref[b-200];
            const int32_t T=tgt>xenv?xenv:tgt<-xenv?-xenv:tgt;
            const int64_t e=int64_t(T)-Pr;
            int64_t r=e>vb?vb:e<-vb?-vb:e;
            const double mr=b>=20?mref[b-20]:0.0,dm=double(acc)/40.0;
            const double alo=(mr-dm-mprev)*40+old,ahi=(mr+dm-mprev)*40+old;
            const int64_t alo_i=int64_t(std::ceil(alo-1e-9)),ahi_i=int64_t(std::floor(ahi+1e-9));
            if(r<alo_i)r=alo_i;
            if(r>ahi_i)r=ahi_i;
            int64_t hlo=-vb,hhi=vb;
            if(-wenv-win>hlo)hlo=-wenv-win;
            if(wenv-win<hhi)hhi=wenv-win;
            {int64_t l,h;ref_look(wenv,win-(b>=39?s_ref[b-39]:0),vb,dir,l,h);if(l>hlo)hlo=l;if(h<hhi)hhi=h;}   // build 33b
            if(r<hlo)r=hlo;
            if(r>hhi)r=hhi;
            if(p.w100){int64_t dlo=-p.w100-win2,dhi=p.w100-win2;
                {int64_t l,h;ref_look(p.w100,win2-(b>=199?s_ref[b-199]:0),vb,dir,l,h);if(l>dlo)dlo=l;if(h<dhi)dhi=h;}   // build 33b
                if(r<dlo)r=dlo;if(r>dhi)r=dhi;if(r<-vb)r=-vb;if(r>vb)r=vb;}
            if(r< -xenv-Pr)r=-xenv-Pr;
            if(r>xenv-Pr)r=xenv-Pr;
            s_ref.push_back(int32_t(r));Pr+=r;win+=int32_t(r);win2+=int32_t(r);if(r)dir=r>0?1:-1;
            mprev=mprev+double(int32_t(r)-old)/40.0;mref.push_back(mprev);
            if(st!=int32_t(r))++mism;
        }
        require(mism==0,"reference seed "+std::to_string(seed)+": "+std::to_string(mism)+" blocks differ");
        require(P==Pr,"reference: end");
    }
}
void model() {
    using Model=r14::CommissionModel;
    uint64_t now=1000000;
    Model m;Model::Inputs in;in.healthy=in.torque=in.io_ok=in.power_ok=true;in.other_axes_zero=true;
    require(m.reference(7,now,in,1),"reference");
    require(m.arm(7,now,in),"arm");
    m.phase=Model::ARMED;
    const Model::Inputs in0=in;
    in.pulse=true;
    const r14m0::LiveParams p=lp(13888,500000,3800,3800,0,50,0);
    r14m0::LiveParams bad=p;bad.w20=4000;
    require(!m.stream_live_start(7,m.arm_id,bad,now,in),"LIVE out of bounds");
    require(!m.stream_live_start(8,m.arm_id,p,now,in),"LIVE with another token");
    Model::Inputs away=in;away.position=1;
    require(!m.stream_live_start(7,m.arm_id,p,now,away),"LIVE away from home");
    require(m.stream_live_start(7,m.arm_id,p,now,in) && m.phase==Model::STREAM && m.stream_live && m.stream_p.limit==13888,"LIVE start");
    require(!m.stream_feed(7,m.arm_id,1,now),"COM:RAW into a src 0 run");
    require(m.stream_feed(7,m.arm_id,0,now+100000) && m.live_feeds==1,"COM:LT taken");
    require(!m.stream_feed(7,m.arm_id+1,0,now),"COM:LT with another arm");
    // Build 41 (was: 250 ms without a feed or KEEP is the ordered end HOST_SILENT): no lease. Build 45 (owner A39): no
    // run time limit either: one virtual hour of silence is nothing, a feed after it is still taken, the run stays S_RUN.
    const uint64_t hour=3600ull*1000000u;
    for(uint64_t t=300000;t<hour;t+=250000)
        require(m.tick(now+t,in)==Model::NONE && m.stream_stage==Model::S_RUN,"build 45: silence or time ended a LIVE run");
    require(m.stream_feed(7,m.arm_id,0,now+hour) && m.live_feeds==2,"a feed after an hour of silence");
    require(m.tick(now+hour+1,in)==Model::NONE && m.stream_stage==Model::S_RUN,"build 45: still running after an hour");
    bool taken_m=false;
    require(m.stream_stop(7,m.arm_id,now+hour+2,taken_m,"STOP")==Model::STREAM_HALT && taken_m && m.stream_stage==Model::S_END,"build 45: an ordered end still ends it");
    require(!m.stream_feed(7,m.arm_id,0,now+hour+2000),"a feed after the end");
    // The time of the run: an old host's max_s (2 s here, at most 240 before) is accepted and NOT applied (build 45).
    Model k;require(k.reference(7,now,in0,1) && k.arm(7,now,in0),"ref 2");k.phase=Model::ARMED;
    r14m0::LiveParams q=p;q.max_s=2;
    require(k.stream_live_start(7,k.arm_id,q,now,in),"LIVE 2");
    uint64_t t=now;Model::Action a=Model::NONE;
    while(a==Model::NONE && t<now+600000000ull){t+=100000;k.stream_feed(7,k.arm_id,0,t);a=k.tick(t,in);}
    require(a==Model::NONE && k.stream_stage==Model::S_RUN && k.live_feeds>5999,"build 45: max_s 2 did not end a fed run in 600 s");
    // A named ordered end.
    Model c;require(c.reference(7,now,in0,1) && c.arm(7,now,in0),"ref 3");c.phase=Model::ARMED;
    require(c.stream_live_start(7,c.arm_id,p,now,in),"LIVE 3");
    bool taken=false;
    require(c.stream_stop(7,c.arm_id,now,taken,"CUE_CLIP")==Model::STREAM_HALT && taken && std::string(c.stream_end)=="CUE_CLIP","CUE_CLIP end");
    // A pattern run is not LIVE and takes no feed.
    Model d;require(d.reference(7,now,in0,1) && d.arm(7,now,in0),"ref 4");d.phase=Model::ARMED;
    r14m0::Params pp;pp.rate=100000;pp.n=2000;pp.cycles=1;
    require(d.stream(7,d.arm_id,pp,now,in) && !d.stream_live,"pattern");
    require(!d.stream_feed(7,d.arm_id,0,now),"a feed into a pattern");
    // Dry.
    Model e;Model::Inputs dry;dry.other_axes_zero=true;dry.dry=true;
    require(e.stream_live_dry_start(9,p,now,dry) && e.stream_dry && e.stream_live,"dry LIVE");
    require(e.stream_feed(9,e.arm_id,0,now),"dry feed");
}
int main() {
    // Build 31: build 29's bounds are the travel limit at 59.04 degrees (r14limit::kBuild29Milli).
    r14limit::slot().store(r14limit::kBuild29Milli);
    try {
        bounds();
        steps();
        sines();
        stale();
        land();
        reference();
        fuzz();
        model();
    } catch(const std::exception& x) {
        std::printf("FAIL: %s\n",x.what());return 1;
    }
    std::printf("r14 stream m0 live: %lld checks passed\n",checks);
    return 0;
}
