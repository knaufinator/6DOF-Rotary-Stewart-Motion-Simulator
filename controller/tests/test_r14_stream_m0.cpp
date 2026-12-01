// PC tests of build 21: the stream engine on motor 0 alone (R14StreamM0Model.h) and its
// phase of the commissioning model (R14CommissionModel.h, STREAM).
//   The pattern generator runs on the renderer the board runs (R14StreamModel.h), closed on
//   the planned count as the firmware closes it; the words go to a model of the twelve pins
//   that counts every STEP rise by the level of DIR and holds the pulse shape and the DIR
//   setup and hold rules (as test_r14_stream_engine.cpp).
// What is tested: the bounds (every refusal); for every rate and N the pulses on the pin
// are exactly cycles*2*N, the pattern ends at its start, never passes N (or N/2 centred),
// no block holds a pulse of axes 1-5 and no pin of axes 1-5 ever moves; the ramped
// variant; an ordered end in the middle; the model's stages, stops and refusals.
// Build 24: the legs back at another rate (rate_back) and the hold at the end of every leg
// (hold_ms): their refusals and the bound in time; no block of a leg above the rate of that
// leg; every hold is at least its blocks long, not one pulse in it and the pin at the end of
// the leg; an ordered end inside a hold and inside a slow leg; and the generator of build 23
// (copied below) against the generator of build 24 for every pattern build 23 could play:
// the same target, block for block.
#include "R14StreamModel.h"
#include "R14StreamM0Model.h"
#include "R14CommissionModel.h"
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
    int last_high[N]={};
    int64_t hi0=0,lo0=0;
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
                    if(a==0){if(count[0]>hi0)hi0=count[0];if(count[0]<lo0)lo0=count[0];}
                } else {
                    const int64_t high=t-rise_t[a];
                    if(high<2 || high>4)fail("a high that is not 1.0, 1.5 or 2.0 us",a,high);
                    last_high[a]=int(high);fall_t[a]=t;
                }
            }
            prev=v;
        }
    }
};
static uint16_t rest_word(){Renderer<N> r;for(int a=0;a<N;++a)r.lane[a].sign=1;return r.dir_word();}

struct Run {uint64_t blocks=0,turn_blocks=0,holds=0,zero=0;int64_t end=0;int32_t most=0;};
// stop_at: an ordered end (land) after that many blocks; 0: none.
static Run play(const r14m0::Params& p,uint64_t stop_at=0) {
    const std::string tag="R="+std::to_string(p.rate)+" N="+std::to_string(p.n)+" cycles="+std::to_string(p.cycles)+
        " centred="+std::to_string(p.centred)+" ramp="+std::to_string(p.ramp)+
        " back="+std::to_string(p.rate_back)+" hold="+std::to_string(p.hold_ms)+": ";
    require(r14m0::bounds(p),tag+"bounds");
    Renderer<N> ren;ren.reset(rest_word());
    Chain<N> chain;
    for(int a=0;a<N;++a)chain.planned[a]=0;
    Pins pins(rest_word());
    r14m0::Gen gen(p);
    std::vector<uint16_t> block(kBlockWords);
    int64_t target[N]={};
    Run r;
    const int32_t q=p.rate/r14m0::kBlockRate,qb=r14m0::back_rate(p)/r14m0::kBlockRate;
    const uint64_t hold=uint64_t(p.hold_ms)*2u;
    uint64_t held=0;          // blocks without a pulse at the end of the leg in hand
    const uint64_t most_blocks=r14m0::budget_us(p)/kBlockUs;
    int32_t last=0;uint32_t leg=0;
    for(;;) {
        if(stop_at && r.blocks==stop_at)gen.land();
        const uint32_t leg_before=gen.leg;const bool done_before=gen.done;
        const int64_t before=chain.planned[0];
        gen.step(target,chain.planned[0]);
        // The hold: the generator leaves the end of a leg only after its blocks without a pulse.
        if(!gen.quit && !done_before) {
            if(gen.leg!=leg_before || gen.done){require(held>=hold,tag+"a hold shorter than asked for");++r.holds;held=0;}
            if(before==gen.goal(gen.leg) && target[0]==before && !gen.done)++held;
        }
        require(r14m0::m0_target_ok(target,p.limit),tag+"a target outside the limit or on another axis");
        int32_t n[N];uint16_t pos[N],neg[N];
        plan<N>(target,chain,ren,n);
        require(r14m0::m0_ticket_ok(n),tag+"a block with a pulse of axes 1-5");
        const int32_t m=n[0]<0?-n[0]:n[0];
        require(m<=((gen.leg&1u)?qb:q),tag+"more pulses in a block than the rate of its leg");
        if(target[0]==before)require(m==0,tag+"a pulse in a block without a target");
        if(p.ramp && gen.leg==leg)require(m<=last+p.ramp,tag+"the rate rose faster than the ramp");
        leg=gen.leg;last=m;
        if(m>r.most)r.most=m;
        ren.render(block.data(),n,pos,neg);
        for(int a=0;a<N;++a)chain.planned[a]+=n[a];
        const uint64_t rises=pins.rises[0];
        pins.feed(block.data(),kBlockWords);
        if(m==0){require(pins.rises[0]==rises,tag+"a pulse on the pin in a block without one");++r.zero;}
        ++r.blocks;
        if((gen.done || gen.quit) && n[0]==0)break;
        require(r.blocks<=most_blocks,tag+"longer than its time budget");
    }
    // Two blocks of rest: nothing more may come.
    for(int k=0;k<2;++k){int32_t n[N]={};uint16_t pos[N],neg[N];ren.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);}
    r.end=pins.count[0];
    require(pins.count[0]==chain.planned[0],tag+"pin count is not the planned count");
    for(int a=1;a<N;++a)require(pins.rises[a]==0 && pins.dir_changes[a]==0,tag+"a pin of axes 1-5 moved");
    const int64_t reach=r14m0::excursion(p);
    require(pins.hi0<=reach && pins.lo0>=-reach,tag+"further than its excursion");
    if(!stop_at) {
        require(gen.done,tag+"not done");
        require(pins.count[0]==0,tag+"does not end at its start");
        require(pins.rises[0]==r14m0::total_pulses(p),tag+"pulses on the pin are not cycles*2*N");
        require(gen.cycles_done()==p.cycles,tag+"cycles");
        if(p.centred)require(pins.hi0==reach && pins.lo0==-reach,tag+"centred reach");
        else require((p.n>0?pins.hi0:-pins.lo0)==reach && (p.n>0?pins.lo0:pins.hi0)==0,tag+"reach");
        if(!p.ramp && reach>=q && reach>=qb)require(r.most==(q>qb?q:qb),tag+"never at its rate");
        // Every leg ends in its hold (the last one at home too); the blocks without a pulse are
        // the holds and no more than two a turn besides.
        require(r.holds==gen.legs,tag+"ends of legs");
        if(hold)require(r.zero>=hold*gen.legs && r.zero<=hold*gen.legs+2u*gen.legs+2u,tag+"blocks without a pulse: "+std::to_string(r.zero));
        if(r14m0::extended(p))require(r.blocks*kBlockUs<=r14m0::long_us(p)+1000u,tag+"longer than long_us says");
    }
    return r;
}
static void bounds() {
    r14m0::Params p;p.rate=500000;p.n=2000;p.cycles=10;
    require(r14m0::bounds(p),"the start values");
    require(p.limit==13888,"the default limit is 20 degrees");
    auto no=[&](r14m0::Params q,const char* why){const char* r=r14m0::refusal(q);require(r && !std::strcmp(r,why),std::string("refusal ")+why+" got "+(r?r:"none"));};
    r14m0::Params q=p;q.rate=502000;no(q,"RATE");
    q=p;q.rate=500001;no(q,"RATE");
    q=p;q.rate=250500;no(q,"RATE");
    q=p;q.rate=0;no(q,"RATE");
    q=p;q.n=13889;no(q,"N_OVER_LIMIT");
    q=p;q.n=-13889;no(q,"N_OVER_LIMIT");
    q=p;q.n=13888;require(r14m0::bounds(q),"N at the default limit");
    q=p;q.n=199;no(q,"N_TOO_SMALL");
    q=p;q.n=200;require(r14m0::bounds(q),"the smallest N");
    // Build 29 (as 27): the ceiling is 41000 (59.04 degrees); the pin counters count past 30000.
    q=p;q.limit=41001;no(q,"LIMIT_OVER_CEILING");
    q=p;q.limit=41666;no(q,"LIMIT_OVER_CEILING");
    q=p;q.limit=34722;q.n=34722;require(r14m0::bounds(q),"over the old pin counter bound");
    q=p;q.limit=29001;q.n=29001;require(r14m0::bounds(q),"over 29000");
    q=p;q.limit=41000;q.n=41000;require(r14m0::bounds(q),"the largest N");
    q=p;q.limit=41000;q.n=-41000;require(r14m0::bounds(q),"the largest N down");
    q=p;q.limit=41000;q.n=41001;no(q,"N_OVER_LIMIT");
    q=p;q.limit=29000;q.n=29001;no(q,"N_OVER_LIMIT");
    q=p;q.centred=true;q.n=2001;no(q,"N_ODD_CENTRED");
    q=p;q.centred=true;q.n=27776;require(r14m0::bounds(q),"centred: N/2 at the limit");
    q=p;q.centred=true;q.n=27778;no(q,"N_OVER_LIMIT");
    q=p;q.cycles=0;no(q,"CYCLES");
    q=p;q.ramp=251;no(q,"RAMP");
    q=p;q.ramp=-1;no(q,"RAMP");
    // Build 24.
    require(!r14m0::extended(p),"a pattern of build 23 is extended");
    q=p;q.rate_back=500000;require(r14m0::bounds(q) && !r14m0::extended(q),"rate_back as rate");
    q=p;q.rate_back=100000;require(r14m0::bounds(q) && r14m0::extended(q),"rate_back");
    q=p;q.rate_back=2000;q.cycles=1;require(r14m0::bounds(q),"the smallest rate_back");
    q=p;q.rate_back=1000;no(q,"RATE_BACK");
    q=p;q.rate_back=502000;no(q,"RATE_BACK");
    q=p;q.rate_back=100500;no(q,"RATE_BACK");
    q=p;q.rate_back=-2000;no(q,"RATE_BACK");
    q=p;q.hold_ms=5000;q.cycles=5;require(r14m0::bounds(q) && r14m0::extended(q),"the longest hold");
    q=p;q.hold_ms=5001;q.cycles=1;no(q,"HOLD");
    q=p;q.hold_ms=-1;no(q,"HOLD");
    q=p;q.hold_ms=1000000;q.cycles=1;no(q,"HOLD");
    q=p;q.hold_ms=1;q.centred=true;no(q,"CENTRED_WITH_BACK_OR_HOLD");
    q=p;q.rate_back=100000;q.centred=true;no(q,"CENTRED_WITH_BACK_OR_HOLD");
    q=p;q.hold_ms=1;q.ramp=8;no(q,"RAMP_WITH_BACK_OR_HOLD");
    q=p;q.rate_back=100000;q.ramp=8;no(q,"RAMP_WITH_BACK_OR_HOLD");
    q=p;q.rate_back=500000;q.centred=true;q.ramp=8;require(r14m0::bounds(q),"rate_back as rate with centred and ramp");
    // 60 s: 5 s holds, 2 a cycle, 5 cycles are 50.05 s; 6 are over.
    q=p;q.hold_ms=5000;q.cycles=6;no(q,"TOO_LONG");
    q=p;q.hold_ms=1000;q.cycles=29;require(r14m0::bounds(q),"29 cycles of 1 s holds");
    q=p;q.hold_ms=1000;q.cycles=30;no(q,"TOO_LONG");
    // 500k out, 100k back, N 2000: 4 + 20 + 2 ms a cycle.
    q=p;q.rate_back=100000;q.cycles=2307;require(r14m0::bounds(q) && r14m0::long_us(q)==2307u*26000u,"2307 cycles of 26 ms");
    q=p;q.rate_back=100000;q.cycles=2308;no(q,"TOO_LONG");
    q=p;q.rate_back=100000;q.cycles=20000000;no(q,"TOO_LONG");
    q=p;q.rate=2000;q.rate_back=4000;q.n=29000;q.limit=29000;q.cycles=3;no(q,"TOO_LONG");
    // The time the firmware gives it: the play time, an eighth, 2 s. Never over 69.5 s.
    q=p;q.rate_back=100000;q.cycles=2307;require(r14m0::budget_us(q)==59982000u+59982000u/8u+2000000u && r14m0::budget_us(q)<69500000u,"budget of the longest");
    q=p;q.hold_ms=1000;q.cycles=5;require(r14m0::long_us(q)==5u*(4000u+4000u+2000000u+2000u) && r14m0::budget_us(q)>r14m0::long_us(q),"budget of a plateau");
    // A pattern of build 23 keeps the budget of build 23.
    q=p;q.rate_back=500000;require(r14m0::budget_us(q)==r14m0::budget_us(p) && r14m0::budget_us(p)==uint64_t(40000u*2u+22000u+10000u+2000000u),"budget of build 23");
    require(r14m0::limit_max()==41000,"the effective ceiling");
    require(r14m0::kPinCountLimit==30000 && r14m0::kAxis0CountLimit==30000 && r14m0::kCounterSafe==r14m0::kLimitCeiling,"the pin counters");
    require(r14m0::kLiveLimitMax==41000,"the LIVE bound of build 29");
    q=p;q.rate=10000;q.n=40972;q.limit=41000;q.cycles=1;q.hold_ms=2000;require(r14m0::bounds(q),"the swing to 59 degrees");
    q.n=-40972;require(r14m0::bounds(q),"the swing to -59 degrees");
    require(r14m0::kLimitCeiling<41666,"the ceiling is inside 60 degrees");
    int32_t bad[N]={0,0,1,0,0,0};require(!r14m0::m0_ticket_ok(bad),"a block with a pulse of axis 2 passes");
    int64_t t[N]={0,0,0,0,0,-1};require(!r14m0::m0_target_ok(t,100),"a target of axis 5 passes");
    int64_t u[N]={101,0,0,0,0,0};require(!r14m0::m0_target_ok(u,100),"a target over the limit passes");
}
static void patterns() {
    const int32_t rates[]={2000,100000,250000,400000,500000};
    const int32_t ns[]={200,2000,-2000,13888,29000};
    for(int32_t rate:rates) for(int32_t n:ns) for(int centred=0;centred<2;++centred) for(int32_t ramp:{0,1,8,64,250}) {
        r14m0::Params p;p.rate=rate;p.n=n;p.centred=centred!=0;p.ramp=ramp;p.limit=n==29000?29000:13888;
        p.cycles=(n==29000 || rate<100000)?2:(n==200?40:5);
        if(rate==2000 && (n>2000 || n < -2000))continue;      // minutes of model time
        const Run r=play(p);
        if(rate==500000 && !ramp && n==2000 && !centred)
            std::printf("500k N=2000 x%u: %llu blocks (%llu us)\n",p.cycles,(unsigned long long)r.blocks,(unsigned long long)(r.blocks*kBlockUs));
    }
    // An ordered end in the middle of a leg: the count stands where the feed ended.
    for(uint64_t at:{1u,7u,33u,34u,35u,60u}) {
        r14m0::Params p;p.rate=500000;p.n=8000;p.cycles=4;
        const Run r=play(p,at);
        require(r.end!=0 || at>=128,"an ordered end left the count at the start");
    }
}
// The generator of build 23, as it was (git 6f706d5, R14StreamM0Model.h), to play against.
struct Gen23 {
    r14m0::Params p;int32_t q=0,v=0;uint32_t leg=0,legs=0;bool done=true,quit=false;
    int32_t peak_hi=0,peak_lo=0;
    explicit Gen23(const r14m0::Params& params):p(params),q(params.rate/r14m0::kBlockRate),v(0),leg(0),
        legs(params.centred?params.cycles*2u+1u:params.cycles*2u),done(false),quit(false) {}
    int32_t goal(uint32_t k) const {
        if(p.centred) {
            if(k+1>=legs)return 0;
            return (k&1u)?-(p.n/2):(p.n/2);
        }
        return (k&1u)?0:p.n;
    }
    void step(int64_t target[r14m0::kAxes],int64_t P) {
        if(done || quit){target[0]=P;return;}
        while(P==goal(leg)) {
            if(leg+1>=legs){done=true;target[0]=P;return;}
            ++leg;v=0;
        }
        const int64_t g=goal(leg),rem=g>P?g-P:P-g;
        int32_t want=q;
        if(p.ramp) {
            want=v+p.ramp;
            const int32_t cap=r14m0::isqrt(2*int64_t(p.ramp)*rem)+1;
            if(want>cap)want=cap;
            if(want>q)want=q;
            if(want<1)want=1;
        }
        v=want;
        const int64_t d=rem<want?rem:want;
        target[0]=g>P?P+d:P-d;
        if(target[0]>peak_hi)peak_hi=int32_t(target[0]);
        if(target[0]<peak_lo)peak_lo=int32_t(target[0]);
    }
};
// Every pattern build 23 could play gives, block for block, the target of build 23: on the
// renderer of the board (which cuts a block at a turn), and with rate_back given as the rate.
static void as_build23() {
    const int32_t rates[]={2000,100000,250000,400000,500000};
    const int32_t ns[]={200,2000,-2000,13888,29000};
    uint64_t blocks=0;
    for(int32_t rate:rates) for(int32_t n:ns) for(int centred=0;centred<2;++centred) for(int32_t ramp:{0,1,8,250}) for(int same=0;same<2;++same) {
        r14m0::Params p;p.rate=rate;p.n=n;p.centred=centred!=0;p.ramp=ramp;p.limit=n==29000?29000:13888;
        p.cycles=(n==29000 || rate<100000)?2:(n==200?40:5);
        if(rate==2000 && (n>2000 || n < -2000))continue;
        r14m0::Params now=p;if(same)now.rate_back=p.rate;
        require(r14m0::bounds(now) && !r14m0::extended(now),"a pattern of build 23");
        require(r14m0::budget_us(now)==r14m0::budget_us(p),"budget");
        Renderer<N> ren;ren.reset(rest_word());
        Chain<N> chain;for(int a=0;a<N;++a)chain.planned[a]=0;
        Gen23 old(p);r14m0::Gen gen(now);
        std::vector<uint16_t> block(kBlockWords);
        for(uint64_t k=0;;++k) {
            int64_t a[N]={},b[N]={};
            old.step(a,chain.planned[0]);gen.step(b,chain.planned[0]);
            require(a[0]==b[0] && old.done==gen.done && old.leg==gen.leg && old.v==gen.v,"build 24 differs from build 23 at block "+std::to_string(k)+
                " R="+std::to_string(rate)+" N="+std::to_string(n)+" centred="+std::to_string(centred)+" ramp="+std::to_string(ramp));
            int32_t m[N];uint16_t pos[N],neg[N];
            plan<N>(b,chain,ren,m);ren.render(block.data(),m,pos,neg);
            for(int x=0;x<N;++x)chain.planned[x]+=m[x];
            ++blocks;
            if(gen.done && m[0]==0)break;
            require(k<4000000,"no end");
        }
        require(old.peak_hi==gen.peak_hi && old.peak_lo==gen.peak_lo && chain.planned[0]==0,"peaks");
    }
    std::printf("as build 23: %llu blocks, the same targets\n",(unsigned long long)blocks);
}
// Build 24: legs back at another rate, and holds.
static void drive_patterns() {
    const int32_t rates[]={2000,100000,250000,400000,500000};
    const int32_t ns[]={200,2000,-2000,3000,4000,13888,29000};
    // Another rate back, every pair.
    for(int32_t rate:rates) for(int32_t back:rates) for(int32_t n:ns) {
        if(back==rate)continue;
        if((rate==2000 || back==2000) && (n>2000 || n < -2000))continue;
        r14m0::Params p;p.rate=rate;p.rate_back=back;p.n=n;p.limit=n==29000?29000:13888;
        p.cycles=(n==29000 || rate==2000 || back==2000)?2:(n==200?40:5);
        const Run r=play(p);
        if(rate==500000 && back==100000 && n==2000)
            std::printf("500k out 100k back N=2000 x%u: %llu blocks (%llu us), long_us %llu\n",p.cycles,(unsigned long long)r.blocks,(unsigned long long)(r.blocks*kBlockUs),(unsigned long long)r14m0::long_us(p));
    }
    // Holds, with and without another rate back.
    for(int32_t rate:{100000,250000,400000,500000}) for(int32_t back:{0,100000,500000}) for(int32_t n:ns) for(int32_t hold:{1,2,7,100,1000}) {
        r14m0::Params p;p.rate=rate;p.rate_back=back;p.n=n;p.hold_ms=hold;p.limit=n==29000?29000:13888;
        p.cycles=hold>=1000?2:(n==200?12:3);
        const Run r=play(p);
        if(rate==500000 && !back && n==2000 && hold==1000)
            std::printf("500k N=2000 hold 1000 ms x%u: %llu blocks (%llu us), %llu without a pulse\n",p.cycles,(unsigned long long)r.blocks,(unsigned long long)(r.blocks*kBlockUs),(unsigned long long)r.zero);
    }
    // The longest hold.
    {r14m0::Params p;p.rate=500000;p.n=2000;p.hold_ms=5000;p.cycles=1;const Run r=play(p);require(r.zero>=20000,"two holds of 5 s");}
    // An ordered end inside the hold at the far end, inside the hold at home and inside a slow
    // leg back: the feed ends where it stands, the pin count is the planned count (play()).
    {
        r14m0::Params p;p.rate=500000;p.n=2000;p.hold_ms=100;p.cycles=3;     // 8 blocks out, 200 of hold, 8 back, 200 of hold
        Run r=play(p,50);require(r.end==2000,"an ordered end in the hold at the far end: "+std::to_string(r.end));
        r=play(p,300);require(r.end==0,"an ordered end in the hold at home: "+std::to_string(r.end));
        r=play(p,8);require(r.end==2000,"an ordered end on the first block of the hold: "+std::to_string(r.end));
        r14m0::Params s;s.rate=500000;s.rate_back=2000;s.n=2000;s.cycles=1;  // back at 1 pulse a block
        r=play(s,500);require(r.end>1400 && r.end<1600,"an ordered end in a slow leg back: "+std::to_string(r.end));
        s.rate=2000;s.rate_back=500000;
        r=play(s,500);require(r.end>400 && r.end<=500,"an ordered end in a slow leg out: "+std::to_string(r.end));
    }
}
using Model=r14::CommissionModel;
static Model::Inputs good() {
    Model::Inputs in;in.healthy=in.io_ok=in.power_ok=true;in.other_axes_zero=true;in.exact=true;return in;
}
// A model armed at the untouched reference.
static Model armed(uint64_t& now) {
    Model m;Model::Inputs in=good();
    require(m.reference(77,now,in),"reference");
    require(m.arm(77,now,in),"arm");
    in.torque=true;require(m.tick(now+=1000,in)==Model::INHIBIT_RELEASE,"torque");
    now+=150000;m.keep(77,m.arm_id,now);now+=149000;m.keep(77,m.arm_id,now);
    require(m.tick(now+=1000,in)==Model::ARM_EDGE,"edge");
    in.pulse=true;require(m.tick(now+=1000,in)==Model::RESUME,"armed");
    require(m.phase==Model::ARMED,"ARMED");
    return m;
}
static void model() {
    uint64_t now=1000000;
    r14m0::Params p;p.rate=500000;p.n=2000;p.cycles=100;
    Model::Inputs run=good();run.torque=run.pulse=true;
    // Refusals.
    {
        Model m;Model::Inputs in=good();
        require(!m.stream(77,1,p,now,in),"a stream without a reference");
        require(m.reference(77,now,in),"reference");
        require(!m.stream(77,m.arm_id,p,now,in),"a stream without an arm");
        require(!m.stream_dry_start(5,p,now,in),"a dry stream with a reference standing");
    }
    {
        Model m=armed(now);
        r14m0::Params q=p;q.n=13889;require(!m.stream(77,m.arm_id,q,now,run),"N over the limit");
        q=p;q.limit=41001;q.n=30000;require(!m.stream(77,m.arm_id,q,now,run),"limit over the ceiling");
        Model::Inputs in=run;in.position=1;in.target=1;in.pad_count=1;require(!m.stream(77,m.arm_id,p,now,in),"a stream away from home");
        in=run;in.pad_count=1;require(!m.stream(77,m.arm_id,p,now,in),"a stream with the pin counter off");
        in=run;in.other_axes_zero=false;require(!m.stream(77,m.arm_id,p,now,in),"a stream with another axis off 0");
        in=run;in.pad_axes=2;in.pad_diff[1]=1;require(!m.stream(77,m.arm_id,p,now,in),"a stream with a pin count on axis 1");
        require(!m.stream(78,m.arm_id,p,now,run),"a wrong token");
        require(m.phase==Model::ARMED,"still armed");
        require(m.stream(77,m.arm_id,p,now,run),"the stream");
        require(m.phase==Model::STREAM && m.active(),"STREAM");
    }
    {
        Model m;Model::Inputs in=good();
        require(m.reference(77,now,in,3),"reference of two axes");
        // (armed with a mask of two axes a stream is refused: mask!=1)
        m.phase=Model::ARMED;in.torque=in.pulse=true;
        require(!m.stream(77,m.arm_id,p,now,in),"a stream with two axes referenced");
    }
    // The clean run: pattern done at the start, settle, disarmed with the reference kept.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        Model::Inputs in=run;in.position=in.target=1500;in.pad_count=1400;
        for(int i=0;i<100;++i){m.keep(77,m.arm_id,now);require(m.tick(now+=1000,in)==Model::NONE,"running");}
        in=run;
        require(m.stream_result(0,0,true,"PATTERN_DONE",now)==Model::NONE,"result");
        require(m.stream_stage==Model::S_SETTLE,"settle");
        Model::Action a=Model::NONE;
        for(int i=0;i<60 && a==Model::NONE;++i)a=m.tick(now+=1000,in);
        require(a==Model::STOP && m.phase==Model::OFF && m.referenced,"done, reference kept");
        require(!std::strcmp(m.reason,"STREAM_DONE_DISARMED_REFERENCE_KEPT"),"reason");
    }
    // Build 41 (was: host silent is the ordered end HOST_SILENT): no lease, 300 ms of silence is nothing; the
    // ordered end is COM:STREAM STOP, then the walk home by engine 0 without the host, reference kept.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        Model::Inputs in=run;in.position=in.target=900;in.pad_count=700;
        require(m.tick(now+=100000,in)==Model::NONE,"100 ms");
        require(m.tick(now+=200000,in)==Model::NONE && m.stream_stage==Model::S_RUN,"build 41: silence halted a stream");
        bool taken=false;require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT && taken,"COM:STREAM STOP: halt");
        require(m.phase==Model::STREAM && m.stream_stage==Model::S_END,"S_END");
        require(m.stream_result(1234,1234,true,"x",now)==Model::RESUME,"result: engine 0 resumes");
        require(!std::strcmp(m.stream_end,"CONSOLE_STOP"),"how it ended");
        in.position=in.target=in.pad_count=1234;
        int steps=0;int32_t issued=1234;
        for(int i=0;i<200;++i) {
            const Model::Action a=m.tick(now+=1000,in);
            if(a==Model::STEP){require(issued-m.issued<=Model::kStreamHomeStep && m.issued<issued,"a step home");issued=m.issued;in.position=in.target=in.pad_count=issued;++steps;}
            else if(a==Model::STOP)break;
            else require(a==Model::NONE,"action on the way home");
        }
        require(steps==62 && m.phase==Model::OFF && m.referenced,"walked home, reference kept");
    }
    // Console stop.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        bool taken=false;
        require(m.stream_stop(77,m.arm_id+1,now,taken)==Model::NONE && !taken,"a stop with a wrong arm id");
        require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT && taken,"console stop");
        Model::Inputs in=run;
        require(m.tick(now+=1100000,in)==Model::STOP && m.phase==Model::FAULT,"an engine that never reports");
    }
    // A disagreement between booked count and pin pulse counter: fault, reference dropped.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        require(m.stream_result(0,1,true,"PATTERN_DONE",now)==Model::STOP && m.phase==Model::FAULT && !m.referenced,"count mismatch");
        require(!std::strcmp(m.reason,"STREAM_COUNT_MISMATCH"),"reason");
    }
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        require(m.stream_result(0,0,false,"ENGINE",now)==Model::STOP && m.phase==Model::FAULT,"engine fault");
    }
    // Another axis: a pin count on axis 3, or a booked count.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        Model::Inputs in=run;in.pad_axes=8;in.pad_diff[3]=1;
        require(m.tick(now+=1000,in)==Model::STOP && m.phase==Model::FAULT && m.pad_axis==3,"a pulse on axis 3");
    }
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        Model::Inputs in=run;in.position=in.target=13889;
        require(m.tick(now+=1000,in)==Model::STOP && m.phase==Model::FAULT,"past the limit");
    }
    // Build 22. A hard stop of a stream run, at any stage and by any cause, is a FAULT with the
    // reference dropped: the inhibit closes before the engine is revoked, so booked and counted
    // pulses may not have reached the drive, and in a pattern that reverses the net change of
    // the booked count does not bound them. Never HELD, never a reference kept.
    {
        struct Stage {const char* name;int at;};
        struct Cause {const char* name;int kind;};
        for(const Stage& st:{Stage{"S_RUN",0},Stage{"S_END",1},Stage{"S_HOME",2},Stage{"S_SETTLE",3}}) {
            for(const Cause& c:{Cause{"COM:STOP",0},Cause{"the E-stop",1},Cause{"pulse permission lost",2},Cause{"torque lost",3},Cause{"hold()",4}}) {
                Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
                Model::Inputs in=run;bool taken=false;
                if(st.at>=1)require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT,"halt");
                if(st.at==2){require(m.stream_result(700,700,true,"x",now)==Model::RESUME,"result");in.position=in.target=in.pad_count=700;}
                if(st.at==3)require(m.stream_result(0,0,true,"x",now)==Model::NONE,"result at 0");
                require(m.phase==Model::STREAM && int(m.stream_stage)==st.at && m.referenced,"the stage of the stop");
                Model::Action a=Model::NONE;
                if(c.kind==0)a=m.abort(in);
                else if(c.kind==4)a=m.hold("ANY_HOLD",in);
                else {
                    if(c.kind==1){in.healthy=false;in.estop=true;in.pulse=false;}
                    if(c.kind==2)in.pulse=false;
                    if(c.kind==3)in.torque=false;
                    a=m.tick(now+=1000,in);
                }
                if(!(a==Model::STOP && m.phase==Model::FAULT && !m.referenced && !m.away))
                    std::printf("hard stop by %s in %s: action %d phase %d ref %d away %d\n",c.name,st.name,int(a),int(m.phase),m.referenced?1:0,m.away?1:0);
                require(a==Model::STOP,"a hard stop of a stream: no stop");
                require(m.phase==Model::FAULT,"a hard stop of a stream: not a fault");
                require(!m.referenced && !m.away,"a hard stop of a stream: the reference was kept");
                // Nothing brings the reference back: no rearm, no stream, no disarm, no time.
                Model::Inputs calm=good();calm.torque=true;calm.position=calm.target=calm.pad_count=in.position;
                require(!m.rearm(77,now,calm),"rearm after the hard stop of a stream");
                require(!m.stream(77,m.arm_id,p,now,run),"a stream after the hard stop of a stream");
                require(!m.disarm(77,m.arm_id,calm) && !m.referenced,"disarm after the hard stop of a stream");
                for(int i=0;i<300;++i)m.tick(now+=1000,calm);
                require(!m.referenced && m.phase==Model::FAULT,"the fault after the hard stop of a stream did not stand");
            }
        }
    }
    // A way home that does not arrive in its time is a fault as well (it was a hold in build 21).
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        bool taken=false;require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT,"halt");
        require(m.stream_result(700,700,true,"x",now)==Model::RESUME,"result");
        Model::Inputs in=run;in.position=in.target=in.pad_count=700;
        Model::Action a=Model::NONE;
        for(int i=0;i<4000 && a!=Model::STOP;++i){a=m.tick(now+=1000,in);if(a==Model::STEP)in.target=m.issued;}   // the engine never moves
        require(a==Model::STOP && m.phase==Model::FAULT && !m.referenced,"a way home that stands still");
    }
    // The dry way.
    {
        Model m;Model::Inputs in;in.other_axes_zero=true;
        require(!m.stream_dry_start(5,p,now,in),"a dry stream without the dry rule");
        in.dry=true;
        r14m0::Params q=p;q.n=13889;require(!m.stream_dry_start(5,q,now,in),"dry: N over the limit");
        require(m.stream_dry_start(5,p,now,in) && m.phase==Model::STREAM && !m.referenced,"dry stream");
        m.keep(5,m.arm_id,now);
        require(m.tick(now+=1000,in)==Model::NONE,"dry running");
        require(m.stream_result(0,0,true,"PATTERN_DONE",now)==Model::NONE,"dry result");
        Model::Action a=Model::NONE;
        for(int i=0;i<60 && a==Model::NONE;++i)a=m.tick(now+=1000,in);
        require(a==Model::STOP && m.phase==Model::OFF && !m.referenced,"dry done");
        require(m.stream_dry_start(6,p,now,in),"dry again");
        in.dry=false;
        require(m.tick(now+=1000,in)==Model::STOP && m.phase==Model::FAULT,"the dry rule lost");
    }
}
// Build 31: the walk home from the far end at both gears, paced by the poll pass (R14Hardware.cpp: 5-6 ms
// outside S_RUN; one step a pass at most). At the travel limit of 60 degrees: 41666 at gear 2 (20 a pass),
// 83333 at gear 1 (40 a pass), 2084 passes each. Builds 29/30 gave |linked| x 100 us + 2 s at gear 2
// (6.17 s here, for a walk of about 10.4-12.5 s: STREAM_HOME_TIMEOUT part way); now passes x 12 ms + 2 s
// (27.0 s). A pass of 5 or 6 ms (and a slow 9 ms one) arrives; an engine that stands still still faults.
struct GearLimit {int g0;int32_t l0;GearLimit(int g,int32_t md):g0(r14gear::now()),l0(r14limit::milli()){r14gear::slot().store(g);r14limit::slot().store(md);}
                  ~GearLimit(){r14gear::slot().store(g0);r14limit::slot().store(l0);}};
static void home_far() {
    for(int gear:{2,1}) for(uint64_t pass_us:{5000u,6000u,9000u}) for(int sign:{1,-1}) {
        GearLimit gl(gear,60000);
        const int32_t far=sign*r14limit::now_counts();
        require(std::abs(far)==(gear==1?83333:41666) && Model::home_step()==(gear==1?40:20),"the far end and the step at gear "+std::to_string(gear));
        uint64_t now=1000000;
        r14m0::Params p;p.rate=500000;p.n=2000;p.cycles=100;p.limit=std::abs(far);
        Model::Inputs run=good();run.torque=run.pulse=true;
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream at the limit");
        bool taken=false;require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT,"halt");
        require(m.stream_result(far,far,true,"CONSOLE_STOP",now)==Model::RESUME,"result far out: engine 0 resumes");
        const uint64_t t0=now,old_deadline=uint64_t(std::abs(far))*100+2000000,budget=Model::home_budget_us(far);
        require(budget==uint64_t((std::abs(far)+Model::home_step()-1)/Model::home_step())*Model::kHomePassUs+2000000,"the budget");
        Model::Inputs in=run;in.position=in.target=in.pad_count=far;
        Model::Action a=Model::NONE;int steps=0;
        for(int i=0;i<20000 && a!=Model::STOP;++i) {
            a=m.tick(now+=pass_us,in);
            if(a==Model::STEP){++steps;in.position=in.target=in.pad_count=m.issued;}   // the engine is there by the next pass
            else require(a==Model::NONE || a==Model::STOP,"action on the way home");
        }
        require(a==Model::STOP && m.phase==Model::OFF && m.referenced && !std::strcmp(m.reason,"STREAM_DONE_DISARMED_REFERENCE_KEPT"),
                "walked home from "+std::to_string(far)+" at gear "+std::to_string(gear)+", pass "+std::to_string(pass_us)+" us: "+m.reason);
        const uint64_t took=now-t0;
        require(steps==2084 && took<budget,"inside the budget");
        if(gear==2)require(took>old_deadline,"build 29's deadline is passed at gear 2 by this walk (the fault it was)");
        std::printf("home_far: gear %d pass %llu us from %ld: %d steps, %.2f s, budget %.2f s (builds 29/30 gear 2 rule: %.2f s)\n",gear,(unsigned long long)pass_us,(long)far,steps,
                    double(took)*1e-6,double(budget)*1e-6,double(old_deadline)*1e-6);
    }
    // An engine that stands still on the way home: STREAM_HOME_TIMEOUT at the budget, the reference dropped.
    for(int gear:{2,1}) {
        GearLimit gl(gear,60000);
        uint64_t now=1000000;const int32_t far=r14limit::now_counts();
        r14m0::Params p;p.rate=500000;p.n=2000;p.cycles=100;p.limit=far;
        Model::Inputs run=good();run.torque=run.pulse=true;
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        bool taken=false;require(m.stream_stop(77,m.arm_id,now,taken)==Model::STREAM_HALT,"halt");
        require(m.stream_result(far,far,true,"x",now)==Model::RESUME,"result");
        const uint64_t t0=now,deadline=t0+Model::home_budget_us(far);
        Model::Inputs in=run;in.position=in.target=in.pad_count=far;
        Model::Action a=Model::NONE;
        for(int i=0;i<40000 && a!=Model::STOP;++i){a=m.tick(now+=1000,in);if(a==Model::STEP)in.target=m.issued;}
        require(a==Model::STOP && m.phase==Model::FAULT && !m.referenced && !std::strcmp(m.reason,"STREAM_HOME_TIMEOUT"),"a stalled walk faults");
        require(now>deadline && now<=deadline+1000 && deadline-t0<30000000u,"at the budget");
    }
    require(Model::home_step()==20 && r14limit::now_counts()==41000,"gear 2 at 59.04 again");
}
int main() {
    // Build 31: build 29's bounds are the travel limit at 59.04 degrees (r14limit::kBuild29Milli).
    r14limit::slot().store(r14limit::kBuild29Milli);
    try {
        bounds();
        patterns();
        as_build23();
        drive_patterns();
        model();
        home_far();   // build 31
    } catch(const std::exception& x) {
        std::printf("FAIL: %s\n",x.what());return 1;
    }
    std::printf("r14 stream m0: %lld checks passed\n",checks);
    return 0;
}
