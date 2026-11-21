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

struct Run {uint64_t blocks=0,turn_blocks=0;int64_t end=0;int32_t most=0;};
// stop_at: an ordered end (land) after that many blocks; 0: none.
static Run play(const r14m0::Params& p,uint64_t stop_at=0) {
    const std::string tag="R="+std::to_string(p.rate)+" N="+std::to_string(p.n)+" cycles="+std::to_string(p.cycles)+
        " centred="+std::to_string(p.centred)+" ramp="+std::to_string(p.ramp)+": ";
    require(r14m0::bounds(p),tag+"bounds");
    Renderer<N> ren;ren.reset(rest_word());
    Chain<N> chain;
    for(int a=0;a<N;++a)chain.planned[a]=0;
    Pins pins(rest_word());
    r14m0::Gen gen(p);
    std::vector<uint16_t> block(kBlockWords);
    int64_t target[N]={};
    Run r;
    const int32_t q=p.rate/r14m0::kBlockRate;
    const uint64_t most_blocks=r14m0::budget_us(p)/kBlockUs;
    int32_t last=0;uint32_t leg=0;
    for(;;) {
        if(stop_at && r.blocks==stop_at)gen.land();
        gen.step(target,chain.planned[0]);
        require(r14m0::m0_target_ok(target,p.limit),tag+"a target outside the limit or on another axis");
        int32_t n[N];uint16_t pos[N],neg[N];
        plan<N>(target,chain,ren,n);
        require(r14m0::m0_ticket_ok(n),tag+"a block with a pulse of axes 1-5");
        const int32_t m=n[0]<0?-n[0]:n[0];
        require(m<=q,tag+"more pulses in a block than the rate");
        if(p.ramp && gen.leg==leg)require(m<=last+p.ramp,tag+"the rate rose faster than the ramp");
        leg=gen.leg;last=m;
        if(m>r.most)r.most=m;
        ren.render(block.data(),n,pos,neg);
        for(int a=0;a<N;++a)chain.planned[a]+=n[a];
        pins.feed(block.data(),kBlockWords);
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
        if(!p.ramp && reach>=q)require(r.most==q,tag+"never at its rate");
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
    q=p;q.limit=34723;no(q,"LIMIT_OVER_CEILING");
    q=p;q.limit=41666;no(q,"LIMIT_OVER_CEILING");
    q=p;q.limit=34722;no(q,"LIMIT_OVER_PIN_COUNTER");
    q=p;q.limit=29001;no(q,"LIMIT_OVER_PIN_COUNTER");
    q=p;q.limit=29000;q.n=29000;require(r14m0::bounds(q),"the largest N");
    q=p;q.limit=29000;q.n=29001;no(q,"N_OVER_LIMIT");
    q=p;q.centred=true;q.n=2001;no(q,"N_ODD_CENTRED");
    q=p;q.centred=true;q.n=27776;require(r14m0::bounds(q),"centred: N/2 at the limit");
    q=p;q.centred=true;q.n=27778;no(q,"N_OVER_LIMIT");
    q=p;q.cycles=0;no(q,"CYCLES");
    q=p;q.ramp=251;no(q,"RAMP");
    q=p;q.ramp=-1;no(q,"RAMP");
    require(r14m0::limit_max()==29000,"the effective ceiling");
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
        q=p;q.limit=34723;q.n=30000;require(!m.stream(77,m.arm_id,q,now,run),"limit over the ceiling");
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
    // Host silent: ordered end, the walk home by engine 0 without the host, reference kept.
    {
        Model m=armed(now);require(m.stream(77,m.arm_id,p,now,run),"stream");
        Model::Inputs in=run;in.position=in.target=900;in.pad_count=700;
        require(m.tick(now+=100000,in)==Model::NONE,"inside the heartbeat");
        require(m.tick(now+=200000,in)==Model::STREAM_HALT,"host silent: halt");
        require(m.phase==Model::STREAM && m.stream_stage==Model::S_END,"S_END");
        require(m.stream_result(1234,1234,true,"x",now)==Model::RESUME,"result: engine 0 resumes");
        require(!std::strcmp(m.stream_end,"HOST_SILENT"),"how it ended");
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
int main() {
    try {
        bounds();
        patterns();
        model();
    } catch(const std::exception& x) {
        std::printf("FAIL: %s\n",x.what());return 1;
    }
    std::printf("r14 stream m0: %lld checks passed\n",checks);
    return 0;
}
