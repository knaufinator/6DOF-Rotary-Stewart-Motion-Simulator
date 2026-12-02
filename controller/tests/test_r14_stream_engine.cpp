// PC tests of the stream engine service (R14StreamEngineModel.h, design stage S2): the code
// the board runs, on a model of the DMA and of the twelve pins.
//   The DMA reads the link of a descriptor 1077..1583 us before the block of it ends on the
//   pin (measured, S0) and plays what the buffers hold then; a buffer written less than 75 us
//   before it plays, or while it plays, fails the test. The pins count every STEP rise by
//   the level of DIR and hold the pulse shape and the DIR setup and hold rules.
//   The service runs every 250 us; a render takes 100..240 us with the lock free.
// What is tested: the count on the pins equals L at every dwell and inside the bracket at
// every call (by the engine, and again here from the pins themselves); a hard stop and an
// ordered stop that land between a render and its link (the rendered block must be thrown
// away: L stays as the stop left it and the pins end on it); the same with the second look
// taken out (control: must be caught); underruns (fault, stop, exact count, no feed until
// cleared); a counter that disagrees and an address that fits no bound (must raise the
// fault); the fold of the counters; the targets of the dry runs; the down record; the grammar.
#include "R14StreamEngineModel.h"
#include "R14StreamM0Model.h"
#include <thread>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>
using namespace r14stream;
namespace e=r14engine;
constexpr int N=kAxes;
static long long checks=0;
static inline void require(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
static inline void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

// -- Pin model (as test_r14_stream_model.cpp) -----------------------------------------
struct Pins {
    static constexpr int64_t kNever=-(int64_t(1)<<40);
    uint16_t prev;int64_t t=0;
    int64_t count[N]={},rise_t[N],fall_t[N],dir_t[N];
    uint64_t rises[N]={},dir_changes[N]={};
    int last_high[N]={};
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
                    if(low<last_high[a])fail("a low shorter than the high before it",a,low);
                    rise_t[a]=t;++rises[a];
                    count[a]+=(((v>>(N+a))&1)!=0)!=kDirInverted[a]?1:-1;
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

// -- The engine on the model of the DMA -----------------------------------------------
struct Cfg {
    uint32_t seed=1;int mode=0;long long blocks=20000;uint32_t mask=0x3fu;
    int stop_per=0;            // one render in so many has a stop land between it and the link (0: never)
    int stop_kind=0;           // 0 hard, 1 ordered, 2 either
    int call_stop_per=0;       // one service call in so many is followed by a stop (0: never)
    int stall_per=0;           // one service call in so many is late by 1..stall_us (0: never)
    int stall_us=20000;
    // Controls: faults the run has to catch.
    bool recheck=true;         // false: the service links what it rendered without a second look
    bool split=false;          // the renderer in a context of its own (a task of core 1): service calls and stops go on while it renders
    int miscount=-1;           // the counter of this axis reads one more than the pin gave, from block 3000 on
    bool addr_wrong=false;     // the address names a block that is not linked, once, at block 3000
};
struct Stats {
    unsigned long long blocks=0,dropped=0,hard=0,ordered=0,between=0,underruns=0,rests=0,dwells=0,brackets=0,slots=0,idle_slots=0,pulses=0,turns=0,after=0,doubt=0,seen=0;
    void add(const Stats& s) {
        blocks+=s.blocks;dropped+=s.dropped;hard+=s.hard;ordered+=s.ordered;between+=s.between;underruns+=s.underruns;rests+=s.rests;dwells+=s.dwells;
        brackets+=s.brackets;slots+=s.slots;idle_slots+=s.idle_slots;pulses+=s.pulses;turns+=s.turns;after+=s.after;doubt+=s.doubt;seen+=s.seen;
    }
};
struct Rig;
struct Port {
    Rig* r;
    uint16_t* block(int d);
    void describe(int d,int next);
    void fill(int d,uint16_t word);
    void link(int d,int next);
};
struct Rig {
    Cfg cfg;Stats st;
    Port port;e::Core<Port> core;e::Pattern pat;Pins pins;e::Rng rng,lead_rng;
    std::vector<uint16_t> buf;int64_t wtime[kDescs];
    int desc[kDescs];          // the links as the hardware has them
    int cur=kIdleX;int64_t slot=0;int32_t lead=0;
    std::deque<int> queue;int64_t queue_slot=0;int fed=0;
    struct Played {int64_t slot;int desc;};
    std::deque<Played> hist;int hw_addr=-1;
    int64_t now=0;int fills=0;
    enum State {RUN,WAIT_HARD,WAIT_ORDERED,WAIT_UNDERRUN,LANDING,DONE} state=RUN;
    int64_t expect[N]={};uint64_t before[N]={};uint32_t doubt[N]={};
    bool caught=false,addr_done=false;
    bool awake=false,pending=false;e::Ticket ticket;int64_t done_at=0,stop_at=-1;      // split
    explicit Rig(const Cfg& c):cfg(c),port{this},core(&port),pat(c.seed*3+1,c.mode),pins(rest_word()),rng(c.seed),lead_rng(c.seed+5),buf(size_t(kDescs)*kBlockWords,rest_word()) {
        core.start(0,rest_word(),-1);core.recheck=c.recheck;
        for(int i=0;i<kDescs;++i){desc[i]=core.chain.next[i];wtime[i]=Pins::kNever;}
        queue.push_back(kIdleX);draw();
    }
    uint16_t* words(int d){return buf.data()+size_t(d)*kBlockWords;}
    void draw(){lead=1077+int32_t(lead_rng.next()%507u);}
    int64_t read_time() const {return (slot+1)*kBlockUs-lead;}
    int64_t flag_time(int64_t at_slot) const {return (at_slot+1)*kBlockUs-47-int64_t((uint32_t(at_slot)*2654435761u)>>30);}
    void advance(int64_t until) {
        while(read_time()<until) {
            cur=desc[cur];++slot;draw();queue.push_back(cur);++st.slots;
            if(cur>=kRing){++st.idle_slots;continue;}
            const e::Chain::Block& b=core.chain.block[cur];
            require(b.used && !b.staged && b.lo<=slot && slot<=b.hi,"block played outside its slot bounds");
            hist.push_back(Played{slot,cur});
        }
        while(!queue.empty()) {
            const int64_t t0=queue_slot*kBlockUs;
            if(until<=t0)break;
            const int64_t span=(until-t0)*2;
            const int end=span<kBlockWords?int(span):kBlockWords;
            if(fed==0)require(wtime[queue.front()]<=t0-75,"a buffer written less than 75 us before it plays");
            if(end>fed){pins.feed(words(queue.front())+fed,end-fed);fed=end;}
            if(fed<kBlockWords || queue.size()<2)break;
            queue.pop_front();++queue_slot;fed=0;
        }
    }
    void written(int d,int64_t at) {
        for(size_t i=0;i<queue.size();++i)
            if(queue[i]==d)require(at<=(queue_slot+int64_t(i))*kBlockUs-75,"a buffer written while it plays or less than 75 us before");
        wtime[d]=at;
    }
    // A stop from another task, at `now`: the inhibit, the fill of the nearest block, the rest.
    void hard_stop() {
        advance(now);fills=0;
        uint16_t word=0;
        const int first=core.chain.nearest(now,&word);
        if(first>=0)port.fill(first,word);
        for(int a=0;a<N;++a)before[a]=pins.rises[a];
        core.stop(now,first,0);
        for(int a=0;a<N;++a){expect[a]=core.chain.linked[a];doubt[a]=core.doubt[a];st.doubt+=doubt[a];}
        ++st.hard;state=WAIT_HARD;
    }
    void ordered_stop() {
        advance(now);
        core.halt();
        for(int a=0;a<N;++a)expect[a]=core.chain.planned[a];
        ++st.ordered;state=WAIT_ORDERED;
    }
    void some_stop(){if(cfg.stop_kind==0 || (cfg.stop_kind==2 && (rng.next()&1u)))hard_stop();else ordered_stop();}
    void service() {
        const int64_t t1=now,at=t1+int64_t(rng.next()%8u),t2=at+int64_t(rng.next()%8u);
        advance(at);
        while(!hist.empty() && flag_time(hist.front().slot)<=at){hw_addr=hist.front().desc;hist.pop_front();++st.seen;}
        int d=hw_addr;
        int64_t cnt[N];
        for(int a=0;a<N;++a)cnt[a]=pins.count[a]+((a==cfg.miscount && core.rendered>=3000)?1:0);
        if(cfg.addr_wrong && !addr_done && core.rendered>=3000) {
            const int f=r14probe::free_other(core.chain,core.addr);
            if(f>=0){d=f;addr_done=true;}
        }
        now=t2;advance(now);fills=0;
        if(core.begin(d,t1,t2,cnt,cfg.mask)){caught=true;hard_stop();return;}
        if(cfg.split) {
            // The service of core 0: it wakes the renderer and enters a staged chain.
            core.finish_split(now);
            if(core.wants(now))awake=true;
            for(int i=0;i<kDescs;++i)require(desc[i]==core.chain.next[i],"a link the chain changed without giving it out to be stored");
            return;
        }
        bool any=false;
        for(int i=0;i<2;++i) {
            e::Ticket t;
            if(!core.next(now,pat,t))break;
            core.render(t);
            const int r=100+int(rng.next()%141u);
            if(cfg.stop_per && state==RUN && rng.next()%uint32_t(cfg.stop_per)==0) {
                const int r1=int(rng.next()%uint32_t(r+1));
                now+=r1;some_stop();++st.between;now+=r-r1;
            } else now+=r;
            advance(now);fills=0;
            if(core.commit(now,t))any=true;
        }
        advance(now);fills=0;
        core.finish(now,any);
        for(int i=0;i<kDescs;++i)require(desc[i]==core.chain.next[i],"a link the chain changed without giving it out to be stored");
    }
    // Split: the renderer between now and `until`. It takes a block when it is awake, renders
    // for 20..140 us and links; one render in stop_per has a stop land inside it.
    void render_until(int64_t until) {
        for(;;) {
            if(!pending) {
                if(!awake)return;
                if(!core.next(now,pat,ticket)){awake=false;return;}
                core.render(ticket);pending=true;
                const int r=20+int(rng.next()%121u);
                done_at=now+r;
                stop_at=(cfg.stop_per && state==RUN && rng.next()%uint32_t(cfg.stop_per)==0)?now+int64_t(rng.next()%uint32_t(r+1)):-1;
            }
            if(stop_at>=0 && stop_at<until) {
                if(state==RUN){if(stop_at>now)now=stop_at;some_stop();++st.between;}
                stop_at=-1;
            }
            if(done_at>=until)return;
            if(done_at>now)now=done_at;
            advance(now);fills=0;
            core.commit(now,ticket);pending=false;
        }
    }
    // The pins themselves against the books, with no help from the engine.
    void oracle() {
        advance(now);
        int64_t lo[N],hi[N];
        core.chain.bounds(now,lo,hi);
        const bool rest=core.chain.at_rest(now);
        for(int a=0;a<N;++a) {
            require(lo[a]<=pins.count[a] && pins.count[a]<=hi[a],"pin count outside the bracket");
            if(rest)require(pins.count[a]==core.chain.linked[a],"pin count is not L at rest");
        }
    }
    bool still() const {return !core.chain.live && core.chain.restore<0 && core.chain.quiet(now);}
    void settle_check(const char* what) {
        advance(now);
        for(int a=0;a<N;++a) {
            require(core.chain.linked[a]==expect[a],std::string(what)+": L moved after the stop");
            require(core.chain.planned[a]==expect[a],std::string(what)+": P is not L after the stop");
            require(pins.count[a]==expect[a],std::string(what)+": the pins did not end on L");
        }
    }
    void tick() {
        service();
        if(caught){state=DONE;return;}
        oracle();
        if(state==RUN && core.fault==e::F_UNDERRUN) {
            for(int a=0;a<N;++a)expect[a]=core.chain.linked[a];
            ++st.underruns;state=WAIT_UNDERRUN;
        }
        if(state==RUN && cfg.call_stop_per && rng.next()%uint32_t(cfg.call_stop_per)==0){now+=int64_t(rng.next()%200u);some_stop();}
        if(state==RUN && core.rendered>=uint64_t(cfg.blocks)){pat.land();state=LANDING;}
        // Landed: the plan is the target, nothing of it is still staged (the pins read L, not P) or in flight.
        if(state==LANDING && core.landed() && !core.chain.staged && !pending && core.chain.at_rest(now)) {
            for(int a=0;a<N;++a)require(pins.count[a]==core.target[a],"the pins did not land on the target");
            ordered_stop();state=DONE;
        }
        if((state==WAIT_HARD || state==WAIT_ORDERED || state==WAIT_UNDERRUN) && still()) {
            if(state==WAIT_HARD) {
                settle_check("hard stop");
                for(int a=0;a<N;++a) {
                    const uint64_t after=pins.rises[a]-before[a];
                    require(after<=doubt[a],"more pulses after a hard stop than the doubt");
                    st.after+=after;
                }
                require(core.fault==e::F_NONE,"a fault after a hard stop");
            } else if(state==WAIT_ORDERED) {
                settle_check("ordered stop");
                require(core.fault==e::F_NONE,"a fault after an ordered stop");
            } else {
                settle_check("underrun");
                require(!core.feed && !core.resume(now),"fed again with the underrun fault standing");
                core.clear();
            }
            require(core.resume(now),"resume refused from quiet");
            state=RUN;
        }
        // The next call: on the 250 us grid, later when this one ran long, and late now and then.
        int64_t next=(now/250+1)*250+int64_t(rng.next()%20u);
        if(cfg.stall_per && state==RUN && rng.next()%uint32_t(cfg.stall_per)==0)next+=1+int64_t(rng.next()%uint32_t(cfg.stall_us));
        if(cfg.split)render_until(next);
        now=next;
    }
    void run() {
        require(core.resume(now),"first resume");
        long long guard=0;
        while(state!=DONE) {
            tick();
            require(++guard<cfg.blocks*40+400000,"the run does not end");
        }
        if(!caught) {
            // The ordered stop of the end plays out; then all is still.
            while(!still() || pending) {
                service();oracle();
                const int64_t next=(now/250+1)*250;
                if(cfg.split)render_until(next);
                now=next;require(++guard<cfg.blocks*40+800000,"the end does not come");
            }
            settle_check("end");
            // The pulses statistic: with no hard stop it is what the pins gave, a block
            // thrown away by an underrun or a stop is not in it.
            if(!st.hard)for(int a=0;a<N;++a)require(core.made[a]==pins.rises[a],"the pulses statistic is not what the pins gave");
        }
        st.blocks=core.rendered;st.dropped=core.dropped;st.rests=core.rests;st.dwells=core.dwells;st.brackets=core.brackets;st.turns=pat.turns;
        for(int a=0;a<N;++a)st.pulses+=pins.rises[a];
    }
};
uint16_t* Port::block(int d){return r->words(d);}
void Port::describe(int d,int next){r->desc[d]=next;r->written(d,r->now);}
void Port::link(int d,int next){r->desc[d]=next;}
void Port::fill(int d,uint16_t word) {
    require(d>=0 && d<kDescs && !(word&~(((1u<<N)-1u)<<N)),"a fill with a STEP bit");
    r->written(d,r->now+int64_t(kStopFillUs)*(++r->fills));
    uint16_t* w=r->words(d);for(int i=0;i<kBlockWords;++i)w[i]=word;
}

static Stats run(const Cfg& c){Rig r(c);r.run();require(!r.caught,std::string("fault raised in a clean run: ")+e::fault_text(r.core.fault));return r.st;}
static void show(const char* name,const Stats& s) {
    std::printf("  %-22s blocks %llu pulses %llu turns %llu dwells %llu rests %llu brackets %llu | stops hard %llu ordered %llu between render and link %llu dropped %llu after %llu of doubt %llu | underruns %llu\n",
        name,s.blocks,s.pulses,s.turns,s.dwells,s.rests,s.brackets,s.hard,s.ordered,s.between,s.dropped,s.after,s.doubt,s.underruns);
}

static void clean_runs(long long blocks) {
    Stats all;
    for(int mode=0;mode<=1;++mode) for(uint32_t seed=1;seed<=2;++seed) {
        Cfg c;c.seed=seed+uint32_t(mode)*10;c.mode=mode;c.blocks=blocks;c.mask=seed==1?e::count_mask(1):e::count_mask(2);
        Rig r(c);r.run();
        require(!r.caught && r.core.fault==e::F_NONE,"fault in a clean run");
        require(r.core.underruns==0 && r.core.dropped==0 && r.core.addr_bad==0 && r.core.bracket_bad==0 && r.core.dwell_bad==0,"a clean run with a drop or a bad count");
        require(r.core.dwells>0 && r.core.rests>0,"no dwell was checked");
        require(r.core.addr_n>uint32_t(blocks*9/10),"the address watch saw too few blocks");
        if(mode==0)for(int a=0;a<N;++a)require(r.pins.rises[a]>uint64_t(blocks)*200u,"mode 0 is not near 500 kpps on every axis");
        all.add(r.st);
    }
    show("clean",all);
}
static void stops_between(long long blocks) {
    for(int kind=0;kind<=2;++kind) {
        Cfg c;c.seed=30+uint32_t(kind);c.mode=kind==2?1:0;c.blocks=blocks;c.stop_per=40;c.stop_kind=kind;
        const Stats s=run(c);
        require(s.between>uint64_t(blocks/200) && s.dropped>=s.between,"no stop landed between a render and its link");
        show(kind==0?"hard between":kind==1?"ordered between":"either between",s);
        // Stops at any other time of the service too.
        Cfg o=c;o.seed+=10;o.stop_per=0;o.call_stop_per=60;
        const Stats t=run(o);
        require(t.hard+t.ordered>uint64_t(blocks/400),"no stop between two calls");
        show(kind==0?"hard between calls":kind==1?"ordered between calls":"either between calls",t);
    }
}
// The same stops with the second look taken out: the block rendered before the stop is
// linked after it. The test must catch that.
static void control_no_recheck() {
    for(int kind=0;kind<=1;++kind) {
        Cfg c;c.seed=50+uint32_t(kind);c.blocks=20000;c.stop_per=40;c.stop_kind=kind;c.recheck=false;
        bool thrown=false;std::string why;
        try{run(c);}catch(const std::exception& x){thrown=true;why=x.what();}
        require(thrown,"control: a block linked after a stop was not caught");
        std::printf("  control no second look (%s): caught: %s\n",kind?"ordered":"hard",why.c_str());
    }
}
// The renderer in a context of its own (OPEN 1 2 on the board): the same runs, the same
// stops inside a render, and the control.
static void split_runs(long long blocks) {
    Stats all;
    for(int mode=0;mode<=1;++mode) {
        Cfg c;c.seed=90+uint32_t(mode);c.mode=mode;c.blocks=blocks;c.split=true;
        Rig r(c);r.run();
        require(!r.caught && r.core.fault==e::F_NONE && r.core.underruns==0 && r.core.dropped==0 && r.core.addr_bad==0,"split: a clean run with a fault or a drop");
        require(r.core.dwells>0,"split: no dwell was checked");
        if(mode==0)for(int a=0;a<N;++a)require(r.pins.rises[a]>uint64_t(blocks)*200u,"split: mode 0 is not near 500 kpps on every axis");
        all.add(r.st);
    }
    show("split clean",all);
    for(int kind=0;kind<=2;++kind) {
        Cfg c;c.seed=95+uint32_t(kind);c.mode=kind==2?1:0;c.blocks=blocks;c.split=true;c.stop_per=40;c.stop_kind=kind;c.call_stop_per=kind==2?90:0;
        const Stats s=run(c);
        require(s.between>uint64_t(blocks/200) && s.dropped>=s.between,"split: no stop landed inside a render");
        show(kind==0?"split hard between":kind==1?"split ordered between":"split either",s);
    }
    Cfg u;u.seed=99;u.blocks=blocks;u.split=true;u.stall_per=150;u.mode=1;u.stop_per=50;u.stop_kind=2;
    Rig q(u);q.run();
    require(!q.caught && q.st.underruns>5,"split: underruns with stops");
    show("split underruns, stops",q.st);
    for(int kind=0;kind<=1;++kind) {
        Cfg c;c.seed=101+uint32_t(kind);c.blocks=20000;c.split=true;c.stop_per=40;c.stop_kind=kind;c.recheck=false;
        bool thrown=false;std::string why;
        try{run(c);}catch(const std::exception& x){thrown=true;why=x.what();}
        require(thrown,"split control: a block linked after a stop was not caught");
        std::printf("  split control no second look (%s): caught: %s\n",kind?"ordered":"hard",why.c_str());
    }
}
static e::Down good_down();
// The books a handler copies while the service publishes (Published).
static void published_books() {
    struct B {uint32_t v[64];};
    e::Published<B> p;
    uint32_t n=0;
    auto publish=[&]{B& b=p.open();++n;for(uint32_t& x:b.v)x=n;p.close();};
    auto whole=[](const B& b){for(uint32_t x:b.v)if(x!=b.v[0])return false;return true;};
    publish();
    B out;
    require(p.read(out) && whole(out) && out.v[0]==1,"a quiet read");
    // The handler is half way through its copy when the service publishes k times.
    for(int k=1;k<=5;++k) {
        int calls=0;
        const bool ok=p.read(out,[&](B& o,const B& c){
            for(int i=0;i<32;++i)o.v[i]=c.v[i];
            if(calls++==0)for(int j=0;j<k;++j)publish();
            for(int i=32;i<64;++i)o.v[i]=c.v[i];
        });
        require(ok && whole(out),"a read with publications in the middle of the copy");
        require(k<2 || calls>=2,"two publications in a copy must cost a second try");
        require(k==1?out.v[0]==n-1:out.v[0]==n,"one publication leaves the copy being read alone; after more the read gives the last one");
    }
    // The service never stops publishing: the read says so.
    const bool never=p.read(out,[&](B& o,const B& c){for(int i=0;i<32;++i)o.v[i]=c.v[i];publish();publish();for(int i=32;i<64;++i)o.v[i]=c.v[i];});
    require(!never,"a copy torn in every try was given as whole");
    // A publication is under way (open, not closed): the copy named is the other one, whole.
    {B& b=p.open();b.v[0]=~0u;B o2;int calls=0;
     const bool ok=p.read(o2,[&](B& o,const B& c){o=c;++calls;});
     require(ok && whole(o2) && calls==1,"the copy not being written is whole");
     for(uint32_t& x:b.v)x=++n;p.close();}
    publish();
    // Control: the copy as build 18 made it (no count) is torn by two publications.
    {const uint32_t i=p.at.load();const B& c=p.copy[i];B o;
     for(int k=0;k<32;++k)o.v[k]=c.v[k];
     publish();publish();
     for(int k=32;k<64;++k)o.v[k]=c.v[k];
     require(!whole(o),"control: the copy without the count was not torn");}
    // Before the first publication: a read gives the value-initialised copy (all zero), whatever the
    // memory held before the books were made there (here: bytes that are not one 32-bit word repeated).
    {alignas(e::Published<B>) unsigned char raw[sizeof(e::Published<B>)];
     for(size_t i=0;i<sizeof raw;++i)raw[i]=uint8_t(i*7u+1u);
     e::Published<B>* f=new(raw) e::Published<B>();
     B o;for(uint32_t& x:o.v)x=~0u;
     require(f->read(o) && whole(o) && o.v[0]==0,"a read before the first publication is not the zero copy");
     f->~Published();}
    // Two threads: every read that says whole is whole. The reads start before the writer's first
    // publication. A failed check stops the writer before it is reported (not std::terminate).
    {e::Published<B> q;std::atomic<bool> go{true};
     std::thread w([&]{uint32_t m=0;while(go.load()){B& b=q.open();++m;for(uint32_t& x:b.v)x=m;q.close();}});
     unsigned long good=0,torn=0;
     try {
         for(int i=0;i<200000;++i){B o;if(q.read(o)){require(whole(o),"a torn copy given as whole (two threads)");++good;}else ++torn;}
     } catch(...) {go.store(false);w.join();throw;}
     go.store(false);w.join();
     std::printf("  published books: %lu whole reads, %lu refused, none torn (writer in another thread)\n",good,torn);}
    e::Down d=good_down();d.torn=1;
    const e::DownVerdict v=e::judge(d);
    require(v.judged && !v.whole && !v.ok,"a down record with torn books is not ok");
}
static void underruns() {
    Cfg c;c.seed=60;c.blocks=30000;c.stall_per=150;c.stall_us=20000;c.mode=1;
    Rig r(c);r.run();
    require(!r.caught,"an underrun asked for a hard stop");
    require(r.st.underruns>20 && r.core.underruns>=r.st.underruns,"too few underruns");
    require(r.core.bracket_bad==0 && r.core.dwell_bad==0 && r.core.addr_bad==0,"a bad count or address in the underrun run");
    show("underruns",r.st);
    // With stops on top.
    Cfg d=c;d.seed=61;d.stop_per=50;d.stop_kind=2;d.call_stop_per=90;
    Rig q(d);q.run();
    require(!q.caught && q.st.underruns>5 && q.st.between>20,"underruns with stops");
    show("underruns and stops",q.st);
}
static void controls_caught() {
    // A counter of the set that reads one more than the pins gave: the fault names the axis.
    for(int set=1;set<=2;++set) for(int k=0;k<e::kCounters;++k) {
        Cfg c;c.seed=70+uint32_t(k);c.blocks=20000;c.mask=e::count_mask(set);c.miscount=e::kCountSet[set][k];
        Rig r(c);
        bool oracle_only=false;
        try{r.run();}catch(const std::exception&){oracle_only=true;}
        require(!oracle_only,"control: the run failed before the engine raised the fault");
        require(r.caught && (r.core.fault==e::F_DWELL || r.core.fault==e::F_BRACKET) && r.core.bad_axis==c.miscount,"control: a counter one off was not caught");
        require(r.core.bad_count==r.core.bad_lo+1 || r.core.fault==e::F_BRACKET,"control: the figures of the disagreement");
        require(r.core.stops==1 && !r.core.feed,"control: the fault did not stop the stream");
        // An axis that is not counted in this run is not seen: the other set has it.
        Cfg o=c;o.mask=e::count_mask(set)^0x3fu;
        Rig q(o);q.run();
        require(!q.caught && q.core.fault==e::F_NONE,"control: an axis outside the set was judged");
    }
    Cfg c;c.seed=80;c.blocks=20000;c.addr_wrong=true;
    Rig r(c);r.run();
    require(r.caught && r.core.fault==e::F_ADDR && r.core.addr_bad==1 && r.core.stops==1,"control: an address that fits no bound was not caught");
    std::printf("  controls: counter one off caught on each of the six axes in its set; address caught\n");
}

// -- Pieces ---------------------------------------------------------------------------
static void fold_counts() {
    e::Rng rng(7);
    const int K=e::kCountLimit;
    for(int span=1;span<=16383;span=span*3+1) {
        long long truth=0,sum=0;int raw=0,last=0;
        for(int i=0;i<200000;++i) {
            const int s=int(rng.next()%uint32_t(2*span+1))-span;
            truth+=s;raw+=s;
            if(raw>=K)raw-=K;else if(raw<=-K)raw+=K;      // the counter returns to zero at a limit
            sum+=e::fold(raw,last);last=raw;
        }
        require(sum==truth,"fold of the counter");
    }
    require(e::fold(5,32760)==12 && e::fold(-5,-32760)==-12 && e::fold(100,90)==10 && e::fold(-16383,0)==-16383 && e::fold(16383,0)==16383,"fold at the limits");
    require(e::count_mask(1)==0x0eu && e::count_mask(2)==0x31u && (e::count_mask(1)|e::count_mask(2))==0x3fu && e::count_mask(0)==0,"the two sets cover the six axes");
}
static void pattern_targets() {
    for(uint32_t seed=1;seed<=4;++seed) {
        e::Pattern p(seed,0);
        int64_t t[N]={},was[N]={};
        long long moving=0,standing=0,run=0,shortest=LLONG_MAX;
        for(int i=0;i<400000;++i) {
            for(int a=0;a<N;++a)was[a]=t[a];
            p.step(t);
            int moved=0;
            for(int a=0;a<N;++a){const int64_t d=t[a]-was[a];require(d==0 || d==kCap || d==-kCap,"mode 0 step");if(d)++moved;}
            require(moved==0 || moved==N,"mode 0: all six move or all six stand");
            if(moved){++moving;if(run){if(run<shortest)shortest=run;run=0;}} else {++standing;++run;}
        }
        require(p.dwells>100 && p.turns>1000 && p.segments>100,"mode 0: reversals and dwells");
        require(shortest>=24 && standing*10<moving*2,"mode 0: dwell length and share");
        p.land();for(int a=0;a<N;++a)was[a]=t[a];
        p.step(t);for(int a=0;a<N;++a)require(t[a]==was[a],"land");
    }
}
static e::Down good_down() {
    e::Down d;std::memset(&d,0,sizeof d);
    d.magic=e::kDownMagic;d.stage=2;d.kind=e::K_PANIC;d.hooked=1;d.live=1;d.feeding=1;d.set=1;d.blocks=1000;
    for(int a=0;a<N;++a){d.linked[a]=1000*(a+1);d.retired[a]=d.linked[a]-600;d.lo[a]=d.retired[a]-100;d.hi[a]=d.linked[a];d.doubt[a]=700;}
    for(int k=0;k<e::kCounters;++k) {
        const int axis=e::kCountSet[1][k];
        d.hw[k]=uint32_t(k+1);d.last[k]=32700;d.total[k]=d.retired[axis];
        d.p1[k+1]=d.p2[k+1]=d.b1[k+1]=d.b2[k+1]=233;      // 300 more since the last poll, over the limit
    }
    d.p1[0]=d.p2[0]=7;d.b1[0]=d.b2[0]=7;
    d.inhibit=1;d.boot_inhibit=1;d.step_sel=0x3f;d.boot_clk=1;d.boot_sel=0x3f;d.sel_after=0xfff;d.released=1;
    return d;
}
static void down_record() {
    e::Down d=good_down();
    e::DownVerdict v=e::judge(d);
    require(v.judged && v.ok && v.inhibit && v.pads && v.still && v.inside && v.released && v.doubt,"a good down record");
    require(v.count[0]==d.retired[1]+300 && v.count[2]==d.retired[3]+300,"count of a down record over the limit of the counter");
    d=good_down();d.p2[2]=234;v=e::judge(d);require(v.judged && !v.still && !v.ok,"a counter that moved in the handler");
    d=good_down();d.b2[3]=240;v=e::judge(d);require(!v.still && !v.ok,"a counter that moved by the boot");
    d=good_down();d.boot_clk=0;d.b1[1]=d.b2[1]=0;d.b1[2]=d.b2[2]=0;d.b1[3]=d.b2[3]=0;v=e::judge(d);require(v.still && v.ok,"counters cleared by the reset are not judged");
    d=good_down();d.hi[2]=d.retired[2]+299;v=e::judge(d);require(!v.inside && !v.ok,"a count beyond L");
    d=good_down();d.lo[1]=d.retired[1]+301;v=e::judge(d);require(!v.inside,"a count below the bracket");
    d=good_down();d.inhibit=3;v=e::judge(d);require(!v.inhibit && !v.ok,"inhibit not asserted in the handler");
    d=good_down();d.boot_inhibit=0;v=e::judge(d);require(!v.inhibit,"inhibit not asserted at the boot");
    d=good_down();d.step_sel=0x1f;v=e::judge(d);require(!v.pads && !v.ok,"a STEP pad left on the stream");
    d=good_down();d.sel_after=0xffe;v=e::judge(d);require(!v.released && !v.ok,"a pad not released at the boot");
    d=good_down();d.released=0;v=e::judge(d);require(!v.released,"no release");
    d=good_down();d.live=0;v=e::judge(d);require(!v.doubt && !v.ok,"no doubt to report");
    d=good_down();d.stage=1;v=e::judge(d);require(!v.judged && !v.ok,"a record the boot did not complete");
    d=good_down();d.hooked=0;v=e::judge(d);require(!v.judged,"a record no handler wrote");
    d=good_down();d.magic=0;v=e::judge(d);require(!v.judged,"no record");
}
static void settings_gate() {
    e::Gate g;
    require(g.idle() && g.enter() && !g.idle(),"no stream: a write is taken");
    g.hold(1);
    require(!g.idle() && !g.enter(),"a stream waits for the write under way, and a new one is refused");
    g.leave();
    require(g.idle() && !g.enter() && g.idle() && g.refused.load()==2 && g.passed.load()==1,"refused writes leave nothing behind");
    g.hold(2);g.release(1);
    require(!g.enter(),"the other holder still has the LCD");
    g.bypass.store(true);
    require(g.enter(),"the control passes");
    g.leave();g.bypass.store(false);
    g.release(2);
    require(g.enter() && g.passed.load()==3 && g.refused.load()==3,"released: writes again");
    g.leave();
    require(g.idle(),"idle at the end");
}
static void grammar() {
    e::Command c;
    require(e::parse("?",c) && c.verb==e::E_STATUS,"ENG?");
    require(e::parse(" RESULT?",c) && c.verb==e::E_RESULT && e::parse(" LAST?",c) && c.verb==e::E_LAST,"reads");
    require(e::parse(" OPEN 1",c) && c.verb==e::E_OPEN && c.a[0]==1 && c.a[1]==0,"OPEN 1");
    require(e::parse(" OPEN 2 1",c) && c.a[0]==2 && c.a[1]==1 && e::parse(" OPEN 1 2",c) && c.a[1]==2,"OPEN 2 1, OPEN 1 2");
    require(!e::parse(" OPEN",c) && !e::parse(" OPEN 0",c) && !e::parse(" OPEN 3",c) && !e::parse(" OPEN 1 4",c) && !e::parse(" OPEN 1 0 0",c),"OPEN refused");
    require(e::parse(" OPEN 1 3",c) && c.a[1]==3 && e::where_split(2) && e::where_split(3) && !e::where_split(0) && !e::where_split(1),"OPEN 1 3: the render task as build 19 had it");
    require(e::parse(" TASKS?",c) && c.verb==e::E_TASKS && e::admit(e::E_TASKS,false,false,true,true,false)==e::R_OK,"TASKS? is a read");
    require(e::parse(" RUN 60 7",c) && c.verb==e::E_RUN && c.a[0]==60 && c.a[1]==7 && c.a[2]==0,"RUN");
    require(e::parse(" RUN 900 7 1",c) && c.a[2]==1 && !e::parse(" RUN 0 7",c) && !e::parse(" RUN 60",c) && !e::parse(" RUN 60 0",c) && !e::parse(" RUN 60 7 2",c),"RUN arguments");
    require(e::parse(" STOPS 1000 3",c) && c.verb==e::E_STOPS && c.a[2]==0 && e::parse(" STOPS 1000 3 2",c) && c.a[2]==2 && !e::parse(" STOPS 1000 3 3",c),"STOPS");
    require(e::parse(" STOPS 1000 3 2",c) && c.a[3]==0 && e::parse(" STOPS 1000 3 2 1",c) && c.a[3]==1 && e::parse(" STOPS 1000 3 0 2",c) && c.a[3]==2 && !e::parse(" STOPS 1000 3 2 3",c) && !e::parse(" STOPS 1000 3 2 1 0",c),"STOPS from");
    require(e::parse(" RUN 60 7 0",c) && c.a[3]==0 && e::parse(" RUN 60 7 0 3",c) && c.a[3]==3 && e::parse(" RUN 60 7 1 7",c) && c.a[3]==7 && e::parse(" RUN 60 7 0 5",c),"RUN load");
    require(!e::parse(" RUN 60 7 0 8",c) && !e::parse(" RUN 60 7 0 4",c) && !e::parse(" RUN 60 7 0 6",c) && !e::parse(" RUN 60 7 0 1 1",c),"RUN load refused: past the gate only with writes");
    // load, store open, asked, written, refused
    require(e::run_load_ok(0,false,0,0,0) && e::run_load_ok(2,false,0,0,0),"a run without writes asks nothing of them");
    require(e::run_load_ok(1,true,50,0,50) && !e::run_load_ok(1,true,50,1,49) && !e::run_load_ok(1,true,50,0,49) && !e::run_load_ok(1,true,0,0,0) && !e::run_load_ok(3,false,50,0,50),"through the gate every write is refused, and some were asked");
    require(e::run_load_ok(5,true,50,50,0) && !e::run_load_ok(5,true,0,0,0),"past the gate the stream alone is judged");
    require(e::stops_from_ok(0,0,0) && e::stops_from_ok(1,0,3) && !e::stops_from_ok(1,0,0) && !e::stops_from_ok(2,1,3),"a stop from another context must have fallen between a render and its link");
    require(e::parse(" STALL 100 3",c) && c.verb==e::E_STALL && !e::parse(" STALL 100",c),"STALL");
    require(e::parse(" PANIC REBOOT 5",c) && c.verb==e::E_PANIC && c.a[0]==5,"PANIC");
    require(e::parse(" HANG REBOOT 5",c) && c.verb==e::E_HANG && e::parse(" WDT REBOOT 5",c) && c.verb==e::E_WDT && e::parse(" RESET REBOOT 5",c) && c.verb==e::E_RESET,"downs");
    require(!e::parse(" PANIC",c) && !e::parse(" PANIC 5",c) && !e::parse(" RESET REBOOT",c) && !e::parse(" HANG REBOOT 5 x",c),"a down without REBOOT and a seed");
    require(e::parse(" CLOSE",c) && c.verb==e::E_CLOSE && e::parse(" STOP",c) && c.verb==e::E_STOP,"CLOSE, STOP");
    require(!e::parse("",c) && !e::parse("X",c) && !e::parse(" FOO",c) && !e::parse(" RUN 60 7 extra",c) && !e::parse(" CLOSE 1",c) && !e::parse("? ",c),"not a command");
    // hold, open, busy, probe, dry
    require(e::admit(e::E_STATUS,false,false,true,true,false)==e::R_OK && e::admit(e::E_LAST,false,false,false,false,false)==e::R_OK,"reads are always taken");
    require(e::admit(e::E_OPEN,false,false,false,false,true)==e::R_NO_HOLD,"no hold");
    require(e::admit(e::E_OPEN,true,false,true,false,true)==e::R_BUSY && e::admit(e::E_STOP,true,true,true,false,true)==e::R_OK,"busy");
    require(e::admit(e::E_OPEN,true,false,false,true,true)==e::R_PROBE && e::admit(e::E_OPEN,true,true,false,false,true)==e::R_OPEN,"OPEN twice or over the probe");
    require(e::admit(e::E_OPEN,true,false,false,false,false)==e::R_DRY && e::admit(e::E_OPEN,true,false,false,false,true)==e::R_OK,"OPEN only dry");
    const e::Verb tests[]={e::E_RUN,e::E_STOPS,e::E_STALL,e::E_PANIC,e::E_HANG,e::E_WDT,e::E_RESET};
    for(e::Verb v:tests) {
        require(e::admit(v,true,false,false,false,true)==e::R_NOT_OPEN && e::admit(v,true,true,false,false,false)==e::R_DRY && e::admit(v,true,true,false,false,true)==e::R_OK,"a test only open and dry");
        require(e::admit(v,true,true,true,false,true)==e::R_BUSY && e::admit(v,false,true,false,false,true)==e::R_NO_HOLD,"a test only with the hold and nothing running");
    }
    require(e::admit(e::E_CLOSE,true,false,false,false,false)==e::R_OK,"CLOSE");
    for(int r=e::R_NO_HOLD;r<=e::R_DRY;++r)require(*e::refusal_text(e::Refusal(r))!=0,"refusal text");
    for(int f=0;f<=e::F_FILL;++f)require(*e::fault_text(f)!=0,"fault text");
    require(std::strstr(e::fault_text(e::F_DWELL),"disagreement between booked count and pin pulse counter")!=nullptr,"the words of a count fault");
}

// Build 29 (build 27's test, now for every counted lane): each pin counter returns to zero at
// +-30000 (its limits); the stream engine folds its raw reads at that limit. Random walks with up
// to 14999 pulses between two reads, the swing walks out to +-40972 and back, and the edges.
static void fold_pin() {
    const int K=r14m0::kPinCountLimit;
    require(K==30000,"the limit of the pin counters");
    // The register as the chip has it: it counts one pulse at a time and returns to zero when it
    // reaches either limit, so its value depends on the way it went (29999 up, -1 back down).
    struct Reg {int raw=0;void add(long long s,int K){while(s>0){--s;if(++raw>=K)raw=0;}while(s<0){++s;if(--raw<=-K)raw=0;}}};
    e::Rng rng(29);
    for(int span=1;span<=14999;span=span*3+1) {
        long long truth=0,sum=0;int last=0;Reg reg;
        for(int i=0;i<20000;++i) {
            const int s=int(rng.next()%uint32_t(2*span+1))-span;
            truth+=s;reg.add(s,K);const int raw=reg.raw;
            sum+=e::fold_at(raw,last,K);last=raw;
        }
        require(sum==truth,"fold of a pin counter, span "+std::to_string(span));
    }
    for(long long goal:{41000LL,-41000LL,40972LL,-40972LL,31250LL,-31250LL,30000LL,-30000LL,29999LL,30001LL,-30001LL}) for(int step:{1,5,250,4500}) {
        long long truth=0,sum=0;int last=0;Reg reg;
        auto go=[&](long long to){while(truth!=to){long long d=to-truth;if(d>step)d=step;if(d<-step)d=-step;truth+=d;reg.add(d,K);const int raw=reg.raw;sum+=e::fold_at(raw,last,K);last=raw;require(sum==truth,"walk");}};
        go(goal);require(sum==goal,"out to "+std::to_string(goal));go(-goal);require(sum==-goal,"across to "+std::to_string(-goal));go(0);require(sum==0 && last==0,"back home");
    }
    require(e::fold_at(0,29999,K)==1 && e::fold_at(29999,0,K)==-1 && e::fold_at(0,-29999,K)==-1 && e::fold_at(-29999,0,K)==1,"fold at the limits");
    require(e::fold_at(14999,0,K)==14999 && e::fold_at(-14999,0,K)==-14999 && e::fold_at(15001,0,K)==-14999,"half the range");
    require(e::fold(5,32760)==12,"fold of the dry test-pad counters unchanged");
}
int main(int argc,char** argv) {
    long long blocks=40000;
    for(int i=1;i+1<argc;++i)if(!std::strcmp(argv[i],"--long"))blocks=std::atoll(argv[i+1]);
    try {
        fold_counts();
        fold_pin();
        pattern_targets();
        down_record();
        grammar();
        settings_gate();
        clean_runs(blocks);
        stops_between(blocks);
        control_no_recheck();
        underruns();
        split_runs(blocks);
        published_books();
        controls_caught();
    } catch(const std::exception& x) {
        std::printf("FAIL: %s\n",x.what());
        return 1;
    }
    std::printf("r14 stream engine: ok (%lld checks)\n",checks);
    return 0;
}
