// Stream engine ("engine 1", DESIGN-STREAM-ENGINE.md), stage S2: what the service of the engine
// does with the chain and the renderer of R14StreamModel.h, as plain arithmetic, so the PC
// tests run the same code as the board. No hardware and no ESP-IDF here.
//   Core<Port>   one service call in its steps (begin, next, render, commit, finish), the two
//                stops, the underrun, the descriptor address and the pin counters against
//                the books. Port is what stores: block(d), describe(d,next), fill(d,word),
//                link(d,next) (the LCD transport on the board, a model of the DMA on the PC).
//   Pattern      the targets of the dry runs: six axes at 500 kpps with reversals and dwells.
//   fold()       the pin counters (they return to zero at +-32767).
//   Down, judge  what a panic, hang, watchdog or restart leaves behind and how it is judged.
//   parse        the commands after "COM:PRB ENG".
// The lock is the caller's: every call of Core is made with it held, render() alone without.
// A stop may come from another core or task than the service at any time it has the lock.
// The service renders a block with the lock free, so a stop can land between the render and
// the link: commit() looks at the feed and at the count of stops again, with the lock held,
// and a block rendered before a stop is thrown away, not linked.
#pragma once
#include "R14StreamModel.h"
#include "R14ProbeModel.h"      // eof_window, free_other, Rng, the words of the grammar
#include "R14EStopPause.h"      // build 47: the cut of an E-stop hard stop
#include <atomic>
#include <cstdint>
#include <cstring>

namespace r14engine {
using r14stream::kAxes;
using r14stream::kRing;
typedef r14stream::Chain<kAxes> Chain;
typedef r14stream::Renderer<kAxes> Render;
typedef r14probe::Rng Rng;

// -- Pin counters ---------------------------------------------------------------------
// The chip has four counters; one belongs to axis 0 for good (R14Commission.cpp) and is
// left alone. The other three count one set of axes, as COM:PADSEL has them: set 1 = axes
// 1 2 3, set 2 = axes 4 5 0. Two runs cover the six.
constexpr int kCounters=3;
constexpr int kCountLimit=32767;
constexpr int8_t kCountSet[3][kCounters]={{-1,-1,-1},{1,2,3},{4,5,0}};
inline uint32_t count_mask(int set){uint32_t m=0;if(set>=1 && set<=2)for(int k=0;k<kCounters;++k)m|=1u<<kCountSet[set][k];return m;}
// The step of a counter between two reads. It returns to zero at +-kCountLimit, so a read
// that is more than half the range from the last one has passed a limit. Right while fewer
// than 16383 pulses come between two reads (32 ms at 500 kpps).
inline int32_t fold_at(int raw,int last,int limit) {
    int d=raw-last;
    if(d>limit/2)d-=limit;
    else if(d<-(limit/2))d+=limit;
    return d;
}
inline int32_t fold(int raw,int last){return fold_at(raw,last,kCountLimit);}
// Build 29: every counted lane of a stream of the motors (axis 0's unit and the COM:PADSEL units)
// returns to zero at +-30000 and is folded with fold_at(raw,last,r14m0::kPinCountLimit).

// -- The service ----------------------------------------------------------------------
enum Fault {F_NONE=0,F_UNDERRUN,F_ADDR,F_BRACKET,F_DWELL,F_DRY,F_FILL};
inline const char* fault_text(int f) {
    return f==F_NONE?"none":f==F_UNDERRUN?"underrun":f==F_ADDR?"address against time bound":
           f==F_BRACKET?"disagreement between booked count and pin pulse counter (bracket)":
           f==F_DWELL?"disagreement between booked count and pin pulse counter (dwell)":
           f==F_DRY?"dry rule":f==F_FILL?"first fill of a hard stop":"?";
}
// The pin counter read between t1 and t2 against the books: a block surely over at t1 has
// given all its pulses, a block possibly begun at t2 and not surely over at t1 any part of
// them. (Chain::bounds is the same for one instant.)
inline void bracket(const Chain& c,int64_t t1,int64_t t2,int64_t lo[kAxes],int64_t hi[kAxes]) {
    for(int a=0;a<kAxes;++a)lo[a]=hi[a]=c.retired[a];
    for(int i=0;i<kRing;++i) {
        const Chain::Block& b=c.block[i];
        if(!b.used || b.staged)continue;
        if(c.over(b,t1)){for(int a=0;a<kAxes;++a){lo[a]+=Chain::net(b,a);hi[a]+=Chain::net(b,a);}}
        else if(c.start(b.lo)<=t2){for(int a=0;a<kAxes;++a){lo[a]-=b.neg[a];hi[a]+=b.pos[a];}}
    }
}
// One block on its way through a service call.
struct Ticket {int d;int32_t n[kAxes];uint16_t pos[kAxes],neg[kAxes],dir;};

template<class Port> struct Core {
    Port* port;
    Chain chain;Render ren;
    bool feed;
    bool recheck;                // false only in the control of the PC test: link whatever was rendered
    r14stream::Handoff hand;     // the one rule for a block rendered outside the lock (R14StreamModel.h), as the probe has it
    int64_t staged_at;           // when the first block of a staged chain was complete
    uint64_t made[kAxes];        // pulses of the blocks linked or staged and not thrown away since
    int fault;                   // the first one; resume() is refused until clear()
    int64_t target[kAxes];
    int addr;int64_t addr_at;
    uint32_t seen_missed;
    bool resting;
    uint32_t doubt[kAxes];       // of the last hard stop
    // Counts since start().
    uint64_t rendered,rests,brackets;
    uint32_t dropped,underruns,stops,halts,dwells,bracket_bad,dwell_bad,addr_n,addr_one,addr_bad,first_bad;
    int32_t bad_axis;int64_t bad_count,bad_lo,bad_hi;      // the first disagreement

    explicit Core(Port* p=nullptr):port(p),recheck(true){start(0,0,-1);}
    // The pins stand at `dir`, both idle buffers hold that word, the hardware loops in idle X,
    // slot 0 starts at origin. now_addr: the descriptor the address register names now.
    void start(int64_t origin,uint16_t dir,int now_addr) {
        chain.reset(origin,r14stream::kGuardUs,r14stream::kSettleUs,dir);ren.reset(dir);
        feed=false;hand=r14stream::Handoff();staged_at=origin;fault=F_NONE;addr=now_addr;addr_at=origin;seen_missed=0;resting=true;
        for(int a=0;a<kAxes;++a){target[a]=0;doubt[a]=0;made[a]=0;}
        rendered=rests=brackets=0;
        dropped=underruns=stops=halts=dwells=bracket_bad=dwell_bad=addr_n=addr_one=addr_bad=first_bad=0;
        bad_axis=-1;bad_count=bad_lo=bad_hi=0;
    }
    void apply(const r14stream::Ops& o,int from=0) {
        for(int i=from;i<o.fills;++i)port->fill(o.fill[i].desc,o.fill[i].word);
        for(int i=0;i<o.patches;++i)port->link(o.patch[i].desc,o.patch[i].next);
    }
    void raise(int f){if(!fault)fault=f;}
    void hold_targets(){for(int a=0;a<kAxes;++a)target[a]=chain.planned[a];}
    // The pulses of the blocks the chain holds (linked or staged), added to h.
    void held(uint64_t h[kAxes]) const {
        for(int i=0;i<kRing;++i){const Chain::Block& b=chain.block[i];if(b.used)for(int a=0;a<kAxes;++a)h[a]+=uint64_t(b.pos[a])+uint64_t(b.neg[a]);}
    }
    // The chain ran out while it was fed (design 4.5): a fault. What is staged is thrown
    // away (P = L), nothing is linked until clear() and resume().
    void underrun() {
        ++underruns;raise(F_UNDERRUN);
        uint64_t was[kAxes]={},is[kAxes]={};
        held(was);
        feed=false;hand.cut();chain.discard();hold_targets();
        held(is);
        for(int a=0;a<kAxes;++a)made[a]-=was[a]-is[a];      // the staged blocks never play
    }
    // First step of a service call. d: the descriptor address, read between t1 and t2 as the
    // counters were (count[a] for the axes of mask). True: a fault was raised in this call
    // that asks for the hard stop (the caller makes it, the inhibit first).
    bool begin(int d,int64_t t1,int64_t t2,const int64_t count[kAxes],uint32_t mask) {
        const int was=fault;
        // The address against the time bound (design 2.7); it cuts the bound.
        if(d!=addr) {
            int64_t lo=0,hi=0;
            if(r14probe::eof_window(chain,d,addr_at,t2,lo,hi) && chain.narrow(d,lo,hi)){++addr_n;if(lo==hi)++addr_one;}
            else {++addr_bad;raise(F_ADDR);}
            addr=d;
        }
        addr_at=t1;
        // The counters against the books: the bracket always, the exact count in a dwell.
        int64_t lo[kAxes],hi[kAxes];
        bracket(chain,t1,t2,lo,hi);++brackets;
        const bool rest=chain.at_rest(t1);
        for(int a=0;a<kAxes;++a) {
            if(!((mask>>a)&1u))continue;
            const bool out=count[a]<lo[a] || count[a]>hi[a],off=rest && count[a]!=chain.linked[a];
            if(!out && !off)continue;
            if(out)++bracket_bad;else ++dwell_bad;
            if(bad_axis<0){bad_axis=a;bad_count=count[a];bad_lo=out?lo[a]:chain.linked[a];bad_hi=out?hi[a]:chain.linked[a];}
            raise(out?F_BRACKET:F_DWELL);
        }
        if(rest){++rests;if(!resting && chain.live)++dwells;}
        resting=rest;
        r14stream::Patch p;
        if(chain.maintain(t2,&p))port->link(p.desc,p.next);
        if(chain.missed!=seen_missed){seen_missed=chain.missed;if(feed)underrun();}
        return fault!=was && fault!=F_UNDERRUN;
    }
    // The block to render next and its counts, or false: nothing to render now. stage.step()
    // moves the targets on by one block.
    template<class Stage> bool next(int64_t now,Stage& stage,Ticket& t) {
        if(!feed || (chain.live?chain.ahead(now)>=chain.want():chain.staged>=chain.want()))return false;
        const int d=r14probe::free_other(chain,addr);
        if(d<0)return false;
        if(hand.begin())ren.restore(chain.dir_planned);
        stage.step(target);
        r14stream::plan(target,chain,ren,t.n);
        t.d=d;
        return true;
    }
    // Blocks are wanted now (the service wakes a renderer of the other core on this).
    bool wants(int64_t now) const {return feed && (chain.live?chain.ahead(now)<chain.want():chain.staged<chain.want());}
    // Without the lock: the block is free, nothing reads it, and no stop writes to it.
    void render(Ticket& t){t.dir=ren.render(port->block(t.d),t.n,t.pos,t.neg);}
    // Links the rendered block, unless a stop came since next(): then it is thrown away (it is
    // in no book) and the renderer goes back to the DIR of the chain. True: linked or staged.
    bool commit(int64_t now,const Ticket& t) {
        const bool stands=hand.end(feed);
        if(recheck && !stands){++dropped;return false;}
        r14stream::Ops ops;
        const bool live=chain.live;
        port->describe(t.d,chain.idle);
        if(!chain.link(now,t.d,t.pos,t.neg,t.dir,ops)){++dropped;hand.stale=true;return false;}
        apply(ops);++rendered;
        for(int a=0;a<kAxes;++a)made[a]+=uint64_t(t.pos[a])+uint64_t(t.neg[a]);
        if(!chain.live && chain.staged==1)staged_at=now;
        if(chain.missed!=seen_missed){seen_missed=chain.missed;if(live && feed)underrun();}      // too late for the link of the tail
        return true;
    }
    // Last step: a staged chain is entered only by a call that rendered nothing.
    void finish(int64_t now,bool rendered_any) {
        r14stream::Ops ops{};        // as in finish_split
        if(!rendered_any && !chain.live && chain.staged && (!feed || chain.staged>=chain.want()) && chain.enter(now,ops))apply(ops);
    }
    // The same with the renderer in another context than the service (a task of core 1): the
    // call cannot know that nothing was rendered, so a staged chain is entered kEditLeadUs
    // or more after its first block was complete (as the probe does with OPEN option 8).
    void finish_split(int64_t now) {
        r14stream::Ops ops{};        // all of it set: the compiler cannot see that enter() fills what apply() reads
        if(!chain.live && chain.staged && (!feed || chain.staged>=chain.want()) && now-staged_at>=r14stream::kEditLeadUs && chain.enter(now,ops))apply(ops);
    }
    // Ordered stop: the targets stand where the plan is, nothing more is rendered; what is
    // linked or staged plays out. A block being rendered is thrown away (the cut: feeding
    // may be on again before that block comes to its link).
    void halt() {hold_targets();feed=false;if(hand.busy)hand.cut();++halts;}
    // Hard stop (design 4.4). The caller has written the inhibit, read `now` and stored the
    // fill of the nearest block, first = Chain::nearest(now) (kStopFillUs). Returns the
    // blocks cleared; doubt[] is what may still reach the pins.
    int stop(int64_t now,int first,int why) {
        r14stream::Ops ops;
        uint64_t was[kAxes]={},is[kAxes]={};
        held(was);
        const int n=chain.revoke(now,ops,doubt);
        held(is);
        for(int a=0;a<kAxes;++a)made[a]-=was[a]-is[a];      // the blocks cleared; the doubt stays counted
        const bool ok=n?(first>=0 && ops.fills>0 && ops.fill[0].desc==first):first<0;
        if(!ok){++first_bad;raise(F_FILL);}
        apply(ops,ok && ops.fills?1:0);
        feed=false;hand.cut();++stops;hold_targets();
        if(why)raise(why);
        return n;
    }
    // Build 47: the cut of a hard stop (r14pause::Cut): every block of the chain that plays or played (after the revoke the
    // revoked ones hold no pulse) and the blocks retired in the last few ms, classed by their slots against the window
    // [t_ok - lead, t_stop + kGateLagUs]. Call right after stop(), with the lock held.
    // Build 47b (work backward to the count): the raw schedule is handed over (r14pause::Raw) and the commission side
    // classes it with its own setting of D (r14pause::cut_of).
    void played(int64_t t_ok,int64_t t_stop,bool pad,int64_t t_edge,r14pause::Raw& r) const {
        r=r14pause::Raw{};r.have=true;r.pad=pad;r.t_ok=t_ok;r.t_stop=t_stop;
        r.have_edge=pad && t_edge>0 && t_edge<=t_stop && t_stop-t_edge<5000;r.t_edge=r.have_edge?t_edge:0;
        for(int i=0;i<kRing;++i) {
            const Chain::Block& b=chain.block[i];
            if(!b.used || b.staged)continue;
            r14pause::Played p;p.t0=chain.start(b.lo);p.t1=chain.start(b.hi+1);
            for(int a=0;a<kAxes;++a){p.pos[a]=b.pos[a];p.neg[a]=b.neg[a];}
            r.put(p);
        }
        for(int k=0;k<chain.past_n;++k) {
            const Chain::Past& q=chain.past[k];
            r14pause::Played p;p.t0=q.t0;p.t1=q.t1;
            for(int a=0;a<kAxes;++a){p.pos[a]=q.pos[a];p.neg[a]=q.neg[a];}
            r.put(p);
        }
    }
    // Feeding again: only from quiet, with no fault standing. False: refused.
    bool resume(int64_t now) {
        if(fault || feed || chain.live || chain.restore>=0 || !chain.quiet(now))return false;
        seen_missed=chain.missed;hold_targets();feed=true;
        return true;
    }
    void clear(){fault=F_NONE;bad_axis=-1;}
    bool landed() const {for(int a=0;a<kAxes;++a)if(chain.planned[a]!=target[a])return false;return true;}
};

// -- Targets of the dry runs ----------------------------------------------------------
// step() moves the targets by one block.
//   mode 0  every axis at the cap (250 a block, 500 kpps) in its own direction for 200..2000
//           blocks, each turning with one chance in 256 a block; then all six stand for
//           24..63 blocks (a dwell: the counters must read L exactly); and again.
//   mode 1  every rate band, single pulses, jumps the cap has to chase, reversals at speed,
//           an axis at rest among moving ones, and dwells of all six.
// land(): the targets stand from now on.
struct Pattern {
    Rng rng;int mode;bool landing,dwelt;
    int32_t v[kAxes];int left[kAxes];int run,dwell;
    uint32_t segments,dwells,turns;
    explicit Pattern(uint32_t seed=1,int m=0):rng(seed),mode(m),landing(false),dwelt(true),run(0),dwell(0),segments(0),dwells(0),turns(0) {
        for(int a=0;a<kAxes;++a){v[a]=0;left[a]=0;}
    }
    void land(){landing=true;}
    void step(int64_t target[kAxes]) {
        if(landing)return;
        if(dwell>0){--dwell;return;}
        if(mode==0) {
            if(run<=0) {
                if(!dwelt){dwelt=true;dwell=24+int(rng.next()%40u);++dwells;return;}
                dwelt=false;run=200+int(rng.next()%1801u);++segments;
                for(int a=0;a<kAxes;++a)v[a]=(rng.next()&1u)?r14stream::kCap:-r14stream::kCap;
            }
            --run;
            for(int a=0;a<kAxes;++a) {
                if(!(rng.next()&255u)){v[a]=-v[a];++turns;}
                target[a]+=v[a];
            }
            return;
        }
        if(rng.next()%300u==0){dwell=24+int(rng.next()%40u);++dwells;return;}
        for(int a=0;a<kAxes;++a) {
            if(left[a]--<=0) {
                const uint32_t k=rng.next()%12u;const int32_t sign=(rng.next()&1u)?1:-1;
                if(k<2)v[a]=0;
                else if(k==2)v[a]=sign*250;
                else if(k==3)v[a]=sign*(167+int32_t(rng.next()%84u));
                else if(k==4)v[a]=sign*(126+int32_t(rng.next()%41u));
                else if(k==5)v[a]=sign*(1+int32_t(rng.next()%125u));
                else if(k==6)v[a]=sign;
                else if(k==7){v[a]=0;target[a]+=sign*int64_t(rng.next()%3000u);}
                else if(k==8)v[a]=int32_t(rng.next()%501u)-250;
                else {v[a]=-v[a];++turns;}
                left[a]=1+int(rng.next()%60u);
            }
            target[a]+=v[a];
        }
    }
};

// -- The board goes down while the stream runs (design 4.6) ---------------------------
// Kept where a restart leaves it. Written by the panic handler (panic, hang, watchdog) or
// by the shutdown handler (restart), each after it has written the inhibit and taken the six
// STEP pads to plain outputs, low; completed at the next boot before anything else.
//   linked, retired   the books (low 32 bits)
//   lo, hi            where a pin count can stand, whatever part of the linked blocks came out
//   doubt             pulses linked and not surely played: the position is unknown by that much
//   total, last, hw   the three counters at their last poll: count, raw value, hardware unit
//   p1, p2            the four hardware counters in the handler, pads already low, and 12 ms later
//   b1, b2            at the next boot before anything else, and 12 ms later (boot_clk bit 0:
//                     still clocked; a restart of the CPUs keeps them, any other reset does not)
//   inhibit           the two inhibit pads as read back in the handler right after the write
//                     (bit 0 GPIO47, bit 1 GPIO48: the value 1 is asserted), boot_inhibit at the boot
//   step_sel          bit a: STEP pad a was a plain output when the handler left it
//   boot_sel          bit i: pad i (STEP 0..5, DIR 0..5) was a plain output at the boot, before
//                     the release; sel_after: after it. released: the release ran.
constexpr uint32_t kDownMagic=0x52e14d0eu;
enum Kind {K_NONE=0,K_PANIC,K_HANG,K_WDT,K_RESET,K_OTHER};
struct Down {
    uint32_t magic,stage,kind,hooked;       // stage 1 written by a handler, 2 read at the boot after, 3 older; hooked 1 panic handler, 2 shutdown handler
    uint32_t live,feeding,set,blocks;
    int32_t linked[kAxes],retired[kAxes],lo[kAxes],hi[kAxes];uint32_t doubt[kAxes];
    int32_t total[kCounters];int32_t last[kCounters];uint32_t hw[kCounters];
    int32_t p1[4],p2[4],b1[4],b2[4];
    uint32_t inhibit,step_sel,boot_inhibit,boot_clk,boot_lcd,boot_sel,sel_after,released;
    uint32_t torn;                          // 1: the handler found no whole publication of the books (Published::read)
};
struct DownVerdict {
    long count[kCounters];       // the pin count of each counted axis when all was still
    bool inhibit,pads,still,inside,released,doubt,whole,judged,ok;
};
// inhibit: asserted in the handler and at the boot. pads: the handler left the six STEP pads
// plain outputs. still: no counter moved after the handler took the pads (p1 = p2, and = b1
// = b2 when the counters were still clocked at the boot). inside: every pin count is one the
// linked blocks can give: nothing counted beyond L. released: the boot release ran and all
// twelve pads are plain outputs after it. doubt: the boot has a doubt figure to report (the
// record says the stream was live). A record no handler wrote is not judged.
inline DownVerdict judge(const Down& d) {
    DownVerdict v=DownVerdict();
    v.judged=d.magic==kDownMagic && d.stage>=2 && d.hooked!=0 && d.set>=1 && d.set<=2;
    if(!v.judged)return v;
    const bool clocked=(d.boot_clk&1u)!=0;
    v.still=true;v.inside=true;
    for(int k=0;k<kCounters;++k) {
        const int hw=int(d.hw[k]&3u),axis=kCountSet[d.set][k];
        const int32_t c=d.total[k]+fold(d.p2[hw],d.last[k]);
        v.count[k]=long(c);
        if(d.p1[hw]!=d.p2[hw] || (clocked && (d.b1[hw]!=d.p2[hw] || d.b2[hw]!=d.p2[hw])))v.still=false;
        if(int32_t(uint32_t(c)-uint32_t(d.lo[axis]))<0 || int32_t(uint32_t(d.hi[axis])-uint32_t(c))<0)v.inside=false;
    }
    v.inhibit=(d.inhibit&3u)==1u && (d.boot_inhibit&3u)==1u;
    v.pads=(d.step_sel&0x3fu)==0x3fu;
    v.released=d.released==1u && (d.sel_after&0xfffu)==0xfffu;
    v.doubt=d.live==1u;
    v.whole=d.torn==0u;          // books torn by a publication under way are not books to judge by
    v.ok=v.inhibit && v.pads && v.still && v.inside && v.released && v.doubt && v.whole;
    return v;
}

// -- The books for a handler ----------------------------------------------------------
// The service publishes its books for a handler that cannot take the lock (panic, hang,
// watchdog: any core, any phase). Two copies; the writer fills the one not named by `at`
// and then names it. A handler that copies the named one while the service publishes twice
// would read a copy being written: each copy has a sequence count, odd while it is written,
// and the reader takes a copy only if the count was even and the same before and after.
// The writer is one context at a time (the caller's lock); the reader never waits.
// Before the first publication both counts are 0 (even) and a read takes copy 0 as whole: the
// copies are value-initialised (all zero), so that read is defined and the same for every
// instance (the board's one is a global, zero before its constructor runs; one on a stack would
// otherwise hand out what the stack held: a PC test did, in Release builds only).
constexpr int kPublishTries=4;
template<class B> struct Published {
    B copy[2]{};
    std::atomic<uint32_t> seq[2];std::atomic<uint32_t> at;
    Published(){seq[0].store(0);seq[1].store(0);at.store(0);}
    B& open(){const uint32_t i=1u-at.load();seq[i].store(seq[i].load()+1u);return copy[i];}
    void close(){const uint32_t i=1u-at.load();seq[i].store(seq[i].load()+1u);at.store(i);}
    // take(out,from) makes the copy (the PC test publishes in the middle of it).
    // False: no whole copy in `tries`; out is then not to be trusted.
    template<class Take> bool read(B& out,Take take,int tries=kPublishTries) const {
        for(int k=0;k<tries;++k) {
            const uint32_t i=at.load(),s0=seq[i].load();
            take(out,copy[i]);
            if(!(s0&1u) && seq[i].load()==s0)return true;
        }
        return false;
    }
    bool read(B& out) const {return read(out,[](B& o,const B& c){o=c;});}
};

// -- Commands after "COM:PRB ENG" -----------------------------------------------------
enum Verb {E_NONE=0,E_STATUS,E_RESULT,E_LAST,E_OPEN,E_CLOSE,E_STOP,E_RUN,E_STOPS,E_STALL,E_PANIC,E_HANG,E_WDT,E_RESET,E_TASKS};
// Build 20. Where the renderer runs (OPEN): 2 is the render task of core 1 as build 20 has
// it (above every task of that core but its IPC task, woken by the end-of-frame interrupt
// of the DMA on its own core and by the service); 3 is the same task as build 19 had it (the
// priority of the esp_timer task, woken by the service of core 0 alone), kept to compare.
constexpr uint32_t kWhereSplit=2,kWhereSplit19=3;
inline bool where_split(uint32_t w){return w==kWhereSplit || w==kWhereSplit19;}
// RUN, the load beside the stream: +1 a settings-store write every 100 ms from the test
// task, +2 a console line every 50 ms, +4 the writes pass the gate (control: what a write
// does to a live stream). STOPS, where the stop comes from: 0 the test task (core 1, low
// priority), 1 an esp_timer interrupt on core 0, 2 a task of core 1 above the render task.
constexpr uint32_t kLoadNvs=1,kLoadConsole=2,kLoadBypass=4;
constexpr uint32_t kFromTask=0,kFromIsr=1,kFromCore1=2;
// What a RUN with settings writes must show: through the gate none is written and every
// one is refused; past the gate (control) the verdict is the stream's alone.
inline bool run_load_ok(uint32_t load,bool store,uint32_t asked,uint32_t written,uint32_t refused) {
    if(!(load&kLoadNvs))return true;
    if(!store || !asked)return false;
    return (load&kLoadBypass)?true:(written==0 && refused==asked);
}
// What a STOPS made from another context must show besides the counts: every stop was made,
// and at least one landed between a render and its link (else the case was not tested).
inline bool stops_from_ok(uint32_t from,uint32_t no_shot,uint32_t between){return from==kFromTask || (!no_shot && between>0);}

// -- Settings writes against a live stream (design 4.7) -------------------------------
// A write to the settings store ends in a flash operation that holds both cores (20 ms and
// more when a sector is erased): the chain runs out. So a write is refused while a stream
// has the LCD, and a stream is not opened while a write is under way. A writer calls
// enter() and, if true, leave() behind its write; a stream calls hold() and waits for idle().
struct Gate {
    std::atomic<int> writers{0};
    std::atomic<uint32_t> holds{0},refused{0},passed{0};
    std::atomic<bool> bypass{false};  // tests only: the control
    bool enter() {
        writers.fetch_add(1);
        if(holds.load() && !bypass.load()){writers.fetch_sub(1);refused.fetch_add(1);return false;}
        passed.fetch_add(1);
        return true;
    }
    void leave(){writers.fetch_sub(1);}
    void hold(uint32_t who){holds.fetch_or(who);}
    void release(uint32_t who){holds.fetch_and(~who);}
    bool idle() const {return writers.load()==0;}
};
struct Command {Verb verb;uint32_t a[4];};
// text: what follows "COM:PRB ENG" (a '?', or a space and words). False: not a command.
inline bool parse(const char* text,Command& c) {
    using namespace r14probe::detail;
    c.verb=E_NONE;for(int i=0;i<4;++i)c.a[i]=0;
    const char* p=text;
    if(!std::strcmp(p,"?")){c.verb=E_STATUS;return true;}
    if(*p!=' ')return false;
    while(*p==' ')++p;
    Verb v=E_NONE;
    if(word(p,"RESULT?"))v=E_RESULT;
    else if(word(p,"LAST?"))v=E_LAST;
    else if(word(p,"TASKS?"))v=E_TASKS;      // the tasks of the board and the interrupt lines of core 1, as they stand
    else if(word(p,"OPEN")) {
        // OPEN <counter set 1 = axes 1 2 3 | 2 = axes 4 5 0> [where the renderer runs: 0 the service in the esp_timer task (core 0) | 1 the whole service in a task of core 1 | 2 the service on core 0, the renderer a task of core 1 | 3 as 2, the task as build 19 had it]
        v=E_OPEN;if(!arg(p,c.a[0],1,2))return false;
        if(*p && !arg(p,c.a[1],0,3))return false;
    } else if(word(p,"CLOSE"))v=E_CLOSE;
    else if(word(p,"STOP"))v=E_STOP;
    else if(word(p,"RUN")) {
        // RUN <seconds> <seed> [mode 0 six axes at 500 kpps with reversals and dwells | 1 every rate band]
        //     [load: +1 settings writes, +2 console lines, +4 the writes pass the gate (with 1)]
        v=E_RUN;if(!arg(p,c.a[0],1,86400) || !arg(p,c.a[1],1,UINT32_MAX))return false;
        if(*p && !arg(p,c.a[2],0,1))return false;
        if(*p && (!arg(p,c.a[3],0,7) || ((c.a[3]&kLoadBypass) && !(c.a[3]&kLoadNvs))))return false;
    } else if(word(p,"STOPS")) {
        // STOPS <n> <seed> [kind 0 hard | 1 ordered | 2 both in turn]
        //       [from 0 the test task | 1 a timer interrupt of core 0 | 2 a task of core 1 above the render task]
        v=E_STOPS;if(!arg(p,c.a[0],1,1000000) || !arg(p,c.a[1],1,UINT32_MAX))return false;
        if(*p && !arg(p,c.a[2],0,2))return false;
        if(*p && !arg(p,c.a[3],0,2))return false;
    } else if(word(p,"STALL")) {
        // STALL <n> <seed>: the renderer is held for 0.5..20 ms, n times
        v=E_STALL;if(!arg(p,c.a[0],1,1000000) || !arg(p,c.a[1],1,UINT32_MAX))return false;
    } else {
        // The board restarts: the word REBOOT must follow, then the seed of the phase.
        if(word(p,"PANIC"))v=E_PANIC;
        else if(word(p,"HANG"))v=E_HANG;
        else if(word(p,"WDT"))v=E_WDT;
        else if(word(p,"RESET"))v=E_RESET;
        else return false;
        if(!word(p,"REBOOT") || !arg(p,c.a[0],1,UINT32_MAX))return false;
    }
    if(*p)return false;
    c.verb=v;return true;
}
// Refusals, in this order. hold: COM:PRB ENTER granted. open: the engine has the twelve pads.
// busy: a test of the engine or of the probe runs. probe: the stream of the probe is open
// (the LCD block is in its hands). dry: the dry rule holds (field supply off, E-stop pad
// high, inhibit read back asserted).
enum Refusal {R_OK=0,R_NO_HOLD,R_BUSY,R_PROBE,R_OPEN,R_NOT_OPEN,R_DRY};
inline Refusal admit(Verb v,bool hold,bool open,bool busy,bool probe,bool dry) {
    if(v==E_STATUS || v==E_RESULT || v==E_LAST || v==E_TASKS)return R_OK;
    if(!hold)return R_NO_HOLD;
    if(v==E_STOP)return R_OK;
    if(busy)return R_BUSY;
    if(v==E_CLOSE)return R_OK;
    if(v==E_OPEN)return probe?R_PROBE:open?R_OPEN:dry?R_OK:R_DRY;
    if(!open)return R_NOT_OPEN;
    return dry?R_OK:R_DRY;
}
inline const char* refusal_text(Refusal r) {
    return r==R_NO_HOLD?"no hold (COM:PRB ENTER)":r==R_BUSY?"test running":r==R_PROBE?"probe stream open":r==R_OPEN?"engine open":
           r==R_NOT_OPEN?"engine not open":r==R_DRY?"dry rule (field supply off, E-stop pad high, inhibit asserted)":"";
}
}
