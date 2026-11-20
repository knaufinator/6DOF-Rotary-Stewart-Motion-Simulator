// Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1b, 1c): everything of them that is plain
// arithmetic, so the PC tests run the same code as the board. No motion: the probes drive only
// module pads that connect to nothing on the R14 board (R14-schematic.net and R14-PCB.net,
// U2 pins 15, 16, 26: IO3, IO46, IO45, each with an empty net).
//   1b  a 2 MHz sample stream (LCD_CAM + GDMA): block renderer, the link rules of the
//       descriptor chain (Chain), the width histogram of the capture readings.
//   1c  the three-state gate of an up-down MCPWM waveform: expected pulse counts.
// Integer only (the firmware is built with -ffast-math).
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>

namespace r14probe {
constexpr int kPads=3;                 // sample bits 0..2
constexpr int kPadGpio[kPads]={3,45,46};
constexpr int kBlockSamples=1000;      // 500 us at 2 MHz
constexpr int kBlockUs=500;
constexpr int kPulseSamples=4;         // 2 high + 2 low: 1.0 us / 1.0 us, the 500 kpps pulse
constexpr int kRing=16;                // data blocks
constexpr int kIdleX=kRing,kIdleY=kRing+1,kDescs=kRing+2;
constexpr int kBins=66;                // widths in samples: 0..64, 65 = longer

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed=1):s(seed?seed:0x9e3779b9u){}
    uint32_t next(){s^=s<<13;s^=s>>17;s^=s<<5;return s;}
};

enum Pattern {RANDOM=0,DENSE=1,EMPTY=2,SEAM=3};
// A sample is 16 bits wide; the pad bit is written to both bytes, so the level of data lines
// 0..2 does not depend on the byte order of the bus.
inline uint16_t pad_bits(int pad){return uint16_t((1u<<pad)|(1u<<(pad+8)));}
inline void put_high(uint16_t* block,int at,int samples,int pad){const uint16_t m=pad_bits(pad);for(int i=0;i<samples;++i)block[at+i]|=m;}
// One block of one pad; returns its rising edges. Every pulse lies wholly inside the block
// with its low time: no high in the last two samples, so no pulse straddles a block and any
// two blocks, or a block and the all-low idle block, join with at least 1.0 us low.
//   RANDOM  1.0 us pulses, lows of 1.0 .. 3.0 us; (index+pad)&3 forces the seam cases:
//           bit 1 = a pulse at sample 0, bit 0 = a pulse at sample 996 (the last place).
//   DENSE   250 pulses, one every 4 samples: 500 kpps.
//   SEAM    for the width histogram, index%8: 0 and 6 a pulse at 996, 1 a 50 us high from
//           sample 0 (the low across the seam before it stays readable), 5 a pulse at 0.
inline uint32_t render_pad(uint16_t* block,Pattern pattern,uint32_t index,int pad,Rng& rng) {
    uint32_t n=0;
    if(pattern==DENSE) {
        for(int at=0;at+kPulseSamples<=kBlockSamples;at+=kPulseSamples){put_high(block,at,2,pad);++n;}
    } else if(pattern==SEAM) {
        const uint32_t k=index&7;
        if(k==0 || k==6){put_high(block,kBlockSamples-kPulseSamples,2,pad);++n;}
        else if(k==1){put_high(block,0,100,pad);++n;}
        else if(k==5){put_high(block,0,2,pad);++n;}
    } else if(pattern==RANDOM) {
        const uint32_t seam=(index+uint32_t(pad))&3;
        const int last=kBlockSamples-kPulseSamples;            // 996
        const int limit=(seam&1)?last-kPulseSamples:last;      // room for the forced last pulse
        int at=(seam&2)?0:1+int(rng.next()%6);
        while(at<=limit) {
            put_high(block,at,2,pad);++n;
            const uint32_t r=rng.next()&7;
            at+=kPulseSamples+(r<4?0:int(r)-3);
        }
        if(seam&1){put_high(block,last,2,pad);++n;}
    }
    return n;
}
inline void render(uint16_t* block,Pattern pattern,uint32_t index,uint32_t pad_mask,Rng& rng,uint32_t counts[kPads]) {
    std::memset(block,0,kBlockSamples*sizeof(uint16_t));
    for(int pad=0;pad<kPads;++pad)counts[pad]=((pad_mask>>pad)&1)?render_pad(block,pattern,index,pad,rng):0;
}

// What a pin shows for a sample stream: rising edges and the run lengths of both levels.
// The reference the renderer is tested against; the first run (no edge before it) is not a width.
struct SampleModel {
    int level=0;bool edge_seen=false;uint64_t run=0,rises=0;
    uint32_t high[kBins]={},low[kBins]={};uint64_t min_high=UINT64_MAX,min_low=UINT64_MAX;
    void close() {
        if(!edge_seen)return;
        const int bin=run>64?65:int(run);
        if(level){++high[bin];if(run<min_high)min_high=run;}
        else {++low[bin];if(run<min_low)min_low=run;}
    }
    void feed(const uint16_t* samples,int n,int pad) {
        for(int i=0;i<n;++i) {
            const int v=(samples[i]>>pad)&1;
            if(v==level){++run;continue;}
            close();
            if(v)++rises;
            level=v;run=1;edge_seen=true;
        }
    }
};

// Width histogram of capture readings. A reading is the last rising and the last falling
// capture of one pad, read twice: equal pairs are one instant. Fall after rise: the width of
// the last high. Rise after fall: the width of the last low.
struct WidthHist {
    uint32_t high[kBins]={},low[kBins]={},n=0,off=0,shorts=0,torn=0;
    // 0 torn or nothing yet, 1 a high, 2 a low; width in capture ticks.
    static int reading(uint32_t rise1,uint32_t fall1,uint32_t rise2,uint32_t fall2,uint32_t& ticks) {
        if(rise1!=rise2 || fall1!=fall2)return 0;
        const uint32_t d=fall1-rise1;
        if(!d)return 0;
        if(d<0x80000000u){ticks=d;return 1;}
        ticks=rise1-fall1;return 2;
    }
    // per_sample: capture ticks of one 0.5 us sample; tol: ticks a width may be off the grid.
    void add(int kind,uint32_t ticks,uint32_t per_sample,uint32_t tol) {
        if(kind!=1 && kind!=2){++torn;return;}
        const uint32_t samples=(ticks+per_sample/2)/per_sample;
        const uint32_t grid=samples*per_sample,err=ticks>grid?ticks-grid:grid-ticks;
        ++n;
        if(err>tol)++off;
        if(ticks+tol<2*per_sample)++shorts;      // under 1.0 us
        const int bin=samples>64?65:int(samples);
        if(kind==1)++high[bin];else ++low[bin];
    }
    static int lowest(const uint32_t* h){for(int i=0;i<kBins;++i)if(h[i])return i;return -1;}
    static int highest(const uint32_t* h){for(int i=kBins;i--;)if(h[i])return i;return -1;}
};

// The descriptor chain. Slot s is the 500 us from origin+500*s; whatever plays, a data block
// or the idle block, takes one slot. Two idle descriptors (both on the one all-low block)
// each link to themselves. A data block links by default to the idle its chain falls into,
// so a renderer that stops leaves the pins low and nothing is replayed.
// The one assumption: the link of the descriptor playing in slot s is read by the hardware
// no earlier than guard_us before slot s+1 starts and no later than that start. (With the
// default guard of two slots this allows a link read as soon as the block before it starts.)
//   stage   while the hardware idles, blocks are chained to each other out of its reach.
//   enter   one write links the idle the hardware loops in to the staged chain; the first
//           data slot is known to an interval. That idle links to itself again once the
//           entry is surely read; the new chain falls into the other idle, and until then
//           no further entry is made.
//   append  the block after the tail, only while the tail's link is surely unread. An entry
//           therefore needs want() blocks staged for the stream to continue without a gap.
// Every block entered or appended plays exactly once. lo/hi bound the slot it plays in.
// settle: how far the pins (and their counters) may lag the slot times; a block is taken as
// over only that much after its last possible slot.
struct Chain {
    struct Block {bool used=false,staged=false;int64_t lo=0,hi=0;uint32_t seq=0;uint32_t count[kPads]={};};
    struct Patch {int desc,next;};
    int64_t origin=0;int32_t guard=1000,settle=0;
    int next[kDescs];
    Block block[kRing];
    bool live=false;int tail=-1;int64_t tail_lo=-1,tail_hi=-1;
    int idle=kIdleX;                  // live: the idle this chain falls into; else the idle the hardware loops in
    int restore=-1;int64_t restore_slot=0;
    int staged=0,first=-1,stage_tail=-1;
    uint32_t seq=0,entries=0,missed=0;
    uint64_t linked[kPads],retired[kPads],blocks=0;
    Chain(){reset(0,1000);}
    void reset(int64_t origin_us,int32_t guard_us,int32_t settle_us=0) {
        origin=origin_us;guard=guard_us;settle=settle_us;
        for(int i=0;i<kDescs;++i)next[i]=i<kRing?kIdleY:i;
        for(int i=0;i<kRing;++i)block[i]=Block();
        live=false;tail=-1;tail_lo=tail_hi=-1;idle=kIdleX;restore=-1;restore_slot=0;
        staged=0;first=stage_tail=-1;
        seq=entries=missed=0;blocks=0;
        for(int p=0;p<kPads;++p)linked[p]=retired[p]=0;
    }
    int64_t start(int64_t slot) const {return origin+slot*kBlockUs;}
    // Smallest slot whose start is at or after t.
    int64_t slot_from(int64_t t) const {const int64_t d=t-origin;return d<=0?0:(d+kBlockUs-1)/kBlockUs;}
    int64_t slot_now(int64_t now) const {const int64_t d=now-origin;return d<0?-1:d/kBlockUs;}
    // Slots the tail is kept ahead of now, and the blocks an entry is made with.
    int want() const {const int n=guard/kBlockUs+3;return n<kRing?n:kRing;}
    int64_t ahead(int64_t now) const {return live?tail_lo-slot_now(now):0;}
    // Blocks whose slot is surely over and whose link is surely read (the read may fall on
    // the very end of the slot, so: later than that) leave the ring; the idle entered from
    // links to itself again. Returns the number of descriptor writes in out (0 or 1).
    int maintain(int64_t now,Patch* out) {
        for(int i=0;i<kRing;++i) {
            Block& b=block[i];
            if(!b.used || b.staged || start(b.hi+1)+settle>=now)continue;
            for(int p=0;p<kPads;++p)retired[p]+=b.count[p];
            b.used=false;
            if(i==tail && live){live=false;++missed;}      // the chain ran out: the hardware idles
        }
        if(restore>=0 && start(restore_slot)<now){out[0]=Patch{restore,restore};next[restore]=restore;restore=-1;return 1;}
        return 0;
    }
    int free_block() const {for(int i=0;i<kRing;++i)if(!block[i].used)return i;return -1;}
    // Links block d (rendered, counts given) at time now: appended to a live chain, else
    // staged. 0: not taken, else the number of descriptor writes in out, to be stored in that
    // order with interrupts off since now was read.
    int link(int64_t now,int d,const uint32_t counts[kPads],Patch* out) {
        if(d<0 || d>=kRing || block[d].used)return 0;
        if(live && now>=start(tail_lo+1)-guard){live=false;++missed;}      // the tail's link may be read: too late
        int n=0;
        Block& b=block[d];
        b=Block();b.used=true;
        for(int p=0;p<kPads;++p)b.count[p]=counts[p];
        if(live) {
            next[d]=idle;out[n++]=Patch{d,idle};
            next[tail]=d;out[n++]=Patch{tail,d};
            ++tail_lo;++tail_hi;
            b.lo=tail_lo;b.hi=tail_hi;b.seq=seq++;
            for(int p=0;p<kPads;++p)linked[p]+=counts[p];
            tail=d;++blocks;
        } else {
            const int other=idle==kIdleX?kIdleY:kIdleX;
            next[d]=other;out[n++]=Patch{d,other};
            if(staged){next[stage_tail]=d;out[n++]=Patch{stage_tail,d};} else first=d;
            stage_tail=d;++staged;b.staged=true;
        }
        return n;
    }
    // Links the idle to the staged chain. 0: not now (nothing staged, a chain is live, or the
    // last entry is not surely read yet), else one descriptor write in out, as for link().
    int enter(int64_t now,Patch* out) {
        if(live || !staged)return 0;
        const int other=idle==kIdleX?kIdleY:kIdleX;
        if(restore>=0 || next[other]!=other || next[idle]!=idle)return 0;
        // The hardware reaches the idle a slot after the old tail and plays it once at least.
        int64_t lo=slot_from(now),hi=slot_from(now+guard);
        if(lo<tail_lo+2)lo=tail_lo+2;
        if(hi<tail_hi+2)hi=tail_hi+2;
        int d=first;
        for(int i=0;i<staged;++i,d=next[d]) {
            Block& b=block[d];
            b.staged=false;b.lo=lo+i;b.hi=hi+i;b.seq=uint32_t(i);
            for(int p=0;p<kPads;++p)linked[p]+=b.count[p];
            ++blocks;
        }
        next[idle]=first;out[0]=Patch{idle,first};
        restore=idle;restore_slot=hi;idle=other;
        tail=stage_tail;tail_lo=lo+staged-1;tail_hi=hi+staged-1;
        live=true;seq=uint32_t(staged);staged=0;first=stage_tail=-1;++entries;
        return 1;
    }
    // Nothing staged, and nothing linked can still play.
    bool quiet(int64_t now) const {return !staged && (tail<0 || start(tail_hi+1)+settle<=now);}
    // The counts a pad counter may show at now: blocks surely over .. blocks possibly begun.
    void bounds(int64_t now,uint64_t lo[kPads],uint64_t hi[kPads]) const {
        for(int p=0;p<kPads;++p)lo[p]=hi[p]=retired[p];
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used || b.staged)continue;
            const bool over=start(b.hi+1)+settle<=now,begun=start(b.lo)<=now;
            for(int p=0;p<kPads;++p){if(over)lo[p]+=b.count[p];if(begun)hi[p]+=b.count[p];}
        }
    }
};

// 1c. The waveform: up-down count to peak 4 at 2 MHz, compare A=1, B=3: HIGH at A counting
// up, LOW at B up, HIGH at B down, LOW at A down. Two 1.0 us pulses in one 4 us interval
// (zero to zero); peak and zero both fall in the middle of a low.
constexpr int kGateOff=0,kGateLow=1,kGateHigh=2;       // cntuforce mode of the generator
constexpr int kLatchNow=0,kLatchTez=1,kLatchTep=2,kLatchTea=4,kLatchTeb=8;
constexpr int kGateRelease=1,kGateHighPulse=2,kGateHighRelease=3;   // test types
inline uint32_t gate_force(int mode,int latch){return (uint32_t(mode)<<6)|uint32_t(latch);}   // gen_force, generator A
// Pulses of one test with the rule kept (LOW in force for a latch event before and after):
// released for `hold` intervals: two per interval; HIGH for the hold: one pulse.
// -1: not judged (type 3 breaks the rule on purpose: HIGH straight into released).
inline int gate_expected(int type,int hold){return type==kGateRelease?2*hold:type==kGateHighPulse?1:-1;}
// Only a latch on zero or peak (the middle of a low) is expected to keep the count.
inline bool gate_judged(int type,int latch){return gate_expected(type,1)>=0 && (latch==kLatchTep || latch==kLatchTez);}
inline bool gate_latch_ok(int latch){return latch==kLatchNow || latch==kLatchTez || latch==kLatchTep || latch==kLatchTea || latch==kLatchTeb;}

// The command grammar after "COM:PRB". Parsing and admission are the same code on the PC.
enum Verb {V_NONE=0,V_STATUS,V_ENTER,V_EXIT,V_RESULT,V_LAST,V_HIST,V_OPEN,V_CLOSE,V_RUN,V_WIDTH,
           V_LEAD,V_STALL,V_CYCLE,V_STOP,V_PANIC,V_HANG,V_RESET,V_GATE};
struct Command {
    Verb verb=V_NONE;
    uint32_t a[8]={};      // arguments in the order of the grammar
    uint64_t pulses=0;
};
namespace detail {
inline bool word(const char*& p,const char* w) {
    const size_t n=std::strlen(w);
    if(std::strncmp(p,w,n) || (p[n] && p[n]!=' '))return false;
    p+=n;while(*p==' ')++p;return true;
}
inline bool number(const char*& p,uint64_t& v,uint64_t lo,uint64_t hi) {
    if(*p<'0' || *p>'9')return false;
    uint64_t n=0;int digits=0;
    while(*p>='0' && *p<='9'){if(++digits>19)return false;n=n*10+uint64_t(*p-'0');++p;}
    if(*p && *p!=' ')return false;
    while(*p==' ')++p;
    if(n<lo || n>hi)return false;
    v=n;return true;
}
inline bool arg(const char*& p,uint32_t& v,uint32_t lo,uint32_t hi){uint64_t n=0;if(!number(p,n,lo,hi))return false;v=uint32_t(n);return true;}
}
// text: what follows "COM:PRB" (a '?', or a space and words). False: not a probe command.
inline bool parse(const char* text,Command& c) {
    using namespace detail;
    c=Command{};const char* p=text;
    if(!std::strcmp(p,"?")){c.verb=V_STATUS;return true;}
    if(*p!=' ')return false;
    while(*p==' ')++p;
    Verb v=V_NONE;
    if(word(p,"ENTER"))v=V_ENTER;
    else if(word(p,"EXIT"))v=V_EXIT;
    else if(word(p,"RESULT?"))v=V_RESULT;
    else if(word(p,"LAST?"))v=V_LAST;
    else if(word(p,"HIST?")) {
        // HIST? <0 highs|1 lows> <first bin>
        v=V_HIST;if(!arg(p,c.a[0],0,1) || !arg(p,c.a[1],0,kBins-1))return false;
    } else if(word(p,"GATE")) {
        // GATE <speed 0 slow|1 full> <latch 0|1|2|4|8> <type 1..3> <reps> <hold> <d0> <d1> <dstep>
        v=V_GATE;
        if(!arg(p,c.a[0],0,1) || !arg(p,c.a[1],0,8) || !gate_latch_ok(int(c.a[1])) || !arg(p,c.a[2],1,3) ||
           !arg(p,c.a[3],1,100000) || !arg(p,c.a[4],1,64) || !arg(p,c.a[5],0,4000) || !arg(p,c.a[6],0,4000) ||
           !arg(p,c.a[7],1,4000) || c.a[6]<c.a[5])return false;
    } else if(word(p,"STREAM")) {
        if(word(p,"OPEN")) {
            // OPEN [options: 1 = end-of-frame flag on every data block, 2 = descriptor write-back] [guard_us]
            v=V_OPEN;c.a[1]=1000;
            if(*p && !arg(p,c.a[0],0,3))return false;
            if(*p && !arg(p,c.a[1],100,4000))return false;
        } else if(word(p,"CLOSE"))v=V_CLOSE;
        else if(word(p,"STOP"))v=V_STOP;
        else if(word(p,"RUN")) {
            // RUN <seed> <pulses on pad 0> <blocks between pauses> <load mask> [pad mask]
            v=V_RUN;c.a[3]=7;
            if(!arg(p,c.a[0],1,UINT32_MAX) || !number(p,c.pulses,1,4000000000000ull) || !arg(p,c.a[1],1,10000000) ||
               !arg(p,c.a[2],0,7))return false;
            if(*p && !arg(p,c.a[3],1,7))return false;
            if(!(c.a[3]&1))return false;      // pad 0 carries the pulse target
        } else if(word(p,"WIDTH")) {
            // WIDTH <mode 0 random|1 seam> <pad 0..2> <seed> <ms>
            v=V_WIDTH;
            if(!arg(p,c.a[0],0,1) || !arg(p,c.a[1],0,kPads-1) || !arg(p,c.a[2],1,UINT32_MAX) || !arg(p,c.a[3],10,3600000))return false;
        } else if(word(p,"LEAD")) {
            // LEAD <reps>
            v=V_LEAD;if(!arg(p,c.a[0],1,10000))return false;
        } else if(word(p,"STALL")) {
            // STALL <ms> <mode 0 renderer only|1 interrupts off>
            v=V_STALL;
            if(!arg(p,c.a[0],1,1000) || !arg(p,c.a[1],0,1) || (c.a[1]==1 && c.a[0]>100))return false;
        } else if(word(p,"CYCLE")) {
            // CYCLE <n> <mode 0 stop in idle|1 stop in data|2 reset in data>
            v=V_CYCLE;if(!arg(p,c.a[0],1,100000) || !arg(p,c.a[1],0,2))return false;
        } else {
            // The board restarts: the word REBOOT must follow.
            if(word(p,"PANIC"))v=V_PANIC;
            else if(word(p,"HANG"))v=V_HANG;
            else if(word(p,"RESET"))v=V_RESET;
            else return false;
            if(!word(p,"REBOOT"))return false;
        }
    } else return false;
    if(*p)return false;
    c.verb=v;return true;
}
// Refusals, in this order. hold: COM:PRB ENTER was granted (phase OFF, engine parked).
// open: the stream hardware is set up. busy: a test is running.
enum Refusal {R_OK=0,R_NO_HOLD,R_BUSY,R_NOT_OPEN,R_OPEN};
inline Refusal admit(Verb v,bool hold,bool open,bool busy) {
    if(v==V_STATUS || v==V_RESULT || v==V_LAST || v==V_HIST)return R_OK;     // read-only, any time
    if(!hold)return R_NO_HOLD;
    if(v==V_STOP)return R_OK;
    if(busy)return R_BUSY;
    if(v==V_OPEN || v==V_GATE)return open?R_OPEN:R_OK;
    if(v==V_CLOSE)return R_OK;
    return open?R_OK:R_NOT_OPEN;      // RUN WIDTH LEAD STALL CYCLE PANIC HANG RESET
}
inline const char* refusal_text(Refusal r) {
    return r==R_NO_HOLD?"no hold (COM:PRB ENTER)":r==R_BUSY?"test running":r==R_NOT_OPEN?"stream not open":r==R_OPEN?"stream open":"";
}
}
