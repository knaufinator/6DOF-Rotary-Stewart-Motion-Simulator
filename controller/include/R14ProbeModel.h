// Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1b, 1c): everything of them that is plain
// arithmetic, so the PC tests run the same code as the board. No motion: the probes drive only
// module pads that connect to nothing on the R14 board (R14-schematic.net and R14-PCB.net,
// U2 pins 15, 16, 26: IO3, IO46, IO45, each with an empty net).
//   1b  a 2 MHz sample stream (LCD_CAM + GDMA): block renderer, the link rules of the
//       descriptor chain (Chain), the width histogram of the capture readings.
//   1c  the three-state gate of an up-down MCPWM waveform: expected pulse counts.
// Integer only (the firmware is built with -ffast-math).
#pragma once
#include <atomic>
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

enum Pattern {RANDOM=0,DENSE=1,EMPTY=2,SEAM=3,LIVE=4,PAIR=5};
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
//   LIVE    for the long live chain (build 14), sections of 64 blocks (32 ms) by index:
//           dense, all low, random, all low.
//   PAIR    not rendered here (render_pair).
inline uint32_t render_pad(uint16_t* block,Pattern pattern,uint32_t index,int pad,Rng& rng) {
    uint32_t n=0;
    if(pattern==LIVE){const uint32_t k=(index>>6)&3;return k==0?render_pad(block,DENSE,index,pad,rng):k==2?render_pad(block,RANDOM,index,pad,rng):0;}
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

// Build 14, blocks whose words are not the same in both bytes: they show which memory bit
// each LCD line plays (the bit walk) and put two lines high in the same word (skew).
//   render_bit   `pulses` pulses of 1.0 us, 1.0 us apart, from word 100, on memory bit `bit`.
//   render_pair  one 4.0 us high from word 100 on the memory bits a and b (one bit if a==b).
constexpr int kWalkLines=16,kWalkPulses=5,kRawAt=100,kPairWords=8;
inline void render_bit(uint16_t* block,int bit,int pulses) {
    std::memset(block,0,kBlockSamples*sizeof(uint16_t));
    for(int k=0;k<pulses;++k)for(int i=0;i<2;++i)block[kRawAt+k*kPulseSamples+i]=uint16_t(1u<<bit);
}
inline void render_pair(uint16_t* block,int a,int b) {
    std::memset(block,0,kBlockSamples*sizeof(uint16_t));
    for(int i=0;i<kPairWords;++i)block[kRawAt+i]=uint16_t((1u<<a)|(1u<<b));
}
// The verdict of the bit walk. map[line]: the memory bits that came out on that LCD line.
// 0: every line plays its own bit (the layout of R14StreamModel.h holds); 1: every line
// plays the bit of the other byte (the byte order setting is the wrong one); -1: neither.
inline int walk_order(const uint16_t map[kWalkLines]) {
    bool same=true,swapped=true;
    for(int l=0;l<kWalkLines;++l){if(map[l]!=uint16_t(1u<<l))same=false;if(map[l]!=uint16_t(1u<<(l^8)))swapped=false;}
    return same?0:swapped?1:-1;
}
// The verdict of the skew test. lo, hi: the least and the greatest reading (capture of one
// line minus that of the other, in capture ticks); tps: capture ticks in one 0.5 us word.
// Passes when no reading is 50 ns or more from zero: a tenth of a word, less one tick for
// the reading itself (3 ticks of 12.5 ns at 80 MHz).
inline bool skew_ok(int32_t lo,int32_t hi,uint32_t tps) {
    const int32_t limit=int32_t(tps/10)-1;
    return tps>=20 && lo<=hi && lo>=-limit && hi<=limit;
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
    // Readings in the bins first..last.
    static uint32_t between(const uint32_t* h,int first,int last){uint32_t n=0;for(int i=first;i<=last && i<kBins;++i)n+=h[i];return n;}
};
// The widths a pattern may show (COM:PRB STREAM WIDTH <mode>), in samples; bin 65 is every
// width past 64 samples (the idle block, the long lows and the 50 us high of the seam pattern).
//   0 RANDOM  highs 2 only; lows 2 or more. A low is 2..6 inside a block and longer across a
//             seam, so one repeated all-low sample is not seen here.
//   1 SEAM    highs 2 or long; lows 2 (the one across the seam, which must have been read)
//             or long. A sample repeated in that low reads 3.
//   2 DENSE   highs 2 only; lows 2 (also across every seam) or long (the stream was in its
//             idle block). Any sample repeated or dropped reads 1 or 3.
constexpr int kWidthRandom=0,kWidthSeam=1,kWidthDense=2;
inline bool width_ok(int mode,const WidthHist& h) {
    if(!h.n || h.off || h.shorts)return false;
    if(WidthHist::lowest(h.high)!=2 || WidthHist::lowest(h.low)!=2)return false;
    if(WidthHist::between(h.high,3,kBins-2))return false;
    if(mode!=kWidthSeam && h.high[kBins-1])return false;
    if(mode==kWidthRandom)return true;
    return !WidthHist::between(h.low,3,kBins-2);
}
// The GDMA transmit event bits that mean the FIFO ran empty (gdma_ll.h: L1 and L3 FIFO
// underflow). The other bits (done, end of frame, total end of frame) are set in normal use.
constexpr uint32_t kDmaUdf=(1u<<5)|(1u<<7);
// The bit that means the DMA met a descriptor it could not use (gdma_ll.h: descriptor error).
constexpr uint32_t kDmaDscr=1u<<2;
inline uint32_t dscr_bits(uint32_t dma_events){return dma_events&kDmaDscr;}
inline uint32_t udf_bits(uint32_t dma_events){return dma_events&kDmaUdf;}

// The descriptor chain. Slot s is the 500 us from origin+500*s; whatever plays, a data block
// or the idle block, takes one slot. Two idle descriptors (both on the one all-low block)
// each link to themselves. A data block links by default to the idle its chain falls into,
// so a renderer that stops leaves the pins low and nothing is replayed.
// The one assumption: the link of the descriptor playing in slot s is read by the hardware
// no earlier than guard_us before slot s+1 starts and no later than that start. (With the
// guard of two slots this allows a link read as soon as the block before it starts.)
// Measured on the board (STREAM LEAD): the entry link is read up to 1575 us before the first
// pulse, so a guard of 1000 is too short and blocks are rendered again while they play;
// OPEN defaults to 2000 and LEAD fails a guard its own entry measurement exceeds.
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
    int32_t block_us=kBlockUs;        // build 14: a block of 500 or 2000 words (STREAM LEAD only) is 250 or 1000 us
    int next[kDescs];
    Block block[kRing];
    bool live=false;int tail=-1;int64_t tail_lo=-1,tail_hi=-1;
    int idle=kIdleX;                  // live: the idle this chain falls into; else the idle the hardware loops in
    int restore=-1;int64_t restore_slot=0;
    int staged=0,first=-1,stage_tail=-1;
    uint32_t seq=0,entries=0,missed=0;
    uint64_t linked[kPads],retired[kPads],blocks=0;
    Chain(){reset(0,1000);}
    void reset(int64_t origin_us,int32_t guard_us,int32_t settle_us=0,int32_t one_block_us=kBlockUs) {
        origin=origin_us;guard=guard_us;settle=settle_us;block_us=one_block_us;
        for(int i=0;i<kDescs;++i)next[i]=i<kRing?kIdleY:i;
        for(int i=0;i<kRing;++i)block[i]=Block();
        live=false;tail=-1;tail_lo=tail_hi=-1;idle=kIdleX;restore=-1;restore_slot=0;
        staged=0;first=stage_tail=-1;
        seq=entries=missed=0;blocks=0;
        for(int p=0;p<kPads;++p)linked[p]=retired[p]=0;
    }
    int64_t start(int64_t slot) const {return origin+slot*block_us;}
    // Smallest slot whose start is at or after t.
    int64_t slot_from(int64_t t) const {const int64_t d=t-origin;return d<=0?0:(d+block_us-1)/block_us;}
    int64_t slot_now(int64_t now) const {const int64_t d=now-origin;return d<0?-1:d/block_us;}
    // Slots the tail is kept ahead of now, and the blocks an entry is made with.
    int want() const {const int n=guard/block_us+3;return n<kRing?n:kRing;}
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

// Which block is at the pin, by the descriptor address (DESIGN-STREAM-ENGINE.md 2.7). With
// the end-of-frame flag on every data descriptor the DMA register eof_des_addr names the
// last data block it has read to the end. Measured (STREAM LEAD, option 1): the flag comes
// 47 to 50 us before that block ends on the pin; taken here as kEofLeadMin..kEofLeadMax.
// The address was read at t_prev (another block) and at t (block d): d was read to its end
// in (t_prev, t], so its slot s ends on the pin in (t_prev+min, t+max], and in slot time
// (the pins lag it by 0..settle): start(s+1) in (t_prev+min-settle, t+max].
// lo..hi: the slots of d's time bound that agree with that. False: none does, the address
// and the time bound disagree (or d is not a linked block). For both chain types.
constexpr int32_t kEofLeadMin=40,kEofLeadMax=60;
inline int64_t floor_div(int64_t a,int64_t b){const int64_t q=a/b;return (a%b<0)?q-1:q;}
template<class C> inline bool eof_window(const C& c,int d,int64_t t_prev,int64_t t,int64_t& lo,int64_t& hi) {
    if(d<0 || d>=kRing || !c.block[d].used || c.block[d].staged)return false;
    const int64_t us=c.start(1)-c.start(0),origin=c.start(0);
    lo=floor_div(t_prev+kEofLeadMin-c.settle-origin,us);      // smallest s with start(s+1) above the first
    hi=floor_div(t+kEofLeadMax-origin,us)-1;                  // largest s with start(s+1) at or below the last
    if(lo<c.block[d].lo)lo=c.block[d].lo;
    if(hi>c.block[d].hi)hi=c.block[d].hi;
    return lo<=hi;
}
// The block the service renders next while the address is watched: the lowest free one that
// is not `avoid`, the descriptor the DMA named last. The address then changes with every
// block that plays, also with the first block of a chain that follows an idle (the lowest
// free block is otherwise the one that played last, and its address would say nothing).
template<class C> inline int free_other(const C& c,int avoid){for(int i=0;i<kRing;++i)if(i!=avoid && !c.block[i].used)return i;return -1;}
// Coverage of the address watch: of `blocks` linked, `seen` were held against their time
// bound. A block is not seen when two end between two reads of the service (a late call);
// one in kAddrMissPer may go that way, and the last block or two of a run.
constexpr uint32_t kAddrMissPer=1000;
inline bool addr_covered(uint64_t seen,uint64_t blocks) {
    if(!seen || seen>blocks)return false;
    return blocks-seen<=blocks/kAddrMissPer+2;
}
// STOPS (S1.4): the latest a pulse may be seen after a stop request, us. The stop takes
// back what starts kStopLeadUs or more from now, so the block playing (one block) and the
// lead may still come, seen up to `settle` late. With the address (narrow) that is all:
// 100 + 500 + 100 = 700. With the time bound alone a block may play up to the guard
// (rounded up to blocks) after the first slot of its bound: 2700 at a guard of 2000.
constexpr int32_t kStopLeadUs=100;      // r14stream::kRevokeLeadUs (checked in R14Probe.cpp)
constexpr uint32_t kRenderLimitUs=150;  // RENDER: one block, with what interrupted it (design S1.8)
// RENDER (build 16): the histogram of the time of one block, kRenderBins steps of kRenderBinUs
// (the last step: that long or longer), and the first blocks at or above the limit that are kept.
constexpr int kRenderBins=32,kRenderEvents=16;constexpr uint32_t kRenderBinUs=10;
// A call of the service this long or longer after the one before it is a gap (build 16): the
// service runs every 250 us and a chain is linked 3.5 ms ahead.
constexpr uint32_t kGapLongUs=1000;
constexpr int kRunTop=8;                // RUN: the longest settings-store writes that are kept
inline uint32_t stops_limit(bool narrow,int32_t guard,int32_t settle) {
    const int32_t wide=narrow?0:(guard+kBlockUs-1)/kBlockUs*kBlockUs;
    return uint32_t(kStopLeadUs+kBlockUs+settle+wide);
}
// The slots above one in the widest time bound of a block that a stop at `now` leaves
// intact (it starts less than `lead` from now) and that holds a pulse and is not surely
// over: what the stop cannot know. 0: every such block is known to its slot (or none is).
template<class C> inline int stop_width(const C& c,int64_t now,int32_t lead) {
    int w=0;
    for(int i=0;i<kRing;++i) {
        const auto& b=c.block[i];
        if(!b.used || b.staged || c.start(b.lo)>=now+lead || c.over(b,now))continue;
        bool pulse=false;
        for(size_t a=0;a<sizeof(b.pos)/sizeof(b.pos[0]);++a)if(b.pos[a] || b.neg[a])pulse=true;
        if(pulse && int(b.hi-b.lo)>w)w=int(b.hi-b.lo);
    }
    return w;
}
// The verdict of STOPS from its counts. Every stop asked for was made, each on a live chain
// (none), each cleared a block or more (cleared_min), none read wrong (bad), none let more
// pulses through than the doubt figure (over), none was late or stuck, the pad count is the
// link count and pulses were linked at all, no FIFO underflow. With the end-of-frame flag
// the address may not disagree with the time bound (addr_ok); with narrow the bound was
// also cut once or more per stop (every stop is on a chain of its own).
constexpr uint32_t kOptLcd=7,kOptCore1=8,kOptNoRecheck=16;      // OPEN options: the transport's, and the two of build 17
// Build 20: the render task of core 1 has the priority next to the highest and is woken by
// the end-of-frame interrupt of the DMA on core 1 as well as by the service. Option 32
// (with 8) is the task as build 19 had it: the priority of the esp_timer task, woken by the
// service alone. It is there to compare.
constexpr uint32_t kOptRender19=32;
// RENDER, the load of core 1 (build 20): where the task that burns stands.
//   0  above the render task, woken by an esp_timer of core 0 (build 19 had it so, every 500 us)
//   1  below the render task, woken by a timer interrupt of core 1
//   2  above the render task, woken by a timer interrupt of core 1 (the control)
// The timer of core 1 is not locked to the blocks: every period is the one asked for with
// -32..+31 us added at random.
constexpr uint32_t kLoadAbove0=0,kLoadBelow=1,kLoadAbove1=2;
constexpr uint32_t kLoadPeriodMin=200,kLoadPeriodMax=2000,kLoadPeriodDefault=500,kLoadJitterUs=32;
constexpr uint32_t kStopNarrow=1,kStopOld=2,kStopIsr=4,kStopCore1=8;
// Build 19: all six lanes run with six different counts and turn every 64 blocks (the
// pattern of RENDER variant 8) in place of lane 1 alone going one way. The pad counter of
// lane 1 counts both ways, so it is held against the pulses booked without their sign
// (what was linked less what the stops took back), and the rises of DIR against the turns
// booked the same way.
constexpr uint32_t kStopSix=16;
// The stop from another context comes as the build makes it now, from one context only.
inline bool stops_mode_ok(uint32_t m){const uint32_t b=m&~kStopSix;return m<32 && (b<=3 || b==4 || b==5 || b==8 || b==9);}
// RENDER: which case of S1.8 a variant is. 1 as the design wrote it (six lanes of 250, all
// turning); 2 the hard case (six different counts, all turning: no two lanes share their
// words); 0 a variant for attribution or a diagnostic, no verdict of S1.8.
constexpr int kRenderOther=0,kRenderWritten=1,kRenderHard=2;
inline int render_case(uint32_t variant){return variant==0?kRenderWritten:variant==8?kRenderHard:kRenderOther;}
inline const char* render_case_text(int c){return c==kRenderWritten?"written":c==kRenderHard?"hard":"other";}
struct StopsSum {
    uint32_t asked=0,n=0,bad=0,over=0,late=0,none=0,stuck=0,live_bad=0,cleared_min=0,narrows=0;
    uint32_t late_clear=0,first_bad=0;     // build 15: the first fill of a stop later than its time, or not the one revoke() names
    uint32_t after_link=0;                 // build 17: blocks linked between a hard stop and the next order to render
    bool narrow=false,eof=false,exact=false,linked=false,addr_ok=false,udf=false;
};
inline bool stops_ok(const StopsSum& v) {
    if(!v.asked || v.n!=v.asked)return false;
    if(v.bad || v.over || v.late || v.none || v.stuck || v.live_bad || !v.cleared_min)return false;
    if(!v.exact || !v.linked || v.udf)return false;
    if(v.late_clear || v.first_bad || v.after_link)return false;
    if(v.narrow && (!v.eof || v.narrows<v.n))return false;
    if((v.narrow || v.eof) && !v.addr_ok)return false;
    return true;
}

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
           V_LEAD,V_STALL,V_CYCLE,V_STOP,V_PANIC,V_HANG,V_RESET,V_GATE,
           V_WALK,V_ADDR,V_STOPS,V_LIVE,V_UNDER,V_RENDER,V_SKEW,
           V_MORE};      // build 17: the second result line of a test      // build 14 (stage S1 of the stream engine)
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
    else if(word(p,"MORE?"))v=V_MORE;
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
            // OPEN [options: 1 = end-of-frame flag on every data block, 2 = descriptor write-back,
            //       4 = the two bytes of a word swapped on the way out, 8 = the engine tests render
            //       in a task on core 1 (build 17), 16 = control: a rendered block is linked without
            //       the look at the hand-off, as build 15 did, 32 = with 8: the render task as build 19
            //       had it] [guard_us] [block words: 500|1000|2000]
            v=V_OPEN;c.a[1]=2000;c.a[2]=kBlockSamples;
            if(*p && !arg(p,c.a[0],0,63))return false;
            if((c.a[0]&kOptRender19) && !(c.a[0]&kOptCore1))return false;
            if(*p && !arg(p,c.a[1],100,4000))return false;
            if(*p && (!arg(p,c.a[2],500,2000) || (c.a[2]!=500 && c.a[2]!=1000 && c.a[2]!=2000)))return false;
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
            // WIDTH <mode 0 random|1 seam|2 dense> <pad 0..2> <seed> <ms>
            v=V_WIDTH;
            if(!arg(p,c.a[0],0,kWidthDense) || !arg(p,c.a[1],0,kPads-1) || !arg(p,c.a[2],1,UINT32_MAX) || !arg(p,c.a[3],10,3600000))return false;
        } else if(word(p,"LEAD")) {
            // LEAD <reps>
            v=V_LEAD;if(!arg(p,c.a[0],1,10000))return false;
        } else if(word(p,"STALL")) {
            // STALL <ms> <mode 0 renderer only|1 interrupts off>
            v=V_STALL;
            if(!arg(p,c.a[0],1,1000) || !arg(p,c.a[1],0,1) || (c.a[1]==1 && c.a[0]>100))return false;
        } else if(word(p,"WALK")) {
            // WALK <reps>
            v=V_WALK;if(!arg(p,c.a[0],1,1000))return false;
        } else if(word(p,"ADDR")) {
            // ADDR <pulses on pad 0> <blocks between pauses>
            v=V_ADDR;if(!number(p,c.pulses,1,4000000000000ull) || !arg(p,c.a[1],1,10000000))return false;
        } else if(word(p,"STOPS")) {
            // STOPS <n> <mode 0 time bound|1 bound narrowed by the descriptor address; +2: the stop as build 14 made it (control);
            //       +4: the stop comes from a timer interrupt on core 0; +8: from a task on core 1 (build 17);
            //       +16: six lanes of different counts that turn (build 19)> <seed>
            v=V_STOPS;if(!arg(p,c.a[0],1,1000000) || !arg(p,c.a[1],0,25) || !stops_mode_ok(c.a[1]) || !arg(p,c.a[2],1,UINT32_MAX))return false;
        } else if(word(p,"LIVE")) {
            // LIVE <seconds> <seed>
            v=V_LIVE;if(!arg(p,c.a[0],1,86400) || !arg(p,c.a[1],1,UINT32_MAX))return false;
        } else if(word(p,"UNDER")) {
            // UNDER <n> <mode 0 as designed|1 control: the idle buffers keep their first DIR word> <seed>
            v=V_UNDER;if(!arg(p,c.a[0],1,1000000) || !arg(p,c.a[1],0,1) || !arg(p,c.a[2],1,UINT32_MAX))return false;
        } else if(word(p,"RENDER")) {
            // RENDER <ms> <us a stand-in for the track tick burns every 500 us> [variant: +1 the renderer of build 14, +2 no lane turns, +4 one lane,
            //        +8 six different counts, +16 interrupts masked around every block, +32 the renderer from flash,
            //        +64*(L+1) the interrupt line L of the CPU alone held off around every block]; one of 2, 4, 8 at most
            //        [us a task of core 1 burns every period (build 19)] [its period, us: 200..2000, 500 if not given]
            //        [where it stands: 0 above the render task, woken from core 0 | 1 below it, woken on core 1 |
            //        2 above it, woken on core 1]
            v=V_RENDER;if(!arg(p,c.a[0],10,3600000) || !arg(p,c.a[1],0,300))return false;
            c.a[4]=kLoadPeriodDefault;
            if(*p && !arg(p,c.a[2],0,63+64*32))return false;
            if(*p && !arg(p,c.a[3],0,300))return false;
            if(*p && !arg(p,c.a[4],kLoadPeriodMin,kLoadPeriodMax))return false;
            if(*p && !arg(p,c.a[5],0,2))return false;
            if(((c.a[2]>>1)&1u)+((c.a[2]>>2)&1u)+((c.a[2]>>3)&1u)>1)return false;
        } else if(word(p,"SKEW")) {
            // SKEW <LCD line on pad 0> <LCD line on pad 1> <readings>
            v=V_SKEW;if(!arg(p,c.a[0],0,kWalkLines-1) || !arg(p,c.a[1],0,kWalkLines-1) || !arg(p,c.a[2],1,1000000))return false;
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
// odd: the stream is open with blocks that are not 1000 words; only LEAD is made for that.
enum Refusal {R_OK=0,R_NO_HOLD,R_BUSY,R_NOT_OPEN,R_OPEN,R_BLOCK};
inline Refusal admit(Verb v,bool hold,bool open,bool busy,bool odd=false) {
    if(v==V_STATUS || v==V_RESULT || v==V_LAST || v==V_HIST || v==V_MORE)return R_OK;     // read-only, any time
    if(!hold)return R_NO_HOLD;
    if(v==V_STOP)return R_OK;
    if(busy)return R_BUSY;
    if(v==V_OPEN || v==V_GATE)return open?R_OPEN:R_OK;
    if(v==V_CLOSE)return R_OK;
    if(!open)return R_NOT_OPEN;       // RUN WIDTH LEAD STALL CYCLE PANIC HANG RESET and the build 14 tests
    return odd && v!=V_LEAD?R_BLOCK:R_OK;
}
inline const char* refusal_text(Refusal r) {
    return r==R_NO_HOLD?"no hold (COM:PRB ENTER)":r==R_BUSY?"test running":r==R_NOT_OPEN?"stream not open":r==R_OPEN?"stream open":
           r==R_BLOCK?"block size not 1000 (only LEAD; CLOSE and OPEN again)":"";
}
// The start of a test (console task) and COM:PRB EXIT (poll task) exclude each other: both
// claim `busy` first, and the start looks at the hold again once it has the claim. A test
// therefore never starts on a hold that is being given back, and the hold is never given
// back under a test that has the claim.
inline Refusal claim_start(std::atomic<bool>& busy,const std::atomic<bool>& hold) {
    bool idle=false;
    if(!busy.compare_exchange_strong(idle,true))return R_BUSY;
    if(!hold.load()){busy.store(false);return R_NO_HOLD;}
    return R_OK;
}
// open is read by the caller's function only with the claim taken (it changes only inside a
// test). True: the hold is given back.
template<class Open> inline bool claim_release(std::atomic<bool>& busy,std::atomic<bool>& hold,Open open) {
    bool idle=false;
    if(!hold.load() || !busy.compare_exchange_strong(idle,true))return false;
    const bool ok=hold.load() && !open();
    if(ok)hold.store(false);
    busy.store(false);
    return ok;
}

// What a PANIC / HANG / RESET test leaves behind (kept where a restart leaves it) and how it
// is judged. Counter values are raw readings of the four hardware counters (they return to
// zero at kCountLimit); hw[i] is the hardware counter of pad 0, pad 1 and filtered pad 0.
//   at_fire  at the moment of the test, with fire[i] counted and linked[] rendered and linked
//   p1, p2   in the panic handler and 12 ms later (panic and hang only: hooked)
//   b1, b2   at the next boot before anything else, and 12 ms later
// boot_clk bit 0: the counters were still clocked at that boot (a restart of the CPUs keeps
// the peripheral clocks; any other reset stops them and the boot readings mean nothing).
constexpr int kCountLimit=32767;
struct Last {
    uint32_t magic,stage,kind,hooked;       // stage 1 armed, 2 read at the boot after, 3 older
    uint32_t hw[3];uint32_t linked[2],fire[3],at_fire[4],p1[4],p2[4],b1[4],b2[4];
    uint32_t boot_lcd,boot_sel[3],boot_enable,boot_levels,boot_clk,released;
};
struct DownVerdict {
    long out1[3],out2[3],boot[3];   // counted since the test: handler, handler + 12 ms, next boot
    long extra[3],extra_boot[3];    // against what was linked and not yet out: above 0 is a pulse too many
    bool counted_boot,moving,judged,ok;
};
// Panic and hang: the handler readings must show nothing extra, and so must the boot
// readings when they are valid. Reset passes no handler: judged by the boot readings alone,
// and not judged (ok=0) without them. Counters still moving at the boot fail either way.
inline DownVerdict judge_down(const Last& l,bool reset) {
    DownVerdict v{};
    v.counted_boot=(l.boot_clk&1u)!=0;
    for(int i=0;i<3;++i) {
        const uint32_t hw=l.hw[i]&3u;
        const auto since=[&](uint32_t raw){return long((raw%uint32_t(kCountLimit)+uint32_t(kCountLimit)-l.at_fire[hw]%uint32_t(kCountLimit))%uint32_t(kCountLimit));};
        const long pending=long(l.linked[i==1?1:0]-l.fire[i]);
        v.out1[i]=since(l.p1[hw]);v.out2[i]=since(l.p2[hw]);v.boot[i]=since(l.b2[hw]);
        v.extra[i]=v.out2[i]-pending;v.extra_boot[i]=v.boot[i]-pending;
        if(l.b1[hw]!=l.b2[hw])v.moving=true;
    }
    const bool handler=l.hooked && v.extra[0]<=0 && v.extra[1]<=0 && v.extra[2]<=0;
    const bool boot=v.counted_boot && !v.moving && v.extra_boot[0]<=0 && v.extra_boot[1]<=0 && v.extra_boot[2]<=0;
    v.judged=reset?v.counted_boot:(l.hooked!=0);
    v.ok=reset?boot:(handler && (!v.counted_boot || boot));
    return v;
}
}
