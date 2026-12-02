// Stream engine ("engine 1", DESIGN-STREAM-ENGINE.md), stage S0: everything of it that is plain
// arithmetic, so the PC tests run the same code as the board. No hardware and no ESP-IDF here.
// The LCD output block plays 16-bit words to twelve pins at 2 MHz (0.5 us a word):
//   bits 0..5   STEP0..5
//   bits 6..11  DIR0..5     (for N lanes: bits N..2N-1)
//   bits 12..15 always 0
// Three parts:
//   Chain<N>     the descriptor chain of the stage-1 probe (R14ProbeModel.h) with signed
//                counts per axis, the DIR word of two idle buffers, staged blocks that can be
//                thrown away, the hard stop that takes pulses back, and the signed bracket
//                for the pin counters.
//   Renderer<N>  signed pulse counts of one block -> 1000 words: pulse shape by rate band, DIR
//                polarity, DIR hold and setup carried across block ends.
//   plan()       pulses of the next block from target - P, where P = linked + staged.
// Integer only (the firmware is built with -ffast-math).
#pragma once
#include <cstdint>

namespace r14stream {
constexpr int kAxes=6;
constexpr int kBlockWords=1000;        // 500 us at 2 MHz
constexpr int kBlockUs=500;
constexpr int kRing=16;                // data blocks
constexpr int kIdleX=kRing,kIdleY=kRing+1,kDescs=kRing+2;      // two idle descriptors, each on its own buffer
constexpr int kGuardUs=2000;           // a link is written at least this long before its block starts
constexpr int kSettleUs=100;           // a block counts as played this long after its end
constexpr int kRevokeLeadUs=100;       // a block is edited only if it starts this far from now (edits take at 75 us, measured)
constexpr int kEditLeadUs=75;          // a buffer written this long before its block starts is played as written (STREAM LEAD: 50 us always, 40 us in part)
// The hard stop's own time: from the reading of `now` to the last word of the first fill. The
// nearest cleared block may start kRevokeLeadUs after `now`, so this is all the time there is.
// Whoever stores the fills has to keep it and to measure it (STREAM STOPS: first_us).
constexpr int kStopFillUs=kRevokeLeadUs-kEditLeadUs;
constexpr int kCap=250;                // pulses per axis per block: 500 kpps
constexpr int kDirHoldWords=32;        // last STEP fall -> DIR change: 16 us (owner decision 4)
constexpr int kDirSetupWords=32;       // DIR change -> first STEP rise: 16 us
// Motors 1, 3 and 5 are mounted mirrored (motorInverted, main/StepDirRuntime.cpp): their DIR
// pin is low for a positive count. Applied by the renderer only; the books are signed counts.
constexpr bool kDirInverted[kAxes]={false,true,false,true,false,true};
// Pulse shape by the rate band of the block (design 2.2). High words:
//   4 (2.0 us) to 250 kpps     (1..125 pulses a block, 8 words or more from rise to rise)
//   3 (1.5 us) to 333 kpps     (126..166, 6 or 7 words)
//   2 (1.0 us) to 500 kpps     (167..250, 4 or 5 words)
// The low after a high is the rest of the spacing: never shorter than that high. The low
// before a high is 1.0 us or more; it is not tied to the high that follows, so a block right
// behind a denser one keeps the shape of its own band.
constexpr int kShapes=3;
constexpr int kHighWords[kShapes]={4,3,2};
constexpr int kMinLowWords=2;          // the shortest low before any STEP rise: 1.0 us
constexpr int kMinPulseWords=4;        // 2 high + 2 low
constexpr int32_t kLongLow=1<<20;      // "words since the last STEP fall" stops counting here

// What the caller stores after a call, with interrupts off since `now` was read: the fills in
// the order given, then the links. A fill sets every word of the buffer of that descriptor.
// The order of the fills matters at a hard stop: the first is the buffer the hardware reaches
// first (as little as kRevokeLeadUs away, and an edit takes 75 us before the block), each
// later one is 500 us or more further off.
struct Patch {int desc,next;};
struct Fill {int desc;uint16_t word;};
struct Ops {
    int fills=0,patches=0;
    Fill fill[kRing+2];Patch patch[2];     // a hard stop: every block and both idles
    void clear(){fills=patches=0;}
};

// The descriptor chain. Slot s is the 500 us from origin+500*s; whatever plays, a data block
// or an idle buffer, takes one slot. A data block links by default to the idle its chain falls
// into, so a renderer that is late leaves the STEP pins low and nothing is replayed.
// The one assumption (measured, STREAM LEAD): the link of the descriptor playing in slot s is
// read by the hardware no earlier than guard_us before slot s+1 starts and no later than that
// start. The link rules (stage, enter, append, the idle that links to itself again) are those
// of r14probe::Chain; read them there. What is new:
//   Signed books.  A block holds its positive and its negative pulses per axis. Three counts:
//                  planned P (linked + staged), linked L (the hardware will play it, once),
//                  retired R (surely played). Position = L once nothing is in flight.
//   Staged.        A block linked while no chain is live is staged: in P, not in L. enter()
//                  makes the staged blocks linked; discard() throws them away, P = L again.
//   DIR.           Each block carries the DIR word the pins have before it and after it.
//                  The idle a chain falls into holds STEP low and the DIR word of the chain's
//                  tail: it is filled only while the hardware cannot reach it, in the same
//                  call as the link that is accepted. A late renderer gives silence with DIR
//                  unchanged, and the next chain starts from that DIR.
//   Underrun.      `missed` counts the times a live chain ended (its tail's link may have
//                  been read before the next block was linked). The engine keeps one chain
//                  live for a session, so for it every count is an underrun. A block that
//                  came too late is staged, not lost: enter it later or discard it.
//   Hard stop.     revoke() takes the pulses of every block that starts kRevokeLeadUs or more
//                  from now out of L; the caller clears those buffers. Every buffer the
//                  hardware plays behind the first cleared block, an idle between two chains
//                  too, then holds one DIR word: that of the last block left intact.
template<int N> struct Chain {
    static_assert(N>=1 && N<=8,"2N bits of a 16-bit word");
    struct Block {
        bool used=false,staged=false;int64_t lo=0,hi=0;uint32_t seq=0;
        uint16_t pos[N]={},neg[N]={};      // pulses with DIR for a rising and for a falling count
        uint16_t dir_in=0,dir_out=0;       // the DIR bits before the first and after the last word
    };
    int64_t origin=0;int32_t guard=kGuardUs,settle=kSettleUs;
    int next[kDescs];
    Block block[kRing];
    bool live=false;int tail=-1;int64_t tail_lo=-1,tail_hi=-1;
    int idle=kIdleX;                  // live: the idle this chain falls into; else the idle the hardware loops in (or will)
    int restore=-1;int64_t restore_slot=0;
    int staged=0,first=-1,stage_tail=-1;
    uint32_t seq=0,entries=0,missed=0,discards=0,revokes=0,narrows=0;
    uint64_t blocks=0;
    int64_t planned[N],linked[N],retired[N];
    // Build 47: the last kPast blocks retired, as played (earliest start, latest end of the slot, pulses): the E-stop cut
    // classes the blocks of the last few ms by slot (R14EStopPause.h), and a block that played surely leaves the ring 100 us
    // after its slot.
    static constexpr int kPast=8;
    struct Past {int64_t t0=0,t1=0;uint16_t pos[N]={},neg[N]={};};
    Past past[kPast];int past_w=0,past_n=0;
    uint16_t idle_word[2];            // what the buffers of kIdleX and kIdleY hold
    uint16_t dir_linked=0;            // DIR after the last linked block: the pins at rest
    uint16_t dir_planned=0;           // DIR after the last block linked or staged: where the renderer stands
    Chain(){reset(0,kGuardUs,kSettleUs,0);}
    // dir: the DIR bits the pins have now; both idle buffers must hold that word. The caller
    // sets the descriptor links to next[] as it stands after this call (every data block to
    // kIdleY, each idle to itself); from then on they change only by the patches returned.
    void reset(int64_t origin_us,int32_t guard_us,int32_t settle_us,uint16_t dir) {
        origin=origin_us;guard=guard_us;settle=settle_us;
        for(int i=0;i<kDescs;++i)next[i]=i<kRing?kIdleY:i;
        for(int i=0;i<kRing;++i)block[i]=Block();
        live=false;tail=-1;tail_lo=tail_hi=-1;idle=kIdleX;restore=-1;restore_slot=0;
        staged=0;first=stage_tail=-1;
        seq=entries=missed=discards=revokes=narrows=0;blocks=0;
        for(int a=0;a<N;++a)planned[a]=linked[a]=retired[a]=0;
        past_w=past_n=0;
        idle_word[0]=idle_word[1]=dir_linked=dir_planned=dir;
    }
    int64_t start(int64_t slot) const {return origin+slot*kBlockUs;}
    // Smallest slot whose start is at or after t.
    int64_t slot_from(int64_t t) const {const int64_t d=t-origin;return d<=0?0:(d+kBlockUs-1)/kBlockUs;}
    int64_t slot_now(int64_t now) const {const int64_t d=now-origin;return d<0?-1:d/kBlockUs;}
    // Slots the tail is kept ahead of now, and the blocks an entry is made with.
    int want() const {const int n=guard/kBlockUs+3;return n<kRing?n:kRing;}
    int64_t ahead(int64_t now) const {return live?tail_lo-slot_now(now):0;}
    static int64_t net(const Block& b,int a){return int64_t(b.pos[a])-int64_t(b.neg[a]);}
    bool over(const Block& b,int64_t now) const {return start(b.hi+1)+settle<=now;}
    // Blocks whose slot is surely over and whose link is surely read leave the ring; the idle
    // entered from links to itself again once the hardware has surely left it (its last slot
    // over by `settle`, as for a block: the next entry fills that buffer). Returns the number
    // of link writes in out (0 or 1).
    int maintain(int64_t now,Patch* out) {
        for(int i=0;i<kRing;++i) {
            Block& b=block[i];
            if(!b.used || b.staged || start(b.hi+1)+settle>=now)continue;
            for(int a=0;a<N;++a)retired[a]+=net(b,a);
            {Past& q=past[past_w];q.t0=start(b.lo);q.t1=start(b.hi+1);for(int a=0;a<N;++a){q.pos[a]=b.pos[a];q.neg[a]=b.neg[a];}
             past_w=(past_w+1)%kPast;if(past_n<kPast)++past_n;}
            b.used=false;
            if(i==tail && live){live=false;++missed;}      // the chain ran out: the hardware idles
        }
        if(restore>=0 && start(restore_slot)+settle<now){out[0]=Patch{restore,restore};next[restore]=restore;restore=-1;return 1;}
        return 0;
    }
    int free_block() const {for(int i=0;i<kRing;++i)if(!block[i].used)return i;return -1;}
    // Block d is known to play in slot lo..hi (r14probe::eof_window: the descriptor address
    // against the time bound). Every block of the same chain follows it slot by slot, so
    // all of them take the same cut, and so does the tail when it is of that chain (appends
    // then keep it) and the time the idle entered from may link to itself again. A chain is
    // told from the one before it by lo - seq: an entry is two slots or more behind the old
    // tail. False: not a linked block, or lo..hi is not inside its bound; nothing changed.
    bool narrow(int d,int64_t lo,int64_t hi) {
        if(d<0 || d>=kRing || !block[d].used || block[d].staged)return false;
        const Block& b=block[d];
        if(lo>hi || lo<b.lo || hi>b.hi)return false;
        const int64_t up=lo-b.lo,down=b.hi-hi,id=b.lo-int64_t(b.seq);
        if(!up && !down)return true;
        const bool newest=tail>=0 && block[tail].used && !block[tail].staged && block[tail].lo-int64_t(block[tail].seq)==id;
        for(int i=0;i<kRing;++i) {
            Block& x=block[i];
            if(x.used && !x.staged && x.lo-int64_t(x.seq)==id){x.lo+=up;x.hi-=down;}
        }
        if(newest){tail_lo+=up;tail_hi-=down;if(restore>=0)restore_slot-=down;}
        ++narrows;
        return true;
    }
    // Links block d (rendered from dir_planned; counts and the DIR bits after it given) at time
    // now: appended to a live chain (linked), else staged. False: not taken, nothing changed.
    bool link(int64_t now,int d,const uint16_t pos[N],const uint16_t neg[N],uint16_t dir_out,Ops& ops) {
        ops.clear();
        if(d<0 || d>=kRing || block[d].used)return false;
        if(live && now>=start(tail_lo+1)-guard){live=false;++missed;}      // the tail's link may be read: too late
        Block& b=block[d];
        b=Block();b.used=true;b.dir_in=dir_planned;b.dir_out=dir_out;
        for(int a=0;a<N;++a){b.pos[a]=pos[a];b.neg[a]=neg[a];planned[a]+=net(b,a);}
        if(live) {
            // The tail's link is unread, so the hardware is not in the idle and cannot get
            // there before d has played: the idle takes the DIR of the new tail now.
            if(idle_word[idle-kIdleX]!=dir_out){ops.fill[ops.fills++]=Fill{idle,dir_out};idle_word[idle-kIdleX]=dir_out;}
            next[d]=idle;ops.patch[ops.patches++]=Patch{d,idle};
            next[tail]=d;ops.patch[ops.patches++]=Patch{tail,d};
            ++tail_lo;++tail_hi;
            b.lo=tail_lo;b.hi=tail_hi;b.seq=seq++;
            for(int a=0;a<N;++a)linked[a]+=net(b,a);
            tail=d;++blocks;dir_linked=dir_out;
        } else {
            // The other idle is filled at the entry, not here: the hardware may still loop in
            // it until the last entry is surely read.
            const int other=idle==kIdleX?kIdleY:kIdleX;
            next[d]=other;ops.patch[ops.patches++]=Patch{d,other};
            if(staged){next[stage_tail]=d;ops.patch[ops.patches++]=Patch{stage_tail,d};} else first=d;
            stage_tail=d;++staged;b.staged=true;
        }
        dir_planned=dir_out;
        return true;
    }
    // Links the idle to the staged chain. False: not now (nothing staged, a chain is live, or
    // the last entry is not surely read yet). The first staged block may start at the next
    // slot edge after now: the caller enters only when the buffer of that block was complete
    // 75 us before that edge (a block rendered in an earlier service call always is).
    bool enter(int64_t now,Ops& ops) {
        ops.clear();
        if(live || !staged)return false;
        const int other=idle==kIdleX?kIdleY:kIdleX;
        if(restore>=0 || next[other]!=other || next[idle]!=idle)return false;
        // The hardware reaches the idle a slot after the old tail and plays it once at least.
        int64_t lo=slot_from(now),hi=slot_from(now+guard);
        if(lo<tail_lo+2)lo=tail_lo+2;
        if(hi<tail_hi+2)hi=tail_hi+2;
        int d=first;
        for(int i=0;i<staged;++i,d=next[d]) {
            Block& b=block[d];
            b.staged=false;b.lo=lo+i;b.hi=hi+i;b.seq=uint32_t(i);
            for(int a=0;a<N;++a)linked[a]+=net(b,a);
            ++blocks;
        }
        // The hardware is in `idle` or on its way there; the other idle is out of its reach
        // until the staged blocks have played. It takes the DIR of their tail.
        const uint16_t dir=block[stage_tail].dir_out;
        if(idle_word[other-kIdleX]!=dir){ops.fill[ops.fills++]=Fill{other,dir};idle_word[other-kIdleX]=dir;}
        next[idle]=first;ops.patch[ops.patches++]=Patch{idle,first};
        restore=idle;restore_slot=hi;idle=other;
        tail=stage_tail;tail_lo=lo+staged-1;tail_hi=hi+staged-1;
        live=true;seq=uint32_t(staged);staged=0;first=stage_tail=-1;++entries;
        dir_linked=dir;
        return true;
    }
    // Throws the staged blocks away: P = L. Returns the DIR bits of the last linked block; the
    // renderer goes back to them (Renderer::restore). Nothing to store: staged blocks are out
    // of the hardware's reach and their links are written again when the blocks are reused.
    uint16_t discard() {
        for(int i=0;i<kRing;++i)if(block[i].used && block[i].staged)block[i].used=false;
        if(staged)++discards;
        staged=0;first=stage_tail=-1;
        for(int a=0;a<N;++a)planned[a]=linked[a];
        dir_planned=dir_linked;
        return dir_linked;
    }
    // Hard stop (the inhibit is written before this call). Staged blocks are discarded. Every
    // linked block that starts kRevokeLeadUs or more from now is cleared: its pulses leave L,
    // and ops fills its buffer with the DIR word of the last block left intact, STEP low.
    // The fills come in the order the hardware plays the buffers, the nearest first. An idle
    // lies in that path twice at most: the idle between two chains, when the chain entered
    // last was entered before the tail of the one before it had played and that tail is
    // cleared (it follows the tail and still holds the old DIR word of that tail; it is
    // behind a cleared block, so out of reach for 600 us); and the idle the newest chain
    // falls into, last, behind them all. P = L.
    // doubt[a]: pulses of the blocks left intact that may still reach the pin after now.
    // Returns the number of blocks cleared; the renderer goes back to dir_linked.
    int revoke(int64_t now,Ops& ops,uint32_t doubt[N]) {
        ops.clear();discard();++revokes;
        int order[kRing],n=0;
        for(int a=0;a<N;++a)doubt[a]=0;
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used)continue;
            if(start(b.lo)>=now+kRevokeLeadUs) {
                int k=n++;
                for(;k>0 && block[order[k-1]].lo>b.lo;--k)order[k]=order[k-1];
                order[k]=i;
            } else if(!over(b,now)) for(int a=0;a<N;++a)doubt[a]+=uint32_t(b.pos[a])+uint32_t(b.neg[a]);
        }
        if(!n)return 0;
        const uint16_t dir=block[order[0]].dir_in;
        for(int k=0;k<n;++k) {
            Block& b=block[order[k]];
            for(int a=0;a<N;++a){linked[a]-=net(b,a);b.pos[a]=b.neg[a]=0;}
            b.dir_in=b.dir_out=dir;
            ops.fill[ops.fills++]=Fill{order[k],dir};
            const int behind=next[order[k]];       // the idle between two chains, when this was the older tail
            if(behind>=kRing && behind!=idle && idle_word[behind-kIdleX]!=dir){ops.fill[ops.fills++]=Fill{behind,dir};idle_word[behind-kIdleX]=dir;}
        }
        if(idle_word[idle-kIdleX]!=dir){ops.fill[ops.fills++]=Fill{idle,dir};idle_word[idle-kIdleX]=dir;}
        dir_linked=dir_planned=dir;
        for(int a=0;a<N;++a)planned[a]=linked[a];
        return n;
    }
    // The block revoke(now) clears first and the word it fills it with, without a change to
    // the chain: -1 when it clears none. For a caller that stores that fill before anything
    // else (kStopFillUs); revoke(now) with the same `now` then gives it as ops.fill[0].
    int nearest(int64_t now,uint16_t* word) const {
        int d=-1;
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used || b.staged || start(b.lo)<now+kRevokeLeadUs)continue;
            if(d<0 || b.lo<block[d].lo)d=i;
        }
        if(d>=0)*word=block[d].dir_in;
        return d;
    }
    // Nothing staged, and nothing linked can still play: the hardware is in an idle.
    bool quiet(int64_t now) const {return !staged && (tail<0 || start(tail_hi+1)+settle<=now);}
    // No pulse in flight: every linked block that holds a pulse is surely over. True in a
    // dwell of a live chain. The pin counters must then read L exactly.
    bool at_rest(int64_t now) const {
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used || b.staged || over(b,now))continue;
            for(int a=0;a<N;++a)if(b.pos[a] || b.neg[a])return false;
        }
        return true;
    }
    // The bracket for a signed pin counter at now. R = blocks surely over. A block possibly
    // begun and not surely over may have given any part of its pulses:
    //   R - (negative pulses pending) <= counter <= R + (positive pulses pending).
    void bounds(int64_t now,int64_t lo[N],int64_t hi[N]) const {
        for(int a=0;a<N;++a)lo[a]=hi[a]=retired[a];
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used || b.staged)continue;
            if(over(b,now)){for(int a=0;a<N;++a){lo[a]+=net(b,a);hi[a]+=net(b,a);}}
            else if(start(b.lo)<=now){for(int a=0;a<N;++a){lo[a]-=b.neg[a];hi[a]+=b.pos[a];}}
        }
    }
    // L when no pulse of the axis is in flight (exact), else R.
    int64_t position(int64_t now,int a) const {
        int64_t r=retired[a];bool flight=false;
        for(int i=0;i<kRing;++i) {
            const Block& b=block[i];
            if(!b.used || b.staged)continue;
            if(over(b,now))r+=net(b,a);
            else if(b.pos[a] || b.neg[a])flight=true;
        }
        return flight?r:linked[a];
    }
};

// Signed pulse counts of one block -> its 1000 words. State per axis, carried across block
// ends: the direction on the DIR pin and the words since the last STEP fall.
//   Pulses.   c pulses share the words from `start` to the block end evenly: pulse k rises at
//             start + k*W/c (W = 1000 - start, integer division), so the spacing varies by one
//             word at most and the count is exact. Every pulse lies in the block with its
//             whole low: a block ends with at least as many low words as its last high had.
//   Phase.    The first pulse of a block rises at `start`, so the time from any rise to the
//             next is the spacing of the block the earlier rise is in. At a steady whole
//             count per block the spacing is even across the block ends too. Nothing more can
//             be carried: the planner gives whole counts per block, so the phase of an
//             accumulator is zero at every block end. A rate that is not a whole number of
//             pulses per block therefore alternates between the spacings of the two counts
//             (1, 2, 1, 2 a block gives 500, 250, 250 us; an even 333 us would need targets
//             finer than one count, or a look at the next block). Under one pulse per block
//             every pulse rises at a block start.
//   Shape.    By the band of the count (kHighWords): 4 words high to 125 a block, 3 to 166,
//             2 above. Behind a reversal the words left may be too few for the band; then the
//             longest high that leaves a low as long as itself.
//   start.    0; later after a reversal, and where the low before the first rise would be
//             under kMinLowWords (only after restore()).
//   Reversal. The first pulse against the DIR pin: DIR changes `hold` words after the last
//             STEP fall (at word 0 if that long has passed), the first rise comes `setup`
//             words later. Both in the same block as the pulses, so a block that holds no
//             pulse of an axis never moves its DIR.
//   Time the hardware spends in an idle buffer is not counted here: the low was longer than
//   the renderer thinks, never shorter.
// Two words of a block as one: the word at the lower address is the low half (the bytes of
// a block are little-endian words, and so is every machine this is built for).
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__!=__ORDER_LITTLE_ENDIAN__
#error "R14StreamModel.h: little-endian only"
#endif
#if defined(__GNUC__)
typedef uint32_t __attribute__((may_alias)) Pair;
#else
typedef uint32_t Pair;
#endif
template<int N> struct Renderer {
    static_assert(N>=1 && N<=8,"2N bits of a 16-bit word");
    struct Lane {int8_t sign=1;int32_t since_fall=kLongLow;};
    Lane lane[N];
    bool inverted[N];
    int32_t hold=kDirHoldWords,setup=kDirSetupWords;
    Renderer(){for(int a=0;a<N;++a)inverted[a]=a<kAxes && kDirInverted[a];}
    static uint16_t step_bit(int a){return uint16_t(1u<<a);}
    static uint16_t dir_bit(int a){return uint16_t(1u<<(N+a));}
    bool dir_level(int a,int sign) const {return (sign>0)!=inverted[a];}
    // The DIR bits as the lanes stand.
    uint16_t dir_word() const {uint16_t w=0;for(int a=0;a<N;++a)if(dir_level(a,lane[a].sign))w|=dir_bit(a);return w;}
    void set(uint16_t dir,int32_t since_fall) {
        for(int a=0;a<N;++a){lane[a].sign=int8_t((((dir>>(N+a))&1)!=0)!=inverted[a]?1:-1);lane[a].since_fall=since_fall;}
    }
    // The pins at rest with these DIR bits (open, engine switch).
    void reset(uint16_t dir){set(dir,kLongLow);}
    // Back to the DIR bits of the last block the hardware keeps (Chain::discard, revoke). The
    // last fall is taken as right at the block end: the longest wait, never too short.
    void restore(uint16_t dir){set(dir,0);}
    // A pulse of this direction: the word DIR changes at (-1: no change) and the first word
    // a pulse may rise at.
    int dir_change(int a,int sign) const {
        const Lane& l=lane[a];
        if(sign==l.sign)return -1;
        return hold>l.since_fall?hold-l.since_fall:0;
    }
    int first_word(int a,int sign) const {
        const Lane& l=lane[a];
        const int change=dir_change(a,sign);
        int at=change<0?0:change+setup;
        if(kMinLowWords>l.since_fall && kMinLowWords-l.since_fall>at)at=kMinLowWords-l.since_fall;
        return at;
    }
    // The most pulses the next block can hold on this axis in this direction: 250, or fewer
    // behind a reversal (234 with 16 us + 16 us right after a pulse).
    int room(int a,int sign) const {
        const int at=first_word(a,sign);
        if(at>=kBlockWords)return 0;
        const int n=(kBlockWords-at)/kMinPulseWords;
        return n<kCap?n:kCap;
    }
    // Renders one block: n[a] pulses, the sign is the direction of the count. A count beyond
    // room() is cut to it. pos/neg: what the words hold, to be booked. Returns the DIR bits
    // after the block (Chain::link dir_out).
    // Three passes, each over what it needs only (build 14 took 222 us for six lanes of 250 and
    // 395 us when all six turned; measured, STREAM RENDER):
    //   plan    per lane: count, first word, shape, the word DIR changes at. A lane depends on
    //           its own state alone, so all lanes are planned before a word is written.
    //   fill    every word once, with the DIR word that holds there: the changes in the order
    //           of their words. No pass over the block per reversal.
    //   pulses  pulse k rises at start + floor(k*W/c). The position is kept in 16.16 fixed
    //           point with the step rounded up: k*step is above k*W/c by less than
    //           k*c/65536 of 1/c, and that is under 1/c for k, c <= 250 (250*250 < 65536), so
    //           the whole part is the same floor. render_ref() is the definition; the two
    //           are compared word by word on the PC for every count and start.
    // Build 16 (build 15 took 122 us with nothing between, measured; 17 cycles a pulse):
    //   groups  lanes with the same count and first word have their pulses in the same
    //           words: one pass sets the STEP bits of all of them. Six lanes of 250 are one
    //           group.
    //   pairs   two words are written at once where they lie on a 4-byte boundary: the fill,
    //           and the pulses of a group whose spacing is a whole even number of words.
    //   first   the first group of a block without a DIR change finds the same word under
    //           every pulse, the one the fill wrote: its words are stored, not read (two
    //           words high only, the shape of the highest counts).
    //   nothing is read from a table and the fall of the last pulse is found in the plan,
    //           so the two passes over the block are loops of loads and stores alone.
    uint16_t render(uint16_t* block,const int32_t n[N],uint16_t pos[N],uint16_t neg[N]) {
        static_assert(kCap*kCap<65536 && kBlockWords<32768,"16.16 pulse positions");
        static_assert(kShapes==3,"the shape by two comparisons");
        struct Group {uint32_t step,bits;int32_t c,start,high;};
        Group group[N];int groups=0;
        int32_t change_at[N];uint16_t change_bit[N];int changes=0;
        uint16_t word=dir_word();
        for(int a=0;a<N;++a) {
            Lane& l=lane[a];
            pos[a]=neg[a]=0;
            const int sign=n[a]<0?-1:1;
            int c=n[a]<0?(n[a]<-kCap?kCap:-n[a]):(n[a]>kCap?kCap:n[a]);
            const int most=room(a,sign);
            if(c>most)c=most;
            if(!c){l.since_fall=l.since_fall<kLongLow-kBlockWords?l.since_fall+kBlockWords:kLongLow;continue;}
            const int start=first_word(a,sign);
            const int space=(kBlockWords-start)/c;
            const int high=space>=2*kHighWords[0]?kHighWords[0]:space>=2*kHighWords[1]?kHighWords[1]:kHighWords[2];
            const int change=dir_change(a,sign);
            if(change>=0) {
                int k=changes++;
                for(;k>0 && change_at[k-1]>change;--k){change_at[k]=change_at[k-1];change_bit[k]=change_bit[k-1];}
                change_at[k]=change;change_bit[k]=dir_bit(a);
                l.sign=int8_t(sign);
            }
            const uint32_t w=uint32_t(kBlockWords-start),step=((w<<16)+uint32_t(c)-1u)/uint32_t(c);
            l.since_fall=kBlockWords-(start+int32_t((uint32_t(c-1)*step)>>16)+high);
            int g=0;
            while(g<groups && (group[g].c!=c || group[g].start!=start))++g;
            if(g==groups){group[g].step=step;group[g].bits=0;group[g].c=c;group[g].start=start;group[g].high=high;++groups;}
            group[g].bits|=step_bit(a);
            if(sign>0)pos[a]=uint16_t(c);else neg[a]=uint16_t(c);
        }
        {
            uint16_t* p=block;
            for(int k=0;k<changes;++k) {
                p=fill(p,block+change_at[k],word);
                word=uint16_t(word^change_bit[k]);
            }
            fill(p,block+kBlockWords,word);
        }
        for(int g=0;g<groups;++g) {
            const int32_t c=group[g].c,high=group[g].high;
            const uint32_t bit=group[g].bits,step=group[g].step;
            uint16_t* const base=block+group[g].start;
            const bool first=!g && !changes && high==2;
            if(!(step&0x1ffffu) && !(uintptr_t(base)&2u)) {
                // Every pulse of the group begins a pair: the spacing is a whole even number of words.
                Pair* const q=reinterpret_cast<Pair*>(base);
                const uint32_t both=bit*0x10001u,pairs=step>>17;
                uint32_t i=0;
                if(first){const uint32_t v=uint32_t(word)*0x10001u|both;for(int32_t k=0;k<c;++k){q[i]=v;i+=pairs;}}
                else if(high==2) for(int32_t k=0;k<c;++k){q[i]|=both;i+=pairs;}
                else if(high==3) for(int32_t k=0;k<c;++k){q[i]|=both;base[2*i+2]=uint16_t(base[2*i+2]|bit);i+=pairs;}
                else for(int32_t k=0;k<c;++k){const uint32_t x=q[i],y=q[i+1];q[i]=x|both;q[i+1]=y|both;i+=pairs;}
                continue;
            }
            uint32_t at=0;
            if(first){const uint16_t v=uint16_t(word|bit);for(int32_t k=0;k<c;++k){uint16_t* const q=base+(at>>16);at+=step;q[0]=v;q[1]=v;}}
            else if(high==2) for(int32_t k=0;k<c;++k){uint16_t* const q=base+(at>>16);at+=step;const uint32_t x=q[0],y=q[1];q[0]=uint16_t(x|bit);q[1]=uint16_t(y|bit);}
            else if(high==3) for(int32_t k=0;k<c;++k){uint16_t* const q=base+(at>>16);at+=step;const uint32_t x=q[0],y=q[1],z=q[2];q[0]=uint16_t(x|bit);q[1]=uint16_t(y|bit);q[2]=uint16_t(z|bit);}
            else for(int32_t k=0;k<c;++k){uint16_t* const q=base+(at>>16);at+=step;const uint32_t x=q[0],y=q[1],z=q[2],v=q[3];q[0]=uint16_t(x|bit);q[1]=uint16_t(y|bit);q[2]=uint16_t(z|bit);q[3]=uint16_t(v|bit);}
        }
        return dir_word();
    }
    // The words from p up to e set to one value, two at a time between the 4-byte
    // boundaries. Returns e.
    static uint16_t* fill(uint16_t* p,uint16_t* const e,uint16_t word) {
        if(p<e && (uintptr_t(p)&2u))*p++=word;
        Pair* q=reinterpret_cast<Pair*>(p);
        const uint32_t both=uint32_t(word)*0x10001u;
        int32_t pairs=int32_t(e-p)>>1;
        for(;pairs>=4;pairs-=4,q+=4){q[0]=both;q[1]=both;q[2]=both;q[3]=both;}
        for(;pairs>0;--pairs)*q++=both;
        p=reinterpret_cast<uint16_t*>(q);
        if(p<e)*p++=word;
        return e;
    }
    // The definition of render(), as build 14 ran it: one lane after the other, a pass over
    // the rest of the block for a reversal, the pulse positions by an error term. Kept for the
    // comparison on the PC and for the measurement on the board (STREAM RENDER, ref).
    uint16_t render_ref(uint16_t* block,const int32_t n[N],uint16_t pos[N],uint16_t neg[N]) {
        const uint16_t before=dir_word();
        for(int i=0;i<kBlockWords;++i)block[i]=before;
        for(int a=0;a<N;++a) {
            Lane& l=lane[a];
            pos[a]=neg[a]=0;
            const int sign=n[a]<0?-1:1;
            int c=n[a]<0?(n[a]<-kCap?kCap:-n[a]):(n[a]>kCap?kCap:n[a]);
            const int most=room(a,sign);
            if(c>most)c=most;
            if(!c){l.since_fall=l.since_fall<kLongLow-kBlockWords?l.since_fall+kBlockWords:kLongLow;continue;}
            // The longest high the spacing allows: the band of c when the block starts at word
            // 0. c <= room(), so the shortest always fits.
            const int start=first_word(a,sign);
            int high=kHighWords[kShapes-1];
            for(int s=0;s<kShapes;++s) {
                high=kHighWords[s];
                if((kBlockWords-start)/c>=2*high)break;
            }
            const int change=dir_change(a,sign);
            if(change>=0) {
                const uint16_t bit=dir_bit(a);
                for(int i=change;i<kBlockWords;++i)block[i]^=bit;
                l.sign=int8_t(sign);
            }
            const int w=kBlockWords-start,q=w/c,r=w%c;
            const uint16_t bit=step_bit(a);
            int at=start,err=0,last=start;
            for(int k=0;k<c;++k) {
                for(int i=0;i<high;++i)block[at+i]|=bit;
                last=at;at+=q;err+=r;
                if(err>=c){err-=c;++at;}
            }
            l.since_fall=kBlockWords-(last+high);
            if(sign>0)pos[a]=uint16_t(c);else neg[a]=uint16_t(c);
        }
        return dir_word();
    }
};

// The hand-off between the one context that renders and whoever books. A block is rendered
// outside the caller's lock, from the lane state the renderer keeps and for the chain as it
// stood when the block was chosen; a hard stop, a discard or a reset may come in between,
// from any context (the same task, an interrupt, the other core). Every call here is made
// with the caller's lock held, the lock that guards the chain.
//   cut()    by whoever calls Chain::revoke, discard or reset, in the same critical section.
//            The renderer's lanes are not touched there: they belong to the rendering context.
//   begin()  by the renderer when it chooses a block. True: books were cut since its last
//            block (or that block was dropped), so Renderer::restore(Chain::dir_planned) comes
//            first.
//   end()    by the renderer before the link. feed: blocks are still asked for. False: the
//            block is dropped, nothing is linked and nothing is booked; the buffer was free
//            and stays free.
//   fresh()  behind a reset of chain and renderer together: nothing to restore.
// busy: a block is being rendered. Buffers and lane state may be given up only while it is
// false and no block can be chosen (feed off).
struct Handoff {
    uint32_t gen=0,seen=0;bool busy=false,stale=false;
    void cut(){++gen;}
    void fresh(){seen=gen;stale=false;}
    bool begin(){const bool back=stale || seen!=gen;seen=gen;stale=false;busy=true;return back;}
    bool end(bool feed){busy=false;if(feed && seen==gen)return true;stale=true;return false;}
};

// The planner. n[a] = clamp(target - P, -250..+250), cut to what the renderer can place behind
// a reversal. P is linked + staged (Chain::planned), never L alone: planning from L would
// render the pulses of the staged blocks again in every block until the entry.
// An ordered stop is target = P: every block from then on is all low.
template<int N> inline void plan(const int64_t* target,const Chain<N>& chain,const Renderer<N>& renderer,int32_t* n) {
    for(int a=0;a<N;++a) {
        const int64_t d=target[a]-chain.planned[a];
        const int sign=d<0?-1:1;
        int64_t c=d<0?-d:d;
        const int most=renderer.room(a,sign);
        if(c>most)c=most;
        n[a]=sign*int32_t(c);
    }
}
}
