// Build 21: the stream engine ("engine 1") on MOTOR 0 ONLY, the early-reversal pattern.
// A triangle in position on axis 0: a constant rate per leg (rate pulses/s), n pulses out
// and n back (centred: n/2 out, legs of n about the start, n/2 back), whole cycles only,
// so the pattern ends exactly where it began. The renderer keeps the DIR hold and setup at
// every reversal (R14StreamModel.h); the generator below is closed on the planned count P
// of the chain, so a block the renderer had to cut (a reversal) never costs a pulse of a leg.
// Nothing here ever writes a target of axes 1-5; m0_ticket_ok() is the refusal the firmware
// applies to every block before it is rendered.
// Build 24, for the proof of what the DRIVE does with the pulses (both off unless asked for;
// a pattern without them is the pattern of build 23, block for block):
//   rate_back  the legs back (every second leg) at another rate than the legs out: a drive
//              that miscounts at one of the two rates drifts from home cycle by cycle.
//   hold_ms    at the end of every leg (the far end, and home) the stream plays hold_ms of
//              blocks without a pulse before it turns: the drive settles and the far end can
//              be looked at. The stream stays open and served; the turn keeps its DIR timing.
// Neither goes with centred legs or a ramp, and such a pattern is bounded in time (kLongMaxUs).
// PC tested: tests/test_r14_stream_m0.cpp.
#pragma once
#include <cstdint>
namespace r14m0 {
constexpr int kAxes=6;
constexpr int32_t kBlockRate=2000;            // blocks per second (500 us each)
constexpr int32_t kRateMax=500000,kRateMin=2000;
// 694.44 pulses per degree of the arm at drive gear 2/1.
constexpr int32_t kLimitDefault=13888;        // 20 degrees: the bound when none is given
constexpr int32_t kLimitCeiling=34722;        // 50 degrees: compiled in, nothing passes it
// The pin counter of axis 0 (R14Commission.cpp setup_counter) returns to zero at +-30000:
// a stream must stay inside it or the bracket check loses its count.
constexpr int32_t kCounterSafe=29000;
constexpr int32_t kNMin=200;
constexpr uint32_t kCyclesMax=20000000;
constexpr int32_t kRampMax=250;               // pulses per block, per block
constexpr int32_t kHoldMaxMs=5000;            // the longest hold at the end of a leg
// A pattern with rate_back or hold_ms plays no longer than this (its pulses at their rates,
// its holds, two blocks a leg): 60 s.
constexpr uint64_t kLongMaxUs=60000000u;
struct Params {
    int32_t rate=0;        // pulses/s of a leg, a whole number of pulses per block
    int32_t n=0;           // pulses of a leg; negative: the first leg goes down
    uint32_t cycles=0;     // whole cycles (out and back)
    bool centred=false;    // legs about the start: n/2 out, then legs of n, n/2 back
    int32_t ramp=0;        // 0: constant rate. Else the rate changes by this many pulses per block, per block
    int32_t limit=kLimitDefault; // furthest from the position at OPEN, pulses
    int32_t rate_back=0;   // pulses/s of the legs back (every second leg); 0: as rate
    int32_t hold_ms=0;     // blocks without a pulse at the end of every leg, ms; 0: none
};
inline int32_t mag(int32_t v){return v<0?-v:v;}
// How far from the start the pattern goes.
inline int32_t excursion(const Params& p){return p.centred?mag(p.n)/2:mag(p.n);}
inline int32_t limit_max(){return kLimitCeiling<kCounterSafe?kLimitCeiling:kCounterSafe;}
inline int32_t back_rate(const Params& p){return p.rate_back?p.rate_back:p.rate;}
// The pattern of build 24: another rate back, or a hold. False: the pattern of build 23.
inline bool extended(const Params& p){return (p.rate_back && p.rate_back!=p.rate) || p.hold_ms;}
// How long an extended pattern plays, us: its pulses at their two rates, its holds, and two
// blocks for every leg (the turn, and a last block not full); never less than the play. Only called inside the bounds of rate, n, cycles and hold.
inline uint64_t long_us(const Params& p) {
    const uint64_t n=uint64_t(p.n<0?-int64_t(p.n):int64_t(p.n));
    const uint64_t cycle=n*1000000u/uint64_t(p.rate)+n*1000000u/uint64_t(back_rate(p))+2u*uint64_t(p.hold_ms)*1000u+2000u;
    return uint64_t(p.cycles)*cycle;
}
// 0: allowed. Else why not (the text of the refusal).
inline const char* refusal(const Params& p) {
    if(p.rate<kRateMin || p.rate>kRateMax || p.rate%kBlockRate)return "RATE";
    if(p.limit<1 || p.limit>kLimitCeiling)return "LIMIT_OVER_CEILING";
    if(p.limit>kCounterSafe)return "LIMIT_OVER_PIN_COUNTER";
    if(mag(p.n)<kNMin)return "N_TOO_SMALL";
    if(p.centred && (p.n&1))return "N_ODD_CENTRED";
    if(excursion(p)>p.limit)return "N_OVER_LIMIT";
    if(p.cycles<1 || p.cycles>kCyclesMax)return "CYCLES";
    if(p.ramp<0 || p.ramp>kRampMax)return "RAMP";
    if(p.rate_back && (p.rate_back<kRateMin || p.rate_back>kRateMax || p.rate_back%kBlockRate))return "RATE_BACK";
    if(p.hold_ms<0 || p.hold_ms>kHoldMaxMs)return "HOLD";
    if(extended(p)) {
        if(p.centred)return "CENTRED_WITH_BACK_OR_HOLD";
        if(p.ramp)return "RAMP_WITH_BACK_OR_HOLD";
        if(long_us(p)>kLongMaxUs)return "TOO_LONG";
    }
    return nullptr;
}
inline bool bounds(const Params& p){return refusal(p)==nullptr;}
inline uint64_t total_pulses(const Params& p){return uint64_t(p.cycles)*2u*uint64_t(mag(p.n));}
// The longest the pattern may take, us: its pulses at the rate, one block more for every
// reversal, the ramps (never slower than a quarter of the rate on average... bounded by 4x), 2 s.
inline uint64_t budget_us(const Params& p) {
    if(extended(p)){const uint64_t run=long_us(p);return run+run/8u+2000000u;}
    const uint64_t run=total_pulses(p)*1000000u/uint64_t(p.rate);
    const uint64_t turns=(uint64_t(p.cycles)*2u+2u)*1000u;
    return (p.ramp?run*4u:run)+turns+run/8u+2000000u;
}
inline int32_t isqrt(int64_t v){int64_t r=0;while((r+1)*(r+1)<=v)++r;return int32_t(r);}
// The generator: one call per block. P: the planned count of axis 0 (what every block
// planned so far adds up to). It writes target[0] only.
struct Gen {
    Params p;int32_t q=0,v=0;uint32_t leg=0,legs=0;bool done=true,quit=false;
    int32_t peak_hi=0,peak_lo=0;
    int32_t qb=0;                // pulses per block of the legs back
    int32_t hold=0,hold_left=0;  // blocks without a pulse at the end of a leg; those still to play of this leg
    Gen(){}
    explicit Gen(const Params& params):p(params),q(params.rate/kBlockRate),v(0),leg(0),
        legs(params.centred?params.cycles*2u+1u:params.cycles*2u),done(false),quit(false),
        qb(back_rate(params)/kBlockRate),hold(params.hold_ms*(kBlockRate/1000)),hold_left(hold) {}
    int32_t goal(uint32_t k) const {
        if(p.centred) {
            if(k+1>=legs)return 0;
            return (k&1u)?-(p.n/2):(p.n/2);
        }
        return (k&1u)?0:p.n;
    }
    uint32_t cycles_done() const {return done?p.cycles:leg/2u;}
    // The feed ends where it stands (an ordered stop): no further target.
    void land(){quit=true;}
    void step(int64_t target[kAxes],int64_t P) {
        if(done || quit){target[0]=P;return;}
        while(P==goal(leg)) {
            if(hold_left){--hold_left;target[0]=P;return;}      // the hold: a block without a pulse
            if(leg+1>=legs){done=true;target[0]=P;return;}
            ++leg;v=0;hold_left=hold;
        }
        const int64_t g=goal(leg),rem=g>P?g-P:P-g;
        const int32_t rate_q=(leg&1u)?qb:q;
        int32_t want=rate_q;
        if(p.ramp) {
            want=v+p.ramp;
            const int32_t cap=isqrt(2*int64_t(p.ramp)*rem)+1;
            if(want>cap)want=cap;
            if(want>rate_q)want=rate_q;
            if(want<1)want=1;
        }
        v=want;
        const int64_t d=rem<want?rem:want;
        target[0]=g>P?P+d:P-d;
        if(target[0]>peak_hi)peak_hi=int32_t(target[0]);
        if(target[0]<peak_lo)peak_lo=int32_t(target[0]);
    }
};
// The refusal of the firmware, per block: nothing but axis 0 may hold a pulse, and axis 0
// no further from the start than the limit.
inline bool m0_ticket_ok(const int32_t n[kAxes]){for(int a=1;a<kAxes;++a)if(n[a])return false;return true;}
inline bool m0_target_ok(const int64_t target[kAxes],int32_t limit) {
    for(int a=1;a<kAxes;++a)if(target[a])return false;
    return target[0]<=limit && target[0]>=-int64_t(limit);
}
}
