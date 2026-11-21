// Build 21: the stream engine ("engine 1") on MOTOR 0 ONLY, the early-reversal pattern.
// A triangle in position on axis 0: a constant rate per leg (rate pulses/s), n pulses out
// and n back (centred: n/2 out, legs of n about the start, n/2 back), whole cycles only,
// so the pattern ends exactly where it began. The renderer keeps the DIR hold and setup at
// every reversal (R14StreamModel.h); the generator below is closed on the planned count P
// of the chain, so a block the renderer had to cut (a reversal) never costs a pulse of a leg.
// Nothing here ever writes a target of axes 1-5; m0_ticket_ok() is the refusal the firmware
// applies to every block before it is rendered.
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
struct Params {
    int32_t rate=0;        // pulses/s of a leg, a whole number of pulses per block
    int32_t n=0;           // pulses of a leg; negative: the first leg goes down
    uint32_t cycles=0;     // whole cycles (out and back)
    bool centred=false;    // legs about the start: n/2 out, then legs of n, n/2 back
    int32_t ramp=0;        // 0: constant rate. Else the rate changes by this many pulses per block, per block
    int32_t limit=kLimitDefault; // furthest from the position at OPEN, pulses
};
inline int32_t mag(int32_t v){return v<0?-v:v;}
// How far from the start the pattern goes.
inline int32_t excursion(const Params& p){return p.centred?mag(p.n)/2:mag(p.n);}
inline int32_t limit_max(){return kLimitCeiling<kCounterSafe?kLimitCeiling:kCounterSafe;}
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
    return nullptr;
}
inline bool bounds(const Params& p){return refusal(p)==nullptr;}
inline uint64_t total_pulses(const Params& p){return uint64_t(p.cycles)*2u*uint64_t(mag(p.n));}
// The longest the pattern may take, us: its pulses at the rate, one block more for every
// reversal, the ramps (never slower than a quarter of the rate on average... bounded by 4x), 2 s.
inline uint64_t budget_us(const Params& p) {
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
    Gen(){}
    explicit Gen(const Params& params):p(params),q(params.rate/kBlockRate),v(0),leg(0),
        legs(params.centred?params.cycles*2u+1u:params.cycles*2u),done(false),quit(false) {}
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
            if(leg+1>=legs){done=true;target[0]=P;return;}
            ++leg;v=0;
        }
        const int64_t g=goal(leg),rem=g>P?g-P:P-g;
        int32_t want=q;
        if(p.ramp) {
            want=v+p.ramp;
            const int32_t cap=isqrt(2*int64_t(p.ramp)*rem)+1;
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
// The refusal of the firmware, per block: nothing but axis 0 may hold a pulse, and axis 0
// no further from the start than the limit.
inline bool m0_ticket_ok(const int32_t n[kAxes]){for(int a=1;a<kAxes;++a)if(n[a])return false;return true;}
inline bool m0_target_ok(const int64_t target[kAxes],int32_t limit) {
    for(int a=1;a<kAxes;++a)if(target[a])return false;
    return target[0]<=limit && target[0]>=-int64_t(limit);
}
}
