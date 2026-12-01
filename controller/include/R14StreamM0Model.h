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
// Build 25: LIVE (LiveGen below), a live target in place of the pattern; off unless COM:STREAM LIVE.
// PC tested: tests/test_r14_stream_m0.cpp, tests/test_r14_stream_m0_live.cpp.
#pragma once
#include <atomic>
#include <cstdint>
#include "R14Gear.h"
namespace r14m0 {
constexpr int kAxes=6;
constexpr int32_t kBlockRate=2000;            // blocks per second (500 us each)
constexpr int32_t kRateMax=500000,kRateMin=2000;
// 694.44 pulses per degree of the arm at drive gear 2/1. Build 30: these are the gear-2 numbers; every
// position bound below is applied as r14gear::scaled() of it, the same arm angle at the gear in force
// (gear 2: the number itself, bit for bit; gear 1: twice it). The compile-time checks hold at both.
// Build 31: the position bounds come from the arm travel limit (r14limit, COM:LIMIT, degrees, default 60)
// at the gear in force. kLimitCeiling / kLiveLimitMax / kCounterSafe below are build 29's figures: the
// bounds at gear 2 with the limit at 59.04 degrees (r14limit::kBuild29Milli), kept for the checks and
// the host tests that hold builds 29 / 30 bit for bit. kStaticCeiling is what every compile-time check
// is made for: gear 1 at 60 degrees.
constexpr int32_t kLimitDefault=13888;        // 20 degrees: the bound when none is given (never past the limit)
constexpr int32_t kLimitCeiling=41000;        // 59.04 degrees at gear 2: build 29's ceiling (r14limit::counts(59040,2))
constexpr int32_t kStaticCeiling=r14limit::kStaticMax;   // build 31: 83334, gear 1 at 60 degrees
// Build 29 (build 27's change, on every counted lane): each PCNT register returns to zero at
// +-kPinCountLimit, but the driver accumulates its limit events (accum_count and the two watch
// points, R14Commission.cpp setup_counter and pads_open), so engine 0's reads (pcnt_unit_get_count)
// count past it, and the stream engine folds every raw read of a counted lane at kPinCountLimit
// (r14engine::fold_at), so its books count past it too. The counter bound is the ceiling itself;
// LIMIT_OVER_PIN_COUNTER stays as a refusal that no longer fires alone.
constexpr int32_t kPinCountLimit=30000;
constexpr int32_t kAxis0CountLimit=kPinCountLimit;   // build 27's name
constexpr int32_t kCounterSafe=kLimitCeiling;
static_assert(kLimitCeiling<41666,"the ceiling is inside 60 degrees of the arm (694.44 pulses a degree)");
static_assert(kLimitCeiling==r14limit::counts(r14limit::kBuild29Milli,2),"build 29's ceiling is the limit 59.04 at gear 2");
static_assert(r14limit::counts(r14limit::kMaxMilli,1)<=kStaticCeiling && kStaticCeiling>kPinCountLimit,"every limit inside the static ceiling");
// The fold is right while fewer than kPinCountLimit/2 pulses come between two reads of a lane:
// the service reads every block (250 pulses a lane at most), and after a hard stop at most 18
// blocks (4500 pulses) play before the last read.
static_assert(18*250<kPinCountLimit/2,"the fold of a counted lane cannot be passed between two reads");
// Build 29: the LIVE bound of its own (MOTION_PATH R5: widening LIVE must be explicit). A LIVE run
// takes its limit from the command, always (no default); up to this many pulses about the
// position at OPEN, per lane. 41000 = 59.04 degrees of the arm.
constexpr int32_t kLiveLimitMax=41000;
static_assert(kLiveLimitMax<=kLimitCeiling && kLiveLimitMax<=kCounterSafe,"LIVE inside the stream ceiling");
// Build 30: at gear 1 the ceiling is 82000 pulses (59.04 degrees), past the PCNT register (+-30000): the
// accumulated count and the fold carry it (the fold needs fewer than 15000 pulses between reads, which
// is per block, not per gear), and every book is 32-bit.
static_assert(r14gear::at(kLimitCeiling,1)==82000 && r14gear::at(kLimitCeiling,1)>kPinCountLimit,"gear 1 ceiling");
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
// Build 30: the bounds at the gear in force. Build 31: and at the travel limit in force (r14limit): the
// ceiling, the counter bound and the LIVE bound are the limit itself (41000 at gear 2 / 59.04 degrees,
// build 29; 41666 / 83333 at 60 degrees, gear 2 / 1); the default is 20 degrees, never past the limit.
inline int32_t limit_max(){return r14limit::now_counts();}
inline int32_t ceiling_now(){return r14limit::now_counts();}
inline int32_t counter_now(){return r14limit::now_counts();}
inline int32_t live_max_now(){return r14limit::now_counts();}
inline int32_t default_now(){return r14limit::within(kLimitDefault);}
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
    if(p.limit<1 || p.limit>ceiling_now())return "LIMIT_OVER_CEILING";
    if(p.limit>counter_now())return "LIMIT_OVER_PIN_COUNTER";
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
// ---- Build 25: LIVE, the stream of motor 0 that follows a live target ----------------------
// The generator below takes the place of Gen at the same hook (one call per block, closed on
// the planned count P, writes target[0] only). Its target comes from a mailbox the caller
// writes under the engine lock (r14_stream_m0_live_put): COM:LT counts from a test driver,
// or the axis-0 count of the pose stage fed by COM:RAW (cue -> pose -> IK on the board).
// It chases the newest target at once ("chase", GAME_MAP.md section 4), per block b:
//   rate     |s_b| <= vmax/2000 pulses (<= 250 = 500k pps)
//   accel    |S40_b - S40_(b-20)| <= acc, S40 = net pulses of the last 40 blocks (20 ms): keeps
//            the drive's 20 ms moving average from changing faster than the proven patterns
//            (acc 3800 = 19.0M pps/s); a soft rule: the hard rules below win over it
//   window   |S40_b| <= w20 (3800: the longest 500k leg proven on motor 0, drive proof 2)
//   dwell    |S200_b| <= w100 when w100 > 0 (net pulses in any 100 ms)
//   clamp    |P + s_b| <= limit (the target is clamped there too), applied last, so the
//            per-block refusal m0_target_ok() is never reached by the generator; it stays
//            the backstop.
// Stale: no mailbox write for stale_ms -> the target is where the count stands (P) and the
// accel rule is not applied: the stream stops at once and holds (the drive's filter makes the
// deceleration; the window rule bounds it). It never moves toward an old target. A later write
// is followed again. Before the first write the target is the start (0).
// Integer work only, no loop: it runs under the engine lock in render_one.
constexpr int32_t kLiveW20Max=3900;           // the window rule's ceiling (drive proof 2: N up to 3800)
constexpr int32_t kLiveAccMax=7800;
// Build 33 (owner msg 107, "we need to get to our maximum speed"): the ceilings of w20, acc and w100 are
// board settings (COM:LIVECFG w20 <n> acc <n> w100 <n>, RAM only, taken only with no stream open). At
// boot, and whenever COM:LIVECFG has not been sent, they are the build 32 bounds above (w20 and w100 at
// kLiveW20Max, acc at kLiveAccMax), so every arm line is taken or refused exactly as on build 32. The
// setting itself is bounded by the hard maxima below: 500k held without end (250 pulses in every block).
//   w20  10000 = 40 blocks x 250: 500 000 pulses/s for a whole 20 ms window (the window rule then
//        never binds below the rate rule);
//   w100 50000 = 200 blocks x 250: 500 000 pulses/s for a whole 100 ms;
//   acc  10000 = 2 x 20 blocks x 250: the metric's own range (an instant reversal +500k -> -500k).
//        The drive's 20 ms moving average turns acc A into at most 5000*A pulses/s/s at the motor:
//        5000 is an instant start 0 -> 500k (25M pulses/s/s), proven count-exact on the rig at 1:1
//        for 250k instant reversals (bench-g31 sustain b15/b16/b23, acc 5000); 10000 (50M) is the
//        pattern stream's own 500k reversal and is for RIG33's staged steps only (BUILD33.md).
// The bounds are checked at the console (COM:ERR, as build 32) and again when the open is taken.
constexpr int32_t kLiveW20Hard=10000,kLiveAccHard=10000,kLiveW100Hard=50000;
static_assert(kLiveW20Hard==40*(kRateMax/kBlockRate) && kLiveW100Hard==200*(kRateMax/kBlockRate),"500k held for the whole window");
static_assert(kLiveAccHard==40*(kRateMax/kBlockRate),"acc: the metric's own range at the rate bound");
static_assert(kLiveW20Max<=kLiveW20Hard && kLiveAccMax<=kLiveAccHard && kLiveW20Max<=kLiveW100Hard,"the build 32 bounds inside the hard maxima");
// The w100 sum of 200 blocks and every rule's sum stay inside int32_t; a block's step inside the int16_t ring.
static_assert(int64_t(kLiveW100Hard)+200*(kRateMax/kBlockRate)<int64_t(INT32_MAX/2) && kRateMax/kBlockRate<32767,"the rules' sums");
struct LiveCaps {
    int32_t w20=kLiveW20Max,acc=kLiveAccMax,w100=kLiveW20Max;   // build 32 exactly
    bool is_default() const {return w20==kLiveW20Max && acc==kLiveAccMax && w100==kLiveW20Max;}
};
// 0: a valid setting. Each ceiling is 1..its hard maximum.
inline const char* live_caps_refusal(const LiveCaps& c) {
    if(c.w20<1 || c.w20>kLiveW20Hard)return "W20";
    if(c.acc<1 || c.acc>kLiveAccHard)return "ACC";
    if(c.w100<1 || c.w100>kLiveW100Hard)return "W100";
    return nullptr;
}
// The setting in force (one slot per board, as r14limit's): written only by COM:LIVECFG with no stream
// open, read by every LIVE bound check (the console, the model's open, the engine's start).
inline std::atomic<int32_t>* live_cap_slots() {
    static std::atomic<int32_t> s[3]={{kLiveW20Max},{kLiveAccMax},{kLiveW20Max}};
    return s;
}
inline LiveCaps live_caps_now() {
    std::atomic<int32_t>* s=live_cap_slots();LiveCaps c;c.w20=s[0].load();c.acc=s[1].load();c.w100=s[2].load();return c;
}
// False (and nothing changed) unless the setting is valid.
inline bool live_caps_set(const LiveCaps& c) {
    if(live_caps_refusal(c))return false;
    std::atomic<int32_t>* s=live_cap_slots();s[0].store(c.w20);s[1].store(c.acc);s[2].store(c.w100);return true;
}
constexpr int32_t kLiveStaleMin=10,kLiveStaleMax=250;
// Build 45 (owner A39, 2026-12-01: "No cap"): a LIVE run has NO time limit. max_s stays in the grammar so old
// hosts parse and are accepted: 0 = no limit (what a build-45 host sends), any positive value is accepted and
// ignored (it no longer ends the run: no TIME_BUDGET, no walk home at expiry). Only a negative value is refused
// (MAX_S). A LIVE run ends by COM:STREAM STOP, COM:STOP, a fault, a divergence / clip end, or the rules of
// builds 42b / 43 (profile binding). kLiveMaxS is the build-25..43 bound, kept as a name for the tests only.
constexpr int32_t kLiveMaxS=240;              // builds 25..43: the longest LIVE run, s. Build 45: not applied.
constexpr const char* kLiveRunCapTag=" run_cap=0";   // COM:BUILD? marker of build 45: no LIVE run time limit
// Build 28: the divergence ceiling of a six-axis LIVE run (LiveGen6), pulses: the default and the bound.
constexpr int32_t kLiveDivDefault=2000,kLiveDivMax=21000;
// Build 30: at the gear in force (a divergence is a position).
inline int32_t div_default_now(){return r14gear::scaled(kLiveDivDefault);}
inline int32_t div_max_now(){return r14gear::scaled(kLiveDivMax);}
inline bool live_axes_ok(int32_t axes){return axes==1 || axes==63 || axes==2 || axes==4 || axes==8 || axes==16 || axes==32;}
inline bool live_canary_ok(int32_t c){return c==0 || ((c/10==1 || c/10==2) && c%10>=0 && c%10<kAxes);}
struct LiveParams {
    int32_t limit=kLimitDefault; // the clamp of target and count about the position at OPEN, pulses
    int32_t vmax=kRateMax;       // pulses/s, a whole number of pulses per block
    int32_t w20=3800;            // net pulses in any 20 ms
    int32_t acc=3800;            // |S40_b - S40_(b-20)|
    int32_t w100=0;              // net pulses in any 100 ms; 0: not applied
    int32_t stale_ms=50;
    int32_t max_s=0;             // build 45: informational only, 0 = no limit (builds 25..43: the run ended TIME_BUDGET after this)
    int32_t src=0;               // 0: COM:LT writes the mailbox; 1: COM:RAW (the pose stage)
    // Build 28 (LIVE6). axes: the lanes the run drives; 1 is build 26c exactly (LiveGen, axis 0
    // alone); 63 all six (LiveGen6); 1<<k one lane k (the bench ladder B1). div_max: the
    // divergence ceiling of a six-axis run, pulses (see LiveGen6); 0 off (dry only). canary: dry
    // only, 0 off, else 10*mode+lane (mode 1 one unbooked STEP rise of lane `lane` while it holds,
    // judged in the run; mode 2 the same in a block where the lane moves, the lane's in-run check
    // off, judged at the end). Neither is used when axes is 1.
    int32_t axes=1;
    int32_t div_max=kLiveDivDefault;
    int32_t canary=0;
    // Build 29. win: the pose-stage window of a COM:RAW run (src 1) of more than one lane or of one
    // lane k > 0, pulses about the reference, per axis: 0 (not given) is the COM:TUNE window (at most
    // r14::PoseTune::kWindowMax = 10500, build 28 exactly); else 1..limit (at most kLiveLimitMax). The
    // pose stage clamps the whole IK set at it and the run ends CUE_CLIP (coherent: all six), before
    // the per-lane clamp at limit is met.
    int32_t win=0;
    // Build 31css: the coherent speed scale (LiveGen6::css_steps): 0 build 31 per-lane shaping, 1 one
    // scale for all six lanes. Set at the open from COM:LIVE6CFG css, only for a run of all six (axes 63).
    int32_t css=0;
};
inline const char* live_refusal(const LiveParams& p,const LiveCaps& caps=live_caps_now()) {
    if(p.limit<1 || p.limit>live_max_now())return "LIMIT_OVER_CEILING";
    if(p.limit>counter_now())return "LIMIT_OVER_PIN_COUNTER";
    if(p.vmax<kRateMin || p.vmax>kRateMax || p.vmax%kBlockRate)return "RATE";
    if(p.w20<1 || p.w20>caps.w20)return "W20";
    if(p.acc<1 || p.acc>caps.acc)return "ACC";
    if(p.w100<0 || p.w100>caps.w100)return "W100";
    if(p.stale_ms<kLiveStaleMin || p.stale_ms>kLiveStaleMax)return "STALE";
    if(p.max_s<0)return "MAX_S";   // build 45: 0 = no limit, any positive value accepted and not applied (was 1..kLiveMaxS)
    if(p.src<0 || p.src>1)return "SRC";
    if(!live_axes_ok(p.axes))return "AXES";
    if(p.div_max<0 || p.div_max>div_max_now())return "DIV_MAX";
    if(!live_canary_ok(p.canary))return "CANARY";
    if(p.axes==1 && (p.canary || p.div_max!=div_default_now()))return "AXES";   // axis 0 alone: build 26c, nothing new
    if(p.canary && !((p.axes>>(p.canary%10))&1))return "CANARY";
    if(p.win<0 || p.win>p.limit)return "WIN";
    if(p.win && (p.src!=1 || p.axes==1))return "WIN";   // the pose stage only; axis 0 alone stays build 26c
    if(p.css<0 || p.css>1 || (p.css && p.axes!=63))return "CSS";   // build 31css: all six lanes only
    return nullptr;
}
inline bool live_bounds(const LiveParams& p,const LiveCaps& caps=live_caps_now()){return live_refusal(p,caps)==nullptr;}
// Build 33b (REVIEW33 F3): the look-ahead of a window rule. The window rules (w20 over 40 blocks, w100 over 200)
// were applied to this block's sum alone. When the block that leaves the window next is a full-speed block of the
// other sign, keeping the sum at the bound now leaves the next block a step of up to 250 against the lane's
// direction, and the renderer places at most kLiveRevRoom pulses behind a reversal (DIR hold + setup): the
// delivered window then passed its rule by up to 16 pulses (build 25..33, at every setting below the full windows).
// The look-ahead also bounds the sum the window will have when its next block leaves (rest = the window's sum
// without that block, W-2 blocks), so the next block can always mend it with what it can deliver:
//   rest + st >= -w - (vb - c)   when the lane's direction after this block is not +   (c: the reversal's cut)
//   rest + st >= -w - vb         when it is + (no reversal ahead to mend upward)
// and the mirror for the upper side. dir: the sign of the lane's last pulses (0: unknown). Further ahead needs
// nothing: every later block can mend a full block more than the next departure can take (vb - departure >= 0).
// It binds only when the departing block is above kLiveRevRoom and the sum is within 16 of the bound; at the full
// windows (w20 10000 / w100 50000) it never binds (a sum at -w then has no block of the other sign). Where it
// does not bind, the step is the build 33 step bit for bit (PC test test_r14_live_caps.cpp section 6).
constexpr int32_t kLiveRevRoom=234;   // R14StreamModel.h: (kBlockWords - kDirHoldWords - kDirSetupWords) / kMinPulseWords
inline void live_look(int32_t w,int32_t rest,int32_t vb,int dir,int32_t& lo,int32_t& hi) {
    const int32_t c=vb>kLiveRevRoom?vb-kLiveRevRoom:0;
    const int32_t A=-w-vb-rest,B=w+vb-rest;
    const int32_t zlo=dir>0?0:1,zhi=dir<0?0:-1;
    lo=A+c<=0?A+c:(A>zlo?A:zlo);
    hi=B-c>=0?B-c:(B<zhi?B:zhi);
}
struct LiveGen {
    LiveParams p;
    bool done=true,quit=false;
    // The mailbox: written by put() under the engine lock, read by step() under the same lock.
    int32_t mail=0;uint32_t mail_seq=0;int64_t mail_us=0;
    int32_t T=0;uint32_t seen=0;int64_t t_upd=0;bool have=false;
    // The rules' memory: what every block planned (as P shows it a block later), and its sums.
    int16_t ring[256]={};int32_t s40[32]={};
    int32_t win40=0,win200=0;uint32_t b=0;int64_t last_P=0;int32_t last_s=0;int8_t dir=0;   // dir: build 33b (live_look)
    // What it did.
    int32_t peak_hi=0,peak_lo=0,err_max=0;
    uint32_t updates=0,stale_blocks=0,stales=0,n500=0,nfast=0,hit_rate=0,hit_acc=0,hit_win=0,hit_w100=0,hit_clamp=0,clamped_in=0;
    bool was_stale=false;
    LiveGen(){}
    LiveGen(const LiveParams& lp,int64_t now){start(lp,now);}
    // In place (the firmware's stack is small): every field as a new generator has it.
    void start(const LiveParams& lp,int64_t now) {
        p=lp;done=false;quit=false;mail=0;mail_seq=0;mail_us=0;T=0;seen=0;t_upd=now;have=false;
        for(int i=0;i<256;++i)ring[i]=0;
        for(int i=0;i<32;++i)s40[i]=0;
        win40=win200=0;b=0;last_P=0;last_s=0;dir=0;peak_hi=peak_lo=err_max=0;
        updates=stale_blocks=stales=n500=nfast=hit_rate=hit_acc=hit_win=hit_w100=hit_clamp=clamped_in=0;was_stale=false;
    }
    void put(int32_t target,int64_t now){mail=target;++mail_seq;mail_us=now;}
    void land(){quit=true;}
    static int32_t lo2(int32_t a,int32_t c){return a>c?a:c;}
    static int32_t hi2(int32_t a,int32_t c){return a<c?a:c;}
    void step(int64_t target[kAxes],int64_t P,int64_t now) {
        // The block planned last time may have been cut by the renderer (a reversal): the rules
        // count what P shows was planned.
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
            if(real)dir=int8_t(real>0?1:-1);
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;              // the sums of the blocks before this one in each window
        int32_t st=0;
        if(!done && !quit) {
            if(mail_seq!=seen) {
                seen=mail_seq;t_upd=mail_us;have=true;++updates;
                T=mail>p.limit?p.limit:mail<-p.limit?-p.limit:mail;
                if(T!=mail)++clamped_in;
            }
            const bool stale=now-t_upd>int64_t(p.stale_ms)*1000;
            if(stale){++stale_blocks;if(!was_stale)++stales;}
            was_stale=stale;
            const int64_t goal=(stale || !have)?P:int64_t(T);
            const int64_t e=goal-P;
            {const int64_t m=e<0?-e:e;if(m>err_max)err_max=int32_t(m);}
            const int32_t vb=p.vmax/kBlockRate;
            st=int32_t(e>vb?vb:e<-vb?-vb:e);
            if(int64_t(st)!=e)++hit_rate;
            if(!stale) {
                const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
                const int32_t alo=ref-p.acc-win40,ahi=ref+p.acc-win40;
                if(st<alo){st=alo;++hit_acc;} else if(st>ahi){st=ahi;++hit_acc;}
            }
            int32_t hlo=lo2(-vb,-p.w20-win40),hhi=hi2(vb,p.w20-win40);
            {int32_t l,h;live_look(p.w20,win40-(b>=39u?ring[(b-39u)&255u]:0),vb,dir,l,h);hlo=lo2(hlo,l);hhi=hi2(hhi,h);}   // build 33b
            if(st<hlo){st=hlo;++hit_win;} else if(st>hhi){st=hhi;++hit_win;}
            if(p.w100) {
                int32_t dlo=-p.w100-win200,dhi=p.w100-win200;
                {int32_t l,h;live_look(p.w100,win200-(b>=199u?ring[(b-199u)&255u]:0),vb,dir,l,h);dlo=lo2(dlo,l);dhi=hi2(dhi,h);}   // build 33b
                if(st<dlo){st=dlo;++hit_w100;} else if(st>dhi){st=dhi;++hit_w100;}
                if(st<-vb)st=-vb; else if(st>vb)st=vb;
            }
            // Last: the clamp. Its interval holds 0 (|P| <= limit), so the rate bound stands.
            const int32_t clo=int32_t(-p.limit-P),chi=int32_t(p.limit-P);
            if(st<clo){st=clo;++hit_clamp;} else if(st>chi){st=chi;++hit_clamp;}
        }
        ring[b&255u]=int16_t(st);win40+=st;win200+=st;s40[b&31u]=win40;++b;last_P=P;last_s=st;
        target[0]=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(target[0]>peak_hi)peak_hi=int32_t(target[0]);
        if(target[0]<peak_lo)peak_lo=int32_t(target[0]);
    }
};
// ---- Build 28: LIVE6, the stream of all six lanes that follows six live targets -------------
// LiveShaper is the per-axis part of LiveGen above, its arithmetic line for line (the rules'
// memory, the rate, accel, window, dwell and clamp rules, the counters): given the goal of the
// block it returns the pulses of the block. LiveGen6 is one mailbox of six targets with one
// sequence number and one time, and six shapers. The pose task writes all six counts of one IK
// evaluation in one critical section of the engine lock (put6); the renderer reads them under
// the same lock (step), so a block never sees parts of two sets. Stale is one decision per
// block for all six: every axis holds in the same block. LiveGen (axis 0, build 25/26c) is left
// as it is: axes==1 runs it, not this. PC tests: tests/test_r14_stream_live6.cpp (LiveGen6 lane a
// against LiveGen given the same targets and P, block for block, and against sim.py plan() per axis).
// Divergence (design review, required change 1b): per block, e[a] = |goal[a] - target[a]| over
// the driven axes, and spread = max e - min e. A spread above div_max (when set) ends the run in
// order: from that block on every target is P (all six hold where they stand), div_end is set,
// and the commissioning code ends the stream (LIVE_DIVERGENCE). Judged only on fresh blocks with
// a target in hand; a stale block holds anyway. Per-axis shaping is not pose-coherent: this is
// the firmware's bound on how far the legs may leave the IK pose, not a proof that they stay on it.
struct LiveShaper {
    int16_t ring[256];int32_t s40[32];
    int32_t win40,win200;uint32_t b;int64_t last_P;int32_t last_s;int8_t dir;   // dir: build 33b (live_look)
    int32_t peak_hi,peak_lo,err_max;
    uint32_t n500,nfast,hit_rate,hit_acc,hit_win,hit_w100,hit_clamp;
    void reset() {
        for(int i=0;i<256;++i)ring[i]=0;
        for(int i=0;i<32;++i)s40[i]=0;
        win40=win200=0;b=0;last_P=0;last_s=0;dir=0;peak_hi=peak_lo=err_max=0;
        n500=nfast=hit_rate=hit_acc=hit_win=hit_w100=hit_clamp=0;
    }
    static int32_t lo2(int32_t a,int32_t c){return a>c?a:c;}
    static int32_t hi2(int32_t a,int32_t c){return a<c?a:c;}
    // active: !done && !quit of the run. -> the pulses of this block (the target is P plus that).
    int32_t step(const LiveParams& p,bool active,bool stale,int64_t goal,int64_t P) {
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
            if(real)dir=int8_t(real>0?1:-1);
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;
        int32_t st=0;
        if(active) {
            const int64_t e=goal-P;
            {const int64_t m=e<0?-e:e;if(m>err_max)err_max=int32_t(m);}
            const int32_t vb=p.vmax/kBlockRate;
            st=int32_t(e>vb?vb:e<-vb?-vb:e);
            if(int64_t(st)!=e)++hit_rate;
            if(!stale) {
                const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
                const int32_t alo=ref-p.acc-win40,ahi=ref+p.acc-win40;
                if(st<alo){st=alo;++hit_acc;} else if(st>ahi){st=ahi;++hit_acc;}
            }
            int32_t hlo=lo2(-vb,-p.w20-win40),hhi=hi2(vb,p.w20-win40);
            {int32_t l,h;live_look(p.w20,win40-(b>=39u?ring[(b-39u)&255u]:0),vb,dir,l,h);hlo=lo2(hlo,l);hhi=hi2(hhi,h);}   // build 33b
            if(st<hlo){st=hlo;++hit_win;} else if(st>hhi){st=hhi;++hit_win;}
            if(p.w100) {
                int32_t dlo=-p.w100-win200,dhi=p.w100-win200;
                {int32_t l,h;live_look(p.w100,win200-(b>=199u?ring[(b-199u)&255u]:0),vb,dir,l,h);dlo=lo2(dlo,l);dhi=hi2(dhi,h);}   // build 33b
                if(st<dlo){st=dlo;++hit_w100;} else if(st>dhi){st=dhi;++hit_w100;}
                if(st<-vb)st=-vb; else if(st>vb)st=vb;
            }
            // Last: the clamp. Its interval holds 0 (|P| <= limit), so the rate bound stands.
            const int32_t clo=int32_t(-p.limit-P),chi=int32_t(p.limit-P);
            if(st<clo){st=clo;++hit_clamp;} else if(st>chi){st=chi;++hit_clamp;}
        }
        ring[b&255u]=int16_t(st);win40+=st;win200+=st;s40[b&31u]=win40;++b;last_P=P;last_s=st;
        const int64_t t=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(t>peak_hi)peak_hi=int32_t(t);
        if(t<peak_lo)peak_lo=int32_t(t);
        return st;
    }
    // ---- Build 31css: step() above in three parts, for the coherent speed scale (LiveGen6::css_steps).
    // step() itself is not touched: css 0 runs it as build 31 did. pre() + chain() + post() is step()
    // of an active block, line for line (PC test: test_r14_live6_css.cpp checks it against step()).
    // pre: the rules' memory of the blocks before this one (step()'s first lines).
    void pre(int64_t P) {
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
            if(real)dir=int8_t(real>0?1:-1);
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;
    }
    // The steps this block may take untouched by any rule of a fresh block (after pre()): the
    // intersection of the rate, accel, window, dwell and clamp intervals of chain(). lo > hi: the
    // lane's own rules disagree this block (chain() then decides, the later rule winning).
    void bounds(const LiveParams& p,int64_t P,int32_t& lo,int32_t& hi) const {
        const int32_t vb=p.vmax/kBlockRate;
        const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
        lo=lo2(lo2(-vb,ref-p.acc-win40),-p.w20-win40);
        hi=hi2(hi2(vb,ref+p.acc-win40),p.w20-win40);
        {int32_t l,h;live_look(p.w20,win40-(b>=39u?ring[(b-39u)&255u]:0),vb,dir,l,h);lo=lo2(lo,l);hi=hi2(hi,h);}   // build 33b
        if(p.w100) {
            lo=lo2(lo,-p.w100-win200);hi=hi2(hi,p.w100-win200);
            int32_t l,h;live_look(p.w100,win200-(b>=199u?ring[(b-199u)&255u]:0),vb,dir,l,h);lo=lo2(lo,l);hi=hi2(hi,h);   // build 33b
        }
        lo=lo2(lo,int32_t(-p.limit-P));hi=hi2(hi,int32_t(p.limit-P));
    }
    // The rules of step() applied to a proposed step e (step() gives them goal - P), with their counters.
    int32_t chain(const LiveParams& p,bool stale,int64_t e,int64_t P) {
        const int32_t vb=p.vmax/kBlockRate;
        int32_t st=int32_t(e>vb?vb:e<-vb?-vb:e);
        if(int64_t(st)!=e)++hit_rate;
        if(!stale) {
            const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
            const int32_t alo=ref-p.acc-win40,ahi=ref+p.acc-win40;
            if(st<alo){st=alo;++hit_acc;} else if(st>ahi){st=ahi;++hit_acc;}
        }
        int32_t hlo=lo2(-vb,-p.w20-win40),hhi=hi2(vb,p.w20-win40);
        {int32_t l,h;live_look(p.w20,win40-(b>=39u?ring[(b-39u)&255u]:0),vb,dir,l,h);hlo=lo2(hlo,l);hhi=hi2(hhi,h);}   // build 33b
        if(st<hlo){st=hlo;++hit_win;} else if(st>hhi){st=hhi;++hit_win;}
        if(p.w100) {
            int32_t dlo=-p.w100-win200,dhi=p.w100-win200;
            {int32_t l,h;live_look(p.w100,win200-(b>=199u?ring[(b-199u)&255u]:0),vb,dir,l,h);dlo=lo2(dlo,l);dhi=hi2(dhi,h);}   // build 33b
            if(st<dlo){st=dlo;++hit_w100;} else if(st>dhi){st=dhi;++hit_w100;}
            if(st<-vb)st=-vb; else if(st>vb)st=vb;
        }
        const int32_t clo=int32_t(-p.limit-P),chi=int32_t(p.limit-P);
        if(st<clo){st=clo;++hit_clamp;} else if(st>chi){st=chi;++hit_clamp;}
        return st;
    }
    // post: the block's step into the rules' memory and the counters (step()'s last lines).
    void post(int32_t st,int64_t P) {
        ring[b&255u]=int16_t(st);win40+=st;win200+=st;s40[b&31u]=win40;++b;last_P=P;last_s=st;
        const int64_t t=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(t>peak_hi)peak_hi=int32_t(t);
        if(t<peak_lo)peak_lo=int32_t(t);
    }
};
// Build 31css: the coherent speed scale of a six-axis run (LiveParams::css 1, COM:LIVE6CFG css 1).
// Owner msg 93: "all six arms share one speed scale, so the shape is kept and only timing stretches".
// Per fresh block with a target in hand: e[a] = T[a] - P[a] for every lane; s = n/d is the largest
// fraction in [0,1] with s*e[a] inside lane a's bounds() for every lane (the lane that binds gives
// n/d = its bound / its e exactly). On a reversal the accel floors may allow no s >= 0: then s = 0
// (build 32c, css review F1): every lane that may hold holds, and only a lane whose own accel floor
// forbids stopping moves, by chain() from the proposal 0, which is the least step its floor allows
// (the step css 0 takes on that lane too). Build 31css took the largest s < 0 there, which stepped
// every lane with a residual back along the line, also lanes at rest or able to stop (the drag of
// review F1; its smallest scale printed negative, e.g. -546 permille). Every lane proposes round(s*e[a]) (nearest),
// and that proposal still goes through the lane's own chain() as the last word, so every lane keeps
// every rule exactly as at css 0. The six steps are then one vector along e: the commanded six-count
// set moves on the straight line to the target set, and whatever is not taken this block stays in
// T - P (the residual) for the next. Rounding: per lane a carry (Q12, at most half a pulse) of the
// fraction not taken, so a lane's rounding does not build up along the line (without it a lane at
// 0.488 of the binding lane's speed ran 17 pulses ahead over a 41,000-pulse move, PC test 4).
// Books: each step is a whole number booked as P + step, as at css 0. A proposal that chain() moved (the lane's accel floor forbids stopping that fast, or its
// own rules disagree) is counted css_forced: that block is the only place a lane leaves the line,
// and the divergence ceiling (unchanged) stays the backstop. Stale, no target, done/quit: css 0 code.
// Bound on the products (READ-FROM-CODE): |e| <= 2*limit <= 2*live_max_now() (at most 2 x 83,334 at gear 1, R14Gear.h),
// 0 <= n <= vb <= 250 once chosen, so n*|e| fits in int32 (4.2e7); the choice of n/d compares in int64 (a bound
// may be as low as -15,600 on a reversal). css_min_pm is the smallest s of the run in [0, 1] (never negative
// from build 32c; 1000: never below 1).
constexpr int32_t kCssDefault=0;   // the setting at boot (RAM only); 1 once proven on the rig (owner)
struct LiveGen6 {
    LiveParams p;
    bool done=true,quit=false,div_end=false;
    // The mailbox: written by put6() under the engine lock, read by step() under the same lock.
    int32_t mail[kAxes]={};uint32_t mail_seq=0;int64_t mail_us=0;
    int32_t T[kAxes]={};uint32_t seen=0;int64_t t_upd=0;bool have=false;
    LiveShaper sh[kAxes];
    uint32_t updates=0,stale_blocks=0,stales=0,clamped_in=0,div_hits=0,div_over=0;
    int32_t div_peak=0;          // the largest spread seen on a judged block
    // How many driven lanes ran at 250 pulses (500k pps) in a block: n500_k[k] blocks with k lanes at 500k at once.
    uint32_t n500_k[kAxes+1]={};
    bool was_stale=false;
    // Build 31css (p.css 1): blocks shaped by the shared scale, of them with s < 1, with s = 0 while a
    // lane had a residual, with a proposal chain() moved (a lane off the line); the smallest s < 1 as n/d
    // (0 <= s from build 32c: a reversal holds, s = 0, and is counted in css_hold).
    uint32_t css_blocks=0,css_scaled=0,css_hold=0,css_forced=0;int32_t css_min_n=1,css_min_d=1;
    int32_t carry[kAxes]={};     // per lane, Q12 pulses toward its target: the rounding left over (css_steps)
    // Build 36 (COM:LIVEM?): the window since the last read, cleared by win_clear() (the reader, under the
    // engine lock). Extra stores only: no figure of the run's books (err_max, div_peak, n500_k, END6) and
    // no target depends on them. err_w: per lane the largest |goal - P| before the step (err_max's measure);
    // div_w: the largest spread (div_peak's measure); peak_w: per lane the largest |target|; blocks_w,
    // n500_w, stale_w: active blocks, of them with a lane at 250 pulses, stale ones.
    int32_t err_w[kAxes]={},peak_w[kAxes]={},div_w=0;
    uint32_t blocks_w=0,n500_w=0,stale_w=0;
    void win_clear(){for(int a=0;a<kAxes;++a){err_w[a]=0;peak_w[a]=0;}div_w=0;blocks_w=n500_w=stale_w=0;}
    LiveGen6(){for(int a=0;a<kAxes;++a)sh[a].reset();}
    // In place (the firmware's stack is small): every field as a new generator has it.
    void start(const LiveParams& lp,int64_t now) {
        p=lp;done=false;quit=false;div_end=false;mail_seq=0;mail_us=0;seen=0;t_upd=now;have=false;
        for(int a=0;a<kAxes;++a){mail[a]=0;T[a]=0;sh[a].reset();}
        updates=stale_blocks=stales=clamped_in=div_hits=div_over=0;div_peak=0;was_stale=false;
        for(int k=0;k<=kAxes;++k)n500_k[k]=0;
        css_blocks=css_scaled=css_hold=css_forced=0;css_min_n=css_min_d=1;
        for(int a=0;a<kAxes;++a)carry[a]=0;
        win_clear();
    }
    // The smallest scale of the run, permille (1000: never below 1).
    int32_t css_min_pm() const {return int32_t((int64_t(css_min_n)*1000)/css_min_d);}
    // Build 31css: the six steps of a fresh block with a target in hand under the shared scale (see above).
    void css_steps(int32_t st6[kAxes],const int64_t P[kAxes]) {
        int32_t e[kAxes],lo[kAxes],hi[kAxes];
        int32_t n=1,d=1;bool moved=false;
        for(int a=0;a<kAxes;++a) {
            if(!driven(a))continue;
            LiveShaper& h=sh[a];
            h.pre(P[a]);
            const int64_t e64=int64_t(T[a])-P[a];
            {const int64_t m=e64<0?-e64:e64;if(m>h.err_max)h.err_max=int32_t(m);}
            e[a]=int32_t(e64);
            h.bounds(p,P[a],lo[a],hi[a]);
            if(e[a])moved=true;
            if(lo[a]>hi[a])continue;                       // its own rules disagree: chain() decides
            // s*e[a] inside [lo, hi]: s <= hi/e (e > 0), s <= -lo/-e (e < 0). The fractions compared
            // cross-multiplied in 64 bits (a bound may be far below 0 on a reversal: -15600 x 166668).
            if(e[a]>0){if(int64_t(hi[a])*d<int64_t(n)*e[a]){n=hi[a];d=e[a];}}
            else if(e[a]<0){if(-int64_t(lo[a])*d<int64_t(n)*-e[a]){n=-lo[a];d=-e[a];}}
        }
        // Build 32c (css review F1): s < 0 means a lane's accel floor keeps it going away from its target this
        // block (a reversal). Then s = 0: the lanes that may hold hold, and chain() moves only the lanes that must
        // move, each by the least step its floor allows (forced). No lane is ever stepped against its target
        // unless its own rules ask it.
        if(n<0)n=0;
        ++css_blocks;
        if(n<d && moved){++css_scaled;if(n*css_min_d<css_min_n*d){css_min_n=n;css_min_d=d;}if(!n)++css_hold;}
        bool forced=false;
        for(int a=0;a<kAxes;++a) {
            if(!driven(a))continue;
            int32_t x=e[a];
            if(n!=d && e[a]) {
                // s*|e| = q/d: the whole pulses, and the part left (Q12) with the lane's carry, rounded to the
                // nearest; what is not taken stays in the carry (|carry| <= half a pulse), so a lane's rounding
                // never builds up along the line. A step that is a whole number takes no carry.
                const int32_t m=e[a]<0?-e[a]:e[a];
                const int32_t q=n*m,whole=q/d,rem=q-whole*d;
                if(rem) {
                    const int32_t y=(whole<<12)+((rem<<12)+d/2)/d+(e[a]<0?-carry[a]:carry[a]);
                    int32_t xm=(y+2048)>>12;                  // y >= -2048: floor of y + 1/2
                    if(xm>m)xm=m;
                    const int32_t left=y-(xm<<12);
                    carry[a]=e[a]<0?-left:left;
                    x=e[a]<0?-xm:xm;
                } else {x=e[a]<0?-whole:whole;carry[a]=0;}
            } else carry[a]=0;
            // Inside the lane's bounds the rules leave x as it is (rounded s*e is within half a pulse of
            // them); outside, only when the bounds of another lane or its own forbid the line this block.
            if(lo[a]<=hi[a]){if(x<lo[a]){x=lo[a];carry[a]=0;forced=true;} else if(x>hi[a]){x=hi[a];carry[a]=0;forced=true;}}
            const int32_t st=sh[a].chain(p,false,x,P[a]);
            if(st!=x){forced=true;carry[a]=0;}
            sh[a].post(st,P[a]);
            st6[a]=st;
        }
        if(forced)++css_forced;
    }
    void put6(const int32_t t[kAxes],int64_t now){for(int a=0;a<kAxes;++a)mail[a]=t[a];++mail_seq;mail_us=now;}
    void land(){quit=true;}
    bool driven(int a) const {return ((uint32_t(p.axes)>>a)&1u)!=0;}
    void step(int64_t target[kAxes],const int64_t P[kAxes],int64_t now) {
        const bool active=!done && !quit;
        bool stale=false;
        if(active) {
            if(mail_seq!=seen) {
                // The whole set at once: one sequence number, one time, six targets.
                seen=mail_seq;t_upd=mail_us;have=true;++updates;
                for(int a=0;a<kAxes;++a) {
                    const int32_t v=mail[a];
                    T[a]=v>p.limit?p.limit:v<-p.limit?-p.limit:v;
                    if(T[a]!=v && driven(a))++clamped_in;
                }
            }
            stale=now-t_upd>int64_t(p.stale_ms)*1000;
            if(stale){++stale_blocks;if(!was_stale)++stales;}
            was_stale=stale;
        }
        int64_t emax=-1,emin=-1;int fast=0;
        // Build 31css: the shared scale on a fresh block with a target in hand; every other block
        // (and every block at css 0) is build 31's per-lane step().
        int32_t st6[kAxes];
        const bool css=p.css && active && !stale && have;
        if(css)css_steps(st6,P); else for(int a=0;a<kAxes;++a)carry[a]=0;   // a carry lives over css blocks only
        for(int a=0;a<kAxes;++a) {
            if(!driven(a)){target[a]=P[a];continue;}
            const int64_t goal=(stale || !have)?P[a]:int64_t(T[a]);
            const int32_t st=css?st6[a]:sh[a].step(p,active,stale,goal,P[a]);
            target[a]=P[a]+st;
            if(st>=250 || st<=-250)++fast;
            if(active) {   // build 36: the window (stores only)
                const int64_t w=goal-P[a],m=w<0?-w:w;if(m>err_w[a])err_w[a]=int32_t(m>INT32_MAX?INT32_MAX:m);
                const int64_t pk=target[a]<0?-target[a]:target[a];if(pk>peak_w[a])peak_w[a]=int32_t(pk>INT32_MAX?INT32_MAX:pk);
            }
            int64_t e=goal-target[a];if(e<0)e=-e;
            if(emax<0 || e>emax)emax=e;
            if(emin<0 || e<emin)emin=e;
        }
        if(active){++n500_k[fast];++blocks_w;if(fast)++n500_w;if(stale)++stale_w;}
        if(active && !stale && have && emax>=0) {
            const int64_t spread=emax-emin;
            if(spread>div_peak)div_peak=int32_t(spread>INT32_MAX?INT32_MAX:spread);
            if(spread>div_w)div_w=int32_t(spread>INT32_MAX?INT32_MAX:spread);
            if(spread>p.div_max/2)++div_over;          // blocks above half the ceiling: the margin
            if(p.div_max && spread>p.div_max){++div_hits;quit=true;div_end=true;}
        }
    }
};
// The refusal per block of a LIVE6 run: no pulse on a lane outside axes, no driven target past
// the limit, every other target 0.
inline bool m6_ticket_ok(const int32_t n[kAxes],uint32_t axes){for(int a=0;a<kAxes;++a)if(n[a] && !((axes>>a)&1u))return false;return true;}
inline bool m6_target_ok(const int64_t target[kAxes],uint32_t axes,int32_t limit) {
    for(int a=0;a<kAxes;++a) {
        if(!((axes>>a)&1u)){if(target[a])return false;continue;}
        if(target[a]>limit || target[a]<-int64_t(limit))return false;
    }
    return true;
}
// The refusal of the firmware, per block: nothing but axis 0 may hold a pulse, and axis 0
// no further from the start than the limit.
inline bool m0_ticket_ok(const int32_t n[kAxes]){for(int a=1;a<kAxes;++a)if(n[a])return false;return true;}
inline bool m0_target_ok(const int64_t target[kAxes],int32_t limit) {
    for(int a=1;a<kAxes;++a)if(target[a])return false;
    return target[0]<=limit && target[0]>=-int64_t(limit);
}
}
