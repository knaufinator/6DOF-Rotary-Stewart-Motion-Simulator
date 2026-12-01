// Build 33 (owner msg 107): PC tests of the LIVE ceilings of w20 / acc / w100 as board settings
// (R14StreamM0Model.h LiveCaps, live_cap_slots, live_caps_set; COM:LIVECFG in R14Commission.cpp).
//  1. Defaults bit-identical: the slot at boot holds build 32's bounds (3900 / 7800 / 3900) and
//     live_refusal() with the slot untouched equals the frozen build 32 refusal (copied from 881a60d)
//     on random parameter sets around every edge, at gear 2 and gear 1, limit 59.04 and 60.
//  2. The setting: live_caps_refusal() bounds (1..10000 / 1..10000 / 1..50000); live_caps_set() refuses
//     and keeps the slot; the refusal follows the slot (raised and lowered); restored to the default.
//  3. The generators never read the slot: the same params give the same streams at any setting
//     (LiveGen and LiveGen6 css 0 / css 1, every target of every block).
//  4. At the new limits (gear 1, limit 60 = 83333, w20 10000, w100 50000, acc 10000 and acc 5000),
//     on the renderer the board runs and a model of the twelve pins: motor 0 (LiveGen) and all six
//     (LiveGen6 css 0 and css 1), square waves of +-80000 for 10 s and 60 s, all six in phase (all six
//     at 500k in the same blocks) and in three phases; every block inside rate, w20, w100 and the
//     clamp (an independent checker on the steps alone), accel wherever it does not meet a hard rule;
//     the pin count of every lane == its planned count (the books exact); the longest run of blocks
//     at 250 pulses (500k sustained) and the blocks with all six at 250.
//  5. Random six-lane streams at the new limits and at w20 6000 / w100 20000 / acc 5000: the hard rules
//     every block, accel where it does not meet a hard rule, the pins exact.
//  Build 33b (REVIEW33 F3): the window rules hold on the DELIVERED steps in every block at every setting (the
//  window look-ahead, R14StreamM0Model.h live_look): no window/rate conflict and no window past its rule by any
//  pulse, asserted in every run of sections 3-6 (build 33 counted them as conflicts and passed by up to 16).
//  6. Build 33 bit for bit where it was correct: the frozen build 33 generators (r14_live_b33.h, from 917fd50)
//     against build 33b on the same sources, whole delivered streams, at the full windows (identical required),
//     at build 32's own values, the app default (3800/3800/0), RIG33's fallback (7600/5000/38000) and others:
//     the runs where build 33 kept every rule and the stream changed are counted and reported.
// Exit 0 when every check holds.
#include "R14StreamModel.h"
#include "R14StreamM0Model.h"
#include "r14_live_b33.h"
#include "R14Gear.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
using namespace r14stream;
constexpr int N = r14m0::kAxes;
static long long checks = 0;
static inline void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }

// ---- the frozen build 32 refusal (881a60d R14StreamM0Model.h, live_refusal, verbatim but the name) ----
namespace b32 {
using namespace r14m0;
inline const char* live_refusal(const LiveParams& p) {
    if(p.limit<1 || p.limit>live_max_now())return "LIMIT_OVER_CEILING";
    if(p.limit>counter_now())return "LIMIT_OVER_PIN_COUNTER";
    if(p.vmax<kRateMin || p.vmax>kRateMax || p.vmax%kBlockRate)return "RATE";
    if(p.w20<1 || p.w20>3900)return "W20";
    if(p.acc<1 || p.acc>7800)return "ACC";
    if(p.w100<0 || p.w100>3900)return "W100";
    if(p.stale_ms<kLiveStaleMin || p.stale_ms>kLiveStaleMax)return "STALE";
    if(p.max_s<1 || p.max_s>kLiveMaxS)return "MAX_S";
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
}
static std::string str(const char* w) { return w ? w : "(null)"; }
struct GearAt { int was; explicit GearAt(int g) : was(r14gear::now()) { r14gear::slot().store(g); } ~GearAt() { r14gear::slot().store(was); } };
struct LimitAt { int32_t was; explicit LimitAt(int32_t md) : was(r14limit::milli()) { r14limit::slot().store(md); } ~LimitAt() { r14limit::slot().store(was); } };
struct CapsAt {
    r14m0::LiveCaps was;
    explicit CapsAt(int32_t w20, int32_t acc, int32_t w100) : was(r14m0::live_caps_now()) {
        r14m0::LiveCaps c; c.w20 = w20; c.acc = acc; c.w100 = w100; require(r14m0::live_caps_set(c), "caps refused");
    }
    ~CapsAt() { r14m0::live_caps_set(was); }
};

// ---- 1. defaults ----
static int32_t edge(std::mt19937& rng, std::initializer_list<int32_t> e) {
    std::vector<int32_t> v(e);
    const int32_t b = v[rng() % v.size()];
    return b + int32_t(rng() % 5) - 2;
}
static r14m0::LiveParams random_params(std::mt19937& rng) {
    r14m0::LiveParams p;
    p.limit = edge(rng, {1, 13888, 29000, 41000, 41666, 82000, 83333, 83334});
    p.vmax = edge(rng, {2000, 250000, 500000, 500002, 1998});
    if (rng() % 3 == 0) p.vmax = 2000 * int32_t(1 + rng() % 250);
    p.w20 = edge(rng, {0, 1, 3800, 3900, 5000, 10000, 10001});
    p.acc = edge(rng, {0, 1, 3800, 5000, 7800, 10000, 10001});
    p.w100 = edge(rng, {0, 1, 3800, 3900, 20000, 50000, 50001});
    p.stale_ms = edge(rng, {10, 50, 250});
    // Build 45: max_s no longer bounds a run (0 = no limit, positive accepted, negative refused). The frozen build-32
    // refusal above still bounds 1..240, so the comparison draws max_s only where both agree; the build-45 rule
    // has its own checks in test_r14_stream_m0_live.cpp (bounds).
    p.max_s = 1 + int32_t(rng() % 240);
    p.src = int32_t(rng() % 3) - (rng() % 7 == 0 ? 1 : 0);
    static const int32_t axes[] = {1, 63, 2, 4, 8, 16, 32, 3, 0, 64};
    p.axes = axes[rng() % 10];
    p.div_max = rng() % 2 ? r14m0::div_default_now() : edge(rng, {0, 2000, 4000, 21000, 42000});
    p.canary = rng() % 4 ? 0 : int32_t(rng() % 30);
    p.win = rng() % 3 ? 0 : edge(rng, {1, 13888, 41000, p.limit});
    p.css = rng() % 4 ? 0 : int32_t(rng() % 3) - (rng() % 9 == 0 ? 1 : 0);
    return p;
}
void defaults() {
    const r14m0::LiveCaps c = r14m0::live_caps_now();
    require(c.w20 == 3900 && c.acc == 7800 && c.w100 == 3900 && c.is_default(), "the slot at boot is not build 32's bounds");
    require(r14m0::LiveCaps().is_default() && r14m0::kLiveW20Max == 3900 && r14m0::kLiveAccMax == 7800, "the default caps");
    std::mt19937 rng(33);
    uint64_t n = 0, refused = 0;
    std::array<std::pair<int, int32_t>, 4> at = {{{2, r14limit::kBuild29Milli}, {2, 60000}, {1, 60000}, {1, r14limit::kBuild29Milli}}};
    for (auto& ga : at) {
        GearAt g(ga.first); LimitAt l(ga.second);
        for (int i = 0; i < 500000; ++i) {
            const r14m0::LiveParams p = random_params(rng);
            const char* a = r14m0::live_refusal(p);
            const char* b = b32::live_refusal(p);
            ++n; if (b) ++refused;
            if (str(a) != str(b)) require(false, "defaults: build 33 " + str(a) + " vs build 32 " + str(b) + " w20 " + std::to_string(p.w20) + " acc " + std::to_string(p.acc) + " w100 " + std::to_string(p.w100));
            require(r14m0::live_bounds(p) == (b == nullptr), "live_bounds at the defaults");
        }
    }
    std::printf("1. defaults: slot 3900/7800/3900 at boot; live_refusal == frozen build 32 on %llu sets (%llu refused), gear 2/1, limit 59.04/60\n",
                (unsigned long long)n, (unsigned long long)refused);
}

// ---- 2. the setting ----
void setting() {
    using r14m0::LiveCaps;
    auto mk = [](int32_t a, int32_t b, int32_t c) { LiveCaps x; x.w20 = a; x.acc = b; x.w100 = c; return x; };
    require(r14m0::live_caps_refusal(mk(10000, 10000, 50000)) == nullptr, "hard maxima taken");
    require(r14m0::live_caps_refusal(mk(1, 1, 1)) == nullptr, "1 1 1 taken");
    require(str(r14m0::live_caps_refusal(mk(10001, 1, 1))) == "W20", "w20 10001");
    require(str(r14m0::live_caps_refusal(mk(0, 1, 1))) == "W20", "w20 0");
    require(str(r14m0::live_caps_refusal(mk(1, 10001, 1))) == "ACC", "acc 10001");
    require(str(r14m0::live_caps_refusal(mk(1, 0, 1))) == "ACC", "acc 0");
    require(str(r14m0::live_caps_refusal(mk(1, 1, 50001))) == "W100", "w100 50001");
    require(str(r14m0::live_caps_refusal(mk(1, 1, 0))) == "W100", "w100 0");
    require(!r14m0::live_caps_set(mk(10001, 10000, 50000)) && r14m0::live_caps_now().is_default(), "a refused setting changed the slot");
    GearAt g(1); LimitAt l(60000);
    r14m0::LiveParams p; p.limit = 83333; p.vmax = 500000; p.w20 = 10000; p.acc = 10000; p.w100 = 50000; p.axes = 63; p.div_max = 0;
    require(str(r14m0::live_refusal(p)) == "W20", "w20 10000 refused at the defaults");
    {
        CapsAt c(10000, 10000, 50000);
        require(r14m0::live_refusal(p) == nullptr, "w20 10000 acc 10000 w100 50000 taken at the new caps: " + str(r14m0::live_refusal(p)));
        p.w20 = 10001; require(str(r14m0::live_refusal(p)) == "W20", "w20 10001 at the new caps"); p.w20 = 10000;
        p.acc = 10001; require(str(r14m0::live_refusal(p)) == "ACC", "acc 10001 at the new caps"); p.acc = 10000;
        p.w100 = 50001; require(str(r14m0::live_refusal(p)) == "W100", "w100 50001 at the new caps"); p.w100 = 50000;
        // An explicit caps argument wins over the slot (the console and the open pass the slot itself).
        require(str(r14m0::live_refusal(p, LiveCaps())) == "W20", "explicit default caps");
    }
    require(r14m0::live_caps_now().is_default() && str(r14m0::live_refusal(p)) == "W20", "the slot restored");
    {
        CapsAt c(3000, 3000, 3000);   // lowered below build 32's bounds
        p.w20 = 3800; p.acc = 3000; p.w100 = 0;
        require(str(r14m0::live_refusal(p)) == "W20", "w20 3800 over a 3000 cap");
        p.w20 = 3000; require(r14m0::live_refusal(p) == nullptr, "3000 under a 3000 cap");
        p.w100 = 3001; require(str(r14m0::live_refusal(p)) == "W100", "w100 3001 over a 3000 cap");
    }
    std::printf("2. setting: bounds 1..10000/1..10000/1..50000, a refused setting keeps the slot, the refusal follows the slot up and down\n");
}

// ---- the pins and the board's loop (as test_r14_stream_live6.cpp) ----
struct Pins {
    static constexpr int64_t kNever = -(int64_t(1) << 40);
    uint16_t prev; int64_t t = 0;
    int64_t count[N] = {}, rise_t[N], fall_t[N], dir_t[N];
    uint64_t rises[N] = {}, dir_changes[N] = {};
    explicit Pins(uint16_t rest) : prev(rest) { for (int a = 0; a < N; ++a) rise_t[a] = fall_t[a] = dir_t[a] = kNever; }
    [[noreturn]] void fail(const char* rule, int a, int64_t v) const {
        throw std::runtime_error(std::string("pin: ") + rule + " (axis " + std::to_string(a) + ", word " + std::to_string(t) + ", " + std::to_string(v) + " words)");
    }
    void feed(const uint16_t* w, int n) {
        for (int i = 0; i < n; ++i, ++t) {
            const uint16_t v = w[i];
            if (v == prev) continue;
            const uint16_t ch = uint16_t(v ^ prev);
            if (v & 0xf000u) fail("a bit above the twelve", 0, v);
            for (int a = 0; a < N; ++a) {
                const bool s0 = (prev >> a) & 1, s1 = (v >> a) & 1;
                if ((ch >> (N + a)) & 1) {
                    if (s0 || s1) fail("DIR changed with STEP high", a, 0);
                    const int64_t h = t - fall_t[a];
                    if (h < kDirHoldWords) fail("DIR hold", a, h);
                    dir_t[a] = t; ++dir_changes[a];
                }
                if (s0 == s1) continue;
                if (s1) {
                    const int64_t su = t - dir_t[a], low = t - fall_t[a];
                    if (su < kDirSetupWords) fail("DIR setup", a, su);
                    if (low < 2) fail("a low under 1.0 us", a, low);
                    rise_t[a] = t; ++rises[a];
                    count[a] += (((v >> (N + a)) & 1) != 0) != kDirInverted[a] ? 1 : -1;
                } else {
                    const int64_t high = t - rise_t[a];
                    if (high < 2 || high > 4) fail("a high that is not 1.0, 1.5 or 2.0 us", a, high);
                    fall_t[a] = t;
                }
            }
            prev = v;
        }
    }
};
static uint16_t rest_word() { Renderer<N> r; for (int a = 0; a < N; ++a) r.lane[a].sign = 1; return r.dir_word(); }

// The independent checker of one lane (the planned steps alone).
struct Rules {
    std::vector<int32_t> st; std::vector<int64_t> c{0};
    void add(int32_t s) { st.push_back(s); c.push_back(c.back() + s); }
    int32_t S(size_t b, size_t w) const { return int32_t(c[b + 1] - c[b + 1 >= w ? b + 1 - w : 0]); }
};
struct Tally {
    uint64_t blocks = 0, hard = 0, acc = 0, acc_conflict = 0, at250 = 0, all6_250 = 0, pulses = 0, cut = 0, win_conflict = 0, st_over_rate = 0;
    uint64_t longest250 = 0, longest_all6 = 0; int32_t w20_max = 0, w100_max = 0, acc_max = 0, over = -1000000;
};
// A target source: the set of six (or axis 0) for block b; false: no write this block.
struct Source { virtual bool at(uint64_t b, int32_t t[N]) = 0; virtual ~Source() {} };
// Square waves +-amp, half period hp blocks, lane a shifted by phase[a] blocks; a write every 2 blocks (1 ms).
struct Square : Source {
    int32_t amp; uint64_t hp; uint64_t ph[N];
    Square(int32_t a, uint64_t h, const uint64_t p[N]) : amp(a), hp(h) { for (int i = 0; i < N; ++i) ph[i] = p[i]; }
    bool at(uint64_t b, int32_t t[N]) override {
        if (b % 2) return false;
        for (int a = 0; a < N; ++a) t[a] = ((b + ph[a]) / hp) % 2 ? -amp : amp;
        return true;
    }
};
struct RandomSrc : Source {
    std::mt19937 rng; int32_t limit; double amp[N], w[N], ph[N], step[N] = {}; uint64_t silent_until = 0;
    RandomSrc(uint32_t seed, int32_t lim) : rng(seed), limit(lim) {
        std::uniform_real_distribution<double> u(0, 1);
        for (int a = 0; a < N; ++a) { amp[a] = lim * (0.2 + 1.0 * u(rng)); w[a] = 6.2831853 * (0.2 + 6.0 * u(rng)) / 2000.0; ph[a] = 6.2831853 * u(rng); }
    }
    bool at(uint64_t b, int32_t t[N]) override {
        std::uniform_real_distribution<double> u(0, 1);
        if (b < silent_until) return false;
        if (u(rng) < 0.0004) { silent_until = b + 40 + uint64_t(u(rng) * 300); return false; }
        if (b % 2) return false;
        if (u(rng) < 0.003) for (int a = 0; a < N; ++a) step[a] = (u(rng) - 0.5) * 2.0 * limit;
        for (int a = 0; a < N; ++a) t[a] = int32_t(std::lround(amp[a] * std::sin(w[a] * double(b) + ph[a]) + step[a]));
        return true;
    }
};

// One run on the board's loop: the generator (LiveGen for axes 1, LiveGen6 otherwise), plan(), render, the pins.
// Returns the planned steps per lane (for test 3) and fills the tally.
// Build 33b: the window look-ahead as the checker reckons it (independent of R14StreamM0Model.h live_look): the
// next block must be able to mend the window when its oldest block leaves, with at most room = 234 pulses behind a
// reversal (vb otherwise). rest: the delivered sum of the window less the block that leaves next; dir: the sign of
// the lane's last delivered pulses (0 none yet). The hard rule; accel (soft) is judged only where it meets it.
static void look_ck(int32_t w, int32_t rest, int32_t vb, int dir, int32_t& lo, int32_t& hi) {
    const int32_t room = std::min(vb, int32_t(234));
    // st >= -w - rest - (dir after the block is + ? vb : room); a positive st makes the direction +.
    const int32_t lo_any = -w - rest - room, lo_pos = -w - rest - vb;
    lo = lo_any <= 0 ? lo_any : std::max(lo_pos, dir > 0 ? 0 : 1);
    const int32_t hi_any = w - rest + room, hi_neg = w - rest + vb;
    hi = hi_any >= 0 ? hi_any : std::min(hi_neg, dir < 0 ? 0 : -1);
}
static_assert(r14m0::kLiveRevRoom == (kBlockWords - kDirHoldWords - kDirSetupWords) / kMinPulseWords, "build 33b: the room behind a reversal");
template<class G6 = r14m0::LiveGen6, class G1 = r14m0::LiveGen>
static std::vector<std::array<int32_t, N>> play(const r14m0::LiveParams& p, Source& src, uint64_t blocks, const std::string& tag, Tally& T, bool strict = true) {
    require(r14m0::live_bounds(p), tag + ": bounds " + str(r14m0::live_refusal(p)));
    const bool six = p.axes != 1;
    Renderer<N> ren; ren.reset(rest_word());
    Chain<N> chain; for (int a = 0; a < N; ++a) chain.planned[a] = 0;
    Pins pins(rest_word());
    G6* g6 = new G6(); G1* g1 = new G1();
    if (six) g6->start(p, 0); else g1->start(p, 0);
    std::vector<uint16_t> block(kBlockWords);
    std::vector<std::array<int32_t, N>> out; out.reserve(size_t(blocks));
    Rules R[N];
    const int32_t vb = p.vmax / r14m0::kBlockRate;
    uint64_t run250[N] = {}, run_all6 = 0;
    int dirck[N] = {};   // build 33b: the sign of each lane's last delivered pulses
    for (uint64_t b = 0; b < blocks; ++b) {
        const int64_t now = int64_t(b) * 500;
        int32_t t[N] = {};
        if (src.at(b, t)) { if (six) g6->put6(t, now); else g1->put(t[0], now); }
        int64_t P[N]; for (int a = 0; a < N; ++a) P[a] = chain.planned[a];
        int64_t target[N] = {};
        bool fresh;
        if (six) { g6->step(target, P, now); fresh = g6->have && !g6->was_stale; require(r14m0::m6_target_ok(target, uint32_t(p.axes), p.limit), tag + ": m6_target_ok"); }
        else { for (int a = 0; a < N; ++a) target[a] = P[a]; g1->step(target, P[0], now); fresh = g1->have && !g1->was_stale; }
        int32_t n[N]; uint16_t pos[N], neg[N];
        plan<N>(target, chain, ren, n);
        if (six) require(r14m0::m6_ticket_ok(n, uint32_t(p.axes)), tag + ": m6_ticket_ok");
        ren.render(block.data(), n, pos, neg);
        std::array<int32_t, N> row{};
        bool all6 = six && p.axes == 63;
        for (int a = 0; a < N; ++a) {
            const bool on = (p.axes >> a) & 1;
            if (!on) { require(n[a] == 0, tag + ": a pulse on a lane outside axes"); all6 = false; continue; }
            R[a].add(n[a]);
            const size_t bb = R[a].st.size() - 1;
            chain.planned[a] += n[a];
            const int32_t s40 = R[a].S(bb, 40), s200 = R[a].S(bb, 200);
            // The rules are the generator's own decision: its step st = target - P on the history as P shows it.
            // The renderer may cut a block at a reversal (n != st: the DIR hold and setup); the generator books
            // the cut the next block, so a planned window may pass its rule by at most one block (250), as
            // build 32's test_r14_stream_m0_live.cpp allows (w40_max <= w20 + 250). Both are judged here.
            const int32_t st = int32_t(target[a] - P[a]);
            if (st != n[a]) ++T.cut;
            const int32_t d40 = s40 - n[a] + st, d200 = s200 - n[a] + st;
            // Rule order (build 25, unchanged): the rate bound wins over the window and the dwell. When the block
            // leaving a window takes its sum past the rule by more than one block can mend (the window interval
            // does not meet [-vb, vb]), the rules cannot all hold: counted as a conflict (rate and clamp still
            // judged). Otherwise the step is inside every interval. At w20 10000 / w100 50000 (40 x 250 / 200 x 250) no window can pass its rule at all.
            const int32_t w40o = s40 - n[a], w200o = s200 - n[a];
            int32_t L = std::max(-vb, -p.w20 - w40o), H = std::min(vb, p.w20 - w40o);
            if (p.w100) { L = std::max(L, -p.w100 - w200o); H = std::min(H, p.w100 - w200o); }
            L = std::max(L, int32_t(-p.limit - P[a])); H = std::min(H, int32_t(p.limit - P[a]));
            const bool conflict = L > H;
            if (conflict) ++T.win_conflict;
            // In a conflict the window's bound is applied first (st may pass vb, build 25's order); plan() never
            // books more than vb in a block (n), so the pins hold the rate bound in every case.
            bool hard = target[a] <= p.limit && target[a] >= -p.limit &&
                        std::abs(n[a]) <= vb && chain.planned[a] <= p.limit && chain.planned[a] >= -p.limit;
            if (!conflict) hard = hard && std::abs(st) <= vb && st >= L && st <= H;
            else if (std::abs(st) > vb) ++T.st_over_rate;
            if (!hard) { if (T.hard < 5) std::printf("  hard rule: %s lane %d block %llu st %d n %d S40 %d S200 %d P %lld\n", tag.c_str(), a, (unsigned long long)b, st, n[a], d40, d200, (long long)chain.planned[a]); ++T.hard; }
            T.over = std::max(T.over, std::abs(s40) - p.w20);
            if (p.w100) T.over = std::max(T.over, std::abs(s200) - p.w100);
            T.w20_max = std::max(T.w20_max, std::abs(s40)); T.w100_max = std::max(T.w100_max, std::abs(s200));
            if (bb >= 20) {
                const int32_t win40 = s40 - n[a], ref = R[a].S(bb - 20, 40), d = std::abs(win40 + st - ref);
                T.acc_max = std::max(T.acc_max, std::abs(s40 - ref));
                if (fresh && d > p.acc) {
                    const int32_t alo = ref - p.acc - win40, ahi = ref + p.acc - win40;
                    int32_t hlo = std::max(-vb, -p.w20 - win40), hhi = std::min(vb, p.w20 - win40);
                    if (p.w100) { const int32_t w200 = s200 - n[a]; hlo = std::max(hlo, -p.w100 - w200); hhi = std::min(hhi, p.w100 - w200); }
                    {   // build 33b: the look-ahead of both windows (hard rules)
                        int32_t l, h; const int32_t r40 = bb ? R[a].S(bb - 1, 38) : 0, r200 = bb ? R[a].S(bb - 1, 198) : 0;
                        look_ck(p.w20, r40, vb, dirck[a], l, h); hlo = std::max(hlo, l); hhi = std::min(hhi, h);
                        if (p.w100) { look_ck(p.w100, r200, vb, dirck[a], l, h); hlo = std::max(hlo, l); hhi = std::min(hhi, h); }
                    }
                    hlo = std::max(hlo, int32_t(-p.limit - P[a])); hhi = std::min(hhi, int32_t(p.limit - P[a]));
                    if (alo > hhi || ahi < hlo) ++T.acc_conflict;
                    else { if (T.acc < 3) std::printf("  accel: %s lane %d block %llu st %d n %d d %d acc %d\n", tag.c_str(), a, (unsigned long long)b, st, n[a], d, p.acc); ++T.acc; }
                }
            }
            const bool full = std::abs(n[a]) == 250;
            if (full) { ++T.at250; ++run250[a]; T.longest250 = std::max(T.longest250, run250[a]); } else { run250[a] = 0; all6 = false; }
            T.pulses += uint64_t(std::abs(n[a]));
            row[a] = n[a];
            if (n[a]) dirck[a] = n[a] > 0 ? 1 : -1;
        }
        if (all6) { ++T.all6_250; ++run_all6; T.longest_all6 = std::max(T.longest_all6, run_all6); } else run_all6 = 0;
        out.push_back(row);
        pins.feed(block.data(), kBlockWords);
        ++T.blocks;
    }
    for (int k = 0; k < 2; ++k) { int32_t n[N] = {}; uint16_t pos[N], neg[N]; ren.render(block.data(), n, pos, neg); pins.feed(block.data(), kBlockWords); }
    for (int a = 0; a < N; ++a) {
        require(pins.count[a] == chain.planned[a], tag + ": the pin count of lane " + std::to_string(a) + " is not its planned count");
        if (!((p.axes >> a) & 1)) require(pins.rises[a] == 0 && pins.dir_changes[a] == 0, tag + ": a pin of a lane outside axes moved");
    }
    if (p.w20 >= 40 * vb && (p.w100 == 0 || p.w100 >= 200 * vb)) require(T.win_conflict == 0 && T.over <= 0, tag + ": a window past its rule at the full windows");
    // Build 33b (F3): at every setting, no conflict and no delivered window past its rule by any pulse.
    if (strict) require(T.win_conflict == 0 && T.over <= 0 && T.st_over_rate == 0, tag + ": w20 " + std::to_string(p.w20) + " w100 " + std::to_string(p.w100) +
                        ": window/rate conflicts " + std::to_string(T.win_conflict) + ", a delivered window past its rule by " + std::to_string(std::max(T.over, 0)));
    delete g6; delete g1;
    return out;
}
static r14m0::LiveParams lp(int32_t limit, int32_t w20, int32_t acc, int32_t w100, int32_t axes, int css) {
    r14m0::LiveParams p; p.limit = limit; p.vmax = 500000; p.w20 = w20; p.acc = acc; p.w100 = w100; p.stale_ms = 50; p.max_s = 240; p.src = 0;
    p.axes = axes; p.div_max = axes == 1 ? r14m0::div_default_now() : 0; p.css = css; return p;
}

// ---- 3. the generators never read the slot ----
void slot_not_read() {
    GearAt g(1); LimitAt l(60000);
    uint64_t blocks = 0, conflicts = 0;
    for (int axes : {1, 63}) for (int css : {0, 1}) {
        if (axes == 1 && css) continue;
        const r14m0::LiveParams p = lp(30000, 3800, 3800, axes == 1 ? 3800 : 0, axes, css);
        Tally t0, t1, t2;
        RandomSrc s0(700 + axes + css, 30000), s1(700 + axes + css, 30000), s2(700 + axes + css, 30000);
        const auto a = play(p, s0, 40000, "slot default", t0);
        std::vector<std::array<int32_t, N>> b, c;
        { CapsAt cap(10000, 10000, 50000); b = play(p, s1, 40000, "slot raised", t1); }
        { CapsAt cap(3900, 3800, 3900); c = play(p, s2, 40000, "slot lowered", t2); }
        require(t0.hard == 0 && t1.hard == 0 && t2.hard == 0, "slot test: a hard rule broken");
        conflicts += t0.win_conflict;
        require(a == b && a == c, "a generator stream changed with the slot (axes " + std::to_string(axes) + " css " + std::to_string(css) + ")");
        blocks += 3 * a.size();
    }
    std::printf("3. the generators do not read the slot: LiveGen, LiveGen6 css 0/1 identical at the default, raised and lowered slot (%llu blocks; window/rate conflicts at w20 3800 / w100 3800, rate wins: %llu lane-blocks)\n", (unsigned long long)blocks, (unsigned long long)conflicts);
}

// ---- 4. 500k sustained at the new limits ----
void sustained() {
    GearAt g(1); LimitAt l(60000);
    require(r14m0::live_max_now() == 83333, "gear 1 limit 60 is 83333");
    CapsAt cap(10000, 10000, 50000);
    const uint64_t in_phase[N] = {0, 0, 0, 0, 0, 0}, phased[N] = {0, 0, 133, 133, 266, 266};
    struct Case { const char* name; int axes; int css; int32_t acc; const uint64_t* ph; uint64_t secs; };
    const Case cases[] = {
        {"m0 acc10000 10s", 1, 0, 10000, in_phase, 10}, {"m0 acc10000 60s", 1, 0, 10000, in_phase, 60},
        {"m0 acc5000 10s", 1, 0, 5000, in_phase, 10},
        {"six css0 in-phase acc10000 10s", 63, 0, 10000, in_phase, 10}, {"six css0 in-phase acc10000 60s", 63, 0, 10000, in_phase, 60},
        {"six css1 in-phase acc10000 10s", 63, 1, 10000, in_phase, 10}, {"six css1 in-phase acc10000 60s", 63, 1, 10000, in_phase, 60},
        {"six css0 in-phase acc5000 60s", 63, 0, 5000, in_phase, 60}, {"six css1 in-phase acc5000 60s", 63, 1, 5000, in_phase, 60},
        {"six css0 phased acc10000 10s", 63, 0, 10000, phased, 10}, {"six css1 phased acc10000 10s", 63, 1, 10000, phased, 10},
    };
    // Early reversals: the target flips every 300 ms while the lanes still run at 500k (a leg of 160000 needs 320 ms).
    const Case early[] = {
        {"m0 early acc10000 60s", 1, 0, 10000, in_phase, 60}, {"m0 early acc5000 60s", 1, 0, 5000, in_phase, 60},
        {"six css0 early acc10000 60s", 63, 0, 10000, in_phase, 60}, {"six css1 early acc10000 60s", 63, 1, 10000, in_phase, 60},
        {"six css0 early acc5000 60s", 63, 0, 5000, in_phase, 60}, {"six css1 early acc5000 10s", 63, 1, 5000, in_phase, 10},
    };
    std::printf("4. 500k sustained, gear 1, limit 83333, w20 10000, w100 50000, square +-80000 (half period 400 ms):\n");
    std::vector<std::pair<Case, uint64_t>> all;
    for (const Case& c : cases) all.push_back({c, 800});
    for (const Case& c : early) all.push_back({c, 600});
    for (const auto& ch : all) {
        const Case& c = ch.first;
        const r14m0::LiveParams p = lp(83333, 10000, c.acc, 50000, c.axes, c.css);
        Square sq(80000, ch.second, c.ph);
        Tally T;
        play(p, sq, c.secs * 2000, c.name, T);
        require(T.hard == 0, std::string(c.name) + ": a hard rule broken in " + std::to_string(T.hard) + " lane-blocks");
        require(T.acc == 0, std::string(c.name) + ": accel broken in " + std::to_string(T.acc) + " lane-blocks with no hard rule against it");
        // Sustained: a leg -80000 -> +80000 is 160000 pulses = 640 blocks at 250 less the ramps.
        if (ch.second == 600) require(T.acc_max >= c.acc - 250, std::string(c.name) + ": no reversal at speed (acc max " + std::to_string(T.acc_max) + ")");
        require(T.longest250 >= (ch.second == 600 ? 400u : 500u), std::string(c.name) + ": longest run at 500k only " + std::to_string(T.longest250) + " blocks");
        if (c.axes == 63 && c.ph == in_phase) require(T.longest_all6 >= (ch.second == 600 ? 400u : 500u), std::string(c.name) + ": all six at 500k together only " + std::to_string(T.longest_all6) + " blocks");
        require(T.w20_max == 10000 && T.w100_max == 50000, std::string(c.name) + ": the windows were not filled (w20 " + std::to_string(T.w20_max) + " w100 " + std::to_string(T.w100_max) + ")");
        std::printf("   %-32s blocks %7llu  lane-blocks at 250 %8llu  longest %4llu (%.0f ms)  all six %7llu longest %4llu  max w20 %5d w100 %5d acc %5d  pulses %llu  hard 0 acc 0 (conflict %llu) cut %llu planned-over %d  pins exact\n",
                    c.name, (unsigned long long)T.blocks, (unsigned long long)T.at250, (unsigned long long)T.longest250, T.longest250 * 0.5,
                    (unsigned long long)T.all6_250, (unsigned long long)T.longest_all6, T.w20_max, T.w100_max, T.acc_max,
                    (unsigned long long)T.pulses, (unsigned long long)T.acc_conflict, (unsigned long long)T.cut, std::max(T.over, 0));
    }
}

// ---- 5. random streams at the new limits ----
void random_streams() {
    GearAt g(1); LimitAt l(60000);
    CapsAt cap(10000, 10000, 50000);
    struct Set { int32_t w20, acc, w100; };
    const Set sets[] = {{10000, 10000, 50000}, {10000, 5000, 50000}, {6000, 5000, 20000}, {10000, 10000, 0}, {3800, 3800, 3800},
                        {7600, 5000, 38000}, {3900, 7800, 3900}, {3800, 3800, 0}};   // build 33b: RIG33's fallback, build 32's own values, the app default
    Tally all; uint64_t runs = 0;
    for (const Set& s : sets) for (int css : {0, 1}) for (int axes : {63, 1}) {
        if (axes == 1 && css) continue;
        for (int k = 0; k < 6; ++k) {
            const r14m0::LiveParams p = lp(83333, s.w20, s.acc, s.w100, axes, css);
            RandomSrc src(9000 + uint32_t(runs), 83333);
            Tally T;
            play(p, src, 30000, "random", T);
            require(T.hard == 0, "random: a hard rule broken (w20 " + std::to_string(s.w20) + " acc " + std::to_string(s.acc) + " w100 " + std::to_string(s.w100) + " css " + std::to_string(css) + ")");
            require(T.acc == 0, "random: accel broken with no hard rule against it, lane-blocks " + std::to_string(T.acc));
            all.blocks += T.blocks; all.at250 += T.at250; all.acc_conflict += T.acc_conflict; all.pulses += T.pulses; all.cut += T.cut; all.over = std::max(all.over, T.over); all.win_conflict += T.win_conflict; ++runs;
            all.longest250 = std::max(all.longest250, T.longest250);
        }
    }
    std::printf("5. random six-lane / motor-0 streams at 8 settings (css 0/1): %llu runs, %llu blocks, %llu lane-blocks at 250, longest %llu, accel conflicts %llu, renderer cuts %llu, window/rate conflicts %llu (required 0), largest delivered window past its rule %d (required 0), hard 0, accel 0, pins exact\n",
                (unsigned long long)runs, (unsigned long long)all.blocks, (unsigned long long)all.at250, (unsigned long long)all.longest250, (unsigned long long)all.acc_conflict, (unsigned long long)all.cut, (unsigned long long)all.win_conflict, std::max(all.over, 0));
}

// ---- 6. build 33 bit for bit where it was correct (build 33b, F3) ----
// Whole runs of the frozen build 33 generators (b33::, own renderer and pins) and of build 33b on the same source.
static bool tall_ok(const Tally& T) { return T.win_conflict == 0 && T.over <= 0; }
void bit_identical() {
    GearAt g(1); LimitAt l(60000);
    CapsAt cap(10000, 10000, 50000);
    struct Set { int32_t w20, acc, w100; const char* name; };
    const Set sets[] = {{10000, 10000, 50000, "full windows"}, {10000, 5000, 50000, "full windows acc 5000"}, {10000, 10000, 0, "w20 full, no w100"},
                        {3900, 7800, 3900, "build 32 values"}, {3900, 7800, 0, "build 32 values, no w100"}, {3800, 3800, 0, "app default"},
                        {3800, 3800, 3800, "3800 x3"}, {7600, 5000, 38000, "RIG33 fallback"}, {6000, 5000, 20000, "6000/5000/20000"}};
    std::printf("6. build 33 (frozen, 917fd50) against build 33b, whole delivered streams (random targets, squares, early reversals):\n");
    uint64_t all_runs = 0, all_blocks = 0;
    for (const Set& s : sets) {
        const bool full = s.w20 >= 10000 && (s.w100 == 0 || s.w100 >= 50000);
        uint64_t runs = 0, same = 0, changed_bad = 0, changed_ok = 0, lane_blocks_diff = 0, blocks = 0, old_bad = 0; int32_t old_over = 0;
        for (int css : {0, 1}) for (int axes : {63, 1}) for (int k = 0; k < 8; ++k) {
            if (axes == 1 && css) continue;
            const r14m0::LiveParams p = lp(83333, s.w20, s.acc, s.w100, axes, css);
            const uint32_t seed = 5100 + uint32_t(k) * 7 + uint32_t(css) * 101 + uint32_t(axes);
            std::vector<std::array<int32_t, N>> a, b; Tally Ta, Tb;
            const uint64_t ph[N] = {0, 0, 0, 0, 0, 0}, ph2[N] = {0, 37, 74, 111, 148, 185};
            if (k < 5) { RandomSrc s0(seed, 83333), s1(seed, 83333); a = play<b33::LiveGen6, b33::LiveGen>(p, s0, 20000, "b33 oracle", Ta, false); b = play(p, s1, 20000, "b33b", Tb); }
            else { const uint64_t hp = k == 5 ? 600 : k == 6 ? 41 : 97; const int32_t amp = k == 5 ? 80000 : k == 6 ? 9000 : 30000;
                   Square q0(amp, hp, k == 7 ? ph2 : ph), q1(amp, hp, k == 7 ? ph2 : ph);
                   a = play<b33::LiveGen6, b33::LiveGen>(p, q0, 12000, "b33 oracle", Ta, false); b = play(p, q1, 12000, "b33b", Tb); }
            ++runs; blocks += a.size();
            old_over = std::max(old_over, Ta.over); if (!tall_ok(Ta)) ++old_bad;
            if (a == b) { ++same; continue; }
            for (size_t i = 0; i < a.size(); ++i) for (int x = 0; x < N; ++x) if (a[i][x] != b[i][x]) ++lane_blocks_diff;
            if (tall_ok(Ta)) ++changed_ok; else ++changed_bad;
        }
        if (full) require(same == runs, std::string(s.name) + ": build 33b changed a stream at the full windows");
        std::printf("   %-26s w20 %5d acc %5d w100 %5d: %3llu runs, %llu blocks; identical %llu; build 33 broke a window in %llu runs (by up to %d); changed %llu of those, and %llu runs where build 33 kept every rule (lane-blocks differing %llu)\n",
                    s.name, s.w20, s.acc, s.w100, (unsigned long long)runs, (unsigned long long)blocks, (unsigned long long)same, (unsigned long long)old_bad, std::max(old_over, 0),
                    (unsigned long long)changed_bad, (unsigned long long)changed_ok, (unsigned long long)lane_blocks_diff);
        all_runs += runs; all_blocks += blocks;
    }
    std::printf("6. %llu runs, %llu blocks: build 33b identical at the full windows; every build 33b run kept every window on the delivered steps\n", (unsigned long long)all_runs, (unsigned long long)all_blocks);
}

int main() {
    try {
        defaults();
        setting();
        slot_not_read();
        sustained();
        random_streams();
        bit_identical();
        require(r14m0::live_caps_now().is_default(), "the slot left at the default");
    } catch (const std::exception& x) {
        std::printf("FAIL: %s\n", x.what()); return 1;
    }
    std::printf("r14 live caps: %lld checks passed\n", checks);
    return 0;
}
