// Build 31css: PC tests of the coherent speed scale of LiveGen6 (R14StreamM0Model.h, LiveParams::css).
//  1. css 0 is build 31 bit for bit: LiveGen6 against the frozen build-31 copy (r14_live6_b31.h, from
//     9a68a03) on random six-lane target streams (sines, steps, jumps past the limit, host silence, land,
//     the divergence ceiling, renderer cuts), every target and every counter, every block.
//     Build 33b (REVIEW33 F3): up to the first block where the window look-ahead (live_look) binds; there the
//     build-31 step of some lane must lie outside the look-ahead interval (the step that led to a window past
//     its rule), and the run ends (the histories differ from there). Counted and printed.
//  2. LiveShaper pre() + chain() + post() is step() of an active block (the parts css 1 uses).
//  3. css 1: the books exact (every step a whole number, P + step booked, no target past the limit);
//     every lane inside its rules every block, judged by an independent checker on the steps alone
//     (rate, w20, w100 and the clamp always; accel unless the lane's own accel and window intervals do not
//     meet, which css 0 has the same way); the six steps one vector along T - P (within a pulse) on every
//     block that css_forced does not count (within 2 pulses: the rounding of two lanes with their carries);
//     a fixed target is reached exactly on every lane (the residual
//     caught up); stale, no target, land: the css 0 code.
//  4. A straight move from rest: at css 1 the six counts stay on the line to the target (within 2 pulses
//     of the shared fraction) on every block; at css 0 they do not.
//  5. live_refusal: css 0..1, css 1 only with axes 63.
// Exit 0 when every check holds.
#include "R14StreamM0Model.h"
#include "r14_live6_b31.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static int fails = 0;
static void check(bool ok, const char* what, long a = 0, long b = 0) {
    if (!ok) { if (++fails < 30) std::printf("FAIL %s (%ld %ld)\n", what, a, b); }
}
using r14m0::kAxes;
using r14m0::LiveParams;

// A six-lane target stream: what the pose task would put6 every 2 blocks (1 ms), with silences.
struct Stream {
    std::mt19937 rng;
    double amp[kAxes], w[kAxes], ph[kAxes], step[kAxes];
    int32_t limit;
    int64_t silent_until = -1;
    double jump_p, silence_p;
    Stream(uint32_t seed, int32_t lim, double scale) : rng(seed), limit(lim) {
        std::uniform_real_distribution<double> u(0, 1);
        for (int a = 0; a < kAxes; ++a) {
            amp[a] = scale * lim * (0.1 + 0.9 * u(rng));
            w[a] = 2 * 3.14159265358979323846 * (0.1 + 3.0 * u(rng)) / 2000.0;   // per block
            ph[a] = 2 * 3.14159265358979323846 * u(rng);
            step[a] = 0;
        }
        jump_p = 0.002 * u(rng);
        silence_p = 0.0005 * u(rng);
    }
    // true: a set this block (into t).
    bool next(uint32_t blk, int32_t t[kAxes]) {
        std::uniform_real_distribution<double> u(0, 1);
        if (int64_t(blk) < silent_until) return false;
        if (u(rng) < silence_p) { silent_until = blk + 40 + int64_t(u(rng) * 400); return false; }
        if (blk % 2) return false;
        if (u(rng) < jump_p) { for (int a = 0; a < kAxes; ++a) step[a] = (u(rng) - 0.5) * 1.6 * limit; }
        for (int a = 0; a < kAxes; ++a) {
            double v = amp[a] * std::sin(w[a] * blk + ph[a]) + step[a];
            if (v > 1.3 * limit) v = 1.3 * limit;
            if (v < -1.3 * limit) v = -1.3 * limit;
            t[a] = int32_t(std::lround(v));
        }
        return true;
    }
};

static LiveParams params(std::mt19937& rng, int css) {
    LiveParams p;
    std::uniform_int_distribution<int> pick(0, 99);
    const int32_t lims[] = {10500, 29000, 41000, 41666};
    p.limit = lims[pick(rng) % 4];
    const int32_t vm[] = {500000, 500000, 370000, 250000, 100000};
    p.vmax = vm[pick(rng) % 5];
    const int32_t w20s[] = {3800, 3800, 1000, 3900, 2500};
    p.w20 = w20s[pick(rng) % 5];
    const int32_t accs[] = {3800, 3800, 1500, 7800, 600};
    p.acc = accs[pick(rng) % 5];
    p.w100 = pick(rng) < 30 ? 2000 + 19 * pick(rng) : 0;
    p.stale_ms = 50;
    p.max_s = 60;
    p.src = 1;
    p.axes = 63;
    p.div_max = pick(rng) < 20 ? 0 : 2000 + 100 * pick(rng);
    p.css = css;
    return p;
}

// ---- 1. css 0 against build 31 ----
static bool same_shaper(const r14m0::LiveShaper& a, const b31::LiveShaper& b) {
    return a.win40 == b.win40 && a.win200 == b.win200 && a.b == b.b && a.last_P == b.last_P && a.last_s == b.last_s &&
           a.peak_hi == b.peak_hi && a.peak_lo == b.peak_lo && a.err_max == b.err_max && a.n500 == b.n500 && a.nfast == b.nfast &&
           a.hit_rate == b.hit_rate && a.hit_acc == b.hit_acc && a.hit_win == b.hit_win && a.hit_w100 == b.hit_w100 && a.hit_clamp == b.hit_clamp &&
           !std::memcmp(a.ring, b.ring, sizeof(a.ring)) && !std::memcmp(a.s40, b.s40, sizeof(a.s40));
}
static bool same_gen(const r14m0::LiveGen6& a, const b31::LiveGen6& b) {
    bool ok = a.done == b.done && a.quit == b.quit && a.div_end == b.div_end && a.seen == b.seen && a.t_upd == b.t_upd && a.have == b.have &&
              a.updates == b.updates && a.stale_blocks == b.stale_blocks && a.stales == b.stales && a.clamped_in == b.clamped_in &&
              a.div_hits == b.div_hits && a.div_over == b.div_over && a.div_peak == b.div_peak && a.was_stale == b.was_stale;
    for (int k = 0; k <= kAxes; ++k) ok = ok && a.n500_k[k] == b.n500_k[k];
    for (int i = 0; i < kAxes; ++i) ok = ok && a.T[i] == b.T[i] && same_shaper(a.sh[i], b.sh[i]);
    return ok;
}
static void off_is_build31() {
    std::mt19937 rng(31);
    uint64_t blocks = 0, same_runs = 0, look_runs = 0, look_blocks = 0;
    for (int run = 0; run < 400; ++run) {
        LiveParams p = params(rng, 0);
        if (run % 7 == 0) p.axes = 1 << (run % 6);   // single-lane runs (the bench ladder B1)
        r14m0::LiveGen6* g = new r14m0::LiveGen6();
        b31::LiveGen6* o = new b31::LiveGen6();
        g->start(p, 0); o->start(p, 0);
        Stream s(1000 + run, p.limit, run % 3 == 0 ? 1.2 : 0.5);
        int64_t P[kAxes] = {};
        std::uniform_real_distribution<double> u(0, 1);
        const uint32_t n = 4000 + uint32_t(u(rng) * 8000);
        const uint32_t land_at = run % 5 == 0 ? n / 2 : n + 1;
        bool same = true;
        r14m0::LiveGen6* before = new r14m0::LiveGen6();
        for (uint32_t blk = 0; blk < n && same; ++blk) {
            const int64_t now = int64_t(blk) * 500;
            int32_t t[kAxes];
            if (s.next(blk, t)) { g->put6(t, now); o->put6(t, now); }
            if (blk == land_at) { g->land(); o->land(); }
            *before = *g;
            int64_t ta[kAxes], tb[kAxes];
            g->step(ta, P, now); o->step(tb, P, now);
            for (int a = 0; a < kAxes; ++a) same = same && ta[a] == tb[a];
            same = same && same_gen(*g, *o);
            if (!same) {
                // Build 33b: the first difference must be the look-ahead: some lane's build-31 step outside it.
                // Every lane that differs (step or hit counters) is explained by the look-ahead: its build-31 step lies
                // outside it, or the step is the same and only the hit counters differ where the look-ahead interval was
                // narrower than the window's own (a later rule, the dwell or the clamp, gave the same step).
                bool look = true, any = false;
                for (int a = 0; a < kAxes; ++a) {
                    if (!((p.axes >> a) & 1)) continue;
                    const bool hits = g->sh[a].hit_win != o->sh[a].hit_win || g->sh[a].hit_w100 != o->sh[a].hit_w100;
                    if (ta[a] == tb[a] && !hits) continue;
                    any = true;
                    r14m0::LiveShaper c = before->sh[a]; c.pre(P[a]);
                    const int32_t vb = p.vmax / r14m0::kBlockRate, so = int32_t(tb[a] - P[a]);
                    int32_t l, h, l2 = 0, h2 = 0;
                    r14m0::live_look(p.w20, c.win40 - (c.b >= 39u ? c.ring[(c.b - 39u) & 255u] : 0), vb, c.dir, l, h);
                    bool out = so < l || so > h, narrower = l > std::max(-vb, -p.w20 - c.win40) || h < std::min(vb, p.w20 - c.win40);
                    if (p.w100) {
                        r14m0::live_look(p.w100, c.win200 - (c.b >= 199u ? c.ring[(c.b - 199u) & 255u] : 0), vb, c.dir, l2, h2);
                        out = out || so < l2 || so > h2; narrower = narrower || l2 > -p.w100 - c.win200 || h2 < p.w100 - c.win200;
                    }
                    const bool ok = out || (ta[a] == tb[a] && narrower);
                    if (!ok) { look = false; std::printf("  lane %d blk %u: new st %lld old st %d look20 [%d,%d] look100 [%d,%d] win40 %d win200 %d dir %d\n", a, blk,
                                                     (long long)(ta[a] - P[a]), so, l, h, l2, h2, c.win40, c.win200, int(c.dir)); }
                }
                look = look && any;
                check(look, "css 0 differs from build 31 where the look-ahead does not bind", run, long(blk));
                if (look) { ++look_runs; look_blocks += blk; }
            }
            // The renderer may cut a reversal block short: P a pulse or two behind the plan, now and then.
            for (int a = 0; a < kAxes; ++a) {
                int64_t st = ta[a] - P[a];
                if (st && u(rng) < 0.01) { const int64_t c = std::min<int64_t>(std::llabs(st), 2); st -= st > 0 ? c : -c; }
                P[a] += st;
            }
            ++blocks;
        }
        if (same) ++same_runs;
        check(g->css_blocks == 0, "css 0 ran the shared scale", run);
        delete g; delete o; delete before;
    }
    std::printf("1. css 0 against build 31 (9a68a03): 400 runs, %llu blocks, %llu runs identical (every target and counter) to the end, %llu ended at the first block where build 33b's window look-ahead binds (build 31's step outside it; at block %llu on average)\n",
                (unsigned long long)blocks, (unsigned long long)same_runs, (unsigned long long)look_runs, (unsigned long long)(look_runs ? look_blocks / look_runs : 0));
}

// ---- 2. pre + chain + post == step ----
// Every member, by name. Not memcmp of the whole struct: LiveShaper has padding (after b, before the
// int64 last_P, and after the int8 dir) that reset() does not write, so two shapers with every member
// equal may differ there (a Release build leaves the stack as it was; a Debug build fills it with one
// byte, which hid it).
static bool same_lane(const r14m0::LiveShaper& a, const r14m0::LiveShaper& b) {
    return !std::memcmp(a.ring, b.ring, sizeof(a.ring)) && !std::memcmp(a.s40, b.s40, sizeof(a.s40)) &&
           a.win40 == b.win40 && a.win200 == b.win200 && a.b == b.b && a.last_P == b.last_P && a.last_s == b.last_s && a.dir == b.dir &&
           a.peak_hi == b.peak_hi && a.peak_lo == b.peak_lo && a.err_max == b.err_max && a.n500 == b.n500 && a.nfast == b.nfast &&
           a.hit_rate == b.hit_rate && a.hit_acc == b.hit_acc && a.hit_win == b.hit_win && a.hit_w100 == b.hit_w100 && a.hit_clamp == b.hit_clamp;
}
static void parts_are_step() {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(0, 1);
    uint64_t n = 0;
    for (int run = 0; run < 200; ++run) {
        LiveParams p = params(rng, 0);
        r14m0::LiveShaper a, b; a.reset(); b.reset();
        int64_t P = 0;
        bool same = true;
        for (int blk = 0; blk < 6000 && same; ++blk) {
            const bool stale = u(rng) < 0.05;
            const int64_t goal = stale ? P : int64_t((u(rng) - 0.5) * 2.4 * p.limit);
            const int32_t sa = a.step(p, true, stale, goal, P);
            b.pre(P);
            {const int64_t e = goal - P, m = e < 0 ? -e : e; if (m > b.err_max) b.err_max = int32_t(m);}
            const int32_t sb = b.chain(p, stale, goal - P, P);
            b.post(sb, P);
            same = sa == sb && same_lane(a, b);
            P += sa; ++n;
        }
        check(same, "pre+chain+post differs from step", run);
    }
    std::printf("2. LiveShaper pre()+chain()+post() == step(): 200 runs, %llu blocks\n", (unsigned long long)n);
}

// Build 33b: the window look-ahead as the checker reckons it (from its rule, not from live_look).
static void look_ck(int32_t w, int32_t rest, int32_t vb, int dir, int32_t& lo, int32_t& hi) {
    const int32_t room = std::min(vb, int32_t(234));
    const int32_t lo_any = -w - rest - room, lo_pos = -w - rest - vb;
    lo = lo_any <= 0 ? lo_any : std::max(lo_pos, dir > 0 ? 0 : 1);
    const int32_t hi_any = w - rest + room, hi_neg = w - rest + vb;
    hi = hi_any >= 0 ? hi_any : std::min(hi_neg, dir < 0 ? 0 : -1);
}
// ---- 3. css 1 properties ----
// The independent checker of one lane: the steps alone.
struct Rules {
    std::vector<int32_t> st;
    int32_t S40(size_t b) const { int32_t s = 0; for (size_t i = b >= 39 ? b - 39 : 0; i <= b; ++i) s += st[i]; return s; }
    int32_t S200(size_t b) const { int32_t s = 0; for (size_t i = b >= 199 ? b - 199 : 0; i <= b; ++i) s += st[i]; return s; }
};
// Build 32c (css review F1): drag = a lane-block on a fresh block that steps against its target (e * step < 0) although
// its own bounds() include 0 (it could hold); reversal = a fresh block where some lane's bounds forbid every step toward
// its target or holding (e > 0 with hi < 0, e < 0 with lo > 0): the case where 31css stepped the six back along the line.
struct Tally { uint64_t blocks = 0, hard = 0, acc = 0, acc_conflict = 0, off_line = 0, forced = 0, scaled = 0, drag = 0, reversal = 0, neg_min = 0; };
static void css_properties(int css, Tally& T, uint64_t& div_events, uint64_t& div_runs) {
    std::mt19937 rng(93);
    for (int run = 0; run < 300; ++run) {
        LiveParams p = params(rng, css);
        p.div_max = 0;    // the backstop off: the properties of the whole stream (div events counted apart)
        r14m0::LiveGen6* g = new r14m0::LiveGen6();
        g->start(p, 0);
        Stream s(5000 + run, p.limit, run % 3 == 0 ? 1.2 : 0.6);
        int64_t P[kAxes] = {};
        Rules R[kAxes];
        const int32_t vb = p.vmax / r14m0::kBlockRate;
        const int32_t div_ref = r14m0::kLiveDivDefault;
        bool div_seen = false;
        const uint32_t n = 6000 + uint32_t(rng() % 6000);
        uint64_t forced_before = 0;
        int dirck[kAxes] = {};   // build 33b: the sign of each lane's last pulses
        for (uint32_t blk = 0; blk < n; ++blk) {
            const int64_t now = int64_t(blk) * 500;
            int32_t t[kAxes];
            if (s.next(blk, t)) g->put6(t, now);
            int64_t e[kAxes];
            for (int a = 0; a < kAxes; ++a) e[a] = int64_t(g->T[a]) - P[a];   // T as of the last block (updated in step)
            int32_t blo[kAxes], bhi[kAxes];   // each lane's bounds() of this block, on a copy of its shaper (before the step)
            for (int a = 0; a < kAxes; ++a) { r14m0::LiveShaper c = g->sh[a]; c.pre(P[a]); c.bounds(g->p, P[a], blo[a], bhi[a]); }
            int64_t tg[kAxes];
            g->step(tg, P, now);
            for (int a = 0; a < kAxes; ++a) e[a] = int64_t(g->T[a]) - P[a];   // the T this block used
            const bool fresh = g->have && !g->was_stale;
            int32_t st[kAxes];
            for (int a = 0; a < kAxes; ++a) {
                st[a] = int32_t(tg[a] - P[a]);
                R[a].st.push_back(st[a]);
                const size_t b = R[a].st.size() - 1;
                // Hard rules: rate, the window, the dwell, the clamp.
                const int32_t s40 = R[a].S40(b);
                bool hard = std::abs(st[a]) <= vb && std::abs(s40) <= p.w20 && tg[a] <= p.limit && tg[a] >= -p.limit;
                if (p.w100) hard = hard && std::abs(R[a].S200(b)) <= p.w100;
                if (!hard) ++T.hard;
                // Accel (fresh blocks): |S40_b - S40_(b-20)| <= acc unless the accel interval does not meet the
                // hard rules' intervals (rate, window, dwell, clamp: those come after it in the rules and win).
                if (fresh && b >= 20) {
                    const int32_t ref = R[a].S40(b - 20), win40 = s40 - st[a];
                    const int32_t alo = ref - p.acc - win40, ahi = ref + p.acc - win40;
                    int32_t hlo = std::max(-vb, -p.w20 - win40), hhi = std::min(vb, p.w20 - win40);
                    if (p.w100) { const int32_t w200 = R[a].S200(b) - st[a]; hlo = std::max(hlo, -p.w100 - w200); hhi = std::min(hhi, p.w100 - w200); }
                    {   // build 33b: the look-ahead of both windows (hard rules)
                        int32_t l, h; const int32_t r40 = win40 - (b >= 39 ? R[a].st[b - 39] : 0);
                        look_ck(p.w20, r40, vb, dirck[a], l, h); hlo = std::max(hlo, l); hhi = std::min(hhi, h);
                        if (p.w100) { const int32_t r200 = R[a].S200(b) - st[a] - (b >= 199 ? R[a].st[b - 199] : 0);
                                      look_ck(p.w100, r200, vb, dirck[a], l, h); hlo = std::max(hlo, l); hhi = std::min(hhi, h); }
                    }
                    hlo = std::max(hlo, int32_t(-p.limit - P[a])); hhi = std::min(hhi, int32_t(p.limit - P[a]));
                    if (std::abs(s40 - ref) > p.acc) { if (alo > hhi || ahi < hlo) ++T.acc_conflict; else ++T.acc; }
                }
                if (st[a]) dirck[a] = st[a] > 0 ? 1 : -1;
            }
            ++T.blocks;
            if (fresh) {
                bool rev = false;
                for (int a = 0; a < kAxes; ++a) {
                    if (blo[a] > bhi[a]) continue;
                    if ((e[a] > 0 && bhi[a] < 0) || (e[a] < 0 && blo[a] > 0)) rev = true;
                    if (e[a] * st[a] < 0 && blo[a] <= 0 && 0 <= bhi[a]) ++T.drag;
                }
                if (rev) ++T.reversal;
            }
            // Coherence (css 1, fresh blocks): one fraction s for all six within a pulse.
            if (css && fresh) {
                const bool forced = g->css_forced != forced_before;
                forced_before = g->css_forced;
                int m = -1;
                for (int a = 0; a < kAxes; ++a) if (e[a] && (m < 0 || std::llabs(e[a]) > std::llabs(e[m]))) m = a;
                if (m >= 0) {
                    const double sc = double(st[m]) / double(e[m]);
                    bool on = sc <= 1 + 1e-9;   // s = 0 on a reversal (build 32c): the lanes that may hold hold
                    for (int a = 0; a < kAxes; ++a) on = on && std::fabs(double(st[a]) - sc * double(e[a])) <= 2.0 + 1e-9;   // two roundings (lane a and lane m), each with its carry
                    if (!on) {
                        ++T.off_line;
                        if (!forced) {
                            if (fails < 6) { std::printf("  off-line block: sc %.4f", sc); for (int a = 0; a < kAxes; ++a) std::printf(" e%d %lld st%d %d", a, (long long)e[a], a, st[a]); std::printf("\n"); }
                            check(false, "css 1 step off the line in an unforced block", run, long(blk));
                        }
                    }
                }
            }
            // The divergence the ceiling would judge (default ceiling), fresh blocks.
            if (fresh) {
                int64_t emx = -1, emn = -1;
                for (int a = 0; a < kAxes; ++a) { int64_t r = std::llabs(int64_t(g->T[a]) - tg[a]); if (emx < 0 || r > emx) emx = r; if (emn < 0 || r < emn) emn = r; }
                if (emx - emn > div_ref) { ++div_events; div_seen = true; }
            }
            for (int a = 0; a < kAxes; ++a) P[a] = tg[a];
        }
        if (div_seen) ++div_runs;
        // Books: the sum of the steps is the count; every lane within the limit.
        for (int a = 0; a < kAxes; ++a) {
            int64_t sum = 0; for (int32_t v : R[a].st) sum += v;
            check(sum == P[a], "books: the steps do not sum to the count", run, a);
        }
        T.forced += g->css_forced; T.scaled += g->css_scaled;
        if (g->css_min_pm() < 0) ++T.neg_min;
        if (css) check(g->css_blocks > 0, "css 1 never ran", run);
        delete g;
    }
}
// A fixed target: every lane reaches it exactly (the residual caught up), at css 1 on the line throughout.
static void fixed_target() {
    const int32_t targets[4][kAxes] = {{8000, -4000, 2000, 0, 6000, -8000}, {41000, -41000, 300, -20000, 1, 0},
                                       {-1, 2, -3, 4, -5, 6}, {12000, 12000, 12000, 12000, 12000, 11999}};
    for (int css = 0; css <= 1; ++css) {
        for (int k = 0; k < 4; ++k) {
            LiveParams p; p.limit = 41000; p.vmax = 500000; p.w20 = 3800; p.acc = 3800; p.axes = 63; p.src = 1; p.css = css; p.div_max = 0;
            r14m0::LiveGen6 g; g.start(p, 0);
            int64_t P[kAxes] = {};
            int worst = 0; uint32_t reached = 0;
            for (uint32_t blk = 0; blk < 20000; ++blk) {
                const int64_t now = int64_t(blk) * 500;
                if (blk % 2 == 0) g.put6(targets[k], now);
                int64_t tg[kAxes]; g.step(tg, P, now);
                for (int a = 0; a < kAxes; ++a) P[a] = tg[a];
                // On the line: P[a] * T[m] against P[m] * T[a], m the lane of the largest target.
                int m = 0; for (int a = 1; a < kAxes; ++a) if (std::abs(targets[k][a]) > std::abs(targets[k][m])) m = a;
                const double f = double(P[m]) / double(targets[k][m]);
                for (int a = 0; a < kAxes; ++a) { const int off = int(std::lround(std::fabs(double(P[a]) - f * targets[k][a]) * 100)); if (off > worst) worst = off; }
                bool all = true; for (int a = 0; a < kAxes; ++a) all = all && P[a] == targets[k][a];
                if (all && !reached) reached = blk + 1;
            }
            check(reached > 0, "a fixed target was not reached on every lane", css, k);
            if (css) check(worst <= 200, "css 1 off the line to a fixed target (x0.01 pulse)", k, worst);
            std::printf("   fixed target %d css %d: reached in %u blocks, off the line at most %.2f pulses%s\n", k, css, reached, worst / 100.0,
                        css ? "" : " (css 0: per-lane)");
            if (css) check(g.css_forced == 0, "css 1 forced on a move from rest", k, long(g.css_forced));
        }
    }
}
// Stale, no target, land: the css 0 code exactly (css 1 and css 0 identical on such streams).
static void css_is_off_when_holding() {
    LiveParams p; p.limit = 41000; p.vmax = 500000; p.w20 = 3800; p.acc = 3800; p.axes = 63; p.src = 1; p.div_max = 2000;
    r14m0::LiveGen6 a, b; LiveParams q = p; q.css = 1;
    a.start(p, 0); b.start(q, 0);
    int64_t P[kAxes] = {};
    bool same = true;
    for (uint32_t blk = 0; blk < 3000 && same; ++blk) {
        const int64_t now = int64_t(blk) * 500;
        int64_t ta[kAxes], tb[kAxes];
        a.step(ta, P, now); b.step(tb, P, now);   // no target ever: !have
        for (int k = 0; k < kAxes; ++k) same = same && ta[k] == tb[k] && ta[k] == P[k];
    }
    check(same && b.css_blocks == 0, "css 1 moved without a target");
    // One set, then silence: once stale both hold; land: both hold.
    const int32_t t[kAxes] = {3000, -3000, 3000, -3000, 3000, -3000};
    r14m0::LiveGen6 c; c.start(q, 0); c.put6(t, 0);
    int64_t Q[kAxes] = {};
    uint32_t moved_stale = 0, css_at_stale = 0;
    for (uint32_t blk = 0; blk < 2000; ++blk) {
        const int64_t now = int64_t(blk) * 500;
        const uint32_t before = c.css_blocks;
        int64_t tg[kAxes]; c.step(tg, Q, now);
        const bool stale = c.was_stale;
        for (int k = 0; k < kAxes; ++k) { if (stale && tg[k] != Q[k]) ++moved_stale; Q[k] = tg[k]; }
        if (stale && c.css_blocks != before) ++css_at_stale;
    }
    check(c.stales == 1 && css_at_stale == 0, "css 1 ran on a stale block", long(c.stales), long(css_at_stale));
    // A stale block of css 0 with accel off may still move a lane (step(): rate and window only, goal P): the same at css 1.
    std::printf("   stale: css 1 ran 0 stale blocks; lanes moved on stale blocks %u (css 0 rules, goal P)\n", moved_stale);
    r14m0::LiveGen6 d; d.start(q, 0);
    int64_t D[kAxes] = {};
    uint32_t after_land = 0;
    for (uint32_t blk = 0; blk < 400; ++blk) {
        const int64_t now = int64_t(blk) * 500;
        if (blk % 2 == 0) d.put6(t, now);
        if (blk == 100) d.land();
        int64_t tg[kAxes]; d.step(tg, D, now);
        for (int k = 0; k < kAxes; ++k) { if (blk > 100 && tg[k] != D[k]) ++after_land; D[k] = tg[k]; }
    }
    check(after_land == 0, "css 1 moved after land()", long(after_land));
}
// ---- 4. straight line, css 0 vs 1: shown in fixed_target(); a sine set with one lane fast: the shape ----
static void refusals() {
    LiveParams p; p.limit = 10500; p.src = 1; p.axes = 63; p.css = 1;
    check(r14m0::live_refusal(p) == nullptr, "css 1 axes 63 refused");
    p.css = 2; check(r14m0::live_refusal(p) && !std::strcmp(r14m0::live_refusal(p), "CSS"), "css 2 not refused CSS");
    p.css = -1; check(r14m0::live_refusal(p) && !std::strcmp(r14m0::live_refusal(p), "CSS"), "css -1 not refused CSS");
    p.css = 1; p.axes = 2; check(r14m0::live_refusal(p) && !std::strcmp(r14m0::live_refusal(p), "CSS"), "css 1 axes 2 not refused CSS");
    p.axes = 1; check(r14m0::live_refusal(p) != nullptr, "css 1 axes 1 not refused");
    p.css = 0; p.axes = 1; check(r14m0::live_refusal(p) == nullptr, "css 0 axes 1 refused");
    check(r14m0::kCssDefault == 0 || r14m0::kCssDefault == 1, "kCssDefault");
    std::printf("5. live_refusal: css 0..1, css 1 only with axes 63 (CSS)\n");
}
static void cost() {
    // Host time of step() at css 0 and css 1 on the same stream (informational; the board figure is gen_max_us).
    for (int css = 0; css <= 1; ++css) {
        LiveParams p; p.limit = 41000; p.vmax = 500000; p.w20 = 3800; p.acc = 3800; p.axes = 63; p.src = 1; p.css = css; p.div_max = 0;
        r14m0::LiveGen6* g = new r14m0::LiveGen6(); g->start(p, 0);
        Stream s(77, p.limit, 0.8);
        int64_t P[kAxes] = {};
        const auto t0 = std::chrono::steady_clock::now();
        const uint32_t n = 400000;
        for (uint32_t blk = 0; blk < n; ++blk) {
            int32_t t[kAxes]; const int64_t now = int64_t(blk) * 500;
            if (s.next(blk, t)) g->put6(t, now);
            int64_t tg[kAxes]; g->step(tg, P, now);
            for (int a = 0; a < kAxes; ++a) P[a] = tg[a];
        }
        const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
        std::printf("   host cost css %d: %.0f ns a block (Debug build, incl. the stream)\n", css, ns);
        delete g;
    }
}
int main() {
    off_is_build31();
    parts_are_step();
    Tally t0, t1; uint64_t d0 = 0, d1 = 0, r0 = 0, r1 = 0;
    css_properties(0, t0, d0, r0);
    css_properties(1, t1, d1, r1);
    check(t1.hard == 0, "css 1: a hard rule broken", long(t1.hard));
    check(t0.hard == 0, "css 0: a hard rule broken", long(t0.hard));
    check(t1.acc == 0, "css 1: accel broken where the intervals meet", long(t1.acc));
    check(t0.acc == 0, "css 0: accel broken where the intervals meet", long(t0.acc));
    check(t1.off_line <= t1.forced, "css 1: off-line blocks beyond the forced ones", long(t1.off_line), long(t1.forced));
    // Build 32c (css review F1): no lane that could hold is stepped against its target, at either setting; the streams
    // do reach the reversal case (where 31css stepped the six back along the line); the smallest scale is never negative.
    check(t0.drag == 0, "css 0: a lane dragged against its target", long(t0.drag));
    check(t1.drag == 0, "css 1: a lane dragged against its target (review F1)", long(t1.drag));
    check(t1.reversal > 1000, "css 1: the streams reach too few reversals to test F1", long(t1.reversal));
    check(t1.neg_min == 0, "css 1: a negative smallest scale", long(t1.neg_min));
    std::printf("3. css 0: %llu blocks, hard rule breaks %llu, accel breaks %llu (+%llu where accel and window do not meet), divergence>2000 blocks %llu in %llu of 300 runs\n",
                (unsigned long long)t0.blocks, (unsigned long long)t0.hard, (unsigned long long)t0.acc, (unsigned long long)t0.acc_conflict,
                (unsigned long long)d0, (unsigned long long)r0);
    std::printf("   css 1: %llu blocks, hard rule breaks %llu, accel breaks %llu (+%llu where accel and window do not meet), scaled %llu, forced %llu, off the line %llu, divergence>2000 blocks %llu in %llu of 300 runs\n",
                (unsigned long long)t1.blocks, (unsigned long long)t1.hard, (unsigned long long)t1.acc, (unsigned long long)t1.acc_conflict,
                (unsigned long long)t1.scaled, (unsigned long long)t1.forced, (unsigned long long)t1.off_line, (unsigned long long)d1, (unsigned long long)r1);
    std::printf("   F1 (build 32c): dragged lane-blocks css 0 %llu, css 1 %llu; reversal blocks css 0 %llu, css 1 %llu; runs with a negative smallest scale %llu\n",
                (unsigned long long)t0.drag, (unsigned long long)t1.drag, (unsigned long long)t0.reversal, (unsigned long long)t1.reversal, (unsigned long long)t1.neg_min);
    std::printf("4. fixed targets:\n");
    fixed_target();
    css_is_off_when_holding();
    refusals();
    cost();
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
