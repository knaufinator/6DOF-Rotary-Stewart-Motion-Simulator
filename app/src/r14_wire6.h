#pragma once
/*
 * r14_wire6.h: six-axis LIVE (build 28 / 29) as the app's R14 output speaks it. Pure, header-only,
 * included by r14_wire.h; unit tested in tests/test_r14_live6.cpp. No thread, no port, no App.
 *
 * Firmware grammar, READ-FROM-CODE (C:\GitHub\r14-wt\t6 c5eec37, R14Commission.cpp:1518-1552,
 * R14StreamM0Model.h:157-200, R14Commission.cpp:601-622 STREAM:END6, 1412-1420 COM:PADSEL,
 * 1482-1516 COM:LIVE6?; COM:TILT from 26d / t60 db3e5a8 R14Commission.cpp:1704-1735):
 *   COM:STREAM LIVE token arm_id src limit vmax w20 acc w100 stale_ms max_s [axes [div_max [canary]]]
 *     axes 63 drives all six lanes through LiveGen6; on the motors (not DRY) div_max > 0 and canary 0
 *     (else STREAM:REFUSED reason=DRY_ONLY); div_max 0..21000; limit <= 29000 (build 28).
 *   answers: COM:ACCEPT kind=23 | STREAM:REFUSED reason=.. + COM:ERR; at the end STREAM:END (axis 0,
 *     as 26c) then STREAM:END6 seq axes counted=0x.. booked=6 pin=6 diff=6 (x = not pin-counted) end reason.
 *   COM:PADSEL n (0..3, disarmed, all counts 0) -> PADSEL:set=n axes=mask, COM:ACCEPT kind=19.
 *   COM:TILT k_s k_w lp rate max hp [fs_fwd fs_back fs_side] | COM:TILT OFF (kind 12, between runs).
 * The app sends (live6 option, verb_allowed_live6): the motor-0 LIVE verbs, plus COM:LIVE6?, COM:AXES?,
 * COM:TILT? (queries), COM:TILT (setup, disarmed), COM:PADSEL 1|3 (disarmed, at rest, before the arm),
 * COM:LIVE6CFG css 0|1 (build 31css: the shared speed scale; disarmed, before the arm, only when asked),
 * COM:GOV on .. use .. rise .. tau .. groups .. edge .. vmax .. per .. and COM:GOV? (build 34 only: the pose governor;
 * disarmed, before the arm; gov_line_ok),
 * and COM:STREAM LIVE with src 1, axes 63 and a divergence ceiling 1..21000. Never: COM:LT6, a canary,
 * COM:REF (the bench tool's: COM:REF token 63 at camera home), COM:PARK, COM:ENGMODE n.
 */
#include "r14_b46_wire.h"   // build 46
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "r14_profile_wire.h"   // build 43: COM:PROFILE / COM:CUEWASH / the tagged COM:RAW

namespace r14wire {

// What one board build can do. READ-FROM-CODE: 25, 26, 26d, 28 (t6 c5eec37) and 29 (t60 045cc4c:
// build 28 + the 26d COM:TILT + LIVE limit up to kLiveLimitMax 41000 with every counted lane folded past
// +-30000, and the run's own pose window "win" as the 4th extra field of COM:STREAM LIVE:
// [axes [div_max [canary [win]]]], win 1..limit, 0 = the COM:TUNE window, which stays <= 10500).
// The firmware refuses anything over its own ceilings in any case.
// Build 30 (tGear 847a5f6): the drive gear as a board setting (COM:GEAR? / COM:GEAR 1|2 / COM:GEAR CONFIRM 1|2);
// every position bound the same arm angle at the gear (gear 1: twice the pulses). Build 31 (t31): the arm travel
// limit as a board setting in degrees (COM:LIMIT? / COM:LIMIT <deg>, 1..60, default 60, stored on the board);
// every position bound of the stream path is that limit at the gear: 41666 at gear 2, 83333 at gear 1 for 60.
// The app reads both before an arm (BoardScale) and bounds a run by the board's figures (apply_scale).
constexpr int32_t kStaticLimitMax = 83333;   // build 31, gear 1, 60 degrees: the widest any board takes
struct BuildCaps {
    bool live6 = false;          // COM:STREAM LIVE ... axes 63
    bool tilt = false;           // COM:TILT may exist (the app also asks COM:TILT? and needs a TILT: answer)
    int32_t window_max = 10500;  // COM:TUNE window ceiling (PoseTune::kWindowMax, 28 and 29)
    int32_t limit_max = 29000;   // COM:STREAM LIVE limit ceiling (28: kCounterSafe 29000; 29: kLiveLimitMax 41000)
    int32_t win_max = 0;         // the LIVE run's own pose window (29: up to the limit); 0: no win field
    bool gear_cmd = false;       // build 30+: COM:GEAR? / COM:GEAR n / COM:GEAR CONFIRM n
    bool limit_cmd = false;      // build 31+: COM:LIMIT? / COM:LIMIT <deg>
    // The app's own bound on a limit: builds 28/29 the +-60 deg default minus a 2000 pulse margin (41666 - 2000);
    // build 31: the board's travel limit itself (a rig parameter).
    int32_t owner_max = 41666 - 2000;
    int32_t div_cap = 21000;     // the divergence ceiling's bound (build 30+: the board's div_max at its gear)
    // Build 34 (t34 52b540a): COM:GOV / COM:GOV? (the pose governor). Build 34 only: a later build must be added here
    // after its COM:GOV grammar has been read again (the app sends the governor to no board it has not read).
    bool gov = false;
    bool livecfg = false;        // build 33+: COM:LIVECFG / COM:LIVECFG? (the board's w20 / acc / w100 ceilings)
    bool cueax = false;          // APP35: builds 35 and 36 (r14_cueax.h cueax_build): COM:CUEAX / COM:CUEAX? (per-axis cue settings)
    bool cuelive = false;        // APP36: build 36 only (r14_cuelive.h cuelive_build): COM:CUELIVE, COM:CUEENV, COM:LIVEM?
};
inline BuildCaps build_caps(long long build) {
    BuildCaps c;
    if (build == 28) { c.live6 = true; }
    else if (build == 29) { c.live6 = true; c.tilt = true; c.limit_max = 41000; c.win_max = 41000; }
    else if (build == 30) { c.live6 = true; c.tilt = true; c.limit_max = 41000; c.win_max = 41000; c.gear_cmd = true; }
    else if (build >= 31 && build <= 99) {
        c.live6 = true; c.tilt = true; c.gear_cmd = true; c.limit_cmd = true;
        c.limit_max = c.win_max = c.owner_max = 41666;   // gear 2 at 60 until the board's COM:GEAR? / COM:LIMIT? are read
        c.gov = build == 34;
        c.livecfg = build >= 33;
        c.cueax = build == 35 || build == 36 || build == 37;   // APP37: build 37 = 36 + homing, the cue verbs unchanged (caller, t37)   // APP36: build 36 = 35 + live tuning (R14CueAxes.h and the COM:CUEAX handler unchanged, d58013f)
        c.cuelive = build == 36 || build == 37;
    }
    else if (build == 26) { c.tilt = true; }   // 26d only; 26/26b/26c answer COM:ERR to COM:TILT?: the probe decides
    return c;
}
// What the board scales by (COM:GEAR?, build 30+; COM:LIMIT?, build 31+). READ-FROM-CODE t31:
//   GEAR:gear=2 confirmed=0 arm_ok=1 why=NONE ppd_milli=694444 live_max=41666 ceiling=41666 default=13888
//        m0_window=41666 div_default=2000 div_max=21000 limit_md=60000        (COM:GEAR?)
//   GEAR:gear=1 confirmed=0 arm_ok=0 why=GEAR_UNCONFIRMED                     (the answer to COM:GEAR n / CONFIRM n)
//   LIMIT:deg=60.000 milli=60000 min_milli=1000 max_milli=60000 default_milli=60000 stored=0 nvs=1 gear=2
//        counts=41666 counts_g1=83333 counts_g2=41666
struct BoardScale {
    bool have = false, have_limit = false;   // a full COM:GEAR? answer / a LIMIT: answer seen
    int gear = 2, confirmed = 0, arm_ok = 1;
    std::string why = "NONE";
    long long ppd_milli = 694444, live_max = -1, ceiling = -1, div_default = -1, div_max = -1;
    long long limit_md = -1, limit_counts = -1, limit_stored = -1;
};
inline int32_t limit_counts(long long milli, int gear) { return int32_t(milli * 500000LL / (360000LL * (gear == 1 ? 1 : 2))); }
// A GEAR: line (either form). False when it is not one.
inline bool parse_gear(const std::string& line, BoardScale& s) {
    if (!starts(line, "GEAR:gear=")) return false;
    const long long g = field_num(line, "gear"), c = field_num(line, "confirmed"), ok = field_num(line, "arm_ok");
    if ((g != 1 && g != 2 && g != 0) || c < 0 || c > 2 || (ok != 0 && ok != 1)) return false;
    s.gear = int(g); s.confirmed = int(c); s.arm_ok = int(ok);
    std::string w; if (field(line, "why", w)) s.why = w;
    const long long ppd = field_num(line, "ppd_milli");
    if (ppd != -999999999LL) {
        s.ppd_milli = ppd; s.live_max = field_num(line, "live_max"); s.ceiling = field_num(line, "ceiling");
        s.div_default = field_num(line, "div_default"); s.div_max = field_num(line, "div_max");
        const long long md = field_num(line, "limit_md"); if (md != -999999999LL) s.limit_md = md;
        s.have = s.live_max > 0 && s.div_max > 0 && (ppd == 694444 || ppd == 1388889);
    }
    return true;
}
inline bool parse_limit(const std::string& line, BoardScale& s) {
    if (!starts(line, "LIMIT:deg=")) return false;
    const long long md = field_num(line, "milli"), g = field_num(line, "gear"), n = field_num(line, "counts");
    if (md < 1000 || md > 60000 || (g != 1 && g != 2) || n != limit_counts(md, int(g))) return false;
    s.limit_md = md; s.limit_counts = n; s.limit_stored = field_num(line, "stored"); s.have_limit = true;
    return true;
}
// The build's caps at the board's gear and travel limit. Build 30: the gear's ceilings (live_max); build 31: the
// travel limit is the app's owner bound too. A GEAR: answer that does not fit (live_max past the static ceiling,
// a build-31 live_max that is not the limit's counts) leaves the caps at their smallest: no run of any size.
inline void apply_scale(BuildCaps& c, const BoardScale& s, long long build) {
    if (!c.gear_cmd || !s.have) return;
    bool fits = s.live_max > 0 && s.live_max <= kStaticLimitMax && s.div_max > 0 && s.div_max <= 42000;
    if (c.limit_cmd) fits = fits && s.have_limit && s.limit_counts == s.live_max;
    if (!fits) { c.limit_max = c.win_max = c.owner_max = 1; c.div_cap = 1; return; }
    c.limit_max = c.win_max = int32_t(s.live_max);
    c.div_cap = int32_t(s.div_max);
    if (c.limit_cmd) c.owner_max = int32_t(s.live_max);
    (void)build;
}
// Build 32 (diverge REVIEW R1, css REVIEW2 R1): the run's divergence ceiling and lane limit from the board, never
// a fixed figure. kFromBoard (-1) in R14LinkConfig::div_max / live.limit asks for:
//   div_max: COM:GEAR? div_default, the board's own default at its gear (2000 at gear 2, 4000 at gear 1 on
//            build 31/32; within div_cap); a board before build 30 (no COM:GEAR?): 2000, its fixed default;
//   limit:   the board's travel limit at its gear (COM:GEAR? live_max = COM:LIMIT? counts: 41666 / 83333 at 60).
// 0 back: not resolvable (the GEAR: answer not read or out of bounds): the arm is refused.
constexpr int32_t kFromBoard = -1;
inline int32_t resolve_div(int32_t cfg, const BuildCaps& c, const BoardScale& s) {
    if (cfg != kFromBoard) return cfg;
    if (!c.gear_cmd) return 2000;
    if (!s.have || s.div_default < 1 || s.div_default > c.div_cap) return 0;
    return int32_t(s.div_default);
}
inline int32_t resolve_limit(int32_t cfg, const BuildCaps& c) {
    if (cfg != kFromBoard) return cfg;
    if (!c.gear_cmd) return 0;   // the board's limit is known from COM:GEAR? / COM:LIMIT? only (build 30+)
    const int32_t n = (std::min)(c.limit_max, c.owner_max);
    return n > 1 ? n : 0;
}
// "COM:LIMIT 45.500": degrees from milli-degrees (1..60 only; the app never sends a value the board would clamp).
inline std::string limit_line(long long milli) {
    char b[48]; snprintf(b, sizeof(b), "COM:LIMIT %lld.%03lld", milli / 1000, milli % 1000);
    return b;
}
inline bool limit_line_ok(const std::string& c) {
    if (!starts(c, "COM:LIMIT ")) return false;
    const char* p = c.c_str() + 10;
    long long w = 0, f = 0; int nd = 0, fd = 0;
    while (*p >= '0' && *p <= '9') { if (++nd > 2) return false; w = w * 10 + (*p - '0'); p++; }
    if (*p != '.') return false;
    p++;
    while (*p >= '0' && *p <= '9') { if (++fd > 3) return false; f = f * 10 + (*p - '0'); p++; }
    if (*p || nd == 0 || fd != 3) return false;
    const long long md = w * 1000 + f;
    return md >= 1000 && md <= 60000;
}
inline bool gear_line_ok(const std::string& c) {
    return c == "COM:GEAR 1" || c == "COM:GEAR 2" || c == "COM:GEAR CONFIRM 1" || c == "COM:GEAR CONFIRM 2";
}

// The operator's tilt mix (TILT_MIX.md; firmware 26d R14CueStage.h TiltTune). The full profile is
// the recommended one (k 0.07 on both axes, 0.5 Hz low-pass, 3 deg/s, 4 deg, held). The operator
// sets the share in steps: level 0 (off, the default) .. levels (the full profile). Only the gains
// k scale with the level, so the tilt stays asin(k * a): in proportion to the sustained force. The
// angle limit, the rate limit and the low-pass stay the profile's.
struct TiltProfile {
    int32_t k_surge = 70, k_sway = 70;   // milli; + = the physical sense (seat facing +Y, +X on the right)
    int32_t lp_mhz = 500, rate_mdps = 3000, max_mdeg = 4000, hp_mhz = 0;
    int32_t fs_fwd_mg = 1000, fs_back_mg = 1500, fs_side_mg = 1500;   // the game plugin's default full scale (ac_shm.h)
    int32_t levels = 4;                  // level 0..levels (4: steps of 25 %)
};
// k of one level, rounded half away from 0.
inline long tilt_k_at(int32_t k, int level, int32_t levels) {
    const long long n = (long long)k * level, d = levels;
    return (long)(n >= 0 ? (2 * n + d) / (2 * d) : -((-2 * n + d) / (2 * d)));
}
// The tilt line of one level. Level 0: "COM:TILT OFF".
inline std::string tilt_line(const TiltProfile& t, int level) {
    if (level <= 0) return "COM:TILT OFF";
    char b[160];
    snprintf(b, sizeof(b), "COM:TILT %ld %ld %ld %ld %ld %ld %ld %ld %ld", tilt_k_at(t.k_surge, level, t.levels),
             tilt_k_at(t.k_sway, level, t.levels), (long)t.lp_mhz, (long)t.rate_mdps, (long)t.max_mdeg, (long)t.hp_mhz,
             (long)t.fs_fwd_mg, (long)t.fs_back_mg, (long)t.fs_side_mg);
    return b;
}
// nullptr: the profile and the level are within the firmware's COM:TILT bounds (RC COM:TILT parse and
// TiltTune::valid: k -1000..1000, lp 0 or 100..5000, rate 0 or 500..30000, max 500..15000, hp 0 or
// 10..1000, fs 100..5000) and within the session caps (SixBounds tilt_*). A rate limit is required.
// (TiltTune::valid also wants lp <= 0.4 * the cue rate; at 100 Hz that is 40 Hz, above 5000 mHz.)
inline const char* tilt_refusal(const TiltProfile& t, int level, const SixBounds& caps) {
    if (t.levels < 1 || t.levels > 20) return "TILT_LEVELS";
    if (level < 0 || level > t.levels) return "TILT_LEVEL";
    if (std::abs(t.k_surge) > caps.tilt_k_cap || std::abs(t.k_sway) > caps.tilt_k_cap) return "TILT_K_OVER_CAP";
    if (t.lp_mhz != 0 && (t.lp_mhz < 100 || t.lp_mhz > 5000)) return "TILT_LP";
    if (t.rate_mdps < 500 || t.rate_mdps > caps.tilt_rate_cap) return "TILT_RATE";
    if (t.max_mdeg < 500 || t.max_mdeg > caps.tilt_max_cap) return "TILT_MAX_OVER_CAP";
    if (t.hp_mhz != 0 && (t.hp_mhz < 10 || t.hp_mhz > 1000)) return "TILT_HP";
    const int32_t fs[3] = {t.fs_fwd_mg, t.fs_back_mg, t.fs_side_mg};
    for (int32_t f : fs) if (f < 100 || f > 5000) return "TILT_FULL_SCALE";
    return nullptr;
}

// Six-axis LIVE run bounds: the motor-0 LiveBounds (the proven per-lane envelope, applied to each
// lane) plus the divergence ceiling, within the build's ceilings and the owner's +-60 deg minus 2000.
inline const char* live6_refusal(const LiveBounds& b, int32_t div_max, const BuildCaps& caps, int32_t win = 0, const LiveCfg& lc = LiveCfg()) {
    if (win < 0 || win > b.limit || win > caps.win_max) return "WIN";   // 0: the COM:TUNE window
    if (b.limit < 1 || b.limit > caps.limit_max || b.limit > caps.owner_max) return "LIMIT";
    if (b.vmax < 2000 || b.vmax > 500000 || b.vmax % 2000) return "VMAX";
    if (b.w20 < 1 || b.w20 > lc.cap_w20()) return "W20";
    if (b.acc < 1 || b.acc > lc.cap_acc()) return "ACC";
    if (b.w100 < 0 || b.w100 > lc.cap_w100()) return "W100";
    if (b.stale_ms < 10 || b.stale_ms > 250) return "STALE";
    if (b.max_s < 1 || b.max_s > 240) return "MAX_S";
    if (div_max < 1 || div_max > caps.div_cap) return "DIV_MAX";   // 0 (off) is for the dry board only; build 30+: the gear's
    return nullptr;
}
// win > 0 (build 29): "... 63 div_max 0 win" (canary 0, then the run's pose window).
inline std::string live6_line(uint32_t token, uint32_t arm, bool dry, const LiveBounds& b, int32_t div_max, int32_t win = 0) {
    std::string s = live_line(token, arm, dry, b) + " 63 " + std::to_string((long)div_max);
    if (win > 0) s += " 0 " + std::to_string((long)win);
    return s;
}
// The setup of a six-axis LIVE run: exactly one MCA:preset:, one COM:CUE (4 fields) and one COM:TUNE
// (rate within the firmware's 2000..250000, window within the cap). No COM:TILT: the app makes that
// line from the operator's tilt level (tilt_line).
inline const char* live6_setup_refusal(const std::vector<std::string>& setup, int32_t window_cap) {
    int preset = 0, cue = 0, tune = 0;
    std::vector<long long> v;
    for (const auto& l : setup) {
        if (starts(l, "COM:TILT")) return "SETUP_TILT_IS_THE_APPS";
        if (!setup_allowed(l, false)) return "SETUP_LINE";
        if (starts(l, "MCA:preset:")) preset++;
        else if (starts(l, "COM:CUE ")) {
            cue++;
            if (!int_fields(l, 8, v) || v.size() != 4) return "CUE_FIELDS";
        } else if (starts(l, "COM:TUNE ")) {
            tune++;
            if (!int_fields(l, 9, v) || v.size() < 8 || v.size() > 15) return "TUNE_FIELDS";
            if (v[0] < 2000 || v[0] > 250000) return "TUNE_RATE";
            if (v[1] < 1 || v[1] > window_cap) return "TUNE_WINDOW_OVER_CAP";
        }
    }
    if (preset != 1 || cue != 1 || tune != 1) return "SETUP_NOT_ONE_EACH";
    return nullptr;
}
inline long long tune_window(const std::vector<std::string>& setup) {
    std::vector<long long> v;
    for (const auto& l : setup) if (starts(l, "COM:TUNE ") && int_fields(l, 9, v) && v.size() >= 2) return v[1];
    return -1;
}
// "COM:STREAM LIVE [DRY ]token [arm ]1 limit vmax w20 acc w100 stale max_s 63 div [0 win]": exactly
// that many whole numbers, src 1, axes 63, div 1..42000 (21000 at gear 2: the arm checks the board's own), no canary
// (0), win 1..limit when given.
inline bool live6_line_ok(const std::string& c) {
    const bool dry = starts(c, "COM:STREAM LIVE DRY ");
    if (!dry && !starts(c, "COM:STREAM LIVE ")) return false;
    std::vector<long long> v;
    if (!int_fields(c, dry ? 20 : 16, v)) return false;
    const size_t base = dry ? 11u : 12u;
    if (v.size() != base && v.size() != base + 2) return false;
    for (long long x : v) if (x < 0) return false;
    if (v[0] < 1 || (!dry && v[1] < 1)) return false;
    const size_t s = dry ? 1 : 2;   // index of src
    if (v.size() == base + 2 && (v[s + 10] != 0 || v[s + 11] < 1 || v[s + 11] > v[s + 1])) return false;
    return v[s] == 1 && v[s + 8] == 63 && v[s + 9] >= 1 && v[s + 9] <= 42000 && v[s + 1] <= kStaticLimitMax;
}
// Build 34: the pose governor setting (COM:GOV). READ-FROM-CODE t34 52b540a R14Commission.cpp (the "COM:GOV on " parser and
// gov_reply): COM:GOV on <0|1> use <100..1000 per mille> rise <1..1000 /s> tau <20..10000 ms> groups <six digits 0..2> edge
// <0..5000 milli-deg> vmax <2000..500000 pps> [per <0 | 4000..8000 us>], every field in this order; a request (kind 29 op 2) taken
// only with no stream open, RAM only, off at every boot. Answered GOV:on=.. use_pm=.. rise=.. tau_ms=.. groups=...... edge_md=..
// vmax=.. per_us=.. dt_us=.. armed=.. travel=.. evals=.. cut=a,b,c held=.. edge_n=.. s_min_pm=a,b,c us_last=.. us_max=.. us_mean=..
// iv_min=.. iv_max=.. iv_short=.. iv_n=.. open=.. then COM:ACCEPT kind=29 (or COM:REJECT kind=29).
struct GovSetting {
    int on = 0, use_pm = 950, rise = 25, tau_ms = 30;
    int groups[6] = {1, 1, 0, 2, 2, 2};   // device order x y z roll pitch yaw; 0 is given up first
    int edge_md = 500, vmax = 500000, per_us = 5500;
};
inline const char* gov_refusal(const GovSetting& g) {
    if (g.on != 0 && g.on != 1) return "ON";
    if (g.use_pm < 100 || g.use_pm > 1000) return "USE";
    if (g.rise < 1 || g.rise > 1000) return "RISE";
    if (g.tau_ms < 20 || g.tau_ms > 10000) return "TAU";
    for (int i = 0; i < 6; i++) if (g.groups[i] < 0 || g.groups[i] > 2) return "GROUPS";
    if (g.edge_md < 0 || g.edge_md > 5000) return "EDGE";
    if (g.vmax < 2000 || g.vmax > 500000) return "VMAX";
    if (!(g.per_us == 0 || (g.per_us >= 4000 && g.per_us <= 8000))) return "PER";
    return nullptr;
}
inline std::string gov_groups(const GovSetting& g) { std::string s; for (int i = 0; i < 6; i++) s += char('0' + g.groups[i]); return s; }
// The line the app sends (every field, per included). Empty when the setting is refused.
inline std::string gov_line(const GovSetting& g) {
    if (gov_refusal(g)) return "";
    char b[160];
    snprintf(b, sizeof(b), "COM:GOV on %d use %d rise %d tau %d groups %s edge %d vmax %d per %d", g.on, g.use_pm, g.rise, g.tau_ms,
             gov_groups(g).c_str(), g.edge_md, g.vmax, g.per_us);
    return b;
}
// The governor's off line (the board's boot state, with the build-34 defaults in the other fields).
inline std::string gov_off_line() { GovSetting g; g.on = 0; return gov_line(g); }
// Parse a COM:GOV line in exactly the form gov_line() makes (the only form the app sends). False otherwise.
inline bool parse_gov_line(const std::string& c, GovSetting& g) {
    if (!starts(c, "COM:GOV on ")) return false;
    // Tokens: COM:GOV on N use N rise N tau N groups DDDDDD edge N vmax N per N (single spaces; checked by the round trip below).
    std::vector<std::string> w; size_t i = 0;
    while (i < c.size()) { size_t j = c.find(' ', i); if (j == std::string::npos) j = c.size(); w.push_back(c.substr(i, j - i)); i = j + 1; }
    static const char* const kKey[8] = {"on", "use", "rise", "tau", "groups", "edge", "vmax", "per"};
    if (w.size() != 17) return false;
    GovSetting x; int* num[8] = {&x.on, &x.use_pm, &x.rise, &x.tau_ms, nullptr, &x.edge_md, &x.vmax, &x.per_us};
    for (int k = 0; k < 8; k++) {
        if (w[size_t(1 + 2 * k)] != kKey[k]) return false;
        const std::string& v = w[size_t(2 + 2 * k)];
        if (k == 4) {
            if (v.size() != 6) return false;
            for (int a = 0; a < 6; a++) { if (v[size_t(a)] < '0' || v[size_t(a)] > '2') return false; x.groups[a] = v[size_t(a)] - '0'; }
            continue;
        }
        if (v.empty() || v.size() > 6 || v.find_first_not_of("0123456789") != std::string::npos) return false;
        *num[k] = atoi(v.c_str());
    }
    if (gov_refusal(x) || gov_line(x) != c) return false;   // round trip: no leading zeros, signs or other spellings
    g = x; return true;
}
inline bool gov_line_ok(const std::string& c) { GovSetting g; return parse_gov_line(c, g); }
// The GOV: reply.
struct GovReply {
    bool ok = false;
    GovSetting set;
    long long dt_us = -1, armed = -1, travel = -1, evals = -1, held = -1, edge_n = -1, us_max = -1, us_mean = -1;
    long long iv_min = -1, iv_max = -1, iv_short = -1, iv_n = -1, open = -1;
    long long cut[3] = {-1, -1, -1}, s_min_pm[3] = {-1, -1, -1};
};
inline bool csv3(const std::string& s, long long out[3]) {
    char* e = nullptr; const char* p = s.c_str();
    for (int i = 0; i < 3; i++) {
        out[i] = strtoll(p, &e, 10);
        if (e == p) return false;
        if (i < 2) { if (*e != ',') return false; p = e + 1; }
    }
    return *e == 0;
}
inline GovReply parse_gov(const std::string& line) {
    GovReply r;
    if (!starts(line, "GOV:on=")) return r;
    std::string gs, cs, ss;
    GovSetting& g = r.set;
    g.on = int(field_num(line, "on")); g.use_pm = int(field_num(line, "use_pm")); g.rise = int(field_num(line, "rise"));
    g.tau_ms = int(field_num(line, "tau_ms")); g.edge_md = int(field_num(line, "edge_md")); g.vmax = int(field_num(line, "vmax"));
    g.per_us = int(field_num(line, "per_us"));
    if (!field(line, "groups", gs) || gs.size() != 6) return r;
    for (int i = 0; i < 6; i++) { if (gs[size_t(i)] < '0' || gs[size_t(i)] > '2') return r; g.groups[i] = gs[size_t(i)] - '0'; }
    if (gov_refusal(g)) return r;
    r.dt_us = field_num(line, "dt_us"); r.armed = field_num(line, "armed"); r.travel = field_num(line, "travel"); r.evals = field_num(line, "evals");
    r.held = field_num(line, "held"); r.edge_n = field_num(line, "edge_n"); r.us_max = field_num(line, "us_max"); r.us_mean = field_num(line, "us_mean");
    r.iv_min = field_num(line, "iv_min"); r.iv_max = field_num(line, "iv_max"); r.iv_short = field_num(line, "iv_short"); r.iv_n = field_num(line, "iv_n");
    r.open = field_num(line, "open");
    if (field(line, "cut", cs)) csv3(cs, r.cut);
    if (field(line, "s_min_pm", ss)) csv3(ss, r.s_min_pm);
    r.ok = true;
    return r;
}
// The board took exactly the setting sent (every field of the setting; the run figures are not compared).
inline bool gov_reply_matches(const GovReply& r, const GovSetting& g) {
    if (!r.ok) return false;
    const GovSetting& b = r.set;
    for (int i = 0; i < 6; i++) if (b.groups[i] != g.groups[i]) return false;
    return b.on == g.on && b.use_pm == g.use_pm && b.rise == g.rise && b.tau_ms == g.tau_ms && b.edge_md == g.edge_md && b.vmax == g.vmax && b.per_us == g.per_us;
}
inline bool verb_allowed_live6(const std::string& c) {
    static const char* exact[] = {"COM:BUILD?", "COM:STATUS", "COM:STREAM?", "COM:LIVE?", "COM:LIVE6?", "COM:ENGMODE?",
                                  "COM:CUE?", "MCA?", "COM:STOP", "COM:AXES?", "COM:TILT?", "COM:PADSEL 1", "COM:PADSEL 3",
                                  "COM:GEAR?", "COM:LIMIT?",
                                  "COM:LIVE6CFG?", "COM:LIVE6CFG css 0", "COM:LIVE6CFG css 1",    // build 31css
                                  "COM:GOV?"};                                                    // build 34
    for (const char* e : exact) if (c == e) return true;
    if (gear_line_ok(c) || limit_line_ok(c)) return true;   // build 30/31 settings: the board takes them disarmed only
    if (gov_line_ok(c)) return true;                          // build 34: the pose governor (exact form, firmware bounds)
    if (livecfg_line_ok(c)) return true;                    // build 33: the LIVE ceilings, no stream open
    if (cueax_line_ok(c)) return true;                      // APP35, build 35: COM:CUEAX (between runs), exact form (r14_cueax.h)
    if (c == "COM:LIVEM?" || cuelive_line_ok(c) || cueenv_line_ok(c)) return true;   // APP36, build 36: live tuning, exact forms (r14_cuelive.h)
    if (profile_line_ok(c)) return true;                    // build 43: the profile handshake and the washout, exact forms
    if (starts(c, "COM:RAWT ")) return true;                // build 44: a fixed-tick run's frames
    if (b46_line_ok(c)) return true;                        // build 46: COM:SILENCE? / COM:HOMEAFTER / COM:AUTOHOME (exact forms)
    if (starts(c, "COM:STREAM STOP ") || starts(c, "COM:RAW ") || starts(c, "COM:KEEP ") || starts(c, "COM:ARM ") ||
        starts(c, "COM:CUE ") || starts(c, "COM:TUNE ") || starts(c, "MCA:preset:") || starts(c, "COM:TILT ")) return true;
    return live6_line_ok(c);
}

// STREAM:END6: the books of a six-axis LIVE run that ended.
struct End6 {
    bool ok = false;                       // parsed and consistent
    long long seq = -1, axes = -1, counted = -1, fault_axis = -1;
    long long booked[6] = {}, pin[6] = {}, diff[6] = {};
    bool known[6] = {};                    // pin and diff given (the lane was pin-counted in this run)
    std::string end, reason;
};
// "a,b,c,d,e,f" with x for a value not known. False unless exactly six fields.
inline bool csv6(const std::string& s, long long out[6], bool known[6]) {
    size_t p = 0;
    for (int i = 0; i < 6; i++) {
        const size_t e = s.find(',', p);
        const std::string f = s.substr(p, e == std::string::npos ? std::string::npos : e - p);
        if (f == "x") { out[i] = 0; known[i] = false; }
        else {
            if (f.empty()) return false;
            char* end = nullptr; const long long n = strtoll(f.c_str(), &end, 10);
            if (!end || *end) return false;
            out[i] = n; known[i] = true;
        }
        if (i < 5) { if (e == std::string::npos) return false; p = e + 1; }
        else if (e != std::string::npos) return false;
    }
    return true;
}
inline End6 parse_end6(const std::string& line) {
    End6 r;
    if (!starts(line, "STREAM:END6 ")) return r;
    r.seq = field_num(line, "seq"); r.axes = field_num(line, "axes"); r.fault_axis = field_num(line, "fault_axis");
    std::string cs;
    if (!field(line, "counted", cs) || cs.size() < 3 || cs.compare(0, 2, "0x")) return r;
    char* ce = nullptr; r.counted = strtoll(cs.c_str() + 2, &ce, 16);
    if (!ce || *ce || r.counted < 0 || r.counted > 63) return r;
    std::string b, p, d;
    bool kb[6], kp[6], kd[6];
    if (!field(line, "booked", b) || !field(line, "pin", p) || !field(line, "diff", d)) return r;
    if (!csv6(b, r.booked, kb) || !csv6(p, r.pin, kp) || !csv6(d, r.diff, kd)) return r;
    for (int i = 0; i < 6; i++) {
        if (!kb[i] || kp[i] != kd[i]) return r;
        r.known[i] = kp[i];
        if (r.known[i] != (((r.counted >> i) & 1) != 0)) return r;   // x exactly on the lanes not counted
    }
    field(line, "end", r.end); field(line, "reason", r.reason);
    r.ok = true;
    return r;
}
// Count-exact on every counted lane: booked == pin and diff == 0; lane 0 always counted; all six driven.
inline bool end6_exact(const End6& e) {
    if (!e.ok || e.axes != 63 || !(e.counted & 1)) return false;
    for (int i = 0; i < 6; i++) if (e.known[i] && (e.diff[i] != 0 || e.booked[i] != e.pin[i])) return false;
    return true;
}
inline int popcount6(long long m) { int n = 0; for (int i = 0; i < 6; i++) n += int((m >> i) & 1); return n; }
// COM:AXES? at rest: phase 0, ref 1, away 0, exact 1, all six pos and tgt 0.
inline bool axes_at_rest(const std::string& line) {
    if (!starts(line, "AXES:")) return false;
    if (field_num(line, "phase") != 0 || field_num(line, "ref") != 1 || field_num(line, "away") != 0 || field_num(line, "exact") != 1) return false;
    std::string p, t; long long pv[6], tv[6]; bool pk[6], tk[6];
    if (!field(line, "pos", p) || !field(line, "tgt", t) || !csv6(p, pv, pk) || !csv6(t, tv, tk)) return false;
    for (int i = 0; i < 6; i++) if (!pk[i] || !tk[i] || pv[i] != 0 || tv[i] != 0) return false;
    return true;
}

}  // namespace r14wire
