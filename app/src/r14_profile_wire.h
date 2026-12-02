#pragma once
// Build 43: the wire of the per-game profile handshake (docs/GAME_PROFILES.md), READ-FROM-CODE t43 R14Commission.cpp and the
// firmware's own R14Profile.h / R14CueWash.h (byte copies in r14fw/).
//   COM:PROFILE <token> <game> <digest8hex>   (kind 43, disarmed)    -> PROFILE:bind ok= token= game= digest= board= match= phase=
//   COM:PROFILE CLEAR                                                    COM:ACCEPT kind=43
//   COM:PROFILE?  -> PROFILE:bound= token= game= digest= board= match= at_bind= cleared= gate= binds= clears= frames= rej= untagged=
//                    wrong= unbound= last_wrong= refusals= last_refusal=;  PROFILE:CANON <text to u=>;  PROFILE:CANONW <w= wt=>
//   COM:CUEWASH <axis> hp lp gain hpq lpq | TILT on fc q surge sway | PRESET (kind 12);  COM:CUEWASH? -> WASH:set= preset= hp= ...
//   COM:RAW token arm interval n s0..s5 <tag>   (the tag only to a board that says profile=1)
//   PROFILE:REFUSED reason=PROFILE_NOT_BOUND|PROFILE_TOKEN|PROFILE_MISMATCH ...   (a game stream refused)
#include "R14Profile.h"
#include "R14CueWash.h"
#include <cstdio>
#include <string>

namespace r14wire {

inline bool profile_caps(const std::string& build_line) { return build_line.find(" profile=1") != std::string::npos; }
// Build 45: " run_cap=0" (a whole token): the board has no LIVE run time limit; max_s 0 = no limit is taken.
inline bool no_run_cap(const std::string& build_line) {
    const size_t k = build_line.find(" run_cap=0");
    return k != std::string::npos && (k + 10 == build_line.size() || build_line[k + 10] == ' ');
}
inline std::string hex8(uint32_t d) { char h[9]; r14::profile::hex8(d, h); return h; }
inline std::string profile_bind_line(uint32_t token, uint32_t game, uint32_t digest) {
    char b[80]; snprintf(b, sizeof(b), "COM:PROFILE %lu %lu %s", (unsigned long)token, (unsigned long)game, hex8(digest).c_str());
    return b;
}
// Build 44 (docs/FIXED_TICK_CUE.md, READ-FROM-CODE t44 R14Commission.cpp): the fixed-tick cue.
//   COM:CUEMODE FRAME | TICK <250|500>   (kind 12, disarmed; digested)       COM:TICK? -> TICK:mode= tick_hz= ... + TICKP:...
//   COM:RAWT token arm dt_us n s0..s5 <tag>   (a TICK run only; dt_us 1000..20000: the source's time since its sample before)
inline bool fixtick_caps(const std::string& build_line) { return build_line.find(" fixtick=1") != std::string::npos; }
inline std::string rawt_line(uint32_t token, uint32_t arm, uint32_t dt_us, uint32_t n, const int32_t v[6], uint32_t tag) {
    char b[200];
    snprintf(b, sizeof(b), "COM:RAWT %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld %lu", (unsigned long)token, (unsigned long)arm, (unsigned long)dt_us,
             (unsigned long)n, (long)v[0], (long)v[1], (long)v[2], (long)v[3], (long)v[4], (long)v[5], (unsigned long)tag);
    return b;
}
inline bool cuemode_line_ok(const std::string& c) { return c == "COM:CUEMODE FRAME" || c == "COM:CUEMODE TICK 250" || c == "COM:CUEMODE TICK 500" ||
                                                         c == "COM:CUEMODE PLAY 250" || c == "COM:CUEMODE PLAY 500"; }   // build 46: PLAY
// The exact forms the link may send (the guard).
inline bool profile_line_ok(const std::string& c) {
    if (c == "COM:PROFILE?" || c == "COM:PROFILE CLEAR" || c == "COM:CUEWASH?" || c == "COM:TICK?") return true;
    if (cuemode_line_ok(c)) return true;   // build 44
    if (c.rfind("COM:PROFILE ", 0) == 0) { uint32_t t = 0, g = 0, d = 0; return r14::profile::parse_bind(c.c_str() + 12, t, g, d); }
    if (c.rfind("COM:CUEWASH ", 0) == 0) { r14::cuewash::Req q; return r14::cuewash::parse(c.c_str() + 12, q); }
    return false;
}
// One PROFILE:bound= line.
struct ProfileReply {
    bool ok = false, bound = false, match = false;
    long long token = -1, game = -1, frames = -1, rej = -1, untagged = -1, wrong = -1;
    std::string digest, board, cleared, last_refusal;
};
// Included from r14_wire6.h (after r14_wire.h's field / field_num).
inline ProfileReply parse_profile(const std::string& line) {
    ProfileReply r;
    if (line.rfind("PROFILE:bound=", 0) != 0) return r;
    r.bound = field_num(line, "bound") == 1; r.match = field_num(line, "match") == 1;
    r.token = field_num(line, "token"); r.game = field_num(line, "game"); r.frames = field_num(line, "frames"); r.rej = field_num(line, "rej");
    r.untagged = field_num(line, "untagged"); r.wrong = field_num(line, "wrong");
    field(line, "digest", r.digest); field(line, "board", r.board); field(line, "cleared", r.cleared); field(line, "last_refusal", r.last_refusal);
    r.ok = r.board.size() == 8 && r.digest.size() == 8 && r.game >= 0;
    return r;
}
}  // namespace r14wire
