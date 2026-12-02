#pragma once
/*
 * r14_wire.h: the R14 bench protocol as the app's R14 output speaks it (pure, header-only,
 * unit tested in tests/test_r14_link.cpp). No thread, no port, no App.
 *
 * Wire (controller/main/CobsTransport.cpp, R14Commission.cpp, build 25):
 *   host -> board  COBS(0x02 + ASCII command) + 0x00. ASCII has no zero byte and a command is
 *                  under 254 bytes, so a frame is [len+2][0x02][ascii][0x00].
 *   board -> host  COBS frames; channel byte 0x05 = a text line (ends "\r\n").
 *
 * What the app sends to the bench board (and nothing else, see verb_allowed()):
 *   COM:BUILD? COM:STATUS COM:STREAM? COM:LIVE? COM:ENGMODE? COM:CUE? MCA?   queries
 *   MCA:preset:<name> COM:CUE ... COM:TUNE ...                               setup, disarmed only
 *   COM:ARM token                                                            torque latch (owner ruling 10:48)
 *   COM:STREAM LIVE token arm 1 limit vmax w20 acc w100 stale max_s         motor 0, src 1 (COM:RAW)
 *   COM:STREAM LIVE DRY token 1 limit ...                                    the dry spare board only
 *   COM:RAW token arm 10 n s0..s5                                            one telemetry frame
 *   COM:KEEP token arm                                                       lease
 *   COM:STREAM STOP token arm                                                ordered end
 *   COM:STOP                                                                 hard stop (drops the reference)
 * Never: COM:REF (the reference is the bench tool's, at camera home), COM:TRACK/POSE/MOVE/PARK/
 * DISARM/REARM/RATEMAX/WIDTH/BURST/PRB/PADSEL/ENGMODE n/LT, COM:STREAM <pattern>, R14:*, settings.
 * APP37 exception, the homing transaction only (r14_homing.h homing_line_ok, admin Equipment window, every step an explicit
 * click): R14:STATUS, COM:REF token 1<<axis, COM:ARM, COM:KEEP, COM:SEEK, COM:SEEK?, COM:HOMECAL, COM:DISARM, COM:STOP.
 * Those lines pass the link's guard only while a homing step sends them; verb_allowed() itself is unchanged.
 */
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "r14_b46_wire.h"   // build 46: COM:SILENCE? / COM:HOMEAFTER / COM:AUTOHOME (exact forms)
namespace r14wire {

// ── Framing ─────────────────────────────────────────────────────────
// One command as the board takes it. False: empty, too long, or a byte the protocol forbids.
inline bool frame_command(const std::string& cmd, std::vector<uint8_t>& out) {
    out.clear();
    if (cmd.empty() || cmd.size() > 252) return false;
    for (unsigned char c : cmd) if (c < 0x20 || c > 0x7e) return false;
    out.reserve(cmd.size() + 3);
    out.push_back(uint8_t(cmd.size() + 2));
    out.push_back(0x02);
    out.insert(out.end(), cmd.begin(), cmd.end());
    out.push_back(0x00);
    return true;
}

// Board -> host: collects bytes, returns complete text lines of channel 0x05.
class Deframer {
public:
    // Feed bytes; complete lines are appended to `lines` (without "\r\n").
    void feed(const uint8_t* p, size_t n, std::vector<std::string>& lines) {
        for (size_t i = 0; i < n; i++) {
            const uint8_t b = p[i];
            if (b != 0) { if (m_buf.size() < 4096) m_buf.push_back(b); else m_overflow = true; continue; }
            if (!m_buf.empty() && !m_overflow) {
                std::vector<uint8_t> dec;
                if (decode(m_buf, dec) && !dec.empty()) {
                    if (dec[0] == 0x05) {
                        std::string s(dec.begin() + 1, dec.end());
                        while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
                        lines.push_back(s);
                    } else {
                        other++;
                    }
                } else {
                    bad++;
                }
            } else if (m_overflow) {
                bad++;
            }
            m_buf.clear(); m_overflow = false;
        }
    }
    uint64_t bad = 0, other = 0;
    static bool decode(const std::vector<uint8_t>& in, std::vector<uint8_t>& out) {
        out.clear();
        size_t i = 0;
        while (i < in.size()) {
            const uint8_t code = in[i];
            if (code == 0 || i + code > in.size()) return false;
            for (uint8_t k = 1; k < code; k++) out.push_back(in[i + k]);
            i += code;
            if (code < 0xff && i < in.size()) out.push_back(0);
        }
        return true;
    }
private:
    std::vector<uint8_t> m_buf;
    bool m_overflow = false;
};

// ── The verbs the app may send ─────────────────────────────────────
inline bool starts(const std::string& s, const char* p) { return s.compare(0, strlen(p), p) == 0; }
// six (the explicit six-axis engine-0 RAW option, build 26d; see SixBounds below): the run is the
// pose path of COM:RAW on the axis mask of the bench tool's COM:REF (63), ended by COM:PARK. It
// adds COM:PARK, COM:TILT and the read-only COM:AXES? / COM:POSE? / COM:TILT?, and it never sends
// a COM:STREAM verb (no LIVE run, engine 1 is not used). The motor-0 LIVE output never sends
// COM:PARK or COM:TILT.
inline bool verb_allowed_six(const std::string& c) {
    static const char* exact[] = {"COM:BUILD?", "COM:STATUS", "COM:ENGMODE?", "COM:CUE?", "MCA?", "COM:STOP",
                                  "COM:AXES?", "COM:POSE?", "COM:TILT?"};
    for (const char* e : exact) if (c == e) return true;
    return starts(c, "COM:RAW ") || starts(c, "COM:KEEP ") || starts(c, "COM:ARM ") || starts(c, "COM:CUE ") ||
           starts(c, "COM:TUNE ") || starts(c, "MCA:preset:") || starts(c, "COM:PARK ") || starts(c, "COM:TILT ");
}
inline bool gear_line_ok(const std::string& c);
inline bool limit_line_ok(const std::string& c);
inline bool cueax_line_ok(const std::string& c);   // APP35, build 35 (r14_cueax.h): COM:CUEAX? / RESET / SAVE / <axis> g lp
inline bool cuelive_line_ok(const std::string& c); // APP36, build 36 (r14_cuelive.h): COM:CUELIVE? / GAIN / LIM / LP / AX / TILT / REVERT
inline bool cueenv_line_ok(const std::string& c);  // APP36, build 36 (r14_cuelive.h): COM:CUEENV? / OFF / SAVE / GAIN / LIM / AX / TILT
// Build 33: COM:LIVECFG? and COM:LIVECFG w20 <1..10000> acc <1..10000> w100 <1..50000> (the board takes it with no stream
// open). Exactly the board's grammar: the three fields in this order, decimal, single spaces.
inline bool livecfg_line_ok(const std::string& c) {
    if (c == "COM:LIVECFG?") return true;
    int w20 = 0, acc = 0, w100 = 0, n = 0;
    if (sscanf(c.c_str(), "COM:LIVECFG w20 %d acc %d w100 %d%n", &w20, &acc, &w100, &n) != 3 || n != int(c.size())) return false;
    char back[96]; snprintf(back, sizeof(back), "COM:LIVECFG w20 %d acc %d w100 %d", w20, acc, w100);
    return c == back && w20 >= 1 && w20 <= 10000 && acc >= 1 && acc <= 10000 && w100 >= 1 && w100 <= 50000;
}
inline bool verb_allowed(const std::string& c, bool six = false) {
    if (six) return verb_allowed_six(c);
    if (livecfg_line_ok(c)) return true;   // build 33
    static const char* exact[] = {"COM:BUILD?", "COM:STATUS", "COM:STREAM?", "COM:LIVE?", "COM:ENGMODE?",
                                  "COM:CUE?", "MCA?", "COM:STOP", "COM:GEAR?", "COM:LIMIT?"};
    for (const char* e : exact) if (c == e) return true;
    if (b46_line_ok(c)) return true;   // build 46
    if (gear_line_ok(c) || limit_line_ok(c)) return true;   // build 30/31 settings (r14_wire6.h): disarmed only, on the board
    if (cueax_line_ok(c)) return true;                      // APP35, build 35: the per-axis cue settings, between runs, on the board
    if (starts(c, "COM:STREAM STOP ") || starts(c, "COM:RAW ") || starts(c, "COM:KEEP ") ||
        starts(c, "COM:ARM ") || starts(c, "COM:CUE ") || starts(c, "COM:TUNE ") || starts(c, "MCA:preset:")) return true;
    // A LIVE run fed by COM:RAW only (src 1): "COM:STREAM LIVE [DRY ]token [arm ]1 ..."
    if (starts(c, "COM:STREAM LIVE ")) {
        const bool dry = starts(c, "COM:STREAM LIVE DRY ");
        const char* p = c.c_str() + (dry ? 20 : 16);
        int fields = dry ? 1 : 2;               // token [arm]
        for (int f = 0; f < fields; f++) {
            while (*p == ' ') p++;
            if (*p < '0' || *p > '9') return false;
            while (*p >= '0' && *p <= '9') p++;
        }
        while (*p == ' ') p++;
        return p[0] == '1' && p[1] == ' ';
    }
    return false;
}
// Setup lines the operator may hand to the link (sent while the board is disarmed).
inline bool setup_allowed(const std::string& c, bool six = false) {
    return starts(c, "COM:CUE ") || starts(c, "COM:TUNE ") || starts(c, "MCA:preset:") || (six && starts(c, "COM:TILT "));
}

// ── Six-axis engine-0 RAW mode: the app's own caps (never wider than the firmware) ──
// Firmware bounds (READ-FROM-CODE, build 26d): COM:TUNE rate <= 250000 (PoseTune::kRateCeiling),
// window <= 10500 (kWindowMax, 15.1 deg of arm); COM:TILT |k| <= 1000 milli, max 500..15000 mdeg,
// rate 0..30000 mdeg/s. The caps below narrow those per session; the gate sets them.
struct SixBounds {
    int32_t rate_cap = 185000;        // COM:TUNE rate at most this (185k: the 638-run six-motor record)
    int32_t window_cap = 10500;       // COM:TUNE window at most this
    int32_t tilt_k_cap = 150;         // |k_surge|, |k_sway| milli at most this
    int32_t tilt_max_cap = 4000;      // COM:TILT max_mdeg at most this
    int32_t tilt_rate_cap = 6000;     // COM:TILT rate_mdps 1..this (a tilt rate limit is required)
    int32_t max_s = 420;              // one run at most this long, s (the recorded drive is 354 s)
};
inline const char* six_bounds_refusal(const SixBounds& b) {
    if (b.rate_cap < 2000 || b.rate_cap > 250000) return "RATE_CAP";
    if (b.window_cap < 100 || b.window_cap > 10500) return "WINDOW_CAP";
    if (b.tilt_k_cap < 0 || b.tilt_k_cap > 1000) return "TILT_K_CAP";
    if (b.tilt_max_cap < 500 || b.tilt_max_cap > 15000) return "TILT_MAX_CAP";
    if (b.tilt_rate_cap < 500 || b.tilt_rate_cap > 30000) return "TILT_RATE_CAP";
    if (b.max_s < 1 || b.max_s > 900) return "MAX_S";
    return nullptr;
}
// The whole numbers after a verb ("COM:TUNE 20000 10500 ..."): false on anything else.
inline bool int_fields(const std::string& line, size_t from, std::vector<long long>& v) {
    v.clear();
    const char* p = line.c_str() + from;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        char* end = nullptr;
        const long long n = strtoll(p, &end, 10);
        if (end == p || (*end && *end != ' ')) return false;
        v.push_back(n); p = end;
    }
    return true;
}
// The setup of a six-axis run: exactly one MCA:preset:, one COM:CUE, one COM:TUNE and one COM:TILT
// (values or OFF), so the board's cue, tilt and pose settings are the ones handed over. The
// COM:TUNE rate and window and the COM:TILT gains, angle and rate within the caps. nullptr: allowed.
inline const char* six_setup_refusal(const std::vector<std::string>& setup, const SixBounds& b) {
    int preset = 0, cue = 0, tune = 0, tilt = 0;
    std::vector<long long> v;
    for (const auto& l : setup) {
        if (!setup_allowed(l, true)) return "SETUP_LINE";
        if (starts(l, "MCA:preset:")) preset++;
        else if (starts(l, "COM:CUE ")) {
            cue++;
            if (!int_fields(l, 8, v) || v.size() != 4) return "CUE_FIELDS";
        } else if (starts(l, "COM:TUNE ")) {
            tune++;
            if (!int_fields(l, 9, v) || v.size() < 8) return "TUNE_FIELDS";
            if (v[0] < 2000 || v[0] > b.rate_cap) return "TUNE_RATE_OVER_CAP";
            if (v[1] < 1 || v[1] > b.window_cap) return "TUNE_WINDOW_OVER_CAP";
        } else if (starts(l, "COM:TILT ")) {
            tilt++;
            if (l == "COM:TILT OFF") continue;
            if (!int_fields(l, 9, v) || (v.size() != 6 && v.size() != 9)) return "TILT_FIELDS";
            if (std::llabs(v[0]) > b.tilt_k_cap || std::llabs(v[1]) > b.tilt_k_cap) return "TILT_K_OVER_CAP";
            if (v[3] < 1 || v[3] > b.tilt_rate_cap) return "TILT_RATE";
            if (v[4] < 500 || v[4] > b.tilt_max_cap) return "TILT_MAX_OVER_CAP";
        }
    }
    if (preset != 1 || cue != 1 || tune != 1 || tilt != 1) return "SETUP_NOT_ONE_EACH";
    return nullptr;
}

// ── Values ──────────────────────────────────────────────────────────
// Plugin output (signed percent, app order surge sway heave roll pitch yaw) -> COM:RAW
// milli-percent, after the per-axis sign and gain of the seat frame (SIGNS.md; tuned on
// site). Hard clamp to the firmware's -100000..100000. Non-finite -> 0 and counted.
inline void normalize(const float pct[6], const float sign[6], const float gain[6], int32_t out[6], int* bad = nullptr) {
    for (int i = 0; i < 6; i++) {
        double v = double(pct[i]) * double(sign[i]) * double(gain[i]);
        if (!std::isfinite(v)) { v = 0; if (bad) (*bad)++; }
        long m = lround(v * 1000.0);
        if (m > 100000) m = 100000;
        if (m < -100000) m = -100000;
        out[i] = int32_t(m);
    }
}

// Frame index of the stream from the source clock (the game plugin's 10 ms frame clock): n = 1 + elapsed/10 ms.
// A skipped game step is an index skip (the board's cue stage interpolates up to 10). A sample
// without source time, or a source clock that went back (game restart, RESYNC), continues from
// the last index + 1 with a new base. Never returns an index <= the last one sent.
class FrameIndex {
public:
    uint32_t next(bool has_src, uint64_t src_us) {
        uint32_t n;
        if (!has_src) {
            n = m_last + 1; m_have_base = false;
        } else if (!m_have_base || src_us < m_base_src) {
            m_base_src = src_us; m_base_n = m_last + 1; m_have_base = true; n = m_base_n;
        } else {
            const uint64_t steps = (src_us - m_base_src + 5000) / 10000;
            n = uint32_t(uint64_t(m_base_n) + steps);
            if (n <= m_last) { dup++; return 0; }          // the same 10 ms step again: not sent
            if (n - m_last > 11) { m_base_src = src_us; m_base_n = m_last + 1; n = m_base_n; rebases++; }
        }
        m_last = n;
        return n;
    }
    void reset() { m_last = 0; m_have_base = false; dup = rebases = 0; }
    uint32_t last() const { return m_last; }
    uint64_t dup = 0, rebases = 0;
private:
    uint32_t m_last = 0, m_base_n = 1;
    uint64_t m_base_src = 0;
    bool m_have_base = false;
};

inline std::string raw_line(uint32_t token, uint32_t arm, uint32_t n, const int32_t v[6]) {
    char b[160];
    snprintf(b, sizeof(b), "COM:RAW %lu %lu 10 %lu %ld %ld %ld %ld %ld %ld", (unsigned long)token, (unsigned long)arm,
             (unsigned long)n, (long)v[0], (long)v[1], (long)v[2], (long)v[3], (long)v[4], (long)v[5]);
    return b;
}

// key=value fields of a reply line ("COM:state=4 phase=.. ref=1 ..." or "LIVE:state=2 ...").
inline bool field(const std::string& line, const char* key, std::string& out) {
    const std::string k = std::string(key) + "=";
    size_t p = 0;
    while ((p = line.find(k, p)) != std::string::npos) {
        if (p == 0 || line[p - 1] == ' ' || line[p - 1] == ':') {
            size_t e = line.find(' ', p + k.size());
            out = line.substr(p + k.size(), e == std::string::npos ? std::string::npos : e - p - k.size());
            return true;
        }
        p += k.size();
    }
    return false;
}
inline long long field_num(const std::string& line, const char* key, long long dflt = -999999999LL) {
    std::string v;
    if (!field(line, key, v) || v.empty()) return dflt;
    char* end = nullptr;
    const long long n = strtoll(v.c_str(), &end, 10);
    return end && end != v.c_str() ? n : dflt;
}

// ── App-side bounds of a LIVE run (never wider than the firmware; the gate may narrow) ──
struct LiveBounds {
    int32_t limit = 10500, vmax = 500000, w20 = 3800, acc = 3800, w100 = 0, stale_ms = 50, max_s = 60;
};
// Build 33: the board's LIVE ceilings of w20 / acc / w100 (COM:LIVECFG w20 <n> acc <n> w100 <n>, RAM on the
// board, taken only with no stream open; boot = build 32's 3900 / 7800 / 3900). Not set (all 0, the default): nothing is
// sent and the app's bounds are 3800 / 3800 / 3800 as before. Set: the app sends the line before the arm (a board older
// than 33 refuses the arm) and the run's w20 / acc / w100 may go up to the values sent, each at most the hard maxima
// (40 x 250, 2 x 20 x 250, 200 x 250: 500 000 pulses/s held for the whole window).
constexpr int32_t kLiveW20Hard = 10000, kLiveAccHard = 10000, kLiveW100Hard = 50000;
struct LiveCfg {
    int32_t w20 = 0, acc = 0, w100 = 0;
    bool set() const { return w20 != 0 || acc != 0 || w100 != 0; }
    int32_t cap_w20() const { return set() ? w20 : 3800; }
    int32_t cap_acc() const { return set() ? acc : 3800; }
    int32_t cap_w100() const { return set() ? w100 : 3800; }
};
inline const char* livecfg_refusal(const LiveCfg& c) {
    if (!c.set()) return nullptr;
    if (c.w20 < 1 || c.w20 > kLiveW20Hard) return "LIVECFG_W20";
    if (c.acc < 1 || c.acc > kLiveAccHard) return "LIVECFG_ACC";
    if (c.w100 < 1 || c.w100 > kLiveW100Hard) return "LIVECFG_W100";
    return nullptr;
}
inline std::string livecfg_line(const LiveCfg& c) {
    return "COM:LIVECFG w20 " + std::to_string((long)c.w20) + " acc " + std::to_string((long)c.acc) + " w100 " + std::to_string((long)c.w100);
}
// 0: allowed. The owner window is +-60 deg = 41666 pulses; the pin counter bounds it at 29000
// (kCounterSafe); the proven envelope is 500k pps, 3800 net pulses in any 20 ms (drive proof 2).
// Build 31: limit_cap / owner are the board's travel limit at its gear (COM:GEAR? live_max, up to 83333 at
// gear 1 / 60 deg); the defaults are the bounds of builds 25-29.
inline const char* live_refusal(const LiveBounds& b, int32_t limit_cap = 29000, int32_t owner = 41666 - 2000, const LiveCfg& lc = LiveCfg()) {
    if (b.limit < 1 || b.limit > limit_cap || b.limit > owner) return "LIMIT";
    if (b.vmax < 2000 || b.vmax > 500000 || b.vmax % 2000) return "VMAX";
    if (b.w20 < 1 || b.w20 > lc.cap_w20()) return "W20";
    if (b.acc < 1 || b.acc > lc.cap_acc()) return "ACC";
    if (b.w100 < 0 || b.w100 > lc.cap_w100()) return "W100";
    if (b.stale_ms < 10 || b.stale_ms > 250) return "STALE";
    if (b.max_s < 1 || b.max_s > 240) return "MAX_S";
    return nullptr;
}
inline std::string live_line(uint32_t token, uint32_t arm, bool dry, const LiveBounds& b) {
    char s[200];
    if (dry)
        snprintf(s, sizeof(s), "COM:STREAM LIVE DRY %lu 1 %ld %ld %ld %ld %ld %ld %ld", (unsigned long)token,
                 (long)b.limit, (long)b.vmax, (long)b.w20, (long)b.acc, (long)b.w100, (long)b.stale_ms, (long)b.max_s);
    else
        snprintf(s, sizeof(s), "COM:STREAM LIVE %lu %lu 1 %ld %ld %ld %ld %ld %ld %ld", (unsigned long)token, (unsigned long)arm,
                 (long)b.limit, (long)b.vmax, (long)b.w20, (long)b.acc, (long)b.w100, (long)b.stale_ms, (long)b.max_s);
    return s;
}

}  // namespace r14wire

#include "r14_wire6.h"   // six-axis LIVE (build 28 / 29)
#include "r14_cueax.h"   // APP35: build 35 COM:CUEAX
#include "r14_cuelive.h" // APP36: build 36 COM:CUELIVE / COM:CUEENV / COM:LIVEM?
#include "r14_homing.h"  // APP37: build 37 COM:SEEK / COM:SEEK? / COM:HOMECAL / R14:STATUS hall_nc (the homing seek, admin window)
