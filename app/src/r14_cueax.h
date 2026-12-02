#pragma once
/*
 * APP35: the app side of build 35's per-axis cue settings (COM:CUEAX). The ESP is the single cue engine: the app holds no
 * filter of its own on the board feed (COM:RAW stays raw, input_stream.h); it only writes these settings to the board,
 * asks it to keep them (SAVE, NVS) and reads back what the board holds. The readback is the truth.
 *
 * Grammar (READ-FROM-CODE t35 063aab6, R14Commission.cpp:1935-1961 and R14CueAxes.h, vendored in r14fw/):
 *   COM:CUEAX <axis> <gain_milli> <lp_mhz>   axis 0..5 | surge sway heave roll pitch yaw (app order); gain 0..2000;
 *                                            lp -1 = follow COM:CUE in_lp_mhz, 0 = off, 500..20000. Kind 12, between runs.
 *   COM:CUEAX RESET                          every axis unset (1000 / -1): build 33b. Kind 12, between runs.
 *   COM:CUEAX SAVE                           the values in force to NVS (phase OFF only); "CUEAX:saved=0|1 stored=none|ok|bad"
 *                                            then COM:ACCEPT|REJECT kind=12. Loaded once at every boot.
 *   COM:CUEAX?                               one line: CUEAX:gain_milli=6 lp_mhz=6 eff_lp_mhz=6 in_lp_mhz=N default=0|1
 *                                            stored=none|ok|bad saved_gain_milli=6 saved_lp_mhz=6
 * The app sends the axis by name (one canonical form, cueax_set_line) and only lines the firmware's own parser takes
 * (r14::cueax::parse_set). Nothing is filled in: an axis the page leaves unset is sent as nothing (after RESET) and stays -1.
 */
#include "R14CueAxes.h"   // r14fw: the firmware's CueAxes, parser and store layout (byte copy of t35 063aab6)
#include "r14_wire.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace r14wire {

using CueAxes = r14::CueAxes;

// The board builds whose COM:CUEAX grammar the app has read. Build 35 only: a later build must be added here after its
// grammar is read again (as the governor's build 34 rule).
inline bool cueax_build(long long build) { return build == 35 || build == 36 || build == 37; }   // APP36: build 36 keeps 35's COM:CUEAX byte for byte

inline const char* cueax_axis_name(int i) { return i >= 0 && i < 6 ? r14::cueax::kAxisNames[i] : "?"; }

// "COM:CUEAX heave 1000 2000" (empty when out of the board's bounds).
inline std::string cueax_set_line(int axis, int32_t gain_milli, int32_t lp_mhz) {
    if (axis < 0 || axis > 5 || !CueAxes::gain_ok(gain_milli) || !CueAxes::lp_ok(lp_mhz)) return "";
    char b[64];
    snprintf(b, sizeof(b), "COM:CUEAX %s %ld %ld", cueax_axis_name(axis), (long)gain_milli, (long)lp_mhz);
    return b;
}
// The lines that leave the board holding exactly a: RESET, then one line per axis that is not unset. Empty when a is invalid.
inline std::vector<std::string> cueax_lines(const CueAxes& a) {
    std::vector<std::string> v;
    if (!a.valid()) return v;
    v.push_back("COM:CUEAX RESET");
    for (int i = 0; i < 6; ++i)
        if (a.gain_milli[i] != 1000 || a.lp_mhz[i] != CueAxes::kLpUnset) v.push_back(cueax_set_line(i, a.gain_milli[i], a.lp_mhz[i]));
    return v;
}
// The verb guard: COM:CUEAX?, RESET, SAVE, or a set line in exactly the app's form that the firmware parser takes.
inline bool cueax_line_ok(const std::string& c) {
    if (c == "COM:CUEAX?" || c == "COM:CUEAX RESET" || c == "COM:CUEAX SAVE") return true;
    if (!starts(c, "COM:CUEAX ")) return false;
    int axis = -1; int32_t g = 0, lp = 0;
    if (!r14::cueax::parse_set(c.c_str() + 10, axis, g, lp)) return false;
    return c == cueax_set_line(axis, g, lp);
}

inline bool csv6(const std::string& s, int32_t out[6]) {
    const char* p = s.c_str();
    for (int i = 0; i < 6; ++i) {
        char* e = nullptr;
        const long v = strtol(p, &e, 10);
        if (e == p) return false;
        out[i] = int32_t(v);
        if (i < 5) { if (*e != ',') return false; p = e + 1; }
        else if (*e != 0) return false;
    }
    return true;
}
inline std::string csv6_text(const int32_t v[6]) {
    std::string s;
    for (int i = 0; i < 6; ++i) s += (i ? "," : "") + std::to_string(v[i]);
    return s;
}

// The board's COM:CUEAX? reply.
struct CueAxReply {
    bool ok = false;
    CueAxes ax;                  // in force (the next run's start() takes it)
    int32_t eff[6] = {-1, -1, -1, -1, -1, -1};   // the corner in force per axis, mHz (0 = off)
    long long in_lp_mhz = -1;    // COM:CUE's all-axis corner in force
    int is_default = -1;
    int stored = -1;             // r14::cueax::NONE / OK / BAD
    CueAxes saved;               // what the store holds (loaded at boot or written by the last SAVE)
};
inline int cueax_stored_of(const std::string& s) { return s == "ok" ? r14::cueax::OK : s == "bad" ? r14::cueax::BAD : s == "none" ? r14::cueax::NONE : -1; }
inline CueAxReply parse_cueax(const std::string& line) {
    CueAxReply r;
    if (!starts(line, "CUEAX:gain_milli=")) return r;
    std::string g, l, e, st, sg, sl;
    if (!field(line, "gain_milli", g) || !field(line, "lp_mhz", l) || !field(line, "eff_lp_mhz", e) || !field(line, "stored", st) ||
        !field(line, "saved_gain_milli", sg) || !field(line, "saved_lp_mhz", sl)) return r;
    if (!csv6(g, r.ax.gain_milli) || !csv6(l, r.ax.lp_mhz) || !csv6(e, r.eff) || !csv6(sg, r.saved.gain_milli) || !csv6(sl, r.saved.lp_mhz)) return r;
    r.in_lp_mhz = field_num(line, "in_lp_mhz", -1);
    r.is_default = int(field_num(line, "default", -1));
    r.stored = cueax_stored_of(st);
    if (r.stored < 0 || r.in_lp_mhz < 0 || (r.is_default != 0 && r.is_default != 1) || !r.ax.valid()) return r;
    r.ok = true;
    return r;
}
// "CUEAX:saved=1 stored=ok" (the answer to COM:CUEAX SAVE).
struct CueAxSaved { bool ok = false; int saved = -1; int stored = -1; };
inline CueAxSaved parse_cueax_saved(const std::string& line) {
    CueAxSaved r;
    if (!starts(line, "CUEAX:saved=")) return r;
    std::string st;
    r.saved = int(field_num(line, "saved", -1));
    if (!field(line, "stored", st)) return r;
    r.stored = cueax_stored_of(st);
    r.ok = (r.saved == 0 || r.saved == 1) && r.stored >= 0;
    return r;
}

// One axis as the page and the log name it: "heave 1000/2000" (gain milli / lp mHz; -1 = COM:CUE's, 0 = off).
inline std::string cueax_text(const CueAxes& a) {
    if (a.is_default()) return "unset (all six follow COM:CUE: build 33b)";
    std::string s;
    for (int i = 0; i < 6; ++i) {
        if (a.gain_milli[i] == 1000 && a.lp_mhz[i] == CueAxes::kLpUnset) continue;
        s += (s.empty() ? "" : ", ") + std::string(cueax_axis_name(i)) + " " + std::to_string(a.gain_milli[i]) + "/" + std::to_string(a.lp_mhz[i]);
    }
    return s + " (others unset)";
}

// The judgement. In force must equal want; each eff corner must be what the board's own rule gives from it (lp -1: in_lp_mhz);
// with need_saved the store too (stored=ok and saved == want). why: the first difference, in words.
inline bool cueax_matches(const CueAxReply& r, const CueAxes& want, bool need_saved, std::string* why) {
    auto no = [&](const std::string& w) { if (why) *why = w; return false; };
    if (!r.ok) return no("no valid CUEAX: reply");
    for (int i = 0; i < 6; ++i) {
        if (r.ax.gain_milli[i] != want.gain_milli[i] || r.ax.lp_mhz[i] != want.lp_mhz[i])
            return no(std::string(cueax_axis_name(i)) + ": board " + std::to_string(r.ax.gain_milli[i]) + "/" + std::to_string(r.ax.lp_mhz[i]) +
                      ", wanted " + std::to_string(want.gain_milli[i]) + "/" + std::to_string(want.lp_mhz[i]));
        const long long e = want.lp_mhz[i] == CueAxes::kLpUnset ? r.in_lp_mhz : want.lp_mhz[i];
        if (r.eff[i] != e) return no(std::string(cueax_axis_name(i)) + ": board corner in force " + std::to_string(r.eff[i]) + " mHz, expected " + std::to_string(e));
    }
    if (need_saved) {
        if (r.stored != r14::cueax::OK) return no(std::string("store ") + r14::cueax::stored_name(r.stored) + " (not saved)");
        for (int i = 0; i < 6; ++i)
            if (r.saved.gain_milli[i] != want.gain_milli[i] || r.saved.lp_mhz[i] != want.lp_mhz[i])
                return no(std::string(cueax_axis_name(i)) + ": saved " + std::to_string(r.saved.gain_milli[i]) + "/" + std::to_string(r.saved.lp_mhz[i]) +
                          ", wanted " + std::to_string(want.gain_milli[i]) + "/" + std::to_string(want.lp_mhz[i]));
    }
    if (why) why->clear();
    return true;
}

// What the link does with the per-axis cue settings in every arm's setup (R14LinkConfig::cueax, r14_open "cueax").
//   NONE    nothing is set; on a build-35 board the arm still asks COM:CUEAX? (the r14.log records what the board held).
//   SET     COM:CUEAX RESET + the axes of want, then COM:CUEAX?: in force must equal want, else the arm ends CUEAX_MISMATCH
//           before COM:ARM (nothing streams). save: COM:CUEAX SAVE once per open (the first arm) and the store must hold want.
//   VERIFY  nothing is written: COM:CUEAX? only, and both in force and the store (stored=ok) must equal want (the rig runner:
//           the board must already hold the settings the app saved). Mismatch: CUEAX_MISMATCH, nothing streams.
enum CueAxMode : int { CUEAX_NONE = 0, CUEAX_SET = 1, CUEAX_VERIFY = 2 };
struct CueAxPlan {
    int mode = CUEAX_NONE;
    bool save = false;
    CueAxes want;
};
inline const char* cueax_mode_name(int m) { return m == CUEAX_SET ? "set" : m == CUEAX_VERIFY ? "verify" : "none"; }
inline const char* cueax_plan_refusal(const CueAxPlan& p) {
    if (p.mode < CUEAX_NONE || p.mode > CUEAX_VERIFY) return "mode: none, set or verify";
    if (!p.want.valid()) return "values out of the board's bounds (gain 0..2000, lp -1, 0 or 500..20000)";
    if (p.save && p.mode != CUEAX_SET) return "save: with mode set only";
    if (p.mode == CUEAX_NONE && !p.want.is_default()) return "values given with mode none";
    return nullptr;
}

}  // namespace r14wire
