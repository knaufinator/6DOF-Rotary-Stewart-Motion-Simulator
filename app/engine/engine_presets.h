#pragma once
/*
 * Motion presets (docs/MOTION_PRESETS.md): named sets of the values the owner switched with tools\tune_apply.py, as data.
 *
 *   <exe_dir>\config\motion_presets.json   shipped with the engine (format "stewart-motion-presets", version 1)
 *   <data_dir>\motion_presets.json         the user's own presets (same format; a name may not repeat a shipped one)
 *
 * One preset = the lane speed cap of a game run (COM:STREAM LIVE vmax / w20 / w100), the board's pose filter (the game profile's
 * COM:TUNE field 3, mHz), the arm travel a run may use (run_window_deg) and the motion strength (the profile's COM:CUE gain_milli),
 * with a plain description and the offline figures (peak arm speed, peak g at the arm tip, travel used) where given.
 *
 * Safety: a preset only SELECTS values inside today's bounds; it never raises one.
 *   - lane rules: never above the session recipe's vmax / w20 / w100, and the recipe's own LIVE check (r14wire::live_refusal with the
 *     recipe's LIVECFG ceilings: vmax 2000..500000 in whole 2000 pps steps, w20 / w100 within the ceilings); the link checks them
 *     again at every arm;
 *   - pose filter 100..40000 mHz (40000 = the shipped profile's value) and the profile's own check (gp::refusal: the board must hold
 *     the value exactly) when applied;
 *   - arm travel 1..60 deg in the file, at most the board's travel limit at its gear when applied;
 *   - strength 0..1000 per mille (100 %; the profile itself takes up to 2000).
 * Bench-only: a preset marked "bench_only", or one outside the loaded-rig envelope below (the largest values of the six rig-ready
 * sets the owner ran on bare motors on 2026-12-06), is applied only while the board's rig setup is "arms bare (bench test)", and a
 * bench-only preset in force refuses Start on any other rig setup.
 */
#include "r14_wire.h"
#include <cstdint>
#include <string>
#include <vector>

namespace eng {

// The loaded-rig envelope: a preset with any value above these counts as bench-only.
constexpr int32_t kLoadedVmaxMax = 130000;      // pps (93.6 deg/s at gear 1)
constexpr int32_t kLoadedPoseLpMaxMhz = 2000;   // the pose filter, mHz
constexpr int32_t kLoadedGainMaxMilli = 800;    // 80 %
constexpr double kLoadedWindowMaxDeg = 28.8;
constexpr int32_t kPresetPoseLpMin = 100, kPresetPoseLpMax = 40000, kPresetGainMax = 1000;

struct MotionPreset {
    std::string name, title, description, source;   // source: "shipped" | "user"
    bool bench_only = false;                         // marked so in the file, or outside the loaded-rig envelope
    std::string bench_why;                           // why it is bench-only (words), "" otherwise
    int32_t vmax = 0, w20 = 0, w100 = 0;             // COM:STREAM LIVE lane rules
    int32_t pose_lp_mhz = 0;                         // COM:TUNE field 3
    double run_window_deg = 0;
    int32_t gain_milli = 0;
    double peak_dps = -1, peak_g = -1, travel_used_pct = -1;   // offline figures (-1: not given)
    std::string offline_note;
};

struct PresetSet {
    std::vector<MotionPreset> list;
    std::vector<std::string> problems;   // presets left out and why (words, for the log and the list verb)
};

// The session recipe's lane rules and LIVECFG ceilings (the bounds a preset must stay inside). False: no recipe (nothing allowed).
struct LaneBounds { bool ok = false; r14wire::LiveBounds live; r14wire::LiveCfg livecfg; };

// nullptr: the preset's values are inside the bounds (and bench_only / bench_why are set); else the reason in words.
const char* preset_check(MotionPreset& p, const LaneBounds& b, std::string& why);
// Reads the shipped file and the user's file (missing user file: none). Every preset is checked; a bad one is left out (problems).
PresetSet load_presets(const std::string& shipped_file, const std::string& user_file, const LaneBounds& b);
const MotionPreset* find_preset(const PresetSet& s, const std::string& name);

}  // namespace eng
