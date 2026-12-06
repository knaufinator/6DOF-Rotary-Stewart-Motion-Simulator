// Build 43: per-game cue profiles (game_profile.h, docs/GAME_PROFILES.md).
#include "game_profile.h"
#include "R14CueStage.h"
#include "R14ProfileBoard.h"
#include "../plugins/plugin_axis_defaults.h"   // build 46b: the plugins' own axis defaults (channels, full scales)
#include "cJSON.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace gp {

static const char* const kPresets[5] = {"off", "gentle", "moderate", "aggressive", "race_pro"};
static const char* const kAx[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
int preset_index(const std::string& n) { for (int i = 0; i < 5; i++) if (n == kPresets[i]) return i; return -1; }
const char* preset_name(int i) { return i >= 0 && i < 5 ? kPresets[i] : "unknown"; }

// Build 46b (= app-ui2 548887f migrate_channels, same rule): a profile saved by builds 43-46 carries the axis-index channels
// {0,1,2,3,4,5} in surge_ch .. yaw_ch (surge = channel 0 = none, every other axis its neighbour's channel). That exact set is
// never a real choice, so it is replaced by the plugins' declared channels (plugin_axis_defaults.h). true when it changed.
bool migrate_channels(GameProfile& p) {
    static const char* ch[6] = {"surge_ch", "sway_ch", "heave_ch", "roll_ch", "pitch_ch", "yaw_ch"};
    static const float bad[6] = {0, 1, 2, 3, 4, 5}, good[6] = PAD_CH_LIST;
    for (int i = 0; i < 6; i++) { auto it = p.plugin_params.find(ch[i]); if (it == p.plugin_params.end() || it->second != bad[i]) return false; }
    for (int i = 0; i < 6; i++) p.plugin_params[ch[i]] = good[i];
    return true;
}
GameProfile defaults_ac() {
    GameProfile p;
    p.game_id = 1; p.key = "assetto_corsa"; p.name = "Assetto Corsa"; p.verified = true;
    p.note = "AC runner bench_app_ac36.py values (MCA:preset:moderate, COM:CUE 450 100000 0 100, its COM:TUNE, tilt level 0, CUEAX unset); "
             "measured signs ac_axes.json (sway, roll inverted)";
    // The AC Raw SHM plugin's parameters (plugin_ac_raw.c defaults) with the measured signs of ac_axes.json.
    // Build 46b FIX: the channels and full scales are the plugins' own declared defaults (plugins/plugin_axis_defaults.h, the
    // table both plugins declare from). Builds 43-46 wrote the axis index {0,1,2,3,4,5}: surge read channel 0 = none (always 0)
    // and every other axis read its neighbour's channel. Now {1 surge G, 2 sway G, 3 heave G, 4 roll, 5 pitch, 8 yaw rate}.
    const char* ch[6] = {"surge_ch", "sway_ch", "heave_ch", "roll_ch", "pitch_ch", "yaw_ch"};
    const float chv[6] = PAD_CH_LIST;
    for (int i = 0; i < 6; i++) p.plugin_params[ch[i]] = chv[i];
    p.plugin_params["timeout_ms"] = 250; p.plugin_params["fade_ms"] = 500;
    const float mn[6] = PAD_MIN_LIST, mx[6] = PAD_MAX_LIST;
    const float inv[6] = {0, 1, 0, 1, 0, 0};
    for (int i = 0; i < 6; i++) {
        p.plugin_params[std::string(kAx[i]) + "_min"] = mn[i];
        p.plugin_params[std::string(kAx[i]) + "_max"] = mx[i];
        p.plugin_params[std::string(kAx[i]) + "_inv"] = inv[i];
    }
    return p;
}
GameProfile defaults_iracing() {
    GameProfile p = defaults_ac();
    p.game_id = 2; p.key = "iracing"; p.name = "iRacing"; p.verified = false;
    p.note = "PLACEHOLDER, not verified: the AC cue set; 360 Hz _ST rows on the 10 ms grid (100 Hz); full scales copied from AC; "
             "signs and gravity not measured (docs/IRACING.md)";
    for (int i = 0; i < 6; i++) p.plugin_params[std::string(kAx[i]) + "_inv"] = 0;
    p.plugin_params["rate_mode"] = 1;   // 360 Hz _ST on the 10 ms grid: the board takes 100 Hz, not iRacing's 60
    p.plugin_params["grav_mode"] = 1;   // build 46b: the plugin's own default since build 44 (full removal); 43-46 shipped 0 (Heave -1 g)
    p.plugin_params["lost_ms"] = 3000;
    return p;
}
GameProfile defaults_generic(uint16_t game, const std::string& key, const std::string& name) {
    GameProfile p = defaults_ac();
    p.plugin_params.clear();
    p.game_id = game; p.key = key; p.name = name; p.verified = false; p.note = "no shipped profile: the AC cue set, the plugin's own parameter defaults";
    return p;
}
GameProfile defaults_for(uint16_t game, const std::string& key, const std::string& name) {
    // The legacy app (app.cpp) only: the engine takes a game's default from its package (game_catalog.h).
    if (game == 1) return defaults_ac();
    if (game == 2) return defaults_iracing();
    return defaults_generic(game, key, name);
}

static float param(const GameProfile& p, const char* n, float d) { auto it = p.plugin_params.find(n); return it == p.plugin_params.end() ? d : it->second; }
void tilt_fs(const GameProfile& p, int32_t& fwd, int32_t& back, int32_t& side) {
    auto clamp = [](long v) { return int32_t(v < 100 ? 100 : v > 5000 ? 5000 : v); };
    fwd = clamp(std::lround(double(param(p, "surge_max", 1.0f)) * 1000.0));
    back = clamp(std::lround(-double(param(p, "surge_min", -1.5f)) * 1000.0));
    side = clamp(std::lround(std::max(std::fabs(double(param(p, "sway_min", -1.5f))), double(param(p, "sway_max", 1.5f))) * 1000.0));
}
r14::CueWash wash_in_force(const GameProfile& p) { return p.wash_custom ? p.wash : r14::cuewash::of_preset(p.preset); }

// The tilt line's ten canon values (R14Profile.h t=): level 0 off (all 0).
static void tilt_vals(const GameProfile& p, int32_t t[10]) {
    for (int i = 0; i < 10; i++) t[i] = 0;
    if (p.tilt_level <= 0 || p.tilt_levels < 1) return;
    auto k_at = [&](int32_t k) { const long long n = (long long)k * p.tilt_level, d = p.tilt_levels; return int32_t(n >= 0 ? (2 * n + d) / (2 * d) : -((-2 * n + d) / (2 * d))); };
    int32_t f, b, s; tilt_fs(p, f, b, s);
    const int32_t v[10] = {1, k_at(p.tilt_k_surge), k_at(p.tilt_k_sway), p.tilt_lp_mhz, p.tilt_rate_mdps, p.tilt_max_mdeg, p.tilt_hp_mhz, f, b, s};
    for (int i = 0; i < 10; i++) t[i] = v[i];
}
r14::profile::Canon canon(const GameProfile& p) {
    r14::profile::Canon c;
    c.preset = p.preset; c.gain_milli = p.gain_milli; c.lim_mpct = p.lim_mpct; c.in_lp_mhz = p.in_lp_mhz; c.hz = p.hz;
    for (int i = 0; i < 6; i++) { c.ax_gain_milli[i] = p.cueax_gain[i]; c.ax_lp_mhz[i] = p.cueax_lp[i]; }
    tilt_vals(p, c.tilt);
    for (int i = 0; i < 15; i++) c.tune[i] = p.tune[i];
    const r14::CueWash w = wash_in_force(p);
    for (int i = 0; i < 6; i++) { c.wash[i] = w.hp_mhz[i]; c.wash[6 + i] = w.lp_mhz[i]; c.wash[12 + i] = w.gain_milli[i]; c.wash[18 + i] = w.hp_q_milli[i]; c.wash[24 + i] = w.lp_q_milli[i]; }
    for (int i = 0; i < 5; i++) c.wash_tilt[i] = w.tilt[i];
    // Build 44: the cue mode (per frame: both 0, the format 1 text and the build 43 digest exactly).
    c.mode[0] = p.cue_mode == CUE_FIXED_TICK ? (p.playout ? 2 : 1) : 0; c.mode[1] = c.mode[0] ? p.tick_hz : 0;   // build 46: 2 = PLAY (play out every sample)
    return c;
}
std::string mode_line(const GameProfile& p) { return p.cue_mode == CUE_FIXED_TICK ? std::string(p.playout ? "COM:CUEMODE PLAY " : "COM:CUEMODE TICK ") + std::to_string(p.tick_hz) : std::string("COM:CUEMODE FRAME"); }   // build 46: PLAY
uint32_t digest(const GameProfile& p) { return r14::profile::digest(p.game_id, canon(p)); }
std::string canon_text(const GameProfile& p) { char t[r14::profile::kTextMax + 64]; const int n = r14::profile::text(p.game_id, canon(p), t, sizeof(t)); return n < 0 ? std::string() : std::string(t, size_t(n)); }

std::vector<std::string> lines(const GameProfile& p) {
    std::vector<std::string> v;
    char b[320];
    v.push_back(std::string("MCA:preset:") + preset_name(p.preset));
    snprintf(b, sizeof(b), "COM:CUE %ld %ld %ld %ld", (long)p.gain_milli, (long)p.lim_mpct, (long)p.in_lp_mhz, (long)p.hz); v.push_back(b);
    std::string u = "COM:TUNE"; for (int i = 0; i < 15; i++) u += " " + std::to_string(p.tune[i]); v.push_back(u);
    int32_t t[10]; tilt_vals(p, t);
    if (!t[0]) v.push_back("COM:TILT OFF");
    else { std::string l = "COM:TILT"; for (int i = 1; i < 10; i++) l += " " + std::to_string(t[i]); v.push_back(l); }
    v.push_back("COM:CUEAX RESET");
    for (int i = 0; i < 6; i++) if (p.cueax_gain[i] != 1000 || p.cueax_lp[i] != -1) { snprintf(b, sizeof(b), "COM:CUEAX %s %ld %ld", kAx[i], (long)p.cueax_gain[i], (long)p.cueax_lp[i]); v.push_back(b); }
    if (p.wash_custom) {
        // MCA:preset above dropped any override on the board: every axis and the tilt terms are sent (the board's first line
        // starts from the preset's table, the rest overwrite it whole).
        const r14::CueWash& w = p.wash;
        for (int i = 0; i < 6; i++) { snprintf(b, sizeof(b), "COM:CUEWASH %s %ld %ld %ld %ld %ld", kAx[i], (long)w.hp_mhz[i], (long)w.lp_mhz[i], (long)w.gain_milli[i], (long)w.hp_q_milli[i], (long)w.lp_q_milli[i]); v.push_back(b); }
        snprintf(b, sizeof(b), "COM:CUEWASH TILT %ld %ld %ld %ld %ld", (long)w.tilt[0], (long)w.tilt[1], (long)w.tilt[2], (long)w.tilt[3], (long)w.tilt[4]); v.push_back(b);
    }
    return v;
}

// READ-FROM-CODE t43 R14Commission.cpp (COM:CUE, COM:TUNE, COM:TILT handlers): the integers of the lines -> the floats the
// board holds. Then R14ProfileBoard.h canon_of reads them back as the board does for COM:PROFILE?.
static r14::CueTune board_cue(const GameProfile& p) {
    r14::CueTune t; t.preset = p.preset;
    t.gain = float(p.gain_milli) / 1000.0f; t.lim_pct = p.lim_mpct >= 100000 ? 100.0f : float(p.lim_mpct) / 1000.0f; t.in_lp_hz = float(p.in_lp_mhz) / 1000.0f; t.hz = p.hz;
    for (int i = 0; i < 6; i++) { t.ax.gain_milli[i] = p.cueax_gain[i]; t.ax.lp_mhz[i] = p.cueax_lp[i]; }
    int32_t k[10]; tilt_vals(p, k);
    if (k[0]) {
        const int32_t* v = k + 1; r14::TiltTune& a = t.tilt; a.on = true;
        a.k_surge = float(v[0]) / 1000.0f; a.k_sway = float(v[1]) / 1000.0f; a.lp_hz = float(v[2]) / 1000.0f; a.rate_dps = float(v[3]) / 1000.0f;
        a.max_deg = float(v[4]) / 1000.0f; a.hp_hz = float(v[5]) / 1000.0f; a.fs_fwd_g = float(v[6]) / 1000.0f; a.fs_back_g = float(v[7]) / 1000.0f; a.fs_side_g = float(v[8]) / 1000.0f;
        if (v[0] == 1000) a.k_surge = 1.0f;
        if (v[0] == -1000) a.k_surge = -1.0f;
        if (v[1] == 1000) a.k_sway = 1.0f;
        if (v[1] == -1000) a.k_sway = -1.0f;
        if (v[2] == 5000) a.lp_hz = 5.0f;
        if (v[3] == 30000) a.rate_dps = 30.0f;
        if (v[4] == 15000) a.max_deg = 15.0f;
        if (v[5] == 1000) a.hp_hz = 1.0f;
    }
    if (p.wash_custom) t.wo = p.wash;
    t.mode = p.cue_mode == CUE_FIXED_TICK ? (p.playout ? r14::CueTune::kModePlay : r14::CueTune::kModeTick) : r14::CueTune::kModeFrame;   // build 44: COM:CUEMODE; 46: PLAY
    if (t.ticked()) t.tick_hz = p.tick_hz;
    return t;
}
// UI2 round 3: the same CueTune for the rig software's preview of "what the rig does after your settings" (engine plot topic).
r14::CueTune cue_tune(const GameProfile& p) { return board_cue(p); }
static r14::PoseTune board_tune(const GameProfile& p) {
    const int32_t* v = p.tune; r14::PoseTune t;
    t.in_ms = v[10]; t.out_ms = v[11]; t.gap_ms = v[12]; t.jump_lin = float(v[13]) / 1000.0f; t.jump_ang = float(v[14]) / 1000000.0f;
    t.rate = v[0]; t.window = v[1]; t.lp_hz = float(v[2]) * 1e-3f; t.lp_q = float(v[3]) * 1e-3f;
    t.interp = v[4] != 0; t.div = uint32_t(v[5]); t.slew_lin = float(v[6]) * 1e-3f; t.slew_ang = float(v[7]) * 1e-6f;
    t.lead = float(v[8]) * 1e-6f; t.lead_tau = float(v[9]) * 1e-6f;
    if (v[2] == 200000) t.lp_hz = 200.0f;
    if (v[3] == 2000) t.lp_q = 2.0f;
    if (v[8] == 100000) t.lead = 0.1f;
    if (v[9] == 50000) t.lead_tau = 0.05f;
    if (v[13] == 50000) t.jump_lin = 50.0f;
    if (v[14] == 500000) t.jump_ang = 0.5f;
    return t;
}

const char* refusal(const GameProfile& p, std::string* detail) {
    auto no = [&](const char* why, const std::string& d) { if (detail) *detail = d; return why; };
    if (!r14::profile::game_ok(p.game_id)) return no("PROFILE_GAME_ID", "game id 1..65535");
    if (p.key.empty()) return no("PROFILE_GAME_ID", "no key");
    if (p.preset < 0 || p.preset > 4) return no("PROFILE_PRESET", "preset 0..4");
    if (p.gain_milli < 0 || p.gain_milli > 2000 || !(p.lim_mpct == 0 || (p.lim_mpct >= 10000 && p.lim_mpct <= 100000)) || p.in_lp_mhz < 0 || p.in_lp_mhz > 80000 ||
        !(p.hz == 50 || p.hz == 100 || p.hz == 125 || p.hz == 200) || p.in_lp_mhz > 400 * p.hz)
        return no("PROFILE_CUE", "COM:CUE gain 0..2000, lim 0 or 10000..100000, lp 0..80000 and <= 400 x hz, hz 50/100/125/200");
    for (int i = 0; i < 15; i++) if (p.tune[i] < 0) return no("PROFILE_TUNE", "COM:TUNE field " + std::to_string(i) + " negative");
    if (p.tune[4] > 1) return no("PROFILE_TUNE", "interp 0|1");
    if (p.tilt_level < 0 || p.tilt_levels < 1 || p.tilt_level > p.tilt_levels) return no("PROFILE_TILT", "level 0..levels");
    for (int i = 0; i < 6; i++) if (!r14::CueAxes::gain_ok(p.cueax_gain[i]) || !r14::CueAxes::lp_ok(p.cueax_lp[i])) return no("PROFILE_CUEAX", std::string("COM:CUEAX ") + kAx[i]);
    if (p.wash_custom != p.wash.set) return no("PROFILE_WASH", "wash.set must equal wash_custom");
    if (p.wash_custom && !p.wash.valid(p.hz)) return no("PROFILE_WASH", "COM:CUEWASH bounds (R14CueWash.h) at hz " + std::to_string(p.hz));
    if (p.cue_mode != CUE_PER_FRAME && p.cue_mode != CUE_FIXED_TICK) return no("PROFILE_CUE_MODE", "cue mode 0 (per frame) or 1 (fixed tick)");
    if (p.cue_mode == CUE_FIXED_TICK && !r14::CueTune::tick_ok(p.tick_hz)) return no("PROFILE_CUE_MODE", "tick rate 250 or 500");
    if (p.playout && p.cue_mode != CUE_FIXED_TICK) return no("PROFILE_CUE_MODE", "play out every sub-sample needs the fixed tick");   // build 46
    if (p.send_cap < 50 || p.send_cap > 1000) return no("PROFILE_CUE_MODE", "send cap 50..1000 frames a second");
    const r14::CueTune ct = board_cue(p);
    if (!ct.valid()) return no("PROFILE_CUE", "the board's CueTune::valid refuses the set (tilt / corners at this rate)");
    const r14::PoseTune pt = board_tune(p);
    if (!pt.valid()) return no("PROFILE_TUNE", "the board's PoseTune::valid refuses COM:TUNE");
    // The board must hold exactly these values: its readback (canon_of) of its own parse arithmetic equals the canon.
    const r14::profile::Canon want = canon(p), held = r14::profile::canon_of(ct, pt);
    if (!(want == held)) {
        std::string d;
        for (int i = 0; i < r14::profile::kFields; i++) {
            r14::profile::Canon a = want, b = held;
            if (*r14::profile::field_ptr(a, i) != *r14::profile::field_ptr(b, i)) d += " field " + std::to_string(i) + ": " + std::to_string(*r14::profile::field_ptr(a, i)) + " held as " + std::to_string(*r14::profile::field_ptr(b, i));
        }
        return no("PROFILE_NOT_EXACT", "the board would not hold these values exactly:" + d);
    }
    return nullptr;
}

// ── JSON ──
static cJSON* arr(const int32_t* v, int n) { cJSON* a = cJSON_CreateArray(); for (int i = 0; i < n; i++) cJSON_AddItemToArray(a, cJSON_CreateNumber(v[i])); return a; }
static bool get_arr(cJSON* o, const char* k, int32_t* v, int n) {
    cJSON* a = cJSON_GetObjectItemCaseSensitive(o, k);
    if (!cJSON_IsArray(a) || cJSON_GetArraySize(a) != n) return false;
    for (int i = 0; i < n; i++) { cJSON* x = cJSON_GetArrayItem(a, i); if (!cJSON_IsNumber(x)) return false; v[i] = int32_t(std::lround(x->valuedouble)); }
    return true;
}
std::string to_json(const GameProfile& p) {
    cJSON* r = cJSON_CreateObject();
    cJSON_AddStringToObject(r, "format", kFormatName);
    cJSON_AddNumberToObject(r, "version", kFileVersion);
    cJSON_AddNumberToObject(r, "game_id", p.game_id);
    cJSON_AddStringToObject(r, "key", p.key.c_str());
    cJSON_AddStringToObject(r, "name", p.name.c_str());
    cJSON_AddBoolToObject(r, "verified", p.verified);
    cJSON_AddStringToObject(r, "note", p.note.c_str());
    cJSON* pp = cJSON_CreateObject(); for (const auto& kv : p.plugin_params) cJSON_AddNumberToObject(pp, kv.first.c_str(), kv.second);
    cJSON_AddItemToObject(r, "plugin_params", pp);
    cJSON* cue = cJSON_CreateObject();
    cJSON_AddStringToObject(cue, "preset", preset_name(p.preset));
    cJSON_AddNumberToObject(cue, "gain_milli", p.gain_milli); cJSON_AddNumberToObject(cue, "lim_mpct", p.lim_mpct);
    cJSON_AddNumberToObject(cue, "in_lp_mhz", p.in_lp_mhz); cJSON_AddNumberToObject(cue, "hz", p.hz);
    cJSON_AddItemToObject(cue, "tune", arr(p.tune, 15));
    cJSON* t = cJSON_CreateObject();
    cJSON_AddNumberToObject(t, "level", p.tilt_level); cJSON_AddNumberToObject(t, "levels", p.tilt_levels);
    cJSON_AddNumberToObject(t, "k_surge_milli", p.tilt_k_surge); cJSON_AddNumberToObject(t, "k_sway_milli", p.tilt_k_sway);
    cJSON_AddNumberToObject(t, "lp_mhz", p.tilt_lp_mhz); cJSON_AddNumberToObject(t, "rate_mdps", p.tilt_rate_mdps);
    cJSON_AddNumberToObject(t, "max_mdeg", p.tilt_max_mdeg); cJSON_AddNumberToObject(t, "hp_mhz", p.tilt_hp_mhz);
    cJSON_AddItemToObject(cue, "tilt", t);
    cJSON* ax = cJSON_CreateObject(); cJSON_AddItemToObject(ax, "gain_milli", arr(p.cueax_gain, 6)); cJSON_AddItemToObject(ax, "lp_mhz", arr(p.cueax_lp, 6));
    cJSON_AddItemToObject(cue, "cueax", ax);
    cJSON* w = cJSON_CreateObject();
    cJSON_AddBoolToObject(w, "custom", p.wash_custom);
    const r14::CueWash wf = wash_in_force(p);   // written in full either way (custom false: the preset's table, for reading)
    cJSON_AddItemToObject(w, "hp_mhz", arr(wf.hp_mhz, 6)); cJSON_AddItemToObject(w, "lp_mhz", arr(wf.lp_mhz, 6));
    cJSON_AddItemToObject(w, "gain_milli", arr(wf.gain_milli, 6)); cJSON_AddItemToObject(w, "hp_q_milli", arr(wf.hp_q_milli, 6));
    cJSON_AddItemToObject(w, "lp_q_milli", arr(wf.lp_q_milli, 6)); cJSON_AddItemToObject(w, "tilt", arr(wf.tilt, 5));
    cJSON_AddItemToObject(cue, "washout", w);
    // Build 44 (version 2): the cue mode.
    cJSON* m = cJSON_CreateObject();
    cJSON_AddStringToObject(m, "mode", p.cue_mode == CUE_FIXED_TICK ? "fixed_tick" : "per_frame");
    cJSON_AddNumberToObject(m, "tick_hz", p.tick_hz); cJSON_AddNumberToObject(m, "send_cap", p.send_cap);
    cJSON_AddBoolToObject(m, "playout", p.playout);   // build 46 (optional on load: absent = false)
    cJSON_AddItemToObject(cue, "cue_mode", m);
    cJSON_AddItemToObject(r, "cue", cue);
    char d[9]; r14::profile::hex8(digest(p), d);
    cJSON_AddStringToObject(r, "digest", d);   // informative only: recomputed at load, never trusted
    char* s = cJSON_Print(r); std::string out = s ? s : ""; cJSON_free(s); cJSON_Delete(r);
    return out;
}
bool from_json(const std::string& text, GameProfile& out, std::string& err, bool* channels_repaired) {
    if (channels_repaired) *channels_repaired = false;
    cJSON* r = cJSON_Parse(text.c_str());
    if (!r) { err = "not JSON"; return false; }
    GameProfile p;
    auto fail = [&](const std::string& e) { err = e; cJSON_Delete(r); return false; };
    cJSON* f = cJSON_GetObjectItemCaseSensitive(r, "format");
    if (!cJSON_IsString(f) || std::string(f->valuestring) != kFormatName) return fail("format is not stewart-game-profile");
    cJSON* v = cJSON_GetObjectItemCaseSensitive(r, "version");
    if (!cJSON_IsNumber(v) || v->valueint < kFileVersionMin || v->valueint > kFileVersion) return fail("version is not 1 or 2");
    const int version = v->valueint;   // build 44: 1 = per frame (migrated on the next save), 2 = with cue_mode
    cJSON* g = cJSON_GetObjectItemCaseSensitive(r, "game_id");
    if (!cJSON_IsNumber(g) || g->valueint < 1 || g->valueint > 65535) return fail("game_id 1..65535");
    p.game_id = uint16_t(g->valueint);
    if (cJSON* k = cJSON_GetObjectItemCaseSensitive(r, "key"); cJSON_IsString(k)) p.key = k->valuestring; else return fail("key");
    if (cJSON* k = cJSON_GetObjectItemCaseSensitive(r, "name"); cJSON_IsString(k)) p.name = k->valuestring;
    if (cJSON* k = cJSON_GetObjectItemCaseSensitive(r, "note"); cJSON_IsString(k)) p.note = k->valuestring;
    p.verified = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "verified"));
    if (cJSON* pp = cJSON_GetObjectItemCaseSensitive(r, "plugin_params"); cJSON_IsObject(pp)) {
        for (cJSON* it = pp->child; it; it = it->next) if (cJSON_IsNumber(it)) p.plugin_params[it->string] = float(it->valuedouble);
        if (migrate_channels(p) && channels_repaired) *channels_repaired = true;   // build 46b
    }
    cJSON* cue = cJSON_GetObjectItemCaseSensitive(r, "cue");
    if (!cJSON_IsObject(cue)) return fail("cue");
    if (cJSON* k = cJSON_GetObjectItemCaseSensitive(cue, "preset"); cJSON_IsString(k)) p.preset = preset_index(k->valuestring); else return fail("cue.preset");
    auto num = [&](cJSON* o, const char* k, int32_t& dst) { cJSON* x = cJSON_GetObjectItemCaseSensitive(o, k); if (!cJSON_IsNumber(x)) return false; dst = int32_t(std::lround(x->valuedouble)); return true; };
    if (!num(cue, "gain_milli", p.gain_milli) || !num(cue, "lim_mpct", p.lim_mpct) || !num(cue, "in_lp_mhz", p.in_lp_mhz) || !num(cue, "hz", p.hz)) return fail("cue fields");
    if (!get_arr(cue, "tune", p.tune, 15)) return fail("cue.tune (15)");
    cJSON* t = cJSON_GetObjectItemCaseSensitive(cue, "tilt");
    int32_t lv = 0, lvs = 4;
    if (!cJSON_IsObject(t) || !num(t, "level", lv) || !num(t, "levels", lvs) || !num(t, "k_surge_milli", p.tilt_k_surge) || !num(t, "k_sway_milli", p.tilt_k_sway) ||
        !num(t, "lp_mhz", p.tilt_lp_mhz) || !num(t, "rate_mdps", p.tilt_rate_mdps) || !num(t, "max_mdeg", p.tilt_max_mdeg) || !num(t, "hp_mhz", p.tilt_hp_mhz)) return fail("cue.tilt");
    p.tilt_level = lv; p.tilt_levels = lvs;
    cJSON* ax = cJSON_GetObjectItemCaseSensitive(cue, "cueax");
    if (!cJSON_IsObject(ax) || !get_arr(ax, "gain_milli", p.cueax_gain, 6) || !get_arr(ax, "lp_mhz", p.cueax_lp, 6)) return fail("cue.cueax");
    cJSON* w = cJSON_GetObjectItemCaseSensitive(cue, "washout");
    if (!cJSON_IsObject(w)) return fail("cue.washout");
    p.wash_custom = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(w, "custom"));
    if (p.wash_custom) {
        r14::CueWash x; x.set = true;
        if (!get_arr(w, "hp_mhz", x.hp_mhz, 6) || !get_arr(w, "lp_mhz", x.lp_mhz, 6) || !get_arr(w, "gain_milli", x.gain_milli, 6) ||
            !get_arr(w, "hp_q_milli", x.hp_q_milli, 6) || !get_arr(w, "lp_q_milli", x.lp_q_milli, 6) || !get_arr(w, "tilt", x.tilt, 5)) return fail("cue.washout values");
        p.wash = x;
    }
    if (version >= 2) {
        cJSON* m = cJSON_GetObjectItemCaseSensitive(cue, "cue_mode");
        if (!cJSON_IsObject(m)) return fail("cue.cue_mode (version 2)");
        cJSON* mm = cJSON_GetObjectItemCaseSensitive(m, "mode");
        if (!cJSON_IsString(mm)) return fail("cue.cue_mode.mode");
        const std::string ms = mm->valuestring;
        if (ms == "per_frame") p.cue_mode = CUE_PER_FRAME; else if (ms == "fixed_tick") p.cue_mode = CUE_FIXED_TICK; else return fail("cue.cue_mode.mode per_frame|fixed_tick");
        int32_t th = 500, sc = 500;
        if (!num(m, "tick_hz", th) || !num(m, "send_cap", sc)) return fail("cue.cue_mode.tick_hz / send_cap");
        p.tick_hz = th; p.send_cap = sc;
        { cJSON* po = cJSON_GetObjectItemCaseSensitive(m, "playout"); if (po && !cJSON_IsBool(po)) return fail("cue.cue_mode.playout (bool)"); p.playout = po && cJSON_IsTrue(po); }   // build 46
    } else { p.cue_mode = CUE_PER_FRAME; p.tick_hz = 500; p.send_cap = 500; }   // version 1: build 43's per-frame cue
    p.version = version;   // the file's own version (ProfileStore migrates a version 1 file at load; to_json writes kFileVersion)
    cJSON_Delete(r);
    std::string why;
    if (const char* no = refusal(p, &why)) { err = std::string(no) + ": " + why; return false; }
    out = p;
    return true;
}

// ── Store ──
void ProfileStore::setDir(const std::string& dir) {
    std::lock_guard<std::mutex> g(m_lock);
    m_dir = dir;
    std::error_code ec; fs::create_directories(dir, ec);
    std::vector<fs::directory_entry> files;   // build 44: listed first (a migration writes into the directory)
    for (auto& e : fs::directory_iterator(dir, ec)) files.push_back(e);
    for (auto& e : files) {
        if (!e.is_regular_file() || e.path().extension() != ".json") continue;
        std::ifstream f(e.path(), std::ios::binary); std::stringstream ss; ss << f.rdbuf(); f.close();   // build 44: closed before a migration rewrites it
        GameProfile p; std::string err; bool repaired = false;
        if (from_json(ss.str(), p, err, &repaired)) {
            const int was = p.version;
            if (repaired) {
                // Build 46b: the builds 43-46 channel bug repaired at load: the old file kept as <key>.json.ch46 beside it, the
                // repaired profile written at once (below, or here when no version migration follows).
                std::error_code ec3; fs::copy_file(e.path(), fs::path(e.path().string() + ".ch46"), fs::copy_options::skip_existing, ec3);
                ++m_repaired;
                // An unmodified builds 43-46 iRacing profile also carried grav_mode 0 (Heave -1 g), against the intended full
                // removal (the plugin's default since build 44): set to 1 with the channels (only on this repair path).
                if (p.game_id == 2) { auto g2 = p.plugin_params.find("grav_mode"); if (g2 != p.plugin_params.end() && g2->second == 0.0f) { g2->second = 1.0f; fprintf(stderr, "[profiles] %s: grav_mode 0 -> 1 (full removal)\n", e.path().string().c_str()); } }
            }
            p.version = kFileVersion; m_p[p.game_id] = p; m_rev[p.game_id]++;
            if (was < kFileVersion) {
                // Build 44 migration: version 1 (build 43) -> version 2 (per frame, the same digest). The old file is kept as
                // <key>.json.v1 beside it; the new one is written at once.
                std::error_code ec2; fs::copy_file(e.path(), fs::path(e.path().string() + ".v1"), fs::copy_options::skip_existing, ec2);
                std::string serr; if (!saveLocked(p.game_id, serr)) fprintf(stderr, "[profiles] migrate %s: %s\n", e.path().string().c_str(), serr.c_str());
                else fprintf(stderr, "[profiles] %s migrated from version %d to %d (per frame, digest unchanged)\n", e.path().string().c_str(), was, kFileVersion);
            } else if (repaired) {
                std::string serr; if (!saveLocked(p.game_id, serr)) fprintf(stderr, "[profiles] repair %s: %s\n", e.path().string().c_str(), serr.c_str());
            }
            if (repaired) fprintf(stderr, "[profiles] %s REPAIRED: surge_ch..yaw_ch were 0,1,2,3,4,5 (the builds 43-46 axis-index bug), now %g,%g,%g,%g,%g,%g; saved (old file: .ch46)\n",
                                  e.path().string().c_str(), p.plugin_params["surge_ch"], p.plugin_params["sway_ch"], p.plugin_params["heave_ch"], p.plugin_params["roll_ch"],
                                  p.plugin_params["pitch_ch"], p.plugin_params["yaw_ch"]);
        }
        else fprintf(stderr, "[profiles] %s ignored: %s\n", e.path().string().c_str(), err.c_str());
    }
}
std::string ProfileStore::dir() const { std::lock_guard<std::mutex> g(m_lock); return m_dir; }
bool ProfileStore::get(uint16_t game, GameProfile& out) const { std::lock_guard<std::mutex> g(m_lock); auto it = m_p.find(game); if (it == m_p.end()) return false; out = it->second; return true; }
bool ProfileStore::getByKey(const std::string& key, GameProfile& out) const {
    std::lock_guard<std::mutex> g(m_lock);
    for (const auto& kv : m_p) if (kv.second.key == key) { out = kv.second; return true; }
    return false;
}
GameProfile ProfileStore::ensure(uint16_t game, const std::string& key, const std::string& name) {
    std::lock_guard<std::mutex> g(m_lock);
    auto it = m_p.find(game);
    if (it != m_p.end()) return it->second;
    GameProfile p;
    if (!(m_defaults && m_defaults(game, key, name, p))) p = defaults_for(game, key, name);
    m_p[game] = p; m_rev[game]++;
    return p;
}
bool ProfileStore::put(const GameProfile& p, std::string& err) {
    std::string why;
    if (const char* no = refusal(p, &why)) { err = std::string(no) + ": " + why; return false; }
    std::lock_guard<std::mutex> g(m_lock);
    m_p[p.game_id] = p; m_rev[p.game_id]++;
    return true;
}
bool ProfileStore::saveLocked(uint16_t game, std::string& err) {
    auto it = m_p.find(game);
    if (it == m_p.end()) { err = "no profile for game " + std::to_string(game); return false; }
    if (m_dir.empty()) { err = "no profile directory"; return false; }
    const std::string path = (fs::path(m_dir) / (it->second.key + ".json")).string(), tmp = path + ".tmp";
    { std::ofstream f(tmp, std::ios::binary | std::ios::trunc); if (!f) { err = "cannot write " + tmp; return false; } f << to_json(it->second); if (!f) { err = "write failed " + tmp; return false; } }
    std::error_code ec; fs::rename(tmp, path, ec);
    if (ec) { err = "rename failed " + path + ": " + ec.message(); return false; }
    return true;
}
bool ProfileStore::save(uint16_t game, std::string& err) { std::lock_guard<std::mutex> g(m_lock); return saveLocked(game, err); }
bool ProfileStore::saveAll(std::string& err) { std::lock_guard<std::mutex> g(m_lock); for (const auto& kv : m_p) if (!saveLocked(kv.first, err)) return false; return true; }
std::vector<GameProfile> ProfileStore::list() const { std::lock_guard<std::mutex> g(m_lock); std::vector<GameProfile> v; for (const auto& kv : m_p) v.push_back(kv.second); return v; }
uint64_t ProfileStore::rev(uint16_t game) const { std::lock_guard<std::mutex> g(m_lock); auto it = m_rev.find(game); return it == m_rev.end() ? 0 : it->second; }
void ProfileStore::setParam(uint16_t game, const std::string& name, float value) {
    std::lock_guard<std::mutex> g(m_lock);
    auto it = m_p.find(game);
    if (it == m_p.end()) return;
    auto pv = it->second.plugin_params.find(name);
    if (pv != it->second.plugin_params.end() && pv->second == value) return;
    it->second.plugin_params[name] = value; m_rev[game]++;
    std::string err; if (!saveLocked(game, err)) fprintf(stderr, "[profiles] save: %s\n", err.c_str());
}

}  // namespace gp
