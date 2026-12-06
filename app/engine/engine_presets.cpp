// Motion presets: the files and the bounds (engine_presets.h). The verbs live in engine_rig.cpp (motion_presets, motion_preset_apply,
// motion_preset_clear), next to the profile and run-window code they share.
#include "engine_presets.h"
#include "engine_paths.h"
#include "engine_settings.h"
#include "cJSON.h"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace eng {

namespace {
std::string read_all(const std::string& path, bool& ok) {
    std::ifstream f(std::filesystem::path(widen(path)), std::ios::binary);
    ok = bool(f); if (!ok) return std::string();
    std::stringstream ss; ss << f.rdbuf(); std::string t = ss.str();
    if (t.size() >= 3 && (unsigned char)t[0] == 0xEF && (unsigned char)t[1] == 0xBB && (unsigned char)t[2] == 0xBF) t.erase(0, 3);   // a BOM (Notepad)
    return t;
}
bool whole(const cJSON* v) { return cJSON_IsNumber(v) && v->valuedouble == std::floor(v->valuedouble) && std::fabs(v->valuedouble) < 2e9; }
bool name_ok(const std::string& n) {
    if (n.empty() || n.size() > 32) return false;
    for (char c : n) if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_')) return false;
    return true;
}
std::string fmt(const char* f, double a, double b = 0) { char x[200]; snprintf(x, sizeof(x), f, a, b); return x; }
}  // namespace

const char* preset_check(MotionPreset& p, const LaneBounds& b, std::string& why) {
    if (!name_ok(p.name)) { why = "the name must be 1 to 32 characters a-z, 0-9, - or _"; return "NAME"; }
    if (!b.ok) { why = "the session recipe (its lane rules) could not be read, so no preset can be checked"; return "NO_RECIPE"; }
    r14wire::LiveBounds lb = b.live; lb.limit = 1; lb.vmax = p.vmax; lb.w20 = p.w20; lb.w100 = p.w100;
    if (const char* w = r14wire::live_refusal(lb, r14wire::kStaticLimitMax, r14wire::kStaticLimitMax, b.livecfg)) {
        why = std::string("the lane speed rules are outside what the rig controller takes (") + w + "): vmax 2000..500000 pulses/s in whole steps of 2000, w20 1.." +
              std::to_string(b.livecfg.cap_w20()) + ", w100 0.." + std::to_string(b.livecfg.cap_w100());
        return "LANE";
    }
    if (p.vmax > b.live.vmax || p.w20 > b.live.w20 || p.w100 > b.live.w100) {
        why = "the lane speed rules may not exceed the session recipe's (vmax " + std::to_string(b.live.vmax) + ", w20 " + std::to_string(b.live.w20) + ", w100 " + std::to_string(b.live.w100) + ")";
        return "LANE_OVER_RECIPE";
    }
    if (p.pose_lp_mhz < kPresetPoseLpMin || p.pose_lp_mhz > kPresetPoseLpMax) { why = fmt("the pose filter must be %g..%g mHz", kPresetPoseLpMin, kPresetPoseLpMax); return "POSE_LP"; }
    if (!(p.run_window_deg >= kRunWindowDegMin && p.run_window_deg <= kRunWindowDegMax)) { why = fmt("the arm travel must be %g..%g degrees", kRunWindowDegMin, kRunWindowDegMax); return "WINDOW"; }
    if (p.gain_milli < 0 || p.gain_milli > kPresetGainMax) { why = "the strength must be 0..1000 per mille (0..100 %)"; return "GAIN"; }
    std::string over;
    if (p.vmax > kLoadedVmaxMax) over += fmt("speed cap %g pulses/s over %g", p.vmax, kLoadedVmaxMax);
    if (p.pose_lp_mhz > kLoadedPoseLpMaxMhz) over += (over.empty() ? "" : ", ") + fmt("pose filter %g mHz over %g", p.pose_lp_mhz, kLoadedPoseLpMaxMhz);
    if (p.gain_milli > kLoadedGainMaxMilli) over += (over.empty() ? "" : ", ") + fmt("strength %g %% over %g %%", p.gain_milli / 10.0, kLoadedGainMaxMilli / 10.0);
    if (p.run_window_deg > kLoadedWindowMaxDeg + 1e-9) over += (over.empty() ? "" : ", ") + fmt("arm travel %g deg over %g", p.run_window_deg, kLoadedWindowMaxDeg);
    if (p.bench_only) p.bench_why = "marked for bare arms on the bench only" + (over.empty() ? std::string() : " (" + over + ")");
    else if (!over.empty()) { p.bench_only = true; p.bench_why = "outside the loaded-rig envelope (" + over + ")"; }
    return nullptr;
}

static void load_file(const std::string& file, const char* source, PresetSet& s, const LaneBounds& b, bool must_exist) {
    bool ok = false; const std::string text = read_all(file, ok);
    if (!ok) { if (must_exist) s.problems.push_back(std::string(source) + " presets: " + file + " not found"); return; }
    cJSON* r = cJSON_Parse(text.c_str());
    const cJSON* fm = r ? cJSON_GetObjectItem(r, "format") : nullptr; const cJSON* vr = r ? cJSON_GetObjectItem(r, "version") : nullptr;
    if (!r || !cJSON_IsString(fm) || std::string(fm->valuestring) != "stewart-motion-presets" || !cJSON_IsNumber(vr) || vr->valueint != 1) {
        s.problems.push_back(std::string(source) + " presets: " + file + " is not a stewart-motion-presets version 1 file");
        if (r) cJSON_Delete(r); return;
    }
    const cJSON* l = cJSON_GetObjectItem(r, "presets");
    for (const cJSON* x = cJSON_IsArray(l) ? l->child : nullptr; x; x = x->next) {
        MotionPreset p; p.source = source;
        auto str = [&](const char* k) { const cJSON* v = cJSON_GetObjectItem(x, k); return cJSON_IsString(v) ? std::string(v->valuestring) : std::string(); };
        p.name = str("name"); p.title = str("title"); p.description = str("description");
        if (p.title.empty()) p.title = p.name;
        const cJSON* bo = cJSON_GetObjectItem(x, "bench_only"); p.bench_only = cJSON_IsTrue(bo);
        const cJSON* ln = cJSON_GetObjectItem(x, "lane");
        const cJSON *vm = cJSON_GetObjectItem(ln, "vmax"), *w2 = cJSON_GetObjectItem(ln, "w20"), *w1 = cJSON_GetObjectItem(ln, "w100");
        const cJSON *lp = cJSON_GetObjectItem(x, "pose_lp_mhz"), *rw = cJSON_GetObjectItem(x, "run_window_deg"), *gm = cJSON_GetObjectItem(x, "gain_milli");
        std::string why;
        if (!cJSON_IsObject(ln) || !whole(vm) || !whole(w2) || !whole(w1) || !whole(lp) || !cJSON_IsNumber(rw) || !whole(gm) || (bo && !cJSON_IsBool(bo)))
            why = "needs lane {vmax, w20, w100}, pose_lp_mhz, gain_milli (whole numbers), run_window_deg (a number) and bench_only true/false if given";
        else {
            p.vmax = (int32_t)vm->valuedouble; p.w20 = (int32_t)w2->valuedouble; p.w100 = (int32_t)w1->valuedouble;
            p.pose_lp_mhz = (int32_t)lp->valuedouble; p.run_window_deg = std::round(rw->valuedouble * 100.0) / 100.0; p.gain_milli = (int32_t)gm->valuedouble;
            preset_check(p, b, why);
        }
        if (why.empty() && find_preset(s, p.name)) why = "the name is already used by a " + find_preset(s, p.name)->source + " preset";
        if (!why.empty()) { s.problems.push_back(std::string(source) + " preset \"" + p.name + "\" left out: " + why); continue; }
        if (const cJSON* of = cJSON_GetObjectItem(x, "offline"); cJSON_IsObject(of)) {
            auto n = [&](const char* k) { const cJSON* v = cJSON_GetObjectItem(of, k); return cJSON_IsNumber(v) ? v->valuedouble : -1.0; };
            p.peak_dps = n("peak_dps"); p.peak_g = n("peak_g"); p.travel_used_pct = n("travel_used_pct");
            const cJSON* nt = cJSON_GetObjectItem(of, "note"); if (cJSON_IsString(nt)) p.offline_note = nt->valuestring;
        }
        s.list.push_back(p);
    }
    cJSON_Delete(r);
}

PresetSet load_presets(const std::string& shipped_file, const std::string& user_file, const LaneBounds& b) {
    PresetSet s;
    load_file(shipped_file, "shipped", s, b, true);
    if (!user_file.empty()) load_file(user_file, "user", s, b, false);
    return s;
}

const MotionPreset* find_preset(const PresetSet& s, const std::string& name) {
    for (const auto& p : s.list) if (p.name == name) return &p;
    return nullptr;
}

}  // namespace eng
