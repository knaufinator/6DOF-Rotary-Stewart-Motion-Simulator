#include "engine_settings.h"
#include "engine_paths.h"
#include "cJSON.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <filesystem>

namespace eng {

static const char* kFormat = "stewart-engine-settings";

static std::string read_file(const std::string& path, bool& ok) {
    std::ifstream f(std::filesystem::path(widen(path)), std::ios::binary);
    ok = bool(f);
    if (!ok) return std::string();
    std::stringstream ss; ss << f.rdbuf(); return ss.str();
}

Settings load_settings(const std::string& path, std::string& note) {
    Settings s;
    bool ok = false;
    const std::string text = read_file(path, ok);
    if (!ok) {
        std::string err;
        if (!save_settings(path, s, err)) note = "settings: defaults (cannot write " + path + ": " + err + ")";
        else note = "settings: defaults written to " + path;
        return s;
    }
    cJSON* r = cJSON_Parse(text.c_str());
    if (!r) { note = "settings: " + path + " is not JSON; running on defaults (file left alone)"; return s; }
    const cJSON* fm = cJSON_GetObjectItem(r, "format");
    const cJSON* vr = cJSON_GetObjectItem(r, "version");
    if (!cJSON_IsString(fm) || std::string(fm->valuestring) != kFormat || !cJSON_IsNumber(vr) || vr->valueint != 1) {
        cJSON_Delete(r); note = "settings: " + path + " has another format / version; running on defaults (file left alone)"; return s;
    }
    auto num = [&](const char* k, int& v, int lo, int hi) { const cJSON* x = cJSON_GetObjectItem(r, k); if (cJSON_IsNumber(x) && x->valueint >= lo && x->valueint <= hi) v = x->valueint; };
    auto str = [&](const char* k, std::string& v) { const cJSON* x = cJSON_GetObjectItem(r, k); if (cJSON_IsString(x)) v = x->valuestring; };
    auto bol = [&](const char* k, bool& v) { const cJSON* x = cJSON_GetObjectItem(r, k); if (cJSON_IsBool(x)) v = cJSON_IsTrue(x); };
    num("control_port", s.control_port, 1024, 65535);
    str("board_mode", s.board_mode); bol("board_open_at_start", s.board_open_at_start);
    num("sim_build", s.sim_build, 1, 1000); str("sim_homing", s.sim_homing); bol("sim_profile", s.sim_profile);
    num("sim_level", s.sim_level, 41, 47); bol("board_dry", s.board_dry); str("board_use", s.board_use);
    if (const cJSON* bl = cJSON_GetObjectItem(r, "boards"); cJSON_IsArray(bl)) {
        for (const cJSON* b = bl->child; b; b = b->next) {
            Settings::BoardId id; const cJSON* x;
            if ((x = cJSON_GetObjectItem(b, "name")) && cJSON_IsString(x)) id.name = x->valuestring;
            if ((x = cJSON_GetObjectItem(b, "vid")) && cJSON_IsString(x)) id.vid = x->valuestring;
            if ((x = cJSON_GetObjectItem(b, "pid")) && cJSON_IsString(x)) id.pid = x->valuestring;
            if ((x = cJSON_GetObjectItem(b, "serial")) && cJSON_IsString(x)) id.serial = x->valuestring;
            if (!id.name.empty() && id.vid.size() == 4 && id.pid.size() == 4 && !id.serial.empty()) s.boards.push_back(id);
        }
    }
    auto dbl = [&](const char* k, double& v, double lo, double hi) { const cJSON* x = cJSON_GetObjectItem(r, k); if (cJSON_IsNumber(x) && x->valuedouble >= lo && x->valuedouble <= hi) v = x->valuedouble; };
    dbl("home_speed_dps", s.home_speed_dps, 0.1, 20.0); dbl("home_approach_dps", s.home_approach_dps, 0.05, 2.0); dbl("home_travel_deg", s.home_travel_deg, 1.0, 270.0);
    num("home_reps", s.home_reps, 1, 5); num("home_timeout_s", s.home_timeout_s, 5, 900); bol("home_far", s.home_far);
    str("ui_exe", s.ui_exe); bol("ui_launch_enabled", s.ui_launch_enabled); num("ui_control_port", s.ui_control_port, 1024, 65535);
    bol("autostart_real", s.autostart_real); str("session_file", s.session_file);
    num("tick_hz", s.tick_hz, 50, 1000);
    dbl("run_window_deg", s.run_window_deg, kRunWindowDegMin, kRunWindowDegMax);
    str("motion_preset", s.motion_preset); bol("motion_preset_bench", s.motion_preset_bench);
    str("game", s.game);
    if (const cJSON* at = cJSON_GetObjectItem(r, "axis_test"); cJSON_IsObject(at)) {   // the motion test's settings (docs/AXIS_TEST.md)
        const cJSON* x;
        if ((x = cJSON_GetObjectItem(at, "amplitude_pct")) && cJSON_IsNumber(x) && x->valueint >= kAxisTestAmplitudeMin && x->valueint <= kAxisTestAmplitudeMax) s.axis_test_amplitude_pct = x->valueint;
        if ((x = cJSON_GetObjectItem(at, "slow_dps")) && cJSON_IsNumber(x) && x->valuedouble >= kAxisTestDpsMin && x->valuedouble <= kAxisTestDpsMax) s.axis_test_slow_dps = x->valuedouble;
        if ((x = cJSON_GetObjectItem(at, "fast_dps")) && cJSON_IsNumber(x) && x->valuedouble >= kAxisTestDpsMin && x->valuedouble <= kAxisTestDpsMax) s.axis_test_fast_dps = x->valuedouble;
    }
    if (const cJSON* ln = cJSON_GetObjectItem(r, "lane"); cJSON_IsObject(ln)) {   // the preset's lane rules (checked again at every arm)
        const cJSON* v = cJSON_GetObjectItem(ln, "vmax"); const cJSON* a = cJSON_GetObjectItem(ln, "w20"); const cJSON* b = cJSON_GetObjectItem(ln, "w100");
        if (cJSON_IsNumber(v) && cJSON_IsNumber(a) && cJSON_IsNumber(b) && v->valueint >= 0 && v->valueint <= 500000 && a->valueint >= 0 && b->valueint >= 0) {
            s.lane_vmax = v->valueint; s.lane_w20 = a->valueint; s.lane_w100 = b->valueint;
        }
    }
    cJSON_Delete(r);
    if (s.board_mode != "sim" && s.board_mode != "usb") { note = "settings: board_mode must be sim or usb; sim used"; s.board_mode = "sim"; }
    if (s.sim_level != 41 && s.sim_level != 47) s.sim_level = 47;
    if (s.ui_control_port == 8770) { note = "settings: ui_control_port 8770 refused (a live app may hold it); 8776 used"; s.ui_control_port = 8776; }
    return s;
}

bool save_settings(const std::string& path, const Settings& s, std::string& err) {
    cJSON* r = cJSON_CreateObject();
    cJSON_AddStringToObject(r, "format", kFormat);
    cJSON_AddNumberToObject(r, "version", 1);
    cJSON_AddNumberToObject(r, "control_port", s.control_port);
    cJSON_AddStringToObject(r, "board_mode", s.board_mode.c_str());
    cJSON_AddBoolToObject(r, "board_open_at_start", s.board_open_at_start);
    cJSON_AddNumberToObject(r, "sim_level", s.sim_level);
    cJSON_AddBoolToObject(r, "board_dry", s.board_dry);
    cJSON_AddStringToObject(r, "board_use", s.board_use.c_str());
    cJSON* bl = cJSON_AddArrayToObject(r, "boards");
    for (const auto& b : s.boards) { cJSON* x = cJSON_CreateObject(); cJSON_AddStringToObject(x, "name", b.name.c_str()); cJSON_AddStringToObject(x, "vid", b.vid.c_str());
                                     cJSON_AddStringToObject(x, "pid", b.pid.c_str()); cJSON_AddStringToObject(x, "serial", b.serial.c_str()); cJSON_AddItemToArray(bl, x); }
    cJSON_AddNumberToObject(r, "home_speed_dps", s.home_speed_dps); cJSON_AddNumberToObject(r, "home_approach_dps", s.home_approach_dps);
    cJSON_AddNumberToObject(r, "home_travel_deg", s.home_travel_deg); cJSON_AddNumberToObject(r, "home_reps", s.home_reps);
    cJSON_AddNumberToObject(r, "home_timeout_s", s.home_timeout_s); cJSON_AddBoolToObject(r, "home_far", s.home_far);
    cJSON_AddNumberToObject(r, "sim_build", s.sim_build);
    cJSON_AddStringToObject(r, "sim_homing", s.sim_homing.c_str());
    cJSON_AddBoolToObject(r, "sim_profile", s.sim_profile);
    cJSON_AddStringToObject(r, "ui_exe", s.ui_exe.c_str());
    cJSON_AddBoolToObject(r, "ui_launch_enabled", s.ui_launch_enabled);
    cJSON_AddNumberToObject(r, "ui_control_port", s.ui_control_port);
    cJSON_AddBoolToObject(r, "autostart_real", s.autostart_real);
    cJSON_AddStringToObject(r, "session_file", s.session_file.c_str());
    cJSON_AddNumberToObject(r, "tick_hz", s.tick_hz);
    cJSON_AddNumberToObject(r, "run_window_deg", s.run_window_deg);
    cJSON_AddStringToObject(r, "motion_preset", s.motion_preset.c_str());
    cJSON_AddBoolToObject(r, "motion_preset_bench", s.motion_preset_bench);
    cJSON_AddStringToObject(r, "game", s.game.c_str());
    { cJSON* at = cJSON_AddObjectToObject(r, "axis_test"); cJSON_AddNumberToObject(at, "amplitude_pct", s.axis_test_amplitude_pct);
      cJSON_AddNumberToObject(at, "slow_dps", s.axis_test_slow_dps); cJSON_AddNumberToObject(at, "fast_dps", s.axis_test_fast_dps); }
    { cJSON* ln = cJSON_AddObjectToObject(r, "lane"); cJSON_AddNumberToObject(ln, "vmax", s.lane_vmax); cJSON_AddNumberToObject(ln, "w20", s.lane_w20); cJSON_AddNumberToObject(ln, "w100", s.lane_w100); }
    char* t = cJSON_Print(r); cJSON_Delete(r);
    if (!t) { err = "print failed"; return false; }
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(std::filesystem::path(widen(tmp)), std::ios::binary | std::ios::trunc);
        if (!f) { cJSON_free(t); err = "cannot open " + tmp; return false; }
        f << t << "\n";
    }
    cJSON_free(t);
    std::error_code ec;
    std::filesystem::rename(std::filesystem::path(widen(tmp)), std::filesystem::path(widen(path)), ec);
    if (ec) { err = ec.message(); return false; }
    return true;
}

}  // namespace eng
