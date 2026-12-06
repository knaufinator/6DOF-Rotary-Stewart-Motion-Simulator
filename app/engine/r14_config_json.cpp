#include "r14_config_json.h"
#include "cJSON.h"
#include <cstring>
#include <cstdint>

namespace eng {

namespace {
double num(cJSON* a, const char* k, double def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsNumber(v)) ? v->valuedouble : def; }
const char* strarg(cJSON* a, const char* k, const char* def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsString(v)) ? v->valuestring : def; }
bool boolarg(cJSON* a, const char* k, bool def) { cJSON* v = a ? cJSON_GetObjectItem(a, k) : nullptr; return (v && cJSON_IsBool(v)) ? cJSON_IsTrue(v) : def; }
bool cueax6(cJSON* v, int32_t out[6]) {
    if (!v) return true;
    if (!cJSON_IsArray(v) || cJSON_GetArraySize(v) != 6) return false;
    for (int i = 0; i < 6; i++) {
        cJSON* x = cJSON_GetArrayItem(v, i);
        if (!cJSON_IsNumber(x) || x->valuedouble != (double)(int32_t)x->valuedouble) return false;
        out[i] = (int32_t)x->valuedouble;
    }
    return true;
}
bool int2(cJSON* v, int32_t& a, int32_t& b) {
    if (!v) return true;
    if (!cJSON_IsArray(v) || cJSON_GetArraySize(v) != 2) return false;
    cJSON* x = cJSON_GetArrayItem(v, 0); cJSON* y = cJSON_GetArrayItem(v, 1);
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || x->valuedouble != (double)(int32_t)x->valuedouble || y->valuedouble != (double)(int32_t)y->valuedouble) return false;
    a = (int32_t)x->valuedouble; b = (int32_t)y->valuedouble; return true;
}
bool env_of(cJSON* o, r14wire::CueEnv& e, std::string& err) {
    e = r14wire::CueEnv();
    if (!o) return true;
    if (!cJSON_IsObject(o)) { err = "envelope: an object"; return false; }
    cJSON* off = cJSON_GetObjectItem(o, "off");
    const char* keys[] = {"gain", "lim", "ax_gain_max", "ax_lp_min", "ax_lp_max", "tilt_k_max"};
    bool any = false; for (const char* k : keys) any = any || cJSON_GetObjectItem(o, k) != nullptr;
    if (off && cJSON_IsTrue(off)) { if (any) { err = "envelope: off with fields"; return false; } return true; }
    if (!any) return true;
    e.set = true;
    if (!int2(cJSON_GetObjectItem(o, "gain"), e.gain_min, e.gain_max) || !int2(cJSON_GetObjectItem(o, "lim"), e.lim_min, e.lim_max)) { err = "envelope gain / lim: [lo, hi] integers"; return false; }
    if (!cueax6(cJSON_GetObjectItem(o, "ax_gain_max"), e.ax_gain_max) || !cueax6(cJSON_GetObjectItem(o, "ax_lp_min"), e.ax_lp_min) || !cueax6(cJSON_GetObjectItem(o, "ax_lp_max"), e.ax_lp_max)) {
        err = "envelope ax_gain_max / ax_lp_min / ax_lp_max: 6 integers"; return false;
    }
    if (cJSON* t = cJSON_GetObjectItem(o, "tilt_k_max")) { if (!cJSON_IsNumber(t) || t->valuedouble != (double)(int32_t)t->valuedouble) { err = "envelope tilt_k_max: integer"; return false; } e.tilt_k_max = (int32_t)t->valuedouble; }
    if (!e.valid()) { err = "envelope out of the firmware's bounds"; return false; }
    return true;
}
}  // namespace

bool r14_config_from_json(cJSON* a, R14LinkConfig& c, std::string& err) {
    c.port = strarg(a, "port", "");
    c.token = (uint32_t)num(a, "token", 0);
    c.dry = boolarg(a, "dry", false);
    c.live.limit = (int32_t)num(a, "limit", c.live.limit);
    c.live.vmax = (int32_t)num(a, "vmax", c.live.vmax);
    c.live.w20 = (int32_t)num(a, "w20", c.live.w20);
    c.live.acc = (int32_t)num(a, "acc", c.live.acc);
    c.live.w100 = (int32_t)num(a, "w100", c.live.w100);
    c.live.stale_ms = (int32_t)num(a, "stale_ms", c.live.stale_ms);
    c.live.max_s = (int32_t)num(a, "max_s", c.live.max_s);
    c.livecfg.w20 = (int32_t)num(a, "livecfg_w20", 0);
    c.livecfg.acc = (int32_t)num(a, "livecfg_acc", 0);
    c.livecfg.w100 = (int32_t)num(a, "livecfg_w100", 0);
    c.hold_after_ms = (int)num(a, "hold_after_ms", c.hold_after_ms);
    c.stop_after_ms = (int)num(a, "stop_after_ms", c.stop_after_ms);
    bool builds_ok = true;
    if (cJSON* eb = a ? cJSON_GetObjectItem(a, "expect_build") : nullptr) {
        c.expect_build.clear();
        auto take = [&](cJSON* v) {
            if (!cJSON_IsNumber(v) || v->valuedouble != (double)(int)v->valuedouble) builds_ok = false;
            else c.expect_build.push_back((int)v->valuedouble);
        };
        if (cJSON_IsArray(eb)) { cJSON* it; cJSON_ArrayForEach(it, eb) take(it); }
        else take(eb);
    }
    c.log_path = strarg(a, "log", "");
    if (cJSON* su = a ? cJSON_GetObjectItem(a, "setup") : nullptr) {
        if (cJSON_IsArray(su)) { cJSON* it; cJSON_ArrayForEach(it, su) if (cJSON_IsString(it)) c.setup.push_back(it->valuestring); }
    }
    bool arrays_ok = true;
    if (cJSON* sg = a ? cJSON_GetObjectItem(a, "sign") : nullptr) {
        if (!cJSON_IsArray(sg) || cJSON_GetArraySize(sg) != 6) arrays_ok = false;
        else for (int i = 0; i < 6; i++) c.sign[i] = (float)cJSON_GetArrayItem(sg, i)->valuedouble;
    }
    if (cJSON* gn = a ? cJSON_GetObjectItem(a, "gain") : nullptr) {
        if (!cJSON_IsArray(gn) || cJSON_GetArraySize(gn) != 6) arrays_ok = false;
        else for (int i = 0; i < 6; i++) c.gain[i] = (float)cJSON_GetArrayItem(gn, i)->valuedouble;
    }
    c.six = boolarg(a, "six", false);
    c.six_bounds.rate_cap = (int32_t)num(a, "rate_cap", c.six_bounds.rate_cap);
    c.six_bounds.window_cap = (int32_t)num(a, "window_cap", c.six_bounds.window_cap);
    c.six_bounds.tilt_k_cap = (int32_t)num(a, "tilt_k_cap", c.six_bounds.tilt_k_cap);
    c.six_bounds.tilt_max_cap = (int32_t)num(a, "tilt_max_cap", c.six_bounds.tilt_max_cap);
    c.six_bounds.tilt_rate_cap = (int32_t)num(a, "tilt_rate_cap", c.six_bounds.tilt_rate_cap);
    c.six_bounds.max_s = (int32_t)num(a, "six_max_s", c.six_bounds.max_s);
    c.expect_commit = strarg(a, "expect_commit", "");
    c.live6 = boolarg(a, "live6", false);
    if (c.live6 && !(a && cJSON_GetObjectItem(a, "expect_build"))) c.expect_build = R14LinkConfig::live6DefaultBuilds();
    if (c.six && !(a && cJSON_GetObjectItem(a, "expect_build"))) c.expect_build = {25, 26};
    c.token_auto = boolarg(a, "token_auto", false);
    c.sim_build = (int)num(a, "sim_build", 0);
    c.sim_homing = strarg(a, "sim_homing", "");
    c.sim_profile = boolarg(a, "sim_profile", false);   // engine: the simulated build-43 profile board
    c.sim_run_cap0 = boolarg(a, "sim_run_cap0", false); // APP48: the simulated board of builds 44-47 (the engine's default board)
    c.sim_fixtick = boolarg(a, "sim_fixtick", false);
    c.sim_b46 = boolarg(a, "sim_b46", false);
    c.sim_b47 = boolarg(a, "sim_b47", false);
    c.sim_b47c = boolarg(a, "sim_b47c", false);
    c.expect_gear = (int)num(a, "expect_gear", c.expect_gear);
    c.div_max = (int32_t)num(a, "div_max", c.div_max);
    c.padsel = (int)num(a, "padsel", c.padsel);
    c.padsel_alternate = boolarg(a, "padsel_alternate", false);
    c.window_cap = (int32_t)num(a, "window_cap", c.window_cap);
    c.live_win = (int32_t)num(a, "live_win", c.live_win);
    c.tilt_level = (int)num(a, "tilt_level", c.tilt_level);
    c.css = (int)num(a, "css", c.css);
    if (cJSON* gv = a ? cJSON_GetObjectItem(a, "gov") : nullptr) {   // 48-gov: the pose governor for every arm (a gov=1 board only)
        r14wire::GovSetting g; g.on = (int)num(gv, "on", 1); g.use_pm = (int)num(gv, "use", g.use_pm); g.rise = (int)num(gv, "rise", g.rise); g.tau_ms = (int)num(gv, "tau", g.tau_ms);
        g.edge_md = (int)num(gv, "edge", g.edge_md); g.vmax = (int)num(gv, "vmax", 0); g.per_us = (int)num(gv, "per", g.per_us);
        if (cJSON* gs = cJSON_GetObjectItem(gv, "groups")) { if (cJSON_IsString(gs) && strlen(gs->valuestring) == 6) for (int i = 0; i < 6; ++i) g.groups[i] = gs->valuestring[i] - '0'; else arrays_ok = false; }
        c.gov = g; c.gov_each_arm = true;
    }
    if (cJSON* sh = a ? cJSON_GetObjectItem(a, "shape") : nullptr) {   // layered motion prototype: {split_hz, detail[6], rate_max[6], lp_hz[6], gain[6]} (surge sway heave roll pitch yaw)
        tune::AxisShape s; s.split_hz = (float)num(sh, "split_hz", 0);
        struct { const char* k; float* v; } arr[] = {{"detail", s.detail}, {"rate_max", s.rate_max}, {"lp_hz", s.lp_hz}, {"gain", s.gain}};
        for (auto& e : arr) if (cJSON* x = cJSON_GetObjectItem(sh, e.k)) { if (!cJSON_IsArray(x) || cJSON_GetArraySize(x) != 6) arrays_ok = false; else for (int i = 0; i < 6; ++i) e.v[i] = (float)cJSON_GetArrayItem(x, i)->valuedouble; }
        std::string why; if (!s.valid(100, &why)) arrays_ok = false; else { c.shape = s; c.shape_each_arm = true; c.allow_app_shaping = true; }
    }
    c.tilt.k_surge = (int32_t)num(a, "tilt_k_surge", c.tilt.k_surge);
    c.tilt.k_sway = (int32_t)num(a, "tilt_k_sway", c.tilt.k_sway);
    c.tilt.lp_mhz = (int32_t)num(a, "tilt_lp_mhz", c.tilt.lp_mhz);
    c.tilt.rate_mdps = (int32_t)num(a, "tilt_rate_mdps", c.tilt.rate_mdps);
    c.tilt.max_mdeg = (int32_t)num(a, "tilt_max_mdeg", c.tilt.max_mdeg);
    c.tilt.hp_mhz = (int32_t)num(a, "tilt_hp_mhz", c.tilt.hp_mhz);
    c.tilt.levels = (int32_t)num(a, "tilt_levels", c.tilt.levels);
    if (cJSON* fs = a ? cJSON_GetObjectItem(a, "tilt_fs") : nullptr) {
        if (!cJSON_IsArray(fs) || cJSON_GetArraySize(fs) != 3) arrays_ok = false;
        else { c.tilt.fs_fwd_mg = (int32_t)cJSON_GetArrayItem(fs, 0)->valuedouble; c.tilt.fs_back_mg = (int32_t)cJSON_GetArrayItem(fs, 1)->valuedouble;
               c.tilt.fs_side_mg = (int32_t)cJSON_GetArrayItem(fs, 2)->valuedouble; }
    }
    bool cueax_ok = true;
    if (cJSON* cx = a ? cJSON_GetObjectItem(a, "cueax") : nullptr) {
        if (!cJSON_IsObject(cx)) cueax_ok = false;
        else {
            const char* m = nullptr; cJSON* mv = cJSON_GetObjectItem(cx, "mode");
            if (mv && cJSON_IsString(mv)) m = mv->valuestring;
            if (!m || !strcmp(m, "none")) c.cueax.mode = r14wire::CUEAX_NONE;
            else if (!strcmp(m, "set")) c.cueax.mode = r14wire::CUEAX_SET;
            else if (!strcmp(m, "verify")) c.cueax.mode = r14wire::CUEAX_VERIFY;
            else cueax_ok = false;
            cJSON* sv = cJSON_GetObjectItem(cx, "save");
            c.cueax.save = sv && cJSON_IsTrue(sv);
            if (!cueax6(cJSON_GetObjectItem(cx, "gain_milli"), c.cueax.want.gain_milli)) cueax_ok = false;
            if (!cueax6(cJSON_GetObjectItem(cx, "lp_mhz"), c.cueax.want.lp_mhz)) cueax_ok = false;
        }
    }
    bool cueenv_ok = true; std::string cueenv_err;
    if (cJSON* ce = a ? cJSON_GetObjectItem(a, "cueenv") : nullptr) {
        const char* m = strarg(ce, "mode", "none");
        if (!strcmp(m, "none")) c.cueenv.mode = r14wire::CUEENV_NONE;
        else if (!strcmp(m, "verify")) c.cueenv.mode = r14wire::CUEENV_VERIFY;
        else { cueenv_ok = false; cueenv_err = "cueenv mode: none or verify"; }
        if (cueenv_ok && !env_of(ce, c.cueenv.want, cueenv_err)) cueenv_ok = false;
    }
    c.metrics_hz = (int)num(a, "metrics_hz", 0);
    if (!cueenv_ok) { err = cueenv_err; return false; }
    if (!arrays_ok) { err = "sign and gain take 6 numbers"; return false; }
    if (!cueax_ok) { err = "cueax: {mode none|set|verify, save bool, gain_milli [6 integers], lp_mhz [6 integers]}"; return false; }
    if (!builds_ok) { err = "expect_build takes a build number or a list of them"; return false; }
    return true;
}

cJSON* r14_status_json(const R14LinkStatus& s) {
    cJSON* r = cJSON_CreateObject();
    const bool k = s.home6_caps && s.home_state.ok;
    if (k) cJSON_AddNumberToObject(r, "homed", s.home_state.homed); else cJSON_AddNullToObject(r, "homed");
    if (k) cJSON_AddBoolToObject(r, "needs_home", s.needs_home()); else cJSON_AddNullToObject(r, "needs_home");
    cJSON_AddStringToObject(r, "home_lost", k ? s.home_state.lost.c_str() : "");
    cJSON_AddStringToObject(r, "state", s.state.c_str());
    cJSON_AddStringToObject(r, "why", s.why.c_str());
    cJSON_AddStringToObject(r, "port", s.port.c_str());
    cJSON_AddBoolToObject(r, "open", s.open);
    cJSON_AddBoolToObject(r, "simulated", s.simulated);
    cJSON_AddBoolToObject(r, "dry", s.dry);
    cJSON_AddBoolToObject(r, "gate", s.gate);
    cJSON_AddBoolToObject(r, "live6", s.live6);
    cJSON_AddBoolToObject(r, "token_auto", s.token_auto);
    cJSON_AddNumberToObject(r, "token", s.token);
    cJSON_AddNumberToObject(r, "board_state", (double)s.board_state);
    cJSON_AddNumberToObject(r, "board_build", (double)s.board_build);
    cJSON_AddStringToObject(r, "build_line", s.build_line.c_str());
    cJSON_AddStringToObject(r, "build_why", s.build_why.c_str());
    cJSON_AddStringToObject(r, "homing_tag", s.homing_tag.c_str());
    cJSON_AddBoolToObject(r, "no_lease", s.no_lease);
    cJSON_AddNumberToObject(r, "board_keep_ms", s.keep_ms);
    cJSON_AddNumberToObject(r, "arm_id", s.arm_id);
    cJSON_AddNumberToObject(r, "runs", (double)s.runs);
    cJSON_AddNumberToObject(r, "samples_in", (double)s.samples_in);
    cJSON_AddNumberToObject(r, "samples_dropped_ring", (double)s.samples_dropped_ring);
    cJSON_AddNumberToObject(r, "decimated", (double)s.decimated);
    cJSON_AddNumberToObject(r, "dup", (double)s.dup);
    cJSON_AddNumberToObject(r, "sent", (double)s.tx_frames);
    cJSON_AddNumberToObject(r, "sent_raw", (double)s.tx_raw);
    cJSON_AddNumberToObject(r, "sent_keep", (double)s.tx_keep);
    cJSON_AddNumberToObject(r, "sent_query", (double)s.tx_query);
    cJSON_AddNumberToObject(r, "refused_to_send", (double)s.tx_refused);
    cJSON_AddNumberToObject(r, "rx_lines", (double)s.rx_lines);
    cJSON_AddNumberToObject(r, "acked", (double)s.accepts);
    cJSON_AddNumberToObject(r, "rejected", (double)s.rejects);
    cJSON_AddNumberToObject(r, "raw_rejected", (double)s.raw_rejects);
    cJSON_AddNumberToObject(r, "queue_full", (double)s.queue_full);
    cJSON_AddNumberToObject(r, "holds", (double)s.holds);
    cJSON_AddNumberToObject(r, "last_n", s.last_n);
    cJSON_AddNumberToObject(r, "last_sample_age_ms", s.last_sample_age_ms);
    cJSON_AddNumberToObject(r, "run_s", s.run_s);
    cJSON_AddNumberToObject(r, "tx_gap_max_ms", s.tx_gap_max_ms);
    cJSON_AddNumberToObject(r, "rx_gap_max_ms", s.rx_gap_max_ms);
    cJSON_AddStringToObject(r, "last_status", s.last_status.c_str());
    cJSON_AddStringToObject(r, "last_end", s.last_end.c_str());
    cJSON_AddStringToObject(r, "last_end6", s.last_end6.c_str());
    cJSON_AddStringToObject(r, "board_end", s.board_end.c_str());
    cJSON_AddStringToObject(r, "end_reason", s.end_reason.c_str());
    cJSON_AddBoolToObject(r, "board_ended", s.board_ended);
    cJSON_AddNumberToObject(r, "end_rx_s", s.end_rx_s);
    cJSON_AddNumberToObject(r, "estop_tx_s", s.estop_tx_s);
    cJSON_AddStringToObject(r, "home_line", s.home_line.c_str());
    // build 43
    cJSON_AddBoolToObject(r, "profile_caps", s.profile_caps);
    cJSON_AddStringToObject(r, "profile_state", s.profile_state.c_str());
    cJSON_AddStringToObject(r, "profile_key", s.profile_key.c_str());
    cJSON_AddStringToObject(r, "profile_name", s.profile_name.c_str());
    cJSON_AddStringToObject(r, "profile_why", s.profile_why.c_str());
    cJSON_AddNumberToObject(r, "profile_game", s.profile_game);
    cJSON_AddNumberToObject(r, "profile_run_game", s.profile_run_game);
    cJSON_AddStringToObject(r, "profile_digest_app", s.profile_digest_app.c_str());
    cJSON_AddStringToObject(r, "profile_digest_board", s.profile_digest_board.c_str());
    cJSON_AddNumberToObject(r, "profile_dropped", (double)s.profile_dropped);
    cJSON_AddNumberToObject(r, "profile_runs", (double)s.profile_runs);
    // APP48: builds 44-47 (the board's own settings and phases as the link holds them)
    cJSON_AddBoolToObject(r, "no_run_cap", s.no_run_cap);
    cJSON_AddBoolToObject(r, "fixtick_caps", s.fixtick_caps); cJSON_AddBoolToObject(r, "tick_run", s.tick_run);
    cJSON_AddNumberToObject(r, "tick_tx", (double)s.tick_tx); cJSON_AddNumberToObject(r, "tick_in", (double)s.tick_in);
    cJSON_AddNumberToObject(r, "tick_capped", (double)s.tick_capped); cJSON_AddNumberToObject(r, "tick_order_err", (double)s.tick_order_err);
    cJSON_AddStringToObject(r, "tick_line", s.tick_line.c_str());
    cJSON_AddBoolToObject(r, "silence_caps", s.silence_caps); cJSON_AddBoolToObject(r, "autohome_caps", s.autohome_caps); cJSON_AddBoolToObject(r, "playout_caps", s.playout_caps);
    cJSON_AddStringToObject(r, "silence_phase", s.silence_phase.c_str()); cJSON_AddStringToObject(r, "silence_line", s.silence_line.c_str());
    cJSON_AddNumberToObject(r, "home_after_ms", (double)s.home_after_ms); cJSON_AddNumberToObject(r, "silence_walks", (double)s.silence_walks);
    cJSON_AddStringToObject(r, "autohome_line", s.autohome_line.c_str()); cJSON_AddStringToObject(r, "autohomea_line", s.autohomea_line.c_str());
    cJSON_AddStringToObject(r, "autohome_end_line", s.autohome_end_line.c_str());
    cJSON_AddBoolToObject(r, "estop_caps", s.estop_caps); cJSON_AddStringToObject(r, "estop_state", s.estop_state.c_str());
    cJSON_AddStringToObject(r, "estop_label", s.estop_label.c_str()); cJSON_AddStringToObject(r, "estop_mode", s.estop_mode.c_str());
    cJSON_AddStringToObject(r, "estop_line", s.estop_line.c_str());
    cJSON_AddNumberToObject(r, "estop_pauses", (double)s.estop_pauses); cJSON_AddNumberToObject(r, "estop_resumes", (double)s.estop_resumes);
    cJSON_AddStringToObject(r, "hall_line", s.hall_line.c_str());
    cJSON_AddNumberToObject(r, "alarms", s.hall.ok ? s.hall.alarms : -1); cJSON_AddNumberToObject(r, "hall_nc", s.hall.ok ? s.hall.hall_nc : -1);
    cJSON_AddNumberToObject(r, "field_good", s.hall.ok ? s.hall.field_good : -1);
    cJSON_AddStringToObject(r, "home_op", s.home_op.c_str()); cJSON_AddStringToObject(r, "home_op_msg", s.home_op_msg.c_str());
    cJSON_AddStringToObject(r, "home_step", s.home_step.c_str()); cJSON_AddStringToObject(r, "guard_reason", s.guard_reason.c_str());
    cJSON_AddStringToObject(r, "below_source", s.below_source.c_str()); cJSON_AddStringToObject(r, "drop_phases", s.drop_phases.c_str());
    cJSON_AddStringToObject(r, "hint_line", s.hint_line.c_str()); cJSON_AddStringToObject(r, "seek6_end_line", s.seek6_end_line.c_str());
    cJSON_AddNumberToObject(r, "gear", s.gear); cJSON_AddNumberToObject(r, "gear_confirmed", s.gear_confirmed);
    cJSON_AddBoolToObject(r, "port_lost", s.port_lost); cJSON_AddStringToObject(r, "port_resolved", s.port_resolved.c_str());
    cJSON* ev = cJSON_CreateArray();
    for (const auto& e : s.events) { cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "t", e.t); cJSON_AddStringToObject(o, "code", e.code.c_str()); cJSON_AddStringToObject(o, "line", e.line.c_str()); cJSON_AddItemToArray(ev, o); }
    cJSON_AddItemToObject(r, "events", ev);
    return r;
}

}  // namespace eng
