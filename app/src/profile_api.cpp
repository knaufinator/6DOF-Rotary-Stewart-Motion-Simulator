// Build 43: the control-API verbs of the per-game cue profiles (docs/GAME_PROFILES.md). Render thread (control_server.cpp).
//   profile_list                         every profile: game_id, key, name, verified, digest, rev, refusal
//   profile_get   {game | key}           one profile (the JSON file's object), its digest, canonical text, setup lines, refusal
//   profile_set   {game | key, profile}  replace with a full profile object (the file format); or with fields:
//                 preset ("moderate"), gain_milli, lim_mpct, in_lp_mhz, hz, tune [15], tilt_level, cueax_gain [6], cueax_lp [6],
//                 wash_preset ("off".."race_pro": the custom washout = that preset's table), wash_custom (false: the preset's own),
//                 wash_axis {axis 0..5, hp_mhz, lp_mhz, gain_milli, hp_q_milli, lp_q_milli}, wash_tilt [on, fc, q, surge, sway],
//                 note, verified; save (default true). Checked (game_profile.h refusal) before it is taken. A change of the
//                 active game's profile reaches the R14 link: a run bound to the old values ends in order.
//   profile_save  {game | key | all}
//   profile_state                        the handshake (the link's profile_* status) and the active game's profile
#include "app.h"
#include "game_profile.h"
#include "cJSON.h"
#include <string>

extern App g_app;

namespace {
cJSON* summary(const gp::GameProfile& p) {
    cJSON* o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "game_id", p.game_id);
    cJSON_AddStringToObject(o, "key", p.key.c_str());
    cJSON_AddStringToObject(o, "name", p.name.c_str());
    cJSON_AddBoolToObject(o, "verified", p.verified);
    cJSON_AddStringToObject(o, "digest", r14wire::hex8(gp::digest(p)).c_str());
    cJSON_AddNumberToObject(o, "rev", double(g_app.profiles.rev(p.game_id)));
    std::string d; const char* no = gp::refusal(p, &d);
    cJSON_AddStringToObject(o, "refusal", no ? (std::string(no) + ": " + d).c_str() : "");
    cJSON_AddBoolToObject(o, "wash_custom", p.wash_custom);
    cJSON_AddStringToObject(o, "cue_mode", p.cue_mode == gp::CUE_FIXED_TICK ? "fixed_tick" : "per_frame");   // build 44
    cJSON_AddNumberToObject(o, "tick_hz", p.tick_hz); cJSON_AddNumberToObject(o, "send_cap", p.send_cap);
    cJSON_AddBoolToObject(o, "playout", p.playout);   // build 46
    return o;
}
bool find(cJSON* a, gp::GameProfile& p, std::string& err) {
    cJSON* g = a ? cJSON_GetObjectItem(a, "game") : nullptr;
    cJSON* k = a ? cJSON_GetObjectItem(a, "key") : nullptr;
    if (cJSON_IsNumber(g)) { if (g_app.profiles.get(uint16_t(g->valueint), p)) return true; err = "no profile for that game"; return false; }
    if (cJSON_IsString(k)) { if (g_app.profiles.getByKey(k->valuestring, p)) return true; err = "no profile with that key"; return false; }
    const uint32_t act = g_app.plugin_mgr.activeGame();
    if (act && g_app.profiles.get(uint16_t(act), p)) return true;
    err = "give game or key (no active plugin with a game)"; return false;
}
bool num(cJSON* a, const char* k, int32_t& v) { cJSON* x = cJSON_GetObjectItem(a, k); if (!x) return true; if (!cJSON_IsNumber(x)) return false; v = int32_t(x->valuedouble); return true; }
bool arr(cJSON* a, const char* k, int32_t* v, int n) {
    cJSON* x = cJSON_GetObjectItem(a, k); if (!x) return true;
    if (!cJSON_IsArray(x) || cJSON_GetArraySize(x) != n) return false;
    for (int i = 0; i < n; i++) { cJSON* e = cJSON_GetArrayItem(x, i); if (!cJSON_IsNumber(e)) return false; v[i] = int32_t(e->valuedouble); }
    return true;
}
}  // namespace

// true: handled (result in *r, or an error in err). false: not a profile verb.
bool profile_api(const char* cmd, cJSON* a, cJSON** r, std::string& err) {
    const std::string c = cmd;
    if (c == "profile_list") {
        cJSON* o = cJSON_CreateObject(); cJSON* l = cJSON_CreateArray();
        for (const auto& p : g_app.profiles.list()) cJSON_AddItemToArray(l, summary(p));
        cJSON_AddItemToObject(o, "profiles", l);
        cJSON_AddStringToObject(o, "dir", g_app.profiles.dir().c_str());
        cJSON_AddNumberToObject(o, "active_game", g_app.plugin_mgr.activeGame());
        *r = o; return true;
    }
    if (c == "profile_get") {
        gp::GameProfile p; if (!find(a, p, err)) return true;
        cJSON* o = summary(p);
        cJSON_AddItemToObject(o, "profile", cJSON_Parse(gp::to_json(p).c_str()));
        cJSON_AddStringToObject(o, "canon", gp::canon_text(p).c_str());
        cJSON* l = cJSON_CreateArray(); for (const auto& s : gp::lines(p)) cJSON_AddItemToArray(l, cJSON_CreateString(s.c_str()));
        cJSON_AddItemToObject(o, "lines", l);
        *r = o; return true;
    }
    if (c == "profile_set") {
        gp::GameProfile p; if (!find(a, p, err)) return true;
        if (cJSON* full = cJSON_GetObjectItem(a, "profile")) {
            char* t = cJSON_PrintUnformatted(full); std::string text = t ? t : ""; cJSON_free(t);
            gp::GameProfile q; if (!gp::from_json(text, q, err)) return true;
            if (q.game_id != p.game_id) { err = "profile.game_id is not the profile's game"; return true; }
            p = q;
        } else {
            if (cJSON* x = cJSON_GetObjectItem(a, "preset")) { if (!cJSON_IsString(x) || gp::preset_index(x->valuestring) < 0) { err = "preset: off gentle moderate aggressive race_pro"; return true; } p.preset = gp::preset_index(x->valuestring); }
            int32_t lvl = p.tilt_level;
            if (!num(a, "gain_milli", p.gain_milli) || !num(a, "lim_mpct", p.lim_mpct) || !num(a, "in_lp_mhz", p.in_lp_mhz) || !num(a, "hz", p.hz) ||
                !arr(a, "tune", p.tune, 15) || !num(a, "tilt_level", lvl) || !arr(a, "cueax_gain", p.cueax_gain, 6) || !arr(a, "cueax_lp", p.cueax_lp, 6)) { err = "a field has the wrong type or length"; return true; }
            p.tilt_level = lvl;
            if (cJSON* x = cJSON_GetObjectItem(a, "wash_preset")) {
                if (!cJSON_IsString(x) || gp::preset_index(x->valuestring) < 0) { err = "wash_preset: a preset name"; return true; }
                p.wash = r14::cuewash::of_preset(gp::preset_index(x->valuestring)); p.wash_custom = true;
            }
            if (cJSON* x = cJSON_GetObjectItem(a, "wash_custom")) { if (!cJSON_IsBool(x)) { err = "wash_custom: bool"; return true; } if (cJSON_IsFalse(x)) { p.wash_custom = false; p.wash = r14::CueWash(); } }
            if (cJSON* x = cJSON_GetObjectItem(a, "wash_axis")) {
                int32_t ax = -1, v[5] = {};
                if (!cJSON_IsObject(x) || !num(x, "axis", ax) || ax < 0 || ax > 5) { err = "wash_axis: {axis 0..5, hp_mhz, lp_mhz, gain_milli, hp_q_milli, lp_q_milli}"; return true; }
                if (!p.wash_custom) { p.wash = r14::cuewash::of_preset(p.preset); p.wash_custom = true; }
                v[0] = p.wash.hp_mhz[ax]; v[1] = p.wash.lp_mhz[ax]; v[2] = p.wash.gain_milli[ax]; v[3] = p.wash.hp_q_milli[ax]; v[4] = p.wash.lp_q_milli[ax];
                if (!num(x, "hp_mhz", v[0]) || !num(x, "lp_mhz", v[1]) || !num(x, "gain_milli", v[2]) || !num(x, "hp_q_milli", v[3]) || !num(x, "lp_q_milli", v[4])) { err = "wash_axis values"; return true; }
                p.wash.hp_mhz[ax] = v[0]; p.wash.lp_mhz[ax] = v[1]; p.wash.gain_milli[ax] = v[2]; p.wash.hp_q_milli[ax] = v[3]; p.wash.lp_q_milli[ax] = v[4];
            }
            if (cJSON_GetObjectItem(a, "wash_tilt")) {
                if (!p.wash_custom) { p.wash = r14::cuewash::of_preset(p.preset); p.wash_custom = true; }
                if (!arr(a, "wash_tilt", p.wash.tilt, 5)) { err = "wash_tilt: [on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli]"; return true; }
            }
            // Build 44: cue_mode "per_frame" | "fixed_tick", tick_hz 250 | 500, send_cap 50..1000.
            if (cJSON* x = cJSON_GetObjectItem(a, "cue_mode")) {
                if (!cJSON_IsString(x)) { err = "cue_mode: per_frame | fixed_tick"; return true; }
                const std::string m = x->valuestring;
                if (m == "per_frame") p.cue_mode = gp::CUE_PER_FRAME; else if (m == "fixed_tick") p.cue_mode = gp::CUE_FIXED_TICK; else { err = "cue_mode: per_frame | fixed_tick"; return true; }
            }
            { int32_t th = p.tick_hz, sc = p.send_cap; if (!num(a, "tick_hz", th) || !num(a, "send_cap", sc)) { err = "tick_hz / send_cap: numbers"; return true; } p.tick_hz = th; p.send_cap = sc; }
            // Build 46: playout (bool): fixed tick with the play-out of every sample (COM:CUEMODE PLAY).
            if (cJSON* x = cJSON_GetObjectItem(a, "playout")) { if (!cJSON_IsBool(x)) { err = "playout: true | false"; return true; } p.playout = cJSON_IsTrue(x); }
            if (cJSON* x = cJSON_GetObjectItem(a, "note")) if (cJSON_IsString(x)) p.note = x->valuestring;
            if (cJSON* x = cJSON_GetObjectItem(a, "verified")) if (cJSON_IsBool(x)) p.verified = cJSON_IsTrue(x);
        }
        if (!g_app.profiles.put(p, err)) return true;
        cJSON* sv = cJSON_GetObjectItem(a, "save");
        if (!sv || cJSON_IsTrue(sv)) { if (!g_app.profiles.save(p.game_id, err)) return true; }
        g_app.profileSync(true);   // the active game's profile to the link now (a run bound to the old values ends)
        *r = summary(p); return true;
    }
    if (c == "profile_save") {
        cJSON* all = a ? cJSON_GetObjectItem(a, "all") : nullptr;
        if (cJSON_IsTrue(all)) { if (!g_app.profiles.saveAll(err)) return true; *r = cJSON_CreateObject(); cJSON_AddBoolToObject(*r, "saved", true); return true; }
        gp::GameProfile p; if (!find(a, p, err)) return true;
        if (!g_app.profiles.save(p.game_id, err)) return true;
        *r = summary(p); return true;
    }
    if (c == "profile_state") {
        const R14LinkStatus s = g_app.r14.status();
        cJSON* o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "active_game", g_app.plugin_mgr.activeGame());
        cJSON_AddBoolToObject(o, "link_open", g_app.r14.isOpen());
        cJSON_AddBoolToObject(o, "board_profile_caps", s.profile_caps);
        cJSON_AddStringToObject(o, "state", s.profile_state.c_str());
        cJSON_AddStringToObject(o, "why", s.profile_why.c_str());
        cJSON_AddNumberToObject(o, "game", s.profile_game);
        cJSON_AddStringToObject(o, "key", s.profile_key.c_str());
        cJSON_AddStringToObject(o, "digest_app", s.profile_digest_app.c_str());
        cJSON_AddStringToObject(o, "digest_board", s.profile_digest_board.c_str());
        cJSON_AddStringToObject(o, "board_line", s.profile_line.c_str());
        cJSON_AddStringToObject(o, "canon_app", s.profile_canon_app.c_str());
        cJSON_AddStringToObject(o, "canon_board", s.profile_canon_board.c_str());
        cJSON_AddNumberToObject(o, "dropped_other_game", double(s.profile_dropped));
        cJSON_AddNumberToObject(o, "verified_runs", double(s.profile_runs));
        cJSON_AddBoolToObject(o, "board_fixtick_caps", s.fixtick_caps);   // build 44
        cJSON_AddBoolToObject(o, "tick_run", s.tick_run);
        cJSON_AddNumberToObject(o, "tick_tx", double(s.tick_tx)); cJSON_AddNumberToObject(o, "tick_capped", double(s.tick_capped)); cJSON_AddNumberToObject(o, "tick_cap", s.tick_cap); cJSON_AddNumberToObject(o, "tick_in", double(s.tick_in)); cJSON_AddNumberToObject(o, "tick_order_err", double(s.tick_order_err));
        cJSON_AddStringToObject(o, "tick_line", s.tick_line.c_str()); cJSON_AddStringToObject(o, "tickp_line", s.tickp_line.c_str());
        const R14ProfileArm pa = g_app.r14.profile();
        cJSON_AddBoolToObject(o, "next_set", pa.set);
        cJSON_AddNumberToObject(o, "next_game", pa.game);
        cJSON_AddStringToObject(o, "next_digest", pa.set ? r14wire::hex8(pa.digest).c_str() : "");
        cJSON_AddStringToObject(o, "next_refusal", pa.refusal.c_str());
        *r = o; return true;
    }
    return false;
}
