// Build 43 ("Washout per profile packed in cue, added to
// motion cue app setting ui"): the Game Profile window. The active game's profile (game_profile.h): the handshake state with the
// board, the cue set (preset, gain, soft limit, input low-pass, frame rate, tilt level) and the washout per axis (high-pass,
// low-pass, gain, Q) with "load from preset" buttons. An edit is checked (gp::refusal), kept, saved and sent to the R14 link at
// once: a run bound to the old values ends in order, the next arm binds the new ones. docs/GAME_PROFILES.md.
#include "app.h"
#include "game_profile.h"
#include "imgui.h"
#include <string>

extern App g_app;

namespace {
const ImVec4 kGreen(0.30f, 0.85f, 0.40f, 1.0f), kRed(1.0f, 0.35f, 0.30f, 1.0f), kAmber(1.0f, 0.75f, 0.20f, 1.0f), kGrey(0.6f, 0.6f, 0.6f, 1.0f);
std::string s_msg;
bool apply(const gp::GameProfile& p) {
    std::string err;
    if (!g_app.profiles.put(p, err)) { s_msg = "refused: " + err; return false; }
    if (!g_app.profiles.save(p.game_id, err)) { s_msg = "kept, not saved: " + err; return false; }
    g_app.profileSync(true);
    s_msg = "saved (" + r14wire::hex8(gp::digest(p)) + ")";
    return true;
}
}  // namespace

// The handshake state in one line (R14 Board panel and this window).
void DrawProfileStateLine(const R14LinkStatus& st) {
    const std::string& s = st.profile_state;
    const ImVec4 c = s == "VERIFIED" ? kGreen : (s == "MISMATCH" || s == "REFUSED") ? kRed : s == "NOT_VERIFIABLE" ? kAmber : kGrey;
    ImGui::Text("Profile: %s", st.profile_name.empty() ? "(none)" : st.profile_name.c_str());
    ImGui::SameLine();
    ImGui::TextColored(c, "[%s]", s.empty() ? "no profile" : s == "NOT_VERIFIABLE" ? "profile not verifiable on this board" : s.c_str());
    if (!st.profile_why.empty()) ImGui::TextWrapped("%s", st.profile_why.c_str());
    if (!st.profile_digest_app.empty())
        ImGui::TextDisabled("digest app %s  board %s  dropped (other game) %llu", st.profile_digest_app.c_str(),
                            st.profile_digest_board.empty() ? "-" : st.profile_digest_board.c_str(), (unsigned long long)st.profile_dropped);
}

void DrawGameProfilePanel() {
    const uint32_t game = g_app.plugin_mgr.activeGame();
    if (!ImGui::Begin("Game Profile")) { ImGui::End(); return; }
    if (g_app.r14.isOpen()) DrawProfileStateLine(g_app.r14.status());
    gp::GameProfile p;
    if (!game || !g_app.profiles.get(uint16_t(game), p)) {
        ImGui::TextDisabled("No active plugin with a game (plugin_game.h). Activate a game plugin to edit its profile.");
        ImGui::End(); return;
    }
    ImGui::Text("%s  (game %u, key %s)  digest %s", p.name.c_str(), unsigned(p.game_id), p.key.c_str(), r14wire::hex8(gp::digest(p)).c_str());
    if (!p.verified) ImGui::TextColored(kAmber, "Placeholder values, not verified on the rig.");
    if (!p.note.empty()) ImGui::TextWrapped("%s", p.note.c_str());
    gp::GameProfile e = p;
    bool changed = false;
    ImGui::Separator(); ImGui::TextUnformatted("Cue (sent at every arm)");
    {
        int preset = e.preset;
        if (ImGui::Combo("preset", &preset, "off\0gentle\0moderate\0aggressive\0race_pro\0")) { e.preset = preset; changed = true; }
        int g = e.gain_milli, l = e.lim_mpct, lp = e.in_lp_mhz, hz = e.hz, tl = e.tilt_level;
        if (ImGui::InputInt("gain (milli)", &g, 10)) { e.gain_milli = g; changed = true; }
        if (ImGui::InputInt("soft limit (milli-%)", &l, 1000)) { e.lim_mpct = l; changed = true; }
        if (ImGui::InputInt("input low-pass (mHz, 0 off)", &lp, 100)) { e.in_lp_mhz = lp; changed = true; }
        if (ImGui::InputInt("frame rate (Hz)", &hz, 0)) { e.hz = hz; changed = true; }
        // Build 44 (docs/FIXED_TICK_CUE.md): how the board steps the cue. Fixed tick needs a board with fixtick=1.
        int mode = e.cue_mode;
        if (ImGui::Combo("cue mode", &mode, "per frame (COM:RAW every 10 ms)\0fixed tick (board clock, every sample)\0")) { e.cue_mode = mode; changed = true; }
        if (e.cue_mode == gp::CUE_FIXED_TICK) {
            int tk = e.tick_hz == 250 ? 0 : 1;
            if (ImGui::Combo("tick rate", &tk, "250 Hz\0500 Hz\0")) { e.tick_hz = tk == 0 ? 250 : 500; changed = true; }
            bool po = e.playout;   // build 46: the board plays out every sample (about 20 ms later), off = the newest sample at each tick
            if (ImGui::Checkbox("play out every sub-sample (+20 ms, iRacing 360/s)", &po)) { e.playout = po; changed = true; }
            int cap = e.send_cap;
            if (ImGui::InputInt("send cap (frames/s)", &cap, 50)) { e.send_cap = cap; changed = true; }
            ImGui::TextDisabled("pose stage: 250 Hz timer, interpolation off; the frame rate above is not used in this mode");
        }
        if (ImGui::SliderInt("tilt level", &tl, 0, e.tilt_levels)) { e.tilt_level = tl; changed = true; }
        int32_t f, b, s; gp::tilt_fs(e, f, b, s);
        ImGui::TextDisabled("tilt full scales from the plugin: fwd %d mg, back %d mg, side %d mg", int(f), int(b), int(s));
    }
    ImGui::Separator(); ImGui::TextUnformatted("Washout per axis");
    {
        const r14::CueWash w = gp::wash_in_force(e);
        ImGui::Text("%s", e.wash_custom ? "custom (COM:CUEWASH at every arm)" : "the preset's own table (nothing extra sent)");
        static const char* kAx[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
        if (ImGui::BeginTable("wash", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit)) {
            for (const char* h : {"axis", "high-pass mHz", "low-pass mHz", "gain milli", "hp Q milli", "lp Q milli"}) ImGui::TableSetupColumn(h);
            ImGui::TableHeadersRow();
            for (int i = 0; i < 6; i++) {
                ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(kAx[i]);
                int v[5] = {w.hp_mhz[i], w.lp_mhz[i], w.gain_milli[i], w.hp_q_milli[i], w.lp_q_milli[i]};
                for (int k = 0; k < 5; k++) {
                    ImGui::TableNextColumn(); ImGui::PushID(i * 8 + k); ImGui::SetNextItemWidth(90);
                    if (ImGui::InputInt("##w", &v[k], 0, 0, ImGuiInputTextFlags_EnterReturnsTrue)) {
                        if (!e.wash_custom) { e.wash = w; e.wash_custom = true; }
                        int32_t* dst[5] = {&e.wash.hp_mhz[i], &e.wash.lp_mhz[i], &e.wash.gain_milli[i], &e.wash.hp_q_milli[i], &e.wash.lp_q_milli[i]};
                        *dst[k] = v[k]; changed = true;
                    }
                    ImGui::PopID();
                }
            }
            ImGui::EndTable();
        }
        ImGui::Text("preset tilt terms: on %d  fc %d mHz  Q %d  surge %d  sway %d (milli)", int(w.tilt[0]), int(w.tilt[1]), int(w.tilt[2]), int(w.tilt[3]), int(w.tilt[4]));
        ImGui::TextUnformatted("Load from preset:");
        static const char* kP[5] = {"off", "gentle", "moderate", "aggressive", "race_pro"};
        for (int i = 0; i < 5; i++) {
            ImGui::SameLine();
            if (ImGui::SmallButton(kP[i])) { e.wash = r14::cuewash::of_preset(i); e.wash_custom = true; changed = true; }
        }
        if (e.wash_custom && ImGui::Button("Use the preset's own table (no override)")) { e.wash = r14::CueWash(); e.wash_custom = false; changed = true; }
    }
    if (changed) apply(e);
    std::string why;
    if (const char* no = gp::refusal(p, &why)) ImGui::TextColored(kRed, "%s: %s", no, why.c_str());
    if (!s_msg.empty()) ImGui::TextWrapped("%s", s_msg.c_str());
    ImGui::End();
}
