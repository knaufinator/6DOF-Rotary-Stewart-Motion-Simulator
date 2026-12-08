#include "ui2_app.h"
#include "cJSON.h"
#include "imgui.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shellapi.h>
#include <algorithm>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// UI2 round 2 (2026-12-02): the corrections of the lead and the first naive tester (docs/UI2_DESIGN.md, "Round 2").
// Vocabulary: "rig software" = the engine, "rig controller" = the board, "motor driver alarm", motors 0..5.

namespace ui2 {

namespace {
ImFont *g_body = nullptr, *g_head = nullptr, *g_small = nullptr, *g_big = nullptr;

double now_s() {
    static LARGE_INTEGER f = [] { LARGE_INTEGER x; QueryPerformanceFrequency(&x); return x; }();
    LARGE_INTEGER c; QueryPerformanceCounter(&c); return double(c.QuadPart) / double(f.QuadPart);
}
cJSON* jget(cJSON* o, const char* path) {
    if (!o) return nullptr;
    char b[128]; strncpy(b, path, sizeof(b) - 1); b[sizeof(b) - 1] = 0;
    for (char* p = strtok(b, "."); p && o; p = strtok(nullptr, ".")) o = cJSON_GetObjectItem(o, p);
    return o;
}
std::string js(cJSON* o, const char* path, const char* def = "") { cJSON* v = jget(o, path); return cJSON_IsString(v) ? v->valuestring : def; }
double jn(cJSON* o, const char* path, double def = 0) { cJSON* v = jget(o, path); return cJSON_IsNumber(v) ? v->valuedouble : def; }
bool jb(cJSON* o, const char* path, bool def = false) { cJSON* v = jget(o, path); return cJSON_IsBool(v) ? cJSON_IsTrue(v) : def; }
double jai(cJSON* o, const char* path, int i, double def = 0) { cJSON* a = jget(o, path); cJSON* v = cJSON_IsArray(a) ? cJSON_GetArrayItem(a, i) : nullptr; return cJSON_IsNumber(v) ? v->valuedouble : def; }
bool has_action(cJSON* rig, const char* a) {
    cJSON* ac = jget(rig, "actions");
    if (!cJSON_IsArray(ac)) return false;
    for (cJSON* x = ac->child; x; x = x->next) if (cJSON_IsString(x) && !strcmp(x->valuestring, a)) return true;
    return false;
}
std::string esc(const std::string& s) { std::string o; for (char c : s) { if (c == '"' || c == '\\') o.push_back('\\'); o.push_back(c); } return o; }

const ImVec4 C_BG(0.086f, 0.094f, 0.110f, 1), C_PANEL(0.125f, 0.137f, 0.161f, 1), C_PANEL2(0.165f, 0.180f, 0.208f, 1);
const ImVec4 C_TEXT(0.92f, 0.93f, 0.94f, 1), C_DIM(0.62f, 0.65f, 0.70f, 1);
const ImVec4 C_OK(0.16f, 0.66f, 0.36f, 1), C_INFO(0.26f, 0.52f, 0.96f, 1), C_WARN(0.89f, 0.64f, 0.05f, 1), C_ERR(0.90f, 0.28f, 0.30f, 1);
ImVec4 level_col(const std::string& l) { return l == "ok" ? C_OK : l == "warn" ? C_WARN : l == "error" ? C_ERR : C_INFO; }
ImVec4 mix(ImVec4 a, ImVec4 b, float t) { return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, 1); }

enum Kind { K_NORMAL, K_PRIMARY, K_DANGER, K_SELECTED, K_GHOST };
// Judge only (truth "buttons"): every button of the frame being drawn and of the last whole frame, with the x range of the window
// it sits in, so the layout check can find two buttons on top of each other or a button past its card's edge on any page.
struct BtnRect { std::string label; float x0, y0, x1, y1, wx0, wx1; };
std::vector<BtnRect> g_btns, g_btns_last;
bool Btn(const char* label, ImVec2 sz, Kind k = K_NORMAL, bool enabled = true);
// Before a button that goes on the same line as the last item: on that line when it fits, else at the start of the next one.
void SameLineIfFits(float w) {
    ImGui::SameLine();
    if (ImGui::GetContentRegionAvail().x < w) ImGui::NewLine();
}
float BtnWidth(const char* label) {
    const char* end = strstr(label, "##");
    return ImGui::CalcTextSize(label, end).x + ImGui::GetStyle().FramePadding.x * 2;
}
bool Btn(const char* label, ImVec2 sz, Kind k, bool enabled) {
    ImVec4 c = k == K_PRIMARY ? C_INFO : k == K_DANGER ? C_ERR : k == K_SELECTED ? mix(C_INFO, C_PANEL2, 0.35f) : k == K_GHOST ? C_PANEL : C_PANEL2;
    if (!enabled) c = mix(c, C_BG, 0.55f);
    ImGui::PushStyleColor(ImGuiCol_Button, c);
    const ImVec4 bright(std::min(1.f, c.x * 1.22f + 0.03f), std::min(1.f, c.y * 1.22f + 0.03f), std::min(1.f, c.z * 1.22f + 0.03f), 1);   // round 6
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, enabled ? bright : c);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, mix(c, ImVec4(0, 0, 0, 1), enabled ? 0.15f : 0.f));
    if (!enabled) ImGui::PushStyleColor(ImGuiCol_Text, C_DIM);
    ImGui::BeginDisabled(!enabled);
    const bool r = ImGui::Button(label, sz);
    if (ImGui::IsItemVisible()) {   // scrolled out of sight: not on screen, not judged
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax(), wp = ImGui::GetWindowPos(), ws = ImGui::GetWindowSize();
        const char* end = strstr(label, "##");
        g_btns.push_back({std::string(label, end ? size_t(end - label) : strlen(label)), a.x, a.y, b.x, b.y, wp.x, wp.x + ws.x}); }
    ImGui::EndDisabled();
    ImGui::PopStyleColor(enabled ? 3 : 4);
    return r && enabled;
}
// Round 2: a checkbox whose two states cannot be mistaken (off = an outlined empty box, on = a filled blue box with a tick).
bool Check(const char* label, bool* v, bool enabled = true) {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10, 10));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 2.f);
    ImGui::PushStyleColor(ImGuiCol_Border, *v ? C_INFO : C_DIM);
    ImGui::PushStyleColor(ImGuiCol_FrameBg, *v ? C_INFO : C_BG);
    ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, *v ? C_INFO : C_BG);   // round 5: hover never changes the fill (one look per state)
    ImGui::PushStyleColor(ImGuiCol_FrameBgActive, *v ? C_INFO : C_BG);
    ImGui::BeginDisabled(!enabled);
    const bool r = ImGui::Checkbox(label, v);
    ImGui::EndDisabled();
    ImGui::PopStyleColor(4); ImGui::PopStyleVar(2);
    return r;
}
void Dim(const char* fmt, ...) {
    ImGui::PushStyleColor(ImGuiCol_Text, C_DIM);
    va_list a; va_start(a, fmt); ImGui::TextWrappedV(fmt, a); va_end(a);
    ImGui::PopStyleColor();
}
void SmallDim(const char* fmt, ...) {
    ImGui::PushFont(g_small); ImGui::PushStyleColor(ImGuiCol_Text, C_DIM);
    va_list a; va_start(a, fmt); ImGui::TextWrappedV(fmt, a); va_end(a);
    ImGui::PopStyleColor(); ImGui::PopFont();
}
void Head(const char* t) { ImGui::PushFont(g_head); ImGui::TextUnformatted(t); ImGui::PopFont(); }
bool CardBegin(const char* id, ImVec4 accent = ImVec4(0, 0, 0, 0)) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, C_PANEL);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 8.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(18, 12));
    const bool r = ImGui::BeginChild(id, ImVec2(0, 0), ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding);
    if (accent.w > 0) {
        ImVec2 p = ImGui::GetWindowPos(); ImVec2 s = ImGui::GetWindowSize();
        ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + 8, p.y + s.y), ImGui::GetColorU32(accent), 8.f, ImDrawFlags_RoundCornersLeft);
    }
    return r;
}
void CardEnd() { ImGui::EndChild(); ImGui::PopStyleVar(2); ImGui::PopStyleColor(); ImGui::Dummy(ImVec2(0, 2)); }

// A 0..max slider whose value is written BESIDE it (round 1 drew it under the knob) and whose end values show.
bool ValueSlider(const char* id, int* v, int maxv, float w, bool enabled, bool& committed, bool ends = true) {
    ImGui::SetNextItemWidth(w);
    ImGui::BeginDisabled(!enabled);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool ch = ImGui::SliderInt(id, v, 0, maxv, "", ImGuiSliderFlags_AlwaysClamp);
    committed = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::EndDisabled();
    const float h = ImGui::GetItemRectSize().y;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (ends) {
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + 8, p.y + h - g_small->FontSize - 2), ImGui::GetColorU32(C_DIM), "0");
        char e[16]; snprintf(e, sizeof(e), "%d", maxv);
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + w - 8 - ImGui::CalcTextSize(e).x * 0.8f, p.y + h - g_small->FontSize - 2), ImGui::GetColorU32(C_DIM), e);
    }
    ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::Text("%d %%", *v);
    return ch;
}

// The six motions: a name, and the symptom words a driver uses for it (round 2: "harsh bumps", "stays pushed over" find a row).
const char* kAxis[6] = {"Accelerate and brake", "Cornering (side push)", "Bumps (up and down)", "Lean (roll)", "Nose up and down (pitch)", "Turning (yaw)"};
const char* kAxisSym[6] = {"push when speeding up / braking", "side push in corners, stays pushed over",
                           "kerbs, bumps, harsh or jerky jolts", "seat leans left / right", "seat tips forward / back", "seat twists left / right"};
const char* kAxisShort[6] = {"Accel/brake", "Cornering", "Bumps", "Lean", "Nose", "Turning"};
const ImVec4 kAxisCol[6] = {ImVec4(0.95f, 0.55f, 0.25f, 1), ImVec4(0.35f, 0.75f, 0.95f, 1), ImVec4(0.55f, 0.90f, 0.45f, 1),
                            ImVec4(0.90f, 0.45f, 0.75f, 1), ImVec4(0.95f, 0.85f, 0.35f, 1), ImVec4(0.65f, 0.60f, 0.98f, 1)};
// Smoothing (per-axis low-pass). Round 2: "Off" (was "Normal": it meant no extra smoothing).
const int kSmoothMhz[4] = {-1, 12000, 6000, 3000};
const char* kSmoothName[4] = {"Off", "Light", "Medium", "Strong"};
int smooth_index(int lp) { for (int k = 1; k < 4; ++k) if (lp == kSmoothMhz[k]) return k; return lp <= 0 ? 0 : -1; }
// Return to the middle (washout), around the game's default.
const double kRetMult[5] = {0.4, 0.65, 1.0, 1.6, 2.5};
const char* kRetName[5] = {"Much later", "Later", "Game default", "Sooner", "Much sooner"};
int ret_value(int def, int k) { return std::max(50, std::min(5000, (int)std::lround(def * kRetMult[k]))); }
int ret_index(int def, int hp) {
    int best = -1; double bd = 1e9;
    for (int k = 0; k < 5; ++k) { const double d = std::fabs(std::log(double(std::max(hp, 1)) / ret_value(def, k))); if (d < bd) { bd = d; best = k; } }
    return bd > 0.08 ? -1 : best;
}
std::string board_words(const std::string& b) {
    if (b == "confirmed_kept") return "Settings confirmed (used again at Start)";   // round 5: a stop does not un-confirm them
    return b == "confirmed" ? "Settings confirmed by the rig controller" : b == "not_accepted" ? "Settings NOT accepted" : b == "pending" ? "Sending settings..." :
           b == "applying" ? "Applying your change..." : "Settings ready (sent when the rig starts)";
}
const double kConfirmDelay = 1.0;
const float kCardH = 300.f;   // round 6: the Drive status card has ONE height in every state (alarm included)
// Round 6: ONE true sentence about applying a change while following, shown before the click (Drive, Feel, Adjust) and in the toast.
const char* kEase = "While the rig follows, a change eases the motion out and back in, about 2 s.";
// Round 6: what "+" means on the graph, per motion (both lines in this convention: the game's values after the plugin's sign
// settings, the rig's after the motion code). From R14CueStage.h (surge, sway, tilt) and the plugin's measured signs (ac_axes.json).
// APP48: the six signs of the plugins' documented contract (app/plugins/ac_shm.h: surge + = speeding up, sway + = accelerating
// right, heave + = up, roll + = right side down, pitch + = nose up, yaw rate + = nose turns left), in the driver's words. A
// right-hand turn accelerates the CAR to the right and pushes the DRIVER toward the left side (round 6 had that backwards). Both
// lines are after the game's "invert" settings, so an inverted motion (AC: cornering and lean, measured ac_axes.json) reads the
// other way: kSignInv. Not yet checked on the rig.
const char* kSign[6] = {"+ = speeding up (you are pressed back into the seat)",
                        "+ = the car accelerates to the right, as in a right-hand turn (you are pushed toward the LEFT side)",
                        "+ = the car accelerates upward (a bump or a crest pushes it up)",
                        "+ = the car leans with its right side down",
                        "+ = nose up",
                        "+ = the nose turns to the left (seen from above)"};
const char* kSignInv[6] = {"+ = braking (you are pushed forward into the belts)",
                           "+ = the car accelerates to the left, as in a left-hand turn (you are pushed toward the RIGHT side)",
                           "+ = the car accelerates downward",
                           "+ = the car leans with its left side down",
                           "+ = nose down",
                           "+ = the nose turns to the right (seen from above)"};
const char* kSignNote = "Sign from the game plugin's contract; not yet checked on the rig.";
const char* kAxKey[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
std::string load_words(const std::string& l) { return l == "loaded" ? "Platform mounted" : l == "unloaded" ? "Arms bare (bench test)" : "Setup needed"; }
}  // namespace

// ── life cycle ──────────────────────────────────────────────────────
void App::init(const AppOptions& o, std::function<void()> wake) {
    m_o = o; m_wake = wake;
    NetConfig c; c.port = o.engine_port; c.token_file = o.token_file;
    m_net.start(c, wake);
    const std::string sp = o.start_page;
    if (sp == "feel") go(Feel); else if (sp == "rig") go(Rig); else if (sp == "games") go(Games); else if (sp == "settings") go(Settings);
    else if (sp == "live") go(Feel, FeelLive);
}

void App::shutdown() {
    m_net.stop();
    if (m_rig) cJSON_Delete(m_rig); if (m_profiles) cJSON_Delete(m_profiles); if (m_profile) cJSON_Delete(m_profile); if (m_boards) cJSON_Delete(m_boards);
    if (m_games_list) cJSON_Delete(m_games_list);
    if (m_presets) cJSON_Delete(m_presets);
    m_rig = m_profiles = m_profile = m_boards = m_games_list = m_presets = nullptr;
}

void App::setupStyle(float scale) {
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; io.LogFilename = nullptr;
    const char* reg = "C:\\Windows\\Fonts\\segoeui.ttf";
    const char* bold = "C:\\Windows\\Fonts\\seguisb.ttf";
    FILE* f = fopen(reg, "rb"); const bool have = f != nullptr; if (f) fclose(f);
    FILE* fb = fopen(bold, "rb"); const bool have_b = fb != nullptr; if (fb) fclose(fb);
    // The glyph ranges: ImGui's default (Basic Latin + Latin-1 Supplement, U+0020..U+00FF), which holds the degree sign (U+00B0)
    // and the plus-minus sign (U+00B1) the Feel page prints (UTF-8 escapes \xC2\xB0 / \xC2\xB1 in the strings); keep every printed glyph inside that range.
    if (have) {
        g_body = io.Fonts->AddFontFromFileTTF(reg, 20.f * scale);
        g_small = io.Fonts->AddFontFromFileTTF(reg, 16.f * scale);
        g_head = io.Fonts->AddFontFromFileTTF(have_b ? bold : reg, 26.f * scale);
        g_big = io.Fonts->AddFontFromFileTTF(have_b ? bold : reg, 32.f * scale);
    } else {
        ImFontConfig c; c.SizePixels = 20.f * scale; g_body = io.Fonts->AddFontDefault(&c);
        g_small = g_head = g_big = g_body;
    }
    io.FontDefault = g_body;
    ImGuiStyle& s = ImGui::GetStyle();
    ImGui::StyleColorsDark(&s);
    s.WindowPadding = ImVec2(16, 12); s.FramePadding = ImVec2(14, 9); s.ItemSpacing = ImVec2(12, 8); s.ItemInnerSpacing = ImVec2(10, 8);
    s.FrameRounding = 6; s.GrabRounding = 6; s.GrabMinSize = 30; s.ScrollbarSize = 22; s.ScrollbarRounding = 8; s.WindowRounding = 0; s.ChildRounding = 8;
    s.WindowBorderSize = 0; s.ChildBorderSize = 0; s.FrameBorderSize = 0;
    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg] = C_BG; c[ImGuiCol_ChildBg] = C_BG; c[ImGuiCol_Text] = C_TEXT; c[ImGuiCol_TextDisabled] = C_DIM;
    c[ImGuiCol_FrameBg] = C_PANEL2; c[ImGuiCol_FrameBgHovered] = mix(C_PANEL2, ImVec4(1, 1, 1, 1), 0.08f); c[ImGuiCol_FrameBgActive] = mix(C_PANEL2, ImVec4(1, 1, 1, 1), 0.14f);
    c[ImGuiCol_SliderGrab] = C_INFO; c[ImGuiCol_SliderGrabActive] = mix(C_INFO, ImVec4(1, 1, 1, 1), 0.2f);
    c[ImGuiCol_CheckMark] = ImVec4(1, 1, 1, 1); c[ImGuiCol_Button] = C_PANEL2; c[ImGuiCol_PlotHistogram] = C_INFO;
    c[ImGuiCol_ScrollbarBg] = C_BG; c[ImGuiCol_Separator] = C_PANEL2;
    s.ScaleAllSizes(scale);
}

// ── engine data ─────────────────────────────────────────────────────
void App::send(const std::string& cmd, const std::string& args, bool token, const std::string& what) {
    const int tag = ++m_tag;
    if ((int)m_tag_what.size() <= tag) m_tag_what.resize(size_t(tag) + 1);
    m_tag_what[size_t(tag)] = what;
    m_busy.push_back({tag, cmd});
    m_net.request(tag, cmd, args, token);
}

bool App::busy(const std::string& cmd) const {
    for (auto& b : m_busy) if (b.second == cmd) return true;
    return false;
}

void App::setToast(const std::string& text, int level) { m_toast = text; m_toast_level = level; m_toast_t = now_s(); }

void App::refreshProfiles() { if (m_connected) { send("profile_list", "{}", false); send("game_list", "{}", false); } }
void App::refreshProfile(const std::string& key) { if (m_connected && !key.empty()) send("profile_get", "{\"key\":\"" + esc(key) + "\"}", false); }

void App::handleReply(const Reply& r) {
    for (size_t i = 0; i < m_busy.size(); ++i) if (m_busy[i].first == r.tag) { m_busy.erase(m_busy.begin() + ptrdiff_t(i)); break; }
    const std::string what = r.tag < (int)m_tag_what.size() ? m_tag_what[size_t(r.tag)] : "";
    if (!r.ok) {
        if (r.cmd == "profile_get" || r.cmd == "profile_list" || r.cmd == "game_list" || r.cmd == "log_tail") return;
        std::string msg = r.error;
        if (r.code == "TOKEN_REQUIRED" || r.code == "TOKEN_BAD") msg = "The rig software did not accept this app's key (token file). Restart the app; if it repeats, export the logs.";
        if (r.code == "ENGINE_DOWN") msg = "The rig software is not running.";
        if (r.cmd == "board_command") { m_board_reply = r.error; return; }
        // The engine appends the board's code ("... [code: CLOSED_NO_HINT]") for support: the words go on top, the code to
        // Technical details (docs/UI2_DESIGN.md section 6; before, the toast showed it and long refusals were cut at the third line).
        { const size_t c = msg.find(" [code: "); if (c != std::string::npos) { m_last_refusal = (what.empty() ? r.cmd : what) + ": " + msg.substr(c + 1); msg.erase(c); } }
        setToast((what.empty() ? std::string("Could not do that") : "Could not " + what) + ": " + msg, 2);
        return;
    }
    cJSON* res = cJSON_Parse(r.result.c_str());
    if (r.cmd == "profile_list") { if (m_profiles) cJSON_Delete(m_profiles); m_profiles = res; return; }
    if (r.cmd == "game_list") { if (m_games_list) cJSON_Delete(m_games_list); m_games_list = res; return; }   // game plugin packages
    if (r.cmd == "boards_list") { if (m_boards) cJSON_Delete(m_boards); m_boards = res; return; }   // APP48
    if (r.cmd == "motion_presets") { if (m_presets) cJSON_Delete(m_presets); m_presets = res; return; }
    if (r.cmd == "motion_preset_apply") {   // the preset's own words and what changed; then the list and the game's settings again
        std::string chg; cJSON* cl = jget(res, "changes"); int k = 0;
        if (cJSON_IsArray(cl)) for (cJSON* x = cl->child; x; x = x->next, ++k) chg += std::string(k ? "; " : "") + x->valuestring;
        setToast("Motion preset \"" + js(res, "preset.title") + "\" chosen: taken at the next Start" + (chg.empty() ? std::string(" (the values were already the same).") : " (" + chg + ")."), 0);
        if (res) cJSON_Delete(res);
        m_presets_t = -10; m_presets_open = false; refreshProfile(m_profile_key);
        return;
    }
    if (r.cmd == "profile_get") {
        cJSON* p = res ? cJSON_DetachItemFromObject(res, "profile") : nullptr;
        for (int i = 0; i < 6; ++i) m_wash_default[i] = (int)jai(res, "defaults.wash_hp_mhz", i, m_wash_default[i]);
        if (p) { if (m_profile) cJSON_Delete(m_profile); m_profile = p; m_profile_key = js(p, "key"); }
        if (p) { for (int i = 0; i < 6; ++i) { m_return_s[i] = jai(res, "return_s", i, 0); m_smooth_s[i] = jai(res, "smooth_delay_s", i, 0); } m_return_key = m_profile_key; }
        if (res) cJSON_Delete(res);
        return;
    }
    if (r.cmd == "profile_set" || r.cmd == "profile_reset" || r.cmd == "profile_undo") {
        cJSON* p = res ? cJSON_DetachItemFromObject(res, "profile") : nullptr;
        const bool rearmed = jb(res, "rearmed");
        std::string w = what;
        if (w == "motion strength" && p) w = "motion strength " + std::to_string((int)std::lround(jn(p, "cue.gain_milli") / 10.0)) + " %";
        // Round 3: say what the game's settings ARE now ("was X, now Y"), not what the button was called.
        auto tilt_w = [](int t) { return t ? std::to_string(t) : std::string("off"); };
        const int g_now = p ? (int)std::lround(jn(p, "cue.gain_milli") / 10.0) : 0, t_now = p ? (int)jn(p, "cue.tilt.level") : 0;
        const int g_was = (int)std::lround(jn(res, "before.gain_milli") / 10.0), t_was = (int)jn(res, "before.tilt_level");
        const std::string gn = p ? js(p, "name") : std::string();
        // Round 5: the engine lists every setting that changed ("Bumps smoothing Off -> Medium") and how many.
        std::string chg; int nchg = (int)jn(res, "changed");
        { cJSON* cl = jget(res, "changes"); int k = 0; if (cJSON_IsArray(cl)) for (cJSON* x = cl->child; x && k < 3; x = x->next, ++k) chg += std::string(k ? "; " : "") + x->valuestring; if (nchg > 3) chg += "; ..."; }
        (void)g_was; (void)t_was; (void)tilt_w; (void)g_now; (void)t_now;
        if (r.cmd == "profile_undo") {
            setToast("Undone for " + gn + ": " + (chg.empty() ? std::string("nothing had changed") : chg) + ".", 0);
            w.clear();
        } else if (what.rfind("settings copied from ", 0) == 0) {
            if (nchg == 0) setToast(gn + ": settings copied from " + what.substr(21) + "; they were already the same (no motion setting changed). Undo: Games page.", 0);
            else setToast(gn + ": " + std::to_string(nchg) + (nchg == 1 ? " setting" : " settings") + " now match " + what.substr(21) + "'s (" + chg + "). Undo: Games page.", 0);
            w.clear();
        } else if (r.cmd == "profile_set" && !chg.empty() && what != "motion strength" && w.rfind("motion strength", 0) != 0) w = chg;
        const bool same = p && js(p, "key") == m_profile_key;
        if (p && (same || m_profile_key.empty())) { if (m_profile) cJSON_Delete(m_profile); m_profile = p; m_profile_key = js(p, "key"); }
        else if (p) cJSON_Delete(p);
        if (res) cJSON_Delete(res);
        if (!w.empty()) setToast((r.cmd == "profile_undo" ? "Done: " : "Saved: ") + w + (rearmed ? ". " + std::string(kEase) : std::string(".")), 0);
        // Round 6: a marker on the graph at the moment of each change of the shown game's settings
        // APP48: the marker carries the engine's change words (before -> after), the same label cue_compare prints in its caption.
        if (r.cmd != "profile_undo" && !w.empty()) { std::vector<PlotSample> pv; double newest = 0; m_net.plotCopy(pv, newest); if (newest > 0) { m_marks.push_back({newest, chg.empty() ? w : chg}); if (m_marks.size() > 8) m_marks.erase(m_marks.begin()); } }
        refreshProfiles();
        if (p || same) refreshProfile(m_profile_key);   // round 5: the derived values (return_s) come with profile_get
        return;
    }
    if (r.cmd == "logs_export") {
        m_export_folder = js(res, "folder"); m_export_file = js(res, "file"); m_scroll_export = 3;
        {   // round 5: the toast says where (the result also scrolls into view)
            const size_t cut = m_export_file.find_last_of("\\/");
            std::string fname = cut == std::string::npos ? m_export_file : m_export_file.substr(cut + 1), folder = m_export_folder;
            const size_t d = folder.find("\\Documents\\"); if (d != std::string::npos) folder = "Documents\\" + folder.substr(d + 11);
            setToast("Logs saved: " + fname + " in " + folder + " (Settings > Help and logs).", 0);
        }
    } else if (r.cmd == "log_tail") {
        m_log_text.clear();
        cJSON* l = jget(res, "lines");
        if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) m_log_text += js(x, "wall") + "  " + js(x, "source") + "  " + js(x, "msg") + "\n";
    } else if (r.cmd == "board_command") m_board_reply = r.result;
    else if (r.cmd == "cue_compare") {   // round 6: before / after on the same stored game samples
        m_cmp_t.clear(); m_cmp_g.clear(); m_cmp_b.clear(); m_cmp_a.clear();
        auto arr = [&](const char* k, std::vector<float>& o) { cJSON* x = jget(res, k); if (cJSON_IsArray(x)) for (cJSON* y = x->child; y; y = y->next) o.push_back((float)y->valuedouble); };
        arr("t", m_cmp_t); arr("game", m_cmp_g); arr("before", m_cmp_b); arr("after", m_cmp_a);
        m_cmp_axis = (int)jn(res, "axis"); m_cmp_change = js(res, "change");
    }
    else if (r.cmd == "stop") setToast(js(m_rig, "phase") == "axis_test" ? "Stopping the motion test: the rig eases back to the middle and stays homed."
                                                                         : "Stopping: the rig stops following the game and is easing back to the middle.", 0);
    else if (r.cmd == "home") setToast("Homing started. " + js(res, "after_home"), 0);
    else if (r.cmd == "rig_load_set") setToast("Rig setup stored on the rig controller: " + load_words(js(res, "rig_load")) + ".", 0);
    else if (r.cmd == "follow") setToast("Start accepted. " + js(res, "next"), 0);
    else if (r.cmd == "drives_recheck") setToast("The motor lines were read again. " + js(res, "next"), 0);   // APP48: a read, never a fake clear
    else if (r.cmd == "autohome_offer") setToast(js(res, "answer") == "yes" ? "Stored on the rig controller: it homes by itself when you switch the motor power on." : "Not now: you press \"Home the rig\" each time (Settings can switch it on later).", 0);
    else if (r.cmd == "gear_confirm") setToast("Drive gear confirmed on the rig controller.", 0);
    else if (r.cmd == "board_approve") { setToast("Approved: the rig software opens this rig controller from now on.", 0); m_boards_t = -10; }
    else if (r.cmd == "pause_resume") setToast("Resuming: the rig eases back in.", 0);
    else if (r.cmd == "profile_resend") setToast("Settings sent again. " + js(m_rig, "next.now"), 0);
    else if (r.cmd == "rig_settings_set") setToast("Saved: " + what + ".", 0);
    else if (r.cmd == "axis_test_start") setToast("Motion test started: about " + std::to_string((int)jn(res, "total_s")) + " s. STOP ends it at once.", 0);
    else if (r.cmd == "axis_test_settings_set") setToast("Saved: " + what + ". Taken at the next motion test.", 0);
    else if (!what.empty()) setToast("Done: " + what + ".", 0);
    if (res) cJSON_Delete(res);
}

bool App::poll() {
    bool redraw = false;
    const uint64_t cv = m_net.connVersion();
    if (cv != m_conn_ver) {
        m_conn_ver = cv; redraw = true;
        const bool was = m_connected;
        m_connected = m_net.connected();
        if (m_connected) {
            m_engine_start_t = -1; m_engine_start_err.clear();
            cJSON* h = cJSON_Parse(m_net.helloText().c_str());
            m_engine_version = js(h, "engine_version"); m_engine_api = std::to_string((int)jn(h, "api"));
            if (h) cJSON_Delete(h);
            refreshProfiles(); m_profile_rev = -1;
            if (!was && m_page == Rig && m_sub == RigDetails) send("log_tail", "{\"n\":30}", false);
        } else m_busy.clear();
    }
    const uint64_t rv = m_net.rigVersion();
    if (rv != m_rig_ver) {
        m_rig_ver = rv; redraw = true;
        cJSON* n = cJSON_Parse(m_net.rigText().c_str());
        const std::string old_phase = js(m_rig, "phase");
        if (n) { if (m_rig) cJSON_Delete(m_rig); m_rig = n; }
        if (!m_toast.empty() && m_toast_level == 0 && js(m_rig, "phase") != old_phase && now_s() - m_toast_t > 3.0) m_toast.clear();
        const double rev = jn(m_rig, "profile.rev", -1);
        const std::string k = gameKey();
        if (rev != m_profile_rev || k != m_profile_key) { m_profile_rev = rev; refreshProfile(k); }
    }
    // APP48: the rig controllers present (USB identity) while one must be approved, or on the Rig page: every 3 s.
    if (m_connected && (js(m_rig, "phase") == "choose_board" || m_page == Rig) && now_s() - m_boards_t > 3.0 && !busy("boards_list")) { m_boards_t = now_s(); send("boards_list", "{}", false); }
    // Motion presets: on the Feel page every 3 s (the user's file may change; "allowed now" follows the rig setup)
    if (m_connected && m_page == Feel && m_sub == None && now_s() - m_presets_t > 3.0 && !busy("motion_presets")) { m_presets_t = now_s(); send("motion_presets", "{}", false); }
    std::vector<Reply> rs; m_net.takeReplies(rs);
    for (auto& r : rs) { handleReply(r); redraw = true; }
    const std::string k = gameKey();
    if (m_connected && k != m_profile_key && !busy("profile_get")) refreshProfile(k);
    if (m_plot_on) { const uint64_t pv = m_net.plotVersion(); if (pv != m_plot_ver) { m_plot_ver = pv; redraw = true; } }
    if (!m_toast.empty() && now_s() - m_toast_t > 12.0) { m_toast.clear(); redraw = true; }
    if (m_engine_start_t > 0 && !m_connected && now_s() - m_engine_start_t > 15.0) {
        m_engine_start_t = -1; m_engine_start_err = "The rig software did not answer within 15 seconds."; redraw = true;
    }
    return redraw;
}

void App::arm(const std::string& c) { m_confirm = c; m_confirm_t = now_s(); }
bool App::armed() const { return now_s() - m_confirm_t >= kConfirmDelay; }

// Round 5: the rig software's ONE definition (profile_get.return_s: measured on the rig controller's motion code), never a formula here.
double App::returnSeconds(int axis) const { return (axis >= 0 && axis < 6 && m_return_key == m_profile_key) ? m_return_s[axis] : 0.0; }

double App::nextTimer() const {
    double t = 1e9;
    if (!m_confirm.empty() && !armed()) t = std::min(t, kConfirmDelay - (now_s() - m_confirm_t) + 0.02);
    if (m_scroll_export > 0 && m_page == Settings) t = std::min(t, 0.02);   // round 5: the scroll needs the next frames (never spins elsewhere)
    if (!m_toast.empty()) t = std::min(t, 12.0 - (now_s() - m_toast_t) + 0.05);
    if (m_engine_start_t > 0) t = std::min(t, 15.0 - (now_s() - m_engine_start_t) + 0.05);
    return std::max(0.0, t);
}

// Round 3: the live graph can be opened from Drive too (the rail keeps "Drive" lit; Back returns there).
bool App::plotVisible() const { return (m_page == Feel || m_page == Drive) && (m_sub == FeelLive || m_sub == FeelAxis); }

std::string App::gameKey() const {
    if (!m_pick_game.empty()) return m_pick_game;
    const std::string a = js(m_rig, "game.key");
    if (!a.empty()) return a;
    cJSON* l = jget(m_profiles, "profiles");
    if (cJSON_IsArray(l) && l->child) return js(l->child, "key");
    return "";
}

std::string App::gameName(const std::string& key) const {
    cJSON* l = jget(m_profiles, "profiles");
    if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) if (js(x, "key") == key) return js(x, "name");
    return key.empty() ? std::string("no game") : key;
}

void App::go(Page p, Sub s) {
    if (p != m_page || s != m_sub) m_confirm.clear();
    if (p != Settings) m_scroll_export = 0;
    if (s != m_sub || p != m_page) { m_rig_scale.clear(); m_cmp_t.clear(); m_copied.clear(); }
    m_page = p; m_sub = s;
    const bool plot = plotVisible();
    if (plot != m_plot_on) { m_plot_on = plot; m_net.plotEnable(plot); }
    if (p == Games || (p == Feel && s == None)) refreshProfiles();
    if (p == Rig && s == RigDetails) send("log_tail", "{\"n\":30}", false);
}

void App::startEngine() {
    m_engine_start_err.clear();
    std::wstring exe(m_o.engine_exe.begin(), m_o.engine_exe.end());
    if (GetFileAttributesW(exe.c_str()) == INVALID_FILE_ATTRIBUTES) { m_engine_start_err = "The rig software program was not found: " + m_o.engine_exe; return; }
    std::wstring cmd = L"\"" + exe + L"\" " + std::wstring(m_o.engine_args.begin(), m_o.engine_args.end());
    STARTUPINFOW si = {}; si.cb = sizeof(si); PROCESS_INFORMATION pi = {};
    std::wstring dir = exe.substr(0, exe.find_last_of(L"\\/"));
    DWORD fl = DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP | CREATE_BREAKAWAY_FROM_JOB;   // never tied to this app
    BOOL ok = CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, fl, nullptr, dir.c_str(), &si, &pi);
    if (!ok) { fl &= ~DWORD(CREATE_BREAKAWAY_FROM_JOB); ok = CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, fl, nullptr, dir.c_str(), &si, &pi); }
    if (!ok) { m_engine_start_err = "Windows could not start the rig software (error " + std::to_string(GetLastError()) + ")."; return; }
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
    m_engine_start_t = now_s();
}

std::string App::truthJson() const {
    static const char* pn[] = {"drive", "feel", "rig", "games", "settings"};
    static const char* sn[] = {"", "feel_axis", "feel_live", "rig_details", "game_detail"};
    cJSON* o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "page", pn[m_page]); cJSON_AddStringToObject(o, "sub", sn[m_sub]);
    cJSON_AddNumberToObject(o, "depth", m_sub != None ? 2 : (m_page == Drive ? 0 : 1));
    cJSON_AddNumberToObject(o, "axis", m_axis); cJSON_AddBoolToObject(o, "live_all", m_live_all); cJSON_AddBoolToObject(o, "live_rig", m_live_rig); cJSON_AddBoolToObject(o, "engine_connected", m_connected);
    cJSON_AddStringToObject(o, "message", m_toast.c_str()); cJSON_AddNumberToObject(o, "message_level", m_toast_level);
    cJSON_AddStringToObject(o, "feel_game", gameKey().c_str()); cJSON_AddStringToObject(o, "export_file", m_export_file.c_str());
    cJSON_AddBoolToObject(o, "plot_on", m_plot_on); cJSON_AddNumberToObject(o, "pending", (double)m_busy.size());
    cJSON_AddNumberToObject(o, "live_mode", m_live_mode);
    cJSON_AddStringToObject(o, "sign_line", m_shown_sign.c_str());   // APP48 judge: the sign words under a one-motion panel
    cJSON_AddStringToObject(o, "compare_change", m_cmp_change.c_str());
    { cJSON* mk = cJSON_AddArrayToObject(o, "marks"); for (auto& m : m_marks) cJSON_AddItemToArray(mk, cJSON_CreateString(m.second.c_str())); }
    cJSON* sh = cJSON_AddObjectToObject(o, "shown");   // round 5, judge only: numbers as last drawn (return_feel_<axis>, return_why_<axis>)
    for (auto& kv : m_shown) cJSON_AddNumberToObject(sh, kv.first.c_str(), kv.second);
    cJSON* rc = cJSON_AddObjectToObject(o, "rects");   // round 4, judge only: where the persistent controls were drawn last
    for (auto& kv : m_rects) { cJSON* a = cJSON_CreateArray(); for (float f : kv.second) cJSON_AddItemToArray(a, cJSON_CreateNumber(std::round(f))); cJSON_AddItemToObject(rc, kv.first.c_str(), a); }
    cJSON* bt = cJSON_AddArrayToObject(o, "buttons");   // judge only: every button of the last whole frame [label, x0, y0, x1, y1, window x0, window x1]
    for (const auto& b : g_btns_last) {
        cJSON* a = cJSON_CreateArray(); cJSON_AddItemToArray(a, cJSON_CreateString(b.label.c_str()));
        for (float f : {b.x0, b.y0, b.x1, b.y1, b.wx0, b.wx1}) cJSON_AddItemToArray(a, cJSON_CreateNumber(std::round(f)));
        cJSON_AddItemToArray(bt, a);
    }
    char* t = cJSON_PrintUnformatted(o); std::string s = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(o);
    return s;
}

// ── the window ──────────────────────────────────────────────────────
void App::frame() {
    ImGuiIO& io = ImGui::GetIO();
    g_btns.clear();
    ImGui::SetNextWindowPos(ImVec2(0, 0)); ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::Begin("##root", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                 ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    topBar(io.DisplaySize.x);
    navRail(io.DisplaySize.y - 72);
    ImGui::SameLine(0, 0);
    content();
    toast();
    ImGui::End();
    g_btns_last = g_btns;
}

void App::topBar(float w) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(0, 0), ImVec2(w, 72), ImGui::GetColorU32(C_PANEL));
    ImGui::SetCursorPos(ImVec2(20, 8));
    ImGui::PushFont(g_head); ImGui::TextUnformatted("6DOF Rig"); ImGui::PopFont();
    if (m_connected && js(m_rig, "rig_load") == "unloaded") {   // round 6: the bench state as a visible tag in the header
        const ImVec2 q(140, 14); const char* tg = "BENCH TEST: arms bare";
        const ImVec2 ts = g_small->CalcTextSizeA(g_small->FontSize, 1e9f, 0, tg);
        dl->AddRectFilled(q, ImVec2(q.x + ts.x + 16, q.y + ts.y + 8), ImGui::GetColorU32(mix(C_PANEL, C_WARN, 0.35f)), 5.f);
        dl->AddText(g_small, g_small->FontSize, ImVec2(q.x + 8, q.y + 4), ImGui::GetColorU32(C_TEXT), tg);
    }
    ImGui::SetCursorPos(ImVec2(22, 44));
    ImGui::PushFont(g_small);
    // Round 3: the engine's short state (written to fit; round 2 clipped the long headline mid-word).
    if (!m_connected) ImGui::TextColored(C_WARN, "Rig software not running");
    else ImGui::TextColored(level_col(js(m_rig, "level", "info")), "%s", js(m_rig, "short", js(m_rig, "headline", "Connected").c_str()).c_str());
    ImGui::PopFont();
    ImGui::SetCursorPos(ImVec2(w - 200, 10));
    if (m_connected) {
        ImGui::PushFont(g_head);
        // Round 4: STOP in one place and size. Round 5: when nothing moves and nothing is about to (not following, not homing,
        // not starting) it shows "STOPPED" (dark, red outline) in the same place; it still works.
        // Round 6: a red STOP whenever pressing it would do something (the rig moves, or is about to by itself: following,
        // waiting for the game, homing, starting); otherwise NOT a button: a flat status in the same place that says what is true
        // ("Not moving", or "Stopped by you" only after the driver pressed STOP). Round 5's outlined "STOPPED" read as a toggle.
        const bool live = m_rig && (jb(m_rig, "attached") || jb(m_rig, "home.homing") || jb(m_rig, "motion.want_follow"));
        if (live) {
            ImGui::PushStyleColor(ImGuiCol_Button, C_ERR); ImGui::PushStyleColor(ImGuiCol_ButtonHovered, mix(C_ERR, ImVec4(1, 1, 1, 1), 0.08f)); ImGui::PushStyleColor(ImGuiCol_ButtonActive, mix(C_ERR, ImVec4(0, 0, 0, 1), 0.3f));
            if (ImGui::Button("STOP##top", ImVec2(180, 52))) send("stop", "{}", false, "stop");
            rect("stop");
            ImGui::PopStyleColor(3);
        } else {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const char* t = jb(m_rig, "stopped_by_you") ? "Stopped by you" : "Not moving";
            ImGui::PushFont(g_body);
            const ImVec2 ts = ImGui::CalcTextSize(t);
            dl->AddText(g_body, g_body->FontSize, ImVec2(p.x + 90 - ts.x * 0.5f, p.y + 26 - ts.y * 0.5f), ImGui::GetColorU32(C_DIM), t);
            ImGui::PopFont();
            ImGui::Dummy(ImVec2(180, 52)); rect("stop");
        }
        ImGui::PopFont();
    } else {
        // Round 2: no dead red button. STOP needs the rig software; say what the rig does meanwhile.
        const ImVec2 p = ImGui::GetCursorScreenPos();
        dl->AddRectFilled(p, ImVec2(p.x + 180, p.y + 52), ImGui::GetColorU32(C_PANEL2), 6.f);
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + 10, p.y + 6), ImGui::GetColorU32(C_TEXT), "STOP: not available");
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + 10, p.y + 26), ImGui::GetColorU32(C_DIM), "the rig is safe: see below");
    }
    ImGui::SetCursorPos(ImVec2(0, 72));
}

void App::navRail(float h) {
    static const char* names[PageCount] = {"Drive", "Feel", "Rig", "Games", "Settings"};
    ImGui::PushStyleColor(ImGuiCol_ChildBg, C_PANEL);
    ImGui::BeginChild("##nav", ImVec2(170, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
    ImGui::SetCursorPos(ImVec2(12, 14));
    for (int i = 0; i < PageCount; ++i) {
        ImGui::SetCursorPosX(12);
        ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.1f, 0.5f));
        if (Btn(names[i], ImVec2(146, 62), m_page == i ? K_SELECTED : K_GHOST)) go(Page(i));
        ImGui::PopStyleVar();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

void App::content() {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(22, 14));
    ImGui::BeginChild("##content", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding);
    ImGui::PopStyleVar();
    if (!m_connected && m_page != Drive) enginDownCard();
    switch (m_page) {
        case Drive: if (m_sub == FeelLive) pageLive(); else pageDrive(); break;
        case Feel: if (m_sub == FeelAxis) pageFeelAxis(); else if (m_sub == FeelLive) pageLive(); else pageFeel(); break;
        case Rig: if (m_sub == RigDetails) pageRigDetails(); else pageRig(); break;
        case Games: if (m_sub == GameDetail) pageGameDetail(); else pageGames(); break;
        case Settings: pageSettings(); break;
        default: break;
    }
    ImGui::EndChild();
}

bool App::backButton() {
    if (Btn("< Back", ImVec2(120, 46))) { go(m_page, None); return true; }
    return false;
}

void App::toast() {
    if (m_toast.empty()) return;
    ImGuiIO& io = ImGui::GetIO();
    // Right of the "BENCH TEST: arms bare" tag when it is shown (it starts at x 140; the toast at 250 covered it, screenshot
    // 07_stopped), so the rig's mode stays readable while a message shows.
    float x0 = 250;
    if (m_connected && js(m_rig, "rig_load") == "unloaded")
        x0 = std::max(x0, 140.f + g_small->CalcTextSizeA(g_small->FontSize, 1e9f, 0, "BENCH TEST: arms bare").x + 16.f + 12.f);
    const float x1 = io.DisplaySize.x - 220, y0 = 8, y1 = 64;
    if (x1 - x0 < 200) return;
    const ImVec4 c = m_toast_level == 2 ? C_ERR : m_toast_level == 1 ? C_WARN : C_OK;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), ImGui::GetColorU32(mix(C_PANEL, c, 0.45f)), 8.f);
    dl->AddText(g_small, g_small->FontSize, ImVec2(x1 - 22, y0 + 4), ImGui::GetColorU32(C_DIM), "x");
    dl->PushClipRect(ImVec2(x0 + 12, y0 + 4), ImVec2(x1 - 26, y1 - 2), true);
    dl->AddText(g_small, g_small->FontSize, ImVec2(x0 + 12, y0 + 5), ImGui::GetColorU32(C_TEXT), m_toast.c_str(), nullptr, x1 - x0 - 40);
    dl->PopClipRect();
    ImGui::SetCursorScreenPos(ImVec2(x0, y0));
    ImGui::SetNextItemAllowOverlap();
    if (ImGui::InvisibleButton("##toastx", ImVec2(x1 - x0, y1 - y0))) m_toast.clear();
}

void App::enginDownCard() {
    if (CardBegin("##enginedown", C_WARN)) {
        Head("The rig software is not running");
        ImGui::TextWrapped("This app shows and changes the rig through the rig software, which normally runs in the background from Windows start. "
                           "While it is stopped, nothing follows the game and this app cannot send STOP.");
        if (m_engine_start_t > 0) ImGui::TextColored(C_INFO, "Starting the rig software...");
        else {
            if (!m_engine_start_err.empty()) ImGui::TextColored(C_ERR, "%s", m_engine_start_err.c_str());
            if (Btn("Start the rig software", ImVec2(300, 54), K_PRIMARY)) startEngine();
        }
    }
    CardEnd();
    // Round 3: what protects the rig now, prominent and calm (round 2: a small grey line).
    if (CardBegin("##protect", C_INFO)) {
        ImGui::TextUnformatted("What protects the rig now");
        ImGui::BulletText("The rig controller on the rig keeps its own safety rules without this PC.");
        ImGui::BulletText("With no game data it holds still, then moves back to the middle slowly by itself.");
        ImGui::BulletText("In an emergency, press the physical E-stop button on the rig.");
    }
    CardEnd();
}

// Top view of the rig, motors 0..5. Positions: the three motor pairs of the base, the seat's front at the top.
// The numbering follows the controller's motor order 0..5 counter-clockwise from front right (Q: to be confirmed on the rig).
void App::rigDiagram(float w, float h, int highlight) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float cx = p.x + w * 0.5f, cy = p.y + h * 0.5f + 6, r = std::min(w, h) * 0.36f;
    dl->AddCircle(ImVec2(cx, cy), r + 18, ImGui::GetColorU32(C_PANEL2), 48, 2.f);
    // the platform (hexagon)
    ImVec2 hex[6];
    for (int i = 0; i < 6; ++i) { const float a = float((30 + 60 * i) * 3.14159265 / 180.0); hex[i] = ImVec2(cx + r * 0.55f * std::cos(a), cy - r * 0.55f * std::sin(a)); }
    dl->AddConvexPolyFilled(hex, 6, ImGui::GetColorU32(mix(C_PANEL2, C_BG, 0.3f)));
    dl->AddText(g_small, g_small->FontSize, ImVec2(cx - 22, cy - 9), ImGui::GetColorU32(C_DIM), "seat");
    // Round 3: orientation in words (seen from above, sitting facing the wheel), LEFT / RIGHT marks.
    dl->AddText(g_small, g_small->FontSize, ImVec2(cx - 48, p.y - 4), ImGui::GetColorU32(C_TEXT), "FRONT (wheel)");
    dl->AddText(g_small, g_small->FontSize, ImVec2(p.x - 2, cy - 9), ImGui::GetColorU32(C_TEXT), "LEFT");
    dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + w - 40, cy - 9), ImGui::GetColorU32(C_TEXT), "RIGHT");
    dl->AddText(g_small, g_small->FontSize, ImVec2(cx - 24, p.y + h + 2), ImGui::GetColorU32(C_DIM), "BACK");
    const bool power = jb(m_rig, "drives.power", true);
    float ang[6] = {70, 110, 190, 230, 310, 350};   // the engine's one layout table wins (rig_state.motors)
    cJSON* ms = jget(m_rig, "motors");
    if (cJSON_IsArray(ms)) { int i = 0; for (cJSON* x = ms->child; x && i < 6; x = x->next, ++i) ang[i] = (float)jn(x, "angle_deg", ang[i]); }
    for (int i = 0; i < 6; ++i) {
        const float a = float(ang[i] * 3.14159265 / 180.0);
        const ImVec2 c(cx + r * std::cos(a), cy - r * std::sin(a));
        const bool homed_i = ((int)jn(m_rig, "home.homed_mask") >> i) & 1;   // round 6: green only where the position is known
        const ImVec4 col = i == highlight ? C_ERR : (!power || !homed_i ? C_DIM : C_OK);
        dl->AddLine(c, ImVec2(cx + r * 0.55f * std::cos(a), cy - r * 0.55f * std::sin(a)), ImGui::GetColorU32(C_DIM), 2.f);
        dl->AddRectFilled(ImVec2(c.x - 17, c.y - 15), ImVec2(c.x + 17, c.y + 15), ImGui::GetColorU32(mix(C_PANEL2, col, i == highlight ? 0.9f : 0.35f)), 6.f);
        char t[4]; snprintf(t, sizeof(t), "%d", i);
        dl->AddText(g_body, g_body->FontSize, ImVec2(c.x - 5, c.y - 11), ImGui::GetColorU32(C_TEXT), t);
    }
    ImGui::Dummy(ImVec2(w, h + 20));
    if (w < 240) SmallDim("Green homed, grey unknown, red alarm.");
    else SmallDim("Seen from above, facing FRONT. Green = homed, grey = position not known, red = alarm.");
}

void App::rect(const char* name) {
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    m_rects[name] = {a.x, a.y, b.x, b.y};
}

// Round 4: automatic behaviour lives in ONE place (Settings > Automatic behaviour); Drive and Rig show the state from the rig
// software's one rule (rig_state.next.summary) and a link there. (Round 3 had a follow checkbox on Drive and an auto-home
// checkbox on Rig: a first-timer could untick the wrong one.)
void App::autoFollowLine() {
    // Round 6: a fixed 54 px region in every state (round 5 grew from 2 to 3 lines and moved the cards).
    const std::string t = js(m_rig, "next.summary");
    const float y0 = ImGui::GetCursorPosY(), x0 = ImGui::GetCursorPosX(), w = ImGui::GetContentRegionAvail().x;
    ImGui::PushFont(g_small); ImGui::PushStyleColor(ImGuiCol_Text, C_DIM);
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w - 230);
    ImGui::TextWrapped("%s", t.c_str());
    ImGui::PopTextWrapPos(); ImGui::PopStyleColor(); ImGui::PopFont();
    ImGui::SetCursorPos(ImVec2(x0 + w - 210, y0));
    if (Btn("Change in Settings >##auto", ImVec2(210, 36))) go(Settings);
    rect("auto_change");
    ImGui::SetCursorPosY(y0 + 62);
}

// The status card of the Drive page: what is going on, what to do, what happens next (one rule), the one action.
// Round 4: a FIXED height outside faults, so nothing below moves when a button appears or disappears.
void App::statusCard(bool compact) {
    (void)compact;
    if (!m_connected) { enginDownCard(); return; }
    if (!m_rig) { if (CardBegin("##status")) ImGui::TextUnformatted("Reading the rig's state..."); CardEnd(); return; }
    const std::string lv = js(m_rig, "level", "info");
    const int alarm = (int)jn(m_rig, "drives.alarm_drive", -1);
    const bool diagram = alarm >= 0 || has_action(m_rig, "power_wait");
    ImGui::PushStyleColor(ImGuiCol_ChildBg, C_PANEL);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 8.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(18, 12));
    const bool open = ImGui::BeginChild("##status", ImVec2(0, kCardH), ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_NoScrollbar);   // round 6: one height
    if (open) {
        { ImVec2 p = ImGui::GetWindowPos(); ImVec2 s = ImGui::GetWindowSize();
          ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + 8, p.y + s.y), ImGui::GetColorU32(level_col(lv)), 8.f, ImDrawFlags_RoundCornersLeft); }
        ImGui::PushFont(g_big); ImGui::TextColored(level_col(lv), "%s", js(m_rig, "headline").c_str()); ImGui::PopFont();
        const float top = ImGui::GetCursorPosY();
        if (diagram) {   // the arm diagram at the right; the text wraps left of it
            const float x0 = ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 250;
            ImGui::SetCursorPos(ImVec2(x0, top + 6)); ImGui::BeginGroup(); rigDiagram(220, 128, alarm); ImGui::EndGroup();
            ImGui::SetCursorPosY(top);
            ImGui::PushTextWrapPos(x0 - 24);
        }
        ImGui::TextWrapped("%s", js(m_rig, "detail").c_str());
        const std::string fix = js(m_rig, "fix"), nxt = js(m_rig, "next.now");
        const std::string ah = js(m_rig, "next.after_home"), po = js(m_rig, "next.power_on");
        // A "What to do" that only names the button on this card (Start) or the red STOP above, while "Next" already says what that
        // button does, is left out: on the rig the Stopped and Following cards said the same thing three times.
        const bool fix_is_button = (fix == "Press Start to follow the game." && has_action(m_rig, "follow")) ||
                                   (fix.rfind("Press STOP to stop following", 0) == 0 && nxt.find("STOP") != std::string::npos);
        if (!fix.empty() && fix != "Nothing to do." && !fix_is_button) { ImGui::PushStyleColor(ImGuiCol_Text, C_DIM); ImGui::TextWrapped("What to do: %s", fix.c_str()); ImGui::PopStyleColor(); }
        // "Next" from the one rule, unless the fix already says the same sentence.
        const bool said = (!ah.empty() && fix.find(ah) != std::string::npos && nxt.find(ah) != std::string::npos) || (!po.empty() && fix.find(po) != std::string::npos);
        if (!nxt.empty() && !said) { ImGui::PushStyleColor(ImGuiCol_Text, C_INFO); ImGui::TextWrapped("Next: %s", nxt.c_str()); ImGui::PopStyleColor(); }
        if (jb(m_rig, "home.homing")) ImGui::ProgressBar(float(jn(m_rig, "home.progress_pct") / 100.0), ImVec2(-1, 26), "");
        if (diagram) ImGui::PopTextWrapPos();
        // The action row: always at the bottom of the fixed card.
        ImGui::SetCursorPosY(kCardH - 12 - 54);
        if (diagram) {   // round 6: the power wait in the action row (the rig controller reports the power itself)
            ImGui::BeginGroup();
            ImGui::TextColored(C_INFO, "%s", has_action(m_rig, "power_cycle_wait") ? "Waiting to see the motor power go off..." : "Waiting to see the motor power come back on...");
            SmallDim("The rig controller reports it on its motor lines; nothing to confirm here.");
            ImGui::EndGroup();
            if (has_action(m_rig, "power_cycle_wait")) {
                ImGui::SameLine(); ImGui::AlignTextToFramePadding();
                if (Btn("Read the motor lines again", ImVec2(0, 48), K_NORMAL, !busy("drives_recheck"))) send("drives_recheck", "{}", true, "read the motor lines again");
            }
        }
        // APP48: the first-run steps and the board's own questions, each with its one action.
        if (has_action(m_rig, "approve_board")) {
            cJSON* pr = jget(m_boards, "present"); bool any = false;
            if (cJSON_IsArray(pr)) for (cJSON* x = pr->child; x; x = x->next) {
                if (jb(x, "approved")) continue;
                any = true;
                const std::string ser = js(x, "serial");
                if (Btn(("Approve the rig controller " + ser + "##ap" + ser).c_str(), ImVec2(0, 54), K_PRIMARY, !busy("board_approve")))
                    send("board_approve", "{\"serial\":\"" + esc(ser) + "\",\"name\":\"rig\"}", true, "approve the rig controller");
                rect("approve_board"); ImGui::SameLine();
            }
            if (!any) { ImGui::AlignTextToFramePadding(); ImGui::TextColored(C_WARN, "No rig controller is plugged in (USB): plug it in; it shows up here."); }
        }
        if (has_action(m_rig, "autohome_yes")) {
            if (Btn("Yes, home by itself", ImVec2(300, 54), K_PRIMARY, !busy("autohome_offer"))) send("autohome_offer", "{\"answer\":\"yes\"}", true, "switch homing by itself on");
            rect("autohome_yes");
            ImGui::SameLine();
            if (Btn("Not now", ImVec2(180, 54), K_NORMAL, !busy("autohome_offer"))) send("autohome_offer", "{\"answer\":\"later\"}", true, "answer the question");
            rect("autohome_later");
        }
        if (has_action(m_rig, "gear_confirm")) {
            const int gear = (int)jn(m_rig, "board.gear");
            if (Btn(("Confirm drive gear " + std::to_string(gear)).c_str(), ImVec2(320, 54), K_PRIMARY, !busy("gear_confirm") && gear > 0)) send("gear_confirm", "{\"gear\":" + std::to_string(gear) + "}", true, "confirm the drive gear");
        }
        if (has_action(m_rig, "pause_resume")) {
            if (Btn("Resume", ImVec2(260, 54), K_PRIMARY, !busy("pause_resume"))) send("pause_resume", "{}", true, "resume after the pause");
        }
        if (has_action(m_rig, "load")) {
            if (Btn("Save: platform mounted on the arms", ImVec2(360, 54), K_PRIMARY, !busy("rig_load_set"))) send("rig_load_set", "{\"load\":\"loaded\"}", true, "save the rig setup");
            ImGui::SameLine();
            if (Btn("Save: arms bare (bench test)", ImVec2(320, 54), K_PRIMARY, !busy("rig_load_set"))) send("rig_load_set", "{\"load\":\"unloaded\"}", true, "save the rig setup");
        }
        if (has_action(m_rig, "home")) {
            if (Btn(busy("home") ? "Working..." : "Home the rig", ImVec2(260, 54), K_PRIMARY, !busy("home"))) send("home", "{}", true, "home the rig");
            // APP48: the board's start guard asked the driver to look at the arms: the two confirmations, one click each
            if (has_action(m_rig, "home_below")) { ImGui::SameLine(); if (Btn("The arms are below home: home##hb", ImVec2(0, 54), K_NORMAL, !busy("home"))) send("home", "{\"confirm\":\"below\"}", true, "home the rig (arms below home)"); rect("home_below"); }
            if (has_action(m_rig, "home_above")) { ImGui::SameLine(); if (Btn("The arms are above home: home##ha", ImVec2(0, 54), K_NORMAL, !busy("home"))) send("home", "{\"confirm\":\"above\"}", true, "home the rig (arms above home)"); rect("home_above"); }
        }
        if (has_action(m_rig, "follow")) {
            if (Btn(busy("follow") ? "Starting..." : "Start", ImVec2(260, 54), K_PRIMARY, !busy("follow"))) send("follow", "{}", true, "start following the game");
        }
        if (has_action(m_rig, "open_feel")) {   // phase run_ended: the fix is on the Feel page (strength, smoothing)
            if (has_action(m_rig, "follow")) ImGui::SameLine();
            if (Btn("Open the Feel page >##runend", ImVec2(280, 54), K_NORMAL)) go(Feel);
            rect("open_feel");
        }
        if (has_action(m_rig, "profile_resend")) {
            if (Btn(busy("profile_resend") ? "Sending..." : "Send settings again", ImVec2(300, 54), K_PRIMARY, !busy("profile_resend"))) send("profile_resend", "{}", true, "send the game settings again");
        }
    }
    ImGui::EndChild(); ImGui::PopStyleVar(2); ImGui::PopStyleColor(); ImGui::Dummy(ImVec2(0, 2));
}

void App::strengthRow(const char* id, bool big) {
    const std::string key = gameKey();
    const bool have = m_profile && m_profile_key == key;
    const int v = have ? (int)std::lround(jn(m_profile, "cue.gain_milli") / 10.0) : 0;
    ImGui::PushID(id);
    ImGui::AlignTextToFramePadding();
    if (big) { ImGui::PushFont(g_head); ImGui::Text("Motion strength"); ImGui::PopFont(); ImGui::SameLine(); ImGui::AlignTextToFramePadding(); SmallDim("for %s", gameName(key).c_str()); }
    else { ImGui::Text("Motion strength"); ImGui::SameLine(200); }   // round 4: one name on Drive and Feel; round 5: one line on Feel
    if (!have) { Dim("Waiting for the game's settings..."); ImGui::PopID(); return; }
    const bool ok = m_connected && !busy("profile_set");
    if (Btn("-5", ImVec2(56, 46), K_NORMAL, ok && v > 0)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"gain_milli\":" + std::to_string(std::max(0, v - 5) * 10) + "}", true, "motion strength");
    ImGui::SameLine();
    int val = m_drag_strength >= 0 ? (int)m_drag_strength : v;
    bool commit = false;
    // APP48: Assetto Corsa ships 45 %; 65.6 % is the value of the last rig runs (run3/run4). On Feel two
    // named one-click values at the end of this same line (nothing below moves): the first minutes at 45 %, then 65.6 %.
    const bool named = !big && key == "assetto_corsa";
    if (ValueSlider("##s", &val, 200, std::max(150.f, ImGui::GetContentRegionAvail().x - 170 - (named ? 330.f : 0.f)), ok, commit)) m_drag_strength = float(val);
    if (big) rect("strength_slider");
    if (commit) { send("profile_set", "{\"key\":\"" + esc(key) + "\",\"gain_milli\":" + std::to_string(val * 10) + "}", true, "motion strength"); m_drag_strength = -1; }
    else if (!ImGui::IsItemActive() && !ImGui::IsMouseDown(0)) m_drag_strength = -1;
    ImGui::SameLine();
    if (Btn("+5", ImVec2(56, 46), K_NORMAL, ok && v < 200)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"gain_milli\":" + std::to_string(std::min(200, v + 5) * 10) + "}", true, "motion strength");
    if (named) {
        const int g = (int)jn(m_profile, "cue.gain_milli");
        ImGui::SameLine();
        if (Btn("45 % start##s450", ImVec2(110, 46), g == 450 ? K_SELECTED : K_NORMAL, ok)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"gain_milli\":450}", true, "motion strength 45 % (start value)");
        rect("strength_450"); if (ImGui::IsItemHovered()) ImGui::SetTooltip("The shipped start value: drive the first minutes with it.");
        ImGui::SameLine();
        if (Btn("65.6 % last rig runs##s656", ImVec2(200, 46), g == 656 ? K_SELECTED : K_NORMAL, ok)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"gain_milli\":656}", true, "motion strength 65.6 % (as in the last rig runs)");
        rect("strength_656"); if (ImGui::IsItemHovered()) ImGui::SetTooltip("The strength of the last real rig runs (run 3 / run 4): the working value after the first minutes.");
    }
    if (big) SmallDim("100 %% = all of the game's motion. %s", kEase);
    ImGui::PopID();
}

void App::undoButton(const std::string& key, bool whole) {
    cJSON* u = jget(m_rig, "undo");
    if (!cJSON_IsArray(u)) return;
    for (cJSON* x = u->child; x; x = x->next) if (js(x, "key") == key) {
        // Round 5: the engine's label names the change ("Undo: Bumps smoothing Medium -> Off") or, for a copy or a reset, says that
        // all of the game's settings come back. Always drawn LAST in its row, so nothing moves when it appears.
        const std::string kind = js(x, "kind", "one");
        if (!whole && kind != "one") return;
        const std::string label = js(x, "label", js(x, "what").c_str());
        if (Btn((label + "##undo" + key).c_str(), ImVec2(0, 46), K_NORMAL, !busy("profile_undo")))
            send("profile_undo", "{\"key\":\"" + esc(key) + "\"}", true, "undo");
        rect("undo");
        return;
    }
}

// ── Drive (depth 0) ─────────────────────────────────────────────────
void App::pageDrive() {
    statusCard(false);
    if (!m_connected || !m_rig) return;
    autoFollowLine();
    const float w = (ImGui::GetContentRegionAvail().x - 24) / 3.f;
    auto tile = [&](const char* id, const char* title, const std::string& value, const std::string& sub, ImVec4 col, Page target, Sub tsub) {
        ImGui::PushStyleColor(ImGuiCol_Button, C_PANEL); ImGui::PushStyleColor(ImGuiCol_ButtonHovered, C_PANEL2); ImGui::PushStyleColor(ImGuiCol_ButtonActive, C_PANEL2);
        ImVec2 p = ImGui::GetCursorScreenPos();
        if (ImGui::Button(id, ImVec2(w, 110))) go(target, tsub);
        rect(id + 2);
        ImGui::PopStyleColor(3);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + 16, p.y + 10), ImGui::GetColorU32(C_DIM), title);
        dl->AddText(g_head, g_head->FontSize, ImVec2(p.x + 16, p.y + 34), ImGui::GetColorU32(col), value.c_str());
        dl->AddText(g_small, g_small->FontSize, ImVec2(p.x + 16, p.y + 76), ImGui::GetColorU32(C_DIM), sub.c_str(), nullptr);
    };
    const std::string gname = js(m_rig, "game.name");
    const bool active = jb(m_rig, "game.active");
    std::string gsub = active ? board_words(js(m_rig, "profile.board")) : "Last used; the rig is not following it now";
    ImVec4 gcol = js(m_rig, "profile.board") == "not_accepted" ? C_ERR : C_TEXT;
    if (!jb(m_rig, "profile.tested", true)) gsub += " | not tested on the rig";
    tile("##tgame", "GAME  >", gname.empty() ? std::string("None") : gname, gsub, gcol, Games, None);
    ImGui::SameLine(0, 12);
    // Round 4: the tile says, in every state, what the game sends and what the rig does with it (2 s window, said on the tile).
    const bool flowing = jb(m_rig, "game.data_flowing"), following = jb(m_rig, "game.rig_following"), attached = jb(m_rig, "attached");
    const int hz = (int)jn(m_rig, "game.data_hz"), rpeak = (int)jn(m_rig, "game.rig_peak_pct");
    std::string dval, dsub; ImVec4 dcol = C_DIM;
    if (js(m_rig, "phase") == "axis_test") { dval = "Motion test"; dsub = "no game: the rig software moves the rig, step " + std::to_string((int)jn(m_rig, "axis_test.step_index")) + " of " + std::to_string((int)jn(m_rig, "axis_test.steps_total")); dcol = C_INFO; }
    else if (flowing && js(m_rig, "phase") == "easing_in") { dval = "Easing in"; dsub = "gently at first; game sends " + std::to_string(hz) + "/s"; dcol = C_OK; }   // round 5: no number the preview cannot know
    // The peak comes rounded to 5 %: 0 means under 2.5 % (a parked car, a menu with data). "Rig moving, up to 0 %" read as a
    // contradiction on the rig (screenshot 03_following); say what is true instead.
    else if (flowing && following && rpeak < 5) { dval = "Following, nearly still"; dsub = "under 3 % of its range (last 2 s); game sends " + std::to_string(hz) + "/s"; dcol = C_OK; }
    else if (flowing && following) { dval = "Rig moving, up to " + std::to_string(rpeak) + " %"; dsub = "of its range (last 2 s); game sends " + std::to_string(hz) + "/s"; dcol = C_OK; }
    else if (flowing) { dval = "Game sending " + std::to_string(hz) + "/s"; dsub = "The rig is not following it now"; }
    else if (attached || active) { dval = "Waiting for the game"; dsub = "The game is not sending motion now"; }
    else { dval = "Game not read yet"; dsub = "The rig software starts listening when the rig starts"; }
    tile("##tmotion", "MOTION: OPEN THE LIVE GRAPH  >", dval, dsub, dcol, Drive, FeelLive);
    ImGui::SameLine(0, 12);
    const std::string load = js(m_rig, "rig_load");
    const bool homed = (int)jn(m_rig, "home.homed_mask") == 63, homing = jb(m_rig, "home.homing");
    const bool alarm = (int)jn(m_rig, "drives.alarm_drive", -1) >= 0;
    const bool after_alarm = alarm || jb(m_rig, "drives.alarm_episode");   // APP48: the engine's alarm episode (from the board's lines)
    std::string rval = load.empty() ? std::string("Setup needed") : homing ? std::string("Homing...") : homed ? std::string("Homed")
                     : after_alarm ? std::string("Needs homing (alarm)") : std::string("Needs homing");
    tile("##trig", "RIG  >", rval,
         (load.empty() ? std::string("Choose what is on the arms") : load_words(load)) + (alarm ? ", MOTOR ALARM" : jb(m_rig, "drives.power", true) ? ", motor power on" : ", motor power OFF"),
         load.empty() || (!homed && !homing) ? (alarm ? C_ERR : C_WARN) : C_TEXT, Rig, None);
    // Round 5: during a motor alarm or with the motor power off the card above is tall; the strength control then shrinks to one
    // line (nothing to tune while nothing moves), so nothing important sits below the window edge.
    const bool fault_view = alarm || has_action(m_rig, "power_wait");
    if (CardBegin("##strength")) {
        if (fault_view && m_profile) { ImGui::AlignTextToFramePadding(); ImGui::Text("Motion strength %d %%", (int)std::lround(jn(m_profile, "cue.gain_milli") / 10.0)); ImGui::SameLine(); SmallDim("for %s: the control comes back here when the alarm is cleared.", gameName(gameKey()).c_str()); }
        else strengthRow("drive", true);
    }
    CardEnd();
}

// ── Feel (depth 1) ──────────────────────────────────────────────────
void App::pageFeel() {
    if (!m_connected) return;
    const std::string key = gameKey();
    ImGui::PushFont(g_head); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Motion feel for"); ImGui::PopFont(); ImGui::SameLine();
    cJSON* l = jget(m_profiles, "profiles");
    if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) {
        const std::string k = js(x, "key");
        if (Btn((js(x, "name") + "##fg" + k).c_str(), ImVec2(0, 44), k == key ? K_SELECTED : K_NORMAL)) m_pick_game = k;
        ImGui::SameLine();
    }
    ImGui::SameLine(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 170);
    if (Btn("Live graph >", ImVec2(170, 44))) go(Feel, FeelLive);
    // Always one line here (round 1: it appeared and vanished, the page jumped).
    SmallDim("%s", (jb(m_rig, "motion.moving") || jb(m_rig, "motion.applying")) && js(m_rig, "game.key") == key
                       ? kEase
                       : "Changes are saved at once and used the next time the rig follows this game.");
    const bool have = m_profile && m_profile_key == key;
    const bool ok = m_connected && have && !busy("profile_set");
    presetsCard();
    if (CardBegin("##fstr")) strengthRow("feel", false);
    CardEnd();
    if (CardBegin("##ftilt")) {
        ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Seat tilt for braking and long corners"); ImGui::SameLine(390);
        const int lv = have ? (int)jn(m_profile, "cue.tilt.level") : 0, lvs = have ? (int)jn(m_profile, "cue.tilt.levels", 4) : 4;
        for (int i = 0; i <= lvs; ++i) {
            char b[32]; if (i) snprintf(b, sizeof(b), "%d##t%d", i, i); else snprintf(b, sizeof(b), "Off##t0");
            if (Btn(b, ImVec2(70, 42), i == lv ? K_SELECTED : K_NORMAL, ok)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"tilt_level\":" + std::to_string(i) + "}", true, i ? "seat tilt " + std::to_string(i) : std::string("seat tilt off"));
            ImGui::SameLine();
        }
        ImGui::NewLine();
        SmallDim("Holds braking and long-corner pushes longer (one setting for both). Off = none, 4 = most.");
        // The seat tilt's own settings (profile fields of COM:TILT, checked by the rig controller's digest): used at Seat tilt 1-4.
        struct Step { const char* name; int v; };
        struct Row { const char* label; const char* key; const char* field; const Step* steps; int n; const char* what; };
        static const Step kSpeed[4] = {{"Slow", 1500}, {"Normal", 3000}, {"Quick", 4500}, {"Fastest", 6000}};
        static const Step kShare[4] = {{"Low", 35}, {"Normal", 70}, {"More", 110}, {"Most", 150}};
        static const Step kSplit[3] = {{"Long pushes", 200}, {"Normal", 500}, {"Shorter too", 1000}};
        static const Row kRows[4] = {{"Tilt speed", "tilt_rate_mdps", "cue.tilt.rate_mdps", kSpeed, 4, "tilt speed"},
                                     {"Tilt share: braking", "tilt_k_surge_milli", "cue.tilt.k_surge_milli", kShare, 4, "tilt share of braking"},
                                     {"Tilt share: corners", "tilt_k_sway_milli", "cue.tilt.k_sway_milli", kShare, 4, "tilt share of corners"},
                                     {"Counts as sustained", "tilt_lp_mhz", "cue.tilt.lp_mhz", kSplit, 3, "what counts as sustained for the tilt"}};
        for (const Row& rw : kRows) {
            ImGui::PushID(rw.key);
            ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted(rw.label); ImGui::SameLine(390);
            const int cur = have ? (int)jn(m_profile, rw.field) : -1;
            for (int k = 0; k < rw.n; ++k) {
                if (Btn(rw.steps[k].name, ImVec2(130, 38), cur == rw.steps[k].v ? K_SELECTED : K_NORMAL, ok && lv > 0))
                    send("profile_set", "{\"key\":\"" + esc(key) + "\",\"" + rw.key + "\":" + std::to_string(rw.steps[k].v) + "}", true, std::string(rw.what) + " " + rw.steps[k].name);
                ImGui::SameLine();
            }
            bool known = false; for (int k = 0; k < rw.n; ++k) known = known || cur == rw.steps[k].v;
            if (have && !known) { ImGui::AlignTextToFramePadding(); ImGui::TextColored(C_DIM, "custom (%d)", cur); } else ImGui::NewLine();
            ImGui::PopID();
        }
        SmallDim(lv > 0 ? "Faster tilting shows more of short braking; above Normal the lean itself may be felt. A bigger share leans further (at most 4 degrees). Tilt uses arm travel, not speed."
                        : "These apply when Seat tilt is 1-4.");
    }
    CardEnd();
    if (CardBegin("##faxes")) {
        // columns (round 2: smoothing and return-to-middle visible on every row, no overlap at 1100 px)
        const float cMinus = 262, cSlider = 318, cPlus = 392, cSmooth = 538, cRet = 616, cAdj = 734;   // round 4: no tiny row slider
        ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Each motion"); ImGui::SameLine(cMinus);
        // Round 5: symptom shortcuts (the driver's words lead to the right control)
        if (Btn("Stays pushed over in corners? >##sy1", ImVec2(0, 36))) { m_axis = 1; go(Feel, FeelAxis); }
        rect("sym_corner");
        ImGui::SameLine(); if (Btn("Harsh bumps? >##sy2", ImVec2(0, 36))) { m_axis = 2; go(Feel, FeelAxis); }
        ImGui::SetCursorPosX(cMinus); SmallDim("strength (x the Motion strength)");
        ImGui::SameLine(cSmooth); SmallDim("smoothing");
        ImGui::SameLine(cRet); SmallDim("return to middle");
        for (int i = 0; i < 6; ++i) {
            ImGui::PushID(i);
            const int v = have ? (int)std::lround(jai(m_profile, "cue.cueax.gain_milli", i, 1000) / 10.0) : 100;
            const float y0 = ImGui::GetCursorPosY();
            ImGui::SetCursorPosY(y0 + 9); ImGui::TextColored(kAxisCol[i], "%s", kAxis[i]);   // round 5: one line per motion (the page fits)
            const float y1 = y0 + 42;
            ImGui::SetCursorPos(ImVec2(cMinus, y0 + 2));
            if (Btn("-10", ImVec2(46, 40), K_NORMAL, ok && v > 0)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"axis\":" + std::to_string(i) + ",\"axis_gain_milli\":" + std::to_string(std::max(0, v - 10) * 10) + "}", true, std::string(kAxis[i]) + " strength " + std::to_string(std::max(0, v - 10)) + " %");
            ImGui::SameLine(cSlider);
            int val = v; bool commit = false;
            ImGui::AlignTextToFramePadding(); ImGui::Text("%3d %%", val); (void)ok;
            if (commit) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"axis\":" + std::to_string(i) + ",\"axis_gain_milli\":" + std::to_string(val * 10) + "}", true, std::string(kAxis[i]) + " strength " + std::to_string(val) + " %");
            ImGui::SameLine(cPlus);
            if (Btn("+10", ImVec2(46, 40), K_NORMAL, ok && v < 200)) send("profile_set", "{\"key\":\"" + esc(key) + "\",\"axis\":" + std::to_string(i) + ",\"axis_gain_milli\":" + std::to_string(std::min(200, v + 10) * 10) + "}", true, std::string(kAxis[i]) + " strength " + std::to_string(std::min(200, v + 10)) + " %");
            ImGui::SameLine(cSmooth); ImGui::AlignTextToFramePadding();
            const int si = have ? smooth_index((int)jai(m_profile, "cue.cueax.lp_mhz", i, -1)) : 0;
            ImGui::TextUnformatted(si >= 0 ? kSmoothName[si] : "Custom");
            ImGui::SameLine(cRet); ImGui::AlignTextToFramePadding();
            const int def = m_wash_default[i] > 0 ? m_wash_default[i] : 500;
            const int ri = have ? ret_index(def, (int)jai(m_profile, "cue.washout.hp_mhz", i, 0)) : 2;
            ImGui::TextUnformatted(ri >= 0 ? kRetName[ri] : "Custom");
            ImGui::SameLine(cAdj);
            if (Btn("Adjust >", ImVec2(92, 40))) { m_axis = i; go(Feel, FeelAxis); }
            if (i == 5) rect("feel_adjust5");
            ImGui::SetCursorPosY(y0 + 46); (void)y1;   // round 5: fixed row pitch (the six rows fit the window)
            ImGui::PopID();
        }
    }
    CardEnd();
    // Round 5: the reset first, at a fixed width in both states; the undo (when there is one) after it, so nothing moves.
    if (m_confirm == "reset_feel") {
        if (Btn("Click again: reset ALL feel settings of this game##rf", ImVec2(470, 46), K_DANGER, ok && armed())) { send("profile_reset", "{\"key\":\"" + esc(key) + "\"}", true, "all feel settings back to the defaults"); m_confirm.clear(); }
    } else if (Btn("Reset feel to defaults##rf", ImVec2(470, 46), K_NORMAL, ok)) arm("reset_feel");
    rect("feel_reset");
    ImGui::SameLine(); undoButton(key);
}

// Feel: the motion presets (engine motion_presets): named sets of speed cap, arm travel, strength and pose filter, taken at the next
// Start. One line with the preset in force; unfolded, one row per preset with its words, its figures and "Use". Bench-only presets are
// marked in red and need a second click; the engine refuses them unless the rig setup is "arms bare (bench test)".
void App::presetsCard() {
    if (!CardBegin("##fpre")) { CardEnd(); return; }
    const std::string an = js(m_presets, "active.name"), at = js(m_presets, "active.title");
    const bool moving = jb(m_rig, "motion.moving") || jb(m_rig, "motion.applying");
    ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Motion preset"); ImGui::SameLine(200);
    if (!m_presets) ImGui::TextColored(C_DIM, "reading...");
    else if (an.empty()) ImGui::TextColored(C_DIM, "none chosen (the rig software's own speed limits)");
    else {
        ImGui::TextUnformatted(at.c_str());
        if (jb(m_presets, "active.bench_only")) { ImGui::SameLine(); ImGui::TextColored(C_ERR, "BENCH ONLY"); }
        if (!jb(m_presets, "active.matches")) { ImGui::SameLine(); ImGui::TextColored(C_WARN, "(changed since)"); }
    }
    ImGui::SameLine(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 230);
    if (Btn(m_presets_open ? "Hide the presets##pr" : "Choose a preset >##pr", ImVec2(230, 42))) { m_presets_open = !m_presets_open; m_presets_t = -10; }
    rect("feel_presets");
    if (!m_presets_open || !m_presets) {
        SmallDim("A preset sets the speed cap, arm travel, Motion strength and smoothing together; it is used from the next Start.");
        CardEnd(); return;
    }
    {   // changed since (strength, filter or travel moved after the preset was chosen)
        cJSON* d = jget(m_presets, "active.changed_since"); std::string t;
        if (cJSON_IsArray(d)) for (cJSON* x = d->child; x; x = x->next) t += (t.empty() ? "" : "; ") + std::string(x->valuestring);
        if (!t.empty()) SmallDim("Changed since the preset was chosen: %s.", t.c_str());
    }
    SmallDim(moving ? "Press STOP first: a preset is used from the next Start." : "Used from the next Start. Figures: offline on a recorded lap (simulated rig controller), arm speed and acceleration at the arm tip.");
    const bool ok = m_connected && !busy("motion_preset_apply") && !moving;
    cJSON* l = jget(m_presets, "presets");
    if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) {
        const std::string n = js(x, "name"), t = js(x, "title");
        const bool bench = jb(x, "bench_only"), act = jb(x, "active"), allowed = jb(x, "allowed_now");
        ImGui::PushID(n.c_str());
        ImGui::Separator();
        ImGui::PushFont(g_head); ImGui::TextUnformatted(t.c_str()); ImGui::PopFont();
        if (bench) { ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::TextColored(C_ERR, "BENCH ONLY: never with the platform on the arms"); }
        if (js(x, "source") == "user") { ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::TextColored(C_DIM, "(your preset)"); }
        ImGui::SameLine(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 200);
        const std::string cid = "preset:" + n;
        if (act) Btn("In use##use", ImVec2(200, 40), K_SELECTED, false);
        else if (bench && m_confirm == cid) {
            if (Btn("Click again: bench only##use", ImVec2(200, 40), K_DANGER, ok && allowed && armed())) { send("motion_preset_apply", "{\"name\":\"" + esc(n) + "\"}", true, "choose the motion preset " + t); m_confirm.clear(); }
        } else if (Btn("Use this preset##use", ImVec2(200, 40), bench ? K_DANGER : K_NORMAL, ok && allowed)) {
            if (bench) arm(cid); else send("motion_preset_apply", "{\"name\":\"" + esc(n) + "\"}", true, "choose the motion preset " + t);
        }
        Dim("%s", js(x, "description").c_str());
        char f[320];
        snprintf(f, sizeof(f), "Speed cap %.0f \xC2\xB0/s   |   arm travel \xC2\xB1%g\xC2\xB0   |   Motion strength %g %%   |   smoothing (pose filter) %g Hz",
                 jn(x, "speed_cap_dps"), jn(x, "run_window_deg"), jn(x, "strength_pct"), jn(x, "pose_filter_hz"));
        ImGui::TextUnformatted(f);
        if (cJSON_IsObject(jget(x, "offline"))) {
            std::string o = "Offline:";
            if (jn(x, "offline.peak_dps", -1) >= 0) { snprintf(f, sizeof(f), " peak arm speed %.0f \xC2\xB0/s", jn(x, "offline.peak_dps")); o += f; }
            if (jn(x, "offline.peak_g", -1) >= 0) { snprintf(f, sizeof(f), ", peak %.2f g at the arm tip", jn(x, "offline.peak_g")); o += f; }
            if (jn(x, "offline.travel_used_pct", -1) >= 0) { snprintf(f, sizeof(f), ", %.0f %% of the travel used", jn(x, "offline.travel_used_pct")); o += f; }
            SmallDim("%s.", o.c_str());
        } else SmallDim("No offline figures for this preset.");
        if (!allowed && !act) ImGui::TextColored(C_WARN, "%s", js(x, "why_not").c_str());
        ImGui::PopID();
    }
    cJSON* pr = jget(m_presets, "problems");
    if (cJSON_IsArray(pr) && pr->child) { ImGui::Separator(); for (cJSON* x = pr->child; x; x = x->next) ImGui::TextColored(C_WARN, "%s", x->valuestring); }
    SmallDim("Your own presets: %s (same form as the shipped file).", js(m_presets, "user_file").c_str());
    CardEnd();
}

// Feel > one motion (depth 2)
void App::pageFeelAxis() {
    if (backButton()) return;
    const int i = m_axis;
    const std::string key = gameKey();
    ImGui::SameLine(); ImGui::PushFont(g_head); ImGui::AlignTextToFramePadding(); ImGui::TextColored(kAxisCol[i], "%s", kAxis[i]); ImGui::PopFont();
    ImGui::SameLine(); ImGui::AlignTextToFramePadding(); SmallDim("(%s) %s", gameName(key).c_str(), kAxisSym[i]);
    const bool have = m_profile && m_profile_key == key;
    const bool ok = m_connected && have && !busy("profile_set");
    const std::string base = "{\"key\":\"" + esc(key) + "\",\"axis\":" + std::to_string(i);
    SmallDim("%s", (jb(m_rig, "motion.moving") || jb(m_rig, "motion.applying")) && js(m_rig, "game.key") == key ? kEase : "Changes are saved at once and used the next time the rig follows this game.");
    if (CardBegin("##axs")) {
        ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Strength"); ImGui::SameLine(200);
        int v = have ? (int)std::lround(jai(m_profile, "cue.cueax.gain_milli", i, 1000) / 10.0) : 100; bool commit = false;
        ValueSlider("##axg", &v, 200, ImGui::GetContentRegionAvail().x - 90, ok, commit);
        if (commit) send("profile_set", base + ",\"axis_gain_milli\":" + std::to_string(v * 10) + "}", true, std::string(kAxis[i]) + " strength " + std::to_string(v) + " %");
    }
    CardEnd();
    if (CardBegin("##axsm")) {
        ImGui::TextUnformatted("Smoothing");
        SmallDim("Takes the sharp edges off this motion (harsh, jerky or buzzy). Off = the game's motion as it comes. More smoothing = softer, a little later.");
        const int si = have ? smooth_index((int)jai(m_profile, "cue.cueax.lp_mhz", i, -1)) : 0;
        for (int k = 0; k < 4; ++k) {
            if (Btn((std::string(kSmoothName[k]) + "##sm").c_str(), ImVec2(130, 46), si == k ? K_SELECTED : K_NORMAL, ok))
                send("profile_set", base + ",\"axis_lp_mhz\":" + std::to_string(kSmoothMhz[k]) + "}", true, std::string(kAxis[i]) + " smoothing " + kSmoothName[k]);
            if (k == 0) rect("axis_smooth0");
            ImGui::SameLine();
        }
        ImGui::NewLine();
    }
    CardEnd();
    if (CardBegin("##axwo")) {
        ImGui::TextUnformatted("Return to the middle");
        SmallDim("How soon the rig eases back to the middle after a push, so the push does not stay. Sooner = shorter, softer pushes and more room for the next one. Game default = this game's own setting for this motion (it differs per motion).");
        const int hp = have ? (int)jai(m_profile, "cue.washout.hp_mhz", i, 0) : 0;
        if (hp <= 0) Dim("Now: this motion does not return by itself.");
        else { const double rs = returnSeconds(i); m_shown["return_feel_" + std::to_string(i)] = std::round(rs * 10) / 10;
               ImGui::Text("%s", returnText(i).c_str()); }
        if (i <= 1) {   // round 5: long braking / corner pushes are carried by seat tilt, not by this motion
            const int tl = have ? (int)jn(m_profile, "cue.tilt.level") : 0;
            ImGui::AlignTextToFramePadding(); SmallDim("Long pushes (long corners, long braking) are held by seat tilt, now %s.", tl ? std::to_string(tl).c_str() : "off");
            ImGui::SameLine(); if (Btn("Seat tilt >##stl", ImVec2(0, 34))) go(Feel);
        }
        const int def = m_wash_default[i] > 0 ? m_wash_default[i] : (hp > 0 ? hp : 500);
        const int ri = ret_index(def, hp);
        for (int k = 0; k < 5; ++k) {
            if (Btn((std::string(kRetName[k]) + "##wo").c_str(), ImVec2(130, 46), k == ri ? K_SELECTED : K_NORMAL, ok))
                send("profile_set", base + ",\"axis_wash_hp_mhz\":" + std::to_string(ret_value(def, k)) + "}", true, std::string(kAxis[i]) + " return to the middle: " + kRetName[k]);
            ImGui::SameLine();
        }
        ImGui::NewLine();
    }
    CardEnd();
    if (CardBegin("##axlive")) {
        const bool keep = m_live_rig; m_live_rig = true;
        plotBox(i, ImGui::GetContentRegionAvail().x, 130, false);   // the rig line after your settings: changes here show at once
        m_live_rig = keep;
        // Round 6: before / after the newest change on the SAME 10 s of stored game samples (the motion code run twice).
        bool has_undo = false; { cJSON* u = jget(m_rig, "undo"); if (cJSON_IsArray(u)) for (cJSON* x = u->child; x; x = x->next) if (js(x, "key") == key) has_undo = true; }
        if (Btn("Compare before / after my last change (same 10 s of the drive)##cmp", ImVec2(0, 38), K_NORMAL, has_undo && !busy("cue_compare")))
            send("cue_compare", "{\"key\":\"" + esc(key) + "\",\"axis\":" + std::to_string(i) + ",\"secs\":10}", false, "compare");
        rect("compare");
        rect("cmp_btn");
        ImGui::SameLine(); if (Btn("Fit scale##fit2", ImVec2(0, 38))) m_rig_scale.clear();
        if (!has_undo) { ImGui::SameLine(); ImGui::AlignTextToFramePadding(); SmallDim("(after a change)"); }
        if (!m_cmp_t.empty() && m_cmp_axis == i) compareBox(ImGui::GetContentRegionAvail().x, 130);
    }
    CardEnd();
    if (Btn("Reset this motion", ImVec2(220, 46), K_NORMAL, ok)) send("profile_set", base + ",\"axis_reset\":true}", true, std::string(kAxis[i]) + " back to the defaults");
    rect("axis_reset");
    ImGui::SameLine(); undoButton(key, false);   // round 5: after the reset (it used to push "Reset this motion" right)
}

// Feel > live (depth 2; also reachable from Drive, which stays lit)
// Round 4: the rig line is proven equal to the rig controller's cue code (engine test ui2_graph). It is usually much smaller than
// the game line for stated reasons, so it gets its OWN panel with its own scale, and one line under the graph says why, computed
// from the actual settings.
void App::pageLive() {
    if (backButton()) return;
    ImGui::SameLine(); ImGui::PushFont(g_head); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Live graph"); ImGui::PopFont();
    const bool following = jb(m_rig, "game.rig_following");
    if (Btn("All six##lv", ImVec2(0, 44), m_live_all ? K_SELECTED : K_NORMAL)) m_live_all = true;
    for (int i = 0; i < 6; ++i) {
        ImGui::SameLine();
        if (Btn((std::string(kAxisShort[i]) + "##lv").c_str(), ImVec2(0, 44), (!m_live_all && m_axis == i) ? K_SELECTED : K_NORMAL)) { m_axis = i; m_live_all = false; }
    }
    // Round 5: the same "Show" row in every view (round 4 dropped it for one motion).
    ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Show:"); ImGui::SameLine();
    if (Btn("Both##lb", ImVec2(0, 40), m_live_mode == 2 ? K_SELECTED : K_NORMAL)) m_live_mode = 2;
    ImGui::SameLine(); if (Btn("What the rig does (after your settings)##lr", ImVec2(0, 40), m_live_mode == 0 ? K_SELECTED : K_NORMAL)) m_live_mode = 0;
    ImGui::SameLine(); if (Btn("What the game sends (before)##lg", ImVec2(0, 40), m_live_mode == 1 ? K_SELECTED : K_NORMAL)) m_live_mode = 1;
    rect("live_show");
    ImGui::SameLine(); if (Btn("Fit scale##fit", ImVec2(0, 40))) m_rig_scale.clear();   // round 6: the rig scale changes only here
    ImGui::TextColored(following ? C_DIM : C_WARN, "%s", following ? "Both lines use the same signs (see below). The rig line is calculated from your settings, seat tilt included."
                                                                    : "The rig is not following now: the rig lines show what it WOULD do with your settings.");
    const bool rig = m_live_mode != 1;
    const float box = rig ? 118.f : 0.f;
    const float h = std::max(220.f, ImGui::GetContentRegionAvail().y - 60 - box - 26.f * (m_live_mode == 2 ? 2.f : 1.f) - (m_live_all ? 30.f : 0.f) - (m_profile && !m_live_all ? 40.f : 0.f));
    const bool keep = m_live_rig;
    if (m_live_mode == 2) {
        m_live_rig = false; plotBox(m_axis, ImGui::GetContentRegionAvail().x, h * 0.5f - 6, m_live_all);   // the game (before)
        m_live_rig = true;  plotBox(m_axis, ImGui::GetContentRegionAvail().x, h * 0.5f - 6, m_live_all);   // the rig (after), own scale
    } else { m_live_rig = m_live_mode == 0; plotBox(m_axis, ImGui::GetContentRegionAvail().x, h, m_live_all); }
    m_live_rig = keep;
    if (rig) whyBox(m_live_all);   // directly under the rig panel
    SmallDim("%.0f game samples a second arriving. The rig line is what the rig is told to do: the rig controller's own motion code run on them with your settings (seat tilt included).", m_net.plotRate());
}

// Round 6: ONE wording of the return time: the return control's own time (measured on the motion code without this motion's
// extra smoothing) and, apart, what the smoothing adds. Adjust page and graph box print exactly this.
std::string App::returnText(int axis, bool lead) const {
    const double rs = returnSeconds(axis), sd = (axis >= 0 && axis < 6 && m_return_key == m_profile_key) ? m_smooth_s[axis] : 0.0;
    char b[200];
    snprintf(b, sizeof(b), "%sa steady push fades back to the middle in about %.1f s", lead ? "Now: " : "", rs);
    std::string t = b;
    if (sd >= 0.05) { snprintf(b, sizeof(b), " (this motion's smoothing adds about %.1f s)", sd); t += b; }
    return t;
}

void App::compareBox(float w, float h) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos(), p1(p0.x + w, p0.y + h);
    dl->AddRectFilled(p0, p1, ImGui::GetColorU32(C_BG), 6.f);
    float pk = 0.5f; for (float x : m_cmp_b) pk = std::max(pk, std::fabs(x)); for (float x : m_cmp_a) pk = std::max(pk, std::fabs(x));
    float range = 100.f; for (float r : {1.f, 2.f, 5.f, 10.f, 25.f, 50.f, 100.f}) { range = r; if (pk <= r * 0.95f) break; }
    const ImVec2 a(p0.x + 54, p0.y + 26), b(p1.x - 10, p1.y - 22);
    for (int k = -2; k <= 2; ++k) {
        const float y = a.y + (b.y - a.y) * (0.5f - k * 0.25f);
        dl->AddLine(ImVec2(a.x, y), ImVec2(b.x, y), ImGui::GetColorU32(k == 0 ? C_DIM : C_PANEL2), 1.f);
        char t[16]; snprintf(t, sizeof(t), "%g", k * range / 2); dl->AddText(g_small, g_small->FontSize, ImVec2(p0.x + 8, y - 9), ImGui::GetColorU32(C_DIM), t);
    }
    const size_t n = std::min(m_cmp_b.size(), m_cmp_a.size());
    auto line = [&](const std::vector<float>& v, ImU32 c, float th) {
        std::vector<ImVec2> pts;
        for (size_t k = 0; k < n; ++k) pts.push_back(ImVec2(a.x + (b.x - a.x) * float(k) / float(std::max<size_t>(1, n - 1)),
                                                     a.y + (b.y - a.y) * (0.5f - std::max(-range, std::min(range, v[k])) / (2.f * range))));
        if (pts.size() > 1) dl->AddPolyline(pts.data(), (int)pts.size(), c, ImDrawFlags_None, th);
    };
    line(m_cmp_b, ImGui::GetColorU32(C_DIM), 1.5f);
    line(m_cmp_a, ImGui::GetColorU32(kAxisCol[std::max(0, std::min(5, m_cmp_axis))]), 2.f);
    // APP48: the caption names the change in the same direction as the marker on the graph (before -> after: the engine's one label).
    char title[300]; snprintf(title, sizeof(title), "Same 10 s of the drive: grey = before, colour = after your change (%s); scale \xC2\xB1%g %%", m_cmp_change.c_str(), range);
    dl->AddText(g_small, g_small->FontSize, ImVec2(a.x + 6, p0.y + 5), ImGui::GetColorU32(C_TEXT), title);
    ImGui::Dummy(ImVec2(w, h));
}

// Round 5: the most important answer of the graph page, in a visible box with the actions it points to (round 4: small grey text).
void App::whyBox(bool all) {
    if (!m_profile) return;
    const double g = jn(m_profile, "cue.gain_milli") / 10.0;
    const int tl = (int)jn(m_profile, "cue.tilt.level");
    const std::string tilt = tl ? "seat tilt " + std::to_string(tl) : std::string("seat tilt (now off)");
    char b[700];
    if (all) snprintf(b, sizeof(b), "Why the rig moves less than the game: motion strength %.0f %% of the game's motion; every motion returns to the middle "
                                    "after a push (steady pushes fade out); long braking and long corners are held by %s.", g, tilt.c_str());
    else {
        const double ag = jai(m_profile, "cue.cueax.gain_milli", m_axis, 1000) / 10.0;
        const double rs = returnSeconds(m_axis);
        m_shown["return_why_" + std::to_string(m_axis)] = std::round(rs * 10) / 10;
        if (rs > 0) snprintf(b, sizeof(b), "Why the rig moves less than the game: motion strength %.0f %%, %s strength %.0f %%; %s, so long pushes shrink on "
                                           "the rig line%s. When a long push ends (or holds), the rig line swings a little past the middle the other way "
                                           "(about a fifth of the push): that is the return to the middle working, not a wrong sign.",
                             g, kAxisShort[m_axis], ag, returnText(m_axis, false).c_str(), m_axis <= 1 ? (", and are held by " + tilt + " instead").c_str() : "");
        else snprintf(b, sizeof(b), "Why the rig moves less than the game: motion strength %.0f %%, %s strength %.0f %%; this motion does not return to the middle by itself.",
                      g, kAxisShort[m_axis], ag);
    }
    if (CardBegin("##why", C_INFO)) {
        ImGui::TextWrapped("%s", b);
        if (!tl && (all || m_axis <= 1)) { if (Btn("Seat tilt is off: turn it on >##wt", ImVec2(0, 36))) go(Feel); ImGui::SameLine(); }
        if (!all) { if (Btn((std::string("Return to the middle for ") + kAxisShort[m_axis] + ": change >##wr").c_str(), ImVec2(0, 36))) go(Feel, FeelAxis); }
        else if (Btn("Each motion's return to the middle: Feel >##wr", ImVec2(0, 36))) go(Feel);
    }
    CardEnd();
}

// One panel. all: the six motions of one series (m_live_rig picks rig / game); else one motion of one series.
// Game: fixed scale +-100 % of the game's full scale. Rig: its own scale (+-100/50/25/10/5/2/1 %, the smallest that fits), labelled.
void App::plotBox(int axis, float w, float h, bool all) {
    std::vector<PlotSample> v; double newest = 0;
    m_net.plotCopy(v, newest);
    const bool rig = m_live_rig;
    const double span = 10.0;
    float range = 100.f;
    bool clipped = false, beyond = false;
    if (rig) {
        // Round 6: the scale is chosen ONCE per page visit (from the last 10 s when there is data) and changes only with "Fit scale".
        const int key = all ? -1 : axis;
        auto it = m_rig_scale.find(key);
        if (it != m_rig_scale.end()) range = it->second;
        else {
            float pk = 0; int n = 0;
            for (const auto& s : v) if (newest - s.t <= span) { ++n; for (int ax = (all ? 0 : axis); ax <= (all ? 5 : axis); ++ax) pk = std::max(pk, std::fabs(s.r[ax])); }
            for (float r : {1.f, 2.f, 5.f, 10.f, 25.f, 50.f, 100.f}) { range = r; if (pk <= r * 0.8f) break; }
            if (n >= 300) m_rig_scale[key] = range;   // fixed once 3 s of data are there
        }
        m_shown[std::string("rig_scale_") + (all ? "all" : std::to_string(axis))] = range;
        for (const auto& s : v) if (newest - s.t <= span) for (int ax = (all ? 0 : axis); ax <= (all ? 5 : axis); ++ax) if (std::fabs(s.r[ax]) > range) beyond = true;
    } else for (const auto& s : v) if (newest - s.t <= span) for (int ax = (all ? 0 : axis); ax <= (all ? 5 : axis); ++ax) if (std::fabs(s.v[ax]) >= 99.5f) clipped = true;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos(), p1(p0.x + w, p0.y + h);
    dl->AddRectFilled(p0, p1, ImGui::GetColorU32(C_BG), 6.f);
    const float lx = 54;
    const ImVec2 a(p0.x + lx, p0.y + 26), b(p1.x - 10, p1.y - 22);
    for (int k = -2; k <= 2; ++k) {
        const float y = a.y + (b.y - a.y) * (0.5f - k * 0.25f);
        dl->AddLine(ImVec2(a.x, y), ImVec2(b.x, y), ImGui::GetColorU32(k == 0 ? C_DIM : C_PANEL2), 1.f);
        char t[16]; snprintf(t, sizeof(t), "%g", k * range / 2);
        dl->AddText(g_small, g_small->FontSize, ImVec2(p0.x + 8, y - 9), ImGui::GetColorU32(C_DIM), t);
    }
    dl->AddText(g_small, g_small->FontSize, ImVec2(a.x, b.y + 3), ImGui::GetColorU32(C_DIM), "-10 s");
    dl->AddText(g_small, g_small->FontSize, ImVec2(b.x - 40, b.y + 3), ImGui::GetColorU32(C_DIM), "now");
    char title[200];
    if (rig) snprintf(title, sizeof(title), "%s: what the RIG is told to do (calculated; %% of its range, scale \xC2\xB1%g %%)", all ? "All six" : kAxis[axis], range);
    else snprintf(title, sizeof(title), "%s: what the GAME sends, before your settings (%% of the game's full scale)", all ? "All six" : kAxis[axis]);
    dl->AddText(g_body, g_body->FontSize, ImVec2(p0.x + lx + 6, p0.y + 3), ImGui::GetColorU32(C_TEXT), title);
    if (v.empty()) {
        dl->AddText(g_body, g_body->FontSize, ImVec2(a.x + 20, a.y + (b.y - a.y) * 0.5f - 12), ImGui::GetColorU32(C_DIM), "No motion data from the game yet.");
    } else {
        for (int ax = (all ? 0 : axis); ax <= (all ? 5 : axis); ++ax) {
            std::vector<ImVec2> pts; pts.reserve(size_t(b.x - a.x) + 2);
            int col = -1; double prev_t = -1;
            const ImU32 lc = ImGui::GetColorU32(kAxisCol[ax]);
            for (const auto& s : v) {
                const double dt = newest - s.t;
                if (dt > span) continue;
                if (prev_t >= 0 && s.t - prev_t > 0.3) { if (pts.size() > 1) dl->AddPolyline(pts.data(), (int)pts.size(), lc, ImDrawFlags_None, 2.f); pts.clear(); col = -1; }
                prev_t = s.t;
                const float val = rig ? s.r[ax] : s.v[ax];
                const float x = float(b.x - (b.x - a.x) * (dt / span));
                const float y = float(a.y + (b.y - a.y) * (0.5 - std::max(-range, std::min(range, val)) / (2.0 * range)));
                if ((int)x == col && !pts.empty()) { pts.back().y = y; continue; }
                col = (int)x; pts.push_back(ImVec2(x, y));
            }
            if (pts.size() > 1) dl->AddPolyline(pts.data(), (int)pts.size(), lc, ImDrawFlags_None, 2.f);
        }
        for (const auto& mk : m_marks) {   // round 6: the moment of each settings change
            const double dt = newest - mk.first;
            if (dt < 0 || dt > span) continue;
            const float x = float(b.x - (b.x - a.x) * (dt / span));
            dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), ImGui::GetColorU32(C_WARN), 1.5f);
            dl->AddText(g_small, g_small->FontSize, ImVec2(std::min(x + 4, b.x - 200), a.y + 2), ImGui::GetColorU32(C_WARN), mk.second.c_str());
        }
        if (!all) {
            char t[64]; snprintf(t, sizeof(t), rig && range <= 2.f ? "now %+.1f %%" : "now %+.0f %%", rig ? v.back().r[axis] : v.back().v[axis]);
            dl->AddText(g_body, g_body->FontSize, ImVec2(b.x - 120, p0.y + 3), ImGui::GetColorU32(C_TEXT), t);
        }
    }
    ImGui::Dummy(ImVec2(w, h));
    if (all) { for (int i = 0; i < 6; ++i) { ImGui::TextColored(kAxisCol[i], "%s", kAxisShort[i]); ImGui::SameLine(0, 18); } ImGui::NewLine(); }
    // Round 6: ALWAYS one line under a panel (round 5: the clipping note came and went): the sign convention, and for the game
    // panel the clipping fact when it applies (information only: nothing to act on in this app).
    const char* extra = clipped && !rig ? " The game line touches \xC2\xB1" "100 %: cut off at the game's full scale (before your settings)."
                      : beyond ? " Part of the line is beyond this scale: press \"Fit scale\"." : "";
    if (all) SmallDim("Signs: the same on both lines. %s%s", kSignNote, extra);
    else {   // APP48: the profile's invert setting of this motion picks the words (both lines are after it)
        const bool inv = m_profile && jn(m_profile, (std::string("plugin_params.") + kAxKey[axis] + "_inv").c_str(), 0) > 0.5;
        m_shown_sign = (inv ? kSignInv : kSign)[axis];
        SmallDim("%s. %s%s", (inv ? kSignInv : kSign)[axis], kSignNote, extra);
    }
}

// ── Rig (depth 1) ───────────────────────────────────────────────────
void App::pageRig() {
    if (!m_connected || !m_rig) return;
    const std::string load = js(m_rig, "rig_load");
    const bool attached = jb(m_rig, "attached");
    const int alarm = (int)jn(m_rig, "drives.alarm_drive", -1);
    const bool power = jb(m_rig, "drives.power", true);
    // Round 4: the same phase words as Drive (the engine's short state), at the top.
    ImGui::TextColored(level_col(js(m_rig, "level", "info")), "Now: %s", js(m_rig, "short").c_str());
    if (CardBegin("##setup", load.empty() ? C_WARN : ImVec4(0, 0, 0, 0))) {
        ImGui::TextUnformatted("Rig setup: what is on the six arms?");
        SmallDim("Saved on the rig controller; it decides how the rig homes.");
        if (Btn("Save: platform mounted on the arms##rs", ImVec2(360, 46), load == "loaded" ? K_SELECTED : K_NORMAL, !busy("rig_load_set") && !attached)) send("rig_load_set", "{\"load\":\"loaded\"}", true, "save the rig setup");
        SameLineIfFits(320);   // the narrowest window: on the next line, not past the card's edge
        if (Btn("Save: arms bare (bench test)##rs", ImVec2(320, 46), load == "unloaded" ? K_SELECTED : K_NORMAL, !busy("rig_load_set") && !attached)) send("rig_load_set", "{\"load\":\"unloaded\"}", true, "save the rig setup");
        if (load.empty()) ImGui::TextColored(C_WARN, "Not chosen yet.");
        else ImGui::Text("Saved: %s.%s", load_words(load).c_str(), attached ? " (Press STOP before changing it.)" : "");
        ImGui::SameLine(); if (Btn(m_setup_details ? "Hide details##sd" : "What does it change? >##sd", ImVec2(0, 34))) m_setup_details = !m_setup_details;
        if (m_setup_details)
            SmallDim("Platform mounted: the arms hang at their lowest point whenever motor torque is off; homing lifts them from there (if torque is on it "
                     "is released first so they settle at the bottom), so keep out of the seat while it homes. Arms bare (bench test): homing uses small, "
                     "capped moves, and the rig never follows the game by itself.");
    }
    CardEnd();
    if (CardBegin("##home")) {
        ImGui::TextUnformatted("Homing");
        const int mask = (int)jn(m_rig, "home.homed_mask");
        const std::string res = js(m_rig, "home.result");
        if (jb(m_rig, "home.homing")) { ImGui::TextColored(C_INFO, "Homing (%s): all six arms move slowly to their sensors.", js(m_rig, "home.by").c_str()); ImGui::ProgressBar(float(jn(m_rig, "home.progress_pct") / 100.0), ImVec2(-1, 24), ""); }
        else if (mask == 0x3f) ImGui::TextColored(C_OK, "All six arms are homed.%s", load == "loaded" ? " You can get in." : "");
        else if (alarm >= 0 || jb(m_rig, "drives.alarm_episode")) ImGui::TextColored(C_ERR, "Needs homing (after the motor alarm): the arms' position is no longer known.");
        else if (!res.empty() && js(m_rig, "home.result_code") != "OK") { ImGui::PushStyleColor(ImGuiCol_Text, C_WARN); ImGui::TextWrapped("Needs homing. Last try: %s", res.c_str()); ImGui::PopStyleColor(); SmallDim("%s", js(m_rig, "home.result_todo").c_str()); }
        else ImGui::TextColored(C_WARN, "Needs homing.");
        // APP48: the drive gear the rig controller has confirmed (stored on it since build 46)
        { const int gr = (int)jn(m_rig, "board.gear"), gc = (int)jn(m_rig, "board.gear_confirmed");
          if (gr > 0) SmallDim("Drive gear %d: %s.", gr, gc == gr ? "confirmed on the rig controller" : "NOT confirmed"); }
        const bool ok = !busy("home") && !jb(m_rig, "home.homing");
        if (alarm >= 0) {
            // Round 4: disabled with the reason (the real controller needs the power cycle before it can home after a driver alarm).
            Btn("Home the rig##h", ImVec2(240, 46), K_PRIMARY, false);
            ImGui::SameLine(); ImGui::AlignTextToFramePadding(); SmallDim("Not now: a motor driver alarm needs the motor power switched off and on first.");
        } else if (jb(m_rig, "drives.known") && !power && mask != 0x3f && !jb(m_rig, "board.dry")) {
            // The rig software refuses homing with the motor power off; say it here instead of a blue button that only answers
            // "Could not ..." (seen on the rig page with the power off: "Needs homing." over an enabled "Home the rig").
            Btn("Home the rig##h", ImVec2(240, 46), K_PRIMARY, false);
            ImGui::SameLine(); ImGui::AlignTextToFramePadding();
            ImGui::PushTextWrapPos(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX());
            SmallDim("Not now: the motor power is off. %s", js(m_rig, "next.power_on").c_str());
            ImGui::PopTextWrapPos();
        } else if (attached) {
            if (m_confirm == "home_stop") {
                if (Btn("Click again: stop following, then home##h", ImVec2(420, 46), K_DANGER, ok && armed())) { send("home", "{\"stop_first\":true}", true, "stop and home the rig"); m_confirm.clear(); }
                ImGui::SameLine(); if (Btn("Cancel##hc", ImVec2(110, 46))) m_confirm.clear();
            } else if (Btn("Home the rig...##h", ImVec2(240, 46), K_PRIMARY, ok)) arm("home_stop");
            ImGui::SameLine(); ImGui::AlignTextToFramePadding(); SmallDim("%s: homing first stops that (the rig stops following the game).", js(m_rig, "short").c_str());
        } else {
            if (Btn(busy("home") ? "Working...##h" : "Home the rig##h", ImVec2(240, 46), K_PRIMARY, ok && !load.empty())) send("home", "{}", true, "home the rig");
            ImGui::SameLine(); ImGui::AlignTextToFramePadding();
            if (load.empty()) ImGui::TextColored(C_WARN, "First save the rig setup (above).");
            else SmallDim("%s", js(m_rig, "next.after_home").c_str());   // the one rule
        }
        // Automatic behaviour: shown here, changed in Settings (one place).
        ImGui::PushFont(g_small); ImGui::PushStyleColor(ImGuiCol_Text, C_DIM); ImGui::PushTextWrapPos(ImGui::GetContentRegionAvail().x - 230 + ImGui::GetCursorPosX());
        ImGui::TextWrapped("%s", js(m_rig, "next.summary").c_str()); ImGui::PopTextWrapPos(); ImGui::PopStyleColor(); ImGui::PopFont();
        ImGui::SameLine(); if (Btn("Change in Settings >##ra", ImVec2(0, 36))) go(Settings);
    }
    CardEnd();
    axisTestCard();   // "Test the motion": next to homing, where a person checks that the rig works
    // The arm travel a game run may use (engine setting run_window_deg, between runs). -1 at once; +1 asks for a second click.
    if (CardBegin("##travel")) {
        const double deg = jn(m_rig, "settings.run_window_deg", -1), mx = jn(m_rig, "settings.run_window_max_deg", 60);
        ImGui::AlignTextToFramePadding();
        if (deg < 0) ImGui::TextUnformatted("Arm travel allowed while following: reading...");
        else ImGui::Text("Arm travel allowed while following: %g degrees", std::round(deg * 100.0) / 100.0);
        const bool ok = deg > 0 && !attached && !busy("rig_settings_set");
        auto set_to = [&](double v, const char* what) { char b[96]; snprintf(b, sizeof(b), "{\"run_window_deg\":%g}", v); send("rig_settings_set", b, true, what); };
        ImGui::SameLine();
        if (Btn("-1##rwm", ImVec2(56, 46), K_NORMAL, ok && deg - 1.0 >= 1.0)) { set_to(std::max(1.0, std::ceil(deg) - 1.0), "arm travel allowed while following"); m_confirm.clear(); }
        ImGui::SameLine();
        const double up = std::min(mx, std::floor(deg) + 1.0);
        if (m_confirm == "travel_up") {
            char lb[96]; snprintf(lb, sizeof(lb), "Click again: allow %g degrees##rwp", up);
            if (Btn(lb, ImVec2(300, 46), K_DANGER, ok && armed())) { set_to(up, "arm travel allowed while following"); m_confirm.clear(); }
            ImGui::SameLine(); if (Btn("Cancel##rwc", ImVec2(110, 46))) m_confirm.clear();
        } else if (Btn("+1##rwp", ImVec2(56, 46), K_NORMAL, ok && up > deg)) arm("travel_up");
        SmallDim("%s", attached ? "Change it after STOP: it is taken at the next Start." :
                       "More travel lets strong motion through; too little ends runs early (\"an arm reached the edge of the allowed travel\").");
    }
    CardEnd();
    if (CardBegin("##board")) {
        const bool con = jb(m_rig, "board.connected") || attached;
        ImGui::TextColored(con ? C_OK : C_ERR, "Rig controller: %s%s%s", con ? "connected" : "not connected", jb(m_rig, "board.simulated") ? " (simulated)" : "",
                           jb(m_rig, "board.dry") ? " (dry test: no motion)" : "");
        boardsCard();
        // At the right end of the last line (the connection line, or the found controller's Approve button) when it fits there,
        // else right-aligned on a line of its own: never over another control.
        SameLineIfFits(240); ImGui::SetCursorPosX(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX() - 240);
        if (Btn("Technical details >", ImVec2(240, 40))) go(Rig, RigDetails);
        // Round 4: the Mini line above the fold, with the place the rig software knows for the previous app.
        const std::string pa = js(m_rig, "previous_app.path");
        // Round 5: a path that does not exist is not shown (it only confused); say what to use instead.
        if (jb(m_rig, "previous_app.exists")) ImGui::TextWrapped("Mini 6DOF board: not supported by this app yet (planned). Until then use the previous 6DOF app: %s", pa.c_str());
        else ImGui::TextWrapped("Mini 6DOF board: not supported by this app yet (planned).");
        if (jb(m_rig, "previous_app.exists")) {
            if (Btn("Show the previous app in its folder##pa", ImVec2(0, 36))) {
                if (m_o.automation) setToast("Test mode: the folder is not opened.", 1);
                else { std::wstring w = L"/select,\"" + std::wstring(pa.begin(), pa.end()) + L"\""; ShellExecuteW(nullptr, L"open", L"explorer.exe", w.c_str(), nullptr, SW_SHOWNORMAL); }
            }
        }
    }
    CardEnd();
    if (CardBegin("##motors")) {
        ImGui::TextUnformatted("Motors 0-5");
        const float x = ImGui::GetCursorPosX();
        ImGui::BeginGroup(); rigDiagram(250, 170, alarm); ImGui::EndGroup();
        ImGui::SameLine(x + 290);
        ImGui::BeginGroup();
        if (!power) ImGui::TextColored(C_WARN, "Motor power is off.");
        else if (alarm >= 0) { ImGui::PushStyleColor(ImGuiCol_Text, C_ERR); ImGui::TextWrapped("Motor power is on, but motor %d's driver is in alarm: switch the power off and on to clear it.", alarm); ImGui::PopStyleColor(); }
        else ImGui::TextColored(C_OK, "Motor power is on.");
        cJSON* ms = jget(m_rig, "motors");
        ImGui::PushFont(g_small);   // round 5: names from the one layout table, unique ("front right" ... "right")
        for (int i = 0; i < 6; ++i) {
            const bool homed_i = ((int)jn(m_rig, "home.homed_mask") >> i) & 1;
            const ImVec4 c = !power ? C_DIM : (alarm == i ? C_ERR : homed_i ? C_OK : C_DIM);
            const std::string nm = js(cJSON_IsArray(ms) ? cJSON_GetArrayItem(ms, i) : nullptr, "name");
            ImGui::TextColored(c, "Motor %d (%s): %s", i, nm.c_str(), !power ? "off" : (alarm == i ? "MOTOR DRIVER ALARM" : homed_i ? "OK, homed" : "OK, needs homing"));
        }
        ImGui::PopFont();
        ImGui::EndGroup();
    }
    CardEnd();
}

// The motion test (docs/AXIS_TEST.md): the rig walks through its six motions one at a time with no game, so the owner sees every
// axis work. One Start (after the "nobody in the seat" tick), the steps with a mark each, the progress; the settings under Options.
void App::axisTestCard() {
    cJSON* at = jget(m_rig, "axis_test");
    if (!at) return;
    const bool running = jb(at, "running"), allowed = jb(at, "allowed");
    if (CardBegin("##axistest", running ? C_INFO : ImVec4(0, 0, 0, 0))) {
        ImGui::TextUnformatted("Test the motion");
        SmallDim("The rig moves through its six motions one at a time, with no game: up and down (slowly, then fast), tilt left and right, "
                 "tilt forward and back, turn left and right, forward and back, side to side. Each move starts and ends in the middle.");
        // the steps, each with its mark: done (tick), now (blue dot), next (grey ring), not done (orange dash)
        cJSON* st = jget(at, "steps");
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImGui::PushFont(g_small);
        if (cJSON_IsArray(st)) for (cJSON* x = st->child; x; x = x->next) {
            const std::string state = js(x, "state");
            const ImVec2 p = ImGui::GetCursorScreenPos(); const float h = ImGui::GetTextLineHeight(), cx = p.x + 9, cy = p.y + h * 0.5f;
            if (state == "done") { const ImU32 c = ImGui::GetColorU32(C_OK); dl->AddLine(ImVec2(cx - 6, cy), ImVec2(cx - 2, cy + 4), c, 2.5f); dl->AddLine(ImVec2(cx - 2, cy + 4), ImVec2(cx + 6, cy - 5), c, 2.5f); }
            else if (state == "now") dl->AddCircleFilled(ImVec2(cx, cy), 5.5f, ImGui::GetColorU32(C_INFO));
            else if (state == "not_done") dl->AddLine(ImVec2(cx - 5, cy), ImVec2(cx + 5, cy), ImGui::GetColorU32(C_WARN), 2.5f);
            else dl->AddCircle(ImVec2(cx, cy), 5.0f, ImGui::GetColorU32(C_DIM), 16, 1.5f);
            ImGui::SetCursorScreenPos(ImVec2(p.x + 24, p.y));
            const ImVec4 col = state == "now" ? C_INFO : state == "done" ? C_TEXT : C_DIM;
            if (state == "now" && !js(at, "move").empty()) ImGui::TextColored(col, "%s  -  %s", js(x, "title").c_str(), js(at, "move").c_str());
            else ImGui::TextColored(col, "%s", js(x, "title").c_str());
        }
        ImGui::PopFont();
        if (running) {
            char ov[96]; snprintf(ov, sizeof(ov), "%d of %d s", (int)jn(at, "elapsed_s"), (int)jn(at, "total_s"));
            ImGui::ProgressBar(float(jn(at, "progress_pct") / 100.0), ImVec2(-1, 24), ov);
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(C_INFO, "Keep out of the seat and clear of the rig.");
            ImGui::SameLine();
            if (Btn("STOP the test##axs", ImVec2(220, 46), K_DANGER)) send("stop", "{}", false, "stop");
            rect("axis_test_stop");
            SmallDim("STOP (here or at the top) ends the test at once: the rig eases back to the middle and stays homed.");
        } else {
            const std::string res = js(at, "result"), rt = js(at, "result_text");
            if (res == "done") ImGui::TextColored(C_OK, "Last test: done, all steps. The rig is back in the middle.");
            else if (!res.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, C_WARN); ImGui::TextWrapped("Last test: %s", rt.c_str()); ImGui::PopStyleColor(); }
            bool any = false; for (bool b : m_axt_axes) any = any || b;
            Check("Nobody is in the seat and the area around the rig is clear##axc", &m_axt_clear, allowed);
            rect("axis_test_clear");
            const bool can = allowed && m_axt_clear && any && !busy("axis_test_start");
            if (Btn(busy("axis_test_start") ? "Starting...##axt" : "Start the motion test##axt", ImVec2(300, 50), K_PRIMARY, can)) {
                static const char* keys[6] = {"heave", "roll", "pitch", "yaw", "surge", "sway"};
                std::string ax; bool all = true;
                for (int i = 0; i < 6; ++i) { if (m_axt_axes[i]) ax += std::string(ax.empty() ? "" : ",") + "\"" + keys[i] + "\""; else all = false; }
                send("axis_test_start", all ? std::string("{\"confirm_clear\":true}") : "{\"confirm_clear\":true,\"axes\":[" + ax + "]}", true, "start the motion test");
                m_axt_clear = false;
            }
            rect("axis_test_start");
            ImGui::SameLine(); ImGui::AlignTextToFramePadding();
            const std::string why = js(at, "why_not"), fix = js(at, "fix");
            ImGui::PushTextWrapPos(ImGui::GetContentRegionAvail().x + ImGui::GetCursorPosX());
            if (!allowed) SmallDim("Not now: %s%s%s", why.c_str(), fix.empty() ? "" : " ", fix.c_str());
            else if (!any) SmallDim("Choose at least one motion under Options.");
            else if (!m_axt_clear) SmallDim("Tick the box above first. About %d s; STOP ends it at any time.", (int)jn(at, "plan.total_s"));
            else SmallDim("About %d s. STOP ends it at any time; at the end the rig is back in the middle and waits for Start.", (int)jn(at, "plan.total_s"));
            ImGui::PopTextWrapPos();
        }
        // Options: how far, how fast, which motions (stored in the rig software; the motions chosen here are for this app's Start)
        if (Btn(m_axt_opts ? "Hide options##axo" : "Options >##axo", ImVec2(0, 34))) m_axt_opts = !m_axt_opts;
        rect("axis_test_options");
        if (m_axt_opts) {
            const int amp = (int)jn(at, "settings.amplitude_pct", 100);
            const double slow = jn(at, "settings.slow_dps", 10), fast = jn(at, "settings.fast_dps", 30);
            const bool ok = !running && !busy("axis_test_settings_set");
            auto set = [&](const char* k, double v, const char* what) { char b[96]; snprintf(b, sizeof(b), "{\"%s\":%g}", k, v); send("axis_test_settings_set", b, true, what); };
            ImGui::AlignTextToFramePadding(); ImGui::Text("How far: %d %% of each motion's full travel", amp);
            ImGui::SameLine(430);
            if (Btn("-10##axa", ImVec2(64, 40), K_NORMAL, ok && amp > 10)) set("amplitude_pct", std::max(10, amp - 10), "how far the motion test goes");
            ImGui::SameLine(); if (Btn("+10##axa", ImVec2(64, 40), K_NORMAL, ok && amp < 100)) set("amplitude_pct", std::min(100, amp + 10), "how far the motion test goes");
            ImGui::AlignTextToFramePadding(); ImGui::Text("Slow speed: %g \xC2\xB0/s at the arms", slow);
            ImGui::SameLine(430);
            if (Btn("-##axsl", ImVec2(64, 40), K_NORMAL, ok && slow > 1)) set("slow_dps", std::max(1.0, slow - (slow > 10 ? 5 : 1)), "the motion test's slow speed");
            ImGui::SameLine(); if (Btn("+##axsl", ImVec2(64, 40), K_NORMAL, ok && slow < 120)) set("slow_dps", std::min(120.0, slow + (slow >= 10 ? 5 : 1)), "the motion test's slow speed");
            ImGui::AlignTextToFramePadding(); ImGui::Text("Fast speed: %g \xC2\xB0/s at the arms", fast);
            ImGui::SameLine(430);
            if (Btn("-##axfa", ImVec2(64, 40), K_NORMAL, ok && fast > 1)) set("fast_dps", std::max(1.0, fast - 5), "the motion test's fast speed");
            ImGui::SameLine(); if (Btn("+##axfa", ImVec2(64, 40), K_NORMAL, ok && fast < 120)) set("fast_dps", std::min(120.0, fast + 5), "the motion test's fast speed");
            const double cap = jn(at, "plan.speed_cap_dps"), lim = jn(at, "plan.speed_limit_dps");
            if (cap > 0) SmallDim("Speeds are the fastest an arm turns. The speed cap of game runs is %.0f \xC2\xB0/s now, so the test uses at most %.0f \xC2\xB0/s "
                                  "(now: slow %g, fast %g). The fast speed is used for the second up-and-down only.", cap, lim, jn(at, "plan.slow_dps"), jn(at, "plan.fast_dps"));
            ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Motions:");
            static const char* names[6] = {"Up/down##ax0", "Roll##ax1", "Pitch##ax2", "Turn##ax3", "Fwd/back##ax4", "Side##ax5"};
            for (int i = 0; i < 6; ++i) { SameLineIfFits(150); Check(names[i], &m_axt_axes[i], !running); }
        }
    }
    CardEnd();
}

// APP48: the rig controller by its USB identity (never a COM number). Inside the Rig page's board card: the
// approved identity in use, and any R14 present but not approved (the first connection: its serial number and one button).
void App::boardsCard() {
    if (!m_boards) return;
    cJSON* ap = jget(m_boards, "approved");
    if (cJSON_IsArray(ap)) for (cJSON* x = ap->child; x; x = x->next)
        SmallDim("Approved: %s = USB serial %s%s", js(x, "name").c_str(), js(x, "serial").c_str(), jb(x, "in_use") ? " (in use)" : "");
    cJSON* pr = jget(m_boards, "present");
    if (cJSON_IsArray(pr)) for (cJSON* x = pr->child; x; x = x->next) {
        if (jb(x, "approved")) continue;
        const std::string ser = js(x, "serial");
        ImGui::AlignTextToFramePadding(); ImGui::Text("Found a rig controller, USB serial %s, not approved.", ser.c_str());
        SameLineIfFits(BtnWidth("Approve as the rig"));   // a narrow window: the button on its own line, never past the card's edge
        if (Btn(("Approve as the rig##ar" + ser).c_str(), ImVec2(0, 36), K_NORMAL, !busy("board_approve"))) send("board_approve", "{\"serial\":\"" + esc(ser) + "\",\"name\":\"rig\"}", true, "approve the rig controller");
    }
}

// Rig > technical details (depth 2)
void App::pageRigDetails() {
    if (backButton()) return;
    ImGui::SameLine(); ImGui::PushFont(g_head); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Technical details"); ImGui::PopFont();
    if (!m_connected || !m_rig) return;
    if (CardBegin("##facts")) {
        auto row = [](const char* k, const std::string& v) { ImGui::TextColored(C_DIM, "%s", k); ImGui::SameLine(260); ImGui::TextWrapped("%s", v.c_str()); };
        row("Rig software state", js(m_rig, "board.engine_state"));
        row("Rig controller link", js(m_rig, "board.link_state") + "  " + js(m_rig, "board.why"));
        row("Rig controller build", js(m_rig, "board.build"));
        row("Game plugin", js(m_rig, "game.plugin"));
        row("Profile handshake", js(m_rig, "profile.board_raw"));
        row("Phase", js(m_rig, "phase"));
        row("Rig software / API", m_engine_version + " / " + m_engine_api);
        std::string mk; cJSON* mo = jget(m_rig, "mock"); if (cJSON_IsArray(mo)) for (cJSON* x = mo->child; x; x = x->next) mk += std::string(mk.empty() ? "" : ", ") + x->valuestring;
        row("Made up by the rig software (MOCK)", mk.empty() ? std::string("nothing: every rig fact comes from the rig controller") : mk);
        std::string ny; cJSON* nyj = jget(m_rig, "not_yet"); if (cJSON_IsArray(nyj)) for (cJSON* x = nyj->child; x; x = x->next) ny += std::string(ny.empty() ? "" : "; ") + x->valuestring;
        row("Not real yet", ny);
        row("Board port", js(m_rig, "board.port") + (js(m_rig, "board.port_resolved").empty() ? std::string() : " (" + js(m_rig, "board.port_resolved") + ")"));
        row("Last homing", js(m_rig, "home.result_code") + "  " + js(m_rig, "home.result_raw"));
        row("Board's own homing", js(m_rig, "home.board_attempt"));
        row("Last refusal (code)", m_last_refusal.empty() ? std::string("none since this app started") : m_last_refusal);
        row("Pause button", js(m_rig, "pause.state") + "  mode " + js(m_rig, "pause.mode"));
        row("Settings check (digests)", js(m_rig, "profile.digest_app") + " / board " + js(m_rig, "profile.digest_board"));
    }
    CardEnd();
    if (CardBegin("##log")) {
        ImGui::TextUnformatted("Rig software log (newest 30 lines)"); ImGui::SameLine();
        if (Btn("Refresh##log", ImVec2(0, 40))) send("log_tail", "{\"n\":30}", false);
        ImGui::PushFont(g_small);
        ImGui::BeginChild("##logtext", ImVec2(0, 220), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
        ImGui::TextUnformatted(m_log_text.empty() ? "(empty)" : m_log_text.c_str());
        ImGui::EndChild();
        ImGui::PopFont();
    }
    CardEnd();
    if (CardBegin("##raw")) {
        ImGui::TextUnformatted("Send a raw command to the rig controller (experts)");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 130);
        const bool enter = ImGui::InputText("##rawline", m_board_line, sizeof(m_board_line), ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::SameLine();
        if (Btn("Send##raw", ImVec2(110, 0)) || enter) send("board_command", std::string("{\"line\":\"") + esc(m_board_line) + "\"}", true, "send the command");
        if (!m_board_reply.empty()) ImGui::TextWrapped("Answer: %s", m_board_reply.c_str());
    }
    CardEnd();
}

// ── Games (depth 1) ─────────────────────────────────────────────────
void App::pageGames() {
    if (!m_connected) return;
    Head("Games");
    SmallDim("Each game has its own motion settings.");
    {   // adding a game (docs/ADDING_A_GAME.md): one .simgame file in the user's plugins folder, read at the rig software's start
        const std::string ud = js(m_games_list, "user_dir");
        ImGui::PushFont(g_small); ImGui::PushStyleColor(ImGuiCol_Text, C_DIM);
        ImGui::TextWrapped("To add a game: drop its .simgame file into the plugins folder %%LOCALAPPDATA%%\\stewart-engine\\plugins, then restart the rig software (Quit it from the tray icon and start it again).");
        ImGui::PopStyleColor(); ImGui::PopFont();
        if (Btn("Open the plugins folder##plg", ImVec2(0, 36), K_NORMAL, !ud.empty())) {
            if (m_o.automation) setToast("Test mode: the folder is not opened.", 1);
            else {
                const int n = MultiByteToWideChar(CP_UTF8, 0, ud.c_str(), -1, nullptr, 0);
                std::wstring w(size_t(n > 1 ? n : 1), L'\0');
                if (n > 1) MultiByteToWideChar(CP_UTF8, 0, ud.c_str(), -1, &w[0], n);
                w.resize(wcslen(w.c_str()));
                for (auto& ch : w) if (ch == L'/') ch = L'\\';   // Explorer wants backslashes
                CreateDirectoryW(w.c_str(), nullptr);   // the folder may not exist yet on a new install (harmless when it does)
                ShellExecuteW(nullptr, L"open", L"explorer.exe", (L"\"" + w + L"\"").c_str(), nullptr, SW_SHOWNORMAL);
            }
        }
        rect("open_plugins");
    }
    const std::string active = jb(m_rig, "game.active") ? js(m_rig, "game.key") : std::string();
    cJSON* l = jget(m_profiles, "profiles");
    if (!cJSON_IsArray(l)) { Dim("Reading the games..."); return; }
    for (cJSON* x = l->child; x; x = x->next) {
        const std::string k = js(x, "key");
        ImGui::PushID(k.c_str());
        if (CardBegin("##g", k == active ? C_OK : ImVec4(0, 0, 0, 0))) {
            ImGui::PushFont(g_head); ImGui::TextUnformatted(js(x, "name").c_str()); ImGui::PopFont();
            std::string st = jb(x, "verified") ? "Tested on the rig" : "Not tested on the rig yet";
            if (k == active) st += "   |   In use now";
            ImGui::TextColored(jb(x, "verified") ? C_OK : C_WARN, "%s", st.c_str());
            if (Btn("Open >", ImVec2(160, 46))) { m_pick_game = k; go(Games, GameDetail); }
            rect(("open_" + k).c_str());
            ImGui::SameLine(); undoButton(k);
        }
        CardEnd();
        ImGui::PopID();
    }
    // Game plugin packages (docs/ADDING_A_GAME.md): a file in a plugins folder that could not be loaded, with the engine's reason.
    cJSON* sk = jget(m_games_list, "skipped");
    if (cJSON_IsArray(sk) && cJSON_GetArraySize(sk) > 0 && CardBegin("##gskip", C_WARN)) {
        ImGui::TextUnformatted("Game plugins that were not loaded");
        for (cJSON* x = sk->child; x; x = x->next) ImGui::TextWrapped("%s: %s", js(x, "name").c_str(), js(x, "reason").c_str());
        SmallDim("Fix or remove the file, then restart the rig software.");
    }
    if (cJSON_IsArray(sk) && cJSON_GetArraySize(sk) > 0) CardEnd();
}

// Games > one game (depth 2)
void App::pageGameDetail() {
    if (backButton()) return;
    const std::string key = m_pick_game;
    ImGui::SameLine(); ImGui::PushFont(g_head); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted(gameName(key).c_str()); ImGui::PopFont();
    if (!m_connected) return;
    cJSON* me = nullptr; cJSON* l = jget(m_profiles, "profiles");
    if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) if (js(x, "key") == key) me = x;
    const bool tested = jb(me, "verified");
    const bool ok = !busy("profile_set") && !busy("profile_reset") && !busy("profile_undo");
    if (CardBegin("##gd")) {
        ImGui::TextColored(tested ? C_OK : C_WARN, "%s", tested ? "Tested on the rig" : "Not tested on the rig yet");
        if (jb(m_rig, "game.active") && js(m_rig, "game.key") == key) ImGui::Text("In use now. %s", board_words(js(m_rig, "profile.board")).c_str());
        else SmallDim("Not in use now.");
        if (m_profile && m_profile_key == key) {
            const int tl = (int)jn(m_profile, "cue.tilt.level");
            ImGui::Text("Strength %d %%, seat tilt %s", (int)std::lround(jn(m_profile, "cue.gain_milli") / 10.0), tl ? std::to_string(tl).c_str() : "off");
            // Round 2: never a raw developer note; only what this app itself wrote (a copy).
            const std::string note = js(m_profile, "note");
            // Round 3: always one line here, so a copy does not move the buttons below.
            if (note.rfind("settings copied from ", 0) == 0) SmallDim("Started from %s", note.substr(21).c_str());
            else SmallDim("Its own settings.");
        }
        if (Btn("Change its motion feel >", ImVec2(320, 50), K_PRIMARY)) go(Feel);
    }
    CardEnd();
    if (CardBegin("##gset")) {
        ImGui::TextUnformatted("Set up this game");
        SmallDim("Start from another game's settings, try it on the rig, then mark it as tested. Every change here can be undone.");
        if (cJSON_IsArray(l)) for (cJSON* x = l->child; x; x = x->next) {
            const std::string k = js(x, "key"); if (k == key) continue;
            const std::string cid = "copy:" + key + ":" + k;
            // Round 5: the confirm is a second row with Cancel FIRST (where the first button was) and the replace button to its right,
            // usable only after kConfirmDelay: a double click can no longer confirm unread.
            if (Btn(("Copy settings from " + js(x, "name") + "...##cp" + k).c_str(), ImVec2(0, 48), m_confirm == cid ? K_SELECTED : K_NORMAL, ok && m_confirm != cid)) arm(cid);
            rect(("copy_" + k).c_str());
            if (m_confirm == cid) {
                SmallDim("This replaces strength, seat tilt and all six motions of %s with %s's (Undo puts them back).", gameName(key).c_str(), js(x, "name").c_str());
                if (Btn("Cancel##cc", ImVec2(130, 48))) m_confirm.clear();
                ImGui::SameLine();
                if (Btn(("Replace all of " + gameName(key) + "'s settings##cp2" + k).c_str(), ImVec2(0, 48), K_DANGER, ok && armed())) {
                    send("profile_set", "{\"key\":\"" + esc(key) + "\",\"copy_from\":\"" + esc(k) + "\"}", true, "settings copied from " + js(x, "name")); m_confirm.clear(); m_copied = cid;
                }
                rect("replace");
            } else if (m_copied == cid) {
                // Round 6: the confirm rows keep their space after the click (round 5 collapsed them and moved "Mark as tested"
                // under the pointer); they say what happened instead.
                SmallDim("Done: %s now starts from %s's settings (the message at the top lists them).", gameName(key).c_str(), js(x, "name").c_str());
                ImGui::AlignTextToFramePadding(); ImGui::Dummy(ImVec2(0, 48)); ImGui::SameLine(); ImGui::TextColored(C_OK, "Copied. Undo is at the bottom of this card.");
            }
        }
        SmallDim("\"Tested\" is only a label for you: it marks these settings as tried on the rig; it changes no motion.");
        if (Btn(tested ? "Mark as NOT tested##mt" : "Mark as tested on the rig##mt", ImVec2(300, 48), K_NORMAL, ok))
            send("profile_set", "{\"key\":\"" + esc(key) + "\",\"verified\":" + (tested ? "false" : "true") + "}", true, tested ? "marked as not tested" : "marked as tested on the rig");
        rect("mark_tested");
        if (m_confirm == "reset_game:" + key) {
            if (Btn("Click again: reset this game to the defaults##rg", ImVec2(470, 48), K_DANGER, ok && armed())) { send("profile_reset", "{\"key\":\"" + esc(key) + "\"}", true, "reset to the defaults"); m_confirm.clear(); }
        } else if (Btn("Reset to the defaults##rg", ImVec2(470, 48), K_NORMAL, ok)) arm("reset_game:" + key);
        rect("game_reset");
        undoButton(key);
    }
    CardEnd();
}

// ── Settings (depth 1) ──────────────────────────────────────────────
void App::pageSettings() {
    if (!m_connected || !m_rig) return;
    if (CardBegin("##auto")) {
        ImGui::TextUnformatted("Automatic behaviour: everything the rig does by itself, in one place");
        SmallDim("%s", js(m_rig, "next.exceptions").c_str());   // the exceptions, said once (round 4)
        struct S { const char* key; const char* label; const char* help; } items[] = {
            {"auto_follow", "Follow the game automatically after homing", "On: the rig eases in when the game sends motion. Off: press Start each time."},
            {"auto_home_power", "Home by itself when I switch the motor power on", "The usual case: you switch the motors on, the rig homes."},
            {"auto_home_boot", "Home by itself when the rig controller starts and the motor power is already on", "e.g. after the controller or the PC restarted with the motors still on."},
            {"auto_start", "Start the rig software when Windows starts", "It starts in the tray and connects to the rig controller, so the rig is ready without opening this app."},
            {"notify", "Show a Windows notification when something is wrong", "The tray icon also changes colour."},
            {"keep_awake", "Keep the PC awake while the rig moves", "PC sleep in the middle of a drive would stop the rig."},
        };
        const bool ok = !busy("rig_settings_set");
        // APP48: the board's own settings are read back from the rig controller; until the first answer they show "reading".
        const bool board_known = jb(m_rig, "settings.board_known"), moving = jb(m_rig, "motion.moving");
        for (auto& it : items) {
            ImGui::PushID(it.key);
            const bool on_board = !strcmp(it.key, "auto_home_power") || !strcmp(it.key, "auto_home_boot");
            if (!strcmp(it.key, "auto_home_power")) {   // round 6: one heading for the two homing switches (both stored on the rig controller)
                ImGui::TextUnformatted(board_known ? "Homing by itself (stored on the rig controller; works without the PC):" : "Homing by itself (stored on the rig controller): reading it...");
            }
            bool v = jb(m_rig, (std::string("settings.") + it.key).c_str());
            if (Check(it.label, &v, ok && (!on_board || (board_known && !moving)))) send("rig_settings_set", std::string("{\"") + it.key + "\":" + (v ? "true" : "false") + "}", true, std::string(it.label) + (v ? ": on" : ": off"));
            ImGui::SetCursorPosY(ImGui::GetCursorPosY() - 8);
            // The Windows startup entry is written only where the rig software is set up to write it (settings.auto_start_entry);
            // elsewhere the switch is stored only, and says so instead of promising "ready without opening this app".
            const bool start_stored_only = !strcmp(it.key, "auto_start") && !jb(m_rig, "settings.auto_start_entry", true);
            ImGui::Indent(52);
            SmallDim("%s", on_board && moving ? "Change it after STOP: the rig controller takes its settings between runs."
                           : start_stored_only ? "Stored only for now: this rig software does not write the Windows startup entry yet, so start the rig software yourself after Windows starts."
                           : it.help);
            ImGui::Unindent(52);
            ImGui::PopID();
        }
        ImGui::Dummy(ImVec2(0, 2));
        ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("When the game stops sending, wait");
        const double sl = jn(m_rig, "settings.silence_s", -1);
        static const int opts[5] = {1, 3, 5, 10, 30};
        for (int k = 0; k < 5; ++k) {
            ImGui::SameLine();
            if (Btn((std::to_string(opts[k]) + " s##sil").c_str(), ImVec2(66, 40), std::fabs(sl - opts[k]) < 0.01 ? K_SELECTED : K_NORMAL, ok && !moving && sl >= 0))
                send("rig_settings_set", "{\"silence_s\":" + std::to_string(opts[k]) + "}", true, "back to the middle after " + std::to_string(opts[k]) + " s without game data");
        }
        ImGui::SameLine();
        if (Btn("Never##sil0", ImVec2(90, 40), sl == 0 ? K_SELECTED : K_NORMAL, ok && !moving && sl >= 0)) send("rig_settings_set", "{\"silence_s\":0}", true, "hold still while the game sends nothing (no walk back)");
        ImGui::Indent(0); SmallDim("%s", sl < 0 ? "Reading the setting from the rig controller..." : moving ? "Change it after STOP (a rig controller setting, taken between runs)." :
                                      "... then move slowly (about 3 s) back to the middle (mid-height, seat level: the homed position) and wait there; it stays homed. When the game sends again it eases back in. Stored on the rig controller.");
        // APP48 (build 47): what the Pause (E-stop) button does after its release. Stored on the rig controller.
        ImGui::Dummy(ImVec2(0, 2));
        ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("After the Pause button is released");
        const std::string pm = js(m_rig, "settings.pause_mode");
        struct PM { const char* v; const char* label; } pms[] = {{"rehome", "Re-find home, then ease in"}, {"ramp", "Ease in at once"}, {"wait", "Wait for Resume"}, {"stop", "End the run"}};
        bool first_pm = true;   // APP48: the four choices on their own line (on one line with the label they ran past the card)
        for (auto& x : pms) { if (!first_pm) ImGui::SameLine(); first_pm = false; if (Btn((std::string(x.label) + "##pm" + x.v).c_str(), ImVec2(0, 40), pm == x.v ? K_SELECTED : K_NORMAL, ok && !moving && !pm.empty()))
                                                     send("rig_settings_set", std::string("{\"pause_mode\":\"") + x.v + "\"}", true, std::string("after a pause: ") + x.label); }
        if (jb(m_rig, "pause.fast_caps")) {   // build 47c: how the re-finding is done
            const std::string pw = js(m_rig, "settings.pause_way");
            ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Re-finding home after a pause");
            if (Btn("Fast (about 5 s)##pwfast", ImVec2(0, 40), pw == "fast" ? K_SELECTED : K_NORMAL, ok && !moving && !pw.empty())) send("rig_settings_set", "{\"pause_way\":\"fast\"}", true, "re-find home after a pause: fast");
            ImGui::SameLine();
            if (Btn("Full re-homing (about 21 s)##pwfull", ImVec2(0, 40), pw == "full" ? K_SELECTED : K_NORMAL, ok && !moving && !pw.empty())) send("rig_settings_set", "{\"pause_way\":\"full\"}", true, "re-find home after a pause: full");
            SmallDim("Fast (the default): each arm moves to just below its home sensor, then slowly up across the sensor's lower edge, where its count is set again; "
                     "any arm not where it should be falls back to the full re-homing. The pause itself is never a fault.");
        } else SmallDim("Re-find home (the default) keeps the position exact: a full re-homing, nobody in the seat (about 20 s on this rig controller; "
                        "build 47c and later also have a fast way, about 5 s). The pause itself is never a fault.");
    }
    CardEnd();
    if (CardBegin("##help")) {
        ImGui::TextUnformatted("Help and logs");
        ImGui::SameLine();
        if (Btn(busy("logs_export") ? "Saving..." : "Export logs for support", ImVec2(300, 46), K_PRIMARY, !busy("logs_export"))) send("logs_export", "{}", true, "export the logs");
        rect("export_logs");
        SmallDim("Saves the newest logs, the game settings and the rig's state as ONE .zip file to send.");
        if (!m_export_file.empty()) {
            // Round 3: the short name and the folder in words (round 2: one long path).
            const size_t cut = m_export_file.find_last_of("\\/");
            const std::string fname = cut == std::string::npos ? m_export_file : m_export_file.substr(cut + 1);
            std::string folder = cut == std::string::npos ? std::string() : m_export_file.substr(0, cut);
            const size_t d = folder.find("\\Documents\\");
            if (d != std::string::npos) folder = "Documents\\" + folder.substr(d + 11);
            ImGui::TextWrapped("Saved: %s", fname.c_str());
            SmallDim("in %s", folder.c_str());
            if (Btn("Show the file in its folder", ImVec2(320, 44))) {
                if (m_o.automation) setToast("Test mode: the folder is not opened.", 1);
                else { std::wstring w = L"/select,\"" + std::wstring(m_export_file.begin(), m_export_file.end()) + L"\""; ShellExecuteW(nullptr, L"open", L"explorer.exe", w.c_str(), nullptr, SW_SHOWNORMAL); }
            }
            rect("export_show");
        }
    }
    CardEnd();
    // Round 5: scroll the PAGE (not the card, which does not scroll) so the whole export result is in view, over the next frames.
    if (m_scroll_export > 0 && !m_export_file.empty()) { ImGui::SetScrollHereY(1.0f); --m_scroll_export; }
    if (CardBegin("##about")) {
        SmallDim("About: app %s, rig software %s (API %s) on port %d. Closing this app does not stop the rig software or the rig.", m_o.version.c_str(), m_engine_version.c_str(), m_engine_api.c_str(), m_o.engine_port);
        if (Btn(m_whatis ? "Hide the explanation##wi" : "Explain the three parts (this app, rig software, rig controller)##wi", ImVec2(0, 42))) m_whatis = !m_whatis;
        if (m_whatis) {   // round 3: the three parts, one sentence each, the same words everywhere
            ImGui::BulletText("This app: the window you are using. It only shows and changes; closing it changes nothing on the rig.");
            ImGui::BulletText("Rig software: runs in the background from Windows start (tray icon). It reads the game and sends it to the rig controller.");
            ImGui::BulletText("Rig controller: the electronics box on the rig that drives the six motors. It keeps its own safety rules and its setup "
                              "(what is on the arms, automatic homing, walk back to the middle).");
        }
    }
    CardEnd();
}

}  // namespace ui2
