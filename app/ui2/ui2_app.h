#pragma once
/*
 * UI2: the screens (Dear ImGui, platform-free). docs/UI2_DESIGN.md has the navigation map and the vocabulary.
 *   depth 0  Drive: is the rig ready, why not, the one thing to do; game; data; seat; strength; STOP (always in the top bar)
 *   depth 1  Feel, Rig, Games, Settings (the left rail)
 *   depth 2  Feel > one motion (fine-tune), Feel > watch live, Rig > technical details, Games > one game
 * Everything shown comes from the engine (rig_state pushed on change, read verbs); every change is a verb. The app keeps only
 * what is on screen.
 */
#include "ui2_net.h"
#include <array>
#include <functional>
#include <map>
#include <vector>
#include <string>

struct cJSON;
struct ImFont;

namespace ui2 {

struct AppOptions {
    int engine_port = 8775;
    std::string token_file;          // <engine data>\token
    std::string engine_exe;          // started by "Start the engine"
    std::string engine_args;         // extra arguments for that start (tests: --port, --instance, --no-tray, --test-seams)
    bool automation = false;         // test mode: Explorer is never opened
    std::string start_page;          // drive | feel | rig | games | settings | live (measurement runs)
    std::string version = "ui2-app48";
};

class App {
public:
    void init(const AppOptions& o, std::function<void()> wake);
    void shutdown();
    void setupStyle(float scale);          // fonts + colours; before the renderer uploads the font atlas
    bool poll();                           // takes engine changes and replies; true when the screen must be redrawn
    void frame();                          // the whole window (between ImGui::NewFrame and ImGui::Render)
    double nextTimer() const;              // seconds until a redraw is due without any event (1e9: none)
    std::string truthJson() const;         // TEST JUDGE ONLY (harness "truth")
    bool plotVisible() const;
    EngineClient& net() { return m_net; }

private:
    enum Page { Drive = 0, Feel, Rig, Games, Settings, PageCount };
    enum Sub { None = 0, FeelAxis, FeelLive, RigDetails, GameDetail };
    void topBar(float w);
    void navRail(float h);
    void content();
    void statusCard(bool compact);
    void enginDownCard();
    void pageDrive();
    void pageFeel();
    void pageFeelAxis();
    void pageLive();
    void pageRig();
    void pageRigDetails();
    void pageGames();
    void pageGameDetail();
    void pageSettings();
    void toast();
    void strengthRow(const char* id, bool big);
    void plotBox(int axis, float w, float h, bool all);
    void rigDiagram(float w, float h, int highlight);   // round 2: top view, motors 0..5, the faulty one highlighted
    void undoButton(const std::string& key, bool whole = true);   // round 5: whole = also a copy / reset undo
    void autoFollowLine();
    bool backButton();
    void arm(const std::string& c);        // round 5: a two-step confirm; its second button works only after kConfirmDelay
    bool armed() const;
    double returnSeconds(int axis) const;  // round 5: ONE definition (ui2_return.h) for every "back to the middle in about X s"
    void whyBox(bool all);                 // round 5: why the rig moves less than the game, with the actions
    std::string returnText(int axis, bool lead = true) const;   // round 6: the return time + smoothing's added delay, one wording
    void compareBox(float w, float h);     // round 6: before / after the newest change on the same stored samples
    void go(Page p, Sub s = None);

    void send(const std::string& cmd, const std::string& args = "{}", bool token = true, const std::string& what = "");
    void handleReply(const Reply& r);
    void startEngine();
    void refreshProfiles();
    void refreshProfile(const std::string& key);
    std::string gameKey() const;           // the game the Feel page edits
    std::string gameName(const std::string& key) const;
    void setToast(const std::string& text, int level);
    bool busy(const std::string& cmd) const;

    AppOptions m_o;
    EngineClient m_net;
    std::function<void()> m_wake;
    cJSON* m_rig = nullptr;                // newest rig_state (parsed)
    uint64_t m_rig_ver = 0, m_conn_ver = 0;
    bool m_connected = false;
    cJSON* m_profiles = nullptr;           // profile_list result
    cJSON* m_games_list = nullptr;         // game_list result (game plugin packages: what was skipped and why)
    cJSON* m_profile = nullptr;            // profile_get result of gameKey()
    std::string m_profile_key;
    double m_profile_rev = -1;
    std::string m_log_text;                // log_tail (Details)
    std::string m_board_reply;             // the raw command's answer (Details)
    std::string m_last_refusal;            // the newest refused request with its code ("[code: ...]"), for Technical details
    char m_board_line[160] = {};
    std::string m_export_folder;
    std::string m_engine_version, m_engine_api;
    std::string m_pick_game;               // chosen on the Games page
    Page m_page = Drive;
    Sub m_sub = None;
    int m_axis = 0;                        // FeelAxis / Live
    bool m_live_all = true;                // round 2: the live graph opens on all six
    bool m_live_rig = true;                // round 3: all six shows the rig's motion (after the settings); false = the game's
    bool m_whatis = false;                 // round 3: "What is what" open (Settings > About)
    std::string m_export_file;
    bool m_setup_details = false;          // round 4: Rig setup details (one step down)
    int m_scroll_export = 0;               // round 4: bring the export result into view (round 5: over a few frames)
    mutable std::map<std::string, std::array<float, 4>> m_rects;   // round 4 (judge only): screen rects of persistent controls
    void rect(const char* name);           // records the last item's rect
    std::string m_toast; int m_toast_level = 0; double m_toast_t = 0;
    std::string m_confirm;                 // a two-step button armed ("reset_game:<key>", "reset_feel")
    double m_confirm_t = 0;                // round 5: when it was armed (a double click must not confirm unread)
    int m_live_mode = 2;                   // round 5: the live graph shows 0 the rig, 1 the game, 2 both (one control row in every view)
    mutable std::map<std::string, double> m_shown;   // round 5 (judge only): numbers as last drawn, e.g. return_feel / return_why
    double m_engine_start_t = -1; std::string m_engine_start_err;
    std::vector<std::pair<int, std::string>> m_busy;   // tag -> cmd
    int m_tag = 0;
    std::vector<std::string> m_tag_what;   // tag -> words for the toast
    uint64_t m_plot_ver = 0;
    bool m_plot_on = false;
    float m_drag_strength = -1;            // slider value while dragged
    int m_wash_default[6] = {0, 0, 0, 0, 0, 0};
    double m_return_s[6] = {0, 0, 0, 0, 0, 0}; std::string m_return_key;   // round 5: profile_get.return_s of m_profile_key
    double m_smooth_s[6] = {0, 0, 0, 0, 0, 0};                             // round 6: profile_get.smooth_delay_s
    std::vector<std::pair<double, std::string>> m_marks;                   // round 6: settings changes on the graph (plot time, words)
    std::map<int, float> m_rig_scale;                                      // round 6: rig scale per motion (-1 all six), fixed per visit
    std::vector<float> m_cmp_t, m_cmp_g, m_cmp_b, m_cmp_a; int m_cmp_axis = -1; std::string m_cmp_change;   // round 6: cue_compare
    std::string m_copied;                                                  // round 6: the copy row keeps its space after the confirm   // the preset's return-to-centre (profile_get defaults)
    // APP48:
    mutable std::string m_shown_sign;      // judge only: the sign line as last drawn under a one-motion panel
    std::vector<std::string> m_mark_words; // judge only: the newest marker words (the compare caption must say the same change)
    cJSON* m_boards = nullptr;             // boards_list (approve a rig controller by its USB identity)
    double m_boards_t = -10;
    void boardsCard();                     // the rig controllers present (serial numbers) and the approval
    // Motion presets (engine motion_presets / motion_preset_apply): the picker on the Feel page
    cJSON* m_presets = nullptr;            // motion_presets result
    double m_presets_t = -10;              // when it was last asked (Feel page: every 3 s, and after each change)
    bool m_presets_open = false;           // the picker unfolded (one line with the preset in force otherwise)
    void presetsCard();
    // The motion test (engine axis_test_*, docs/AXIS_TEST.md): a card on the Rig page under Homing
    void axisTestCard();
    bool m_axt_clear = false;              // "Nobody is in the seat and the area around the rig is clear" ticked (cleared at each start)
    bool m_axt_opts = false;               // the Options part unfolded
    bool m_axt_axes[6] = {true, true, true, true, true, true};   // heave roll pitch yaw surge sway (this app's choice, sent with Start)
};

}  // namespace ui2
