#pragma once
/*
 * ENGINE M0: the engine's own settings file (<data_dir>\engine_settings.json, format "stewart-engine-settings", version 1).
 * The app's stewart_settings.json is not read or written. Unknown keys are kept out (the file is rewritten from these fields);
 * a newer version is refused (the engine starts on the defaults and says so in its log, the file is left alone).
 */
#include <string>
#include <vector>

namespace eng {

struct Settings {
    int version = 1;
    int control_port = 8775;           // 127.0.0.1 only. The app keeps 8770 until M4.
    // The board the engine opens at start (APP48, docs/ENGINE_ARCHITECTURE.md "board"):
    //   "sim": the simulated board in this process (sim_level 47: the build-47 board; 41: the rig's firmware today).
    //   "usb": the R14 found by its USB identity (an approved entry of `boards`, the one named by board_use); never a COM number.
    //   (a "tcp" relay to the spare board exists only through the command-line option --test-board-tcp host:port.)
    // A real board needs --allow-real-port too. The open never arms: arming is a verb (Start), stops need none.
    std::string board_mode = "sim";
    bool board_open_at_start = true;   // allowed at PC start
    int sim_level = 47;                // 47 or 41
    // M1 legacy session (session_arm only: a fresh simulated board per arm, as M1 tested it).
    int sim_build = 37;
    std::string sim_homing = "41";
    bool sim_profile = true;
    // A real board: dry streams only (the owner switches real motion on at M3, at the rig). The simulated board models motion.
    bool board_dry = true;
    struct BoardId { std::string name, vid, pid, serial; };
    std::vector<BoardId> boards;       // identities the owner approved (first connection: the app shows the serial and asks)
    std::string board_use = "rig";     // which approved identity to open
    // The homing parameters of "Home the rig" (the rig's values; tests set faster ones).
    double home_speed_dps = 6.0, home_approach_dps = 0.5, home_travel_deg = 110.0;
    int home_reps = 1, home_timeout_s = 120;
    bool home_far = true;
    // The full UI (the existing app) launched from the tray. M0: the launch hook only; off until the owner switches it on.
    std::string ui_exe = "stewart-platform.exe";   // relative: the engine's exe_dir
    bool ui_launch_enabled = false;
    int ui_control_port = 8776;        // the port handed to the launched app (never 8770: a live app may hold it)
    // Auto-start: a per-user startup entry, off until switched on. M0: the toggle writes only to a dry-run record unless
    // autostart_real is true (never in this task).
    bool autostart_real = false;
    // Session recipe file (M1): the game session's r14_open values (engine/config/game_session_ac.json next to the exe).
    std::string session_file = "config\\game_session_ac.json";
    // The motion tick: its own low-latency background thread on a high-resolution timer, never a screen frame: 50..1000 Hz.
    int tick_hz = 250;
    // The arm travel a game run may use, in degrees of arm travel from the middle: the run's lane limit, its pose window and the
    // window cap (counts at the board's gear, COM:GEAR? ppd_milli; never above the board's LIMIT counts or kRunWindowMaxCounts).
    // 5.76 deg = 8000 counts at gear 1, the session recipe's bench value (nothing changes unless the driver raises it).
    double run_window_deg = 5.76;
    // Motion presets (engine_presets.h): the name of the preset applied last ("" none), whether it was bench-only (Start is then
    // refused unless the board's rig setup is "arms bare"), and its lane rules (COM:STREAM LIVE vmax / w20 / w100; vmax 0: the
    // session recipe's). Taken at every arm; the link checks them against the recipe's bounds again.
    std::string motion_preset;
    bool motion_preset_bench = false;
    int lane_vmax = 0, lane_w20 = 0, lane_w100 = 0;
    // The game the driver chose (tray "Game" menu, the game chooser, game_activate): its package key ("" = never chosen; the
    // session recipe's game is then the default and the chooser is offered once at start). Never switched automatically.
    std::string game;
    // The motion test (docs/AXIS_TEST.md): how far each axis goes (percent of the largest excursion inside the limits in force) and
    // the two speeds (peak arm speed, degrees per second; each is also held under the speed cap in force at the start).
    int axis_test_amplitude_pct = 100;
    double axis_test_slow_dps = 10.0, axis_test_fast_dps = 30.0;
};
constexpr int kAxisTestAmplitudeMin = 10, kAxisTestAmplitudeMax = 100;
constexpr double kAxisTestDpsMin = 1.0, kAxisTestDpsMax = 120.0;
constexpr double kRunWindowDegMin = 1.0, kRunWindowDegMax = 60.0;
constexpr long kRunWindowMaxCounts = 41000;   // the link's LIVE ceiling (firmware kLiveLimitMax)

// Loads the file (missing: defaults, written back). err: a note for the log (the engine still starts on defaults).
Settings load_settings(const std::string& path, std::string& note);
bool save_settings(const std::string& path, const Settings& s, std::string& err);

}  // namespace eng
