#pragma once
/*
 * ENGINE M0: the verb classes of the control API (docs/ENGINE_ARCHITECTURE.md, "IPC contract").
 *
 *   READ    no token; answered on the connection's own thread from thread-safe snapshots (never waits for the core thread)
 *   STOP    no token (stopping is always allowed); answered on the connection's thread through EngineCore::stopAll()
 *   STATE   token required; executed on the engine's core thread (one at a time, in arrival order)
 *   MOTION  token required; executed on the core thread
 *   UI_ONLY needs the full UI (windows, screenshots, plots, recordings, entities): refused with code UI_ONLY
 *   LATER   a core verb of the app that the engine does not carry yet (M2 / M3 / M4): refused with code NOT_IN_ENGINE
 *   TEST    only with --test-seams (debug_sleep, debug_crash): token required, core thread
 */
#include <cstring>

namespace eng {

enum class VerbClass { Unknown, Read, Stop, State, Motion, UiOnly, Later, Test };

inline const char* verb_class_name(VerbClass c) {
    switch (c) {
        case VerbClass::Read: return "read";
        case VerbClass::Stop: return "stop";
        case VerbClass::State: return "state";
        case VerbClass::Motion: return "motion";
        case VerbClass::UiOnly: return "ui_only";
        case VerbClass::Later: return "later";
        case VerbClass::Test: return "test";
        default: return "unknown";
    }
}

struct VerbDef { const char* name; VerbClass cls; const char* what; };

// The one table. The capabilities verb prints it; the server classifies by it.
inline const VerbDef* verb_table(int* n) {
    static const VerbDef t[] = {
        // read-only
        {"hello", VerbClass::Read, "version handshake: {client, api} -> engine version, api range, topics, state"},
        {"ping", VerbClass::Read, "liveness (app-compatible fields)"},
        {"capabilities", VerbClass::Read, "the verb table with classes"},
        {"engine_state", VerbClass::Read, "the tray state machine, board, plugin, profile, threads, tray"},
        {"status", VerbClass::Read, "engine_state's short form"},
        {"r14_status", VerbClass::Read, "the board link status (subset of the app's r14_status, same field names)"},
        {"log_tail", VerbClass::Read, "{n} newest engine log lines"},
        {"perf", VerbClass::Read, "process CPU, memory, handles, threads, per-thread wake counters"},
        {"plugin_list", VerbClass::Read, "plugins found in <exe_dir>\\plugins, the active one, its game"},
        {"game_list", VerbClass::Read, "the games found at the start (game plugin packages *.simgame and loose plugins), what was skipped and why"},
        {"profile_list", VerbClass::Read, "game profiles (one per game)"},
        {"profile_get", VerbClass::Read, "{game|key} one profile"},
        {"profile_state", VerbClass::Read, "the profile handshake as the link sees it"},
        {"settings_get", VerbClass::Read, "the engine settings and the resolved paths"},
        {"autostart_get", VerbClass::Read, "the auto-start entry (dry-run record in M0)"},
        {"session_get", VerbClass::Read, "M1: the game-session recipe file the engine arms with"},
        {"stream_stats", VerbClass::Read, "M1: the plugin stream's counters (rate, sequence gaps, overruns, delays)"},
        {"subscribe", VerbClass::Read, "{topics:[status,log,rig,plot], hz}: push lines on this connection (rig: on change; plot: new samples)"},
        {"unsubscribe", VerbClass::Read, "end the push on this connection"},
        // stops: always allowed
        {"stop", VerbClass::Stop, "stopAll(STOP): ordered end of any run (COM:STREAM STOP), gate closed"},
        {"estop", VerbClass::Stop, "stopAll(ESTOP): COM:STOP now (the board drops the reference), gate closed"},
        {"r14_stop", VerbClass::Stop, "= stop (app-compatible name)"},
        {"r14_estop", VerbClass::Stop, "= estop (app-compatible name)"},
        // state-changing
        {"r14_open", VerbClass::State, "open the board link (capture:<file> simulated board; COM port only with --allow-real-port)"},
        {"r14_close", VerbClass::State, "close the board link (ordered end first)"},
        {"board_status_open", VerbClass::State, "open the configured board for status only (what the engine does at start)"},
        {"plugin", VerbClass::State, "{action: list|activate|deactivate, name|index, rate} (activate selects the game's profile)"},
        {"game_activate", VerbClass::State, "{key}: choose the game: refused while the rig follows; starts the game's plugin at its rate (its profile becomes the next arm's) and stores the choice (engine_settings.json \"game\"; the tray's Game menu and the chooser take this same path)"},
        {"plugin_param_set", VerbClass::State, "{name, value} on the active plugin (kept in its game profile)"},
        {"ui_launch", VerbClass::State, "start the full UI (M0: launch hook; dry-run unless enabled in settings)"},
        {"autostart_set", VerbClass::State, "{on} the per-user startup entry (M0: dry-run record only)"},
        {"tick_set", VerbClass::State, "{hz 50..1000}: the motion tick rate (resets its lateness window)"},
        {"quit", VerbClass::State, "ordered shutdown of the engine"},
        // motion
        {"motion", VerbClass::Motion, "{on}: the gate (on needs the token; off is a stop)"},
        {"r14_arm", VerbClass::Motion, "arm the open link (profile handshake on a profile=1 board)"},
        {"session_arm", VerbClass::Motion, "M1: {game?, file?, log, dry ...} open the board with the session recipe, select the game's plugin, arm"},
        // UI2 (api 5 since APP48, engine_rig.cpp, docs/UI2_DESIGN.md section 17): the rig model for clients, from the board's own status.
        {"rig_state", VerbClass::Read, "UI2: can the rig drive, why not, what to do (phase, headline, blockers, game, profile, settings)"},
        {"boards_list", VerbClass::Read, "UI2: the boards: approved USB identities, the R14s present (by identity, not opened), Mini reserved"},
        {"board_approve", VerbClass::State, "APP48: {serial, name: rig|spare} the owner approves a present R14 by its USB identity (stored; then opened)"},
        {"board_forget", VerbClass::State, "APP48: {serial} remove an approved identity (the link closes if it was that board)"},
        {"rig_load_set", VerbClass::State, "UI2: {load: loaded|unloaded} the rig setup, stored ON THE BOARD (COM:AUTOHOME LOAD), read back"},
        {"home", VerbClass::Motion, "UI2: home all six through the board's 42b rules {confirm: below|above, stop_first}; refusals in plain words"},
        {"home_stop", VerbClass::Stop, "APP48: stop a homing now (COM:STOP; the board drops the reference)"},
        {"follow", VerbClass::Motion, "UI2: start following the game (arm on the open board; profile handshake)"},
        {"drives_recheck", VerbClass::State, "UI2: read the board's drive lines again now (R14:STATUS); nothing is changed"},
        {"profile_resend", VerbClass::Motion, "UI2: send the game's settings again (a fresh arm and handshake)"},
        {"rig_settings_set", VerbClass::State, "UI2: engine {auto_start, auto_follow, notify, keep_awake}; BOARD {auto_home_power, auto_home_boot, silence_s, pause_mode} (stored on the board, read back)"},
        {"autohome_offer", VerbClass::State, "APP48: {answer: yes|later} the first-run question \"Home by itself when the motor power is switched on: turn on?\""},
        {"gear_confirm", VerbClass::State, "APP48: {gear: 1|2} confirm the drive gear on the board (stored by build 46+)"},
        {"pause_resume", VerbClass::Motion, "APP48 (build 47): resume a run paused by the Pause (E-stop) button in mode wait"},
        {"pause_calibrate", VerbClass::State, "APP48 (build 47b): COM:ESTOP CAL (the next reset re-references and measures the gate delay)"},
        {"profile_set", VerbClass::State, "UI2: {game|key, gain_milli, tilt_level, tilt_rate_mdps 500..6000, tilt_k_surge_milli / tilt_k_sway_milli 0..150, tilt_lp_mhz 100..5000, verified, copy_from, axis + axis_gain_milli|axis_lp_mhz|axis_wash_hp_mhz|axis_reset, cue_mode, tick_hz, playout, send_cap, plugin_param:{name,value}}"},
        {"profile_reset", VerbClass::State, "UI2: {game|key} back to the shipped defaults (plugin parameters kept)"},
        {"profile_undo", VerbClass::State, "UI2 r2: {game|key} back to the version before the newest profile_set / profile_reset (one level)"},
        {"motion_presets", VerbClass::Read, "presets: the motion presets (shipped + the user's file), each with its words, speed cap, travel, strength, pose filter, offline figures, bench only, allowed now; the one in force"},
        {"motion_preset_apply", VerbClass::State, "presets: {name, key?} take a motion preset at the next Start (refused while following; bench-only presets only with arms bare)"},
        {"motion_preset_clear", VerbClass::State, "presets: back to the session recipe's lane speed rules (strength, pose filter, arm travel stay)"},
        // the motion test (docs/AXIS_TEST.md): the rig walks through its six motions, one at a time, from a stopped, homed rig
        {"axis_test_start", VerbClass::Motion, "{confirm_clear: true (nobody in the seat, the area clear), axes?: [heave roll pitch yaw surge sway], amplitude_pct? 10..100, slow_dps? / fast_dps? 1..120 (this test only)}: start the motion test; refused unless homed and stopped; its progress is rig_state.axis_test; any STOP ends it"},
        {"axis_test_stop", VerbClass::Stop, "= stop: ends the motion test at once (the rig eases back to the middle the normal way)"},
        {"axis_test_settings_set", VerbClass::State, "{amplitude_pct 10..100, slow_dps 1..120, fast_dps 1..120}: the motion test's stored settings (engine_settings.json \"axis_test\"), taken at the next test"},
        {"axis_test_plan", VerbClass::Read, "the motion test's plan with today's settings and limits: each axis's full extension (percent, mm / deg, arm degrees), the speeds used, the steps and their times"},
        {"logs_export", VerbClass::State, "UI2: copy the newest logs, profiles, settings and the state into <data>\\exports\\support-<time>"},
        {"board_command", VerbClass::State, "UI2: a raw board line (refused NOT_IN_ENGINE until M4: nothing is sent)"},
        // later (core verbs of the app that the engine does not carry yet)
        {"r14_home_all", VerbClass::Later, "APP48: use home"}, {"r14_seek", VerbClass::Later, "M4"}, {"r14_home_ref", VerbClass::Later, "M4"},
        {"r14_home_stop", VerbClass::Later, "APP48: use home_stop"}, {"r14_field", VerbClass::Later, "APP48: home switches it on"}, {"r14_gear", VerbClass::Later, "M4 (gear_confirm)"},
        {"r14_limit", VerbClass::Later, "M4"}, {"r14_tilt", VerbClass::Later, "M4"}, {"r14_css", VerbClass::Later, "M4"},
        {"r14_cueax", VerbClass::Later, "M4"}, {"r14_live_tune", VerbClass::Later, "M4"}, {"r14_env", VerbClass::Later, "M4"},
        {"r14_hall", VerbClass::Later, "M3"}, {"r14_pcb_status", VerbClass::Later, "M3"}, {"r14_home_all_status", VerbClass::Later, "M3"},
        {"profile_save", VerbClass::Later, "M4 (UI2: profile_set saves at once)"},
        {"r14_metrics", VerbClass::Later, "M4"}, {"r14_perf", VerbClass::Later, "M4 (the engine's perf verb covers its threads)"},
        {"plugin_stats", VerbClass::Later, "M4"}, {"plugin_params", VerbClass::Later, "M4"},
        // the full UI only
        {"screenshot", VerbClass::UiOnly, ""}, {"ui_get", VerbClass::UiOnly, ""}, {"ui_set", VerbClass::UiOnly, ""},
        {"window_get", VerbClass::UiOnly, ""}, {"window_set", VerbClass::UiOnly, ""}, {"docs_fixture", VerbClass::UiOnly, ""},
        {"recordings_list", VerbClass::UiOnly, ""}, {"recordings_reload", VerbClass::UiOnly, ""}, {"play", VerbClass::UiOnly, ""},
        {"playback_status", VerbClass::UiOnly, ""}, {"playback_seek", VerbClass::UiOnly, ""}, {"playback_speed", VerbClass::UiOnly, ""},
        {"playback_loop", VerbClass::UiOnly, ""}, {"mca_presets", VerbClass::UiOnly, ""}, {"mca_apply_preset", VerbClass::UiOnly, ""},
        {"mca_get", VerbClass::UiOnly, ""}, {"mca_set", VerbClass::UiOnly, ""}, {"mca_tilt", VerbClass::UiOnly, ""},
        {"intensity", VerbClass::UiOnly, ""}, {"axis_set", VerbClass::UiOnly, ""}, {"state", VerbClass::UiOnly, ""},
        {"entities_list", VerbClass::UiOnly, ""}, {"entity_add", VerbClass::UiOnly, ""}, {"entity_remove", VerbClass::UiOnly, ""},
        {"entity_enable", VerbClass::UiOnly, ""}, {"hil_connect", VerbClass::UiOnly, ""}, {"hil_command", VerbClass::UiOnly, ""},
        {"hil_status", VerbClass::UiOnly, ""}, {"hil_raw_mode", VerbClass::UiOnly, ""}, {"hil_tx_rate", VerbClass::UiOnly, ""},
        {"serial_ports", VerbClass::UiOnly, ""}, {"settings_save", VerbClass::UiOnly, ""}, {"analyze", VerbClass::UiOnly, ""},
        {"export_sequence", VerbClass::UiOnly, ""}, {"record", VerbClass::UiOnly, ""}, {"recording_delete", VerbClass::UiOnly, ""},
        {"recording_rename", VerbClass::UiOnly, ""}, {"recordings_save", VerbClass::UiOnly, ""}, {"geometry_get", VerbClass::UiOnly, ""},
        {"geometry_set", VerbClass::UiOnly, ""}, {"geometry_push", VerbClass::UiOnly, ""}, {"mca_push", VerbClass::UiOnly, ""},
        {"mca_save", VerbClass::UiOnly, ""}, {"console_rate", VerbClass::UiOnly, ""}, {"plugin_stream_dump", VerbClass::UiOnly, ""},
        {"debug_stall", VerbClass::UiOnly, ""}, {"perf_reset", VerbClass::UiOnly, ""}, {"tune_analyze", VerbClass::UiOnly, ""},
        {"r14_live_get", VerbClass::UiOnly, ""},
        // test seams (--test-seams only)
        {"debug_sleep", VerbClass::Test, "{ms}: the core thread is busy this long (a long command)"},
        {"debug_crash", VerbClass::Test, "an access violation on the core thread (the crash handler's last gasp)"},
        {"debug_flush_board_log", VerbClass::Test, "the board link's log written out now (before a test kills the engine)"},
        {"debug_scenario", VerbClass::Test, "UI2: the SIMULATED BOARD's hardware {motors_on, alarm_drive, estop, field, move_deg, start_deg, plant, mismatch, reboot, nvs_clear, mute, want_follow, settings, usb_present, home_busy}"},
        {"cue_compare", VerbClass::Read, "UI2 r6: {key, axis, secs}: the newest settings change of a game, before and after, on the same stored game samples (the motion code run twice)"},
        {"debug_feed", VerbClass::Test, "APP48: {game, rows_hz, per_row, secs}: a synthetic game source (rate tests: iRacing 60 rows x 6 = 360/s)"},
        {"debug_cue_trace", VerbClass::Test, "UI2 r4: the samples since the newest cue-preview restart (seq, t_us, game, preview) and its profile"},
        {"debug_games", VerbClass::Test, "{processes: [exe...] | null, foreground: free|busy|real, watch}: fake the game process detection / the foreground check, run the other-game watch now; the entries and every note given"},
        {"debug_tray", VerbClass::Test, "{menu, command: id, chooser}: the tray menu as drawn, a menu command through the menu's mapping (game_activate's path), whether the chooser would open by itself at a start"},
        {"debug_axis_test", VerbClass::Test, "the newest motion test's plan and, on the simulated board, what its motion chain did in each step (pose min / max per axis, peak arm counts and speed)"},
        {"debug_sim_cued", VerbClass::Test, "{clear}: the simulated profile board's record of every COM:RAW it took (cued, tag, order)"},
    };
    *n = int(sizeof(t) / sizeof(t[0]));
    return t;
}

inline VerbClass classify(const char* cmd) {
    int n = 0; const VerbDef* t = verb_table(&n);
    for (int i = 0; i < n; ++i) if (!strcmp(t[i].name, cmd)) return t[i].cls;
    return VerbClass::Unknown;
}

}  // namespace eng
