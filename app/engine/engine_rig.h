#pragma once
/*
 * UI2 (rounds 1-6) + APP48: the "rig model" of the engine API, for the new small app (app/ui2) and any later client: one read verb
 * (rig_state) and one push topic (rig) that say, in plain words and stable codes, whether the rig can drive, why not and what to
 * do; plus the verbs the app needs and a decimated sample topic (plot) for live graphs. docs/UI2_DESIGN.md sections 5, 12-17.
 *
 * APP48: every board fact comes from the board itself through the link (build 47 board, real or simulated): drive power and alarms
 * (R14:STATUS alarm lines), homed (COM:HOME?), homing (the link's homing action, the board's own auto-home: COM:AUTOHOME?), the rig
 * setup and the two auto-home switches (COM:AUTOHOME?, stored on the board), the silence time and phase (COM:SILENCE?), the Pause
 * (E-stop) button (COM:ESTOP?), the gear confirmation (COM:GEAR?). The engine keeps only its own PC-side facts here (what the driver
 * asked, why the rig stopped, undo, the plot ring) and its own settings (auto-start, auto-follow, notifications, keep awake).
 */
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace eng {

struct RigSettings {   // the ENGINE's settings (PC side). The board's own settings are read back from the board, never stored here.
    bool auto_start = true;          // engine starts with Windows (the registry entry is written at install, M5)
    bool auto_follow = true;         // follow the game after a homing (yours or the board's own); never with bare arms, never after an alarm
    bool notify = true;              // a Windows notification (tray balloon) when a problem starts
    bool keep_awake = true;          // keep the PC awake while a run is in hand (default on)
};

// One sample of the plot ring: host time, the six motion values the game sent (signed % of full scale), and what the rig does with
// them: the rig controller's own cue code after strength, smoothing and return-to-middle (seat tilt included since round 6).
struct PlotRow { double t; float v[6]; float c[6]; };

// Round 3: where each motor sits. ONE table, persisted in <data>\ui2_rig.json "motor_layout" (corrected in one place).
struct MotorPos { std::string name; float angle_deg; };   // seen from above; 90 = front (the wheel), counter-clockwise

class RigModel {
public:
    void load(const std::string& file);
    void save();

    std::mutex lock;                 // guards everything below
    RigSettings settings;
    bool want_follow = false;        // the driver (or auto-follow after his homing) wants the platform to follow the game
    std::string last_stop_source;
    std::string follow_error;
    double last_arm_try = 0;
    uint64_t samples_at_arm = 0;
    uint64_t change = 1;
    std::string stop_reason;         // why the rig is homed but not following: you | restart | fault | alarm | refused | bench | auto_off | lost | board_home | run_ended | ""
    double hold_t0 = 0;
    bool arming = false;             // a session arm is in hand
    double applying_until = 0;       // a feel change while following: re-arm in progress
    std::string last_game;           // the newest game key the rig followed (persisted)
    // Undo per game: a stack of up to kUndoDepth steps (RAM only: empty after a start of the engine). undo / undo_what / undo_kind
    // mirror the TOP step (the newest change) for every reader that shows or compares one change.
    struct UndoStep { std::string json, what, kind; };
    static constexpr size_t kUndoDepth = 20;
    std::map<std::string, std::vector<UndoStep>> undo_stack;
    void undoPush(const std::string& key, const std::string& json, const std::string& what, const std::string& kind) {
        auto& v = undo_stack[key]; v.push_back({json, what, kind});
        if (v.size() > kUndoDepth) v.erase(v.begin());
        undoMirror(key);
    }
    bool undoPop(const std::string& key, UndoStep& out) {   // caller holds lock
        auto it = undo_stack.find(key); if (it == undo_stack.end() || it->second.empty()) return false;
        out = it->second.back(); it->second.pop_back();
        undoMirror(key); return true;
    }
    void undoMirror(const std::string& key) {
        auto it = undo_stack.find(key);
        if (it == undo_stack.end() || it->second.empty()) { undo.erase(key); undo_what.erase(key); undo_kind.erase(key); if (it != undo_stack.end()) undo_stack.erase(it); return; }
        const UndoStep& t = it->second.back(); undo[key] = t.json; undo_what[key] = t.what; undo_kind[key] = t.kind;
    }
    size_t undoDepth(const std::string& key) const { auto it = undo_stack.find(key); return it == undo_stack.end() ? 0 : it->second.size(); }
    std::map<std::string, std::string> undo;   // game key -> profile JSON before its newest change (the top of undo_stack)
    std::map<std::string, std::string> undo_what;
    double arm_ok_t = 0;             // the newest successful arm: the "easing in" seconds after it (timed: the board reports no ramp state)
    MotorPos motors[6] = {{"front right", 70}, {"front left", 110}, {"left", 190},
                          {"rear left", 230}, {"rear right", 310}, {"right", 350}};
    std::map<std::string, std::string> undo_kind;
    std::string confirmed_key; uint64_t confirmed_rev = 0;
    double stop_t = 0;
    // APP48: what the engine remembers of the board's episodes (from its status, transition by transition):
    bool alarm_episode = false;      // a drive alarm was seen; when homed again the rig waits for Start once
    int last_alarm_axis = -1;
    bool home_by_pc = false;         // the homing in hand / the newest one was started by "Home the rig" (auto-follow applies only to it)
    bool homing_seen = false;        // a homing (the engine's or the board's) was in hand at the last look
    bool test_home_busy = false;     // TEST ONLY (debug_scenario home_busy): every look sees a board read in hand (home_op "busy")
    int last_homed = 0;              // the homed mask at the last look
    bool board_restarted = false;    // the board was homed, then reported home lost = BOOT (it restarted); cleared when homed again
    std::string home_code;           // the newest homing's end: "" (none yet), "OK", or the reason code
    std::string home_raw;            // its raw message (Technical details)
    std::string home_ask;            // the confirmation the driver gave for the homing in hand: "", "below", "above"
    std::string board_ah_end;        // the newest AUTOHOME:END line handled
    bool board_lost = false;         // the port was lost since the last open (shown until the next deliberate act)
    std::string offer;               // the first-run question "home by itself at power-on": "" not answered, "yes", "later" (persisted)
    bool notified = false; std::string notified_phase;   // the newest problem phase a notification was shown for
    // Runs the rig controller ended by itself (STREAM:END end= CUE_CLIP, LIVE_DIVERGENCE, ...; not a STOP from this PC). One end:
    // the run is armed again as before; kRunEndsMax within kRunEndWindowS: no more arms, stop_reason "run_ended" (phase run_ended)
    // until the driver's Start (follow), which also clears the count.
    static constexpr int kRunEndsMax = 2;
    static constexpr double kRunEndWindowS = 60.0;
    std::vector<double> board_end_t;  // the times of the board's own run ends (pruned to the window)
    std::string run_end_code;         // the newest one's end name (Technical details) ...
    std::string run_end_raw;          // ... and its raw STREAM:END6 line (or STREAM:END)
    double run_end_t = 0;             // ... and when it was seen (qpc seconds; 0 none)
    std::string fault_why, fault_line;   // the newest run fault the engine noted (link reason, the board's STREAM:REFUSED line)
    uint64_t run_end_seen = 0;       // the link's run count of the newest ENDED run looked at (each run counted once)

    void push(double t, const float v[6], const float c[6]);
    void since(uint64_t& cursor, std::vector<PlotRow>& out, size_t max) const;
    uint64_t rowsTotal() const;
    void rate(double now, double window_s, double& hz, double& age, double* peak = nullptr, double* peak_rig = nullptr) const;
private:
    std::string m_file;
    static constexpr size_t kRing = 4096;
    mutable std::mutex m_plot_lock;
    PlotRow m_ring[kRing] = {};
    uint64_t m_head = 0;
};

}  // namespace eng
