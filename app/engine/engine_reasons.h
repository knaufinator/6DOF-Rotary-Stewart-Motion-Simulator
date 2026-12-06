#pragma once
/*
 * APP48: every reason code the rig controller (board), the link or the rig software gives for a refusal, a stop or a failed homing,
 * as ONE plain sentence and what to do. The top level of every client shows `text` + `todo`; the raw code stays under Technical
 * details. docs/UI2_DESIGN.md section 17.3 prints this table. Unknown codes get a general sentence (never a raw code on top).
 */
#include <cctype>
#include <cstring>
#include <string>

namespace eng {

struct ReasonWords { const char* code; const char* text; const char* todo; bool fault; };

inline const ReasonWords* reason_table(int* n) {
    static const char* kLook = "Look at the arms. If they hang below their home, press \"Home the rig\" and choose \"The arms are below home\"; if they are above it, choose \"The arms are above home\".";
    static const ReasonWords t[] = {
        // ── the homing start guard (build 42 / 42b): nothing moved ──
        {"CLOSED_NO_HINT", "An arm is not at its sensor and the rig controller has no saved position for it, so it cannot tell whether the arm is above or below home. Nothing moved.", kLook, false},
        {"CLOSED_HINT_STALE", "An arm is not at its sensor and the rig controller's saved position is out of date (the arms moved after it was saved). Nothing moved.", kLook, false},
        {"CLOSED_HINT_GEAR", "An arm is not at its sensor and its saved position was taken at another drive gear. Nothing moved.", kLook, false},
        {"HINT_LEFT_MAGNET", "An arm has moved away from its sensor since its position was saved, and which way is unknown. Nothing moved.", kLook, false},
        {"HINT_BELOW_BUT_OPEN", "An arm's saved position and its sensor disagree (a moved arm or a sensor fault). Nothing moved.", "Check that arm and its sensor cable, then press \"Home the rig\" again.", false},
        {"ABOVE_NEEDS_CONFIRM", "An arm is above its home by more than the 10 degrees the rig controller may move down without your confirmation. Nothing moved.", "Look at the arms; if they are above home, press \"Home the rig\" and choose \"The arms are above home\".", false},
        {"RIG_LOAD_UNSET", "The rig controller does not know what is on the arms: the rig setup is not chosen yet. Nothing moved.", "Choose the rig setup: \"platform mounted on the arms\" or \"arms bare (bench test)\".", false},
        {"DROP_NEEDS_LOADED", "Homing by letting the arms drop works only with the platform mounted. Nothing moved.", "Check the rig setup on the Rig page.", false},
        {"DROP_NOT_SUPPORTED", "This rig controller cannot home by letting the arms drop (its firmware is older than build 42b). Nothing moved.", "Update the rig controller's firmware.", false},
        {"DROP_NEEDS_ALL_SIX", "Homing by letting the arms drop needs all six arms at once. Nothing moved.", "Home all six.", false},
        {"HALL_NOT_READ", "The rig controller's sensor readings are not in yet. Nothing moved.", "Wait a moment and press \"Home the rig\" again.", false},
        {"FIELD_OFF", "The sensor power is off, so the arms' sensors cannot be read. Nothing moved.", "Press \"Home the rig\" again: it switches the sensor power on first. If it stays off, check the 12 V sensor supply.", false},
        // ── the firmware's own homing parameter checks (make_params6): nothing moved ──
        {"NO_CALIBRATION", "The rig controller has no home calibration for an arm. Nothing moved.", "The home calibration is set up once with the full app (Equipment > Homing).", false},
        {"NO_MAX_STEPS", "The rig controller has no travel limit stored for an arm's homing. Nothing moved.", "Set it once with the full app (Equipment > Homing).", false},
        {"FAR_REQUIRED", "The homing travel is longer than the arms' travel limit. Nothing moved.", "Check the homing travel setting.", false},
        {"CAL_GEAR_MISMATCH", "The home calibration was made at another drive gear. Nothing moved.", "Confirm the drive gear on the Rig page, or redo the calibration with the full app.", false},
        {"CAL_DIR_MISMATCH", "The home calibration's direction does not match. Nothing moved.", "Redo the calibration with the full app.", false},
        {"SPEED_RANGE", "The homing speed setting is out of range. Nothing moved.", "Check the rig software's homing settings.", false},
        {"TRAVEL_RANGE", "The homing travel setting is out of range. Nothing moved.", "Check the rig software's homing settings.", false},
        {"BAD_REQUEST", "The rig controller did not accept the homing request. Nothing moved.", "Export the logs (Settings > Help and logs) and send them.", false},
        {"STATE", "The rig controller was in the middle of another step (homing, a run or storing a setting) and did not take the request. Nothing moved.", "Wait a moment and try again.", false},
        // ── homing that started and stopped ──
        {"SEEK_DOWN_CAP", "An arm went down the allowed 10 degrees without reaching its sensor and stopped there.", "Look at the arm: if it is above home, press \"Home the rig\" and choose \"The arms are above home\".", true},
        {"SEEK_OPEN_NOT_CLEARED", "An arm did not leave its sensor while moving down and stopped.", "Check that arm's sensor and its magnet, then home again.", true},
        {"SEEK_MAX_STEPS", "An arm did not find its sensor within its travel and stopped.", "Check the arm and its sensor, then home again.", true},
        {"SEEK_TIMEOUT", "Homing took too long and stopped.", "Check the arms and the sensors, then home again.", true},
        {"SEEK_ESTOP", "The Pause (E-stop) button was pressed during homing; the arms stopped where they were.", "Release the button and press \"Home the rig\" again.", true},
        {"SEEK_DRIVE_ALARM", "A motor driver reported an alarm during homing; the arms stopped.", "Switch the motor power off and on, then home again.", true},
        {"SEEK_FIELD_OR_POWER_LOST", "The sensor power was lost during homing; the arms stopped.", "Check the 12 V sensor supply, then home again.", true},
        {"SEEK_FOLLOW_LOST", "An arm did not follow its target during homing and stopped.", "Check the arm for anything blocking it, then home again.", true},
        {"SEEK_OTHER_AXIS_MOVED", "An arm that was not homing moved, so homing stopped.", "Check the arms, then home again.", true},
        {"STOP_OR_EXTERNAL_FAULT", "Homing was stopped before it finished.", "Press \"Home the rig\" when you are ready.", true},
        {"HOST_HEARTBEAT_LOST", "The connection to the rig controller stalled during homing; it stopped the arms.", "Home again. If it repeats, export the logs.", true},
        {"HEARTBEAT_STALL", "This PC stalled during homing, so the rig software stopped the arms.", "Home again. If it repeats, export the logs.", true},
        {"LINK_LOST", "The rig controller stopped answering during homing.", "Check the controller's USB cable, then home again.", true},
        {"HOMING_DROP_TORQUE_RELEASED", "The motors let go of the arms to home them (torque-drop homing).", "Wait: the rig homes from below.", false},
        // ── torque-drop homing (42b) ──
        {"DROP_TORQUE_NOT_RELEASED", "The motors did not let go of the arms when asked, so the drop homing stopped.", "Check the drives' torque-enable wiring and settings, then home again.", true},
        {"DROP_AXIS_STILL_OPEN", "After the motors let go, an arm stayed at its sensor instead of dropping.", "Check the rig setup: is the platform really mounted on the arms? Then home again.", true},
        {"DROP_ESTOP", "The Pause (E-stop) button was pressed during the drop homing.", "Release it and home again.", true},
        {"DROP_FIELD_OR_POWER_LOST", "The sensor power was lost during the drop homing.", "Check the 12 V sensor supply, then home again.", true},
        {"DROP_DRIVE_ALARM", "A motor driver reported an alarm during the drop homing.", "Switch the motor power off and on, then home again.", true},
        {"DROP_INPUT_FAULT", "The rig controller's inputs reported a fault during the drop homing.", "Export the logs and home again.", true},
        {"DROP_STOPPED", "The drop homing was stopped.", "Home again when you are ready.", true},
        {"DROP_ENERGISE_FAILED", "The motors did not come back on after the drop.", "Check the motor power, then home again.", true},
        {"DROP_ENERGISE_LOST", "The motors went off again right after the drop.", "Check the motor power, then home again.", true},
        {"DROP_AXIS_OPEN_AFTER_ENERGISE", "An arm was at its sensor right after the motors came back on.", "Check that arm, then home again.", true},
        {"DROP_SEEK_REFUSED", "After the drop the rig controller did not start the homing.", "Home again. If it repeats, export the logs.", true},
        // ── the board's own homing (build 46 auto-home): results ──
        {"SETTING_OFF", "Homing by itself is switched off on the rig controller.", "Press \"Home the rig\", or switch \"Home by itself when I switch the motor power on\" on in Settings.", false},
        {"BOOT_SETTING_OFF", "The motor power was already on when the rig controller started, and \"Home by itself when the rig controller starts\" is off.", "Press \"Home the rig\", or switch the motor power off and on.", false},
        {"BOOT_GUARD_UNFINISHED", "The rig controller restarted in the middle of homing, so it did not home by itself again.", "Press \"Home the rig\".", false},
        {"BOOT_GUARD_RESET", "The rig controller restarted unexpectedly (not a power-on), so it did not home by itself.", "Press \"Home the rig\". If it keeps restarting, check its power supply.", false},
        {"PARAMS_UNSET", "The rig controller has no homing settings stored, so it did not home by itself.", "Switch \"Home by itself\" off and on again in Settings (that stores them), or press \"Home the rig\".", false},
        {"GEAR_INVALID", "The drive gear on the rig controller is not valid, so it did not home.", "Confirm the drive gear on the Rig page.", false},
        {"GEAR_NEVER_CONFIRMED", "The drive gear has never been confirmed on the rig controller, so it does not home or move.", "Confirm the drive gear on the Rig page.", false},
        {"GEAR_MISMATCH", "The drive gear differs from the gear that was confirmed, so the rig controller does not home or move.", "Check the drives' gear setting, then confirm it on the Rig page.", false},
        {"GEAR_UNCONFIRMED", "The drive gear has not been confirmed on the rig controller, so it does not move.", "Confirm the drive gear on the Rig page.", false},
        {"ESTOP", "The Pause (E-stop) button was pressed, so the rig controller did not home.", "Release the button; it tries once more by itself after the release.", false},
        {"DRIVES_OFF", "The motor power was off, so the rig controller did not home.", "Switch the motor power on.", false},
        {"DRIVE_ALARM", "A motor driver was in alarm, so nothing moved.", "Switch the motor power off and on.", true},
        {"BOARD_BUSY", "The rig controller was still busy with an earlier step (for example the end of the last run). Nothing moved.", "Press \"Home the rig\".", false},
        {"ALREADY_HOMED", "The rig was already homed.", "Nothing to do.", false},
        {"NVS_WRITE", "The rig controller could not store a setting.", "Try again. If it repeats, export the logs.", true},
        {"FIELD_NOT_GOOD", "The sensor power did not come up, so the rig controller did not home.", "Check the 12 V sensor supply, then press \"Home the rig\".", false},
        {"INPUT_FAULT", "The rig controller's inputs reported a fault, so it did not home.", "Export the logs; then press \"Home the rig\".", true},
        {"ARM_FAILED", "The motors did not come on for homing.", "Check the motor power, then press \"Home the rig\".", true},
        {"SEEK_NOT_STARTED", "The rig controller did not start homing.", "Press \"Home the rig\".", false},
        // ── runs, the game settings check, the link ──
        {"NEEDS_HOME", "The rig needs homing before it can move.", "Press \"Home the rig\".", false},
        {"PROFILE_MISMATCH", "The rig controller checked this game's motion settings and they did not match what the rig software sent, so it will not move for this game.", "Press \"Send settings again\". If it repeats, reset this game's settings in Games.", false},
        {"ARM_REFUSED_PROFILE_NEEDS_PLAYOUT", "This game's settings use \"play out every sample\", which this rig controller's firmware does not have.", "Switch it off in Games > this game > Advanced, or update the firmware.", false},
        {"ARM_REFUSED_AXES_NOT_AT_REST", "The arms were still settling after homing.", "Nothing: it starts again in a few seconds.", false},
        {"ARM_REFUSED_LANE_RATES", "The speed limits of the motion preset in force were refused by the rig software's own check before the start (they are outside what this rig allows), so nothing moved.", "Feel page: choose another motion preset, then press Start. If it is one of your own presets, correct its speed values (they must stay within the shipped presets' limits).", false},
        {"LIVE6_REFUSED", "The rig controller refused to start the run.", "Press Start again. If it repeats, export the logs (Settings > Help and logs).", false},
        // ── a run the rig controller ended by itself (STREAM:END end=...): it eases back to the middle and stays homed ──
        {"CUE_CLIP", "An arm reached the edge of the allowed travel, so the rig controller ended the run and eased back to the middle.", "Lower Motion strength on the Feel page, or allow more arm travel on the Rig page (\"Arm travel allowed while following\"), then press Start.", false},
        {"LIVE_DIVERGENCE", "The motion asked for was faster than the motors could follow, so the rig controller ended the run and eased back to the middle.", "Lower Motion strength or add smoothing on the Feel page, then press Start.", false},
        {"PORT_LOST", "The connection to the rig controller was lost (cable, USB or its power).", "Check the controller's USB cable and power. The rig software reconnects by itself and then only shows the status; press Start again to move.", true},
        {"BOARD_NOT_PRESENT", "The approved rig controller is not plugged in (no USB device with its serial number).", "Plug in the rig controller's USB cable.", true},
        {"BOARD_NOT_APPROVED", "No rig controller has been approved on this PC yet.", "Rig page: check the serial number shown and approve the rig controller.", false},
        {"BOARD_AMBIGUOUS", "Two USB devices carry the same rig controller identity, so none is opened.", "Unplug the one that is not the rig controller.", true},
        {"FIRMWARE_TOO_OLD", "The rig controller's firmware is older than build 47, so the rig software only shows its status; nothing moves from here.", "Update the rig controller to build 47 (or use the previous app).", false},
        {"DRY_TEST_MODE", "The rig software runs this rig controller in dry test mode: it streams without motion and does not home.", "Nothing (a test setup).", false},
        // ── the Pause (E-stop) button (build 47) and power ──
        {"ESTOP_PAUSE_DRIVE_ALARM", "The motor power went off during the pause, so the arms' position is lost.", "Switch the motor power back on: the rig homes by itself if that is switched on, else press \"Home the rig\".", true},
        {"ESTOP_PAUSE_TORQUE_LOST", "The motors let go during the pause, so the arms' position is lost.", "Press \"Home the rig\".", true},
        {"ESTOP_PAUSE_FIELD_OR_POWER_LOST", "The sensor power was lost during the pause, so the arms' position is lost.", "Check the 12 V sensor supply, then press \"Home the rig\".", true},
        {"ESTOP_DURING_REREFERENCE", "The Pause button was pressed while the rig was re-finding its home, so the position is lost.", "Release it and press \"Home the rig\" (nobody in the seat).", true},
        {"STREAM_ESTOP_REFERENCE_DROPPED", "The Pause (E-stop) button ended the run (the pause setting is \"stop\").", "Release it and press \"Home the rig\".", true},
        {"ESTOP_SENT_REFERENCE_DROPPED", "The rig was stopped at once (emergency stop); the arms' position is lost.", "Press \"Home the rig\".", true},
        {"DRIVE_POWER_LOST_ALARMS_3F", "The motor power went off, so the arms' position is no longer known.", "Switch the motor power on.", false},
        {"FIELD_OR_POWER_LOST", "The sensor power went off, so the arms' position is no longer known.", "Check the 12 V sensor supply, then home.", true},
        {"BOOT", "The rig controller has started and has not homed yet.", "Home the rig.", false},
    };
    *n = int(sizeof(t) / sizeof(t[0]));
    return t;
}
inline const ReasonWords* reason_find(const std::string& code) {
    int n = 0; const ReasonWords* t = reason_table(&n);
    for (int i = 0; i < n; ++i) if (code == t[i].code) return &t[i];
    return nullptr;
}
// The first known code in a message ("REFUSED RIG_LOAD_UNSET: ..."), else its first upper-case word of 4+ letters, else "".
inline std::string reason_code_in(const std::string& msg) {
    std::string first;
    size_t i = 0;
    while (i < msg.size()) {
        while (i < msg.size() && !(isupper((unsigned char)msg[i]) || msg[i] == '_')) ++i;
        size_t j = i;
        while (j < msg.size() && (isupper((unsigned char)msg[j]) || isdigit((unsigned char)msg[j]) || msg[j] == '_')) ++j;
        if (j > i) {
            const std::string w = msg.substr(i, j - i);
            if (j - i >= 4 && (j >= msg.size() || !islower((unsigned char)msg[j]))) {
                if (reason_find(w)) return w;
                if (first.empty() && w.find('_') != std::string::npos) first = w;
            }
        }
        i = j + 1;
    }
    return first;
}
// Plain words for a code: the table's sentence, or a general one that keeps the code for Technical details.
inline std::string reason_text(const std::string& code) {
    if (const ReasonWords* r = reason_find(code)) return r->text;
    return code.empty() ? std::string("The rig controller refused (no reason given).") : std::string("The rig controller refused this (the code is under Technical details).");
}
inline std::string reason_todo(const std::string& code) {
    if (const ReasonWords* r = reason_find(code)) return r->todo;
    return "Try again. If it repeats, export the logs (Settings > Help and logs).";
}

}  // namespace eng
