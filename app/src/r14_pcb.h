#pragma once
/*
 * APP39: the PCB STATUS of the R14 board in the main window and r14_pcb_status. One table of every
 * reason / refusal / end code the board or the link can report (code -> severity -> plain-English meaning -> suggested action),
 * shared by the panel and the control API, and the issue detection (warnings) from the newest status. Header-only, no thread.
 * The board's codes are vendored in r14fw/reasons.txt (extracted from the t39 sources); unit test r14_homing_unit "pcb" fails if a
 * code there has no entry. Rules: an exact code, or a prefix entry (code ending in '*'); a trailing _AXIS<n> is looked up without it.
 */
#include "r14_link.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace r14pcb {

enum Sev { INFO = 0, WARN = 1, ERR = 2 };
inline const char* sev_name(int s) { return s == ERR ? "error" : s == WARN ? "warning" : "info"; }
struct Reason { const char* code; int sev; const char* meaning; const char* action; };

// Board phases / normal ends are INFO; refusals that move nothing are WARN; faults that drop the reference or stop motion are ERR.
static const Reason kReasons[] = {
    // ── normal states and ends (info) ──
    {"ACCEPT", INFO, "the board took a request", "none"},
    {"REJECT", WARN, "the board refused a request (COM:REJECT)", "see the line before it for the reason"},
    {"ARMED_AT_HELD_COUNTS", INFO, "armed at the counts it held", "none"},
    {"ARMED_AXIS0_ONLY", INFO, "armed, motor 0 only", "none"},
    {"ARMED_AXIS_MASK", INFO, "armed on the referenced motors", "none"},
    {"ARMING_ALL_SIX_TORQUE", INFO, "arming: waiting for torque on all six drives", "none"},
    {"BOOT_LOCKED", WARN, "the board booted locked: no reference yet", "reference (COM:REF) or Home all six before motion"},
    {"CENTRED_WITH_BACK_OR_HOLD", WARN, "pattern refused: a centred pattern with back or hold", "change the pattern parameters"},
    {"CONSOLE_STOP", INFO, "the run ended on the host's stop", "none"},
    {"DISARMED_HELD", INFO, "disarmed, the counts held", "none"},
    {"DISARMED_REFERENCE_KEPT", INFO, "disarmed with the reference kept", "none"},
    {"HOST_LOST_DISARMED_REFERENCE_KEPT", WARN, "the host went quiet; the board disarmed, reference kept (builds before 41: a host lease)", "check the USB link / app load"},
    {"HOST_LOST_HELD", WARN, "the host went quiet; the board holds (builds before 41: a host lease)", "check the USB link / app load"},
    {"HOST_LOST_PARKED_REFERENCE_KEPT", WARN, "the host went quiet; parked, reference kept (builds before 41: a host lease)", "check the USB link / app load"},
    {"HOST_LOST_PARKING", WARN, "the host went quiet; parking (builds before 41: a host lease)", "check the USB link / app load"},
    {"MANUAL_RELATIVE_REFERENCE", INFO, "referenced where the arms stand (COM:REF)", "none"},
    {"MOVE_DONE_DISARMED", INFO, "a move finished; disarmed", "none"},
    {"PARKED_REFERENCE_KEPT", INFO, "parked home, reference kept", "none"},
    {"PARKING_ON_COMMAND", INFO, "parking on the host's command", "none"},
    {"PATTERN_DONE", INFO, "the pattern finished", "none"},
    {"REARMING_AT_HELD_COUNTS", INFO, "re-arming at the held counts", "none"},
    {"SEEK6_DONE_REFERENCE_KEPT", INFO, "home all six (measure) done; reference kept", "none"},
    {"SEEK6_MEASURE", INFO, "home all six: measuring", "none"},
    {"SEEK6_SENSOR_REFERENCE", INFO, "home all six: referencing from the sensors", "none"},
    {"SEEK6_SENSOR_REFERENCE_SET", INFO, "home all six done: motors re-zeroed at their home", "none"},
    {"SEEK6_START_OPEN_NO_MOTION", WARN, "every sensor read OPEN at the start: nothing moved", "arms in the magnets, or the sensor cable is unplugged: check, then DOWN first"},
    {"SEEKING", INFO, "a homing seek is running", "none"},
    {"SEEK_DONE_REFERENCE_KEPT", INFO, "seek (measure) done; reference kept", "none"},
    {"SEEK_MEASURE", INFO, "seek: measuring", "none"},
    {"SEEK_SENSOR_REFERENCE", INFO, "seek: referencing from the sensor", "none"},
    {"SEEK_SENSOR_REFERENCE_SET", INFO, "seek done: the motor re-zeroed at its home", "none"},
    {"SEEK_START_OPEN_NO_MOTION", WARN, "the sensor read OPEN at the start: nothing moved", "arm in the magnet (use DOWN) or the sensor line is open"},
    {"STREAM_DONE_DISARMED_REFERENCE_KEPT", INFO, "the stream ended in order; reference kept", "none"},
    {"STREAM_DRY_DONE", INFO, "the dry stream ended", "none"},
    {"STREAM_AXIS0", INFO, "streaming motor 0", "none"},
    {"STREAM_DRY_AXIS0", INFO, "dry stream, motor 0", "none"},
    {"STREAM_LIVE6", INFO, "six-axis live stream", "none"},
    {"STREAM_LIVE6_DRY", INFO, "six-axis live stream, dry", "none"},
    {"STREAM_LIVE_AXIS0", INFO, "live stream, motor 0", "none"},
    {"STREAM_LIVE_DRY_AXIS0", INFO, "dry live stream, motor 0", "none"},
    {"STREAM_LIVE_DRY_ONE_AXIS", INFO, "dry live stream, one motor", "none"},
    {"STREAM_LIVE_ONE_AXIS", INFO, "live stream, one motor", "none"},
    {"TRACKING_HOST_TARGETS", INFO, "tracking the host's targets", "none"},
    {"TRACKING_POSE_IK", INFO, "tracking the pose (IK on the board)", "none"},
    {"FINITE_MOVE", INFO, "a finite move", "none"},
    {"STATE", WARN, "refused: the board is not in the state that request needs", "stop / disarm first, then retry"},
    {"BAD_OP", WARN, "refused: unknown operation", "check the app / firmware versions match"},
    {"BAD_REQUEST", WARN, "refused: a malformed request", "check the app / firmware versions match"},
    // ── stream / pattern ends and refusals ──
    {"BOOKS", WARN, "refused: the count books are not balanced", "stop, re-reference"},
    {"BURST_*", WARN, "burst test end / refusal", "see the code; re-run the burst test from rest"},
    {"CANARY", WARN, "stream refused: canary check", "check the app / firmware versions match"},
    {"CUE_CLIP", WARN, "the board ended the run: the cue reached its clip (gain too high)", "lower the gain / limit"},
    {"CUE_OUTPUT_INVALID", ERR, "the cue produced an invalid output", "stop; report the log"},
    {"CYCLES", WARN, "pattern refused: cycles out of range", "change the pattern parameters"},
    {"DIV_MAX", WARN, "stream refused: divergence ceiling out of range", "use the board's default divergence"},
    {"LIMIT_OVER_CEILING", WARN, "stream refused: travel limit over the board ceiling", "lower the limit"},
    {"LIMIT_OVER_PIN_COUNTER", WARN, "stream refused: limit over the pin counter range", "lower the limit"},
    {"LIVE_DIVERGENCE", ERR, "the board ended the run: the arms diverged from the target", "check drives / gains; re-reference"},
    {"MAX_S", WARN, "stream refused: duration over the maximum", "shorten the run"},
    {"MISMATCH", ERR, "a count mismatch", "stop; re-reference"},
    {"N_ODD_CENTRED", WARN, "pattern refused: odd N with a centred pattern", "change the pattern parameters"},
    {"N_OVER_LIMIT", WARN, "pattern refused: N over the limit", "change the pattern parameters"},
    {"N_TOO_SMALL", WARN, "pattern refused: N too small", "change the pattern parameters"},
    {"NOT_STREAMING", WARN, "live change refused: no stream running", "start a run first"},
    {"OPEN_FAILED", ERR, "the stream engine could not open", "stop, retry; power-cycle the PCB if it repeats"},
    {"RAMP_WITH_BACK_OR_HOLD", WARN, "pattern refused: a ramp with back or hold", "change the pattern parameters"},
    {"RATE_BACK", WARN, "pattern refused: back rate", "change the pattern parameters"},
    {"STALE", WARN, "stream refused: stale-time out of range", "check the app / firmware versions match"},
    {"TIME_BUDGET", WARN, "the board ended the run: its time budget was used up", "run again (max_s)"},
    {"TOO_LONG", WARN, "refused: too long", "shorten it"},
    {"UNDERRUN", WARN, "the stream ran out of frames", "check the USB link / app load"},
    {"HOST_SILENT", WARN, "the board ended the run: no frames from the host (heartbeat; builds before 41: a build-41 board holds the last pose instead)", "check the game / plugin feed and the USB link"},
    {"STREAM_*", ERR, "the stream ended abnormally (see the code)", "stop; check counts; re-reference / Home all six"},
    {"STREAM_COUNT_MISMATCH", ERR, "the stream's pulse count differs from the pin counter", "stop; Home all six; report the log"},
    {"STREAM_LIMIT_EXCEEDED", ERR, "a lane went past the travel limit", "lower gains / limit; re-reference"},
    {"STREAM_HOME_PAD_RESIDUAL", ERR, "the walk home left a pad count residual", "Home all six"},
    {"STREAM_HOME_TIMEOUT", ERR, "the walk home timed out", "check the drives; Home all six"},
    {"STREAM_ESTOP_REFERENCE_DROPPED", ERR, "E-stop in a stream: the reference dropped", "release the E-stop; Home all six"},
    {"STREAM_HARD_STOP_REFERENCE_DROPPED", ERR, "hard stop in a stream: the reference dropped", "Home all six"},
    {"STREAM_PULSE_LOST_REFERENCE_DROPPED", ERR, "pulse permission lost in a stream: the reference dropped", "check drive enable / field; Home all six"},
    {"STREAM_DRY_ENDED_AWAY", WARN, "the dry run ended away from its start", "re-reference"},
    // ── faults (the reference dropped, motion stopped) ──
    {"COUNT_OR_TARGET_MISMATCH", ERR, "a motor's count or target differs from what the board commanded", "stop; Home all six"},
    {"DRIVE_ALARM", ERR, "a servo drive raised its alarm", "read the drive's alarm code on its panel, clear it, then Home all six"},
    {"DRIVE_POWER_LOST_ALARMS_3F", ERR, "all six drive alarms: the drives' power is off", "switch the drive power on, then Home all six"},
    {"EDGE_LOST", ERR, "the sensor edge was lost on the slow approach", "check the sensor gap / magnet; retry"},
    {"ENGINE_STOP_FAULT", ERR, "the pulse engine did not stop cleanly", "power-cycle the PCB; report the log"},
    {"ESTOP_HELD", ERR, "E-stop: the board holds", "release the E-stop; re-reference"},
    // ── Build 47 (docs/R14_FIRMWARE_BEHAVIOUR.md): the board's E-stop input is the PAUSE button; the real emergency stop is the motor power kill ──
    {"ESTOP_PAUSED", INFO, "Pause (E-stop button): the run is paused, its position kept; it ramps back in by itself after the reset", "release the button (mode wait: Resume)"},
    {"ESTOP_RESUMING", INFO, "Resuming after the pause: the pulse gate is armed again", "none"},
    {"ESTOP_REOPENING", INFO, "Resuming after the pause: the run starts again at the position held", "none"},
    {"ESTOP_REREFERENCE", INFO, "Re-referencing after a pause: the position bound was above the setting; a short homing of all six", "none (do not sit in the seat)"},
    {"ESTOP_REREF_WALK_HOME", INFO, "Re-referencing after a pause: walking home first", "none"},
    {"ESTOP_END_WALK_HOME", INFO, "Stopping after the pause: walking home (a stop was asked while paused)", "none"},
    {"ESTOP_PAUSE_PAD_MISMATCH", ERR, "paused: a pin counter changed while nothing may move", "Home all six; report the log"},
    {"ESTOP_PAUSE_COUNT_MOVED", ERR, "paused: a motor count changed while nothing may move", "Home all six; report the log"},
    {"ESTOP_PAUSE_TORQUE_LOST", ERR, "paused: torque was lost: the arms may have moved (a real loss of position)", "check the drives; Home all six"},
    {"ESTOP_PAUSE_DRIVE_ALARM", ERR, "paused: a drive alarm or Motor power off: a real loss of position", "switch the motor power on / clear the alarm; Home all six (auto-home if set)"},
    {"ESTOP_PAUSE_FIELD_OR_POWER_LOST", ERR, "paused: the field / power was lost: a real loss of position", "check the field supply; Home all six"},
    {"ESTOP_PAUSE_INPUT_FAULT", ERR, "paused: the board's inputs were not fresh", "Home all six; report the log"},
    {"ESTOP_PAUSE_UNEXPECTED_PULSE", ERR, "paused: the pulse gate read open", "check the E-stop wiring; Home all six"},
    {"ESTOP_DURING_REREFERENCE", ERR, "the Pause button was pressed in the re-reference: the reference dropped", "release; Home all six"},
    {"ESTOP_REREF_NOT_POSSIBLE", ERR, "the re-reference after a pause could not start (calibration, guard)", "Home all six"},
    {"ESTOP_REREF", INFO, "the run's walk home for a re-reference", "none"},
    {"ESTOP_RETRY", INFO, "an automatic homing the Pause button aborted starts once more after the reset", "do not sit in the seat"},
    {"ESTOP_PAUSE_BUTTON", INFO, "Pause (E-stop button) pressed: a run pauses and ramps back in after the reset", "release the button"},
    {"REREF_*", ERR, "the re-reference after a pause failed (see the code)", "Home all six"},
    {"REREF_START_OPEN", ERR, "re-reference: an axis started in the magnet and found no edge", "Home all six"},
    // ── Build 47c (docs/R14_FIRMWARE_BEHAVIOUR.md): the fast re-reference after a pause (lower edge from below, re-zero at the edge) ──
    {"ESTOP_FASTREF", INFO, "Re-referencing after a pause (fast): each arm to just below its Hall edge, then the slow approach up across it", "none (do not sit in the seat)"},
    {"FASTREF_*", ERR, "the fast re-reference after a pause lost torque, drive power, the field, a pin count or its bound: the reference dropped", "Home all six"},
    {"FAST_*", INFO, "the fast re-reference was not taken or stopped (see the code): the board does the full re-reference instead", "none"},
    {"ESTOP_PRESSED", INFO, "the Pause button was pressed in the fast re-reference: paused; it starts again after the release", "release the button"},
    {"WAIT_MODE", INFO, "paused, released: waiting for Resume (pause mode wait)", "Resume"},
    {"OPEN_FAILED", WARN, "the resume could not start the run again; still paused", "press and release the Pause button again, or Resume"},
    {"OPEN_TIMEOUT", WARN, "the resume did not start the run in time; still paused", "press and release the Pause button again, or Resume"},
    {"PULSE_LOST", WARN, "the pulse gate closed during the resume; still paused", "check the Pause button wiring; release again"},
    {"NOT_RELEASED", WARN, "Resume refused: the Pause button is still pressed", "release the button"},
    {"NOT_PAUSED", WARN, "Resume refused: no paused run", "none"},
    {"TOKEN", WARN, "refused: not the run in hand", "none"},
    {"FIELD_OR_POWER_LOST", ERR, "the field supply / power is not good (sensors unpowered)", "check the field supply (R14:FIELD=1) and the 24 V; Home all six"},
    {"FINAL_PAD_COUNT_MISMATCH", ERR, "the final pad count differs", "Home all six"},
    {"HARDWARE_*", ERR, "a hardware operation or permission failed", "check the drives / field / wiring; power-cycle the PCB"},
    {"HARDWARE_OPERATION_FAILED", ERR, "a hardware operation failed on the PCB", "power-cycle the PCB; report the log"},
    {"HARDWARE_PERMISSION_LOST", ERR, "a hardware permission (torque / pulse) was lost", "check the drives and E-stop; Home all six"},
    {"HELD_REFERENCE_LOST", ERR, "the hold lost the reference", "Home all six"},
    {"HOST_HEARTBEAT_LOST", ERR, "no COM:KEEP from the app for 250 ms: the board stopped (homing=39 seeks; homing=40 / 41 have no lease in a seek)", "check the USB link and the PC load; Home all six"},
    {"INPUT_OR_OTHER_AXIS_FAULT", ERR, "an input fault or another motor moved", "check the drives; Home all six"},
    {"MOVE_TIMEOUT", ERR, "a move timed out", "check the drives; re-reference"},
    {"OPERATOR_STOP", WARN, "stopped by the operator", "re-reference / Home all six before motion"},
    {"PARK_PAD_RESIDUAL", ERR, "the park left a pad count residual", "Home all six"},
    {"PARK_TIMEOUT", ERR, "the park timed out", "check the drives; Home all six"},
    {"POSITION_MISMATCH", ERR, "a position mismatch", "Home all six"},
    {"PULSE_GATE_TIMEOUT", ERR, "the pulse gate did not open in time (drive enable / torque)", "check the drives are on and enabled; retry"},
    {"PULSE_LOST_HELD", ERR, "pulse permission lost: the board holds", "check drive enable; re-reference"},
    {"REFERENCE_LOST_*", ERR, "the reference was lost (see the code)", "Home all six"},
    {"REFERENCE_LOST_ALARM", ERR, "a drive alarm dropped the reference", "clear the alarm; Home all six"},
    {"REFERENCE_LOST_IO", ERR, "an IO error dropped the reference", "check the IO expander / cabling; Home all six"},
    {"REFERENCE_LOST_POWER", ERR, "a power loss dropped the reference", "restore power; Home all six"},
    {"REFERENCE_LOST_TORQUE_DROPPED", ERR, "a drive dropped torque: the reference is lost", "check the drive; Home all six"},
    {"REFERENCE_SETUP_FAILED", ERR, "the reference could not be set up", "retry; power-cycle the PCB if it repeats"},
    {"REF_AWAY_FROM_HOME", WARN, "COM:REF away from home: that motor's homed bit is cleared", "Home all six"},
    {"REST_PAD_MISMATCH", ERR, "a pad count at rest differs", "Home all six"},
    {"RETURNED_UNVERIFIED_HOME", WARN, "returned to an unverified home", "Home all six"},
    {"STOP_COUNT_IN_DOUBT", ERR, "after the stop the counts are in doubt", "Home all six"},
    {"STOP_DURING_ACTION", ERR, "stopped during an action", "Home all six"},
    {"STOP_OR_EXTERNAL_FAULT", ERR, "COM:STOP or an external fault: stopped at once, the reference dropped", "clear the cause; Home all six"},
    {"STOP_OR_EXTERNAL_HELD", ERR, "COM:STOP or an external fault: the board holds", "clear the cause; re-reference"},
    {"TORQUE_LOST", ERR, "a drive lost torque", "check the drive and its enable; Home all six"},
    {"TORQUE_READBACK_TIMEOUT", ERR, "the drives' torque readback did not come", "check the drives are on; retry"},
    {"TRACK_PAD_MISMATCH", ERR, "tracking: a pad count differs", "Home all six"},
    {"TRACK_TARGET_REJECTED", WARN, "tracking: a target was refused", "check the feed"},
    {"TRACK_WINDOW_EXCEEDED", ERR, "tracking: a target past the window", "lower gains; re-reference"},
    {"UNEXPECTED_PULSE_PERMISSION", ERR, "pulse permission came unexpectedly", "stop; check the drives; report the log"},
    {"UNMASKED_PAD_COUNT", ERR, "a motor outside the mask moved (pad count)", "Home all six"},
    // ── homing (seek) ──
    {"CAL_DIR_MISMATCH", WARN, "seek refused: the direction differs from the stored HOMECAL", "use the stored up direction"},
    {"CAL_GEAR_DIFFERS", WARN, "HOMECAL refused: stored at another gear", "clear it or set it at this gear"},
    {"CAL_GEAR_MISMATCH", WARN, "seek refused: the HOMECAL was stored at another gear", "re-store the calibration at this gear"},
    {"CAL_INVALID", WARN, "HOMECAL refused: invalid values", "check offset / dir / clock"},
    {"FAR_REQUIRED", WARN, "seek refused: travel past the LIMIT needs FAR", "tick FAR (with its confirmation)"},
    {"HOME_RANGE", ERR, "seek: home (edge + offset) out of range; stopped in place", "check the offset; Home again"},
    {"MAX_RANGE", WARN, "HOMECAL MAX refused: out of range", "enter a smaller max"},
    {"MAX_STEPS", ERR, "seek: max steps reached before the sensor; stopped in place", "check the sensor / magnet; raise max steps only if the arm can travel further"},
    {"NO_CALIBRATION", WARN, "seek refused: no HOMECAL set for that motor", "Store to ESP (HOMECAL set) first"},
    {"NO_EDGE", ERR, "seek: no sensor edge within the travel; stopped in place", "check the sensor line and magnet; raise the travel"},
    {"NO_MAX_STEPS", WARN, "seek refused: no max steps stored for that motor", "Store max first"},
    {"NO_RECLOSE", ERR, "seek: the sensor did not close again backing off", "check the sensor (stuck open?)"},
    {"NVS_WRITE", ERR, "HOMECAL SAVE failed to write flash", "retry; report if it repeats"},
    {"OFFSET_RANGE", WARN, "HOMECAL refused: offset out of range", "enter a smaller offset"},
    {"SEEK_*", ERR, "a homing seek fault (see the code): stopped at once, the reference dropped", "clear the cause; Home all six"},
    {"SEEK_DRIVE_ALARM", ERR, "seek: a drive alarm; all stopped", "clear the alarm; Home all six"},
    {"SEEK_EDGE_LOST", ERR, "seek: the edge was lost on the approach", "check the sensor gap; Home again"},
    {"SEEK_END_COUNT_MISMATCH", ERR, "seek: the end count differs", "Home again"},
    {"SEEK_END_PAD_MISMATCH", ERR, "seek: the end pad count differs", "Home again"},
    {"SEEK_ESTOP", ERR, "seek: E-stop; all stopped", "release the E-stop; Home all six"},
    {"SEEK_FAULT", ERR, "seek: stopped by a fault", "see the board reason; Home again"},
    {"SEEK_FIELD_OR_POWER_LOST", ERR, "seek: field / power lost; all stopped", "restore the field supply; Home all six"},
    {"SEEK_FOLLOW_LOST", ERR, "seek: a motor did not follow its target", "check the drive; Home again"},
    {"SEEK_HOLD_MOVED", ERR, "seek: a motor that was done moved", "check the drive / load; Home again"},
    {"SEEK_HOME_RANGE", ERR, "seek: home out of range", "check the offset; Home again"},
    {"SEEK_INPUT_FAULT", ERR, "seek: an input fault", "check the drives / IO; Home again"},
    {"SEEK_MAX_STEPS", ERR, "seek: max steps reached; all stopped", "check the sensor / magnet; Home again"},
    {"SEEK_NO_EDGE", ERR, "seek: no edge within the travel; all stopped", "check the sensor line; Home again"},
    {"SEEK_NO_RECLOSE", ERR, "seek: the sensor did not re-close", "check the sensor; Home again"},
    {"SEEK_OTHER_AXIS_MOVED", ERR, "seek: a motor outside the seek moved", "check the drives; Home all six"},
    {"SEEK_PAD", ERR, "seek: a pad count differs", "Home again"},
    {"SEEK_PERMISSION_LOST", ERR, "seek: torque / pulse permission lost", "check the drives; Home again"},
    {"SEEK_REBASE_FAILED", ERR, "seek: the re-zero at home failed", "Home again"},
    {"SEEK_SETUP_FAILED", ERR, "seek: could not set up", "retry"},
    {"SEEK_START_OPEN", WARN, "seek: the sensor read OPEN at the start", "arm in the magnet (DOWN) or the line is open"},
    {"SEEK_TIMEOUT", ERR, "seek: the timeout ran out; all stopped", "raise timeout_s or the speed; Home again"},
    {"SEEK_TRAVEL_EXCEEDED", ERR, "seek: past the travel bound", "Home again"},
    {"SPEED_RANGE", WARN, "seek refused: speed / approach out of range", "0.1..20 deg/s, approach 0.05..2 and <= speed"},
    {"START_OPEN", WARN, "the sensor read OPEN at the start: no motion", "arm in the magnet (DOWN) or the sensor line is open"},
    {"STORE_BAD", ERR, "the HOMECAL store in flash is bad", "set the calibration again and SAVE"},
    {"TRAVEL_RANGE", WARN, "seek refused: travel out of range", "1..270 deg"},
    // ── APP42, build 42: the homing start guard (R14Homing.h plan_start; refusals move nothing) ──
    {"CLOSED_NO_HINT", WARN, "home refused: sensor CLOSED and no position hint (the arm may be below or above home); nothing moved", "check the arms: confirm \"arms are below home\" (BELOW) or use DOWN"},
    {"CLOSED_HINT_STALE", WARN, "home refused: sensor CLOSED and the saved hint is stale (the axes moved after the save); nothing moved", "check the arms: confirm BELOW or use DOWN"},
    {"CLOSED_HINT_GEAR", WARN, "home refused: sensor CLOSED and the hint was taken at another gear; nothing moved", "check the arms: confirm BELOW or use DOWN"},
    {"HINT_LEFT_MAGNET", WARN, "home refused: the hint was in the magnet, the sensor reads CLOSED now (moved, which way unknown); nothing moved", "check the arm: confirm BELOW or use DOWN"},
    {"HINT_BELOW_BUT_OPEN", ERR, "home refused: the hint says below the edge but the sensor reads OPEN (hint and sensor disagree); nothing moved", "check the arm and that sensor line"},
    {"SEEK_GUARD", WARN, "the homing start guard refused a start (see the reason); nothing moved", "check the arms; BELOW or DOWN as they are"},
    {"SEEK_HINT_BOUND", ERR, "seek: the hint-bounded search ended without the edge (the arm was not where the hint said); stopped", "check the arm; Home again with BELOW or DOWN as it is"},
    {"SEEK_REFIND_LOST", ERR, "seek: no edge within the re-find window above the magnet after the pass down; stopped", "check the sensor / magnet; Home again"},
    {"SEEK_START_CHANGED", ERR, "seek: the sensor changed between the plan and the first tick; nothing moved", "keep the arms still; Home again"},
    {"HINT_BOUND", ERR, "seek result: the hint-bounded search ended without the edge", "check the arm; Home again"},
    {"REFIND_LOST", ERR, "seek result: no edge in the re-find window", "check the sensor / magnet; Home again"},
    {"START_CHANGED", ERR, "seek result: the sensor changed at the start", "Home again"},
    {"BELOW", INFO, "the owner (or the loaded-rig rule) confirmed the arm is below home", "-"},
    {"BELOW_CONFIRMED", INFO, "start plan B: below confirmed: up from a CLOSED sensor (max steps bound)", "-"},
    {"DOWN_FLAG", INFO, "start plan D: DOWN asked: down first", "-"},
    {"MAGNET_DOWN", INFO, "start plan M: in the magnet: down through it, then up", "-"},
    {"HINT_BELOW_UP", INFO, "start plan U: the hint says below: up, bounded by the hint", "-"},
    {"HINT_ABOVE_DOWN", INFO, "start plan A: the hint says above: down first, bounded by the hint", "-"},
    {"TODAY", INFO, "start plan T: as builds 37-41", "-"},
    {"POWER", INFO, "hint class POWER: taken this boot, a drive power event since", "-"},
    {"STALE", INFO, "hint class STALE: the saved hint is older than a move", "-"},
    // ── APP42b, build 42b: the down caps, ABOVE and the torque-drop homing ──
    {"ABOVE_NEEDS_CONFIRM", WARN, "home refused: the hint says the arm is above home by more than the 10 deg the board drives down unconfirmed; nothing moved", "check the arm: confirm \"arms are above home\" (ABOVE), or torque-drop homing on a loaded rig"},
    {"ABOVE", INFO, "the owner confirmed the arm is above home (it may be driven down past the 10 deg cap)", "-"},
    {"SEEK_OPEN_NOT_CLEARED", ERR, "seek: started in the magnet, the sensor did not close within the capped down travel (<= 10 deg); stopped there", "check the arm / sensor; ABOVE if it is far above, or torque-drop homing"},
    {"OPEN_NOT_CLEARED", ERR, "seek result: the magnet not cleared within the down cap", "check the arm / sensor; Home again"},
    {"SEEK_DOWN_CAP", ERR, "seek: the capped downward pass (DOWN without ABOVE) reached its cap without the magnet; stopped", "check the arm: ABOVE if it is above by more, or torque-drop homing"},
    {"DOWN_CAP", ERR, "seek result: the downward pass reached its cap", "check the arm; Home again"},
    {"DROP_NEEDS_ALL_SIX", WARN, "torque-drop homing refused: the R14 has one torque latch for all six (mask 63 only)", "home all six"},
    {"HOMING_DROP_TORQUE_RELEASED", INFO, "torque-drop homing: the run ended on purpose, torque released, the reference and homed dropped", "wait: the board re-energises and homes by itself"},
    {"DROP_RELEASE_WRITE_FAILED", ERR, "torque-drop homing: the torque clear could not be written", "check the PCB IO expander; Home again"},
    {"DROP_TORQUE_NOT_RELEASED", ERR, "torque-drop homing: the torque readback stayed on (500 ms)", "check the drives' torque enable wiring"},
    {"DROP_ESTOP", ERR, "torque-drop homing: E-stop", "release the E-stop; Home all six"},
    {"DROP_FIELD_OR_POWER_LOST", ERR, "torque-drop homing: field / power lost", "restore the supply; Home all six"},
    {"DROP_DRIVE_ALARM", ERR, "torque-drop homing: a drive alarm", "clear the alarm; Home all six"},
    {"DROP_INPUT_FAULT", ERR, "torque-drop homing: an input fault", "check the PCB inputs; Home all six"},
    {"DROP_STOPPED", WARN, "torque-drop homing stopped (COM:STOP); torque stays off", "Home all six again"},
    {"DROP_AXIS_STILL_OPEN", ERR, "torque-drop homing: an axis still reads OPEN after the dwell (did not fall out of its magnet: unloaded or stuck); torque stays off", "check that arm; rig_load unloaded? then home with BELOW / ABOVE"},
    {"DROP_QUEUE_FULL", ERR, "torque-drop homing: the board's request queue was full", "Home all six again"},
    {"DROP_ENERGISE_FAILED", ERR, "torque-drop homing: the re-energise (REF + ARM) did not reach ARMED", "see the event log; Home all six again"},
    {"DROP_ENERGISE_LOST", ERR, "torque-drop homing: ARMED / torque lost while settling", "check the drives; Home all six again"},
    {"DROP_AXIS_OPEN_AFTER_ENERGISE", ERR, "torque-drop homing: an axis read OPEN after re-energising", "check that arm and sensor; Home all six again"},
    {"DROP_SEEK_REFUSED", ERR, "torque-drop homing: the board refused its own seek", "see the event log; Home all six again"},
    {"DROP_BUSY", WARN, "a request was refused while the torque-drop homing runs", "wait for its end"},
    {"DROP_FAIL", ERR, "the torque-drop homing failed (see the reason)", "see the event log"},
    {"DROP", INFO, "torque-drop phase: torque released", "-"},
    {"DWELL", INFO, "torque-drop phase: waiting with the torque off", "-"},
    {"CHECK", INFO, "torque-drop phase: every axis must read CLOSED", "-"},
    {"ENERGISE", INFO, "torque-drop phase: the board's own REF + ARM", "-"},
    {"HOMED", INFO, "torque-drop homing: homed", "-"},
    {"RIG_LOAD_UNSET", WARN, "home refused by the app: rig_load is not set and an axis reads CLOSED (below or above is unknown)", "choose rig_load (unloaded / loaded) or confirm BELOW / ABOVE"},
    {"DROP_NEEDS_LOADED", WARN, "torque-drop homing refused by the app: rig_load is not loaded", "set rig_load loaded (only if the arms fall when torque is off)"},
    {"DROP_NOT_SUPPORTED", WARN, "torque-drop homing refused by the app: the board has no drop=1", "flash build 42b"},
    {"DROP_MS_RANGE", WARN, "torque-drop homing refused by the app: drop_ms outside 1000..10000", "1000..10000 ms"},
    // ── gear ──
    {"GEAR_INVALID", ERR, "the gear is invalid", "set the gear (COM:GEAR 1|2) to the drives' Pn098/Pn102"},
    {"GEAR_MISMATCH", ERR, "the gear stored differs from the one confirmed", "COM:GEAR CONFIRM the drives' gear"},
    {"GEAR_UNCONFIRMED", WARN, "gear 1 is not confirmed this boot", "R14 Board: Confirm the gear"},
    // ── homing required (build 39) ──
    {"NEEDS_HOME", ERR, "homing required: motion is refused until all six are homed (boot / drive power event)", "Home all six"},
    {"BOOT", INFO, "the PCB booted: not homed yet", "Home all six"},
    // ── app / link ──
    {"ARM_REFUSED_*", WARN, "the app refused to start the run before sending anything (see the code)", "fix the named cause, then start again"},
    {"ARM_REFUSED_NEEDS_HOME", ERR, "start refused: homing required", "Home all six"},
    {"ARM_REFUSED_HOME_NOT_READ", WARN, "start refused: COM:HOME? not read yet", "wait a second and retry"},
    {"ARM_REJECTED", ERR, "the board refused the arm", "see the event log for its reason"},
    {"SETUP_REJECTED", ERR, "the board refused a setup line", "see the event log; check the app / firmware versions"},
    {"LIVE_REJECTED", ERR, "the board refused the live stream", "see the event log"},
    {"LIVE6_REFUSED", ERR, "the board refused the six-axis live stream", "see the event log"},
    {"ESTOP_SENT_REFERENCE_DROPPED", ERR, "E-STOP sent: the board dropped the reference", "Home all six"},
    {"NO_REPLY", ERR, "the board did not answer at the open", "check the USB cable / COM port; power the PCB"},
    {"BOARD_BUILD_NOT_EXPECTED", ERR, "the board's build is not the one expected", "flash the expected build or open with that build (expect_build)"},
    {"ARM_REFUSED_NO_TOKEN", WARN, "start refused: this open has no session token (a status / homing open)", "close and open with the session token to stream"},
    {"ARM_REFUSED_FIELD_BUSY", WARN, "start refused: the sensor power switch is in hand", "wait a second and retry"},
    {"COM_ERR", WARN, "the board did not understand a line (COM:ERR)", "check the app / firmware versions match"},
    {"COM_REJECT", WARN, "the board refused a request (COM:REJECT)", "see the line before it"},
    {"PADREF_REFUSED", WARN, "COM:REF refused: a motor outside the mask is off 0", "re-reference all six"},
    {"LINK_CLOSED", INFO, "the R14 link is not open", "r14_open"},
    {"STATUS_STALE", ERR, "no board status for more than 3 s", "check the USB link; the board may have reset"},
    {"FRAMES_DROPPED", WARN, "plugin samples dropped before the link", "lower the game rate / PC load"},
    {"RX_GAP", WARN, "a gap of more than 250 ms in the board's replies during a run", "check the USB link / PC load"},
    // ── issue detection (the panel's warnings) ──
    {"SENSOR_CABLE", ERR, "Sensor cable unplugged? (all six read open)", "check the Hall sensor cable at the PCB"},
    {"SENSOR_LINE_OPEN", ERR, "sensor line open / disconnected? (a homed motor far from home reads OPEN)", "check that motor's sensor wire"},
    {"MAGNET_OR_OPEN_LINE", INFO, "a sensor reads OPEN: in the magnet, or an open line", "home it to tell (START_OPEN = line open)"},
    {"START_OPEN_LINE", WARN, "an upward seek started OPEN: the sensor line may be open", "check that sensor wire (or the arm sits in the magnet)"},
    // APP39b: field off is one condition. The board's FIELD_EFUSE_FLT_N reads field_fault=1 whenever the field is off (t39 R14BoardIo.h:76;
    // the plant model: field_fault = !field), so FIELD_FAULT is raised only with the field on.
    {"FIELD_OFF", WARN, "sensor power (field) is off: the Hall sensors are unpowered (read 0x00); homing is refused", "Sensor power ON (PCB Status)"},
    {"FIELD_FAULT", ERR, "the field supply reports a fault while it is on", "check the field supply and its fuse"},
    {"DRIVE_POWER_OFF", ERR, "Motor power off: every drive alarm is set (0x3f) (the real emergency stop, or the drive supply)", "switch the motor power on; then Home all six (auto-home if set)"},
    {"ESTOP", ERR, "the E-stop chain is open", "release the E-stop"},
    {"BOARD_FAULT", ERR, "the board is in FAULT (see its reason)", "clear the cause; Home all six"},
    {"BOARD_HELD", WARN, "the board holds (see its reason)", "clear the cause; re-reference"},
    {"HOMECAL_NONE", WARN, "no home calibration in the ESP's flash", "store HOMECAL and SAVE"},
    {"HOMECAL_BAD", ERR, "the home calibration store is bad", "store HOMECAL and SAVE"},
    {"HOMECAL_UNSAVED", WARN, "the HOMECAL in RAM differs from flash (unsaved)", "Save to NVS, or Load from NVS"},
    {"VCC5_LOW", WARN, "the 5 V rail is low", "check the PCB supply"},
    {"IO_NOT_FRESH", WARN, "the IO expander / ADC readings are not fresh", "check the PCB; power-cycle if it repeats"},
};

// The entry of a code: exact, else without a trailing _AXIS<n>, else the longest prefix entry ("X_*"). nullptr: none.
inline const Reason* find(const std::string& code) {
    for (const Reason& r : kReasons) if (code == r.code) return &r;
    const size_t k = code.rfind("_AXIS");
    if (k != std::string::npos && k + 6 == code.size() && code[k + 5] >= '0' && code[k + 5] <= '5') {
        const std::string b = code.substr(0, k);
        for (const Reason& r : kReasons) if (b == r.code) return &r;
    }
    const Reason* best = nullptr; size_t bl = 0;
    for (const Reason& r : kReasons) {
        const size_t n = strlen(r.code);
        if (n >= 2 && r.code[n - 1] == '*' && code.compare(0, n - 1, r.code, n - 1) == 0 && n > bl) { best = &r; bl = n; }
    }
    return best;
}
inline const Reason& lookup(const std::string& code) {
    static const Reason unknown = {"UNKNOWN", WARN, "a code the app does not know", "report it (the raw code is shown)"};
    const Reason* r = find(code);
    return r ? *r : unknown;
}

struct Warning { std::string code; int axis = -1; std::string detail; int sev = WARN; const char* meaning = ""; const char* action = ""; };

// APP39b ("pulse enable" and "torque all" were drawn red with the link open and nothing armed): the drives'
// pulse enable and torque are ON only while the board drives the motors. COM:STATUS state= is the board's phase (t39
// R14CommissionModel.h Phase: 0 OFF, 1-3 arming waits, 4 ARMED, 5 MOVING, 6 FAULT, 7 TRACKING, 8 PARKING, 9 HELD, 10 BURST, 11 STREAM,
// 12 SEEK, 13 SEEK6). 1: ON expected (OFF is an error); 0: OFF is the normal state (idle, FAULT, arming); -1: the phase is not known.
// HELD keeps torque (the model faults HELD_REFERENCE_LOST without it); pulse enable in HELD is not known from the firmware: 0.
inline int torque_expected(long long phase) {
    if (phase < 0) return -1;
    return phase == 4 || phase == 5 || phase == 7 || phase == 8 || phase == 9 || phase == 10 || phase == 11 || phase == 12 || phase == 13 ? 1 : 0;
}
inline int pulse_expected(long long phase) {
    if (phase < 0) return -1;
    return phase == 4 || phase == 5 || phase == 7 || phase == 8 || phase == 10 || phase == 11 || phase == 12 || phase == 13 ? 1 : 0;
}

// The counts of the six motors the app knows best now: the newest COM:SEEK6? (while / after a home all), else AXES: pos=.
inline bool counts6(const R14LinkStatus& s, long long out[6]) {
    if (s.seek6.ok && s.seek6.ax_ok && (s.state == "HOMING" || s.last_axes.empty())) { for (int i = 0; i < 6; ++i) out[i] = s.seek6.pos[i]; return true; }
    std::string v;
    if (!s.last_axes.empty() && r14wire::field(s.last_axes, "pos", v) && r14wire::csv6_ll(v, out)) return true;
    return false;
}
// The Hall lines now (bit n 1 = closed = no magnet): the newest seek reply while homing (no R14:STATUS is asked then), else R14:STATUS.
inline int hall_now(const R14LinkStatus& s, bool* field_good) {
    if (field_good) *field_good = s.hall.ok && s.hall.field_good == 1;
    if (s.state == "HOMING") {
        if (s.seek6.ok && s.seek6.running() && s.seek6.hall >= 0) return s.seek6.hall;
        if (s.seek.ok && s.seek.running() && s.seek.hall >= 0) return s.seek.hall;
    }
    return s.hall.ok ? s.hall.hall_nc : -1;
}

// The issue detection (MEASURED on the rig 2026-11-29). now: QPC seconds.
inline std::vector<Warning> warnings(const R14LinkStatus& s, double now) {
    std::vector<Warning> w;
    auto add = [&](const std::string& code, int axis, const std::string& detail) {
        Warning x; x.code = code; x.axis = axis; x.detail = detail; const Reason& r = lookup(code); x.sev = r.sev; x.meaning = r.meaning; x.action = r.action; w.push_back(x);
    };
    if (!s.open) { add("LINK_CLOSED", -1, ""); return w; }
    if (s.state == "FAULT" && !s.why.empty()) add(s.why, -1, "link state FAULT");
    if (s.why == "BOARD_BUILD_NOT_EXPECTED") add("BOARD_BUILD_NOT_EXPECTED", -1, (s.build_why.empty() ? std::string("expected build ") + s.expect_builds : s.build_why) + " (" + s.build_line + ")");
    if (s.status_qpc > 0 && now - s.status_qpc > 3.0) { char b[64]; snprintf(b, sizeof(b), "last status %.1f s ago", now - s.status_qpc); add("STATUS_STALE", -1, b); }
    std::string reason; r14wire::field(s.last_status, "reason", reason);
    if (s.board_state == 6) add("BOARD_FAULT", -1, reason);
    if (s.board_state == 9) add("BOARD_HELD", -1, reason);
    // Build 47: on an estop_pause=1 board the input is the Pause button: shown as such, not as an error.
    if (r14wire::field_num(s.last_status, "raw_estop", 0) == 1) add(s.estop_caps ? "ESTOP_PAUSE_BUTTON" : "ESTOP", -1, "COM:STATUS raw_estop=1");
    bool fg = false;
    const int hall = hall_now(s, &fg);
    if (s.hall.ok) {
        if (s.hall.field_good != 1) add("FIELD_OFF", -1, "field_good_local=0");
        else if (s.hall.field_fault == 1) add("FIELD_FAULT", -1, "field_fault=1 with field_good_local=1");
        if (s.hall.alarms == 0x3f) add("DRIVE_POWER_OFF", -1, "alarms=0x3f");
        else for (int i = 0; i < 6; ++i) if ((s.hall.alarms >> i) & 1) add("DRIVE_ALARM", i, "alarms bit " + std::to_string(i));
        if (s.hall.vcc5_mv > 0 && s.hall.vcc5_mv < 4700) add("VCC5_LOW", -1, std::to_string(s.hall.vcc5_mv) + " mV");
        if (s.hall.fresh == 0 || s.hall.iox == 0 || s.hall.adc == 0) add("IO_NOT_FRESH", -1, "iox/adc/fresh");
    }
    long long c[6] = {}; const bool have_c = counts6(s, c);
    const int homed = s.home_state.ok ? s.home_state.homed : 0;
    const double cpd = s.ppd_milli > 0 ? s.ppd_milli / 1000.0 : 0;
    if (fg && hall == 0) {
        bool all_home = (homed & 63) == 63 && have_c && cpd > 0;
        for (int i = 0; i < 6 && all_home; ++i) if (std::fabs(double(c[i])) / cpd > 2.0) all_home = false;
        if (!all_home) add("SENSOR_CABLE", -1, "hall_nc=0x00 with the field on");
    } else if (fg && hall > 0) {
        for (int i = 0; i < 6; ++i) {
            if ((hall >> i) & 1) continue;   // closed: no magnet
            const bool far_ = have_c && cpd > 0 && std::fabs(double(c[i])) / cpd > 10.0;
            if (((homed >> i) & 1) && far_) { char b[80]; snprintf(b, sizeof(b), "M%d homed, %.1f deg from home, reads OPEN", i, double(c[i]) / cpd); add("SENSOR_LINE_OPEN", i, b); }
            else if (!((homed >> i) & 1)) add("MAGNET_OR_OPEN_LINE", i, "M" + std::to_string(i) + " not homed, reads OPEN");
        }
    }
    // START_OPEN on an upward seek (single or six).
    if (s.seek_end.ok && s.seek_end.res == r14home::R_START_OPEN && s.seek.ok && s.seek.down == 0) add("START_OPEN_LINE", s.seek_end.axis, "M" + std::to_string(s.seek_end.axis) + " line open?");
    if (s.seek6_end.ok && s.seek6.ok && s.seek6.seq == s.seek6_end.seq)
        for (int i = 0; i < 6; ++i) if (((s.seek6_end.open >> i) & 1) && !((s.seek6.down >> i) & 1)) add("START_OPEN_LINE", i, "M" + std::to_string(i) + " line open?");
    if (s.needs_home()) add("NEEDS_HOME", -1, "lost " + s.home_state.lost);
    if (s.homecal.ok) {
        if (s.homecal.stored == r14home::NONE) add("HOMECAL_NONE", -1, "stored=none");
        else if (s.homecal.stored == r14home::BAD) add("HOMECAL_BAD", -1, "stored=bad");
        if (s.homecal.saved_equal == 0) add("HOMECAL_UNSAVED", -1, "saved_equal=0");
    }
    if (s.samples_dropped_ring > 0) add("FRAMES_DROPPED", -1, std::to_string(s.samples_dropped_ring) + " samples");
    if (s.rx_gap_max_ms > 250) { char b[48]; snprintf(b, sizeof(b), "%.0f ms", s.rx_gap_max_ms); add("RX_GAP", -1, b); }
    return w;
}

}  // namespace r14pcb
