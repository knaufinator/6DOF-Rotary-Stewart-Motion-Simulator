#pragma once
/*
 * R14Link: the app's R14 bench output (build 25 board, COM:STREAM LIVE src 1).
 * Modes: motor-0 LIVE (default), six (engine-0 RAW, build 26d), live6 (six-axis LIVE on engine 1,
 * build 28 / 29 / 31: COM:STREAM LIVE ... 63 div_max, STREAM:END6, COM:PADSEL, COM:TILT level; r14_wire6.h).
 * Build 30/31 boards: the drive gear (COM:GEAR?) and the arm travel limit in degrees (COM:LIMIT?) are read
 * before every arm and bound the run; setGear()/setLimit() change them on the board between runs (rig
 * settings, set over the line from the app like all the other settings).
 *
 * Game -> input plugin (Assetto Corsa: plugin_ac_raw) -> InputStreamStage (stream thread, every accepted sample) -> push() ->
 * this link's own thread -> COM:RAW per sample at the data rate -> the board, whose cue stage,
 * pose stage and IK make the motor-0 target and whose LIVE generator plays it at up to 500k pps.
 * The app normalizes (per-axis sign and gain, milli-percent) and never computes a motor target:
 * the ESP is the single cue engine.
 *
 * Nothing here runs on the render thread or waits on it. The control API (render thread) only
 * posts requests (open/arm/stop/estop/close) and reads atomics and a copied status.
 *
 * Safety of the output, in the order it is applied:
 *   - port: one explicit name. Only "COM10" (the bench) or "capture:<file>" (no port is opened;
 *     a simulated board answers) unless allow_any_port (unit tests only, not reachable from the
 *     control API). No enumeration of serial devices.
 *   - every outgoing line passes r14wire::verb_allowed() (motor-0 LIVE run fed by COM:RAW only).
 *   - before an arm the board must answer COM:BUILD? with the expected build and COM:STATUS with
 *     state 0, the expected reference (motor: ref 1, token, mask 1, pos/target/pad 0, exact 1;
 *     dry: ref 0). Anything else: no arm, the reason is in status().
 *   - LIVE bounds checked by r14wire::live_refusal() (never wider than the firmware).
 *   - stale plugin data: after hold_after_ms without a new sample no COM:RAW is sent (KEEP only:
 *     the board's pose stage eases home after its gap); after stop_after_ms the run is ended in
 *     order (COM:STREAM STOP). APP41: against a board with no host lease (COM:BUILD? homing=41
 *     keep_ms=0) there is no COM:KEEP at all and no stop on stale data: the app sends COM:RAW when
 *     it has new game data and nothing when it has none; the board's pose stage holds the last pose
 *     and ramps in again (engagement cross-fade over in_ms) when frames come back. The run ends only
 *     by an explicit stop (r14_stop, STOP, motion off, source switch, close), E-stop, the run's
 *     max_s, or the board's own end (fault, divergence, clip).
 *   - gate (review M2/M3): the run is ended in order as soon as the gate closes (motion off,
 *     the bound entity disabled) or the stop epoch changes (STOP, E-STOP, plugin change).
 *   - backlog (review M5): a pass that finds more than one new sample sends only the newest
 *     (its frame index carries the skip; the board interpolates up to 10); counted.
 *   - never older (review M4): samples go out in plugin seq order only; no fallback value.
 *   - log: every frame sent (bytes) and every line received, with QPC time.
 */
#include "r14_wire.h"
#include "r14_cueax.h"   // APP35: build 35 COM:CUEAX (the ESP's per-axis cue settings)
#include "r14_cuelive.h" // APP36: build 36 COM:CUELIVE / COM:CUEENV / COM:LIVEM? (live tuning while a run streams)
#include <deque>
#include "tune_rig.h"   // tuning wizard: tune::AxisShape / AxisShaper (the app-side per-axis shaping)
#include "thread_perf.h" // APP_PERFORMANCE_PLAN stage 1: the link and heartbeat threads' wake counters
#include <atomic>
#include <functional>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <vector>

struct R14Sample {
    uint64_t seq = 0;
    bool     has_src = false;
    bool     resync = false;
    uint64_t src_us = 0;
    float    pct[6] = {};
    double   t_host_s = 0;
    uint16_t game = 0;     // build 43: the game id of the plugin that produced the sample (its tag; 0 none)
};
// Build 43 (docs/GAME_PROFILES.md): the profile an arm binds the run to. Made by the app from the active plugin's game profile
// (game_profile.h): its setup lines (preset, COM:CUE, COM:TUNE, COM:TILT, COM:CUEAX, COM:CUEWASH), its game id and digest.
struct R14ProfileArm {
    bool set = false;
    uint16_t game = 0;
    std::string key, name;
    uint32_t digest = 0;
    std::vector<std::string> lines;
    std::string canon;           // the canonical text the digest is of (shown on a mismatch)
    std::string refusal;         // non-empty: the profile cannot be sent (game_profile.h refusal), the arm is refused
    uint64_t rev = 0;            // the profile store's revision of this game
    int hz = 100;                // its COM:CUE frame rate (the link sends COM:RAW every 10 ms: 100 Hz only)
    // Build 44 (docs/FIXED_TICK_CUE.md): per frame (0) or fixed tick (1, tick_hz 250 / 500). Fixed tick needs a board with
    // COM:BUILD? fixtick=1; the link then sends COM:RAWT for every new sample at the plugin's own rate, at most send_cap a second.
    // mode_line: "COM:CUEMODE FRAME" or "COM:CUEMODE TICK <hz>", sent with the setup to a fixtick=1 board only.
    int cue_mode = 0, tick_hz = 500, send_cap = 500;
    std::string mode_line;
    bool playout = false;        // build 46: fixed tick with the play-out of every sample (COM:CUEMODE PLAY; a board with playout=1 only)
};

class R14Port {
public:
    virtual ~R14Port() {}
    virtual bool write(const uint8_t* p, size_t n) = 0;
    virtual int  read(uint8_t* p, size_t n) = 0;     // bytes read now (0 none, -1 error); never blocks long
    virtual void close() = 0;
    virtual bool simulated() const { return false; }
    // APP_PERFORMANCE_PLAN stage 1 (the defaults keep a port exactly as before: the link polls it every 1 ms under its own lock).
    //   concurrent(): write() may be called by the link thread and the heartbeat thread at the same time, beside read() on the
    //     link thread. Each write() call is one whole frame; the port keeps the calls whole and in order (never interleaves the
    //     bytes of two frames) with a lock of its own that it holds only to hand the frame over, never while it waits for the
    //     device. The link then takes no lock of its own around port calls, so a KEEP is never queued behind another frame's wait.
    //   rxEvent(): a Win32 event (HANDLE) that is set when read() may return bytes; nullptr: none (the link polls every 1 ms).
    //   pollHintS(): the port must be read at least this often to work (0: never, it signals rxEvent itself).
    virtual bool concurrent() const { return false; }
    virtual void* rxEvent() { return nullptr; }
    virtual double pollHintS() const { return 0.001; }
};
// Win32: "\\.\<name>", DTR on, RTS off, no device enumeration. nullptr and err on failure.
// APP_PERFORMANCE_PLAN stage 1: overlapped I/O (event-driven reads, writes never queued behind a read or a lock held by another
// frame's wait). The environment variable STEWART_R14_LEGACY_PORT=1 at the open selects the port and link loop exactly as before
// stage 1 (synchronous handle, the link thread polling every 1 ms, one lock around every port call): the fallback if the real
// board shows a difference.
R14Port* r14_open_com(const std::string& name, std::string& err);
// APP48 (engine M2, "board found by USB identity, not COM10"; the rig PC will be replaced, so nothing may depend on a
// COM number). r14_usb_list: the serial-port functions of the USB devices present (SetupAPI + the configuration manager, read-only:
// no port is opened, nothing is written), each with its parent USB device's VID, PID and serial number (an ESP32-S3's USB-Serial-JTAG:
// VID 303A, PID 1001, the MAC as the serial number). R14LinkConfig::port "usb:<VID>:<PID>:<serial>" opens the ONE port whose identity
// is exactly that (none, or more than one: refused, nothing opened); every other serial device is never opened.
struct R14UsbPort { std::string vid, pid, serial, com, instance; };
std::vector<R14UsbPort> r14_usb_list();
bool r14_usb_spec(const std::string& port, std::string& vid, std::string& pid, std::string& serial);   // parse "usb:VID:PID:serial"
// APP48, TEST ONLY (the spare board on a Linux test host, docs/ENGINE_ARCHITECTURE.md "spare transport"): "tcp:<host>:<port>" connects OUT
// to a serial relay that the tester started on a Linux test host (this PC accepts no connection). Refused unless R14LinkConfig::allow_tcp.
// The relay first sends one line "R14RELAY vid=.. pid=.. serial=..": the USB identity of the port it relays; the open is refused
// unless serial equals expect_serial (the approved spare). identity: that line's identity, for the status.
R14Port* r14_open_tcp(const std::string& host, int port, const std::string& expect_serial, std::string* identity, std::string& err);
bool r14_legacy_port();                                 // STEWART_R14_LEGACY_PORT=1 (read at each open)
void r14_test_sim_poll_hint(bool on);                   // unit tests / harness: the simulated board asks to be read every 1 ms
                                                        // while a seek runs (default on); off: as a board that pushes its lines
// No port: a simulated board answers (build, status, accepts, the state-4 wait). SIMULATION.
R14Port* r14_open_sim(bool dry, uint32_t token, int build, bool six = false, bool live6 = false, const std::string& homing = "");
// APP35 (unit tests): the simulated build-35 board's NVS, kept for the process like flash over a reboot (a new simulated
// board loads it at its "boot"). clear: empty store; fail_at: the n-th store write from now fails (a save cut short), -1 none.
void r14_sim_nvs_clear();                              // APP48: and the stored build 46 / 47 settings (auto-home, silence, pause)
void r14_sim_port_fail(bool on);                       // APP48 (tests): the simulated port fails as an unplugged USB port does
std::string r14_sim_nvs_text();                        // APP48: the simulated board's flash (NVS + stored settings) as text
bool r14_sim_nvs_load_text(const std::string& text);   // APP48: ... loaded back (before the board boots)
void r14_sim_nvs_fail_at(int write_no);
void r14_sim_cueax_ignore_axis(int axis);   // unit tests: the simulated board accepts but does not apply this axis (-1 none)
// APP36 (unit tests): the simulated build-36 board refuses every COM:CUELIVE with this WHY (nullptr / empty: its own rules).
void r14_sim_cuelive_force_refusal(const char* why);
// APP37 (unit tests and captures): the simulated build-37 board's arms and Hall sensors (SIMULATION; process-wide like the NVS,
// read by every simulated board). Angles in degrees in one physical frame per arm: start_deg is where the arm stands at the
// board's boot (the bench tool's hand-set home is count 0 there); the magnet zone is center_deg +- width_deg / 2 (the sensor
// reads open inside it); hyst_deg widens the zone while open (the NJK-5002D's hysteresis); jitter_counts moves each new
// closed -> open edge by a pseudo-random -j..+j counts. fault: 0 none, 1 stuck open, 2 stuck closed, 3 no magnet.
struct R14SimHall {
    double start_deg = 0, center_deg = 80, width_deg = 10, hyst_deg = 0;
    int jitter_counts = 0, fault = 0;
};
enum { R14_SIM_HALL_OK = 0, R14_SIM_HALL_STUCK_OPEN = 1, R14_SIM_HALL_STUCK_CLOSED = 2, R14_SIM_HALL_NO_MAGNET = 3 };
void r14_sim_hall_set(int axis, const R14SimHall& h);   // a fault change applies at once; start_deg at the next boot
void r14_sim_hall_reset();                              // every arm to the default (start 0, magnet 75..85 deg, no fault)
void r14_sim_field(bool on);                            // R14:FIELD: off reads hall_nc 0x00, refuses an arm, faults a seek FIELD_LOST
void r14_sim_keep_ignore(bool on);                      // the board takes no COM:KEEP (a lost heartbeat: HOST_HEARTBEAT_LOST)
void r14_sim_home_walk_ms(int ms);                    // build 46: the simulated LIVE6 walk home's duration (default 300 ms; -1 back)
void r14_sim_alarm(int mask);                           // drive alarms (R14:STATUS alarms=; a seek on that axis faults DRIVE_ALARM)
void r14_sim_estop(bool on);                            // APP39: the E-stop chain open (a seek faults SEEK_ESTOP)
void r14_sim_mute(bool on);                             // APP40: the simulated board says nothing (a lost link); it still runs
void r14_sim_refuse_live();                             // tests: the next COM:STREAM LIVE (dry or not) is refused by the board
bool r14_sim_run_end(const char* end);                 // tests: the LIVE6 run in hand (or the next) ends by the board: "CUE_CLIP" | "LIVE_DIVERGENCE"
// APP42 (unit tests, SIMULATION of build 42): move one arm of the simulated board by deg (+ = up) between runs, the count moving
// with it and the reference kept (an unloaded arm left above / below home by a game, or a hand). Taken at the board's next pass in
// phase OFF only (else dropped). Process-wide like the NVS.
void r14_sim_move(int axis, double deg);
// APP42b (unit tests, SIMULATION of build 42b): the simulated board 42 says drop=1 (default) or not (a hint=1-only build 42 board);
// the plant: 0 unloaded (arms stay where they are with the torque off), 1 loaded (an arm falls to the bottom, 0 deg, whenever the
// torque is off), 2 the drive ignores the release (readback off, no fall), 3 the release fails (the readback stays on). Torque on a
// drop=1 board is one latch for all six: set by an arm, held between runs, cleared by the drop, the E-stop or a power event.
// r14_sim_driven_down: the largest downward travel any seek DROVE per axis (counts from its start; a fall is not driven).
void r14_sim_drop_caps(bool on);
void r14_sim_plant(int mode);
void r14_sim_driven_down(long long out[6], bool reset);
// APP39 (unit tests): the link thread stalls this long (ms) on every COM:SEEK? / COM:SEEK6? reply it takes, while it holds the
// status lock (a slow poll, a UI that holds the status): the homing heartbeat (its own thread) must keep going. 0: none.
void r14_test_link_stall_ms(int ms);
// APP39 (unit tests): the homing heartbeat thread is held this long (ms) once, before its next COM:KEEP (a stalled machine): its own
// gap monitor must then send COM:STOP instead (gap > kKeepStallStopMs) and the homing action ends failed HEARTBEAT_STALL. 0: none.
// APP40: also taken while the heartbeat is off (a homing=40 seek: the thread is held, nothing depends on it).
void r14_test_keep_stall_ms(int ms);
// APP41 (unit tests): the simulated homing=41 board's pose stage, one row per 1 ms step while a LIVE stream runs (SIMULATION of the
// build-41 rules: RAW silence past gap_ms holds the last pose, eng 5 HOLD; three good frames in a row rejoin with the engagement
// cross-fade counts = b*B + g*P over in_ms, r14::Ease: speed <= 2/T, acceleration <= 4/T^2 on the blend). P is the frame's
// value / 10 (counts; the sim's IK is the identity). Cleared at every stream start; at most 600 s kept.
struct R14SimPoseRow { double t = 0; int eng = 0; double g = 0, b = 0; double c[6] = {}; };   // c: the commanded counts (unrounded)
struct R14SimPoseStats { uint32_t gaps = 0, rejoins = 0; int eng = 0; int in_ms = 0, gap_ms = 0; };
void r14_sim_pose_trace(std::vector<R14SimPoseRow>& out, R14SimPoseStats* stats = nullptr);
// Build 43 (unit tests, SIMULATION of t43 R14Commission.cpp COM:PROFILE / COM:CUEWASH / the tagged COM:RAW): every COM:RAW the
// simulated profile board took or dropped in a LIVE run: its frame index, its tag, the game bound then (0 none), cued or not.
struct R14SimCued { uint32_t n = 0, tag = 0, bound = 0; bool cued = false; };
void r14_sim_cued(std::vector<R14SimCued>& out);
void r14_sim_cued_clear();
// The engine's motion test (tests, SIMULATION): the simulated board's motion chain (tune::LiveChain) as of its newest COM:RAW frame:
// the pose given to the IK (device order x y z mm, roll pitch yaw rad), the six lanes' positions (counts from home), the lanes'
// travel window (counts) and the frame count of the run. false: no chain runs (no LIVE6 run on a build 36 / 37 simulated board).
struct R14SimProbe { uint64_t frames = 0; float pose[6] = {}; long long counts[6] = {}; long long window = 0; long long t_us = 0; };   // t_us: the chain's clock
bool r14_sim_chain_probe(R14SimProbe& out);
// A lying board: the simulated profile board holds canon field `field` (R14Profile.h order) one higher than it was sent
// (-1: none). Its own digest then differs and the handshake must refuse (PROFILE_MISMATCH).
void r14_sim_profile_corrupt(int field);
// Build 45 (tests): the max_s of the newest COM:STREAM LIVE a simulated board took (-1 none), and its MAX_S refusals so far.
long r14_sim_last_max_s();
unsigned long long r14_sim_max_s_refusals();

struct R14LinkConfig {
    std::string port;                 // "COM10" or "capture:<log path>"
    uint32_t token = 0;               // the bench session's reference token (COM:REF token 1 by the bench tool)
    // APP39b: token 0 with token_auto: a status / homing open (the PCB Status panel's Open): the link takes the token the board holds
    // (its first COM:STATUS token=, else kAutoToken). Such an open never arms a stream (ARM_REFUSED_NO_TOKEN): homing makes its own
    // reference with that token. Without token_auto a token of 0 is refused as before.
    bool token_auto = false;
    static constexpr uint32_t kAutoToken = 11;
    bool dry = false;                 // COM:STREAM LIVE DRY (the spare board only)
    r14wire::LiveBounds live;
    std::vector<std::string> setup;   // MCA:preset:/COM:CUE/COM:TUNE lines, sent disarmed before the arm
    float sign[6] = {1, 1, 1, 1, 1, 1};
    float gain[6] = {1, 1, 1, 1, 1, 1};
    int hold_after_ms = 100;          // no new sample this long: no COM:RAW (KEEP only)
    int stop_after_ms = 1500;         // no new sample this long: COM:STREAM STOP (APP41: not against a no-lease board: it holds)
    // The board builds the link arms on (COM:BUILD? rev 11, commit not dirty): build 25 (366efb8)
    // and build 26 (f5377b8, the USB frame-loss fix). r14_open "expect_build": one number or a list.
    // APP39b: and build 37, the board's firmware now (COM:BUILD? build=37 homing=39), so an open
    // without expect_build reads the current board instead of stopping at BOARD_BUILD_NOT_EXPECTED.
    std::vector<int> expect_build = {25, 26, 37};
    // The live6 option's default (r14_open without expect_build): the builds with LIVE6 (28 on) and 26 (refused at the arm), and 37.
    static std::vector<int> live6DefaultBuilds() { return {26, 28, 29, 30, 31, 32, 37}; }
    int sim_build = 0;                // the simulated board's build; 0: the first of expect_build
    bool sim_profile = false;         // build 43: the simulated board answers COM:BUILD? profile=1 and runs the profile rule
    bool sim_run_cap0 = false;        // build 45: the simulated board answers COM:BUILD? run_cap=0 (no LIVE run time limit, takes max_s 0);
                                      // without it the simulated board refuses max_s outside 1..240 as builds 25..43 do
    bool sim_fixtick = false;         // build 44: and fixtick=1 (COM:CUEMODE, COM:RAWT, COM:TICK?); with sim_profile only
    bool sim_b46 = false;             // build 46: and silence=1 autohome=1 playout=1 (COM:HOMEAFTER / COM:SILENCE?, COM:AUTOHOME,
                                      // COM:CUEMODE PLAY); the simulated board walks home on silence (home_after_ms, default 3000)
    bool sim_b47 = false;             // build 47: and estop_pause=1 (with sim_b46): the E-stop input pauses a game run (COM:ESTOP?, MODE /
                                      // UNC / NPAUSE / RESUME); the simulated board resumes 1.55 s after the reset (debounce + settle + re-arm)
    bool sim_b47c = false;            // build 47c: and estop_fastref=1 (with sim_b47): the fast re-reference after a pause (COM:ESTOP FAST /
                                      // FASTCFG / FAST?); the simulated board takes MOVE 0.8 s, CHECK 0.05 s, APPROACH 2.0 s (t47c plant figures)
    std::string sim_homing;           // APP39: the simulated board's COM:BUILD? homing= token ("" none, "37b", "39": COM:SEEK6; APP40 "40": no seek lease; APP41 "41": no lease anywhere; APP42 "42": the start guard, hint=1)
    std::string log_path;             // every frame sent and line received, QPC time
    bool allow_any_port = false;      // unit tests only
    bool allow_tcp = false;           // APP48: "tcp:<host>:<port>" (the spare-board relay), set only by the engine's explicit test option
    std::string tcp_expect_serial;    // APP48: the approved identity the relay must report (else nothing is opened)
    // Six-axis engine-0 RAW mode (explicit option "six", build 26d). The board
    // must be referenced on all six axes by the bench tool (COM:REF token 63). No COM:STREAM verb:
    // COM:ARM -> state 4 (ARMED_AXIS_MASK) -> COM:RAW per sample (the pose path of COM:RAW on engine 0,
    // all six arms, at most the COM:TUNE rate) -> COM:PARK (the firmware eases every arm home and
    // disarms with the reference kept). The setup must hold exactly one MCA:preset:, COM:CUE,
    // COM:TUNE and COM:TILT, within six_bounds (r14wire::six_setup_refusal). Never with dry.
    bool six = false;
    r14wire::SixBounds six_bounds;
    std::string expect_commit;        // non-empty: COM:BUILD? commit must start with this (26 = 26/26b/26c/26d)
    // Six-axis LIVE (explicit option "live6", build 28 / 29): the board is
    // referenced on all six axes by the bench tool (COM:REF token 63) and pin-counts axis 0 plus the
    // COM:PADSEL set. COM:ARM -> state 4 -> COM:STREAM LIVE ... 1 limit vmax w20 acc w100 stale max_s 63 div_max
    // (engine 1, LiveGen6, up to vmax pps per lane) -> COM:RAW per sample -> COM:STREAM STOP -> STREAM:END +
    // STREAM:END6 judged (booked == pin on every counted lane) -> the board walks all six home and disarms
    // with the reference kept. The setup holds exactly one MCA:preset:, COM:CUE and COM:TUNE (no COM:TILT:
    // the link makes that line from tilt_level). Not with six. expect_build defaults to {26, 28, 29} in this
    // mode; the arm needs a build that has LIVE6 (28, 29). The live bounds per lane: r14wire::live6_refusal.
    bool live6 = false;
    // The divergence ceiling of the run. Build 32: r14wire::kFromBoard (-1, default) takes the board's own default at
    // its gear from COM:GEAR? div_default (2000 at gear 2, 4000 at gear 1), 2000 on a board before build 30; a number
    // is sent as given (within the board's div_max). 0 is dry only. live.limit = kFromBoard likewise takes the
    // board's travel limit at its gear (COM:GEAR? live_max, live6 on build 30+ only).
    int32_t div_max = -1;
    int padsel = 0;                   // 0: the COM:PADSEL set in force; 1 or 3: sent before the arm (disarmed, at rest)
    bool padsel_alternate = false;    // padsel 1 <-> 3 after every run (LIVE6_DESIGN 3.4: every lane counted in a pair)
    int32_t window_cap = 10500;       // the run's pose window (win, else COM:TUNE's) at most this (and the build's ceiling)
    int32_t live_win = 0;             // build 29: the run's own pose window (COM:STREAM LIVE ... 63 div 0 win); 0: COM:TUNE's
    r14wire::TiltProfile tilt;        // the full tilt profile (TILT_MIX.md recommended)
    int tilt_level = 0;               // 0 off (default) .. tilt.levels; set between runs with setTiltLevel()
    // Build 30/31: the drive gear the operator expects the board at (0: any; 1 or 2: an arm is refused
    // unless COM:GEAR? says this gear). The board itself refuses an unconfirmed gear 1 (GEAR:REFUSED).
    int expect_gear = 0;
    // Build 31css: the coherent speed scale of the board's six-axis LIVE run (COM:LIVE6CFG css n:
    // all six arms share one speed scale). -1 (default): nothing sent, the board's own setting (its boot default
    // is 0, build 31 per-lane shaping); 0 off; 1 on. Sent before every arm; a board without the verb answers
    // COM:ERR and the arm ends SETUP_REJECTED. live6 only; set between runs with setCss().
    int css = -1;
    // 48-gov: the pose governor's setting for EVERY arm of this open (the session recipe's "gov"); a one-shot setGovernor() wins.
    bool gov_each_arm = false; r14wire::GovSetting gov;
    // Layered motion prototype: the session recipe's "shape" for EVERY arm of this open (PC-side; a one-shot setAxisShaping wins).
    bool shape_each_arm = false; tune::AxisShape shape;
    // Build 33: the board's LIVE ceilings (r14wire::LiveCfg, COM:LIVECFG). All 0 (default): nothing sent, the bounds as
    // before (3800 / 3800 / 3800). Set: COM:LIVECFG before every arm (a board older than 33 refuses the arm), and the
    // run's w20 / acc / w100 may go up to these values. Both modes (motor 0 and live6).
    r14wire::LiveCfg livecfg;
    // APP35, build 35: the board's per-axis cue settings (COM:CUEAX; r14_cueax.h CueAxPlan). mode none (default): nothing is
    // written; a build-35 arm asks COM:CUEAX? only so the log and the status carry what the board holds. set: every arm's setup
    // sends RESET + the axes of want and reads back (save: COM:CUEAX SAVE at the first arm of the open). verify: nothing is
    // written, the board must already hold want in force and in its store. A readback that differs ends the arm before COM:ARM
    // (CUEAX_MISMATCH): nothing streams. Not none: a board that is not build 35 refuses the arm. live6 only.
    r14wire::CueAxPlan cueax;
    // APP35: the board feed is raw; the ESP is the one cue engine. The
    // tuning wizard's app-side shaping of COM:RAW (setAxisShaping) is refused unless this is set. Unit tests only.
    bool allow_app_shaping = false;
    // APP36, build 36: the envelope of live changes the board must hold (COM:CUEENV?; r14_cuelive.h CueEnvPlan). none (default):
    // a build-36 arm asks COM:CUEENV? only (logged). verify: the board must hold want in force and saved, else the arm ends
    // CUEENV_MISMATCH before COM:ARM (nothing streams). Not none: a board that is not build 36 refuses the arm. live6 only.
    r14wire::CueEnvPlan cueenv;
    // APP36, build 36: COM:LIVEM? (the board's live metrics window) this many times a second while a run streams; 0 (default)
    // none (the polls of build 35 exactly). 1..10. The lag is converted to degrees with the board's own COM:GEAR? ppd.
    int metrics_hz = 0;
    std::function<R14Port*()> port_factory;   // unit tests only (with allow_any_port): a fake board
    // Build 43: the profile of the next arm at the open (setProfile changes it at any time; see there).
    R14ProfileArm profile;
};

struct R14LinkStatus {
    std::string state, why, port, last_end, last_live, last_status, build_line;
    bool open = false, simulated = false, dry = false, gate = false, mismatch = false;
    uint32_t token = 0, arm_id = 0;
    uint64_t samples_in = 0, samples_dropped_ring = 0, decimated = 0, dup = 0, rebases = 0, bad_values = 0;
    uint64_t tx_frames = 0, tx_bytes = 0, tx_raw = 0, tx_keep = 0, tx_query = 0, tx_refused = 0;
    uint64_t rx_lines = 0, rx_bad = 0, accepts = 0, rejects = 0, raw_rejects = 0, errs = 0, queue_full = 0;
    uint64_t holds = 0, runs = 0;
    long long booked = 0, pin = 0, diff = 0, live_feeds = 0, live_n500 = 0, live_pose_puts = 0, pos = 0, pad = 0;
    double last_sample_age_ms = -1, run_s = 0, rx_gap_max_ms = 0, tx_gap_max_ms = 0;
    uint32_t last_n = 0;
    bool six = false;                 // six-axis engine-0 RAW mode
    long long board_state = -1;       // state= of the newest COM:STATUS
    std::string last_axes, last_tilt; // newest AXES: / TILT: lines
    // Six-axis LIVE.
    bool live6 = false, tilt_on_board = false, end6_exact = false;
    long long board_build = -1, counted = -1, padsel_set = -1, end6_runs = 0, end6_exact_runs = 0;
    long long booked6[6] = {}, pin6[6] = {}, diff6[6] = {};
    bool known6[6] = {};
    int tilt_level = 0, padsel_next = 0;
    std::string tilt_line, last_end6, last_live6, last_live6_axes, last_live6_pulses, board_end, end_reason, refused;
    int32_t window_max = 0, limit_max = 0, win_max = 0, live_win = 0;
    // Build 30/31: what the board scales by (COM:GEAR?, COM:LIMIT?), and the last setting sent.
    bool gear_known = false, limit_known = false;
    int gear = 0, gear_confirmed = 0, gear_arm_ok = 0;
    long long ppd_milli = 0, live_max = 0, div_max_board = 0, limit_md = 0, limit_counts = 0, limit_stored = -1;
    int32_t owner_max = 0, div_cap = 0;
    std::string gear_why, last_gear, last_limit, last_setting, gear_refused;
    // Build 31css: the setting for the next arm (-1: not sent), the board's answer (LIVE6CFG: css=, -1 not seen),
    // and what the last run reported (STREAM:END6 css=<on>,...; -1 not reported: a board before 31css).
    int css_next = -1, css_board = -1, css_run = -1;
    std::string last_live6cfg, css_figures;
    // Tuning wizard: the app-side per-axis shaping set for the next arm, and the one the current / last run used.
    std::string shape_next, shape_run;
    // Build 34 pose governor (COM:GOV). gov_next: the setting for the next arm ("" none: a build-34 arm then sends the governor
    // OFF); gov_arm: the COM:GOV line this / the last arm sent ("" none: not a build-34 board); gov_board: the newest GOV: reply
    // (the setting in force on the board and the last run's cuts, smallest fractions and evaluation intervals).
    std::string gov_next, gov_arm, gov_board;
    // Build 32: the divergence ceiling and lane limit the last arm sent (after kFromBoard was resolved; 0: none yet).
    int32_t div_run = 0, limit_run = 0;
    // g31b (REVIEW8 R8-1): every mode. board_ended: the board ended the run itself (CUE_CLIP, HOST_SILENT, TIME_BUDGET,
    // LIVE_DIVERGENCE) and the link ended in order (ENDED, why BOARD_ENDED_<end>); end_rx_s / estop_tx_s: QPC times of
    // this run's STREAM:END and of COM:STOP (r14_estop), the clock of r14.log.
    bool board_ended = false;
    double end_rx_s = 0, estop_tx_s = 0;
    // APP35, build 35 (COM:CUEAX). cueax_board: the newest CUEAX: reply (the truth: what the board holds in force and in its
    // store); cueax_saved: the newest CUEAX:saved= reply; cue_board: the newest CUE: reply (COM:CUE?, the all-axis fields).
    // cueax_plan: r14_open's plan (mode and values); cueax_arm: what this / the last arm judged ("" none). cueax_match: the
    // newest readback judged equal to the values the link expected (plan or the page's write); cueax_why: the difference.
    // cueax_op: the page's last write / read (cueaxWrite / cueaxRead): "" none, "busy", "ok", "failed"; cueax_op_msg: why.
    std::string cueax_board, cueax_saved, cue_board, cueax_plan, cueax_arm, cueax_why, cueax_op, cueax_op_msg, cueax_op_want;
    bool cueax_match = false;
    uint64_t cueax_reads = 0;
    // APP36, build 36 (live tuning). cuelive_board / cuelive_ax_board: the newest COM:CUELIVE? lines (the truth: now / target /
    // arm of every live value); cuelive_answer: the board's newest CUELIVE:ok|refused line. cuelive_op: the newest request
    // ("" none, "busy", "ok", "refused <WHY>", "failed"), cuelive_op_id its id, cuelive_op_msg why. cueenv_*: the envelope
    // (COM:CUEENV?) as cueax_* (cueenv_op: the page's / API's write or read; cueenv_arm: what this / the last arm judged).
    // livem_board: the newest LIVEM: line; metrics_seq: the app's number of the newest parsed sample (ring: metrics()).
    std::string cuelive_board, cuelive_ax_board, cuelive_answer, cuelive_op, cuelive_op_msg;
    std::string cueenv_board, cueenv_saved, cueenv_plan, cueenv_arm, cueenv_why, cueenv_op, cueenv_op_msg, livem_board, tune_log_path;
    bool cueenv_match = false, cuelive_caps = false;
    long long cuelive_op_id = 0;
    uint64_t cuelive_requests = 0, cuelive_merged = 0, cuelive_lines = 0, cuelive_taken = 0, cuelive_refused = 0, cuelive_reads = 0;
    uint64_t livem_n = 0, livem_bad = 0, metrics_seq = 0, cueenv_reads = 0;
    int metrics_hz = 0;
    // APP37, build 37 (homing, the admin Equipment window and the control API). home_caps: the board answered build 37+ and was
    // the build expected at the open. hall: the newest R14:STATUS (hall_nc bit n = motor n, 1 closed = away from the magnet;
    // field_good_local: the sensors are powered); hall_qpc its QPC time. seek: the newest COM:SEEK? reply; seek_end: the newest
    // SEEK:END and seek_end_axis per axis; seek_refused: the newest SEEK:REFUSED line; homecal: the newest COM:HOMECAL? reply;
    // homecal_answer: the newest HOMECAL:op= line. home_op: the newest homing action ("" none, "busy", "ok", "failed",
    // "refused"), home_op_what (seek / reference / homecal ...), home_op_msg (in words), home_op_id, home_step (where a seek is).
    bool home_caps = false, seek_active = false;
    std::string hall_line, seek_board, seek_end_line, seek_refused, homecal_board, homecal_answer;
    std::string home_op, home_op_what, home_op_msg, home_step;
    r14wire::HallStatus hall;
    double hall_qpc = 0;
    r14wire::SeekStatus seek;
    r14wire::SeekEnd seek_end, seek_end_axis[6];
    r14wire::HomeCalReply homecal;
    long long home_op_id = 0;
    uint64_t hall_reads = 0, seeks = 0, seek_keeps = 0, seek_polls = 0;
    // APP39, build 39 (homing=39): the six-at-once seek (COM:SEEK6). homing_tag: COM:BUILD?'s homing= token; home6_caps: home_caps
    // and homing=39. seek6: the newest COM:SEEK6? reply (both lines); seek6_end: the newest SEEK6:END; seek6_refused: the newest
    // SEEK6:REFUSED line (seek6_refused_axis its axis). keep_gap_max_ms: the largest gap between two COM:KEEP of the homing
    // heartbeat thread in the current / last seek; keep_thread_sent: KEEPs it sent in this open.
    std::string homing_tag, seek6_board, seek6_ax_board, seek6_end_line, seek6_refused;
    bool home6_caps = false;
    int seek6_refused_axis = -1;
    r14wire::Seek6Status seek6;
    r14wire::Seek6End seek6_end;
    double keep_gap_max_ms = 0;
    uint64_t keep_thread_sent = 0, seek6_polls = 0, seek6_runs = 0;
    // APP39: the heartbeat's own gap monitor: keep_stall_stops counts the COM:STOPs it sent because its own gap passed
    // kKeepStallStopMs (keep_stall_ms the gap that did it; the homing action then ends failed HEARTBEAT_STALL).
    uint64_t keep_stall_stops = 0;
    double keep_stall_ms = 0;
    // APP40 (homing=40): seek_no_lease: the board's COM:BUILD? says a seek needs no host heartbeat (homing=40 seek_keep_ms=0); then
    // no COM:KEEP goes out once the board has taken the seek and the heartbeat gap monitor never stops (no HEARTBEAT_STALL).
    // seek_keep_ms: COM:BUILD?'s seek_keep_ms= (-1: not given, build 39 = the 250 ms lease). seek_keeps_in_run: COM:KEEPs the heartbeat
    // thread sent after the board took the newest seek (0 expected on homing=40).
    bool seek_no_lease = false;
    int seek_keep_ms = -1;
    uint64_t seek_keeps_in_run = 0;
    // APP41 (homing=41 keep_ms=0): no_lease: the board has no host lease in any phase; then the app sends no COM:KEEP at all (arm,
    // homing, streams, park), never stops a run on stale plugin data (stop_after_ms off) and the heartbeat gap monitor never stops.
    // keep_ms: COM:BUILD?'s keep_ms= (-1 not given).
    bool no_lease = false;
    int keep_ms = -1;
    // APP39 needs-home (homing=39 boards): the newest COM:HOME? (home_state, home_line, its QPC time) read at the open, at 1 Hz between
    // runs and after every homing action / fault; home_refused: the newest HOME:REFUSED line (motion refused NEEDS_HOME by the board).
    r14wire::HomeState home_state;
    std::string home_line, home_refused;
    double home_qpc = 0;
    uint64_t home_reads = 0;
    bool needs_home() const { return home6_caps && home_state.ok && !home_state.homed_all(); }
    // APP42, build 42 (COM:BUILD? homing=42 ... hint=1): the homing start guard. guard42: the board decides every seek start from
    // the sensor, the axis' position hint and BELOW (builds 39-41: false; the app then never sends BELOW nor COM:HINT?). hint: the
    // newest COM:HINT? (read with every homing pre-read, after every homing action / fault and every 5 s between runs). guard_line /
    // guard: the newest SEEK:GUARD or SEEK6:GUARD line (a start the board's guard refused: nothing moved), guard_reason its reason.
    // The confirmation of the newest homing request: below_source "owner" | "loaded-rig rule" | "none", below_mask what was sent
    // (-1 before any homing on a guard board), below_note in words; plan_predicted the app's prediction of the board's plan
    // (letters T D M B U A, '-' outside the mask; "" with plan_refusal when the board will refuse). loaded_rig_on / dwell_ms: the
    // app setting in force (setLoadedRig).
    bool guard42 = false;
    r14wire::HintState hint;
    std::string hint_line;
    double hint_qpc = 0;
    uint64_t hint_reads = 0;
    std::string guard_line, guard_reason;
    r14wire::GuardLine guard;
    std::string below_source = "none", below_note, plan_predicted, plan_refusal;
    int below_mask = -1, below_owner_mask = 0;
    long long below_off_ms = -1;
    // APP42b (COM:BUILD? ... drop=1): ABOVE and the torque-drop homing. drop42: the board takes ABOVE / DROP. rig_load: the app setting
    // (r14wire::RigLoad 0 unset / 1 unloaded / 2 loaded; setRigLoad), rig_dwell_ms the torque-off cross-check. above_mask / drop_ms: what
    // the newest homing request sent. drop: the newest COM:DROP? reply; drop_end: the newest DROP:END; drop_phases: the DROP:PHASE
    // states of the newest drop in order ("DROP,DWELL,..."); drop_busy: the newest DROP:BUSY line.
    bool drop42 = false;
    int rig_load = 0;
    long long rig_dwell_ms = 3000;
    int above_mask = 0, drop_ms = 0;
    r14wire::DropStatus drop;
    r14wire::DropEnd drop_end;
    std::string drop_line, drop_end_line, drop_phases, drop_busy;
    double drop_qpc = 0;
    // APP39 PCB status: the QPC time of the newest COM:STATUS, and the event log (the newest 20 errors / refusals / abnormal ends,
    // oldest first: QPC time, the code for r14_pcb.h's table, the raw line).
    double status_qpc = 0;
    // APP39b: the builds this open expects ("25,26,37"), and whether the token was taken from the board (token_auto).
    std::string expect_builds;
    std::string build_why;            // why the board's COM:BUILD? is not the one expected ("" when it is): expected vs seen
    bool token_auto = false;
    // APP39b: the sensor (field) supply switch (setField): field_op "" none, "busy", "ok", "failed", "refused"; field_op_msg why;
    // field_want the state asked (-1 none, 0 off, 1 on).
    std::string field_op, field_op_msg;
    int field_want = -1;
    struct Event { double t = 0; std::string code, line; };
    std::deque<Event> events;
    uint64_t events_total = 0;
    // Build 43 (docs/GAME_PROFILES.md). profile_caps: COM:BUILD? said profile=1. profile_state: "" (no profile), NOT_VERIFIABLE
    // (a profile, but the board has no profile rule: the arm runs as before build 43), PENDING (the next arm will bind it),
    // BINDING, VERIFIED (the board holds the profile and its digest equals the app's: the run is bound), MISMATCH (refused),
    // SPENT (the run ended: the board cleared the binding; the next arm binds afresh), REFUSED (the arm was refused for it).
    bool profile_caps = false;
    std::string profile_state, profile_key, profile_name, profile_why, profile_line, profile_canon_board, profile_canon_app;
    uint32_t profile_game = 0, profile_run_game = 0;
    std::string profile_digest_app, profile_digest_board;
    uint64_t profile_dropped = 0;     // samples of another game (tag) the link did not send in the current / last run
    uint64_t profile_runs = 0;        // runs bound and verified in this open
    // Build 45 (COM:BUILD? ... run_cap=0): the board has no LIVE run time limit. Then the app sends max_s 0 in
    // COM:STREAM LIVE and never stops a run for its time (no RUN_TIME), whatever max_s / six_max_s the open carried. Against
    // an older board (no run_cap=0) the app behaves as before: it sends max_s (1..240) and stops the run at max_s - 0.5 s.
    bool no_run_cap = false;
    // Build 44 (docs/FIXED_TICK_CUE.md): fixtick_caps: COM:BUILD? said fixtick=1 (beside profile=1). tick_run: the run in hand
    // streams COM:RAWT (a fixed-tick profile). tick_tx: COM:RAWT frames sent in this run; tick_capped: newer samples that replaced
    // one waiting for the send cap; tick_cap: the cap (frames/s); tick_line / tickp_line: the newest COM:TICK? reply (2 lines).
    bool fixtick_caps = false, tick_run = false;
    uint64_t tick_tx = 0, tick_capped = 0;
    uint64_t tick_in = 0, tick_order_err = 0;   // build 44b: samples of the bound game taken in order; seq not increasing (must stay 0)
    int tick_cap = 0;
    std::string tick_line, tickp_line;
    // Build 46 (docs/R14_FIRMWARE_BEHAVIOUR.md): silence=1 autohome=1 playout=1 in COM:BUILD?. The newest COM:SILENCE? reply (walk home on
    // silence: phase NONE / HOLD / WALKING_HOME / WAITING_HOME, walks, home_after_ms, the board's own stop budgets) and
    // COM:AUTOHOME? (two lines) / AUTOHOME:END. stop_wait_*_s: the app's own waits for an ordered stop, derived from the board's
    // budgets (+ kStopMarginS), never below the build-45 values.
    bool silence_caps = false, autohome_caps = false, playout_caps = false;
    std::string silence_line, silence_phase = "NONE", autohome_line, autohomea_line, autohome_end_line;
    long long silence_walks = 0, home_after_ms = -1, board_park_budget_ms = 0, board_home_budget_ms = 0;
    uint64_t silence_phase_changes = 0;
    double stop_wait_park_s = 0, stop_wait_live6_s = 0, stop_wait_m0_s = 0;
    // Build 47 (docs/R14_FIRMWARE_BEHAVIOUR.md; a pause is not an error; a separate motor power kill is the real emergency stop): the
    // board's E-stop input is the PAUSE button (shown as "Pause (E-stop button)"); the real emergency stop is the motor power kill,
    // seen only as all six drives off ("Motor power off"). estop_caps: COM:BUILD? estop_pause=1. estop_state: NONE, HELD / DEBOUNCE /
    // SETTLE / WAIT (paused), REARM / REOPEN (resuming), REREF_WALK / REREF_SEEK (re-referencing), END_WALK (a stop asked in the pause);
    // estop_label: the words the app shows ("" when not paused). The newest COM:ESTOP? lines and the board's settings.
    // APP48: the port failed (reads failing for kPortLostS, or writes failing kPortLostWrites times in a row: a USB unplug, a dropped
    // relay connection): the link sends nothing more, state FAULT why PORT_LOST; the caller closes it and opens again (status only).
    // port_resolved: the COM name a "usb:" port was found at (for the log; nothing depends on it).
    bool port_lost = false;
    std::string port_resolved;
    double last_rx_qpc = 0;           // APP48: the newest line from the board (QPC s)
    bool estop_caps = false;
    std::string estop_state = "NONE", estop_label, estop_line, estop_last_line, estop_mode, estop_last_event;
    long long estop_unc_md = -1, estop_npause = -1, estop_pauses = 0, estop_resumes = 0, estop_rerefs = 0, estop_frames = 0, estop_acc_md = 0;
    uint64_t estop_state_changes = 0, estop_pause_events = 0, estop_resume_events = 0;
    // Build 47c (docs/R14_FIRMWARE_BEHAVIOUR.md): estop_fast_caps: COM:BUILD? estop_fastref=1. estop_way: fast (default) / full; estop_fr_phase: PLAN /
    // MOVE / CHECK / APPROACH / END / STOPPING (the arm furthest behind) while the state is FASTREF, NONE otherwise; the newest
    // COM:ESTOP FAST? line (the last fast re-reference: the error found per arm against its bound, ms, release -> resumed).
    bool estop_fast_caps = false;
    std::string estop_way, estop_fr_phase = "NONE", estop_fast_line, estop_fast_event;
    long long estop_fastrefs = 0, estop_fast_falls = 0, estop_fr_ms = -1, estop_rel_ms = -1;
};

// APP_PERFORMANCE_PLAN stage 1: the link's background threads (running counts; the caller takes two readings for a rate).
struct R14ThreadPerf {
    bool open = false;
    uint64_t link_wakes = 0, keep_wakes = 0;           // loop iterations of the link thread (run) and the heartbeat thread (keepRun)
    long long link_gap_max_us = 0, keep_gap_max_us = 0; // the longest pause between two iterations since the previous take
    bool keep_on = false;                              // the homing heartbeat is on now
    double keep_gap_max_ms = 0;                        // the worst gap between two COM:KEEP of the current / last homing action
    uint64_t keep_sent = 0;
    uint64_t log_queued = 0, log_dropped = 0;          // r14.log lines handed to the log writer, and dropped (queue full)
    uint64_t tx_frames = 0, tx_query = 0, tx_keep = 0, tx_raw = 0, rx_lines = 0;   // what went over the wire (rates unchanged)
    std::string state;
};

class R14Link {
public:
    R14Link();
    ~R14Link();
    R14Link(const R14Link&) = delete;
    R14Link& operator=(const R14Link&) = delete;

    // Opens the port and starts the link thread, which then asks the board for its build and
    // state. False and err: refused (nothing opened).
    bool open(const R14LinkConfig& cfg, std::string& err);
    bool arm(std::string& err);       // Ready -> setup, ARM (motor), COM:STREAM LIVE, then streaming
    void stop();                      // ordered end (COM:STREAM STOP)
    void estop();                     // COM:STOP now (the board drops the reference)
    void close();                     // ends the thread and closes the port (an ordered stop first if streaming)
    R14LinkStatus status() const;
    bool isOpen() const { return m_open.load(); }
    // APP_PERFORMANCE_PLAN stage 1: the thread counters (any thread; take_gaps starts a new max-gap window).
    R14ThreadPerf perf(bool take_gaps);

    // From the stream thread (single producer): one accepted plugin sample. Never blocks.
    void push(const R14Sample& s);
    // From any thread: the gate (motion on and the bound entity enabled) and the stop epoch.
    void setGate(bool open) { if (m_gate.exchange(open) != open) wakeLink(); }   // stage 1: a change wakes the link at once
    // Build 43: the game profile of the next arm (the active plugin's; set false: none). Any thread, any time. While a run is in
    // hand (setup to streaming) a profile that differs from the run's (another game, digest or revision) ends the run in order
    // (as bumpStop): the next arm sends and verifies the new one.
    void setProfile(const R14ProfileArm& p);
    R14ProfileArm profile() const;
    void bumpStop() { m_stop_epoch.fetch_add(1); wakeLink(); }
    // Six-axis LIVE: the operator's tilt step for the next arm (0 off .. tilt.levels). Only between
    // runs (READY, ENDED or FAULT), as the board takes COM:TILT between runs only. False and err: refused.
    bool setTiltLevel(int level, std::string& err);
    // Build 30+: the drive gear on the board (COM:GEAR n, or COM:GEAR CONFIRM n with confirm), between runs
    // only (READY or ENDED); the board takes it only disarmed with every count 0 and answers GEAR:..., then the
    // link reads COM:GEAR? (and COM:LIMIT?) again. False and err: refused here (nothing sent).
    bool setGear(int gear, bool confirm, std::string& err);
    // Build 31+: the arm travel limit in degrees from home (1..60, 3 decimals; COM:LIMIT <deg>), as setGear.
    bool setLimit(double deg, std::string& err);
    // Build 31css: the coherent speed scale for the next arm (-1 leave the board's, 0 off, 1 on), between runs
    // only, as setTiltLevel. False and err: refused (nothing changes).
    bool setCss(int css, std::string& err);
    // The arm travel of the next LIVE6 arms in counts at the board's gear (the engine's run_window_deg): the run's lane limit and
    // pose window, and the window cap raised to it when it is larger. 0: the open's values (the session recipe). Taken at the arm.
    void setRunWindow(int32_t counts) { m_run_win_req.store(counts > 0 ? counts : 0); }
    // Motion presets (the engine's motion_preset_apply): the LIVE lane rules of the next LIVE6 arms (COM:STREAM LIVE vmax / w20 /
    // w100; a COM:GOV with vmax 0 follows the run's vmax). vmax 0: the open's values (the session recipe). Taken at the arm, where
    // the same bounds as the open's are checked again (r14wire::live_refusal with the open's LIVECFG ceilings): a refusal there
    // refuses the arm (ARM_REFUSED_LANE_RATES), nothing is sent.
    void setLaneRates(int32_t vmax, int32_t w20, int32_t w100) {
        std::lock_guard<std::mutex> g(m_lane_lock);
        if (vmax > 0) { m_lane_req.vmax = vmax; m_lane_req.w20 = w20; m_lane_req.w100 = w100; } else m_lane_req = LaneReq();
    }
    // The engine's motion test (docs/AXIS_TEST.md): the NEXT run sends its samples exactly as given, without the session recipe's
    // every-arm shaping (r14_open "shape"). One-shot like setAxisShaping: the run that starts next takes it and clears it.
    void setRawNextRun(bool on = true) { m_raw_next.store(on); }   // false: withdrawn (the arm it was meant for was refused)

    // Tuning wizard (app/src/tune): the app-side per-axis gain and low-pass (tune::AxisShape) for the NEXT arm only, applied
    // to every plugin sample before the sign/gain normalisation, stepped on the frame index as the board's cue stage steps
    // (tune::AxisShaper, the same code the wizard's model replays). Between runs only (READY, ENDED, FAULT or OPENING).
    // It is not a board setting and never a drive Pn: only the COM:RAW values this link sends change. The identity shape
    // (the default) leaves every value exactly as before. False and err: refused (nothing changes).
    // REVIEW R1: ONE-SHOT. The run that takes it (the next arm, six-axis or single-lane LIVE, from any caller) uses it, and
    // the link clears it to identity at that run's start; open() and close() clear it too. The run start logs
    // "EV shape <text>", and "EV shape identity" for the first run after a shaped one, so an r14.log says which applied.
    bool setAxisShaping(const tune::AxisShape& shape, std::string& err);
    // Build 34 pose governor (COM:GOV, R14PoseGovernor.h): the setting for the NEXT six-axis LIVE arm only, like the shaping
    // (one-shot: that run's start clears it; open and close clear it). Every arm on a build-34 board sends a COM:GOV line in its
    // setup, disarmed, before COM:ARM: this setting when one is set, else the governor OFF (the board's boot state), so the board
    // runs the governor only when it was sent through the wizard's engage-gated Send. The board's GOV: reply must carry exactly
    // the setting sent, else the arm ends GOV_NOT_SET. A setting with on=1 refuses the arm on any board but build 34
    // (ARM_REFUSED_GOV_NEEDS_BUILD_34). live6 only; between runs only; null clears. False and err: refused (nothing changes).
    bool setGovernor(const r14wire::GovSetting* gov, std::string& err);
    tune::AxisShape axisShaping() const { std::lock_guard<std::mutex> g(m_shape_lock); return m_shape_next; }
    // APP35, build 35: the ESP cue settings page. Write: COM:CUEAX RESET + the set axes of want (unset axes are not sent and
    // stay -1), COM:CUEAX SAVE when save, then COM:CUE? and COM:CUEAX?; the readback must equal want (and with save the store:
    // stored=ok, saved == want), else cueax_op "failed" with the difference. Read: COM:CUE? and COM:CUEAX? only. Each line
    // waits for its reply (1 s). Between runs only (READY or ENDED), a build-35 board, not six; an arm is refused while one is
    // in hand. It never touches COM:RAW. False and err: refused here (nothing sent); the outcome is in status().cueax_op.
    bool cueaxWrite(const r14wire::CueAxes& want, bool save, std::string& err);
    bool cueaxRead(std::string& err);
    // APP36, build 36: live tuning while a LIVE run streams (STREAMING or HOLDING). Each set field of want becomes one
    // COM:CUELIVE line (r14wire::cuelive_lines; nothing is filled in). At most 5 requests a second; a request that has not
    // started yet is replaced by a newer one (merged, counted, as the board's newest-wins slot). Each line waits for its
    // CUELIVE: reply (0.5 s), then COM:CUELIVE? is read back. Checked first against the board's own envelope readback
    // (COM:CUEENV?): outside it nothing is sent. Every request (taken, refused by the app or by the board) is logged with the
    // board's values before and after: r14.log (EV live ...) and live_tune.jsonl next to it. src: ui, api, mcp, script,
    // policy; note: free text (the reason). id: the request's number. False and err: refused here (nothing sent).
    bool liveTune(const r14wire::LiveTune& want, const std::string& src, const std::string& note, long long* id, std::string& err);
    // The tilt k of one level of the open's tilt profile (r14wire::tilt_k_at), as a live TILT field.
    bool tiltLevelK(int level, int32_t& k_surge, int32_t& k_sway, std::string& err) const;
    // Between runs (READY or ENDED), build 36: the envelope. Write: COM:CUEENV OFF + every field (+ SAVE), then COM:CUEENV?;
    // the readback must equal want (save: stored ok, saved_equal 1). Read: COM:CUEENV? only. As cueaxWrite / cueaxRead.
    bool cueenvWrite(const r14wire::CueEnv& want, bool save, std::string& err);
    bool cueenvRead(std::string& err);
    // Build 36: COM:CUELIVE? once (streaming: the live values now; between runs: the next arm's values).
    bool cueliveRead(std::string& err);
    // The parsed COM:LIVEM? samples newer than since_seq (at most max_n, the newest last; the ring keeps 600).
    std::vector<r14wire::LiveMetrics> metrics(uint64_t since_seq, size_t max_n) const;
    // The newest n entries of the live tune log (each one JSON object, as written to live_tune.jsonl).
    std::vector<std::string> tuneLog(size_t n) const;

    // APP37, build 37: homing (the admin Equipment window and the control API; nothing starts without an explicit call). Each call
    // queues one action for the link thread and returns at once; the outcome is in status() (home_op ok|failed|refused,
    // home_op_msg, and seek / seek_end / homecal / hall). Refused here (false and err, nothing sent) unless the board answered
    // COM:BUILD? with build 37 or later and was the build expected at the open, the link is between runs (READY or ENDED) and
    // no homing action is in hand. Every action is logged to r14.log (EV home ...), every line as TX / RX.
    //   readHall    one R14:STATUS (at most 4 a second): hall_nc and field_good_local. Also while a seek runs (not while streaming).
    //   seek        first R14:STATUS, COM:GEAR?, COM:LIMIT?, COM:HOMECAL?, COM:STATUS: the app refuses (nothing moves) when the field
    //               is off, a drive alarm is up, the board is active, or by the firmware's own make_params at the board's gear,
    //               travel LIMIT and calibration (FAR_REQUIRED, NO_CALIBRATION, CAL_GEAR_MISMATCH, CAL_DIR_MISMATCH, SPEED_RANGE,
    //               TRAVEL_RANGE, ...). Then COM:REF token 1<<axis, COM:ARM token, ARMED (state 4) with COM:KEEP every 50 ms,
    //               COM:SEEK, COM:KEEP every 50 ms and COM:SEEK? every 200 ms (COM:STATUS every 1 s) until SEEK:END (or SEEK? done /
    //               COM:STATUS FAULT / the app's deadline timeout_s + 15 s: COM:STOP), then COM:SEEK? and COM:STATUS. A seek the
    //               board refuses: COM:DISARM (the reference stays; COM:STOP if that is refused too). The link is HOMING meanwhile.
    //   Every seek needs the axis' max steps stored (homecalMax; the board refuses NO_MAX_STEPS). A seek that fails never reverses:
    //   it stops in place and the board faults (the reference dropped); START_OPEN moves nothing. down: the first pass goes down
    //   (an arm left above home), only when asked.
    //   homecal*    one COM:HOMECAL line (its HOMECAL:op= answer, COM:ACCEPT|REJECT kind 30), then COM:HOMECAL? (the readback).
    //   homeStop    COM:STOP at once, from any open state (a seek in hand ends FAULT on the board, the reference dropped; a
    //               stream run in hand: as estop()). The homing action in hand ends "failed".
    bool readHall(std::string& err);
    bool seek(const r14wire::SeekReq& req, std::string& err);
    bool homecalSet(int axis, int32_t offset_counts, int dir, int clock, std::string& err);
    bool homecalOff(int axis, std::string& err);
    bool homecalMax(int axis, int32_t counts, std::string& err);   // COM:HOMECAL <axis> MAX <counts> (0 clears): the axis' seek bound
    bool homecalSave(std::string& err);
    bool homecalLoad(std::string& err);
    bool homecalRead(std::string& err);
    // Build 46: board settings, between runs (queued as the HOMECAL lines are). COM:HOMEAFTER <ms> then COM:SILENCE?;
    // COM:AUTOHOME <line tail> (POWER 0|1, BOOT 0|1, LOAD ..., PARAMS ..., CLEAR, DRY 0|1, SIMPOWER ..) then COM:AUTOHOME?.
    bool homeAfterSet(long ms, std::string& err);
    bool autohomeSet(const std::vector<std::string>& tails, std::string& err);
    bool autohomeRead(std::string& err);
    // Build 47: the pause settings (COM:ESTOP MODE ramp|wait|stop, UNC <md>, NPAUSE <n>; between runs, stored in NVS) then COM:ESTOP?;
    // mode "" / unc_md < 0 / npause < 0: left as they are. estopResume: COM:ESTOP RESUME of the run in hand (mode wait, or a resume that
    // failed); estopRead: COM:ESTOP?.
    bool estopSet(const std::string& mode, long unc_md, long npause, std::string& err);
    bool estopResume(std::string& err);
    bool estopRead(std::string& err);
    // APP48 (build 47b): COM:ESTOP CAL (the next reset re-references all six and solves the gate delay D; ESTOP:CAL reports it), then
    // COM:ESTOP?. Between runs, as estopSet.
    bool estopCal(std::string& err);
    // APP48 (the engine keeps ONE open for its life): FAULT -> READY on request (the board's own state is unchanged; it refuses
    // whatever it cannot do: NEEDS_HOME etc.). Not after a lost port. Then homing and the board settings can be asked again.
    bool faultClear(std::string& err);
    // APP48: a LIVE run the board still holds from an earlier session (COM:STATUS state 11 while this link has no run: the PC side
    // was stopped while it ran): COM:STREAM STOP <token> <the board's arm_id>, the ordered end. Between runs of this link only.
    bool stopBoardRun(std::string& err);
    static constexpr double kPortLostS = 0.5;
    static constexpr int kPortLostWrites = 3;
    // Build 47c: COM:ESTOP FAST fast|full (between runs, stored by the board) then COM:ESTOP FAST?; estopFastRead: COM:ESTOP FAST?.
    bool estopFast(const std::string& way, std::string& err);
    bool estopFastRead(std::string& err);
    // The app's waits for an ordered stop (s): above the board's own budgets (COM:SILENCE? park_budget_ms / home_budget_ms) by
    // kStopMarginS; a board that does not report them: its documented maximum (park 32 s, walk home 27 s) + the margin.
    static constexpr double kStopMarginS = 10.0, kParkBudgetMaxS = 32.0, kHomeBudgetMaxS = 27.0;
    double stopWaitParkS() const;
    double stopWaitHomeS(double floor_s) const;
    bool seekRead(std::string& err);   // COM:SEEK? once between seeks (a seek in hand polls it at 5 Hz itself)
    bool homeStop(std::string& err);
    //   homeFinetune (APP37b, build 37b): "Go to home (slow)": COM:HOMECAL <axis> <offset> <dir> 0 first (its ACCEPT and the
    //   readback must show exactly that offset and dir, else refused before COM:REF: nothing moved), then the seek of req
    //   (mode 1: Reference from sensor; the board ramps from the edge to edge + offset at the approach speed). The offset must lie
    //   within +-5 deg (finetune_offset_ok at the board's gear). req.down for an arm that starts in the magnet (sensor OPEN).
    bool homeFinetune(int axis, int32_t offset_counts, const r14wire::SeekReq& req, std::string& err);
    //   homeAll (APP39, build 39 homing=39): "Home all six" at the same time. The pre-reads of seek (R14:STATUS, COM:GEAR?,
    //   COM:LIMIT?, COM:HOMECAL?, COM:STATUS) and the firmware's own make_params6 (every axis of the mask needs its HOMECAL set and
    //   max steps; FAR when the travel is past the LIMIT): a refusal sends nothing that moves (no COM:REF). Then COM:REF <token>
    //   <mask>, COM:ARM, ARMED, COM:SEEK6 (kind 33), the heartbeat (COM:KEEP every 50 ms on its own thread) and COM:SEEK6? at 5 Hz
    //   until SEEK6:END. Any fault on any axis stops all (the board FAULTs, the reference dropped). Refused (nothing sent) unless
    //   the board's COM:BUILD? said homing=39.
    bool homeAll(const r14wire::Seek6Req& req, std::string& err);
    bool seek6Read(std::string& err);   // APP39: COM:SEEK6? once between runs (homing=39)
    // APP39b: the sensor (field) supply: R14:FIELD=1 / R14:FIELD=0 (READ-FROM-CODE t39 R14Hardware.cpp:125, reply "R14:FIELD request
    // queued; verify R14:STATUS and remote voltage"; StepDirRuntime.cpp:2757: FIELD=0 also aborts any motion), then R14:STATUS until
    // field_good_local says the state asked (3 s). Only between runs (READY, ENDED or FAULT; never streaming or homing), a build-37+
    // board expected at the open, no homing / cue transaction in hand. OFF makes the board drop every homed bit (lost
    // FIELD_OR_POWER_LOST, R14Commission.cpp:1711): the caller confirms that first. Outcome in status() field_op / field_op_msg.
    bool setField(bool on, std::string& err);
    // APP42 (homing=42 boards): the app's loaded-rig rule (an app setting persisted by the App, default off,
    // dwell 3000 ms). On: a homing request without the owner's BELOW gets BELOW for every axis of its mask that reads CLOSED and is
    // not in the down mask, when the board's COM:HOME? (read in the homing pre-reads, before COM:REF / COM:ARM) says the torque
    // enable was off for at least dwell_ms (torque still off: off_ms; else the off span that ended at the last torque-on). The owner's
    // own BELOW (req.below / req6.below_mask) always wins. Never anything against a homing 39 / 40 / 41 board (BELOW is dropped
    // there, as an owner BELOW is: those builds have no start guard). dwell_ms 0 .. 600000.
    // APP42b: the loaded-rig rule is replaced by the required rig_load setting (r14wire::RigLoad: unset / unloaded / loaded; no
    // default) and the torque-off dwell kept as the "arms already fell" cross-check of loaded (r14wire::decide42). The App saves it.
    void setRigLoad(int rig_load, long long dwell_ms);
    int rigLoad() const { return m_rig_load.load(); }
    long long rigDwellMs() const { return m_lr_dwell_ms.load(); }
    // APP42b: explicit_args: the request's below / above / down / drop came from the caller (it wins over rig_load).
    bool homeAll(const r14wire::Seek6Req& req, bool explicit_args, std::string& err);
    bool seek(const r14wire::SeekReq& req, bool explicit_args, std::string& err);

    // APP39: r14.log is fully buffered (64 KB) while the link is open; this writes out what it holds (a test or tool that reads the
    // log of an open link). Not concurrent with close().
    // Stage 1: the log is written by its own low-priority thread; this waits until every line queued so far is in the file.
    void flushLog();
    static double qpcSeconds();
    // APP39 homing heartbeat: COM:KEEP every kKeepPeriodMs (the board's lease is 250 ms: four missed in a row before it faults).
    // A gap of the thread's own past kKeepStallStopMs (a stalled machine) is a clean stop: COM:STOP once, the action ends failed.
    // APP40: against a homing=40 board (no lease in a seek) the heartbeat runs only through the arm (its 250 ms lease stands) and
    // stops when the board takes the seek; the gap monitor never stops (no HEARTBEAT_STALL). Against homing=39: exactly as above.
    // APP41: against a no-lease board (homing=41 keep_ms=0) the heartbeat thread is never switched on (no COM:KEEP at all).
    static constexpr int kKeepPeriodMs = 50, kKeepStallStopMs = 180;
    // APP40: no reply at all from the board for this long while a no-lease seek runs (COM:SEEK? / COM:SEEK6? go out at 5 Hz): the
    // action ends failed LINK_LOST, nothing more is sent; the board finishes the seek by itself.
    static constexpr int kSeekLinkLostMs = 3000;
    // APP39 (unit tests): the status and settings locks held this long by the caller (a UI thread that stalls holding them).
    void testHoldLocks(int ms);

private:
    void beginShapeRun();             // at the start of a run: the next shape becomes this run's (link thread)
    void tickStep(double now);        // build 44: one pass of a fixed-tick run's sending (link thread)
    void tickSend(double now);        // build 44b: one COM:RAWT of m_tick_pend
    void beginGovRun();               // at the start of a run: the one-shot governor setting is spent (link thread)
    enum State { CLOSED, OPENING, READY, SETUP, ARMING, STARTING, STREAMING, HOLDING, STOPPING, ENDED, FAULT, HOMING };   // APP37: HOMING
    void run();
    void pass(double now);
    bool send(const std::string& cmd, double now);
    void onLine(const std::string& line, double now);
    void setState(State s, const char* why);
    void log(const char* fmt, ...);
    static const char* name(State s);

    R14LinkConfig m_cfg;
    std::unique_ptr<R14Port> m_port;
    std::thread m_thread;
    std::atomic<bool> m_open{false}, m_quit{false};
    std::atomic<int> m_req{0};        // 1 arm, 2 stop, 3 estop
    std::atomic<bool> m_gate{false};
    std::atomic<uint32_t> m_stop_epoch{0};
    uint32_t m_epoch_at_arm = 0;
    FILE* m_log = nullptr;

    // SPSC ring of samples: the stream thread writes, the link thread reads.
    enum { RING = 1024 };
    R14Sample m_ring[RING];
    std::atomic<uint64_t> m_head{0}, m_tail{0};
    std::atomic<uint64_t> m_ring_drop{0}, m_samples_in{0};

    // Build 43 (m_set_lock guards m_prof_next): the next arm's profile; the run's (link thread).
    R14ProfileArm m_prof_next, m_prof_run;
    std::atomic<bool> m_fix_caps{false};   // build 44: COM:BUILD? fixtick=1
    bool m_tick_run = false;               // build 44: this run sends COM:RAWT (link thread)
    uint32_t m_tick_n = 0;                 // build 44: COM:RAWT sample index of the run (from 1)
    double m_tick_last_tx = 0, m_tick_prev_t = 0; uint64_t m_tick_prev_src = 0; bool m_tick_have_prev = false;
    bool m_tick_pending = false; R14Sample m_tick_pend;   // (unused since the queue below; kept for the layout of older tests)
    // Build 44b: every new sample of the bound game, in order (iRacing's 360 Hz sub-samples come six at once per 60 Hz row).
    // Sent through a token bucket: cap frames/s on average, bursts up to kTickBurst at once; when more than kTickBurst wait, the
    // OLDEST is dropped (counted tick_capped), so a source above the cap keeps its newest data flowing.
    static constexpr int kTickBurst = 8;
    // APP48: the wait queue holds up to kTickQueue (four iRacing 60 Hz rows of six) before the oldest is dropped: two rows read
    // in one late link wake on a busy PC are no longer cut to kTickBurst; the token bucket still holds the average at the cap.
    static constexpr int kTickQueue = 24;
    std::deque<R14Sample> m_tick_q; double m_tick_tokens = 0, m_tick_tok_t = 0;
    uint64_t m_tick_in = 0;               // samples taken into the queue this run (tick_in)
    bool m_prof_on = false;      // link thread: this run is bound to m_prof_run (the board has the profile rule)
    std::atomic<bool> m_prof_caps{false};
    // Link-thread state.
    State m_state = CLOSED;
    r14wire::Deframer m_rx;
    r14wire::FrameIndex m_index;
    uint32_t m_arm = 0;
    int m_setup_i = 0;
    double m_t_state = 0, m_t_last_sample = 0, m_t_last_tx = 0, m_t_last_keep = 0, m_t_last_query = 0, m_t_run0 = 0;
    double m_t_last_rx = 0;
    bool m_have_build = false, m_have_status = false, m_status_ok = false, m_build_ok = false;
    bool m_wait_reply = false, m_got_end = false;
    double m_t_end = 0;                  // g31b: when this run's STREAM:END came (a COM:STATUS newer than it judges the end)
    long long m_end_phase = -1;          // g31b: its phase= (6 FAULT / 9 HELD: the board ended the run by a fault)
    std::string m_wait_prefix;
    long long m_board_state = -1, m_board_exact = -1;
    std::string m_board_reason;
    double m_t_board_state = 0;
    bool m_axes_asked = false;
    std::string m_stop_why;
    uint64_t m_consec_raw_reject = 0;
    uint64_t m_last_seq = 0;
    // Six-axis LIVE (link thread).
    std::vector<std::string> m_lines6;   // the setup of this arm: [COM:PADSEL n] + setup + [COM:TILT]
    std::atomic<int> m_tilt_level{0};
    std::atomic<int> m_css{-1};          // build 31css: the setting for the next arm
    std::atomic<int32_t> m_run_win_req{0};   // setRunWindow: the next arms' limit / live_win (0: the open's)
    int32_t m_open_limit = 0, m_open_win = 0, m_open_cap = 0;   // the open's limit / live_win / window_cap (setRunWindow 0 restores them)
    struct LaneReq { int32_t vmax = 0, w20 = 0, w100 = 0; };
    std::mutex m_lane_lock; LaneReq m_lane_req;                 // setLaneRates: the next arms' lane rules (vmax 0: the open's)
    int32_t m_open_vmax = 0, m_open_w20 = 0, m_open_w100 = 0;  // the open's lane rules (setLaneRates 0 restores them)
    int m_css_arm = -1;                  // the setting sent in this arm (-1: none)
    int m_tilt_probe = 0;                // 0 not asked, 1 asked, 2 TILT: answered, 3 refused (COM:ERR) or no answer
    double m_t_tilt_probe = 0;
    bool m_have_axes = false, m_axes_ok = false, m_got_end6 = false, m_end6_ok = false, m_live6_asked = false;
    double m_t_axes = 0, m_t_status = 0, m_t_live6 = 0, m_t_end6 = 0, m_t_live6_ask = 0;
    long long m_padsel_seen = -1, m_build = -1;
    int m_padsel_next = 0, m_poll_k = 0;
    int m_padsel_arm = 0;                // the COM:PADSEL set sent in this arm (0: none): END6 counted must be its mask (review)
    r14wire::BuildCaps m_caps;
    bool m_gov_tag = false;   // 48-gov: COM:BUILD? named gov=1
    void passLive6Stopping(double now);
    // Build 30/31 (link thread): the board's gear and travel limit; settings asked by the control API.
    r14wire::BoardScale m_scale;
    r14wire::LiveBounds m_live_run;      // build 32: m_cfg.live with a kFromBoard limit resolved at the arm
    int32_t m_div_run = 0;               // build 32: m_cfg.div_max resolved at the arm
    bool m_gear_asked = false;
    double m_t_gear_ask = 0;
    mutable std::mutex m_set_lock;       // guards m_set_lines (control API -> link thread); build 43: and m_prof_next
    std::vector<std::string> m_set_lines;
    void applyScale();
    // APP35 (link thread; m_set_lock guards m_cx_req): the page's COM:CUEAX transaction and the arm's readback judgement.
    struct CueAxReq { bool write = false, save = false; r14wire::CueAxes want; };
    std::vector<CueAxReq> m_cx_req;
    std::vector<std::string> m_cx_lines;   // the transaction in hand
    size_t m_cx_i = 0;
    bool m_cx_busy = false, m_cx_wait = false, m_cx_check = false, m_cx_save = false;
    std::string m_cx_prefix, m_cx_fail;
    double m_cx_t = 0;
    r14wire::CueAxes m_cx_want;
    // The readback judged in onLine (under m_stat_lock): set when COM:CUEAX? is sent with something to compare.
    bool m_cx_judge = false, m_cx_judge_saved = false, m_cx_match = false, m_cx_saved_ok = false;
    r14wire::CueAxes m_cx_judge_want;
    bool m_cx_arm = false;                 // this arm's setup judges its COM:CUEAX? reply (plan set / verify)
    bool m_cx_saved_open = false;          // plan save: SAVE was taken in this open (once per open)
    bool m_cx_open_asked = false;
    void cueaxStep(double now);
    // APP36 (link thread): the live tune request in hand, the envelope transaction, the metrics poll.
    struct LtReq { long long id = 0; std::string src, note; std::vector<std::string> lines; double t_req = 0; };
    bool m_lt_pending = false; LtReq m_lt_next;                    // under m_set_lock: the newest request not started yet
    long long m_lt_ids = 0;                                         // under m_set_lock
    bool m_lt_busy = false, m_lt_wait = false, m_lt_rb = false, m_lt_rb_wait = false, m_lt_pre = false;
    double m_lt_rb_due = 0;                                         // the readback after the answers is sent at this time
    long long m_lt_settle_id = 0;
    bool m_cl_board_slew = false;                                   // under m_stat_lock: the newest CUELIVE: line says slewing=1
    LtReq m_lt_cur; size_t m_lt_i = 0; double m_lt_t = 0, m_t_lt_start = -1;
    std::string m_lt_before, m_lt_before_ax, m_lt_fail, m_lt_refused;
    std::vector<std::string> m_lt_replies;
    std::string m_lt_answer;                                        // under m_stat_lock: the reply to the line in hand
    void liveStep(double now, bool streaming);
    void liveFinish(const std::string& outcome, const std::string& msg);
    void tuneLogWrite(const std::string& json);
    double m_t_livem = 0, m_t_run_cl = 0;
    bool m_cl_asked_run = false, m_cl_read_req = false, m_cl_rb_open = false;
    double m_t_cl_slew = 0;
    std::deque<r14wire::LiveMetrics> m_metrics;                     // under m_stat_lock
    std::deque<std::string> m_tune_log;                             // under m_tl_lock
    mutable std::mutex m_tl_lock;
    FILE* m_tune_jsonl = nullptr;                                   // under m_tl_lock
    struct EnvReq { bool write = false, save = false; r14wire::CueEnv want; };
    std::vector<EnvReq> m_env_req;                                  // under m_set_lock
    std::vector<std::string> m_env_lines;
    size_t m_env_i = 0;
    bool m_env_busy = false, m_env_wait = false, m_env_check = false, m_env_save = false, m_env_saved_ok = false;
    std::string m_env_prefix, m_env_fail;
    double m_env_t = 0;
    r14wire::CueEnv m_env_want;
    bool m_env_judge = false, m_env_judge_saved = false, m_env_match = false;   // under m_stat_lock (onLine)
    r14wire::CueEnv m_env_judge_want;
    bool m_env_arm = false;
    void cueenvStep(double now);
    // APP37 (link thread; m_set_lock guards m_hm_req and m_hm_ids): the homing action in hand, one line at a time.
    struct HomeReq { int what = 0; r14wire::Seek6Req seek6; r14wire::SeekReq seek; std::string line, label; long long id = 0; bool ft = false; int32_t ft_off = 0;   // ft: APP37b fine-tune (line = its HOMECAL set)
                     bool explicit_args = true; };   // APP42b: false = a plain "Home" (rig_load decides)
    enum { HM_SEEK = 1, HM_CAL = 2, HM_SEEK6 = 3 };
    enum { H_NONE = 0, H_CAL, H_PRE, H_REF, H_ARM, H_ARMED, H_SEEK, H_RUN, H_POST, H_DISARM };
    std::vector<HomeReq> m_hm_req;
    long long m_hm_ids = 0;
    std::atomic<bool> m_hall_req{false}, m_hm_stop_req{false};
    bool m_hm_busy = false, m_hm_wait = false, m_hm_tx = false, m_hm_keep = false, m_hm_got_end = false;
    int m_hm_step = H_NONE;
    HomeReq m_hm_cur;
    std::vector<std::string> m_hm_lines;
    size_t m_hm_i = 0;
    std::string m_hm_prefix, m_hm_fail, m_hm_refused, m_hm_note;
    double m_hm_t = 0, m_hm_t_step = 0, m_hm_t_keep = 0, m_hm_t_poll = 0, m_hm_t_stat = 0, m_hm_deadline = 0, m_hm_t_done = 0, m_t_hall = 0;
    double m_hm_t_sk = 0;                // when the newest SEEK: reply came (onLine)
    uint32_t m_hm_arm = 0;
    r14wire::SeekEnd m_hm_end;
    r14wire::SeekStatus m_hm_sk;
    // APP39 (link thread; m_hm_sk6 / m_hm_end6 under m_stat_lock in onLine): the six-at-once seek in hand.
    bool m_hm_got_end6 = false;
    r14wire::Seek6End m_hm_end6;
    r14wire::Seek6Status m_hm_sk6;
    double m_hm_t_sk6 = 0;
    int m_hm_refused_axis = -1;
    // APP39: the homing heartbeat on its own thread. m_port_lock guards every m_port->read / write (held for the call only: no
    // poll ever holds it while it waits for a reply). The thread sends COM:KEEP <token> <m_keep_arm> every kKeepPeriodMs on its own
    // deadline while m_keep_on, independent of the link thread, its polls, the status lock and the UI.
    std::mutex m_port_lock;
    std::thread m_keep_thread;
    std::atomic<bool> m_keep_on{false}, m_keep_quit{false};
    std::atomic<uint32_t> m_keep_arm{0};
    std::atomic<uint64_t> m_keep_sent{0};
    std::atomic<long long> m_keep_gap_max_us{0};
    std::atomic<long long> m_keep_stall_us{0};       // the gap that made the thread send COM:STOP (0: none)
    std::atomic<uint64_t> m_keep_stall_stops{0};
    std::atomic<bool> m_keep_stall_flag{false};      // set by the heartbeat thread, taken by the link thread (homeFinish)
    // APP40: the board needs no heartbeat in a seek (COM:BUILD? homing=40 seek_keep_ms=0). Then the heartbeat runs only from the arm
    // until the board takes COM:SEEK / COM:SEEK6 (the arm and ARMED keep the board's 250 ms lease), and the gap monitor never
    // sends COM:STOP (m_keep_stall_on false: no HEARTBEAT_STALL). Build 39: m_keep_stall_on true, KEEP for the whole seek.
    bool m_seek_no_lease = false;
    // APP41: the board has no host lease anywhere (COM:BUILD? homing=41 keep_ms=0): no COM:KEEP from any path, no stale-data stop.
    bool m_no_lease = false;
    std::atomic<bool> m_no_run_cap{false};   // build 45: COM:BUILD? run_cap=0 (no LIVE run time limit; max_s 0 sent, no RUN_TIME)
    std::atomic<bool> m_sil_caps{false}, m_playout_caps{false};   // build 46: COM:BUILD? silence=1 / playout=1
    std::atomic<bool> m_b46_ask{false};                          // build 46: COM:SILENCE? + COM:AUTOHOME? once after the BUILD line
    std::atomic<bool> m_es_caps{false};                          // build 47: COM:BUILD? estop_pause=1
    std::atomic<bool> m_es_paused{false};                        // build 47: the board's run is paused / resuming / re-referencing
    std::atomic<bool> m_esf_ask{false};                          // build 47c: COM:ESTOP FAST? once after a resume (the last fast re-reference)
    std::atomic<bool> m_es_resume_req{false};                    // build 47: COM:ESTOP RESUME asked (sent by the link thread in a run)
    double m_t_es_ask = 0;                                       // build 47: COM:ESTOP? asked in a stop (link thread)
    bool m_sil_stop_asked = false;                               // build 46: COM:SILENCE? asked in this stop (link thread)
    std::atomic<long long> m_park_budget_ms{0}, m_home_budget_ms{0};   // build 46: the board's own stop budgets (COM:SILENCE?)
    std::atomic<bool> m_keep_stall_on{true};
    std::atomic<uint64_t> m_keep_mark{0};     // m_keep_sent when the board took the newest seek (seek_keeps_in_run)
    std::atomic<bool> m_keep_marked{false};
    void keepRun();
    // APP_PERFORMANCE_PLAN stage 1: the heartbeat thread parks on m_keep_ev (a Win32 auto-reset event, for the object's life)
    // while the heartbeat is off; keepSignal() wakes it (switch-on, close). m_keep_gen counts switch-ons.
    void* m_keep_ev = nullptr;
    std::atomic<uint32_t> m_keep_gen{0};
    void keepSignal();
    // The heartbeat thread never writes r14.log itself (no FILE lock, no flush on this thread): stage 1, it queues its TX lines
    // in the log ring (logPush) like every other line. Note: this was not the cause of the 289 ms gap of 2026-11-29 (r14.log is
    // 64 KB-buffered and that log never filled the buffer); the cause was power throttling of the process's timer wakes (both
    // threads woke late together): see HomingBoost in r14_link.cpp.
    // APP39 needs-home (link thread): COM:HOME? asked at 1 Hz between runs and at once after a homing action or a fault.
    bool m_home39 = false, m_home_ask = false, m_home_refused_flag = false;
    double m_t_home_ask = 0;
    // APP42 (link thread): a homing=42 board: COM:HINT? with every COM:HOME? asked at once and every 5 s between runs; the homing
    // pre-reads add COM:HOME? and COM:HINT?. m_lr_on / m_lr_dwell_ms: the loaded-rig rule (setLoadedRig, any thread).
    bool m_guard42 = false, m_drop42 = false;
    double m_t_hint_ask = 0, m_hm_t_drop = 0;
    std::atomic<int> m_rig_load{0};
    bool m_hm_drop = false, m_hm_got_drop_end = false;   // APP42b: the homing in hand is a torque-drop homing; its DROP:END came
    std::atomic<long long> m_lr_dwell_ms{3000};
    // APP39 PCB status (link thread): R14:STATUS at 2 Hz between runs on a homing board; the event log (m_stat_lock held).
    bool m_home37 = false;
    double m_t_pcb = 0;
    // APP39b (link thread; m_fd_req from setField): the sensor (field) supply switch in hand.
    std::atomic<int> m_fd_req{0};        // 0 none, 1 off, 2 on
    bool m_fd_busy = false, m_fd_wait = false, m_fd_want = false, m_fd_tx = false;
    double m_fd_t0 = 0, m_fd_t_stat = 0;
    std::string m_fd_fail;               // under m_stat_lock in onLine
    bool m_token_pending = false;        // token_auto: the board's token not taken yet (link thread)
    void fieldStep(double now);
    void fieldFinish(const char* outcome, const std::string& msg);
    std::string m_last_board_reason;
    void eventLocked(const std::string& code, const std::string& line, double now);
    bool homeQueue(const HomeReq& r, std::string& err);
    bool sendHome(const std::string& cmd, double now);
    void homeExpect(const std::string& line, double now);
    void homeStep(double now);
    void homeFinish(const char* outcome, const std::string& msg);
    void homeOnLine(const std::string& line, double now);   // under m_stat_lock (onLine)

    mutable std::mutex m_shape_lock;     // guards m_shape_next (UI thread writes between runs, link thread reads at a run start)
    tune::AxisShape m_shape_next;
    tune::AxisShaper m_shaper;           // link thread only
    // Build 34 governor (m_shape_lock guards m_gov_has / m_gov_next).
    bool m_gov_has = false;
    r14wire::GovSetting m_gov_next;
    r14wire::GovSetting m_gov_sent;      // link thread: the setting in this arm's COM:GOV line
    bool m_gov_sending = false;          // link thread: this arm's setup holds a COM:GOV line
    bool m_gov_match = false;            // link thread (under m_stat_lock in onLine): a GOV: reply equal to m_gov_sent came
    bool m_shape_on = false;             // link thread only: this run shapes its samples
    bool m_shape_prev = false;           // link thread only: the previous run of this open was shaped (R1: log the identity)
    std::atomic<bool> m_raw_next{false}; // setRawNextRun: the next run without the recipe's shaping (taken at its start)
    mutable std::mutex m_stat_lock;   // guards m_stat (copied out by status(); short holds only)
    R14LinkStatus m_stat;
    // APP_PERFORMANCE_PLAN stage 1: wake counters of the link thread and the heartbeat thread.
    ThreadWakeCounter m_link_wakes, m_keep_wakes;

    // ── APP_PERFORMANCE_PLAN stage 1: the link thread waits for work ──
    // m_wake_ev (Win32 auto-reset event, for the object's life): set by every request from another thread (arm, stop, estop,
    // close, settings, homing, cue pages, gate change, stop epoch, the heartbeat's stall stop) and by push() while a run takes
    // samples (m_want_samples). The link thread waits on it, on the port's rxEvent and on a high-resolution timer set to the
    // next deadline of its state (nextWake); states with many short deadlines (opening, arming, stopping, a transaction in
    // hand) keep the 1 ms tick of before.
    void* m_wake_ev = nullptr;
    std::atomic<bool> m_want_samples{false};
    bool m_evented = false;              // this open waits on events (an rxEvent port, not STEWART_R14_LEGACY_PORT)
    bool m_rx_err = false;               // link thread: the last pass's read failed (then the 1 ms tick, never a signalled rx)
    double m_t_rx_fail0 = 0;             // APP48 (link thread): when the reads began to fail (0: they do not)
    int m_tx_fail_n = 0;                 // APP48: writes failed in a row
    std::atomic<bool> m_port_lost{false};   // APP48: the port is gone: nothing more is sent
    std::atomic<bool> m_fault_clear_req{false};   // APP48: faultClear()
    void wakeLink();
    double nextWake(double now);
    // Port calls: under m_port_lock unless the port is concurrent() (stage 1: then no app lock around a port call).
    bool portWrite(const uint8_t* p, size_t n);
    // Hot-path buffers (link thread; stage 1: no allocation per sample).
    std::vector<uint8_t> m_tx_frame;
    std::string m_raw_line;
    std::vector<std::string> m_rx_lines;

    // r14.log writer (stage 1): every line (log(), TX, RX, the heartbeat's TX) is queued in a fixed ring and formatted and
    // written by a low-priority thread, in queue order; when the ring is full the line is dropped and counted (never a wait).
    // Producers (link thread, heartbeat thread, the caller of open / close) take m_logq_lock only to fill one slot; the writer
    // never takes it (it reads the published slots by the atomic indices), so a stalled writer cannot hold a producer.
    struct LogEntry { int kind = 0; double t = 0; bool ok = true; std::string text; std::vector<uint8_t> bytes; };
    enum { LOGQ = 8192, LOG_TEXT = 1, LOG_TX = 2, LOG_RX = 3 };
    std::unique_ptr<LogEntry[]> m_logq;
    std::mutex m_logq_lock;
    std::atomic<uint64_t> m_logq_head{0}, m_logq_tail{0}, m_logq_dropped{0}, m_logq_flushed{0};
    std::atomic<bool> m_logq_quit{false}, m_logq_flush_req{false};
    void* m_logq_ev = nullptr;
    std::thread m_log_thread;
    void logPush(int kind, double t, const char* text, size_t text_n, const uint8_t* bytes, size_t nbytes, bool ok);
    void logRun();
    void logStart();
    void logStop();
};
