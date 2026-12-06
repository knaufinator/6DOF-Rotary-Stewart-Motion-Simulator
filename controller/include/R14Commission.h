#pragma once
#include <cstdint>
#include "InverseKinematics.h"   // StewartConfig (governor build: R14CommissionOps::geometry)
struct R14CommissionOps {
    bool (*ready)();
    bool (*resume)();
    void (*stop)();
    void (*clear_targets)();
    void (*reset_axis0)();
    int32_t (*position)(int);
    int32_t (*target)(int);
    bool (*set_axis0)(int32_t);
    void (*reset_axis)(int);
    bool (*set_target)(int,int32_t);
    bool (*set_limits)(int,int32_t,int32_t);
    int (*ik)(const float*,int32_t*); // pose (mm, rad) -> counts about home; servo-limit mask
    // Step-engine figures, read-only: ISR runs, summed/worst cycles, least/summed idle gap, latch
    // accounting (dneg dpos dbig mpos since_max booked resyncs skip_max band_skips), period in
    // cycles, DIR inversion mask, then from [16] the 14 phase-frame figures of
    // SharedMcpwmStepEngine::frameStats. true restarts the ISR timing figures and since_max.
    void (*engine_stats)(uint32_t[32],bool);
    // Diagnostic: extra ISR cycles before every gate write, after the decisions of a tick in
    // which a motor steps, and before a gate write that ends a pulse train.
    void (*engine_isr_delay)(uint32_t,uint32_t,uint32_t);
    // Calibration: latch boundary, band before and after it (cycles), latch event (1 TEZ,
    // 2 TEP). Only with the engine stopped; false when refused.
    bool (*engine_latch_cal)(uint32_t,uint32_t,uint32_t,uint32_t);
    // Calibration: frame acquisition and band policy (fresh gap, lock tolerance, frame source,
    // timer-count offset, band skips in a row). Only with the engine stopped; false when refused.
    bool (*engine_eng_cal)(uint32_t,uint32_t,uint32_t,uint32_t,uint32_t);
    // The calibration in force and the last timer-count reading (SharedMcpwmStepEngine::engCal).
    void (*engine_eng_cal_get)(uint32_t[11]);
    // Timing histograms: op 0 starts a capture of a ticks, 1 = value b of table a (0xffffffff
    // past its end), 2 = length of table a.
    // Engine mode (COM:ENGMODE): op 6 selects interrupt (a = 0) or poll mode (a = 1, b = entry
    // figure in cycles or 0xffffffff to keep it), returns 1 when in force; op 7 reads value a:
    // 0..7 SharedMcpwmStepEngine::pollInfo, 8 core of the loop task, 9 deadman trips,
    // 10 flash operations that found the poll engine running, 11 timer-count readings repeated
    // at a poll-mode arm, 12 watcher trips on a pending IPC call to core 1.
    uint32_t (*engine_hist)(uint32_t,uint32_t,uint32_t);
    // Steps the engine has booked on an axis, both directions summed (it wraps; the stop
    // bookkeeping takes differences). A move out and back shows here, not in the position.
    uint32_t (*travel)(int);
    // Axis scales at 100 % input: mm (x y z) and degrees (roll pitch yaw), device order. The
    // cue stage (rev 11) maps its percent output to a pose with them. Null: COM:RAW is refused.
    void (*axis_scales)(float scale[6]);
    // Settings store of the firmware (NVS namespace "stewart"), 32-bit values by key; false
    // when the key is not there or the store failed. A write is a flash operation: the caller
    // asks for one only between runs. Null: nothing is kept (COM:RATEMAX SAVE is refused).
    bool (*setting_get)(const char* key,int32_t* value);
    bool (*setting_set)(const char* key,int32_t value);
    // STEP high time of the engine in us (COM:WIDTH). 0 reads it; 1 or 2 asks for it
    // (SharedMcpwmStepEngine::setPulseWidthUs: only stopped, every gate latched LOW for the
    // counted latch events). Returns the width in force afterwards. Null: COM:WIDTH is refused.
    uint32_t (*engine_width)(uint32_t us);
    // Build 30: the drive gear (1 or 2) into the drive scale of the firmware (stewartConfig, the IK's
    // steps_per_degree, NVS drv_gear) and r14gear::slot(); engine stopped only. false: refused or not
    // stored (nothing changed). Null: COM:GEAR is refused.
    bool (*set_gear)(int gear);
    // Governor build: the stewart-core config the IK runs with (geometry and steps_per_degree), for the
    // pose governor's Jacobian (R14PoseGovernor.h). Null: COM:GOV is taken but never armed.
    const StewartConfig* (*geometry)();
    // Build 49 (SimTools mode, R14SimTools.h): a byte string by key (NVS blob, namespace "stewart"). get: *len in = room,
    // out = the length; false when the key is not there or it does not fit. set: a flash write, never with the engine running.
    // Null (and every table that leaves them out): no SimTools recipe can be stored or read; native mode is unchanged.
    bool (*blob_get)(const char* key,uint8_t* buf,uint32_t* len);
    bool (*blob_set)(const char* key,const uint8_t* buf,uint32_t len);
};
// Build of the commissioning firmware within its COM_CONFIG rev (COM:BUILD?).
// Build 28: LIVE6, six-axis LIVE on engine 1 (r14m0::LiveGen6; COM:STREAM LIVE ... axes).
// Build 30: the drive gear as a setting (R14Gear.h, COM:GEAR); every gear-2 bound bit for bit at gear 2.
// Build 31: build 30 merged onto 29b; the arm travel limit as a setting in degrees (R14Limit.h, COM:LIMIT);
// walk home paced by the poll pass at both gears; CapSample int32; WiFi/Ethernet off in the test image.
// Build 32: build 31 + the opt configuration (8a8c32f: BLE off, flash DIO 80 MHz, 240 MHz pinned, COM:SYS?,
// with -DR14_TEST_OPT=ON) + the coherent speed scale of six-axis LIVE (css2 6a4e50b: COM:LIVE6CFG css 0|1,
// default 0, so six-axis LIVE is build 31's unless css 1 is asked for) + the keeper-thread host tools.
// Build 33: build 32c (881a60d) + the LIVE ceilings of w20 / acc / w100 as board settings (COM:LIVECFG,
// RAM, default build 32's bounds, so every arm line is taken or refused as on build 32 until it is sent).
// Build 35: build 33b (4b38d28) + per-axis cue input settings (COM:CUEAX: gain and input low-pass per
// axis, saved to the settings store, loaded at boot). Nothing set = build 33b bit for bit.
// Build 37: build 36 (d58013f) + the homing seek of one axis to its Hall sensor (COM:SEEK, COM:SEEK?, R14Homing.h)
// and the per-axis home calibration and max steps in NVS (COM:HOMECAL). Nothing of it runs unless asked.
// Build 36: build 35 (063aab6) + live cue tuning while a LIVE run streams (COM:CUELIVE, glided, inside the
// stored envelope COM:CUEENV) and the live metrics window (COM:LIVEM?). No live change = build 35 bit for bit.
// Build 34: build 33b (4b38d28) + the pose governor (973735c, COM:GOV, off at boot) with its budget sized
// from the measured pose evaluation period (COM:GOV per, default 5500 us; GOV REVIEW F1).
// Build 34b (GATE_FEAT D1): build 34 + the governor's budget of the lanes' accel rule (COM:GOV ause, per mille of
// the LIVE run's acc, default 950, 0 = off). The build number stays 34 (the COM:BUILD? commit names it); a 34b
// board's GOV: reply carries ause_pm= and acc=, a 34 board's does not and refuses an ause field.
// Build 48-gov (2026-12-05): build 47c (e63b870) + the pose governor of build 34b merged in (COM:GOV, off at boot). The
// build number stays 37; COM:BUILD? carries gov=1.
constexpr int kR14CommissionBuild=37;
// 48-gov: COM:BUILD? ends with this (the app sends COM:GOV only to a board that names it).
constexpr const char* kR14GovTag=" gov=1";
// Build 29b (gate item G7): build 29 with the PCNT interrupt of axis 0's counter made on core 0 (the
// COM:PADSEL units already were). COM:BUILD? names it with the token mark=b after the commit; builds 30
// and 31 contain 29b and keep mark=b.
constexpr const char* kR14CommissionMark="b";
// Build 37b (owner 2026-11-29): build 37 (15f2c26) with the sensor-reference seek's last move (GOHOME, edge + offset)
// at the slow approach speed. kR14CommissionBuild stays 37 (the app's gates and the build tests key on it); COM:BUILD?
// tells it apart by the token " homing=37b" after net= (before the opt tag) and by its commit.
// Build 39 (owner 2026-11-29): build 37b (56211a4) + the homing seek of every axis of a mask at the same time
// (COM:SEEK6, COM:SEEK6?, SEEK6:END; R14Homing.h Request6, Model::seek6_*). kR14CommissionBuild stays 37; the tag is homing=39.
// Build 40 (owner 2026-11-30): build 39 (335add2) with no host lease in SEEK / SEEK6 (R14CommissionModel.h kSeekLeaseUs):
// homing does not depend on a PC heartbeat. The tag is homing=40 and names the seek lease after it (seek_keep_ms=0: none);
// every field of build 39 stays where it was, so an app of build 39 reads the line as before.
// Build 41 (owner 2026-11-30): build 40 (f922b5e) with no host lease anywhere (R14CommissionModel.h kHostLeaseUs) and a
// lost game stream that holds in place and ramps in again (R14PoseStage.h HOLD). The tag is homing=41, seek_keep_ms=0 as
// build 40 and keep_ms=0 (no lease in any phase) after it; every other field of build 40 stays where it was.
// Build 42 (owner 2026-12-01): build 41 (c292fd5) with the homing start guard (R14Homing.h plan_start, HintKeeper:
// an OPEN start goes down through the magnet by itself; a CLOSED start needs a usable position hint or the owner's
// BELOW, else it is refused with no motion; hint-bounded searches; the hint kept in RAM and in NVS at rest; COM:HINT?).
// The tag is homing=42 hint=1; every field of build 41 stays where it was.
// Build 42b (owner 2026-12-01): no unconfirmed downward move over 10 degrees (OPEN_NOT_CLEARED / DOWN_CAP, ABOVE / ABOVE_NEEDS_CONFIRM)
// and torque-drop homing (COM:SEEK6 ... DROP <ms>, COM:DROP?). Still homing=42; the sub-capability is drop=1.
constexpr const char* kR14HomingTag=" homing=42 seek_keep_ms=0 keep_ms=0 hint=1 drop=1";
void r14_commission_init(const R14CommissionOps*);
void r14_commission_tick();
// Build 25: true while a LIVE run takes frames (S_RUN) and requests wait in the queue: the poll task then
// passes again after 1 ms, not 5 (one request a pass; 100 COM:RAW a second need more than 5 ms passes
// give when a frame costs the cue stage up to 1.8 ms, MEASURED on the spare 2026-11-21).
bool r14_commission_busy();
// Build 39: the needs-home gate of motion (default on); for host tests only.
void r14_commission_home_gate(bool on);
bool r14_commission_command(const char*,int);
// Build 49 (owner 2026-12-06): SimTools mode (R14SimTools.h; COM:MODE, COM:SIMTOOLS). Console task only. r14_simtools_rx sees every
// byte read from the USB console before the COBS reader does: in native mode (the default) it returns -1 at once and reads nothing;
// in SimTools mode it parses SimTools frames and returns the index of the last byte of the last valid frame in the chunk (the COBS
// reader restarts its frame buffer after it), -1 if none. r14_simtools_poll is the runner's pass (after every console read).
int r14_simtools_rx(const uint8_t* bytes,int len);
int r14_simtools_active();   // 1 in SimTools mode (CobsTransport's resync of a command behind SimTools leftovers), 0 native
void r14_simtools_poll();
void r14_commission_abort();
