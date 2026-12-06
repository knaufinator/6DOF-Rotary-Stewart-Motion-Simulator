#pragma once
// Build 46 (owner A44-A49, 2026-12-01: "It needs to be independent of the computer. If the motors are on and the PCB gets
// booted up, it should just home if that's the setting ... the setting has to be set on the PCB, and then it becomes
// basically self-sustaining"): auto-home as a board feature. Pure logic, no SDK call: the poll task of R14Commission.cpp
// runs it, the host tests run the same code.
//
//   Settings (NVS, set by COM:AUTOHOME ..., read by COM:AUTOHOME?), all OFF / unset on a blank board:
//     autohome_on_power  home all six once when ALL SIX drives go from power-off to power-on;
//     autohome_at_boot   home all six once when the board boots and all six drives are already on;
//     rig_load           unset / unloaded / loaded (until build 45 the app's own setting);
//     homing parameters  speed, approach, travel, reps, timeout, FAR (mode 1, all six) - unset until given;
//   plus the persistent gear confirmation (gear_cf, COM:GEAR CONFIRM) and the silence walk time (home_aft, COM:HOMEAFTER).
//
//   Drive power is seen ONLY through the six alarm lines (R14Hardware.cpp kAlarmPins: external pull-ups, HIGH = absent or
//   fault): all six HIGH = the drives' supply is off (build 39 DRIVE_POWER_LOST_ALARMS_3F); all six LOW = all six on and
//   not in alarm. A single HIGH line cannot be told apart from a drive alarm or one drive unpowered: anything between 0x00
//   and 0x3f is PARTIAL and never triggers anything.
//
//   PowerWatch (debounce / settle):
//     OFF      0x3f stable for kOffStableUs (500 ms);
//     ON       0x00 stable for kOnSettleUs (2 s: the drives' own start-up, alarm outputs settle);
//     PARTIAL  any other mask stable for kOnSettleUs.
//     The first classification after boot is the boot state: ON -> E_BOOT_ON (the at_boot trigger), OFF -> armed,
//     PARTIAL -> E_PARTIAL (reported, nothing armed).
//     After a stable OFF (armed), the first stable ON is E_POWER_ON (the on_power trigger), once: the watch is disarmed
//     until the next stable OFF. Lines that left 0x3f but are not all LOW within kStaggerUs (10 s) of the first one that
//     dropped: E_PARTIAL, disarmed (only some drives came on: no auto-home, reported).
//
//   Decision (one attempt per trigger, no retry): pre_refusal() before anything is switched on, then (field on and
//   good) post_decide(): PLAIN (COM:SEEK6 63 mode 1 as the PC sends it, the build-42b start guard of the board decides
//   each axis), BELOW 63, or DROP 3000 (torque-drop homing) - the app's r14wire::decide42 rules for a plain "Home" with
//   rig_load, unchanged. rig_load unset: never (RIG_LOAD_UNSET).
#include <cstdint>
#include <cstring>

namespace r14auto {

using SettingGet=bool(*)(const char*,int32_t*);
using SettingSet=bool(*)(const char*,int32_t);

enum RigLoad : int { RL_UNSET=0, RL_UNLOADED=1, RL_LOADED=2 };
inline const char* rig_load_name(int v){return v==RL_UNLOADED?"unloaded":v==RL_LOADED?"loaded":"unset";}
inline int rig_load_of(const char* s){return !std::strcmp(s,"unloaded")?RL_UNLOADED:!std::strcmp(s,"loaded")?RL_LOADED:!std::strcmp(s,"unset")?RL_UNSET:-1;}

// The homing parameters' bounds are R14Homing.h's (parse_tail6); repeated here so this header stands alone.
constexpr int32_t kSpeedMin=100,kSpeedMax=20000,kApproachMin=50,kApproachMax=2000,kTravelMin=1000,kTravelMax=270000;
constexpr int32_t kRepsMin=1,kRepsMax=5,kTimeoutMin=5,kTimeoutMax=900;
struct Params {
    int32_t speed=6000,approach=500,travel=110000,reps=1,timeout_s=120;   // the owner's 6 deg/s, 0.5 deg/s, 110 deg
    bool far=true;                                                       // 110 deg is past the 60 deg LIMIT: FAR
    bool valid() const {
        return speed>=kSpeedMin && speed<=kSpeedMax && approach>=kApproachMin && approach<=kApproachMax && approach<=speed &&
               travel>=kTravelMin && travel<=kTravelMax && reps>=kRepsMin && reps<=kRepsMax && timeout_s>=kTimeoutMin && timeout_s<=kTimeoutMax;
    }
};
struct Settings {
    bool on_power=false,at_boot=false;
    int rig_load=RL_UNSET;
    bool have_params=false;   // the parameters were given (COM:AUTOHOME PARAMS) and stored; a blank board has none
    Params p;
};
// NVS keys (namespace "stewart", <= 15 characters).
constexpr const char* kKeyFlags="ah_flags";   // bit 0 on_power, bit 1 at_boot, bits 4-5 rig_load, bit 8 params set, bit 9 FAR
constexpr const char* kKeySpeed="ah_speed";
constexpr const char* kKeyAppr="ah_appr";
constexpr const char* kKeyTravel="ah_travel";
constexpr const char* kKeyReps="ah_reps";
constexpr const char* kKeyTmo="ah_tmo";
constexpr const char* kKeyLive="ah_live";     // 1: an automatic attempt was started and has not ended (cleared at its end)
constexpr const char* kKeyBoot="ah_boot";     // 1: a boot-triggered attempt is recent (cleared after kBootGuardClearUs up)
constexpr const char* kKeyHomeAfter="home_aft";  // the silence walk time, ms (R14PoseStage.h home_after_ms)
constexpr const char* kKeyGearCf="gear_cf";      // the gear the owner confirmed (COM:GEAR CONFIRM), 0 = never

inline int32_t flags_of(const Settings& s) {
    return (s.on_power?1:0)|(s.at_boot?2:0)|((s.rig_load&3)<<4)|(s.have_params?0x100:0)|(s.have_params && s.p.far?0x200:0);
}
enum Stored : int { ST_NONE=0, ST_OK=1, ST_BAD=2 };
// Load: nothing stored = the blank defaults (all off, unset, no parameters). Any value out of range: ST_BAD and the blank
// defaults (a cut-short or foreign store never switches anything on).
inline int load(SettingGet get,Settings& out) {
    Settings s;out=s;
    if(!get)return ST_NONE;
    int32_t f=0;
    if(!get(kKeyFlags,&f))return ST_NONE;
    if(f&~0x333)return ST_BAD;
    s.on_power=(f&1)!=0;s.at_boot=(f&2)!=0;s.rig_load=(f>>4)&3;s.have_params=(f&0x100)!=0;s.p.far=(f&0x200)!=0;
    if(s.rig_load>RL_LOADED)return ST_BAD;
    if(s.have_params) {
        Params p;p.far=s.p.far;
        if(!get(kKeySpeed,&p.speed) || !get(kKeyAppr,&p.approach) || !get(kKeyTravel,&p.travel) || !get(kKeyReps,&p.reps) || !get(kKeyTmo,&p.timeout_s) || !p.valid())return ST_BAD;
        s.p=p;
    }
    out=s;return ST_OK;
}
inline bool save(SettingSet set,const Settings& s) {
    if(!set)return false;
    if(s.have_params && !(set(kKeySpeed,s.p.speed) && set(kKeyAppr,s.p.approach) && set(kKeyTravel,s.p.travel) && set(kKeyReps,s.p.reps) && set(kKeyTmo,s.p.timeout_s)))return false;
    return set(kKeyFlags,flags_of(s));
}

// ---- drive power from the alarm lines ----
enum PowerState : int { P_UNKNOWN=0, P_OFF=1, P_ON=2, P_PARTIAL=3 };
inline const char* power_name(int s){return s==P_OFF?"OFF":s==P_ON?"ON":s==P_PARTIAL?"PARTIAL":"UNKNOWN";}
enum PowerEvent : int { E_NONE=0, E_BOOT_ON=1, E_POWER_ON=2, E_PARTIAL=3 };
inline const char* event_name(int e){return e==E_BOOT_ON?"BOOT_ON":e==E_POWER_ON?"POWER_ON":e==E_PARTIAL?"PARTIAL":"NONE";}
struct PowerWatch {
    static constexpr uint64_t kOffStableUs=500000,kOnSettleUs=2000000,kStaggerUs=10000000;
    int state=P_UNKNOWN;
    uint8_t last=0xff;
    uint64_t since=0,first_on=0;
    bool started=false,booted=false,armed=false;
    uint32_t ons=0,offs=0,partials=0,triggers=0;
    int last_event=E_NONE;
    // One sample of the six alarm lines (bit set = HIGH). Returns the event of this sample (E_NONE mostly).
    int step(uint64_t now,uint8_t mask) {
        mask&=0x3f;
        if(!started || mask!=last) {
            started=true;last=mask;since=now;
            if(mask==0x3f)first_on=0;
            else if(armed && !first_on)first_on=now;
        }
        const uint64_t st=now-since;
        int cls=P_UNKNOWN;
        if(mask==0x3f){if(st>=kOffStableUs)cls=P_OFF;}
        else if(st>=kOnSettleUs)cls=mask==0?P_ON:P_PARTIAL;
        int ev=E_NONE;
        // Only some came on (or the lines would not settle) within kStaggerUs: reported once, nothing armed.
        if(armed && first_on && mask!=0 && now-first_on>=kStaggerUs){armed=false;++partials;ev=E_PARTIAL;}
        if(cls!=P_UNKNOWN && cls!=state) {
            state=cls;
            if(!booted) {
                booted=true;
                if(cls==P_ON){++ons;++triggers;ev=E_BOOT_ON;}
                else if(cls==P_OFF){++offs;armed=true;first_on=0;}
                else {++partials;ev=E_PARTIAL;}
            } else if(cls==P_OFF){++offs;armed=true;first_on=0;}
            else if(cls==P_ON){++ons;if(armed){armed=false;++triggers;ev=E_POWER_ON;}}
            else if(cls==P_PARTIAL && !armed && ev==E_NONE){++partials;}
        }
        if(ev!=E_NONE)last_event=ev;
        return ev;
    }
};

// ---- the decision ----
// Build 47: T_RETRY: an automatic homing that the E-stop aborted starts once more after the E-stop is reset (debounced and
// settled, R14EStopPause.h), when the setting of the trigger that started it (orig) is still on. Never for any other homing.
enum Trigger : int { T_NONE=0, T_BOOT=1, T_POWER=2, T_RETRY=3 };
inline const char* trigger_name(int t){return t==T_BOOT?"BOOT":t==T_POWER?"POWER":t==T_RETRY?"ESTOP_RETRY":"NONE";}
enum Action : int { A_NONE=0, A_PLAIN=1, A_BELOW=2, A_DROP=3 };
inline const char* action_name(int a){return a==A_PLAIN?"PLAIN":a==A_BELOW?"BELOW":a==A_DROP?"DROP":"NONE";}
constexpr int32_t kDropMs=3000;            // the app's kDropDefaultMs
constexpr uint64_t kFellDwellUs=3000000;   // the app's loaded-rig dwell default (torque off this long: the arms fell)
// Before anything is switched on (one attempt per trigger: a refusal here is the attempt's end).
struct Pre {
    int trigger=T_NONE;
    int orig=T_NONE;             // build 47: T_RETRY: the trigger of the attempt the E-stop aborted
    Settings s;
    const char* guard=nullptr;   // the boot guard's refusal (boot trigger only), or nullptr
    int gear=0,gear_cf=0;        // the stored gear in force and the persistent confirmation
    bool estop=false;
    uint8_t alarms=0x3f;         // the alarm lines now
    bool idle=false;             // phase OFF or FAULT, nothing active, no stream / probe / drop / seek in hand
    uint8_t homed=0;
};
// nullptr: go on (switch the sensor field on). "SETTING_OFF" is the trigger's switch being off (no attempt, not a refusal).
inline const char* pre_refusal(const Pre& q) {
    if(q.trigger==T_BOOT && !q.s.at_boot)return "SETTING_OFF";
    if(q.trigger==T_POWER && !q.s.on_power)return "SETTING_OFF";
    if(q.trigger==T_RETRY && !(q.orig==T_BOOT?q.s.at_boot:q.orig==T_POWER?q.s.on_power:false))return "SETTING_OFF";
    if(q.trigger!=T_BOOT && q.trigger!=T_POWER && q.trigger!=T_RETRY)return "NO_TRIGGER";
    if(q.trigger==T_BOOT && q.guard)return q.guard;   // the reboot guard is the boot trigger's only
    if(q.s.rig_load==RL_UNSET)return "RIG_LOAD_UNSET";
    if(!q.s.have_params || !q.s.p.valid())return "PARAMS_UNSET";
    if(q.gear!=1 && q.gear!=2)return "GEAR_INVALID";
    if(q.gear_cf==0)return "GEAR_NEVER_CONFIRMED";
    if(q.gear_cf!=q.gear)return "GEAR_MISMATCH";
    if(q.estop)return "ESTOP";
    if((q.alarms&0x3f)==0x3f)return "DRIVES_OFF";
    if(q.alarms&0x3f)return "DRIVE_ALARM";
    if(!q.idle)return "BOARD_BUSY";
    if((q.homed&0x3f)==0x3f)return "ALREADY_HOMED";
    return nullptr;
}
// With the field on and good: the sensors, the board's own checks of the plain request, the torque history.
struct Post {
    int rig_load=RL_UNSET;
    uint8_t hall_closed=0;
    const char* params_refusal=nullptr;   // r14home::make_params6 of the plain request (NO_CALIBRATION, NO_MAX_STEPS, FAR_REQUIRED, ...)
    int params_axis=-1;
    const char* plan_refusal=nullptr;     // r14home::plan_start6 of the plain request (the 42b guard: CLOSED_NO_HINT, ...)
    int plan_axis=-1;
    bool plain_all_u=false;               // the plain request's plan is U on all six
    bool torque_off=false;
    uint64_t off_us=0;                    // torque off continuously this long
    bool drop_caps=true;                  // the torque-drop homing is built in (drop=1)
    // 48-gov-c (owner 2026-12-06): the power-on rule. "The motors don't keep track of where they're at when it's off ... you turn
    // it on, it's got to do the homing ... it's not going to go more than, let's say, 70 degrees or so, in case it was already
    // higher than the sensor." A power trigger whose plain plan is refused ONLY because the position of an arm is not known
    // (unknown_position) seeks those arms up as BELOW, bounded as every seek (stored travel, max steps); every other refusal stands.
    bool power_rule=false;                // the trigger is the drive power (or the retry of one)
    uint8_t refused=0;                    // the axes the plain plan refused
    uint8_t unknown=0;                    // of those, the ones refused because the position is not known
};
// The bound of that seek is the stored homing travel and the per-axis max steps (COM:AUTOHOME PARAMS, the calibration): the
// owner, same day: "it's like 110 degrees ... that value should also be a parameter ... establish something through calibration".
inline bool unknown_position(const char* w) {
    return w && (!std::strcmp(w,"HINT_LEFT_MAGNET") || !std::strcmp(w,"CLOSED_NO_HINT") || !std::strcmp(w,"CLOSED_HINT_STALE") || !std::strcmp(w,"CLOSED_HINT_GEAR"));
}
struct Decision { int action=A_NONE; const char* why=nullptr; int axis=-1; uint8_t below=0; int32_t drop_ms=0; bool rule=false; };   // rule: the power-on rule decided it
inline Decision post_decide(const Post& q) {
    Decision d;
    if(q.params_refusal){d.why=q.params_refusal;d.axis=q.params_axis;return d;}
    const bool all_closed=(q.hall_closed&0x3f)==0x3f;
    if(q.rig_load==RL_UNLOADED) {
        // decide42: unloaded = no automatic confirmation, never DROP, no automatic BELOW: the plain request, which the
        // board's 42b guard caps or refuses. Refused here before anything is armed (the same plan_start6 the seek runs).
        if(q.plan_refusal) {
            if(q.power_rule && q.unknown && q.unknown==q.refused){d.action=A_BELOW;d.below=q.unknown;d.rule=true;return d;}
            d.why=q.plan_refusal;d.axis=q.plan_axis;return d;
        }
        d.action=A_PLAIN;return d;
    }
    if(q.rig_load!=RL_LOADED){d.why="RIG_LOAD_UNSET";return d;}
    // decide42, rig_load=loaded, a plain "Home": the safe plain upward start, else "the arms already fell", else the drop.
    if(all_closed && q.plain_all_u && !q.plan_refusal){d.action=A_PLAIN;return d;}
    if(q.torque_off && q.off_us>=kFellDwellUs && all_closed){d.action=A_BELOW;d.below=0x3f;return d;}
    if(!q.drop_caps){d.why="DROP_NOT_SUPPORTED";return d;}
    d.action=A_DROP;d.drop_ms=kDropMs;return d;
}

// ---- the reboot guard (boot trigger only) ----
// A boot-triggered attempt sets ah_boot = 1 (NVS) before it moves anything; the board clears it after kBootGuardClearUs
// of uptime at rest. ah_live = 1 marks an attempt in hand (any trigger) and is cleared at its end.
//   ah_live = 1 at boot (the board restarted during an automatic attempt)          -> BOOT_GUARD_UNFINISHED
//   ah_boot = 1 at boot and the reset was not a power-on (brown-out, panic, watchdog,
//   software, external pin other than power-on)                                      -> BOOT_GUARD_RESET
// A real power-on reset (the board's supply switched) is the owner's deliberate act and is allowed.
constexpr uint64_t kBootGuardClearUs=600000000ull;   // 10 minutes
inline const char* boot_guard(bool live_flag,bool boot_flag,bool power_on_reset) {
    if(live_flag)return "BOOT_GUARD_UNFINISHED";
    if(boot_flag && !power_on_reset)return "BOOT_GUARD_RESET";
    return nullptr;
}

// Build 46: the board's capabilities in COM:BUILD? (after " fixtick=1"): walk home on silence (COM:HOMEAFTER, COM:SILENCE?),
// auto-home as a board setting (COM:AUTOHOME), the iRacing burst play-out (COM:CUEMODE PLAY, cue mode 2).
constexpr const char* kR14Build46Tag=" silence=1 autohome=1 playout=1";

}  // namespace r14auto
