#pragma once
// Build 47 (owner 2026-12-02, A67 / A68: "Estop pauses, ramp up after reset, I'm not sitting during auto home"): the E-stop
// PAUSES a game run and the board ramps back in BY ITSELF after the E-stop is reset. Pure logic, no SDK call: the poll task of
// R14Commission.cpp, the stream engine (R14StreamEngine.cpp) and the host tests run the same code.
//
// The hardware (docs/BUILD47.md section 1; R14 schematic netlist 2026-11-02-ordered):
//   J2 (2-pin loop to GND) -> ESTOP (R1 10k pull-up) -> R60 1k -> ESTOP_MCU (C36 100 nF) -> U12 (LVC1G98 IN1) and GPIO21.
//   U12: CONTROL_PERMIT = NOT(ESTOP_MCU OR MCU_INHIBIT(GPIO47)) -> U13 TPS389001 MR# -> SUPERVISOR_RELEASE_N -> U14 (buffer)
//   -> ARM_CLEAR_N -> U41 AND3 (with FIELD_VGOOD and ALL_TORQUE_ENABLED) -> PULSE_CLEAR_N -> U11 CLR# -> DRIVE_ENABLE low ->
//   AM26LS31 U3..U5 G low: every STEP and DIR line tri-stated. U11 sets again only on an ARM_PULSE (GPIO48) rising edge.
//   The six torque latches U23..U28 (servo-on) are NOT on that path: an E-stop leaves torque as it was.
//   The MCU reads the same RC node on GPIO21 (polled: the stream engine's service every 250 us, the poll task every pass).
//   The two inputs switch at different thresholds of the same RC rise (tau ~ 1.1 ms): the gate may close before or after the
//   MCU sees the E-stop. Pulses the MCU puts out after the gate closed are counted on the pads and booked, but the drive never
//   sees them. That is the only position error of an E-stop with torque kept, and it is bounded here per event.
//
//   Per event (Cut): t_ok = the last engine service that read the input released, t_stop = its inhibit write (the hard stop of
//   the service that read it asserted). The gate closed somewhere in [t_ok - kGateLeadUs, t_stop + kGateLagUs]. Every block of
//   pulses the engine played is classed by its slot (earliest start t0, latest end t1):
//     t1 <= t_ok - kGateLeadUs                 delivered (before the gate could have closed)
//     t0 >= t_stop + kGateLagUs                 TAIL: surely held back by the gate (booked, never at the drive)
//     otherwise                                AMBIGUOUS: some of its pulses may have reached the drive, some not
//   Lost (signed, count direction) lies in [tail - amb_neg, tail + amb_pos]: est = tail + (amb_pos - amb_neg) / 2 is booked off
//   the count (the believed position = linked - est) and half = ceil((amb_pos + amb_neg) / 2) is the bound about it.
//   Whole blocks (500 us) are classed: a block that straddles a limit counts in full (conservative).
//
// Settings (NVS, COM:ESTOP ...; a blank board has the defaults):
//   es_mode    ramp (0, default): resume by itself after the reset; wait (1): stay paused until COM:ESTOP RESUME (or the
//              PC's resume); stop (2): build 46 (the run ends, reference dropped: STREAM_ESTOP_REFERENCE_DROPPED).
//   es_unc     the accumulated bound (largest axis, milli-degrees of arm) above which a resume re-references first
//              (default 500 = 0.5 deg; 50..5000).
//   es_npause  pauses since the last reference after which a resume re-references first (default 20; 0 = never by count).
#include <cstdint>
#include <cstring>

namespace r14pause {

using SettingGet=bool(*)(const char*,int32_t*);
using SettingSet=bool(*)(const char*,int32_t);

constexpr int kAxes=6;
enum Mode : int { M_RAMP=0, M_WAIT=1, M_STOP=2 };
inline const char* mode_name(int m){return m==M_RAMP?"ramp":m==M_WAIT?"wait":m==M_STOP?"stop":"?";}
inline int mode_of(const char* s){return !std::strcmp(s,"ramp")?M_RAMP:!std::strcmp(s,"wait")?M_WAIT:!std::strcmp(s,"stop")?M_STOP:-1;}
constexpr int32_t kUncMinMd=50,kUncMaxMd=5000,kUncDefaultMd=500;
constexpr int32_t kNPauseMax=1000,kNPauseDefault=20;
struct Settings {
    int mode=M_RAMP;
    int32_t unc_md=kUncDefaultMd;
    int32_t npause=kNPauseDefault;
    bool valid() const {return mode>=M_RAMP && mode<=M_STOP && unc_md>=kUncMinMd && unc_md<=kUncMaxMd && npause>=0 && npause<=kNPauseMax;}
};
constexpr const char* kKeyMode="es_mode";
constexpr const char* kKeyUnc="es_unc";
constexpr const char* kKeyNPause="es_npause";
enum Stored : int { ST_NONE=0, ST_OK=1, ST_BAD=2 };
// Nothing stored: the defaults (ST_NONE). A value out of range: the defaults (ST_BAD); a cut-short store never switches the
// pause off (stop) by accident. Each key alone may be missing (its default).
inline int load(SettingGet get,Settings& out) {
    out=Settings{};
    if(!get)return ST_NONE;
    Settings s;int32_t v=0;bool any=false;
    if(get(kKeyMode,&v)){s.mode=int(v);any=true;}
    if(get(kKeyUnc,&v)){s.unc_md=v;any=true;}
    if(get(kKeyNPause,&v)){s.npause=v;any=true;}
    if(!any)return ST_NONE;
    if(!s.valid())return ST_BAD;
    out=s;return ST_OK;
}
inline bool save(SettingSet set,const Settings& s) {
    return set && s.valid() && set(kKeyMode,s.mode) && set(kKeyUnc,s.unc_md) && set(kKeyNPause,s.npause);
}

// COM:BUILD? capability tag of build 47.
constexpr const char* kR14Build47Tag=" estop_pause=1";

// ---- Timing of the hardware path (BUILD47.md 1.3; the numbers a rig measurement must confirm) ----
// kGateLeadUs: how long before GPIO21 reads 1 the gate can already be closed. Same RC node (R1 10k + R60 1k, C36 100 nF:
// tau 1.1 ms, +-15 %): U12's Schmitt input (VT+ about 1.3..2.0 V at 3.3 V) is crossed 0.55..1.02 ms after the loop opens,
// GPIO21 (VIH guaranteed only at 0.75 VDD = 2.475 V, VIL 0.825 V) 0.32..1.52 ms after: the gate leads by at most 0.97 ms at
// nominal tau, 1.12 ms at +15 %. 1200 us is the design bound. The MCU may also see it first (by up to 0.9 ms): then its own
// inhibit (GPIO47 -> U12) closes the gate, which t_stop + kGateLagUs covers.
constexpr int64_t kGateLeadUs=1200;
// kGateLagUs: from the inhibit write (GPIO47 high) to the line drivers tri-stated: U12 + U13 MR#->RESET# + U14 + U41 + U11
// CLR#->Q + AM26LS31 G->Z. Logic propagation is tens of ns; the TPS389001 manual-reset path is the slow part (sub-us class).
// 20 us is a generous design bound.
constexpr int64_t kGateLagUs=20;
// Release: the input must read released (loop closed) for kDebounceUs without a break, then kSettleUs more (contact bounce,
// the supervisor's CT delay, the operator's hands off the button) before the gate is armed again.
constexpr uint64_t kDebounceUs=200000;
constexpr uint64_t kSettleUs=1000000;
// The re-arm after the settle: the arming's own times (R14CommissionModel.h SUPERVISOR_WAIT 300 ms, PULSE_WAIT 50 ms).
constexpr uint64_t kSupervisorUs=300000,kPulseWaitUs=50000;
// The engine must be open (its first block linked) this long after the re-arm, else the resume waits (WAIT, OPEN_FAILED).
constexpr uint64_t kReopenUs=1500000;

// One block as the engine played it: the earliest start and the latest end of its slot, its pulses per axis.
struct Played { int64_t t0=0,t1=0; uint16_t pos[kAxes]={},neg[kAxes]={}; };
// What one E-stop hard stop did to the books of one session (signed counts, the engine's count direction).
struct Cut {
    bool have=false;
    int64_t t_ok=0,t_stop=0;       // the last service that read the input released; the inhibit write
    int64_t lead=kGateLeadUs;      // kGateLeadUs when the E-stop input read asserted at the stop; 0 for a stop of the board's own
    int32_t amb_pos[kAxes]={},amb_neg[kAxes]={},tail[kAxes]={};
    uint32_t blocks_amb=0,blocks_tail=0;
    int64_t lo() const {return t_ok-lead;}
    int64_t hi() const {return t_stop+kGateLagUs;}
    void add(const Played& b) {
        if(b.t1<=lo())return;                                   // delivered
        if(b.t0>=hi()){for(int a=0;a<kAxes;++a)tail[a]+=int32_t(b.pos[a])-int32_t(b.neg[a]);++blocks_tail;return;}
        for(int a=0;a<kAxes;++a){amb_pos[a]+=b.pos[a];amb_neg[a]+=b.neg[a];}
        ++blocks_amb;
    }
    // Pulses booked that did not reach the drive (best estimate) and the bound about it.
    int32_t est(int a) const {return tail[a]+(amb_pos[a]-amb_neg[a])/2;}
    int32_t half(int a) const {return (amb_pos[a]+amb_neg[a]+1)/2;}
};
// The true loss lies in [tail - amb_neg, tail + amb_pos]: |true - est| <= half (the property the tests check).
inline bool within(const Cut& c,int a,int32_t true_lost) {
    const int32_t d=true_lost-c.est(a);
    return d<=c.half(a) && -d<=c.half(a);
}

// ---- The accumulated bound since the last reference ----
struct Books {
    int32_t acc[kAxes]={};          // sum of the per-event bounds, pulses
    int32_t est_sum[kAxes]={};      // sum of the corrections booked off the counts, pulses (report)
    uint32_t pauses_ref=0;          // pauses since the last reference (re-reference by count)
    uint32_t events=0;              // pauses since boot
    void clear_ref(){for(int a=0;a<kAxes;++a){acc[a]=0;est_sum[a]=0;}pauses_ref=0;}
    void add(const Cut& c) {
        for(int a=0;a<kAxes;++a){
            const int64_t s=int64_t(acc[a])+c.half(a);acc[a]=s>INT32_MAX?INT32_MAX:int32_t(s);
            est_sum[a]+=c.est(a);
        }
        ++pauses_ref;++events;
    }
    // The largest bound in milli-degrees of arm at `ppd_milli` pulses per 1000 degrees (gear 1: 1388889, gear 2: 694444).
    int32_t max_md(int64_t ppd_milli) const {
        int64_t m=0;for(int a=0;a<kAxes;++a)if(acc[a]>m)m=acc[a];
        if(ppd_milli<=0)return INT32_MAX;
        const int64_t v=(m*1000000+ppd_milli-1)/ppd_milli;   // ceil(m / ppd * 1000)
        return v>INT32_MAX?INT32_MAX:int32_t(v);
    }
};
// Pulses per 1000 degrees of arm at gear g (R14Gear.h: 500000 encoder counts a turn of the arm, g counts a pulse).
inline int64_t ppd_milli(int gear){return gear==1?1388889:gear==2?694444:0;}

// ---- What a resume does after the re-arm ----
enum Next : int { N_RUN=0, N_REREF=1, N_END=2 };
inline const char* next_name(int n){return n==N_RUN?"RUN":n==N_REREF?"REREF":n==N_END?"END":"?";}
// The decision at the reset: re-reference first when the bound is above the setting or the count of pauses is reached.
inline int decide(const Settings& s,int32_t acc_md,uint32_t pauses_ref) {
    if(acc_md>s.unc_md)return N_REREF;
    if(s.npause>0 && pauses_ref>=uint32_t(s.npause))return N_REREF;
    return N_RUN;
}

// ---- The pause's sub-states (COM:ESTOP? state=) ----
// HELD      the E-stop input reads asserted.
// DEBOUNCE  released, not yet kDebounceUs without a break.
// SETTLE    released and debounced; kSettleUs before the re-arm.
// WAIT      released and settled; waiting for COM:ESTOP RESUME (mode wait, or a resume that failed: reason).
enum Sub : int { P_HELD=0, P_DEBOUNCE=1, P_SETTLE=2, P_WAIT=3 };
inline const char* sub_name(int s){static const char* const n[]={"HELD","DEBOUNCE","SETTLE","WAIT"};return s>=0 && s<=P_WAIT?n[s]:"?";}
// The release watch of the input (one step a pass). Returns the sub-state after this pass.
struct Release {
    int sub=P_HELD; uint64_t t=0;
    void hold(){sub=P_HELD;t=0;}
    int step(uint64_t now,bool estop) {
        if(estop){sub=P_HELD;t=0;return sub;}
        if(sub==P_HELD){sub=P_DEBOUNCE;t=now;}
        if(sub==P_DEBOUNCE && now-t>=kDebounceUs){sub=P_SETTLE;t=now;}
        return sub;
    }
    bool settled(uint64_t now) const {return sub==P_SETTLE && now-t>=kSettleUs;}
};
}
