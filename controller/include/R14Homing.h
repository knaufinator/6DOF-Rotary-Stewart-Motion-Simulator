// Build 37: per-axis homing seek to the Hall sensor and the per-axis home calibration.
//
// Sensor: NJK-5002D, NPN normally closed, one per arm, read as BoardInputs::hall_closed_mask
// (bit n = motor n). Owner and board, 2026-11-27: no magnet = CLOSED = bit 1 (LED on), magnet =
// OPEN = bit 0 (LED off). The sensors are powered from FIELD_12V only (R14:FIELD=1).
// Default plan (owner msg 170): the sensor is mounted AT home. After a power-off the loaded arms
// fall below home, so homing is an UPWARD seek (dir = "up" of that motor) to the closed -> open
// edge; home = that edge (offset 0). Home at 3 / 6 o'clock below a 12 o'clock sensor stays
// possible with a stored offset (msgs 157, 159, 160).
//
// Max steps (owner msg 168): every seek is bounded by a stored per-axis step count, the worst
// case from the fallen low position up to the sensor plus margin. Counted from the seek's start;
// reaching it without the edge stops (controlled deceleration planned to end exactly there) and
// FAULTS (SEEK_MAX_STEPS). A seek that does not find its edge never reverses on its own.
//
// The fine edge is always taken while moving in dir (up), from below:
//   FAST      (default) up at `speed` until the sensor opens (coarse edge). Bounded by the
//             search bound min(travel, max_steps). Started with the sensor open: no motion at all,
//             result START_OPEN (the arm is in the magnet or the sensor is dead; the owner chooses).
//   DOWN      (explicit flag only, for an arm left ABOVE home): DFAST down at `speed` until the sensor
//             opens (enters the magnet from above; started open counts as in it), DTHRU on down until
//             it closes again below the magnet, CLEAR_OUT on down by the backoff, then FAST up as above.
//   STOP1     controlled deceleration past the coarse edge.
//   BACK      down to coarse - backoff; the sensor must read closed there.
//   APPROACH  up at `approach` (slow) until it opens: one fine edge. STOPN decelerates.
//             BACK / APPROACH repeat `reps` times; edge = mean of the fine edges, spread = max - min.
//   RETURN    mode 0 (measure): back to the start count 0, after a found edge only.
//   GOHOME    mode 1 (sensor reference): to edge + home_offset, where the caller re-zeroes the axis.
//             Build 37b (owner 2026-11-29): GOHOME moves at `approach` (slow), not `speed`, so the final
//             fine-tune move from the edge to edge + offset is a slow ramp. Same bounds and checks.
//   SETTLE    rest kSettleUs at the end target, then DONE (the model checks exact counts).
// Any failure stops where it is (deceleration first if moving) and ends with the result named;
// the model turns it into a latched fault. Every commanded position lies inside the search bound
// about the start (and the travel bound).
// Pure: no IO. Shared by the firmware (R14CommissionModel), the plant, host tests and the app's
// simulated board. Integers only.
//
// Build 42 (owner 2026-12-01: "protect against an arm already at or above home, loaded or unloaded").
// CLOSED is ambiguous: below the magnet (a loaded arm that fell) or ABOVE it (an unloaded arm left where
// the game put it, up to the 60 degree LIMIT above home). The start of every seek of a homing=42 board is
// decided by plan_start() from the sensor at the start, the position hint of the axis (Hint, HintKeeper:
// the last known position relative to the fine edge, in RAM while the PCB stays on and in NVS from the
// last rest) and the owner's BELOW confirmation. Decision table (docs/HOMING42_START.md):
//   DOWN flag (owner: above)            -> down first as build 37 (bounds as today), up re-find bounded.
//   OPEN (in the magnet)                -> down through it, CLEAR_OUT, up re-find; no flag needed.
//                                          hint below the edge: refused (HINT_BELOW_BUT_OPEN).
//   CLOSED + BELOW (owner: below)       -> up as today (max steps), hint ignored.
//   CLOSED + hint below / at the edge   -> up, bounded by the distance to the edge / home + margin.
//   CLOSED + hint above the edge        -> down first, bounded by the hint + margin, never above the start.
//   CLOSED + hint was in the magnet     -> refused (HINT_LEFT_MAGNET): the arm moved, which way unknown.
//   CLOSED + no hint / stale / gear     -> refused, no motion (CLOSED_NO_HINT / CLOSED_HINT_STALE / CLOSED_HINT_GEAR).
// After any pass down through the magnet the up search ends kRefindMd above where the sensor closed again
// (REFIND_LOST past it), so no down path can carry an arm far above the magnet.
// Build 42b (owner 2026-12-01, "at most 5-10 degree"): without the owner's ABOVE no start drives an arm down more than
// kDownCeilMd: OPEN and an unconfirmed DOWN go down at most down_cap() (OPEN_NOT_CLEARED / DOWN_CAP there), an "above"
// hint whose way down exceeds the ceiling is refused ABOVE_NEEDS_CONFIRM, every other row is bounded down by the ceiling.
// Torque-drop homing (COM:SEEK6 ... DROP <ms>) lives in R14Commission.cpp. Table: docs/HOMING42_START.md. A sensor that changes
// between the plan and the first tick ends the seek with no motion (START_CHANGED). make_params alone
// (builds 37-41) keeps every old behaviour: guard off, symmetric bounds.
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <climits>
// Build 47c (owner 2026-12-02: the home is found from the LOWER edge of the Hall pass, only coming upward): host / debug builds assert that
// every fine edge the seek accepts was first seen on an upward motion (APPROACH). The firmware build (ESP_PLATFORM / NDEBUG) compiles it
// out: the stage logic below already guarantees it (APPROACH is entered only from BACK, at rest below the coarse edge, sensor closed).
#if !defined(ESP_PLATFORM) && !defined(NDEBUG)
#include <cassert>
#define R14_HOME_ASSERT(c) assert(c)
#else
#define R14_HOME_ASSERT(c) ((void)0)
#endif

namespace r14home {
constexpr int kAxes=6;
// COM:SEEK bounds, in command units (milli-degrees, milli-degrees per second, seconds).
constexpr int32_t kSpeedMinMdps=100,kSpeedMaxMdps=20000;        // 0.1 .. 20 deg/s
constexpr int32_t kApproachMinMdps=50,kApproachMaxMdps=2000;    // 0.05 .. 2 deg/s, and <= speed
constexpr int32_t kTravelMinMd=1000,kTravelMaxMd=270000;        // 1 .. 270 deg (FAR); <= LIMIT otherwise
constexpr int32_t kTimeoutMinS=5,kTimeoutMaxS=900;
constexpr int kRepsMin=1,kRepsMax=5;
// Fixed motion constants.
constexpr int32_t kAccelMdps2=20000;       // 20 deg/s^2: 20 deg/s stops in 10 deg, 5 deg/s in 0.625 deg
constexpr int32_t kBackoffMd=3000;         // 3 deg below the coarse edge for each slow approach
constexpr int kDebounce=2;                 // samples in a row for a Hall state
constexpr uint64_t kSettleUs=50000;
constexpr uint64_t kMaxDtUs=5000;          // a longer gap between ticks is taken as this
constexpr int32_t kCreepCps=50;            // least speed near a target (no endless approach)
constexpr int32_t kOffsetMaxMd=270000;     // |home offset| bound
constexpr int32_t kMaxStepsMaxMd=270000;   // max steps bound (degrees of arm)

// Milli-degrees (or milli-degrees per second) to counts at gear g (1 or 2): 500000 encoder
// counts a turn of the arm, `g` encoder counts a pulse. Truncates toward 0.
inline int64_t md_counts(int64_t md,int gear){return md*500000/(int64_t(360000)*(gear==1?1:2));}

// ---- strict integer tokens ----
inline bool tok_int(const char*& p,int64_t& v,int64_t lo,int64_t hi) {
    while(*p==' ')++p;
    const char* s=p;if(*s=='+' || *s=='-')++s;
    if(*s<'0' || *s>'9')return false;
    errno=0;char* end=nullptr;const long long n=std::strtoll(p,&end,10);
    if(errno || end==p || (*end && *end!=' ') || n<lo || n>hi)return false;
    v=n;p=end;return true;
}
inline bool tok_word(const char*& p,const char* w) {
    const char* q=p;while(*q==' ')++q;
    const size_t n=std::strlen(w);
    if(std::strncmp(q,w,n) || (q[n] && q[n]!=' '))return false;
    p=q+n;return true;
}
inline bool tok_end(const char* p){while(*p==' ')++p;return !*p;}

// ---- the request, in command units ----
// COM:SEEK <token> <arm_id> <axis 0-5> <dir +1|-1> <mode 0|1> <speed_mdps> <approach_mdps>
//          <travel_md> <reps 1-5> <timeout_s> [FAR] [DOWN]
// dir: the "up" of the motor (the side the fine edge is taken from). mode 0 measure (ends at the
// start), mode 1 sensor reference (ends at edge + stored offset). FAR: travel past the game LIMIT,
// this command only. DOWN: the first pass goes down (arm above home), this command only.
// Build 42: [BELOW] last: the owner asserts the arm is below home (not with DOWN).
// Build 42b: [ABOVE] before BELOW: the owner asserts the arm is above home and may be driven down past the 10 degree
// cap (DOWN keeps its build-37 meaning only with ABOVE). Order FAR DOWN ABOVE BELOW; ABOVE with BELOW is malformed.
struct Request {
    int32_t axis=0,dir=1,mode=0,speed=0,approach=0,travel=0,reps=1,timeout_s=0;
    bool beyond=false;   // FAR (not "far": <windows.h> defines it as a macro)
    bool down=false;
    bool below=false;    // build 42: BELOW
    bool above=false;    // build 42b: ABOVE
};
// The part after token and arm id. FAR before DOWN before ABOVE before BELOW; DOWN or ABOVE with BELOW is malformed.
inline bool parse_tail(const char* p,Request& r) {
    int64_t v[8];
    static const int64_t lo[8]={0,-1,0,kSpeedMinMdps,kApproachMinMdps,kTravelMinMd,kRepsMin,kTimeoutMinS};
    static const int64_t hi[8]={kAxes-1,1,1,kSpeedMaxMdps,kApproachMaxMdps,kTravelMaxMd,kRepsMax,kTimeoutMaxS};
    for(int i=0;i<8;++i)if(!tok_int(p,v[i],lo[i],hi[i]))return false;
    if(v[1]==0 || v[4]>v[3])return false;
    Request q;q.axis=int32_t(v[0]);q.dir=int32_t(v[1]);q.mode=int32_t(v[2]);q.speed=int32_t(v[3]);
    q.approach=int32_t(v[4]);q.travel=int32_t(v[5]);q.reps=int32_t(v[6]);q.timeout_s=int32_t(v[7]);
    if(tok_word(p,"FAR"))q.beyond=true;
    if(tok_word(p,"DOWN"))q.down=true;
    if(tok_word(p,"ABOVE"))q.above=true;
    if(tok_word(p,"BELOW"))q.below=true;
    if(!tok_end(p) || (q.down && q.below) || (q.above && q.below))return false;
    r=q;return true;
}

// ---- per-axis calibration (NVS) ----
// offset: counts from the fine edge to home, at `gear`. 0 = home at the sensor edge (default).
// dir: the seek direction toward the sensor ("up"). clock: where home is, a label for the owner
// (0 = at the sensor, or 12, 3, 6 o'clock); the offset is what moves the arm.
// max_steps: the seek bound of the axis in counts at `gear` (0 = not set: no seek on the axis).
struct AxisCal { bool set=false; int32_t offset=0; int32_t dir=1; int32_t clock=0; };
struct Cal {
    int32_t gear=0;    // the gear every set value was given at; 0 = nothing set
    AxisCal ax[kAxes];
    int32_t max_steps[kAxes]={};
    bool any() const {for(int i=0;i<kAxes;++i)if(ax[i].set || max_steps[i])return true;return false;}
    uint8_t mask() const {uint8_t m=0;for(int i=0;i<kAxes;++i)if(ax[i].set)m|=uint8_t(1u<<i);return m;}
    uint8_t max_mask() const {uint8_t m=0;for(int i=0;i<kAxes;++i)if(max_steps[i])m|=uint8_t(1u<<i);return m;}
    static bool clock_ok(int32_t c){return c==0 || c==12 || c==3 || c==6;}
    bool valid() const {
        if(!any())return gear==0 || gear==1 || gear==2;
        if(gear!=1 && gear!=2)return false;
        const int64_t m=md_counts(kOffsetMaxMd,int(gear)),x=md_counts(kMaxStepsMaxMd,int(gear));
        for(int i=0;i<kAxes;++i) {
            const AxisCal& a=ax[i];
            if(a.set && ((a.dir!=1 && a.dir!=-1) || !clock_ok(a.clock) || a.offset>m || a.offset< -m))return false;
            if(!a.set && (a.offset!=0))return false;
            if(max_steps[i]<0 || max_steps[i]>x)return false;
        }
        return true;
    }
    bool operator==(const Cal& o) const {
        if(mask()!=o.mask() || max_mask()!=o.max_mask() || (any() && gear!=o.gear))return false;
        for(int i=0;i<kAxes;++i) {
            if(ax[i].set && (ax[i].offset!=o.ax[i].offset || ax[i].dir!=o.ax[i].dir || ax[i].clock!=o.ax[i].clock))return false;
            if(max_steps[i]!=o.max_steps[i])return false;
        }
        return true;
    }
};
using Get=bool(*)(const char* key,int32_t* value);
using Set=bool(*)(const char* key,int32_t value);
enum Stored : int { NONE=0, OK=1, BAD=2 };
constexpr const char* kOkKey="hm_ok";       // 0 written first, 1 last; kSavedEmpty: saved with nothing set
constexpr const char* kGearKey="hm_gear";
constexpr int32_t kSavedEmpty=2;
constexpr int kKeys=2+3*kAxes;              // 20 keys
inline const char* off_key(int i){static const char* const k[kAxes]={"hm_off0","hm_off1","hm_off2","hm_off3","hm_off4","hm_off5"};return k[i];}
inline const char* dc_key(int i){static const char* const k[kAxes]={"hm_dc0","hm_dc1","hm_dc2","hm_dc3","hm_dc4","hm_dc5"};return k[i];}
inline const char* max_key(int i){static const char* const k[kAxes]={"hm_max0","hm_max1","hm_max2","hm_max3","hm_max4","hm_max5"};return k[i];}
// dir and clock in one value: 0 = axis not set; otherwise 1000 + clock*10 + (dir>0 ? 1 : 2).
inline int32_t pack_dc(const AxisCal& a){return a.set?1000+a.clock*10+(a.dir>0?1:2):0;}
inline bool unpack_dc(int32_t v,AxisCal& a) {
    if(v==0){a=AxisCal{};return true;}
    if(v<1000 || v>1999)return false;
    const int32_t c=(v-1000)/10,d=v%10;
    if(!Cal::clock_ok(c) || (d!=1 && d!=2))return false;
    a.set=true;a.clock=c;a.dir=d==1?1:-1;return true;
}
inline int load(Get get,Cal& c) {
    c=Cal{};int32_t ok=0;
    if(!get || !get(kOkKey,&ok))return NONE;
    if(ok==kSavedEmpty)return NONE;
    if(ok!=1)return BAD;
    Cal r;int32_t v=0;
    if(!get(kGearKey,&r.gear))return BAD;
    for(int i=0;i<kAxes;++i) {
        if(!get(dc_key(i),&v) || !unpack_dc(v,r.ax[i]))return BAD;
        if(!get(off_key(i),&r.ax[i].offset))return BAD;
        if(!get(max_key(i),&r.max_steps[i]))return BAD;
    }
    if(!r.any() || !r.valid())return BAD;
    c=r;return OK;
}
inline bool save(Set set,const Cal& c) {
    if(!set || !c.valid() || !set(kOkKey,0))return false;
    if(!c.any())return set(kOkKey,kSavedEmpty);
    if(!set(kGearKey,c.gear))return false;
    for(int i=0;i<kAxes;++i)
        if(!set(dc_key(i),pack_dc(c.ax[i])) || !set(off_key(i),c.ax[i].set?c.ax[i].offset:0) || !set(max_key(i),c.max_steps[i]))return false;
    return set(kOkKey,1);
}
// COM:HOMECAL <axis> <offset_counts> <dir +1|-1> <clock 0|12|3|6>   set the home of an axis
// COM:HOMECAL <axis> OFF                                             clear it (max steps stay)
// COM:HOMECAL <axis> MAX <counts>                                    the seek bound (0 clears)
// COM:HOMECAL SAVE | COM:HOMECAL LOAD
struct CalCmd { int op=0; int32_t axis=0,offset=0,dir=1,clock=0,max=0; };   // op 0 set, 1 off, 2 save, 3 load, 4 max
inline bool parse_cal(const char* p,CalCmd& c) {
    CalCmd q;
    if(tok_word(p,"SAVE")){q.op=2;if(!tok_end(p))return false;c=q;return true;}
    if(tok_word(p,"LOAD")){q.op=3;if(!tok_end(p))return false;c=q;return true;}
    int64_t v=0;
    if(!tok_int(p,v,0,kAxes-1))return false;
    q.axis=int32_t(v);
    if(tok_word(p,"OFF")){q.op=1;if(!tok_end(p))return false;c=q;return true;}
    if(tok_word(p,"MAX")) {
        if(!tok_int(p,v,0,md_counts(kMaxStepsMaxMd,1)) || !tok_end(p))return false;
        q.op=4;q.max=int32_t(v);c=q;return true;
    }
    // The bound at gear 1 (the larger count); the gear in force bounds it again when applied.
    if(!tok_int(p,v,-md_counts(kOffsetMaxMd,1),md_counts(kOffsetMaxMd,1)))return false;
    q.offset=int32_t(v);
    if(!tok_int(p,v,-1,1) || v==0)return false;
    q.dir=int32_t(v);
    if(!tok_int(p,v,0,12) || !Cal::clock_ok(int32_t(v)))return false;
    q.clock=int32_t(v);
    if(!tok_end(p))return false;
    c=q;return true;
}
// Applies a set / off / max to the calibration in RAM. nullptr when taken, else the refusal.
inline const char* apply_cal(Cal& cal,const CalCmd& c,int gear) {
    if(gear!=1 && gear!=2)return "GEAR_INVALID";
    Cal n=cal;
    if(c.op==1) {
        n.ax[c.axis]=AxisCal{};
        if(!n.any())n.gear=0;
        cal=n;return nullptr;
    }
    if(c.op!=0 && c.op!=4)return "BAD_OP";
    if(n.any() && n.gear!=gear) {
        bool other=false;
        for(int i=0;i<kAxes;++i)if(i!=c.axis && (n.ax[i].set || n.max_steps[i]))other=true;
        if(c.op==0 && n.max_steps[c.axis])other=true;
        if(c.op==4 && n.ax[c.axis].set)other=true;
        if(other)return "CAL_GEAR_DIFFERS";
    }
    if(c.op==4) {
        if(c.max<0 || c.max>md_counts(kMaxStepsMaxMd,gear))return "MAX_RANGE";
        n.max_steps[c.axis]=c.max;
    } else {
        const int64_t m=md_counts(kOffsetMaxMd,gear);
        if(c.offset>m || c.offset< -m)return "OFFSET_RANGE";
        n.ax[c.axis].set=true;n.ax[c.axis].offset=c.offset;n.ax[c.axis].dir=c.dir;n.ax[c.axis].clock=c.clock;
    }
    n.gear=n.any()?gear:0;
    if(!n.valid())return "CAL_INVALID";
    cal=n;return nullptr;
}

// ---- the seek in counts ----
struct Params {
    int axis=0,dir=1,mode=0,reps=1; bool beyond=false,down=false;
    int32_t speed=0,approach=0,accel=0;     // counts/s, counts/s^2
    int32_t travel=0,backoff=0;             // counts
    int32_t max_steps=0;                    // counts: the search bound from the start
    int32_t bound=0;                        // min(travel, max_steps)
    int32_t home_offset=0;                  // mode 1
    uint64_t timeout_us=0;
    // Build 42. Every commanded position u (counts from the start, + = up) lies in [-dn_bound, up_bound];
    // make_params sets both to bound (the symmetric bound of builds 37-41). up_hint / dn_hint: that bound
    // came from the hint (reaching it is HINT_BOUND). guard: a homing=42 start (plan_start): the sensor at
    // the first tick must read start_closed, an OPEN start goes down through the magnet, and refind
    // bounds the up search after a down pass to refind_counts above where the sensor closed again.
    int32_t up_bound=0,dn_bound=0;
    bool up_hint=false,dn_hint=false,guard=false,start_closed=false,refind=false,below=false,above=false;
    // Build 42b: dn_cap: the down bound is the unconfirmed cap (reaching it in DFAST is DOWN_CAP, in DTHRU OPEN_NOT_CLEARED).
    // need_dn: the downward travel a refused start would have needed (ABOVE_NEEDS_CONFIRM), counts.
    bool dn_cap=false;int32_t need_dn=0;
    int32_t refind_counts=0;
    int plan=0;                             // PlanRow, for the status lines
    // Outside the bounds about the start by more than slack (the model's hard check behind the Seeker).
    bool outside(int64_t pos,int64_t slack) const {
        const int64_t u=pos*int64_t(dir);
        return u>int64_t(up_bound)+slack || u< -int64_t(dn_bound)-slack;
    }
    // The fault name of the hard check: the bound that was passed.
    const char* outside_reason(int64_t pos) const {
        const bool up=pos*int64_t(dir)>0;
        if(!up && dn_cap)return "SEEK_DOWN_CAP";
        if(up?up_hint:dn_hint)return "SEEK_HINT_BOUND";
        return max_steps<=travel?"SEEK_MAX_STEPS":"SEEK_TRAVEL_EXCEEDED";
    }
};
// The request at the gear in force, against the travel LIMIT (counts) and the calibration.
// nullptr when it may run, else the refusal.
inline const char* make_params(const Request& r,int gear,int32_t limit_counts,const Cal& cal,Params& out) {
    if(gear!=1 && gear!=2)return "GEAR_INVALID";
    if(r.axis<0 || r.axis>=kAxes || (r.dir!=1 && r.dir!=-1) || (r.mode!=0 && r.mode!=1))return "BAD_REQUEST";
    if(r.speed<kSpeedMinMdps || r.speed>kSpeedMaxMdps || r.approach<kApproachMinMdps || r.approach>kApproachMaxMdps || r.approach>r.speed)return "SPEED_RANGE";
    if(r.travel<kTravelMinMd || r.travel>kTravelMaxMd)return "TRAVEL_RANGE";
    if(r.reps<kRepsMin || r.reps>kRepsMax || r.timeout_s<kTimeoutMinS || r.timeout_s>kTimeoutMaxS)return "BAD_REQUEST";
    Params p;p.axis=r.axis;p.dir=r.dir;p.mode=r.mode;p.reps=r.reps;p.beyond=r.beyond;p.down=r.down;
    p.speed=int32_t(md_counts(r.speed,gear));p.approach=int32_t(md_counts(r.approach,gear));
    p.accel=int32_t(md_counts(kAccelMdps2,gear));
    p.travel=int32_t(md_counts(r.travel,gear));
    p.backoff=int32_t(md_counts(kBackoffMd,gear));
    p.timeout_us=uint64_t(r.timeout_s)*1000000u;
    // Inside the game LIMIT unless FAR is given in this very command.
    if(!r.beyond && p.travel>limit_counts)return "FAR_REQUIRED";
    // The owner's max steps of the axis bound every seek (hard check, msg 168).
    if(!cal.max_steps[r.axis])return "NO_MAX_STEPS";
    if(cal.gear!=gear)return "CAL_GEAR_MISMATCH";
    p.max_steps=cal.max_steps[r.axis];
    p.bound=p.travel<p.max_steps?p.travel:p.max_steps;
    p.up_bound=p.dn_bound=p.bound;p.below=r.below;p.above=r.above;
    if(r.mode==1) {
        const AxisCal& a=cal.ax[r.axis];
        if(!a.set)return "NO_CALIBRATION";
        if(a.dir!=r.dir)return "CAL_DIR_MISMATCH";
        p.home_offset=a.offset;
    }
    out=p;return nullptr;
}

// ---- build 39: the six-axis seek (owner 2026-11-29: "home all of them at exactly the same time") ----
// COM:SEEK6 <token> <arm_id> <mask 1-63> <mode 0|1> <speed_mdps> <approach_mdps> <travel_md> <reps 1-5>
//           <timeout_s> [FAR] [DOWN [<down_mask>]]
// One Seeker per axis of the mask, all stepped in the same pass. Every axis of the mask takes its up
// direction (and, mode 1, its home offset) from its stored calibration, so each one must be set
// (COM:HOMECAL n offset dir clock) and have its max steps. DOWN alone: every axis of the mask goes down
// first; DOWN <m>: the axes of m (inside the mask) only.
// Build 42: [BELOW [<below_mask>]] last. BELOW alone: every axis of the mask not in the down mask; the two
// masks never share an axis (malformed otherwise).
// Build 42b: [ABOVE [<above_mask>]] before BELOW (ABOVE alone: every axis of the mask; must not share an axis with BELOW)
// and [DROP <dwell_ms 1000-10000>] last: torque-drop homing (R14Commission.cpp: release the all-six torque latch, wait,
// every axis CLOSED, energise, then an upward seek of all six as BELOW). DROP takes no DOWN / ABOVE.
constexpr int32_t kDropMinMs=1000,kDropMaxMs=10000;
struct Request6 {
    int32_t mask=0,mode=0,speed=0,approach=0,travel=0,reps=1,timeout_s=0,down_mask=0,below_mask=0;
    int32_t above_mask=0,drop_ms=0;
    bool beyond=false;
};
inline bool parse_tail6(const char* p,Request6& r) {
    int64_t v[7];
    static const int64_t lo[7]={1,0,kSpeedMinMdps,kApproachMinMdps,kTravelMinMd,kRepsMin,kTimeoutMinS};
    static const int64_t hi[7]={63,1,kSpeedMaxMdps,kApproachMaxMdps,kTravelMaxMd,kRepsMax,kTimeoutMaxS};
    for(int i=0;i<7;++i)if(!tok_int(p,v[i],lo[i],hi[i]))return false;
    if(v[3]>v[2])return false;
    Request6 q;q.mask=int32_t(v[0]);q.mode=int32_t(v[1]);q.speed=int32_t(v[2]);q.approach=int32_t(v[3]);
    q.travel=int32_t(v[4]);q.reps=int32_t(v[5]);q.timeout_s=int32_t(v[6]);
    if(tok_word(p,"FAR"))q.beyond=true;
    if(tok_word(p,"DOWN")) {
        // Build 42: a mask only when a number follows (BELOW may follow DOWN).
        int64_t m=0;const char* s=p;
        if(tok_int(s,m,1,63)) {
            if(m&~int64_t(q.mask))return false;
            p=s;q.down_mask=int32_t(m);
        } else q.down_mask=q.mask;
    }
    if(tok_word(p,"ABOVE")) {
        int64_t m=0;const char* s=p;
        if(tok_int(s,m,1,63)){if(m&~int64_t(q.mask))return false;p=s;q.above_mask=int32_t(m);}
        else q.above_mask=q.mask;
    }
    if(tok_word(p,"BELOW")) {
        int64_t m=0;const char* s=p;
        if(tok_int(s,m,1,63)) {
            if((m&~int64_t(q.mask)) || (m&q.down_mask) || (m&q.above_mask))return false;
            p=s;q.below_mask=int32_t(m);
        } else {
            q.below_mask=q.mask&~q.down_mask&~q.above_mask;
            if(!q.below_mask)return false;
        }
    }
    if(tok_word(p,"DROP")) {
        int64_t ms=0;
        if(!tok_int(p,ms,kDropMinMs,kDropMaxMs) || q.down_mask || q.above_mask)return false;
        q.drop_ms=int32_t(ms);
    }
    if(!tok_end(p))return false;
    r=q;return true;
}
// The six Params of a six-axis seek. nullptr when it may run (out[a] valid for every axis of the
// mask), else the refusal and *bad the axis it names (-1 for the request as a whole).
inline const char* make_params6(const Request6& r,int gear,int32_t limit_counts,const Cal& cal,Params out[kAxes],int* bad=nullptr) {
    if(bad)*bad=-1;
    if(r.mask<1 || r.mask>63 || (r.down_mask&~r.mask) || (r.below_mask&~r.mask) || (r.below_mask&r.down_mask) ||
       (r.above_mask&~r.mask) || (r.above_mask&r.below_mask))return "BAD_REQUEST";
    Params tmp[kAxes];
    for(int a=0;a<kAxes;++a) {
        if(!((r.mask>>a)&1))continue;
        if(bad)*bad=a;
        if(!cal.ax[a].set)return "NO_CALIBRATION";
        Request q;q.axis=a;q.dir=cal.ax[a].dir;q.mode=r.mode;q.speed=r.speed;q.approach=r.approach;q.travel=r.travel;
        q.reps=r.reps;q.timeout_s=r.timeout_s;q.beyond=r.beyond;q.down=((r.down_mask>>a)&1)!=0;q.below=((r.below_mask>>a)&1)!=0;q.above=((r.above_mask>>a)&1)!=0;
        if(const char* w=make_params(q,gear,limit_counts,cal,tmp[a]))return w;
    }
    if(bad)*bad=-1;
    for(int a=0;a<kAxes;++a)if((r.mask>>a)&1)out[a]=tmp[a];
    return nullptr;
}

enum Stage : int { IDLE=0, DFAST, DTHRU, CLEAR_OUT, FAST, STOP1, BACK, APPROACH, STOPN, RETURN, GOHOME, SETTLE, STOPF, DONE };
// Build 42 appends HINT_BOUND (a bound set from the hint reached without the edge), REFIND_LOST (no edge
// within kRefindMd above where the sensor closed again after a down pass) and START_CHANGED (the sensor
// at the first tick is not the one the start was planned on; nothing moved).
enum Result : int { R_NONE=0, R_RUNNING, R_OK, R_NO_EDGE, R_MAX_STEPS, R_START_OPEN, R_NO_RECLOSE, R_EDGE_LOST, R_HOME_RANGE, R_FAULT,
                    R_HINT_BOUND, R_REFIND_LOST, R_START_CHANGED,
                    R_OPEN_NOT_CLEARED, R_DOWN_CAP,   // build 42b: an unconfirmed downward pass reached its cap (in / above the magnet)
                    R_COUNT };
inline const char* stage_name(int s) {
    static const char* const n[]={"IDLE","DFAST","DTHRU","CLEAR_OUT","FAST","STOP1","BACK","APPROACH","STOPN","RETURN","GOHOME","SETTLE","STOPF","DONE"};
    return s>=0 && s<=DONE?n[s]:"?";
}
inline const char* result_name(int r) {
    static const char* const n[]={"NONE","RUNNING","OK","NO_EDGE","MAX_STEPS","START_OPEN","NO_RECLOSE","EDGE_LOST","HOME_RANGE","FAULT",
                                  "HINT_BOUND","REFIND_LOST","START_CHANGED","OPEN_NOT_CLEARED","DOWN_CAP"};
    return r>=0 && r<R_COUNT?n[r]:"?";
}
// A result that ends the seek as a latched fault (every failure but START_OPEN, which moved nothing).
inline bool result_faults(int r){return r==R_NO_EDGE || r==R_MAX_STEPS || r==R_NO_RECLOSE || r==R_EDGE_LOST || r==R_HOME_RANGE || r==R_FAULT ||
                                        r==R_HINT_BOUND || r==R_REFIND_LOST || r==R_START_CHANGED || r==R_OPEN_NOT_CLEARED || r==R_DOWN_CAP;}
// The model's latched fault name of a failed result.
inline const char* fault_reason(int r) {
    static const char* const why[]={"SEEK_FAULT","SEEK_FAULT","SEEK_FAULT","SEEK_NO_EDGE","SEEK_MAX_STEPS","SEEK_START_OPEN",
        "SEEK_NO_RECLOSE","SEEK_EDGE_LOST","SEEK_HOME_RANGE","SEEK_FAULT","SEEK_HINT_BOUND","SEEK_REFIND_LOST","SEEK_START_CHANGED",
        "SEEK_OPEN_NOT_CLEARED","SEEK_DOWN_CAP"};
    return r>=0 && r<R_COUNT?why[r]:"SEEK_FAULT";
}
inline int64_t isqrt64(int64_t v) {
    if(v<=0)return 0;
    int64_t x=int64_t(1)<<31;   // >= sqrt(INT64_MAX)
    while(true){const int64_t y=(x+v/x)/2;if(y>=x)break;x=y;}
    while(x*x>v)--x;
    while((x+1)*(x+1)<=v)++x;
    return x;
}

class Seeker {
public:
    Params p;
    int stage=IDLE,result=R_NONE;
    int32_t coarse=0,edge=0,spread=0,home=0,target=0;
    int32_t edges[kRepsMax]={};
    int n=0;
    int32_t peak=0;   // largest |target| commanded
    // Build 42: the highest target commanded, in up counts from the start (u = target * dir).
    int32_t peak_up=0;
    bool have_coarse=false;   // a coarse edge was taken (the hint after a failed seek can be measured from it)
    bool refinding=false;     // the up search after a down pass, bounded by the re-find window
    int32_t reclose=0;        // where the sensor closed again below the magnet (a down pass)
    void begin(const Params& q,uint64_t now) {
        p=q;stage=IDLE;result=R_RUNNING;coarse=edge=spread=home=target=0;n=0;peak=0;peak_up=0;have_coarse=false;refinding=false;reclose=0;
        for(auto& e:edges)e=0;
        x_uc=0;v_mcs=0;goal=0;vmax=0;arrived=true;last=now;closed_run=open_run=0;first_closed=first_open=0;settle_t=0;
    }
    bool running() const {return result!=R_NONE && stage!=DONE;}
    // One tick: pos is the axis' engine count at the sample, closed its Hall bit. Returns the
    // target count for the axis.
    int32_t step(uint64_t now,int32_t pos,bool closed) {
        uint64_t dt=now>last?now-last:0;last=now;
        if(dt>kMaxDtUs)dt=kMaxDtUs;
        if(closed){if(!closed_run++)first_closed=pos;open_run=0;}
        else {if(!open_run++){first_open=pos;first_open_up=v_mcs*p.dir>0;}closed_run=0;}
        const bool is_open=open_run>=kDebounce,is_closed=closed_run>=kDebounce;
        const int64_t up=p.dir,dn=-int64_t(p.dir);
        switch(stage) {
        case IDLE:
            // Build 42: the sensor must read what the start was planned on; otherwise nothing moves.
            if(p.guard && closed!=p.start_closed){result=R_START_CHANGED;stage=DONE;break;}
            if(p.down || (p.guard && !closed)) {     // build 42: an OPEN start goes down through the magnet by itself
                if(closed)go(DFAST,dn*p.dn_bound,p.speed);
                else go(DTHRU,dn*p.dn_bound,p.speed);   // in the magnet already: on down out of it
            } else if(closed)go(FAST,up*p.up_bound,p.speed);
            else {result=R_START_OPEN;stage=DONE;}   // no motion at all
            break;
        case DFAST:
            if(is_open)stage=DTHRU;                  // in the magnet from above; on down through it
            else if(arrived){if(p.dn_cap)fail(R_DOWN_CAP);else fail_bound(false);}   // build 42b: the cap
            break;
        case DTHRU:
            if(is_closed){reclose=first_closed;go(CLEAR_OUT,int64_t(first_closed)+dn*p.backoff,p.speed);}
            else if(arrived){if(p.dn_cap)fail(R_OPEN_NOT_CLEARED);else fail_bound(false);}   // build 42b: still open at the cap
            break;
        case CLEAR_OUT:
            if(arrived) {
                if(!is_closed)fail(R_NO_RECLOSE);
                else if(p.refind){refinding=true;go(FAST,int64_t(reclose)+up*p.refind_counts,p.speed);}   // build 42
                else go(FAST,up*p.up_bound,p.speed);
            }
            break;
        case FAST:
            if(is_open){coarse=first_open;have_coarse=true;stop_here(STOP1);}
            else if(arrived){if(refinding)fail(R_REFIND_LOST);else fail_bound(true);}
            break;
        case STOP1:
            if(arrived)go(BACK,int64_t(coarse)+dn*p.backoff,p.speed);
            break;
        case BACK:
            if(arrived){if(is_closed)go(APPROACH,int64_t(coarse)+up*p.backoff,p.approach);else fail(R_NO_RECLOSE);}
            break;
        case APPROACH:
            if(is_open){R14_HOME_ASSERT(first_open_up);edges[n++]=first_open;stop_here(STOPN);}   // build 47c: the lower edge, moving up
            else if(arrived)fail(R_EDGE_LOST);
            break;
        case STOPN:
            if(arrived) {
                if(n<p.reps)go(BACK,int64_t(coarse)+dn*p.backoff,p.speed);
                else finish();
            }
            break;
        case RETURN: case GOHOME:
            if(arrived){stage=SETTLE;settle_t=now;}
            break;
        case SETTLE:
            if(pos==target && now-settle_t>=kSettleUs)stage=DONE;
            else if(pos!=target)settle_t=now;
            break;
        case STOPF:
            if(arrived && pos==target)stage=DONE;
            break;
        default:break;
        }
        if(stage!=SETTLE && stage!=DONE)motion(dt);
        const int64_t t=x_uc>=0?(x_uc+500000)/1000000:-((-x_uc+500000)/1000000);
        target=int32_t(t);
        const int32_t a=target<0?-target:target;if(a>peak)peak=a;
        const int32_t u=target*p.dir;if(u>peak_up)peak_up=u;
        return target;
    }
    // Build 42: the best estimate of the fine edge (counts from the start) a seek has seen; false if none.
    bool edge_seen(int32_t& e) const {
        if(result==R_OK && n>0){e=edge;return true;}
        if(n>0){int64_t s=0;for(int i=0;i<n;++i)s+=edges[i];e=int32_t(s>=0?(s+n/2)/n:-((-s+n/2)/n));return true;}
        if(have_coarse){e=coarse;return true;}
        return false;
    }
    // Largest change of the target in one tick (counts), for the caller's follow bound.
    int32_t max_tick_step() const {return int32_t(int64_t(p.speed)*int64_t(kMaxDtUs)/1000000)+2;}
private:
    int64_t x_uc=0,v_mcs=0;     // target in micro-counts; velocity in milli-counts/s (signed)
    int32_t goal=0,vmax=0;
    bool arrived=true;
    uint64_t last=0,settle_t=0;
    int closed_run=0,open_run=0;
    int32_t first_closed=0,first_open=0;
    bool first_open_up=false;   // build 47c: the first OPEN sample of the run in hand came while moving up
    // Build 42: inside [-dn_bound, up_bound] in up counts (both = bound before build 42: as then).
    int32_t clip(int64_t g) const {
        int64_t u=g*p.dir;
        if(u>p.up_bound)u=p.up_bound;
        if(u< -int64_t(p.dn_bound))u=-int64_t(p.dn_bound);
        return int32_t(u*p.dir);
    }
    void go(int s,int64_t g,int32_t v){stage=s;goal=clip(g);vmax=v;arrived=false;}
    // Decelerate at accel from the present speed: the goal is the stopping point, rounded away.
    void stop_here(int s) {
        const int64_t v=v_mcs<0?-v_mcs:v_mcs;
        const int sg=v_mcs>0?1:v_mcs<0?-1:0;
        const int64_t d_uc=v*v/(2*int64_t(p.accel));
        const int64_t at=x_uc+sg*d_uc;
        int64_t g;
        if(sg>0)g=at>=0?(at+999999)/1000000:-((-at)/1000000);
        else if(sg<0)g=at>=0?at/1000000:-((-at+999999)/1000000);
        else g=x_uc>=0?(x_uc+500000)/1000000:-((-x_uc+500000)/1000000);
        go(s,g,vmax);
    }
    // At the search bound without the edge: the bound was the max steps or the travel.
    // Build 42: a bound set from the hint is HINT_BOUND (up: moving up, else moving down).
    void fail_bound(bool up){if(up?p.up_hint:p.dn_hint)fail(R_HINT_BOUND);else fail(p.max_steps<=p.travel?R_MAX_STEPS:R_NO_EDGE);}
    // Stop where it is (deceleration first); the model faults on the result. Never reverses.
    void fail(int r){result=r;stop_here(STOPF);}
    void finish() {
        int64_t sum=0;int32_t lo=edges[0],hi=edges[0];
        for(int i=0;i<n;++i){sum+=edges[i];if(edges[i]<lo)lo=edges[i];if(edges[i]>hi)hi=edges[i];}
        edge=int32_t(sum>=0?(sum+n/2)/n:-((-sum+n/2)/n));spread=hi-lo;
        if(p.mode==0){result=R_OK;go(RETURN,0,p.speed);return;}
        const int64_t h=int64_t(edge)+p.home_offset,hu=h*p.dir;
        if(hu>p.up_bound || hu< -int64_t(p.dn_bound)){fail(R_HOME_RANGE);return;}
        home=int32_t(h);result=R_OK;go(GOHOME,h,p.approach);   // build 37b: the last move to home is the slow ramp
    }
    void motion(uint64_t dt) {
        if(arrived)return;
        const int64_t g=int64_t(goal)*1000000,r=g-x_uc;
        if(r==0){v_mcs=0;arrived=true;return;}
        const int sg=r>0?1:-1;const int64_t ra=r>0?r:-r;
        // Speed from which the goal is reached at accel: sqrt(2 a r) counts/s = sqrt(2 a r_uc) milli-counts/s.
        int64_t cap=isqrt64(2*int64_t(p.accel)*ra);
        const int64_t top=int64_t(vmax)*1000,creep=int64_t(vmax<kCreepCps?vmax:kCreepCps)*1000;
        if(cap>top)cap=top;
        if(cap<creep)cap=creep;
        int64_t vs=v_mcs*sg;   // toward the goal
        const int64_t dv=int64_t(p.accel)*int64_t(dt)/1000;
        if(vs<cap){vs+=dv;if(vs>cap)vs=cap;} else vs=cap;
        int64_t st=vs*int64_t(dt)/1000;
        if(st<0)st=0;
        if(st>=ra){x_uc=g;v_mcs=0;arrived=true;return;}
        x_uc+=sg*st;v_mcs=sg*vs;
    }
};

// ======================= Build 42: position hint and start guard =======================
// Margins (milli-degrees of arm). kHintMarginMd: how far past the hinted distance a hint-bounded search
// may go (hint error: an arm that sagged or was nudged, count uncertainty after a hard stop). kHintTolMd:
// a hint within this of the edge counts as below it (up). kRefindMd: the up search after a down pass ends
// this far above where the sensor closed again. kHintSaveMd: a rest save is written only when a hint moved
// by more than this (or its valid / sensor bit / gear changed).
constexpr int32_t kHintMarginMd=10000;   // 10 deg
constexpr int32_t kHintTolMd=1000;       // 1 deg
constexpr int32_t kRefindMd=6000;        // 6 deg (2 x kBackoffMd)
constexpr int32_t kHintSaveMd=1000;      // 1 deg
constexpr uint64_t kHintRestUs=1000000;  // every count and target still this long before a rest save
constexpr uint64_t kHintGapUs=10000000;  // at least this long between two rest saves
// The class (age) of a hint. RAM: taken this boot, no drive power event since. POWER: taken this boot,
// a drive power / alarm event since (a loaded arm may have fallen). NVS: loaded at boot from a rest save.
// STALE: loaded at boot but the store says the axes moved after that save (power lost in motion, or a
// save cut short): shown, never used for a direction.
enum HintClass : int { H_NONE=0, H_RAM=1, H_POWER=2, H_NVS=3, H_STALE=4 };
inline const char* hint_class_name(int c){static const char* const n[]={"NONE","RAM","POWER","NVS","STALE"};return c>=0 && c<=H_STALE?n[c]:"?";}
// e: counts from the fine edge (the sensor's lower edge taken moving up) at `gear`, in the axis' count
// direction (u = e * dir: + above the edge). closed: the Hall bit when the hint was taken.
struct Hint { bool valid=false; int cls=H_NONE; int32_t gear=0; int32_t e=0; bool closed=false; };
inline bool hint_usable(const Hint& h,int gear){return h.valid && h.gear==gear && (h.cls==H_RAM || h.cls==H_POWER || h.cls==H_NVS);}

// The row of the decision table a seek start took (status lines; one letter each in SEEK6 lists).
enum PlanRow : int { PL_TODAY=0, PL_DOWN_FLAG, PL_MAGNET, PL_BELOW, PL_HINT_UP, PL_HINT_DOWN };
inline const char* plan_name(int r) {
    static const char* const n[]={"TODAY","DOWN_FLAG","MAGNET_DOWN","BELOW_CONFIRMED","HINT_BELOW_UP","HINT_ABOVE_DOWN"};
    return r>=0 && r<=PL_HINT_DOWN?n[r]:"?";
}
inline char plan_code(int r){return r>=0 && r<=PL_HINT_DOWN?"TDMBUA"[r]:'?';}

// Build 42b (owner 2026-12-01: "It should not move 110 back, if it's at 6 that would break things, at most 5-10 degree").
// Without the owner's ABOVE no seek drives an arm down by more than kDownCeilMd. The down bound of an OPEN start (and of
// the DOWN flag without ABOVE) is the axis' cap: max(0, home above the edge) + the clear-out backoff + kDownMarginMd,
// at most kDownCeilMd (rig 2026-11-30, from home in the magnet: 4.1..7.7 deg down to clear the lower edge). Every other
// unconfirmed start is bounded down by kDownCeilMd too (BACK and GOHOME stay well inside it).
constexpr int32_t kDownCeilMd=10000;     // 10 deg
constexpr int32_t kDownMarginMd=5000;    // 5 deg (sensor hysteresis / an arm not exactly at home)
// Build 42b: the offset counts on either side of the edge (home above it: the way down out of the magnet; home below it,
// as M2: the last move down to home); the ceiling bounds it all the same.
inline int32_t down_cap(int32_t offset,int dir,int gear) {
    int64_t above=int64_t(offset)*dir;if(above<0)above=-above;
    const int64_t c=above+md_counts(kBackoffMd,gear)+md_counts(kDownMarginMd,gear),ceil=md_counts(kDownCeilMd,gear);
    return int32_t(c>ceil?ceil:c);
}
// The homing=42 start of one axis: p from make_params (p.down = DOWN flag, p.below = BELOW, p.above = ABOVE), closed
// the Hall bit now, h the axis' hint, offset its home offset (0 if not set). nullptr when it may run (p set: guard,
// bounds, plan), else the refusal (nothing moves; p.need_dn the down travel it would have needed, if that was why).
inline const char* plan_start(Params& p,bool closed,const Hint& h,int gear,int32_t offset) {
    p.guard=true;p.start_closed=closed;p.refind=true;p.refind_counts=int32_t(md_counts(kRefindMd,gear));
    const int64_t margin=md_counts(kHintMarginMd,gear),tol=md_counts(kHintTolMd,gear);
    const int64_t ceil=md_counts(kDownCeilMd,gear),dcap=down_cap(offset,p.dir,gear);
    const bool use=hint_usable(h,gear);
    const int64_t eu=int64_t(h.e)*p.dir,hu=(int64_t(h.e)-offset)*p.dir;   // above the edge / above home (up counts)
    const int64_t cap_to=p.bound;
    auto cap=[cap_to](int64_t v)->int32_t{return int32_t(v<0?0:v>cap_to?cap_to:v);};
    auto capped=[&](int64_t v){p.dn_bound=cap(v);p.dn_cap=true;};
    if(p.down) {
        // The owner's DOWN: build 37's meaning (down to max steps) only with ABOVE; otherwise capped.
        p.plan=PL_DOWN_FLAG;if(!p.above)capped(dcap);return nullptr;
    }
    if(!closed) {
        // In the magnet (or a dead / unplugged sensor: OPEN). A hint below the edge cannot be in the magnet.
        if(use && eu< -tol)return "HINT_BELOW_BUT_OPEN";
        p.plan=PL_MAGNET;
        if(p.above){if(use){p.dn_bound=cap((eu>0?eu:0)+margin);p.dn_hint=p.dn_bound<p.bound;}return nullptr;}
        capped(dcap);   // not cleared by the cap: OPEN_NOT_CLEARED, stopped there
        return nullptr;
    }
    if(p.below){p.plan=PL_BELOW;p.dn_bound=cap(ceil);return nullptr;}   // the owner says below: up as builds 37-41
    if(p.above) {
        // The owner says above and may be driven down: with an "above" hint as far as hint + margin, else build 37's DOWN.
        p.down=true;
        if(use && eu>tol){p.plan=PL_HINT_DOWN;p.dn_bound=cap(eu+margin);p.dn_hint=p.dn_bound<p.bound;
            const int64_t lo=eu<hu?eu:hu;p.up_bound=cap(margin-lo);p.up_hint=true;}
        else p.plan=PL_DOWN_FLAG;
        return nullptr;
    }
    if(!h.valid)return "CLOSED_NO_HINT";
    if(h.cls==H_STALE)return "CLOSED_HINT_STALE";
    if(!use)return "CLOSED_HINT_GEAR";
    if(!h.closed)return "HINT_LEFT_MAGNET";             // was in the magnet, is not now: moved, which way unknown
    if(eu<=tol) {
        // Below (or at) the edge: up, far enough for the edge and for home, plus the margin.
        int64_t need=-eu;if(-hu>need)need=-hu;if(need<0)need=0;
        p.up_bound=cap(need+margin);p.up_hint=p.up_bound<p.bound;p.plan=PL_HINT_UP;p.dn_bound=cap(ceil);return nullptr;
    }
    // Above the magnet: down first. Without ABOVE only when the whole way down (hint + clear-out + margin) fits in
    // the ceiling; else refused with the distance.
    const int64_t need=eu+md_counts(kBackoffMd,gear)+md_counts(kDownMarginMd,gear);
    p.need_dn=int32_t(need);
    if(need>ceil)return "ABOVE_NEEDS_CONFIRM";
    p.down=true;p.plan=PL_HINT_DOWN;capped(need);
    const int64_t lo=eu<hu?eu:hu;
    p.up_bound=cap(margin-lo);p.up_hint=true;
    return nullptr;
}
// Every axis of a six-axis seek; all or nothing. *bad the first refused axis, *refused every one, need[] the down
// travel each refused axis would have needed (0 otherwise).
inline const char* plan_start6(Params sp[kAxes],uint8_t mask,uint8_t hall_closed,const Hint h[kAxes],int gear,const Cal& cal,int* bad=nullptr,uint8_t* refused=nullptr,int32_t* need=nullptr) {
    const char* first=nullptr;uint8_t r=0;if(bad)*bad=-1;
    Params tmp[kAxes];
    for(int a=0;a<kAxes;++a) {
        if(need)need[a]=0;
        if(!((mask>>a)&1))continue;
        tmp[a]=sp[a];
        const char* w=plan_start(tmp[a],((hall_closed>>a)&1)!=0,h[a],gear,cal.ax[a].set?cal.ax[a].offset:0);
        if(w){r|=uint8_t(1u<<a);if(need)need[a]=tmp[a].need_dn;if(!first){first=w;if(bad)*bad=a;}}
    }
    if(refused)*refused=r;
    if(first)return first;
    for(int a=0;a<kAxes;++a)if((mask>>a)&1)sp[a]=tmp[a];
    return nullptr;
}// The hint of an axis after a seek that did not re-zero it (pos: its count now, counted from the seek's
// start). An edge seen gives a fresh RAM hint; else a usable hint carried by the counts moved; else none
// (or the old one when nothing moved).
inline Hint hint_after_seek(const Hint& before,const Seeker& k,int32_t pos,bool closed,int gear) {
    Hint h;int32_t e=0;
    if(k.edge_seen(e)){h.valid=true;h.cls=H_RAM;h.gear=gear;h.e=pos-e;h.closed=closed;return h;}
    if(hint_usable(before,gear)){h=before;h.e=before.e+pos;h.closed=closed;return h;}
    if(pos==0)return before;
    return Hint{};
}

// ---- the hint store (NVS) ----
// hn_m: bits 0-5 valid, 8-13 the Hall bit at the save, 16-17 gear, 24-31 = 1 (format). hn_e0..5: e.
// hn_mv: 1 = the axes may have moved since the last rest save (written before any motion from a saved
// rest, and first in every save), 0 = the save is whole and nothing moved since. A board without the
// keys has no hint.
constexpr const char* kHintMaskKey="hn_m";
constexpr const char* kHintMoveKey="hn_mv";
inline const char* hint_key(int i){static const char* const k[kAxes]={"hn_e0","hn_e1","hn_e2","hn_e3","hn_e4","hn_e5"};return k[i];}
constexpr int kHintKeys=8;   // hn_m, hn_mv, hn_e0..5
inline int hint_load(Get get,Hint out[kAxes],bool& moving) {
    for(int i=0;i<kAxes;++i)out[i]=Hint{};
    moving=false;
    int32_t m=0;
    if(!get || !get(kHintMaskKey,&m))return NONE;
    if(((uint32_t(m)>>24)&0xff)!=1)return BAD;
    int32_t mv=1;if(!get(kHintMoveKey,&mv))mv=1;
    const int g=(m>>16)&3;
    if((m&0x3f) && g!=1 && g!=2)return BAD;
    const int64_t lim=md_counts(360000,1);
    Hint t[kAxes];
    for(int i=0;i<kAxes;++i) {
        if(!((m>>i)&1))continue;
        int32_t e=0;
        if(!get(hint_key(i),&e) || e>lim || e< -lim)return BAD;
        t[i].valid=true;t[i].gear=g;t[i].e=e;t[i].closed=((m>>(8+i))&1)!=0;t[i].cls=mv?H_STALE:H_NVS;
    }
    moving=mv!=0;
    for(int i=0;i<kAxes;++i)out[i]=t[i];
    return OK;
}
// Keeps the RAM hints and writes the rest saves. The firmware's poll task (and the app's simulated board)
// calls track() every pass, power_event() on a drive power event, before_motion() right before the step
// engine starts (engine still stopped) and maybe_save() at rest with the engine stopped.
class HintKeeper {
public:
    Hint ram[kAxes],nvs[kAxes];
    bool moving=false;         // the store's hn_mv as last written / read
    int stored=NONE;           // what boot() found: NONE / OK / BAD (BAD is taken as none)
    uint32_t writes=0,fails=0,saves=0,marks=0;
    uint64_t rest_since=0,last_save=0;bool saved_once=false,seen=false;
    int32_t last_pos[kAxes]={},last_tgt[kAxes]={};
    void boot(Get get) {
        *this=HintKeeper{};
        stored=hint_load(get,nvs,moving);
        if(stored!=OK){for(auto& h:nvs)h=Hint{};moving=false;}
        for(int i=0;i<kAxes;++i)ram[i]=nvs[i];
    }
    bool store_holds() const {for(const auto& h:nvs)if(h.valid)return true;return false;}
    // Every pass: the hint of each homed axis follows its count (home = count 0, the edge at -offset).
    void track(uint64_t now,uint8_t homed,const int32_t pos[kAxes],const int32_t tgt[kAxes],uint8_t hall_closed,const Cal& cal,int gear) {
        bool still=seen;
        for(int i=0;i<kAxes;++i) {
            if(pos[i]!=last_pos[i] || tgt[i]!=last_tgt[i] || pos[i]!=tgt[i])still=false;
            last_pos[i]=pos[i];last_tgt[i]=tgt[i];
            if((homed>>i)&1) {
                Hint h;h.valid=true;h.cls=H_RAM;h.gear=gear;h.e=pos[i]+(cal.ax[i].set?cal.ax[i].offset:0);h.closed=((hall_closed>>i)&1)!=0;
                ram[i]=h;
            }
        }
        if(!still)rest_since=now;
        seen=true;
    }
    void power_event(){for(auto& h:ram)if(h.valid && h.cls==H_RAM)h.cls=H_POWER;}
    bool differs() const {
        for(int i=0;i<kAxes;++i) {
            const Hint& a=ram[i];const Hint& b=nvs[i];
            if(a.valid!=b.valid)return true;
            if(!a.valid)continue;
            if(a.gear!=b.gear || a.closed!=b.closed)return true;
            const int64_t d=int64_t(a.e)-b.e,t=md_counts(kHintSaveMd,a.gear);
            if(d>t || d< -t)return true;
        }
        return false;
    }
    // Right before the engine starts from a saved rest: hn_mv = 1 (one write). false: the write failed.
    bool before_motion(Set set) {
        if(moving || !store_holds())return true;
        if(set && set(kHintMoveKey,1)){moving=true;++marks;++writes;return true;}
        ++fails;return false;
    }
    // At rest with the engine stopped: 0 nothing to do, 1 saved, -1 a write failed.
    int maybe_save(uint64_t now,Set set,bool engine_stopped) {
        if(!engine_stopped || !seen || now-rest_since<kHintRestUs)return 0;
        if(saved_once && now-last_save<kHintGapUs)return 0;
        const bool d=differs();
        if(!d && !moving)return 0;
        last_save=now;saved_once=true;
        if(!set){++fails;return -1;}
        auto w=[&](const char* k,int32_t v){if(!set(k,v)){++fails;return false;}++writes;return true;};
        if(d) {
            if(!moving){if(!w(kHintMoveKey,1))return -1;moving=true;}
            int g=0;for(const auto& h:ram)if(h.valid){g=h.gear;break;}
            int32_t m=int32_t(1u<<24)|int32_t(g<<16);
            for(int i=0;i<kAxes;++i) {
                const bool v=ram[i].valid && ram[i].gear==g;
                if(!w(hint_key(i),v?ram[i].e:0))return -1;
                if(v){m|=int32_t(1u<<i);if(ram[i].closed)m|=int32_t(1u<<(8+i));}
            }
            if(!w(kHintMaskKey,m))return -1;
            for(int i=0;i<kAxes;++i){nvs[i]=ram[i];if(nvs[i].valid && nvs[i].gear!=g)nvs[i]=Hint{};}
        }
        if(!w(kHintMoveKey,0))return -1;
        moving=false;++saves;return 1;
    }
};
}
