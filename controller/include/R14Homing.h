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
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <climits>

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
struct Request {
    int32_t axis=0,dir=1,mode=0,speed=0,approach=0,travel=0,reps=1,timeout_s=0;
    bool beyond=false;   // FAR (not "far": <windows.h> defines it as a macro)
    bool down=false;
};
// The part after token and arm id. FAR before DOWN when both are given.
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
    if(!tok_end(p))return false;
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
struct Request6 {
    int32_t mask=0,mode=0,speed=0,approach=0,travel=0,reps=1,timeout_s=0,down_mask=0;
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
        int64_t m=0;const char* s=p;
        if(!tok_end(p)) {
            if(!tok_int(s,m,1,63) || (m&~int64_t(q.mask)))return false;
            p=s;q.down_mask=int32_t(m);
        } else q.down_mask=q.mask;
    }
    if(!tok_end(p))return false;
    r=q;return true;
}
// The six Params of a six-axis seek. nullptr when it may run (out[a] valid for every axis of the
// mask), else the refusal and *bad the axis it names (-1 for the request as a whole).
inline const char* make_params6(const Request6& r,int gear,int32_t limit_counts,const Cal& cal,Params out[kAxes],int* bad=nullptr) {
    if(bad)*bad=-1;
    if(r.mask<1 || r.mask>63 || (r.down_mask&~r.mask))return "BAD_REQUEST";
    Params tmp[kAxes];
    for(int a=0;a<kAxes;++a) {
        if(!((r.mask>>a)&1))continue;
        if(bad)*bad=a;
        if(!cal.ax[a].set)return "NO_CALIBRATION";
        Request q;q.axis=a;q.dir=cal.ax[a].dir;q.mode=r.mode;q.speed=r.speed;q.approach=r.approach;q.travel=r.travel;
        q.reps=r.reps;q.timeout_s=r.timeout_s;q.beyond=r.beyond;q.down=((r.down_mask>>a)&1)!=0;
        if(const char* w=make_params(q,gear,limit_counts,cal,tmp[a]))return w;
    }
    if(bad)*bad=-1;
    for(int a=0;a<kAxes;++a)if((r.mask>>a)&1)out[a]=tmp[a];
    return nullptr;
}

enum Stage : int { IDLE=0, DFAST, DTHRU, CLEAR_OUT, FAST, STOP1, BACK, APPROACH, STOPN, RETURN, GOHOME, SETTLE, STOPF, DONE };
enum Result : int { R_NONE=0, R_RUNNING, R_OK, R_NO_EDGE, R_MAX_STEPS, R_START_OPEN, R_NO_RECLOSE, R_EDGE_LOST, R_HOME_RANGE, R_FAULT };
inline const char* stage_name(int s) {
    static const char* const n[]={"IDLE","DFAST","DTHRU","CLEAR_OUT","FAST","STOP1","BACK","APPROACH","STOPN","RETURN","GOHOME","SETTLE","STOPF","DONE"};
    return s>=0 && s<=DONE?n[s]:"?";
}
inline const char* result_name(int r) {
    static const char* const n[]={"NONE","RUNNING","OK","NO_EDGE","MAX_STEPS","START_OPEN","NO_RECLOSE","EDGE_LOST","HOME_RANGE","FAULT"};
    return r>=0 && r<=R_FAULT?n[r]:"?";
}
// A result that ends the seek as a latched fault (every failure but START_OPEN, which moved nothing).
inline bool result_faults(int r){return r==R_NO_EDGE || r==R_MAX_STEPS || r==R_NO_RECLOSE || r==R_EDGE_LOST || r==R_HOME_RANGE || r==R_FAULT;}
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
    void begin(const Params& q,uint64_t now) {
        p=q;stage=IDLE;result=R_RUNNING;coarse=edge=spread=home=target=0;n=0;peak=0;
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
        else {if(!open_run++)first_open=pos;closed_run=0;}
        const bool is_open=open_run>=kDebounce,is_closed=closed_run>=kDebounce;
        const int64_t up=p.dir,dn=-int64_t(p.dir);
        switch(stage) {
        case IDLE:
            if(p.down) {
                if(closed)go(DFAST,dn*p.bound,p.speed);
                else go(DTHRU,dn*p.bound,p.speed);   // in the magnet already: on down out of it
            } else if(closed)go(FAST,up*p.bound,p.speed);
            else {result=R_START_OPEN;stage=DONE;}   // no motion at all
            break;
        case DFAST:
            if(is_open)stage=DTHRU;                  // in the magnet from above; on down through it
            else if(arrived)fail_bound();
            break;
        case DTHRU:
            if(is_closed)go(CLEAR_OUT,int64_t(first_closed)+dn*p.backoff,p.speed);
            else if(arrived)fail_bound();
            break;
        case CLEAR_OUT:
            if(arrived){if(is_closed)go(FAST,up*p.bound,p.speed);else fail(R_NO_RECLOSE);}
            break;
        case FAST:
            if(is_open){coarse=first_open;stop_here(STOP1);}
            else if(arrived)fail_bound();
            break;
        case STOP1:
            if(arrived)go(BACK,int64_t(coarse)+dn*p.backoff,p.speed);
            break;
        case BACK:
            if(arrived){if(is_closed)go(APPROACH,int64_t(coarse)+up*p.backoff,p.approach);else fail(R_NO_RECLOSE);}
            break;
        case APPROACH:
            if(is_open){edges[n++]=first_open;stop_here(STOPN);}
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
        return target;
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
    int32_t clip(int64_t g) const {return int32_t(g>p.bound?p.bound:g< -int64_t(p.bound)?-p.bound:g);}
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
    void fail_bound(){fail(p.max_steps<=p.travel?R_MAX_STEPS:R_NO_EDGE);}
    // Stop where it is (deceleration first); the model faults on the result. Never reverses.
    void fail(int r){result=r;stop_here(STOPF);}
    void finish() {
        int64_t sum=0;int32_t lo=edges[0],hi=edges[0];
        for(int i=0;i<n;++i){sum+=edges[i];if(edges[i]<lo)lo=edges[i];if(edges[i]>hi)hi=edges[i];}
        edge=int32_t(sum>=0?(sum+n/2)/n:-((-sum+n/2)/n));spread=hi-lo;
        if(p.mode==0){result=R_OK;go(RETURN,0,p.speed);return;}
        const int64_t h=int64_t(edge)+p.home_offset;
        if(h>p.bound || h< -int64_t(p.bound)){fail(R_HOME_RANGE);return;}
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
}
