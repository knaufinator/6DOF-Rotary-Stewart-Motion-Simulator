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
// Build 47b (owner 2026-12-02: "Leaning towards a force homing if you can't keep count exact"): M_REHOME, the DEFAULT: after the
// reset the board re-references all six by itself (the walk home and the short edge seek), then ramps in; no click. M_RAMP resumes
// directly only while the accumulated bound is not above es_unc (default 0: any pause with pulses in flight re-references first).
enum Mode : int { M_RAMP=0, M_WAIT=1, M_STOP=2, M_REHOME=3 };
inline const char* mode_name(int m){return m==M_RAMP?"ramp":m==M_WAIT?"wait":m==M_STOP?"stop":m==M_REHOME?"rehome":"?";}
inline int mode_of(const char* s){return !std::strcmp(s,"ramp")?M_RAMP:!std::strcmp(s,"wait")?M_WAIT:!std::strcmp(s,"stop")?M_STOP:!std::strcmp(s,"rehome")?M_REHOME:-1;}
constexpr int32_t kUncMinMd=0,kUncMaxMd=5000,kUncDefaultMd=0;
constexpr int32_t kNPauseMax=1000,kNPauseDefault=20;
struct Settings {
    int mode=M_REHOME;
    int32_t unc_md=kUncDefaultMd;
    int32_t npause=kNPauseDefault;
    int32_t gate=INT32_MIN;          // es_gate_us: D, the gate's lead over the GPIO21 edge (COM:ESTOP CAL); INT32_MIN: not calibrated
    bool valid() const {return mode>=M_RAMP && mode<=M_REHOME && unc_md>=kUncMinMd && unc_md<=kUncMaxMd && npause>=0 && npause<=kNPauseMax &&
                               (gate==INT32_MIN || (gate>=-1500 && gate<=1500));}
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
    if(get("es_gate",&v)){s.gate=v;any=true;}
    if(!any)return ST_NONE;
    if(!s.valid())return ST_BAD;
    out=s;return ST_OK;
}
inline bool save(SettingSet set,const Settings& s) {
    return set && s.valid() && set(kKeyMode,s.mode) && set(kKeyUnc,s.unc_md) && set(kKeyNPause,s.npause) && set("es_gate",s.gate);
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

// ---- Working backward from the pulse schedule (owner 2026-12-02: "analyze the count left in the buffer and work backward") ----
// The engine knows every pulse it played: a block of 1000 LCD words at 2 MHz plays in its 500 us slot; on lane a it holds c pulses of
// ONE direction (R14StreamModel.h Renderer: a lane's block is never mixed), pulse k rising at word start + floor(k * (1000 - start)
// / c), start in 0..kStartMaxWords (0 for a block that continues the train; the DIR setup and the low after the previous block's last
// pulse otherwise). With the slot known exactly (lo == hi: t1 - t0 == 500 us) each pulse's time is known to within kStartMaxWords
// words; a block whose slot is not known exactly is classed as a whole. Nothing else can play: a revoked block plays nothing (its
// buffer is refilled before the hardware reaches it, kStopFillUs), the LCD FIFO holds words of the block playing only.
// The unknown is when the gate closed (t_gate). Three sources, best first:
//   calibrated  the GPIO21 edge, timestamped by its interrupt (t_edge, entry latency <= kEdgeLatUs), less es_gate_us (D: how long
//               the gate closes before GPIO21 trips, measured on this board by COM:ESTOP CAL), +- kGateTolUs;
//   edge only   [t_edge - kEdgeLatUs - kGateLeadUs, t_stop + kGateLagUs] (D unknown: the worst lead of the RC / threshold analysis);
//   polled      [t_ok - kGateLeadUs, t_stop + kGateLagUs] (no edge timestamp: build 47 before the owner's question).
// Lost (signed) = the pulses scheduled after t_gate, up to the stop. Per lane, pulse by pulse: surely before the window: delivered;
// surely after it: lost (tail); else ambiguous. est books the middle of the ambiguous range off, half is the bound.
constexpr int32_t kGateUnset=INT32_MIN;          // es_gate_us not calibrated
constexpr int32_t kGateMinUs=-1500,kGateMaxUs=1500;
constexpr int64_t kGateTolUs=100;                // calibrated D: the edge timestamp (<= 5 us) + the drift of D over temperature and supply + the calibration's own error (<= 30 us)
constexpr int64_t kEdgeLatUs=5;                  // the GPIO interrupt's entry latency bound (the edge is timestamped in the handler)
constexpr int kStartMaxWords=36;                 // a block's first pulse at most this many words in (DIR setup 32 + the minimum low 2 + 2)
constexpr int kPlayedMax=24;                     // the blocks a cut can hold (the ring of 16 + the past ring of 8)
constexpr const char* kKeyGate="es_gate";
// One block as the engine played it: the earliest start and the latest end of its slot, its pulses per axis (one sign per lane).
struct Played { int64_t t0=0,t1=0; uint16_t pos[kAxes]={},neg[kAxes]={}; };
// What the engine hands over at a hard stop: the blocks of the last few ms and the times.
struct Raw {
    bool have=false,pad=false,have_edge=false;
    int64_t t_ok=0,t_stop=0,t_edge=0;
    int n=0;Played b[kPlayedMax];
    void put(const Played& p){if(n<kPlayedMax)b[n++]=p;}
};
// What one E-stop hard stop did to the books of one session (signed counts, the engine's count direction).
struct Cut {
    bool have=false,have_edge=false;
    int64_t t_ok=0,t_stop=0,t_edge=0;  // the last service that read the input released; the inhibit write; the GPIO21 edge (interrupt)
    int64_t lead=kGateLeadUs;      // kGateLeadUs when the E-stop input read asserted at the stop; 0 for a stop of the board's own
    int32_t gate=kGateUnset;       // es_gate_us (D) in force
    int32_t amb_pos[kAxes]={},amb_neg[kAxes]={},tail[kAxes]={};
    int32_t dens[kAxes]={};        // signed pulses per ms of each lane at the window's middle (the calibration's sensitivity)
    uint32_t blocks_amb=0,blocks_tail=0,blocks_split=0;
    int64_t lo() const {
        // The gate never closes later than the board's own inhibit (t_stop): GPIO21 first (D < 0) means the inhibit closes it.
        if(have_edge){const int64_t l=gate!=kGateUnset?t_edge-kEdgeLatUs-gate-kGateTolUs:t_edge-kEdgeLatUs-kGateLeadUs;return l<t_stop?l:t_stop;}
        return t_ok-lead;
    }
    int64_t hi() const {
        const int64_t inh=t_stop+kGateLagUs;
        if(have_edge && gate!=kGateUnset){const int64_t h=t_edge-gate+kGateTolUs;return h<inh?h:inh;}
        return inh;
    }
    int64_t mid() const {return (lo()+hi())/2;}
    // The D this cut books with (the calibration's linearisation point), us.
    int64_t d_used() const {return have_edge?t_edge-mid():0;}
    // Pulses k of c in a block from t0 (exact slot) surely before x / surely after x (half-us arithmetic).
    static int32_t before(int64_t t0,int c,int64_t x) {
        // pulse k rises no later than t0 + (kStartMaxWords + k * 1000 / c) / 2 us (word 0.5 us)
        const int64_t n2=(2*(x-t0)-kStartMaxWords-1)*int64_t(c);
        if(n2<=0) return 0;
        const int64_t k=(n2+999)/1000;
        return int32_t(k>c?c:k);
    }
    static int32_t after(int64_t t0,int c,int64_t x) {
        const int64_t n2=(2*(x-t0)+1)*int64_t(c);       // pulse k >= t0 + k * 1000 / c / 2 - 0.5 us
        if(n2<0) return c;
        const int64_t q=n2/1000;                        // pulses 0..q may be at or before x
        const int64_t r=int64_t(c)-1-q;
        return int32_t(r<0?0:r);
    }
    void add(const Played& b) {
        const int64_t L=lo(),H=hi(),M=mid();
        const bool exact=b.t1-b.t0==500;
        bool amb=false,tl=false,split=false;
        for(int a=0;a<kAxes;++a) {
            const int c=b.pos[a]?b.pos[a]:b.neg[a];
            if(!c) continue;
            const int sg=b.pos[a]?1:-1;
            if(M>=b.t0 && M<b.t1) dens[a]+=int32_t(int64_t(int(b.pos[a])-int(b.neg[a]))*1000/(b.t1-b.t0));
            if(b.t1<=L) continue;                                         // delivered
            if(b.t0>=H){tail[a]+=sg*c;tl=true;continue;}                 // surely after: held back
            if(!exact || (b.pos[a] && b.neg[a])){amb_pos[a]+=b.pos[a];amb_neg[a]+=b.neg[a];amb=true;continue;}
            const int32_t d=before(b.t0,c,L),l=after(b.t0,c,H);
            const int32_t m=c-d-l<0?0:c-d-l;
            tail[a]+=sg*l;if(sg>0)amb_pos[a]+=m; else amb_neg[a]+=m;
            split=true;if(m)amb=true;if(l)tl=true;
        }
        if(split)++blocks_split; else if(amb)++blocks_amb; else if(tl)++blocks_tail;
    }
    // Pulses booked that did not reach the drive (best estimate) and the bound about it.
    int32_t est(int a) const {return tail[a]+(amb_pos[a]-amb_neg[a])/2;}
    int32_t half(int a) const {return (amb_pos[a]+amb_neg[a]+1)/2;}
};
inline Cut cut_of(const Raw& r,int32_t gate) {
    Cut c;c.have=r.have;c.have_edge=r.have_edge;c.t_ok=r.t_ok;c.t_stop=r.t_stop;c.t_edge=r.t_edge;c.lead=r.pad?kGateLeadUs:0;c.gate=gate;
    if(!r.pad){c.t_ok=r.t_stop;c.have_edge=false;}   // a stop of the board's own: the gate closed at its inhibit
    for(int i=0;i<r.n;++i)c.add(r.b[i]);
    return c;
}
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
    // The calibration's sums since the reference (COM:ESTOP CAL): per axis the sensitivity S = sum of dens (pulses / ms at each
    // pause's gate estimate) and P = sum of dens * D used (pulses / ms * us). The error the re-reference finds is (S D - P) / 1000.
    int64_t sens[kAxes]={},sensd[kAxes]={};uint32_t edges=0;
    // Per pause with an edge (up to kRecs since the reference): the lane rates at the window's middle, the D it booked with, and
    // e = t_edge - t_stop (the gate closes no later than the board's own inhibit: its effective lead is max(D, e)).
    static constexpr int kRecs=64;
    struct Rec { int16_t dens[kAxes]; int32_t du,e; };
    Rec rec[kRecs];int nrec=0;
    void clear_axis(int a){acc[a]=0;est_sum[a]=0;sens[a]=0;sensd[a]=0;}
    void clear_ref(){for(int a=0;a<kAxes;++a)clear_axis(a);pauses_ref=0;edges=0;nrec=0;}
    void add(const Cut& c) {
        for(int a=0;a<kAxes;++a){
            const int64_t s=int64_t(acc[a])+c.half(a);acc[a]=s>INT32_MAX?INT32_MAX:int32_t(s);
            est_sum[a]+=c.est(a);
            if(c.have_edge){sens[a]+=c.dens[a];sensd[a]+=int64_t(c.dens[a])*c.d_used();}
        }
        if(c.have_edge) {
            ++edges;
            if(nrec<kRecs){Rec& r=rec[nrec++];for(int a=0;a<kAxes;++a){const int32_t d=c.dens[a];r.dens[a]=int16_t(d>32767?32767:d<-32767?-32767:d);}
                           r.du=int32_t(c.d_used());r.e=int32_t(c.t_edge-c.t_stop);}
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
// The calibration (COM:ESTOP CAL, at the re-reference): err[a] = the believed count of axis a at the true home (edge + offset),
// i.e. believed - true = the sum over the pauses of (lost - est). Per pause the gate closed at min(t_edge - D, t_stop), so its error
// on lane a is dens_a * (max(D, e) - D_used) / 1000. D is found by a scan over kGateMinUs..kGateMaxUs (5 us) minimising the squared
// misfit over the axes; spread: the largest distance of an axis' own best D from it (axes that moved at the pauses). ok: enough motion
// (sum over the axes of S^2 >= kCalMinS2) and the axes agree within kCalSpreadUs.
constexpr int64_t kCalMinS=20,kCalMinS2=4000,kCalSpreadUs=150;
struct Cal { bool ok=false;int64_t d=0,spread=0,s2=0;int axes=0;const char* why="NONE"; };
inline int64_t cal_pred(const Books& b,int a,int64_t d) {   // pulses x 1000 the pauses left on axis a if D were d
    int64_t p=0;for(int i=0;i<b.nrec;++i){const Books::Rec& r=b.rec[i];p+=int64_t(r.dens[a])*((d>r.e?d:int64_t(r.e))-r.du);}return p;
}
inline int64_t cal_best(const Books& b,const int32_t err[kAxes],int axis,int64_t* cost_out=nullptr) {
    int64_t best=0,bc=INT64_MAX;
    for(int64_t d=kGateMinUs;d<=kGateMaxUs;d+=5) {
        int64_t c=0;
        for(int a=0;a<kAxes;++a){if(axis>=0 && a!=axis)continue;const int64_t m=1000*int64_t(err[a])-cal_pred(b,a,d);c+=(m/1000)*(m/1000);}
        if(c<=bc){bc=c;best=d;}   // ties: the largest D (a flat stretch means the board's own inhibit closed the gate first)
    }
    if(cost_out)*cost_out=bc;
    return best;
}
inline Cal calibrate(const Books& b,const int32_t err[kAxes]) {
    Cal r;
    for(int a=0;a<kAxes;++a)r.s2+=b.sens[a]*b.sens[a];
    if(b.nrec<1 || r.s2<kCalMinS2){r.why="NO_MOTION";return r;}
    r.d=cal_best(b,err,-1);
    int64_t smax=0;for(int a=0;a<kAxes;++a){const int64_t m=b.sens[a]<0?-b.sens[a]:b.sens[a];if(m>smax)smax=m;}
    for(int a=0;a<kAxes;++a){
        const int64_t m=b.sens[a]<0?-b.sens[a]:b.sens[a];
        if(m<kCalMinS || 4*m<smax)continue;    // an axis that hardly moved at the pauses tells little about D
        ++r.axes;
        const int64_t da=cal_best(b,err,a),dd=da>r.d?da-r.d:r.d-da;
        if(dd>r.spread)r.spread=dd;
    }
    if(r.spread>kCalSpreadUs){r.why="SPREAD";return r;}
    r.ok=true;return r;
}
// Pulses per 1000 degrees of arm at gear g (R14Gear.h: 500000 encoder counts a turn of the arm, g counts a pulse).
inline int64_t ppd_milli(int gear){return gear==1?1388889:gear==2?694444:0;}

// ---- What a resume does after the re-arm ----
// Build 47c: N_FAST, the fast re-reference (R14FastRef.h) in place of N_REREF when the board allows it at the reset (es_fast_ok).
enum Next : int { N_RUN=0, N_REREF=1, N_END=2, N_FAST=3 };
inline const char* next_name(int n){return n==N_RUN?"RUN":n==N_REREF?"REREF":n==N_END?"END":n==N_FAST?"FAST":"?";}
// The decision at the reset: re-reference first when the bound is above the setting or the count of pauses is reached.
inline int decide(const Settings& s,int32_t acc_md,uint32_t pauses_ref) {
    if(s.mode==M_REHOME)return N_REREF;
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
    uint64_t released_at=0;   // build 47c: when the input last went from asserted to released (the time to following is counted from it)
    void hold(){sub=P_HELD;t=0;}
    int step(uint64_t now,bool estop) {
        if(estop){sub=P_HELD;t=0;return sub;}
        if(sub==P_HELD){sub=P_DEBOUNCE;t=now;released_at=now;}
        if(sub==P_DEBOUNCE && now-t>=kDebounceUs){sub=P_SETTLE;t=now;}
        return sub;
    }
    bool settled(uint64_t now) const {return sub==P_SETTLE && now-t>=kSettleUs;}
};
}
