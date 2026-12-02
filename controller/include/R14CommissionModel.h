#pragma once
#include <cstdint>
#include "R14StreamM0Model.h"
#include "R14Homing.h"
#include "R14EStopPause.h"
#include "R14FastRef.h"
namespace r14 {
// Relative commissioning about an operator-declared reference. Never grants normal
// motion or home. Two motion forms: one finite axis-0 count move per arm (MOVE), and
// host-streamed targets for the referenced axis mask (TRACK), bounded in window and rate.
// POSE is the IK test mode: the host streams a platform pose, the caller runs the filter
// chain and IK, and only the referenced axis mask is driven (R14PoseStage.h).
// A pose run ends gracefully: on host loss or COM:PARK the stage eases home (PARKING), and
// a hard stop with torque and power still good keeps the counts and the reference (HELD).
// FAULT always means the reference is dropped.
class CommissionModel {
public:
    enum Phase { OFF, TORQUE_WAIT, SUPERVISOR_WAIT, PULSE_WAIT, ARMED, MOVING, FAULT, TRACKING, PARKING, HELD, BURST, STREAM,
                 SEEK,     // build 37: the homing seek of one axis (R14Homing.h), 12
                 SEEK6 };  // build 39: the homing seek of the axes of a mask at the same time, 13
    // FIRE: the caller sends the burst (burst_n pulses from the burst source, axis 0), reads
    // the pad counter before and after, and reports through burst_result() in the same tick.
    // STREAM_HALT (build 21): the caller ends the feed of the stream engine in order (what is
    // linked plays out); the engine reports through stream_result() when it has given the pads back.
    // STEP6 (build 28): the way home of a six-axis LIVE run; the caller sets the target of every
    // axis of stream_axes to issued6[a] (STEP sets axis 0 to issued, as ever).
    enum Action { NONE, TORQUE, INHIBIT_RELEASE, ARM_EDGE, RESUME, STEP, STOP, FIRE, STREAM_HALT, STEP6,
                  SEEK_STEP,     // build 37: the caller sets the target of seek_axis to seek_target
                  SEEK6_STEP,    // build 39: the caller sets the target of every axis a of seek6_mask to seek6_target[a]
                  // Build 47 (the E-stop pause, R14EStopPause.h): ESTOP_PAUSE the run is paused (the caller: inhibit, stream
                  // permission off, the pose stage off; the engine's result is booked as a pause, not an end); STREAM_REOPEN the
                  // caller opens a new engine session of the run at the counts the axes hold (stream_reopened() when it runs);
                  // REREF_PLAN the caller plans the re-reference seek (stream_reref_start / stream_reref_refused, same pass);
                  // REREF_STEP the caller sets every axis' target to rr_target[a]; REREF_DONE the caller re-zeroes all six at
                  // their edge + offset (as a SEEK6 rebase), then stream_reref_rebased().
                  ESTOP_PAUSE, STREAM_REOPEN, REREF_PLAN, REREF_STEP, REREF_DONE,
                  // Build 47c (the fast re-reference, R14FastRef.h): FAST_PLAN the caller plans the six arms (stream_fast_start, or
                  // stream_fast_fallback: the build-47 path); FAST_STEP the caller sets every axis' target to ff_target[a]; FAST_DONE the
                  // caller re-zeroes every axis at its lower edge (count = pos - edge - offset), then stream_fast_rebased(); FAST_PAUSE the
                  // E-stop pressed during it: the caller closes the gate, stops engine 0, books the bound, then stream_pause_booked().
                  FAST_PLAN, FAST_STEP, FAST_DONE, FAST_PAUSE };
    struct Inputs {
        bool healthy=false, torque=false, pulse=false;
        int32_t position=0, target=0, pad_count=0; // axis 0
        bool other_axes_zero=true; // every axis 1-5 outside the referenced mask is at 0/0
        int32_t span=0;            // largest |position| or |target| over the masked axes
        int32_t pad_error=0;       // axis-0 engine count outside two bracketing pad reads
        int32_t dir0=0;            // sign the pad counter gives a STEP0 edge now (the DIR0 pad): +1 or -1
        // The parts of healthy, split so a stop can tell an E-stop from a lost supply.
        bool io_ok=false;          // board I/O fresh, engine ready, pad counter readable
        bool estop=false;          // E-stop input asserted
        bool power_ok=false;       // field good, no field fault, 5 V in range
        bool alarm=false;          // any drive alarm
        bool parked=false;         // pose stage is PARKED: gains 0, every driven target 0
        bool moved=false;          // any of six positions or targets differs from the latched stop counts
        bool exact=false;          // all six stop-count uncertainties are 0
        bool dry=false;            // build 21: the dry rule of the stream engine holds (no field supply, E-stop pad high, inhibit asserted)
        // Pad counters of axes 1-5 (rev 11 build 13). pad_axes: bit i set, the STEP pin of axis i
        // is counted. pad_diff: its pin count minus its booked count, one sample. pad_err: its
        // booked count outside two bracketing pad reads, as pad_error is of axis 0.
        uint8_t pad_axes=0;
        int32_t pad_diff[6]={}, pad_err[6]={};
        // Build 28: the booked count and target of every axis (pos6[0] is position, tgt6[0] target).
        int32_t pos6[6]={}, tgt6[6]={};
        // Build 37: the Hall bits of the board sample (BoardInputs::hall_closed_mask; 1 = closed, no magnet).
        uint8_t hall_closed=0;
    };
    static constexpr int kMoveCap=350, kWindow=500;
    // Streamed targets: 15 degrees at 694.4445 pulses/degree is 10417 pulses.
    static constexpr int kTrackWindow=10500, kTrackRateMax=20000, kTrackPadTolerance=64;
    static constexpr uint32_t kTrackIntervalMinMs=5, kTrackIntervalMaxMs=100;
    static constexpr uint64_t kHeartbeatUs=250000, kStepIntervalUs=10000;
    // Build 40 (owner 2026-11-30): homing does not depend on a PC heartbeat. The two seek phases (SEEK, SEEK6) have no
    // host lease (0 = none; COM:BUILD? seek_keep_ms=0, COM:SEEK? / COM:SEEK6? keep_ms=0). A seek ends only by its own
    // completion, its travel bound (HOMECAL max), its timeout, a sensor / drive alarm / field / permission / count fault,
    // the E-stop or COM:STOP. COM:KEEP in a seek is still taken (an older app sends it) and changes nothing. Every
    // other active phase (arming, ARMED, MOVING, TRACKING, PARKING, BURST, STREAM) keeps kHeartbeatUs exactly: the arm
    // that leads into a seek is the same arm as a game's (nothing tells them apart before COM:SEEK / COM:SEEK6).
    static constexpr uint64_t kSeekLeaseUs=0;
    // Build 41 (owner 2026-11-30: "No heartbeat at all even during game, if no telem data then no movement, simple as
    // that"; "the ESP is just left to its own accord and can respond to e-stops in a normal way"): no host lease in ANY
    // phase (kHostLeaseUs 0; COM:BUILD? keep_ms=0). kHeartbeatUs above is the build-40 lease, kept as a name only (the
    // host tests use it as "longer than the old lease"); nothing in the model reads it. Silence now:
    //   arming (TORQUE_WAIT, SUPERVISOR_WAIT, PULSE_WAIT): goes on to ARMED by its own readbacks and timeouts;
    //   ARMED: stays armed, torque on, reference kept, no time limit (no HOST_LOST_DISARMED / HOST_LOST_HELD);
    //   MOVING: the finite move completes (MOVE_TIMEOUT stays its bound); BURST: the run completes (its per-repeat
    //   deadlines stay); PARKING: completes (park_deadline stays);
    //   TRACKING (counts): rests at the last accepted target (the caller's segment ends there) and holds;
    //   TRACKING (pose): no host-lost park (no HOST_LOST_PARKING); the pose stage holds (R14PoseStage.h HOLD);
    //   STREAM (pattern, LIVE, LIVE6): never HOST_SILENT; it ends by COM:STREAM STOP, its own time (TIME_BUDGET:
    //   the pattern's budget or max_s of a LIVE run, a bound on the run), a divergence / cue clip end, or a fault;
    //   SEEK / SEEK6: as build 40.
    // COM:KEEP is still taken (an older app sends it) and changes nothing. Every hard stop is as before.
    static constexpr uint64_t kHostLeaseUs=0;
    // A park must rest at the reference this long; its deadline is out + in/2 + this extra.
    static constexpr uint64_t kParkSettleUs=50000, kParkExtraUs=2000000;
    // 500 kHz burst diagnostic (stage 1d of the 500 kpps plan), axis 0 only. One repeat: one
    // lead step by the engine (it sets DIR), a rest of kBurstLeadUs, the burst of n pulses
    // from the burst source, a rest of kBurstHoldUs at the booked count, the way back to the
    // reference by the engine. Per repeat 2n+2 pulses leave the board, so the period bound
    // keeps the average at or under kBurstAvgMax pulses/s. sym is the number of pulses of one
    // hardware loop pass: n is sym times a loop count of 2..kBurstLoopsMax. Without alt every
    // repeat goes the same way and the count of the engine runs away from the booked one by n
    // per repeat: reps*n stays inside the track window. Integers only.
    // Build 12: n up to 2000 (2.88 degrees of the arm), and the rest at the booked count may be
    // asked longer (hold_ms, kBurstHoldMinMs..kBurstHoldMaxMs; kBurstHoldUs when not given), so
    // the displaced arm can be read from outside. Nothing is stepped in it and every check of
    // the run stays live: the heartbeat, the permissions, the exact counts at rest. A repeat
    // that takes longer than period_ms is followed by the next at once (the average only falls).
    static constexpr int kBurstMax=2000, kBurstRepsMax=10000, kBurstSymMax=40, kBurstLoopsMax=1023, kBurstAvgMax=50000;
    static constexpr uint32_t kBurstPeriodMaxMs=10000, kBurstHoldMinMs=2, kBurstHoldMaxMs=2000;
    static constexpr uint64_t kBurstLeadUs=2000, kBurstHoldUs=2000, kBurstRepTimeoutUs=500000;
    // A lead step at rest with exact counts does not prove DIR: the engine may have put out
    // one pulse more than asked, booked it and stepped it back, which leaves DIR the other way
    // (rev 11 build 9 on the bench: one burst in about 178 counted -200 for +200). The DIR0 pad
    // is read before every burst; if it is the other way the lead is done again (B_BACK: to the
    // reference, then the lead step), at most kBurstLeadTries times a repeat.
    static constexpr uint32_t kBurstLeadTries=8;
    enum BurstStage { B_LEAD, B_SETTLE, B_FIRE, B_HOLD, B_RETURN, B_GAP, B_BACK };
    static bool burst_bounds(int32_t n,uint32_t reps,uint32_t period_ms,uint32_t sym,bool alt,uint32_t hold_ms=kBurstHoldMinMs) {
        if(hold_ms<kBurstHoldMinMs || hold_ms>kBurstHoldMaxMs) return false;
        if(n<1 || n>kBurstMax || reps<1 || reps>uint32_t(kBurstRepsMax) || period_ms<1 || period_ms>kBurstPeriodMaxMs) return false;
        if(sym<1 || sym>uint32_t(kBurstSymMax) || uint32_t(n)%sym || uint32_t(n)/sym<2 || uint32_t(n)/sym>uint32_t(kBurstLoopsMax)) return false;
        if(uint64_t(period_ms)*1000*kBurstAvgMax < uint64_t(2*n+2)*1000000) return false;
        if(!alt && uint64_t(reps)*uint32_t(n)>uint64_t(kTrackWindow-kWindow)) return false;
        return true;
    }
    Phase phase=OFF;
    bool referenced=false;
    uint32_t token=0, arm_id=0;
    int32_t goal=0, issued=0, track_goal=0;
    uint8_t mask=1;
    bool pose_mode=false;
    const char* reason="BOOT_LOCKED";
    bool away=false;        // the arms rest at latched stop counts, not at the reference
    bool inexact=false;     // a stop since the reference left a count uncertainty; sticky
    uint8_t park_kind=0;    // 1 host lost (a pose may rejoin), 2 COM:PARK (it may not)
    uint64_t park_deadline=0, parked_since=0;
    bool torque_seen=false; // torque readback was true at some time under this reference
    uint32_t in_ms=3000, out_ms=3000; // the caller copies the pose-stage ramp times here
    // Burst diagnostic: the run in hand or the last one. burst_done counts repeats that came
    // back to the reference; burst_last is the pad count of the last burst (signed), whatever
    // it was; burst_bad counts bursts whose pad count was not exactly the pulses sent.
    int32_t burst_n=0, burst_dir=1, burst_last=0;
    uint32_t burst_reps=0, burst_done=0, burst_bad=0, burst_sym=0;
    uint32_t burst_relead=0; // leads done again in this run because DIR0 stood the other way
    uint32_t burst_hold_ms=kBurstHoldMinMs; // rest at the booked count before the way back
    bool burst_alt=false;
    BurstStage burst_stage=B_LEAD;
    // Build 13: the axis (1-5) whose pin count ended the run, until the next reference; -1 none.
    // The rules are those of axis 0, per counted axis: in a run the bracket error against
    // kTrackPadTolerance, exact at the end of a park (judged when the rest at home has lasted
    // kParkSettleUs) and on an axis outside the mask. At rest nothing of axes 1-5 is in flight:
    // armed at the reference and in a burst run (axis 0 alone moves) they are exact; at held
    // counts (HELD, armed again there) at most 1 apart, the pulse a hard stop may have cut.
    // Count tracking has no park: at rest at the reference for kParkSettleUs it is judged as
    // the end of a park is.
    int pad_axis=-1;
    // The lowest counted axis among which (1-5) that is further off than limit; 0 if none.
    static int pad_off(const Inputs& in,int32_t limit,bool bracket,uint8_t which=0x3e) {
        for(int i=1;i<6;++i) if((in.pad_axes>>i)&(which>>i)&1) {
            const int32_t v=bracket?in.pad_err[i]:in.pad_diff[i]<0?-in.pad_diff[i]:in.pad_diff[i];
            if(v>limit) return i;
        }
        return 0;
    }
    enum PadRule { PAD_TRACK, PAD_PARK, PAD_REST, PAD_UNMASKED };
    Action pad_fault(int axis,PadRule rule) {
        static const char* const why[4][5]={
            {"TRACK_PAD_MISMATCH_AXIS1","TRACK_PAD_MISMATCH_AXIS2","TRACK_PAD_MISMATCH_AXIS3","TRACK_PAD_MISMATCH_AXIS4","TRACK_PAD_MISMATCH_AXIS5"},
            {"PARK_PAD_RESIDUAL_AXIS1","PARK_PAD_RESIDUAL_AXIS2","PARK_PAD_RESIDUAL_AXIS3","PARK_PAD_RESIDUAL_AXIS4","PARK_PAD_RESIDUAL_AXIS5"},
            {"REST_PAD_MISMATCH_AXIS1","REST_PAD_MISMATCH_AXIS2","REST_PAD_MISMATCH_AXIS3","REST_PAD_MISMATCH_AXIS4","REST_PAD_MISMATCH_AXIS5"},
            {"UNMASKED_PAD_COUNT_AXIS1","UNMASKED_PAD_COUNT_AXIS2","UNMASKED_PAD_COUNT_AXIS3","UNMASKED_PAD_COUNT_AXIS4","UNMASKED_PAD_COUNT_AXIS5"}};
        pad_axis=axis;return fault(why[rule][axis-1]);
    }

    // The caller evaluates in.other_axes_zero against the requested mask, then zeroes
    // axis 0, the pad counter and every masked axis. Also the way out of HELD by hand.
    bool reference(uint32_t value, uint64_t now, const Inputs& in, uint32_t axes=1) {
        if(active() || !value || !axes || axes>63 || !in.healthy || !in.other_axes_zero || in.pulse) return false;
        token=value; referenced=true; phase=OFF; goal=issued=track_goal=0; mask=uint8_t(axes); pose_mode=false;
        away=inexact=torque_seen=false; park_kind=0; pad_axis=-1;
        reason="MANUAL_RELATIVE_REFERENCE"; last_keep=now; return true;
    }
    bool arm(uint32_t value, uint64_t now, const Inputs& in) {
        if(phase!=OFF || away || !referenced || value!=token || !in.healthy ||
           !in.other_axes_zero || in.pulse || in.position!=issued || in.target!=issued ||
           in.pad_count!=issued || in.position < -kWindow || in.position>kWindow) return false;
        if(pad_off(in,0,false)) return false;
        if(mask!=1 && (issued!=0 || in.span!=0)) return false;
        ++arm_id; if(!arm_id) ++arm_id;
        track_goal=0; pose_mode=false; inexact=false; park_kind=0;
        phase=TORQUE_WAIT; entered=last_keep=now; reason="ARMING_ALL_SIX_TORQUE"; return true;
    }
    // Arm again from HELD at the held counts. The caller then clocks torque as for arm().
    // The only motion allowed afterwards is a pose (exact counts only) or a park.
    bool rearm(uint32_t value, uint64_t now, const Inputs& in) {
        if(phase!=HELD || !referenced || value!=token || !in.healthy || !in.io_ok || !in.power_ok ||
           in.alarm || in.estop || !in.torque || in.pulse || in.moved || !in.other_axes_zero) return false;
        if((mask&1) && (int64_t(in.pad_count)-in.position>1 || int64_t(in.position)-in.pad_count>1)) return false;
        if(pad_off(in,1,false)) return false;
        ++arm_id; if(!arm_id) ++arm_id;
        track_goal=0; pose_mode=false; park_kind=0; if(!in.exact) inexact=true;
        phase=TORQUE_WAIT; entered=last_keep=now; reason="REARMING_AT_HELD_COUNTS"; return true;
    }
    bool keep(uint32_t value,uint32_t id,uint64_t now) {
        if(!active() || value!=token || id!=arm_id) return false;
        last_keep=now; return true;
    }
    bool move(uint32_t value,uint32_t id,int count,uint64_t now,const Inputs& in) {
        if(phase!=ARMED || away || mask!=1 || value!=token || id!=arm_id || !count ||
           count < -kMoveCap || count>kMoveCap || !in.healthy || !in.torque || !in.pulse ||
           in.position!=issued || in.target!=issued || in.pad_count!=issued) return false;
        const int64_t candidate=int64_t(issued)+count;
        if(candidate < -kWindow || candidate>kWindow) return false;
        goal=int32_t(candidate); direction=count>0?1:-1;
        next_step=now; deadline=now+uint64_t(count>0?count:-count)*20000+1000000;
        phase=MOVING; last_keep=now; reason="FINITE_MOVE"; return true;
    }
    // One host-streamed common target for the masked axes, relative to the reference.
    // The caller interpolates to it over interval_ms. Each accepted target renews the lease.
    bool track(uint32_t value,uint32_t id,int32_t count,uint32_t interval_ms,uint64_t now,const Inputs& in) {
        if((phase!=ARMED && phase!=TRACKING) || away || value!=token || id!=arm_id ||
           !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero) return false;
        if(interval_ms<kTrackIntervalMinMs || interval_ms>kTrackIntervalMaxMs ||
           count < -kTrackWindow || count>kTrackWindow) return false;
        // Tracking starts only from the untouched reference.
        if(phase==ARMED && (issued!=0 || in.span!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || pad_off(in,0,false))) return false;
        if(pose_mode) return false;
        const int64_t step=int64_t(count)-track_goal, cap=int64_t(kTrackRateMax)*interval_ms/1000;
        if(step>cap || step < -cap) return false;
        if(phase==ARMED) parked_since=0;
        track_goal=count; phase=TRACKING; last_keep=now; reason="TRACKING_HOST_TARGETS"; return true;
    }
    // One host-streamed platform pose for the IK test mode. The caller bounds the IK
    // targets in window and rate and reports the largest one through pose_goal().
    // During a host-lost park an accepted pose rejoins; during a commanded park it only
    // renews the lease. The caller keeps the stage park flag equal to phase==PARKING.
    bool pose(uint32_t value,uint32_t id,uint32_t interval_ms,uint64_t now,const Inputs& in) {
        if((phase!=ARMED && phase!=TRACKING && phase!=PARKING) || value!=token || id!=arm_id ||
           !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero) return false;
        if(interval_ms<kTrackIntervalMinMs || interval_ms>kTrackIntervalMaxMs) return false;
        if(phase==PARKING) {
            last_keep=now;
            if(park_kind==1) {phase=TRACKING;park_kind=0;reason="TRACKING_POSE_IK";}
            return true;
        }
        if(phase==TRACKING && !pose_mode) return false;
        if(phase==ARMED && away) {
            // From held counts the stage cross-fades; that needs the counts known exactly.
            if(inexact || !in.exact || in.moved) return false;
        } else if(phase==ARMED && (issued!=0 || in.span!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || pad_off(in,0,false))) return false;
        pose_mode=true; phase=TRACKING; last_keep=now; reason="TRACKING_POSE_IK"; return true;
    }
    void pose_goal(int32_t count) {if((phase==TRACKING || phase==PARKING) && pose_mode) track_goal=count;}
    // Clean stop: the stage eases home from any pose and later poses do not re-engage.
    // From ARMED the caller starts the stage at the present counts with park set.
    bool park(uint32_t value,uint32_t id,uint64_t now,const Inputs& in) {
        if(value!=token || id!=arm_id) return false;
        if(phase==PARKING) {park_kind=2;last_keep=now;reason="PARKING_ON_COMMAND";return true;}
        if((phase!=ARMED && !(phase==TRACKING && pose_mode)) ||
           !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero) return false;
        if(phase==ARMED && away && in.moved) return false;
        if(phase==ARMED && !away && (issued!=0 || in.span!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || pad_off(in,0,false))) return false;
        pose_mode=true; phase=PARKING; park_kind=2; park_deadline=now+park_budget(); parked_since=0;
        last_keep=now; reason="PARKING_ON_COMMAND"; return true;
    }
    // Clean end that keeps the reference. A tracking run must be back at the reference.
    // Armed at held counts it returns to HELD.
    bool disarm(uint32_t value,uint32_t id,const Inputs& in) {
        if((phase!=ARMED && phase!=TRACKING) || value!=token || id!=arm_id) return false;
        if(phase==ARMED && away) {phase=HELD;reason="DISARMED_HELD";return true;}
        if(phase==TRACKING && (track_goal!=0 || in.span!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || pad_off(in,0,false))) return false;
        phase=OFF; track_goal=0; away=false; reason="DISARMED_REFERENCE_KEPT"; return true;
    }
    // A run of 500 kHz bursts on axis 0. Only from ARMED on axis 0 alone, at the untouched
    // reference, at rest, with torque and pulse permission. The first lead step is the STEP
    // of the next tick. The host heartbeat (keep) must run for the whole of it.
    bool burst(uint32_t value,uint32_t id,int32_t n,uint32_t reps,uint32_t period_ms,uint32_t sym,bool alt,uint64_t now,const Inputs& in,
               uint32_t hold_ms=kBurstHoldMinMs) {
        if(phase!=ARMED || away || mask!=1 || value!=token || id!=arm_id || !in.healthy || !in.torque || !in.pulse ||
           !in.other_axes_zero || issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        if(!burst_bounds(n,reps,period_ms,sym,alt,hold_ms)) return false;
        burst_hold_ms=hold_ms;
        burst_n=n;burst_reps=reps;burst_sym=sym;burst_alt=alt;burst_done=burst_bad=burst_relead=burst_try=0;burst_last=0;burst_dir=1;
        burst_period=uint64_t(period_ms)*1000;
        phase=BURST;last_keep=now;reason="BURST_500K_AXIS0";
        burst_stage=B_GAP;burst_first=true;burst_start=now;burst_deadline=now+kBurstRepTimeoutUs;return true;
    }
    // The pad count of the burst just sent (after minus before; signed by DIR). Exactly the
    // pulses sent: they are booked (the caller adds counted to its axis-0 count, the model to
    // issued). Anything else: fault, nothing booked, burst_last keeps the count.
    Action burst_result(int32_t counted,bool sent,uint64_t now) {
        if(phase!=BURST || burst_stage!=B_FIRE) return fault("BURST_STATE");
        burst_last=counted;
        if(!sent) return fault("BURST_SEND_FAILED");
        if(counted!=burst_dir*burst_n) {++burst_bad;return fault("BURST_COUNT_MISMATCH");}
        // A hold longer than kBurstHoldUs adds itself to the time of this repeat, from here on only.
        burst_deadline+=uint64_t(burst_hold_ms)*1000-kBurstHoldUs;
        issued+=counted;burst_stage=B_HOLD;burst_t=now;return NONE;
    }
    // ---- Build 21: the stream engine ("engine 1") on motor 0 alone (R14StreamM0Model.h) ----
    // S_RUN: engine 1 has STEP0 and DIR0 and plays the pattern; engine 0 is stopped. S_END: an
    // ordered end was asked (STREAM_HALT), what is linked plays out. Then the engine reports
    // (stream_result): booked and pin count must agree exactly; engine 0 has the pads again
    // and walks the booked count home (S_HOME, kStreamHomeStep pulses a tick), and after a
    // rest of kParkSettleUs at 0 with the pin counter at 0 the run ends disarmed with the
    // reference kept (S_SETTLE).
    // Build 22: a hard stop of a stream run (COM:STOP, E-stop, pulse permission lost, at any
    // stage) is a FAULT and drops the reference. The inhibit closes before the engine is
    // revoked, so pulses that were booked and counted on the pin may not have reached the drive;
    // in a pattern that reverses, the net change of the booked count says nothing of how many.
    // Booked == pin then proves the board, not the motor: home is not known any more, the motor
    // stays where it stands, and there is no way home by command (COM:STREAM HOME is gone).
    // The dry way (the spare board: no field supply, inhibit asserted, no reference) runs the
    // same stages with the dry rule in place of the drive permissions.
    // Build 47: S_PAUSE (the E-stop pause: held, released, settling, waiting), S_REARM (the gate armed again: supervisor
    // wait, arm edge, permission readback), S_REOPEN (a new engine session at the counts held), S_REREF (the re-reference
    // seek of all six, after the walk home of S_HOME / S_SETTLE). See the build 47 part below.
    // Build 47c: S_FAST (the fast re-reference after the re-arm, R14FastRef.h).
    enum StreamStage { S_RUN, S_END, S_HOME, S_SETTLE, S_PAUSE, S_REARM, S_REOPEN, S_REREF, S_FAST };
    static constexpr int kStreamHomeStep=20;           // 20 000 pulses/s at the 1 ms tick
    // Build 30, the walk home at the gear in force: 20 a pass at gear 2 (build 29), 40 at gear 1 (the same
    // arm angle a pass). Build 31, the deadline of the walk at both gears: it is paced by the poll pass,
    // not by a pulse rate. The poll task passes every 5-6 ms while engine 0 walks (R14Hardware.cpp: 1 ms
    // only in S_RUN with requests waiting) and takes one step a pass at most, so the walk is about
    // 3300-4000 pps at gear 2 (GATE1 G2). Builds 29 / 30 gave |linked| x 100 us + 2 s at gear 2: 2 ms a
    // pass of 20, short for any end past about 13000 pulses (STREAM_HOME_TIMEOUT part way home, a fault;
    // plant gear2_home_far of build 30). Now: the passes the walk needs (|far| / step, rounded up) x
    // kHomePassUs + 2 s, at both gears. 12 ms a pass is 2x the measured pass and more: at the limit of
    // 60 degrees (41666 / 83333 pulses) that is 2084 passes, 25.0 s + 2 s, for a walk of about 11-13 s.
    // The walk itself (step, pace, every rule on the way) is as built.
    static constexpr uint64_t kHomePassUs=12000;
    static int32_t home_step(){return r14gear::scaled(kStreamHomeStep);}
    static uint64_t home_budget_us(int32_t far){
        const int32_t hs=home_step();const uint64_t m=uint64_t(far<0?-int64_t(far):int64_t(far));
        return (m+uint64_t(hs)-1)/uint64_t(hs)*kHomePassUs+2000000;
    }
    static constexpr uint64_t kStreamEndUs=1000000;    // the engine reports within this of a halt
    r14m0::Params stream_p;
    StreamStage stream_stage=S_RUN;
    bool stream_dry=false;
    // Build 25: a LIVE run (r14m0::LiveGen in place of the pattern): stream_p.limit is its
    // limit, stream_lp the rest. Every rule of a stream run stands as it is; a LIVE run ends
    // only by an ordered end (COM:STREAM STOP, host silence, its time) or a hard stop.
    bool stream_live=false;
    r14m0::LiveParams stream_lp;
    uint32_t live_feeds=0;
    int32_t stream_linked=0, stream_pin=0;
    uint32_t stream_runs=0;
    // Build 28: the lanes of the stream run in hand (1 for every run but a LIVE run with axes != 1),
    // the way home of each, and the books of its end (counted: the lanes pin-counted; bad_axis the
    // lane a refusal of stream_result6 named, -1 none).
    uint8_t stream_axes=1, stream_counted=1;
    int32_t issued6[6]={}, stream_linked6[6]={}, stream_pin6[6]={};
    int stream_bad_axis=-1;
    const char* stream_end="NONE";
    // Only from ARMED on axis 0 alone, referenced, at the untouched reference (booked count,
    // target and pin counter all 0: the position at OPEN is home), at rest, with torque and
    // pulse permission, and with the pattern inside its bounds (r14m0::refusal).
    bool stream(uint32_t value,uint32_t id,const r14m0::Params& p,uint64_t now,const Inputs& in) {
        if(phase!=ARMED || away || mask!=1 || !referenced || value!=token || id!=arm_id || !in.healthy || !in.torque || !in.pulse ||
           !in.other_axes_zero || issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        if(pad_off(in,0,false) || !r14m0::bounds(p)) return false;
        stream_begin(p,false,now); return true;
    }
    // The dry way. Never with a reference standing: a board with drives that were referenced
    // is not a dry board.
    bool stream_dry_start(uint32_t value,const r14m0::Params& p,uint64_t now,const Inputs& in) {
        if((phase!=OFF && phase!=FAULT) || referenced || !value || !in.dry || in.pulse || !in.other_axes_zero ||
           in.position!=0 || in.target!=0 || in.pad_count!=0) return false;
        if(pad_off(in,0,false) || !r14m0::bounds(p)) return false;
        token=value; ++arm_id; if(!arm_id) ++arm_id;
        mask=1; issued=goal=track_goal=0; away=inexact=false; pose_mode=false; pad_axis=-1;
        stream_begin(p,true,now); return true;
    }
    // Build 25: COM:STREAM LIVE, from where stream() starts (the same rules) or the dry way.
    // Build 28: lp.axes must be the referenced mask (1 is build 26c: axis 0 alone). A six-axis
    // run on the motors takes no raw count targets (src 0 with more than one lane), no divergence
    // ceiling off and no canary: those are for the dry board alone (design review, change 1c).
    static bool live_motor_ok(const r14m0::LiveParams& lp) {
        const uint32_t ax=uint32_t(lp.axes);
        if(lp.canary || lp.div_max==0) return false;
        if(lp.src==0 && (ax&(ax-1))) return false;
        return true;
    }
    bool stream_live_start(uint32_t value,uint32_t id,const r14m0::LiveParams& lp,uint64_t now,const Inputs& in) {
        if(phase!=ARMED || away || mask!=uint8_t(lp.axes) || !referenced || value!=token || id!=arm_id || !in.healthy || !in.torque || !in.pulse ||
           !in.other_axes_zero || issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        if(pad_off(in,0,false) || !r14m0::live_bounds(lp) || !live_motor_ok(lp)) return false;
        for(int a=0;a<6;++a) if(in.pos6[a]!=0 || in.tgt6[a]!=0) return false;
        live_begin(lp,false,now); return true;
    }
    bool stream_live_dry_start(uint32_t value,const r14m0::LiveParams& lp,uint64_t now,const Inputs& in) {
        if((phase!=OFF && phase!=FAULT) || referenced || !value || !in.dry || in.pulse || !in.other_axes_zero ||
           in.position!=0 || in.target!=0 || in.pad_count!=0) return false;
        if(pad_off(in,0,false) || !r14m0::live_bounds(lp)) return false;
        for(int a=0;a<6;++a) if(in.pos6[a]!=0 || in.tgt6[a]!=0) return false;
        token=value; ++arm_id; if(!arm_id) ++arm_id;
        mask=uint8_t(lp.axes); issued=goal=track_goal=0; away=inexact=false; pose_mode=false; pad_axis=-1;
        live_begin(lp,true,now); return true;
    }
    // A live target (COM:LT, src 0) or a telemetry frame (COM:RAW, src 1) of the LIVE run in
    // hand: taken only while it runs (S_RUN) with the token and arm of the run. Each one renews
    // the lease as COM:KEEP does. No torque or pulse test here: stream_tick() holds the run to
    // them (or to the dry rule) at every tick, and a lost one is a fault there.
    bool stream_feed(uint32_t value,uint32_t id,int src,uint64_t now) {
        if(phase!=STREAM || !stream_live || stream_stage!=S_RUN || value!=token || id!=arm_id || src!=stream_lp.src) return false;
        last_keep=now; ++live_feeds; return true;
    }
    // COM:STREAM STOP: the ordered end. why: the end reported (the firmware's own ends name theirs).
    Action stream_stop(uint32_t value,uint32_t id,uint64_t now,bool& taken,const char* why="CONSOLE_STOP") {
        // Build 47: in the pause the end is booked; after the reset the gate is armed again and engine 0 walks home (N_END).
        if(phase==STREAM && stream_stage==S_PAUSE && value==token && id==arm_id) {taken=true;es_end_cmd=true;stream_end=why;return NONE;}
        taken=phase==STREAM && stream_stage==S_RUN && value==token && id==arm_id;
        if(!taken) return NONE;
        stream_stage=S_END;stream_t=now;stream_end=why;return STREAM_HALT;
    }
    // Engine 1 has ended and the pads are engine 0's again. linked: the pulses it booked since
    // OPEN (signed); pin: what the pin counter of axis 0 counted in the same time. engine_ok:
    // no fault of the engine but an underrun (which is silence with exact books).
    Action stream_result(int32_t linked,int32_t pin,bool engine_ok,const char* how,uint64_t now) {
        if(phase!=STREAM || (stream_stage!=S_RUN && stream_stage!=S_END)) return NONE;
        stream_linked=linked;stream_pin=pin;
        if(stream_stage==S_RUN) stream_end=how;
        if(!engine_ok) return fault("STREAM_ENGINE_FAULT");
        if(linked!=pin) return fault("STREAM_COUNT_MISMATCH");
        if(linked>stream_p.limit || linked < -stream_p.limit) return fault("STREAM_LIMIT_EXCEEDED");
        // A dry board has no motor to bring home, and its E-stop input is in: the monitor of that input
        // stops engine 0 at every pass, so no way home can be walked there. A dry stream that was
        // stopped ends where it stands, with the booked count and the pin count agreed above.
        if(stream_dry && linked!=0) {++stream_runs;phase=OFF;reason="STREAM_DRY_ENDED_AWAY";return STOP;}
        issued=linked;
        stream_deadline=now+home_budget_us(linked);   // build 31: paced by the poll pass
        if(linked==0) {stream_stage=S_SETTLE;stream_t=now;return NONE;}
        stream_stage=S_HOME;return RESUME;
    }
    // Build 28: the end of a LIVE run that drives more than axis 0 (stream_axes != 1). linked[a]:
    // what the engine booked on lane a; pin[a]: its pin counter, for the lanes of counted (axis 0
    // always, and the COM:PADSEL set in force inside the driven lanes). Every counted lane must
    // agree exactly; the first that does not names itself (STREAM_COUNT_MISMATCH_AXISa).
    // Uncounted lanes are booked and rendered by the same code; their exactness is not shown here.
    Action stream_result6(const int32_t linked[6],const int32_t pin[6],uint32_t counted,bool engine_ok,const char* how,uint64_t now) {
        static const char* const kMis[6]={"STREAM_COUNT_MISMATCH_AXIS0","STREAM_COUNT_MISMATCH_AXIS1","STREAM_COUNT_MISMATCH_AXIS2",
            "STREAM_COUNT_MISMATCH_AXIS3","STREAM_COUNT_MISMATCH_AXIS4","STREAM_COUNT_MISMATCH_AXIS5"};
        static const char* const kLim[6]={"STREAM_LIMIT_EXCEEDED_AXIS0","STREAM_LIMIT_EXCEEDED_AXIS1","STREAM_LIMIT_EXCEEDED_AXIS2",
            "STREAM_LIMIT_EXCEEDED_AXIS3","STREAM_LIMIT_EXCEEDED_AXIS4","STREAM_LIMIT_EXCEEDED_AXIS5"};
        if(phase!=STREAM || (stream_stage!=S_RUN && stream_stage!=S_END)) return NONE;
        stream_counted=uint8_t(counted);stream_bad_axis=-1;
        int32_t far=0;bool any=false;
        for(int a=0;a<6;++a){stream_linked6[a]=linked[a];stream_pin6[a]=((counted>>a)&1)?pin[a]:0;}
        stream_linked=linked[0];stream_pin=pin[0];
        if(stream_stage==S_RUN) stream_end=how;
        if(!engine_ok) return fault("STREAM_ENGINE_FAULT");
        for(int a=0;a<6;++a) if(((counted>>a)&1) && linked[a]!=pin[a]) {stream_bad_axis=a;return fault(kMis[a]);}
        for(int a=0;a<6;++a) {
            if(!((stream_axes>>a)&1)) {if(linked[a]) {stream_bad_axis=a;return fault("STREAM_LANE_OUTSIDE_AXES");} continue;}
            if(linked[a]>stream_p.limit || linked[a] < -stream_p.limit) {stream_bad_axis=a;return fault(kLim[a]);}
            const int32_t m=linked[a]<0?-linked[a]:linked[a];
            if(m>far) far=m;
            if(linked[a]) any=true;
        }
        if(stream_dry && any) {++stream_runs;phase=OFF;reason="STREAM_DRY_ENDED_AWAY";return STOP;}
        for(int a=0;a<6;++a) issued6[a]=((stream_axes>>a)&1)?linked[a]:0;
        issued=issued6[0];
        stream_deadline=now+home_budget_us(far);   // build 31: paced by the poll pass
        if(!any) {stream_stage=S_SETTLE;stream_t=now;return NONE;}
        stream_stage=S_HOME;return RESUME;
    }
    Action stream_tick(uint64_t now,const Inputs& in) {
        if(stream_axes!=1) return stream_tick6(now,in);
        // Build 41: no host lease (kHostLeaseUs 0): silence never ends the run (no HOST_SILENT).
        if(stream_dry) {
            if(!in.dry) return fault("STREAM_DRY_RULE_LOST");
        } else {
            // Never held: see the head of this part (build 22).
            if(!in.healthy) return fault(in.estop?"STREAM_ESTOP_REFERENCE_DROPPED":"INPUT_OR_OTHER_AXIS_FAULT");
            if(!in.torque) return fault("HARDWARE_PERMISSION_LOST");
            if(!in.pulse) return fault("STREAM_PULSE_LOST_REFERENCE_DROPPED");
        }
        if(!in.other_axes_zero) return fault("INPUT_OR_OTHER_AXIS_FAULT");
        if(const int a=pad_off(in,0,false)) return pad_fault(a,PAD_UNMASKED);
        if(in.position>stream_p.limit || in.position < -stream_p.limit) return fault("STREAM_LIMIT_EXCEEDED");
        if(stream_stage==S_RUN) {
            if(now>stream_deadline) {   // build 41: the run's own time only (the host's silence is no end)
                stream_stage=S_END;stream_t=now;stream_end="TIME_BUDGET";return STREAM_HALT;
            }
            return NONE;
        }
        if(stream_stage==S_END) {
            if(now-stream_t>kStreamEndUs) return fault("STREAM_ENGINE_TIMEOUT");
            return NONE;
        }
        // Engine 0 has the pads. The way home goes on without the host (as a park does).
        if(in.target!=issued) return fault("COUNT_OR_TARGET_MISMATCH");
        if(in.pad_error>kTrackPadTolerance) return fault("TRACK_PAD_MISMATCH");
        if(stream_stage==S_HOME) {
            if(now>stream_deadline) return fault("STREAM_HOME_TIMEOUT");
            if(in.position==issued) {
                if(issued==0) {stream_stage=S_SETTLE;stream_t=now;return NONE;}
                const int32_t hs=home_step();
                const int32_t d=issued>0?(issued>hs?hs:issued):(issued < -hs?-hs:issued);
                issued-=d;return STEP;
            }
            return NONE;
        }
        if(in.position!=0) return fault("COUNT_OR_TARGET_MISMATCH");
        if(now-stream_t>=kParkSettleUs) {
            if(in.pad_count!=0) return fault("STREAM_HOME_PAD_RESIDUAL");
            ++stream_runs;
            if(stream_dry) {phase=OFF;reason="STREAM_DRY_DONE";return STOP;}
            // A stream starts only referenced, exact and at home (stream()), and every hard stop
            // on its way was a fault: what arrives here was booked, counted and sent in full.
            if(!referenced || inexact) return fault("STREAM_END_WITHOUT_EXACT_REFERENCE");
            reason="STREAM_DONE_DISARMED_REFERENCE_KEPT";
            phase=OFF;away=false;issued=0;
            return STOP;
        }
        return NONE;
    }
    // Build 28: stream_tick for a run of stream_axes != 1. The same stages and rules as the
    // axis-0 run, per axis: the limit on every driven count (span), the counted lanes outside
    // the run exact, axis 0 still at 0 when it is not driven; the way home of every driven axis
    // by engine 0 at kStreamHomeStep a tick each; every counted lane judged by its bracket on the
    // way and exactly at the settle.
    Action stream_tick6(uint64_t now,const Inputs& in) {
        static const char* const kRes[6]={"STREAM_HOME_PAD_RESIDUAL","STREAM_HOME_PAD_RESIDUAL_AXIS1","STREAM_HOME_PAD_RESIDUAL_AXIS2",
            "STREAM_HOME_PAD_RESIDUAL_AXIS3","STREAM_HOME_PAD_RESIDUAL_AXIS4","STREAM_HOME_PAD_RESIDUAL_AXIS5"};
        // Build 47: the E-stop pause and the resume (pause_tick), the re-reference seek (reref_tick).
        if(stream_stage>=S_PAUSE && stream_stage<=S_REOPEN) return pause_tick(now,in);
        if(stream_stage==S_REREF) return reref_tick(now,in);
        if(stream_stage==S_FAST) return fast_tick(now,in);   // build 47c
        // Build 47 (owner A67): the E-stop in a game run PAUSES it (es_mode ramp / wait): no fault, the run, its arm, its binding
        // and its reference stand. es_mode stop: build 46 (below: STREAM_ESTOP_REFERENCE_DROPPED).
        if(stream_stage==S_RUN && in.estop && can_pause()) {stream_pause(now);return ESTOP_PAUSE;}
        // Build 41: no host lease (kHostLeaseUs 0): silence never ends the run (no HOST_SILENT).
        if(stream_dry) {
            if(!in.dry) return fault("STREAM_DRY_RULE_LOST");
        } else {
            if(!in.healthy) return fault(in.estop?"STREAM_ESTOP_REFERENCE_DROPPED":"INPUT_OR_OTHER_AXIS_FAULT");
            if(!in.torque) return fault("HARDWARE_PERMISSION_LOST");
            if(!in.pulse) return fault("STREAM_PULSE_LOST_REFERENCE_DROPPED");
        }
        if(!in.other_axes_zero) return fault("INPUT_OR_OTHER_AXIS_FAULT");
        if(!(stream_axes&1) && (in.position!=0 || in.target!=0 || in.pad_count!=0)) return fault("INPUT_OR_OTHER_AXIS_FAULT");
        if(const int a=pad_off(in,0,false,uint8_t(~stream_axes))) return pad_fault(a,PAD_UNMASKED);
        if(in.span>stream_p.limit) return fault("STREAM_LIMIT_EXCEEDED");
        if(stream_stage==S_RUN) {
            if(now>stream_deadline) {   // build 41: the run's own time only (the host's silence is no end)
                stream_stage=S_END;stream_t=now;stream_end="TIME_BUDGET";return STREAM_HALT;
            }
            return NONE;
        }
        if(stream_stage==S_END) {
            if(now-stream_t>kStreamEndUs) return fault("STREAM_ENGINE_TIMEOUT");
            return NONE;
        }
        // Engine 0 has the pads. The way home goes on without the host (as a park does).
        for(int a=0;a<6;++a) if(((stream_axes>>a)&1) && in.tgt6[a]!=issued6[a]) return fault("COUNT_OR_TARGET_MISMATCH");
        if((stream_axes&1) && in.pad_error>kTrackPadTolerance) return fault("TRACK_PAD_MISMATCH");
        if(const int a=pad_off(in,kTrackPadTolerance,true,stream_axes)) return pad_fault(a,PAD_TRACK);
        if(stream_stage==S_HOME) {
            if(now>stream_deadline) return fault("STREAM_HOME_TIMEOUT");
            bool home=true,step=false;
            for(int a=0;a<6;++a) {
                if(!((stream_axes>>a)&1)) continue;
                if(in.pos6[a]!=issued6[a]) {home=false;continue;}
                if(issued6[a]==0) continue;
                home=false;step=true;
                const int32_t v=issued6[a],hs=home_step();
                const int32_t d=v>0?(v>hs?hs:v):(v < -hs?-hs:v);
                issued6[a]=v-d;
            }
            issued=issued6[0];
            if(home) {stream_stage=S_SETTLE;stream_t=now;return NONE;}
            return step?STEP6:NONE;
        }
        for(int a=0;a<6;++a) if(((stream_axes>>a)&1) && in.pos6[a]!=0) return fault("COUNT_OR_TARGET_MISMATCH");
        if(now-stream_t>=kParkSettleUs) {
            if(in.pad_count!=0) return fault(kRes[0]);
            if(const int a=pad_off(in,0,false,stream_axes)) {pad_axis=a;return fault(kRes[a]);}
            // Build 47: the walk home of a re-reference ends here; the seek follows (REREF_PLAN).
            if(es_after==r14pause::N_REREF) {es_after=0;stream_stage=S_REREF;rr_on=false;rr_reason="PLANNING";reason="ESTOP_REREFERENCE";return REREF_PLAN;}
            es_after=0;
            ++stream_runs;
            if(stream_dry) {phase=OFF;reason="STREAM_DRY_DONE";return STOP;}
            if(!referenced || inexact) return fault("STREAM_END_WITHOUT_EXACT_REFERENCE");
            reason="STREAM_DONE_DISARMED_REFERENCE_KEPT";
            phase=OFF;away=false;issued=0;for(int a=0;a<6;++a) issued6[a]=0;
            return STOP;
        }
        return NONE;
    }
    // ---- Build 37: the homing seek of one axis (R14Homing.h) ----
    // From ARMED at the untouched reference of that axis alone (mask 1<<axis), every count and
    // target 0, nothing booked, torque and pulse permission. The other five
    // axes are held by their drives at count 0 and must stay there. Any loss (E-stop, field or
    // power, alarm, IO, permission, time, a count off, a pad mismatch, the travel or (build 40: no heartbeat)
    // max-steps bound) is a fault: the reference is dropped. A seek result that failed ends at rest
    // as a latched fault named SEEK_<result>. A measure seek ends at the start (OFF, reference kept);
    // a sensor-reference seek ends at home and asks the caller to re-zero the axis (seek_rebase).
    r14home::Seeker seek;
    int seek_axis=-1;          // the axis of the seek in hand or the last one; -1 none since boot
    int32_t seek_target=0;     // the target the caller set last (SEEK_STEP)
    uint32_t seek_seq=0;       // seeks started since boot
    bool seek_rebase=false;    // set at the end of a sensor-reference seek; the caller clears it
    const char* seek_reason="NONE";
    static constexpr int32_t kSeekLagMin=16;
    bool seek_start(uint32_t value,uint32_t id,const r14home::Params& sp,uint64_t now,const Inputs& in) {
        if(phase!=ARMED || away || !referenced || value!=token || id!=arm_id || sp.axis<0 || sp.axis>5 ||
           mask!=uint8_t(1u<<sp.axis) || !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero ||
           issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        for(int a=0;a<6;++a) if(in.pos6[a]!=0 || in.tgt6[a]!=0) return false;
        if(pad_off(in,0,false)) return false;
        if(sp.bound<=0 || sp.max_steps<=0 || sp.timeout_us==0) return false;
        seek.begin(sp,now);seek_axis=sp.axis;seek_target=0;seek_rebase=false;++seek_seq;
        seek_deadline=now+sp.timeout_us;seek_reason="SEEKING";
        phase=SEEK;last_keep=now;reason=sp.mode==1?"SEEK_SENSOR_REFERENCE":"SEEK_MEASURE";return true;
    }
    Action seek_fault(const char* why) {seek.result=r14home::R_FAULT;seek.stage=r14home::DONE;seek_reason=why;return fault(why);}
    Action seek_tick(uint64_t now,const Inputs& in) {
        const int a=seek_axis;const uint8_t bit=uint8_t(1u<<a);
        if(!in.healthy) return seek_fault(in.estop?"SEEK_ESTOP":!in.power_ok?"SEEK_FIELD_OR_POWER_LOST":in.alarm?"SEEK_DRIVE_ALARM":"SEEK_INPUT_FAULT");
        if(!in.torque || !in.pulse) return seek_fault("SEEK_PERMISSION_LOST");
        // Build 40: no host lease here (kSeekLeaseUs 0). The seek ends by itself: done, its bound, its timeout, a fault, COM:STOP.
        if(now>seek_deadline) return seek_fault("SEEK_TIMEOUT");
        if(!in.other_axes_zero) return seek_fault("SEEK_OTHER_AXIS_MOVED");
        for(int i=0;i<6;++i) if(i!=a && (in.pos6[i]!=0 || in.tgt6[i]!=0)) return seek_fault("SEEK_OTHER_AXIS_MOVED");
        if(a!=0 && (in.position!=0 || in.target!=0 || in.pad_count!=0)) return seek_fault("SEEK_OTHER_AXIS_MOVED");
        if(const int o=pad_off(in,0,false,uint8_t(~bit))) {seek_reason="SEEK_PAD";seek.result=r14home::R_FAULT;seek.stage=r14home::DONE;return pad_fault(o,PAD_UNMASKED);}
        if(in.tgt6[a]!=seek_target) return seek_fault("COUNT_OR_TARGET_MISMATCH");
        const int32_t pos=in.pos6[a];
        const int64_t lag=int64_t(in.tgt6[a])-pos,lag_max=4*int64_t(seek.max_tick_step())+kSeekLagMin;
        if(lag>lag_max || lag< -lag_max) return seek_fault("SEEK_FOLLOW_LOST");
        // The hard bounds, behind the seeker's own: never past the search bound about the start.
        // Build 42: the bounds of the plan (up / down about the start; both = bound before build 42).
        if(seek.p.outside(pos,kSeekLagMin)) return seek_fault(seek.p.outside_reason(pos));
        if(a==0 && in.pad_error>kTrackPadTolerance) return seek_fault("TRACK_PAD_MISMATCH");
        if(a!=0 && ((in.pad_axes>>a)&1)) if(const int o=pad_off(in,kTrackPadTolerance,true,bit)) {seek.result=r14home::R_FAULT;seek.stage=r14home::DONE;seek_reason="SEEK_PAD";return pad_fault(o,PAD_TRACK);}
        const int32_t t=seek.step(now,pos,((in.hall_closed>>a)&1)!=0);
        if(seek.stage==r14home::DONE) {
            if(r14home::result_faults(seek.result)) {
                const char* w=r14home::fault_reason(seek.result);   // build 42: one table in R14Homing.h
                seek_reason=w;return fault(w);
            }
            // At rest: the count of the axis must be exact against its pad.
            if(pos!=t || in.tgt6[a]!=t) return seek_fault("SEEK_END_COUNT_MISMATCH");
            if(a==0 && in.pad_count!=in.position) return seek_fault("SEEK_END_PAD_MISMATCH");
            if(a!=0 && ((in.pad_axes>>a)&1) && in.pad_diff[a]!=0) return seek_fault("SEEK_END_PAD_MISMATCH");
            phase=OFF;issued=0;
            if(seek.result==r14home::R_START_OPEN) {seek_reason=reason="SEEK_START_OPEN_NO_MOTION";}
            else if(seek.p.mode==1) {seek_rebase=true;seek_reason=reason="SEEK_SENSOR_REFERENCE_SET";}
            else {seek_reason=reason="SEEK_DONE_REFERENCE_KEPT";}
            return STOP;
        }
        if(t!=seek_target) {seek_target=t;return SEEK_STEP;}
        return NONE;
    }
    // ---- Build 39: the homing seek of every axis of a mask at the same time (owner 2026-11-29) ----
    // From ARMED at the untouched reference of exactly that mask (COM:REF <token> <mask>), every count and
    // target 0, nothing booked, torque and pulse permission (build 40: no host heartbeat). One Seeker per axis,
    // all stepped in this one tick (the 1 ms pass). Each axis ends on its own (DONE: mode 0 back at its
    // start, mode 1 at its edge + offset, START_OPEN where it was, with no motion) and then HOLDS there:
    // its count and target must stay exactly at its end target, its pad exact, while the others go on.
    // Every check of the one-axis seek stands, per axis, and ANY loss or failed result on ANY axis faults
    // the whole run at once: gate closed, FAULT latched, the reference dropped. When every axis is done
    // the run ends OFF with the reference kept; a mode-1 run asks the caller to re-zero the axes that
    // found their edge (seek6_rebase_mask), all together, with the engine stopped.
    r14home::Seeker seek6[6];
    uint8_t seek6_mask=0;          // the axes of the run in hand or the last one
    uint8_t seek6_done=0;          // the axes that are done and holding
    uint8_t seek6_rebase_mask=0;   // set at the end of a mode-1 run; the caller clears it
    int seek6_mode=0;
    int seek6_fault_axis=-1;       // the axis that ended the run as a fault; -1 none / not one axis
    int32_t seek6_target[6]={};
    uint32_t seek6_seq=0;
    const char* seek6_reason="NONE";
    // Build 42b: the preconditions of seek6_start alone (the torque-drop homing checks them before it releases torque).
    bool seek6_can(uint32_t value,uint32_t id,uint8_t m,const Inputs& in) const {
        if(phase!=ARMED || away || !referenced || value!=token || id!=arm_id || !m || m>63 || mask!=m ||
           !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero ||
           issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        for(int a=0;a<6;++a) if(in.pos6[a]!=0 || in.tgt6[a]!=0) return false;
        return !pad_off(in,0,false);
    }
    bool seek6_start(uint32_t value,uint32_t id,uint8_t m,const r14home::Params sp[6],uint64_t now,const Inputs& in) {
        if(phase!=ARMED || away || !referenced || value!=token || id!=arm_id || !m || m>63 || mask!=m ||
           !in.healthy || !in.torque || !in.pulse || !in.other_axes_zero ||
           issued!=0 || in.position!=0 || in.target!=0 || in.pad_count!=0 || in.span!=0) return false;
        for(int a=0;a<6;++a) if(in.pos6[a]!=0 || in.tgt6[a]!=0) return false;
        if(pad_off(in,0,false)) return false;
        uint64_t t=0;int mode=-1;
        for(int a=0;a<6;++a) if((m>>a)&1) {
            if(sp[a].axis!=a || sp[a].bound<=0 || sp[a].max_steps<=0 || sp[a].timeout_us==0) return false;
            if(t && sp[a].timeout_us!=t) return false;
            if(mode>=0 && sp[a].mode!=mode) return false;
            t=sp[a].timeout_us;mode=sp[a].mode;
        }
        for(int a=0;a<6;++a) {seek6[a]=r14home::Seeker{};seek6_target[a]=0;if((m>>a)&1) seek6[a].begin(sp[a],now);}
        seek6_mask=m;seek6_done=0;seek6_rebase_mask=0;seek6_mode=mode;seek6_fault_axis=-1;seek6_own=false;++seek6_seq;
        seek6_deadline=now+t;seek6_reason="SEEKING";
        phase=SEEK6;last_keep=now;reason=mode==1?"SEEK6_SENSOR_REFERENCE":"SEEK6_MEASURE";return true;
    }
    // The whole run's result: R_NONE before the first, R_RUNNING while it runs, R_OK when every axis
    // ended OK or START_OPEN, R_FAULT when it faulted.
    int seek6_result() const {
        if(!seek6_seq) return r14home::R_NONE;
        if(phase==SEEK6) return r14home::R_RUNNING;
        for(int a=0;a<6;++a) if((seek6_mask>>a)&1) {
            const int r=seek6[a].result;
            if(r!=r14home::R_OK && r!=r14home::R_START_OPEN) return r14home::R_FAULT;
        }
        return r14home::R_OK;
    }
    Action seek6_fault(const char* why,int axis=-1) {seek6_fault_axis=axis;seek6_own=true;return fault(why);}
    Action seek6_pad(int axis,PadRule rule) {seek6_fault_axis=axis;seek6_own=true;return pad_fault(axis,rule);}
    Action seek6_tick(uint64_t now,const Inputs& in) {
        const uint8_t m=seek6_mask;
        if(!in.healthy) return seek6_fault(in.estop?"SEEK_ESTOP":!in.power_ok?"SEEK_FIELD_OR_POWER_LOST":in.alarm?"SEEK_DRIVE_ALARM":"SEEK_INPUT_FAULT");
        if(!in.torque || !in.pulse) return seek6_fault("SEEK_PERMISSION_LOST");
        // Build 40: no host lease here (kSeekLeaseUs 0), as seek_tick.
        if(now>seek6_deadline) return seek6_fault("SEEK_TIMEOUT");
        if(!in.other_axes_zero) return seek6_fault("SEEK_OTHER_AXIS_MOVED");
        for(int i=0;i<6;++i) if(!((m>>i)&1) && (in.pos6[i]!=0 || in.tgt6[i]!=0)) return seek6_fault("SEEK_OTHER_AXIS_MOVED",i);
        if(!(m&1) && (in.position!=0 || in.target!=0 || in.pad_count!=0)) return seek6_fault("SEEK_OTHER_AXIS_MOVED",0);
        if(const int o=pad_off(in,0,false,uint8_t(~m))) return seek6_pad(o,PAD_UNMASKED);
        if((m&1) && in.pad_error>kTrackPadTolerance) return seek6_fault("TRACK_PAD_MISMATCH",0);
        if(const int o=pad_off(in,kTrackPadTolerance,true,uint8_t(m&0x3e))) return seek6_pad(o,PAD_TRACK);
        // Per axis: the target is the one set last; the follow lag; the hard bound behind the seeker;
        // an axis done and holding stays exactly at its end target with its pad exact.
        for(int a=0;a<6;++a) {
            if(!((m>>a)&1)) continue;
            const r14home::Seeker& k=seek6[a];
            if(in.tgt6[a]!=seek6_target[a]) return seek6_fault("COUNT_OR_TARGET_MISMATCH",a);
            const int32_t pos=in.pos6[a];
            const int64_t lag=int64_t(in.tgt6[a])-pos,lag_max=4*int64_t(k.max_tick_step())+kSeekLagMin;
            if(lag>lag_max || lag< -lag_max) return seek6_fault("SEEK_FOLLOW_LOST",a);
            if(k.p.outside(pos,kSeekLagMin)) return seek6_fault(k.p.outside_reason(pos),a);   // build 42: the plan's bounds
            if((seek6_done>>a)&1) {
                if(pos!=seek6_target[a]) return seek6_fault("SEEK_HOLD_MOVED",a);
                if(a==0 && in.pad_count!=in.position) return seek6_fault("SEEK_END_PAD_MISMATCH",0);
                if(a!=0 && ((in.pad_axes>>a)&1) && in.pad_diff[a]!=0) return seek6_fault("SEEK_END_PAD_MISMATCH",a);
            }
        }
        // Every seeker of the mask steps in this one tick.
        int32_t t[6];bool change=false;
        for(int a=0;a<6;++a) {
            t[a]=seek6_target[a];
            if(!((m>>a)&1) || ((seek6_done>>a)&1)) continue;
            r14home::Seeker& k=seek6[a];
            const int32_t pos=in.pos6[a];
            t[a]=k.step(now,pos,((in.hall_closed>>a)&1)!=0);
            // Any failed result of any axis ends the whole run at once. The failing axis is at rest (the
            // Seeker takes every failure on arrival); the others stop with the gate.
            if(r14home::result_faults(k.result)) {
                const char* w=r14home::fault_reason(k.result);
                return seek6_fault(w,a);
            }
            if(k.stage==r14home::DONE) {
                if(pos!=t[a] || in.tgt6[a]!=t[a]) return seek6_fault("SEEK_END_COUNT_MISMATCH",a);
                if(a==0 && in.pad_count!=in.position) return seek6_fault("SEEK_END_PAD_MISMATCH",0);
                if(a!=0 && ((in.pad_axes>>a)&1) && in.pad_diff[a]!=0) return seek6_fault("SEEK_END_PAD_MISMATCH",a);
                seek6_done|=uint8_t(1u<<a);
            }
            if(t[a]!=seek6_target[a]) change=true;
        }
        if(seek6_done==m) {
            phase=OFF;issued=0;
            uint8_t rb=0,open=0;
            for(int a=0;a<6;++a) if((m>>a)&1) {
                if(seek6[a].result==r14home::R_START_OPEN) open|=uint8_t(1u<<a);
                else if(seek6_mode==1) rb|=uint8_t(1u<<a);
            }
            seek6_rebase_mask=rb;
            if(open==m) seek6_reason=reason="SEEK6_START_OPEN_NO_MOTION";
            else if(rb) seek6_reason=reason="SEEK6_SENSOR_REFERENCE_SET";
            else seek6_reason=reason="SEEK6_DONE_REFERENCE_KEPT";
            return STOP;
        }
        if(change) {for(int a=0;a<6;++a) seek6_target[a]=t[a];return SEEK6_STEP;}
        return NONE;
    }

    // ---- Build 47: the E-stop pause (owner A67, 2026-12-02: "Estop pauses, ramp up after reset"; R14EStopPause.h) ----
    // A LIVE run of more than one axis (the game run) that sees the E-stop in S_RUN is PAUSED (S_PAUSE), unless es_mode is stop.
    // The engine stops by its own rule (inhibit first; R14StreamEngine.cpp) and reports the cut; the caller books the counts it
    // linked, less the pulses the closed gate held back (r14pause::Cut: est booked off, half the bound) and then calls
    // stream_pause_booked(). Nothing may move while paused: torque, drive power (alarms), field, inputs, the counts and the
    // pads are watched; any loss is a real loss of position: a fault (the reference dropped, homing needed; with the build 46
    // settings a drive power-on homes by itself, the reset of the E-stop alone never does).
    // The reset: the input released for kDebounceUs without a break, then kSettleUs (sub-states HELD, DEBOUNCE, SETTLE).
    // Then, es_mode ramp (or a COM:ESTOP RESUME, or a COM:STREAM STOP taken in the pause): the gate is armed again (S_REARM:
    // INHIBIT_RELEASE, kSupervisorUs, ARM_EDGE, the permission within kPulseWaitUs), then one of
    //   N_RUN    S_REOPEN: a new engine session at the counts held (STREAM_REOPEN); the caller restarts the pose stage there,
    //            held (HOLD, its silence clock from now), and the next good frames ramp in by the stage's own ease (in_ms);
    //   N_REREF  the accumulated bound is above es_unc (or es_npause pauses since the reference): engine 0 walks home
    //            (S_HOME, S_SETTLE), then the re-reference seek of all six (S_REREF, the 42b start guard, mode 1), the
    //            re-zero at edge + offset, then S_REOPEN at home;
    //   N_END    a COM:STREAM STOP was taken in the pause: engine 0 walks home and the run ends as an ordered end.
    // A failed re-arm or open returns to the pause (WAIT, es_wait names it): a new press and reset, or COM:ESTOP RESUME, tries
    // again. The E-stop in S_REARM / S_REOPEN: back to the pause (HELD). There is no time limit on a pause.
    r14pause::Settings es_set;          // the caller's settings (NVS)
    r14pause::Release es_rel;
    int es_next=r14pause::N_RUN;        // decided at the reset
    int es_after=0;                     // what the S_SETTLE of a walk home does: 0 end, N_REREF the seek
    int es_arm=0;uint64_t es_t=0,es_at=0;
    bool es_booked=false;               // the caller booked the engine's end of this pause
    bool es_resume_cmd=false,es_end_cmd=false,es_waiting=false,es_hold_wait=false;
    bool es_dry_ok=false;               // the caller's test hook (COM:ESTOP SIM): a dry run may pause
    bool es_force_reref=false;          // build 47b: COM:ESTOP CAL: the next reset re-references (the calibration of D)
    const char* es_wait="NONE";         // why a pause waits (WAIT_MODE, PULSE_GATE_TIMEOUT, OPEN_FAILED, ...)
    uint32_t es_pauses=0,es_resumes=0,es_rerefs=0;   // of the run in hand
    int32_t es_acc_md=0;uint32_t es_pauses_ref=0;    // the caller's books, read at the reset (r14pause::decide)
    bool can_pause() const {
        return phase==STREAM && stream_live && stream_axes!=1 && stream_stage==S_RUN && es_set.mode!=r14pause::M_STOP && (!stream_dry || es_dry_ok);
    }
    bool stream_paused() const {return phase==STREAM && stream_stage>=S_PAUSE && stream_stage<=S_REOPEN;}
    void stream_pause(uint64_t now) {
        stream_stage=S_PAUSE;es_rel.hold();es_t=es_at=now;es_arm=0;es_booked=false;es_resume_cmd=false;es_waiting=false;es_hold_wait=false;
        es_wait="NONE";++es_pauses;reason="ESTOP_PAUSED";
    }
    void stream_pause_booked(){es_booked=true;}
    // The display sub-state (COM:ESTOP? state).
    int es_sub() const {return es_waiting && es_rel.sub==r14pause::P_SETTLE?r14pause::P_WAIT:es_rel.sub;}
    // COM:ESTOP RESUME: taken in the pause with the input released (DEBOUNCE / SETTLE / WAIT); the resume follows the settle.
    bool es_resume(bool estop) {
        if(!(phase==STREAM && stream_stage==S_PAUSE) || estop || es_rel.sub==r14pause::P_HELD) return false;
        es_resume_cmd=true;es_hold_wait=false;return true;
    }
    // The caller opened the new session (the engine runs): the run goes on.
    bool stream_reopened(uint64_t now) {
        if(!(phase==STREAM && stream_stage==S_REOPEN)) return false;
        stream_stage=S_RUN;stream_t=now;++es_resumes;reason=stream_dry?"STREAM_LIVE6_DRY":"STREAM_LIVE6";
        stream_deadline=kNoDeadline;   // a LIVE run has no time limit (build 45); a walk of the pause may have set one
        return true;
    }
    // Back to the pause from the re-arm or the open (why: the resume failed; it then waits for a new reset or COM:ESTOP RESUME).
    Action es_back(uint64_t now,const char* why) {
        stream_stage=S_PAUSE;es_rel.hold();es_t=now;es_arm=0;es_resume_cmd=false;es_waiting=false;
        if(why){es_hold_wait=true;es_wait=why;}
        reason="ESTOP_PAUSED";return ESTOP_PAUSE;
    }
    Action pause_tick(uint64_t now,const Inputs& in) {
        // Position truth: anything that lets an arm move unseen ends the pause as a real loss of position.
        if(stream_dry) {
            if(!in.dry) return fault("STREAM_DRY_RULE_LOST");
        } else {
            if(!in.io_ok) return fault("ESTOP_PAUSE_INPUT_FAULT");
            if(in.alarm) return fault("ESTOP_PAUSE_DRIVE_ALARM");          // drive power off is all six alarm lines high
            if(!in.power_ok) return fault("ESTOP_PAUSE_FIELD_OR_POWER_LOST");
            if(!in.torque) return fault("ESTOP_PAUSE_TORQUE_LOST");
        }
        if(!in.other_axes_zero) return fault("INPUT_OR_OTHER_AXIS_FAULT");
        if(stream_stage==S_PAUSE) {
            if(!es_booked) {
                // The engine reports within its end (30-40 ms of quiet); never longer than kStreamEndUs.
                if(now-es_at>kStreamEndUs) return fault("STREAM_ENGINE_TIMEOUT");
                es_rel.step(now,in.estop);
                return NONE;
            }
            // Booked: the counts held stand exactly (engine 0 stopped), and so do the pads (less what the gate held back).
            if(in.moved) return fault("ESTOP_PAUSE_COUNT_MOVED");
            if((stream_axes&1) && in.pad_count!=in.position) return fault("ESTOP_PAUSE_PAD_MISMATCH");
            if(const int a=pad_off(in,0,false,stream_axes)) return pad_fault(a,PAD_REST);
            if(!stream_dry && in.pulse) return fault("ESTOP_PAUSE_UNEXPECTED_PULSE");
            const int sub=es_rel.step(now,in.estop);
            if(sub==r14pause::P_HELD){es_resume_cmd=false;es_hold_wait=false;es_waiting=false;}   // a new press: a new try
            if(!es_rel.settled(now)) return NONE;
            const bool go=es_end_cmd || es_resume_cmd || ((es_set.mode==r14pause::M_RAMP || es_set.mode==r14pause::M_REHOME) && !es_hold_wait);
            if(!go) {es_waiting=true;if(!es_hold_wait)es_wait="WAIT_MODE";return NONE;}
            es_waiting=false;es_resume_cmd=false;es_hold_wait=false;es_wait="NONE";
            es_next=es_end_cmd?r14pause::N_END:es_force_reref?r14pause::N_REREF:r14pause::decide(es_set,es_acc_md,es_pauses_ref);
            // Build 47c: the fast re-reference in place of the full one when the board allows it (torque was held: it was, or the
            // pause would have faulted; es_fast_ok: setting fast, the bound under ef_unc; never for a calibration run).
            if(es_next==r14pause::N_REREF && !es_force_reref && es_fast_ok && !stream_dry) es_next=r14pause::N_FAST;
            es_force_reref=false;
            stream_stage=S_REARM;es_arm=0;es_t=now;reason="ESTOP_RESUMING";
            if(stream_dry){es_arm=1;es_t=now;return NONE;}   // the dry board has no gate to arm (its inhibit stays asserted)
            return INHIBIT_RELEASE;
        }
        if(in.estop) return es_back(now,nullptr);
        if(stream_stage==S_REARM) {
            if(!stream_dry) {
                if(es_arm==0) {
                    if(in.pulse) return es_back(now,"UNEXPECTED_PULSE_PERMISSION");
                    if(now-es_t>=r14pause::kSupervisorUs){es_arm=1;es_t=now;return ARM_EDGE;}
                    return NONE;
                }
                if(!in.pulse) {if(now-es_t>r14pause::kPulseWaitUs) return es_back(now,"PULSE_GATE_TIMEOUT");return NONE;}
            }
            // The gate is open again.
            if(es_next==r14pause::N_RUN) {stream_stage=S_REOPEN;es_t=now;reason="ESTOP_REOPENING";return STREAM_REOPEN;}
            if(stream_dry) {stream_stage=S_REOPEN;es_t=now;es_next=r14pause::N_RUN;reason="ESTOP_REOPENING";return STREAM_REOPEN;}   // no walk on a dry board
            // Build 47c: the fast re-reference (FAST_PLAN: the caller plans; a refusal falls back to the walk below).
            if(es_next==r14pause::N_FAST) {stream_stage=S_FAST;ff_on=false;ff_failing=false;ff_reason="PLANNING";ff_fault_axis=-1;ff_t0=now;reason="ESTOP_FASTREF";return FAST_PLAN;}
            return es_walk(now,in);
        }
        // S_REOPEN: the caller moves it to S_RUN once the engine runs.
        if(!stream_dry && !in.pulse) return es_back(now,"PULSE_LOST");
        if(now-es_t>r14pause::kReopenUs) return es_back(now,"OPEN_TIMEOUT");
        return NONE;
    }
    // Engine 0 walks every driven axis home from the counts held (N_END: the run ends there; N_REREF: the seek). Returns RESUME
    // (the caller starts engine 0).
    Action es_walk(uint64_t now,const Inputs& in) {
        int32_t far=0;
        for(int a=0;a<6;++a) {
            issued6[a]=((stream_axes>>a)&1)?in.pos6[a]:0;
            const int32_t m=issued6[a]<0?-issued6[a]:issued6[a];if(m>far) far=m;
        }
        issued=issued6[0];es_after=es_next;
        if(es_next==r14pause::N_REREF){++es_rerefs;stream_end="ESTOP_REREF";} else {es_end_cmd=false;}
        stream_deadline=now+home_budget_us(far);stream_stage=S_HOME;reason=es_next==r14pause::N_REREF?"ESTOP_REREF_WALK_HOME":"ESTOP_END_WALK_HOME";
        return RESUME;
    }
    // ---- Build 47c: the fast re-reference (R14FastRef.h; docs/BUILD47C.md) ----
    // From S_REARM with es_next N_FAST: FAST_PLAN. The caller plans all six (r14fast::plan_axis from the counts held, the
    // calibration, the accumulated bound, the settings) and calls stream_fast_start (engine 0 started), or stream_fast_fallback with
    // the reason (the build-47 path: es_next N_REREF, the walk home, then the 42b-guarded seek). In S_FAST every arm runs its
    // r14fast::Seeker in one pass (FAST_STEP); a failed arm stops every arm (deceleration) and, once all six rest, the board falls
    // back to the build-47 path from where they stand (a fallback, not a fault). All six found their lower edge from below:
    // FAST_DONE (the caller re-zeroes each at count = pos - edge - offset, exact against its pads; stream_fast_rebased: S_REOPEN at
    // those counts; the pose stage ramps in from them). The E-stop pressed again: FAST_PAUSE (a pause like any other: the gate shuts
    // by hardware, the caller stops engine 0 and books the bound of what the gate may have held back; after the next reset the
    // re-reference starts again, fast if the bound still allows). Torque, drive power, field, inputs, permission lost: a fault (the
    // reference dropped), as in the build-47 re-reference.
    bool es_fast_ok=false;              // the caller, every pass: the fast path allowed (ef_way fast, the bound under ef_unc)
    r14fast::Seeker ff[6];
    int32_t ff_target[6]={};
    uint8_t ff_done=0;bool ff_on=false,ff_failing=false;uint64_t ff_deadline=0,ff_t0=0,ff_t_done=0;uint32_t ff_seq=0;int ff_fault_axis=-1;
    const char* ff_reason="NONE";
    uint32_t es_fastrefs=0,es_fast_falls=0,es_fast_presses=0;
    bool stream_fast_start(const r14fast::Plan pl[6],uint64_t now) {
        if(!(phase==STREAM && stream_stage==S_FAST) || ff_on) return false;
        for(int a=0;a<6;++a){ff[a]=r14fast::Seeker{};ff_target[a]=0;}
        for(int a=0;a<6;++a) if((stream_axes>>a)&1) {
            if(pl[a].axis!=a || pl[a].speed<=0) return false;
            ff[a].begin(pl[a],now);ff_target[a]=pl[a].start;
        }
        ff_done=0;ff_on=true;ff_failing=false;ff_deadline=now+r14fast::kTimeoutUs;ff_fault_axis=-1;++ff_seq;++es_fastrefs;ff_reason="RUNNING";
        return true;
    }
    // The fast path not taken (planning) or given up (an arm failed, all at rest): the build-47 re-reference from the counts held.
    // engine_running: engine 0 already runs (a failed attempt): the walk needs no RESUME.
    Action stream_fast_fallback(uint64_t now,const Inputs& in,const char* why,bool engine_running) {
        ff_reason=why;ff_on=false;++es_fast_falls;es_next=r14pause::N_REREF;
        const Action a=es_walk(now,in);
        return engine_running?NONE:a;
    }
    Action ff_fault(const char* why,int axis=-1){ff_reason=why;ff_fault_axis=axis;ff_on=false;return fault(why);}
    Action fast_tick(uint64_t now,const Inputs& in) {
        // The E-stop again: stop at once (the gate already shut by hardware), stay paused; the re-reference restarts after the reset.
        if(in.estop) {ff_on=false;ff_reason="ESTOP_PRESSED";++es_fast_presses;stream_pause(now);return FAST_PAUSE;}
        if(!in.io_ok) return ff_fault("FASTREF_INPUT_FAULT");
        if(in.alarm) return ff_fault("FASTREF_DRIVE_ALARM");
        if(!in.power_ok) return ff_fault("FASTREF_FIELD_OR_POWER_LOST");
        if(!in.healthy) return ff_fault("FASTREF_INPUT_FAULT");
        if(!in.torque || !in.pulse) return ff_fault("FASTREF_PERMISSION_LOST");
        if(!ff_on) return NONE;   // planned by the caller in this pass
        if(now>ff_deadline) return ff_fault("FASTREF_TIMEOUT");
        if(!in.other_axes_zero) return ff_fault("INPUT_OR_OTHER_AXIS_FAULT");
        const uint8_t m=stream_axes;
        if((m&1) && in.pad_error>kTrackPadTolerance) return ff_fault("TRACK_PAD_MISMATCH",0);
        if(const int o=pad_off(in,kTrackPadTolerance,true,uint8_t(m&0x3e))) {ff_reason="FASTREF_PAD";ff_fault_axis=o;ff_on=false;return pad_fault(o,PAD_TRACK);}
        for(int a=0;a<6;++a) {
            if(!((m>>a)&1)) continue;
            const r14fast::Seeker& k=ff[a];
            if(in.tgt6[a]!=ff_target[a]) return ff_fault("COUNT_OR_TARGET_MISMATCH",a);
            const int32_t pos=in.pos6[a];
            const int64_t lag=int64_t(in.tgt6[a])-pos,lag_max=4*int64_t(k.max_tick_step())+kSeekLagMin;
            if(lag>lag_max || lag< -lag_max) return ff_fault("FASTREF_FOLLOW_LOST",a);
            if(k.p.outside(pos,kSeekLagMin)) return ff_fault("FASTREF_BOUND",a);
            if(k.dn_total>int64_t(k.p.dn_worst)+kSeekLagMin) return ff_fault("FASTREF_DOWN_BOUND",a);
            if(((ff_done>>a)&1) && pos!=ff_target[a]) return ff_fault("FASTREF_HOLD_MOVED",a);
        }
        int32_t t[6];bool change=false;
        for(int a=0;a<6;++a) {
            t[a]=ff_target[a];
            if(!((m>>a)&1) || ((ff_done>>a)&1)) continue;
            r14fast::Seeker& k=ff[a];
            t[a]=k.step(now,in.pos6[a],((in.hall_closed>>a)&1)!=0);
            if(r14fast::failed(k.result) && k.result!=r14fast::R_ABORTED && !ff_failing) {
                // One arm failed: every arm stops (decelerates); the fallback follows once all six rest.
                ff_failing=true;ff_reason=r14fast::fail_reason(k.result);ff_fault_axis=a;
                for(int b=0;b<6;++b) if(((m>>b)&1) && b!=a) ff[b].abort();
            }
            if(k.done()) ff_done|=uint8_t(1u<<a);
            if(t[a]!=ff_target[a]) change=true;
        }
        if(change) for(int a=0;a<6;++a) ff_target[a]=t[a];
        if(ff_done==m) {
            for(int a=0;a<6;++a) if(((m>>a)&1) && in.pos6[a]!=ff_target[a]) return change?FAST_STEP:NONE;   // the engine still catching up
            if(ff_failing) return stream_fast_fallback(now,in,ff_reason,true);
            for(int a=0;a<6;++a) if((m>>a)&1) {
                if(a==0 && in.pad_count!=in.position) return ff_fault("FASTREF_END_PAD_MISMATCH",0);
                if(a!=0 && ((in.pad_axes>>a)&1) && in.pad_diff[a]!=0) return ff_fault("FASTREF_END_PAD_MISMATCH",a);
            }
            ff_on=false;ff_reason="DONE";ff_t_done=now;return FAST_DONE;
        }
        return change?FAST_STEP:NONE;
    }
    // The caller re-zeroed every axis at its lower edge (counts[a] the new counts, exact against the pads): a new session there.
    bool stream_fast_rebased(uint64_t now,const int32_t counts[6]) {
        if(!(phase==STREAM && stream_stage==S_FAST) || ff_on) return false;
        for(int a=0;a<6;++a){issued6[a]=((stream_axes>>a)&1)?counts[a]:0;ff_target[a]=issued6[a];}
        issued=issued6[0];stream_stage=S_REOPEN;es_t=now;es_next=r14pause::N_RUN;reason="ESTOP_REOPENING";return true;
    }
    // The re-reference seek: one Seeker per driven axis (all six), the 42b start guard's plan (planned by the caller from the
    // Hall bits, the hints and the calibration, mode 1, as an automatic homing's plain seek), all stepped in one pass. It
    // ends at edge + offset of every axis, exact against its pads; the caller re-zeroes them there (REREF_DONE). Any failure
    // (an edge not found, a bound, a start in the magnet that stays open, the E-stop, a lost permission): a fault, the
    // reference dropped (homing needed; the E-stop here never starts an automatic homing: the owner may be in the seat).
    r14home::Seeker rr[6];
    int32_t rr_target[6]={};
    uint8_t rr_done=0;bool rr_on=false;uint64_t rr_deadline=0;uint32_t rr_seq=0;int rr_fault_axis=-1;
    const char* rr_reason="NONE";
    bool stream_reref_start(const r14home::Params sp[6],uint64_t now) {
        if(!(phase==STREAM && stream_stage==S_REREF) || rr_on) return false;
        uint64_t t=0;
        for(int a=0;a<6;++a) if((stream_axes>>a)&1) {
            if(sp[a].axis!=a || sp[a].mode!=1 || sp[a].bound<=0 || sp[a].timeout_us==0) return false;
            if(sp[a].timeout_us>t) t=sp[a].timeout_us;
        }
        for(int a=0;a<6;++a){rr[a]=r14home::Seeker{};rr_target[a]=0;if((stream_axes>>a)&1) rr[a].begin(sp[a],now);}
        rr_done=0;rr_on=true;rr_deadline=now+t;rr_fault_axis=-1;++rr_seq;rr_reason="SEEKING";
        return true;
    }
    Action stream_reref_refused(const char* why) {rr_reason=why;return fault("ESTOP_REREF_NOT_POSSIBLE");}
    Action rr_fault(const char* why,int axis=-1) {rr_reason=why;rr_fault_axis=axis;rr_on=false;return fault(why);}
    Action reref_tick(uint64_t now,const Inputs& in) {
        if(!in.healthy) return rr_fault(in.estop?"ESTOP_DURING_REREFERENCE":!in.power_ok?"REREF_FIELD_OR_POWER_LOST":in.alarm?"REREF_DRIVE_ALARM":"REREF_INPUT_FAULT");
        if(!in.torque || !in.pulse) return rr_fault("REREF_PERMISSION_LOST");
        if(!rr_on) return NONE;   // planned by the caller in this pass
        if(now>rr_deadline) return rr_fault("REREF_TIMEOUT");
        if(!in.other_axes_zero) return rr_fault("INPUT_OR_OTHER_AXIS_FAULT");
        const uint8_t m=stream_axes;
        if((m&1) && in.pad_error>kTrackPadTolerance) return rr_fault("TRACK_PAD_MISMATCH",0);
        if(const int o=pad_off(in,kTrackPadTolerance,true,uint8_t(m&0x3e))) {rr_reason="REREF_PAD";rr_fault_axis=o;rr_on=false;return pad_fault(o,PAD_TRACK);}
        for(int a=0;a<6;++a) {
            if(!((m>>a)&1)) continue;
            const r14home::Seeker& k=rr[a];
            if(in.tgt6[a]!=rr_target[a]) return rr_fault("COUNT_OR_TARGET_MISMATCH",a);
            const int32_t pos=in.pos6[a];
            const int64_t lag=int64_t(in.tgt6[a])-pos,lag_max=4*int64_t(k.max_tick_step())+kSeekLagMin;
            if(lag>lag_max || lag< -lag_max) return rr_fault("SEEK_FOLLOW_LOST",a);
            if(k.p.outside(pos,kSeekLagMin)) return rr_fault(k.p.outside_reason(pos),a);
            if(((rr_done>>a)&1) && pos!=rr_target[a]) return rr_fault("SEEK_HOLD_MOVED",a);
        }
        int32_t t[6];bool change=false;
        for(int a=0;a<6;++a) {
            t[a]=rr_target[a];
            if(!((m>>a)&1) || ((rr_done>>a)&1)) continue;
            r14home::Seeker& k=rr[a];
            const int32_t pos=in.pos6[a];
            t[a]=k.step(now,pos,((in.hall_closed>>a)&1)!=0);
            if(r14home::result_faults(k.result)) return rr_fault(r14home::fault_reason(k.result),a);
            if(k.stage==r14home::DONE) {
                if(k.result!=r14home::R_OK) return rr_fault("REREF_START_OPEN",a);   // an axis that did not find its edge is not re-referenced
                if(pos!=t[a] || in.tgt6[a]!=t[a]) return rr_fault("SEEK_END_COUNT_MISMATCH",a);
                rr_done|=uint8_t(1u<<a);
            }
            if(t[a]!=rr_target[a]) change=true;
        }
        if(rr_done==m) {
            for(int a=0;a<6;++a) if((m>>a)&1) {
                if(in.pos6[a]!=rr_target[a]) return rr_fault("SEEK_END_COUNT_MISMATCH",a);
                if(a==0 && in.pad_count!=in.position) return rr_fault("SEEK_END_PAD_MISMATCH",0);
                if(a!=0 && ((in.pad_axes>>a)&1) && in.pad_diff[a]!=0) return rr_fault("SEEK_END_PAD_MISMATCH",a);
            }
            rr_on=false;rr_reason="DONE";return REREF_DONE;
        }
        if(change) {for(int a=0;a<6;++a) rr_target[a]=t[a];return REREF_STEP;}
        return NONE;
    }
    // The caller re-zeroed every axis at its edge + offset: the counts and targets are 0, the pads too. A new session at home.
    bool stream_reref_rebased(uint64_t now) {
        if(!(phase==STREAM && stream_stage==S_REREF) || rr_on || rr_reason==nullptr) return false;
        for(int a=0;a<6;++a){issued6[a]=0;rr_target[a]=0;}
        issued=0;stream_stage=S_REOPEN;es_t=now;es_next=r14pause::N_RUN;reason="ESTOP_REOPENING";return true;
    }
    bool active() const {return (phase>=TORQUE_WAIT && phase<=MOVING) || phase==TRACKING || phase==PARKING || phase==BURST || phase==STREAM || phase==SEEK || phase==SEEK6;}
    Action fault(const char* why) {
        // Build 37: a seek in hand ends with it (STOP, E-stop or any stop decided outside seek_tick).
        if(phase==SEEK && seek.stage!=r14home::DONE){seek.result=r14home::R_FAULT;seek.stage=r14home::DONE;seek_reason=why;}
        // Build 39: every axis of a six-axis seek in hand ends with it. An axis whose own result failed keeps
        // it, an axis that was done keeps its result, every other axis is stopped (R_FAULT).
        if(phase==SEEK6) {
            for(int a=0;a<6;++a) if(((seek6_mask>>a)&1) && seek6[a].stage!=r14home::DONE) {
                if(!r14home::result_faults(seek6[a].result)) seek6[a].result=r14home::R_FAULT;
                seek6[a].stage=r14home::DONE;
            }
            if(!seek6_own) seek6_fault_axis=-1;
            seek6_reason=why;seek6_rebase_mask=0;
        }
        seek6_own=false;
        phase=FAULT;referenced=false;away=false;torque_seen=false;park_kind=0;reason=why;return STOP;
    }
    // Hard stop that keeps the counts and the reference. Granted only from a pose run, a
    // park, or ARMED at the reference or at held counts, and only with I/O, torque and power
    // good and no alarm; anything else is a fault. The caller latches the six stop counts.
    // Never from a stream run (build 22): its hard stop cannot bound the pulses the closed gate
    // kept from the drive, so the reference is dropped.
    Action hold(const char* why,const Inputs& in,const char* otherwise=nullptr) {
        if(phase==STREAM) return fault(otherwise?otherwise:"STREAM_HARD_STOP_REFERENCE_DROPPED");
        const bool soft=phase==PARKING || phase==HELD || (phase==TRACKING && pose_mode) ||
            (phase==ARMED && (away || issued==0));
        if(!soft || !referenced || !in.io_ok || !in.torque || !in.power_ok || in.alarm || !in.other_axes_zero)
            return fault(otherwise?otherwise:why);
        phase=HELD;away=true;park_kind=0;reason=why;return STOP;
    }
    // COM:STOP or ESTOP:FULL. Idle, held or faulted it changes nothing: the caller only
    // re-asserts the inhibit.
    Action abort(const Inputs& in) {
        if(phase==OFF || phase==HELD || phase==FAULT) return NONE;
        return hold("STOP_OR_EXTERNAL_HELD",in,"STOP_OR_EXTERNAL_FAULT");
    }
    Action stop() {
        phase=OFF;referenced=false;away=false;torque_seen=false;park_kind=0;reason="OPERATOR_STOP";return STOP;
    }
    Action tick(uint64_t now,const Inputs& in) {
        if(referenced && in.torque) torque_seen=true;
        if(phase==HELD) {
            // No heartbeat here. The held counts stand only while nothing could have moved.
            if(!in.io_ok || !in.torque || !in.power_ok || in.alarm || in.moved || !in.other_axes_zero)
                return fault("HELD_REFERENCE_LOST");
            // A counted axis more than the one cut pulse off its held count: no re-arm could
            // follow (rearm()), so it is a stop of its own, named and recorded.
            if(const int a=pad_off(in,1,false)) return pad_fault(a,PAD_REST);
            return NONE;
        }
        if(phase==OFF && referenced) {
            // Idle, the reference stands only while the drives were never without their supply,
            // an alarm or the board's watch: any of those may have let an arm move unseen.
            const char* lost=!in.power_ok?"REFERENCE_LOST_POWER":in.alarm?"REFERENCE_LOST_ALARM":
                !in.io_ok?"REFERENCE_LOST_IO":torque_seen && !in.torque?"REFERENCE_LOST_TORQUE_DROPPED":nullptr;
            if(lost) {referenced=false;torque_seen=false;reason=lost;return NONE;}
        }
        if(!active()) return NONE;
        if(phase==STREAM) return stream_tick(now,in);
        if(phase==SEEK) return seek_tick(now,in);
        if(phase==SEEK6) return seek6_tick(now,in);
        if(!in.healthy) return in.estop?hold("ESTOP_HELD",in,"INPUT_OR_OTHER_AXIS_FAULT"):fault("INPUT_OR_OTHER_AXIS_FAULT");
        if(!in.other_axes_zero) return fault("INPUT_OR_OTHER_AXIS_FAULT");
        // Build 41: no host lease in any phase (kHostLeaseUs 0). Build 40 faulted HOST_HEARTBEAT_LOST here in arming,
        // MOVING, count TRACKING and BURST; parked a pose run (HOST_LOST_PARKING) and disarmed or held ARMED.
        if(phase==TRACKING || phase==PARKING) {
            if(!in.torque) return fault("HARDWARE_PERMISSION_LOST");
            if(!in.pulse) return hold("PULSE_LOST_HELD",in,"HARDWARE_PERMISSION_LOST");
            if(in.span>kTrackWindow) return fault("TRACK_WINDOW_EXCEEDED");
            if(in.pad_error>kTrackPadTolerance) return fault("TRACK_PAD_MISMATCH");
            if(!(mask&1) && (in.position!=0 || in.target!=0 || in.pad_count!=0)) return fault("INPUT_OR_OTHER_AXIS_FAULT");
            if(const int a=pad_off(in,kTrackPadTolerance,true)) return pad_fault(a,PAD_TRACK);
            if(const int a=pad_off(in,0,false,uint8_t(~mask))) return pad_fault(a,PAD_UNMASKED);
            if(phase==TRACKING) {
                // Build 41: no host-lost park. A count run rests at its last target; a pose run's stage holds (HOLD).
                // Count tracking ends by a disarm at the reference, not by a park: at rest
                // there for the settle time the counted axes are judged exactly, as a park's end.
                if(!pose_mode && track_goal==0 && in.span==0 && in.position==0 && in.target==0) {
                    if(!parked_since) parked_since=now+1;
                    if(now+1-parked_since>=kParkSettleUs) if(const int a=pad_off(in,0,false)) return pad_fault(a,PAD_PARK);
                } else if(!pose_mode) parked_since=0;
                return NONE;
            }
            if(in.parked && in.span==0 && in.position==0 && in.target==0) {
                if(in.pad_count!=0) return fault("PARK_PAD_RESIDUAL");
                if(!parked_since) parked_since=now+1; // 0 means not yet at rest
                if(now+1-parked_since>=kParkSettleUs) {
                    if(const int a=pad_off(in,0,false)) return pad_fault(a,PAD_PARK);
                    // A park from inexact held counts ends near home, not at it.
                    referenced=!inexact;
                    reason=inexact?"RETURNED_UNVERIFIED_HOME":park_kind==1?"HOST_LOST_PARKED_REFERENCE_KEPT":"PARKED_REFERENCE_KEPT";
                    phase=OFF;away=false;inexact=false;park_kind=0;track_goal=0;issued=0;
                    if(!referenced) torque_seen=false;
                    return STOP;
                }
            } else parked_since=0;
            if(now>park_deadline) return hold("PARK_TIMEOUT",in);
            return NONE;
        }
        if(phase==BURST) {
            // No hold from here: a count may be in flight. Exact counts are asked at every rest.
            if(!in.torque || !in.pulse) return fault("HARDWARE_PERMISSION_LOST");
            if(in.target!=issued) return fault("COUNT_OR_TARGET_MISMATCH");
            if(now>burst_deadline) return fault("BURST_TIMEOUT");
            if(const int a=pad_off(in,0,false)) return pad_fault(a,PAD_REST);
            const bool rest=in.position==issued && in.pad_count==issued;
            if(burst_stage==B_LEAD) {
                if(rest) {burst_stage=B_SETTLE;burst_t=now;}
            } else if(burst_stage==B_SETTLE) {
                if(!rest) return fault("BURST_REST_MISMATCH");
                if(now-burst_t>=kBurstLeadUs) {
                    if(in.dir0!=burst_dir) {
                        if(++burst_try>kBurstLeadTries) return fault("BURST_DIR_NOT_SET");
                        ++burst_relead;issued=0;burst_stage=B_BACK;return STEP;
                    }
                    burst_stage=B_FIRE;return FIRE;
                }
            } else if(burst_stage==B_BACK) {
                if(rest) {issued=burst_dir;burst_stage=B_LEAD;return STEP;}
            } else if(burst_stage==B_FIRE) {
                return fault("BURST_STATE"); // the caller owes burst_result() in the tick of FIRE
            } else if(burst_stage==B_HOLD) {
                if(!rest) return fault("BURST_BOOK_MISMATCH");
                if(now-burst_t>=uint64_t(burst_hold_ms)*1000) {issued=0;burst_stage=B_RETURN;burst_home=0;return STEP;}
            } else if(burst_stage==B_RETURN) {
                // The engine is on its way back; the pad is judged once its count stands at 0.
                // The last edge may still be on its way when the count already reads 0: the pad gets
                // kBurstHoldUs from then.
                if(in.position==0 && in.pad_count!=0) {
                    if(!burst_home) burst_home=now+1;
                    else if(now+1-burst_home>=kBurstHoldUs) return fault("BURST_RETURN_PAD_MISMATCH");
                } else if(in.position==0) {
                    ++burst_done;
                    if(burst_done>=burst_reps) {phase=OFF;reason="BURST_DONE_DISARMED";return STOP;}
                    burst_stage=B_GAP;
                }
            } else {
                if(!rest) return fault("BURST_REST_MISMATCH");
                if(burst_first || now-burst_start>=burst_period) {
                    if(burst_alt && !burst_first) burst_dir=-burst_dir;
                    burst_first=false;
                    burst_lead(now);return STEP;
                }
            }
            return NONE;
        }
        if(away) {
            // Armed at held counts: nothing may have moved since the stop.
            if(in.moved || ((mask&1) && (int64_t(in.pad_count)-in.position>1 || int64_t(in.position)-in.pad_count>1)))
                return fault("COUNT_OR_TARGET_MISMATCH");
        } else {
            if(in.position < -kWindow || in.position>kWindow || in.target!=issued ||
               int64_t(in.pad_count)-in.position>1 || int64_t(in.position)-in.pad_count>1)
                return fault("COUNT_OR_TARGET_MISMATCH");
            if(mask!=1 && in.span!=0) return fault("COUNT_OR_TARGET_MISMATCH");
        }
        if(const int a=pad_off(in,away?1:0,false)) return pad_fault(a,PAD_REST);
        if((phase==TORQUE_WAIT || phase==SUPERVISOR_WAIT) && in.pulse) return fault("UNEXPECTED_PULSE_PERMISSION");
        if(phase==TORQUE_WAIT) {
            if(in.torque) {phase=SUPERVISOR_WAIT;entered=now;return INHIBIT_RELEASE;}
            if(now-entered>200000) return fault("TORQUE_READBACK_TIMEOUT");
        } else if(phase==SUPERVISOR_WAIT) {
            if(!in.torque) return fault("TORQUE_LOST");
            if(now-entered>=300000) {phase=PULSE_WAIT;entered=now;return ARM_EDGE;}
        } else if(phase==PULSE_WAIT) {
            if(!in.torque) return fault("TORQUE_LOST");
            if(in.pulse) {phase=ARMED;reason=away?"ARMED_AT_HELD_COUNTS":mask==1?"ARMED_AXIS0_ONLY":"ARMED_AXIS_MASK";return RESUME;}
            if(now-entered>50000) return fault("PULSE_GATE_TIMEOUT");
        } else {
            if(!in.torque) return fault("HARDWARE_PERMISSION_LOST");
            if(!in.pulse) return hold("PULSE_LOST_HELD",in,"HARDWARE_PERMISSION_LOST");
            // Build 41: ARMED stays armed whatever the host does (no HOST_LOST_DISARMED / HOST_LOST_HELD).
            if(phase==MOVING) {
                if(now>deadline) return fault("MOVE_TIMEOUT");
                if(in.position!=issued && in.position!=issued-direction) return fault("POSITION_MISMATCH");
                if(in.position==goal && issued==goal) {
                    if(in.pad_count!=goal) return fault("FINAL_PAD_COUNT_MISMATCH");
                    phase=OFF;reason="MOVE_DONE_DISARMED";return STOP;
                }
                // At most one target step per tick; never catch up in a burst.
                if(in.position==issued && now>=next_step && issued!=goal) {
                    issued+=direction;next_step=now+kStepIntervalUs;return STEP;
                }
            }
        }
        return NONE;
    }
private:
    uint64_t park_budget() const {
        const uint64_t out=out_ms>20000?20000:out_ms, in=in_ms>20000?20000:in_ms;
        return out*1000+in*500+kParkExtraUs;
    }
    void burst_lead(uint64_t now) {
        issued=burst_dir;burst_stage=B_LEAD;burst_try=0;burst_start=now;burst_deadline=now+burst_period+kBurstRepTimeoutUs;
    }
    uint64_t entered=0,last_keep=0,next_step=0,deadline=0;
    uint64_t burst_period=0,burst_start=0,burst_deadline=0,burst_t=0,burst_home=0;
    static constexpr uint64_t kNoDeadline=~uint64_t(0);   // build 45: a LIVE run's S_RUN has no deadline
    uint64_t stream_deadline=0,stream_t=0;
    uint64_t seek_deadline=0;
    uint64_t seek6_deadline=0;
    bool seek6_own=false;   // the fault in hand was named by seek6_tick (seek6_fault_axis is its)
    void stream_begin(const r14m0::Params& p,bool dry,uint64_t now) {
        stream_p=p;stream_dry=dry;stream_stage=S_RUN;stream_end="PATTERN_DONE";stream_linked=stream_pin=0;stream_live=false;
        stream_axes=1;stream_counted=1;stream_bad_axis=-1;for(int a=0;a<6;++a){issued6[a]=stream_linked6[a]=stream_pin6[a]=0;}
        phase=STREAM;last_keep=now;stream_deadline=now+r14m0::budget_us(p);reason=dry?"STREAM_DRY_AXIS0":"STREAM_AXIS0";
    }
    void live_begin(const r14m0::LiveParams& lp,bool dry,uint64_t now) {
        r14m0::Params p;p.limit=lp.limit;
        stream_p=p;stream_lp=lp;stream_live=true;live_feeds=0;
        stream_dry=dry;stream_stage=S_RUN;stream_end="LIVE";stream_linked=stream_pin=0;
        stream_axes=uint8_t(lp.axes);stream_counted=1;stream_bad_axis=-1;for(int a=0;a<6;++a){issued6[a]=stream_linked6[a]=stream_pin6[a]=0;}
        // Build 47: no pause of an earlier run carries over.
        es_after=0;es_arm=0;es_booked=false;es_resume_cmd=es_end_cmd=es_waiting=es_hold_wait=false;es_wait="NONE";es_pauses=es_resumes=es_rerefs=0;es_rel.hold();rr_on=false;
        ff_on=ff_failing=false;es_fastrefs=es_fast_falls=es_fast_presses=0;   // build 47c
        // Build 45 (owner A39): no run time limit. lp.max_s is not applied; the S_RUN deadline is never reached
        // (builds 25..43: now + max_s, then TIME_BUDGET and the walk home).
        phase=STREAM;last_keep=now;stream_deadline=kNoDeadline;
        reason=lp.axes==1?(dry?"STREAM_LIVE_DRY_AXIS0":"STREAM_LIVE_AXIS0"):lp.axes==63?(dry?"STREAM_LIVE6_DRY":"STREAM_LIVE6"):(dry?"STREAM_LIVE_DRY_ONE_AXIS":"STREAM_LIVE_ONE_AXIS");
    }
    int direction=1;
    bool burst_first=false;
    uint32_t burst_try=0;
};
}
