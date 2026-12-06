#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include "MotionCueing.h"
#include "R14PoseGovernor.h"
namespace r14 {
// Finite by the bit pattern: the firmware is compiled with -ffast-math, under which the compiler
// may take std::isfinite to be always true and remove the check. Integer tests are kept.
inline bool pose_finite(float v){uint32_t u;std::memcpy(&u,&v,sizeof(u));return (u&0x7f800000u)!=0x7f800000u;}
// IK test mode: host pose -> stewart-core input low-pass -> per-time slew -> engagement gain ->
// lead -> IK about the home pose -> count targets. The caller drives only the referenced axis
// mask; every other axis is computed and reported, never stepped. Pure logic, shared with the
// host tests.
struct PoseTune {
    int32_t rate=20000;          // count-rate cap of a driven axis, pulses/s
    int32_t window=7000;         // clamp of a driven axis about the reference, pulses
    float lp_hz=0,lp_q=0.707f;   // low-pass per pose axis (processInputFilter); 0 = off
    bool interp=false;           // false: hold the freshest pose; true: linear over the host interval
    uint32_t div=2;              // stage period in 500 us ticks
    float slew_lin=0,slew_ang=0; // pose slew, mm/s and rad/s; 0 = off
    float lead=0,lead_tau=0;     // drive-lag lead: pose + lead * pose rate, rate smoothed over lead_tau; s, 0 = off
    int32_t in_ms=3000,out_ms=3000; // engagement ease toward following and toward home, ms; no bypass value
    int32_t gap_ms=100;          // stream silence after which the stage eases home, ms
    float jump_lin=2.0f,jump_ang=0.02f; // largest pose change accepted in one packet, mm and rad
    static constexpr int32_t kRateMin=2000,kRateCeiling=250000,kWindowMax=10500;
    static constexpr int32_t kEaseMinMs=500,kEaseMaxMs=20000,kGapMinMs=30,kGapMaxMs=200;
    bool valid() const {
        return rate>=kRateMin && rate<=kRateCeiling && window>=1 && window<=kWindowMax &&
               lp_hz>=0 && lp_hz<=200 && lp_q>=0.3f && lp_q<=2 && div>=1 && div<=8 &&
               (lp_hz==0 || lp_hz*4*kTickUs*div<=1000000) &&
               slew_lin>=0 && slew_ang>=0 && lead>=0 && lead<=0.1f && lead_tau>=0 && lead_tau<=0.05f &&
               in_ms>=kEaseMinMs && in_ms<=kEaseMaxMs && out_ms>=kEaseMinMs && out_ms<=kEaseMaxMs &&
               gap_ms>=kGapMinMs && gap_ms<=kGapMaxMs &&
               jump_lin>0 && jump_lin<=50 && jump_ang>0 && jump_ang<=0.5f;
    }
    static constexpr uint32_t kTickUs=500;
};
// seq changes with every accepted pose and is never 0 for one; park asks the stage to ease home
// and stay there whatever the stream does.
struct PoseInput { float in[6]={},from[6]={}; int64_t t0=0,dur=1; uint32_t seq=0; bool park=false; };
// Engagement ease between exactly 0 and exactly 1. Acceleration limit 4/T^2 and speed limit 2/T,
// so a full move takes T; reversible at any point with continuous speed.
struct Ease {
    float x=0,v=0;   // value and its speed, 1/s
    float r=1;       // 1 - x, carried so the approach to either end is resolved finely;
                     // landed on 1 is r == 0, landed on 0 is x == 0
    void set(float value){x=value;r=1.0f-value;v=0;}
    // One period toward goal, which is 0 or 1. T and dt in seconds.
    void run(float goal,float T,float dt) {
        const float a=4.0f/(T*T),k=a*dt,top=2.0f/T;
        const bool up=goal>0.5f;
        const float m=up?r:x;   // distance left
        if(m<=0){set(goal);return;}
        // Within one step at low speed: finish exactly.
        if(m<=k*dt && v<=k && v>=-k){set(goal);return;}
        // Speed from which k per period stops exactly on the goal.
        float w=sqrtf(0.25f*k*k+2.0f*a*m)-0.5f*k;
        if(w>top)w=top;
        advance(up?w:-w,a,dt);
        const float step=v*dt;
        if(up?step>=m:-step>=m){set(goal);return;}
        move(step);
    }
    // One period of deceleration to rest, wherever that is.
    void brake(float T,float dt){advance(0,4.0f/(T*T),dt);move(v*dt);}
private:
    void advance(float w,float a,float dt) {
        float lim=a*dt;
        // A speed carried over from a shorter T stops inside the room left, not on the end stop.
        const float room=v>0?r:x,sp=v>0?v:-v;
        if(sp>0){const float need=sp*sp*dt/(2.0f*room+sp*dt);if(need>lim)lim=need;}
        float d=w-v;
        if(d>lim)d=lim; else if(d < -lim)d=-lim;
        v+=d;
    }
    void move(float step) {
        x+=step;r-=step;
        if(r<x){if(r<=0)set(1.0f); else x=1.0f-r;}
        else {if(x<=0)set(0.0f); else r=1.0f-x;}
    }
};
class PoseStage {
public:
    using Ik=int(*)(const float*,int32_t*); // pose -> counts about home; returns servo-limit mask
    // Engagement: counts = round(b * B) + IK(g * pose). RUN is g = 1, b = 0: the stage as it was.
    // Build 41 (owner 2026-11-30, "if no telem data then no movement" / "stays until more data, but ramps in on
    // more so no sudden jerk"): HOLD=5. A lost stream (silence past gap_ms, a refused jump, a late packet) no
    // longer eases home (RAMP_OUT): the pose freezes where it is, g and b brake to rest (Ease::brake, the
    // deceleration bound 4/T^2 of out_ms) and the counts stay there, with no time limit. Three good packets in a
    // row then rejoin as BRAKE did: rebase on the held counts (B = last) and RAMP_IN (the cross-fade of in_ms:
    // blend speed <= 2/T, acceleration <= 4/T^2). Only a park (in.park) still eases home.
    enum Eng : uint8_t { PARKED=0, RAMP_IN=1, RUN=2, RAMP_OUT=3, BRAKE=4, HOLD=5 };
    // Build 41: true (the firmware never changes it): a lost stream holds (HOLD). false: build 40, a lost stream
    // eases home (RAMP_OUT); kept only so the host tests of the ease-out mechanics (still used by a park) run as written.
    bool gap_hold=true;
    // Build 46 (owner A66, 2026-12-02: "Walk home on silence no heartbeat, handshake commands and telem data for now";
    // supersedes the build-41 hold-forever): home_after_ms > 0: a HOLD whose stream has been silent (no packet at all,
    // t = now - in.t0) for home_after_ms walks home by itself: RAMP_OUT, the park's ease (g and b to 0 over out_ms,
    // acceleration <= 4/T^2, speed <= 2/T), then PARKED at home, where it WAITS (still in the run). Packets again: the
    // build-41 rules unchanged: three good ones in a row; during the walk BRAKE (decelerate to rest where it is), rebase
    // on the counts there and RAMP_IN (in_ms cross-fade); at home RAMP_IN from home. 0 = never (build 41: hold forever).
    // The caller sets it (the board setting, NVS home_aft); start() and reset() leave it.
    int32_t home_after_ms=0;
    static constexpr int32_t kHomeAfterMinMs=500,kHomeAfterMaxMs=600000,kHomeAfterDefaultMs=3000;
    static bool home_after_ok(int32_t ms){return ms==0 || (ms>=kHomeAfterMinMs && ms<=kHomeAfterMaxMs);}
    // Build 46: the silence phase of the run (COM:SILENCE?). walking: RAMP_OUT started by silence; waiting: PARKED after
    // such a walk. Counters since start(): walks started, walks that reached home, rejoins that began during a walk /
    // while waiting at home.
    enum Silence : uint8_t { SIL_NONE=0, SIL_HOLD=1, SIL_WALKING_HOME=2, SIL_WAITING_HOME=3 };
    bool walking=false,waiting=false;
    uint32_t walks=0,walks_home=0,back_walk=0,back_home=0;
    // Build 47 (the E-stop pause, R14EStopPause.h): a resumed session starts the stage HELD at the counts the axes hold
    // (hold_here: HOLD, frozen, g = 0, b = 1) and its silence is counted from the resume (quiet_from), not from the last
    // packet before the pause: nothing walks home while paused, and the walk after a resume waits home_after_ms of silence.
    int64_t quiet_from=0;
    void hold_here(int64_t now){eng=HOLD;frozen=true;quiet_from=now;}
    uint8_t silence() const {
        if(eng==HOLD)return SIL_HOLD;
        if(eng==RAMP_OUT && walking)return SIL_WALKING_HOME;
        if(eng==PARKED && waiting)return SIL_WAITING_HOME;
        return SIL_NONE;
    }
    static const char* silence_name(uint8_t s){return s==SIL_HOLD?"HOLD":s==SIL_WALKING_HOME?"WALKING_HOME":s==SIL_WAITING_HOME?"WAITING_HOME":"NONE";}
    PoseTune tune;
    float u[6]={},f[6]={},s[6]={};  // pose after input hold/interpolation, low-pass, slew
    float v[6]={},l[6]={};          // smoothed rate of the engaged pose and the led pose given to the IK
    int32_t want[6]={},last[6]={},share[6]={};
    int limited=0;
    uint32_t clamped=0,saturated=0;
    Ease g,b;                       // gain on the pose, and weight of the counts held at the last re-base
    int32_t B[6]={};                // counts the driven axes were at when the stage last (re)engaged
    Eng eng=PARKED;
    bool frozen=false;              // pose held and filter skipped: stream lost or a jump refused
    uint32_t gaps=0,jumps=0,rejoins=0;
    // Build 31css2: LIVE. The stream takes want of every evaluation as the counts of the axes and
    // shapes the rate itself; step() is never called, so last would stay at the start counts. With
    // live set, every evaluation books want as issued (last = want, share = 0), so a rejoin after a
    // stale gap, a refused jump or a park re-bases on the counts the stream was last given and the
    // engagement ease (in_ms, its speed and acceleration limits) carries them to the live pose.
    // Before, B was 0 there and the counts stepped home in one evaluation (review R2, L2 lap).
    // Set by the owner after start(); start() and reset() leave it as it is. false: as before.
    bool live=false;
    // Governor build (owner msgs 111/115): the pose-coherent speed and travel governor (R14PoseGovernor.h)
    // between the led pose l and the IK, when set and on. Set by the owner after start() and before the
    // first evaluate(); the owner starts it (PoseGovernor::start) with the stage. Null or off: the IK
    // takes l, bit for bit the stage as it was.
    PoseGovernor* gov=nullptr;
    // Start at the given counts of the driven axes: PARKED, holding them (b = 1) unless all are 0.
    void start(const PoseTune& t,const int32_t pos[6],uint8_t mask) {
        tune=t;limited=0;clamped=saturated=0;rebased=false;
        std::memset(u,0,sizeof(u));std::memset(f,0,sizeof(f));std::memset(s,0,sizeof(s));
        std::memset(v,0,sizeof(v));std::memset(l,0,sizeof(l));
        std::memset(share,0,sizeof(share));
        bool away=false;
        for(int i=0;i<6;++i){B[i]=last[i]=want[i]=((mask>>i)&1)?pos[i]:0;if(B[i])away=true;}
        g.set(0);b.set(away?1.0f:0.0f);gp=0;
        eng=PARKED;frozen=false;gaps=jumps=rejoins=0;
        walking=waiting=false;walks=walks_home=back_walk=back_home=0;   // build 46
        quiet_from=0;   // build 47
        seen_seq=0;prev_rx=0;run=0;first=true;std::memset(prev_in,0,sizeof(prev_in));
        const float fs=1e6f/float(PoseTune::kTickUs*tune.div);
        initInputFilter(&filter,fs);
        for(int i=0;i<6 && tune.lp_hz>0;++i) {
            biquadSetLowpass(&filter.axes[i].lp,tune.lp_hz,fs,tune.lp_q);
            filter.axes[i].lp.fc=tune.lp_hz;filter.axes[i].lp.Q=tune.lp_q;filter.axes[i].lp_enabled=1;
        }
        filter.enabled=tune.lp_hz>0;resetInputFilter(&filter);
    }
    void reset(const PoseTune& t){const int32_t zero[6]={};start(t,zero,0);}
    // At rest on the reference with nothing engaged: every driven axis asked for and issued 0.
    bool parked(uint8_t mask) const {return eng==PARKED && home(mask);}
    // One stage period: engagement, float filter chain and IK. Call outside critical sections.
    void evaluate(const PoseInput& in,int64_t now,Ik ik,uint8_t mask) {
        const int64_t t=now-in.t0;
        // A value that is not finite never enters the pose chain: u keeps what it had.
        for(int i=0;i<6;++i) {
            const float x=!tune.interp || t>=in.dur?in.in[i]:t<=0?in.from[i]:
                 in.from[i]+(in.in[i]-in.from[i])*(float(t)/float(in.dur));
            if(pose_finite(x))u[i]=x;
        }
        // Stream bookkeeping. A run is packets no more than gap_ms apart with no jump between them.
        const int64_t gap=int64_t(tune.gap_ms)*1000;
        const bool stale=t>gap;
        bool jump=false,late=false;
        if(in.seq!=seen_seq) {
            const bool row=run>0 && in.t0-prev_rx<=gap;
            for(int i=0;i<6 && row;++i) {
                const float d=in.in[i]-prev_in[i],lim=i<3?tune.jump_lin:tune.jump_ang;
                if(!(d<=lim && d>=-lim))jump=true;
            }
            late=run>0 && !row;
            // A packet with a value that is not finite is refused in every state: it breaks the
            // run as a jump does, starts no run and is never the comparison for the next packet.
            bool bad=false;
            for(int i=0;i<6;++i)if(!pose_finite(in.in[i]) || !pose_finite(in.from[i]))bad=true;
            seen_seq=in.seq;
            if(bad){jump=true;run=0;}
            else {
                run=row && !jump?uint8_t(run<255?run+1:255):uint8_t(1);
                prev_rx=in.t0;std::memcpy(prev_in,in.in,sizeof(prev_in));
            }
        }
        // Three good packets to come back; one is enough at a start.
        const bool fresh=!stale && run>=(first?1:3);
        const bool lost=stale || jump || late;
        const float dt=float(PoseTune::kTickUs*tune.div)*1e-6f;
        const float Tin=float(tune.in_ms)*1e-3f,Tout=float(tune.out_ms)*1e-3f;
        switch(eng) {
        case PARKED:
            if(in.park){if(b.x>0)eng=RAMP_OUT;waiting=false;}   // return home from the held counts
            else if(fresh){if(waiting)++back_home;waiting=false;rebase(mask);first=false;eng=RAMP_IN;}   // build 46: from home after a walk
            break;
        case RAMP_IN:
        case RUN:
            // A lost stream freezes the pose (a jump packet is not applied); a park with the
            // stream alive keeps following, scaled down by g.
            if(lost){frozen=true;if(jump)++jumps; else ++gaps;eng=gap_hold && !in.park?HOLD:RAMP_OUT;}
            else if(in.park)eng=RAMP_OUT;
            else if(eng==RAMP_IN && g.r==0 && b.x==0)eng=RUN;
            break;
        case RAMP_OUT:
            if(lost){if(jump && !frozen)++jumps;frozen=true;}
            if(in.park)walking=false;   // build 46: a park takes over a silence walk (it ends the run at home as before)
            if(fresh && !in.park){if(walking)++back_walk;walking=false;eng=BRAKE;}   // build 46: packets during the walk
            else if(home(mask)){eng=PARKED;if(walking){walking=false;waiting=true;++walks_home;}}
            break;
        case BRAKE:
            if(lost || in.park){if(jump)++jumps; else if(lost)++gaps;frozen=true;eng=gap_hold && !in.park?HOLD:RAMP_OUT;}
            else if(g.v==0 && b.v==0){rebase(mask);++rejoins;eng=RAMP_IN;}
            break;
        case HOLD:
            // Build 41: frozen where the stream was lost, g and b braked to rest; only a park or a new run leaves.
            if(in.park)eng=RAMP_OUT;
            else if(lost){if(jump && !frozen)++jumps;frozen=true;}
            else if(fresh)eng=BRAKE;
            // Build 46: silence (no packet at all) for home_after_ms: walk home (the park's ease), still in the run.
            // Build 47: silence from the resume of an E-stop pause when that is later than the last packet.
            if(eng==HOLD && home_after_ms>0 && (quiet_from>in.t0?now-quiet_from:t)>=int64_t(home_after_ms)*1000){eng=RAMP_OUT;walking=true;++walks;}
            break;
        }
        if(eng==RAMP_IN){g.run(1.0f,Tin,dt);b.run(0.0f,Tin,dt);}
        else if(eng==RAMP_OUT){g.run(0.0f,Tout,dt);b.run(0.0f,Tout,dt);}
        else if(eng==BRAKE || eng==HOLD){g.brake(Tout,dt);b.brake(Tout,dt);}
        if(!frozen)processInputFilter(&filter,u,f);
        const float a=tune.lead_tau>0?dt/(tune.lead_tau+dt):1.0f;
        // Fully engaged, the arithmetic below is the stage as it was before engagement existed.
        const bool unity=g.x==1.0f && gp==1.0f;
        for(int i=0;i<6;++i) {
            const float cap=(i<3?tune.slew_lin:tune.slew_ang)*dt;
            float d=frozen?0.0f:f[i]-s[i];
            if(cap>0){if(d>cap)d=cap; else if(d < -cap)d=-cap;}
            if(unity) {
                s[i]+=d;
                v[i]+=a*(d/dt-v[i]);
                l[i]=s[i]+tune.lead*v[i];
            } else {
                // Lead follows the change of the engaged pose g * s.
                const float de=g.x*d+(g.x-gp)*s[i];
                s[i]+=d;
                v[i]+=a*(de/dt-v[i]);
                l[i]=g.x*s[i]+tune.lead*v[i];
            }
        }
        gp=g.x;
        int32_t c[6]={};
        // Governor: at a re-base it restarts on the request (the pose jumps to g * s, g = 0, and held counts
        // b * B take its place: counts stay continuous); while held counts are eased in it is given them, so
        // their change comes out of each leg's budget and travel is judged on IK + held.
        if(gov && gov->t.on) {
            if(rebased){gov->follow();rebased=false;}
            int32_t hb[6]={};
            if(b.x>0)for(int i=0;i<6;++i)if((mask>>i)&1)hb[i]=int32_t(lroundf(b.x*float(B[i])));
            float o[6];gov->run(l,dt,o,hb);limited=ik(o,c);gov->commit(c);
        } else limited=ik(l,c);
        bool hit=false;
        for(int i=0;i<6;++i) {
            if((mask>>i)&1) {
                // Held counts beyond the window are eased in from where they are: the bound follows
                // their share down to the window, it never pulls an arm there in one period.
                int32_t bound=tune.window;
                if(b.x>0) {
                    const int32_t held=int32_t(lroundf(b.x*float(B[i])));
                    c[i]+=held;
                    if(held>bound)bound=held; else if(-held>bound)bound=-held;
                }
                if(c[i]>bound){c[i]=bound;hit=true;}
                else if(c[i] < -bound){c[i]=-bound;hit=true;}
            }
            want[i]=c[i];
            if(live && ((mask>>i)&1)){last[i]=c[i];share[i]=0;continue;}   // LIVE: given to the stream
            // One stage period of travel is issued evenly over its ticks.
            const int32_t d=c[i]>last[i]?c[i]-last[i]:last[i]-c[i];
            share[i]=(d+int32_t(tune.div)-1)/int32_t(tune.div);
        }
        if(hit)++clamped;
    }
    // Rate-capped approach of one driven axis for the time since the previous tick.
    int32_t step(int i,int64_t elapsed_us) {
        if(elapsed_us>3*int64_t(PoseTune::kTickUs))elapsed_us=3*int64_t(PoseTune::kTickUs);
        int32_t cap=elapsed_us>0?int32_t(int64_t(tune.rate)*elapsed_us/1000000):0;
        if(cap<1)cap=1;
        int32_t d=want[i]-last[i];
        const int32_t even=share[i]<1?1:share[i];
        if(d>even)d=even; else if(d < -even)d=-even;
        if(d>cap){d=cap;++saturated;} else if(d < -cap){d=-cap;++saturated;}
        last[i]+=d;return last[i];
    }
private:
    bool home(uint8_t mask) const {
        if(g.x!=0 || b.x!=0)return false;
        for(int i=0;i<6;++i) if(((mask>>i)&1) && (last[i]!=0 || want[i]!=0))return false;
        return true;
    }
    // Engage from where the driven axes are: those counts become B at full weight, the gain
    // starts from 0 and the pose chain restarts on the live pose.
    void rebase(uint8_t mask) {
        bool away=false;
        for(int i=0;i<6;++i) {
            B[i]=((mask>>i)&1)?last[i]:0;if(B[i])away=true;
            s[i]=u[i];v[i]=0;
        }
        g.set(0);b.set(away?1.0f:0.0f);gp=0;frozen=false;rebased=true;
        resetInputFilter(&filter);
    }
    InputFilterConfig filter;
    bool rebased=false;             // governor build: set by rebase(), taken by the next IK step
    float gp=0;                     // g of the previous period
    uint32_t seen_seq=0;
    int64_t prev_rx=0;
    float prev_in[6]={};
    uint8_t run=0;                  // length of the current run of good packets
    bool first=true;                // not yet engaged since start()
};
}
