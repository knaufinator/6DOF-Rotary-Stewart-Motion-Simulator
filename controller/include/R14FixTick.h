#pragma once
// Build 44 (owner A32, 2026-12-01: "fixed-tick cue at 500 Hz (any game rate 50 to 1000), pose stage on a 250 Hz timer"):
// the fixed-tick cue of a LIVE game run in COM:CUEMODE TICK. Pure logic, no SDK call, no lock: the board's cue task
// (R14Commission.cpp, core 1, above the pose task) runs it at each wake of its own esp_timer, the host tests and the
// app's replay run the same code on recorded arrival times.
//
// Rules (the study C:/6dof-soak/six-motor/g33/cue1k, variant B; input1k/DESIGN.md review C1, C3, C4, C5):
//  - The poll task puts every taken frame into a TickRing with its ARRIVAL time on the board clock (rx). Nothing is
//    interpolated, nothing is filled: a tick steps the cue on the newest sample whose rx is at or before the tick's own
//    time (C4: the catch-up ticks of a late wake each take the sample that was newest at their time).
//  - The cue (CueStage, unchanged) runs with its coefficients computed for tick_hz, so its corners in Hz are the
//    per-frame design's. Its index is the tick count (always +1: no kSkipMax, no dup), its time stamp the sample's rx:
//    a sample that comes more than gap_ms after the one before primes the filters and is withheld as in per-frame
//    mode (CueStage head comment), now judged on arrival time only.
//  - The pose stage's input changes seq and t0 ONLY when a tick took a new real sample (C1): its gap, hold (eng 5) and
//    3-good-packet rejoin work on real samples and board time, exactly the build 41 rules. A tick that holds an old
//    sample updates the pose values (the filters keep running on the held input) but not seq / t0.
//  - Ticks are scheduled on a fixed grid of period_us from the run's start. A wake runs every tick due; more than
//    kCatchMax due at once: the oldest are skipped and counted (overruns), the grid stays.
#include "R14CueStage.h"
#include <cstdint>
#include <cstring>

namespace r14 {
namespace fixtick {

constexpr int kPoseHz=250;                 // the pose stage's timer rate in a TICK run (PoseTune::div 8 at kTickUs 500)
constexpr uint32_t kPoseDiv=8;
constexpr int64_t kPosePeriodUs=4000;
constexpr int kCatchMax=25;                // most ticks one wake runs (50 ms at 500 Hz, 100 ms at 250 Hz)
constexpr uint32_t kIvMinUs=1000,kIvMaxUs=20000;   // COM:RAWT dt_us: 1000 .. 50 frames per second

struct Sample { uint32_t seq=0; int64_t rx=0; float pct[6]={}; };
// The newest kN samples. seq counts from 1 (0: empty). Written by one task, copied whole by the other under a lock.
struct Ring {
    static constexpr int kN=16;   // 16 ms of frames at 1000/s, 32 ticks at 500 Hz
    Sample s[kN];
    uint32_t w=0;            // samples written
    void clear(){*this=Ring{};}
    void put(int64_t rx,const float pct[6]){Sample& x=s[w%kN];x.seq=++w;x.rx=rx;std::memcpy(x.pct,pct,sizeof(x.pct));}
    // The newest sample with rx <= t. false: none (empty, or every sample is later than t). When every sample still kept is
    // later than t but older ones were overwritten (a wake later than the ring's span), the oldest kept one: the real sample
    // nearest to t that is left (never a made-up value).
    bool newest_at(int64_t t,Sample& out) const {
        if(!w)return false;
        const uint32_t lo=w>uint32_t(kN)?w-uint32_t(kN)+1:1u;
        for(uint32_t k=w;k>=lo && k>0;--k){const Sample& x=s[(k-1)%kN];if(x.seq==k && x.rx<=t){out=x;return true;}}
        if(lo>1){out=s[(lo-1)%kN];return true;}
        return false;
    }
};
struct Stats {
    uint32_t ticks=0,idle=0,late=0,overruns=0,wakes=0;   // ticks stepped, ticks with no sample yet, ticks run a period or more late
    uint32_t used=0,overwritten=0;                       // samples a tick took; samples no tick ever took (superseded)
    uint32_t primes=0,held=0,bad=0;                      // copies of the cue's own counters; outputs not finite
    int64_t lag_max=0;                                   // largest (run time - scheduled time) of a tick, us
    uint64_t lag_sum=0;
};

class Ticker {
public:
    CueStage cue;
    Stats st;
    int64_t period=2000,next=0,t_start=0;
    uint32_t n=0,last_seq=0;
    // Output of the last wake (valid when out_set): the pose of its last FORWARD tick, and whether a tick of that wake
    // took a new real sample (then out_rx is the newest such sample's arrival).
    float out[6]={};
    bool out_set=false,out_new=false,bad=false,forwarded_any=false;
    int64_t out_rx=0;
    // t: the cue settings (mode TICK, tick_hz); started at now, the first tick at now.
    void start(const CueTune& t,const float scale[6],int32_t gap_ms,int64_t now) {
        CueTune c=t;c.hz=t.tick_hz;cue.start(c,scale,gap_ms);
        period=1000000/(t.tick_hz>0?t.tick_hz:500);next=now;t_start=now;n=0;last_seq=0;st=Stats{};
        out_set=out_new=bad=forwarded_any=false;out_rx=0;fwd_seq=0;
    }
    // Every tick due at now. Returns the ticks stepped (0: none due or no sample yet). bad: a cue output not finite (the
    // run's owner ends it as the per-frame path does: CUE_OUTPUT_INVALID).
    int wake(int64_t now,const Ring& ring) {
        out_set=out_new=false;
        if(now<next)return 0;
        ++st.wakes;
        int64_t due=(now-next)/period+1;
        if(due>kCatchMax){const int64_t skip=due-kCatchMax;st.overruns+=uint32_t(skip);next+=skip*period;due=kCatchMax;}
        int stepped=0;
        for(int64_t k=0;k<due;++k,next+=period) {
            const int64_t lag=now-next;
            if(lag>st.lag_max)st.lag_max=lag;
            st.lag_sum+=uint64_t(lag);
            if(lag>=period)++st.late;
            Sample x;
            if(!ring.newest_at(next,x)){++st.idle;continue;}
            if(x.seq!=last_seq){
                if(last_seq && x.seq>last_seq+1)st.overwritten+=x.seq-last_seq-1;
                ++st.used;last_seq=x.seq;
            }
            float pose[6];
            const bool ok=cue.feed(++n,x.pct,x.rx,pose);
            ++st.ticks;++stepped;
            // Not finite: never forwarded (the cue primes on its next step and withholds, as per frame). The first output of
            // a run not finite: bad, and the run's owner ends the run (CUE_OUTPUT_INVALID), as per frame.
            if(!ok){++st.bad;if(!forwarded_any){bad=true;break;}continue;}
            if(cue.got==CueStage::FORWARD) {
                std::memcpy(out,pose,sizeof(out));out_set=true;forwarded_any=true;
                // Only a sample not given to the pose stage before is new for it (C1); the time is its arrival.
                if(x.seq!=fwd_seq){fwd_seq=x.seq;out_new=true;out_rx=x.rx;}
                cue.forwarded(x.rx);
            }
        }
        st.primes=cue.primes;st.held=cue.held;
        return stepped;
    }
private:
    uint32_t fwd_seq=0;
public:
    void reset_fwd(){fwd_seq=0;}
};

}  // namespace fixtick
}  // namespace r14

// Build 44: the board's capability in COM:BUILD? (after " profile=1").
constexpr const char* kR14FixTickTag=" fixtick=1";
