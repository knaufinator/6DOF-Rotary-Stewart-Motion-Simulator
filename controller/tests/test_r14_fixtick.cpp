// Build 44: unit tests of the fixed-tick cue (R14FixTick.h) with the board's own CueStage and PoseStage.
//  1 coefficients for the tick rate: the frequency response of the cue at tick 250 / 500 (input at the tick rate) against the
//    analog design of the preset (HP2 x LP2 x gain per axis, s-domain, double), normalised at 1.5 Hz; per-frame 100 Hz shown
//  2 input-rate independence: tick 500 with input at 60 / 100 / 333 / 1000 frames/s: the same amplitude, a phase lag of the
//    input's own sample-and-hold (about half an input period) and nothing else
//  3 the catch-up rule (C4): a late wake gives each due tick the sample newest at ITS time; used / overwritten counts
//  4 overruns: more than kCatchMax ticks due -> the oldest skipped and counted, the grid kept
//  5 hold and ramp-in on gaps with the PC event model of the cue1k study (late frames 20-50 ms dropped, freezes 120-220 ms):
//    the pose stage's holds and rejoins equal the freezes only, at every input rate; per-frame 200 Hz shown for comparison
//  6 no frame-count dependence: random thinning of the frames (gaps under gap_ms) gives no hold
//  7 C1: a dead source holds at gap_ms of the last REAL arrival although the tick keeps stepping
#include "R14FixTick.h"
#include "R14PoseStage.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace r14;
using cd=std::complex<double>;
int failures=0,checks=0;
void check(bool ok,const std::string& what){++checks;if(!ok){++failures;std::printf("FAIL %s\n",what.c_str());}}
const float kScale[6]={60.0f,60.0f,40.0f,12.0f,12.0f,15.0f};
constexpr double kPi=3.14159265358979323846;

CueTune ac_tick(int tick){CueTune t;t.preset=2;t.gain=1.0f;t.lim_pct=0.0f;t.in_lp_hz=0;t.hz=100;t.mode=CueTune::kModeTick;t.tick_hz=tick;return t;}

// Analog design of one channel of the preset in force (R14CueWash.h integers: corners mHz, Q milli, gain milli).
cd analog(int axis,double f) {
    const CueWash w=cuewash::of_preset(2);
    const cd s(0.0,2.0*kPi*f);
    cd h(double(w.gain_milli[axis])/1000.0,0.0);
    if(w.hp_mhz[axis]>0){const double w0=2*kPi*w.hp_mhz[axis]/1000.0,q=w.hp_q_milli[axis]/1000.0;h*=s*s/(s*s+s*w0/q+w0*w0);}
    if(w.lp_mhz[axis]>0){const double w0=2*kPi*w.lp_mhz[axis]/1000.0,q=w.lp_q_milli[axis]/1000.0;h*=w0*w0/(s*s+s*w0/q+w0*w0);}
    return h;
}
// Feed a sine on one input axis at fin frames/s into a Ticker at tick (or, tick 0, the per-frame stage at fin), and
// demodulate the output pose of that axis over [t_skip, t_end). Returns the complex response (output / input, arbitrary unit).
// age_out: the mean of exp(-j w age) over the ticks of the window (age = tick time - time of the sample it took): the
// response the input's own sample-and-hold gives, for the input-rate test.
cd measure(int axis,double f,double fin,int tick,double amp=20.0,cd* age_out=nullptr) {
    const int out_i=axis==0?1:axis==1?0:axis;   // app order -> device order (surge<->sway)
    // A window of whole periods (no leakage): from 12 s, as many whole periods as fit in 12 s (at least one).
    const double t_skip=12.0,t_end=t_skip+std::max(1.0,std::floor(12.0*f))/f;
    double I=0,Q=0;long nn=0;cd age(0,0);
    if(tick==0) {
        CueTune t=ac_tick(500);t.mode=CueTune::kModeFrame;t.hz=int(fin);
        CueStage c;c.start(t,kScale,100000);
        const long N=long(std::llround(t_end*fin));
        for(long k=0;k<N;++k) {
            const double tt=double(k)/fin;float x[6]={},p[6];x[axis]=float(amp*std::sin(2*kPi*f*tt));
            c.feed(uint32_t(k+1),x,int64_t(tt*1e6),p);
            if(tt>=t_skip){I+=p[out_i]*std::sin(2*kPi*f*tt);Q+=p[out_i]*std::cos(2*kPi*f*tt);++nn;}
        }
    } else {
        fixtick::Ticker tk;fixtick::Ring ring;
        tk.start(ac_tick(tick),kScale,100000,0);
        const int64_t tp=1000000/tick;long kin=0;double last_ts=0;
        for(int64_t now=0;double(now)*1e-6<t_end;now+=tp) {
            const double tt=double(now)*1e-6;
            while(std::llround(double(kin)*1e6/fin)<=now){const double ts=double(std::llround(double(kin)*1e6/fin))*1e-6;float x[6]={};x[axis]=float(amp*std::sin(2*kPi*f*ts));ring.put(int64_t(std::llround(ts*1e6)),x);last_ts=ts;++kin;}
            tk.wake(now,ring);
            if(tk.out_set && tt>=t_skip){const double y=tk.out[out_i];I+=y*std::sin(2*kPi*f*tt);Q+=y*std::cos(2*kPi*f*tt);++nn;age+=std::exp(cd(0,-2*kPi*f*(tt-last_ts)));}
        }
    }
    if(age_out)*age_out=nn?age/double(nn):cd(1,0);
    // y = A sin(wt + phi): I ~ A/2 cos(phi), Q ~ A/2 sin(phi)
    return cd(2*I/double(nn),2*Q/double(nn))/amp;
}
double deg(double r){return r*180.0/kPi;}
double wrap(double d){while(d>180)d-=360;while(d<-180)d+=360;return d;}

void coefficients() {
    std::printf("1 frequency response vs the analog design (normalised at 1.5 Hz): amp error %%, phase error deg\n");
    const double fs[]={0.3,0.6,1.0,2.0,4.0,8.0};
    for(int axis:{2,3}) {
        const cd a_ref=analog(axis,1.5);
        for(int tick:{250,500,0}) {
            const double fin=tick?double(tick):100.0;
            const cd d_ref=measure(axis,1.5,fin,tick);
            double amax=0,pmax=0;
            std::printf("  axis %d %s:",axis,tick?(std::string("tick ")+std::to_string(tick)).c_str():"per frame 100");
            for(double f:fs) {
                const cd d=measure(axis,f,fin,tick)/d_ref,a=analog(axis,f)/a_ref;
                const double ae=(std::abs(d)/std::abs(a)-1)*100,pe=wrap(deg(std::arg(d)-std::arg(a)));
                std::printf(" %.1fHz %+.2f%% %+.2fdeg",f,ae,pe);
                if(f<=8.0){amax=std::max(amax,std::fabs(ae));pmax=std::max(pmax,std::fabs(pe));}
            }
            std::printf("\n");
            if(tick) {
                // Gate: within 0.5 % and 0.5 degrees of the analog design from 0.3 to 8 Hz at both tick rates.
                check(amax<=0.5 && pmax<=0.5,"tick "+std::to_string(tick)+" axis "+std::to_string(axis)+" response within 1.5 % / 2 deg of the analog design (amp "+
                      std::to_string(amax)+" %, phase "+std::to_string(pmax)+" deg)");
            }
        }
    }
}
void input_rates() {
    std::printf("2 input-rate independence at tick 500 (axis 2): amp vs input at 500/s, phase lag vs the expected sample-and-hold lag\n");
    for(double f:{0.6,2.0,5.0}) {
        cd a0;const cd base=measure(2,f,500.0,500,20.0,&a0);
        for(double fin:{60.0,100.0,333.0,1000.0}) {
            // Expected: the input's sample-and-hold alone (the mean of exp(-jw age) over the ticks, age = tick - its sample's
            // time), relative to the input at the tick rate (age 0). Anything else would be a change of the filter's shape.
            cd a;const cd d=measure(2,f,fin,500,20.0,&a)/base;const cd e=a/a0;
            const double ae=(std::abs(d)/std::abs(e)-1)*100,pe=wrap(deg(std::arg(d)-std::arg(e)));
            std::printf("  %.1f Hz in %4.0f/s: amp %+.3f%% phase %+.3f deg; the input hold alone: amp %+.3f%% phase %+.3f deg; rest: %+.3f%% %+.3f deg\n",
                f,fin,(std::abs(d)-1)*100,deg(std::arg(d)),(std::abs(e)-1)*100,deg(std::arg(e)),ae,pe);
            check(std::fabs(ae)<=0.3 && std::fabs(pe)<=0.3,"input "+std::to_string(int(fin))+"/s at "+std::to_string(f)+" Hz: the filter's shape unchanged (only the input's hold)");
        }
    }
}
void catch_up() {
    fixtick::Ticker tk;fixtick::Ring ring;tk.start(ac_tick(500),kScale,100,0);
    float x[6]={};
    // A sample at 0 and a tick at 0; then samples every 1 ms to 9 ms, but the next wake comes only at 10 ms: the ticks at
    // 2,4,6,8,10 ms each take the sample newest at their own time.
    ring.put(0,x);
    tk.wake(0,ring);
    check(tk.st.used==1 && tk.last_seq==1,"tick at 0 takes the sample at 0");
    for(int k=1;k<=9;++k){x[2]=float(k);ring.put(int64_t(k)*1000,x);}
    tk.wake(10000,ring);
    // ticks at 2,4,6,8,10 ms: samples rx 2,4,6,8,9 ms (seq 3,5,7,9,10): used 1+5, overwritten 1,3,5,7 (seq 2,4,6,8) = 4
    check(tk.st.ticks==6 && tk.st.used==6 && tk.st.overwritten==4,"catch-up: each tick its own newest sample (ticks "+std::to_string(tk.st.ticks)+
          " used "+std::to_string(tk.st.used)+" over "+std::to_string(tk.st.overwritten)+")");
    check(tk.st.late>=4 && tk.st.lag_max==8000,"lateness counted: lag_max 8 ms, ticks 2..6 ms late by a period or more");
    std::printf("3 catch-up: ticks %u used %u overwritten %u late %u lag_max %lld us\n",tk.st.ticks,tk.st.used,tk.st.overwritten,tk.st.late,(long long)tk.st.lag_max);
}
void overrun() {
    fixtick::Ticker tk;fixtick::Ring ring;tk.start(ac_tick(500),kScale,100,0);
    float x[6]={};ring.put(0,x);
    tk.wake(0,ring);
    tk.wake(120000,ring);   // 60 ticks due (2..120 ms): 25 run, 35 skipped
    check(tk.st.overruns==35 && tk.st.ticks==1+25 && tk.next==122000,"overrun: 35 skipped, 25 run, the grid kept ("+std::to_string(tk.st.overruns)+","+
          std::to_string(tk.st.ticks)+","+std::to_string(tk.next)+")");
    std::printf("4 overrun: a 120 ms late wake at 500 Hz: %u ticks skipped, %u run, next tick at %lld us\n",tk.st.overruns,tk.st.ticks-1,(long long)tk.next);
}

// The PC event model of the cue1k study (in/events_pc.json, ASSUMED): late frames and freezes; sends inside a window are dropped.
struct Ev { bool freeze; int64_t ts,d; };
const Ev kEvents[]={{0,5537646,46916},{0,8380389,26756},{0,9413053,46206},{0,9461821,44636},{0,12338485,34038},{0,15044164,28352},{0,19543015,33352},
    {0,28964265,36604},{1,31466654,154006},{0,44687632,49668},{0,45675700,24806},{0,50093525,21318},{0,50393757,35446},{0,54258285,47515},{0,56634055,35423},
    {0,62537831,27425},{0,62648677,25772},{0,67719970,26018},{0,74702859,20112},{0,79222012,24633},{0,81000151,46409},{1,85430492,215203},{0,88022263,45414},
    {0,96762759,42253},{0,97487492,36234},{0,98681364,46140},{0,104797628,37945},{0,106716901,31628},{0,107060404,24505},{0,111417451,31383},{0,124899209,37699},
    {0,131429569,39139},{0,136114862,24523},{1,148889564,218039},{0,152965905,22901},{0,158391112,26450},{0,163712133,29012},{0,170530286,39866},{0,173780392,45352},
    {0,182279807,47117},{0,186033668,24363},{0,187259116,47837},{0,190898377,25416},{0,197531863,39247},{1,210310453,172116},{0,212291181,31288},{0,217174091,27184},
    {0,217270987,46286},{0,219617415,36429},{0,220353376,42539},{0,220425347,31165},{0,220884228,23686},{0,228841137,39732},{0,232233051,35712},{0,237646413,30326},
    {0,248800761,40510},{0,250507819,35572},{0,256249822,47275},{0,256662842,48002},{0,256684658,42589},{0,263104805,24102},{0,266499530,44457},{0,266581065,38853},
    {0,272578199,35390},{1,277930810,194276},{0,294876890,26792},{0,295830390,30893},{0,296894200,30381}};
int ik_lin(const float* p,int32_t* c){for(int i=0;i<6;++i)c[i]=int32_t(std::lround(p[i]*(i<3?100.0f:10000.0f)));return 0;}
PoseTune ac_pose(){PoseTune t;t.rate=20000;t.window=10500;t.lp_hz=40.0f;t.lp_q=0.707f;t.interp=false;t.div=fixtick::kPoseDiv;t.in_ms=3000;t.out_ms=3000;t.gap_ms=100;t.jump_lin=50.0f;t.jump_ang=0.5f;return t;}
struct GapResult { uint32_t gaps=0,rejoins=0,jumps=0,holds_entered=0,ticks=0,used=0,over=0,primes=0,real100=0,real104=0; int64_t gap_max=0; };
float signal(int i,double t){return float((i==2?25.0:12.0)*std::sin(2*kPi*(0.3+0.17*i)*t)+5.0*std::sin(2*kPi*(1.7+0.3*i)*t));}
// frames at fin (dropped inside every event window; thin: drop that share of the remaining frames at random), link 1.07 ms.
// tick 0: per frame at fin (the build 41 / 43 path: CueStage::feed per frame, the pose input per FORWARD frame, interp off).
GapResult gap_run(double fin,int tick,bool events,double thin,uint32_t seed,double t_end=300.0,int64_t dead_at=-1) {
    GapResult g;PoseStage st;const int32_t zero[6]={};st.start(ac_pose(),zero,63);st.live=true;
    PoseInput in;uint32_t seq=0;
    fixtick::Ticker tk;fixtick::Ring ring;CueStage cue;
    if(tick)tk.start(ac_tick(tick),kScale,100,0);
    else {CueTune t=ac_tick(500);t.mode=CueTune::kModeFrame;t.hz=int(fin);cue.start(t,kScale,100);}
    std::mt19937 rng(seed);std::uniform_real_distribution<double> u(0,1);
    long k=0;int64_t next_send=0,last_rx=-1;uint8_t prev=PoseStage::PARKED;
    const int64_t step=tick?1000000/tick:500;
    for(int64_t now=0;now<int64_t(t_end*1e6);now+=step) {
        // sends due by now
        while(next_send<=now) {
            const int64_t ts=next_send;++k;next_send=int64_t(std::llround(double(k)*1e6/fin));
            bool drop=dead_at>=0 && ts>=dead_at;
            if(events)for(const Ev& e:kEvents)if(ts>=e.ts && ts<e.ts+e.d)drop=true;
            if(!drop && thin>0 && u(rng)<thin)drop=true;
            if(drop)continue;
            float x[6];for(int i=0;i<6;++i)x[i]=signal(i,double(ts)*1e-6);
            const int64_t rx=ts+1070;
            // The real arrival gaps (the data the board sees): more than gap_ms is a hold by the build 41 rule, whatever caused it.
            if(last_rx>=0){const int64_t d=rx-last_rx;if(d>g.gap_max)g.gap_max=d;if(d>100000)++g.real100;if(d>104000)++g.real104;}
            last_rx=rx;
            if(tick)ring.put(rx,x);
            else {
                float p[6];
                if(cue.feed(uint32_t(k),x,rx,p) && cue.got==CueStage::FORWARD){for(int i=0;i<6;++i){in.from[i]=in.in[i];in.in[i]=p[i];}in.t0=rx;in.dur=1;if(!++seq)++seq;in.seq=seq;cue.forwarded(rx);}
            }
        }
        if(tick) {
            tk.wake(now,ring);
            if(tk.out_set){for(int i=0;i<6;++i){in.from[i]=in.in[i];in.in[i]=tk.out[i];}if(tk.out_new){in.t0=tk.out_rx;in.dur=1;if(!++seq)++seq;in.seq=seq;}}
        }
        if(now%fixtick::kPosePeriodUs==0) {
            st.evaluate(in,now,ik_lin,63);
            if(st.eng==PoseStage::HOLD && prev!=PoseStage::HOLD)++g.holds_entered;
            prev=st.eng;
        }
    }
    g.gaps=st.gaps;g.rejoins=st.rejoins;g.jumps=st.jumps;
    if(tick){g.ticks=tk.st.ticks;g.used=tk.st.used;g.over=tk.st.overwritten;g.primes=tk.st.primes;} else g.primes=cue.primes;
    return g;
}
void gaps() {
    std::printf("5 PC event model (5 freezes 154-218 ms, 67 late windows 20-50 ms), 300 s:\n");
    for(double fin:{60.0,100.0,200.0,333.0,1000.0})for(int tick:{500,250}) {
        const GapResult g=gap_run(fin,tick,true,0.0,7);
        std::printf("  tick %d in %4.0f/s: holds %u gaps %u rejoins %u jumps %u primes %u ticks %u used %u over %u; arrival gaps > 100 ms %u (> 104 ms %u), max %lld ms\n",
            tick,fin,g.holds_entered,g.gaps,g.rejoins,g.jumps,g.primes,g.ticks,g.used,g.over,g.real100,g.real104,(long long)g.gap_max/1000);
        // One hold and one ramp-in per real data gap longer than gap_ms (the freezes; at 60/s two adjacent late windows also make
        // one real gap of > 100 ms), none for anything shorter, and never a count of frames.
        check(g.holds_entered==g.gaps && g.gaps==g.rejoins && g.jumps==0 && g.gaps>=g.real104 && g.gaps<=g.real100,
              "tick "+std::to_string(tick)+" input "+std::to_string(int(fin))+"/s: holds = real gaps > gap_ms");
        if(fin>=100)check(g.gaps==5,"tick "+std::to_string(tick)+" input "+std::to_string(int(fin))+"/s: exactly the 5 freezes");
    }
    for(double fin:{100.0,200.0}) {
        const GapResult g=gap_run(fin,0,true,0.0,7);
        std::printf("  per frame %4.0f/s (build 41/43, for comparison): holds %u gaps %u rejoins %u jumps %u primes %u; arrival gaps > 100 ms %u\n",fin,g.holds_entered,g.gaps,g.rejoins,g.jumps,g.primes,g.real100);
    }
}
void thinning() {
    for(double thin:{0.3,0.6})for(double fin:{333.0,1000.0}) {
        const GapResult g=gap_run(fin,500,false,thin,11,60.0);
        std::printf("6 thinned %.0f%% at %4.0f/s: holds %u gaps %u\n",thin*100,fin,g.holds_entered,g.gaps);
        check(g.holds_entered==0 && g.gaps==0,"frames randomly thinned (gaps < gap_ms): no hold");
    }
}
void dead_source() {
    // The source dies at 10 s: the ticks keep stepping on the held sample, but the pose stage holds at gap_ms of the last real
    // arrival (C1): HOLD within 100 ms + one 4 ms evaluation of the last frame's arrival.
    PoseStage st;const int32_t zero[6]={};st.start(ac_pose(),zero,63);st.live=true;
    PoseInput in;uint32_t seq=0;fixtick::Ticker tk;fixtick::Ring ring;tk.start(ac_tick(500),kScale,100,0);
    int64_t last_rx=0,hold_at=-1;long k=0;
    for(int64_t now=0;now<12000000;now+=2000) {
        while(int64_t(std::llround(double(k)*1e6/333.0))<=now && int64_t(std::llround(double(k)*1e6/333.0))<10000000){
            const int64_t ts=int64_t(std::llround(double(k)*1e6/333.0));++k;float x[6];for(int i=0;i<6;++i)x[i]=signal(i,double(ts)*1e-6);ring.put(ts,x);last_rx=ts;}
        tk.wake(now,ring);
        if(tk.out_set){for(int i=0;i<6;++i){in.from[i]=in.in[i];in.in[i]=tk.out[i];}if(tk.out_new){in.t0=tk.out_rx;in.dur=1;if(!++seq)++seq;in.seq=seq;}}
        if(now%4000==0){st.evaluate(in,now,ik_lin,63);if(hold_at<0 && st.eng==PoseStage::HOLD)hold_at=now;}
    }
    std::printf("7 dead source: last frame at %lld us, HOLD at %lld us (%lld ms after), ticks kept stepping: %u\n",(long long)last_rx,(long long)hold_at,(long long)(hold_at-last_rx)/1000,tk.st.ticks);
    check(hold_at>last_rx+100000 && hold_at<=last_rx+100000+4000,"dead source: HOLD at gap_ms (100 ms) of the last real arrival, within one evaluation");
}
}  // namespace

int main() {
    coefficients();input_rates();catch_up();overrun();gaps();thinning();dead_source();
    std::printf("r14_fixtick: %d checks, %d failed\n",checks,failures);
    return failures?1:0;
}
