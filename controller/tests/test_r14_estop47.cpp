// Build 47 (owner A67): the E-stop pause, pure logic (R14EStopPause.h).
//   settings      defaults, load (none / ok / bad), save, ranges
//   release       the debounce (200 ms without a break) and the settle (1 s), bounce
//   decide        the re-reference rule (bound above es_unc, or es_npause pauses)
//   cut           the position truth: blocks of 500 us played back to back by the engine at 60 kpps and 500 kpps per lane (signed,
//                 reversals), the loop opening at a random time; the gate closes when U12 crosses its threshold on the RC rise
//                 (or at the MCU's own inhibit), the MCU's service (every 250 us, +-jitter) reads GPIO21 at its threshold; the
//                 revoke takes every block starting 100 us or more after the inhibit. The pulses that reached the drive are
//                 counted pulse by pulse (their times inside a block as the renderer spaces them, evenly); the cut's est must lie
//                 within half of the truth on every lane of every event, and the books after 1, 10, 100 pauses are reported.
//   books         the accumulated bound in milli-degrees at gear 1 and 2
#include "R14EStopPause.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {
int failures=0;
void check(bool ok,const char* what){if(!ok){++failures;std::printf("FAIL %s\n",what);}}
std::map<std::string,int32_t> store;
bool get(const char* k,int32_t* v){auto it=store.find(k);if(it==store.end())return false;*v=it->second;return true;}
bool set(const char* k,int32_t v){store[k]=v;return true;}
struct Rng{uint64_t s;explicit Rng(uint64_t x):s(x*2654435761u+1){} uint32_t next(){s^=s<<13;s^=s>>7;s^=s<<17;return uint32_t(s);} double u(){return double(next())/4294967296.0;}};

void settings() {
    using namespace r14pause;
    Settings s;check(s.mode==M_RAMP && s.unc_md==500 && s.npause==20 && s.valid(),"defaults");
    store.clear();Settings o;check(load(get,o)==ST_NONE && o.mode==M_RAMP,"load nothing");
    Settings w;w.mode=M_WAIT;w.unc_md=1200;w.npause=0;check(save(set,w),"save");
    check(load(get,o)==ST_OK && o.mode==M_WAIT && o.unc_md==1200 && o.npause==0,"load ok");
    store["es_unc"]=49;check(load(get,o)==ST_BAD && o.mode==M_RAMP,"bad unc: defaults");
    store["es_unc"]=500;store["es_mode"]=3;check(load(get,o)==ST_BAD,"bad mode");
    Settings b;b.unc_md=5001;check(!b.valid() && !save(set,b),"unc range");b=Settings{};b.npause=1001;check(!b.valid(),"npause range");
    check(mode_of("ramp")==M_RAMP && mode_of("wait")==M_WAIT && mode_of("stop")==M_STOP && mode_of("x")<0,"mode names");
    std::printf("settings: defaults ramp / 500 md / 20, load none / ok / bad, ranges\n");
}
void release() {
    using namespace r14pause;
    Release r;uint64_t t=1000000;
    check(r.step(t,true)==P_HELD,"held");
    check(r.step(t+=10000,false)==P_DEBOUNCE,"debounce");
    // bounce: closed 150 ms, open 10 ms, closed again: the debounce starts over
    for(int i=0;i<15;++i)r.step(t+=10000,false);
    check(r.sub==P_DEBOUNCE,"still debouncing at 150 ms");
    check(r.step(t+=10000,true)==P_HELD,"a bounce holds again");
    r.step(t+=10000,false);
    uint64_t t0=t;while(r.sub!=P_SETTLE){r.step(t+=1000,false);}
    check(t-t0>=kDebounceUs && t-t0<kDebounceUs+2000,"debounced after 200 ms");
    const uint64_t s0=t;while(!r.settled(t)){r.step(t+=1000,false);}
    check(t-s0>=kSettleUs && t-s0<kSettleUs+2000,"settled after 1 s");
    check(r.step(t+=1000,true)==P_HELD && !r.settled(t),"a press after the settle holds");
    std::printf("release: 200 ms debounce (a bounce restarts it), 1 s settle\n");
}
void decide_rule() {
    using namespace r14pause;
    Settings s;
    check(decide(s,500,0)==N_RUN && decide(s,501,0)==N_REREF,"bound rule");
    check(decide(s,0,19)==N_RUN && decide(s,0,20)==N_REREF,"count rule");
    s.npause=0;check(decide(s,0,100000)==N_RUN,"npause 0 = never by count");
    Books b;b.acc[3]=1388;check(b.max_md(ppd_milli(1))==1000 && b.max_md(ppd_milli(2))==1999,"max_md gear 1 / 2");
    std::printf("decide: re-reference above es_unc (strictly) or at es_npause pauses (0: never)\n");
}

// ---- the cut against pulse-by-pulse truth ----
struct Block { int64_t t0; int32_t n[6]; };        // a block of 500 us: n signed pulses per lane, evenly spaced
// The time of pulse k (0-based) of n in a block starting t0: the renderer spaces a block's pulses evenly over its 1000 words.
inline double pulse_t(int64_t t0,int k,int n){return double(t0)+500.0*(double(k)+0.5)/double(n);}
struct Truth { int64_t worst=0; double sum_abs=0; long n=0; };
// One E-stop at the given rate (pulses/s per lane at the peak). Returns false when a lane's truth is outside its bound.
bool one_event(Rng& rng,int32_t rate,r14pause::Cut& cut,int32_t lost[6],int64_t& win_us) {
    const int per=int(int64_t(rate)*500/1000000);   // pulses per block at that rate (250 at 500 kpps)
    // 40 blocks of motion: each lane at +-per, reversing now and then (the game's motion), some blocks slower.
    std::vector<Block> bl(40);
    int32_t sgn[6];for(int a=0;a<6;++a)sgn[a]=(rng.next()&1)?1:-1;
    for(int i=0;i<40;++i){bl[i].t0=int64_t(i)*500;for(int a=0;a<6;++a){if(rng.next()%16==0)sgn[a]=-sgn[a];const int m=per-int(rng.next()%uint32_t(per/4+1));bl[i].n[a]=sgn[a]*m;}}
    // The loop opens at t_open (inside the motion). tau +-15 %; U12's Schmitt VT+ 1.3..2.0 V; GPIO21 0.825..2.475 V.
    const double tau=1100.0*(0.85+0.30*rng.u());
    auto cross=[&](double v){return -tau*std::log(1.0-v/3.3);};
    const double t_open=5000.0+rng.u()*8000.0;
    const double t_g=t_open+cross(1.3+0.7*rng.u());
    const double t_m=t_open+cross(0.825+1.65*rng.u());
    // The service: every 250 us from a random phase, each late by 0..50 us; it reads the pad at its start.
    const double ph=rng.u()*250.0;double t_ok=0,t_stop=0;
    for(int k=0;;++k){const double ts=ph+250.0*k+rng.u()*50.0;if(ts<t_m)t_ok=ts; else {t_stop=ts+2.0;break;}}
    const double t_close=std::fmin(t_g,t_stop+5.0);       // the MCU's own inhibit closes it too (5 us: within kGateLagUs)
    // The revoke: every block starting kRevokeLeadUs (100 us) or more after the inhibit is never played.
    cut=r14pause::Cut{};cut.have=true;cut.t_ok=int64_t(std::floor(t_ok));cut.t_stop=int64_t(std::ceil(t_stop));cut.lead=r14pause::kGateLeadUs;
    win_us=cut.hi()-cut.lo();
    for(int a=0;a<6;++a)lost[a]=0;
    for(const Block& b:bl) {
        if(double(b.t0)>=t_stop+100.0)continue;           // revoked
        r14pause::Played p;p.t0=b.t0;p.t1=b.t0+500;
        for(int a=0;a<6;++a){const int n=b.n[a]<0?-b.n[a]:b.n[a];if(b.n[a]>0)p.pos[a]=uint16_t(n); else p.neg[a]=uint16_t(n);
            for(int k=0;k<n;++k)if(pulse_t(b.t0,k,n)>=t_close)lost[a]+=b.n[a]>0?1:-1;}
        cut.add(p);
    }
    for(int a=0;a<6;++a)if(!r14pause::within(cut,a,lost[a]))return false;
    return true;
}
void cut_truth(int32_t rate,const char* name) {
    Rng rng(uint64_t(rate)+7);
    int bad=0;Truth t;int64_t worst_half=0;int64_t win_max=0;
    const int kEvents=100000;
    for(int e=0;e<kEvents;++e) {
        r14pause::Cut c;int32_t lost[6];int64_t w=0;
        if(!one_event(rng,rate,c,lost,w))++bad;
        if(w>win_max)win_max=w;
        for(int a=0;a<6;++a){const int64_t err=std::llabs(int64_t(lost[a])-c.est(a));if(err>t.worst)t.worst=err;t.sum_abs+=double(err);++t.n;if(c.half(a)>worst_half)worst_half=c.half(a);}
    }
    check(bad==0,"a lane's true loss outside the bound");
    std::printf("cut %s: %d events x 6 lanes, %d outside the bound; |true - est| mean %.1f worst %lld counts; largest bound half %lld counts"
        " (%.3f deg at gear 1, %.3f at gear 2); window <= %lld us\n",name,kEvents,bad,t.sum_abs/double(t.n),(long long)t.worst,(long long)worst_half,
        double(worst_half)/1388.889,double(worst_half)/694.444,(long long)win_max);
    // The books over 1, 10, 100 pauses: the accumulated bound against the accumulated true error (all lanes).
    for(int npause:{1,10,100}) {
        r14pause::Books b;int64_t err[6]={};
        for(int i=0;i<npause;++i){r14pause::Cut c;int32_t lost[6];int64_t w=0;one_event(rng,rate,c,lost,w);b.add(c);for(int a=0;a<6;++a)err[a]+=int64_t(lost[a])-c.est(a);}
        int64_t emax=0,amax=0;for(int a=0;a<6;++a){emax=std::max<int64_t>(emax,std::llabs(err[a]));amax=std::max<int64_t>(amax,b.acc[a]);check(std::llabs(err[a])<=b.acc[a],"accumulated error above the accumulated bound");}
        std::printf("  %s after %3d pauses in motion: true error <= %lld counts, bound %lld counts = %d md at gear 1 (es_unc 500: re-reference %s)\n",name,npause,
            (long long)emax,(long long)amax,b.max_md(r14pause::ppd_milli(1)),b.max_md(r14pause::ppd_milli(1))>500?"yes":"no");
    }
}
void at_rest() {
    // At rest nothing is in flight: the cut is exact (est 0, half 0) whatever the timing.
    r14pause::Cut c;c.have=true;c.t_ok=10000;c.t_stop=10250;
    r14pause::Played p;p.t0=9500;p.t1=10000;c.add(p);p.t0=10000;p.t1=10500;c.add(p);
    for(int a=0;a<6;++a)check(c.est(a)==0 && c.half(a)==0,"at rest: exact");
    // A block whose slot ends before the window: delivered; one starting after it: all lost (tail).
    r14pause::Cut d;d.have=true;d.t_ok=10000;d.t_stop=10250;
    p=r14pause::Played{};p.t0=8000;p.t1=8500;p.pos[0]=200;d.add(p);
    p=r14pause::Played{};p.t0=10500;p.t1=11000;p.neg[1]=100;d.add(p);
    check(d.est(0)==0 && d.half(0)==0 && d.est(1)==-100 && d.half(1)==0 && d.blocks_tail==1,"delivered / tail");
    std::printf("at rest: exact; delivered and tail blocks classed\n");
}
}

int main() {
    settings();release();decide_rule();at_rest();
    cut_truth(60000,"60 kpps");
    cut_truth(500000,"500 kpps");
    std::printf("%s (%d failures)\n",failures?"FAILED":"PASS",failures);
    return failures?1:0;
}
