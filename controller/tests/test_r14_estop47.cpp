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
    Settings s;check(s.mode==M_REHOME && s.unc_md==0 && s.npause==20 && s.gate==INT32_MIN && s.valid(),"defaults");
    store.clear();Settings o;check(load(get,o)==ST_NONE && o.mode==M_REHOME,"load nothing");
    Settings w;w.mode=M_WAIT;w.unc_md=1200;w.npause=0;check(save(set,w),"save");
    check(load(get,o)==ST_OK && o.mode==M_WAIT && o.unc_md==1200 && o.npause==0,"load ok");
    store["es_unc"]=-1;check(load(get,o)==ST_BAD && o.mode==M_REHOME,"bad unc: defaults");
    store["es_unc"]=500;store["es_mode"]=4;check(load(get,o)==ST_BAD,"bad mode");store["es_mode"]=3;store["es_gate"]=1501;check(load(get,o)==ST_BAD,"bad gate");store["es_gate"]=-700;check(load(get,o)==ST_OK && o.gate==-700 && o.mode==M_REHOME,"gate");
    Settings b;b.unc_md=5001;check(!b.valid() && !save(set,b),"unc range");b=Settings{};b.npause=1001;check(!b.valid(),"npause range");
    check(mode_of("ramp")==M_RAMP && mode_of("wait")==M_WAIT && mode_of("stop")==M_STOP && mode_of("rehome")==M_REHOME && mode_of("x")<0,"mode names");
    std::printf("settings: defaults rehome / 0 md / 20 / D unset, load none / ok / bad, ranges\n");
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
    check(decide(s,0,0)==N_REREF,"rehome (default): always re-reference");
    s.mode=M_RAMP;check(decide(s,0,0)==N_RUN && decide(s,1,0)==N_REREF,"ramp: any bound re-references (unc 0)");
    s.unc_md=500;
    check(decide(s,500,0)==N_RUN && decide(s,501,0)==N_REREF,"bound rule");
    check(decide(s,0,19)==N_RUN && decide(s,0,20)==N_REREF,"count rule");
    s.npause=0;check(decide(s,0,100000)==N_RUN,"npause 0 = never by count");
    Books b;b.acc[3]=1388;check(b.max_md(ppd_milli(1))==1000 && b.max_md(ppd_milli(2))==1999,"max_md gear 1 / 2");
    std::printf("decide: re-reference above es_unc (strictly) or at es_npause pauses (0: never)\n");
}

// ---- the cut against pulse-by-pulse truth ----
// The renderer's schedule: on a lane a block holds c pulses of one sign, pulse k rising at word start + floor(k * (1000 - start) / c)
// (R14StreamModel.h), start 0 for a block that continues the train, up to kStartMaxWords after a reversal.
struct Block { int64_t t0; int32_t n[6]; int start[6]; };
inline double pulse_t(const Block& b,int a,int k,int c){const int st=b.start[a];return double(b.t0)+0.5*double(st+(int64_t(k)*(1000-st))/c);}
// A board: the thresholds of its U12 and its GPIO21 and its RC, drawn once (the spread of the parts); per event a small drift.
struct BoardParts { double vt_u12,vt_mcu,tau; };
enum Way { POLLED=0, EDGE=1, CALIBRATED=2 };
// One E-stop at the given peak rate. Returns false when a lane's truth is outside its bound. err: |true - est| per lane.
bool one_event(Rng& rng,int32_t rate,const BoardParts& bp,int way,int32_t gate_cal,r14pause::Cut& cut,int32_t lost[6],int64_t err[6],bool steady=false) {
    const int per=int(int64_t(rate)*500/1000000);
    std::vector<Block> bl(40);
    int32_t sgn[6];for(int a=0;a<6;++a)sgn[a]=(rng.next()&1)?1:-1;
    // steady: the calibration's motion (the owner's procedure): every lane at a constant rate, no reversal near the pause.
    for(int i=0;i<40;++i){bl[i].t0=int64_t(i)*500;for(int a=0;a<6;++a){bool rev=!steady && rng.next()%16==0;if(rev)sgn[a]=-sgn[a];const int m=steady?per-a*per/12:per-int(rng.next()%uint32_t(per/4+1));bl[i].n[a]=sgn[a]*(m<1?1:m);bl[i].start[a]=rev?int(rng.next()%37):0;}}
    // this event: the board's parts with a drift (temperature, supply): tau +-2 %, each threshold +-20 mV
    const double tau=bp.tau*(0.98+0.04*rng.u());
    auto cross=[&](double v){return -tau*std::log(1.0-v/3.3);};
    const double t_open=5000.0+rng.u()*8000.0;
    const double t_g=t_open+cross(bp.vt_u12-0.02+0.04*rng.u());
    const double t_m=t_open+cross(bp.vt_mcu-0.02+0.04*rng.u());
    const double ph=rng.u()*250.0;double t_ok=0,t_stop=0;
    for(int k=0;;++k){const double ts=ph+250.0*k+rng.u()*50.0;if(ts<t_m)t_ok=ts; else {t_stop=ts+2.0;break;}}
    const double t_close=std::fmin(t_g,t_stop+5.0);
    r14pause::Raw raw;raw.have=true;raw.pad=true;raw.t_ok=int64_t(std::floor(t_ok));raw.t_stop=int64_t(std::ceil(t_stop));
    if(way!=POLLED){raw.have_edge=true;raw.t_edge=int64_t(std::floor(t_m+rng.u()*r14pause::kEdgeLatUs));}
    for(int a=0;a<6;++a)lost[a]=0;
    for(const Block& b:bl) {
        if(double(b.t0)>=t_stop+100.0)continue;
        if(double(b.t0)+500.0<double(raw.t_stop)-3000.0)continue;   // older than the past ring holds: delivered long before
        r14pause::Played p;p.t0=b.t0;p.t1=b.t0+500;
        for(int a=0;a<6;++a){const int c=b.n[a]<0?-b.n[a]:b.n[a];if(b.n[a]>0)p.pos[a]=uint16_t(c); else p.neg[a]=uint16_t(c);
            for(int k=0;k<c;++k)if(pulse_t(b,a,k,c)>=t_close)lost[a]+=b.n[a]>0?1:-1;}
        raw.put(p);
    }
    cut=r14pause::cut_of(raw,way==CALIBRATED?gate_cal:r14pause::kGateUnset);
    bool ok=true;
    for(int a=0;a<6;++a){err[a]=std::llabs(int64_t(lost[a])-cut.est(a));if(!r14pause::within(cut,a,lost[a]))ok=false;}
    return ok;
}
BoardParts draw_board(Rng& rng){BoardParts b;b.vt_u12=1.3+0.7*rng.u();b.vt_mcu=0.825+1.65*rng.u();b.tau=1100.0*(0.85+0.30*rng.u());return b;}
// D of a board at its nominal parts (what COM:ESTOP CAL measures): the gate's lead over GPIO21.
int32_t d_of(const BoardParts& b){auto cr=[&](double v){return -b.tau*std::log(1.0-v/3.3);};return int32_t(std::lround(cr(b.vt_mcu)-cr(b.vt_u12)));}
void cut_truth(int32_t rate,const char* name) {
    static const char* const kWay[3]={"polled (build 47)","edge timestamp, D not calibrated","edge timestamp, D calibrated"};
    for(int way=0;way<3;++way) {
        Rng rng(uint64_t(rate)+7+uint64_t(way)*1000);
        int bad=0;int64_t worst=0,worst_half=0,win_max=0;double sum=0;long n=0;
        const int kBoards=200,kEvents=500;
        for(int bdx=0;bdx<kBoards;++bdx) {
            const BoardParts bp=draw_board(rng);const int32_t g=d_of(bp);
            for(int e=0;e<kEvents;++e) {
                r14pause::Cut c;int32_t lost[6];int64_t err[6];
                if(!one_event(rng,rate,bp,way,g,c,lost,err))++bad;
                if(c.hi()-c.lo()>win_max)win_max=c.hi()-c.lo();
                for(int a=0;a<6;++a){if(err[a]>worst)worst=err[a];sum+=double(err[a]);++n;if(c.half(a)>worst_half)worst_half=c.half(a);}
            }
        }
        check(bad==0,"a lane's true loss outside the bound");
        std::printf("cut %s, %s: %d boards x %d events x 6 lanes, %d outside the bound; |true - est| mean %.1f worst %lld counts;"
            " bound (half) <= %lld counts = %.3f deg at gear 1 (%.3f at gear 2); window <= %lld us\n",name,kWay[way],kBoards,kEvents,bad,sum/double(n),(long long)worst,
            (long long)worst_half,double(worst_half)/1388.889,double(worst_half)/694.444,(long long)win_max);
    }
    // The books over 1, 10, 100 pauses, calibrated (one board).
    Rng rng(uint64_t(rate)+99);const BoardParts bp=draw_board(rng);const int32_t g=d_of(bp);
    for(int npause:{1,10,100}) {
        r14pause::Books b;int64_t err[6]={};
        for(int i=0;i<npause;++i){r14pause::Cut c;int32_t lost[6];int64_t e6[6];one_event(rng,rate,bp,CALIBRATED,g,c,lost,e6);b.add(c);for(int a=0;a<6;++a)err[a]+=int64_t(lost[a])-c.est(a);}
        int64_t emax=0,amax=0;for(int a=0;a<6;++a){emax=std::max<int64_t>(emax,std::llabs(err[a]));amax=std::max<int64_t>(amax,b.acc[a]);check(std::llabs(err[a])<=b.acc[a],"accumulated error above the accumulated bound");}
        std::printf("  %s calibrated, after %3d pauses in motion: true error <= %lld counts, bound %lld counts = %d md at gear 1\n",name,npause,
            (long long)emax,(long long)amax,b.max_md(r14pause::ppd_milli(1)));
    }
}
// The calibration: a board with a known D, pauses in motion booked with D unknown, the error a re-reference would find; D solved.
void calibration() {
    for(int32_t rate:{60000,500000}) {
        Rng rng(uint64_t(rate)+5);
        int64_t worst=0;int fails=0,outside=0;
        for(int trial=0;trial<50;++trial) {
            const BoardParts bp=draw_board(rng);const int32_t g=d_of(bp);
            r14pause::Books b;int32_t err[6]={};
            for(int i=0;i<20;++i){r14pause::Cut c;int32_t lost[6];int64_t e6[6];one_event(rng,rate,bp,EDGE,0,c,lost,e6,true);b.add(c);for(int a=0;a<6;++a)err[a]+=lost[a]-c.est(a);}
            // the re-reference sees believed - true = sum (lost - est)
            const r14pause::Cal r=r14pause::calibrate(b,err);
            if(!r.ok){++fails;continue;}
            // D is identifiable where the gate (not the board's own inhibit) closed first: there it must be found to 150 us.
            const int64_t d=r.d>g?r.d-g:g-r.d;if(g>=-300 && d>worst)worst=d;
            // And with the solved D every later pause of this board must stay inside its bound.
            for(int e=0;e<200;++e){r14pause::Cut c;int32_t lost[6];int64_t e6[6];if(!one_event(rng,rate,bp,CALIBRATED,int32_t(r.d),c,lost,e6))++outside;}
        }
        check(outside==0,"a pause booked with the solved D outside its bound");
        std::printf("  with the solved D: %d of 50 x 200 later pauses outside the bound\n",outside);
        check(fails<=8 && worst<=150,"the calibration refused too often or missed D by more than 150 us");
        std::printf("calibration at %d kpps: 50 boards (D %s), 20 pauses each: solved D within %lld us of the true D (%d refused)\n",rate/1000,"-1100..+1100",(long long)worst,fails);
    }
}
void at_rest() {
    // At rest nothing is in flight: the cut is exact (est 0, half 0) whatever the timing.
    r14pause::Cut c;c.have=true;c.t_ok=10000;c.t_stop=10250;c.lead=r14pause::kGateLeadUs;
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
    calibration();
    std::printf("%s (%d failures)\n",failures?"FAILED":"PASS",failures);
    return failures?1:0;
}
