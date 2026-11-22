// Build 31 (9a68a03) LiveShaper and LiveGen6, frozen: the oracle of css 0 in test_r14_live6_css.cpp.
// Generated from git show 9a68a03:controller/include/R14StreamM0Model.h lines 344..457; do not edit.
#pragma once
#include "R14StreamM0Model.h"
namespace b31 {
using namespace r14m0;
struct LiveShaper {
    int16_t ring[256];int32_t s40[32];
    int32_t win40,win200;uint32_t b;int64_t last_P;int32_t last_s;
    int32_t peak_hi,peak_lo,err_max;
    uint32_t n500,nfast,hit_rate,hit_acc,hit_win,hit_w100,hit_clamp;
    void reset() {
        for(int i=0;i<256;++i)ring[i]=0;
        for(int i=0;i<32;++i)s40[i]=0;
        win40=win200=0;b=0;last_P=0;last_s=0;peak_hi=peak_lo=err_max=0;
        n500=nfast=hit_rate=hit_acc=hit_win=hit_w100=hit_clamp=0;
    }
    static int32_t lo2(int32_t a,int32_t c){return a>c?a:c;}
    static int32_t hi2(int32_t a,int32_t c){return a<c?a:c;}
    // active: !done && !quit of the run. -> the pulses of this block (the target is P plus that).
    int32_t step(const LiveParams& p,bool active,bool stale,int64_t goal,int64_t P) {
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;
        int32_t st=0;
        if(active) {
            const int64_t e=goal-P;
            {const int64_t m=e<0?-e:e;if(m>err_max)err_max=int32_t(m);}
            const int32_t vb=p.vmax/kBlockRate;
            st=int32_t(e>vb?vb:e<-vb?-vb:e);
            if(int64_t(st)!=e)++hit_rate;
            if(!stale) {
                const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
                const int32_t alo=ref-p.acc-win40,ahi=ref+p.acc-win40;
                if(st<alo){st=alo;++hit_acc;} else if(st>ahi){st=ahi;++hit_acc;}
            }
            int32_t hlo=lo2(-vb,-p.w20-win40),hhi=hi2(vb,p.w20-win40);
            if(st<hlo){st=hlo;++hit_win;} else if(st>hhi){st=hhi;++hit_win;}
            if(p.w100) {
                const int32_t dlo=-p.w100-win200,dhi=p.w100-win200;
                if(st<dlo){st=dlo;++hit_w100;} else if(st>dhi){st=dhi;++hit_w100;}
                if(st<-vb)st=-vb; else if(st>vb)st=vb;
            }
            // Last: the clamp. Its interval holds 0 (|P| <= limit), so the rate bound stands.
            const int32_t clo=int32_t(-p.limit-P),chi=int32_t(p.limit-P);
            if(st<clo){st=clo;++hit_clamp;} else if(st>chi){st=chi;++hit_clamp;}
        }
        ring[b&255u]=int16_t(st);win40+=st;win200+=st;s40[b&31u]=win40;++b;last_P=P;last_s=st;
        const int64_t t=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(t>peak_hi)peak_hi=int32_t(t);
        if(t<peak_lo)peak_lo=int32_t(t);
        return st;
    }
};
struct LiveGen6 {
    LiveParams p;
    bool done=true,quit=false,div_end=false;
    // The mailbox: written by put6() under the engine lock, read by step() under the same lock.
    int32_t mail[kAxes]={};uint32_t mail_seq=0;int64_t mail_us=0;
    int32_t T[kAxes]={};uint32_t seen=0;int64_t t_upd=0;bool have=false;
    LiveShaper sh[kAxes];
    uint32_t updates=0,stale_blocks=0,stales=0,clamped_in=0,div_hits=0,div_over=0;
    int32_t div_peak=0;          // the largest spread seen on a judged block
    // How many driven lanes ran at 250 pulses (500k pps) in a block: n500_k[k] blocks with k lanes at 500k at once.
    uint32_t n500_k[kAxes+1]={};
    bool was_stale=false;
    LiveGen6(){for(int a=0;a<kAxes;++a)sh[a].reset();}
    // In place (the firmware's stack is small): every field as a new generator has it.
    void start(const LiveParams& lp,int64_t now) {
        p=lp;done=false;quit=false;div_end=false;mail_seq=0;mail_us=0;seen=0;t_upd=now;have=false;
        for(int a=0;a<kAxes;++a){mail[a]=0;T[a]=0;sh[a].reset();}
        updates=stale_blocks=stales=clamped_in=div_hits=div_over=0;div_peak=0;was_stale=false;
        for(int k=0;k<=kAxes;++k)n500_k[k]=0;
    }
    void put6(const int32_t t[kAxes],int64_t now){for(int a=0;a<kAxes;++a)mail[a]=t[a];++mail_seq;mail_us=now;}
    void land(){quit=true;}
    bool driven(int a) const {return ((uint32_t(p.axes)>>a)&1u)!=0;}
    void step(int64_t target[kAxes],const int64_t P[kAxes],int64_t now) {
        const bool active=!done && !quit;
        bool stale=false;
        if(active) {
            if(mail_seq!=seen) {
                // The whole set at once: one sequence number, one time, six targets.
                seen=mail_seq;t_upd=mail_us;have=true;++updates;
                for(int a=0;a<kAxes;++a) {
                    const int32_t v=mail[a];
                    T[a]=v>p.limit?p.limit:v<-p.limit?-p.limit:v;
                    if(T[a]!=v && driven(a))++clamped_in;
                }
            }
            stale=now-t_upd>int64_t(p.stale_ms)*1000;
            if(stale){++stale_blocks;if(!was_stale)++stales;}
            was_stale=stale;
        }
        int64_t emax=-1,emin=-1;int fast=0;
        for(int a=0;a<kAxes;++a) {
            if(!driven(a)){target[a]=P[a];continue;}
            const int64_t goal=(stale || !have)?P[a]:int64_t(T[a]);
            const int32_t st=sh[a].step(p,active,stale,goal,P[a]);
            target[a]=P[a]+st;
            if(st>=250 || st<=-250)++fast;
            int64_t e=goal-target[a];if(e<0)e=-e;
            if(emax<0 || e>emax)emax=e;
            if(emin<0 || e<emin)emin=e;
        }
        if(active)++n500_k[fast];
        if(active && !stale && have && emax>=0) {
            const int64_t spread=emax-emin;
            if(spread>div_peak)div_peak=int32_t(spread>INT32_MAX?INT32_MAX:spread);
            if(spread>p.div_max/2)++div_over;          // blocks above half the ceiling: the margin
            if(p.div_max && spread>p.div_max){++div_hits;quit=true;div_end=true;}
        }
    }
};
}
