// Build 33 (917fd50) LiveGen, LiveShaper and LiveGen6, frozen: the oracle of test_r14_live_caps.cpp section 6
// (build 33b keeps every step where its window look-ahead does not bind). Generated from
// git show 917fd50:controller/include/R14StreamM0Model.h lines 301..377 and 394..654 (less kCssDefault); do not edit.
#pragma once
#include "R14StreamM0Model.h"
namespace b33 {
using namespace r14m0;
struct LiveGen {
    LiveParams p;
    bool done=true,quit=false;
    // The mailbox: written by put() under the engine lock, read by step() under the same lock.
    int32_t mail=0;uint32_t mail_seq=0;int64_t mail_us=0;
    int32_t T=0;uint32_t seen=0;int64_t t_upd=0;bool have=false;
    // The rules' memory: what every block planned (as P shows it a block later), and its sums.
    int16_t ring[256]={};int32_t s40[32]={};
    int32_t win40=0,win200=0;uint32_t b=0;int64_t last_P=0;int32_t last_s=0;
    // What it did.
    int32_t peak_hi=0,peak_lo=0,err_max=0;
    uint32_t updates=0,stale_blocks=0,stales=0,n500=0,nfast=0,hit_rate=0,hit_acc=0,hit_win=0,hit_w100=0,hit_clamp=0,clamped_in=0;
    bool was_stale=false;
    LiveGen(){}
    LiveGen(const LiveParams& lp,int64_t now){start(lp,now);}
    // In place (the firmware's stack is small): every field as a new generator has it.
    void start(const LiveParams& lp,int64_t now) {
        p=lp;done=false;quit=false;mail=0;mail_seq=0;mail_us=0;T=0;seen=0;t_upd=now;have=false;
        for(int i=0;i<256;++i)ring[i]=0;
        for(int i=0;i<32;++i)s40[i]=0;
        win40=win200=0;b=0;last_P=0;last_s=0;peak_hi=peak_lo=err_max=0;
        updates=stale_blocks=stales=n500=nfast=hit_rate=hit_acc=hit_win=hit_w100=hit_clamp=clamped_in=0;was_stale=false;
    }
    void put(int32_t target,int64_t now){mail=target;++mail_seq;mail_us=now;}
    void land(){quit=true;}
    static int32_t lo2(int32_t a,int32_t c){return a>c?a:c;}
    static int32_t hi2(int32_t a,int32_t c){return a<c?a:c;}
    void step(int64_t target[kAxes],int64_t P,int64_t now) {
        // The block planned last time may have been cut by the renderer (a reversal): the rules
        // count what P shows was planned.
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;              // the sums of the blocks before this one in each window
        int32_t st=0;
        if(!done && !quit) {
            if(mail_seq!=seen) {
                seen=mail_seq;t_upd=mail_us;have=true;++updates;
                T=mail>p.limit?p.limit:mail<-p.limit?-p.limit:mail;
                if(T!=mail)++clamped_in;
            }
            const bool stale=now-t_upd>int64_t(p.stale_ms)*1000;
            if(stale){++stale_blocks;if(!was_stale)++stales;}
            was_stale=stale;
            const int64_t goal=(stale || !have)?P:int64_t(T);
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
        target[0]=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(target[0]>peak_hi)peak_hi=int32_t(target[0]);
        if(target[0]<peak_lo)peak_lo=int32_t(target[0]);
    }
};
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
    // ---- Build 31css: step() above in three parts, for the coherent speed scale (LiveGen6::css_steps).
    // step() itself is not touched: css 0 runs it as build 31 did. pre() + chain() + post() is step()
    // of an active block, line for line (PC test: test_r14_live6_css.cpp checks it against step()).
    // pre: the rules' memory of the blocks before this one (step()'s first lines).
    void pre(int64_t P) {
        if(b) {
            const int32_t real=int32_t(P-last_P),d=real-last_s;
            if(d){ring[(b-1u)&255u]=int16_t(real);win40+=d;win200+=d;s40[(b-1u)&31u]+=d;}
        }
        const int32_t old40=b>=40u?ring[(b-40u)&255u]:0,old200=b>=200u?ring[(b-200u)&255u]:0;
        win40-=old40;win200-=old200;
    }
    // The steps this block may take untouched by any rule of a fresh block (after pre()): the
    // intersection of the rate, accel, window, dwell and clamp intervals of chain(). lo > hi: the
    // lane's own rules disagree this block (chain() then decides, the later rule winning).
    void bounds(const LiveParams& p,int64_t P,int32_t& lo,int32_t& hi) const {
        const int32_t vb=p.vmax/kBlockRate;
        const int32_t ref=b>=20u?s40[(b-20u)&31u]:0;
        lo=lo2(lo2(-vb,ref-p.acc-win40),-p.w20-win40);
        hi=hi2(hi2(vb,ref+p.acc-win40),p.w20-win40);
        if(p.w100){lo=lo2(lo,-p.w100-win200);hi=hi2(hi,p.w100-win200);}
        lo=lo2(lo,int32_t(-p.limit-P));hi=hi2(hi,int32_t(p.limit-P));
    }
    // The rules of step() applied to a proposed step e (step() gives them goal - P), with their counters.
    int32_t chain(const LiveParams& p,bool stale,int64_t e,int64_t P) {
        const int32_t vb=p.vmax/kBlockRate;
        int32_t st=int32_t(e>vb?vb:e<-vb?-vb:e);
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
        const int32_t clo=int32_t(-p.limit-P),chi=int32_t(p.limit-P);
        if(st<clo){st=clo;++hit_clamp;} else if(st>chi){st=chi;++hit_clamp;}
        return st;
    }
    // post: the block's step into the rules' memory and the counters (step()'s last lines).
    void post(int32_t st,int64_t P) {
        ring[b&255u]=int16_t(st);win40+=st;win200+=st;s40[b&31u]=win40;++b;last_P=P;last_s=st;
        const int64_t t=P+st;
        const int32_t m=st<0?-st:st;
        if(m>=250)++n500;
        if(m>125)++nfast;
        if(t>peak_hi)peak_hi=int32_t(t);
        if(t<peak_lo)peak_lo=int32_t(t);
    }
};
// Build 31css: the coherent speed scale of a six-axis run (LiveParams::css 1, COM:LIVE6CFG css 1).
// Owner msg 93: "all six arms share one speed scale, so the shape is kept and only timing stretches".
// Per fresh block with a target in hand: e[a] = T[a] - P[a] for every lane; s = n/d is the largest
// fraction in [0,1] with s*e[a] inside lane a's bounds() for every lane (the lane that binds gives
// n/d = its bound / its e exactly). On a reversal the accel floors may allow no s >= 0: then s = 0
// (build 32c, css review F1): every lane that may hold holds, and only a lane whose own accel floor
// forbids stopping moves, by chain() from the proposal 0, which is the least step its floor allows
// (the step css 0 takes on that lane too). Build 31css took the largest s < 0 there, which stepped
// every lane with a residual back along the line, also lanes at rest or able to stop (the drag of
// review F1; its smallest scale printed negative, e.g. -546 permille). Every lane proposes round(s*e[a]) (nearest),
// and that proposal still goes through the lane's own chain() as the last word, so every lane keeps
// every rule exactly as at css 0. The six steps are then one vector along e: the commanded six-count
// set moves on the straight line to the target set, and whatever is not taken this block stays in
// T - P (the residual) for the next. Rounding: per lane a carry (Q12, at most half a pulse) of the
// fraction not taken, so a lane's rounding does not build up along the line (without it a lane at
// 0.488 of the binding lane's speed ran 17 pulses ahead over a 41,000-pulse move, PC test 4).
// Books: each step is a whole number booked as P + step, as at css 0. A proposal that chain() moved (the lane's accel floor forbids stopping that fast, or its
// own rules disagree) is counted css_forced: that block is the only place a lane leaves the line,
// and the divergence ceiling (unchanged) stays the backstop. Stale, no target, done/quit: css 0 code.
// Bound on the products (READ-FROM-CODE): |e| <= 2*limit <= 2*live_max_now() (at most 2 x 83,334 at gear 1, R14Gear.h),
// 0 <= n <= vb <= 250 once chosen, so n*|e| fits in int32 (4.2e7); the choice of n/d compares in int64 (a bound
// may be as low as -15,600 on a reversal). css_min_pm is the smallest s of the run in [0, 1] (never negative
// from build 32c; 1000: never below 1).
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
    // Build 31css (p.css 1): blocks shaped by the shared scale, of them with s < 1, with s = 0 while a
    // lane had a residual, with a proposal chain() moved (a lane off the line); the smallest s < 1 as n/d
    // (0 <= s from build 32c: a reversal holds, s = 0, and is counted in css_hold).
    uint32_t css_blocks=0,css_scaled=0,css_hold=0,css_forced=0;int32_t css_min_n=1,css_min_d=1;
    int32_t carry[kAxes]={};     // per lane, Q12 pulses toward its target: the rounding left over (css_steps)
    LiveGen6(){for(int a=0;a<kAxes;++a)sh[a].reset();}
    // In place (the firmware's stack is small): every field as a new generator has it.
    void start(const LiveParams& lp,int64_t now) {
        p=lp;done=false;quit=false;div_end=false;mail_seq=0;mail_us=0;seen=0;t_upd=now;have=false;
        for(int a=0;a<kAxes;++a){mail[a]=0;T[a]=0;sh[a].reset();}
        updates=stale_blocks=stales=clamped_in=div_hits=div_over=0;div_peak=0;was_stale=false;
        for(int k=0;k<=kAxes;++k)n500_k[k]=0;
        css_blocks=css_scaled=css_hold=css_forced=0;css_min_n=css_min_d=1;
        for(int a=0;a<kAxes;++a)carry[a]=0;
    }
    // The smallest scale of the run, permille (1000: never below 1).
    int32_t css_min_pm() const {return int32_t((int64_t(css_min_n)*1000)/css_min_d);}
    // Build 31css: the six steps of a fresh block with a target in hand under the shared scale (see above).
    void css_steps(int32_t st6[kAxes],const int64_t P[kAxes]) {
        int32_t e[kAxes],lo[kAxes],hi[kAxes];
        int32_t n=1,d=1;bool moved=false;
        for(int a=0;a<kAxes;++a) {
            if(!driven(a))continue;
            LiveShaper& h=sh[a];
            h.pre(P[a]);
            const int64_t e64=int64_t(T[a])-P[a];
            {const int64_t m=e64<0?-e64:e64;if(m>h.err_max)h.err_max=int32_t(m);}
            e[a]=int32_t(e64);
            h.bounds(p,P[a],lo[a],hi[a]);
            if(e[a])moved=true;
            if(lo[a]>hi[a])continue;                       // its own rules disagree: chain() decides
            // s*e[a] inside [lo, hi]: s <= hi/e (e > 0), s <= -lo/-e (e < 0). The fractions compared
            // cross-multiplied in 64 bits (a bound may be far below 0 on a reversal: -15600 x 166668).
            if(e[a]>0){if(int64_t(hi[a])*d<int64_t(n)*e[a]){n=hi[a];d=e[a];}}
            else if(e[a]<0){if(-int64_t(lo[a])*d<int64_t(n)*-e[a]){n=-lo[a];d=-e[a];}}
        }
        // Build 32c (css review F1): s < 0 means a lane's accel floor keeps it going away from its target this
        // block (a reversal). Then s = 0: the lanes that may hold hold, and chain() moves only the lanes that must
        // move, each by the least step its floor allows (forced). No lane is ever stepped against its target
        // unless its own rules ask it.
        if(n<0)n=0;
        ++css_blocks;
        if(n<d && moved){++css_scaled;if(n*css_min_d<css_min_n*d){css_min_n=n;css_min_d=d;}if(!n)++css_hold;}
        bool forced=false;
        for(int a=0;a<kAxes;++a) {
            if(!driven(a))continue;
            int32_t x=e[a];
            if(n!=d && e[a]) {
                // s*|e| = q/d: the whole pulses, and the part left (Q12) with the lane's carry, rounded to the
                // nearest; what is not taken stays in the carry (|carry| <= half a pulse), so a lane's rounding
                // never builds up along the line. A step that is a whole number takes no carry.
                const int32_t m=e[a]<0?-e[a]:e[a];
                const int32_t q=n*m,whole=q/d,rem=q-whole*d;
                if(rem) {
                    const int32_t y=(whole<<12)+((rem<<12)+d/2)/d+(e[a]<0?-carry[a]:carry[a]);
                    int32_t xm=(y+2048)>>12;                  // y >= -2048: floor of y + 1/2
                    if(xm>m)xm=m;
                    const int32_t left=y-(xm<<12);
                    carry[a]=e[a]<0?-left:left;
                    x=e[a]<0?-xm:xm;
                } else {x=e[a]<0?-whole:whole;carry[a]=0;}
            } else carry[a]=0;
            // Inside the lane's bounds the rules leave x as it is (rounded s*e is within half a pulse of
            // them); outside, only when the bounds of another lane or its own forbid the line this block.
            if(lo[a]<=hi[a]){if(x<lo[a]){x=lo[a];carry[a]=0;forced=true;} else if(x>hi[a]){x=hi[a];carry[a]=0;forced=true;}}
            const int32_t st=sh[a].chain(p,false,x,P[a]);
            if(st!=x){forced=true;carry[a]=0;}
            sh[a].post(st,P[a]);
            st6[a]=st;
        }
        if(forced)++css_forced;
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
        // Build 31css: the shared scale on a fresh block with a target in hand; every other block
        // (and every block at css 0) is build 31's per-lane step().
        int32_t st6[kAxes];
        const bool css=p.css && active && !stale && have;
        if(css)css_steps(st6,P); else for(int a=0;a<kAxes;++a)carry[a]=0;   // a carry lives over css blocks only
        for(int a=0;a<kAxes;++a) {
            if(!driven(a)){target[a]=P[a];continue;}
            const int64_t goal=(stale || !have)?P[a]:int64_t(T[a]);
            const int32_t st=css?st6[a]:sh[a].step(p,active,stale,goal,P[a]);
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
