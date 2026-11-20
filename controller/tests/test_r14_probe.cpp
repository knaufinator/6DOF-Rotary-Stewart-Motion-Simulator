// Stage-1 probes (R14ProbeModel.h): the block renderer against a sample model, the descriptor
// chain against a model of the DMA that reads links anywhere inside the guard, the width
// histogram, the command grammar and its refusals.
#include "R14ProbeModel.h"
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>
using namespace r14probe;
static long checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

// ── Renderer ──────────────────────────────────────────────────────────────────────────
static void renderer(Pattern pattern,uint32_t seed,uint32_t mask,int blocks,bool idle_between) {
    Rng rng(seed),gaps(seed*7+1);
    SampleModel pin[kPads];uint64_t total[kPads]={};
    std::vector<uint16_t> block(kBlockSamples),idle(kBlockSamples,0),before(kBlockSamples,0);
    int seam_both[kPads]={},first_at_0[kPads]={},last_at_996[kPads]={};
    for(int b=0;b<blocks;++b) {
        uint32_t counts[kPads];
        render(block.data(),pattern,uint32_t(b),mask,rng,counts);
        for(int i=0;i<kBlockSamples;++i)require((block[i]>>8)==(block[i]&0xff) && !(block[i]&0xf8),"sample bytes differ or a bit outside the pads");
        for(int p=0;p<kPads;++p) {
            total[p]+=counts[p];
            if(!((mask>>p)&1))require(counts[p]==0,"pad outside the mask rendered");
            // No pulse straddles a block: the last two samples are low.
            require(!((block[kBlockSamples-1]>>p)&1) && !((block[kBlockSamples-2]>>p)&1),"block does not end low");
            const bool at0=(block[0]>>p)&1,at996=(before[kBlockSamples-4]>>p)&1;
            if(at0)++first_at_0[p];
            if((block[kBlockSamples-4]>>p)&1)++last_at_996[p];
            if(at0 && at996)++seam_both[p];
            pin[p].feed(block.data(),kBlockSamples,p);
        }
        before=block;
        // The idle block may come between any two blocks (a late renderer): nothing changes.
        if(idle_between && (gaps.next()%5)==0) {
            const int n=1+int(gaps.next()%3);
            for(int k=0;k<n;++k)for(int p=0;p<kPads;++p)pin[p].feed(idle.data(),kBlockSamples,p);
            std::fill(before.begin(),before.end(),uint16_t(0));
        }
    }
    for(int p=0;p<kPads;++p) {
        pin[p].feed(idle.data(),kBlockSamples,p);
        require(pin[p].rises==total[p],"rendered count is not the edge count of the samples");
        if(!((mask>>p)&1)){require(total[p]==0,"masked pad has pulses");continue;}
        require(pin[p].min_low>=2,"a low shorter than 1.0 us");
        if(pattern==RANDOM || pattern==DENSE) {
            require(pin[p].min_high==2 && WidthHist::highest(pin[p].high)==2,"a high that is not 1.0 us");
            require(pin[p].low[2]>0,"no 1.0 us low");
        }
        if(pattern==RANDOM) {
            require(total[p]>uint64_t(blocks)*150 && total[p]<uint64_t(blocks)*250,"random density");
            require(first_at_0[p]>blocks/4 && last_at_996[p]>blocks/4,"seam places not used");
            if(!idle_between)require(seam_both[p]>blocks/8,"no pulse pair across a seam");
            require(pin[p].low[2]>0 && pin[p].low[3]>0 && pin[p].low[6]>0 && pin[p].low[1]==0,"low widths of the random pattern");   // longer lows only across a seam
        }
        if(pattern==DENSE)require(total[p]==uint64_t(blocks)*250,"dense count");
        if(pattern==SEAM) {
            require(total[p]==uint64_t((blocks/8)*4),"seam pattern count");
            require(pin[p].high[2]>0 && pin[p].high[65]>0 && WidthHist::lowest(pin[p].high)==2,"seam pattern highs");
            for(int i=3;i<65;++i)require(pin[p].high[i]==0,"seam pattern: a high between 1.0 us and 50 us");
            require(pin[p].low[2]==uint32_t(blocks/8) && WidthHist::lowest(pin[p].low)==2,"seam pattern: the low across the seam");
        }
        if(pattern==EMPTY)require(total[p]==0,"empty pattern");
    }
}
static void renderer_seeded() {
    std::vector<uint16_t> a(kBlockSamples),b(kBlockSamples),c(kBlockSamples);
    uint32_t ca[kPads],cb[kPads],cc[kPads];
    Rng r1(1234),r2(1234),r3(1235);
    bool differs=false;
    for(int i=0;i<200;++i) {
        render(a.data(),RANDOM,uint32_t(i),7,r1,ca);render(b.data(),RANDOM,uint32_t(i),7,r2,cb);render(c.data(),RANDOM,uint32_t(i),7,r3,cc);
        require(a==b && ca[0]==cb[0] && ca[1]==cb[1] && ca[2]==cb[2],"same seed, different blocks");
        if(a!=c)differs=true;
    }
    require(differs,"another seed renders the same blocks");
    Rng zero(0);require(zero.s!=0,"seed 0 stalls the generator");
}

// ── Chain against a DMA that reads each link somewhere inside the guard ───────────────
struct Dma {
    int cur=kIdleX;int64_t slot=0,offset=0;int32_t lead_lo=0,lead_hi=0;Rng rng{99};int32_t lead=0;
    int64_t read_time() const {return (slot+1)*kBlockUs+offset-lead;}
    void draw(){lead=lead_lo+(lead_hi>lead_lo?int32_t(rng.next()%uint32_t(lead_hi-lead_lo+1)):0);}
};
static void chain_case(uint32_t seed,int32_t guard,int32_t lead_lo,int32_t lead_hi,int64_t offset,int ticks,bool stalls,int want) {
    Chain chain;chain.reset(0,guard,int32_t(offset));
    if(!want)want=chain.want();
    Dma dma;dma.offset=offset;dma.lead_lo=lead_lo;dma.lead_hi=lead_hi;dma.rng=Rng(seed+5);dma.draw();
    Rng rng(seed);
    int content[kRing];for(int i=0;i<kRing;++i)content[i]=-1;
    int rendered=0,played=0;uint64_t over_sum=0,begun_sum=0;
    std::vector<uint32_t> size;
    std::vector<int64_t> begins;size_t begun=0,over=0;      // when each played block starts on the pin
    int64_t now=0;uint32_t late=0;int64_t last_slot=-1;uint32_t idle_gaps=0;
    auto advance=[&](int64_t until) {
        while(dma.read_time()<until) {
            dma.cur=chain.next[dma.cur];++dma.slot;dma.draw();
            if(dma.cur<kRing) {
                const int d=dma.cur;
                require(content[d]==played,"block replayed, skipped or out of order (slot "+std::to_string(dma.slot)+")");
                require(chain.block[d].used && !chain.block[d].staged && chain.block[d].lo<=dma.slot && dma.slot<=chain.block[d].hi,"block played outside its slot bounds");
                if(last_slot>=0 && dma.slot!=last_slot+1)++idle_gaps;
                last_slot=dma.slot;
                begins.push_back(dma.slot*kBlockUs+dma.offset);
                ++played;
            }
        }
        while(begun<begins.size() && begins[begun]<=until)begun_sum+=size[begun++];
        while(over<begins.size() && begins[over]+kBlockUs<=until)over_sum+=size[over++];
    };
    auto apply=[&](const Chain::Patch* p,int n){for(int i=0;i<n;++i)require(chain.next[p[i].desc]==p[i].next,"patch list differs from the links");};
    for(int t=0;t<ticks;++t) {
        now+=250+int64_t(rng.next()%40);
        if(stalls && (rng.next()%97)==0){now+=int64_t(rng.next()%20000);++late;}      // the renderer is late
        advance(now);
        Chain::Patch patch[4];
        apply(patch,chain.maintain(now,patch));
        for(int k=0;k<2;++k) {
            if(chain.live?chain.ahead(now)>=chain.want():chain.staged>=want)break;
            const int d=chain.free_block();
            if(d<0)break;
            uint32_t counts[kPads]={1+rng.next()%250,rng.next()%250,0};
            const int n=chain.link(now,d,counts,patch);
            require(n>0,"a free block not taken");
            apply(patch,n);
            content[d]=rendered++;size.push_back(counts[0]);
        }
        if(!chain.live && chain.staged>=want)apply(patch,chain.enter(now,patch));
        // What a counter may show: between the blocks surely over and the blocks possibly begun.
        uint64_t lo[kPads],hi[kPads];chain.bounds(now,lo,hi);
        require(lo[0]<=over_sum,"lower bound counts a block that still plays");
        require(hi[0]>=begun_sum,"upper bound misses a block that plays");
        require(lo[0]<=hi[0] && hi[0]<=chain.linked[0],"bounds out of order");
    }
    // The end of a run: what is staged is entered, then nothing more.
    for(int t=0;t<200 && !chain.quiet(now);++t) {
        now+=250;advance(now);
        Chain::Patch patch[4];
        apply(patch,chain.maintain(now,patch));
        if(!chain.live)apply(patch,chain.enter(now,patch));
    }
    now+=20000;advance(now);
    Chain::Patch patch[4];chain.maintain(now,patch);
    require(chain.quiet(now),"not quiet at the end");
    require(played==rendered,"linked blocks that never played: "+std::to_string(rendered-played));
    require(dma.cur>=kRing && chain.next[kIdleX]==kIdleX && chain.next[kIdleY]==kIdleY,"the hardware does not end in a self-linked idle");
    require(chain.retired[0]==chain.linked[0] && chain.blocks==uint64_t(rendered),"totals");
    uint64_t lo[kPads],hi[kPads];chain.bounds(now,lo,hi);
    require(lo[0]==chain.linked[0] && hi[0]==chain.linked[0] && lo[1]==chain.linked[1],"bounds at rest");
    if(stalls)require(late>0 && chain.missed>1 && chain.entries>1,"the run had no late renderer");
    else if(want==chain.want() && guard<=1500) {
        // An entry with want() blocks and a renderer on time: one entry, no gap, to the end.
        require(chain.entries==1 && chain.missed==1 && idle_gaps==0,"the stream did not continue: entries "+std::to_string(chain.entries)+" gaps "+std::to_string(idle_gaps));
        require(rendered>ticks/2-20,"too few blocks: "+std::to_string(rendered));
    }
}
static void chain_run(uint32_t seed,int32_t guard,int32_t lead_lo,int32_t lead_hi,int64_t offset,int ticks,bool stalls,int want) {
    try{chain_case(seed,guard,lead_lo,lead_hi,offset,ticks,stalls,want);}
    catch(const std::exception& e) {
        throw std::runtime_error(std::string(e.what())+" [seed "+std::to_string(seed)+" guard "+std::to_string(guard)+" lead "+std::to_string(lead_lo)+".."+
            std::to_string(lead_hi)+" offset "+std::to_string(offset)+" stalls "+std::to_string(int(stalls))+" want "+std::to_string(want)+"]");
    }
}
static void chain_rules() {
    Chain c;c.reset(1000,1000);Chain::Patch p[4];uint32_t n1[kPads]={10,20,30};
    require(c.quiet(0) && c.free_block()==0 && c.want()==5 && c.ahead(5000)==0,"fresh chain");
    require(c.maintain(5000,p)==0 && c.enter(5000,p)==0,"maintain and enter on a fresh chain");
    // Staging: out of the hardware's reach, each block falls into the other idle.
    require(c.link(5000,0,n1,p)==1 && p[0].desc==0 && p[0].next==kIdleY && c.staged==1 && !c.live && c.linked[0]==0,"first staged block");
    require(c.link(5000,0,n1,p)==0,"a block in use linked again");
    require(c.link(5000,1,n1,p)==2 && p[0].desc==1 && p[0].next==kIdleY && p[1].desc==0 && p[1].next==1 && c.staged==2,"second staged block");
    require(!c.quiet(1000000),"quiet with blocks staged");
    require(c.maintain(1000000,p)==0 && c.block[0].used,"a staged block retired");
    // Entry at 5000: slots at 1000+500s, so slot 8 starts at 5000; with the guard, 8..10.
    require(c.enter(5000,p)==1 && p[0].desc==kIdleX && p[0].next==0,"entry patch");
    require(c.block[0].lo==8 && c.block[0].hi==10 && c.block[1].lo==9 && c.block[1].hi==11 && c.live && c.idle==kIdleY && c.restore==kIdleX && c.staged==0,"entry interval");
    require(c.linked[0]==20 && c.linked[2]==60 && c.blocks==2 && c.entries==1 && c.ahead(5000)==1,"entry totals");
    require(c.enter(5000,p)==0,"entry into a live chain");
    // Append while the tail's link is surely unread: before start(9+1)-1000 = 5000. Too late.
    require(c.link(5000,2,n1,p)==1 && !c.live && c.missed==1 && c.staged==1 && p[0].desc==2 && p[0].next==kIdleX,"append inside the guard is staged for the other idle");
    require(c.enter(5200,p)==0,"second entry before the first idle links to itself again");
    require(c.maintain(c.start(10),p)==0 && c.maintain(c.start(10)+1,p)==1 && p[0].desc==kIdleX && p[0].next==kIdleX,"idle restored when the entry is surely read");
    // The next entry is from the other idle, a slot after the old tail at least.
    require(c.enter(c.start(10)+1,p)==1 && p[0].desc==kIdleY && p[0].next==2 && c.block[2].lo==11 && c.block[2].hi==13 && c.idle==kIdleX,"second entry");
    require(c.maintain(c.start(12),p)==0 && c.block[1].used && !c.block[0].used && c.maintain(c.start(12)+1,p)==0 && !c.block[1].used && c.retired[1]==40,"retire");
    require(!c.quiet(c.start(14)-1) && c.quiet(c.start(14)),"quiet");
    // A chain far enough ahead takes appends.
    Chain b;b.reset(0,400);
    require(b.want()==3,"want with a short guard");
    require(b.link(10,0,n1,p)==1 && b.link(10,1,n1,p)==2 && b.enter(10,p)==1 && b.block[0].lo==1 && b.block[0].hi==1 && b.block[1].lo==2,"entry with a short guard: never slot 0");
    require(b.link(1090,2,n1,p)==2 && p[0].desc==2 && p[0].next==kIdleY && p[1].desc==1 && p[1].next==2 && b.block[2].lo==3 && b.live,"append before the guard");
    require(b.link(1600,3,n1,p)==1 && !b.live && b.staged==1,"append at the guard");
    require(b.linked[0]==30 && b.blocks==3 && b.entries==1,"totals");
    // The settle time delays retiring and quiet.
    Chain s;s.reset(0,400,100);
    require(s.link(10,0,n1,p)==1 && s.enter(10,p)==1 && !s.quiet(1099) && s.quiet(1100),"settle and quiet");
    uint64_t lo[kPads],hi[kPads];
    s.bounds(499,lo,hi);require(lo[0]==0 && hi[0]==0,"bounds before the slot");
    s.bounds(500,lo,hi);require(lo[0]==0 && hi[0]==10,"bounds in the slot");
    s.bounds(1099,lo,hi);require(lo[0]==0 && hi[0]==10,"bounds inside the settle time");
    s.bounds(1100,lo,hi);require(lo[0]==10 && hi[0]==10,"bounds after");
    require(s.maintain(1100,p)==1 && s.block[0].used && s.maintain(1101,p)==0 && !s.block[0].used && s.missed==1,"retire after the settle time");
}

// ── Width histogram ───────────────────────────────────────────────────────────────────
static void widths() {
    uint32_t t=0;
    require(WidthHist::reading(0,0,0,0,t)==0,"nothing captured yet is a reading");
    require(WidthHist::reading(1000,1080,1000,1080,t)==1 && t==80,"high");
    require(WidthHist::reading(2000,1080,2000,1080,t)==2 && t==920,"low");
    require(WidthHist::reading(1000,1080,1160,1080,t)==0 && WidthHist::reading(1000,1080,1000,1240,t)==0,"torn reading taken");
    require(WidthHist::reading(0xfffffff0u,0x40u,0xfffffff0u,0x40u,t)==1 && t==0x50,"high across the counter wrap");
    require(WidthHist::reading(0x40u,0xfffffff0u,0x40u,0xfffffff0u,t)==2 && t==0x50,"low across the counter wrap");
    WidthHist h;
    h.add(1,80,40,3);h.add(1,82,40,3);h.add(2,78,40,3);h.add(2,120,40,3);h.add(2,40*500,40,3);
    require(h.n==5 && h.off==0 && h.shorts==0 && h.high[2]==2 && h.low[2]==1 && h.low[3]==1 && h.low[65]==1,"bins");
    h.add(1,84,40,3);require(h.off==1 && h.high[2]==3,"off the 0.5 us grid");
    h.add(1,40,40,3);require(h.shorts==1 && h.high[1]==1,"short high");
    h.add(2,61,40,3);require(h.shorts==2 && h.off==2 && h.low[2]==2,"0.76 us low: short and off the grid");
    h.add(0,0,40,3);require(h.torn==1 && h.n==8,"torn");
    require(WidthHist::lowest(h.high)==1 && WidthHist::highest(h.low)==65 && WidthHist::lowest(WidthHist().low)==-1,"range");
}

// ── Gate ──────────────────────────────────────────────────────────────────────────────
static void gate() {
    require(gate_force(kGateLow,kLatchNow)==(1u<<6) && gate_force(kGateHigh,kLatchTep)==((2u<<6)|2u) && gate_force(kGateOff,kLatchTez)==1u,"gen_force values");
    require(gate_expected(kGateRelease,1)==2 && gate_expected(kGateRelease,7)==14 && gate_expected(kGateHighPulse,5)==1 && gate_expected(kGateHighRelease,1)==-1,"expected pulses");
    require(gate_judged(1,kLatchTep) && gate_judged(2,kLatchTez) && !gate_judged(1,kLatchTea) && !gate_judged(1,kLatchNow) && !gate_judged(3,kLatchTep),"judged");
}

// ── Grammar and refusals ──────────────────────────────────────────────────────────────
static Verb verb(const char* text){Command c;return parse(text,c)?c.verb:V_NONE;}
static void grammar() {
    Command c;
    require(verb("?")==V_STATUS && verb(" ENTER")==V_ENTER && verb(" EXIT")==V_EXIT && verb(" RESULT?")==V_RESULT && verb(" LAST?")==V_LAST,"plain words");
    require(verb(" STREAM CLOSE")==V_CLOSE && verb(" STREAM STOP")==V_STOP,"stream words");
    require(parse(" STREAM OPEN",c) && c.verb==V_OPEN && c.a[0]==0 && c.a[1]==1000,"open defaults");
    require(parse(" STREAM OPEN 3 400",c) && c.a[0]==3 && c.a[1]==400,"open");
    require(parse(" STREAM RUN 77 1000000000 2000 5",c) && c.verb==V_RUN && c.a[0]==77 && c.pulses==1000000000ull && c.a[1]==2000 && c.a[2]==5 && c.a[3]==7,"run");
    require(parse(" STREAM RUN 77 4000000000000 1 0 1",c) && c.pulses==4000000000000ull && c.a[3]==1,"run, long, pad 0 only");
    require(parse(" STREAM WIDTH 1 2 9 5000",c) && c.verb==V_WIDTH && c.a[0]==1 && c.a[1]==2 && c.a[2]==9 && c.a[3]==5000,"width");
    require(parse(" STREAM LEAD 200",c) && c.verb==V_LEAD && c.a[0]==200,"lead");
    require(parse(" STREAM STALL 300 0",c) && c.verb==V_STALL && c.a[0]==300 && parse(" STREAM STALL 10 1",c) && c.a[1]==1,"stall");
    require(parse(" STREAM CYCLE 50 2",c) && c.verb==V_CYCLE && c.a[0]==50 && c.a[1]==2,"cycle");
    require(verb(" STREAM PANIC REBOOT")==V_PANIC && verb(" STREAM HANG REBOOT")==V_HANG && verb(" STREAM RESET REBOOT")==V_RESET,"restart tests");
    require(parse(" GATE 1 2 1 1000 3 0 4000 250",c) && c.verb==V_GATE && c.a[0]==1 && c.a[1]==2 && c.a[2]==1 && c.a[3]==1000 && c.a[4]==3 && c.a[5]==0 && c.a[6]==4000 && c.a[7]==250,"gate");
    require(parse(" HIST? 1 48",c) && c.verb==V_HIST && c.a[0]==1 && c.a[1]==48,"hist");
    const char* refused[]={"",""," ","X"," ENTER 1"," ENTERX"," enter"," STREAM"," STREAM OPEN 4"," STREAM OPEN 0 99"," STREAM OPEN 0 4001",
        " STREAM OPEN 1 1000 2"," STREAM RUN"," STREAM RUN 0 100 10 0"," STREAM RUN 1 0 10 0"," STREAM RUN 1 100 0 0"," STREAM RUN 1 100 10 8",
        " STREAM RUN 1 100 10 0 6"," STREAM RUN 1 100 10 0 8"," STREAM RUN 1 4000000000001 10 0"," STREAM RUN 1 -5 10 0"," STREAM RUN 1 1e9 10 0",
        " STREAM RUN 1 99999999999999999999 10 0"," STREAM WIDTH 2 0 1 100"," STREAM WIDTH 0 3 1 100"," STREAM WIDTH 0 0 1 9"," STREAM LEAD 0",
        " STREAM LEAD 10001"," STREAM STALL 0 0"," STREAM STALL 1001 0"," STREAM STALL 101 1"," STREAM STALL 10 2"," STREAM STALL 10",
        " STREAM CYCLE 0 0"," STREAM CYCLE 5 3"," STREAM PANIC"," STREAM PANIC NOW"," STREAM HANG"," STREAM RESET"," STREAM PANIC REBOOT 1",
        " GATE"," GATE 2 2 1 10 1 0 0 1"," GATE 1 3 1 10 1 0 0 1"," GATE 1 16 1 10 1 0 0 1"," GATE 1 2 0 10 1 0 0 1"," GATE 1 2 4 10 1 0 0 1",
        " GATE 1 2 1 0 1 0 0 1"," GATE 1 2 1 10 0 0 0 1"," GATE 1 2 1 10 65 0 0 1"," GATE 1 2 1 10 1 5 4 1"," GATE 1 2 1 10 1 0 4001 1",
        " GATE 1 2 1 10 1 0 0 0"," GATE 1 2 1 10 1 0 0"," HIST?"," HIST? 2 0"," HIST? 0 66","?x"," STATUS"," RESULT"};
    for(const char* r:refused)require(verb(r)==V_NONE,std::string("taken: '")+r+"'");
    // Refusals. Read-only words: any time.
    for(Verb v:{V_STATUS,V_RESULT,V_LAST,V_HIST})for(int s=0;s<8;++s)require(admit(v,s&1,s&2,s&4)==R_OK,"read-only word refused");
    const Verb acting[]={V_OPEN,V_CLOSE,V_RUN,V_WIDTH,V_LEAD,V_STALL,V_CYCLE,V_STOP,V_PANIC,V_HANG,V_RESET,V_GATE};
    for(Verb v:acting)for(int s=0;s<4;++s)require(admit(v,false,s&1,s&2)==R_NO_HOLD,"acting word taken without the hold");
    for(Verb v:acting)if(v!=V_STOP)require(admit(v,true,true,true)==R_BUSY && admit(v,true,false,true)==R_BUSY,"taken while a test runs");
    require(admit(V_STOP,true,true,true)==R_OK && admit(V_STOP,true,false,false)==R_OK,"stop refused");
    for(Verb v:{V_RUN,V_WIDTH,V_LEAD,V_STALL,V_CYCLE,V_PANIC,V_HANG,V_RESET})
        require(admit(v,true,false,false)==R_NOT_OPEN && admit(v,true,true,false)==R_OK,"stream test and the open state");
    require(admit(V_OPEN,true,true,false)==R_OPEN && admit(V_OPEN,true,false,false)==R_OK,"open twice");
    require(admit(V_GATE,true,true,false)==R_OPEN && admit(V_GATE,true,false,false)==R_OK,"gate with the stream open (both use MCPWM group 1 and pad IO3)");
    require(admit(V_CLOSE,true,false,false)==R_OK && admit(V_CLOSE,true,true,false)==R_OK,"close");
    for(Refusal r:{R_NO_HOLD,R_BUSY,R_NOT_OPEN,R_OPEN})require(refusal_text(r)[0]!=0,"refusal without a text");
    require(kPadGpio[0]==3 && kPadGpio[1]==45 && kPadGpio[2]==46,"pads");
}

// --parse: full command lines on stdin ("COM:PRB ..."), one per line; each is printed with
// the verb the firmware parser gives it (0: refused). For the host tool's test: every command
// the tool can send is one the board takes. Exit 0 if all are taken.
static int parse_lines() {
    char line[512];int refused=0;
    while(std::fgets(line,sizeof(line),stdin)) {
        size_t n=std::strlen(line);
        while(n && (line[n-1]=='\n' || line[n-1]=='\r'))line[--n]=0;
        if(!n)continue;
        Command c;
        const bool ok=!std::strncmp(line,"COM:PRB",7) && parse(line+7,c);
        std::printf("%d %s\n",ok?int(c.verb):0,line);
        if(!ok)++refused;
    }
    return refused?1:0;
}
int main(int argc,char** argv){try{
    if(argc==2 && !std::strcmp(argv[1],"--parse"))return parse_lines();
    renderer_seeded();
    for(uint32_t seed:{1u,2u,77u,0xdeadbeefu}) {
        renderer(RANDOM,seed,7,4000,false);renderer(RANDOM,seed,7,4000,true);renderer(RANDOM,seed,1,800,true);renderer(RANDOM,seed,5,800,false);
    }
    renderer(DENSE,1,7,400,false);renderer(DENSE,1,3,400,true);renderer(SEAM,1,7,800,false);renderer(EMPTY,1,7,100,true);
    chain_rules();
    for(uint32_t seed=1;seed<=6;++seed) {
        for(int stalls=0;stalls<2;++stalls) {
            chain_run(seed,1000,0,1000,0,40000,stalls,0);       // links read anywhere inside the guard
            chain_run(seed,1000,0,0,0,20000,stalls,0);          // at the last moment
            chain_run(seed,1000,1000,1000,0,20000,stalls,0);    // at the first
            chain_run(seed,400,30,400,30,20000,stalls,0);       // short guard, the pins 30 us behind the timer
            chain_run(seed,1500,500,1500,100,20000,stalls,0);
            chain_run(seed,4000,0,4000,0,20000,stalls,0);       // more than the ring holds: bursts
            chain_run(seed,1000,0,1000,0,20000,stalls,1);       // entries of one block: a gap after each
            chain_run(seed,1000,0,1000,0,20000,stalls,2);
        }
    }
    widths();gate();grammar();
    std::printf("r14 probe model: ok, %ld checks\n",checks);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"r14 probe model: FAILED: %s\n",e.what());return 1;}}
