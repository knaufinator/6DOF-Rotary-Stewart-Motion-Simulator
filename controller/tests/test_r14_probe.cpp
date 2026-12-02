// Stage-1 probes (R14ProbeModel.h): the block renderer against a sample model, the descriptor
// chain against a model of the DMA that reads links anywhere inside the guard, the width
// histogram, the command grammar and its refusals.
#include "R14ProbeModel.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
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

// The verdict of COM:PRB STREAM WIDTH (width_ok) on what the pin of pad 0 shows for a pattern:
// as rendered, with idle blocks between (a late renderer), and with one all-low sample
// repeated or dropped at a seam, the fault the test exists to find.
static WidthHist pin_hist(Pattern pattern,int blocks,int idle_every,int fault_block,int fault) {
    Rng rng(5);
    std::vector<uint16_t> all,block(kBlockSamples),idle(kBlockSamples,0);
    for(int b=0;b<blocks;++b) {
        uint32_t counts[kPads];
        render(block.data(),pattern,uint32_t(b),7,rng,counts);
        all.insert(all.end(),block.begin(),block.end());
        if(b==fault_block && fault>0)all.push_back(0);     // the last sample of a block is low: once more
        if(b==fault_block && fault<0)all.pop_back();       // or not at all
        if(idle_every && b%idle_every==idle_every-1)all.insert(all.end(),idle.begin(),idle.end());
    }
    // Runs between two edges, as the capture reads them: 40 ticks a sample.
    WidthHist h;
    size_t start=0;bool first=true;
    for(size_t i=1;i<=all.size();++i) {
        if(i<all.size() && (all[i]&1)==(all[start]&1))continue;
        if(!first && i<all.size())h.add((all[start]&1)?1:2,uint32_t(i-start)*40u,40,3);
        first=false;start=i;
    }
    return h;
}
static void width_verdict() {
    // As rendered, and with the stream falling into its idle block now and then.
    for(int idle_every:{0,3,7}) {
        require(width_ok(kWidthRandom,pin_hist(RANDOM,400,idle_every,-1,0)),"random pattern refused");
        require(width_ok(kWidthSeam,pin_hist(SEAM,400,idle_every==3?0:idle_every,-1,0)),"seam pattern refused");
        require(width_ok(kWidthDense,pin_hist(DENSE,400,idle_every,-1,0)),"dense pattern refused");
    }
    // Block 8 of the seam pattern ends with a pulse; block 9 starts high: the low between is the seam.
    const WidthHist seam=pin_hist(SEAM,400,0,-1,0);
    require(seam.low[2]>0 && seam.high[65]>0 && !WidthHist::between(seam.low,3,64),"seam pattern: the low across the seam is not 2 samples");
    const WidthHist dense=pin_hist(DENSE,400,0,-1,0);
    require(dense.high[2]==dense.n-dense.low[2] && !WidthHist::between(dense.low,3,65) && !WidthHist::between(dense.high,3,65),"dense pattern: a width that is not 2 samples");
    // One low sample repeated at a seam: a 1.5 us low. Caught where every low is 1.0 us.
    require(pin_hist(SEAM,400,0,8,1).low[3]==1 && !width_ok(kWidthSeam,pin_hist(SEAM,400,0,8,1)),"seam: a repeated low sample passed");
    require(pin_hist(DENSE,400,0,8,1).low[3]==1 && !width_ok(kWidthDense,pin_hist(DENSE,400,0,8,1)),"dense: a repeated low sample passed");
    require(!width_ok(kWidthDense,pin_hist(DENSE,400,5,13,1)),"dense with idle blocks: a repeated low sample passed");
    // One dropped: a 0.5 us low.
    require(pin_hist(DENSE,400,0,8,-1).shorts==1 && !width_ok(kWidthDense,pin_hist(DENSE,400,0,8,-1)),"dense: a dropped low sample passed");
    require(!width_ok(kWidthSeam,pin_hist(SEAM,400,0,8,-1)),"seam: a dropped low sample passed");
    // The random pattern has lows of 2..6 samples and more across a seam: a repeated low does
    // not show there (why the dense mode exists). Stated, so that nobody reads more into mode 0.
    require(width_ok(kWidthRandom,pin_hist(RANDOM,400,0,8,1)),"random: the repeated low sample is seen after all (update the notes)");
    // Single faults by hand.
    WidthHist h;
    require(!width_ok(kWidthRandom,h) && !width_ok(kWidthSeam,h) && !width_ok(kWidthDense,h),"no reading passed");
    h.add(1,80,40,3);h.add(2,80,40,3);
    require(width_ok(kWidthRandom,h) && width_ok(kWidthSeam,h) && width_ok(kWidthDense,h),"2 and 2");
    WidthHist a=h;a.add(1,120,40,3);
    require(!width_ok(kWidthRandom,a) && !width_ok(kWidthSeam,a) && !width_ok(kWidthDense,a),"a 1.5 us high passed");
    a=h;a.add(1,40*100,40,3);
    require(!width_ok(kWidthRandom,a) && width_ok(kWidthSeam,a) && !width_ok(kWidthDense,a),"the long high belongs to the seam pattern only");
    a=h;a.add(2,40*5,40,3);
    require(width_ok(kWidthRandom,a) && !width_ok(kWidthSeam,a) && !width_ok(kWidthDense,a),"a 2.5 us low");
    a=h;a.add(2,40*1002,40,3);
    require(width_ok(kWidthRandom,a) && width_ok(kWidthSeam,a) && width_ok(kWidthDense,a),"the idle block refused");
    a=h;a.add(2,84,40,3);
    require(!width_ok(kWidthRandom,a) && !width_ok(kWidthSeam,a) && !width_ok(kWidthDense,a),"off the grid passed");
    a=WidthHist();a.add(1,80,40,3);a.add(2,40*1002,40,3);
    require(!width_ok(kWidthSeam,a) && !width_ok(kWidthDense,a),"no 1.0 us low read, and passed");
    // The event word of the DMA: only the two FIFO-underflow bits are an underflow.
    require(kDmaUdf==0xa0u && udf_bits(0x0bu)==0 && udf_bits(0x0fu)==0 && udf_bits(0x2bu)==0x20u && udf_bits(0x8bu)==0x80u && udf_bits(0xffffffffu)==0xa0u,"underflow bits");
}

// ── The hold against the start of a test ──────────────────────────────────────────────
static void claims() {
    std::atomic<bool> busy{false},hold{false};
    const auto closed=[]{return false;};const auto open=[]{return true;};
    require(claim_start(busy,hold)==R_NO_HOLD && !busy.load(),"a test claimed without the hold");
    require(!claim_release(busy,hold,closed) && !busy.load(),"released with no hold");
    hold=true;
    require(claim_start(busy,hold)==R_OK && busy.load(),"claim refused");
    require(claim_start(busy,hold)==R_BUSY && busy.load(),"claimed twice");
    require(!claim_release(busy,hold,closed) && hold.load() && busy.load(),"released under a test");
    busy=false;
    require(!claim_release(busy,hold,open) && hold.load() && !busy.load(),"released with the stream open");
    require(claim_release(busy,hold,closed) && !hold.load() && !busy.load(),"release refused");
    require(claim_start(busy,hold)==R_NO_HOLD && !busy.load(),"a test claimed after the release");
    // Two tasks, as on the board: one starts tests, the other gives the hold back and takes
    // it again (only with nothing claimed, as COM:PRB ENTER comes from the same task as EXIT).
    // With a claim taken the hold stands until the claim is given up.
    hold=true;
    std::atomic<bool> go{true};std::atomic<long> started{0},released{0},broken{0};
    std::thread starter([&]{
        while(go.load()) {
            if(claim_start(busy,hold)!=R_OK)continue;
            for(int i=0;i<50;++i)if(!hold.load())++broken;
            ++started;busy.store(false);
        }
    });
    std::thread releaser([&]{
        while(go.load()) {
            if(claim_release(busy,hold,closed)){++released;hold.store(true);}      // EXIT, then ENTER
        }
    });
    for(int waited=0;waited<10000 && (started.load()<20000 || released.load()<20000);++waited)std::this_thread::sleep_for(std::chrono::milliseconds(1));
    go=false;starter.join();releaser.join();
    require(started.load()>=1000 && released.load()>=1000,"the two tasks did not both run: started "+std::to_string(started.load())+" released "+std::to_string(released.load()));
    require(broken.load()==0,"the hold was given back under a claimed test, "+std::to_string(broken.load())+" times");
    std::printf("r14 probe model: hold race: %ld starts against %ld releases, 0 broken\n",started.load(),released.load());
}

// ── What a restart leaves behind ──────────────────────────────────────────────────────
static void down() {
    Last l{};
    l.hw[0]=1;l.hw[1]=2;l.hw[2]=3;
    l.linked[0]=1000;l.linked[1]=900;l.fire[0]=990;l.fire[1]=895;l.fire[2]=990;      // 10, 5, 10 linked and not yet out
    l.at_fire[1]=32760;l.at_fire[2]=100;l.at_fire[3]=200;
    const auto raw=[&](uint32_t* r,long a,long b,long f){r[0]=0;r[1]=uint32_t((32760+a)%kCountLimit);r[2]=uint32_t(100+b);r[3]=uint32_t(200+f);};
    // Reset: no handler. Not judged without the counters at the boot.
    DownVerdict v=judge_down(l,true);
    require(!v.judged && !v.ok,"reset judged with no measurement");
    l.boot_clk=1;raw(l.b1,10,5,10);raw(l.b2,10,5,10);
    v=judge_down(l,true);
    require(v.judged && v.ok && v.boot[0]==10 && v.boot[1]==5 && v.boot[2]==10 && v.extra_boot[0]==0 && !v.moving,"reset with all the linked pulses out and no more");
    raw(l.b1,4,0,4);raw(l.b2,4,0,4);
    v=judge_down(l,true);require(v.judged && v.ok && v.extra_boot[0]==-6 && v.extra_boot[1]==-5,"reset that cut the stream short");
    raw(l.b1,11,5,11);raw(l.b2,11,5,11);
    v=judge_down(l,true);require(v.judged && !v.ok && v.extra_boot[0]==1,"reset: one pulse too many passed");
    raw(l.b1,10,5,10);raw(l.b2,10,6,10);
    v=judge_down(l,true);require(v.judged && !v.ok && v.moving && v.extra_boot[1]==1,"reset: pad 1 extra passed");
    raw(l.b1,3,5,3);raw(l.b2,7,5,7);
    v=judge_down(l,true);require(v.judged && !v.ok && v.moving,"reset: counters still moving at the boot passed");
    l.boot_clk=2;raw(l.b1,10,5,10);raw(l.b2,10,5,10);
    v=judge_down(l,true);require(!v.judged && !v.ok,"reset judged with the counters unclocked");
    // Panic and hang: the handler readings, and the boot readings when they are valid.
    l.boot_clk=0;std::memset(l.b1,0,sizeof(l.b1));std::memset(l.b2,0,sizeof(l.b2));
    v=judge_down(l,false);require(!v.judged && !v.ok,"panic judged without the handler");
    l.hooked=1;raw(l.p1,6,5,6);raw(l.p2,10,5,10);
    v=judge_down(l,false);
    require(v.judged && v.ok && v.out1[0]==6 && v.out2[0]==10 && v.extra[0]==0 && v.extra[1]==0,"panic, handler readings only");
    raw(l.p2,12,5,12);
    v=judge_down(l,false);require(v.judged && !v.ok && v.extra[0]==2 && v.extra[2]==2,"panic: two pulses too many passed");
    raw(l.p2,10,5,10);l.boot_clk=3;raw(l.b1,10,5,10);raw(l.b2,10,5,10);
    v=judge_down(l,false);require(v.judged && v.ok,"panic, handler and boot readings");
    raw(l.b1,300,5,300);raw(l.b2,300,5,300);
    v=judge_down(l,false);require(v.judged && !v.ok && v.extra_boot[0]==290,"panic: pulses after the handler passed");
    raw(l.b1,10,5,10);raw(l.b2,10,5,11);
    v=judge_down(l,false);require(v.judged && !v.ok && v.moving,"panic: moving at the boot passed");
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
    require(parse(" STREAM OPEN",c) && c.verb==V_OPEN && c.a[0]==0 && c.a[1]==2000,"open defaults");
    require(parse(" STREAM OPEN 3 400",c) && c.a[0]==3 && c.a[1]==400 && c.a[2]==1000,"open");
    require(parse(" STREAM RUN 77 1000000000 2000 5",c) && c.verb==V_RUN && c.a[0]==77 && c.pulses==1000000000ull && c.a[1]==2000 && c.a[2]==5 && c.a[3]==7,"run");
    require(parse(" STREAM RUN 77 4000000000000 1 0 1",c) && c.pulses==4000000000000ull && c.a[3]==1,"run, long, pad 0 only");
    require(parse(" STREAM WIDTH 1 2 9 5000",c) && c.verb==V_WIDTH && c.a[0]==1 && c.a[1]==2 && c.a[2]==9 && c.a[3]==5000,"width");
    require(parse(" STREAM WIDTH 2 0 1 100",c) && c.verb==V_WIDTH && c.a[0]==2,"width, dense");
    require(parse(" STREAM LEAD 200",c) && c.verb==V_LEAD && c.a[0]==200,"lead");
    require(parse(" STREAM STALL 300 0",c) && c.verb==V_STALL && c.a[0]==300 && parse(" STREAM STALL 10 1",c) && c.a[1]==1,"stall");
    require(parse(" STREAM CYCLE 50 2",c) && c.verb==V_CYCLE && c.a[0]==50 && c.a[1]==2,"cycle");
    require(verb(" STREAM PANIC REBOOT")==V_PANIC && verb(" STREAM HANG REBOOT")==V_HANG && verb(" STREAM RESET REBOOT")==V_RESET,"restart tests");
    require(parse(" GATE 1 2 1 1000 3 0 4000 250",c) && c.verb==V_GATE && c.a[0]==1 && c.a[1]==2 && c.a[2]==1 && c.a[3]==1000 && c.a[4]==3 && c.a[5]==0 && c.a[6]==4000 && c.a[7]==250,"gate");
    require(parse(" HIST? 1 48",c) && c.verb==V_HIST && c.a[0]==1 && c.a[1]==48,"hist");
    const char* refused[]={"",""," ","X"," ENTER 1"," ENTERX"," enter"," STREAM"," STREAM OPEN 32"," STREAM OPEN 0 99"," STREAM OPEN 0 4001",
        " STREAM OPEN 1 1000 2"," STREAM RUN"," STREAM RUN 0 100 10 0"," STREAM RUN 1 0 10 0"," STREAM RUN 1 100 0 0"," STREAM RUN 1 100 10 8",
        " STREAM RUN 1 100 10 0 6"," STREAM RUN 1 100 10 0 8"," STREAM RUN 1 4000000000001 10 0"," STREAM RUN 1 -5 10 0"," STREAM RUN 1 1e9 10 0",
        " STREAM RUN 1 99999999999999999999 10 0"," STREAM WIDTH 3 0 1 100"," STREAM WIDTH 0 3 1 100"," STREAM WIDTH 0 0 1 9"," STREAM LEAD 0",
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

// ── Build 14 (stage S1 of the stream engine) ─────────────────────────────────────────────
static int rises(const std::vector<uint16_t>& b,int bit){int n=0;for(size_t i=1;i<b.size();++i)if(((b[i]>>bit)&1) && !((b[i-1]>>bit)&1))++n;return n;}
static void build14() {
    Command c;
    // The blocks of the bit walk and of the skew test.
    std::vector<uint16_t> b(kBlockSamples,0xffff);
    for(int bit=0;bit<kWalkLines;++bit) {
        render_bit(b.data(),bit,kWalkPulses);
        int high=0;
        for(int i=0;i<kBlockSamples;++i){require(!(b[i]&~(1u<<bit)),"bit walk: another bit set");if(b[i])++high;}
        require(rises(b,bit)==kWalkPulses && high==2*kWalkPulses && !b[0] && !b[kRawAt-1] && b[kRawAt] && b[kRawAt+1] && !b[kRawAt+2] && !b[kRawAt+3] && b[kRawAt+4] &&
            !b[kBlockSamples-1],"bit walk: five pulses of 1.0 us, 1.0 us apart");
    }
    render_pair(b.data(),3,11);
    for(int i=0;i<kBlockSamples;++i)require(b[i]==((i>=kRawAt && i<kRawAt+kPairWords)?uint16_t((1u<<3)|(1u<<11)):0),"pair: one high on both bits in the same words");
    render_pair(b.data(),5,5);
    require(b[kRawAt]==(1u<<5) && rises(b,5)==1,"pair of one line");
    // The verdict of the walk.
    uint16_t map[kWalkLines];
    for(int l=0;l<kWalkLines;++l)map[l]=uint16_t(1u<<l);
    require(walk_order(map)==0,"walk: every line its own bit");
    map[4]=uint16_t(1u<<5);require(walk_order(map)==-1,"walk: one line wrong");
    map[4]=uint16_t((1u<<4)|(1u<<12));require(walk_order(map)==-1,"walk: one line plays two bits");
    for(int l=0;l<kWalkLines;++l)map[l]=uint16_t(1u<<(l^8));
    require(walk_order(map)==1,"walk: the bytes swapped");
    map[0]=0;require(walk_order(map)==-1,"walk: a dead line");
    // LIVE: 64 blocks dense, 64 all low, 64 random, 64 all low.
    {
        Rng rng(5);uint32_t n[kPads];uint64_t random_total=0;
        for(uint32_t i=0;i<512;++i) {
            render(b.data(),LIVE,i,7,rng,n);
            const uint32_t k=(i>>6)&3;
            for(int p=0;p<kPads;++p) {
                require(uint32_t(rises(b,p)+((b[0]>>p)&1))==n[p],"live: count against the samples");
                if(k==0)require(n[p]==250,"live: dense section");
                if(k==1 || k==3)require(n[p]==0,"live: low section");
                if(k==2)random_total+=n[p];
            }
        }
        require(random_total>1000,"live: random section empty");
    }
    // A chain of 250 us or 1000 us blocks (STREAM LEAD at 500 or 2000 words).
    {
        Chain q;q.reset(1000,2000,100,250);Chain::Patch p[4];uint32_t n1[kPads]={1,1,1};
        require(q.start(4)==2000 && q.slot_from(1001)==1 && q.slot_from(1250)==1 && q.slot_now(1249)==0 && q.slot_now(1250)==1 && q.want()==11,"250 us slots");
        require(q.link(3000,0,n1,p)==1 && q.enter(3000,p)==1 && q.block[0].lo==8 && q.block[0].hi==q.block[0].lo+8,"250 us blocks: the guard is eight slots");
        require(!q.quiet(q.start(q.block[0].hi+1)+99) && q.quiet(q.start(q.block[0].hi+1)+100),"250 us blocks: quiet");
        q.reset(1000,2000,100,1000);
        require(q.start(4)==5000 && q.want()==5 && q.link(3000,0,n1,p)==1 && q.enter(3000,p)==1 && q.block[0].lo==2 && q.block[0].hi==4,"1000 us blocks");
        Chain plain;plain.reset(0,1000);
        require(plain.block_us==kBlockUs && plain.start(3)==1500,"the block of a plain chain");
    }
    // The descriptor address against the time bound.
    {
        Chain q;q.reset(0,2000,100);Chain::Patch p[4];uint32_t n1[kPads]={1,1,1};int64_t lo=0,hi=0;
        require(q.link(5000,0,n1,p)==1 && q.link(5000,1,n1,p)==2 && q.enter(5000,p)==1,"address: chain");
        const int64_t l0=q.block[0].lo,h0=q.block[0].hi;
        require(l0==10 && h0==14,"address: time bound of the first block");
        require(!eof_window(q,-1,0,6000,lo,hi) && !eof_window(q,kRing,0,6000,lo,hi) && !eof_window(q,5,0,6000,lo,hi),"address: no linked block");
        // Block 0 truly in slot 12: ends on the pin at 6500, flag 47..50 us before. Read at 6400 (not yet) and 6460.
        require(eof_window(q,0,6400,6460,lo,hi) && lo==12 && hi==12,"address: one slot");
        // Reads 250 us apart with the pins 100 us late at most: still one or two slots, and the true one among them.
        for(int64_t late=0;late<=100;late+=10)for(int64_t at=0;at<250;at+=7) {
            const int64_t flag=q.start(13)+late-48,t2=flag+at,t1=t2-250;
            require(eof_window(q,0,t1,t2,lo,hi) && lo<=12 && hi>=12 && hi-lo<=1,"address: the true slot is inside, two slots at most");
        }
        // The address names the block long before or after its time bound: disagreement.
        require(!eof_window(q,0,3000,3250,lo,hi),"address: before the bound");
        require(!eof_window(q,0,9000,9250,lo,hi),"address: after the bound");
        // A long gap between reads (a stall): the whole bound again, never more.
        require(eof_window(q,0,0,20000,lo,hi) && lo==l0 && hi==h0,"address: a stalled reader learns nothing");
        Chain s;s.reset(0,2000,100);
        require(s.link(5000,3,n1,p)==1 && !eof_window(s,3,5000,6000,lo,hi),"address: a staged block");
    }
    // The block rendered while the address is watched is never the one the DMA named last.
    {
        Chain q;q.reset(0,2000,100);Chain::Patch p[4];uint32_t n1[kPads]={1,1,1};
        require(q.free_block()==0 && free_other(q,0)==1 && free_other(q,1)==0 && free_other(q,-1)==0 && free_other(q,kRing)==0,"free_other: an empty ring");
        require(q.link(5000,1,n1,p)==1 && free_other(q,0)==2 && free_other(q,2)==0 && free_other(q,1)==0,"free_other: used blocks are skipped");
        for(int i=0;i<kRing;++i)q.block[i].used=i!=7;
        require(free_other(q,3)==7 && free_other(q,7)<0,"free_other: the last free block");
    }
    // Coverage of the address watch.
    require(!addr_covered(0,0) && !addr_covered(0,10) && !addr_covered(11,10),"coverage: nothing seen, or more seen than linked");
    require(addr_covered(10,10) && addr_covered(8,10) && !addr_covered(7,10),"coverage: two blocks at the end of a run");
    require(addr_covered(57600000ull-57602,57600000ull) && !addr_covered(57600000ull-57603,57600000ull),"coverage: one block in a thousand");
    require(!addr_covered(28800000ull,57600000ull),"coverage: every other block unseen");
    // The limits and the verdict of STOPS.
    require(stops_limit(true,2000,100)==700 && stops_limit(false,2000,100)==2700 && stops_limit(false,1900,100)==2700 && stops_limit(false,2001,100)==3200 &&
        stops_limit(false,0,0)==600 && stops_limit(true,5000,0)==600,"STOPS limit");
    {
        StopsSum g;g.asked=g.n=100;g.cleared_min=1;g.exact=g.linked=true;
        require(stops_ok(g),"STOPS: a clean run by the time bound");
        StopsSum v=g;v.none=1;require(!stops_ok(v),"STOPS: a stop that found no chain live");
        v=g;v.cleared_min=0;require(!stops_ok(v),"STOPS: a stop that cleared nothing");
        v=g;v.late=1;require(!stops_ok(v),"STOPS: a late pulse counts in mode 0 too");
        v=g;v.bad=1;require(!stops_ok(v),"STOPS: bad");
        v=g;v.over=1;require(!stops_ok(v),"STOPS: over");
        v=g;v.stuck=1;require(!stops_ok(v),"STOPS: stuck");
        v=g;v.live_bad=1;require(!stops_ok(v),"STOPS: live_bad");
        v=g;v.exact=false;require(!stops_ok(v),"STOPS: counts differ");
        v=g;v.linked=false;require(!stops_ok(v),"STOPS: no pulse linked at all");
        v=g;v.udf=true;require(!stops_ok(v),"STOPS: FIFO underflow");
        v=g;v.n=99;require(!stops_ok(v),"STOPS: not every stop made");
        v=g;v.asked=v.n=0;require(!stops_ok(v),"STOPS: none asked");
        v=g;v.eof=true;require(!stops_ok(v),"STOPS: end-of-frame flag on and the address disagreed, mode 0");
        v.addr_ok=true;require(stops_ok(v),"STOPS: mode 0 with the address agreeing");
        v=g;v.narrow=true;v.addr_ok=true;v.narrows=100;require(!stops_ok(v),"STOPS: mode 1 without the flag");
        v.eof=true;require(stops_ok(v),"STOPS: a clean run with the address");
        v.narrows=99;require(!stops_ok(v),"STOPS: a chain the address never cut");
        v.narrows=100;v.addr_ok=false;require(!stops_ok(v),"STOPS: mode 1 and the address disagreed");
        // Build 15: the first fill of a stop has kStopFillUs; one that took longer fails the
        // run whatever the counts say, and so does a first fill revoke() did not name.
        v=g;v.late_clear=1;require(!stops_ok(v),"STOPS: a first fill later than its time");
        v=g;v.first_bad=1;require(!stops_ok(v),"STOPS: a first fill that is not the first of revoke()");
        v=g;v.after_link=1;require(!stops_ok(v),"STOPS: a block linked behind a hard stop");
        require(kRenderLimitUs==150,"RENDER limit");
    }
    // Grammar.
    require(parse(" STREAM OPEN 5 2000 500",c) && c.verb==V_OPEN && c.a[0]==5 && c.a[2]==500 && parse(" STREAM OPEN 7 100 2000",c) && c.a[2]==2000 &&
        parse(" STREAM OPEN 4",c) && c.a[0]==4 && c.a[1]==2000 && c.a[2]==1000,"open with the block size");
    require(parse(" STREAM WALK 3",c) && c.verb==V_WALK && c.a[0]==3,"walk");
    require(parse(" STREAM ADDR 1000000000 2000",c) && c.verb==V_ADDR && c.pulses==1000000000ull && c.a[1]==2000,"addr");
    require(parse(" STREAM STOPS 10000 1 7",c) && c.verb==V_STOPS && c.a[0]==10000 && c.a[1]==1 && c.a[2]==7,"stops");
    require(parse(" STREAM LIVE 28800 9",c) && c.verb==V_LIVE && c.a[0]==28800 && c.a[1]==9,"live");
    require(parse(" STREAM UNDER 10000 0 3",c) && c.verb==V_UNDER && c.a[0]==10000 && c.a[1]==0 && c.a[2]==3,"under");
    require(parse(" STREAM RENDER 60000 150",c) && c.verb==V_RENDER && c.a[0]==60000 && c.a[1]==150 && c.a[2]==0,"render");
    require(parse(" STREAM RENDER 2000 0 5",c) && c.verb==V_RENDER && c.a[2]==5 && parse(" STREAM RENDER 2000 150 1",c) && c.a[1]==150 && c.a[2]==1,"render variants");
    // Build 16: +8 six different counts, +16 interrupts masked, +32 the renderer from flash; one stream of 2, 4, 8 at most.
    require(parse(" STREAM RENDER 2000 0 8",c) && c.a[2]==8 && parse(" STREAM RENDER 2000 150 48",c) && c.a[2]==48 && parse(" STREAM RENDER 2000 0 57",c) && c.a[2]==57,"render variants of build 16");
    require(!parse(" STREAM RENDER 2000 0 10",c) && !parse(" STREAM RENDER 2000 0 12",c) && !parse(" STREAM RENDER 2000 0 2112",c),"render variants refused");
    require(parse(" STREAM RENDER 2000 0 72",c) && c.a[2]==72 && parse(" STREAM RENDER 2000 0 2056",c) && c.a[2]==2056 && !parse(" STREAM RENDER 2000 0 76",c),"render with one interrupt line held off");
    require(kRenderBins==32 && kRenderBinUs==10 && kRenderEvents==16 && kGapLongUs==1000 && kRunTop==8,"render histogram");
    // Build 17: the renderer on core 1, the control without the hand-off, stops from another context.
    require(parse(" STREAM OPEN 8",c) && c.a[0]==kOptCore1 && parse(" STREAM OPEN 25 2000",c) && c.a[0]==(kOptCore1|kOptNoRecheck|1u) && parse(" STREAM OPEN 31",c),"open with the options of build 17");
    for(uint32_t m:{4u,5u,8u,9u}){char line[40];std::snprintf(line,sizeof(line)," STREAM STOPS 5000 %u 3",unsigned(m));require(parse(line,c) && c.verb==V_STOPS && c.a[1]==m,"stops from another context");}
    require(stops_mode_ok(0) && stops_mode_ok(3) && !stops_mode_ok(6) && !stops_mode_ok(7) && !stops_mode_ok(12) && !stops_mode_ok(10),"STOPS modes");
    // Build 19: six lanes that turn, with every way to stop; the load of core 1 in RENDER.
    for(uint32_t m:{16u,17u,20u,21u,24u,25u}){char line[40];std::snprintf(line,sizeof(line)," STREAM STOPS 600 %u 3",unsigned(m));require(parse(line,c) && c.verb==V_STOPS && c.a[1]==m,"stops of six lanes");}
    require(!stops_mode_ok(22) && !stops_mode_ok(28) && !stops_mode_ok(32) && !parse(" STREAM STOPS 600 26 3",c) && !parse(" STREAM STOPS 600 22 3",c),"STOPS modes of six lanes");
    require(parse(" STREAM RENDER 60000 0 8 150",c) && c.verb==V_RENDER && c.a[2]==8 && c.a[3]==150 && parse(" STREAM RENDER 60000 150 8",c) && c.a[3]==0,"render with core 1 loaded");
    require(!parse(" STREAM RENDER 60000 0 8 301",c) && !parse(" STREAM RENDER 60000 0 8 150 1",c),"render: the load is 0..300 and the last argument");
    // Build 20: the render task above the tasks of core 1, the load of core 1 with its period and its place.
    require(parse(" STREAM OPEN 40",c) && c.a[0]==(kOptCore1|kOptRender19) && parse(" STREAM OPEN 63",c) && !parse(" STREAM OPEN 32",c) && !parse(" STREAM OPEN 39",c) && !parse(" STREAM OPEN 64",c),"the render task of build 19 only with the render task");
    require(parse(" STREAM RENDER 60000 0 8 150",c) && c.a[4]==kLoadPeriodDefault && c.a[5]==kLoadAbove0,"the load as build 19 had it");
    require(parse(" STREAM RENDER 60000 0 8 150 330 1",c) && c.a[3]==150 && c.a[4]==330 && c.a[5]==kLoadBelow && parse(" STREAM RENDER 60000 0 8 300 1000 2",c) && c.a[4]==1000 && c.a[5]==kLoadAbove1,"the load with its period and its place");
    require(!parse(" STREAM RENDER 60000 0 8 150 199 1",c) && !parse(" STREAM RENDER 60000 0 8 150 2001",c) && !parse(" STREAM RENDER 60000 0 8 150 330 3",c) && !parse(" STREAM RENDER 60000 0 8 150 330 1 0",c),"the load: period 200..2000, place 0..2");
    require(render_case(0)==kRenderWritten && render_case(8)==kRenderHard && render_case(1)==kRenderOther && render_case(24)==kRenderOther && render_case(8+64)==kRenderOther,"the two cases of S1.8");
    require(kDmaDscr==4u && dscr_bits(0x7u)==4u && !dscr_bits(0xa3u) && !(kDmaDscr&kDmaUdf),"the descriptor-error bit");
    require(parse(" MORE?",c) && c.verb==V_MORE && admit(V_MORE,false,false,true)==R_OK,"the second result line, read at any time");
    require(parse(" STREAM STOPS 2000 3 7",c) && c.verb==V_STOPS && c.a[1]==3 && parse(" STREAM STOPS 2000 2 7",c) && c.a[1]==2,"stops as build 14 made them (control)");
    require(parse(" STREAM SKEW 1 7 1000",c) && c.verb==V_SKEW && c.a[0]==1 && c.a[1]==7 && c.a[2]==1000,"skew");
    const char* refused[]={" STREAM OPEN 0 2000 1001"," STREAM OPEN 0 2000 250"," STREAM OPEN 0 2000 1000 1"," STREAM WALK"," STREAM WALK 0"," STREAM WALK 1001",
        " STREAM WALK 1 1"," STREAM ADDR"," STREAM ADDR 0 10"," STREAM ADDR 100"," STREAM ADDR 100 0"," STREAM ADDR 4000000000001 10"," STREAM STOPS 0 0 1",
        " STREAM STOPS 10 6 1"," STREAM STOPS 10 7 1"," STREAM STOPS 10 10 1"," STREAM STOPS 10 12 1"," MORE"," MORE? 1"," STREAM STOPS 10 0 0"," STREAM STOPS 10 0"," STREAM STOPS 1000001 0 1"," STREAM LIVE 0 1"," STREAM LIVE 86401 1"," STREAM LIVE 10 0",
        " STREAM LIVE 10"," STREAM UNDER 0 0 1"," STREAM UNDER 10 2 1"," STREAM UNDER 10 0 0"," STREAM UNDER 10 0"," STREAM RENDER 9 0"," STREAM RENDER 100 301",
        " STREAM RENDER 100"," STREAM RENDER 100 0 6"," STREAM RENDER 100 0 1 1 1"," STREAM RENDER 100 0 1 301"," STREAM SKEW 16 0 10"," STREAM SKEW 0 16 10"," STREAM SKEW 0 1 0"," STREAM SKEW 0 1"," STREAM SKEW 0 1 10 1"};
    for(const char* r:refused)require(verb(r)==V_NONE,std::string("taken: '")+r+"'");
    // Refusals: the new tests are stream tests; with blocks that are not 1000 words only LEAD runs.
    const Verb tests[]={V_WALK,V_ADDR,V_STOPS,V_LIVE,V_UNDER,V_RENDER,V_SKEW};
    for(Verb v:tests) {
        for(int s=0;s<8;++s)require(admit(v,false,s&1,s&2,s&4)==R_NO_HOLD,"build 14 test taken without the hold");
        require(admit(v,true,true,true)==R_BUSY && admit(v,true,false,false)==R_NOT_OPEN && admit(v,true,true,false)==R_OK,"build 14 test and the open state");
        require(admit(v,true,true,false,true)==R_BLOCK,"build 14 test with odd blocks");
    }
    for(Verb v:{V_RUN,V_WIDTH,V_STALL,V_CYCLE,V_PANIC,V_HANG,V_RESET})require(admit(v,true,true,false,true)==R_BLOCK,"stream test with odd blocks");
    require(admit(V_LEAD,true,true,false,true)==R_OK && admit(V_CLOSE,true,true,false,true)==R_OK && admit(V_STOP,true,true,true,true)==R_OK &&
        admit(V_STATUS,false,true,true,true)==R_OK,"what odd blocks leave");
    require(refusal_text(R_BLOCK)[0]!=0,"refusal without a text");
    // The verdict of the skew test: under 50 ns, in ticks of 12.5 ns.
    require(skew_ok(0,0,40) && skew_ok(-3,3,40) && skew_ok(3,3,40) && !skew_ok(-4,0,40) && !skew_ok(0,4,40) && !skew_ok(1,0,40) && !skew_ok(0,0,0) &&
        !skew_ok(INT32_MAX,INT32_MIN,40),"skew verdict");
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
    widths();width_verdict();claims();down();gate();grammar();build14();
    std::printf("r14 probe model: ok, %ld checks\n",checks);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"r14 probe model: FAILED: %s\n",e.what());return 1;}}
