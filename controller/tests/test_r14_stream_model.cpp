// Stream engine model (R14StreamModel.h), stage S0 of DESIGN-STREAM-ENGINE.md: the renderer
// against a pin model, the planner, the chain rules (signed booking, staged and discard, the
// idle DIR word, hard-stop revoke, the bracket), and random runs of the whole against a model
// of the DMA that reads links anywhere inside the guard and follows only the links the chain
// gave out to be stored, with late renders, underruns handled both ways, and hard stops, also
// right behind an entry. With the address watch: the DMA also names the last data block it
// read to the end, the service holds that against the time bound (r14probe::eof_window) and
// cuts the bound by it (narrow), and every check above goes on with the cut bounds.
//   r14-stream-model                    everything; the long run at kLongBlocks blocks
//   r14-stream-model --long <blocks> [seed]   the long run alone at any length (10000000 = the design figure)
#include "R14StreamModel.h"
#include "R14ProbeModel.h"      // eof_window, free_other, stops_limit: the address watch of the probe, used on this chain
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>
using namespace r14stream;
constexpr int N=kAxes;
// The design asks for 10^7 blocks; ctest runs 1/20 of it so that a Debug build takes about
// a minute. The full length: --long 10000000.
constexpr long long kLongBlocks=500000;
static long long checks=0;
static inline void require(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
static inline void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed=1):s(seed?seed:0x9e3779b9u){}
    uint32_t next(){s^=s<<13;s^=s>>17;s^=s<<5;return s;}
};

// ── Pin model ─────────────────────────────────────────────────────────────────────────
// Plays words. Per axis: counts rising STEP edges, signed by the level of the DIR pin and the
// polarity table; checks DIR hold (last STEP fall -> DIR change) and setup (DIR change -> STEP
// rise), high 2..4 words, low 2 words or more and not shorter than the high before it,
// nothing on bits 12..15. Knows nothing of the renderer.
struct Pins {
    static constexpr int64_t kNever=-(int64_t(1)<<40);
    uint16_t prev;int64_t t=0;
    int hold=kDirHoldWords,setup=kDirSetupWords;
    int64_t count[N]={},rise_t[N],fall_t[N],dir_t[N];
    uint64_t rises[N]={},dir_changes[N]={},highs[N][5]={};
    int last_high[N]={};
    int64_t min_setup=INT64_MAX,min_hold=INT64_MAX,min_low=INT64_MAX,min_period[N],max_period[N];
    explicit Pins(uint16_t rest):prev(rest){for(int a=0;a<N;++a){rise_t[a]=fall_t[a]=dir_t[a]=kNever;min_period[a]=INT64_MAX;max_period[a]=0;}}
    [[noreturn]] void fail(const char* rule,int a,int64_t v) const {
        throw std::runtime_error(std::string("pin: ")+rule+" (axis "+std::to_string(a)+", word "+std::to_string(t)+", "+std::to_string(v)+" words)");
    }
    uint16_t dir_bits() const {return uint16_t(prev&(((1u<<N)-1u)<<N));}
    void feed(const uint16_t* w,int n) {
        for(int i=0;i<n;++i,++t) {
            const uint16_t v=w[i];
            if(v==prev)continue;
            const uint16_t ch=uint16_t(v^prev);
            if(v&0xf000u)fail("a bit above the twelve",0,v);
            for(int a=0;a<N;++a) {
                const bool s0=(prev>>a)&1,s1=(v>>a)&1;
                if((ch>>(N+a))&1) {
                    if(s0 || s1)fail("DIR changed with STEP high",a,0);
                    const int64_t h=t-fall_t[a];
                    if(h<hold)fail("DIR hold",a,h);
                    if(h<min_hold)min_hold=h;
                    dir_t[a]=t;++dir_changes[a];
                }
                if(s0==s1)continue;
                if(s1) {
                    const int64_t su=t-dir_t[a],low=t-fall_t[a];
                    if(su<setup)fail("DIR setup",a,su);
                    if(su<min_setup)min_setup=su;
                    if(low<2)fail("a low under 1.0 us",a,low);
                    if(low<last_high[a])fail("a low shorter than the high before it",a,low);
                    if(low<min_low)min_low=low;
                    if(rise_t[a]!=kNever){const int64_t p=t-rise_t[a];if(p<min_period[a])min_period[a]=p;if(p>max_period[a])max_period[a]=p;}
                    rise_t[a]=t;++rises[a];
                    count[a]+=(((v>>(N+a))&1)!=0)!=kDirInverted[a]?1:-1;
                } else {
                    const int64_t high=t-rise_t[a];
                    if(high<2 || high>4)fail("a high that is not 1.0, 1.5 or 2.0 us",a,high);
                    ++highs[a][high];last_high[a]=int(high);fall_t[a]=t;
                }
            }
            prev=v;
        }
    }
};
static uint16_t dir_word_of(const int sign[N]){Renderer<N> r;for(int a=0;a<N;++a)r.lane[a].sign=int8_t(sign[a]);return r.dir_word();}
static const int kAllUp[N]={1,1,1,1,1,1};
// The pulses of one axis in a block, read from the words: how many, the first and last rise,
// the shortest and longest high.
struct Scan {int n=0,first=-1,last=-1,min_high=INT_MAX,max_high=0;};
static Scan scan(const uint16_t* w,int a) {
    Scan s;int up=-1;
    for(int i=0;i<=kBlockWords;++i) {
        const bool v=i<kBlockWords && ((w[i]>>a)&1);
        if(v && up<0){up=i;if(s.first<0)s.first=i;s.last=i;++s.n;}
        else if(!v && up>=0){const int h=i-up;if(h<s.min_high)s.min_high=h;if(h>s.max_high)s.max_high=h;up=-1;}
    }
    return s;
}
// Design 2.2: 4 words high to 250 kpps (125 a block), 3 to 333 kpps (166), 2 above.
static int band(int c){return c<=125?4:c<=166?3:2;}

// ── Renderer ──────────────────────────────────────────────────────────────────────────
static void renderer_shapes() {
    std::vector<uint16_t> block(kBlockWords);
    uint16_t pos[N],neg[N];
    for(int dir=-1;dir<=1;dir+=2) for(int c=1;c<=kCap;++c) {
        int sign[N]={1,1,1,1,1,1};sign[2]=dir;
        const uint16_t rest=dir_word_of(sign);
        Renderer<N> r;r.reset(rest);Pins pins(rest);
        int32_t n[N]={};n[2]=dir*c;
        for(int b=0;b<3;++b) {
            require(r.room(2,dir)==kCap && r.room(2,-dir)<kCap,"room at a steady rate");
            require(r.render(block.data(),n,pos,neg)==rest,"DIR moved with no reversal");
            require((dir>0?pos[2]:neg[2])==c && (dir>0?neg[2]:pos[2])==0 && pos[0]==0 && neg[5]==0,"rendered count");
            // Every pulse with its low inside the block.
            const int high=c<=125?4:c<=166?3:2;
            for(int i=kBlockWords-high;i<kBlockWords;++i)require(block[i]==rest,"block does not end low");
            pins.feed(block.data(),kBlockWords);
        }
        std::fill(block.begin(),block.end(),rest);pins.feed(block.data(),kBlockWords);
        const int high=c<=125?4:c<=166?3:2;      // to 250 kpps, to 333 kpps, above
        require(pins.count[2]==int64_t(3*c*dir) && pins.rises[2]==uint64_t(3*c),"pin count of a steady rate");
        require(pins.highs[2][high]==uint64_t(3*c) && pins.highs[2][2]+pins.highs[2][3]+pins.highs[2][4]==uint64_t(3*c),"pulse shape of the rate band, "+std::to_string(c)+" a block");
        // Even: every interval from rise to rise, across the block ends too, is 1000/c rounded down or up.
        require(pins.min_period[2]>=kBlockWords/c && pins.max_period[2]<=(kBlockWords+c-1)/c,"spacing not even at "+std::to_string(c)+" a block");
        for(int a=0;a<N;++a)if(a!=2)require(pins.rises[a]==0 && pins.dir_changes[a]==0,"an axis with no pulses moved");
        require(pins.dir_changes[2]==0,"DIR moved");
    }
    // The top rate: 250 whole pulses of 2 + 2 words, at 0, 4 .. 996.
    Renderer<N> r;r.reset(dir_word_of(kAllUp));
    int32_t n[N]={250,250,250,250,250,250};
    const uint16_t rest=r.render(block.data(),n,pos,neg);
    for(int i=0;i<kBlockWords;++i)require(block[i]==uint16_t(rest|((i&3)<2?0x3fu:0u)),"500 kpps block");
    // A count beyond the cap is cut to it, and booked as cut.
    n[0]=100000;n[1]=-100000;
    r.reset(dir_word_of(kAllUp));r.render(block.data(),n,pos,neg);
    require(pos[0]==kCap && neg[1]==(kBlockWords-kDirSetupWords)/4 && pos[1]==0,"count beyond the cap");
}
// The shape is that of the band of the block's own count, whatever the block before it held:
// any count behind any count in the same direction starts at word 0 with the high of its
// band, and the pin model sees no rule broken at the block end.
static void renderer_bands() {
    std::vector<uint16_t> block(kBlockWords);
    uint16_t pos[N],neg[N];
    const uint16_t rest=dir_word_of(kAllUp);
    require(band(1)==4 && band(125)==4 && band(126)==3 && band(166)==3 && band(167)==2 && band(250)==2,"bands");
    for(int prev=0;prev<=kCap;++prev) {
        if(!(prev<4 || prev%7==0 || (prev>=120 && prev<=130) || (prev>=160 && prev<=170) || prev>=245))continue;
        for(int c=1;c<=kCap;++c) {
            Renderer<N> r;r.reset(rest);Pins pins(rest);
            int32_t n[N]={};
            n[4]=prev;r.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);
            n[4]=c;r.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);
            const Scan s=scan(block.data(),4);
            require(pos[4]==c && s.n==c && s.first==0 && s.min_high==band(c) && s.max_high==band(c),"shape of "+std::to_string(c)+" a block behind "+std::to_string(prev));
            require(pins.count[4]==prev+c,"pin count of two blocks");
        }
    }
    // Behind a reversal right after a dense block 938 words are left: the band of the count
    // where it fits (to 117 pulses of 8 words, 126 to 156 of 6), else the next shorter high.
    for(int c=1;c<=234;++c) {
        Renderer<N> r;r.reset(rest);Pins pins(rest);
        int32_t n[N]={};
        n[4]=kCap;r.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);
        n[4]=-c;r.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);
        const Scan s=scan(block.data(),4);
        const int high=938/c>=8?4:938/c>=6?3:2;
        require(neg[4]==c && s.n==c && s.first==62 && s.min_high==high && s.max_high==high,"shape behind a reversal, "+std::to_string(c)+" a block");
        require(high==band(c) || (c>117 && c<=125) || (c>156 && c<=166),"a high shorter than the band where the band fits");
        require(pins.count[4]==kCap-c,"pin count behind a reversal");
    }
}
// Counts that change from block to block. The time from a rise to the next is the spacing of
// the block the earlier rise is in (1000/c rounded down or up); the first rise of a block is
// at its word 0. That is all the evenness whole counts per block allow (see the header).
static void renderer_phase() {
    std::vector<uint16_t> block(kBlockWords);
    uint16_t pos[N],neg[N];
    const uint16_t rest=dir_word_of(kAllUp);
    const auto gaps=[&](const std::vector<int>& counts,std::vector<int>& gap) {
        Renderer<N> r;r.reset(rest);Pins pins(rest);
        int64_t last=-1,total=0;int last_c=0;gap.clear();
        for(size_t b=0;b<counts.size();++b) {
            int32_t n[N]={};n[0]=counts[b];total+=counts[b];
            r.render(block.data(),n,pos,neg);pins.feed(block.data(),kBlockWords);
            require(pos[0]==counts[b],"count of a block");
            for(int i=0;i<kBlockWords;++i) {
                if(!(block[i]&1) || (i && (block[i-1]&1)))continue;
                const int64_t t=int64_t(b)*kBlockWords+i;
                if(last>=0) {
                    const int g=int(t-last);gap.push_back(g);
                    require(g>=kBlockWords/last_c && g<=(kBlockWords+last_c-1)/last_c,"a rise not one spacing of its block after the rise before it");
                }
                last=t;last_c=counts[b];
            }
        }
        require(pins.count[0]==total && int64_t(gap.size())==total-1,"pin count of changing counts");
    };
    std::vector<int> gap;
    // 1, 2, 1, 2 a block (3 kpps): 500, 250, 250 us. An even 333 us is out of reach.
    gaps({1,2,1,2,1,2},gap);
    require(gap==std::vector<int>({1000,500,500,1000,500,500,1000,500}),"spacing of 1, 2, 1, 2 pulses a block");
    gaps({2,3,2,3},gap);gaps({1,1,2,1,1,2},gap);gaps({3,1,4,1,5,9,2,6,5,3},gap);gaps({125,250,125,166,167,124,250},gap);
    Rng rng(11);std::vector<int> counts;
    for(int i=0;i<3000;++i)counts.push_back(1+int(rng.next()%(i%3?12u:250u)));
    gaps(counts,gap);
}
static void renderer_dir() {
    std::vector<uint16_t> block(kBlockWords);
    uint16_t pos[N],neg[N];
    // Polarity: a positive count is DIR high on axes 0, 2, 4 and DIR low on 1, 3, 5.
    require(dir_word_of(kAllUp)==uint16_t((1u<<6)|(1u<<8)|(1u<<10)),"DIR word of six rising axes");
    const int down[N]={-1,-1,-1,-1,-1,-1};
    require(dir_word_of(down)==uint16_t((1u<<7)|(1u<<9)|(1u<<11)),"DIR word of six falling axes");
    Renderer<N> r;
    require(r.hold==32 && r.setup==32 && kDirHoldWords==32 && kDirSetupWords==32,"16 us hold and setup by default");
    const uint16_t up=dir_word_of(kAllUp);
    r.reset(up);
    for(int a=0;a<N;++a)require(r.lane[a].sign==1 && r.room(a,1)==kCap && r.room(a,-1)==(kBlockWords-32)/4,"at rest: a reversal costs the setup only");
    // Right after a 500 kpps block (2 low words at its end): DIR 30 words into the next block
    // (hold 32 from the fall), first rise 32 words later, 234 pulses.
    int32_t n[N]={250,250,0,0,0,0};
    r.render(block.data(),n,pos,neg);
    require(r.lane[0].since_fall==2 && r.room(0,-1)==234 && r.room(1,-1)==234 && r.room(0,1)==kCap,"room behind a reversal");
    n[0]=-250;n[1]=-250;
    const uint16_t after=r.render(block.data(),n,pos,neg);
    require(neg[0]==234 && neg[1]==234 && pos[0]==0,"a reversing block holds 234");
    require(after==uint16_t((up&~(1u<<6))|(1u<<7)),"DIR word after the reversal");
    for(int i=0;i<kBlockWords;++i) {
        require(((block[i]>>6)&1)==(i<30?1:0) && ((block[i]>>7)&1)==(i<30?0:1),"DIR changes 32 words after the last fall, on both polarities");
        if(i<62)require(!(block[i]&3u),"a STEP inside hold or setup");
    }
    require((block[62]&3u)==3u,"first rise 32 words after DIR");
    // A slow pulse at word 0, then the reversal: the hold has long passed, DIR moves at word 0.
    r.reset(up);
    int32_t one[N]={1,0,0,0,0,0};
    r.render(block.data(),one,pos,neg);
    require((block[0]&1) && (block[3]&1) && !(block[4]&1) && r.lane[0].since_fall==996,"one pulse: 2.0 us at word 0");
    one[0]=-1;r.render(block.data(),one,pos,neg);
    require(!((block[0]>>6)&1) && !(block[31]&1) && (block[32]&1) && neg[0]==1,"reversal from rest");
    // Other hold and setup figures (engine 0: 13 us setup = 26 words).
    r.reset(up);r.hold=10;r.setup=26;
    n[0]=250;n[1]=0;r.render(block.data(),n,pos,neg);
    n[0]=-250;r.render(block.data(),n,pos,neg);
    require(((block[7]>>6)&1) && !((block[8]>>6)&1) && !(block[33]&1) && (block[34]&1) && neg[0]==(kBlockWords-34)/4,"hold 10, setup 26");
    // Back from a discard or a hard stop: the last fall is taken as at the block end.
    r.restore(up);
    require(r.lane[0].sign==1 && r.lane[0].since_fall==0 && r.room(0,1)==(kBlockWords-2)/4 && r.room(0,-1)==(kBlockWords-36)/4,"restore");
    // A hold and setup that leave no room: nothing rendered, DIR not moved, room comes back.
    r.reset(up);r.hold=600;r.setup=500;
    n[0]=250;r.render(block.data(),n,pos,neg);
    n[0]=-250;
    require(r.room(0,-1)==0 && r.render(block.data(),n,pos,neg)==up && neg[0]==0 && r.lane[0].sign==1,"no room behind a long hold");
    require(r.room(0,-1)==(kBlockWords-500)/4 && r.render(block.data(),n,pos,neg)!=up && neg[0]==125,"room a block later");
    // Two lanes: DIR on bits 2 and 3.
    Renderer<2> two;two.reset(0);
    require(two.lane[0].sign==-1 && two.lane[1].sign==1 && Renderer<2>::dir_bit(1)==8,"two-lane word");
}
// Random counts per block and axis through the pin model, idle buffers (STEP low, the DIR of
// the block before) between any two blocks: the count on the pin is the count booked, and no
// rule of the pin model is broken across any block end.
static void renderer_random(uint32_t seed,int hold,int setup,int blocks) {
    Rng rng(seed);
    const uint16_t rest=dir_word_of(kAllUp);
    Renderer<N> r;r.hold=hold;r.setup=setup;r.reset(rest);
    Pins pins(rest);pins.hold=hold;pins.setup=setup;
    std::vector<uint16_t> block(kBlockWords),idle(kBlockWords);
    int64_t booked[N]={};int32_t v[N]={};uint64_t cut=0;
    for(int b=0;b<blocks;++b) {
        int32_t n[N];uint16_t pos[N],neg[N];
        for(int a=0;a<N;++a) {
            const uint32_t k=rng.next()%24;
            if(k==0)v[a]=0;
            else if(k==1)v[a]=int32_t(rng.next()%501)-250;
            else if(k==2)v[a]=-v[a];
            else if(k==3)v[a]=(rng.next()&1)?250:-250;
            else if(k==4)v[a]=(rng.next()&1)?1:-1;
            n[a]=v[a];
        }
        const uint16_t out=r.render(block.data(),n,pos,neg);
        for(int a=0;a<N;++a) {
            require(!(pos[a] && neg[a]) && (n[a]>0?neg[a]==0:pos[a]==0) && pos[a]+neg[a]<=std::abs(n[a]),"booked more than asked");
            if(pos[a]+neg[a]<std::abs(n[a]))++cut;
            booked[a]+=int64_t(pos[a])-neg[a];
        }
        pins.feed(block.data(),kBlockWords);
        require(pins.dir_bits()==out,"DIR bits after the block");
        for(int a=0;a<N;++a)require(pins.count[a]==booked[a],"pin count is not the booked count");
        if(rng.next()%5==0) {
            std::fill(idle.begin(),idle.end(),out);
            for(int k=1+int(rng.next()%3);k>0;--k)pins.feed(idle.data(),kBlockWords);
        }
    }
    require(pins.min_hold>=hold && pins.min_setup>=setup && pins.min_low>=2,"hold, setup or low");
    require(pins.min_hold==(hold>2?hold:2) && pins.min_setup==setup,"the shortest hold and setup were never rendered");
    require(cut>0 && pins.dir_changes[0]>uint64_t(blocks/100) && pins.highs[0][2] && pins.highs[0][3] && pins.highs[0][4],"random run did not cover reversals, cuts and all shapes");
}
// render() against its definition render_ref(), word by word, with the counts booked, the DIR
// word returned and the state carried to the next block.
//   One lane, every case: each state a block can start from (the pin's direction, 0..hold+4
//   words since the last fall and the long low) with every count -250..250.
//   Six lanes: random counts as in renderer_random, both renderers fed the same blocks.
// off: the block of render() begins that many words behind a 4-byte boundary (build 16
// writes two words at once between the boundaries); a word before and one behind the block
// must stay as they were.
static uint64_t renderer_same(int hold,int setup,uint32_t seed,int blocks,int off=0) {
    std::vector<uint32_t> room(kBlockWords/2+2);
    require((reinterpret_cast<uintptr_t>(room.data())&3u)==0,"the block of the comparison is not on a 4-byte boundary");
    uint16_t* const edge=reinterpret_cast<uint16_t*>(room.data())+off;       // edge[0], then the block, then edge[kBlockWords+1]
    uint16_t* const x=edge+1;
    std::vector<uint16_t> y(kBlockWords);
    uint16_t px[N],nx[N],py[N],ny[N];
    uint64_t compared=0,turns=0;
    const auto same=[&](Renderer<N>& a,Renderer<N>& b,const int32_t n[N]) {
        std::fill(edge,edge+kBlockWords+2,uint16_t(0xA5A5));std::fill(y.begin(),y.end(),uint16_t(0x5A5A));     // every word is written
        const uint16_t before=a.dir_word();
        const uint16_t da=a.render(x,n,px,nx),db=b.render_ref(y.data(),n,py,ny);
        require(da==db && std::equal(y.begin(),y.end(),x),"render() differs from render_ref() in a word or in the DIR word");
        require(edge[0]==0xA5A5 && edge[kBlockWords+1]==0xA5A5,"render() wrote outside its block");
        for(int i=0;i<N;++i)require(px[i]==py[i] && nx[i]==ny[i] && a.lane[i].sign==b.lane[i].sign && a.lane[i].since_fall==b.lane[i].since_fall,"render() differs from render_ref() in a count or in the state");
        if(da!=before)++turns;
        ++compared;
    };
    for(int sign=-1;sign<=1;sign+=2) for(int since=0;since<=hold+5;++since) for(int c=-kCap-1;c<=kCap+1;++c) {
        Renderer<N> a,b;a.hold=b.hold=hold;a.setup=b.setup=setup;
        const int32_t fall=since==hold+5?kLongLow:since;
        for(int i=0;i<N;++i){a.lane[i].sign=b.lane[i].sign=int8_t(sign);a.lane[i].since_fall=b.lane[i].since_fall=fall;}
        int32_t n[N]={};n[0]=c;n[N-1]=-c;
        same(a,b,n);
        // Lanes that share their words (one group), beside one that does not.
        Renderer<N> g=a,h=b;
        for(int i=0;i<N;++i)n[i]=i==2?(c*7)/8:i==3?-c:c;
        same(g,h,n);
    }
    Rng rng(seed);
    Renderer<N> a,b;a.hold=b.hold=hold;a.setup=b.setup=setup;
    a.reset(dir_word_of(kAllUp));b.reset(dir_word_of(kAllUp));
    int32_t v[N]={};
    for(int k=0;k<blocks;++k) {
        int32_t n[N];
        for(int i=0;i<N;++i) {
            const uint32_t r=rng.next()%24;
            if(r==0)v[i]=0;
            else if(r==1)v[i]=int32_t(rng.next()%501)-250;
            else if(r==2)v[i]=-v[i];
            else if(r==3)v[i]=(rng.next()&1)?250:-250;
            else if(r==4)v[i]=(rng.next()&1)?1:-1;
            n[i]=v[i];
        }
        if(rng.next()%16==0){const int s=(rng.next()&1)?1:-1;for(int i=0;i<N;++i)n[i]=v[i]=s*250;}       // all six at the top, all turning at once
        same(a,b,n);
        if(rng.next()%50==0){const uint16_t d=a.dir_word();a.restore(d);b.restore(d);}
    }
    require(turns>uint64_t(blocks/50),"the comparison had too few reversals");
    return compared;
}

// ── Planner ───────────────────────────────────────────────────────────────────────────
static void planner() {
    Chain<N> chain;Renderer<N> r;Ops ops;
    const uint16_t rest=dir_word_of(kAllUp);
    chain.reset(0,kGuardUs,kSettleUs,rest);r.reset(rest);
    std::vector<uint16_t> block(kBlockWords);
    const int64_t target[N]={100,-100,600,-600,0,1};
    int64_t sum[N]={};
    // Seven blocks staged, nothing linked: each block is planned from P, so the target is
    // rendered once. (From L it would be rendered seven times.)
    for(int d=0;d<chain.want();++d) {
        int32_t n[N];uint16_t pos[N],neg[N];
        plan(target,chain,r,n);
        if(d==0)require(n[0]==100 && n[1]==-100 && n[2]==250 && n[3]==-242 && n[4]==0 && n[5]==1,"first block of the plan: a reversal from rest costs the setup");
        if(d==1)require(n[0]==0 && n[1]==0 && n[2]==250 && n[3]==-250 && n[5]==0,"second block");
        if(d==2)require(n[2]==100 && n[3]==-108,"third block");
        if(d>2)for(int a=0;a<N;++a)require(n[a]==0,"planned past the target");
        const uint16_t out=r.render(block.data(),n,pos,neg);
        require(chain.link(1000,d,pos,neg,out,ops),"staging");
        for(int a=0;a<N;++a){sum[a]+=int64_t(pos[a])-neg[a];require(chain.linked[a]==0 && chain.planned[a]==sum[a],"P is not linked + staged");}
    }
    for(int a=0;a<N;++a)require(chain.planned[a]==target[a],"P is not the target");
    require(chain.enter(1000,ops),"entry");
    for(int a=0;a<N;++a)require(chain.linked[a]==target[a] && chain.planned[a]==target[a],"L after the entry");
    // A reversal right behind a pulse: the plan is what the renderer can place.
    Chain<N> c2;Renderer<N> r2;c2.reset(0,kGuardUs,kSettleUs,rest);r2.reset(rest);
    int64_t t2[N]={250,0,0,0,0,0};int32_t n[N];uint16_t pos[N],neg[N];
    plan(t2,c2,r2,n);require(c2.link(0,0,pos,neg,r2.render(block.data(),n,pos,neg),ops) && c2.planned[0]==250,"dense block");
    t2[0]=-5000;plan(t2,c2,r2,n);require(n[0]==-234,"plan behind a reversal");
    require(c2.link(0,1,pos,neg,r2.render(block.data(),n,pos,neg),ops) && c2.planned[0]==16,"reversing block");
    plan(t2,c2,r2,n);require(n[0]==-250,"plan after the reversal");
    // Ordered stop: target = P renders nothing.
    plan(c2.planned,c2,r2,n);for(int a=0;a<N;++a)require(n[a]==0,"target = P is not silence");
}

// ── Chain rules ───────────────────────────────────────────────────────────────────────
static void chain_rules() {
    const uint16_t rest=0x0540,w1=0x0500,w2=0x0580,w3=0x0a80;
    const uint16_t p1[N]={10,0,0,0,0,7},n1[N]={0,20,0,0,0,0},zero[N]={};
    Chain<N> c;c.reset(1000,1000,0,rest);Ops ops;Patch p[1];
    require(c.quiet(0) && c.at_rest(0) && c.free_block()==0 && c.want()==5 && c.ahead(5000)==0 && c.dir_linked==rest && c.dir_planned==rest && c.idle_word[0]==rest && c.idle_word[1]==rest,"fresh chain");
    require(c.maintain(5000,p)==0 && !c.enter(5000,ops),"maintain and enter on a fresh chain");
    // Staging: in P, not in L. No fill: the other idle is written at the entry.
    require(c.link(5000,0,p1,n1,w2,ops) && ops.patches==1 && ops.patch[0].desc==0 && ops.patch[0].next==kIdleY && ops.fills==0,"first staged block");
    require(c.staged==1 && !c.live && c.planned[0]==10 && c.planned[1]==-20 && c.planned[5]==7 && c.linked[0]==0 && c.linked[1]==0,"staged block in P only");
    require(c.block[0].dir_in==rest && c.block[0].dir_out==w2 && c.dir_planned==w2 && c.dir_linked==rest,"DIR of a staged block");
    require(!c.link(5000,0,p1,n1,w2,ops) && c.planned[0]==10,"a block in use linked again");
    require(c.link(5000,1,p1,n1,w3,ops) && ops.patches==2 && ops.patch[1].desc==0 && ops.patch[1].next==1 && c.planned[1]==-40 && c.block[1].dir_in==w2,"second staged block");
    require(!c.quiet(1000000) && c.at_rest(1000000) && c.position(1000000,0)==0,"staged blocks: not quiet, nothing in flight");
    // Discard: P back to L, DIR back to the last linked block, the blocks free again.
    require(c.discard()==rest && c.staged==0 && c.planned[0]==0 && c.planned[1]==0 && c.dir_planned==rest && c.free_block()==0 && c.quiet(5000) && c.discards==1,"discard");
    require(c.discard()==rest && c.discards==1,"discard with nothing staged");
    // Staged again and entered at 5000: slots at 1000+500s, so 8..10 and 9..11.
    require(c.link(5000,0,p1,n1,w2,ops) && c.link(5000,1,p1,zero,w3,ops) && ops.patches==2,"staged again");
    require(c.enter(5000,ops) && ops.patches==1 && ops.patch[0].desc==kIdleX && ops.patch[0].next==0,"entry patch");
    require(ops.fills==1 && ops.fill[0].desc==kIdleY && ops.fill[0].word==w3 && c.idle_word[1]==w3 && c.idle_word[0]==rest,"the idle the chain falls into takes the DIR of its tail");
    require(c.block[0].lo==8 && c.block[0].hi==10 && c.block[1].lo==9 && c.block[1].hi==11 && c.live && c.idle==kIdleY && c.restore==kIdleX,"entry interval");
    require(c.linked[0]==20 && c.linked[1]==-20 && c.linked[5]==14 && c.planned[0]==20 && c.dir_linked==w3 && c.blocks==2 && c.entries==1,"entry totals");
    // The signed bracket. Before slot 8 can start: nothing. From then: block 0 may have given
    // any part, +10 on axis 0, -20 on axis 1; block 1 from slot 9.
    int64_t lo[N],hi[N];
    c.bounds(4999,lo,hi);require(lo[0]==0 && hi[0]==0 && lo[1]==0 && hi[1]==0,"bracket before the first slot");
    c.bounds(5000,lo,hi);require(lo[0]==0 && hi[0]==10 && lo[1]==-20 && hi[1]==0 && lo[5]==0 && hi[5]==7,"bracket with one block possibly begun");
    c.bounds(5500,lo,hi);require(lo[0]==0 && hi[0]==20 && lo[1]==-20 && hi[1]==0,"bracket with two");
    require(!c.at_rest(5000) && c.position(5000,0)==0 && c.position(5000,2)==0,"position in flight is R");
    // Block 0 is over after slot 10: at 1000+500*11.
    c.bounds(6499,lo,hi);require(lo[1]==-20 && hi[1]==0,"bracket before the block is surely over");
    c.bounds(6500,lo,hi);require(lo[0]==10 && hi[0]==20 && lo[1]==-20 && hi[1]==-20,"bracket with one block over");
    require(c.position(6500,1)==-20 && c.position(6500,0)==10 && !c.at_rest(6500),"axis 1 has nothing in flight: L; axis 0: R");
    c.bounds(7000,lo,hi);require(lo[0]==20 && hi[0]==20 && lo[5]==14 && hi[5]==14 && c.at_rest(7000) && c.quiet(7000) && c.position(7000,0)==20,"bracket at rest");
    // Append inside the guard: too late, staged for the other idle, an underrun counted.
    require(c.link(5000,2,p1,n1,w1,ops) && !c.live && c.missed==1 && c.staged==1 && ops.patch[0].next==kIdleX && ops.fills==0 && c.planned[0]==30 && c.linked[0]==20,"late append is staged");
    require(!c.enter(5200,ops),"second entry before the first idle links to itself again");
    require(c.maintain(c.start(10)+c.settle,p)==0 && c.maintain(c.start(10)+c.settle+1,p)==1 && p[0].desc==kIdleX && p[0].next==kIdleX,"idle restored when the entry is surely read and the idle surely left");
    require(c.enter(c.start(10)+c.settle+1,ops) && ops.patch[0].desc==kIdleY && ops.patch[0].next==2 && ops.fills==1 && ops.fill[0].desc==kIdleX && ops.fill[0].word==w1 && c.idle==kIdleX,"second entry: the other idle takes the DIR");
    require(c.maintain(c.start(12)+1,p)==0 && !c.block[1].used && c.retired[0]==20 && c.retired[1]==-20,"retire, signed");
    // A live chain takes appends; the idle it falls into follows the DIR of each new tail.
    Chain<N> b;b.reset(0,400,0,rest);
    require(b.link(10,0,p1,n1,rest,ops) && b.link(10,1,p1,n1,rest,ops) && b.enter(10,ops) && ops.fills==0 && b.block[0].lo==1 && b.block[1].lo==2,"entry, DIR unchanged: no fill");
    require(b.link(1090,2,p1,n1,w2,ops) && b.live && ops.fills==1 && ops.fill[0].desc==kIdleY && ops.fill[0].word==w2 && ops.patches==2 && ops.patch[0].desc==2 && ops.patch[0].next==kIdleY && ops.patch[1].desc==1 && ops.patch[1].next==2,"append: fill, then the links");
    require(b.dir_linked==w2 && b.linked[0]==30 && b.linked[1]==-60 && b.planned[1]==-60 && b.block[2].lo==3,"append totals");
    require(b.link(1600,3,p1,n1,w3,ops) && !b.live && b.staged==1 && ops.fills==0 && b.idle_word[1]==w2 && b.dir_linked==w2 && b.dir_planned==w3,"append at the guard: staged, the idle keeps the DIR of the linked tail");
    require(b.discard()==w2 && b.planned[0]==30 && b.dir_planned==w2,"discard after an underrun");
    // Hard stop. Three blocks in slots 1, 2, 3 (500, 1000, 1500), DIR rest -> w1 -> w2 -> w3.
    const auto three=[&](Chain<N>& s) {
        s.reset(0,400,100,rest);
        require(s.link(10,0,p1,n1,w1,ops) && s.link(10,1,p1,n1,w2,ops) && s.link(10,2,p1,zero,w3,ops) && s.enter(10,ops) && s.block[0].lo==1 && s.block[2].hi==3 && s.idle_word[1]==w3,"three blocks entered");
    };
    Chain<N> s;uint32_t doubt[N];
    // At 401 the first block is 99 us away: it stays, with its pulses in doubt; two are cleared.
    three(s);
    require(s.revoke(401,ops,doubt)==2 && s.revokes==1,"blocks cleared");
    require(ops.fills==3 && ops.fill[0].desc==1 && ops.fill[1].desc==2 && ops.fill[2].desc==kIdleY && ops.fill[0].word==w1 && ops.fill[1].word==w1 && ops.fill[2].word==w1 && ops.patches==0,"cleared blocks and the idle take the DIR of the last block left intact");
    require(s.linked[0]==10 && s.linked[1]==-20 && s.linked[5]==7 && s.planned[0]==10 && s.planned[1]==-20 && s.staged==0,"L and P after the hard stop");
    require(s.dir_linked==w1 && s.dir_planned==w1 && s.idle_word[1]==w1 && s.block[1].dir_out==w1 && s.block[2].dir_in==w1,"DIR state after the hard stop");
    require(doubt[0]==10 && doubt[1]==20 && doubt[5]==7 && doubt[2]==0,"doubt: the block left intact");
    require(!s.quiet(2099) && s.quiet(2100) && !s.at_rest(1099) && s.at_rest(1100) && s.position(1100,0)==10,"quiet after the cleared blocks have played");
    s.bounds(1100,lo,hi);require(lo[0]==10 && hi[0]==10 && lo[1]==-20 && hi[1]==-20,"bracket after the hard stop");
    // At 400 all three are 100 us or more away: nothing leaves, no doubt, DIR as before the chain.
    three(s);
    require(s.revoke(400,ops,doubt)==3 && ops.fills==4 && ops.fill[0].desc==0 && ops.fill[0].word==rest && ops.fill[3].desc==kIdleY && ops.fill[3].word==rest,"everything cleared");
    require(s.linked[0]==0 && s.linked[1]==0 && s.planned[5]==0 && s.dir_linked==rest && doubt[0]==0 && doubt[1]==0,"nothing left");
    // At 901 the second block is too near: two stay, both in doubt. At 1601 only the last can still play.
    three(s);
    require(s.revoke(901,ops,doubt)==1 && ops.fill[0].desc==2 && ops.fill[0].word==w2 && s.linked[0]==20 && s.linked[1]==-40 && doubt[0]==20 && doubt[1]==40 && s.dir_linked==w2,"one cleared");
    three(s);
    require(s.link(1601,3,p1,n1,w1,ops) && s.staged==1 && s.planned[0]==40 && s.dir_planned==w1,"one more staged, behind the guard");
    require(s.revoke(1601,ops,doubt)==0 && ops.fills==0 && s.linked[0]==30 && s.planned[0]==30 && s.dir_linked==w3 && s.dir_planned==w3 && doubt[0]==10 && doubt[1]==0,"too late to clear anything: only the staged block goes");
    three(s);
    require(s.revoke(2100,ops,doubt)==0 && doubt[0]==0 && doubt[5]==0 && s.linked[0]==30,"hard stop at rest: no doubt");
    // A cleared chain takes blocks again from the restored DIR.
    three(s);s.revoke(401,ops,doubt);
    require(s.link(402,4,p1,n1,w3,ops) && s.block[4].dir_in==w1,"a block after the hard stop starts from the restored DIR");
    // The fills of a hard stop come in the order the hardware plays the blocks, not in the
    // order of the ring: blocks 5, 2, 9 in slots 1, 2, 3.
    const auto shuffled=[&](Chain<N>& c3) {
        c3.reset(0,400,100,rest);
        require(c3.link(10,5,p1,n1,w1,ops) && c3.link(10,2,p1,n1,w2,ops) && c3.link(10,9,p1,zero,w3,ops) && c3.enter(10,ops) && c3.block[5].lo==1 && c3.block[2].lo==2 && c3.block[9].lo==3,"three blocks out of ring order");
    };
    shuffled(s);
    require(s.revoke(400,ops,doubt)==3 && ops.fills==4 && ops.fill[0].desc==5 && ops.fill[1].desc==2 && ops.fill[2].desc==9 && ops.fill[3].desc==kIdleY,"fills nearest first: all three");
    for(int i=0;i<4;++i)require(ops.fill[i].word==rest,"fill word");
    shuffled(s);
    require(s.revoke(401,ops,doubt)==2 && ops.fills==3 && ops.fill[0].desc==2 && ops.fill[1].desc==9 && ops.fill[2].desc==kIdleY && ops.fill[0].word==w1 && ops.fill[2].word==w1 && s.linked[0]==10,"fills nearest first: two");
    // A hard stop right behind a re-entry. Chain A: blocks 0..6 in slots 1..7 at the earliest,
    // DIR turning in its last block (w1); it falls into idle Y. Block 7 comes too late and is
    // entered as chain B from Y while the tail of A has not played: the hardware plays
    // A, Y, B, X. Y holds the DIR of A's tail as it was linked.
    const auto reentered=[&](Chain<N>& t) {
        t.reset(0,2000,100,rest);
        for(int d=0;d<7;++d)require(t.link(10,d,p1,n1,d==6?w1:rest,ops),"chain A staged");
        require(t.enter(10,ops) && t.idle==kIdleY && t.idle_word[1]==w1 && t.block[4].lo==5 && t.block[5].lo==6 && t.block[6].lo==7 && t.block[6].hi==11,"chain A entered");
        require(t.maintain(2500,p)==0 && t.maintain(2601,p)==1 && p[0].desc==kIdleX && p[0].next==kIdleX,"entry of A surely read");
        require(t.link(2601,7,p1,n1,w2,ops) && !t.live && t.staged==1 && t.missed==1 && t.block[7].dir_in==w1,"block 7 too late: staged");
        require(t.enter(2601,ops) && t.idle==kIdleX && t.restore==kIdleY && t.block[7].lo==9 && t.block[7].hi==13 && ops.fills==1 && ops.fill[0].desc==kIdleX && ops.fill[0].word==w2,"chain B entered behind A");
        require(t.next[6]==kIdleY && t.next[kIdleY]==7 && t.next[7]==kIdleX && t.next[kIdleX]==kIdleX && t.idle_word[0]==w2 && t.idle_word[1]==w1 && t.linked[0]==80,"A, Y, B, X");
    };
    Chain<N> t;
    // At 2700 blocks 5 and 6 of A (3000, 3500) and block 7 are cleared. Y lies between the
    // cleared blocks 6 and 7 and still holds w1: it is filled too, in its place in the order.
    reentered(t);
    require(t.revoke(2700,ops,doubt)==3 && ops.patches==0,"tail of A and all of B cleared");
    require(ops.fills==5 && ops.fill[0].desc==5 && ops.fill[1].desc==6 && ops.fill[2].desc==kIdleY && ops.fill[3].desc==7 && ops.fill[4].desc==kIdleX,"fills in play order, the idle between the chains in its place");
    for(int i=0;i<5;++i)require(ops.fill[i].word==rest,"one DIR word for every buffer behind the first cleared block");
    require(t.idle_word[0]==rest && t.idle_word[1]==rest && t.dir_linked==rest && t.dir_planned==rest && t.linked[0]==50 && t.linked[1]==-100 && t.planned[0]==50 && doubt[0]==50 && doubt[1]==100,"state after the stop behind a re-entry");
    // At 3450 only block 7 (4500) can be cleared. Y is in front of it and holds the DIR of the
    // intact tail of A, which is the DIR block 7 was rendered from: Y is left alone.
    reentered(t);
    require(t.revoke(3450,ops,doubt)==1 && ops.fills==2 && ops.fill[0].desc==7 && ops.fill[0].word==w1 && ops.fill[1].desc==kIdleX && ops.fill[1].word==w1 && t.idle_word[1]==w1 && t.dir_linked==w1 && t.linked[0]==70,"only B cleared: the idle between the chains is not touched");
    // DIR does not turn in the tail of A: Y already holds the word, no fill for it.
    t.reset(0,2000,100,rest);
    for(int d=0;d<7;++d)require(t.link(10,d,p1,n1,rest,ops),"chain A staged, DIR steady");
    require(t.enter(10,ops) && t.maintain(2500,p)==0 && t.maintain(2601,p)==1 && t.link(2601,7,p1,n1,w2,ops) && t.enter(2601,ops),"A and B, DIR steady in A");
    require(t.revoke(2700,ops,doubt)==3 && ops.fills==4 && ops.fill[0].desc==5 && ops.fill[1].desc==6 && ops.fill[2].desc==7 && ops.fill[3].desc==kIdleX && ops.fill[3].word==rest,"no fill for an idle that holds the word");
    // The time bound cut by the descriptor address.
    {
        Chain<N> a;a.reset(0,2000,100,rest);
        for(int d=0;d<7;++d)require(a.link(10,d,p1,n1,rest,ops),"narrow: staged");
        require(!a.narrow(0,1,1) && a.narrows==0,"narrow: a staged block");
        require(a.enter(10,ops) && a.block[0].lo==1 && a.block[0].hi==5 && a.block[2].lo==3 && a.block[2].hi==7 && a.tail_lo==7 && a.tail_hi==11,"narrow: the chain");
        require(!a.narrow(-1,1,1) && !a.narrow(kRing,1,1) && !a.narrow(9,1,1),"narrow: no linked block");
        require(!a.narrow(0,0,3) && !a.narrow(0,2,6) && !a.narrow(0,3,2) && a.narrows==0 && a.block[0].lo==1 && a.block[0].hi==5 && a.tail_lo==7 && a.tail_hi==11,"narrow: slots outside the bound change nothing");
        require(a.narrow(0,1,5) && a.narrows==0,"narrow: the whole bound is no cut");
        require(a.narrow(2,4,5) && a.narrows==1,"narrow: a cut");
        for(int d=0;d<7;++d)require(a.block[d].lo==d+2 && a.block[d].hi==d+3,"narrow: every block of the chain takes the cut");
        require(a.tail_lo==8 && a.tail_hi==9 && a.linked[0]==70 && a.planned[0]==70,"narrow: the tail takes it, the books do not move");
        require(a.link(100,7,p1,n1,rest,ops) && a.live && a.block[7].lo==9 && a.block[7].hi==10,"narrow: a block appended behind the cut");
        require(a.narrow(7,10,10) && a.narrows==2 && a.block[0].lo==3 && a.block[0].hi==3 && a.block[7].lo==10 && a.tail_lo==10 && a.tail_hi==10,"narrow: to one slot");
        require(!a.narrow(3,5,6) && a.narrow(3,6,6) && a.narrows==2,"narrow: one slot stays");
        // Two chains: the cut of one leaves the other alone; the newest takes the tail and
        // the slot the idle entered from may link to itself again.
        Chain<N> t;reentered(t);
        require(t.block[5].lo==6 && t.block[5].hi==10 && t.block[7].lo==9 && t.block[7].hi==13 && t.tail==7 && t.restore==kIdleY,"narrow: two chains");
        const int64_t slot0=t.restore_slot;
        require(t.narrow(5,7,8) && t.narrows==1 && t.block[4].lo==6 && t.block[4].hi==7 && t.block[6].lo==8 && t.block[6].hi==9,"narrow: the older chain cut");
        require(t.block[7].lo==9 && t.block[7].hi==13 && t.tail_lo==9 && t.tail_hi==13 && t.restore_slot==slot0,"narrow: the newer chain and the tail untouched by the cut of the older");
        require(t.narrow(7,10,11) && t.narrows==2 && t.block[7].lo==10 && t.block[7].hi==11 && t.tail_lo==10 && t.tail_hi==11 && t.restore_slot==slot0-2,"narrow: the newest chain, its tail and the idle behind it");
        require(t.block[6].lo==8 && t.block[6].hi==9,"narrow: the older chain untouched by the cut of the newer");
    }
    Chain<2> two;two.reset(0,2000,100,0);
    require(two.want()==7 && two.quiet(0) && two.planned[1]==0,"two-lane chain");
}

// ── The whole against a DMA and the pin model ─────────────────────────────────────────
// The DMA: has its own descriptor table, set once from the chain after reset and changed
// only by the patches the chain returns (what the firmware stores). It reads the link of the
// descriptor of slot s at a time drawn anywhere in lead_lo..lead_hi before slot s+1 starts at
// the pin, and plays the buffer of each slot word by word into the pin model. The pins run
// `offset` us behind the timer. A buffer must not be written later than 75 us before it
// starts at the pin until it has played (the measured figure for a content edit); the test
// fails on any such write. The fills of one call are stored one after another in the order
// the chain gives them, fill_us each: fill k is complete (k+1)*fill_us after `now`.
struct Cfg {
    uint32_t seed=1;int32_t guard=kGuardUs,lead_lo=1077,lead_hi=1583;int64_t offset=0;int32_t settle=kSettleUs;
    long long blocks=20000;
    int stall_per=97;          // one service call in so many is late (0: never): by up to stall_us, or, every other
    int stall_us=20000;        // time, by 1 to 4 ms, which leaves the tail of the chain still to play at a re-entry
    int revoke_per=0;          // one service call in so many is a hard stop (0: never)
    int stop_entry_per=0;      // one entry in so many is followed by a hard stop in the same service call (0: never)
    bool early_entry=false;    // after an underrun the staged blocks are entered at a random count, 1..want(), not only at want()
    int fill_us=kStopFillUs;           // time to store one fill: all the margin the nearest block has at a hard stop
    int hold=kDirHoldWords,setup=kDirSetupWords;
    bool watch=false;          // the service reads the descriptor address and holds it against the time bound
    bool narrow=false;         // and cuts the bound of the chain by it (with watch)
    // Build 17, the renderer in another context than the service (core 1): a block is chosen,
    // then rendered while the time runs on and the service does its part (maintain, an entry,
    // one time in split_stop_per a hard stop), then linked if the hand-off still stands.
    bool split=false;int split_stop_per=0;
    // Controls: faults the run has to catch.
    bool no_recheck=false;     // split: the block is linked without the look at the hand-off, as build 15 did
    bool addr_late=false;      // the address is taken for a read 500 us older than it was: the bound is cut to the wrong slot
    bool addr_reuse=false;     // the service renders into the descriptor the address stands at, as without the watch
    bool low_idle=false;       // the idle buffers stay all low, as in the probe
    bool forget_carry=false;   // the renderer forgets the last fall at each block end
    bool keep_entry=false;     // the link "idle to itself again" is never stored
    bool misbook=false;        // one block in 1000 is booked with a pulse it does not hold
    bool fills_reversed=false; // the fills of a hard stop are stored in the reverse order: the nearest block last
    bool stale_idle=false;     // a hard stop fills only the idle the newest chain falls into, not the one between two chains
};
struct Stats {
    unsigned long long blocks=0,played=0,dropped=0,underruns=0,reentries=0,discards=0,revokes=0,entry_stops=0,two_chains=0,mid_idle=0,cleared=0,
        rest_checks=0,quiet_checks=0,brackets=0,pulses=0,reversals=0,idle_fills=0,slots=0,idle_slots=0,doubt_sum=0,after_stop=0,
        split_stops=0,split_drops=0,split_enters=0,split_ends=0;    // split: stops, blocks not linked, entries and chain ends while a block was rendered
    long long widest=0;
    unsigned long long addr_seen=0,addr_one=0,addr_unseen=0,narrows=0,stops_at[6]={};long long after_max[6]={};     // stops_at, after_max: by the slots the bound was wide at the stop
    void add(const Stats& s) {
        addr_seen+=s.addr_seen;addr_one+=s.addr_one;addr_unseen+=s.addr_unseen;narrows+=s.narrows;
        for(int i=0;i<6;++i){stops_at[i]+=s.stops_at[i];if(s.after_max[i]>after_max[i])after_max[i]=s.after_max[i];}
        blocks+=s.blocks;played+=s.played;dropped+=s.dropped;underruns+=s.underruns;reentries+=s.reentries;discards+=s.discards;
        revokes+=s.revokes;entry_stops+=s.entry_stops;two_chains+=s.two_chains;mid_idle+=s.mid_idle;cleared+=s.cleared;
        rest_checks+=s.rest_checks;quiet_checks+=s.quiet_checks;brackets+=s.brackets;pulses+=s.pulses;reversals+=s.reversals;
        idle_fills+=s.idle_fills;slots+=s.slots;idle_slots+=s.idle_slots;doubt_sum+=s.doubt_sum;after_stop+=s.after_stop;
        if(s.widest>widest)widest=s.widest;
        split_stops+=s.split_stops;split_drops+=s.split_drops;split_enters+=s.split_enters;split_ends+=s.split_ends;
    }
};
// Targets, stepped once per rendered block: dwells, steady rates in every band, the cap,
// single pulses, reversals at speed, jumps the cap has to chase, and all six at rest together.
struct Stage {
    Rng rng;int64_t target[N]={};int32_t v[N]={};int left[N]={};int all_dwell=0;
    explicit Stage(uint32_t seed):rng(seed){}
    void step() {
        if(all_dwell>0){--all_dwell;return;}
        if(rng.next()%300==0){all_dwell=12+int(rng.next()%40);return;}
        for(int a=0;a<N;++a) {
            if(left[a]--<=0) {
                const uint32_t k=rng.next()%12;const int32_t sign=(rng.next()&1)?1:-1;
                if(k<2)v[a]=0;
                else if(k==2)v[a]=sign*250;
                else if(k==3)v[a]=sign*(167+int32_t(rng.next()%84));
                else if(k==4)v[a]=sign*(126+int32_t(rng.next()%41));
                else if(k==5)v[a]=sign*(1+int32_t(rng.next()%125));
                else if(k==6)v[a]=sign;
                else if(k==7){v[a]=0;target[a]+=sign*int64_t(rng.next()%3000);}
                else if(k==8)v[a]=int32_t(rng.next()%501)-250;
                else v[a]=-v[a];
                left[a]=1+int(rng.next()%60);
            }
            target[a]+=v[a];
        }
    }
    void hold(const int64_t at[N]){for(int a=0;a<N;++a){target[a]=at[a];v[a]=0;left[a]=0;}all_dwell=0;}
};
struct Rig {
    Cfg cfg;Stats st;
    Chain<N> chain;Renderer<N> ren;Pins pins;Stage stage;Rng rng;Handoff hand;
    std::vector<uint16_t> buf;int64_t wtime[kDescs];
    // DMA
    int desc[kDescs];          // the links as the hardware has them: the patches, nothing else
    int cur=kIdleX;int64_t slot=0;int32_t lead=0;Rng lead_rng;
    std::deque<int> queue;int64_t queue_slot=0;int fed=0;
    std::deque<long long> expect;long long tag[kRing],rendered=0;
    int64_t now=0;
    enum Mode {RUN,WAIT} mode=RUN;
    bool wait_doubt=false,expect_end=false;uint32_t seen_missed=0;
    int enter_at=0;            // staged blocks an entry is made at
    int64_t still=INT64_MAX;   // hard stop: the pin word the first cleared block starts at
    uint64_t before[N]={};uint32_t doubt[N]={};
    // The address: the data blocks in the order the DMA plays them, each with its slot. The
    // flag of a block comes 47..50 us before the block ends on the pin (measured).
    struct Played {int64_t slot;int desc;long long tag;};
    std::deque<Played> hist;
    int addr=-1;long long addr_tag=-1;int64_t addr_at=0;Rng addr_rng{12345};
    int64_t stop_at=0;int stop_width=0;
    static uint16_t rest_word(const Cfg& c){return c.low_idle?uint16_t(0):dir_word_of(kAllUp);}
    explicit Rig(const Cfg& c):cfg(c),pins(rest_word(c)),stage(c.seed*3+1),rng(c.seed),buf(size_t(kDescs)*kBlockWords,rest_word(c)),lead_rng(c.seed+5) {
        chain.reset(0,c.guard,c.settle,rest_word(c));
        for(int i=0;i<kDescs;++i)desc[i]=chain.next[i];
        enter_at=chain.want();
        ren.hold=c.hold;ren.setup=c.setup;ren.reset(rest_word(c));
        pins.hold=c.hold;pins.setup=c.setup;
        for(int i=0;i<kDescs;++i)wtime[i]=Pins::kNever;
        for(int i=0;i<kRing;++i)tag[i]=-1;
        queue.push_back(kIdleX);draw();
    }
    uint16_t* words(int d){return buf.data()+size_t(d)*kBlockWords;}
    void draw(){lead=cfg.lead_lo+(cfg.lead_hi>cfg.lead_lo?int32_t(lead_rng.next()%uint32_t(cfg.lead_hi-cfg.lead_lo+1)):0);}
    int64_t read_time() const {return (slot+1)*kBlockUs+cfg.offset-lead;}
    void advance(int64_t until) {
        while(read_time()<until) {
            cur=desc[cur];++slot;draw();queue.push_back(cur);++st.slots;
            if(cur>=kRing){++st.idle_slots;continue;}
            require(!expect.empty() && tag[cur]==expect.front(),"block replayed, skipped or out of order");
            expect.pop_front();++st.played;
            const Chain<N>::Block& b=chain.block[cur];
            require(b.used && !b.staged && b.lo<=slot && slot<=b.hi,"block played outside its slot bounds");
            if(cfg.watch)hist.push_back(Played{slot,cur,tag[cur]});
        }
        while(!queue.empty()) {
            const int64_t t0=queue_slot*kBlockUs+cfg.offset;
            if(until<=t0)break;
            const int64_t span=(until-t0)*2;
            const int end=span<kBlockWords?int(span):kBlockWords;
            if(fed==0)require(wtime[queue.front()]<=t0-75,"a buffer written less than 75 us before it plays (descriptor "+std::to_string(queue.front())+", "+std::to_string(t0-wtime[queue.front()])+" us)");
            if(end>fed){pins.feed(words(queue.front())+fed,end-fed);fed=end;}
            if(fed<kBlockWords || queue.size()<2)break;
            queue.pop_front();++queue_slot;fed=0;
        }
    }
    // The buffer of d is written, complete at `at`: not while the hardware may be reading it.
    void written(int d,int64_t at) {
        for(size_t i=0;i<queue.size();++i)
            if(queue[i]==d)require(at<=(queue_slot+int64_t(i))*kBlockUs+cfg.offset-75,"a buffer written while it plays or less than 75 us before (descriptor "+std::to_string(d)+")");
        wtime[d]=at;
    }
    // Stores what a call returned, as the firmware will: the fills in their order, one after
    // another, then the links.
    void apply(const Ops& ops,bool reversed=false) {
        require(ops.fills>=0 && ops.fills<=kRing+2 && ops.patches>=0 && ops.patches<=2,"more to store than a call can return");
        for(int k=0;k<ops.fills;++k) {
            const Fill& f=ops.fill[reversed?ops.fills-1-k:k];
            require(f.desc>=0 && f.desc<kDescs && !(f.word&~(((1u<<N)-1u)<<N)),"a fill with a STEP bit");
            if(f.desc>=kRing){++st.idle_fills;if(cfg.low_idle)continue;}
            written(f.desc,now+int64_t(cfg.fill_us)*(k+1));
            uint16_t* w=words(f.desc);for(int i=0;i<kBlockWords;++i)w[i]=f.word;
        }
        for(int i=0;i<ops.patches;++i) {
            const Patch& p=ops.patch[i];
            require(p.desc>=0 && p.desc<kDescs && p.next>=0 && p.next<kDescs,"a link outside the table");
            if(cfg.keep_entry && p.desc==p.next)continue;
            desc[p.desc]=p.next;
        }
        if(!cfg.keep_entry)for(int i=0;i<kDescs;++i)require(desc[i]==chain.next[i],"a link the chain changed without giving it out to be stored");
    }
    int64_t flag_time(int64_t at_slot) const {return (at_slot+1)*kBlockUs+cfg.offset-47-int64_t((uint32_t(at_slot)*2654435761u)>>30);}
    // The service reads the address register between t1 and now, as the firmware does before
    // maintain(): a new block is held against its time bound, and the bound is cut.
    void addr_poll() {
        const int64_t t2=now,t1=now-int64_t(addr_rng.next()%16u),at=t1+int64_t(addr_rng.next()%uint32_t(t2-t1+1));
        Played seen{0,-1,-1};int ended=0;
        while(!hist.empty() && flag_time(hist.front().slot)<=at){seen=hist.front();hist.pop_front();++ended;}
        if(seen.desc>=0) {
            require(seen.desc!=addr,"a block played in the descriptor the address stood at: the address says nothing of it");
            st.addr_unseen+=uint64_t(ended-1);
            if(seen.desc!=addr) {
                int64_t lo=0,hi=0;
                const int64_t shift=cfg.addr_late?kBlockUs:0;
                const bool fits=r14probe::eof_window(chain,seen.desc,addr_at-shift,t2-shift,lo,hi);
                if(!cfg.addr_late) {
                    require(fits,"address: no slot of the time bound agrees with it");
                    require(lo<=seen.slot && seen.slot<=hi,"address: the slot the block plays in is not among those the address allows");
                }
                if(fits) {
                    ++st.addr_seen;if(lo==hi)++st.addr_one;
                    if(cfg.narrow) {
                        const uint32_t n0=chain.narrows;
                        require(chain.narrow(seen.desc,lo,hi),"address: the chain did not take the slots");
                        st.narrows+=chain.narrows-n0;
                        require(chain.block[seen.desc].lo==lo && chain.block[seen.desc].hi==hi,"address: the bound after the cut");
                    }
                } else ++st.addr_unseen;
                // Every block the DMA already has a slot for is still inside its bound.
                if(!cfg.addr_late)for(const Played& h:hist) {
                    const Chain<N>::Block& b=chain.block[h.desc];
                    if(tag[h.desc]==h.tag && b.used && !b.staged)require(b.lo<=h.slot && h.slot<=b.hi,"a block the DMA will play outside its cut bound");
                }
            } else ++st.addr_unseen;
            addr=seen.desc;addr_tag=seen.tag;
        }
        addr_at=t1;
    }
    void drop_staged(int n){for(int i=0;i<n;++i){require(!expect.empty(),"staged block not in the play list");expect.pop_back();++st.dropped;}}
    void wait(bool with_doubt) {
        // Split: the lanes belong to the renderer, which may be in a block; the books are cut
        // and it restores itself before its next block.
        if(cfg.split)hand.cut();else ren.restore(chain.dir_linked);
        stage.hold(chain.planned);
        mode=WAIT;wait_doubt=with_doubt;expect_end=chain.live;enter_at=chain.want();
    }
    void hard_stop() {
        Ops ops;
        const int staged=chain.staged;int64_t l0[N];
        for(int a=0;a<N;++a){before[a]=pins.rises[a];l0[a]=chain.linked[a];}
        // What the cleared blocks held, from the blocks themselves, before the call.
        int64_t held[N]={};int clear=0;bool cleared[kRing]={};
        for(int i=0;i<kRing;++i) {
            const Chain<N>::Block& b=chain.block[i];
            if(!b.used || b.staged || chain.start(b.lo)<now+kRevokeLeadUs)continue;
            cleared[i]=true;++clear;for(int a=0;a<N;++a)held[a]+=Chain<N>::net(b,a);
        }
        // The slots the bound of a block that may still give a pulse is wide: what the stop
        // cannot know. The last pulse comes within lead + one block + settle + that.
        stop_at=now;stop_width=r14probe::stop_width(chain,now,kRevokeLeadUs);
        uint16_t near_word=0;const int near=chain.nearest(now,&near_word);
        const int n=chain.revoke(now,ops,doubt);
        // The fill a caller may store ahead of the call is the first one the call gives.
        require(n?(near>=0 && ops.fills>0 && ops.fill[0].desc==near && ops.fill[0].word==near_word):near<0,"nearest() is not the first fill of the hard stop");
        require(n==clear && ops.fills>=n && ops.fills<=n+2 && ops.patches==0,"blocks cleared by the hard stop");
        // The idle between two chains: filled when the tail of the older chain is cleared.
        int mid=0;
        for(int i=0;i<ops.fills;++i)if(ops.fill[i].desc>=kRing && ops.fill[i].desc!=chain.idle)++mid;
        bool two=false;
        for(int i=0;i<kRing;++i)if(cleared[i] && desc[i]>=kRing && desc[i]!=chain.idle)two=true;
        require(mid<=(two?1:0),"a fill of an idle that is not behind a cleared block");
        if(two)++st.two_chains;
        if(mid)++st.mid_idle;
        if(cfg.stale_idle && mid) {
            int k=0;
            for(int i=0;i<ops.fills;++i)if(ops.fill[i].desc<kRing || ops.fill[i].desc==chain.idle)ops.fill[k++]=ops.fill[i];
            ops.fills=k;
        }
        apply(ops,cfg.fills_reversed);drop_staged(staged);
        for(int a=0;a<N;++a) {
            require(chain.linked[a]==l0[a]-held[a] && chain.planned[a]==chain.linked[a],"L after the hard stop");
            st.doubt_sum+=doubt[a];
        }
        require(chain.dir_planned==chain.dir_linked && chain.idle_word[chain.idle-kIdleX]==chain.dir_linked,"DIR after the hard stop");
        // Everything the hardware still plays, in its order: the buffers whose slot is known,
        // then along the links as the hardware has them, to the idle that links to itself.
        // From the first cleared block on, every buffer, block or idle, holds the DIR of the
        // last block left intact in every word. The pin side of it is checked at quiet: no
        // DIR pin moves from the word that block starts at.
        still=INT64_MAX;
        bool behind=false,ended=false;
        const auto see=[&](int d,int64_t at_slot) {
            if(!behind && d<kRing && cleared[d]){behind=true;still=at_slot*kBlockWords;}
            if(!behind || cfg.stale_idle)return;
            const uint16_t* w=words(d);bool same=true;
            for(int i=0;i<kBlockWords;++i)if(w[i]!=chain.dir_linked)same=false;
            require(same,"a buffer behind the first cleared block does not hold the DIR of the last block left intact (descriptor "+std::to_string(d)+")");
        };
        for(size_t i=0;i<queue.size();++i)see(queue[i],queue_slot+int64_t(i));
        int d=cur;int64_t s=slot;
        for(int k=0;k<=kDescs && !ended;++k) {
            if(desc[d]==d)ended=true;
            else{d=desc[d];++s;see(d,s);}
        }
        require(ended && d>=kRing && behind==(n>0),"the links after a hard stop do not end in an idle");
        ++st.revokes;st.cleared+=uint64_t(n);
        seen_missed=chain.missed;       // an underrun in this very call is part of the stop
        wait(true);
        // The call took the time of its fills; the hardware played on meanwhile.
        now+=int64_t(cfg.fill_us)*ops.fills;advance(now);
    }
    void exact(const char* why) {
        for(int a=0;a<N;++a)require(pins.count[a]==chain.linked[a],std::string(why)+": pin count "+std::to_string(pins.count[a])+" is not L "+std::to_string(chain.linked[a])+" (axis "+std::to_string(a)+")");
    }
    // True: an entry was made.
    bool render_blocks() {
        Ops ops;
        for(int k=0;k<2;++k) {
            if(chain.live?chain.ahead(now)>=chain.want():chain.staged>=chain.want())break;
            const int d=cfg.watch && !cfg.addr_reuse?r14probe::free_other(chain,addr):chain.free_block();
            if(d<0)break;
            if(cfg.split && hand.begin())ren.restore(chain.dir_planned);
            stage.step();
            if(cfg.forget_carry)for(int a=0;a<N;++a)ren.lane[a].since_fall=kLongLow;
            int32_t n[N];uint16_t pos[N],neg[N];
            require(ren.dir_word()==chain.dir_planned,"the renderer does not stand at the DIR of the last block");
            plan(stage.target,chain,ren,n);
            const uint16_t before_dir=ren.dir_word();
            bool plain[N];      // no reversal and no short low before the block: it starts at word 0 in the shape of its band
            for(int a=0;a<N;++a)plain[a]=n[a] && (n[a]>0)==(ren.lane[a].sign>0) && ren.lane[a].since_fall>=kMinLowWords;
            written(d,now);
            const uint16_t out=ren.render(words(d),n,pos,neg);
            for(int a=0;a<N;++a) {
                require(int32_t(pos[a])-int32_t(neg[a])==n[a],"the renderer cut a planned count");st.pulses+=uint64_t(pos[a])+neg[a];
                if(!plain[a])continue;
                const Scan sc=scan(words(d),a);
                require(sc.n==std::abs(n[a]) && sc.first==0 && sc.min_high==band(sc.n) && sc.max_high==band(sc.n),"a block not in the pulse shape of its rate band");
            }
            if(out!=before_dir)++st.reversals;
            if(cfg.misbook && rendered%1000==999)++pos[0];
            if(cfg.split) {
                // The render took its time (100 to 299 us); the service ran in it.
                now+=100+int64_t(rng.next()%200u);advance(now);written(d,now);
                if(cfg.watch)addr_poll();
                Patch p[1]={};Ops one;one.patches=chain.maintain(now,p);
                if(one.patches){one.patch[0]=p[0];++st.split_ends;}
                apply(one);
                if(cfg.split_stop_per && rng.next()%uint32_t(cfg.split_stop_per)==0){++st.split_stops;hard_stop();}
                else if((rng.next()&3)==0 && !chain.live && chain.staged>=enter_at && wtime[chain.first]+75<=chain.start(chain.slot_from(now)) && chain.enter(now,ops)){apply(ops);++st.split_enters;}
                if(!hand.end(mode==RUN) && !cfg.no_recheck){++st.split_drops;return false;}
            }
            require(chain.link(now,d,pos,neg,out,ops),"a free block not taken");
            apply(ops);
            tag[d]=rendered++;expect.push_back(tag[d]);++st.blocks;
            if(mode!=RUN)return false;         // the control: linked behind a stop
        }
        // An entry at fewer than want() blocks may hold a block rendered in this very call:
        // its buffer has to be complete 75 us before the first slot it can play in.
        if(!chain.live && chain.staged>=enter_at && wtime[chain.first]+75<=chain.start(chain.slot_from(now)) && chain.enter(now,ops)){apply(ops);return true;}
        return false;
    }
    void tick(bool render) {
        now+=250+int64_t(rng.next()%40);
        if(cfg.stall_per && rng.next()%uint32_t(cfg.stall_per)==0)now+=(rng.next()&1)?int64_t(rng.next()%uint32_t(cfg.stall_us)):1000+int64_t(rng.next()%3000u);      // the renderer is late
        advance(now);
        if(cfg.watch)addr_poll();
        Patch p[1]={};Ops one;one.patches=chain.maintain(now,p);
        if(one.patches){one.patch[0]=p[0];require(p[0].desc>=kRing && p[0].next==p[0].desc,"maintain gave another link than an idle to itself");}
        apply(one);
        if(chain.missed!=seen_missed) {
            seen_missed=chain.missed;
            if(expect_end)expect_end=false;        // the end of a chain that was stopped
            else if(mode==RUN) {
                // Underrun. Either way of going on: keep the staged blocks and enter them
                // (the DIR of the idle is the DIR they were rendered from), or throw them away,
                // wait for quiet and start again from L.
                ++st.underruns;
                if(rng.next()&1){++st.reentries;if(cfg.early_entry)enter_at=1+int(rng.next()%uint32_t(chain.want()));}
                else {drop_staged(chain.staged);chain.discard();++st.discards;wait(false);}
            }
        }
        if(mode==RUN) {
            if(cfg.revoke_per && rng.next()%uint32_t(cfg.revoke_per)==0)hard_stop();
            else if(render && render_blocks() && cfg.stop_entry_per && rng.next()%uint32_t(cfg.stop_entry_per)==0){++st.entry_stops;hard_stop();}
        } else if(chain.quiet(now)) {
            exact("quiet after a stop");++st.quiet_checks;
            require(pins.dir_bits()==chain.dir_linked,"DIR pins at quiet are not the DIR of the last linked block");
            if(wait_doubt)for(int a=0;a<N;++a) {
                require(pins.dir_t[a]<still,"a DIR pin moved behind the first cleared block of a hard stop (axis "+std::to_string(a)+")");
                const uint64_t after=pins.rises[a]-before[a];
                require(after<=doubt[a],"more pulses after the hard stop than the doubt figure");
                st.after_stop+=after;
                if(after) {
                    const int64_t us=pins.rise_t[a]/2+cfg.offset-stop_at;const int w=stop_width<5?stop_width:5;
                    require(us<=int64_t(r14probe::stops_limit(true,0,cfg.settle))+int64_t(stop_width)*kBlockUs,"a pulse later after the hard stop than the lead, one block, settle and the width of the bound");
                    if(us>st.after_max[w])st.after_max[w]=us;
                }
            }
            if(wait_doubt)++st.stops_at[stop_width<5?stop_width:5];
            mode=RUN;
        }
        // Every call: P = L + staged, the bracket, and the exact count whenever nothing is in flight.
        int64_t sum[N],lo[N],hi[N];
        for(int a=0;a<N;++a)sum[a]=chain.linked[a];
        for(int i=0;i<kRing;++i)if(chain.block[i].used && chain.block[i].staged)for(int a=0;a<N;++a)sum[a]+=Chain<N>::net(chain.block[i],a);
        chain.bounds(now,lo,hi);++st.brackets;
        for(int a=0;a<N;++a) {
            require(sum[a]==chain.planned[a],"P is not linked + staged");
            require(lo[a]<=pins.count[a] && pins.count[a]<=hi[a],"pin count outside the bracket");
            if(hi[a]-lo[a]>st.widest)st.widest=hi[a]-lo[a];
        }
        if(chain.at_rest(now)){exact("nothing in flight");++st.rest_checks;for(int a=0;a<N;++a)require(chain.position(now,a)==chain.linked[a],"position at rest is not L");}
    }
    void run() {
        while(st.blocks<(unsigned long long)cfg.blocks)tick(true);
        // Landing: the targets stand, the planner brings P to them; then the ordered stop.
        stage.hold(stage.target);
        cfg.stop_entry_per=0;
        for(int i=0;i<4000;++i) {
            bool there=mode==RUN;
            for(int a=0;a<N;++a)if(chain.planned[a]!=stage.target[a])there=false;
            if(there)break;
            for(int a=0;a<N;++a)stage.v[a]=0;
            stage.all_dwell=1000000;
            tick(true);
        }
        for(int a=0;a<N;++a)require(chain.planned[a]==stage.target[a],"the planner did not reach a standing target");
        cfg.stall_per=0;cfg.revoke_per=0;
        if(mode==RUN){drop_staged(chain.staged);chain.discard();wait(false);}
        for(int i=0;i<400 && !(mode==RUN && chain.quiet(now));++i)tick(false);
        now+=20000;advance(now);
        Patch p[1]={};Ops last;last.patches=chain.maintain(now,p);
        if(last.patches)last.patch[0]=p[0];
        apply(last);
        require(chain.quiet(now) && chain.at_rest(now),"not quiet at the end");
        require(expect.empty(),"linked blocks that never played");
        require(cur>=kRing && desc[kIdleX]==kIdleX && desc[kIdleY]==kIdleY,"the hardware does not end in an idle that links to itself");
        exact("end of run");
        for(int a=0;a<N;++a) {
            require(chain.retired[a]==chain.linked[a] && chain.planned[a]==chain.linked[a],"totals");
            require(chain.position(now,a)==chain.linked[a],"position at the end");
        }
        require(pins.dir_bits()==chain.dir_linked && chain.idle_word[cur-kIdleX]==chain.dir_linked,"the idle the hardware is in does not carry the DIR of the tail");
        // Counted by the DMA and by the play list, not by the chain: every block the chain
        // calls linked was played, once; every other rendered block was dropped while staged.
        require(chain.blocks==st.played && st.blocks==st.played+st.dropped,"block totals: linked "+std::to_string(chain.blocks)+", played "+std::to_string(st.played)+", dropped "+std::to_string(st.dropped)+", rendered "+std::to_string(st.blocks));
    }
};
static std::string describe(const Cfg& c) {
    return " [seed "+std::to_string(c.seed)+" guard "+std::to_string(c.guard)+" lead "+std::to_string(c.lead_lo)+".."+std::to_string(c.lead_hi)+
        " offset "+std::to_string(c.offset)+" stall 1/"+std::to_string(c.stall_per)+" hard stop 1/"+std::to_string(c.revoke_per)+" and 1/"+std::to_string(c.stop_entry_per)+" entries"+
        (c.early_entry?" early entries":"")+(c.narrow?" narrowed by the address":c.watch?" address watched":"")+" hold "+std::to_string(c.hold)+" setup "+std::to_string(c.setup)+"]";
}
static Stats run(const Cfg& c) {
    Rig* rig=new Rig(c);
    try{rig->run();}
    catch(const std::exception& e){const std::string why=std::string(e.what())+" at "+std::to_string(rig->now)+" us, block "+std::to_string(rig->st.blocks)+describe(c);delete rig;throw std::runtime_error(why);}
    Stats s=rig->st;
    if(c.stall_per)require(s.underruns>0 && s.reentries>0 && s.discards>0 && s.idle_slots>0,"the run had no late renderer"+describe(c));
    if(c.revoke_per)require(s.revokes>0 && s.cleared>0 && s.doubt_sum>0,"the run had no hard stop"+describe(c));
    if(c.stop_entry_per)require(s.entry_stops>0,"the run had no hard stop behind an entry"+describe(c));
    if(c.split && c.split_stop_per)require(s.split_stops>0 && s.split_drops==s.split_stops,"split: not every block rendered across a hard stop was dropped, or there was none"+describe(c));
    require(s.rest_checks>0 && s.reversals>0 && s.idle_fills>0 && s.pulses>0,"the run did not cover dwells and reversals"+describe(c));
    if(c.watch && !c.addr_late)require(s.addr_seen>0 && s.addr_seen+s.addr_unseen<=s.played && s.addr_seen+s.addr_unseen+16>=s.played,"the address was not held against the blocks played"+describe(c));
    if(c.narrow && !c.addr_late)require(s.narrows>0,"the address cut no bound"+describe(c));
    delete rig;
    return s;
}
// The test must be able to see the faults it is there for. Each control is one fault put into
// the rig (not into the model) and the check that has to catch it.
static void controls() {
    const auto fails=[](Cfg c,const char* rule,const char* or_rule=nullptr) {
        c.blocks=20000;
        try{run(c);}
        catch(const std::exception& e){if(std::strstr(e.what(),rule) || (or_rule && std::strstr(e.what(),or_rule)))return;throw std::runtime_error(std::string("control failed another way: ")+e.what());}
        throw std::runtime_error(std::string("control not caught: ")+rule);
    };
    Cfg low;low.low_idle=true;fails(low,"pin: DIR");                 // one all-low idle buffer drops DIR at every underrun
    // The last fall is carried across block ends for the DIR hold alone: the low before a
    // rise is kept block by block (every block ends low for as long as its last high).
    Cfg carry;carry.forget_carry=true;carry.stall_per=0;fails(carry,"pin: DIR hold");
    Cfg keep;keep.keep_entry=true;fails(keep,"block replayed, skipped or out of order");       // the old chain is entered a second time
    Cfg book;book.misbook=true;fails(book,"pin count");              // the books hold a pulse the pins never gave
    // The hard stop: the fills in the wrong order reach the nearest block too late (seen where
    // blocks play in the first slot they can, links read at the last moment); the idle
    // between two chains left as it was moves DIR pins behind the cleared blocks.
    Cfg order;order.revoke_per=200;order.lead_lo=order.lead_hi=0;order.fills_reversed=true;fails(order,"a buffer written");
    // The first fill complete 75 us after `now` in place of kStopFillUs, with the bound cut to one slot (build 14 on
    // the board: the stop ran from flash, cold, and its first fill came up to 60 us late).
    Cfg slow;slow.revoke_per=200;slow.lead_lo=slow.lead_hi=0;slow.watch=slow.narrow=true;slow.fill_us=3*kStopFillUs;fails(slow,"a buffer written");
    // The address watch: an address taken for the wrong time cuts the bound to a slot the
    // block does not play in (seen as a block outside its bound or as a pin count outside
    // the bracket, whichever comes first); a block rendered into the descriptor the address stands at
    // plays without the address changing (after an idle), so nothing is learned from it.
    Cfg late;late.watch=late.narrow=true;late.addr_late=true;fails(late,"block played outside its slot bounds","pin count outside the bracket");
    Cfg reuse;reuse.watch=reuse.narrow=true;reuse.addr_reuse=true;fails(reuse,"a block played in the descriptor the address stood at");
    // Build 17: a block rendered across a hard stop and linked all the same (the stop-versus-
    // service race of build 15) plays behind the stop: seen first as a DIR pin moved against
    // a block that was rendered from another DIR, or as pulses the stop did not know.
    for(uint32_t seed=1;seed<=6;++seed){Cfg race;race.seed=seed;race.split=true;race.split_stop_per=40;race.no_recheck=true;race.stall_per=seed&1?97:0;fails(race,"pin: DIR","hard stop");}
    Cfg stale;stale.revoke_per=600;stale.stop_entry_per=2;stale.stall_per=30;stale.early_entry=true;stale.stale_idle=true;fails(stale,"a DIR pin moved behind the first cleared block");
}
static void print(const char* name,const Stats& s) {
    std::printf("r14 stream model: %s: %llu blocks (%llu played, %llu dropped while staged), %llu pulses, %llu reversals, %llu underruns (%llu re-entered, %llu discarded), "
        "%llu hard stops (%llu right behind an entry, %llu cleared the tail of the chain before a re-entry, %llu of those refilled the idle between the two, %llu blocks cleared, %llu pulses after the stop of %llu in doubt), "
        "%llu exact counts in dwells, %llu after stops, %llu brackets (widest %lld), %llu idle DIR fills, %llu of %llu slots idle\n",
        name,s.blocks,s.played,s.dropped,s.pulses,s.reversals,s.underruns,s.reentries,s.discards,s.revokes,s.entry_stops,s.two_chains,s.mid_idle,s.cleared,s.after_stop,s.doubt_sum,
        s.rest_checks,s.quiet_checks,s.brackets,s.widest,s.idle_fills,s.idle_slots,s.slots);
}
static void print_addr(const Stats& s) {
    std::printf("r14 stream model:   address: %llu blocks seen (%llu to one slot), %llu not seen, %llu cuts; hard stops by the width of the bound (slots above one: stops, latest pulse us):",
        s.addr_seen,s.addr_one,s.addr_unseen,s.narrows);
    for(int i=0;i<6;++i)if(s.stops_at[i])std::printf(" %d: %llu, %lld;",i,s.stops_at[i],s.after_max[i]);
    std::printf("\n");
}
// The hand-off alone.
static void handoff_rules() {
    Handoff h;
    require(!h.begin() && h.busy && h.end(true) && !h.busy,"hand-off: a block with nothing between is linked, the renderer as it stands");
    require(!h.begin() && !h.end(false),"hand-off: a block is linked though none is asked for");
    require(h.begin() && h.end(true),"hand-off: after a block not linked the renderer is put back, and the next is linked");
    h.begin();h.cut();
    require(!h.end(true),"hand-off: a block is linked across a cut");
    require(h.begin() && h.end(true),"hand-off: the block after a cut");
    h.cut();h.cut();
    require(h.begin() && !h.begin(),"hand-off: a cut between two blocks puts the renderer back once");
    h.end(true);h.cut();h.fresh();
    require(!h.begin() && h.end(true),"hand-off: fresh() after a reset of the renderer");
}
static Stats long_run(long long blocks,uint32_t seed) {
    // The measured link lead (1077..1583 us before the block), late renders up to 20 ms one
    // service call in 400 (every other one 1 to 4 ms), a hard stop one call in 5000 and behind one entry in 8, staged
    // blocks entered at any count after an underrun.
    Cfg c;c.seed=seed;c.blocks=blocks;c.stall_per=400;c.revoke_per=5000;c.stop_entry_per=8;c.early_entry=true;
    return run(c);
}
int main(int argc,char** argv){try{
    if(argc>=3 && !std::strcmp(argv[1],"--long")) {
        const Stats s=long_run(std::atoll(argv[2]),argc>3?uint32_t(std::atoll(argv[3])):2026u);
        print("long run",s);std::printf("r14 stream model: ok, %lld checks\n",checks);return 0;
    }
    renderer_shapes();renderer_bands();renderer_phase();renderer_dir();
    for(uint32_t seed:{1u,2u,77u})renderer_random(seed,kDirHoldWords,kDirSetupWords,20000);
    renderer_random(5,8,26,20000);renderer_random(6,100,60,20000);renderer_random(7,0,2,20000);
    {
        uint64_t same=renderer_same(kDirHoldWords,kDirSetupWords,21,60000);
        same+=renderer_same(8,26,22,20000)+renderer_same(100,60,23,20000)+renderer_same(0,2,24,20000)+renderer_same(600,500,25,5000);
        same+=renderer_same(kDirHoldWords,kDirSetupWords,26,60000,1)+renderer_same(8,26,27,20000,1)+renderer_same(0,2,28,20000,1);     // the block one word off the boundary
        std::printf("r14 stream model: render() word for word as render_ref() in %llu blocks\n",(unsigned long long)same);
    }
    planner();chain_rules();handoff_rules();
    Stats all;
    for(uint32_t seed=1;seed<=4;++seed) for(int stalls=0;stalls<2;++stalls) for(int stops=0;stops<2;++stops) {
        Cfg c;c.seed=seed;c.blocks=6000;c.stall_per=stalls?97:0;c.revoke_per=stops?600:0;
        c.stop_entry_per=stops?3:0;c.early_entry=(seed&1)!=0;
        all.add(run(c));                                             // the measured lead
        c.lead_lo=0;c.lead_hi=2000;all.add(run(c));                  // links read anywhere inside the guard
        c.lead_lo=c.lead_hi=0;all.add(run(c));                       // at the last moment
        c.lead_lo=c.lead_hi=2000;all.add(run(c));                    // at the first
        c.lead_lo=100;c.lead_hi=2000;c.offset=100;all.add(run(c));   // the pins 100 us behind the timer
        c.guard=1000;c.lead_lo=30;c.lead_hi=1000;c.offset=30;c.settle=30;all.add(run(c));
        c.hold=8;c.setup=26;all.add(run(c));
    }
    print("short runs",all);
    // The same with the address watch: read only, and with the bound cut by it. Every rule
    // above (slot bounds, the 75 us before a buffer plays, the doubt figure, the brackets,
    // the exact counts) is then checked on cut bounds.
    Stats seen,cut;
    for(uint32_t seed=1;seed<=4;++seed) for(int stalls=0;stalls<2;++stalls) for(int stops=0;stops<2;++stops) for(int mode=0;mode<2;++mode) {
        Cfg c;c.seed=seed+10;c.blocks=6000;c.stall_per=stalls?97:0;c.revoke_per=stops?600:0;
        c.stop_entry_per=stops?3:0;c.early_entry=(seed&1)!=0;c.watch=true;c.narrow=mode!=0;
        Stats& to=mode?cut:seen;
        to.add(run(c));
        c.lead_lo=0;c.lead_hi=2000;to.add(run(c));
        c.lead_lo=c.lead_hi=0;to.add(run(c));
        c.lead_lo=100;c.lead_hi=2000;c.offset=100;to.add(run(c));
        c.guard=1000;c.lead_lo=30;c.lead_hi=1000;c.offset=30;c.settle=30;to.add(run(c));
    }
    {Cfg c;c.seed=31;c.blocks=100000;c.stall_per=400;c.revoke_per=700;c.stop_entry_per=8;c.early_entry=true;c.watch=c.narrow=true;cut.add(run(c));}
    print("address watched",seen);print_addr(seen);
    print("bound cut by the address",cut);print_addr(cut);
    require(cut.stops_at[0]>0 && cut.mid_idle>0,"no hard stop with the bound cut to one slot, or none behind a re-entry");
    require(all.mid_idle>0,"no hard stop in the short runs cleared the tail of a chain behind a re-entry");
    // Build 17: the same rules with the renderer in another context than the service.
    Stats two;
    for(uint32_t seed=1;seed<=4;++seed) for(int stalls=0;stalls<2;++stalls) for(int mode=0;mode<2;++mode) {
        Cfg c;c.seed=seed+20;c.blocks=6000;c.split=true;c.split_stop_per=150;c.stall_per=stalls?97:0;c.revoke_per=600;
        c.stop_entry_per=3;c.early_entry=(seed&1)!=0;c.watch=c.narrow=mode!=0;
        two.add(run(c));
        c.lead_lo=0;c.lead_hi=2000;two.add(run(c));
        c.lead_lo=c.lead_hi=0;two.add(run(c));
        c.lead_lo=100;c.lead_hi=2000;c.offset=100;two.add(run(c));
    }
    {Cfg c;c.seed=41;c.blocks=100000;c.split=true;c.split_stop_per=300;c.stall_per=400;c.revoke_per=700;c.stop_entry_per=8;c.early_entry=true;c.watch=c.narrow=true;two.add(run(c));}
    print("renderer in its own context",two);
    std::printf("r14 stream model:   hand-off: %llu hard stops while a block was rendered, %llu blocks not linked, %llu entries and %llu chain ends in a render\n",
        two.split_stops,two.split_drops,two.split_enters,two.split_ends);
    require(two.split_enters>0 && two.split_ends>0,"split: no entry or no chain end while a block was rendered");
    controls();
    const Stats s=long_run(kLongBlocks,2026);
    print("long run",s);
    require(s.mid_idle>0,"no hard stop in the long run cleared the tail of a chain behind a re-entry");
    std::printf("r14 stream model: ok, %lld checks\n",checks);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"r14 stream model: FAILED: %s\n",e.what());return 1;}}
