// Timing hunt: the actual step engine against the plant model with board-like interrupt
// timing (long handler bodies, back-to-back re-entry, entry latency, masked bursts, latch
// phase offsets). After every scenario, with the motors at rest, the engine's booked
// position must equal the signed count of STEP rising edges on the modeled pins.
// Component integration only; this executable never links the production main task.
//
//   r14-plant-timing <preset> [key=value ...]     (r14-plant-timing list  shows the presets)
//
// Key=value arguments override the preset. All timing numbers are CPU cycles (240 per us).
#include "plant_model.h"
#include "SharedMcpwmStepEngine.h"
#include "R14PoseStage.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {
using plant::require;
auto& engine=SharedMcpwmStepEngine::instance();
constexpr uint64_t kPeriod=960,kTick=120000; // 4 us period; 500 us feed tick

struct Opt {
    std::string name="custom",wave="sine",trace;
    unsigned mask=0x3f;          // motors that are fed targets
    double seconds=2,hz=1,amp=6875;
    int rate=200000;             // PoseTune::rate, pulses/s
    int burst_n=10,burst_rev=8;  // wave=burst: steps per feed tick, feed ticks per direction
    int single_n=1,single_rep=1; // wave=single: single_rep moves of +single_n steps, 4 feed ticks apart
    // Interrupt path. lat is period event -> first cycle read of the handler; gap is end of
    // the handler body -> first cycle read of a back-to-back re-entry (0 = legacy model).
    long lat=88,gap=0;
    // Handler body as the board measures it (first cycle read -> end), and the part of it
    // that follows the gate writes. 0 = leave the engine at the bare model cost.
    long body_idle=0,body_step=0,tail=240;
    long dlatch=0;               // real latch phase minus the phase the engine assumes
    long wcost=0;                // cycles per gate register write
    long jitter=0;               // uniform extra entry latency
    long sync_late=0;            // lateness of the very first handler entry (the phase sync)
    long cs=96;                  // cycles the feed keeps interrupts masked around setTarget
    long cs_rand=0;              // plus a seeded uniform 0..cs_rand: a masked burst right at the target update
    long skew=0;                 // motor i follows the pose scaled by (1 + skew*i/100000): unequal burst lengths
    long feed_jitter=2400;       // uniform lateness of each feed tick
    long feed_phase=0;
    long burst_gap=0,burst_min=0,burst_max=6000; // masked bursts: mean gap (0 = off), length range
    // Stall inside the handler: about one handler in stall_gap loses 0..stall cycles between
    // the last gate write and the timestamp (stall_at=0) or just before the gate writes (1).
    long stall=0,stall_gap=0,stall_at=0;
    long seed=1;
    int latchcomp=1,stop=1,quiet=1;
    // Poll mode of the engine (poll=1): lat and gap then describe the poll loop (period event
    // -> first cycle read of the body; end of a body -> first read of the next when the flag
    // was already up), and hwlat keeps the modeled hardware (latch, timer count) where the
    // interrupt path with that latency has it. entry is the figure given to the engine
    // (default: the true one, SMSE_IRQ_ENTRY_TEP_CYC + lat - hwlat).
    int poll=0;
    long hwlat=-1,entry=-1;
    // Engine calibration at run time (COM:ENGCAL): fresh-entry gap, frame source; -1 = default.
    long fresh=-1,src=-1;
    // Pass criteria on the frame statistics, -1 = not checked: bounds on late_min (least
    // lateness of the fresh entries in the last full window of 4096 ticks) and on ref_early.
    long late_min_lo=-1,late_min_hi=-1,ref_early_max=-1;
};

struct IsrRow {uint64_t entry,write,end;int32_t pos[6];uint32_t dneg,dpos,dbig,mpos,cap,resync;};
std::vector<IsrRow> rows;
size_t row_n=0;
uint64_t frame_t0=0;             // engine phase reference of the current sync, reconstructed
bool frame_valid=false;
uint32_t frame_resyncs=0;
bool frame_pending=true;
struct Sync {uint64_t entry,t0;};
std::vector<Sync> syncs;
// Burst edges: the handler that opens a burst (first release after closed gates) and the one
// that closes it. Only these writes can cost a pulse when their latch is misjudged, so the
// run records how close they land to the boundary the engine assumes (signed, in cycles:
// >= 0 means the engine files the write after its boundary).
struct Edge {
    uint64_t n=0;long after_min=100000,before_min=100000;unsigned hist[12]={}; // 8-cycle bins, -32..+64
    void add(long s) {
        ++n;
        if(s>=0){if(s<after_min)after_min=s;} else if(-s<before_min)before_min=-s;
        if(s>=-32 && s<64)++hist[(s+32)/8];
    }
} edge_open,edge_close;
bool prev_release=false;

void hook() {
    uint32_t dneg,dpos,dbig,mpos,smax;engine.latchStats(&dneg,&dpos,&dbig,&mpos,&smax);
    const uint32_t rs=engine.resyncs();
    if(rs!=frame_resyncs){frame_resyncs=rs;frame_pending=true;}
    else if(frame_pending) {
        // The engine places its reference at (first cycle read - 72) on the first tick after
        // start/resume/resync. The first read costs 16 model cycles after entry.
        frame_t0=plant::isr_entry_cycle+16-72;frame_valid=true;frame_pending=false;
        syncs.push_back({plant::isr_entry_cycle,frame_t0});
    }
    if(frame_valid && !frame_pending) {
        const bool release=plant::last_gate_release>=plant::isr_entry_cycle;
        if(release!=prev_release) {
            long s=long((plant::last_gate_write-frame_t0+kPeriod-engine.frameBoundary())%kPeriod);if(s>=480)s-=960;
            (release?edge_open:edge_close).add(s);
        }
        prev_release=release;
    }
    if(rows.empty())return;
    IsrRow& r=rows[row_n++%rows.size()];
    r.entry=plant::isr_entry_cycle;r.write=plant::last_gate_write;r.end=plant::cycle;
    for(int i=0;i<6;++i)r.pos[i]=engine.getPosition(i);
    r.dneg=dneg;r.dpos=dpos;r.dbig=dbig;r.mpos=mpos;r.cap=engine.guardCapped();r.resync=rs;
}

long ik_skew=0;
int linear_ik(const float* pose,int32_t* counts) {
    for(int i=0;i<6;++i)counts[i]=(int32_t)lroundf(pose[2]*(1.0f+float(ik_skew*i)/100000.0f));
    return 0;
}

uint64_t rng_state=1;
uint64_t rnd(){rng_state^=rng_state<<13;rng_state^=rng_state>>7;rng_state^=rng_state<<17;return rng_state;}

long round16(long v){return ((v+8)/16)*16;}

struct Model {long spin_all=0,spin_step=0,tail_cost=0,gap=0,latency=72,latch=955,body_idle=0,body_step=0,total_step=0,total_idle=0;};
Model apply(const Opt& o) {
    Model m;
    // First cycle read happens 16 model cycles after entry.
    m.latency=o.lat-16;require(m.latency>=0,"lat below the model read cost");
    // Model body: first read -> gate writes = 32 + D (D = 16 + spin rounded up to 16 when
    // spin > 0), gate writes -> last engine read = 48, then tail_cost.
    long post=48+3*o.wcost;
    if(o.body_idle>0) {
        require(o.tail>=post,"tail shorter than the model engine tail");
        m.tail_cost=o.tail-post;
        long d_idle=round16(o.body_idle-o.tail-32);require(d_idle>=32,"idle body too short for the tail");
        long step=o.body_step>0?o.body_step:o.body_idle;
        long d_step=round16(step-o.tail-32);require(d_step>=d_idle,"step body shorter than idle body");
        m.spin_all=d_idle-16;m.spin_step=d_step-d_idle;
        m.body_idle=32+d_idle+o.tail;m.body_step=32+d_step+o.tail;
    } else {
        m.body_idle=m.body_step=32+post;
    }
    if(o.gap>0) {
        // Keep the requested (step body + gap) total despite the 16-cycle body quantisation.
        long want=(o.body_step>0?o.body_step:(o.body_idle>0?o.body_idle:m.body_step))+o.gap;
        long g=want-m.body_step-16;require(g>=1,"gap too short");
        m.gap=g;
    }
    m.total_step=m.body_step+(m.gap?m.gap+16:0);m.total_idle=m.body_idle+(m.gap?m.gap+16:0);
    // The engine's frame: origin at (first read - 72), the first read 16 model cycles after
    // entry. TEZ latch (method 1) at latency + 883 after the period event, that is 939 in the
    // frame against the 955 the engine assumes for it; TEP latch (method 2, the default)
    // tep_lead = 299 earlier, at 640 in the frame as the engine assumes. dlatch offsets both;
    // the timer count is not moved by it, so with the frame taken from the count dlatch is a
    // true error of the assumed boundary.
    // hwlat (poll mode) keeps latch and count where the interrupt path with that latency
    // has them, whatever the entry latency of the poll loop is.
    const long hw=o.hwlat>=0?o.hwlat-16:m.latency;require(hw>=0,"hwlat below the model read cost");
    m.latch=hw+883+o.dlatch;require(m.latch>0,"latch phase");
    plant::timing.latch_phase=uint64_t(m.latch);
    plant::timing.count_zero=uint64_t(hw+649);
    plant::timing.entry_latency=uint64_t(m.latency);
    plant::timing.reentry_gap=uint64_t(m.gap);
    plant::timing.entry_jitter=uint64_t(o.jitter);
    plant::timing.gate_write_cost=uint64_t(o.wcost);
    plant::timing.tail_cost=uint64_t(m.tail_cost);
    plant::timing.record_events=false;
    plant::timing.stall_max=uint64_t(o.stall);plant::timing.stall_gap=uint64_t(o.stall_gap);
    plant::timing.stall_before_write=o.stall_at!=0;
    return m;
}

struct Check {
    int64_t diff[6]={},maxabs[6]={};
    bool diverged=false;uint64_t first_cycle=0,last_ok_cycle=0;int first_axis=-1;int64_t first_diff=0;
    unsigned changes=0,quiet_points=0;
} chk;
Opt opt;

void dump_trace(uint64_t from,uint64_t to);

// Rest: every gate closed in the shadow and in the latch (so the handler that closed them has
// run and booked), the last pulse over, and no release written for four periods.
// The engine books a step in the tick that decides it, one tick before its gate is written:
// a rest point also needs the engine's own pipeline to be empty.
bool quiet() {return plant::gates_idle() && engine.pipelineIdle() && plant::cycle>plant::last_gate_release+4*kPeriod && plant::all_step_low();}
void compare(bool final_check) {
    ++chk.quiet_points;
    bool changed=false;
    for(int i=0;i<6;++i) {
        const int64_t d=int64_t(engine.getPosition(i))-plant::axes[i].pin_steps;
        if(d!=chk.diff[i]) {
            changed=true;++chk.changes;
            if(!chk.diverged){chk.diverged=true;chk.first_cycle=plant::cycle;chk.first_axis=i;chk.first_diff=d;}
        }
        chk.diff[i]=d;
        const int64_t a=d<0?-d:d;if(a>chk.maxabs[i])chk.maxabs[i]=a;
    }
    if(changed && chk.changes<=6 && !opt.trace.empty() && chk.first_cycle==plant::cycle)dump_trace(chk.last_ok_cycle,plant::cycle);
    if(!changed)chk.last_ok_cycle=plant::cycle;
    (void)final_check;
}

// Tick-by-tick trace of the window between the last agreeing quiet point and the first
// disagreeing one: handler rows (entry, write, the latch that took the write, the latch the
// engine's arithmetic assigns to it, what the engine booked) interleaved with pin events.
void dump_trace(uint64_t from,uint64_t to) {
    FILE* f=fopen(opt.trace.c_str(),"w");if(!f)return;
    const auto tr=plant::trace_snapshot();
    const uint64_t epoch=plant::timer_epoch,lp=plant::timing.latch_phase%kPeriod;
    fprintf(f,"# scenario %s  window cycles %llu..%llu  timer epoch %llu  latch phase %llu (mod 960 %llu)\n",
        opt.name.c_str(),(unsigned long long)from,(unsigned long long)to,(unsigned long long)epoch,
        (unsigned long long)plant::timing.latch_phase,(unsigned long long)lp);
    fprintf(f,"# period events at epoch+960k; latch events at epoch+%llu+960j\n",(unsigned long long)(lp?lp:kPeriod));
    for(const auto& s:syncs)fprintf(f,"# engine sync at handler entry %llu -> reference T0=%llu (engine boundary: write timestamps at T0+%d+960n)\n",
        (unsigned long long)s.entry,(unsigned long long)s.t0,int(SMSE_TEP_BOUNDARY_CYC));
    fprintf(f,"# columns: cycle kind ...; ISR rows: entry k=period index, eph=entry phase after period event,\n");
    fprintf(f,"#   write cycle, wph=write phase in the engine frame ((stamp-T0+5) mod 960, boundary at 0/960),\n");
    fprintf(f,"#   real=cycle of the latch that took the write, eng=cycle of the latch the engine assigns to it\n");
    fprintf(f,"#   (expressed in write time: the engine reads its timestamp 16 model cycles after the last write),\n");
    fprintf(f,"#   miss=(eng-real) in periods,\n");
    fprintf(f,"#   booked=change of getPosition per motor in this handler, counters as deltas\n");
    const size_t n=row_n<rows.size()?row_n:rows.size();
    size_t ri=row_n-n;
    IsrRow prev{};bool have_prev=false;
    auto print_row=[&](const IsrRow& r) {
        const uint64_t first_latch=epoch+(lp?lp:kPeriod);
        const uint64_t real=r.write<first_latch?first_latch:first_latch+((r.write-first_latch)/kPeriod+1)*kPeriod;
        const uint64_t stamp=r.write+16;
        // t0 of the sync in force at this row
        uint64_t t0=0;for(const auto& s:syncs)if(s.entry<=r.entry)t0=s.t0;
        const uint64_t q=(stamp-t0+5)/kPeriod;
        const uint64_t eng=t0-5+(q+1)*kPeriod-16;
        const long long miss=((long long)eng-(long long)real+(long long)kPeriod/2+1000*(long long)kPeriod)/(long long)kPeriod-1000;
        fprintf(f,"%llu ISR k=%llu eph=%llu write=%llu wph=%llu real=%llu eng=%llu miss=%lld",
            (unsigned long long)r.entry,(unsigned long long)((r.entry-epoch)/kPeriod),(unsigned long long)((r.entry-epoch)%kPeriod),
            (unsigned long long)r.write,(unsigned long long)((stamp-t0+5)%kPeriod),
            (unsigned long long)real,(unsigned long long)eng,miss);
        if(have_prev) {
            fprintf(f," booked=[");for(int i=0;i<6;++i)fprintf(f,"%s%d",i?",":"",(int)(r.pos[i]-prev.pos[i]));
            fprintf(f,"] dneg+%u dpos+%u dbig+%u mpos+%u cap+%u resync+%u",r.dneg-prev.dneg,r.dpos-prev.dpos,r.dbig-prev.dbig,
                r.mpos-prev.mpos,r.cap-prev.cap,r.resync-prev.resync);
        }
        fprintf(f," pos0=%d\n",(int)r.pos[0]);
    };
    size_t ti=0;
    while(ti<tr.size() && tr[ti].cycle<from)++ti;
    // rows before the window still seed prev
    while(ri<row_n && rows[ri%rows.size()].entry<from){prev=rows[ri%rows.size()];have_prev=true;++ri;}
    while(ti<tr.size() || ri<row_n) {
        const bool row_next=ri<row_n && (ti>=tr.size() || rows[ri%rows.size()].end<=tr[ti].cycle);
        if(row_next) {
            const IsrRow& r=rows[ri%rows.size()];if(r.entry>to)break;
            print_row(r);prev=r;have_prev=true;++ri;continue;
        }
        const auto& e=tr[ti++];if(e.cycle>to)break;
        switch(e.kind) {
        case 'W': fprintf(f,"%llu   write op%d release=%s%s\n",(unsigned long long)e.cycle,(int)e.a,
                      (e.b&(1<<6))?"-":"A",(e.b&(1<<8))?"-":"B");break;
        case 'L': if(e.b)fprintf(f,"%llu   LATCH released=0x%02x\n",(unsigned long long)e.cycle,(unsigned)e.b);
                  else fprintf(f,"%llu   latch (all gated)\n",(unsigned long long)e.cycle);break;
        case 'R': fprintf(f,"%llu   PIN rise axis %d sign %+d\n",(unsigned long long)e.cycle,(int)e.a,(int)e.b);break;
        case 'D': fprintf(f,"%llu   DIR axis %d level %d\n",(unsigned long long)e.cycle,(int)e.a,(int)e.b);break;
        case 'M': fprintf(f,"%llu   irq masked%s\n",(unsigned long long)e.cycle,e.a?" (burst)":" (feed)");break;
        case 'U': fprintf(f,"%llu   irq unmasked\n",(unsigned long long)e.cycle);break;
        case 'T': fprintf(f,"%llu   handler stalls %d cycles %s\n",(unsigned long long)e.cycle,(int)e.b,
                      e.a?"between the gate writes and the timestamp":"before the gate writes");break;
        default: break; // E/X are covered by the ISR rows
        }
    }
    fprintf(f,"# at %llu: booked-pin per motor =",(unsigned long long)to);
    for(int i=0;i<6;++i)fprintf(f," %lld",(long long)(int64_t(engine.getPosition(i))-plant::axes[i].pin_steps));
    fprintf(f,"\n");fclose(f);
}

void advance_to(uint64_t c){if(c>plant::cycle)plant::advance(c-plant::cycle);}

void feed(const int32_t* target) {
    plant::mask_irq(true);
    plant::advance(uint64_t(opt.cs/2));
    for(int i=0;i<6;++i)if((opt.mask>>i)&1)require(engine.setTarget(i,target[i]),"target rejected");
    plant::advance(uint64_t(opt.cs-opt.cs/2)+(opt.cs_rand>0?rnd()%uint64_t(opt.cs_rand+1):0));
    plant::mask_irq(false);
}

void run(const Opt& o,const Model& m) {
    SharedMcpwmStepEngine::MotorConfig cfg[6];
    for(int i=0;i<6;++i){cfg[i].stepPin=10+i;cfg[i].dirPin=i<3?20+i:33+i-3;cfg[i].invertDir=(i%2)==1;
        cfg[i].softLimitMin=-1000000;cfg[i].softLimitMax=1000000;
        plant::axes[i].minimum=-1000000;plant::axes[i].maximum=1000000;plant::axes[i].hall_at=-2000000;}
    require(engine.init(cfg),"engine initialization failed");
    require(engine.start(),"engine start failed");
    engine.setLatchComp(o.latchcomp!=0);
    engine.setIsrDelay(uint32_t(m.spin_all),uint32_t(m.spin_step));
    if(o.fresh>=0 || o.src>=0) {
        uint32_t c[11];engine.engCal(c);
        require(engine.setEngCal(o.fresh>=0?uint32_t(o.fresh):c[0],c[1],o.src>=0?uint32_t(o.src):c[2],c[3],c[4]),"engine calibration refused");
    }
    if(o.poll) {
        const long entry=o.entry>=0?o.entry:long(SMSE_IRQ_ENTRY_TEP_CYC)+o.lat-(o.hwlat>=0?o.hwlat:o.lat);
        require(!engine.isRunning(),"poll mode needs the commission build (timer stopped after start)");
        require(engine.setPollMode(true,int32_t(entry)),"poll mode refused");
        plant::poll=[]{return _smse_poll_step();};
    }
    plant::after_isr=hook;
    plant::seed_jitter(uint64_t(o.seed));
    if(o.burst_gap>0)plant::mask_bursts(uint64_t(o.seed),uint64_t(o.burst_gap),uint64_t(o.burst_min),uint64_t(o.burst_max));
    if(!engine.isRunning()) {
        // Commission build: start() leaves the timer stopped; resume() is the arm.
        if(o.sync_late>0){plant::mask_irq(true);engine.resume();plant::advance(uint64_t(m.latency+o.sync_late));plant::mask_irq(false);}
        else engine.resume();
    }
    require(engine.isRunning(),"engine did not arm");
    plant::run_us(100);engine.resetIsrStats();

    r14::PoseTune tune;tune.rate=o.rate;tune.window=r14::PoseTune::kWindowMax;
    const bool sine=o.wave=="sine";
    if(sine){tune.interp=true;tune.lp_hz=40;tune.lead=0.024f;tune.lead_tau=0.004f;}
    require(tune.valid(),"pose tune invalid");
    r14::PoseStage stage;stage.reset(tune);r14::PoseInput in;
    const uint64_t t_start=plant::cycle+uint64_t(o.feed_phase);
    const uint64_t ticks=uint64_t(o.seconds*2000.0+0.5);
    int32_t target[6]={};
    int64_t now_us=0;
    uint64_t k=0;
    for(;;++k) {
        const bool active=k<ticks;
        uint64_t at=t_start+k*kTick;
        if(o.feed_jitter>0)at+=rnd()%uint64_t(o.feed_jitter+1);
        advance_to(at);
        if(o.quiet && quiet())compare(false);
        if(o.wave=="single") {
            // single_rep isolated moves of +single_n steps, one every 4 feed ticks from tick 4.
            const uint64_t total=4+4*uint64_t(o.single_rep);
            if(k>=4 && k<total && k%4==0)for(int i=0;i<6;++i)target[i]+=o.single_n;
            feed(target);
            if(k>=total+8 && quiet())break;
        } else if(o.wave=="burst") {
            // Direct targets: burst_n steps per feed tick, reversing every burst_rev ticks,
            // ending where it started.
            const uint64_t leg=uint64_t(o.burst_rev);
            const uint64_t total=(ticks/(2*leg))*(2*leg);
            if(k<total){const bool up=((k/leg)%2)==0;for(int i=0;i<6;++i)target[i]+=up?o.burst_n:-o.burst_n;}
            feed(target);
            if(k>=total+8 && quiet())break;
        } else {
            const double t=double(k)*500e-6;
            if(sine) {
                // Host stream: a pose every 10 ms, interpolated over 15 ms (board command).
                if(k%20==0) {
                    double env=1;const double ramp=0.2,T=o.seconds;
                    if(t<ramp)env=t/ramp; else if(t>T-ramp)env=(T-t)/ramp;
                    if(env<0)env=0;
                    env=env*env*(3-2*env);
                    const double v=active?o.amp*env*std::sin(2*3.14159265358979323846*o.hz*t):0.0;
                    for(int i=0;i<6;++i)in.from[i]=stage.u[i];
                    in.in[2]=float(v);in.t0=now_us;in.dur=15000;
                }
            } else {
                // Square: hold pose, jumps between +amp and -amp; approach at the rate cap.
                const double half=0.5/o.hz;
                const uint64_t phase=uint64_t(t/half);
                in.in[2]=active?float((phase%2)==0?o.amp:-o.amp):0.0f;in.t0=now_us;in.dur=1;
            }
            if(k%stage.tune.div==0)stage.evaluate(in,now_us,linear_ik,uint8_t(o.mask));
            for(int i=0;i<6;++i)if((o.mask>>i)&1)target[i]=stage.step(i,r14::PoseTune::kTickUs);
            feed(target);
            now_us+=r14::PoseTune::kTickUs;
            if(!active) {
                bool rest=true;
                for(int i=0;i<6;++i)if((o.mask>>i)&1)rest=rest && stage.want[i]==0 && target[i]==0 && engine.getPosition(i)==0;
                if(rest && k>ticks+40 && quiet())break;
                require(k<ticks+40000,"motors never came to rest");
            }
        }
    }
    plant::run_us(2000);
    require(quiet(),"pipeline not quiet at the end");
    compare(true);
}

std::map<std::string,std::string> presets() {
    // Board-like interrupt path: lat 317, gap 139, bodies 623 idle / 660 one motor / 696 two /
    // 859 six stepping. "ideal" keeps the unmodified model so the harness itself is checked.
    const std::string board=" lat=317 gap=139 body_idle=623 tail=240 burst_max=6000";
    const std::string b1=board+" mask=1 body_step=660",b2=board+" mask=33 body_step=696",b6=board+" mask=63 body_step=859";
    const std::string bursts=" burst_gap=160000";
    std::map<std::string,std::string> p;
    p["ideal_six_sine"]="mask=63 wave=sine seconds=2";
    p["ideal_six_square"]="mask=63 wave=square hz=4 seconds=2";
    p["one_sine"]=b1+" wave=sine seconds=2";
    p["two_sine"]=b2+" wave=sine seconds=2";
    p["six_sine"]=b6+" wave=sine seconds=2";
    p["one_square"]=b1+" wave=square hz=4 seconds=2";
    p["two_square"]=b2+" wave=square hz=4 seconds=2";
    p["six_square"]=b6+" wave=square hz=4 seconds=2";
    p["one_sine_bursts"]=b1+" wave=sine seconds=2"+bursts;
    p["two_sine_bursts"]=b2+" wave=sine seconds=2"+bursts;
    p["six_sine_bursts"]=b6+" wave=sine seconds=2"+bursts;
    p["one_square_bursts"]=b1+" wave=square hz=4 seconds=2"+bursts;
    p["two_square_bursts"]=b2+" wave=square hz=4 seconds=2"+bursts;
    p["six_square_bursts"]=b6+" wave=square hz=4 seconds=2"+bursts;
    // One motor with the board's COM:ISRDELAY step=200 (step body 660+200).
    p["one_sine_step200"]=board+" mask=1 body_step=860 wave=sine seconds=2";
    p["one_sine_step200_bursts"]=board+" mask=1 body_step=860 wave=sine seconds=2"+bursts;
    // Reproducers. Two things differ from the presets above: the real latch is 8 cycles later
    // than the engine assumes (boundary 963 instead of 955), and the gate writes sit 32 cycles
    // later in the handler body (tail 208), which leaves the boundary guard about 54 cycles of
    // budget on a tick that steps with the long body. These FAIL against the current engine.
    const std::string off=" tail=208 dlatch=8";
    // Smallest: one motor, step body 860 (the board run with COM:ISRDELAY step=200), one
    // commanded step whose opening tick is held 300 cycles by the target update.
    p["repro_one_step"]=board+" mask=1 body_step=860 wave=single single_rep=2 feed_jitter=0 cs=300 feed_phase=148 seconds=0.01"+off;
    p["repro_six_step"]=board+" mask=63 body_step=859 wave=single single_rep=2 feed_jitter=0 cs=300 feed_phase=148 seconds=0.01"+off;
    p["repro_six_sine"]=b6+" wave=sine seconds=2"+off;
    p["repro_six_sine_early"]=b6+" wave=sine seconds=2 tail=208 dlatch=-8";
    p["repro_one_sine_step200"]=board+" mask=1 body_step=860 wave=sine seconds=2"+off;
    // Same two settings with the short step bodies: the guard keeps its budget. These PASS.
    p["control_one_sine"]=b1+" wave=sine seconds=2"+off;
    p["control_two_sine"]=b2+" wave=sine seconds=2"+off;
    // Poll mode: the same bodies, entered 48 cycles after the period event by the poll loop
    // (40 from the end of a body when the flag is already up) instead of 317 through the
    // interrupt dispatcher; latch and timer count stay where the board has them (hwlat).
    // fresh=300 separates the two kinds of tick in this model (whose body has its last
    // engine read before the modeled tail, see apply()): one that follows a long body comes
    // about 230 cycles after that read and is not fresh, an idle one waits for its period
    // event and is. late_min then says how much later the entries are than the figure
    // given to the engine. That figure is 40 here, 8 below the true 48, as
    // a calibration on the board would leave it: the frame comes from the timer count,
    // which is read to a few cycles only, and a figure above the true entry by that much
    // would count every idle tick as early (ref_early) and nearly a period late.
    const std::string pl=" poll=1 hwlat=317 lat=48 entry=40 gap=40 tail=240 fresh=300 body_idle=623 burst_max=6000 late_min_hi=16";
    const std::string quiet=" ref_early_max=0";   // not with bursts: an entry after a masked stretch comes at any phase
    const std::string p1=pl+" mask=1 body_step=660",p6=pl+" mask=63 body_step=859";
    p["poll_one_sine"]=p1+" wave=sine seconds=2"+quiet;
    p["poll_six_sine"]=p6+" wave=sine seconds=2"+quiet;
    p["poll_one_square"]=p1+" wave=square hz=4 seconds=2"+quiet;
    p["poll_six_square"]=p6+" wave=square hz=4 seconds=2"+quiet;
    p["poll_six_sine_bursts"]=p6+" wave=sine seconds=2"+bursts;
    p["poll_six_square_bursts"]=p6+" wave=square hz=4 seconds=2"+bursts;
    p["poll_one_sine_step200_bursts"]=pl+" mask=1 body_step=860 wave=sine seconds=2"+bursts;
    // (Frame from the entries, src=0 or 2: refused by the engine in poll mode, the booking
    // would depend on the entry figure. plant_poll_mode checks the refusal.)
    // Calibration reading: an entry figure 32 cycles too small shows as late_min = 32 (the
    // count still agrees, the frame comes from the timer count).
    p["poll_entry_low"]=p6+" wave=sine seconds=2 entry=16 late_min_lo=24 late_min_hi=48"+quiet;
    return p;
}

void set(Opt& o,const std::string& kv) {
    const size_t eq=kv.find('=');require(eq!=std::string::npos,"argument is not key=value: "+kv);
    const std::string k=kv.substr(0,eq),v=kv.substr(eq+1);
    auto L=[&]{return std::strtol(v.c_str(),nullptr,0);};
    if(k=="wave")o.wave=v; else if(k=="trace")o.trace=v; else if(k=="name")o.name=v;
    else if(k=="mask")o.mask=unsigned(L()); else if(k=="seconds")o.seconds=std::atof(v.c_str());
    else if(k=="hz")o.hz=std::atof(v.c_str()); else if(k=="amp")o.amp=std::atof(v.c_str());
    else if(k=="rate")o.rate=int(L()); else if(k=="burst_n")o.burst_n=int(L()); else if(k=="burst_rev")o.burst_rev=int(L());
    else if(k=="single_n")o.single_n=int(L()); else if(k=="single_rep")o.single_rep=int(L());
    else if(k=="stall")o.stall=L(); else if(k=="stall_gap")o.stall_gap=L(); else if(k=="stall_at")o.stall_at=L();
    else if(k=="lat")o.lat=L(); else if(k=="gap")o.gap=L(); else if(k=="body_idle")o.body_idle=L();
    else if(k=="body_step")o.body_step=L(); else if(k=="tail")o.tail=L(); else if(k=="dlatch")o.dlatch=L();
    else if(k=="wcost")o.wcost=L(); else if(k=="jitter")o.jitter=L(); else if(k=="sync_late")o.sync_late=L();
    else if(k=="cs")o.cs=L(); else if(k=="cs_rand")o.cs_rand=L(); else if(k=="skew")o.skew=L(); else if(k=="feed_jitter")o.feed_jitter=L(); else if(k=="feed_phase")o.feed_phase=L();
    else if(k=="burst_gap")o.burst_gap=L(); else if(k=="burst_min")o.burst_min=L(); else if(k=="burst_max")o.burst_max=L();
    else if(k=="seed")o.seed=L(); else if(k=="latchcomp")o.latchcomp=int(L()); else if(k=="stop")o.stop=int(L());
    else if(k=="quiet")o.quiet=int(L());
    else if(k=="poll")o.poll=int(L()); else if(k=="hwlat")o.hwlat=L(); else if(k=="entry")o.entry=L();
    else if(k=="fresh")o.fresh=L(); else if(k=="src")o.src=L();
    else if(k=="late_min_lo")o.late_min_lo=L(); else if(k=="late_min_hi")o.late_min_hi=L(); else if(k=="ref_early_max")o.ref_early_max=L();
    else require(false,"unknown key "+k);
}
void set_all(Opt& o,const std::string& line) {
    size_t i=0;
    while(i<line.size()) {
        while(i<line.size() && line[i]==' ')++i;
        size_t j=i;while(j<line.size() && line[j]!=' ')++j;
        if(j>i)set(o,line.substr(i,j-i));
        i=j;
    }
}
}

int main(int argc,char** argv) {
    const auto p=presets();
    if(argc<2 || std::string(argv[1])=="list") {
        for(const auto& e:p)printf("%-26s %s\n",e.first.c_str(),e.second.c_str());
        return argc<2?2:0;
    }
    std::string error;
    Model m;
    try {
        const std::string first=argv[1];
        int from=1;
        if(first.find('=')==std::string::npos) {
            const auto it=p.find(first);require(it!=p.end(),"unknown preset "+first);
            opt.name=first;set_all(opt,it->second);from=2;
        }
        for(int i=from;i<argc;++i)set(opt,argv[i]);
        rng_state=uint64_t(opt.seed)*0x9E3779B97F4A7C15ull+99;if(!rng_state)rng_state=1;
        plant::initialize();
        m=apply(opt);ik_skew=opt.skew;
        if(!opt.trace.empty()){plant::trace_enable(1u<<17);rows.assign(1u<<14,IsrRow{});}
        run(opt,m);
        if(opt.stop) {
            engine.stop();
            require(!engine.isRunning() && !plant::timer_running(),"timer did not stop");
            require(!engine.stopTimingFault(),"stop failed to drain within its software budget");
            require(plant::all_step_low(),"STEP remained high after stop");
            for(int i=0;i<6;++i) {
                const int64_t d=int64_t(engine.getPosition(i))-plant::axes[i].pin_steps;
                require(d==chk.diff[i],"stop changed the booked-minus-pin difference");
                require(plant::axes[i].rising_edges==plant::axes[i].falling_edges,"unpaired modeled STEP edges");
            }
        }
    } catch(const std::exception& e){error=e.what();}
    bool agree=true;for(int i=0;i<6;++i)if(chk.diff[i]!=0)agree=false;
    for(int i=0;i<6;++i){const int64_t d=int64_t(engine.getPosition(i))-plant::axes[i].pin_steps;
        if(!error.empty()){chk.diff[i]=d;if(d)agree=false;}}
    uint32_t dneg=0,dpos=0,dbig=0,mpos=0,smax=0;engine.latchStats(&dneg,&dpos,&dbig,&mpos,&smax);
    const uint32_t isr=engine.isrCount();
    uint32_t fs[14];engine.frameStats(fs);
    uint32_t pi[8];engine.pollInfo(pi);
    if(error.empty()) {
        // Frame statistics and mode, where the scenario asks for them.
        if(opt.late_min_lo>=0 && (fs[5]==0xffffffffu || long(fs[5])<opt.late_min_lo))error="late_min below the expected range";
        else if(opt.late_min_hi>=0 && (fs[5]==0xffffffffu || long(fs[5])>opt.late_min_hi))error="late_min above the expected range";
        else if(opt.ref_early_max>=0 && long(fs[2])>opt.ref_early_max)error="fresh entries ahead of the frame";
        else if(opt.poll && (!pi[0] || uint64_t(pi[5])!=plant::isr_entries || !pi[7]))error="poll loop: mode, deadman count or parking wrong";
        else if(!opt.poll && (pi[0] || pi[5] || pi[2] || pi[3]!=fs[8]))error="interrupt mode touched by the poll code";
        else if(fs[13]!=0)error="write_unsure counted";
    }
    // Pass: booked == pin at every rest point of the run and at the end, and no plant error.
    const bool pass=error.empty() && agree && chk.changes==0;
    printf("RESULT name=%s pass=%d diff=[",opt.name.c_str(),pass?1:0);
    for(int i=0;i<6;++i)printf("%s%lld",i?",":"",(long long)chk.diff[i]);
    printf("] maxabs=[");
    for(int i=0;i<6;++i)printf("%s%lld",i?",":"",(long long)chk.maxabs[i]);
    printf("] changes=%u quiet_points=%u first_ms=%.3f first_axis=%d guard_cap=%u dneg=%u dpos=%u dbig=%u mpos=%u since_max=%u"
           " missed=%u resync=%u skip_max=%u isr=%u body_avg=%.0f body_max=%u gap_min=%u bursts=%llu stalls=%llu steps0=%u dirchg0=%u pin0=%lld"
           " model=[lat=%ld latch=%ld gap=%ld body_idle=%ld body_step=%ld total_idle=%ld total_step=%ld] err=\"%s\"\n",
        chk.changes,chk.quiet_points,chk.diverged?double(chk.first_cycle)/240000.0:-1.0,chk.first_axis,
        engine.guardCapped(),dneg,dpos,dbig,mpos,smax,engine.isrMissed(),engine.resyncs(),engine.skipMax(),isr,
        isr?double(engine.isrCycles())/isr+double(opt.body_idle>0?opt.tail-32:0):0.0,
        engine.isrMaxCycles()+uint32_t(opt.body_idle>0?opt.tail-32:0),engine.isrGapMin(),
        (unsigned long long)plant::mask_burst_count,(unsigned long long)plant::stall_count,engine.getTotalSteps(0),engine.getDirChanges(0),(long long)plant::axes[0].rising_edges,
        m.latency+16,m.latch,m.gap?m.gap+16:0,m.body_idle,m.body_step,m.total_idle,m.total_step,error.c_str());
    printf("FRAME name=%s locked=%u acq_pulls=%u lock_retries=%u ref_early=%u write_slow=%u write_unsure=%u"
           " late_max=%u late_min=%u wr_min=%u band_skip=%u band_spin=%u boundary=%u band_before=%u band_after=%u\n",
        opt.name.c_str(),fs[7],fs[0],fs[1],fs[2],fs[3],fs[13],fs[4],fs[5],fs[6],engine.bandSkips(),fs[12],fs[8],fs[9],fs[10]);
    printf("MODE name=%s poll=%u entry=%u shift=%u boundary_eff=%u tvoff_eff=%u beat=%u parked=%u entries=%llu\n",
        opt.name.c_str(),pi[0],pi[1],pi[2],pi[3],pi[4],pi[5],pi[7],(unsigned long long)plant::isr_entries);
    auto edge_line=[](const char* tag,const Edge& e) {
        printf("EDGES name=%s %s n=%llu nearest_after=%ld nearest_before=%ld hist_-32..+64_by8=[",opt.name.c_str(),tag,
            (unsigned long long)e.n,e.after_min==100000?-1:e.after_min,e.before_min==100000?-1:e.before_min);
        for(int i=0;i<12;++i)printf("%s%u",i?",":"",e.hist[i]);
        printf("]\n");
    };
    edge_line("opening",edge_open);edge_line("closing",edge_close);
    printf("%s %s\n",pass?"PASS":"FAIL",opt.name.c_str());
    return pass?0:1;
}
