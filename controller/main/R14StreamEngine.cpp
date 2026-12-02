// See R14StreamEngine.h. Stage S2 of DESIGN-STREAM-ENGINE.md: the stream engine on the
// twelve real pads, dry. The service is R14StreamEngineModel.h (Core); this file is the
// pads, the three pin counters, the lock, the place the service runs in and the tests.
//   Pads       STEP 0..5 = GPIO 4..9 on LCD lines 0..5, DIR 0..5 = GPIO 10,11,12,13,14,17 on
//              lines 6..11. Taken at OPEN (their selection is kept and put back at CLOSE).
//   Counters   three, on the STEP and DIR pads of one set of axes (COM:PRB ENG OPEN 1: axes
//              1 2 3, OPEN 2: axes 4 5 0). The fourth counter of the chip is the one of
//              axis 0 of the commissioning code and is left alone.
//   Service    every 250 us. Where it runs is runner_start() alone (OPEN <set> <where>):
//              0 the esp_timer task (core 0), the renderer in it; 1 a task of core 1 the
//              timer wakes, the renderer in it; 2 the esp_timer task (core 0), and the
//              renderer a task of core 1 (as the probe's OPEN option 8): build 20 has it
//              at kRenderPrio and wakes it from the end-of-frame interrupt of the DMA on
//              core 1 as well as from the service; 3 is the task as build 19 had it.
//   Renderer   Renderer::render (the shared-pass one), run from RAM. A block is chosen
//              with the lock, rendered without it and linked with it if the hand-off still
//              stands: r14stream::Handoff, kept by Core (next, commit), the one rule for
//              all three places.
//   Stops      the hard stop writes the inhibit first, then the fill of the nearest block.
//              The tests make their stops from a task of core 1, at any phase of the service,
//              and (build 20) from a timer interrupt of core 0 or a task above the renderer.
//   Settings   a write to the settings store is refused while the engine or the probe has
//              the LCD (Gate, R14StreamEngineModel.h; the nvs calls are wrapped at link time).
//   Down       panic, hang, watchdog (panic handler) and restart (shutdown handler): inhibit
//              first, the six STEP pads to plain outputs, low, then the record (kept over
//              the restart, completed and judged at the next boot).
#include "R14StreamEngine.h"
#include "R14StreamEngineModel.h"
#include "R14LcdStream.h"
#include "R14Hardware.h"
#include "CobsTransport.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_task.h"
#include "esp_system.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_task_wdt.h"
#include "esp_ipc.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "soc/soc.h"
#include "soc/interrupt_core1_reg.h"
#include "soc/interrupts.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "hal/gpio_ll.h"
#include "hal/lcd_ll.h"
#include "hal/gdma_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/pcnt_struct.h"
#include "soc/lcd_cam_struct.h"
#include "soc/system_struct.h"
#include <atomic>
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>

namespace {
using namespace r14engine;
constexpr int kStepPad[kAxes]={4,5,6,7,8,9},kDirPad[kAxes]={10,11,12,13,14,17};
constexpr uint32_t kInhibitBit=1u<<15,kArmBit=1u<<16;      // GPIO47 and GPIO48 in the second pad word
constexpr uint32_t kEstopBit=1u<<21;                       // GPIO21: 1 = E-stop
constexpr uint32_t kUdf=GDMA_LL_EVENT_TX_L1_FIFO_UDF|GDMA_LL_EVENT_TX_L3_FIFO_UDF;
constexpr uint32_t kDscr=GDMA_LL_EVENT_TX_DESC_ERROR;      // the DMA met a descriptor it could not use
static_assert(kUdf==r14probe::kDmaUdf && kDscr==r14probe::kDmaDscr,"the event bits as the model names them");
constexpr int64_t kFieldAgeUs=500000;                      // the field supply must have been read this lately
static_assert(r14stream::kBlockWords==1000 && r14stream::kRing==r14lcd::kRing,"the transport is opened for these");
static_assert(kAxes==6 && kStepPad[0]==4 && kStepPad[5]==9,"the handlers take GPIO 4..9");
// The priority plan of core 1 (build 20). The highest level of the scheduler stays with
// the IPC task of the core (a flash operation and esp_ipc park the core through it) and
// with a test's task that must cut into a render; the render task has the next one, above
// every other task that runs on core 1; a test's watch runs below the renderer.
constexpr UBaseType_t kAbovePrio=configMAX_PRIORITIES-1,kRenderPrio=configMAX_PRIORITIES-2,kRenderPrio19=ESP_TASK_TIMER_PRIO,kWatchPrio=ESP_TASK_TIMER_PRIO-1;
static_assert(kRenderPrio>kRenderPrio19 && kWatchPrio<kRenderPrio19,"the order of the plan");

// What Core stores through.
struct LcdPort {
    static uint16_t* block(int d){return r14lcd::block(d);}
    static void describe(int d,int next){r14lcd::describe(d,next);}
    static void fill(int d,uint16_t word){r14lcd::fill(d,word);}
    static void link(int d,int next){r14lcd::link(d,next);}
};
struct Counter {pcnt_unit_handle_t unit;pcnt_channel_handle_t chan;int hw,last;int64_t total;};
// The books as the last service call left them, for a handler that finds the lock taken.
struct Books {
    int32_t linked[kAxes],retired[kAxes],lo[kAxes],hi[kAxes];uint32_t doubt[kAxes];
    int32_t total[kCounters],last[kCounters];uint32_t hw[kCounters];
    uint32_t live,feeding,set,blocks;
};

portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
LcdPort port;
Core<LcdPort> core(&port);
struct Engine {
    volatile bool open,dead;           // dead: the dry rule was broken, the STEP pads are given up
    int set,where;uint32_t mask;
    bool pads;uint32_t sel[2*kAxes];   // the selection of the twelve pads as found at OPEN
    uint32_t dir_latch,dir_pins;
    esp_timer_handle_t timer;TaskHandle_t runner;
    TaskHandle_t render;               // where 2, 3: the render task of core 1
    volatile bool awake;int64_t wake_at;       // it runs; when the service woke it
    volatile uint32_t eof_at;          // when the end-of-frame interrupt woke it (us, low word, never 0)
    bool hooked;                       // the end-of-frame interrupt is installed (where 2)
    uint32_t wake_n,ewake_n,ewake_max;int32_t lead_min;
    volatile uint32_t flash_ops;       // flash operations of any caller while the engine was open
    Counter cnt[kCounters];
    Pattern pat;
    uint64_t r_sum,svc_sum;
    uint32_t dma,lcd,r_max,r_min,r_n,r_over,r_limit,svc_max,svc_n,fill_max,wake_max;
    int r_core;
    volatile uint32_t stall_us;        // the service waits this long once, after a render
    volatile bool rendering;           // a block is between next() and commit()
    volatile int down_req;             // K_PANIC or K_HANG, to be made by the service itself
    int64_t field_seen;
} e;
Published<Books> pub;
Gate gate;                             // settings writes against a live stream
std::atomic<bool> render_quit{false},render_gone{false},render_ready{false};
volatile bool hook_on=false;
volatile uint32_t armed_kind=0;
RTC_NOINIT_ATTR Down down;
std::atomic<bool> dry_latch{false},stop{false};
std::atomic<bool>* claim=nullptr;
QueueHandle_t jobs=nullptr;
bool shutdown_set=false;
char result[504]="ENG:RESULT none";
const char* volatile test="none";
volatile uint32_t done=0,of=0;

void say(const char* format,...) {
    char line[504];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    if(n>0)cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),n);
}
void finish(const char* format,...) {
    char line[504];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    if(n<=0)return;
    portENTER_CRITICAL(&lock);std::memcpy(result,line,size_t(n)+1);portEXIT_CRITICAL(&lock);
    cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),n);
}
// "a,b,c" of n values.
const char* list(char* out,size_t size,const int64_t* v,int n) {
    size_t at=0;out[0]=0;
    for(int i=0;i<n && at<size;++i)at+=size_t(snprintf(out+at,size-at,i?",%lld":"%lld",(long long)v[i]));
    return out;
}
inline int64_t now_us(){return esp_timer_get_time();}
inline uint32_t cycles(){return uint32_t(esp_cpu_get_cycle_count());}
// A counter of the chip as it stands: 16 bits, signed.
inline __attribute__((always_inline)) int raw(int hw){return int(int16_t(PCNT.cnt_unit[hw].pulse_cnt_un));}
// Build 29: one read of a counted lane of a stream of the motors into its total, folded at the
// limit where the register returns to zero (+-30000): the count of record past +-30000.
inline __attribute__((always_inline)) void pin_step(int hw,int& last,int64_t& total) {
    const int v=raw(hw);total+=fold_at(v,last,r14m0::kPinCountLimit);last=v;
}

// -- The dry rule ---------------------------------------------------------------------
inline bool dry_pads() {
    const uint32_t a=GPIO.in,b=GPIO.in1.val;
    return (a&kEstopBit) && (b&kInhibitBit) && !(b&kArmBit);
}
struct Dry {bool snap,iox,adc,fresh,field,estop,inhibit,arm,ok;};
// Task context only (the snapshot of the board inputs is behind a mutex).
Dry dry_read() {
    Dry d=Dry();
    r14::BoardInputs board;
    d.snap=r14_hardware_snapshot(board);
    const uint64_t now=uint64_t(now_us());
    d.iox=d.snap && board.expander_ok;d.adc=d.snap && board.adc_ok;
    d.fresh=d.iox && now>=board.sampled_us && now-board.sampled_us<=uint64_t(kFieldAgeUs);
    d.field=d.snap && board.field_good;
    const uint32_t a=GPIO.in,b=GPIO.in1.val;
    d.estop=(a&kEstopBit)!=0;d.inhibit=(b&kInhibitBit)!=0;d.arm=(b&kArmBit)!=0;
    d.ok=d.fresh && !d.field && d.estop && d.inhibit && !d.arm;
    return d;
}

// -- Pads -----------------------------------------------------------------------------
inline __attribute__((always_inline)) void step_pads_low() {
    for(uint32_t g=4;g<10;++g){GPIO.out_w1tc=1u<<g;GPIO.func_out_sel_cfg[g].val=SIG_GPIO_OUT_IDX;}
}
inline void hand_pulses(int gpio,int n) {
    for(int i=0;i<n;++i){GPIO.out_w1ts=1u<<gpio;esp_rom_delay_us(5);GPIO.out_w1tc=1u<<gpio;esp_rom_delay_us(5);}
}
inline void pad_level(int gpio,bool high){if(high)GPIO.out_w1ts=1u<<gpio;else GPIO.out_w1tc=1u<<gpio;}

// -- Pin counters ---------------------------------------------------------------------
void counter_close(Counter& c) {
    if(c.unit){pcnt_unit_stop(c.unit);pcnt_unit_disable(c.unit);pcnt_unit_remove_watch_point(c.unit,kCountLimit);pcnt_unit_remove_watch_point(c.unit,-kCountLimit);}
    if(c.chan)pcnt_del_channel(c.chan);
    if(c.unit)pcnt_del_unit(c.unit);
    c=Counter();c.hw=-1;
}
// STEP of the axis counted by the level of its DIR pad, the sign as the renderer has it
// (Renderer::dir_level). Both pads are plain outputs here. The hardware unit is found and
// the sign proven by pulses made by hand: five with this unit stopped must not count on it,
// five more must (the counter of axis 0 of the commissioning code counts STEP0 as well, so
// "the unit that moved" alone would not name this one); then five up read +5 and ten down -5.
// 0: open. Else what failed: 1 the unit, 2 its settings, 3 no or more than one unit found, 4 the sign.
int counter_open(Counter& c,int axis) {
    const int step=kStepPad[axis],dir=kDirPad[axis];const bool inv=r14stream::kDirInverted[axis];
    pcnt_unit_config_t u={};u.high_limit=kCountLimit;u.low_limit=-kCountLimit;
    if(pcnt_new_unit(&u,&c.unit)!=ESP_OK){c.unit=nullptr;return 1;}
    pcnt_chan_config_t cfg={};cfg.edge_gpio_num=step;cfg.level_gpio_num=dir;cfg.flags.io_loop_back=1;
    if(pcnt_new_channel(c.unit,&cfg,&c.chan)!=ESP_OK){c.chan=nullptr;return 1;}
    // The channel setup pulls both pads up; they are driven outputs.
    gpio_pullup_dis(gpio_num_t(step));gpio_pullup_dis(gpio_num_t(dir));
    esp_rom_gpio_connect_out_signal(uint32_t(step),SIG_GPIO_OUT_IDX,false,false);
    esp_rom_gpio_connect_out_signal(uint32_t(dir),SIG_GPIO_OUT_IDX,false,false);
    if(pcnt_channel_set_edge_action(c.chan,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_HOLD)!=ESP_OK ||
       pcnt_channel_set_level_action(c.chan,inv?PCNT_CHANNEL_LEVEL_ACTION_INVERSE:PCNT_CHANNEL_LEVEL_ACTION_KEEP,
           inv?PCNT_CHANNEL_LEVEL_ACTION_KEEP:PCNT_CHANNEL_LEVEL_ACTION_INVERSE)!=ESP_OK ||
       pcnt_unit_add_watch_point(c.unit,kCountLimit)!=ESP_OK || pcnt_unit_add_watch_point(c.unit,-kCountLimit)!=ESP_OK ||      // the counter returns to zero at both
       pcnt_unit_enable(c.unit)!=ESP_OK || pcnt_unit_clear_count(c.unit)!=ESP_OK || pcnt_unit_start(c.unit)!=ESP_OK)return 2;
    const bool dir_was=((GPIO.out>>dir)&1u)!=0;
    pad_level(dir,!inv);esp_rom_delay_us(5);      // DIR for a rising count
    int a[4],b[4],d[4];
    if(pcnt_unit_stop(c.unit)!=ESP_OK)return 2;
    for(int i=0;i<4;++i)a[i]=raw(i);
    hand_pulses(step,5);
    for(int i=0;i<4;++i)b[i]=raw(i);
    if(pcnt_unit_start(c.unit)!=ESP_OK)return 2;
    hand_pulses(step,5);
    for(int i=0;i<4;++i)d[i]=raw(i);
    c.hw=-1;int found=0;
    for(int i=0;i<4;++i)if(b[i]==a[i] && d[i]-b[i]==5){c.hw=i;++found;}
    if(found!=1){pad_level(dir,dir_was);c.hw=-1;return 3;}
    pcnt_unit_clear_count(c.unit);
    bool ok=raw(c.hw)==0;
    hand_pulses(step,5);ok=ok && raw(c.hw)==5;
    pad_level(dir,inv);esp_rom_delay_us(5);       // DIR for a falling count
    hand_pulses(step,10);ok=ok && raw(c.hw)==-5;
    pad_level(dir,dir_was);esp_rom_delay_us(5);
    pcnt_unit_clear_count(c.unit);
    c.last=raw(c.hw);c.total=0;
    return ok && c.last==0?0:4;
}
inline void counters_poll() {
    for(int k=0;k<kCounters;++k){Counter& c=e.cnt[k];if(c.hw<0)continue;const int v=raw(c.hw);c.total+=fold(v,c.last);c.last=v;}
}

// -- Motor 0 alone (build 21) ---------------------------------------------------------
struct M0 {
    bool on=false,dry=false;           // the engine is open in this mode; under the dry rule
    int hw=-1,last=0;int64_t total=0;  // the pin counter of axis 0 (the commissioning code's unit)
    int32_t limit=0;
    r14m0::Gen gen;
    bool live=false;                   // build 25: a LIVE run, lg in place of gen
    r14m0::LiveGen lg;
    // Build 47: the last service that read the motor rule kept (its start, us), and the cut of the hard stop that ended a
    // LIVE6 run on the motors (R14EStopPause.h; es_pad: the E-stop pad read asserted then).
    int64_t rule_ok_at=0;r14pause::Raw es;bool es_pad=false;
    uint32_t refused=0;                // blocks refused: a pulse of another axis, or a target past the limit
    uint32_t sel_step=0,sel_dir=0;     // the two pads as found
    bool halted=false;
    // Build 28: a LIVE6 run (axes != 1): lg6 in place of lg, the pads of every lane of axes, and
    // the pin counter of every counted lane (axis 0's unit, and the COM:PADSEL units of the
    // lanes of axes that are counted). hw6[0] is hw. Each counter is read as axis 0's is: the
    // difference of two raw reads folded at the unit's limit (build 29: r14m0::kPinCountLimit, the
    // register returns to 0 at +-30000, so a lane may go to the LIVE limit, 41000, and back).
    // One counting routine for every lane (pin_step).
    bool six=false;
    uint32_t axes=1,counted=1;
    int hw6[kAxes]={-1,-1,-1,-1,-1,-1},last6[kAxes]={};int64_t total6[kAxes]={};
    uint32_t sel6_step[kAxes]={},sel6_dir[kAxes]={};
    r14m0::LiveGen6 lg6;
    // The canary (dry only): lane, mode (1 hold, 2 moving), done, the sign it counts, the block it went in.
    int can_lane=-1,can_mode=0,can_sign=0;bool can_done=false;uint32_t can_block=0,can_tries=0;
    // LiveGen6::step (or LiveGen::step) inside core.next, and the first hold of the lock in
    // render_one (next() and the refusal), longest, cycles. r_max holds render_ram only.
    uint32_t gen_max=0,hold_max=0;
    uint64_t hold_sum=0,hold_n=0;int64_t run_t0=0;   // the sums for the CPU figures of R14Live6Result
};
M0 m0;
std::atomic<bool> m0_permit{false};
std::atomic<int> m0_state{0};
struct M0Stage {void step(int64_t target[kAxes]) {
    if(m0.six){const uint32_t c=cycles();m0.lg6.step(target,core.chain.planned,now_us());const uint32_t d=cycles()-c;if(d>m0.gen_max)m0.gen_max=d;}
    else if(m0.live){const uint32_t c=cycles();m0.lg.step(target,core.chain.planned[0],now_us());const uint32_t d=cycles()-c;if(d>m0.gen_max)m0.gen_max=d;}
    else m0.gen.step(target,core.chain.planned[0]);
}};
M0Stage m0_stage;
// The motor rule, from the pads: no E-stop, the inhibit reads released, and the caller's permission.
inline __attribute__((always_inline)) bool m0_rule() {
    return (GPIO.in&kEstopBit)==0 && (GPIO.in1.val&kInhibitBit)==0 && m0_permit.load(std::memory_order_relaxed);
}

// -- The books for the handlers -------------------------------------------------------
// With the lock held. A handler takes a whole copy or none (Published, R14StreamEngineModel.h).
void publish(int64_t now) {
    Books& b=pub.open();
    const auto& c=core.chain;
    int64_t lo[kAxes],hi[kAxes];
    for(int a=0;a<kAxes;++a){lo[a]=hi[a]=c.retired[a];b.doubt[a]=0;}
    for(int i=0;i<kRing;++i) {
        const Chain::Block& k=c.block[i];
        if(!k.used || k.staged)continue;
        const bool over=c.over(k,now);
        for(int a=0;a<kAxes;++a) {
            if(over){lo[a]+=Chain::net(k,a);hi[a]+=Chain::net(k,a);}
            else {lo[a]-=k.neg[a];hi[a]+=k.pos[a];b.doubt[a]+=uint32_t(k.pos[a])+uint32_t(k.neg[a]);}
        }
    }
    for(int a=0;a<kAxes;++a){b.linked[a]=int32_t(c.linked[a]);b.retired[a]=int32_t(c.retired[a]);b.lo[a]=int32_t(lo[a]);b.hi[a]=int32_t(hi[a]);}
    for(int k=0;k<kCounters;++k){b.total[k]=int32_t(e.cnt[k].total);b.last[k]=e.cnt[k].last;b.hw[k]=uint32_t(e.cnt[k].hw);}
    b.live=c.live?1u:0u;b.feeding=core.feed?1u:0u;b.set=uint32_t(e.set);b.blocks=uint32_t(c.blocks);
    pub.close();
}
// The record of a handler: the books, the counters now (the STEP pads are low already) and
// 12 ms later (the whole ring plays in 8 ms). Registers and RAM only.
void IRAM_ATTR __attribute__((noinline,flatten)) down_write(uint32_t kind,uint32_t hooked,uint32_t inhibit,uint32_t step_sel) {
    Books b;
    const bool whole=pub.read(b);      // the service of the other core may be publishing
    down.magic=0;down.stage=0;down.torn=whole?0u:1u;
    down.kind=kind;down.hooked=hooked;
    down.live=b.live;down.feeding=b.feeding;down.set=b.set;down.blocks=b.blocks;
    for(int a=0;a<kAxes;++a){down.linked[a]=b.linked[a];down.retired[a]=b.retired[a];down.lo[a]=b.lo[a];down.hi[a]=b.hi[a];down.doubt[a]=b.doubt[a];}
    for(int k=0;k<kCounters;++k){down.total[k]=b.total[k];down.last[k]=b.last[k];down.hw[k]=b.hw[k];}
    down.inhibit=inhibit;down.step_sel=step_sel;
    down.boot_inhibit=down.boot_clk=down.boot_lcd=down.boot_sel=down.sel_after=down.released=0;
    for(int i=0;i<4;++i){down.p1[i]=raw(i);down.b1[i]=down.b2[i]=0;}
    esp_rom_delay_us(12000);
    for(int i=0;i<4;++i)down.p2[i]=raw(i);
    down.stage=1;down.magic=kDownMagic;
}
inline __attribute__((always_inline)) uint32_t step_plain() {
    uint32_t v=0;
    for(uint32_t g=4;g<10;++g)if((GPIO.func_out_sel_cfg[g].val&0x1ffu)==SIG_GPIO_OUT_IDX)v|=1u<<(g-4);
    return v;
}
inline __attribute__((always_inline)) uint32_t inhibit_read() {
    const uint32_t b=GPIO.in1.val;
    return ((b&kInhibitBit)?1u:0u)|((b&kArmBit)?2u:0u);
}

// -- Stops ----------------------------------------------------------------------------
// With the lock held, from any task or core. The inhibit first; then the one store that
// has a deadline (kStopFillUs); then the rest of the revoke.
// The part with the deadline runs from RAM, nothing called from flash (as the probe's
// stop_first, build 15): the time is from the reading of `now` to the last word of the fill.
struct First {int64_t now;int d;uint32_t took;};
IRAM_ATTR __attribute__((noinline,flatten)) void stop_first(First& f) {
    GPIO.out1_w1ts.val=kInhibitBit;GPIO.out1_w1tc.val=kArmBit;
    f.now=now_us();const uint32_t c0=cycles();
    uint16_t word=0;
    f.d=core.chain.nearest(f.now,&word);
    if(f.d>=0)r14lcd::fill(f.d,word);
    f.took=cycles()-c0;
}
int hard_stop_locked(int why,int64_t* at=nullptr) {
    First f;
    stop_first(f);
    if(f.d>=0 && f.took>e.fill_max)e.fill_max=f.took;
    if(at)*at=f.now;
    return core.stop(f.now,f.d,why);
}
// The dry rule is broken: hard stop, and the STEP pads are no longer the stream's.
void dry_fault_locked() {
    hard_stop_locked(F_DRY);
    step_pads_low();
    e.dead=true;
}
// Build 47b: the GPIO21 rising edge (the E-stop / Pause button opens the loop), timestamped by its interrupt (entry latency a few
// us; the first rising edge after arming only: the slow RC edge may chatter at the threshold). Armed at the open of a LIVE6 session
// on the motors, read at the hard stop. Every edge (both ways) is also kept in a ring for COM:ESTOP EDGES? (the owner's J2 session
// on the spare: bounce and edge times).
std::atomic<int64_t> es_edge_at{0};
struct EdgeLog { volatile uint32_t n=0; volatile int64_t t[16]={}; volatile uint8_t lvl[16]={}; } es_edges;
bool es_isr_on=false;
void IRAM_ATTR es_edge_isr(void*) {
    const int64_t t=esp_timer_get_time();
    const uint32_t lv=(GPIO.in>>21)&1u;
    const uint32_t k=es_edges.n;es_edges.t[k&15]=t;es_edges.lvl[k&15]=uint8_t(lv);es_edges.n=k+1;
    if(lv && es_edge_at.load(std::memory_order_relaxed)==0)es_edge_at.store(t,std::memory_order_relaxed);
}
bool es_edge_install() {
    if(es_isr_on)return true;
    const esp_err_t e=gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if(e!=ESP_OK && e!=ESP_ERR_INVALID_STATE)return false;
    if(gpio_set_intr_type(GPIO_NUM_21,GPIO_INTR_ANYEDGE)!=ESP_OK || gpio_isr_handler_add(GPIO_NUM_21,es_edge_isr,nullptr)!=ESP_OK)return false;
    es_isr_on=gpio_intr_enable(GPIO_NUM_21)==ESP_OK;
    return es_isr_on;
}
// Motor 0 alone: the rule of the stream is broken, or the caller stops it. The inhibit is
// written first (hard_stop_locked). The pads of axes 1-5 are not the stream's and are not
// touched, and STEP0 stays the stream's until the close: the blocks that play at the stop
// play out to the pin, so the pin counter and the booked count stay equal (the bracket).
void m0_fault_locked(int why) {
    // Build 47: the E-stop pad at the stop (the motor rule's own bit), read before the inhibit is written.
    const bool pad=(GPIO.in&kEstopBit)!=0;
    int64_t at=0;
    hard_stop_locked(why,&at);
    // The cut of a LIVE6 run on the motors: the gate may have closed from kGateLeadUs before the last service that read the
    // pad released (an E-stop), or at this inhibit write (any other stop of the engine's own).
    if(m0.on && m0.six && !m0.dry) {
        const int64_t ok=pad?(m0.rule_ok_at?m0.rule_ok_at:at-250):at;
        core.played(ok,at,pad,es_edge_at.load(),m0.es);m0.es_pad=pad;
    }
    e.dead=true;
}

// -- The service ----------------------------------------------------------------------
// The renderer from RAM: no word of it waits for the flash cache (as the probe's render_ram).
IRAM_ATTR __attribute__((noinline,flatten)) void render_ram(Ticket& t){core.render(t);}
// One block: chosen with the lock, rendered without it, linked with it if the hand-off
// still stands (Core::commit). Called by the one context that renders. False: nothing to render.
void canary_try(const Ticket& t);
// Build 28: the next() of a LIVE6 run (LiveGen6 for six lanes, the plan of six lanes) from RAM, as
// render_ram is: it runs with the engine lock held and interrupts masked, and on core 1 the pose
// task's IK and cue code evict the flash cache between two blocks. From flash it held the lock
// up to 211 us on the spare (smoke s0, MEASURED), and the service of core 0, spinning for the
// lock with its interrupts masked, left the USB console ring to overflow (rxdrop 413 in one lap).
// The same for the stream of motor 0 (a LIVE run of axis 0 and the pattern): spare session a, build 28 d4041ce
// against 26c in one session (MEASURED): with next() from flash the axis-0 LIVE replays lost 50, 256 and 279
// COM:RAW (rxdrop) where 26c lost 0, and a COM:STOP took 871 ms to answer. The arithmetic is the same code.
IRAM_ATTR __attribute__((noinline,flatten)) bool next6_ram(int64_t now,Ticket& t){return core.next(now,m0_stage,t);}
bool render_one(bool task,bool& any) {
    Ticket t;
    portENTER_CRITICAL(&lock);
    const uint32_t h0=cycles();
    if(e.open && !e.dead && core.feed && core.chain.live) {
        // How far the tail is ahead when the renderer comes to look, in blocks.
        const int32_t lead=int32_t(core.chain.ahead(now_us()));
        if(lead<e.lead_min)e.lead_min=lead;
    }
    bool on=e.open && !e.dead && (m0.on?next6_ram(now_us(),t):core.next(now_us(),e.pat,t));
    if(on && m0.on && !(m0.six?(r14m0::m6_ticket_ok(t.n,m0.axes) && r14m0::m6_target_ok(core.target,m0.axes,m0.limit)):
                              (r14m0::m0_ticket_ok(t.n) && r14m0::m0_target_ok(core.target,m0.limit)))) {
        // Refused before a word of it is rendered: a pulse of an axis that is not axis 0 (build 28:
        // of a lane outside the run's axes), or a target past the limit of this stream. The stream
        // ends by a hard stop.
        ++m0.refused;m0_fault_locked(F_FILL);publish(now_us());on=false;
    }
    const bool canary=on && m0.on && m0.six && m0.can_mode && !m0.can_done && m0.dry && core.rendered>=uint64_t(m0.can_block);
    if(m0.on){const uint32_t h=cycles()-h0;if(h>m0.hold_max)m0.hold_max=h;if(on){m0.hold_sum+=h;++m0.hold_n;}}
    if(!on){if(task)e.awake=false;portEXIT_CRITICAL(&lock);return false;}
    e.rendering=true;
    portEXIT_CRITICAL(&lock);
    const uint32_t c0=cycles();
    render_ram(t);                     // the block is free: nothing reads it, no stop writes to it
    const uint32_t took=cycles()-c0;
    if(canary)canary_try(t);           // dry only (three gates: the model, m0.dry, dry_pads() now)
    const uint32_t wait=e.stall_us;
    if(wait){esp_rom_delay_us(wait);e.stall_us=0;}
    portENTER_CRITICAL(&lock);
    e.rendering=false;
    // A stop may have come since next(): commit() looks again, with the lock held. (Every
    // way to `dead` is through a hard stop, so a block is never linked on a dead engine.)
    if(core.commit(now_us(),t))any=true;
    if(took>e.r_max)e.r_max=took;
    if(took<e.r_min)e.r_min=took;
    if(took>=e.r_limit)++e.r_over;
    e.r_sum+=took;++e.r_n;
    e.r_core=int(xPortGetCoreID());
    publish(now_us());                 // in the same hold of the lock as the link
    portEXIT_CRITICAL(&lock);
    return true;
}
// Where 2, 3: the renderer on core 1. It sleeps until blocks are wanted, renders until none
// is, sleeps again. Who wakes it: the service of core 0 when it finds blocks wanted (every
// 250 us, and only as timely as core 0 is), and with where 2 the end-of-frame interrupt of
// the DMA, taken on this core: a block has just been played to its end, so one more is
// wanted. The interrupt takes no lock (it would wait for the service in the middle of a
// block); the task looks under the lock, as it always did, and sleeps again if nothing is
// wanted. The hand-off rule is not touched: next() and commit() are the task's as before.
// eof_n: the interrupts taken; eof_busy: of them, those that found the task at work (no wake);
// eof_first: wakes by the interrupt alone (the service had not asked) that rendered a block.
volatile uint32_t eof_n=0,eof_busy=0,eof_first=0;
bool eof_wake() {
    eof_n=eof_n+1;
    if(e.awake || !e.render){eof_busy=eof_busy+1;return false;}
    if(!e.eof_at)e.eof_at=uint32_t(now_us())|1u;
    BaseType_t woken=pdFALSE;
    vTaskNotifyGiveFromISR(e.render,&woken);
    return woken==pdTRUE;
}
void render_loop(void*) {
    // The interrupt is installed on the core of the caller: this task's.
    e.hooked=e.where==int(kWhereSplit) && r14lcd::eof_hook(eof_wake);
    if(e.hooked)r14lcd::eof_irq(true);
    render_ready.store(true);
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(render_quit.load())break;
        portENTER_CRITICAL(&lock);
        const bool asked=e.wake_at!=0;
        if(e.wake_at){const uint32_t w=uint32_t(now_us()-e.wake_at);if(w>e.wake_max)e.wake_max=w;e.wake_at=0;++e.wake_n;}
        const uint32_t ea=e.eof_at;
        if(ea){const uint32_t w=(uint32_t(now_us())|1u)-ea;e.eof_at=0;if(w>e.ewake_max)e.ewake_max=w;++e.ewake_n;}
        e.awake=true;
        portEXIT_CRITICAL(&lock);
        bool any=false;
        while(render_one(true,any)){}
        if(ea && !asked && any)eof_first=eof_first+1;
    }
    if(e.hooked)r14lcd::eof_irq(false);
    render_gone.store(true);
    vTaskDelete(nullptr);
}
void service_body() {
    portENTER_CRITICAL(&lock);
    if(!e.open || e.dead){portEXIT_CRITICAL(&lock);return;}
    const int64_t t1=now_us();
    int d=r14lcd::eof_desc();
    if(d<0)d=r14lcd::eof_desc();       // a torn read
    if(d<0)d=core.addr;                // nothing read to an end yet
    counters_poll();
    if(m0.on) {
        pin_step(m0.hw,m0.last,m0.total);
        if(m0.six)for(int a=1;a<kAxes;++a)if(m0.hw6[a]>=0)pin_step(m0.hw6[a],m0.last6[a],m0.total6[a]);
    }
    e.dma|=r14lcd::dma_events();e.lcd|=r14lcd::lcd_events();
    const bool dry=m0.on?(m0.dry?dry_pads() && m0_permit.load(std::memory_order_relaxed):m0_rule()):dry_pads();
    if(dry && m0.on && !m0.dry)m0.rule_ok_at=t1;   // build 47: the pad read released after t1 (a lower bound for the E-stop)
    const int64_t t2=now_us();
    int64_t count[kAxes]={};
    for(int k=0;k<kCounters;++k)count[kCountSet[e.set][k]]=e.cnt[k].total;
    if(m0.on)count[0]=m0.total;        // the mask is axis 0 alone (build 28, LIVE6: the counted lanes)
    if(m0.on && m0.six)for(int a=1;a<kAxes;++a)if(m0.hw6[a]>=0)count[a]=m0.total6[a];
    const bool hard=core.begin(d,t1,t2,count,e.mask);
    if(!dry){if(m0.on)m0_fault_locked(F_DRY);else dry_fault_locked();publish(now_us());portEXIT_CRITICAL(&lock);return;}
    if(hard)hard_stop_locked(0);
    if(where_split(uint32_t(e.where))) {
        // The renderer is the task of core 1: wake it, and enter a staged chain.
        const int64_t t=now_us();
        const bool wake=!e.awake && core.wants(t);
        if(wake && !e.wake_at)e.wake_at=t;
        core.finish_split(t);
        publish(now_us());
        portEXIT_CRITICAL(&lock);
        if(wake && e.render)xTaskNotifyGive(e.render);
        return;
    }
    publish(now_us());
    portEXIT_CRITICAL(&lock);
    bool any=false;
    for(int k=0;k<2 && render_one(false,any);++k){}
    portENTER_CRITICAL(&lock);
    if(e.open && !e.dead)core.finish(now_us(),any);
    publish(now_us());
    portEXIT_CRITICAL(&lock);
}
volatile uint32_t svc_gap=0;int64_t svc_last=0;      // the longest time between two calls of the service (us), and the last call
void service() {
    const int64_t at=now_us();
    if(svc_last && at-svc_last>int64_t(svc_gap))svc_gap=uint32_t(at-svc_last);
    svc_last=at;
    const uint32_t c0=cycles();
    service_body();
    const uint32_t took=cycles()-c0;
    if(took>e.svc_max)e.svc_max=took;
    e.svc_sum+=took;++e.svc_n;
    const int req=e.down_req;
    if(req) {
        // The down tests, made at the end of a service call by the service itself.
        e.down_req=0;
        if(req==K_PANIC)abort();
        portDISABLE_INTERRUPTS();
        for(;;){}                      // the interrupt watchdog ends it
    }
}
// Where the service and the renderer run. This is the one place that says so: 0 both in
// the esp_timer task (core 0, as build 15); 1 both in a task of core 1 that the timer
// wakes; 2 the service in the esp_timer task and the renderer in a task of core 1 at
// kRenderPrio (build 20; render_loop says who wakes it); 3 the same task at the priority of
// the esp_timer task, woken by the service alone (build 19).
void runner_tick(void*) {
    if(e.where!=1)service();
    else if(e.runner)xTaskNotifyGive(e.runner);
}
void runner_task(void*) {
    for(;;){ulTaskNotifyTake(pdTRUE,portMAX_DELAY);service();}
}
bool runner_start() {
    if(e.where==1 && !e.runner &&
       xTaskCreatePinnedToCore(runner_task,"r14engsvc",4096,nullptr,configMAX_PRIORITIES-3,&e.runner,1)!=pdPASS){e.runner=nullptr;return false;}
    if(where_split(uint32_t(e.where)) && !e.render) {
        render_quit.store(false);render_gone.store(false);render_ready.store(false);
        if(xTaskCreatePinnedToCore(render_loop,"r14engrnd",4096,nullptr,e.where==int(kWhereSplit)?kRenderPrio:kRenderPrio19,&e.render,1)!=pdPASS){e.render=nullptr;return false;}
        for(int i=0;i<100 && !render_ready.load();++i)vTaskDelay(1);
        if(!render_ready.load() || (e.where==int(kWhereSplit) && !e.hooked))return false;
    }
    esp_timer_create_args_t timer={};timer.callback=runner_tick;timer.name="r14eng";timer.skip_unhandled_events=true;
    if(esp_timer_create(&timer,&e.timer)!=ESP_OK){e.timer=nullptr;return false;}
    return esp_timer_start_periodic(e.timer,250)==ESP_OK;
}
void runner_stop() {
    if(e.timer){esp_timer_stop(e.timer);esp_timer_delete(e.timer);e.timer=nullptr;}
    vTaskDelay(pdMS_TO_TICKS(3));      // a call under way on the other core ends
    if(e.render) {
        // The render task ends by itself, behind the block it may be rendering.
        render_quit.store(true);xTaskNotifyGive(e.render);
        for(int i=0;i<200 && !render_gone.load();++i)vTaskDelay(1);
        e.render=nullptr;
    }
}
// With the lock held: the statistics of a test.
void stats_clear() {
    for(int a=0;a<kAxes;++a)core.made[a]=0;
    e.dma=e.lcd=e.r_max=e.r_n=e.r_over=e.svc_max=e.svc_n=e.fill_max=e.wake_max=0;e.r_sum=e.svc_sum=0;
    e.r_min=UINT32_MAX;e.r_core=-1;e.wake_at=0;
    e.wake_n=e.ewake_n=e.ewake_max=0;e.eof_at=0;e.lead_min=INT32_MAX;e.flash_ops=0;eof_n=0;eof_busy=0;eof_first=0;svc_gap=0;svc_last=0;
}

// -- Restart --------------------------------------------------------------------------
// esp_restart() from any task: the same as the panic handler does, with the lock.
void on_shutdown() {
    if(!e.open)return;
    portENTER_CRITICAL(&lock);
    if(!e.dead)hard_stop_locked(0);
    e.dead=true;
    step_pads_low();
    publish(now_us());
    const uint32_t inhibit=inhibit_read(),sel=step_plain();
    if(!(down.magic==kDownMagic && down.stage==1))down_write(armed_kind?armed_kind:uint32_t(K_RESET),2,inhibit,sel);
    portEXIT_CRITICAL(&lock);
    r14lcd::lcd_stop();
}

// -- Open and close -------------------------------------------------------------------
void engine_close() {
    runner_stop();
    portENTER_CRITICAL(&lock);e.open=false;portEXIT_CRITICAL(&lock);
    gate.release(1);
    hook_on=false;
    if(e.pads) {
        // The pads back as they were found, STEP first. The DIR pads show their latch again.
        for(int a=0;a<kAxes;++a){GPIO.out_w1tc=1u<<kStepPad[a];GPIO.func_out_sel_cfg[kStepPad[a]].val=e.sel[a];}
        for(int a=0;a<kAxes;++a)GPIO.func_out_sel_cfg[kDirPad[a]].val=e.sel[kAxes+a];
        e.pads=false;
    }
    r14lcd::halt();r14lcd::release();
    for(int k=0;k<kCounters;++k)counter_close(e.cnt[k]);
}
// 0: open. Else the step that failed, everything taken down again: 1 the dry rule, 2..4 a
// counter (the detail in `detail`), 10+ the transport (r14lcd::open), 20 the runner, 21 a
// settings write was under way and did not end.
int engine_open(int set,int where,int& detail) {
    detail=0;
    if(!dry_read().ok)return 1;
    // No settings write from here on; one that is under way ends first.
    gate.hold(1);
    for(int i=0;i<500 && !gate.idle();++i)vTaskDelay(1);
    if(!gate.idle()){gate.release(1);return 21;}
    e.hooked=false;
    dry_latch.store(true);             // from here on only a reboot ends dry mode
    e.set=set;e.where=where;e.mask=count_mask(set);e.dead=false;
    e.stall_us=0;e.rendering=false;e.down_req=0;armed_kind=0;e.awake=false;
    e.r_limit=r14probe::kRenderLimitUs*esp_rom_get_cpu_ticks_per_us();
    for(int k=0;k<kCounters;++k){e.cnt[k]=Counter();e.cnt[k].hw=-1;}
    // The pads as found; then all twelve plain outputs, STEP low, DIR as its latch stands.
    uint16_t dir=0;uint32_t pins=0;
    for(int a=0;a<kAxes;++a) {
        e.sel[a]=GPIO.func_out_sel_cfg[kStepPad[a]].val;e.sel[kAxes+a]=GPIO.func_out_sel_cfg[kDirPad[a]].val;
        if((GPIO.out>>kDirPad[a])&1u)dir|=Render::dir_bit(a);
        if((GPIO.in>>kDirPad[a])&1u)pins|=1u<<a;
    }
    e.dir_latch=uint32_t(dir>>kAxes);e.dir_pins=pins;
    e.pads=true;
    for(int a=0;a<kAxes;++a) {
        GPIO.out_w1tc=1u<<kStepPad[a];
        esp_rom_gpio_connect_out_signal(uint32_t(kStepPad[a]),SIG_GPIO_OUT_IDX,false,false);
        esp_rom_gpio_connect_out_signal(uint32_t(kDirPad[a]),SIG_GPIO_OUT_IDX,false,false);
    }
    for(int k=0;k<kCounters;++k) {
        detail=counter_open(e.cnt[k],kCountSet[set][k]);
        if(detail){engine_close();return 2+k;}
    }
    const int step=r14lcd::open(r14stream::kBlockWords,r14lcd::kEof);
    if(step){detail=step;engine_close();return 10+step;}
    r14lcd::start(dir);                // both idle buffers: STEP low, DIR as the pins stand
    portENTER_CRITICAL(&lock);
    const int64_t t=now_us();
    r14lcd::go();
    core.start(t,dir,r14lcd::eof_desc());
    stats_clear();
    e.pat=Pattern();e.pat.land();
    publish(t);
    portEXIT_CRITICAL(&lock);
    esp_rom_delay_us(2000);            // the lines stand at the idle word
    for(int a=0;a<kAxes;++a) {
        esp_rom_gpio_connect_out_signal(uint32_t(kStepPad[a]),uint32_t(LCD_DATA_OUT0_IDX+a),false,false);
        esp_rom_gpio_connect_out_signal(uint32_t(kDirPad[a]),uint32_t(LCD_DATA_OUT0_IDX+kAxes+a),false,false);
    }
    if(!shutdown_set)shutdown_set=esp_register_shutdown_handler(on_shutdown)==ESP_OK;
    e.field_seen=now_us();
    portENTER_CRITICAL(&lock);e.open=true;portEXIT_CRITICAL(&lock);
    hook_on=true;
    if(!shutdown_set || !runner_start()){engine_close();return 20;}
    return 0;
}

// -- Tests ----------------------------------------------------------------------------
struct Sum {
    int64_t cnt[kCounters],linked[kAxes],planned[kAxes],target[kAxes],pulses[kAxes];
    uint64_t rendered,rests,brackets,blocks,r_sum,svc_sum;
    uint32_t dropped,underruns,stops,halts,dwells,bracket_bad,dwell_bad,addr_n,addr_one,addr_bad,first_bad,missed,entries;
    uint32_t dma,lcd,r_max,r_min,r_n,r_over,svc_max,svc_n,fill_max,wake_max;int r_core;
    uint32_t wake_n,ewake_n,ewake_max,flash_ops;int32_t lead_min;
    int fault,bad_axis;int64_t bad_count,bad_lo,bad_hi;
    bool live,feed,quiet,dead,landed;
};
Sum sum() {
    Sum s;
    portENTER_CRITICAL(&lock);
    if(e.open)counters_poll();
    const auto& c=core.chain;
    for(int k=0;k<kCounters;++k)s.cnt[k]=e.cnt[k].total;
    for(int a=0;a<kAxes;++a){s.linked[a]=c.linked[a];s.planned[a]=c.planned[a];s.target[a]=core.target[a];s.pulses[a]=int64_t(core.made[a]);}
    s.rendered=core.rendered;s.rests=core.rests;s.brackets=core.brackets;s.blocks=c.blocks;s.r_sum=e.r_sum;
    s.dropped=core.dropped;s.underruns=core.underruns;s.stops=core.stops;s.halts=core.halts;s.dwells=core.dwells;
    s.bracket_bad=core.bracket_bad;s.dwell_bad=core.dwell_bad;s.addr_n=core.addr_n;s.addr_one=core.addr_one;s.addr_bad=core.addr_bad;
    s.first_bad=core.first_bad;s.missed=c.missed;s.entries=c.entries;
    s.dma=e.dma;s.lcd=e.lcd;s.r_max=e.r_max;s.r_min=e.r_min;s.r_n=e.r_n;s.r_over=e.r_over;s.svc_max=e.svc_max;s.svc_n=e.svc_n;s.svc_sum=e.svc_sum;
    s.fill_max=e.fill_max;s.wake_max=e.wake_max;s.r_core=e.r_core;
    s.wake_n=e.wake_n;s.ewake_n=e.ewake_n;s.ewake_max=e.ewake_max;s.flash_ops=e.flash_ops;s.lead_min=e.lead_min;
    s.fault=core.fault;s.bad_axis=core.bad_axis;s.bad_count=core.bad_count;s.bad_lo=core.bad_lo;s.bad_hi=core.bad_hi;
    s.live=c.live;s.feed=core.feed;s.quiet=!c.live && c.restore<0 && c.quiet(now_us());s.dead=e.dead;s.landed=core.landed();
    portEXIT_CRITICAL(&lock);
    return s;
}
// Every counted axis reads its L.
bool exact(const Sum& s){for(int k=0;k<kCounters;++k)if(s.cnt[k]!=s.linked[kCountSet[e.set][k]])return false;return true;}
bool wait_quiet(int ms) {
    for(int i=0;i<ms;++i){if(sum().quiet)return true;vTaskDelay(1);}
    return sum().quiet;
}
// The field supply, from the task: read lately and off. False: the stop was made.
bool dry_watch() {
    if(e.dead)return false;
    const Dry d=dry_read();
    const int64_t now=now_us();
    if(d.fresh && !d.field){e.field_seen=now;return true;}
    if(!d.field && now-e.field_seen<=kFieldAgeUs)return true;
    portENTER_CRITICAL(&lock);
    if(e.open && !e.dead){dry_fault_locked();publish(now_us());}
    portEXIT_CRITICAL(&lock);
    return false;
}
// A test starts from quiet with no fault standing and its own statistics.
bool test_begin(uint32_t seed,int mode) {
    if(!wait_quiet(200))return false;
    portENTER_CRITICAL(&lock);
    core.clear();
    e.pat=Pattern(seed,mode);
    stats_clear();
    const bool on=core.resume(now_us());
    portEXIT_CRITICAL(&lock);
    return on;
}
inline uint32_t us_of(uint32_t cyc){const uint32_t t=esp_rom_get_cpu_ticks_per_us();return t?cyc/t:0;}
// The second line of a result, sent before it: the renderer and the service of the test as
// they stand when all is quiet (the result line has no room left). pulses in the result
// line: of the blocks linked or staged and not thrown away (Core::made).
//   where, rcore   OPEN's place of the renderer, and the core the last block was rendered on
//   r_*            the renders: number, shortest, mean, longest (us), and how many took
//                  kRenderLimitUs or more
//   r_wake         where 2, 3: the longest from the service's wake to the render task running, us
//   wake           (build 20) the wakes of the render task: by the service, by the end-of-frame
//                  interrupt, and the longest from that interrupt to the task running, us
//   lead_min       the least the tail was ahead when the renderer came to look, blocks
//   prio, hook     the priority of the render task; the end-of-frame interrupt is installed
//   flash_ops      flash operations of any caller during the test (each holds both cores)
//   rstack         where 2, 3: the least stack the render task ever had left, bytes
//   svc_*          the service calls: number, mean, longest (us)
//   udf, dscr      the DMA ran empty; the DMA met a descriptor it could not use
void more(const char* what,const Sum& s,const char* extra="") {
    const unsigned rstack=e.render?unsigned(uxTaskGetStackHighWaterMark(e.render)):0u;
    say("ENG:MORE test=%s set=%d where=%d rcore=%d r_n=%lu r_min=%lu r_avg=%lu r_max=%lu r_over=%lu limit_us=%lu r_wake=%lu rstack=%u svc_n=%lu svc_avg=%lu svc_max=%lu entries=%lu missed=%lu dropped=%lu underruns=%lu udf=%d dscr=%d dma=0x%lx lcd=0x%lx"
        " wake=%lu,%lu,%lu lead_min=%ld prio=%u hook=%d flash_ops=%lu eof=%lu,%lu,%lu svc_gap=%lu%s",
        what,e.set,e.where,s.r_core,(unsigned long)s.r_n,(unsigned long)(s.r_n?us_of(s.r_min):0),(unsigned long)(s.r_n?us_of(uint32_t(s.r_sum/s.r_n)):0),(unsigned long)us_of(s.r_max),
        (unsigned long)s.r_over,(unsigned long)r14probe::kRenderLimitUs,(unsigned long)s.wake_max,rstack,(unsigned long)s.svc_n,(unsigned long)(s.svc_n?us_of(uint32_t(s.svc_sum/s.svc_n)):0),
        (unsigned long)us_of(s.svc_max),(unsigned long)s.entries,(unsigned long)s.missed,(unsigned long)s.dropped,(unsigned long)s.underruns,
        (s.dma&kUdf)?1:0,(s.dma&kDscr)?1:0,(unsigned long)s.dma,(unsigned long)s.lcd,
        (unsigned long)s.wake_n,(unsigned long)s.ewake_n,(unsigned long)s.ewake_max,(long)(s.lead_min==INT32_MAX?-1:s.lead_min),
        e.render?unsigned(uxTaskPriorityGet(e.render)):0u,e.hooked?1:0,(unsigned long)s.flash_ops,(unsigned long)eof_n,(unsigned long)eof_busy,(unsigned long)eof_first,(unsigned long)svc_gap,extra);
}
// COM:PRB ENG TASKS?: the tasks of the board as the scheduler has them now, name:core:
// priority:least stack left (core -1: not pinned), and the interrupt lines enabled on each
// core with, for core 1, the interrupt sources routed to every line (the numbers of
// soc/interrupts.h; a line without a source is one of the CPU itself: its tick or a
// software interrupt). The priority plan of core 1 is read from this.
void mask_of_core(void* arg){*static_cast<uint32_t*>(arg)=esp_cpu_intr_get_enabled_mask();}
void print_tasks() {
    static TaskStatus_t st[48];        // one console task calls this
    const UBaseType_t n=uxTaskGetSystemState(st,48,nullptr);
    char line[440];int at=0;
    for(UBaseType_t i=0;i<n;++i) {
        const BaseType_t c=xTaskGetCoreID(st[i].xHandle);
        at+=snprintf(line+at,sizeof(line)-size_t(at),"%s%s:%d:%u:%u",at?",":"",st[i].pcTaskName,c==tskNO_AFFINITY?-1:int(c),unsigned(st[i].uxCurrentPriority),unsigned(st[i].usStackHighWaterMark));
        if(at>360 || i+1==n){say("ENG:TASKS n=%u v=%s",unsigned(n),line);at=0;line[0]=0;}
    }
    uint32_t mask[2]={0,0};
    const int here=int(xPortGetCoreID());
    mask[here]=esp_cpu_intr_get_enabled_mask();
    esp_ipc_call_blocking(uint32_t(1-here),mask_of_core,&mask[1-here]);
    at=0;line[0]=0;
    for(uint32_t l=0;l<32u;++l) {
        if(!((mask[1]>>l)&1u) || at>int(sizeof(line))-48)continue;
        at+=snprintf(line+at,sizeof(line)-size_t(at),"%s%lu:",at?",":"",(unsigned long)l);
        bool any=false;
        for(uint32_t i=0;i<uint32_t(ETS_MAX_INTR_SOURCE) && at<int(sizeof(line))-8;++i) {
            if((REG_READ(INTERRUPT_CORE1_MAC_INTR_MAP_REG+4u*i)&31u)!=l)continue;
            at+=snprintf(line+at,sizeof(line)-size_t(at),"%s%lu",any?"+":"",(unsigned long)i);any=true;
        }
    }
    say("ENG:LINES ints0=0x%lx ints1=0x%lx core1=%s",(unsigned long)mask[0],(unsigned long)mask[1],line);
}

// -- Stops from another context (build 20) --------------------------------------------
// The stops of STOPS were made by the test task, which runs below the render task: with
// the renderer on core 1 it never met a block between its render and its link. Here the
// stop is one short critical section (shot_stop) entered from
//   from 1   a one-shot esp_timer dispatched from its interrupt on core 0: it cuts into the
//            service wherever that is outside the lock, and falls at any phase of a render
//            on core 1;
//   from 2   a task of core 1 above the render task, woken by an esp_timer of core 0 (the test
//            task runs on core 1 below the renderer, so a wake of its own would never come
//            while a block is rendered): it takes the core from the renderer in the middle
//            of a block, holds it for a random 0..500 us and makes the stop.
// Behind the stop the same task (below the renderer again) reads the three counters until
// all is quiet: last is when it last saw one move, so last-t is the time of the last pulse
// after the request, at most (the read loop turns in a few us; from 1 it starts when the
// task is woken, and a pulse before that is seen at the first read).
struct Shot {
    std::atomic<int> state{0};        // 1: the task makes the stop; 2: made; 3: watched to the end
    std::atomic<bool> quit{false},gone{false};
    TaskHandle_t task=nullptr,timers=nullptr;esp_timer_handle_t timer=nullptr;
    uint32_t delay=0,due=0;bool hard=false;
    // written by the stop
    bool in_render=false,live=false;uint32_t dropped=0,doubt[kAxes];int64_t at[kCounters],t=0;int v0[kCounters],cleared=0,from=-1;
    // written by the watch
    int64_t last=0;bool quiet=false;
};
Shot shot;
void shot_stop() {
    Shot& x=shot;
    portENTER_CRITICAL_SAFE(&lock);
    x.in_render=e.rendering;x.live=core.chain.live;x.dropped=core.dropped;
    counters_poll();
    for(int k=0;k<kCounters;++k){x.at[k]=e.cnt[k].total;x.v0[k]=e.cnt[k].last;}
    x.cleared=0;
    if(x.hard)x.cleared=hard_stop_locked(0,&x.t);
    else {x.t=now_us();core.halt();}
    for(int a=0;a<kAxes;++a)x.doubt[a]=core.doubt[a];
    portEXIT_CRITICAL_SAFE(&lock);
    x.from=int(xPortGetCoreID());
}
// A callback dispatched from the esp_timer interrupt can take the alarm of the timer task
// with it: when the interrupt was raised for a task timer and a timer of the interrupt list
// has come due before the handler looks, the handler runs that one, clears both alarms and
// does not wake the timer task (esp_timer.c, timer_alarm_handler). The service of the
// stream is a task timer, and it would never be called again. The test's interrupt wakes
// the timer task itself, which then looks at its list; due counts the times the service
// timer was due when the callback began (the case above).
void shot_isr(void*) {
    if(svc_last && now_us()-svc_last>=250)shot.due=shot.due+1;      // the service (every 250 us) is due
    shot_stop();
    shot.state.store(2);
    BaseType_t woken=pdFALSE;
    vTaskNotifyGiveFromISR(shot.task,&woken);
    if(shot.timers)vTaskNotifyGiveFromISR(shot.timers,&woken);
    if(woken)esp_timer_isr_dispatch_need_yield();
}
void shot_kick(void*){if(shot.task)xTaskNotifyGive(shot.task);}
void shot_loop(void*) {
    Shot& x=shot;
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(x.quit.load())break;
        if(x.state.load()==1){esp_rom_delay_us(x.delay);shot_stop();}
        vTaskPrioritySet(nullptr,kWatchPrio);      // the renderer ends its block and comes to its commit
        const int64_t t=x.t;int64_t last=t;int v[kCounters];bool quiet=false;
        for(int k=0;k<kCounters;++k)v[k]=x.v0[k];
        for(int64_t u=now_us();u-t<30000;u=now_us()) {
            for(int k=0;k<kCounters;++k){const int r=raw(e.cnt[k].hw);if(r!=v[k]){v[k]=r;last=u;}}
            portENTER_CRITICAL(&lock);
            const bool q=!core.chain.live && core.chain.restore<0 && core.chain.quiet(u);
            portEXIT_CRITICAL(&lock);
            if(q){quiet=true;break;}
        }
        x.last=last;x.quiet=quiet;
        vTaskPrioritySet(nullptr,kAbovePrio);
        x.state.store(3);
    }
    x.gone.store(true);
    vTaskDelete(nullptr);
}

void test_open(const Command& c) {
    int detail=0;
    const int step=engine_open(int(c.a[0]),int(c.a[1]),detail);
    if(step==1) {
        const Dry d=dry_read();
        finish("ENG:OPEN ok=0 step=1 dry=0 snap=%d iox=%d adc=%d fresh=%d field_good=%d estop=%d inhibit=%d arm=%d",
            d.snap?1:0,d.iox?1:0,d.adc?1:0,d.fresh?1:0,d.field?1:0,d.estop?1:0,d.inhibit?1:0,d.arm?1:0);
        return;
    }
    finish("ENG:OPEN ok=%d step=%d detail=%d set=%d axes=%d,%d,%d hw=%d,%d,%d where=%d dir_latch=0x%02lx dir_pins=0x%02lx sel=%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
        step?0:1,step,detail,e.set,kCountSet[e.set][0],kCountSet[e.set][1],kCountSet[e.set][2],e.cnt[0].hw,e.cnt[1].hw,e.cnt[2].hw,e.where,
        (unsigned long)e.dir_latch,(unsigned long)e.dir_pins,
        (unsigned long)(e.sel[0]&0x1ffu),(unsigned long)(e.sel[1]&0x1ffu),(unsigned long)(e.sel[2]&0x1ffu),(unsigned long)(e.sel[3]&0x1ffu),
        (unsigned long)(e.sel[4]&0x1ffu),(unsigned long)(e.sel[5]&0x1ffu),(unsigned long)(e.sel[6]&0x1ffu),(unsigned long)(e.sel[7]&0x1ffu),
        (unsigned long)(e.sel[8]&0x1ffu),(unsigned long)(e.sel[9]&0x1ffu),(unsigned long)(e.sel[10]&0x1ffu),(unsigned long)(e.sel[11]&0x1ffu));
}
void test_close() {
    portENTER_CRITICAL(&lock);
    if(e.open && !e.dead)core.halt();
    portEXIT_CRITICAL(&lock);
    const bool quiet=!e.open || e.dead || wait_quiet(200);
    const Sum s=sum();
    const bool was=e.open,same=!was || exact(s);
    char a[80],b[160];
    list(a,sizeof(a),s.cnt,kCounters);list(b,sizeof(b),s.linked,kAxes);
    engine_close();
    finish("ENG:CLOSE ok=%d was_open=%d quiet=%d cnt=%s L=%s fault=%d dead=%d",quiet && same?1:0,was?1:0,quiet?1:0,a,b,s.fault,s.dead?1:0);
}
// Six axes fed by Pattern for so many seconds; then the plan lands, the chain plays out and
// the counters must read L.
void test_run(const Command& c) {
    const Sum s0=sum();
    // The load beside the stream (build 20). The settings write is made by this task (core 1,
    // low priority) through the same calls every writer of the firmware uses. The store of
    // the test is opened before the test begins and past the gate: the first open of a name
    // writes it (and is refused with a stream live like any write), and that write is the
    // test's own setup, not the load. flash_ops counts from test_begin.
    const uint32_t load=c.a[3];
    nvs_handle_t store=0;
    if(load&kLoadNvs)gate.bypass.store(true);
    const bool nvs=(load&kLoadNvs) && nvs_open("r14eng",NVS_READWRITE,&store)==ESP_OK;
    gate.bypass.store(false);
    if(!test_begin(c.a[1],int(c.a[2]))){if(nvs)nvs_close(store);finish("ENG:RUN ok=0 refused=1 fault=%d dead=%d",sum().fault,e.dead?1:0);return;}
    of=c.a[0];
    uint32_t asked=0,written=0,refused=0,nvs_max=0,nvs_long=0,lines=0;
    if(load&kLoadBypass)gate.bypass.store(true);
    const int64_t t0=now_us(),end=t0+int64_t(c.a[0])*1000000;
    int64_t nvs_next=t0+100000;
    bool aborted=false;
    while(now_us()<end) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if(nvs && now_us()>=nvs_next) {
            nvs_next+=100000;
            const int64_t a=now_us();
            if(nvs_set_u32(store,"n",++asked)==ESP_OK && nvs_commit(store)==ESP_OK)++written;else ++refused;
            const uint32_t took=uint32_t(now_us()-a);
            if(took>nvs_max)nvs_max=took;
            if(took>=10000u)++nvs_long;
        }
        if(load&kLoadConsole)say("ENG:LOAD line %lu of the console load beside the stream, about eighty characters",(unsigned long)++lines);
        done=uint32_t((now_us()-t0)/1000000);
        if(stop.load()) {
            portENTER_CRITICAL(&lock);hard_stop_locked(0);portEXIT_CRITICAL(&lock);
            aborted=true;break;
        }
        if(!dry_watch())break;
        if(core.fault)break;
    }
    const int64_t ran=now_us()-t0;
    gate.bypass.store(false);
    if(nvs)nvs_close(store);
    portENTER_CRITICAL(&lock);e.pat.land();portEXIT_CRITICAL(&lock);
    bool landed=false;
    for(int i=0;i<2000 && !landed && !core.fault && !aborted;++i){landed=sum().landed;if(!landed)vTaskDelay(1);}
    portENTER_CRITICAL(&lock);if(!e.dead)core.halt();portEXIT_CRITICAL(&lock);
    const bool quiet=wait_quiet(200);
    const Sum s=sum();
    const bool same=exact(s);
    const uint32_t dwells=s.dwells-s0.dwells,under=s.underruns-s0.underruns,bb=s.bracket_bad-s0.bracket_bad,db=s.dwell_bad-s0.dwell_bad,ab=s.addr_bad-s0.addr_bad;
    const bool udf=(s.dma&kUdf)!=0,dscr=(s.dma&kDscr)!=0;
    // Build 20: no block took kRenderLimitUs or more (design S1.8, the bound unchanged), and
    // the settings writes went as the gate says (run_load_ok).
    const bool load_ok=run_load_ok(load,nvs,asked,written,refused);
    const bool ok=!aborted && !s.fault && !s.dead && quiet && landed && same && dwells>0 && !under && !bb && !db && !ab && !udf && !dscr && !s.r_over && load_ok;
    char extra[120];
    snprintf(extra,sizeof(extra)," load=%lu nvs=%lu,%lu,%lu,%lu,%lu lines=%lu load_ok=%d",(unsigned long)load,(unsigned long)asked,(unsigned long)written,(unsigned long)refused,
        (unsigned long)nvs_max,(unsigned long)nvs_long,(unsigned long)lines,load_ok?1:0);
    more("RUN",s,extra);               // read behind the drain: every block of the run is in it
    char p[160],l[160],n[80];
    list(p,sizeof(p),s.pulses,kAxes);list(l,sizeof(l),s.linked,kAxes);list(n,sizeof(n),s.cnt,kCounters);
    finish("ENG:RUN ok=%d set=%d core=%d mode=%lu ms=%lld blocks=%llu pulses=%s L=%s cnt=%s exact=%d dwells=%lu rests=%llu brackets=%llu bracket_bad=%lu dwell_bad=%lu addr=%lu addr_bad=%lu underruns=%lu missed=%lu dropped=%lu"
        " fault=%d bad=%d,%lld,%lld,%lld r_max=%lu r_avg=%lu svc_max=%lu dma=0x%lx udf=%d dscr=%d lcd=0x%lx landed=%d quiet=%d stopped=%d dead=%d r_over=%lu",
        ok?1:0,e.set,e.where,(unsigned long)c.a[2],(long long)(ran/1000),(unsigned long long)(s.rendered-s0.rendered),p,l,n,same?1:0,
        (unsigned long)dwells,(unsigned long long)(s.rests-s0.rests),(unsigned long long)(s.brackets-s0.brackets),(unsigned long)bb,(unsigned long)db,
        (unsigned long)(s.addr_n-s0.addr_n),(unsigned long)ab,(unsigned long)under,(unsigned long)(s.missed-s0.missed),(unsigned long)(s.dropped-s0.dropped),
        s.fault,s.bad_axis,(long long)s.bad_count,(long long)s.bad_lo,(long long)s.bad_hi,
        (unsigned long)us_of(s.r_max),(unsigned long)(s.r_n?us_of(uint32_t(s.r_sum/s.r_n)):0),(unsigned long)us_of(s.svc_max),
        (unsigned long)s.dma,udf?1:0,dscr?1:0,(unsigned long)s.lcd,landed?1:0,quiet?1:0,aborted?1:0,s.dead?1:0,(unsigned long)s.r_over);
}
// Stops at random phase from this task (core 1) while the service feeds six axes at the
// cap. Hard: the counters are read at the stop; when all is quiet they must read the revised
// L and must not have moved by more than the doubt. Ordered: when all is quiet they must
// read L and L must be the plan. A stop that lands between a render and its link must have
// thrown exactly that block away (between, drop_bad).
// Build 20: [from] 1 or 2 makes the stop from another context (Shot); the test then passes
// only if at least one stop fell between a render and its link (stops_from_ok). after_pulses_max
// is in pulses (the most a counter moved after a hard stop, to be at most the doubt); the
// time of the last pulse after the request is in ENG:SHOT, measured with from 1 and 2 only.
void test_stops(const Command& c) {
    Rng rng(c.a[1]^0x5709u);
    const uint32_t from=c.a[3];
    if(!test_begin(c.a[1],0)){finish("ENG:STOPS ok=0 refused=1 fault=%d dead=%d",sum().fault,e.dead?1:0);return;}
    portENTER_CRITICAL(&lock);core.halt();portEXIT_CRITICAL(&lock);
    uint32_t n=0,hard=0,ordered=0,between=0,bad=0,over=0,drop_bad=0,plan_bad=0,not_quiet=0,refused=0,after_max=0,doubt_max=0,cleared_max=0,live_n=0;
    uint32_t no_shot=0,last_hard=0,last_ordered=0,watch_bad=0;int from_core=-1;
    int shot_step=0,shot_err=0;       // where the other context failed: 1 no task, 2 no timer, 3 not started, 4 never came
    if(from) {
        shot.quit.store(false);shot.gone.store(false);shot.state.store(0);shot.timer=nullptr;shot.due=0;
        shot.timers=xTaskGetHandle("esp_timer");
        if(xTaskCreatePinnedToCore(shot_loop,"r14engstop",2560,nullptr,kAbovePrio,&shot.task,1)!=pdPASS){shot.task=nullptr;++no_shot;shot_step=1;}
        if(!no_shot) {
            esp_timer_create_args_t args={};args.name="r14engstop";
            if(from==kFromIsr){args.callback=shot_isr;args.dispatch_method=ESP_TIMER_ISR;}
            else {args.callback=shot_kick;args.dispatch_method=ESP_TIMER_TASK;}
            shot_err=int(esp_timer_create(&args,&shot.timer));
            if(shot_err!=ESP_OK){shot.timer=nullptr;++no_shot;shot_step=2;}
        }
    }
    of=c.a[0];
    for(uint32_t rep=0;rep<c.a[0] && !stop.load() && !no_shot;++rep) {
        if(!wait_quiet(200)){++not_quiet;break;}
        portENTER_CRITICAL(&lock);const bool on=core.resume(now_us());portEXIT_CRITICAL(&lock);
        if(!on){++refused;break;}
        vTaskDelay(1+rng.next()%40u);
        const bool is_hard=c.a[2]==0 || (c.a[2]==2 && (rng.next()&1u));
        esp_rom_delay_us(rng.next()%1000u);       // any phase of the block and of the service
        int64_t at[kCounters];uint32_t doubt[kAxes];
        bool in_render=false,live=false;uint32_t dropped=0;int cleared=0;
        if(from) {
            shot.hard=is_hard;shot.delay=rng.next()%500u;
            shot.state.store(from==kFromCore1?1:0);
            shot_err=int(esp_timer_start_once(shot.timer,60+rng.next()%500u));
            if(shot_err!=ESP_OK){++no_shot;shot_step=3;break;}
            int ticks=0;
            while(shot.state.load()!=3 && ticks<500){vTaskDelay(1);++ticks;}
            if(shot.state.load()!=3){++no_shot;shot_step=4;break;}      // the stop never came: nothing more is asked of it
            in_render=shot.in_render;live=shot.live;dropped=shot.dropped;cleared=shot.cleared;from_core=shot.from;
            for(int k=0;k<kCounters;++k)at[k]=shot.at[k];
            for(int a=0;a<kAxes;++a)doubt[a]=shot.doubt[a];
            const uint32_t us=uint32_t(shot.last-shot.t);
            if(is_hard){if(us>last_hard)last_hard=us;}
            else if(us>last_ordered)last_ordered=us;
            if(!shot.quiet)++watch_bad;
        } else {
            portENTER_CRITICAL(&lock);
            in_render=e.rendering;live=core.chain.live;
            dropped=core.dropped;
            counters_poll();
            for(int k=0;k<kCounters;++k)at[k]=e.cnt[k].total;
            if(is_hard)cleared=hard_stop_locked(0);else core.halt();
            for(int a=0;a<kAxes;++a)doubt[a]=core.doubt[a];
            portEXIT_CRITICAL(&lock);
        }
        vTaskDelay(2);                            // the service passes its commit
        if(!wait_quiet(200))++not_quiet;
        const Sum s=sum();
        ++n;if(is_hard)++hard;else ++ordered;
        if(in_render)++between;
        if(live)++live_n;
        if(s.dropped-dropped!=(in_render?1u:0u))++drop_bad;
        bool wrong=false;
        for(int k=0;k<kCounters;++k) {
            const int axis=kCountSet[e.set][k];
            if(s.cnt[k]!=s.linked[axis])wrong=true;
            if(is_hard) {
                const uint32_t after=uint32_t(llabs((long long)(s.cnt[k]-at[k])));
                if(after>doubt[axis])++over;
                if(after>after_max)after_max=after;
                if(doubt[axis]>doubt_max)doubt_max=doubt[axis];
            }
        }
        for(int a=0;a<kAxes;++a)if(s.planned[a]!=s.linked[a] || s.target[a]!=s.linked[a])wrong=true,++plan_bad;
        if(wrong)++bad;
        if(is_hard && uint32_t(cleared)>cleared_max)cleared_max=uint32_t(cleared);
        done=rep+1;
        if(s.fault || s.dead || !dry_watch())break;
    }
    portENTER_CRITICAL(&lock);if(!e.dead)core.halt();portEXIT_CRITICAL(&lock);
    wait_quiet(200);
    if(shot.timer){esp_timer_stop(shot.timer);esp_timer_delete(shot.timer);shot.timer=nullptr;}
    unsigned shot_stack=0;
    if(shot.task) {
        shot_stack=unsigned(uxTaskGetStackHighWaterMark(shot.task));
        shot.quit.store(true);xTaskNotifyGive(shot.task);
        while(!shot.gone.load())vTaskDelay(1);
        shot.task=nullptr;
    }
    const Sum s=sum();
    const bool ok=n==c.a[0] && !bad && !over && !drop_bad && !not_quiet && !refused && !s.fault && !s.dead && !s.first_bad && exact(s) && !(s.dma&kUdf) && !(s.dma&kDscr) &&
        us_of(s.fill_max)<=uint32_t(r14stream::kStopFillUs) && stops_from_ok(from,no_shot,between) && !watch_bad;
    more("STOPS",s);
    say("ENG:SHOT test=STOPS from=%lu from_core=%d no_shot=%lu between=%lu last_us_hard_max=%lu last_us_ordered_max=%lu watch_bad=%lu measured=%d step=%d err=0x%x heap=%lu,%lu stack=%u due=%lu",
        (unsigned long)from,from_core,(unsigned long)no_shot,(unsigned long)between,(unsigned long)last_hard,(unsigned long)last_ordered,(unsigned long)watch_bad,from?1:0,shot_step,unsigned(shot_err),
        (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),(unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),shot_stack,(unsigned long)(from?shot.due:0u));
    char l[160],k[80];
    list(l,sizeof(l),s.linked,kAxes);list(k,sizeof(k),s.cnt,kCounters);
    finish("ENG:STOPS ok=%d set=%d core=%d n=%lu hard=%lu ordered=%lu live=%lu between=%lu drop_bad=%lu bad=%lu plan_bad=%lu over=%lu after_pulses_max=%lu doubt_max=%lu cleared_max=%lu fill_us_max=%lu first_bad=%lu"
        " not_quiet=%lu refused=%lu L=%s cnt=%s fault=%d bad_at=%d,%lld,%lld,%lld underruns=%lu dropped=%lu dma=0x%lx stopped=%d dead=%d from=%lu",
        ok?1:0,e.set,e.where,(unsigned long)n,(unsigned long)hard,(unsigned long)ordered,(unsigned long)live_n,(unsigned long)between,(unsigned long)drop_bad,(unsigned long)bad,
        (unsigned long)plan_bad,(unsigned long)over,(unsigned long)after_max,(unsigned long)doubt_max,(unsigned long)cleared_max,(unsigned long)us_of(s.fill_max),(unsigned long)s.first_bad,
        (unsigned long)not_quiet,(unsigned long)refused,l,k,s.fault,s.bad_axis,(long long)s.bad_count,(long long)s.bad_lo,(long long)s.bad_hi,
        (unsigned long)s.underruns,(unsigned long)s.dropped,(unsigned long)s.dma,stop.load()?1:0,s.dead?1:0,(unsigned long)from);
}
// The renderer is held for 0.5..20 ms after a render, n times (from 0.5 ms: a hold shorter
// than the lead of the chain, 2 to 3.5 ms, is the absorbed case). The chain either absorbs it
// (the stall was shorter than its lead) or runs out: an underrun is a fault, the staged
// blocks are thrown away, the counters must read L when all is quiet, and feeding is
// refused until the fault is cleared. Build 20: the test passes only if both cases came up
// (underruns>0 and absorbed>0).
void test_stall(const Command& c) {
    Rng rng(c.a[1]^0x57a1u);
    if(!test_begin(c.a[1],0)){finish("ENG:STALL ok=0 refused=1 fault=%d dead=%d",sum().fault,e.dead?1:0);return;}
    portENTER_CRITICAL(&lock);core.halt();portEXIT_CRITICAL(&lock);
    uint32_t n=0,under=0,absorbed=0,bad=0,resume_bad=0,not_quiet=0,refused=0,other=0,not_taken=0,us_min_under=UINT32_MAX,us_max_absorbed=0;
    of=c.a[0];
    for(uint32_t rep=0;rep<c.a[0] && !stop.load();++rep) {
        if(!wait_quiet(200)){++not_quiet;break;}
        portENTER_CRITICAL(&lock);core.clear();const bool on=core.resume(now_us());portEXIT_CRITICAL(&lock);
        if(!on){++refused;break;}
        vTaskDelay(20+rng.next()%30u);
        const uint32_t us=500u+rng.next()%19501u;
        e.stall_us=us;
        int waited=0;
        while(e.stall_us && waited<100){vTaskDelay(1);++waited;}
        if(e.stall_us){e.stall_us=0;++not_taken;}
        vTaskDelay(12);                           // what was linked has played
        portENTER_CRITICAL(&lock);
        const int fault=core.fault;
        if(!fault)core.halt();
        portEXIT_CRITICAL(&lock);
        if(!wait_quiet(200))++not_quiet;
        const Sum s=sum();
        ++n;
        if(!exact(s))++bad;
        for(int a=0;a<kAxes;++a)if(s.planned[a]!=s.linked[a]){++bad;break;}
        if(fault==F_UNDERRUN) {
            ++under;if(us<us_min_under)us_min_under=us;
            portENTER_CRITICAL(&lock);
            if(core.resume(now_us())){core.halt();++resume_bad;}       // refused while the fault stands
            portEXIT_CRITICAL(&lock);
        } else if(fault){++other;break;}
        else {++absorbed;if(us>us_max_absorbed)us_max_absorbed=us;}
        done=rep+1;
        if(s.dead || !dry_watch())break;
    }
    portENTER_CRITICAL(&lock);
    const int last=core.fault;
    if(last==F_UNDERRUN)core.clear();
    if(!e.dead)core.halt();
    portEXIT_CRITICAL(&lock);
    wait_quiet(200);
    const Sum s=sum();
    const bool ok=n==c.a[0] && !bad && !resume_bad && !not_quiet && !refused && !other && !not_taken && !s.fault && !s.dead && exact(s) && under>0 && absorbed>0;
    more("STALL",s);
    char l[160],k[80];
    list(l,sizeof(l),s.linked,kAxes);list(k,sizeof(k),s.cnt,kCounters);
    finish("ENG:STALL ok=%d set=%d core=%d n=%lu underruns=%lu absorbed=%lu bad=%lu resume_bad=%lu not_quiet=%lu refused=%lu other=%lu not_taken=%lu us_min_underrun=%lu us_max_absorbed=%lu"
        " L=%s cnt=%s fault=%d bad_at=%d,%lld,%lld,%lld missed=%lu dropped=%lu dma=0x%lx lcd=0x%lx stopped=%d dead=%d",
        ok?1:0,e.set,e.where,(unsigned long)n,(unsigned long)under,(unsigned long)absorbed,(unsigned long)bad,(unsigned long)resume_bad,(unsigned long)not_quiet,(unsigned long)refused,
        (unsigned long)other,(unsigned long)not_taken,(unsigned long)(under?us_min_under:0),(unsigned long)us_max_absorbed,l,k,
        last && last!=F_UNDERRUN?last:s.fault,s.bad_axis,(long long)s.bad_count,(long long)s.bad_lo,(long long)s.bad_hi,
        (unsigned long)s.missed,(unsigned long)s.dropped,(unsigned long)s.dma,(unsigned long)s.lcd,stop.load()?1:0,s.dead?1:0);
}
const char* kind_text(uint32_t k){return k==K_PANIC?"panic":k==K_HANG?"hang":k==K_WDT?"wdt":k==K_RESET?"reset":k==K_OTHER?"other":"none";}
// The board goes down with six axes fed at the cap, at a random phase. Even seed: panic and
// hang are made by the service itself at the end of a call; odd seed: by this task (core 1)
// at any phase of the service. Watchdog: this task stops feeding the task watchdog.
void test_down(const Command& c) {
    const uint32_t kind=c.verb==E_PANIC?K_PANIC:c.verb==E_HANG?K_HANG:c.verb==E_WDT?K_WDT:K_RESET;
    Rng rng(c.a[0]^0xd0e5u);
    if(!test_begin(c.a[0],0)){finish("ENG:DOWN ok=0 refused=1 fault=%d dead=%d",sum().fault,e.dead?1:0);return;}
    const bool in_service=!(c.a[0]&1u) && (kind==K_PANIC || kind==K_HANG);
    vTaskDelay(100+rng.next()%100u);
    say("ENG:DOWN kind=%s by=%s the board restarts now; COM:PRB ENG LAST? after it",kind_text(kind),in_service?"service":"task");
    vTaskDelay(100+rng.next()%20u);               // the line leaves the board
    armed_kind=kind;
    esp_rom_delay_us(rng.next()%1000u);
    if(kind==K_RESET)esp_restart();
    if(kind==K_WDT){esp_task_wdt_add(nullptr);for(;;){}}       // interrupts on: the task watchdog ends it
    if(in_service){e.down_req=int(kind);vTaskDelay(portMAX_DELAY);}
    if(kind==K_PANIC)abort();
    portDISABLE_INTERRUPTS();
    for(;;){}                                     // the interrupt watchdog ends it
}
void print_last() {
    if(down.magic!=kDownMagic || !down.stage){say("ENG:LAST kind=none");return;}
    const DownVerdict v=judge(down);
    int64_t l[kCounters],lo[kCounters],hi[kCounters],cn[kCounters],du[kAxes],p1[4],p2[4],b1[4],b2[4];
    const int set=down.set>=1 && down.set<=2?int(down.set):1;
    for(int k=0;k<kCounters;++k){const int a=kCountSet[set][k];l[k]=down.linked[a];lo[k]=down.lo[a];hi[k]=down.hi[a];cn[k]=v.count[k];}
    for(int a=0;a<kAxes;++a)du[a]=down.doubt[a];
    for(int i=0;i<4;++i){p1[i]=down.p1[i];p2[i]=down.p2[i];b1[i]=down.b1[i];b2[i]=down.b2[i];}
    char sl[60],slo[60],shi[60],sc[60],sd[100],s1[60],s2[60],s3[60],s4[60];
    // Two lines, so that no field is cut at the length of a line: the figures first, then
    // the verdict (the tool waits for the line that starts with ENG:LAST).
    say("ENG:DOWNREC kind=%s set=%lu doubt=%s cnt=%s L=%s lo=%s hi=%s hw=%lu,%lu,%lu p1=%s p2=%s b1=%s b2=%s clk=%lu boot_lcd_start=%lu boot_sel=0x%lx sel_after=0x%lx rel=%lu",
        kind_text(down.kind),(unsigned long)down.set,
        list(sd,sizeof(sd),du,kAxes),list(sc,sizeof(sc),cn,kCounters),list(sl,sizeof(sl),l,kCounters),list(slo,sizeof(slo),lo,kCounters),list(shi,sizeof(shi),hi,kCounters),
        (unsigned long)down.hw[0],(unsigned long)down.hw[1],(unsigned long)down.hw[2],
        list(s1,sizeof(s1),p1,4),list(s2,sizeof(s2),p2,4),list(s3,sizeof(s3),b1,4),list(s4,sizeof(s4),b2,4),(unsigned long)down.boot_clk,(unsigned long)((down.boot_lcd>>27)&1u),
        (unsigned long)down.boot_sel,(unsigned long)down.sel_after,(unsigned long)down.released);
    say("ENG:LAST kind=%s ok=%d judged=%d fresh=%d reason=%d hooked=%lu set=%lu live=%lu feed=%lu blocks=%lu inhibit_first=%d inhibit=%lu boot_inhibit=%lu pads=%d step_sel=0x%lx still=%d inside=%d released=%d"
        " doubt_reported=%d whole=%d torn=%lu",
        kind_text(down.kind),v.ok?1:0,v.judged?1:0,down.stage==2?1:0,int(esp_reset_reason()),(unsigned long)down.hooked,(unsigned long)down.set,(unsigned long)down.live,
        (unsigned long)down.feeding,(unsigned long)down.blocks,v.inhibit?1:0,(unsigned long)down.inhibit,(unsigned long)down.boot_inhibit,v.pads?1:0,(unsigned long)down.step_sel,
        v.still?1:0,v.inside?1:0,v.released?1:0,v.doubt?1:0,v.whole?1:0,(unsigned long)down.torn);
}
const char* name(Verb v) {
    return v==E_OPEN?"open":v==E_CLOSE?"close":v==E_RUN?"run":v==E_STOPS?"stops":v==E_STALL?"stall":
           v==E_PANIC?"panic":v==E_HANG?"hang":v==E_WDT?"wdt":v==E_RESET?"reset":"none";
}
void task(void*) {
    Command c;
    for(;;) {
        if(xQueueReceive(jobs,&c,pdMS_TO_TICKS(100))!=pdTRUE) {
            if(e.open && !e.dead && !m0.on)dry_watch();      // the field supply, also between the tests (not the caller's stream of motor 0)
            continue;
        }
        done=0;of=0;
        switch(c.verb) {
        case E_OPEN:test_open(c);break;
        case E_CLOSE:test_close();break;
        case E_RUN:test_run(c);break;
        case E_STOPS:test_stops(c);break;
        case E_STALL:test_stall(c);break;
        case E_PANIC:case E_HANG:case E_WDT:case E_RESET:test_down(c);break;
        default:break;
        }
        test="none";
        if(claim)claim->store(false);
    }
}
}

bool r14_stream_engine_open(){return e.open;}
bool r14_stream_settings_hold(bool on) {
    if(!on){gate.release(2);return true;}
    gate.hold(2);
    for(int i=0;i<500 && !gate.idle();++i)vTaskDelay(1);
    if(!gate.idle()){gate.release(2);return false;}
    return true;
}
void r14_stream_settings_bypass(bool on){gate.bypass.store(on);}
uint32_t r14_stream_settings_refused(){return gate.refused.load();}
extern "C" void IRAM_ATTR r14_stream_engine_flash_op(void){if(e.open)e.flash_ops=e.flash_ops+1;}

// The settings store behind the gate: every call of the store that writes, of any caller
// in the image (the linker wraps them, main/CMakeLists.txt). Refused while a stream has
// the LCD: ESP_ERR_INVALID_STATE, nothing written, the store untouched.
#define R14_NVS_GATE(name,params,args) \
    extern "C" esp_err_t __real_##name params; \
    extern "C" esp_err_t __wrap_##name params { \
        if(!gate.enter())return ESP_ERR_INVALID_STATE; \
        const esp_err_t r=__real_##name args;gate.leave();return r; \
    }
R14_NVS_GATE(nvs_set_i8,(nvs_handle_t h,const char* k,int8_t v),(h,k,v))
R14_NVS_GATE(nvs_set_u8,(nvs_handle_t h,const char* k,uint8_t v),(h,k,v))
R14_NVS_GATE(nvs_set_i16,(nvs_handle_t h,const char* k,int16_t v),(h,k,v))
R14_NVS_GATE(nvs_set_u16,(nvs_handle_t h,const char* k,uint16_t v),(h,k,v))
R14_NVS_GATE(nvs_set_i32,(nvs_handle_t h,const char* k,int32_t v),(h,k,v))
R14_NVS_GATE(nvs_set_u32,(nvs_handle_t h,const char* k,uint32_t v),(h,k,v))
R14_NVS_GATE(nvs_set_i64,(nvs_handle_t h,const char* k,int64_t v),(h,k,v))
R14_NVS_GATE(nvs_set_u64,(nvs_handle_t h,const char* k,uint64_t v),(h,k,v))
R14_NVS_GATE(nvs_set_str,(nvs_handle_t h,const char* k,const char* v),(h,k,v))
R14_NVS_GATE(nvs_set_blob,(nvs_handle_t h,const char* k,const void* v,size_t n),(h,k,v,n))
R14_NVS_GATE(nvs_erase_key,(nvs_handle_t h,const char* k),(h,k))
R14_NVS_GATE(nvs_erase_all,(nvs_handle_t h),(h))
R14_NVS_GATE(nvs_commit,(nvs_handle_t h),(h))
#undef R14_NVS_GATE
// The open of a store for writing writes the name the first time it is used. With a stream
// live that open is refused; a name that is there already opens as ever (no write is made,
// and the writes through the handle meet the gate above).
extern "C" esp_err_t __real_nvs_open(const char* name,nvs_open_mode_t mode,nvs_handle_t* out);
extern "C" esp_err_t __wrap_nvs_open(const char* name,nvs_open_mode_t mode,nvs_handle_t* out) {
    if(mode==NVS_READONLY || !gate.holds.load() || gate.bypass.load())return __real_nvs_open(name,mode,out);
    nvs_handle_t there=0;
    const esp_err_t r=__real_nvs_open(name,NVS_READONLY,&there);
    if(r==ESP_ERR_NVS_NOT_FOUND){gate.refused.fetch_add(1);return ESP_ERR_INVALID_STATE;}
    if(r!=ESP_OK)return r;
    nvs_close(there);
    return __real_nvs_open(name,mode,out);
}
bool r14_stream_engine_dry(){return dry_latch.load();}

// -- Motor 0 alone (build 21): open, the run, close ------------------------------------
namespace {
r14m0::Params m0_params;bool m0_dry_way=false;
r14m0::LiveParams m0_lp;bool m0_live_way=false;
R14StreamM0Result m0_result;
// Build 28: a LIVE6 run (r14_stream_live6_start): the lanes the caller says are counted, engine 0's
// DIR inversion mask (COM:ENG? stats[15]), and the books of the last LIVE run (any axes), kept off
// every stack (the 26b lesson): written by the r14m0 task under the lock, copied out under it.
bool m0_six_way=false;uint32_t m0_expect=1,m0_inv=0;
R14Live6Result live6_last;
TaskHandle_t m0_task_handle=nullptr;
// The hardware unit that counts GPIO4 by the level of GPIO10 (the commissioning code's): the
// one unit whose channel 0 has both inputs so. -1: none, or more than one.
int m0_counter() {
    int found=-1,n=0;
    for(int i=0;i<4;++i) {
        const auto& sig=GPIO.func_in_sel_cfg[PCNT_SIG_CH0_IN0_IDX+4*i];
        const auto& ctl=GPIO.func_in_sel_cfg[PCNT_CTRL_CH0_IN0_IDX+4*i];
        if(sig.sig_in_sel && ctl.sig_in_sel && int(sig.func_sel)==kStepPad[0] && int(ctl.func_sel)==kDirPad[0]){found=i;++n;}
    }
    return n==1?found:-1;
}
// Build 28: the same for lane a (STEP a by the level of DIR a): the COM:PADSEL unit of that lane.
int lane_counter(int a) {
    int found=-1,n=0;
    for(int i=0;i<4;++i) {
        const auto& sig=GPIO.func_in_sel_cfg[PCNT_SIG_CH0_IN0_IDX+4*i];
        const auto& ctl=GPIO.func_in_sel_cfg[PCNT_CTRL_CH0_IN0_IDX+4*i];
        if(sig.sig_in_sel && ctl.sig_in_sel && int(sig.func_sel)==kStepPad[a] && int(ctl.func_sel)==kDirPad[a]){found=i;++n;}
    }
    return n==1?found:-1;
}
// Build 28: the sign a counted lane's unit gives a STEP rise is the sign the renderer books it with:
// the rise counts up (pos 1, neg 0) and the DIR level inverts it as kDirInverted says (a lane the
// renderer drives inverted counts up on DIR low: high INVERSE, low KEEP). Read from the unit's
// registers, not from the setting that made it (design review, change 6).
bool lane_sign_ok(int hw,int a) {
    const auto& c=PCNT.conf_unit[hw].conf0;
    const bool inv=r14stream::kDirInverted[a];
    return c.ch0_pos_mode_un==1u && c.ch0_neg_mode_un==0u && c.ch0_hctrl_mode_un==(inv?1u:0u) && c.ch0_lctrl_mode_un==(inv?0u:1u);
}
// Give-back: the two pads as they were found. STEP0 is low at the idle word of the LCD and
// engine 0 stands stopped with its gate forced low: low to low. DIR0 goes back to its latch,
// which engine 0 wrote last and this file never writes; STEP0 is low while it changes.
void* m0_lent=nullptr;uint32_t m0_lent_bytes=0;int m0_lent_blocks=0;
void m0_close() {
    runner_stop();
    portENTER_CRITICAL(&lock);e.open=false;portEXIT_CRITICAL(&lock);
    gate.release(1);
    hook_on=false;
    if(m0.six) {
        // Build 28: every lane of the run, STEP first (low to low: the idle word, engine 0's gate),
        // then DIR back to its latch with every STEP low.
        for(int a=0;a<kAxes;++a)if((m0.axes>>a)&1u){GPIO.out_w1tc=1u<<kStepPad[a];GPIO.func_out_sel_cfg[kStepPad[a]].val=m0.sel6_step[a];}
        for(int a=0;a<kAxes;++a)if((m0.axes>>a)&1u)GPIO.func_out_sel_cfg[kDirPad[a]].val=m0.sel6_dir[a];
    } else {
        GPIO.func_out_sel_cfg[kStepPad[0]].val=m0.sel_step;
        GPIO.func_out_sel_cfg[kDirPad[0]].val=m0.sel_dir;
    }
    r14lcd::halt();r14lcd::release();r14lcd::lend(nullptr,0);
    portENTER_CRITICAL(&lock);m0.on=false;portEXIT_CRITICAL(&lock);
}
// Take-over. 0: open. 1 the rule (dry or motor), 3 the pin counter, 4 STEP0 does not read low,
// 10+ the transport, 20 the runner, 21 a settings write did not end.
int m0_open(bool dry,int& detail) {
    detail=0;
    if(dry?!(dry_read().ok && m0_permit.load()):!m0_rule())return 1;
    const int hw=m0_counter();
    if(hw<0)return 3;
    gate.hold(1);
    for(int i=0;i<500 && !gate.idle();++i)vTaskDelay(1);
    if(!gate.idle()){gate.release(1);return 21;}
    e.hooked=false;
    e.set=1;e.where=int(kWhereSplit);e.mask=1u;e.dead=false;e.pads=false;
    e.stall_us=0;e.rendering=false;e.down_req=0;armed_kind=0;e.awake=false;
    e.r_limit=r14probe::kRenderLimitUs*esp_rom_get_cpu_ticks_per_us();
    for(int k=0;k<kCounters;++k){e.cnt[k]=Counter();e.cnt[k].hw=-1;}
    // The idle word: STEP low, every DIR as its latch stands (only that of axis 0 reaches a pad).
    uint16_t dir=0;uint32_t pins=0;
    for(int a=0;a<kAxes;++a) {
        if((GPIO.out>>kDirPad[a])&1u)dir|=Render::dir_bit(a);
        if((GPIO.in>>kDirPad[a])&1u)pins|=1u<<a;
    }
    e.dir_latch=uint32_t(dir>>kAxes);e.dir_pins=pins;
    m0.sel_step=GPIO.func_out_sel_cfg[kStepPad[0]].val;m0.sel_dir=GPIO.func_out_sel_cfg[kDirPad[0]].val;
    r14lcd::lend(m0_lent,m0_lent_bytes);
    const int step=r14lcd::open(r14stream::kBlockWords,r14lcd::kEof);
    m0_lent_blocks=r14lcd::lent_blocks();
    if(step){detail=step;gate.release(1);r14lcd::halt();r14lcd::release();r14lcd::lend(nullptr,0);return 10+step;}
    r14lcd::start(dir);
    portENTER_CRITICAL(&lock);
    m0.dry=dry;m0.hw=hw;m0.last=raw(hw);m0.total=0;m0.limit=m0_params.limit;m0.refused=0;m0.halted=false;m0.gen=r14m0::Gen();
    m0.live=m0_live_way;m0.lg.done=true;m0.lg.quit=false;
    m0.six=false;m0.axes=1;m0.counted=1;m0.gen_max=m0.hold_max=0;m0.can_mode=0;m0.can_lane=-1;m0.can_done=false;
    m0.rule_ok_at=0;m0.es=r14pause::Raw{};m0.es_pad=false;   // build 47
    m0.on=true;
    const int64_t t=now_us();
    r14lcd::go();
    core.start(t,dir,r14lcd::eof_desc());
    stats_clear();
    e.pat=Pattern();e.pat.land();
    publish(t);
    portEXIT_CRITICAL(&lock);
    esp_rom_delay_us(2000);            // the lines stand at the idle word
    // Engine 0 is stopped: its gate holds STEP0 low. If the pad reads high, nothing is switched.
    if((GPIO.in>>kStepPad[0])&1u) {
        gate.release(1);r14lcd::halt();r14lcd::release();r14lcd::lend(nullptr,0);
        portENTER_CRITICAL(&lock);m0.on=false;portEXIT_CRITICAL(&lock);
        return 4;
    }
    // The two pads of axis 0, and no other.
    esp_rom_gpio_connect_out_signal(uint32_t(kStepPad[0]),uint32_t(LCD_DATA_OUT0_IDX),false,false);
    esp_rom_gpio_connect_out_signal(uint32_t(kDirPad[0]),uint32_t(LCD_DATA_OUT0_IDX+kAxes),false,false);
    if(!shutdown_set)shutdown_set=esp_register_shutdown_handler(on_shutdown)==ESP_OK;
    e.field_seen=now_us();
    portENTER_CRITICAL(&lock);e.open=true;portEXIT_CRITICAL(&lock);
    hook_on=true;
    if(!shutdown_set || !runner_start()){m0_close();return 20;}
    return 0;
}
// Build 28, the take-over of a LIVE6 run: every lane of axes. 0: open. 1 the rule (dry or motor),
// 3 the pin counters (detail: the counted mask found, not the one the caller expects), 4 a STEP
// pad of the run does not read low (detail: the lane), 5 the DIR sign of a lane (detail: the
// lane; its counter does not count as the renderer books, or engine 0 inverts it otherwise),
// 10+ the transport, 20 the runner, 21 a settings write did not end.
int live6_open(bool dry,int& detail) {
    detail=0;
    if(!dry)es_edge_install();   // build 47b: the GPIO21 edge timestamp (once)
    if(dry?!(dry_read().ok && m0_permit.load()):!m0_rule())return 1;
    const uint32_t axes=uint32_t(m0_lp.axes);
    int hw6[kAxes];uint32_t counted=0;
    for(int a=0;a<kAxes;++a) {
        hw6[a]=-1;
        if(!((axes>>a)&1u) && a)continue;
        hw6[a]=a?lane_counter(a):m0_counter();
        if(hw6[a]>=0 && ((axes>>a)&1u || !a))counted|=1u<<a;
    }
    if(hw6[0]<0){detail=int(counted);return 3;}
    // Axis 0's unit is counted always (when axis 0 is not driven it must stay at 0: the model).
    if(counted!=m0_expect){detail=int(counted);return 3;}
    for(int a=0;a<kAxes;++a) {
        if(((counted>>a)&1u) && !lane_sign_ok(hw6[a],a)){detail=a;return 5;}
        if(((axes>>a)&1u) && (((m0_inv>>a)&1u)!=0)!=r14stream::kDirInverted[a]){detail=a;return 5;}
    }
    gate.hold(1);
    for(int i=0;i<500 && !gate.idle();++i)vTaskDelay(1);
    if(!gate.idle()){gate.release(1);return 21;}
    e.hooked=false;
    // The bracket of the engine runs on every counted lane, but a lane whose in-run check the
    // moving canary turns off (judged at the end alone).
    const int can=m0_lp.canary;
    const uint32_t judged=counted&~((can/10==2)?(1u<<(can%10)):0u);
    e.set=1;e.where=int(kWhereSplit);e.mask=judged;e.dead=false;e.pads=false;
    e.stall_us=0;e.rendering=false;e.down_req=0;armed_kind=0;e.awake=false;
    e.r_limit=r14probe::kRenderLimitUs*esp_rom_get_cpu_ticks_per_us();
    for(int k=0;k<kCounters;++k){e.cnt[k]=Counter();e.cnt[k].hw=-1;}
    uint16_t dir=0;uint32_t pins=0;
    for(int a=0;a<kAxes;++a) {
        if((GPIO.out>>kDirPad[a])&1u)dir|=Render::dir_bit(a);
        if((GPIO.in>>kDirPad[a])&1u)pins|=1u<<a;
    }
    e.dir_latch=uint32_t(dir>>kAxes);e.dir_pins=pins;
    for(int a=0;a<kAxes;++a){m0.sel6_step[a]=GPIO.func_out_sel_cfg[kStepPad[a]].val;m0.sel6_dir[a]=GPIO.func_out_sel_cfg[kDirPad[a]].val;}
    m0.sel_step=m0.sel6_step[0];m0.sel_dir=m0.sel6_dir[0];
    r14lcd::lend(m0_lent,m0_lent_bytes);
    const int step=r14lcd::open(r14stream::kBlockWords,r14lcd::kEof);
    m0_lent_blocks=r14lcd::lent_blocks();
    if(step){detail=step;gate.release(1);r14lcd::halt();r14lcd::release();r14lcd::lend(nullptr,0);return 10+step;}
    r14lcd::start(dir);
    portENTER_CRITICAL(&lock);
    m0.dry=dry;m0.hw=hw6[0];m0.last=raw(hw6[0]);m0.total=0;m0.limit=m0_lp.limit;m0.refused=0;m0.halted=false;m0.gen=r14m0::Gen();
    m0.live=true;m0.lg.done=true;m0.lg.quit=false;
    m0.six=true;m0.axes=axes;m0.counted=counted;m0.lg6.done=true;m0.lg6.quit=false;m0.gen_max=m0.hold_max=0;
    for(int a=0;a<kAxes;++a){m0.hw6[a]=((counted>>a)&1u)?hw6[a]:-1;m0.last6[a]=m0.hw6[a]>=0?raw(m0.hw6[a]):0;m0.total6[a]=0;}
    m0.can_mode=can/10;m0.can_lane=can?can%10:-1;m0.can_done=false;m0.can_sign=0;m0.can_block=2000;m0.can_tries=0;
    m0.rule_ok_at=0;m0.es=r14pause::Raw{};m0.es_pad=false;   // build 47
    es_edge_at.store(0);                                     // build 47b: the next rising edge of GPIO21 is this session's
    m0.on=true;
    const int64_t t=now_us();
    r14lcd::go();
    core.start(t,dir,r14lcd::eof_desc());
    stats_clear();
    e.pat=Pattern();e.pat.land();
    publish(t);
    portEXIT_CRITICAL(&lock);
    esp_rom_delay_us(2000);            // the lines stand at the idle word
    // Engine 0 is stopped: its gate holds every STEP low. If a pad of the run reads high, nothing is switched.
    for(int a=0;a<kAxes;++a)if(((axes>>a)&1u) && ((GPIO.in>>kStepPad[a])&1u)) {
        gate.release(1);r14lcd::halt();r14lcd::release();r14lcd::lend(nullptr,0);
        portENTER_CRITICAL(&lock);m0.on=false;m0.six=false;portEXIT_CRITICAL(&lock);
        detail=a;return 4;
    }
    // The pads of the lanes of axes, and no other.
    for(int a=0;a<kAxes;++a)if((axes>>a)&1u) {
        esp_rom_gpio_connect_out_signal(uint32_t(kStepPad[a]),uint32_t(LCD_DATA_OUT0_IDX+a),false,false);
        esp_rom_gpio_connect_out_signal(uint32_t(kDirPad[a]),uint32_t(LCD_DATA_OUT0_IDX+kAxes+a),false,false);
    }
    if(!shutdown_set)shutdown_set=esp_register_shutdown_handler(on_shutdown)==ESP_OK;
    e.field_seen=now_us();
    portENTER_CRITICAL(&lock);e.open=true;portEXIT_CRITICAL(&lock);
    hook_on=true;
    if(!shutdown_set || !runner_start()){m0_close();return 20;}
    return 0;
}
// The books of a LIVE run into r (with the lock held): a LIVE6 run all six lanes, a run of axis 0 its timing.
void live6_fill(R14Live6Result& r) {
    r.have=true;r.axes=m0.six?m0.axes:1u;r.counted=m0.six?m0.counted:1u;
    r.gen_max_us=us_of(m0.gen_max);r.hold_max_us=us_of(m0.hold_max);
    r.r_n=e.r_n;r.r_avg_us=e.r_n?us_of(uint32_t(e.r_sum/e.r_n)):0;r.hold_avg_us=m0.hold_n?us_of(uint32_t(m0.hold_sum/m0.hold_n)):0;
    r.svc_n=e.svc_n;r.svc_avg_us=e.svc_n?us_of(uint32_t(e.svc_sum/e.svc_n)):0;r.run_ms=m0.run_t0?uint32_t((now_us()-m0.run_t0)/1000):0;
    r.fault_axis=core.bad_axis;r.bad_count=core.bad_count;r.bad_lo=core.bad_lo;r.bad_hi=core.bad_hi;
    r.es=m0.es;r.es_pad=m0.es_pad;   // build 47
    for(int a=0;a<kAxes;++a){r.linked[a]=int32_t(core.chain.linked[a]);r.pulses[a]=core.made[a];}
    for(int a=0;a<kAxes;++a)r.pin[a]=a?(m0.six && m0.hw6[a]>=0?int32_t(m0.total6[a]):0):int32_t(m0.total);
    if(m0.six) {
        const r14m0::LiveGen6& g=m0.lg6;
        for(int a=0;a<kAxes;++a) {
            const r14m0::LiveShaper& h=g.sh[a];
            r.peak_hi[a]=h.peak_hi;r.peak_lo[a]=h.peak_lo;r.err_max[a]=h.err_max;r.n500[a]=h.n500;
            r.hit_rate[a]=h.hit_rate;r.hit_acc[a]=h.hit_acc;r.hit_win[a]=h.hit_win;r.hit_w100[a]=h.hit_w100;r.hit_clamp[a]=h.hit_clamp;
        }
        r.updates=g.updates;r.stale_blocks=g.stale_blocks;r.stales=g.stales;r.clamped_in=g.clamped_in;
        r.div_hits=g.div_hits;r.div_over=g.div_over;r.div_peak=g.div_peak;r.div_end=g.div_end;
        for(int k=0;k<=kAxes;++k)r.n500_k[k]=g.n500_k[k];
        r.can_lane=m0.can_lane;r.can_mode=m0.can_mode;r.can_done=m0.can_done;r.can_sign=m0.can_sign;r.can_block=m0.can_block;r.can_tries=m0.can_tries;
        r.css=g.p.css;r.css_blocks=g.css_blocks;r.css_scaled=g.css_scaled;r.css_hold=g.css_hold;r.css_forced=g.css_forced;r.css_min_pm=g.css_min_pm();   // build 31css
    }
}
// The canary (build 28, dry only, design review change 3): one STEP rise of lane can_lane that no
// book holds, written into the block just rendered, before its link. Mode 1: only in a block where
// the lane holds (no pulse of its own), at words 496..499. Mode 2: only in a block where the lane
// moves at 1..60 pulses, in the first gap of 12 or more low words away from the block's ends,
// 4 words in. Both: DIR of the lane stands through the whole block, the rise has 4 low words
// before and after it and is 4 words (2 us) high, as the renderer's own shape at that rate.
// The third gate: the dry pads read now.
void canary_try(const Ticket& t) {
    if(!dry_pads())return;
    const int k=m0.can_lane;
    if(k<0 || k>=kAxes)return;
    const uint16_t sb=uint16_t(1u<<k),db=uint16_t(1u<<(kAxes+k));
    uint16_t* w=r14lcd::block(t.d);
    ++m0.can_tries;
    const uint16_t d0=uint16_t(w[0]&db);
    for(int i=0;i<r14stream::kBlockWords;++i)if(uint16_t(w[i]&db)!=d0)return;
    int at=-1;
    if(m0.can_mode==1) {
        if(t.n[k])return;
        for(int i=480;i<520;++i)if(w[i]&sb)return;
        at=496;
    } else {
        const int32_t n=t.n[k]<0?-t.n[k]:t.n[k];
        if(n<1 || n>60)return;
        int run=0;
        for(int i=40;i<r14stream::kBlockWords-40;++i) {
            if(w[i]&sb){run=0;continue;}
            if(++run>=12){at=i-11+4;break;}
        }
        if(at<0)return;
    }
    for(int i=at;i<at+4;++i)w[i]=uint16_t(w[i]|sb);
    m0.can_sign=((d0!=0)!=r14stream::kDirInverted[k])?1:-1;
    m0.can_done=true;m0.can_block=uint32_t(core.rendered);
}
void m0_run() {
    R14StreamM0Result r;
    const int64_t t0=now_us();
    r.open_step=m0_six_way?live6_open(m0_dry_way,r.detail):m0_open(m0_dry_way,r.detail);
    if(!r.open_step) {
        bool on=wait_quiet(200);
        if(on) {
            portENTER_CRITICAL(&lock);
            core.clear();
            if(m0.six)m0.lg6.start(m0_lp,now_us());
            else if(m0.live)m0.lg.start(m0_lp,now_us());
            else m0.gen=r14m0::Gen(m0_params);
            m0.hold_sum=0;m0.hold_n=0;m0.run_t0=now_us();
            stats_clear();
            on=!e.dead && m0_permit.load() && core.resume(now_us());
            portEXIT_CRITICAL(&lock);
        }
        if(!on){m0_close();r.open_step=40;}
    }
    if(r.open_step) {
        if(m0_live_way){portENTER_CRITICAL(&lock);live6_last=R14Live6Result();live6_last.have=true;live6_last.open_step=r.open_step;live6_last.open_detail=r.detail;live6_last.axes=uint32_t(m0_lp.axes);portEXIT_CRITICAL(&lock);}
        m0_result=r;m0_state.store(4);return;
    }
    m0_state.store(2);
    for(;;) {
        vTaskDelay(1);
        if(m0.dry) {
            // The field supply, from the task (the pads are looked at by the service).
            const Dry d=dry_read();
            if(d.fresh && d.field){portENTER_CRITICAL(&lock);if(!e.dead)m0_fault_locked(F_DRY);portEXIT_CRITICAL(&lock);}
        }
        portENTER_CRITICAL(&lock);
        const bool done=!m0.live && m0.gen.done && core.landed(),end=e.dead || core.fault!=F_NONE || !core.feed;
        if(done && !end)core.halt();   // the pattern is at its end: no further block
        if(done)r.done=true;
        portEXIT_CRITICAL(&lock);
        if(done || end)break;
    }
    m0_state.store(3);
    portENTER_CRITICAL(&lock);const bool was_dead=e.dead;portEXIT_CRITICAL(&lock);
    if(was_dead) {
        // A hard stop: the service looks at the chain no longer, so the chain does not report its rest.
        // What the revoke left plays out within the 18 blocks of the chain (9 ms); after 30 ms the pin
        // counter of axis 0 must stand still, and that is the rest of a stopped stream.
        vTaskDelay(30);
        if(m0.six) {
            // Build 28: every counted lane must stand still.
            int a6[kAxes];for(int a=0;a<kAxes;++a)a6[a]=m0.hw6[a]>=0?raw(m0.hw6[a]):0;
            vTaskDelay(10);
            r.quiet=true;for(int a=0;a<kAxes;++a)if(m0.hw6[a]>=0 && raw(m0.hw6[a])!=a6[a])r.quiet=false;
        } else {
            const int a=raw(m0.hw);vTaskDelay(10);r.quiet=raw(m0.hw)==a;
        }
    } else r.quiet=wait_quiet(300);
    vTaskDelay(2);
    portENTER_CRITICAL(&lock);
    pin_step(m0.hw,m0.last,m0.total);
    if(m0.six)for(int a=1;a<kAxes;++a)if(m0.hw6[a]>=0)pin_step(m0.hw6[a],m0.last6[a],m0.total6[a]);
    const auto& c=core.chain;
    r.linked=int32_t(c.linked[0]);r.pin=int32_t(m0.total);r.fault=core.fault;r.dead=e.dead;r.halted=m0.halted;
    r.underruns=core.underruns;r.refused=m0.refused;r.dropped=core.dropped;r.stops=core.stops;r.halts=core.halts;
    r.bracket_bad=core.bracket_bad;r.addr_bad=core.addr_bad;r.doubt=core.doubt[0];
    r.r_n=e.r_n;r.r_max_us=us_of(e.r_max);r.r_over=e.r_over;r.svc_max_us=us_of(e.svc_max);r.svc_gap_us=svc_gap;r.wake_max_us=e.ewake_max;
    r.cycles=m0.gen.cycles_done();r.lead_min=e.lead_min==INT32_MAX?-1:e.lead_min;r.peak_hi=m0.gen.peak_hi;r.peak_lo=m0.gen.peak_lo;
    if(m0.live) {
        const r14m0::LiveGen& g=m0.lg;
        r.live=true;r.cycles=g.updates;r.peak_hi=g.peak_hi;r.peak_lo=g.peak_lo;r.updates=g.updates;r.stale_blocks=g.stale_blocks;r.stales=g.stales;
        r.n500=g.n500;r.nfast=g.nfast;r.hit_rate=g.hit_rate;r.hit_acc=g.hit_acc;r.hit_win=g.hit_win;r.hit_w100=g.hit_w100;r.hit_clamp=g.hit_clamp;
        r.clamped_in=g.clamped_in;r.err_max=g.err_max;
    }
    r.pulses=core.made[0];r.blocks=core.rendered;
    if(m0.six) {
        // The axis-0 result carries lane 0 (r.linked, r.pin) and the run's own figures; lanes 1-5 are in live6_last.
        const r14m0::LiveGen6& g=m0.lg6;
        r.live=true;r.cycles=g.updates;r.updates=g.updates;r.stale_blocks=g.stale_blocks;r.stales=g.stales;r.clamped_in=g.clamped_in;
        r.peak_hi=g.sh[0].peak_hi;r.peak_lo=g.sh[0].peak_lo;r.err_max=g.sh[0].err_max;r.n500=g.sh[0].n500;r.nfast=g.sh[0].nfast;
        r.hit_rate=g.sh[0].hit_rate;r.hit_acc=g.sh[0].hit_acc;r.hit_win=g.sh[0].hit_win;r.hit_w100=g.sh[0].hit_w100;r.hit_clamp=g.sh[0].hit_clamp;
        r.pulses=0;for(int a=0;a<kAxes;++a)r.pulses+=core.made[a];
    }
    if(m0.live){live6_last=R14Live6Result();live6_fill(live6_last);}
    portEXIT_CRITICAL(&lock);
    m0_close();
    r.ms=uint32_t((now_us()-t0)/1000);
    m0_result=r;
    m0_state.store(4);
}
void m0_task(void*) {
    for(;;){ulTaskNotifyTake(pdTRUE,portMAX_DELAY);m0_run();}
}
}
int r14_stream_m0_start(const r14m0::Params& p,bool dry) {
    if(m0_state.load()!=0 || e.open || !r14m0::bounds(p))return 1;
    if(m0_counter()<0)return 3;
    if(!m0_task_handle && xTaskCreatePinnedToCore(m0_task,"r14m0",4096,nullptr,2,&m0_task_handle,0)!=pdPASS){m0_task_handle=nullptr;return 2;}
    m0_params=p;m0_dry_way=dry;m0_live_way=false;m0_six_way=false;
    m0_state.store(1);
    xTaskNotifyGive(m0_task_handle);
    return 0;
}
int r14_stream_m0_start_live(const r14m0::LiveParams& p,bool dry) {
    if(m0_state.load()!=0 || e.open || !r14m0::live_bounds(p))return 1;
    if(m0_counter()<0)return 3;
    if(!m0_task_handle && xTaskCreatePinnedToCore(m0_task,"r14m0",4096,nullptr,2,&m0_task_handle,0)!=pdPASS){m0_task_handle=nullptr;return 2;}
    // The refusal per block (m0_target_ok) bounds the stream at the LIVE limit.
    if(p.axes!=1)return 1;             // build 28: a run of more than axis 0 is r14_stream_live6_start
    m0_params=r14m0::Params();m0_params.limit=p.limit;m0_lp=p;m0_dry_way=dry;m0_live_way=true;m0_six_way=false;
    m0_state.store(1);
    xTaskNotifyGive(m0_task_handle);
    return 0;
}
int r14_stream_live6_start(const r14m0::LiveParams& p,bool dry,uint32_t counted,uint32_t engine_inv) {
    if(m0_state.load()!=0 || e.open || !r14m0::live_bounds(p) || p.axes==1)return 1;
    if(!dry && (p.canary || !p.div_max))return 1;   // the dry board alone (the model refuses it first)
    if(m0_counter()<0)return 3;
    if(!m0_task_handle && xTaskCreatePinnedToCore(m0_task,"r14m0",4096,nullptr,2,&m0_task_handle,0)!=pdPASS){m0_task_handle=nullptr;return 2;}
    m0_params=r14m0::Params();m0_params.limit=p.limit;m0_lp=p;m0_dry_way=dry;m0_live_way=true;m0_six_way=true;
    m0_expect=counted;m0_inv=engine_inv;
    m0_state.store(1);
    xTaskNotifyGive(m0_task_handle);
    return 0;
}
bool r14_stream_live6_put(const int32_t t[r14m0::kAxes]) {
    portENTER_CRITICAL(&lock);
    const bool ok=m0.on && m0.six && e.open && !e.dead && !m0.lg6.done && !m0.lg6.quit;
    if(ok)m0.lg6.put6(t,now_us());
    portEXIT_CRITICAL(&lock);
    return ok;
}
bool r14_stream_live6_linked(int32_t v[r14m0::kAxes]) {
    portENTER_CRITICAL(&lock);
    const bool on=m0.on && m0.six;
    if(on)for(int a=0;a<kAxes;++a)v[a]=int32_t(core.chain.linked[a]);
    portEXIT_CRITICAL(&lock);
    return on;
}
bool r14_stream_live6_peek(R14Live6Result& r) {
    portENTER_CRITICAL(&lock);
    const bool on=m0.on && m0.live;
    if(on){r=R14Live6Result();live6_fill(r);r.running=true;}
    portEXIT_CRITICAL(&lock);
    return on;
}
bool r14_stream_live6_window(R14Live6Win& w) {
    portENTER_CRITICAL(&lock);
    const bool on=m0.on && m0.six;
    if(on) {
        r14m0::LiveGen6& g=m0.lg6;
        for(int a=0;a<kAxes;++a){w.err[a]=g.err_w[a];w.peak[a]=g.peak_w[a];}
        w.div=g.div_w;w.div_peak=g.div_peak;w.div_max=g.p.div_max;w.blocks=g.blocks_w;w.n500=g.n500_w;w.stale=g.stale_w;
        w.gen_max_us=us_of(m0.gen_max);w.run_ms=m0.run_t0?uint32_t((now_us()-m0.run_t0)/1000):0;
        g.win_clear();
    }
    portEXIT_CRITICAL(&lock);
    return on;
}
bool r14_stream_live6_div_end(){return m0.on && m0.six && m0.lg6.div_end;}
void r14_stream_live6_last(R14Live6Result& r) {
    portENTER_CRITICAL(&lock);r=live6_last;portEXIT_CRITICAL(&lock);
}
bool r14_stream_m0_live_put(int32_t target) {
    portENTER_CRITICAL(&lock);
    const bool ok=m0.on && m0.live && !m0.six && e.open && !e.dead && !m0.lg.done && !m0.lg.quit;
    if(ok)m0.lg.put(target,now_us());
    portEXIT_CRITICAL(&lock);
    return ok;
}
bool r14_stream_m0_live_peek(R14StreamM0Result& r) {
    portENTER_CRITICAL(&lock);
    const bool on=m0.on && m0.live;
    if(on) {
        const r14m0::LiveGen& g=m0.lg;
        r.live=true;r.linked=int32_t(core.chain.linked[0]);r.peak_hi=g.peak_hi;r.peak_lo=g.peak_lo;r.updates=g.updates;
        r.stale_blocks=g.stale_blocks;r.stales=g.stales;r.n500=g.n500;r.nfast=g.nfast;r.hit_rate=g.hit_rate;r.hit_acc=g.hit_acc;
        r.hit_win=g.hit_win;r.hit_w100=g.hit_w100;r.hit_clamp=g.hit_clamp;r.clamped_in=g.clamped_in;r.err_max=g.err_max;
        r.pulses=core.made[0];r.blocks=core.rendered;r.underruns=core.underruns;r.refused=m0.refused;
    }
    portEXIT_CRITICAL(&lock);
    return on;
}
int r14_stream_m0_state(){return m0_state.load();}
bool r14_stream_m0_can(){return m0_state.load()==0 && !e.open && m0_counter()>=0;}
bool r14_stream_m0_linked(int32_t& v) {
    portENTER_CRITICAL(&lock);
    const bool on=m0.on;
    if(on)v=int32_t(core.chain.linked[0]);
    portEXIT_CRITICAL(&lock);
    return on;
}
void r14_stream_m0_permit(bool on){m0_permit.store(on);}
void r14_stream_m0_halt() {
    portENTER_CRITICAL(&lock);
    if(m0.on && e.open && !e.dead){m0.gen.land();m0.lg.land();m0.lg6.land();m0.halted=true;core.halt();}
    portEXIT_CRITICAL(&lock);
}
bool r14_stream_m0_stop(int32_t& linked) {
    m0_permit.store(false);
    portENTER_CRITICAL(&lock);
    if(m0.on && e.open && !e.dead){m0_fault_locked(0);publish(now_us());}
    const bool on=m0.on;
    if(on)linked=int32_t(core.chain.linked[0]);
    portEXIT_CRITICAL(&lock);
    return on;
}
bool r14_stream_m0_take(R14StreamM0Result& r) {
    if(m0_state.load()!=4)return false;
    r=m0_result;m0_state.store(0);return true;
}
bool r14_stream_m0_dry(){return dry_read().ok;}
int r14_stream_m0_lent(){return m0_lent_blocks;}
void r14_stream_m0_lend(void* mem,uint32_t bytes){if(m0_state.load()==0){m0_lent=mem;m0_lent_bytes=bytes;}}
void r14_stream_m0_heap(uint32_t& free_bytes,uint32_t& largest) {
    free_bytes=uint32_t(heap_caps_get_free_size(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
    largest=uint32_t(heap_caps_get_largest_free_block(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
}
void r14_stream_engine_abort(){stop.store(true);}

void r14_stream_engine_command(const char* text,const std::atomic<bool>& held,std::atomic<bool>& busy,bool probe_open) {
    Command c;
    if(!parse(text,c)){say("COM:ERR invalid command or bounds");return;}
    const bool hold=held.load();
    if(m0_state.load()!=0 && c.verb!=E_STATUS){say("COM:ERR engine: the stream of motor 0 has it (COM:STREAM?)");return;}
    if(c.verb==E_STATUS) {
        const Sum s=sum();
        char l[160],k[80];
        list(l,sizeof(l),s.linked,kAxes);list(k,sizeof(k),s.cnt,kCounters);
        say("ENG:hold=%d open=%d set=%d core=%d dead=%d dry_latch=%d busy=%d test=%s done=%lu of=%lu stop=%d live=%d feed=%d quiet=%d fault=%d blocks=%llu L=%s cnt=%s rests=%llu dwells=%lu underruns=%lu dropped=%lu stops=%lu halts=%lu"
            " bracket_bad=%lu dwell_bad=%lu addr_bad=%lu missed=%lu entries=%lu dma=0x%lx lcd=0x%lx time_us=%lld",
            hold?1:0,e.open?1:0,e.set,e.where,s.dead?1:0,dry_latch.load()?1:0,busy.load()?1:0,test,(unsigned long)done,(unsigned long)of,stop.load()?1:0,
            s.live?1:0,s.feed?1:0,s.quiet?1:0,s.fault,(unsigned long long)s.rendered,l,k,(unsigned long long)s.rests,(unsigned long)s.dwells,(unsigned long)s.underruns,
            (unsigned long)s.dropped,(unsigned long)s.stops,(unsigned long)s.halts,(unsigned long)s.bracket_bad,(unsigned long)s.dwell_bad,(unsigned long)s.addr_bad,
            (unsigned long)s.missed,(unsigned long)s.entries,(unsigned long)s.dma,(unsigned long)s.lcd,(long long)now_us());
        return;
    }
    if(c.verb==E_RESULT) {
        char line[504];
        portENTER_CRITICAL(&lock);std::memcpy(line,result,sizeof(line));portEXIT_CRITICAL(&lock);
        line[sizeof(line)-1]=0;cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),int(std::strlen(line)));return;
    }
    if(c.verb==E_LAST){print_last();return;}
    if(c.verb==E_TASKS){print_tasks();return;}
    // The dry rule is looked at for every command that opens or feeds; CLOSE and STOP always pass it.
    const bool feeds=c.verb!=E_CLOSE && c.verb!=E_STOP;
    Dry d=Dry();
    if(feeds)d=dry_read();
    const Refusal r=admit(c.verb,hold,e.open,busy.load(),probe_open,!feeds || (d.ok && !(e.open && e.dead)));
    if(r==R_DRY) {
        say("COM:ERR engine: %s snap=%d iox=%d adc=%d fresh=%d field_good=%d estop=%d inhibit=%d arm=%d dead=%d",refusal_text(r),
            d.snap?1:0,d.iox?1:0,d.adc?1:0,d.fresh?1:0,d.field?1:0,d.estop?1:0,d.inhibit?1:0,d.arm?1:0,e.dead?1:0);
        return;
    }
    if(r!=R_OK){say("COM:ERR engine: %s",refusal_text(r));return;}
    if(c.verb==E_STOP){stop.store(true);say("ENG:STOP requested");return;}
    // A test: run by the engine task (created at the first one), one at a time, of the probe
    // or of the engine. The hold is looked at again with the claim taken.
    const r14probe::Refusal taken=r14probe::claim_start(busy,held);
    if(taken!=r14probe::R_OK){say("COM:ERR engine: %s",r14probe::refusal_text(taken));return;}
    claim=&busy;
    if(!jobs) {
        jobs=xQueueCreate(1,sizeof(Command));
        if(!jobs || xTaskCreatePinnedToCore(task,"r14eng",8192,nullptr,2,nullptr,1)!=pdPASS){busy.store(false);say("COM:ERR engine: no task");return;}
    }
    stop.store(false);test=name(c.verb);
    if(xQueueSend(jobs,&c,0)!=pdTRUE){test="none";busy.store(false);say("COM:ERR engine: no task");return;}
    say("ENG:START test=%s",name(c.verb));
}

// Inhibit first; then the six STEP pads plain outputs, low: from here on nothing the LCD
// plays reaches a STEP pin. Then the record. ROM, registers and RAM only.
extern "C" void IRAM_ATTR r14_stream_engine_panic_hook(void) {
    if(!hook_on)return;
    GPIO.out1_w1ts.val=kInhibitBit;GPIO.out1_w1tc.val=kArmBit;
    step_pads_low();
    const uint32_t sel=step_plain(),inhibit=inhibit_read();
    if(down.magic==kDownMagic && down.stage==1)return;      // a handler wrote it already
    down_write(armed_kind?armed_kind:uint32_t(K_OTHER),1,inhibit,sel);
}

// Before any driver: registers only. With a record of a handler: the inhibit as it reads,
// the counters (if still clocked) now and 12 ms later, the pads as found; then all twelve
// pads plain outputs (STEP low) and LCD_CAM reset and unclocked. Without one: only a pad
// found on an LCD line is taken back, and LCD_CAM with it; a boot that finds none changes
// nothing.
extern "C" void r14_stream_engine_boot(void) {
    const bool rec=down.magic==kDownMagic && down.stage==1;
    if(down.magic==kDownMagic && down.stage==2)down.stage=3;
    const bool lcd_clk=SYSTEM.perip_clk_en1.lcd_cam_clk_en!=0,pcnt_clk=SYSTEM.perip_clk_en0.pcnt_clk_en!=0;
    uint32_t plain=0,on_lcd=0;
    for(int i=0;i<2*kAxes;++i) {
        const int g=i<kAxes?kStepPad[i]:kDirPad[i-kAxes];
        const uint32_t sel=GPIO.func_out_sel_cfg[g].val&0x1ffu;
        if(sel==SIG_GPIO_OUT_IDX)plain|=1u<<i;
        if(sel>=uint32_t(LCD_DATA_OUT0_IDX) && sel<uint32_t(LCD_DATA_OUT0_IDX)+16u)on_lcd|=1u<<i;
    }
    if(rec) {
        down.stage=2;
        down.boot_inhibit=inhibit_read();
        down.boot_clk=(pcnt_clk?1u:0u)|(lcd_clk?2u:0u);
        for(int i=0;i<4;++i)down.b1[i]=pcnt_clk?raw(i):0;
        down.boot_lcd=lcd_clk?LCD_CAM.lcd_user.val:0u;
        down.boot_sel=plain;
        esp_rom_delay_us(12000);
        for(int i=0;i<4;++i)down.b2[i]=pcnt_clk?raw(i):0;
    }
    if(!rec && !on_lcd)return;
    for(int i=0;i<2*kAxes;++i) {
        if(!rec && !((on_lcd>>i)&1u))continue;
        const int g=i<kAxes?kStepPad[i]:kDirPad[i-kAxes];
        if(i<kAxes)GPIO.out_w1tc=1u<<g;
        GPIO.func_out_sel_cfg[g].val=SIG_GPIO_OUT_IDX;
    }
    if(SYSTEM.perip_clk_en1.lcd_cam_clk_en) {
        lcd_cam_dev_t* lcd=LCD_LL_GET_HW(0);
        lcd_ll_stop(lcd);lcd_ll_reset(lcd);lcd_ll_fifo_reset(lcd);
        lcd_ll_enable_clock(lcd,false);
        SYSTEM.perip_clk_en1.lcd_cam_clk_en=0;     // no driver holds it at this point
    }
    if(rec) {
        uint32_t after=0;
        for(int i=0;i<2*kAxes;++i) {
            const int g=i<kAxes?kStepPad[i]:kDirPad[i-kAxes];
            if((GPIO.func_out_sel_cfg[g].val&0x1ffu)==SIG_GPIO_OUT_IDX)after|=1u<<i;
        }
        down.sel_after=after;down.released=1;
    }
}
// Build 47b: the edge interrupt of GPIO21 (installed once, at the first LIVE6 open, or by COM:ESTOP EDGES?) and its ring.
bool r14_stream_es_edges(int64_t t[16],uint8_t lvl[16],uint32_t& n) {
    const bool on=es_edge_install();
    n=es_edges.n;for(int i=0;i<16;++i){t[i]=es_edges.t[i];lvl[i]=es_edges.lvl[i];}
    return on;
}
