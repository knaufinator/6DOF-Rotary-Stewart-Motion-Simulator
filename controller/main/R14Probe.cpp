// Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1b, 1c). See R14Probe.h and
// R14ProbeModel.h. Nothing here runs until COM:PRB ENTER is granted (phase OFF, engine
// stopped). Only the pads IO3, IO45, IO46 are driven: no net on the R14 board.
//   1b  LCD_CAM (i80, 16 bit, always out) fed by GDMA, 2 MHz samples: data bits 0..2 on the
//       three pads. Blocks of 1000 samples; a late renderer falls into an all-low block that
//       loops on itself (r14probe::Chain). Counters: pad 0, pad 1, pad 0 behind a 900 ns
//       glitch filter; widths by two MCPWM capture channels (group 1).
//   1c  MCPWM group 1: up-down, peak 4 at 2 MHz, compares 1 and 3, on IO3; the generator is
//       gated by the continuous software force with a selectable latch event.
// One result line per test (PRB:<TEST> ...), kept for COM:PRB RESULT?. Integer only.
// Build 14 (stage S1 of DESIGN-STREAM-ENGINE.md): the LCD_CAM and DMA registers are in
// R14LcdStream.cpp (two idle buffers, byte order written at open); the tests WALK, ADDR,
// STOPS, LIVE, UNDER, RENDER and SKEW are added, three of them (STOPS, UNDER,
// RENDER) with the chain and the renderer of the stream engine (R14StreamModel.h) on the
// same three pads. Still no other pad is driven.
// Build 17 (design stage S7, measured only): the engine tests can render in a task on core 1
// (OPEN option 8) in place of the esp_timer task on core 0; the same build renders either way.
// A rendered block is linked only if the books were not cut while it was rendered
// (r14stream::Handoff), and STOPS can fire its stops from a timer interrupt on core 0 or a
// task on core 1.
#include "R14Probe.h"
#include "R14ProbeModel.h"
#include "R14StreamModel.h"
#include "R14LcdStream.h"
#include "R14StreamEngine.h"
#include "CobsTransport.h"
#include "debug_uart.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/gptimer.h"
#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_cap.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_task.h"
#include "esp_system.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "hal/lcd_ll.h"
#include "hal/gpio_ll.h"
#include "hal/gdma_ll.h"
#include "hal/dma_types.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/pcnt_struct.h"
#include "soc/mcpwm_struct.h"
#include "soc/lcd_cam_struct.h"
#include "soc/system_struct.h"
#include "soc/soc.h"
#include "soc/interrupt_core0_reg.h"
#include "soc/interrupt_core1_reg.h"
#include "soc/interrupts.h"
#include "nvs.h"
#include <atomic>
#include <cstring>
#include <cstdio>
#include <cstdarg>

namespace {
using namespace r14probe;
constexpr int kLimit=kCountLimit;      // the pad counters wrap here; polled far more often
// udf= in the result lines is these two bits only; dma= is every raw transmit event bit.
static_assert(kDmaUdf==(GDMA_LL_EVENT_TX_L1_FIFO_UDF|GDMA_LL_EVENT_TX_L3_FIFO_UDF),"underflow bits");
constexpr int32_t kSettleUs=100;       // the pins lag the slot times by less than this
static_assert(kStopLeadUs==r14stream::kRevokeLeadUs,"STOPS limit: the lead of revoke()");
constexpr uint32_t kMagic=0x5072b0e2u;
constexpr uint32_t kTep=1u<<6;         // MCPWM int_raw: timer 0 at its peak
constexpr int kLeads=16;
const int16_t kLead[kLeads]={450,400,350,300,250,200,150,100,75,50,40,30,20,15,10,5};
// The engine tests (build 14): six lanes as the engine has them (STEP on bits 0..5, DIR on
// 6..11); lane 1 is the one on the pads (a mirrored motor: DIR low for a rising count).
constexpr int kLanes=r14stream::kAxes,kLane=1;
constexpr uint16_t kGateBit=1u<<12;    // a line the engine leaves low: the gate of the UNDER test
constexpr int kGateWords=8,kGateSlack=4;
typedef r14stream::Chain<kLanes> EChain;
typedef r14stream::Renderer<kLanes> ERender;
enum Gen {G_DENSE=0,G_ONE,G_FLIP,G_SIX,G_FLAT,G_MIX};

portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> busy{false},stop{false};
QueueHandle_t jobs=nullptr;
char result[504]="PRB:RESULT none";
char more[504]="PRB:MORE none";        // what the result line of the last test had no room for (COM:PRB MORE?)
const char* volatile test="none";
volatile uint32_t done=0,of=0;         // progress of the running test

void say(const char* format,...) {
    char line[504];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    if(n>0)cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),n);
}
// The one result line of a test.
void finish(const char* format,...) {
    char line[504];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    if(n<=0)return;
    portENTER_CRITICAL(&lock);std::memcpy(result,line,size_t(n)+1);portEXIT_CRITICAL(&lock);
    cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),n);
}
// Before finish(): the fields of build 17, kept for COM:PRB MORE?.
void finish_more(const char* format,...) {
    char line[504];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    if(n<=0)return;
    portENTER_CRITICAL(&lock);std::memcpy(more,line,size_t(n)+1);portEXIT_CRITICAL(&lock);
}
inline int64_t now_us(){return esp_timer_get_time();}
inline uint32_t cycles(){return uint32_t(esp_cpu_get_cycle_count());}

// ── Pads ─────────────────────────────────────────────────────────────────────────────────
// Driven low as a plain output first; the peripheral signal is connected afterwards.
void pad_drive(int gpio) {
    const gpio_num_t g=gpio_num_t(gpio);
    gpio_set_level(g,0);gpio_set_direction(g,GPIO_MODE_INPUT_OUTPUT);gpio_set_pull_mode(g,GPIO_PULLDOWN_ONLY);
}
// As after boot: not driven; IO45 and IO46 pulled down, IO3 floating (the strap defaults).
void pad_release(int gpio) {
    const gpio_num_t g=gpio_num_t(gpio);
    gpio_set_direction(g,GPIO_MODE_DISABLE);
    gpio_set_pull_mode(g,gpio==3?GPIO_FLOATING:GPIO_PULLDOWN_ONLY);
}

// ── Pad counters ─────────────────────────────────────────────────────────────────────────
// The hardware counter returns to zero at kLimit; the total is kept here from differences.
struct Counter {pcnt_unit_handle_t unit=nullptr;pcnt_channel_handle_t chan=nullptr;int hw=-1,last=0;uint64_t total=0;};
inline int raw(int hw){return int(PCNT.cnt_unit[hw].pulse_cnt_un);}
inline void poll(Counter& c){if(c.hw<0)return;const int v=raw(c.hw);int d=v-c.last;if(d<0)d+=kLimit;c.total+=uint64_t(d);c.last=v;}
void counter_close(Counter& c) {
    if(c.unit){pcnt_unit_stop(c.unit);pcnt_unit_disable(c.unit);pcnt_unit_remove_watch_point(c.unit,kLimit);}
    if(c.chan)pcnt_del_channel(c.chan);
    if(c.unit)pcnt_del_unit(c.unit);
    c=Counter();
}
// taken: hardware units of this probe that count the same pad already. The unit is found,
// and proven to count, by five pulses made by hand on the pad (still a plain output).
bool counter_open(Counter& c,int gpio,uint32_t filter_ns,uint32_t taken) {
    pcnt_unit_config_t u={};u.high_limit=kLimit;u.low_limit=-kLimit;
    if(pcnt_new_unit(&u,&c.unit)!=ESP_OK){c.unit=nullptr;return false;}
    pcnt_chan_config_t cfg={};cfg.edge_gpio_num=gpio;cfg.level_gpio_num=-1;
    if(pcnt_new_channel(c.unit,&cfg,&c.chan)!=ESP_OK){c.chan=nullptr;return false;}
    pad_drive(gpio);      // the channel setup turned the pull-up on
    if(filter_ns) {
        pcnt_glitch_filter_config_t f={};f.max_glitch_ns=filter_ns;
        if(pcnt_unit_set_glitch_filter(c.unit,&f)!=ESP_OK)return false;
    }
    if(pcnt_channel_set_edge_action(c.chan,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_HOLD)!=ESP_OK ||
       pcnt_channel_set_level_action(c.chan,PCNT_CHANNEL_LEVEL_ACTION_KEEP,PCNT_CHANNEL_LEVEL_ACTION_KEEP)!=ESP_OK ||
       pcnt_unit_add_watch_point(c.unit,kLimit)!=ESP_OK ||      // the counter returns to zero there
       pcnt_unit_enable(c.unit)!=ESP_OK || pcnt_unit_clear_count(c.unit)!=ESP_OK || pcnt_unit_start(c.unit)!=ESP_OK)return false;
    int before[4];for(int i=0;i<4;++i)before[i]=raw(i);
    for(int i=0;i<5;++i){gpio_set_level(gpio_num_t(gpio),1);esp_rom_delay_us(5);gpio_set_level(gpio_num_t(gpio),0);esp_rom_delay_us(5);}
    c.hw=-1;
    for(int i=0;i<4;++i)if(!((taken>>i)&1) && raw(i)-before[i]==5){if(c.hw>=0)return false;c.hw=i;}
    if(c.hw<0)return false;
    pcnt_unit_clear_count(c.unit);c.last=raw(c.hw);c.total=0;
    return true;
}

// Both edges of `edge` while `level` is high (build 14, the UNDER test). Both pads are plain
// outputs here. Found and proven by hand: five pulses with the level high count ten on one
// unit not taken, five more with the level low count nothing.
bool gated_open(Counter& c,int edge,int level,uint32_t taken) {
    pcnt_unit_config_t u={};u.high_limit=kLimit;u.low_limit=-kLimit;
    if(pcnt_new_unit(&u,&c.unit)!=ESP_OK){c.unit=nullptr;return false;}
    pcnt_chan_config_t cfg={};cfg.edge_gpio_num=edge;cfg.level_gpio_num=level;
    if(pcnt_new_channel(c.unit,&cfg,&c.chan)!=ESP_OK){c.chan=nullptr;return false;}
    pad_drive(edge);pad_drive(level);      // the channel setup turned the pull-ups on
    if(pcnt_channel_set_edge_action(c.chan,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_INCREASE)!=ESP_OK ||
       pcnt_channel_set_level_action(c.chan,PCNT_CHANNEL_LEVEL_ACTION_KEEP,PCNT_CHANNEL_LEVEL_ACTION_HOLD)!=ESP_OK ||
       pcnt_unit_add_watch_point(c.unit,kLimit)!=ESP_OK ||
       pcnt_unit_enable(c.unit)!=ESP_OK || pcnt_unit_clear_count(c.unit)!=ESP_OK || pcnt_unit_start(c.unit)!=ESP_OK)return false;
    const gpio_num_t e=gpio_num_t(edge),l=gpio_num_t(level);
    int before[4];for(int i=0;i<4;++i)before[i]=raw(i);
    gpio_set_level(l,1);esp_rom_delay_us(5);
    for(int i=0;i<5;++i){gpio_set_level(e,1);esp_rom_delay_us(5);gpio_set_level(e,0);esp_rom_delay_us(5);}
    c.hw=-1;
    for(int i=0;i<4;++i)if(!((taken>>i)&1) && raw(i)-before[i]==10){if(c.hw>=0)return false;c.hw=i;}
    if(c.hw<0)return false;
    gpio_set_level(l,0);esp_rom_delay_us(5);
    const int held=raw(c.hw);
    for(int i=0;i<5;++i){gpio_set_level(e,1);esp_rom_delay_us(5);gpio_set_level(e,0);esp_rom_delay_us(5);}
    if(raw(c.hw)!=held)return false;
    pcnt_unit_clear_count(c.unit);c.last=raw(c.hw);c.total=0;
    return true;
}

// ── Width capture: MCPWM group 1, rising edges on channel 0, falling on channel 1 ────────
// With a second pad (build 14, the SKEW test): channel 0 on gpio, channel 1 on gpio2, both
// on the same edge.
struct Capture {mcpwm_cap_timer_handle_t timer=nullptr;mcpwm_cap_channel_handle_t rise=nullptr,fall=nullptr;uint32_t tps=0;bool on=false;};
inline uint32_t cap_rise(){return MCPWM1.cap_chn[0].val;}
inline uint32_t cap_fall(){return MCPWM1.cap_chn[1].val;}
void capture_close(Capture& c) {
    if(c.on){mcpwm_capture_timer_stop(c.timer);mcpwm_capture_timer_disable(c.timer);mcpwm_capture_channel_disable(c.rise);mcpwm_capture_channel_disable(c.fall);}
    if(c.rise)mcpwm_del_capture_channel(c.rise);
    if(c.fall)mcpwm_del_capture_channel(c.fall);
    if(c.timer)mcpwm_del_capture_timer(c.timer);
    c=Capture();
}
// The pad keeps its output signal: the channel setup touches only the input side.
bool capture_open(Capture& c,int gpio,int gpio2=-1,bool falling=false) {
    mcpwm_capture_timer_config_t t={};t.group_id=1;t.clk_src=MCPWM_CAPTURE_CLK_SRC_DEFAULT;
    if(mcpwm_new_capture_timer(&t,&c.timer)!=ESP_OK){c.timer=nullptr;return false;}
    mcpwm_capture_channel_config_t ch={};ch.gpio_num=gpio;ch.prescale=1;ch.flags.pull_down=1;
    if(gpio2>=0 && falling)ch.flags.neg_edge=1;else ch.flags.pos_edge=1;
    if(mcpwm_new_capture_channel(c.timer,&ch,&c.rise)!=ESP_OK){c.rise=nullptr;return false;}
    if(gpio2>=0)ch.gpio_num=gpio2;else {ch.flags.pos_edge=0;ch.flags.neg_edge=1;}
    if(mcpwm_new_capture_channel(c.timer,&ch,&c.fall)!=ESP_OK){c.fall=nullptr;return false;}
    uint32_t hz=0;
    if(mcpwm_capture_timer_get_resolution(c.timer,&hz)!=ESP_OK || hz<16000000u)return false;
    c.tps=hz/2000000u;                // capture ticks in one 0.5 us sample
    if(mcpwm_capture_channel_enable(c.rise)!=ESP_OK || mcpwm_capture_channel_enable(c.fall)!=ESP_OK ||
       mcpwm_capture_timer_enable(c.timer)!=ESP_OK)return false;
    c.on=true;
    return mcpwm_capture_timer_start(c.timer)==ESP_OK;
}

// ── 1b. The stream ───────────────────────────────────────────────────────────────────────
struct Stream {
    bool open=false;
    uint32_t options=0;int32_t guard=2000;int words=kBlockSamples;
    esp_timer_handle_t timer=nullptr;
    Counter cnt[3];                   // pad 0, pad 1, pad 0 behind the 900 ns filter
    Chain chain;
    // The renderer: fed by the service while feed is set.
    bool feed=false,frozen=false,manual=false;
    Pattern pattern=RANDOM;uint32_t pad_mask=7;Rng rng;
    uint64_t index=0,stop_index=0,made=0,target=0;
    uint32_t flags=0,lcd=0,live_bad=0;int64_t opened=0;
    // The descriptor address against the time bound (build 14): addr is the block the DMA
    // named at the last read, addr_at the time before the last read that still named it.
    bool watch=false;int addr=-1;int64_t addr_at=0;
    uint32_t addr_n=0,addr_one=0,addr_bad=0;int32_t off_min=INT32_MAX,off_max=INT32_MIN,top_min=INT32_MAX;
    uint64_t addr_first=0;            // blocks linked when the first disagreement was counted (0: none)
    // The engine tests (build 14): chain and renderer of the stream engine in place of the
    // probe's. narrow: the address cuts the time bound. keep_idle: the idle buffers are not
    // written (the control of UNDER). fill_or: the gate line, in every word of an idle.
    bool engine=false,narrow=false,keep_idle=false;Gen gen=G_DENSE;uint16_t fill_or=0;int32_t sign=1,gate_low=r14stream::kLongLow;
    bool six=false;                   // STOPS +16: the count is held against made, the pulses booked without their sign
    EChain e;ERender r;
    uint64_t dir_rises=0,r_sum=0;uint32_t r_max=0,r_n=0,svc_max=0;
    // The render time by the kind of block (build 15): blocks in which a DIR bit changed
    // (turn) apart from the rest, and the blocks at or above the limit of RENDER.
    bool ref=false;uint64_t turn_sum=0;uint32_t turn_max=0,turn_n=0,plain_max=0,r_over=0,r_limit=0;
    // Where the render time goes (build 16). r_flash: the copy of the renderer in flash, as
    // build 15 ran it; r_mask: the interrupts of this core masked around every block (a
    // diagnostic). The least time, the histogram (r_bin cycles a step; 0: not kept) and the
    // first blocks at or above the limit: ms since the stream started, and their cycles.
    bool r_flash=false,r_mask=false;uint32_t r_hold=0;   // r_hold: the interrupt lines of the CPU held off around a block
    uint32_t r_min=UINT32_MAX,r_bin=0,r_evn=0,r_hist[kRenderBins]={};
    struct Over {uint32_t ms,took;};Over r_ev[kRenderEvents];
    // The service against the clock (build 16): the time of its last call, the longest time
    // from one call to the next, the gaps (kGapLongUs or more) and those of them found while
    // the probe task was in a settings-store write. A chain that ends while it is fed is an
    // end nobody asked for: ends_fed, of them ends_gap found by the call behind a gap, and
    // ends_write by the call behind a gap in a write.
    bool writing=false;int64_t svc_at=0;uint32_t gap_max=0,gap_long=0,gap_write=0,ends_fed=0,ends_gap=0,ends_write=0;
    TaskHandle_t svc_task=nullptr;
    // Build 17. hand: the hand-off between the renderer and whoever books. The lanes of r,
    // rng, sign and gate_low belong to the context that renders, whichever it is.
    //   render_task  the renderer on core 1 (OPEN option 8), woken by the service on core 0
    //   awake        it runs (set and cleared by it); wake_at: when the service last woke it
    //   staged_at    when the first block of a staged chain was complete (enter waits kEditLeadUs)
    //   stopped      a hard stop came and no block was ordered since; after_link: blocks
    //                linked while it was set; drops: blocks rendered and not linked
    r14stream::Handoff hand;
    TaskHandle_t render_task=nullptr;
    // Build 20: hooked, the end-of-frame interrupt is installed on core 1; eof_at, when it woke
    // the task (us, low word, never 0); the wakes by the service and by the interrupt, the
    // longest from the interrupt to the task running; lead_min, the least the tail was ahead
    // when the renderer came to look (blocks); r_cut, blocks the load of core 1 ran in.
    bool hooked=false;volatile uint32_t eof_at=0;uint32_t wake_n=0,ewake_n=0,ewake_max=0,r_cut=0;int32_t lead_min=INT32_MAX;
    volatile bool awake=false;bool stopped=false;int64_t wake_at=0,staged_at=0;
    uint32_t wake_max=0,drops=0,after_link=0,svc_n=0;uint64_t svc_sum=0;int r_core=-1;
};
Stream s;
std::atomic<bool> render_quit{false},render_gone{false},render_ready{false};
WidthHist hist;

inline lcd_cam_dev_t* lcd(){return LCD_LL_GET_HW(0);}
inline uint16_t* block(int d){return r14lcd::block(d);}
inline void apply(const Chain::Patch* p,int n){for(int i=0;i<n;++i)r14lcd::link(p[i].desc,p[i].next);}
// What an engine call asks for, in its order: the fills, then the links. from: the fills
// before that one are stored already (the first fill of a hard stop, stop_first).
inline void apply(const r14stream::Ops& o,int from=0) {
    for(int i=from;i<o.fills;++i) {
        if(s.keep_idle && o.fill[i].desc>=r14lcd::kRing)continue;
        r14lcd::fill(o.fill[i].desc,uint16_t(o.fill[i].word|s.fill_or));
    }
    for(int i=0;i<o.patches;++i)r14lcd::link(o.patch[i].desc,o.patch[i].next);
}
inline void describe(int d,int next){r14lcd::describe(d,next);}
// With the lock held.
inline void flags_poll(){s.flags|=r14lcd::dma_events();s.lcd|=r14lcd::lcd_events();}
inline void counters_poll(){for(int i=0;i<3;++i)poll(s.cnt[i]);}
// With the lock held. d: the address read between t1 and t2. A new block: the slots the
// address allows (eof_window) against the block's time bound.
//   addr_n    blocks seen with a slot both agree on; addr_one of them: one slot only
//   addr_bad  blocks no slot fits for, an address that is no linked block, or a slot the
//             engine chain did not take (narrow); addr_first: the blocks linked at the first
//             of them. The design (2.7) makes this a fault of the engine; here ADDR and LIVE
//             end at the first one and every test that has the watch on fails by it.
//   off       the first slot both allow, counted from the first slot of the time bound;
//   top       the last one. While one chain plays every block has the same true offset, so
//             off_max above top_min says the stream and the timer moved against each other.
inline void addr_poll(int d,int64_t t1,int64_t t2) {
    if(!s.watch)return;
    if(d!=s.addr) {
        int64_t lo=0,hi=0;bool bad=false;
        if(s.engine?eof_window(s.e,d,s.addr_at,t2,lo,hi):eof_window(s.chain,d,s.addr_at,t2,lo,hi)) {
            const int64_t first=s.engine?s.e.block[d].lo:s.chain.block[d].lo;
            const int32_t off=int32_t(lo-first),top=int32_t(hi-first);
            ++s.addr_n;
            if(lo==hi)++s.addr_one;
            if(off<s.off_min)s.off_min=off;
            if(off>s.off_max)s.off_max=off;
            if(top<s.top_min)s.top_min=top;
            if(s.engine && s.narrow && !s.e.narrow(d,lo,hi))bad=true;
        } else bad=true;
        if(bad && !s.addr_bad++)s.addr_first=s.engine?s.e.blocks:s.chain.blocks;
        s.addr=d;
    }
    s.addr_at=t1;
}
// The address watch from now on; the statistics at zero. The address the register holds
// now is old (the last block of whatever played before): free_for keeps the service off
// that descriptor, so the first block of this run changes the address like every other.
void watch_on() {
    portENTER_CRITICAL(&lock);
    s.addr=r14lcd::eof_desc();s.addr_at=now_us();
    s.addr_n=s.addr_one=s.addr_bad=0;s.addr_first=0;s.off_min=INT32_MAX;s.off_max=INT32_MIN;s.top_min=INT32_MAX;s.watch=true;
    portEXIT_CRITICAL(&lock);
}
bool addr_fault(){portENTER_CRITICAL(&lock);const bool bad=s.watch && s.addr_bad;portEXIT_CRITICAL(&lock);return bad;}
// With the lock held: the block the service renders next. With the watch on it is never the
// descriptor the DMA named last (free_other, R14ProbeModel.h): a block that follows another
// has another descriptor anyway, and the first block of a chain now has too, so the address
// changes for every block that plays and each one is held against its time bound. Without
// the watch: free_block(), as build 13.
template<class C> inline int free_for(const C& c){return s.watch?free_other(c,s.addr):c.free_block();}

// The pulses of block `index` of the engine tests. Called by the service only.
//   G_DENSE  lane 1: 250 up.                      G_ONE  lane 1: 1..250 up.
//   G_FLIP   lane 1: 64..250, the direction turns with one chance in four (not in the first
//            block). 64 or more: the last fall of a block is then under 8 us before its end,
//            so a turn in the next block lies 8 us or more behind the block start.
//   G_SIX    every lane 250, all turning every 64 blocks.   G_FLAT  every lane 250 up.
//   G_MIX    lane a 249-a (six different counts, none a divisor of 1000), all turning
//            every 64 blocks.
void generate(uint64_t index,int32_t n[kLanes]) {
    for(int a=0;a<kLanes;++a)n[a]=0;
    if(s.gen==G_DENSE)n[kLane]=r14stream::kCap;
    else if(s.gen==G_ONE)n[kLane]=1+int32_t(s.rng.next()%250u);
    else if(s.gen==G_FLIP) {
        if(index && !(s.rng.next()&3u))s.sign=-s.sign;
        n[kLane]=s.sign*(64+int32_t(s.rng.next()%187u));
    } else {
        const int32_t sign=(s.gen!=G_FLAT && ((index>>6)&1))?-1:1;
        for(int a=0;a<kLanes;++a)n[a]=sign*(s.gen==G_MIX?r14stream::kCap-1-a:r14stream::kCap);
    }
}
// The gate line of the UNDER test, written into a rendered block. High where a change of
// the DIR of lane kLane would break the rule: while STEP is high, for hold after a fall and
// for setup before a rise (kGateSlack words less on each side, so a change the renderer
// places right at hold lies in 4 us of low gate), and in the first and last kGateWords
// words (what the buffer before or after holds is not known here).
void gate_write(uint16_t* b) {
    const uint16_t step=ERender::step_bit(kLane);
    const int after=r14stream::kDirHoldWords-kGateSlack,before=r14stream::kDirSetupWords-kGateSlack;
    int32_t low=s.gate_low;
    for(int i=0;i<kBlockSamples;++i) {
        if(b[i]&step){low=0;b[i]|=kGateBit;continue;}
        if(low<after)b[i]|=kGateBit;
        if(low<r14stream::kLongLow)++low;
    }
    s.gate_low=low;
    int32_t until=r14stream::kLongLow;
    for(int i=kBlockSamples;i--;) {
        if(b[i]&step){until=0;continue;}
        if(until<r14stream::kLongLow)++until;
        if(until<=before)b[i]|=kGateBit;
    }
    for(int i=0;i<kGateWords;++i){b[i]|=kGateBit;b[kBlockSamples-1-i]|=kGateBit;}
}

// The renderer of the engine tests, twice (build 16): from RAM, and from flash as build 15
// ran it (inside the service then). In RAM no word of it waits for the flash cache; the
// difference of the two is what the cache costs. ref: Renderer::render_ref.
IRAM_ATTR __attribute__((noinline,flatten)) uint16_t render_ram(uint16_t* b,const int32_t* n,uint16_t* pos,uint16_t* neg,bool ref) {
    return ref?s.r.render_ref(b,n,pos,neg):s.r.render(b,n,pos,neg);
}
__attribute__((noinline,flatten)) uint16_t render_flash(uint16_t* b,const int32_t* n,uint16_t* pos,uint16_t* neg,bool ref) {
    return ref?s.r.render_ref(b,n,pos,neg):s.r.render(b,n,pos,neg);
}
// The priority plan of core 1 (build 20; R14StreamEngine.cpp has the same): the highest
// level for the IPC task of the core and for a test's task that must cut into a render,
// the next for the render task, above every other task of the core.
constexpr UBaseType_t kAbovePrio=configMAX_PRIORITIES-1,kRenderPrio=configMAX_PRIORITIES-2,kRenderPrio19=ESP_TASK_TIMER_PRIO;
volatile uint32_t load_runs=0;         // the load of core 1 (RENDER): the times it ran, written by its task alone
// One block of the engine tests: chosen under the lock, rendered outside it, linked under
// the lock if the hand-off still stands (no hard stop, discard or reset since it was chosen,
// and blocks still asked for). Called by the one context that renders: the service on core 0
// or, with OPEN option 8, the render task on core 1. False: nothing to render.
// Option 16 is the control: the block is linked whatever happened, as build 15 did.
bool render_one(bool task) {
    r14stream::Ops ops;
    portENTER_CRITICAL(&lock);
    const int64_t t=now_us();
    if(s.open && s.engine && s.feed && !s.frozen && s.e.live){const int32_t lead=int32_t(s.e.ahead(t));if(lead<s.lead_min)s.lead_min=lead;}
    const bool need=s.open && s.engine && s.feed && !s.frozen && (s.e.live?s.e.ahead(t)<s.e.want():s.e.staged<s.e.want());
    const int d=need?free_for(s.e):-1;
    const uint64_t index=s.index;
    if(d>=0){if(s.hand.begin())s.r.restore(s.e.dir_planned);}
    else if(task)s.awake=false;
    portEXIT_CRITICAL(&lock);
    if(d<0)return false;
    int32_t n[kLanes];uint16_t pos[kLanes],neg[kLanes];
    generate(index,n);
    const uint16_t dir_was=s.r.dir_word();
    const bool mask=s.r_mask;const uint32_t hold=s.r_hold;
    if(hold)esp_cpu_intr_disable(hold);
    const uint32_t level=mask?portSET_INTERRUPT_MASK_FROM_ISR():0u;
    const uint32_t runs=load_runs;
    const uint32_t c0=cycles();
    const uint16_t dir=s.r_flash?render_flash(block(d),n,pos,neg,s.ref):render_ram(block(d),n,pos,neg,s.ref);      // the block is free: nothing reads it
    const uint32_t took=cycles()-c0;
    const bool cut=load_runs!=runs;
    if(mask)portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
    if(hold)esp_cpu_intr_enable(hold);
    if(s.fill_or)gate_write(block(d));
    portENTER_CRITICAL(&lock);
    if(cut)++s.r_cut;
    const bool stands=s.hand.end(s.feed && !s.frozen);
    if(stands || (s.options&kOptNoRecheck)) {
        const uint16_t before=s.e.dir_planned,bit=ERender::dir_bit(kLane);
        const int64_t now=now_us();
        describe(d,s.e.idle);
        if(s.e.link(now,d,pos,neg,dir,ops)) {
            apply(ops);
            ++s.index;s.made+=uint64_t(pos[kLane])+uint64_t(neg[kLane]);
            if(!(before&bit) && (dir&bit))++s.dir_rises;
            if(!s.e.live && s.e.staged==1)s.staged_at=now;
            if(s.stopped)++s.after_link;
        }
    } else ++s.drops;
    if(took>s.r_max)s.r_max=took;
    s.r_sum+=took;++s.r_n;
    if(dir!=dir_was){if(took>s.turn_max)s.turn_max=took;s.turn_sum+=took;++s.turn_n;}
    else if(took>s.plain_max)s.plain_max=took;
    if(took<s.r_min)s.r_min=took;
    if(s.r_bin){const uint32_t bin=took/s.r_bin;++s.r_hist[bin<uint32_t(kRenderBins)?bin:uint32_t(kRenderBins-1)];}
    if(s.r_limit && took>=s.r_limit) {
        if(s.r_evn<uint32_t(kRenderEvents))s.r_ev[s.r_evn++]=Stream::Over{uint32_t((t-s.opened)/1000),took};
        ++s.r_over;
    }
    if(s.index>=s.stop_index)s.feed=false;
    s.r_core=int(xPortGetCoreID());
    portEXIT_CRITICAL(&lock);
    return true;
}
// The renderer on core 1 (OPEN option 8): sleeps until blocks are wanted, renders until none
// is, sleeps again. It holds the lock to choose and to link only. The service on core 0
// wakes it when it finds blocks wanted; build 20 wakes it as well from the end-of-frame
// interrupt of the DMA, taken on core 1 (a block was just played to its end, one more is
// wanted), unless option 32 asks for the task of build 19. The interrupt is on in the
// engine tests only, and takes no lock.
volatile uint32_t eof_n=0,eof_busy=0,eof_first=0;      // taken; found the task at work; woke it alone and a block was rendered
bool eof_wake() {
    eof_n=eof_n+1;
    if(!s.engine || s.awake || !s.render_task){eof_busy=eof_busy+1;return false;}
    if(!s.eof_at)s.eof_at=uint32_t(now_us())|1u;
    BaseType_t woken=pdFALSE;
    vTaskNotifyGiveFromISR(s.render_task,&woken);
    return woken==pdTRUE;
}
void render_loop(void*) {
    s.hooked=!(s.options&kOptRender19) && r14lcd::eof_hook(eof_wake);      // installed on this task's core
    render_ready.store(true);
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(render_quit.load())break;
        portENTER_CRITICAL(&lock);
        const bool asked=s.wake_at!=0;
        if(s.wake_at){const uint32_t w=uint32_t(now_us()-s.wake_at);if(w>s.wake_max)s.wake_max=w;s.wake_at=0;++s.wake_n;}
        const uint32_t ea=s.eof_at;
        if(ea){const uint32_t w=(uint32_t(now_us())|1u)-ea;s.eof_at=0;if(w>s.ewake_max)s.ewake_max=w;++s.ewake_n;}
        s.awake=true;
        portEXIT_CRITICAL(&lock);
        bool any=false;
        while(render_one(true))any=true;
        if(ea && !asked && any)eof_first=eof_first+1;
    }
    render_gone.store(true);
    vTaskDelete(nullptr);
}
// The engine's half of the service: entered with the lock held, leaves without it.
// Renderer on core 0: two blocks at most a call, and a staged chain is entered only by a call
// that rendered nothing (R14StreamModel.h, enter). Renderer on core 1: the service wakes it
// and enters a staged chain kEditLeadUs or more after its first block was complete.
void service_engine(int64_t t1,int64_t t2) {
    r14stream::Patch q;r14stream::Ops ops{};
    if(s.gen==G_DENSE || s.gen==G_ONE) {
        // One direction only: the pad counter against the signed bracket of the chain.
        int64_t lo[kLanes],hi[kLanes],unused[kLanes];
        s.e.bounds(t1,lo,unused);s.e.bounds(t2,unused,hi);
        const int64_t count=int64_t(s.cnt[0].total);
        if(count<lo[kLane] || count>hi[kLane])++s.live_bad;
    }
    if(s.e.maintain(t2,&q))r14lcd::link(q.desc,q.next);
    if(s.render_task) {
        const int64_t t=now_us();
        const bool wake=!s.awake && s.feed && (s.e.live?s.e.ahead(t)<s.e.want():s.e.staged<s.e.want());
        if(wake && !s.wake_at)s.wake_at=t;
        if(!s.e.live && s.e.staged && (!s.feed || s.e.staged>=s.e.want()) && t-s.staged_at>=r14stream::kEditLeadUs && s.e.enter(t,ops))apply(ops);
        portEXIT_CRITICAL(&lock);
        if(wake)xTaskNotifyGive(s.render_task);
        return;
    }
    portEXIT_CRITICAL(&lock);
    bool rendered=false;
    for(int k=0;k<2 && render_one(false);++k)rendered=true;
    portENTER_CRITICAL(&lock);
    if(!rendered && !s.e.live && s.e.staged && (!s.feed || s.e.staged>=s.e.want()) && s.e.enter(now_us(),ops))apply(ops);
    portEXIT_CRITICAL(&lock);
}

// Every 250 us, in the esp_timer task. A flash write holds it up for as long as the write
// takes: the stream then falls into the idle block by itself and is entered again later.
void service_body() {
    Chain::Patch p[4];
    portENTER_CRITICAL(&lock);
    if(!s.open){portEXIT_CRITICAL(&lock);return;}
    const int64_t t1=now_us();
    const int at=s.watch?r14lcd::eof_desc():-1;
    counters_poll();flags_poll();
    const int64_t t2=now_us();
    if(s.frozen){portEXIT_CRITICAL(&lock);return;}
    addr_poll(at,t1,t2);
    if(s.engine){service_engine(t1,t2);return;}
    if(!s.manual) {
        // The stream against the timer: a counter between the blocks surely over when the
        // read began and the blocks possibly begun when it ended.
        uint64_t lo[kPads],hi[kPads],unused[kPads];
        s.chain.bounds(t1,lo,unused);s.chain.bounds(t2,unused,hi);
        if(s.cnt[0].total<lo[0] || s.cnt[0].total>hi[0] || s.cnt[1].total<lo[1] || s.cnt[1].total>hi[1])++s.live_bad;
    }
    apply(p,s.chain.maintain(t2,p));
    portEXIT_CRITICAL(&lock);
    for(int k=0;k<2;++k) {
        portENTER_CRITICAL(&lock);
        const int64_t t=now_us();
        const bool need=s.feed && !s.frozen && (s.chain.live?s.chain.ahead(t)<s.chain.want():s.chain.staged<s.chain.want());
        const int d=need?free_for(s.chain):-1;
        const uint64_t index=s.index;
        portEXIT_CRITICAL(&lock);
        if(d<0)break;
        uint32_t counts[kPads];
        render(block(d),s.pattern,uint32_t(index),s.pad_mask,s.rng,counts);      // the block is free: nothing reads it
        portENTER_CRITICAL(&lock);
        describe(d,s.chain.idle);
        apply(p,s.chain.link(now_us(),d,counts,p));
        ++s.index;s.made+=counts[0];
        if(s.index>=s.stop_index || s.made>=s.target)s.feed=false;
        portEXIT_CRITICAL(&lock);
    }
    portENTER_CRITICAL(&lock);
    if(!s.frozen && !s.manual && !s.chain.live && s.chain.staged && (!s.feed || s.chain.staged>=s.chain.want()))
        apply(p,s.chain.enter(now_us(),p));
    portEXIT_CRITICAL(&lock);
}
// svc_max: the longest call, in CPU cycles (what interrupted it included). Only this task
// writes it; the probe task cannot run while this one does (same core, lower priority).
// The gaps and the chain ends of build 16 are counted here too: this call against the one
// before it. A chain end found while the renderer is fed is one nobody asked for (the end
// of a segment or of a test comes with the feed off).
void service(void*) {
    const uint32_t c0=cycles();
    const int64_t at=now_us();
    const bool fed=s.feed,writing=s.writing;
    const uint32_t ends=s.engine?s.e.missed:s.chain.missed,gap=s.svc_at?uint32_t(at-s.svc_at):0u;
    s.svc_at=at;
    service_body();
    const uint32_t took=cycles()-c0;
    if(took>s.svc_max)s.svc_max=took;
    const bool late=gap>=kGapLongUs;
    if(gap>s.gap_max)s.gap_max=gap;
    if(late){++s.gap_long;if(writing)++s.gap_write;}
    const uint32_t ended=(s.engine?s.e.missed:s.chain.missed)-ends;
    if(fed && ended<16u){s.ends_fed+=ended;if(late)s.ends_gap+=ended;if(late && writing)s.ends_write+=ended;}
    s.svc_sum+=took;++s.svc_n;
    if(!s.svc_task)s.svc_task=xTaskGetCurrentTaskHandle();
}

struct Snap {uint64_t cnt[3],linked[kPads],blocks;uint32_t entries,missed,live_bad,flags,lcd;};
Snap snap() {
    Snap x;
    portENTER_CRITICAL(&lock);
    counters_poll();flags_poll();
    for(int i=0;i<3;++i)x.cnt[i]=s.cnt[i].total;
    for(int i=0;i<kPads;++i)x.linked[i]=s.chain.linked[i];
    x.blocks=s.chain.blocks;x.entries=s.chain.entries;x.missed=s.chain.missed;x.live_bad=s.live_bad;x.flags=s.flags;x.lcd=s.lcd;
    portEXIT_CRITICAL(&lock);
    return x;
}
// The renderer stops; what is staged is entered and plays out. False: not quiet in time.
// The chain ends that the stream had counted at the instant its feed was cut: every one of
// those is unplanned. The drain then adds exactly one, the planned end.
uint32_t drain_missed=0;
bool drain(int ms) {
    portENTER_CRITICAL(&lock);s.feed=false;drain_missed=s.engine?s.e.missed:s.chain.missed;portEXIT_CRITICAL(&lock);
    for(int i=0;i<ms;++i) {
        portENTER_CRITICAL(&lock);
        const bool quiet=s.engine?(s.e.quiet(now_us()) && s.e.restore<0):(s.chain.quiet(now_us()) && s.chain.restore<0);
        portEXIT_CRITICAL(&lock);
        if(quiet){vTaskDelay(pdMS_TO_TICKS(3));return true;}
        vTaskDelay(1);
    }
    return false;
}
void feed(Pattern pattern,uint32_t seed,uint32_t pad_mask,uint64_t target,uint64_t blocks) {
    portENTER_CRITICAL(&lock);
    s.pattern=pattern;s.rng=Rng(seed);s.pad_mask=pad_mask;s.index=0;s.made=0;s.target=target;s.stop_index=blocks;s.feed=true;
    portEXIT_CRITICAL(&lock);
}
// Descriptors as at rest, DMA and LCD started on idle X, both chains and the counters at
// zero, the address watch off. The idle buffers hold the gate line alone (UNDER) or nothing.
// No block is asked for and none is being rendered: until feed is set again the renderer
// touches neither a buffer nor its lanes, whichever core it runs on.
void park() {
    portENTER_CRITICAL(&lock);s.feed=false;s.hand.cut();portEXIT_CRITICAL(&lock);
    for(;;) {
        portENTER_CRITICAL(&lock);const bool busy=s.hand.busy;portEXIT_CRITICAL(&lock);
        if(!busy)return;
        vTaskDelay(1);
    }
}
void stream_start() {
    park();
    portENTER_CRITICAL(&lock);s.frozen=true;s.feed=false;s.watch=false;portEXIT_CRITICAL(&lock);
    r14lcd::start(s.fill_or);
    portENTER_CRITICAL(&lock);
    const int64_t t=now_us();
    r14lcd::go();
    s.chain.reset(t,s.guard,kSettleUs,s.words/2);
    s.e.reset(t,s.guard,kSettleUs,0);s.r.reset(0);s.hand.cut();s.hand.fresh();s.sign=1;s.gate_low=r14stream::kLongLow;
    for(int i=0;i<3;++i)if(s.cnt[i].hw>=0){s.cnt[i].last=raw(s.cnt[i].hw);s.cnt[i].total=0;}
    s.flags=0;s.lcd=0;s.live_bad=0;s.manual=false;s.frozen=false;s.opened=t;
    s.dir_rises=0;s.r_sum=0;s.r_max=0;s.r_n=0;s.svc_max=0;
    s.turn_sum=0;s.turn_max=0;s.turn_n=0;s.plain_max=0;s.r_over=0;
    s.r_min=UINT32_MAX;s.r_evn=0;for(int i=0;i<kRenderBins;++i)s.r_hist[i]=0;
    s.svc_at=0;s.gap_max=0;s.gap_long=0;s.gap_write=0;s.ends_fed=0;s.ends_gap=0;s.ends_write=0;
    s.stopped=false;s.wake_at=0;s.staged_at=0;s.wake_max=0;s.drops=0;s.after_link=0;s.svc_n=0;s.svc_sum=0;s.r_core=-1;
    s.eof_at=0;s.wake_n=0;s.ewake_n=0;s.ewake_max=0;s.r_cut=0;s.lead_min=INT32_MAX;eof_n=0;eof_busy=0;eof_first=0;
    portEXIT_CRITICAL(&lock);
}
void stream_close() {
    park();
    if(s.timer){esp_timer_stop(s.timer);esp_timer_delete(s.timer);s.timer=nullptr;}
    portENTER_CRITICAL(&lock);s.open=false;s.feed=false;s.watch=false;s.engine=false;portEXIT_CRITICAL(&lock);
    if(s.hooked)r14lcd::eof_irq(false);
    if(s.render_task) {
        render_quit.store(true);xTaskNotifyGive(s.render_task);
        while(!render_gone.load())vTaskDelay(1);
        s.render_task=nullptr;
    }
    s.hooked=false;
    r14_stream_settings_hold(false);   // settings writes again
    r14lcd::halt();
    // Not driven from here on; the pulls are set last (deleting a counter turns them off).
    for(int pad=0;pad<kPads;++pad)gpio_set_direction(gpio_num_t(kPadGpio[pad]),GPIO_MODE_DISABLE);
    r14lcd::release();
    for(int i=0;i<3;++i)counter_close(s.cnt[i]);
    for(int pad=0;pad<kPads;++pad)pad_release(kPadGpio[pad]);
}
// 0: open. Else the step that failed; everything is taken down again.
int stream_open(uint32_t options,int32_t guard,int words) {
    s.options=options;s.guard=guard;s.words=words;
    s.engine=false;s.narrow=false;s.keep_idle=false;s.fill_or=0;s.svc_task=nullptr;s.hooked=false;
    // No settings write while the stream is open (design 4.7): one under way ends first.
    if(!r14_stream_settings_hold(true))return 11;
    for(int pad=0;pad<kPads;++pad)pad_drive(kPadGpio[pad]);
    if(!counter_open(s.cnt[0],kPadGpio[0],0,0))return 2;
    if(!counter_open(s.cnt[1],kPadGpio[1],0,1u<<s.cnt[0].hw))return 3;
    if(!counter_open(s.cnt[2],kPadGpio[0],900,(1u<<s.cnt[0].hw)|(1u<<s.cnt[1].hw)))return 4;
    const int step=r14lcd::open(words,options&kOptLcd);      // 1 memory, 5..7 the DMA channel
    if(step)return step;
    stream_start();
    if(options&kOptCore1) {
        // Build 20: above every task of core 1 but its IPC task (kRenderPrio). Option 32: the
        // priority of the esp_timer task it takes the work from, as build 19 had it.
        render_quit.store(false);render_gone.store(false);render_ready.store(false);
        if(xTaskCreatePinnedToCore(render_loop,"r14render",4096,nullptr,(options&kOptRender19)?kRenderPrio19:kRenderPrio,&s.render_task,1)!=pdPASS){s.render_task=nullptr;return 10;}
        for(int i=0;i<100 && !render_ready.load();++i)vTaskDelay(1);
        if(!render_ready.load() || (!(options&kOptRender19) && !s.hooked))return 12;
    }
    for(int pad=0;pad<kPads;++pad)r14lcd::route(kPadGpio[pad],pad);
    esp_timer_create_args_t timer={};timer.callback=service;timer.name="r14probe";timer.skip_unhandled_events=true;
    if(esp_timer_create(&timer,&s.timer)!=ESP_OK){s.timer=nullptr;return 8;}
    portENTER_CRITICAL(&lock);s.open=true;portEXIT_CRITICAL(&lock);
    if(esp_timer_start_periodic(s.timer,250)!=ESP_OK)return 9;
    return 0;
}
// The engine tests: the chain and the renderer of the stream engine on the same transport.
// Pad 0 shows STEP of lane kLane, pad 1 its DIR, pad 2 the gate line.
void engine_on(Gen gen,uint32_t seed,bool narrow,bool gate,bool keep_idle) {
    park();
    portENTER_CRITICAL(&lock);
    s.frozen=true;s.feed=false;
    s.engine=true;s.gen=gen;s.rng=Rng(seed);s.narrow=narrow;s.keep_idle=keep_idle;s.fill_or=gate?kGateBit:0;
    s.index=0;s.made=0;s.stop_index=UINT64_MAX;
    portEXIT_CRITICAL(&lock);
    r14lcd::route(kPadGpio[0],kLane);r14lcd::route(kPadGpio[1],kLanes+kLane);r14lcd::route(kPadGpio[2],12);
    stream_start();
    if(s.hooked)r14lcd::eof_irq(true);
}
void engine_off() {
    if(s.hooked)r14lcd::eof_irq(false);
    park();
    portENTER_CRITICAL(&lock);
    s.frozen=true;s.feed=false;s.engine=false;s.narrow=false;s.keep_idle=false;s.fill_or=0;s.ref=false;s.r_limit=0;s.six=false;
    s.r_flash=false;s.r_mask=false;s.r_bin=0;s.r_hold=0;
    portEXIT_CRITICAL(&lock);
    stream_start();
    for(int pad=0;pad<kPads;++pad)r14lcd::route(kPadGpio[pad],pad);
}
// " addr_n=.. addr_one=.. addr_bad=.. addr_miss=.. addr_first=.. off_min=.. off_max=.. top_min=..
// eof=<option 1>" of a result line; blocks: the blocks linked while the watch was on.
//   ok       blocks were seen, none disagreed, and the stream is open with the end-of-frame flag
//   covered  addr_miss, the blocks whose address no read of the service showed, is no more
//            than one block in kAddrMissPer (addr_covered, R14ProbeModel.h)
//   steady   off_max is not above top_min (means something for one chain only)
struct AddrSum {bool ok,covered,steady;};
AddrSum addr_text(char* out,size_t size,uint64_t blocks) {
    portENTER_CRITICAL(&lock);
    const uint32_t n=s.addr_n,one=s.addr_one,bad=s.addr_bad;const int32_t lo=n?s.off_min:0,hi=n?s.off_max:0,top=n?s.top_min:0;const uint64_t first=s.addr_first;
    portEXIT_CRITICAL(&lock);
    const bool eof=(s.options&r14lcd::kEof)!=0;
    const uint64_t miss=blocks>n?blocks-n:0;
    snprintf(out,size," addr_n=%lu addr_one=%lu addr_bad=%lu addr_miss=%llu addr_first=%llu off_min=%ld off_max=%ld top_min=%ld eof=%d",(unsigned long)n,(unsigned long)one,(unsigned long)bad,
        (unsigned long long)miss,(unsigned long long)first,(long)lo,(long)hi,(long)top,eof?1:0);
    return AddrSum{n && !bad && eof,addr_covered(n,blocks),hi<=top};
}
int pad_levels(){int v=0;for(int pad=0;pad<kPads;++pad)v|=gpio_get_level(gpio_num_t(kPadGpio[pad]))<<pad;return v;}

void test_open(const Command& c) {
    const int step=stream_open(c.a[0],int32_t(c.a[1]),int(c.a[2]));
    if(step) {
        stream_close();
        finish("PRB:OPEN ok=0 step=%d free=%u largest=%u",step,unsigned(heap_caps_get_free_size(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL)),
               unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL)));
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    const Snap x=snap();
    const bool ok=!x.cnt[0] && !x.cnt[1] && !x.cnt[2] && !pad_levels();
    finish("PRB:OPEN ok=%d step=0 options=%lu guard=%ld want=%d ch=%d units=%d,%d,%d cnt0=%llu cnt1=%llu filt=%llu lvl=%d dma=0x%lx udf=0x%lx lcd=0x%lx words=%d byte=%lu",
        ok?1:0,(unsigned long)s.options,(long)s.guard,s.chain.want(),r14lcd::hw.ch,s.cnt[0].hw,s.cnt[1].hw,s.cnt[2].hw,
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],pad_levels(),(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,
        s.words,(unsigned long)r14lcd::byte_order());
}
void test_close() {
    stream_close();
    finish("PRB:CLOSE ok=1 lvl=%d",pad_levels());
}

// Step 1 (and 6 with a load mask): pseudo-random pulses, the counters against the rendered
// count at every pause. load: 1 = a settings-store write every 500 ms, 2 = console output,
// 4 = the host says it loads the Ethernet (recorded only).
void test_run(const Command& c) {
    const int64_t t0=now_us();
    stream_start();
    // Build 20: settings writes are refused while a stream is open. This test is what a
    // write does to the stream, so its writes pass the gate.
    if(c.a[2]&1)r14_stream_settings_bypass(true);
    nvs_handle_t store=0;bool nvs=(c.a[2]&1) && nvs_open("r14probe",NVS_READWRITE,&store)==ESP_OK;
    uint32_t pauses=0,bad=0,bad_at=0,writes=0,lines=0;int64_t d0=0,d1=0,df=0;
    uint64_t blocks=0;int64_t load_at=t0,line_at=t0;bool late=false;
    // The settings-store writes (build 16): how long each took in this task; the longest
    // kRunTop with their numbers, the longest first.
    uint32_t w_max=0,w_long=0,top_us[kRunTop]={},top_i[kRunTop]={};uint64_t w_sum=0;
    Snap x=snap();
    portENTER_CRITICAL(&lock);
    s.pattern=RANDOM;s.pad_mask=c.a[3];s.rng=Rng(c.a[0]);s.index=0;s.made=0;s.target=c.pulses;
    portEXIT_CRITICAL(&lock);
    for(;;) {
        // The next segment: c.a[1] blocks, or what is left of the pulses.
        portENTER_CRITICAL(&lock);
        const bool more=s.made<c.pulses && !stop.load();
        if(more){s.stop_index=s.index+c.a[1];s.feed=true;}
        portEXIT_CRITICAL(&lock);
        if(!more)break;
        for(;;) {
            portENTER_CRITICAL(&lock);const bool on=s.feed;blocks=s.index;portEXIT_CRITICAL(&lock);
            if(!on || stop.load())break;
            const int64_t t=now_us();
            if(nvs && t-load_at>=500000) {
                load_at=t;
                portENTER_CRITICAL(&lock);s.writing=true;portEXIT_CRITICAL(&lock);
                const int64_t w0=now_us();
                nvs_set_u32(store,"n",++writes);nvs_commit(store);
                const uint32_t w=uint32_t(now_us()-w0);
                portENTER_CRITICAL(&lock);s.writing=false;portEXIT_CRITICAL(&lock);
                w_sum+=w;
                if(w>w_max)w_max=w;
                if(w>=kGapLongUs)++w_long;
                int k=kRunTop;
                for(;k>0 && top_us[k-1]<w;--k)if(k<kRunTop){top_us[k]=top_us[k-1];top_i[k]=top_i[k-1];}
                if(k<kRunTop){top_us[k]=w;top_i[k]=writes;}
            }
            if((c.a[2]&2) && t-line_at>=20000){line_at=t;++lines;say("PRB:LOAD %0200lu",(unsigned long)lines);}
            done=uint32_t(blocks);
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        if(!drain(200))late=true;
        x=snap();++pauses;
        if(x.cnt[0]!=x.linked[0] || x.cnt[1]!=x.linked[1] || x.cnt[2]!=x.linked[0]) {
            if(!bad){bad_at=pauses;d0=int64_t(x.cnt[0]-x.linked[0]);d1=int64_t(x.cnt[1]-x.linked[1]);df=int64_t(x.cnt[2]-x.linked[0]);}
            ++bad;
        }
        if(stop.load())break;
    }
    if(nvs)nvs_close(store);
    r14_stream_settings_bypass(false);
    // The chain ends (build 16). One entry for every segment is the plan: entries above the
    // pauses are chains that ran out while the renderer was fed, each a silence nobody asked
    // for (the counts stay exact). Reported as unplanned; the verdict takes them only when
    // every one was found by the service call behind a gap in a settings-store write
    // (in_write; design 4.7: a flash write holds the service, the stream falls into the idle
    // buffer). So without load 1 any such end fails the run.
    portENTER_CRITICAL(&lock);
    const uint32_t gap_max=s.gap_max,gap_long=s.gap_long,gap_write=s.gap_write,ends_fed=s.ends_fed,ends_gap=s.ends_gap,ends_write=s.ends_write;
    portEXIT_CRITICAL(&lock);
    const uint32_t unplanned=x.entries>pauses?x.entries-pauses:0u;
    const bool chain_ok=x.entries>=pauses && unplanned==ends_fed && unplanned==ends_write;
    char top[160];int at=0;top[0]=0;
    for(int k=0;k<kRunTop && top_us[k] && at<int(sizeof(top))-24;++k)at+=snprintf(top+at,sizeof(top)-size_t(at),"%s%lu:%lu",k?",":"",(unsigned long)top_i[k],(unsigned long)top_us[k]);
    say("PRB:RUNX seed=%lu pauses=%lu entries=%lu unplanned=%lu fed_ends=%lu in_gap=%lu in_write=%lu gap_us=%lu gap_max=%lu gaps=%lu gaps_write=%lu nvs=%lu nvs_max=%lu nvs_avg=%lu nvs_long=%lu top=%s",
        (unsigned long)c.a[0],(unsigned long)pauses,(unsigned long)x.entries,(unsigned long)unplanned,(unsigned long)ends_fed,(unsigned long)ends_gap,(unsigned long)ends_write,
        (unsigned long)kGapLongUs,(unsigned long)gap_max,(unsigned long)gap_long,(unsigned long)gap_write,(unsigned long)writes,(unsigned long)w_max,
        (unsigned long)(writes?uint32_t(w_sum/writes):0u),(unsigned long)w_long,at?top:"none");
    const bool ok=!bad && !late && !x.live_bad && !stop.load() && x.linked[0]>=c.pulses && chain_ok;
    finish("PRB:RUN ok=%d seed=%lu pulses=%llu blocks=%llu lnk0=%llu lnk1=%llu cnt0=%llu cnt1=%llu filt=%llu pauses=%lu bad=%lu bad_at=%lu d0=%lld d1=%lld df=%lld"
        " entries=%lu missed=%lu unplanned=%lu in_write=%lu live_bad=%lu late=%d dma=0x%lx udf=0x%lx lcd=0x%lx load=%lu nvs=%lu lines=%lu us=%lld aborted=%d",
        ok?1:0,(unsigned long)c.a[0],(unsigned long long)c.pulses,(unsigned long long)x.blocks,(unsigned long long)x.linked[0],(unsigned long long)x.linked[1],
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],(unsigned long)pauses,(unsigned long)bad,(unsigned long)bad_at,
        (long long)d0,(long long)d1,(long long)df,(unsigned long)x.entries,(unsigned long)x.missed,(unsigned long)unplanned,(unsigned long)ends_write,(unsigned long)x.live_bad,late?1:0,
        (unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,(unsigned long)c.a[2],(unsigned long)writes,(unsigned long)lines,(long long)(now_us()-t0),stop.load()?1:0);
}

// Step 2: widths of the highs and lows of one pad, read from the capture registers as fast
// as this task can. mode 1 plays the seam pattern (few pulses, one at each side of a seam),
// mode 2 the dense one (500 kpps: every low is 1.0 us, so a repeated low sample shows).
void test_width(const Command& c) {
    Capture cap;
    if(!capture_open(cap,kPadGpio[c.a[1]])){capture_close(cap);finish("PRB:WIDTH ok=0 capture=0");return;}
    stream_start();
    portENTER_CRITICAL(&lock);hist=WidthHist();portEXIT_CRITICAL(&lock);
    WidthHist h;
    feed(c.a[0]==kWidthSeam?SEAM:c.a[0]==kWidthDense?DENSE:RANDOM,c.a[2],7,UINT64_MAX,UINT64_MAX);
    const int64_t t0=now_us(),end=t0+int64_t(c.a[3])*1000;
    uint32_t last_rise=cap_rise(),last_fall=cap_fall();
    // A width is taken only once both registers hold an edge of this test: the first rise
    // against the fall left by the test before is no width.
    const uint32_t stale_rise=last_rise,stale_fall=last_fall;bool fresh=false;
    of=c.a[3];
    for(int64_t t=t0;t<end && !stop.load();t=now_us()) {
        // 20 ms of reading, then a tick for the tasks below this one.
        while(now_us()-t<20000) {
            for(int i=0;i<64;++i) {
                const uint32_t r1=cap_rise(),f1=cap_fall(),r2=cap_rise(),f2=cap_fall();
                if(r1!=r2 || f1!=f2){h.add(0,0,cap.tps,0);continue;}
                if(r1==last_rise && f1==last_fall)continue;
                last_rise=r1;last_fall=f1;
                if(!fresh){if(r1==stale_rise || f1==stale_fall)continue;fresh=true;}
                uint32_t ticks=0;const int kind=WidthHist::reading(r1,f1,r2,f2,ticks);
                if(kind)h.add(kind,ticks,cap.tps,3);
            }
        }
        done=uint32_t((t-t0)/1000);
        vTaskDelay(1);
    }
    const bool quiet=drain(200);
    const Snap x=snap();
    const uint32_t tps=cap.tps;
    capture_close(cap);
    portENTER_CRITICAL(&lock);hist=h;portEXIT_CRITICAL(&lock);
    const int hmin=WidthHist::lowest(h.high),hmax=WidthHist::highest(h.high),lmin=WidthHist::lowest(h.low),lmax=WidthHist::highest(h.low);
    // The widths the pattern may show: width_ok (R14ProbeModel.h).
    const bool ok=width_ok(int(c.a[0]),h) && quiet && !x.live_bad &&
        x.cnt[0]==x.linked[0] && x.cnt[1]==x.linked[1] && !stop.load();
    finish("PRB:WIDTH ok=%d mode=%lu pad=%lu seed=%lu n=%lu off=%lu short=%lu torn=%lu hmin=%d hmax=%d lmin=%d lmax=%d tps=%lu lnk0=%llu cnt0=%llu cnt1=%llu lnk1=%llu live_bad=%lu dma=0x%lx udf=0x%lx ms=%lld aborted=%d",
        ok?1:0,(unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long)c.a[2],(unsigned long)h.n,(unsigned long)h.off,(unsigned long)h.shorts,(unsigned long)h.torn,
        hmin,hmax,lmin,lmax,(unsigned long)tps,(unsigned long long)x.linked[0],(unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.linked[1],
        (unsigned long)x.live_bad,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(long long)((now_us()-t0)/1000),stop.load()?1:0);
}

// A chain of n blocks made by this task (the service does not feed): staged and entered in
// one go. first: descriptor of block 0; lo, hi: the slots it may play in. With the lock held.
// Block 0 carries one pulse on pad 1 at its first sample (the marker); the others are as
// `dense` says: 250 pulses on pad 0, or empty.
int manual_chain(int n,bool dense,int* ids,int64_t& entered) {
    Chain::Patch p[4];int made=0;
    for(int i=0;i<n;++i) {
        const int d=s.chain.free_block();
        if(d<0)break;
        uint32_t counts[kPads]={0,0,0};Rng unused(1);
        if(dense)render(block(d),DENSE,0,1,unused,counts);
        else std::memset(block(d),0,size_t(s.words)*sizeof(uint16_t));
        if(!i){put_high(block(d),0,2,1);counts[1]=1;block(d)[2]&=uint16_t(~pad_bits(1));}
        describe(d,s.chain.idle);
        apply(p,s.chain.link(now_us(),d,counts,p));
        ids[made++]=d;
    }
    entered=now_us();
    if(!s.chain.enter(entered,p))return 0;
    apply(p,1);
    return made;
}
// Counters and chain agree again after a test that put unbooked pulses out or cut blocks off.
void resync() {
    portENTER_CRITICAL(&lock);
    counters_poll();
    s.cnt[0].total=s.cnt[2].total=s.chain.linked[0];s.cnt[1].total=s.chain.linked[1];
    portEXIT_CRITICAL(&lock);
}

// Step 3. Per repetition a chain of want() empty blocks is entered; the marker pulse of its
// first block fixes the block times on the pins to about a microsecond. Measured:
//   ent   us from the write of the idle block's link to the marker: when the link is read.
//   eof   (option 1 only) us from the end-of-frame flag of the first block to the end of
//         that block on the pin: how far the DMA reads ahead.
//   edit  eight pulses are written into the last block `lead` us before it starts; how many
//         come out (full = 8, none = 0, part = else), per lead in kLead: the three lists of
//         the result line are in the order 450,400,350,300,250,200,150,100,75,50,40,30,20,15,10,5 us.
//         act: the lead the write really had (target minus the time after the write).
void test_lead(const Command& c) {
    stream_start();
    portENTER_CRITICAL(&lock);s.manual=true;portEXIT_CRITICAL(&lock);
    uint32_t full[kLeads]={},none[kLeads]={},part[kLeads]={},lost=0,eof_n=0,eof_other=0,reps=0;
    int32_t ent_min=INT32_MAX,ent_max=INT32_MIN,eof_min=INT32_MAX,eof_max=INT32_MIN,act_min=INT32_MAX,act_max=INT32_MIN;
    const int n=s.chain.want();
    const int32_t us=s.chain.block_us;      // 500, or 250 / 1000 with blocks of 500 / 2000 words (build 14)
    of=c.a[0]*kLeads;
    for(uint32_t rep=0;rep<c.a[0]*kLeads && !stop.load();++rep) {
        const int li=int(rep%kLeads);
        if(!drain(100)){++lost;continue;}
        int ids[kRing];int64_t entered=0,marker=0,written=0,eof_at=0;int eof_d=-1;
        portENTER_CRITICAL(&lock);
        counters_poll();
        const uint64_t c0=s.cnt[0].total;
        const int made=manual_chain(n,false,ids,entered);
        const int mark0=raw(s.cnt[1].hw);
        portEXIT_CRITICAL(&lock);
        if(made!=n){++lost;continue;}
        // The marker: interrupts off from the entry on, so its time is good to the loop.
        portENTER_CRITICAL(&lock);
        const int64_t limit=entered+s.guard+3*us;
        for(int64_t t=now_us();t<limit;t=now_us())if(raw(s.cnt[1].hw)!=mark0){marker=t;break;}
        if(marker) {
            r14lcd::eof_clear();
            const int64_t target=marker+int64_t(n-1)*us,at=target-kLead[li];
            for(int64_t t=now_us();t<at;t=now_us()) {
                if(!eof_at && r14lcd::eof_event()){eof_at=t;eof_d=r14lcd::eof_desc();}
            }
            uint16_t* b=block(ids[n-1]);
            for(int i=0;i<8;++i)put_high(b,i*kPulseSamples,2,0);
            written=now_us();
            const int32_t actual=int32_t(target-written);
            if(actual<act_min)act_min=actual;
            if(actual>act_max)act_max=actual;
        }
        portEXIT_CRITICAL(&lock);
        if(!marker){++lost;continue;}
        const int32_t ent=int32_t(marker-entered);
        if(ent<ent_min)ent_min=ent;
        if(ent>ent_max)ent_max=ent;
        if(eof_at) {
            if(eof_d==ids[0]) {
                const int32_t ahead=int32_t(marker+us-eof_at);++eof_n;
                if(ahead<eof_min)eof_min=ahead;
                if(ahead>eof_max)eof_max=ahead;
            } else ++eof_other;
        }
        if(!drain(100)){++lost;continue;}
        portENTER_CRITICAL(&lock);counters_poll();const uint64_t seen=s.cnt[0].total-c0;portEXIT_CRITICAL(&lock);
        if(seen==8)++full[li];else if(!seen)++none[li];else ++part[li];
        resync();
        ++reps;done=rep;
    }
    drain(100);resync();
    const Snap x=snap();
    portENTER_CRITICAL(&lock);s.manual=false;portEXIT_CRITICAL(&lock);
    char table[330];int at=0;      // at most 3 x (6 + 16 x 6) characters
    for(int k=0;k<3;++k) {
        const uint32_t* v=k==0?full:k==1?none:part;
        at+=snprintf(table+at,sizeof(table)-size_t(at),"%s",k==0?" full=":k==1?" none=":" part=");
        for(int i=0;i<kLeads;++i)at+=snprintf(table+at,sizeof(table)-size_t(at),i?",%lu":"%lu",(unsigned long)v[i]);
    }
    finish("PRB:LEAD ok=%d reps=%lu lost=%lu n=%d guard=%ld ent_min=%ld ent_max=%ld eof_n=%lu eof_other=%lu eof_min=%ld eof_max=%ld act_min=%ld act_max=%ld"
        "%s dma=0x%lx udf=0x%lx words=%d aborted=%d",
        reps && !lost && ent_max<=s.guard+us && !stop.load()?1:0,(unsigned long)reps,(unsigned long)lost,n,(long)s.guard,(long)(reps?ent_min:0),(long)(reps?ent_max:0),
        (unsigned long)eof_n,(unsigned long)eof_other,(long)(eof_n?eof_min:0),(long)(eof_n?eof_max:0),(long)(reps?act_min:0),(long)(reps?act_max:0),
        table,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),s.words,stop.load()?1:0);
}

// Step 4, first half: the renderer is held up while random pulses stream. mode 0: the
// service does nothing but read the counters; mode 1: interrupts off on this core.
void test_stall(const Command& c) {
    stream_start();
    feed(RANDOM,0x51a11u,7,UINT64_MAX,UINT64_MAX);
    for(int i=0;i<50 && !stop.load();++i)vTaskDelay(1);
    const Snap a=snap();
    const int64_t t0=now_us(),end=t0+int64_t(c.a[0])*1000;
    if(c.a[1]) {
        portENTER_CRITICAL(&lock);
        for(int64_t t=t0;t<end;t=now_us()){counters_poll();esp_rom_delay_us(50);}
        portEXIT_CRITICAL(&lock);
    } else {
        portENTER_CRITICAL(&lock);s.frozen=true;portEXIT_CRITICAL(&lock);
        while(now_us()<end)vTaskDelay(1);
        portENTER_CRITICAL(&lock);s.frozen=false;portEXIT_CRITICAL(&lock);
    }
    const Snap b=snap();
    for(int i=0;i<50 && !stop.load();++i)vTaskDelay(1);
    const bool quiet=drain(200);
    const Snap x=snap();
    // during: pulses that came out while the renderer stood; at most what was linked ahead.
    const bool ok=quiet && x.cnt[0]==x.linked[0] && x.cnt[1]==x.linked[1] && x.cnt[2]==x.linked[0] && b.cnt[0]<=b.linked[0] && b.cnt[1]<=b.linked[1] && !stop.load();
    finish("PRB:STALL ok=%d ms=%lu mode=%lu lnk0=%llu lnk1=%llu cnt0=%llu cnt1=%llu filt=%llu during0=%llu during1=%llu ahead0=%llu entries=%lu missed=%lu live_bad=%lu dma=0x%lx udf=0x%lx lcd=0x%lx us=%lld aborted=%d",
        ok?1:0,(unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long long)x.linked[0],(unsigned long long)x.linked[1],
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],
        (unsigned long long)(b.cnt[0]-a.cnt[0]),(unsigned long long)(b.cnt[1]-a.cnt[1]),(unsigned long long)(a.linked[0]-a.cnt[0]),
        (unsigned long)x.entries,(unsigned long)x.missed,(unsigned long)x.live_bad,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,(long long)(now_us()-t0),stop.load()?1:0);
}

// Step 5: stop and start again. mode 0: stopped while the idle block plays; 1: LCD stopped
// in the middle of 500 kpps data; 2: LCD and DMA reset there. Recorded: the pad levels right
// after the stop, pulses that still came out after it (over), and pulses that came out after
// the restart with nothing linked (stale: old FIFO content).
void test_cycle(const Command& c) {
    stream_start();
    uint32_t lvl_high=0,over=0,over_max=0,stale=0,stale_max=0,nodata=0,lvl_after=0,n=0;
    of=c.a[0];
    for(uint32_t i=0;i<c.a[0] && !stop.load();++i) {
        portENTER_CRITICAL(&lock);s.manual=true;portEXIT_CRITICAL(&lock);
        if(c.a[1]) {
            int ids[kRing];int64_t entered=0;
            portENTER_CRITICAL(&lock);
            counters_poll();const uint64_t c0=s.cnt[0].total;
            const int made=manual_chain(s.chain.want(),true,ids,entered);
            portEXIT_CRITICAL(&lock);
            // Into the second block: 300 pulses out.
            bool in_data=false;
            const int64_t limit=entered+s.guard+4*kBlockUs;
            while(made && now_us()<limit) {
                portENTER_CRITICAL(&lock);counters_poll();in_data=s.cnt[0].total-c0>=300;portEXIT_CRITICAL(&lock);
                if(in_data)break;
            }
            if(!in_data)++nodata;
        }
        portENTER_CRITICAL(&lock);
        if(c.a[1]==2)r14lcd::hard_reset();else r14lcd::lcd_stop();
        esp_rom_delay_us(20);
        counters_poll();
        const uint64_t at_stop=s.cnt[0].total+s.cnt[1].total;
        const int lvl=pad_levels();
        portEXIT_CRITICAL(&lock);
        if(lvl)++lvl_high;
        vTaskDelay(2);
        portENTER_CRITICAL(&lock);counters_poll();const uint64_t later=s.cnt[0].total+s.cnt[1].total;portEXIT_CRITICAL(&lock);
        const uint32_t extra=uint32_t(later-at_stop);
        if(extra){++over;if(extra>over_max)over_max=extra;}
        stream_start();       // counters at zero, nothing linked
        vTaskDelay(3);
        const Snap x=snap();
        const uint32_t old=uint32_t(x.cnt[0]+x.cnt[1]);
        if(old){++stale;if(old>stale_max)stale_max=old;}
        if(pad_levels())++lvl_after;
        resync();
        ++n;done=i;
    }
    const Snap x=snap();
    const bool ok=n==c.a[0] && !stale && !lvl_after && !nodata && (c.a[1] || (!over && !lvl_high));
    finish("PRB:CYCLE ok=%d n=%lu mode=%lu lvl_high=%lu over=%lu over_max=%lu stale=%lu stale_max=%lu lvl_after=%lu nodata=%lu dma=0x%lx udf=0x%lx lcd=0x%lx aborted=%d",
        ok?1:0,(unsigned long)n,(unsigned long)c.a[1],(unsigned long)lvl_high,(unsigned long)over,(unsigned long)over_max,(unsigned long)stale,(unsigned long)stale_max,
        (unsigned long)lvl_after,(unsigned long)nodata,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,stop.load()?1:0);
}

// ── Build 14: stage S1 of the stream engine (DESIGN-STREAM-ENGINE.md 6, S1.2 to S1.9) ────
// One block made by this task plays alone (s.manual is set by the caller: the service does
// not feed). fill(words) writes all of it; nothing is booked for it. False: it did not play
// out in time; the stream is then started again (counters at zero).
template<class Fill> bool play_alone(Fill fill) {
    bool entered=false;
    if(drain(100)) {
        Chain::Patch p[4];
        portENTER_CRITICAL(&lock);
        const int d=s.chain.free_block();
        if(d>=0) {
            const uint32_t counts[kPads]={0,0,0};
            fill(block(d));
            describe(d,s.chain.idle);
            apply(p,s.chain.link(now_us(),d,counts,p));
            if(s.chain.enter(now_us(),p)){apply(p,1);entered=true;}
        }
        portEXIT_CRITICAL(&lock);
        if(entered && drain(100))return true;
    }
    stream_start();
    portENTER_CRITICAL(&lock);s.manual=true;portEXIT_CRITICAL(&lock);
    return false;
}

// S1.2, the bit walk. Each LCD line 0..15 in turn on pad 0; for each, sixteen blocks, each
// with five pulses on one memory bit alone. map[line]: the memory bits whose five pulses
// came out on that line (a hex word per line in the result, line 0 first).
//   order  0: every line plays its own bit; 1: the bit of the other byte; -1: neither
//   byte   the byte order bits as the register holds them (1 lcd_byte_order, 2 lcd_8bits_order)
//   part   blocks that gave a count other than 0 or 5; unstable: lines whose map changed
//          from one repetition to the next
void test_walk(const Command& c) {
    stream_start();
    portENTER_CRITICAL(&lock);s.manual=true;portEXIT_CRITICAL(&lock);
    uint16_t map[kWalkLines]={};uint32_t lost=0,part=0,unstable=0,reps=0;
    of=c.a[0]*kWalkLines;
    for(uint32_t rep=0;rep<c.a[0] && !stop.load();++rep) {
        uint16_t seen[kWalkLines]={};
        for(int line=0;line<kWalkLines && !stop.load();++line) {
            r14lcd::route(kPadGpio[0],line);
            for(int bit=0;bit<kWalkLines;++bit) {
                portENTER_CRITICAL(&lock);counters_poll();const uint64_t c0=s.cnt[0].total;portEXIT_CRITICAL(&lock);
                if(!play_alone([bit](uint16_t* b){render_bit(b,bit,kWalkPulses);})){++lost;continue;}
                portENTER_CRITICAL(&lock);counters_poll();const uint64_t n=s.cnt[0].total-c0;portEXIT_CRITICAL(&lock);
                if(n==uint64_t(kWalkPulses))seen[line]|=uint16_t(1u<<bit);else if(n)++part;
            }
            done=rep*kWalkLines+uint32_t(line);
        }
        if(stop.load())break;
        for(int line=0;line<kWalkLines;++line){if(rep && seen[line]!=map[line])++unstable;map[line]=seen[line];}
        ++reps;
    }
    r14lcd::route(kPadGpio[0],0);
    drain(100);resync();
    const Snap x=snap();
    portENTER_CRITICAL(&lock);s.manual=false;portEXIT_CRITICAL(&lock);
    const int order=reps?walk_order(map):-1;
    char table[kWalkLines*5+1];int at=0;
    for(int line=0;line<kWalkLines;++line)at+=snprintf(table+at,sizeof(table)-size_t(at),line?",%04x":"%04x",unsigned(map[line]));
    const bool ok=reps==c.a[0] && !lost && !part && !unstable && order==0 && !udf_bits(x.flags) && !stop.load();
    finish("PRB:WALK ok=%d reps=%lu lost=%lu part=%lu unstable=%lu order=%d byte=%lu options=%lu map=%s dma=0x%lx udf=0x%lx aborted=%d",
        ok?1:0,(unsigned long)reps,(unsigned long)lost,(unsigned long)part,(unsigned long)unstable,order,(unsigned long)r14lcd::byte_order(),(unsigned long)s.options,
        table,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),stop.load()?1:0);
}

// S1.3, the descriptor address under load. 500 kpps on pad 0 as in RUN (segments of
// <blocks>, the counters against the rendered count at every pause); the service reads the
// address at every call and holds it against the time bound (addr_poll). Needs option 1.
// Ends at the first disagreement (addr_bad). Passes with the counts exact at every pause,
// no disagreement, no FIFO underflow, and the address seen for the blocks (addr_miss).
void test_addr(const Command& c) {
    const int64_t t0=now_us();
    stream_start();watch_on();
    uint32_t pauses=0,bad=0;uint64_t blocks=0;bool late=false;
    Snap x=snap();
    portENTER_CRITICAL(&lock);
    s.pattern=DENSE;s.pad_mask=1;s.rng=Rng(1);s.index=0;s.made=0;s.target=c.pulses;
    portEXIT_CRITICAL(&lock);
    for(;;) {
        portENTER_CRITICAL(&lock);
        const bool more=s.made<c.pulses && !stop.load();
        if(more){s.stop_index=s.index+c.a[1];s.feed=true;}
        portEXIT_CRITICAL(&lock);
        if(!more)break;
        for(;;) {
            portENTER_CRITICAL(&lock);const bool on=s.feed;blocks=s.index;portEXIT_CRITICAL(&lock);
            if(!on || stop.load() || addr_fault())break;
            done=uint32_t(blocks);
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        if(!drain(200))late=true;
        x=snap();++pauses;
        if(x.cnt[0]!=x.linked[0] || x.cnt[1]!=x.linked[1] || x.cnt[2]!=x.linked[0])++bad;
        if(stop.load() || addr_fault())break;
    }
    char addr[200];const AddrSum sum=addr_text(addr,sizeof(addr),x.blocks);
    const bool ok=!bad && !late && !x.live_bad && !stop.load() && x.linked[0]>=c.pulses && sum.ok && sum.covered && !udf_bits(x.flags);
    finish("PRB:ADDR ok=%d pulses=%llu blocks=%llu lnk0=%llu cnt0=%llu cnt1=%llu filt=%llu pauses=%lu bad=%lu entries=%lu missed=%lu live_bad=%lu late=%d%s"
        " dma=0x%lx udf=0x%lx lcd=0x%lx us=%lld aborted=%d",
        ok?1:0,(unsigned long long)c.pulses,(unsigned long long)x.blocks,(unsigned long long)x.linked[0],(unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],
        (unsigned long long)x.cnt[2],(unsigned long)pauses,(unsigned long)bad,(unsigned long)x.entries,(unsigned long)x.missed,(unsigned long)x.live_bad,late?1:0,addr,
        (unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,(long long)(now_us()-t0),stop.load()?1:0);
}

// S1.6, one chain live for <seconds>: sections of 64 blocks, dense, all low, random, all
// low, on the three pads; the address watch as in ADDR. Passes with one entry and no chain
// end before the final drain, no bound fault, the counts exact at the end, and the address
// never moving against the timer (steady: addr_text), seen for the blocks (addr_miss), and
// no FIFO underflow. Ends at the first disagreement of address and time bound.
void test_live(const Command& c) {
    const int64_t t0=now_us(),end=t0+int64_t(c.a[0])*1000000;
    stream_start();watch_on();
    feed(LIVE,c.a[1],7,UINT64_MAX,UINT64_MAX);
    of=c.a[0];
    while(now_us()<end && !stop.load() && !addr_fault()){done=uint32_t((now_us()-t0)/1000000);vTaskDelay(pdMS_TO_TICKS(20));}
    const Snap a=snap();
    const bool quiet=drain(200);
    const Snap x=snap();
    char addr[200];const AddrSum sum=addr_text(addr,sizeof(addr),x.blocks);const bool steady=sum.steady;
    const bool ok=quiet && a.entries==1 && !a.missed && !x.live_bad && x.cnt[0]==x.linked[0] && x.cnt[1]==x.linked[1] && x.cnt[2]==x.linked[0] &&
        x.linked[0] && sum.ok && sum.covered && steady && !udf_bits(x.flags) && !stop.load();
    finish("PRB:LIVE ok=%d s=%lu seed=%lu blocks=%llu lnk0=%llu lnk1=%llu cnt0=%llu cnt1=%llu filt=%llu entries=%lu missed=%lu live_bad=%lu steady=%d%s"
        " dma=0x%lx udf=0x%lx lcd=0x%lx us=%lld aborted=%d",
        ok?1:0,(unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long long)x.blocks,(unsigned long long)x.linked[0],(unsigned long long)x.linked[1],
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],(unsigned long)a.entries,(unsigned long)a.missed,(unsigned long)x.live_bad,
        steady?1:0,addr,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd,(long long)(now_us()-t0),stop.load()?1:0);
}

// S1.4, the hard stop by cleared content, with the engine's chain (lane 1 at 500 kpps). Per
// repetition: the chain runs; at a random phase, interrupts off, revoke() takes back every
// block that starts 100 us or more from now and the buffers are cleared in the order given;
// then pad 0 is watched until no pulse can be in flight (at_rest).
//   bad    the counters did not read the revised L then (plain and filtered)
//   over   more pulses came after the request than the doubt figure of revoke()
//   none   stops that found no chain live: nothing was stopped
//   cleared  fewest,most blocks cleared by one stop (0 as the fewest: a stop cleared nothing)
//   after_max  us from the request to the last pulse seen. late: stops above limit, in both
//          modes (stops_limit, R14ProbeModel.h). mode 1: 100 + 500 + 100 = 700 (lead, the
//          block playing, settle: the pins may run that far behind the timer, the same
//          allowance by which a block counts as played). mode 0: the guard more, 2700 at
//          2000 us: with the time bound alone a block may play that much later than its
//          first slot. design: the figure of the design, 600 (the block playing + 100 us),
//          and the stops above it, counted in both modes and not judged: between 600 and
//          the limit the reading cannot tell a late pulse from pins behind the timer.
//   wide   stops at which a block that could still give a pulse had a time bound of more
//          than one slot (mode 1: the address had not cut it to one; such a stop may be
//          late by a block for each slot more). Not judged.
//   stuck  not at rest within wait_us of the request (limit + settle + one block), or not
//          drained after it
//   crit_us  longest revoke + clearing; hold_us: longest time one stop kept the interrupts
//          of this core off (the random delay of up to 500 us, the stop, the wait for rest:
//          about 1.5 ms in mode 1, 3.5 ms in mode 0 at a guard of 2000 us; 500 + wait_us at
//          the worst, when a stop is stuck). The service and the 1 kHz tick stand for that
//          time, on purpose: nothing may move the chain between the request and the reading.
//          The tick count loses up to that much per stop.
// Passes with every stop on a live chain (none=0), every stop clearing a block, bad, over,
// late, stuck and live_bad 0, the counts exact at the end, no FIFO underflow, and, when
// the stream has the end-of-frame flag, no disagreement of address and time bound.
// mode 1: the service narrows the bound by the descriptor address (needs option 1): then
// also blocks seen by address and one cut of the bound or more for every stop.
// The stop's own time (build 15). The nearest block a stop clears may start kRevokeLeadUs
// (100 us) after the time the stop read, and a buffer is played as written only when it was
// written kEditLeadUs (75 us) before its block: the first fill has kStopFillUs (25 us) from
// that reading to its last word. Build 14 ran the whole stop from flash (stop_width, revoke
// and its sort, then the fills): cold, it took longer, and the DMA had read the first words
// of the block before they were cleared - pulses on the pin that had left the books (mode 1
// only: with the time bound alone the nearest cleared block is a guard further away).
// stop_first() is that stop's first step, from RAM: the time, the nearest block, its fill.
//   first_us   min,max us from the reading of the time to the last word of the first fill
//   late_clear stops whose first fill was complete later than kStopFillUs: fails the test
//   first_bad  stops at which revoke() named another first fill than nearest(): fails
//   lead_min   the least time from the reading to the start of the nearest cleared block
//   leaks      stops at which the pad count moved against the link count (bad counts every
//              stop from the first such one on), mg=<a>,<b>,<c>: the time left from the end
//              of the first fill to the start of its block, least and most among the stops
//              that leaked (0,0: none) and least among those that did not.
// modes 2 and 3: modes 0 and 1 with the stop as build 14 made it (the control: mode 3 is
// expected to fail by bad, late_clear and leaks, each leak with less time left than any
// stop without).
// STOPS with six lanes that turn (mode +16). The pad counter counts pulses whichever way
// the lane goes, so the booked count it is held against is `made`: the pulses of lane
// kLane of every block linked or staged, less those of the blocks a stop takes back
// (staged ones thrown away, linked ones cleared). dir_rises follows the same way. All with
// the lock held; the blocks in use are the same before and behind revoke() but for those.
inline uint32_t ring_pulses(){uint32_t n=0;for(int i=0;i<r14stream::kRing;++i){const auto& b=s.e.block[i];if(b.used)n+=uint32_t(b.pos[kLane])+uint32_t(b.neg[kLane]);}return n;}
inline uint32_t ring_rises() {
    const uint16_t bit=ERender::dir_bit(kLane);uint32_t n=0;
    for(int i=0;i<r14stream::kRing;++i){const auto& b=s.e.block[i];if(b.used && !(b.dir_in&bit) && (b.dir_out&bit))++n;}
    return n;
}
inline int revoke_booked(int64_t t,r14stream::Ops& ops,uint32_t* doubt) {
    if(!s.six)return s.e.revoke(t,ops,doubt);
    const uint32_t p=ring_pulses(),r=ring_rises();
    const int n=s.e.revoke(t,ops,doubt);
    s.made-=p-ring_pulses();s.dir_rises-=r-ring_rises();
    return n;
}
inline long long booked(){return s.six?(long long)s.made:(long long)s.e.linked[kLane];}
struct First {int64_t t=0;int d=-1;uint32_t k0=0,k2=0;};
IRAM_ATTR __attribute__((noinline,flatten)) void stop_first(First& f) {
    f.t=now_us();f.k0=cycles();
    uint16_t word=0;
    f.d=s.e.nearest(f.t,&word);
    if(f.d>=0)r14lcd::fill(f.d,uint16_t(word|s.fill_or));
    f.k2=cycles();
}
// The stop from another context (build 17). Modes 0 to 3 make the whole stop, the wait for
// the last pulse included, in one critical section of the probe task on core 0: nothing else
// runs on that core meanwhile, so the service never meets a stop half way. Here the stop is
// one short critical section (shot_stop) entered from
//   +4  a one-shot esp_timer dispatched from its interrupt on core 0: it cuts into the
//       service wherever that is outside the lock, in the middle of a render too;
//   +8  a task on core 1 above the render task: at the same time as the service on core 0,
//       and in the middle of a render when the renderer is on core 1.
// The time is random against the service both ways. The wait for the last pulse is made by
// the same task on core 1 with the lock taken for single reads only, so the service and the
// renderer run on through and behind the stop. Counted besides what modes 0 and 1 count:
// (the first two in the line of COM:PRB MORE?, with from: the core the last stop came from)
//   drops       blocks that were being rendered when the books were cut and were not linked
//   after_link  blocks linked between a stop and the next order to render: fails the test
// and the pad count is read once more behind the drain: more pulses than doubt since the
// stop count as over, a difference to the link count as bad. With OPEN option 16 (control:
// no look at the hand-off before the link) the test is ok when after_link is above zero.
struct Shot {
    std::atomic<int> state{0};        // 1: the task makes the stop; 2: made; 3: watched to the end
    std::atomic<bool> quit{false},gone{false};
    TaskHandle_t task=nullptr;esp_timer_handle_t timer=nullptr;
    uint32_t delay=0;int64_t wait_us=0;
    // written by the stop
    r14stream::Ops ops;uint32_t doubt[kLanes];First f;
    bool live=false,first_ok=false;uint64_t c0=0;int v0=0,slots=0,cleared=0,lead=-1,core=-1;uint32_t crit=0;
    // written by the watch
    int64_t last=0;bool rest=false,exact=false;uint64_t after=0;long long err=0;
};
Shot shot;
void shot_stop() {
    Shot& x=shot;
    portENTER_CRITICAL_SAFE(&lock);
    x.live=s.e.live;
    counters_poll();
    x.c0=s.cnt[0].total;x.v0=raw(s.cnt[0].hw);
    stop_first(x.f);
    x.lead=x.f.d>=0?int(s.e.start(s.e.block[x.f.d].lo)-x.f.t):-1;
    x.slots=stop_width(s.e,x.f.t,r14stream::kRevokeLeadUs);
    x.cleared=revoke_booked(x.f.t,x.ops,x.doubt);
    s.feed=false;s.hand.cut();s.stopped=true;
    x.first_ok=x.cleared?(x.f.d>=0 && x.ops.fills>0 && x.ops.fill[0].desc==x.f.d):x.f.d<0;
    apply(x.ops,x.first_ok && x.ops.fills?1:0);
    x.crit=cycles()-x.f.k0;
    portEXIT_CRITICAL_SAFE(&lock);
    x.core=int(xPortGetCoreID());
}
// The interrupt wakes the timer task as well (R14StreamEngine.cpp, shot_isr, says why); due:
// the times the service timer was due when the callback began.
volatile uint32_t shot_due=0;TaskHandle_t shot_timers=nullptr;
void shot_isr(void*) {
    if(s.svc_at && now_us()-s.svc_at>=250)shot_due=shot_due+1;      // the service (every 250 us) is due
    shot_stop();
    shot.state.store(2);
    BaseType_t woken=pdFALSE;
    vTaskNotifyGiveFromISR(shot.task,&woken);
    if(shot_timers)vTaskNotifyGiveFromISR(shot_timers,&woken);
    if(woken)esp_timer_isr_dispatch_need_yield();
}
void shot_loop(void*) {
    Shot& x=shot;
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(x.quit.load())break;
        if(x.state.load()==1){esp_rom_delay_us(x.delay);shot_stop();}
        const int64_t t=x.f.t;int64_t last=t;int v0=x.v0;bool rest=false;
        for(int64_t u=now_us();u-t<x.wait_us;u=now_us()) {
            const int v=raw(s.cnt[0].hw);
            if(v!=v0){v0=v;last=now_us();}
            portENTER_CRITICAL(&lock);const bool r=s.e.at_rest(u);portEXIT_CRITICAL(&lock);
            if(r){rest=true;break;}
        }
        portENTER_CRITICAL(&lock);
        counters_poll();
        x.after=s.cnt[0].total-x.c0;
        x.exact=(long long)s.cnt[0].total==booked() && s.cnt[2].total==s.cnt[0].total;
        x.err=(long long)s.cnt[0].total-booked();
        portEXIT_CRITICAL(&lock);
        x.last=last;x.rest=rest;
        x.state.store(3);
    }
    x.gone.store(true);
    vTaskDelete(nullptr);
}
void test_stops(const Command& c) {
    const bool narrow=(c.a[1]&kStopNarrow)!=0,old=(c.a[1]&kStopOld)!=0,by_isr=(c.a[1]&kStopIsr)!=0,by_task=(c.a[1]&kStopCore1)!=0,eof=(s.options&r14lcd::kEof)!=0;
    const bool control=(s.options&kOptNoRecheck)!=0;
    const bool six=(c.a[1]&kStopSix)!=0;
    const uint32_t cpu=esp_rom_get_cpu_ticks_per_us();
    const uint32_t limit=stops_limit(narrow,s.guard,kSettleUs),design=uint32_t(r14stream::kRevokeLeadUs+r14stream::kBlockUs);
    const int64_t wait_us=int64_t(limit)+kSettleUs+r14stream::kBlockUs;
    int step=0;
    if(by_isr || by_task) {
        shot.quit.store(false);shot.gone.store(false);shot.state.store(0);shot.wait_us=wait_us;shot.timer=nullptr;
        if(xTaskCreatePinnedToCore(shot_loop,"r14stop",2560,nullptr,kAbovePrio,&shot.task,1)!=pdPASS){shot.task=nullptr;step=1;}
        shot_due=0;shot_timers=xTaskGetHandle("esp_timer");
        if(!step && by_isr) {
            esp_timer_create_args_t args={};args.callback=shot_isr;args.dispatch_method=ESP_TIMER_ISR;args.name="r14stop";
            if(esp_timer_create(&args,&shot.timer)!=ESP_OK){shot.timer=nullptr;step=2;}
        }
    }
    engine_on(six?G_MIX:G_DENSE,c.a[2],narrow,false,false);
    portENTER_CRITICAL(&lock);s.six=six;portEXIT_CRITICAL(&lock);
    if(narrow || eof)watch_on();
    Rng rng(c.a[2]);
    uint32_t n=0,bad=0,over=0,late=0,above=0,none=0,stuck=0,wide=0,after_max=0,doubt_max=0,crit_max=0,hold_max=0;int cl_min=INT32_MAX,cl_max=0;
    uint32_t late_clear=0,first_bad=0,leaks=0,first_min=UINT32_MAX,first_max=0;
    int32_t lead_min=INT32_MAX,mg_leak_min=INT32_MAX,mg_leak_max=INT32_MIN,mg_ok_min=INT32_MAX;
    long long err_was=0;int from=-1;
    of=c.a[0];
    for(uint32_t rep=0;rep<c.a[0] && !step && !stop.load();++rep) {
        portENTER_CRITICAL(&lock);s.stopped=false;s.feed=true;portEXIT_CRITICAL(&lock);
        vTaskDelay(8+rng.next()%6u);
        r14stream::Ops ops;uint32_t doubt[kLanes];
        First f;int slots=0,cleared=0,lead=-1;bool first_ok=true,live=false,rest=false,exact=false;
        uint64_t c0=0,after=0;long long err=0;int64_t last=0;uint32_t crit=0,held=0;
        if(by_isr || by_task) {
            shot.delay=rng.next()%500u;
            esp_rom_delay_us(rng.next()%250u);
            shot.state.store(by_task?1:0);
            if(by_task)xTaskNotifyGive(shot.task);
            else if(esp_timer_start_once(shot.timer,60+shot.delay)!=ESP_OK){step=3;break;}
            int ticks=0;
            while(shot.state.load()!=3 && ticks<500){vTaskDelay(1);++ticks;}
            if(shot.state.load()!=3){step=4;break;}      // the stop never came: nothing more is asked of it
            f=shot.f;slots=shot.slots;cleared=shot.cleared;lead=shot.lead;first_ok=shot.first_ok;live=shot.live;rest=shot.rest;exact=shot.exact;
            c0=shot.c0;after=shot.after;err=shot.err;last=shot.last;crit=held=shot.crit/cpu;from=shot.core;
            for(int a=0;a<kLanes;++a)doubt[a]=shot.doubt[a];
        } else {
            portENTER_CRITICAL(&lock);
            const uint32_t h0=cycles();
            esp_rom_delay_us(rng.next()%500u);      // any phase of the block and of the service
            live=s.e.live;
            counters_poll();
            c0=s.cnt[0].total;
            if(old) {
                // As build 14: the first fill comes behind stop_width() and revoke().
                f.t=now_us();f.k0=cycles();
                slots=stop_width(s.e,f.t,r14stream::kRevokeLeadUs);
                cleared=revoke_booked(f.t,ops,doubt);
                s.feed=false;
                if(ops.fills){f.d=ops.fill[0].desc;r14lcd::fill(f.d,uint16_t(ops.fill[0].word|s.fill_or));}
                f.k2=cycles();
                if(f.d>=0)lead=int(s.e.start(s.e.block[f.d].lo)-f.t);
                apply(ops,ops.fills?1:0);
            } else {
                stop_first(f);
                if(f.d>=0)lead=int(s.e.start(s.e.block[f.d].lo)-f.t);
                slots=stop_width(s.e,f.t,r14stream::kRevokeLeadUs);
                cleared=revoke_booked(f.t,ops,doubt);
                s.feed=false;
                first_ok=cleared?(f.d>=0 && ops.fills>0 && ops.fill[0].desc==f.d):f.d<0;
                apply(ops,first_ok && ops.fills?1:0);
            }
            const int64_t t=f.t;
            s.hand.cut();s.stopped=true;      // the renderer goes back to dir_linked before its next block
            crit=(cycles()-f.k0)/cpu;
            last=t;int v0=raw(s.cnt[0].hw);
            for(int64_t u=now_us();u-t<wait_us;u=now_us()) {
                const int v=raw(s.cnt[0].hw);
                if(v!=v0){v0=v;last=u;}
                if(s.e.at_rest(u)){rest=true;break;}
            }
            counters_poll();
            after=s.cnt[0].total-c0;
            exact=(long long)s.cnt[0].total==booked() && s.cnt[2].total==s.cnt[0].total;
            err=(long long)s.cnt[0].total-booked();
            held=(cycles()-h0)/cpu;
            from=int(xPortGetCoreID());
            portEXIT_CRITICAL(&lock);
        }
        const int64_t t=f.t;const uint32_t first=(f.k2-f.k0+cpu-1)/cpu;
        const uint32_t us=after?uint32_t(last-t):0;
        if(!drain(100))++stuck;
        // Once more behind the drain: nothing may have come since that the stop did not leave.
        portENTER_CRITICAL(&lock);
        counters_poll();
        const uint64_t after2=s.cnt[0].total-c0;
        const bool exact2=(long long)s.cnt[0].total==booked() && s.cnt[2].total==s.cnt[0].total;
        portEXIT_CRITICAL(&lock);
        if(!live)++none;
        if(!rest)++stuck;
        if(slots>0)++wide;
        if(!exact || !exact2)++bad;
        if(after>doubt[kLane] || after2>doubt[kLane])++over;
        if(us>after_max)after_max=us;
        if(us>limit)++late;
        if(us>design)++above;
        if(doubt[kLane]>doubt_max)doubt_max=doubt[kLane];
        if(crit>crit_max)crit_max=crit;
        if(held>hold_max)hold_max=held;
        if(cleared<cl_min)cl_min=cleared;
        if(cleared>cl_max)cl_max=cleared;
        if(!first_ok)++first_bad;
        if(f.d>=0) {
            const int32_t left=lead-int32_t(first);
            if(first<first_min)first_min=first;
            if(first>first_max)first_max=first;
            if(first>uint32_t(r14stream::kStopFillUs))++late_clear;
            if(lead<lead_min)lead_min=lead;
            if(err!=err_was){if(left<mg_leak_min)mg_leak_min=left;if(left>mg_leak_max)mg_leak_max=left;}
            else if(left<mg_ok_min)mg_ok_min=left;
        }
        if(err!=err_was){++leaks;err_was=err;}
        ++n;done=rep;
    }
    if(shot.timer){esp_timer_stop(shot.timer);esp_timer_delete(shot.timer);shot.timer=nullptr;}
    if(shot.task) {
        shot.quit.store(true);xTaskNotifyGive(shot.task);
        while(!shot.gone.load())vTaskDelay(1);
        shot.task=nullptr;
    }
    drain(100);
    portENTER_CRITICAL(&lock);
    counters_poll();flags_poll();
    const long long lnk=booked(),net=s.e.linked[kLane];const uint64_t cnt0=s.cnt[0].total,filt=s.cnt[2].total,blocks=s.e.blocks;
    const uint64_t rises=s.cnt[1].total,turns=s.dir_rises;
    const uint32_t narrows=s.e.narrows,entries=s.e.entries,missed=s.e.missed,live_bad=s.live_bad,flags=s.flags;
    const uint32_t drops=s.drops,after_link=s.after_link,svc_max=s.svc_max,wake_max=s.wake_max;const int r_core=s.r_core;
    portEXIT_CRITICAL(&lock);
    char addr[200];const AddrSum sum=addr_text(addr,sizeof(addr),blocks);
    engine_off();
    if(!n)cl_min=0;
    if(first_min==UINT32_MAX)first_min=0;
    if(lead_min==INT32_MAX)lead_min=0;
    if(mg_leak_min==INT32_MAX)mg_leak_min=mg_leak_max=0;
    if(mg_ok_min==INT32_MAX)mg_ok_min=0;
    StopsSum v;
    v.late_clear=late_clear;v.first_bad=first_bad;v.after_link=after_link;
    v.asked=c.a[0];v.n=n;v.bad=bad;v.over=over;v.late=late;v.none=none;v.stuck=stuck;v.live_bad=live_bad;v.cleared_min=uint32_t(cl_min);v.narrows=narrows;
    v.narrow=narrow;v.eof=eof;v.exact=(long long)cnt0==lnk;v.linked=lnk>0;v.addr_ok=sum.ok;v.udf=udf_bits(flags)!=0;
    // Six lanes: lnk is the count booked without its sign, and DIR of lane 1 rose as often
    // as the blocks left intact turned it (turns_ok); a descriptor error fails the test.
    const bool turns_ok=!six || rises==turns,dscr=dscr_bits(flags)!=0;
    const bool ok=(control?(n==c.a[0] && after_link>0):stops_ok(v)) && turns_ok && !dscr && !step && !stop.load();
    finish_more("PRB:MORE test=STOPS step=%d opt=%lu ctl=%d from=%d rcore=%d drops=%lu after_link=%lu svc_max=%lu r_wake=%lu six=%d net=%lld rises=%llu turns=%llu dscr=%d due=%lu heap=%lu,%lu",
        step,(unsigned long)s.options,control?1:0,from,r_core,(unsigned long)drops,(unsigned long)after_link,(unsigned long)((svc_max+cpu-1)/cpu),(unsigned long)wake_max,
        six?1:0,net,(unsigned long long)rises,(unsigned long long)turns,dscr?1:0,(unsigned long)shot_due,
        (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),(unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    finish("PRB:STOPS ok=%d n=%lu mode=%lu seed=%lu bad=%lu over=%lu late=%lu none=%lu stuck=%lu after_max=%lu limit=%lu doubt_max=%lu cleared=%d,%d crit_us=%lu"
        " lnk=%lld cnt0=%llu filt=%llu narrows=%lu entries=%lu missed=%lu live_bad=%lu%s dma=0x%lx udf=0x%lx design=%lu,%lu wide=%lu hold_us=%lu wait_us=%lu blocks=%llu"
        " first_us=%lu,%lu late_clear=%lu first_bad=%lu lead_min=%ld leaks=%lu mg=%ld,%ld,%ld aborted=%d",
        ok?1:0,(unsigned long)n,(unsigned long)c.a[1],(unsigned long)c.a[2],(unsigned long)bad,(unsigned long)over,(unsigned long)late,(unsigned long)none,(unsigned long)stuck,
        (unsigned long)after_max,(unsigned long)limit,(unsigned long)doubt_max,cl_min,cl_max,(unsigned long)crit_max,
        lnk,(unsigned long long)cnt0,(unsigned long long)filt,(unsigned long)narrows,(unsigned long)entries,(unsigned long)missed,(unsigned long)live_bad,addr,
        (unsigned long)flags,(unsigned long)udf_bits(flags),(unsigned long)design,(unsigned long)above,(unsigned long)wide,(unsigned long)hold_max,(unsigned long)wait_us,(unsigned long long)blocks,
        (unsigned long)first_min,(unsigned long)first_max,(unsigned long)late_clear,(unsigned long)first_bad,(long)lead_min,(unsigned long)leaks,(long)mg_leak_min,(long)mg_leak_max,(long)mg_ok_min,stop.load()?1:0);
}

// S1.7, the two idle buffers at an underrun. Lane 1 with a direction that turns at random
// (G_FLIP); pad 0 its STEP, pad 1 its DIR, pad 2 the gate line (gate_write; high in every
// word of an idle buffer). The chain is made to run out <n> times, two ways in turn: the
// renderer is not asked for blocks, or the whole service stands. Counted:
//   viol   edges of DIR while the gate is high (a counter gated by the level of pad 2; it
//          takes the hardware unit of the filtered counter for the test): a DIR change
//          inside hold or setup of a STEP, or where one buffer ends and the next begins
//   rises  rising edges of DIR against exp, the turns the renderer made
//   steps  rising edges of STEP against made
// mode 0 passes with viol=0, rises=exp, steps=made. mode 1 is the control: the idle buffers
// are never written, so they keep the DIR word of the start as the one all-low block of the
// probe did; it passes when viol is above zero (the gate sees what the design prevents).
//   step   1: no gated counter; restore: the filtered counter is back (else CLOSE and OPEN)
void test_under(const Command& c) {
    const int64_t t0=now_us();
    const bool control=c.a[1]!=0;
    stream_start();
    Counter lent,g;
    portENTER_CRITICAL(&lock);lent=s.cnt[2];s.cnt[2]=Counter();portEXIT_CRITICAL(&lock);
    counter_close(lent);
    const uint32_t taken=(1u<<s.cnt[0].hw)|(1u<<s.cnt[1].hw);
    const int step=gated_open(g,kPadGpio[1],kPadGpio[2],taken)?0:1;
    uint32_t reps=0,missed=0,entries=0,flags=0,lcd_flags=0,drops=0;uint64_t viol=0,rises=0,exp=0,steps=0,made=0,blocks=0;bool quiet=false;int r_core=-1;
    if(!step) {
        gpio_set_pull_mode(gpio_num_t(kPadGpio[0]),GPIO_PULLDOWN_ONLY);      // deleting the lent counter turned it off
        engine_on(G_FLIP,c.a[2],false,true,control);
        portENTER_CRITICAL(&lock);g.last=raw(g.hw);g.total=0;s.feed=true;portEXIT_CRITICAL(&lock);
        Rng rng(c.a[2]^0x5bd1e995u);
        of=c.a[0];
        for(;;) {
            portENTER_CRITICAL(&lock);missed=s.e.missed;poll(g);portEXIT_CRITICAL(&lock);
            done=missed;
            if(missed>=c.a[0] || stop.load())break;
            vTaskDelay(15+rng.next()%30u);
            portENTER_CRITICAL(&lock);if(reps&1)s.frozen=true;else s.feed=false;portEXIT_CRITICAL(&lock);
            vTaskDelay(6+rng.next()%6u);
            portENTER_CRITICAL(&lock);s.frozen=false;s.feed=true;portEXIT_CRITICAL(&lock);
            ++reps;
        }
        quiet=drain(200);
        portENTER_CRITICAL(&lock);
        counters_poll();flags_poll();poll(g);
        viol=g.total;rises=s.cnt[1].total;exp=s.dir_rises;steps=s.cnt[0].total;made=s.made;
        missed=s.e.missed;entries=s.e.entries;blocks=s.e.blocks;flags=s.flags;lcd_flags=s.lcd;
        drops=s.drops;r_core=s.r_core;
        portEXIT_CRITICAL(&lock);
    }
    // Back to the probe's own pads and counters.
    engine_off();
    counter_close(g);
    Counter filtered;
    for(int pad=0;pad<kPads;++pad)pad_drive(kPadGpio[pad]);
    const bool restore=counter_open(filtered,kPadGpio[0],900,taken);
    if(restore){portENTER_CRITICAL(&lock);s.cnt[2]=filtered;portEXIT_CRITICAL(&lock);} else counter_close(filtered);
    for(int pad=0;pad<kPads;++pad){pad_drive(kPadGpio[pad]);r14lcd::route(kPadGpio[pad],pad);}
    stream_start();
    const bool common=!step && restore && missed>=c.a[0] && steps==made && !udf_bits(flags) && !stop.load();
    const bool ok=control?(common && viol>0):(common && quiet && !viol && rises==exp);
    finish_more("PRB:MORE test=UNDER opt=%lu rcore=%d drops=%lu",(unsigned long)s.options,r_core,(unsigned long)drops);
    finish("PRB:UNDER ok=%d step=%d n=%lu mode=%lu seed=%lu reps=%lu missed=%lu entries=%lu viol=%llu rises=%llu exp=%llu steps=%llu made=%llu blocks=%llu"
        " quiet=%d restore=%d dma=0x%lx udf=0x%lx lcd=0x%lx ms=%lld aborted=%d",
        ok?1:0,step,(unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long)c.a[2],(unsigned long)reps,(unsigned long)missed,(unsigned long)entries,
        (unsigned long long)viol,(unsigned long long)rises,(unsigned long long)exp,(unsigned long long)steps,(unsigned long long)made,(unsigned long long)blocks,
        quiet?1:0,restore?1:0,(unsigned long)flags,(unsigned long)udf_bits(flags),(unsigned long)lcd_flags,(long long)((now_us()-t0)/1000),stop.load()?1:0);
}

// S1.8, the render time. All six lanes at 250 pulses a block, every lane turning every 64
// blocks, for <ms>; a second timer in the same task burns <burn> us every 500 us in place
// of the track tick. Measured in CPU cycles around Renderer::render (what interrupted it
// included), given in us:
//   r_max, r_avg  one block; svc_max: one whole call of the service (two blocks at most)
//   stack   the least the esp_timer task ever had free of its stack, in bytes
// Passes below 150 us a block with more than 1024 bytes free, one entry, no chain end, the
// counts of lane 1 exact.
//   turn=<max>,<avg>,<n>  the blocks in which a DIR bit changed; plain=<max>: the others
// In the line of COM:PRB MORE?:
//   rcore   the core the last block was rendered on; rstack: the least the render task on
//           core 1 had free (0: no such task); svc_avg, svc_n: the mean service call and how
//           many; r_wake: the longest from the service's wake to the render task running, us
//   r_over  blocks at or above the limit; quiet: the chain drained at the end
// [variant] (build 15, for the attribution of the time; the verdict is the same):
//   +1  the renderer as build 14 had it (Renderer::render_ref)
//   +2  no lane ever turns (G_FLAT)        +4  lane 1 alone, 250 a block (G_DENSE)
// Build 16, where the time goes. Two more lines before the result:
//   PRB:RHIST  the blocks by their time, kRenderBins steps of kRenderBinUs (the last: more)
//   PRB:ROVER  the first kRenderEvents blocks at or above the limit, <ms since the start>:<us>
// and in the result r_min (the fastest block: the renderer's own work, nothing between) and
// gap=<max>,<n>: the longest time from one service call to the next, and the gaps of
// kGapLongUs or more. More variants:
//   +8   six different counts, 249 down to 244 (G_MIX): no two lanes share their words
//   +16  the interrupts of this core masked around every block (a diagnostic, not a way to
//        run): what is left above r_min then is not preemption
//   +32  the renderer from flash, as build 15 ran it; without, from RAM (render_ram)
//   +64*(L+1)  the interrupt line L of this CPU alone held off around every block (a
//        diagnostic): the line whose absence takes the long blocks away is the one that
//        interrupts. ints: the lines enabled on this core; hold: the one held off;
//        usj: the lines the console (USB serial) is routed to on core 0 and on core 1.
//        With a line held off one more line before the result:
//   PRB:RLINES  every enabled line of this core with the interrupt sources routed to it,
//        <line>:<source>+<source> (the numbers of soc/interrupts.h; a line without a source
//        here is one of the CPU itself)
// Build 19. The two cases of S1.8 are named in the line of COM:PRB MORE?: case=written (no
// variant: six lanes of 250, as the design wrote it) and case=hard (variant 8 alone: six
// different counts, all turning). The hard case is the verdict of S1.8; any other variant
// is for attribution (case=other).
// What the two loads can and cannot do:
//   <burn>   runs in the esp_timer task, as the service does. With the renderer on core 0 it
//            is in the same task as the renderer: it runs between two service calls and
//            never while a block is rendered, so it cannot lengthen a block, only delay the
//            service. It does not load core 1 at all.
//   [load1]  a task of core 1 above the render task, woken every 500 us by a timer of core 0
//            and burning <load1> us each time: it does preempt a block being rendered
//            on core 1. load1=<us>,<times it ran>,<its share of the test in 1/1000, from its
//            own cycle count>: the load of core 1 as measured, not as asked for.
// Build 20: [period] and [place] (kLoadAbove0, kLoadBelow, kLoadAbove1, R14ProbeModel.h). In
// places 1 and 2 the task is woken by a hardware timer whose interrupt is taken on core 1,
// every period with -32..+31 us at random: not locked to the blocks. In COM:PRB MORE?:
//   loadp=<period>,<place>,<priority of the task>   cut=<blocks the load ran in while they
//   were rendered>   wake=<by the service>,<by the end-of-frame interrupt>,<the longest from
//   that interrupt to the render task running, us>   lead_min=<the least the tail was ahead
//   when the renderer came to look, blocks>   prio=<of the render task>   hook=<the interrupt
//   is installed>
// All figures are read behind the drain, so the last blocks of the test are in them.
void burn(void* arg){esp_rom_delay_us(uint32_t(uintptr_t(arg)));}
struct Load {
    TaskHandle_t task=nullptr;esp_timer_handle_t timer=nullptr;std::atomic<bool> quit{false},gone{false};
    uint32_t us=0;volatile uint32_t n=0;volatile uint64_t cyc=0;     // n, cyc: written by the task alone
    uint32_t period=kLoadPeriodDefault,place=0,rng=1;gptimer_handle_t gpt=nullptr;std::atomic<int> ready{0};
};
Load load1;
void load_tick(void*){if(load1.task)xTaskNotifyGive(load1.task);}
// Places 1 and 2: the alarm of the hardware timer, on core 1. The next one is a period on,
// with -32..+31 us at random.
bool load_alarm(gptimer_handle_t timer,const gptimer_alarm_event_data_t* event,void*) {
    load1.rng=load1.rng*1664525u+1013904223u;
    gptimer_alarm_config_t next={};
    next.alarm_count=event->alarm_value+load1.period-kLoadJitterUs+(load1.rng>>26);
    gptimer_set_alarm_action(timer,&next);
    BaseType_t woken=pdFALSE;
    if(load1.task)vTaskNotifyGiveFromISR(load1.task,&woken);
    return woken==pdTRUE;
}
void load_loop(void*) {
    if(load1.place!=kLoadAbove0) {
        // Made here: the interrupt of the timer is installed on the core of this task.
        gptimer_config_t config={};config.clk_src=GPTIMER_CLK_SRC_DEFAULT;config.direction=GPTIMER_COUNT_UP;config.resolution_hz=1000000;
        gptimer_event_callbacks_t cbs={};cbs.on_alarm=load_alarm;
        gptimer_alarm_config_t first={};first.alarm_count=load1.period;
        bool ok=gptimer_new_timer(&config,&load1.gpt)==ESP_OK;
        if(!ok)load1.gpt=nullptr;
        ok=ok && gptimer_register_event_callbacks(load1.gpt,&cbs,nullptr)==ESP_OK && gptimer_set_alarm_action(load1.gpt,&first)==ESP_OK &&
            gptimer_enable(load1.gpt)==ESP_OK && gptimer_start(load1.gpt)==ESP_OK;
        load1.ready.store(ok?1:-1);
    } else load1.ready.store(1);
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(load1.quit.load())break;
        const uint32_t c0=cycles();
        esp_rom_delay_us(load1.us);
        load1.cyc=load1.cyc+(cycles()-c0);load1.n=load1.n+1;load_runs=load_runs+1;
    }
    if(load1.gpt){gptimer_stop(load1.gpt);gptimer_disable(load1.gpt);gptimer_del_timer(load1.gpt);load1.gpt=nullptr;}
    load1.gone.store(true);
    vTaskDelete(nullptr);
}
void test_render(const Command& c) {
    const uint32_t cpu=esp_rom_get_cpu_ticks_per_us();
    const uint32_t ints=esp_cpu_intr_get_enabled_mask(),hold=(c.a[2]>>6)?(1u<<((c.a[2]>>6)-1u))&ints:0u;
    engine_on((c.a[2]&8u)?G_MIX:(c.a[2]&4u)?G_DENSE:(c.a[2]&2u)?G_FLAT:G_SIX,1,false,false,false);
    portENTER_CRITICAL(&lock);
    s.ref=(c.a[2]&1u)!=0;s.r_limit=kRenderLimitUs*cpu;s.r_bin=kRenderBinUs*cpu;s.r_mask=(c.a[2]&16u)!=0;s.r_flash=(c.a[2]&32u)!=0;
    s.r_hold=hold;
    portEXIT_CRITICAL(&lock);
    esp_timer_handle_t tick=nullptr;int step=0;UBaseType_t load_prio=0;
    if(c.a[1]) {
        esp_timer_create_args_t args={};args.callback=burn;args.arg=reinterpret_cast<void*>(uintptr_t(c.a[1]));args.name="r14tick";args.skip_unhandled_events=true;
        if(esp_timer_create(&args,&tick)!=ESP_OK){tick=nullptr;step=1;}
        else if(esp_timer_start_periodic(tick,500)!=ESP_OK)step=2;
    }
    if(c.a[3] && !step) {
        load1.quit.store(false);load1.gone.store(false);load1.us=c.a[3];load1.n=0;load1.cyc=0;load1.timer=nullptr;
        load1.period=c.a[4];load1.place=c.a[5];load1.rng=c.a[4]*2654435761u+c.a[3];load1.gpt=nullptr;load1.ready.store(0);
        // Below the render task: one level under whatever that task has.
        load_prio=c.a[5]==kLoadBelow?(s.render_task?uxTaskPriorityGet(s.render_task):kRenderPrio)-1:kAbovePrio;
        esp_timer_create_args_t args={};args.callback=load_tick;args.name="r14load";args.skip_unhandled_events=true;
        if(xTaskCreatePinnedToCore(load_loop,"r14load",3072,nullptr,load_prio,&load1.task,1)!=pdPASS){load1.task=nullptr;step=3;}
        else {
            for(int i=0;i<100 && !load1.ready.load();++i)vTaskDelay(1);
            if(load1.ready.load()!=1)step=6;
            else if(c.a[5]!=kLoadAbove0){}
            else if(esp_timer_create(&args,&load1.timer)!=ESP_OK){load1.timer=nullptr;step=4;}
            else if(esp_timer_start_periodic(load1.timer,c.a[4])!=ESP_OK)step=5;
        }
    }
    const int64_t t0=now_us(),end=t0+int64_t(c.a[0])*1000;
    portENTER_CRITICAL(&lock);s.feed=true;portEXIT_CRITICAL(&lock);
    of=c.a[0];
    while(!step && now_us()<end && !stop.load()){done=uint32_t((now_us()-t0)/1000);vTaskDelay(pdMS_TO_TICKS(10));}
    const bool quiet=drain(200);
    park();                            // and no block is being rendered any more
    const int64_t ran=now_us()-t0;
    if(tick){esp_timer_stop(tick);esp_timer_delete(tick);}
    if(load1.timer){esp_timer_stop(load1.timer);esp_timer_delete(load1.timer);load1.timer=nullptr;}
    if(load1.task) {
        load1.quit.store(true);xTaskNotifyGive(load1.task);
        while(!load1.gone.load())vTaskDelay(1);
        load1.task=nullptr;
    }
    const uint32_t load_n=c.a[3]?load1.n:0u,load_pm=c.a[3] && ran>0?uint32_t(load1.cyc/cpu*1000u/uint64_t(ran)):0u;
    portENTER_CRITICAL(&lock);
    // missed: chain ends before the feed was cut (unplanned). ends: all of them after the drain,
    // which is the planned end alone when nothing was missed in the last blocks either.
    const uint32_t missed=drain_missed,ends=s.e.missed,entries=s.e.entries,r_max=s.r_max,r_n=s.r_n,svc_max=s.svc_max;const uint64_t r_sum=s.r_sum;
    const uint32_t turn_max=s.turn_max,turn_n=s.turn_n,plain_max=s.plain_max,r_over=s.r_over;const uint64_t turn_sum=s.turn_sum;
    const uint32_t r_min=s.r_min,r_evn=s.r_evn,gap_max=s.gap_max,gap_long=s.gap_long;
    uint32_t hist[kRenderBins];Stream::Over ev[kRenderEvents];
    for(int i=0;i<kRenderBins;++i)hist[i]=s.r_hist[i];
    for(uint32_t i=0;i<r_evn;++i)ev[i]=s.r_ev[i];
    const uint32_t svc_n=s.svc_n,wake_max=s.wake_max,drops=s.drops;const uint64_t svc_sum=s.svc_sum;const int r_core=s.r_core;
    const uint32_t wake_n=s.wake_n,ewake_n=s.ewake_n,ewake_max=s.ewake_max,r_cut=s.r_cut;const int32_t lead_min=s.lead_min;
    const uint32_t eofs=eof_n,eofs_busy=eof_busy,eofs_first=eof_first;
    counters_poll();flags_poll();
    const uint64_t steps=s.cnt[0].total,made=s.made,rises=s.cnt[1].total,exp=s.dir_rises,blocks=s.e.blocks;const uint32_t flags=s.flags,lcd_flags=s.lcd;
    portEXIT_CRITICAL(&lock);
    const unsigned stack=s.svc_task?unsigned(uxTaskGetStackHighWaterMark(s.svc_task)):0u;
    // The render task's own stack is held to the same bound as the esp_timer task's.
    const unsigned rstack=s.render_task?unsigned(uxTaskGetStackHighWaterMark(s.render_task)):0u;
    const bool rstack_ok=!s.render_task || rstack>1024;
    const unsigned rprio=s.render_task?unsigned(uxTaskPriorityGet(s.render_task)):0u;
    engine_off();
    const uint32_t max_us=(r_max+cpu-1)/cpu,avg_us=r_n?uint32_t(r_sum/r_n/cpu):0;
    const bool dscr=dscr_bits(flags)!=0;
    const bool ok=!step && quiet && r_n && entries==1 && !missed && ends==1 && steps==made && rises==exp && max_us<kRenderLimitUs && stack>1024 && rstack_ok && !udf_bits(flags) && !dscr && !stop.load();
    {
        char text[320];int at=0;
        for(int i=0;i<kRenderBins;++i)at+=snprintf(text+at,sizeof(text)-size_t(at),"%s%lu",i?",":"",(unsigned long)hist[i]);
        say("PRB:RHIST var=%lu burn=%lu bin_us=%lu r_n=%lu v=%s",(unsigned long)c.a[2],(unsigned long)c.a[1],(unsigned long)kRenderBinUs,(unsigned long)r_n,text);
        at=0;text[0]=0;
        for(uint32_t i=0;i<r_evn;++i)at+=snprintf(text+at,sizeof(text)-size_t(at),"%s%lu:%lu",i?",":"",(unsigned long)ev[i].ms,(unsigned long)((ev[i].took+cpu-1)/cpu));
        say("PRB:ROVER var=%lu burn=%lu limit_us=%lu r_over=%lu ev=%s",(unsigned long)c.a[2],(unsigned long)c.a[1],(unsigned long)kRenderLimitUs,(unsigned long)r_over,r_evn?text:"none");
    }
    if(c.a[2]>>6) {
        char text[400];int at=0;text[0]=0;
        for(uint32_t line=0;line<32u;++line) {
            if(!((ints>>line)&1u) || at>int(sizeof(text))-40)continue;
            at+=snprintf(text+at,sizeof(text)-size_t(at),"%s%lu:",at?",":"",(unsigned long)line);
            bool any=false;
            for(uint32_t i=0;i<uint32_t(ETS_MAX_INTR_SOURCE) && at<int(sizeof(text))-8;++i) {
                if((REG_READ(DR_REG_INTERRUPT_CORE0_BASE+4u*i)&31u)!=line)continue;
                at+=snprintf(text+at,sizeof(text)-size_t(at),"%s%lu",any?"+":"",(unsigned long)i);any=true;
            }
        }
        say("PRB:RLINES var=%lu ints=0x%lx v=%s",(unsigned long)c.a[2],(unsigned long)ints,text);
    }
    finish_more("PRB:MORE test=RENDER opt=%lu rcore=%d rstack=%u svc_avg=%lu svc_n=%lu r_wake=%lu drops=%lu case=%s load1=%lu,%lu,%lu ran_ms=%lld dscr=%d ends=%lu"
        " loadp=%lu,%lu,%u cut=%lu wake=%lu,%lu,%lu lead_min=%ld prio=%u hook=%d eof=%lu,%lu,%lu",
        (unsigned long)s.options,r_core,rstack,(unsigned long)(svc_n?uint32_t(svc_sum/svc_n/cpu):0u),(unsigned long)svc_n,(unsigned long)wake_max,(unsigned long)drops,
        render_case_text(render_case(c.a[2])),(unsigned long)c.a[3],(unsigned long)load_n,(unsigned long)load_pm,(long long)(ran/1000),dscr?1:0,(unsigned long)ends,
        (unsigned long)(c.a[3]?c.a[4]:0u),(unsigned long)(c.a[3]?c.a[5]:0u),unsigned(c.a[3]?load_prio:0),(unsigned long)r_cut,(unsigned long)wake_n,(unsigned long)ewake_n,(unsigned long)ewake_max,
        (long)(lead_min==INT32_MAX?-1:lead_min),rprio,s.hooked?1:0,(unsigned long)eofs,(unsigned long)eofs_busy,(unsigned long)eofs_first);
    finish("PRB:RENDER ok=%d step=%d ms=%lu burn=%lu blocks=%llu r_n=%lu r_max=%lu r_avg=%lu svc_max=%lu stack=%u missed=%lu entries=%lu steps=%llu made=%llu rises=%llu exp=%llu"
        " cpu=%lu dma=0x%lx udf=0x%lx lcd=0x%lx var=%lu quiet=%d r_over=%lu turn=%lu,%lu,%lu plain=%lu r_min=%lu gap=%lu,%lu ints=0x%lx hold=0x%lx usj=%lu,%lu aborted=%d",
        ok?1:0,step,(unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long long)blocks,(unsigned long)r_n,(unsigned long)max_us,(unsigned long)avg_us,
        (unsigned long)((svc_max+cpu-1)/cpu),stack,(unsigned long)missed,(unsigned long)entries,(unsigned long long)steps,(unsigned long long)made,
        (unsigned long long)rises,(unsigned long long)exp,(unsigned long)cpu,(unsigned long)flags,(unsigned long)udf_bits(flags),(unsigned long)lcd_flags,
        (unsigned long)c.a[2],quiet?1:0,(unsigned long)r_over,(unsigned long)((turn_max+cpu-1)/cpu),(unsigned long)(turn_n?uint32_t(turn_sum/turn_n/cpu):0u),(unsigned long)turn_n,
        (unsigned long)((plain_max+cpu-1)/cpu),(unsigned long)(r_n?r_min/cpu:0u),(unsigned long)gap_max,(unsigned long)gap_long,
        (unsigned long)ints,(unsigned long)hold,(unsigned long)(REG_READ(INTERRUPT_CORE0_USB_DEVICE_INT_MAP_REG)&31u),(unsigned long)(REG_READ(INTERRUPT_CORE1_USB_DEVICE_INT_MAP_REG)&31u),stop.load()?1:0);
}

// S1.9, the skew between two LCD lines. Line <a> on pad 0, line <b> on pad 1; a block with
// one 4.0 us high on both memory bits plays alone, <readings> times with both capture
// channels on the rising edge, then as often on the falling edge. A reading is the capture
// of pad 1 minus that of pad 0, in capture ticks (tps ticks are 0.5 us: 12.5 ns a tick at
// 80 MHz). Passes when no reading is further from zero than skew_ok allows (under 50 ns).
// What this can and cannot show:
//   The capture clock and the LCD clock come from the same PLL, so a reading does not
//   dither: it tells the skew to one tick, never finer, and the sum is no better mean.
//   The reading holds the two input paths (pad to capture) as well as the two output
//   paths. Run with a = b it shows the input paths alone; with a and b exchanged the output
//   skew changes sign and the input part does not.
//   The pads are the three free ones, not the STEP and DIR pads of the board: the skew of
//   those is S2's, with a logic analyser or a scope of 200 MS/s or more on two outputs.
void test_skew(const Command& c) {
    const int a=int(c.a[0]),b=int(c.a[1]);
    stream_start();
    portENTER_CRITICAL(&lock);s.manual=true;portEXIT_CRITICAL(&lock);
    r14lcd::route(kPadGpio[0],a);r14lcd::route(kPadGpio[1],b);
    uint32_t n[2]={0,0},lost=0,tps=0;int32_t lo[2]={INT32_MAX,INT32_MAX},hi[2]={INT32_MIN,INT32_MIN};int64_t sum[2]={0,0};int step=0;
    of=2*c.a[2];
    for(int edge=0;edge<2 && !step && !stop.load();++edge) {
        Capture cap;
        if(!capture_open(cap,kPadGpio[0],kPadGpio[1],edge==1)){capture_close(cap);step=edge+1;break;}
        tps=cap.tps;
        for(uint32_t i=0;i<c.a[2] && !stop.load();++i) {
            const uint32_t p0=cap_rise(),q0=cap_fall();      // channel 0 is pad 0, channel 1 pad 1
            if(!play_alone([a,b](uint16_t* w){render_pair(w,a,b);})){++lost;continue;}
            const uint32_t p1=cap_rise(),q1=cap_fall();
            if(p1==p0 || q1==q0){++lost;continue;}
            const int32_t d=int32_t(q1-p1);
            ++n[edge];sum[edge]+=d;
            if(d<lo[edge])lo[edge]=d;
            if(d>hi[edge])hi[edge]=d;
            done=uint32_t(edge)*c.a[2]+i;
        }
        capture_close(cap);
    }
    r14lcd::route(kPadGpio[0],0);r14lcd::route(kPadGpio[1],1);
    drain(100);resync();
    const Snap x=snap();
    portENTER_CRITICAL(&lock);s.manual=false;portEXIT_CRITICAL(&lock);
    const bool full=!step && !lost && n[0]==c.a[2] && n[1]==c.a[2];
    const bool ok=full && skew_ok(lo[0]<lo[1]?lo[0]:lo[1],hi[0]>hi[1]?hi[0]:hi[1],tps) && !udf_bits(x.flags) && !stop.load();
    finish("PRB:SKEW ok=%d step=%d a=%d b=%d n=%lu,%lu lost=%lu rise_min=%ld rise_max=%ld rise_sum=%lld fall_min=%ld fall_max=%ld fall_sum=%lld tps=%lu dma=0x%lx udf=0x%lx aborted=%d",
        ok?1:0,step,a,b,(unsigned long)n[0],(unsigned long)n[1],(unsigned long)lost,(long)(n[0]?lo[0]:0),(long)(n[0]?hi[0]:0),(long long)sum[0],
        (long)(n[1]?lo[1]:0),(long)(n[1]?hi[1]:0),(long long)sum[1],(unsigned long)tps,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),stop.load()?1:0);
}

// ── Step 4, second half: the board goes down while the stream runs ───────────────────────
// What is known at that moment is kept where a restart leaves it; the panic handler adds the
// pad counters (twice, 12 ms apart: the whole ring plays in 8 ms), the next boot the state
// of LCD_CAM and of the pads before anything else touched them, and the pad counters again
// (a restart of the CPUs resets neither LCD_CAM nor the counters nor the pads: IDF
// esp_system/port/soc/esp32s3/system_internal.c). Record and verdict: R14ProbeModel.h.
RTC_NOINIT_ATTR Last last;
volatile bool armed=false;
inline uint32_t pads_enabled() {
    uint32_t v=0;
    for(int pad=0;pad<kPads;++pad){const int g=kPadGpio[pad];v|=(g<32?(GPIO.enable>>g)&1u:(GPIO.enable1.val>>(g-32))&1u)<<pad;}
    return v;
}
// What stream_close does for the pads and LCD_CAM, by registers only (this runs before the
// drivers): the restart left the three pads driven by LCD_CAM and LCD_CAM clocked, and
// nothing in a boot would take them back. Pads first.
void boot_release() {
    for(int pad=0;pad<kPads;++pad) {
        const uint32_t g=uint32_t(kPadGpio[pad]);
        gpio_ll_output_disable(&GPIO,g);
        GPIO.func_out_sel_cfg[g].val=SIG_GPIO_OUT_IDX;
        gpio_ll_input_disable(&GPIO,g);
        gpio_ll_pullup_dis(&GPIO,g);
        if(g==3)gpio_ll_pulldown_dis(&GPIO,g);else gpio_ll_pulldown_en(&GPIO,g);      // the strap defaults, as pad_release
    }
    if(SYSTEM.perip_clk_en1.lcd_cam_clk_en) {
        lcd_ll_stop(lcd());lcd_ll_reset(lcd());lcd_ll_fifo_reset(lcd());
        lcd_ll_enable_clock(lcd(),false);
        SYSTEM.perip_clk_en1.lcd_cam_clk_en=0;      // no driver holds it at this point
    }
}
struct Boot {
    Boot() {
        if(last.magic!=kMagic)return;
        if(last.stage!=1){if(last.stage==2)last.stage=3;return;}
        last.stage=2;
        last.boot_clk=(SYSTEM.perip_clk_en0.pcnt_clk_en?1u:0u)|(SYSTEM.perip_clk_en1.lcd_cam_clk_en?2u:0u);
        for(int i=0;i<4;++i)last.b1[i]=(last.boot_clk&1u)?uint32_t(PCNT.cnt_unit[i].pulse_cnt_un):0u;
        last.boot_lcd=(last.boot_clk&2u)?LCD_CAM.lcd_user.val:0u;
        last.boot_enable=pads_enabled();last.boot_levels=0;
        for(int pad=0;pad<kPads;++pad) {
            const int g=kPadGpio[pad];
            last.boot_sel[pad]=GPIO.func_out_sel_cfg[g].val;
            const uint32_t in=g<32?(GPIO.in>>g)&1u:(GPIO.in1.val>>(g-32))&1u;
            last.boot_levels|=in<<pad;
        }
        esp_rom_delay_us(12000);
        for(int i=0;i<4;++i)last.b2[i]=(last.boot_clk&1u)?uint32_t(PCNT.cnt_unit[i].pulse_cnt_un):0u;
        boot_release();
        last.released=1;
    }
};
Boot boot;

void test_down(const Command& c) {
    stream_start();
    feed(RANDOM,0xd0e5u,7,UINT64_MAX,UINT64_MAX);
    vTaskDelay(pdMS_TO_TICKS(100));
    say("PRB:DOWN kind=%s the board restarts now; COM:PRB LAST? after it",c.verb==V_PANIC?"panic":c.verb==V_HANG?"hang":"reset");
    vTaskDelay(pdMS_TO_TICKS(100));       // the line leaves the board
    portENTER_CRITICAL(&lock);
    s.frozen=true;s.feed=false;          // nothing is linked from here on
    counters_poll();
    std::memset(&last,0,sizeof(last));
    last.kind=uint32_t(c.verb);
    for(int i=0;i<3;++i){last.hw[i]=uint32_t(s.cnt[i].hw);last.fire[i]=uint32_t(s.cnt[i].total);}
    last.linked[0]=uint32_t(s.chain.linked[0]);last.linked[1]=uint32_t(s.chain.linked[1]);
    for(int i=0;i<4;++i)last.at_fire[i]=uint32_t(raw(i));
    last.stage=1;last.magic=kMagic;armed=true;
    if(c.verb==V_HANG)for(;;){}          // interrupts off: the interrupt watchdog ends it
    portEXIT_CRITICAL(&lock);
    if(c.verb==V_PANIC)abort();
    esp_restart();
}
void print_last() {
    if(last.magic!=kMagic || !last.stage){say("PRB:LAST kind=none");return;}
    // What came out after the moment of the test, against what was linked and not yet out:
    // in the panic handler (out, extra) and at the next boot (b, xb). judge_down has the rules;
    // a plain restart passes no handler and is judged by the boot readings alone.
    const DownVerdict v=judge_down(last,last.kind==uint32_t(V_RESET));
    say("PRB:LAST kind=%s ok=%d judged=%d fresh=%d reason=%d hooked=%lu lnk0=%lu lnk1=%lu fire0=%lu fire1=%lu firef=%lu out0=%ld,%ld out1=%ld,%ld outf=%ld,%ld extra0=%ld extra1=%ld extraf=%ld"
        " b0=%ld b1=%ld bf=%ld xb0=%ld xb1=%ld xbf=%ld mov=%d clk=%lu boot_lcd_start=%lu boot_sel=%lu,%lu,%lu boot_en=%lu boot_lvl=%lu rel=%lu en_now=%lu",
        last.kind==uint32_t(V_PANIC)?"panic":last.kind==uint32_t(V_HANG)?"hang":"reset",v.ok?1:0,v.judged?1:0,last.stage==2?1:0,int(esp_reset_reason()),(unsigned long)last.hooked,
        (unsigned long)last.linked[0],(unsigned long)last.linked[1],(unsigned long)last.fire[0],(unsigned long)last.fire[1],(unsigned long)last.fire[2],
        v.out1[0],v.out2[0],v.out1[1],v.out2[1],v.out1[2],v.out2[2],v.extra[0],v.extra[1],v.extra[2],
        v.boot[0],v.boot[1],v.boot[2],v.extra_boot[0],v.extra_boot[1],v.extra_boot[2],v.moving?1:0,(unsigned long)last.boot_clk,
        (unsigned long)((last.boot_lcd>>27)&1u),(unsigned long)(last.boot_sel[0]&0x1ffu),(unsigned long)(last.boot_sel[1]&0x1ffu),(unsigned long)(last.boot_sel[2]&0x1ffu),
        (unsigned long)last.boot_enable,(unsigned long)last.boot_levels,(unsigned long)last.released,(unsigned long)pads_enabled());
}

// ── 1c. The three-state gate ─────────────────────────────────────────────────────────────
// IO3 only. slow: the same counts scaled by 1000 (4 ms interval, 1 ms pulses), placed by
// plain task code; full: 2 MHz, peak 4, with interrupts off from the peak that starts a
// repetition to the write that ends it. A repetition: LOW is in force (many latch events);
// d after a peak the gate is written (released, or HIGH), `hold` intervals later LOW again.
// d is in us (slow) or 0.1 us (full) and is swept d0..d1 by dstep.
void test_gate(const Command& c) {
    const bool slow=!c.a[0];const int latch=int(c.a[1]),type=int(c.a[2]),hold=int(c.a[4]);
    const int gpio=kPadGpio[0];
    const uint32_t scale=slow?1000:1;
    Counter plain,filtered;Capture cap;
    mcpwm_timer_handle_t timer=nullptr;mcpwm_oper_handle_t oper=nullptr;mcpwm_cmpr_handle_t cmp[2]={nullptr,nullptr};mcpwm_gen_handle_t gen=nullptr;
    bool running=false;int step=0;
    pad_drive(gpio);
    do {
        step=1;if(!counter_open(plain,gpio,0,0))break;
        step=2;if(!counter_open(filtered,gpio,900,1u<<plain.hw))break;
        step=3;if(!capture_open(cap,gpio))break;
        mcpwm_timer_config_t t={};t.group_id=1;t.clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT;t.resolution_hz=2000000;
        t.count_mode=MCPWM_TIMER_COUNT_MODE_UP_DOWN;t.period_ticks=8*scale;      // peak 4
        step=4;if(mcpwm_new_timer(&t,&timer)!=ESP_OK){timer=nullptr;break;}
        mcpwm_operator_config_t o={};o.group_id=1;
        step=5;if(mcpwm_new_operator(&o,&oper)!=ESP_OK){oper=nullptr;break;}
        MCPWM1.operators[0].gen_force.val=gate_force(kGateLow,kLatchNow);      // LOW before a pad is connected
        if(mcpwm_operator_connect_timer(oper,timer)!=ESP_OK)break;
        mcpwm_comparator_config_t cc={};cc.flags.update_cmp_on_tez=true;
        step=6;if(mcpwm_new_comparator(oper,&cc,&cmp[0])!=ESP_OK){cmp[0]=nullptr;break;}
        if(mcpwm_new_comparator(oper,&cc,&cmp[1])!=ESP_OK){cmp[1]=nullptr;break;}
        if(mcpwm_comparator_set_compare_value(cmp[0],1*scale)!=ESP_OK || mcpwm_comparator_set_compare_value(cmp[1],3*scale)!=ESP_OK)break;
        mcpwm_generator_config_t gc={};gc.gen_gpio_num=gpio;gc.flags.io_loop_back=1;
        step=7;if(mcpwm_new_generator(oper,&gc,&gen)!=ESP_OK){gen=nullptr;break;}
        // HIGH at A up, LOW at B up, HIGH at B down, LOW at A down.
        bool actions=true;
        for(int i=0;i<4;++i) {
            mcpwm_gen_compare_event_action_t a={};
            a.direction=i<2?MCPWM_TIMER_DIRECTION_UP:MCPWM_TIMER_DIRECTION_DOWN;
            a.comparator=cmp[(i==1 || i==2)?1:0];
            a.action=(i==0 || i==2)?MCPWM_GEN_ACTION_HIGH:MCPWM_GEN_ACTION_LOW;
            actions=mcpwm_generator_set_action_on_compare_event(gen,a)==ESP_OK && actions;
        }
        step=8;if(!actions)break;
        MCPWM1.operators[0].gen_force.val=gate_force(kGateLow,kLatchNow);      // LOW before the timer runs
        // The pulses made by hand to find the counters are not the gate's.
        plain.last=raw(plain.hw);plain.total=0;filtered.last=raw(filtered.hw);filtered.total=0;
        step=9;if(mcpwm_timer_enable(timer)!=ESP_OK)break;
        if(mcpwm_timer_start_stop(timer,MCPWM_TIMER_START_NO_STOP)!=ESP_OK){mcpwm_timer_disable(timer);break;}
        running=true;step=0;
    } while(false);
    uint32_t n=0,bad=0,filt_bad=0,wbad=0,first_n=0,sync_lost=0;
    int cnt_min=INT32_MAX,cnt_max=INT32_MIN;uint32_t w_min=UINT32_MAX,w_max=0,f_min=UINT32_MAX,f_max=0,bad_d_min=UINT32_MAX,bad_d_max=0;
    const int expected=gate_expected(type,hold);const bool judged=gate_judged(type,latch);
    if(!step) {
        const uint32_t cpu=esp_rom_get_cpu_ticks_per_us();
        const uint32_t interval=4*scale*cpu,unit=slow?cpu:cpu/10;
        const uint32_t nominal=(type==kGateHighPulse?uint32_t(hold)*8u:2u)*cap.tps*scale,tol=slow?16:3;
        vTaskDelay(pdMS_TO_TICKS(20));
        MCPWM1.operators[0].gen_force.val=gate_force(kGateLow,latch);
        vTaskDelay(pdMS_TO_TICKS(20));
        poll(plain);poll(filtered);
        const bool idle_ok=!plain.total && !filtered.total && !gpio_get_level(gpio_num_t(gpio));
        if(!idle_ok)++bad;
        uint32_t d=c.a[5];
        of=c.a[3];
        for(uint32_t rep=0;rep<c.a[3] && !stop.load();++rep) {
            poll(plain);poll(filtered);
            const uint64_t c0=plain.total,f0=filtered.total;
            const uint32_t fall0=cap_fall();
            uint32_t first=0;bool got=false,synced=true;
            if(!slow)portENTER_CRITICAL(&lock);
            MCPWM1.int_clr.val=kTep;
            uint32_t t0=cycles();
            while(!(MCPWM1.int_raw.val&kTep))if(cycles()-t0>3*interval){synced=false;break;}
            t0=cycles();
            while(cycles()-t0<d*unit){}
            MCPWM1.operators[0].gen_force.val=gate_force(type==kGateRelease?kGateOff:kGateHigh,latch);
            uint32_t t1=cycles();
            if(type==kGateHighRelease) {
                while(cycles()-t1<interval){}
                MCPWM1.operators[0].gen_force.val=gate_force(kGateOff,latch);
                t1+=interval;
            }
            const uint32_t length=uint32_t(hold)*interval;
            for(;;) {
                const uint32_t e=cycles()-t1;
                if(e>=length)break;
                if(!got){const uint32_t f=cap_fall();if(f!=fall0){first=f-cap_rise();got=true;}}
                if(slow && length-e>4000u*cpu)vTaskDelay(1);
            }
            MCPWM1.operators[0].gen_force.val=gate_force(kGateLow,latch);
            if(!slow)portEXIT_CRITICAL(&lock);
            if(slow)vTaskDelay(pdMS_TO_TICKS(14));else esp_rom_delay_us(30);
            poll(plain);poll(filtered);
            const int count=int(plain.total-c0),fcount=int(filtered.total-f0);
            const uint32_t fall1=cap_fall(),width=fall1-cap_rise();
            ++n;done=rep;
            if(!synced)++sync_lost;
            if(count<cnt_min)cnt_min=count;
            if(count>cnt_max)cnt_max=count;
            if(fcount!=count)++filt_bad;
            bool wrong=expected>=0 && count!=expected;
            if(count>0 && fall1!=fall0) {
                if(width<w_min)w_min=width;
                if(width>w_max)w_max=width;
                if(!got || first==0 || first>=0x80000000u){first=width;got=count==1;}
                if(got){++first_n;if(first<f_min)f_min=first;if(first>f_max)f_max=first;}
                if(type!=kGateHighRelease) {
                    const uint32_t e1=width>nominal?width-nominal:nominal-width,e2=!got?0:first>nominal?first-nominal:nominal-first;
                    if(e1>tol || e2>tol){++wbad;wrong=true;}
                }
            }
            if(wrong || fcount!=count) {
                if(expected>=0 && count!=expected)++bad;
                if(d<bad_d_min)bad_d_min=d;
                if(d>bad_d_max)bad_d_max=d;
            }
            d+=c.a[7];if(d>c.a[6])d=c.a[5];
            if(slow || (rep&63)==63)vTaskDelay(1);
        }
        MCPWM1.operators[0].gen_force.val=gate_force(kGateLow,kLatchNow);
    }
    if(running){mcpwm_timer_start_stop(timer,MCPWM_TIMER_STOP_EMPTY);vTaskDelay(pdMS_TO_TICKS(10));mcpwm_timer_disable(timer);}
    if(gen)mcpwm_del_generator(gen);
    if(cmp[0])mcpwm_del_comparator(cmp[0]);
    if(cmp[1])mcpwm_del_comparator(cmp[1]);
    if(oper)mcpwm_del_operator(oper);
    if(timer)mcpwm_del_timer(timer);
    const uint32_t tps=cap.tps;
    capture_close(cap);counter_close(filtered);counter_close(plain);
    pad_release(gpio);
    if(step){finish("PRB:GATE ok=0 step=%d",step);return;}
    const bool ok=n==c.a[3] && !bad && !filt_bad && !wbad && !sync_lost && !stop.load();
    finish("PRB:GATE ok=%d judged=%d step=0 speed=%lu latch=%d type=%d hold=%d n=%lu exp=%d cnt_min=%d cnt_max=%d bad=%lu filt_bad=%lu wbad=%lu bad_d_min=%ld bad_d_max=%ld"
        " w_min=%lu w_max=%lu f_n=%lu f_min=%lu f_max=%lu sync_lost=%lu tps=%lu aborted=%d",
        ok?1:0,judged?1:0,(unsigned long)c.a[0],latch,type,hold,(unsigned long)n,expected,n?cnt_min:0,n?cnt_max:0,(unsigned long)bad,(unsigned long)filt_bad,(unsigned long)wbad,
        bad_d_min==UINT32_MAX?-1L:long(bad_d_min),bad_d_min==UINT32_MAX?-1L:long(bad_d_max),
        (unsigned long)(w_max?w_min:0),(unsigned long)w_max,(unsigned long)first_n,(unsigned long)(first_n?f_min:0),(unsigned long)f_max,(unsigned long)sync_lost,(unsigned long)tps,stop.load()?1:0);
}

const char* name(Verb v) {
    return v==V_OPEN?"open":v==V_CLOSE?"close":v==V_RUN?"run":v==V_WIDTH?"width":v==V_LEAD?"lead":v==V_STALL?"stall":v==V_CYCLE?"cycle":
           v==V_PANIC?"panic":v==V_HANG?"hang":v==V_RESET?"reset":v==V_GATE?"gate":
           v==V_WALK?"walk":v==V_ADDR?"addr":v==V_STOPS?"stops":v==V_LIVE?"live":v==V_UNDER?"under":v==V_RENDER?"render":v==V_SKEW?"skew":"none";
}
void task(void*) {
    Command c;
    for(;;) {
        if(xQueueReceive(jobs,&c,portMAX_DELAY)!=pdTRUE)continue;
        done=0;of=0;
        portENTER_CRITICAL(&lock);std::strcpy(more,"PRB:MORE none");portEXIT_CRITICAL(&lock);
        switch(c.verb) {
        case V_OPEN:test_open(c);break;
        case V_CLOSE:test_close();break;
        case V_RUN:test_run(c);break;
        case V_WIDTH:test_width(c);break;
        case V_LEAD:test_lead(c);break;
        case V_STALL:test_stall(c);break;
        case V_CYCLE:test_cycle(c);break;
        case V_PANIC:case V_HANG:case V_RESET:test_down(c);break;
        case V_GATE:test_gate(c);break;
        case V_WALK:test_walk(c);break;
        case V_ADDR:test_addr(c);break;
        case V_STOPS:test_stops(c);break;
        case V_LIVE:test_live(c);break;
        case V_UNDER:test_under(c);break;
        case V_RENDER:test_render(c);break;
        case V_SKEW:test_skew(c);break;
        default:break;
        }
        // A test leaves the stream in its idle block, nothing fed.
        if(s.open)drain(50);
        test="none";busy.store(false);
    }
}
}

void r14_probe_command(const char* text,const std::atomic<bool>& held) {
    // COM:PRB ENG ...: the stream engine on the twelve pads (R14StreamEngine.h).
    if(!std::strncmp(text," ENG",4) && (text[4]==0 || text[4]==' ' || text[4]=='?')){r14_stream_engine_command(text+4,held,busy,s.open);return;}
    Command c;
    if(!parse(text,c) || c.verb==V_ENTER || c.verb==V_EXIT){say("COM:ERR invalid command or bounds");return;}
    const bool hold=held.load();
    const Refusal r=admit(c.verb,hold,s.open,busy.load(),s.words!=kBlockSamples);
    if(r!=R_OK){say("COM:ERR probe: %s",refusal_text(r));return;}
    if(c.verb==V_STATUS) {
        uint64_t n[5];uint32_t v[5];
        portENTER_CRITICAL(&lock);
        n[0]=s.chain.linked[0];n[1]=s.cnt[0].total;n[2]=s.cnt[1].total;n[3]=s.cnt[2].total;n[4]=s.chain.blocks;
        v[0]=s.chain.entries;v[1]=s.chain.missed;v[2]=s.live_bad;v[3]=s.flags;v[4]=s.lcd;
        portEXIT_CRITICAL(&lock);
        say("PRB:hold=%d open=%d busy=%d test=%s done=%lu of=%lu stop=%d lnk0=%llu cnt0=%llu cnt1=%llu filt=%llu blocks=%llu entries=%lu missed=%lu live_bad=%lu dma=0x%lx udf=0x%lx lcd=0x%lx time_us=%lld",
            hold?1:0,s.open?1:0,busy.load()?1:0,test,(unsigned long)done,(unsigned long)of,stop.load()?1:0,
            (unsigned long long)n[0],(unsigned long long)n[1],(unsigned long long)n[2],(unsigned long long)n[3],(unsigned long long)n[4],
            (unsigned long)v[0],(unsigned long)v[1],(unsigned long)v[2],(unsigned long)v[3],(unsigned long)udf_bits(v[3]),(unsigned long)v[4],(long long)now_us());
        return;
    }
    if(c.verb==V_RESULT) {
        char line[504];
        portENTER_CRITICAL(&lock);std::memcpy(line,result,sizeof(line));portEXIT_CRITICAL(&lock);
        line[sizeof(line)-1]=0;cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),int(std::strlen(line)));return;
    }
    if(c.verb==V_MORE) {
        char line[504];
        portENTER_CRITICAL(&lock);std::memcpy(line,more,sizeof(line));portEXIT_CRITICAL(&lock);
        line[sizeof(line)-1]=0;cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),int(std::strlen(line)));return;
    }
    if(c.verb==V_LAST){print_last();return;}
    if(c.verb==V_HIST) {
        // 16 bins of the last width test from <first>; a bin is a width in 0.5 us samples,
        // bin 65 everything longer than 64.
        uint32_t v[16]={},n,off,shorts,torn;
        portENTER_CRITICAL(&lock);
        const uint32_t* h=c.a[0]?hist.low:hist.high;
        for(int i=0;i<16;++i)if(int(c.a[1])+i<kBins)v[i]=h[c.a[1]+uint32_t(i)];
        n=hist.n;off=hist.off;shorts=hist.shorts;torn=hist.torn;
        portEXIT_CRITICAL(&lock);
        say("PRB:HIST t=%lu first=%lu v=%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu n=%lu off=%lu short=%lu torn=%lu",
            (unsigned long)c.a[0],(unsigned long)c.a[1],(unsigned long)v[0],(unsigned long)v[1],(unsigned long)v[2],(unsigned long)v[3],(unsigned long)v[4],
            (unsigned long)v[5],(unsigned long)v[6],(unsigned long)v[7],(unsigned long)v[8],(unsigned long)v[9],(unsigned long)v[10],(unsigned long)v[11],
            (unsigned long)v[12],(unsigned long)v[13],(unsigned long)v[14],(unsigned long)v[15],(unsigned long)n,(unsigned long)off,(unsigned long)shorts,(unsigned long)torn);
        return;
    }
    if(c.verb==V_STOP){stop.store(true);r14_stream_engine_abort();say("PRB:STOP requested");return;}
    if(r14_stream_engine_open()){say("COM:ERR probe: the stream engine has the pads");return;}
    // A test: run by the probe task (created at the first one), one at a time. The hold is
    // looked at again with the claim taken: COM:PRB EXIT may have given it back since.
    const Refusal claim=claim_start(busy,held);
    if(claim!=R_OK){say("COM:ERR probe: %s",refusal_text(claim));return;}
    if(!jobs) {
        jobs=xQueueCreate(1,sizeof(Command));
        if(!jobs || xTaskCreatePinnedToCore(task,"r14probe",8192,nullptr,2,nullptr,0)!=pdPASS){busy.store(false);say("COM:ERR probe: no task");return;}
    }
    stop.store(false);test=name(c.verb);
    if(xQueueSend(jobs,&c,0)!=pdTRUE){test="none";busy.store(false);say("COM:ERR probe: no task");return;}
    say("PRB:START test=%s",name(c.verb));
}
bool r14_probe_release(std::atomic<bool>& held){return claim_release(busy,held,[]{return s.open || r14_stream_engine_dry();});}
void r14_probe_abort(){stop.store(true);r14_stream_engine_abort();}
// The pad counters as the panic finds them and 12 ms later. ROM and registers only.
extern "C" void IRAM_ATTR r14_probe_panic_hook(void) {
    if(!armed || last.magic!=kMagic || last.hooked)return;
    for(int i=0;i<4;++i)last.p1[i]=PCNT.cnt_unit[i].pulse_cnt_un;
    esp_rom_delay_us(12000);
    for(int i=0;i<4;++i)last.p2[i]=PCNT.cnt_unit[i].pulse_cnt_un;
    last.hooked=1;
}
