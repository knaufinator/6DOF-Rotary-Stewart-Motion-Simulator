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
#include "R14Probe.h"
#include "R14ProbeModel.h"
#include "CobsTransport.h"
#include "debug_uart.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_cap.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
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
constexpr uint32_t kMagic=0x5072b0e2u;
constexpr uint32_t kTep=1u<<6;         // MCPWM int_raw: timer 0 at its peak
constexpr int kLeads=16;
const int16_t kLead[kLeads]={450,400,350,300,250,200,150,100,75,50,40,30,20,15,10,5};

portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> busy{false},stop{false};
QueueHandle_t jobs=nullptr;
char result[504]="PRB:RESULT none";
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
inline void poll(Counter& c){const int v=raw(c.hw);int d=v-c.last;if(d<0)d+=kLimit;c.total+=uint64_t(d);c.last=v;}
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

// ── Width capture: MCPWM group 1, rising edges on channel 0, falling on channel 1 ────────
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
bool capture_open(Capture& c,int gpio) {
    mcpwm_capture_timer_config_t t={};t.group_id=1;t.clk_src=MCPWM_CAPTURE_CLK_SRC_DEFAULT;
    if(mcpwm_new_capture_timer(&t,&c.timer)!=ESP_OK){c.timer=nullptr;return false;}
    mcpwm_capture_channel_config_t ch={};ch.gpio_num=gpio;ch.prescale=1;ch.flags.pos_edge=1;ch.flags.pull_down=1;
    if(mcpwm_new_capture_channel(c.timer,&ch,&c.rise)!=ESP_OK){c.rise=nullptr;return false;}
    ch.flags.pos_edge=0;ch.flags.neg_edge=1;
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
    bool open=false,bus=false,connected=false;
    uint32_t options=0;int32_t guard=2000;
    uint16_t* blk[kRing+1]={};        // kRing blocks, then the all-low block; one allocation each (2 kB: fits a fragmented heap)
    dma_descriptor_t* desc=nullptr;   // kDescs
    gdma_channel_handle_t dma=nullptr;int ch=0;
    esp_timer_handle_t timer=nullptr;
    Counter cnt[3];                   // pad 0, pad 1, pad 0 behind the 900 ns filter
    Chain chain;
    // The renderer: fed by the service while feed is set.
    bool feed=false,frozen=false,manual=false;
    Pattern pattern=RANDOM;uint32_t pad_mask=7;Rng rng;
    uint64_t index=0,stop_index=0,made=0,target=0;
    uint32_t flags=0,lcd=0,live_bad=0;int64_t opened=0;
};
Stream s;
WidthHist hist;

inline lcd_cam_dev_t* lcd(){return LCD_LL_GET_HW(0);}
inline uint16_t* block(int d){return s.blk[d];}
inline void apply(const Chain::Patch* p,int n){for(int i=0;i<n;++i)s.desc[p[i].desc].next=&s.desc[p[i].next];}
inline void describe(int d,const uint16_t* buffer,int next) {
    dma_descriptor_t& x=s.desc[d];
    x.dw0.size=kBlockSamples*2;x.dw0.length=kBlockSamples*2;x.dw0.err_eof=0;
    x.dw0.suc_eof=(d<kRing && (s.options&1))?1:0;x.dw0.owner=1;
    x.buffer=const_cast<uint16_t*>(buffer);x.next=&s.desc[next];
}
// With the lock held.
inline void flags_poll() {
    gdma_dev_t* g=GDMA_LL_GET_HW(0);
    const uint32_t f=gdma_ll_tx_get_interrupt_status(g,uint32_t(s.ch),true);
    if(f){gdma_ll_tx_clear_interrupt_status(g,uint32_t(s.ch),f);s.flags|=f;}
    const uint32_t l=LCD_CAM.lc_dma_int_raw.val;
    if(l){lcd_ll_clear_interrupt_status(lcd(),l);s.lcd|=l;}
}
inline void counters_poll(){for(int i=0;i<3;++i)poll(s.cnt[i]);}

// Every 250 us, in the esp_timer task. A flash write holds it up for as long as the write
// takes: the stream then falls into the idle block by itself and is entered again later.
void service(void*) {
    Chain::Patch p[4];
    portENTER_CRITICAL(&lock);
    if(!s.open){portEXIT_CRITICAL(&lock);return;}
    const int64_t t1=now_us();
    counters_poll();flags_poll();
    const int64_t t2=now_us();
    if(s.frozen){portEXIT_CRITICAL(&lock);return;}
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
        const int d=need?s.chain.free_block():-1;
        const uint64_t index=s.index;
        portEXIT_CRITICAL(&lock);
        if(d<0)break;
        uint32_t counts[kPads];
        render(block(d),s.pattern,uint32_t(index),s.pad_mask,s.rng,counts);      // the block is free: nothing reads it
        portENTER_CRITICAL(&lock);
        describe(d,block(d),s.chain.idle);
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
bool drain(int ms) {
    portENTER_CRITICAL(&lock);s.feed=false;portEXIT_CRITICAL(&lock);
    for(int i=0;i<ms;++i) {
        portENTER_CRITICAL(&lock);
        const bool quiet=s.chain.quiet(now_us()) && s.chain.restore<0;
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
// Descriptors as at rest, DMA and LCD started on the idle block, chain and counters at zero.
void stream_start() {
    portENTER_CRITICAL(&lock);s.frozen=true;s.feed=false;portEXIT_CRITICAL(&lock);
    for(int d=0;d<kRing;++d)describe(d,block(d),kIdleY);
    describe(kIdleX,block(kRing),kIdleX);describe(kIdleY,block(kRing),kIdleY);
    gdma_stop(s.dma);gdma_reset(s.dma);
    lcd_ll_stop(lcd());lcd_ll_reset(lcd());lcd_ll_fifo_reset(lcd());
    lcd_ll_set_phase_cycles(lcd(),0,0,1);lcd_ll_set_blank_cycles(lcd(),1,1);
    gdma_start(s.dma,intptr_t(&s.desc[kIdleX]));
    esp_rom_delay_us(1);
    portENTER_CRITICAL(&lock);
    const int64_t t=now_us();
    lcd_ll_start(lcd());
    s.chain.reset(t,s.guard,kSettleUs);
    for(int i=0;i<3;++i){s.cnt[i].last=raw(s.cnt[i].hw);s.cnt[i].total=0;}
    s.flags=0;s.lcd=0;s.live_bad=0;s.manual=false;s.frozen=false;s.opened=t;
    portEXIT_CRITICAL(&lock);
}
void stream_close() {
    if(s.timer){esp_timer_stop(s.timer);esp_timer_delete(s.timer);s.timer=nullptr;}
    portENTER_CRITICAL(&lock);s.open=false;s.feed=false;portEXIT_CRITICAL(&lock);
    if(s.bus)lcd_ll_stop(lcd());
    if(s.dma) {
        gdma_stop(s.dma);gdma_reset(s.dma);
        if(s.connected)gdma_disconnect(s.dma);
        gdma_del_channel(s.dma);s.dma=nullptr;s.connected=false;
    }
    // Not driven from here on; the pulls are set last (deleting a counter turns them off).
    for(int pad=0;pad<kPads;++pad)gpio_set_direction(gpio_num_t(kPadGpio[pad]),GPIO_MODE_DISABLE);
    if(s.bus) {
        lcd_ll_reset(lcd());lcd_ll_fifo_reset(lcd());
        lcd_ll_enable_clock(lcd(),false);
        PERIPH_RCC_RELEASE_ATOMIC(PERIPH_LCD_CAM_MODULE,ref){if(ref==0){lcd_ll_enable_bus_clock(0,false);}}
        s.bus=false;
    }
    for(int i=0;i<3;++i)counter_close(s.cnt[i]);
    for(int pad=0;pad<kPads;++pad)pad_release(kPadGpio[pad]);
    for(int d=0;d<=kRing;++d)if(s.blk[d]){heap_caps_free(s.blk[d]);s.blk[d]=nullptr;}
    if(s.desc){heap_caps_free(s.desc);s.desc=nullptr;}
}
// 0: open. Else the step that failed; everything is taken down again.
int stream_open(uint32_t options,int32_t guard) {
    s.options=options;s.guard=guard;
    s.desc=static_cast<dma_descriptor_t*>(heap_caps_calloc(kDescs,sizeof(dma_descriptor_t),MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
    if(!s.desc)return 1;
    for(int d=0;d<=kRing;++d) {
        s.blk[d]=static_cast<uint16_t*>(heap_caps_calloc(kBlockSamples,sizeof(uint16_t),MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
        if(!s.blk[d])return 1;
    }
    for(int pad=0;pad<kPads;++pad)pad_drive(kPadGpio[pad]);
    if(!counter_open(s.cnt[0],kPadGpio[0],0,0))return 2;
    if(!counter_open(s.cnt[1],kPadGpio[1],0,1u<<s.cnt[0].hw))return 3;
    if(!counter_open(s.cnt[2],kPadGpio[0],900,(1u<<s.cnt[0].hw)|(1u<<s.cnt[1].hw)))return 4;
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE,ref){if(ref==0){lcd_ll_enable_bus_clock(0,true);lcd_ll_reset_register(0);}}
    s.bus=true;
    lcd_ll_enable_clock(lcd(),true);                     // these three are LCD_CAM registers on this chip
    lcd_ll_select_clk_src(lcd(),LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(lcd(),40,0,0);          // 160 MHz / 40 = 4 MHz
    lcd_ll_reset(lcd());lcd_ll_fifo_reset(lcd());
    lcd_ll_clear_interrupt_status(lcd(),UINT32_MAX);
    lcd_ll_enable_rgb_mode(lcd(),false);
    lcd_ll_enable_rgb_yuv_convert(lcd(),false);
    lcd_ll_set_dma_read_stride(lcd(),16);
    lcd_ll_set_data_wire_width(lcd(),16);
    lcd_ll_set_swizzle_mode(lcd(),LCD_LL_SWIZZLE_AB2BA);
    lcd_ll_enable_swizzle(lcd(),false);
    lcd_ll_reverse_dma_data_bit_order(lcd(),false);
    lcd_ll_enable_output_always_on(lcd(),true);
    lcd_ll_set_pixel_clock_prescale(lcd(),2);            // 2 MHz samples
    gdma_channel_alloc_config_t alloc={};alloc.direction=GDMA_CHANNEL_DIRECTION_TX;
    if(gdma_new_ahb_channel(&alloc,&s.dma)!=ESP_OK){s.dma=nullptr;return 5;}
    gdma_trigger_t trigger={};trigger.periph=GDMA_TRIG_PERIPH_LCD;trigger.instance_id=SOC_GDMA_TRIG_PERIPH_LCD0;trigger.bus_id=SOC_GDMA_TRIG_PERIPH_LCD0_BUS;
    if(gdma_connect(s.dma,trigger)!=ESP_OK)return 6;
    s.connected=true;
    gdma_strategy_config_t strategy={};strategy.owner_check=false;strategy.auto_update_desc=(options&2)!=0;
    gdma_transfer_config_t transfer={};transfer.max_data_burst_size=16;transfer.access_ext_mem=false;
    if(gdma_apply_strategy(s.dma,&strategy)!=ESP_OK || gdma_config_transfer(s.dma,&transfer)!=ESP_OK ||
       gdma_get_group_channel_id(s.dma,nullptr,&s.ch)!=ESP_OK)return 7;
    stream_start();
    for(int pad=0;pad<kPads;++pad)esp_rom_gpio_connect_out_signal(uint32_t(kPadGpio[pad]),uint32_t(LCD_DATA_OUT0_IDX+pad),false,false);
    esp_timer_create_args_t timer={};timer.callback=service;timer.name="r14probe";timer.skip_unhandled_events=true;
    if(esp_timer_create(&timer,&s.timer)!=ESP_OK){s.timer=nullptr;return 8;}
    portENTER_CRITICAL(&lock);s.open=true;portEXIT_CRITICAL(&lock);
    if(esp_timer_start_periodic(s.timer,250)!=ESP_OK)return 9;
    return 0;
}
int pad_levels(){int v=0;for(int pad=0;pad<kPads;++pad)v|=gpio_get_level(gpio_num_t(kPadGpio[pad]))<<pad;return v;}

void test_open(const Command& c) {
    const int step=stream_open(c.a[0],int32_t(c.a[1]));
    if(step) {
        stream_close();
        finish("PRB:OPEN ok=0 step=%d free=%u largest=%u",step,unsigned(heap_caps_get_free_size(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL)),
               unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL)));
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    const Snap x=snap();
    const bool ok=!x.cnt[0] && !x.cnt[1] && !x.cnt[2] && !pad_levels();
    finish("PRB:OPEN ok=%d step=0 options=%lu guard=%ld want=%d ch=%d units=%d,%d,%d cnt0=%llu cnt1=%llu filt=%llu lvl=%d dma=0x%lx udf=0x%lx lcd=0x%lx",
        ok?1:0,(unsigned long)s.options,(long)s.guard,s.chain.want(),s.ch,s.cnt[0].hw,s.cnt[1].hw,s.cnt[2].hw,
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],pad_levels(),(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),(unsigned long)x.lcd);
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
    nvs_handle_t store=0;bool nvs=(c.a[2]&1) && nvs_open("r14probe",NVS_READWRITE,&store)==ESP_OK;
    uint32_t pauses=0,bad=0,bad_at=0,writes=0,lines=0;int64_t d0=0,d1=0,df=0;
    uint64_t blocks=0;int64_t load_at=t0,line_at=t0;bool late=false;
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
            if(nvs && t-load_at>=500000){load_at=t;nvs_set_u32(store,"n",++writes);nvs_commit(store);}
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
    const bool ok=!bad && !late && !x.live_bad && !stop.load() && x.linked[0]>=c.pulses;
    finish("PRB:RUN ok=%d seed=%lu pulses=%llu blocks=%llu lnk0=%llu lnk1=%llu cnt0=%llu cnt1=%llu filt=%llu pauses=%lu bad=%lu bad_at=%lu d0=%lld d1=%lld df=%lld"
        " entries=%lu missed=%lu live_bad=%lu late=%d dma=0x%lx udf=0x%lx lcd=0x%lx load=%lu nvs=%lu lines=%lu us=%lld aborted=%d",
        ok?1:0,(unsigned long)c.a[0],(unsigned long long)c.pulses,(unsigned long long)x.blocks,(unsigned long long)x.linked[0],(unsigned long long)x.linked[1],
        (unsigned long long)x.cnt[0],(unsigned long long)x.cnt[1],(unsigned long long)x.cnt[2],(unsigned long)pauses,(unsigned long)bad,(unsigned long)bad_at,
        (long long)d0,(long long)d1,(long long)df,(unsigned long)x.entries,(unsigned long)x.missed,(unsigned long)x.live_bad,late?1:0,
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
        else std::memset(block(d),0,kBlockSamples*sizeof(uint16_t));
        if(!i){put_high(block(d),0,2,1);counts[1]=1;block(d)[2]&=uint16_t(~pad_bits(1));}
        describe(d,block(d),s.chain.idle);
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
    gdma_dev_t* g=GDMA_LL_GET_HW(0);
    of=c.a[0]*kLeads;
    for(uint32_t rep=0;rep<c.a[0]*kLeads && !stop.load();++rep) {
        const int li=int(rep%kLeads);
        if(!drain(100)){++lost;continue;}
        int ids[kRing];int64_t entered=0,marker=0,written=0,eof_at=0;uint32_t eof_desc=0;
        portENTER_CRITICAL(&lock);
        counters_poll();
        const uint64_t c0=s.cnt[0].total;
        const int made=manual_chain(n,false,ids,entered);
        const int mark0=raw(s.cnt[1].hw);
        portEXIT_CRITICAL(&lock);
        if(made!=n){++lost;continue;}
        // The marker: interrupts off from the entry on, so its time is good to the loop.
        portENTER_CRITICAL(&lock);
        const int64_t limit=entered+s.guard+3*kBlockUs;
        for(int64_t t=now_us();t<limit;t=now_us())if(raw(s.cnt[1].hw)!=mark0){marker=t;break;}
        if(marker) {
            gdma_ll_tx_clear_interrupt_status(g,uint32_t(s.ch),GDMA_LL_EVENT_TX_EOF);
            const int64_t target=marker+int64_t(n-1)*kBlockUs,at=target-kLead[li];
            for(int64_t t=now_us();t<at;t=now_us()) {
                if(!eof_at && (gdma_ll_tx_get_interrupt_status(g,uint32_t(s.ch),true)&GDMA_LL_EVENT_TX_EOF)){eof_at=t;eof_desc=gdma_ll_tx_get_eof_desc_addr(g,uint32_t(s.ch));}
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
            if(eof_desc==uint32_t(uintptr_t(&s.desc[ids[0]]))) {
                const int32_t ahead=int32_t(marker+kBlockUs-eof_at);++eof_n;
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
        "%s dma=0x%lx udf=0x%lx aborted=%d",
        reps && !lost && ent_max<=s.guard+kBlockUs && !stop.load()?1:0,(unsigned long)reps,(unsigned long)lost,n,(long)s.guard,(long)(reps?ent_min:0),(long)(reps?ent_max:0),
        (unsigned long)eof_n,(unsigned long)eof_other,(long)(eof_n?eof_min:0),(long)(eof_n?eof_max:0),(long)(reps?act_min:0),(long)(reps?act_max:0),
        table,(unsigned long)x.flags,(unsigned long)udf_bits(x.flags),stop.load()?1:0);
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
        if(c.a[1]==2){lcd_ll_reset(lcd());gdma_reset(s.dma);} else lcd_ll_stop(lcd());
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
           v==V_PANIC?"panic":v==V_HANG?"hang":v==V_RESET?"reset":v==V_GATE?"gate":"none";
}
void task(void*) {
    Command c;
    for(;;) {
        if(xQueueReceive(jobs,&c,portMAX_DELAY)!=pdTRUE)continue;
        done=0;of=0;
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
        default:break;
        }
        // A test leaves the stream in its idle block, nothing fed.
        if(s.open)drain(50);
        test="none";busy.store(false);
    }
}
}

void r14_probe_command(const char* text,const std::atomic<bool>& held) {
    Command c;
    if(!parse(text,c) || c.verb==V_ENTER || c.verb==V_EXIT){say("COM:ERR invalid command or bounds");return;}
    const bool hold=held.load();
    const Refusal r=admit(c.verb,hold,s.open,busy.load());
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
    if(c.verb==V_STOP){stop.store(true);say("PRB:STOP requested");return;}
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
bool r14_probe_release(std::atomic<bool>& held){return claim_release(busy,held,[]{return s.open;});}
void r14_probe_abort(){stop.store(true);}
// The pad counters as the panic finds them and 12 ms later. ROM and registers only.
extern "C" void IRAM_ATTR r14_probe_panic_hook(void) {
    if(!armed || last.magic!=kMagic || last.hooked)return;
    for(int i=0;i<4;++i)last.p1[i]=PCNT.cnt_unit[i].pulse_cnt_un;
    esp_rom_delay_us(12000);
    for(int i=0;i<4;++i)last.p2[i]=PCNT.cnt_unit[i].pulse_cnt_un;
    last.hooked=1;
}
