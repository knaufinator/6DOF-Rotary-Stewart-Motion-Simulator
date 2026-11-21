// See R14LcdStream.h. The register sequence is the one the stage-1 probe was measured with
// (PLAN-500K.md 1b); what S1 adds is marked.
#include "R14LcdStream.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include <cstring>
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "soc/gpio_sig_map.h"
#include "soc/soc_caps.h"

namespace r14lcd {
Transport hw;
namespace {
inline lcd_cam_dev_t* dev(){return LCD_LL_GET_HW(0);}
constexpr int kFreePads[3]={3,45,46};      // U2 pins 15, 26, 16: each an empty net
static_assert(LCD_DATA_OUT15_IDX==LCD_DATA_OUT0_IDX+kLines-1,"the LCD data signals are in a row");
EofFn eof_fn=nullptr;
bool eof_isr(gdma_channel_handle_t,gdma_event_data_t*,void*){const EofFn fn=eof_fn;return fn && fn();}
}

bool eof_hook(EofFn fn) {
    if(!hw.dma)return false;
    eof_fn=fn;
    gdma_tx_event_callbacks_t cbs={};cbs.on_trans_eof=eof_isr;
    const bool ok=gdma_register_tx_event_callbacks(hw.dma,&cbs,nullptr)==ESP_OK;
    eof_irq(false);
    return ok;
}

namespace {
uint8_t* lent_mem=nullptr;uint32_t lent_bytes=0;
bool lent_blk[kDescs]={};
}
void lend(void* mem,uint32_t bytes) {
    if(hw.desc)return;                 // open: what it stands on is not changed
    const bool ok=mem && !(uintptr_t(mem)&3u) && esp_ptr_dma_capable(mem) && esp_ptr_internal(mem);
    lent_mem=ok?static_cast<uint8_t*>(mem):nullptr;lent_bytes=ok?bytes:0;
}
int lent_blocks(){int n=0;for(int d=0;d<kDescs;++d)if(hw.blk[d] && lent_blk[d])++n;return n;}
int open(int words,uint32_t options) {
    if(words!=500 && words!=1000 && words!=2000)return 1;      // 4000 bytes is the most one descriptor holds here
    hw.words=words;hw.options=options;
    hw.desc=static_cast<dma_descriptor_t*>(heap_caps_calloc(kDescs,sizeof(dma_descriptor_t),MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
    if(!hw.desc)return 1;
    for(int d=0;d<kDescs;++d) {
        const uint32_t size=uint32_t(words)*sizeof(uint16_t),at=uint32_t(d)*size;
        lent_blk[d]=lent_mem && at+size<=lent_bytes;
        if(lent_blk[d]){hw.blk[d]=reinterpret_cast<uint16_t*>(lent_mem+at);std::memset(hw.blk[d],0,size);}
        else hw.blk[d]=static_cast<uint16_t*>(heap_caps_calloc(size_t(words),sizeof(uint16_t),MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL));
        if(!hw.blk[d])return 1;
    }
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE,ref){if(ref==0){lcd_ll_enable_bus_clock(0,true);lcd_ll_reset_register(0);}}
    hw.bus=true;
    lcd_ll_enable_clock(dev(),true);                     // these three are LCD_CAM registers on this chip
    lcd_ll_select_clk_src(dev(),LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(dev(),40,0,0);          // 160 MHz / 40 = 4 MHz
    lcd_ll_reset(dev());lcd_ll_fifo_reset(dev());
    lcd_ll_clear_interrupt_status(dev(),UINT32_MAX);
    lcd_ll_enable_rgb_mode(dev(),false);
    lcd_ll_enable_rgb_yuv_convert(dev(),false);
    lcd_ll_set_dma_read_stride(dev(),16);
    lcd_ll_set_data_wire_width(dev(),16);
    lcd_ll_set_swizzle_mode(dev(),LCD_LL_SWIZZLE_AB2BA);
    lcd_ll_enable_swizzle(dev(),false);                                        // lcd_8bits_order = 0, written
    lcd_ll_swap_dma_data_byte_order(dev(),(options&kSwapBytes)!=0);            // lcd_byte_order, written (S1)
    lcd_ll_reverse_dma_data_bit_order(dev(),false);
    lcd_ll_enable_output_always_on(dev(),true);
    lcd_ll_set_pixel_clock_prescale(dev(),2);            // 2 MHz words
    gdma_channel_alloc_config_t alloc={};alloc.direction=GDMA_CHANNEL_DIRECTION_TX;
    if(gdma_new_ahb_channel(&alloc,&hw.dma)!=ESP_OK){hw.dma=nullptr;return 5;}
    gdma_trigger_t trigger={};trigger.periph=GDMA_TRIG_PERIPH_LCD;trigger.instance_id=SOC_GDMA_TRIG_PERIPH_LCD0;trigger.bus_id=SOC_GDMA_TRIG_PERIPH_LCD0_BUS;
    if(gdma_connect(hw.dma,trigger)!=ESP_OK)return 6;
    hw.connected=true;
    gdma_strategy_config_t strategy={};strategy.owner_check=false;strategy.auto_update_desc=(options&kWriteBack)!=0;
    gdma_transfer_config_t transfer={};transfer.max_data_burst_size=16;transfer.access_ext_mem=false;
    if(gdma_apply_strategy(hw.dma,&strategy)!=ESP_OK || gdma_config_transfer(hw.dma,&transfer)!=ESP_OK ||
       gdma_get_group_channel_id(hw.dma,nullptr,&hw.ch)!=ESP_OK)return 7;
    return 0;
}

void start(uint16_t idle_word) {
    for(int d=0;d<kRing;++d)describe(d,kIdleY);
    describe(kIdleX,kIdleX);describe(kIdleY,kIdleY);
    gdma_stop(hw.dma);gdma_reset(hw.dma);
    lcd_ll_stop(dev());lcd_ll_reset(dev());lcd_ll_fifo_reset(dev());
    fill(kIdleX,idle_word);fill(kIdleY,idle_word);       // nothing reads them now
    lcd_ll_set_phase_cycles(dev(),0,0,1);lcd_ll_set_blank_cycles(dev(),1,1);
    gdma_start(hw.dma,intptr_t(&hw.desc[kIdleX]));
    esp_rom_delay_us(1);
}

void halt() {
    if(hw.bus)lcd_ll_stop(dev());
    if(hw.dma) {
        gdma_stop(hw.dma);gdma_reset(hw.dma);
        if(hw.connected)gdma_disconnect(hw.dma);
        gdma_del_channel(hw.dma);hw.dma=nullptr;hw.connected=false;
    }
}

void release() {
    if(hw.bus) {
        lcd_ll_reset(dev());lcd_ll_fifo_reset(dev());
        lcd_ll_enable_clock(dev(),false);
        PERIPH_RCC_RELEASE_ATOMIC(PERIPH_LCD_CAM_MODULE,ref){if(ref==0){lcd_ll_enable_bus_clock(0,false);}}
        hw.bus=false;
    }
    for(int d=0;d<kDescs;++d)if(hw.blk[d]){if(!lent_blk[d])heap_caps_free(hw.blk[d]);hw.blk[d]=nullptr;lent_blk[d]=false;}
    if(hw.desc){heap_caps_free(hw.desc);hw.desc=nullptr;}
}

bool route(int gpio,int line) {
    bool free_pad=false;
    for(int g:kFreePads)free_pad=free_pad || g==gpio;
    if(!free_pad || line<0 || line>=kLines)return false;
    esp_rom_gpio_connect_out_signal(uint32_t(gpio),uint32_t(LCD_DATA_OUT0_IDX+line),false,false);
    return true;
}

void lcd_stop(){lcd_ll_stop(dev());}
void hard_reset(){lcd_ll_reset(dev());gdma_reset(hw.dma);}
}
