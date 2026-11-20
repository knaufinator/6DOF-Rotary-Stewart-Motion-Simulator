// Burst source of the 500 kHz drive test: see R14Burst.h.
// RMT at 10 MHz: one symbol is one pulse, 10 ticks high and 10 ticks low. The payload of one
// loop pass (at most 40 symbols) lies in the channel's 48-symbol memory block, as a loop
// transmission needs; the hardware repeats it by its loop counter and stops by itself.
// Not known before the bench: whether the turn from one pass to the next keeps the 1 us low
// (the pad counter counts edges; it does not see a stretched low).
#include "R14Burst.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_private/rmt.h"
#include "soc/rmt_periph.h"
#include "soc/mcpwm_periph.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include <atomic>

namespace {
constexpr int kStepPin=4;
constexpr uint32_t kSymbols=40;
rmt_channel_handle_t channel=nullptr;
rmt_encoder_handle_t encoder=nullptr;
int tx_signal=-1;
std::atomic<bool> opened{false};
rmt_symbol_word_t payload[kSymbols];
// STEP0 back to the step engine, exactly as the pad counter setup leaves it (R14Commission.cpp).
void to_engine() {
    esp_rom_gpio_connect_out_signal(kStepPin,mcpwm_periph_signals.groups[0].operators[0].generators[0].pwm_sig,false,false);
}
}

bool r14_burst_open() {
    if(opened.load())return true;
    if(channel)return false;   // an earlier attempt failed half way: not tried again in this boot
    for(uint32_t i=0;i<kSymbols;++i){payload[i].level0=1;payload[i].duration0=10;payload[i].level1=0;payload[i].duration1=10;}
    rmt_tx_channel_config_t cfg={};
    cfg.gpio_num=gpio_num_t(kStepPin);cfg.clk_src=RMT_CLK_SRC_DEFAULT;cfg.resolution_hz=10000000;
    cfg.mem_block_symbols=48;cfg.trans_queue_depth=1;
    cfg.flags.io_loop_back=1;   // the pad counter reads this pad: its input stays on
    // The driver warns that the pad is in use (it is: the engine's); that is the point here.
    // Only for this one call: the level of the tag is put back right after it.
    const esp_log_level_t rmt_level=esp_log_level_get("rmt");
    esp_log_level_set("rmt",ESP_LOG_ERROR);
    const esp_err_t made=rmt_new_tx_channel(&cfg,&channel);
    esp_log_level_set("rmt",rmt_level);
    // Making the channel connects the pad to it. Back to the engine before anything else.
    to_engine();
    if(made!=ESP_OK){channel=nullptr;return false;}
    int id=-1;
    rmt_copy_encoder_config_t copy={};
    if(rmt_get_channel_id(channel,&id)!=ESP_OK || id<0 || rmt_new_copy_encoder(&copy,&encoder)!=ESP_OK ||
       rmt_enable(channel)!=ESP_OK)return false;   // the channel stays allocated and unused; never deleted (that would switch the pad off)
    to_engine();
    tx_signal=rmt_periph_signals.groups[0].channels[id].tx_sig;
    opened.store(true);
    return true;
}
bool r14_burst_ready(){return opened.load();}

bool r14_burst_fire(uint32_t n,uint32_t sym) {
    if(!opened.load() || !sym || sym>kSymbols || n%sym || n/sym<2 || n/sym>1023)return false;
    rmt_transmit_config_t tx={};
    tx.loop_count=int(n/sym);tx.flags.eot_level=0;
    // The channel idles low, as the engine's generator does with its gate low.
    esp_rom_gpio_connect_out_signal(kStepPin,tx_signal,false,false);
    const bool started=rmt_transmit(channel,encoder,payload,sym*sizeof(rmt_symbol_word_t),&tx)==ESP_OK;
    // 2 us per pulse; the wait below is the driver's own word that the train has ended.
    if(started)esp_rom_delay_us(2*n+50);
    const bool done=started && rmt_tx_wait_all_done(channel,20)==ESP_OK;
    if(!done) {
        // Still sending or stuck: the channel is stopped before the pad goes back.
        rmt_disable(channel);
        if(rmt_enable(channel)!=ESP_OK)opened.store(false);
    }
    to_engine();
    return done;
}
