#pragma once
// Host substitute for the SDK surfaces main/R14Commission.cpp uses on top of the step
// engine's (plant_sdk.h): the two permission pins, the E-stop input, the pad counter, the
// request queue and the 2 kHz timer. Only r14-plant-commission includes this directory.
#include <plant_sdk.h>
enum {GPIO_NUM_10=10,GPIO_NUM_21=21,GPIO_NUM_47=47,GPIO_NUM_48=48};
int gpio_get_level(gpio_num_t);
// The permission pins belong to the simulated board, not to the plant's STEP/DIR pins.
int glue_gpio_set_level(gpio_num_t,int);

using pcnt_unit_handle_t=void*;
using pcnt_channel_handle_t=void*;
struct pcnt_unit_config_t {int high_limit=0,low_limit=0;struct{int accum_count=0;}flags;};
struct pcnt_chan_config_t {int edge_gpio_num=0,level_gpio_num=0;struct{int io_loop_back=0;}flags;};
enum {PCNT_CHANNEL_EDGE_ACTION_HOLD=0,PCNT_CHANNEL_EDGE_ACTION_INCREASE=1,
      PCNT_CHANNEL_LEVEL_ACTION_KEEP=0,PCNT_CHANNEL_LEVEL_ACTION_INVERSE=1};
int pcnt_new_unit(const pcnt_unit_config_t*,pcnt_unit_handle_t*);
int pcnt_unit_add_watch_point(pcnt_unit_handle_t,int);
int pcnt_new_channel(pcnt_unit_handle_t,const pcnt_chan_config_t*,pcnt_channel_handle_t*);
int pcnt_channel_set_edge_action(pcnt_channel_handle_t,int,int);
int pcnt_channel_set_level_action(pcnt_channel_handle_t,int,int);
int pcnt_unit_enable(pcnt_unit_handle_t);
int pcnt_unit_clear_count(pcnt_unit_handle_t);
int pcnt_unit_start(pcnt_unit_handle_t);
int pcnt_unit_get_count(pcnt_unit_handle_t,int*);
// Build 13: the counters of axes 1-5 are made and taken down again (COM:PADSEL).
int pcnt_unit_stop(pcnt_unit_handle_t);
int pcnt_unit_disable(pcnt_unit_handle_t);
int pcnt_del_channel(pcnt_channel_handle_t);
int pcnt_del_unit(pcnt_unit_handle_t);
int gpio_pullup_dis(gpio_num_t);

using QueueHandle_t=void*;
enum {pdFALSE=0,pdTRUE=1};
QueueHandle_t xQueueCreate(unsigned length,unsigned item_size);
int xQueueSend(QueueHandle_t,const void* item,unsigned wait);
int xQueueReceive(QueueHandle_t,void* item,unsigned wait);
int xQueuePeek(QueueHandle_t,void* item,unsigned wait);
int xQueueReset(QueueHandle_t);
unsigned uxQueueMessagesWaiting(QueueHandle_t);

struct portMUX_TYPE {int owner=0;};
#define portMUX_INITIALIZER_UNLOCKED {}
// Depth of the critical sections the source under test is in (the harness defines it): a read
// the harness serves can tell whether it was asked for inside one.
// glue_critical_enter() (the harness defines it too) is called before each section is entered:
// the place where another task can run, so the harness can ask a query from there.
extern int glue_critical_depth;
void glue_critical_enter();
#define portENTER_CRITICAL(lock) ((void)(lock),glue_critical_enter(),(void)++glue_critical_depth)
#define portEXIT_CRITICAL(lock) ((void)(lock),(void)--glue_critical_depth)

using esp_timer_handle_t=void*;
enum {ESP_TIMER_TASK=0,ESP_TIMER_ISR=1};   // build 44: the cue timer dispatches from its interrupt (the plant runs both alike)
struct esp_timer_create_args_t {void (*callback)(void*)=nullptr;void* arg=nullptr;int dispatch_method=ESP_TIMER_TASK;const char* name=nullptr;bool skip_unhandled_events=false;};
inline void esp_timer_isr_dispatch_need_yield(){}
int esp_timer_create(const esp_timer_create_args_t*,esp_timer_handle_t*);
int esp_timer_start_periodic(esp_timer_handle_t,uint64_t period_us);
int esp_timer_stop(esp_timer_handle_t);   // build 44: the two timers of a TICK run
int64_t esp_timer_get_time(); // model time: plant cycles / 240

struct GlueMcpwmSignals {struct{struct{struct{int pwm_sig=0;}generators[2];}operators[3];}groups[1];};
extern GlueMcpwmSignals glue_mcpwm_signals;
void esp_rom_gpio_connect_out_signal(int gpio,int signal,bool out_inv,bool oen_inv);

#ifndef R14_GLUE_TEST_SIDE
// In the firmware source only (it does not include the step engine).
#define gpio_set_level glue_gpio_set_level
#define mcpwm_periph_signals glue_mcpwm_signals
#endif
