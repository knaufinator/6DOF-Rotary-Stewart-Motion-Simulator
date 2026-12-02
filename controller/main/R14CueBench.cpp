// Build 44 step 1: COM:CUEBENCH and COM:CPU (R14CueBench.h). Board only; never part of a run.
#include "R14CueBench.h"
#include "debug_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_freertos_hooks.h"
#include "CobsTransport.h"
#include <cstdio>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace {
std::atomic<bool> bench_busy{false};
R14CueBenchArgs bench_args;
portMUX_TYPE bench_lock=portMUX_INITIALIZER_UNLOCKED;
// Static: the stages are large for a task stack.
r14::CueStage bench_cue;
r14::PoseStage bench_pose;
constexpr int kMaxN=4000;
constexpr uint32_t kMhz=240;   // CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ (the R14 images pin 240 MHz)

void report(const char* what,int hz,const char* mode,uint32_t* c,int n) {
    std::sort(c,c+n);
    uint64_t sum=0;for(int i=0;i<n;++i)sum+=c[i];
    const uint32_t mn=c[0],mx=c[n-1],p99=c[(n-1)*99/100],p50=c[(n-1)/2];
    const uint32_t mean=uint32_t(sum/uint64_t(n));
    serial_printf("CUEBENCH:what=%s hz=%d mode=%s n=%d min=%lu p50=%lu mean=%lu p99=%lu max=%lu min_us=%lu.%02lu p50_us=%lu.%02lu mean_us=%lu.%02lu p99_us=%lu.%02lu max_us=%lu.%02lu\r\n",
        what,hz,mode,n,(unsigned long)mn,(unsigned long)p50,(unsigned long)mean,(unsigned long)p99,(unsigned long)mx,
        (unsigned long)(mn/kMhz),(unsigned long)(mn%kMhz*100/kMhz),(unsigned long)(p50/kMhz),(unsigned long)(p50%kMhz*100/kMhz),
        (unsigned long)(mean/kMhz),(unsigned long)(mean%kMhz*100/kMhz),(unsigned long)(p99/kMhz),(unsigned long)(p99%kMhz*100/kMhz),
        (unsigned long)(mx/kMhz),(unsigned long)(mx%kMhz*100/kMhz));
}
void input(int i,float x[6]) {
    // AC-like amplitudes in percent: surge, sway, heave, roll, pitch, yaw at different frequencies.
    const float t=float(i)*0.002f;
    x[0]=35.0f*sinf(6.283f*0.7f*t);x[1]=40.0f*sinf(6.283f*0.45f*t+1.0f);x[2]=15.0f*sinf(6.283f*3.1f*t);
    x[3]=10.0f*sinf(6.283f*1.3f*t);x[4]=12.0f*sinf(6.283f*0.9f*t+0.5f);x[5]=5.0f*sinf(6.283f*0.3f*t);
}
void bench_cue_run(int hz,bool crit,uint32_t* c,int n) {
    r14::CueTune t=bench_args.cue;t.hz=hz;
    bench_cue.start(t,bench_args.scale,1000000);
    float x[6],pose[6];
    const int64_t period=1000000/hz;
    for(int i=0;i<n;++i) {
        input(i,x);
        uint32_t c0,c1;
        if(crit) {
            portENTER_CRITICAL(&bench_lock);
            c0=esp_cpu_get_cycle_count();bench_cue.feed(uint32_t(i+1),x,int64_t(i)*period,pose);c1=esp_cpu_get_cycle_count();
            portEXIT_CRITICAL(&bench_lock);
        } else {
            c0=esp_cpu_get_cycle_count();bench_cue.feed(uint32_t(i+1),x,int64_t(i)*period,pose);c1=esp_cpu_get_cycle_count();
        }
        c[i]=c1-c0;
        if((i&63)==63)vTaskDelay(1);   // the idle tasks and the watchdog get their turn
    }
}
void bench_pose_run(bool crit,uint32_t* c,int n) {
    const int32_t zero[6]={};
    r14::PoseTune t=bench_args.pose;t.interp=false;
    bench_pose.start(t,zero,63);bench_pose.live=true;
    r14::PoseInput in;float x[6];
    const int64_t period=int64_t(r14::PoseTune::kTickUs*t.div);
    for(int i=0;i<n;++i) {
        input(i*4,x);
        // A small pose (mm, rad) moving every evaluation: the RUN path after the ramp-in.
        for(int k=0;k<6;++k){in.from[k]=in.in[k];in.in[k]=k<3?x[k]*0.3f:x[k]*0.002f;}
        in.t0=int64_t(i)*period;in.dur=1;if(!++in.seq)++in.seq;
        uint32_t c0,c1;
        if(crit) {
            portENTER_CRITICAL(&bench_lock);
            c0=esp_cpu_get_cycle_count();bench_pose.evaluate(in,int64_t(i)*period,bench_args.ik,63);c1=esp_cpu_get_cycle_count();
            portEXIT_CRITICAL(&bench_lock);
        } else {
            c0=esp_cpu_get_cycle_count();bench_pose.evaluate(in,int64_t(i)*period,bench_args.ik,63);c1=esp_cpu_get_cycle_count();
        }
        c[i]=c1-c0;
        if((i&7)==7)vTaskDelay(1);
    }
}
void bench_ik_run(uint32_t* c,int n) {
    float x[6],p[6];int32_t k[6];
    for(int i=0;i<n;++i) {
        input(i*4,x);for(int j=0;j<6;++j)p[j]=j<3?x[j]*0.3f:x[j]*0.002f;
        portENTER_CRITICAL(&bench_lock);
        const uint32_t c0=esp_cpu_get_cycle_count();bench_args.ik(p,k);const uint32_t c1=esp_cpu_get_cycle_count();
        portEXIT_CRITICAL(&bench_lock);
        c[i]=c1-c0;
        if((i&7)==7)vTaskDelay(1);
    }
}
void bench_task(void*) {
    const int n=bench_args.n;
    uint32_t* c=static_cast<uint32_t*>(std::malloc(sizeof(uint32_t)*size_t(n)));
    if(!c){serial_printf("CUEBENCH:error=no_memory\r\n");bench_busy.store(false);vTaskDelete(nullptr);return;}
    serial_printf("CUEBENCH:start n=%d prio=%d core=%d preset=%d gain_milli=%ld in_lp_mhz=%ld tilt=%d div=%lu lp_mhz=%ld\r\n",n,bench_args.prio,int(xPortGetCoreID()),
        bench_args.cue.preset,lroundf(bench_args.cue.gain*1000),lroundf(bench_args.cue.in_lp_hz*1000),bench_args.cue.tilt.on?1:0,
        (unsigned long)bench_args.pose.div,lroundf(bench_args.pose.lp_hz*1000));
    for(int hz:{100,250,500,1000}) {
        bench_cue_run(hz,true,c,n);report("cue",hz,"crit",c,n);
        bench_cue_run(hz,false,c,n);report("cue",hz,"task",c,n);
    }
    const int np=n<1000?n:1000;
    bench_pose_run(true,c,np);report("pose",250,"crit",c,np);
    bench_pose_run(false,c,np);report("pose",250,"task",c,np);
    bench_ik_run(c,np);report("ik",0,"crit",c,np);
    std::free(c);
    serial_printf("CUEBENCH:end\r\n");
    bench_busy.store(false);
    vTaskDelete(nullptr);
}

// CPU meter: per core, the idle task calls the hook in a loop (return false: no wait-for-interrupt in between).
constexpr int64_t kIdleGapUs=30;
struct Meter { int64_t last=0,idle=0,t0=0; };
Meter meter[2];
std::atomic<bool> meter_on{false};
int64_t meter_span=0;int64_t meter_idle[2]={-1,-1};
bool idle0(){const int64_t t=esp_timer_get_time();Meter& m=meter[0];const int64_t d=t-m.last;if(d<=kIdleGapUs)m.idle+=d;m.last=t;return false;}
bool idle1(){const int64_t t=esp_timer_get_time();Meter& m=meter[1];const int64_t d=t-m.last;if(d<=kIdleGapUs)m.idle+=d;m.last=t;return false;}
void meter_snapshot() {
    const int64_t now=esp_timer_get_time();
    meter_span=now-meter[0].t0;
    for(int i=0;i<2;++i)meter_idle[i]=meter[i].idle;
}
}  // namespace

bool r14_cuebench_start(const R14CueBenchArgs& a) {
    if(!a.ik || a.n<10 || a.n>kMaxN)return false;
    bool idle=false;
    if(!bench_busy.compare_exchange_strong(idle,true))return false;
    bench_args=a;
    if(xTaskCreatePinnedToCore(bench_task,"r14bench",6144,nullptr,UBaseType_t(a.prio),nullptr,1)!=pdPASS){bench_busy.store(false);return false;}
    return true;
}
void r14_cpu_meter_read(int32_t busy_pm[2],int64_t* span_us) {
    if(meter_on.load())meter_snapshot();
    for(int i=0;i<2;++i)busy_pm[i]=meter_idle[i]<0 || meter_span<=0?-1:int32_t(1000-meter_idle[i]*1000/meter_span);
    if(span_us)*span_us=meter_span;
}
bool r14_cpu_meter(int op) {
    if(op==0) {
        if(meter_on.load()){esp_deregister_freertos_idle_hook_for_cpu(idle0,0);esp_deregister_freertos_idle_hook_for_cpu(idle1,1);meter_on.store(false);}
        const int64_t t=esp_timer_get_time();
        for(int i=0;i<2;++i){meter[i].last=t;meter[i].idle=0;meter[i].t0=t;}
        if(esp_register_freertos_idle_hook_for_cpu(idle0,0)!=ESP_OK)return false;
        if(esp_register_freertos_idle_hook_for_cpu(idle1,1)!=ESP_OK){esp_deregister_freertos_idle_hook_for_cpu(idle0,0);return false;}
        meter_on.store(true);
    } else if(op==1) {
        if(meter_on.load()){meter_snapshot();esp_deregister_freertos_idle_hook_for_cpu(idle0,0);esp_deregister_freertos_idle_hook_for_cpu(idle1,1);meter_on.store(false);}
    }
    int32_t b[2];int64_t span=0;r14_cpu_meter_read(b,&span);
    serial_printf("CPU:on=%d busy0_pm=%ld busy1_pm=%ld span_ms=%ld gap_us=%ld\r\n",meter_on.load()?1:0,(long)b[0],(long)b[1],(long)(span/1000),(long)kIdleGapUs);
    return true;
}

namespace {
#if configGENERATE_RUN_TIME_STATS
struct RtsBase { TaskHandle_t h; configRUN_TIME_COUNTER_TYPE rt; };
RtsBase rts_base[48]; int rts_n=0; int64_t rts_t0=0;
TaskStatus_t rts_st[48];   // one console task calls this
configRUN_TIME_COUNTER_TYPE rts_base_of(TaskHandle_t h){for(int i=0;i<rts_n;++i)if(rts_base[i].h==h)return rts_base[i].rt;return 0;}
#endif
}
void r14_task_prio(void* h,int prio){if(h)vTaskPrioritySet(static_cast<TaskHandle_t>(h),UBaseType_t(prio));}
void r14_console_yield(){vTaskDelay(1);}
void r14_console_prio(int prio) {
    static TaskHandle_t h=nullptr;
    if(!h)h=xTaskGetHandle("InterfaceMonito");
    if(!h)h=xTaskGetHandle("InterfaceMonitor");
    if(h)vTaskPrioritySet(h,UBaseType_t(prio));
}
void r14_rts_prio(int prio) {
    TaskHandle_t h=xTaskGetHandle("InterfaceMonito");   // the name as kept (configMAX_TASK_NAME_LEN 16)
    if(!h)h=xTaskGetHandle("InterfaceMonitor");
    if(h)vTaskPrioritySet(h,UBaseType_t(prio));
    serial_printf("RTS:prio console=%d ok=%d\r\n",prio,h?1:0);
}
void r14_rts(int op) {
    cobs_console_stats_t cs{};
    if(op==0)cobs_console_stats(&cs,true);
#if configGENERATE_RUN_TIME_STATS
    const UBaseType_t n=uxTaskGetSystemState(rts_st,48,nullptr);
    if(op==0) {
        rts_n=0;for(UBaseType_t i=0;i<n && i<48;++i){rts_base[rts_n].h=rts_st[i].xHandle;rts_base[rts_n].rt=rts_st[i].ulRunTimeCounter;++rts_n;}
        rts_t0=esp_timer_get_time();serial_printf("RTS:reset n=%u\r\n",unsigned(n));return;
    }
    const int64_t span=esp_timer_get_time()-rts_t0;
    char line[400];int at=0;
    for(UBaseType_t i=0;i<n;++i) {
        const uint64_t d=uint64_t(rts_st[i].ulRunTimeCounter-rts_base_of(rts_st[i].xHandle));
        const BaseType_t c=xTaskGetCoreID(rts_st[i].xHandle);
        // per mille of one core over the span (the counter is in microseconds: esp_timer)
        const unsigned long pm=span>0?(unsigned long)(d*1000ULL/uint64_t(span)):0;
        at+=snprintf(line+at,sizeof(line)-size_t(at),"%s%s:%d:%u:%lu",at?",":"",rts_st[i].pcTaskName,c==tskNO_AFFINITY?-1:int(c),unsigned(rts_st[i].uxCurrentPriority),pm);
        if(at>320 || i+1==n){serial_printf("RTS:span_ms=%ld v=%s\r\n",(long)(span/1000),line);at=0;line[0]=0;}
    }
#else
    if(op==0){serial_printf("RTS:reset off\r\n");return;}
    serial_printf("RTS:off\r\n");
#endif
    cobs_console_stats(&cs,false);
    serial_printf("CONS:cmds=%lu cyc_sum=%llu cyc_max=%lu reads=%lu bytes=%lu gap_max_us=%lu gaps_over_5ms=%lu\r\n",(unsigned long)cs.cmds,(unsigned long long)cs.cyc_sum,
        (unsigned long)cs.cyc_max,(unsigned long)cs.reads,(unsigned long)cs.bytes,(unsigned long)cs.gap_max_us,(unsigned long)cs.gaps_over_5ms);
}
