#include "plant_model.h"
#include <plant_sdk.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>

plant::Mcpwm MCPWM0;
plant::Gpio GPIO;
McpwmSignals mcpwm_periph_signals;
namespace plant {
std::array<Axis,6> axes;
std::vector<Event> events;
uint64_t cycle=0;
Timing timing;
void (*after_isr)()=nullptr;
bool (*poll)()=nullptr;
uint64_t timer_stuck_until=0;
uint64_t timer_epoch=0,last_gate_release=0,last_gate_write=0,isr_entry_cycle=0,isr_entries=0,mask_burst_count=0,stall_count=0;
namespace {
// Declared ideal peripheral contract, independent of engine count/history:
// 240 cycles/us; 960-cycle period; shadow latch at phase 955 after TEP;
// compare edges at 1/3 us after that latch. This is NOT a measured MCPWM model.
constexpr uint64_t period=960,phase=955,never=std::numeric_limits<uint64_t>::max();
uint64_t next_irq=never,next_latch=never,next_rise=never,next_fall=never,stop_at=never;
// Gate latch method written by the engine (bits 0..1 of the gate register): 1 = the shadow
// is taken at next_latch (TEZ), 2 = at next_platch, timing.tep_lead cycles earlier (TEP).
// next_latch starts the pulse frame with either method.
uint64_t next_platch=never;
int latch_method=1;
bool running=false,in_isr=false,masked=false,pending_irq=false,inhibited=false;
// Timing extensions; inert with the default Timing.
// tep_flag is the peripheral's interrupt flag: set at the period event, cleared at handler
// entry (so a period event that precedes an entry is absorbed by it, as on the hardware).
uint64_t irq_at=never,burst_on=never,burst_off=never,isr_exit=never,next_tep=never;
bool tep_flag=false;
uint64_t flag_clears=0;
uint64_t burst_gap=0,burst_min=0,burst_max=0,burst_len=0,burst_state=0,jitter_state=0x9E3779B97F4A7C15ull;
uint64_t stall_state=0x2545F4914F6CDD1Dull,stall_now=0,stall_after_write=0;
bool burst_masked=false;
std::vector<Trace> ring;
size_t ring_n=0;
inline void trace(char kind,int a=0,int32_t b=0) {
    if(ring.empty())return;
    ring[ring_n++%ring.size()]={cycle,kind,int8_t(a),b};
}
uint64_t rnd(uint64_t& s){s^=s<<13;s^=s>>7;s^=s<<17;return s;}
void next_burst(uint64_t from) {
    if(!burst_gap){burst_on=burst_off=never;return;}
    burst_on=from+rnd(burst_state)%(2*burst_gap+1);
    burst_len=burst_min+rnd(burst_state)%(burst_max-burst_min+1);
}
bool gpio[64]{};
uint32_t shadow[3]{},latched[3]{};
void sched_platch() {
    if(!running || latch_method!=2 || next_latch==never){next_platch=never;return;}
    uint64_t t=next_latch+period-timing.tep_lead%period;
    while(t>cycle+period)t-=period;
    while(t<=cycle)t+=period;
    next_platch=t;
}
int operators=0,comparators=0,generators=0;
int comparator_value[6]{},comparator_op[6]{},generator_op[6]{},generator_pin[6]{};
int high_comparator[6]{},low_comparator[6]{};
// High width of the pulse being emitted, in cycles: the falling compare of the generators
// (start() sets 3: 480 cycles) or 240 for pulses of another source (external_pulses).
uint64_t width_now=480;
// Falling compare in force, in cycles after the pulse-frame start (the three operators agree).
uint64_t fall_cycles() {
    const int v=comparator_value[low_comparator[0]];
    for(int i=1;i<generators;++i)require(comparator_value[low_comparator[i]]==v,"falling compares differ between operators");
    require(v==2 || v==3,"unmodeled falling compare");
    return uint64_t(v)*240;
}
void (*irq)(void*)=nullptr;
void* irq_arg=nullptr;
int id(void* p,int limit) {int i=int(reinterpret_cast<uintptr_t>(p))-1;require(i>=0&&i<limit,"unknown SDK handle");return i;}
void* handle(int i){return reinterpret_cast<void*>(uintptr_t(i+1));}
int dir_pin(int axis){return axis<3?20+axis:33+axis-3;}
bool direction(int axis){return gpio[dir_pin(axis)] != axes[axis].wiring_inverted;}
void set_pin(int pin,bool high) {
    require(pin>=0&&pin<64,"GPIO outside model");
    if(gpio[pin]==high)return;
    for(int i=0;i<6;++i)if(pin==dir_pin(i)) {
        require(!axes[i].step_high,"DIR changed during modeled STEP high");
        axes[i].last_dir=cycle;axes[i].dir_changed=true;note("dir",i,high);trace('D',i,high);
    }
    gpio[pin]=high;
}
// Pad re-pointed to another source (external_pulses): the generator no longer reaches it.
int repointed=-1;
void pad_edge(int i,bool high);
void edge(int i,bool high) {
    if(i==repointed){require(!high,"generator pulse on a re-pointed STEP pad");return;}
    pad_edge(i,high);
}
void pad_edge(int i,bool high) {
    auto& a=axes[i];if(a.step_high==high)return;
    a.step_high=high;
    if(!high) {
        // Two widths are allowed (1 us and 2 us); the one seen must be the one in force.
        const uint64_t w=cycle-a.last_rise;
        ++a.falling_edges;a.last_width=w;if(w==240)++a.narrow_pulses;
        require(w==240 || w==480,"modeled pulse width is neither 1 us nor 2 us");
        require(w==width_now,"modeled pulse width differs from the width in force");
        return;
    }
    require(!a.dir_changed || cycle-a.last_dir>=1920,"modeled DIR setup below 8 us");
    a.last_rise=cycle;++a.rising_edges;
    // Decode the pin with the independently specified nominal interface
    // polarity; a miswired drive can then move opposite to that signal.
    const int sign=(gpio[dir_pin(i)] != ((i%2)==1))?1:-1;
    a.pin_steps+=sign;note("step_rise",i,sign);trace('R',i,sign);
    if(inhibited){note("inhibited_edge",i);return;}
    ++a.drive_steps;
    if(a.stalled || (a.miss_every && a.drive_steps%a.miss_every==0)) {note("lost_travel",i);return;}
    const int64_t next=a.physical+(direction(i)?1:-1);
    if(next<a.minimum || next>a.maximum){a.alarm=true;note("physical_limit",i,next);return;}
    a.physical=next;
}
void until(uint64_t target);
void dispatch_irq() {
    const bool polled=!(MCPWM0.int_ena.val&(1u<<6));
    if(in_isr || masked || burst_masked || (polled?!poll:!irq))return;
    if(polled && !tep_flag){pending_irq=false;return;}   // the loop looks and finds nothing
    pending_irq=false;if(!polled)tep_flag=false;
    in_isr=true;++isr_entries;isr_entry_cycle=cycle;trace('E');
    stall_now=stall_after_write=0;
    if(timing.stall_gap && rnd(stall_state)%timing.stall_gap==0){stall_now=rnd(stall_state)%(timing.stall_max+1);if(stall_now)++stall_count;}
    if(polled) {
        const uint64_t clears=flag_clears;
        require(poll(),"poll step found no period flag although the model holds one");
        require(flag_clears!=clears,"poll step did not clear the period flag");
    } else irq(irq_arg);
    if(after_isr)after_isr();
    if(timing.tail_cost)until(cycle+timing.tail_cost);
    in_isr=false;trace('X');
    if(timing.reentry_gap) {
        isr_exit=cycle;
        if(tep_flag && running)irq_at=cycle+timing.reentry_gap;
    }
}
void until(uint64_t target) {
    require(target>=cycle,"model time reversed");
    while(running) {
        uint64_t at=std::min({next_irq,next_latch,next_platch,next_rise,next_fall,stop_at,irq_at,burst_on,burst_off,next_tep});
        if(at>target)break;
        cycle=at;
        bool fire=false;
        if(at==next_fall){for(int i=0;i<generators;++i)edge(i,false);next_fall=never;}
        if(at==stop_at){running=false;next_platch=never;next_irq=next_latch=next_rise=next_fall=stop_at=irq_at=burst_on=burst_off=next_tep=never;burst_masked=tep_flag=false;trace('P');break;}
        const bool tez=at==next_latch,tep=at==next_platch;
        if(tep)next_platch+=period;
        if((tez && latch_method==1) || tep){for(int op=0;op<3;++op)latched[op]=shadow[op];
            if(!ring.empty()){int32_t released=0;for(int i=0;i<generators;++i)
                    if(!(latched[generator_op[i]]&(1u<<(i%2?8:6))))released|=1<<i;
                trace('L',0,released);}}
        if(tez){const uint64_t fall=fall_cycles();width_now=fall-240;next_rise=at+240;next_fall=at+fall;next_latch+=period;}
        if(at==next_rise){for(int i=0;i<generators;++i) {
                uint32_t bit=1u<<(i%2?8:6);
                if(!(latched[generator_op[i]]&bit))edge(i,true);
            }next_rise=never;}
        if(at==burst_on){burst_masked=true;++mask_burst_count;burst_off=at+burst_len;burst_on=never;trace('M',1,int32_t(burst_len));}
        if(at==burst_off){burst_masked=false;burst_off=never;trace('U',1);next_burst(at);if(pending_irq)fire=true;}
        if(at==next_tep){next_tep+=period;tep_flag=true;}
        if(at==next_irq) {
            next_irq+=period;
            if(!timing.reentry_gap && !timing.entry_jitter){pending_irq=true;fire=true;} // declared ideal contract
            else if(tep_flag && in_isr){if(!timing.reentry_gap)pending_irq=true;}        // re-entry is scheduled at exit
            else if(tep_flag) {
                uint64_t when=cycle;
                if(timing.entry_jitter)when+=rnd(jitter_state)%(timing.entry_jitter+1);
                if(timing.reentry_gap && isr_exit!=never && when<isr_exit+timing.reentry_gap)when=isr_exit+timing.reentry_gap;
                if(when==cycle){pending_irq=true;fire=true;}
                else if(irq_at==never)irq_at=when;
            }
        }
        if(at==irq_at){irq_at=never;if(tep_flag || pending_irq){pending_irq=true;fire=true;}}
        if(fire)dispatch_irq();
        // ISR reads advance the same peripheral clock; never move it backwards.
        if(cycle>target)return;
    }
    cycle=target;
}
}
void require(bool value,const std::string& reason){if(!value)throw std::runtime_error(reason);}
void note(const std::string& kind,int axis,int64_t value){if(timing.record_events)events.push_back({cycle,kind,axis,value});}
void trace_enable(size_t capacity){ring.assign(capacity,Trace{});ring_n=0;}
std::vector<Trace> trace_snapshot() {
    std::vector<Trace> out;
    if(ring.empty())return out;
    const size_t n=ring_n<ring.size()?ring_n:ring.size();
    for(size_t i=ring_n-n;i<ring_n;++i)out.push_back(ring[i%ring.size()]);
    return out;
}
void mask_bursts(uint64_t seed,uint64_t mean_gap,uint64_t min_len,uint64_t max_len) {
    require(max_len>=min_len,"masked burst length range");
    burst_state=seed*0x9E3779B97F4A7C15ull+0x1234567ull;if(!burst_state)burst_state=1;
    burst_gap=mean_gap;burst_min=min_len;burst_max=max_len;
    if(burst_masked)return; // the running burst ends on its own and schedules the next
    next_burst(cycle);
}
void mask_once(uint64_t start_cycle,uint64_t length) {
    require(start_cycle>=cycle && !burst_masked,"masked burst in the past");
    burst_gap=0;burst_on=start_cycle;burst_len=length;
}
void seed_jitter(uint64_t seed){jitter_state=seed*0x9E3779B97F4A7C15ull+0x7654321ull;if(!jitter_state)jitter_state=1;
    stall_state=seed*0xD1B54A32D192ED03ull+0x1357911ull;if(!stall_state)stall_state=1;}
bool gates_idle(){const uint32_t closed=(1u<<6)|(1u<<8);
    for(int op=0;op<3;++op)if((shadow[op]&closed)!=closed || (latched[op]&closed)!=closed)return false;return true;}
void initialize(uint64_t epoch) {
    cycle=epoch;axes={};events.clear();
    for(int i=0;i<6;++i){axes[i].wiring_inverted=(i%2)==1;axes[i].last_dir=epoch;}
}
void advance(uint64_t cycles){until(cycle+cycles);}
void run_us(uint64_t us){advance(us*240);}
void mask_irq(bool value){masked=value;note(value?"irq_mask":"irq_unmask");trace(value?'M':'U');if(!value&&pending_irq)dispatch_irq();}
void independent_inhibit(bool value){inhibited=value;note("independent_inhibit",-1,value);}
bool hall_closed(int i){return axes[i].hall_fault==1 || (axes[i].hall_fault!=2 && axes[i].physical<axes[i].hall_at);}
bool all_step_low(){for(const auto& a:axes)if(a.step_high)return false;return true;}
bool timer_running(){return running;}
uint64_t pulse_width_cycles(){return fall_cycles()-240;}
// n pulses of 1 us high / 1 us low on a STEP pin from a source other than the modeled
// generators (the pad re-pointed to a finite 500 kHz burst). The generator of that pin must
// be idle; DIR setup is checked as for any rising edge. Model time advances by 2 us a pulse.
bool dir_level(int axis){require(axis>=0 && axis<6,"dir level: axis");return gpio[dir_pin(axis)];}
void force_dir(int axis,bool high){require(axis>=0 && axis<6,"force dir: axis");set_pin(dir_pin(axis),high);}
void external_pulses(int axis,int n) {
    require(axis>=0 && axis<6 && n>=0,"external pulses: axis or count");
    for(int k=0;k<n;++k) {
        require(!axes[axis].step_high,"external pulse on a STEP pin that is high");
        const uint64_t keep=width_now;
        repointed=axis;
        pad_edge(axis,true);advance(240);
        // The train is timed by its own hardware: model time an interrupt handler took meanwhile
        // does not stretch the pulse.
        axes[axis].last_rise=cycle-240;
        width_now=240;pad_edge(axis,false);width_now=keep;
        advance(240);
        repointed=-1;
    }
}
void register_write(RegisterKind kind,int index,uint32_t value) {
    if(kind!=GATE){for(int bit=0;bit<32;++bit)if(value&(1u<<bit))set_pin(index*32+bit,kind==GPIO_SET);return;}
    require(index>=0&&index<3,"unknown operator register");
    require((value&~uint32_t(3|(3u<<6)|(3u<<8)))==0,"unmodeled gate bits");
    require((value&3)<=2,"unmodeled latch mode");
    if((value&3)!=0 && int(value&3)!=latch_method){latch_method=int(value&3);sched_platch();}
    if(timing.gate_write_cost)advance(timing.gate_write_cost);
    if(in_isr && stall_now) {
        if(timing.stall_before_write && index==0){trace('T',0,int32_t(stall_now));advance(stall_now);stall_now=0;}
        else if(!timing.stall_before_write && index==2){stall_after_write=stall_now;stall_now=0;}
    }
    trace('W',index,int32_t(value));
    if((value&3)!=0 && (value&((1u<<6)|(1u<<8)))!=((1u<<6)|(1u<<8)))last_gate_release=cycle;
    shadow[index]=value;last_gate_write=cycle;
    if((value&3)==0){latched[index]=value;for(int i=2*index;i<2*index+2;++i)if(value&(1u<<(i%2?8:6)))edge(i,false);}
}
void save(const std::string& path,const std::string& scenario,const std::string& error,
          const std::array<int32_t,6>& counted,int fault_code,bool stop_timing_fault) {
    std::ofstream f(path);require(bool(f),"cannot write plant trace");
    f<<"{\"scenario\":\""<<scenario<<"\",\"passed\":"<<(error.empty()?"true":"false")
     <<",\"error\":"<<std::quoted(error)<<",\"execution_lane\":\"isolated-component\",\"production_main_linked\":false"
     <<",\"hardware_timing_qualified\":false,\"cycle_read_cost\":16"
     <<",\"model\":\"ideal-MCPWM-shadow-latch-and-discrete-drive\",\"virtual_cycles\":"<<cycle
     <<",\"cycles_per_us\":240,\"period_cycles\":960,\"latch_phase_cycles\":"<<timing.latch_phase<<",\"fault_code\":"<<fault_code
     <<",\"engine_stop_timing_fault\":"<<(stop_timing_fault?"true":"false")
     <<",\"axes\":[";
    for(int i=0;i<6;++i){if(i)f<<',';const auto& a=axes[i];f<<"{\"axis\":"<<i<<",\"counted\":"<<counted[i]
        <<",\"pin_steps\":"<<a.pin_steps<<",\"rising_edges\":"<<a.rising_edges<<",\"falling_edges\":"<<a.falling_edges
        <<",\"drive_edges\":"<<a.drive_steps<<",\"physical\":"<<a.physical<<",\"alarm\":"<<(a.alarm?"true":"false")<<'}';}
    f<<"],\"events\":[";for(size_t i=0;i<events.size();++i){if(i)f<<',';const auto& e=events[i];
        f<<"{\"cycle\":"<<e.cycle<<",\"kind\":\""<<e.kind<<"\",\"axis\":"<<e.axis<<",\"value\":"<<e.value<<'}';}
    f<<"]}\n";
}
uint32_t int_raw_value(){return tep_flag?(1u<<6):0u;}
void int_clear(uint32_t v){if(v&(1u<<6)){tep_flag=false;if(in_isr)++flag_clears;}}
uint32_t timer_value() {
    if(!running || cycle<timer_stuck_until)return 0;
    return uint32_t(((cycle-timer_epoch)+period-timing.count_zero%period)%period/240);
}
} // namespace plant

int gpio_config(const gpio_config_t* c){plant::require(c->mode==GPIO_MODE_OUTPUT,"unexpected GPIO mode");return ESP_OK;}
int gpio_set_level(gpio_num_t p,int v){plant::set_pin(p,v!=0);return ESP_OK;}
int mcpwm_new_timer(const mcpwm_timer_config_t* c,void** out){plant::require(c->group_id==0&&c->resolution_hz==1000000&&c->period_ticks==4&&c->count_mode==MCPWM_TIMER_COUNT_MODE_UP,"unmodeled timer config");*out=plant::handle(0);return ESP_OK;}
int mcpwm_new_operator(const mcpwm_operator_config_t* c,void** out){plant::require(c->group_id==0&&plant::operators<3,"operator config");*out=plant::handle(plant::operators++);return ESP_OK;}
int mcpwm_operator_connect_timer(void* op,void* timer){plant::id(op,3);plant::id(timer,1);return ESP_OK;}
int mcpwm_new_comparator(void* op,const mcpwm_comparator_config_t*,void** out){int i=plant::comparators++;plant::require(i<6,"comparator overflow");plant::comparator_op[i]=plant::id(op,3);*out=plant::handle(i);return ESP_OK;}
int mcpwm_comparator_set_compare_value(void* h,uint32_t v){
    // A compare value moves only with the timer halted: no pulse can be cut or stretched by it.
    plant::require(!plant::running,"compare value written with the timer running");
    plant::require(v>=1 && v<=3,"unmodeled compare value");
    plant::comparator_value[plant::id(h,6)]=int(v);return ESP_OK;}
int mcpwm_new_generator(void* op,const mcpwm_generator_config_t* c,void** out){int i=plant::generators++;plant::require(i<6&&c->gen_gpio_num==10+i,"generator wiring");plant::generator_op[i]=plant::id(op,3);plant::generator_pin[i]=c->gen_gpio_num;*out=plant::handle(i);return ESP_OK;}
int mcpwm_generator_set_action_on_compare_event(void* g,mcpwm_gen_compare_event_action_t action){int i=plant::id(g,6),c=plant::id(action.comparator,6);plant::require(action.direction==MCPWM_TIMER_DIRECTION_UP&&plant::comparator_op[c]==plant::generator_op[i],"compare routing");if(action.action==MCPWM_GEN_ACTION_HIGH){plant::require(plant::comparator_value[c]==1,"unmodeled rising compare");plant::high_comparator[i]=c;}else{plant::require(action.action==MCPWM_GEN_ACTION_LOW&&plant::comparator_value[c]==3,"unmodeled falling compare");plant::low_comparator[i]=c;}return ESP_OK;}
int mcpwm_timer_enable(void*){return ESP_OK;}
int mcpwm_timer_disable(void*){plant::running=false;return ESP_OK;}
int mcpwm_timer_start_stop(void*,int command){
    if(command==MCPWM_TIMER_START_NO_STOP) {
        const uint64_t lp=plant::timing.latch_phase%plant::period;
        plant::require(plant::timing.entry_latency<plant::period,"entry latency of a period or more is not modeled");
        plant::running=true;plant::timer_epoch=plant::cycle;plant::next_irq=plant::cycle+plant::timing.entry_latency;
        plant::next_tep=plant::cycle;plant::tep_flag=false;
        plant::next_latch=plant::cycle+(lp?lp:plant::period);plant::sched_platch();
        plant::next_rise=plant::next_fall=plant::stop_at=plant::irq_at=plant::never;plant::isr_exit=plant::never;
        if(plant::burst_gap)plant::next_burst(plant::cycle);
        else if(plant::burst_on<plant::cycle)plant::burst_on=plant::never;
        plant::note("timer_start");plant::trace('S');
    }
    else {plant::require(command==MCPWM_TIMER_STOP_FULL,"unmodeled timer command");plant::stop_at=plant::next_irq-plant::timing.entry_latency;if(plant::stop_at<plant::cycle)plant::stop_at+=960;plant::note("timer_stop_request");}
    return ESP_OK;
}
int mcpwm_timer_set_period(void*,uint32_t p){plant::require(p==4,"unmodeled period");return ESP_OK;}
int mcpwm_del_generator(void*){return ESP_OK;} int mcpwm_del_comparator(void*){return ESP_OK;}
int mcpwm_del_operator(void*){return ESP_OK;} int mcpwm_del_timer(void*){return ESP_OK;}
int esp_intr_alloc(int,int,void(*callback)(void*),void* arg,void** out){plant::irq=callback;plant::irq_arg=arg;*out=plant::handle(0);return ESP_OK;}
int esp_intr_free(void*){plant::irq=nullptr;return ESP_OK;}
void periph_module_reset(int module){plant::require(module==PERIPH_PWM0_MODULE,"peripheral reset");MCPWM0.int_ena.val=0;
    // After a reset no force is in effect: a generator pulses in every period until a forced-LOW
    // gate has been latched (an immediate write, or a shadowed one at its latch event).
    for(int i=0;i<3;++i)plant::shadow[i]=plant::latched[i]=0;}
uint32_t esp_cpu_get_cycle_count() {
    if(plant::stall_after_write){const uint64_t s=plant::stall_after_write;plant::stall_after_write=0;plant::trace('T',1,int32_t(s));plant::advance(s);}
    plant::advance(16);return uint32_t(plant::cycle);
}
void esp_rom_delay_us(uint32_t us){plant::run_us(us);}
