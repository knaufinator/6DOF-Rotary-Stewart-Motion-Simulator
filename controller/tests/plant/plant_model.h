#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>
namespace plant {
struct Event {uint64_t cycle;std::string kind;int axis;int64_t value;};
struct Axis {
    int64_t physical=0,pin_steps=0,drive_steps=0;
    uint64_t rising_edges=0,falling_edges=0,last_rise=0,last_dir=0;
    uint64_t last_width=0,narrow_pulses=0;   // high width of the last pulse (cycles); pulses of 1 us
    bool step_high=false,stalled=false,wiring_inverted=false,alarm=false,dir_changed=false;
    unsigned miss_every=0;
    int64_t hall_at=8,minimum=-10000,maximum=10000;
    int hall_fault=0; // 0=position-derived NC; 1=stuck closed; 2=stuck open
};
// Timing knobs of the modeled peripheral and interrupt path. The defaults are the
// declared ideal contract every existing scenario runs against; plant_timing.cpp
// changes them to board-like values. None of this is a measured MCPWM model.
struct Timing {
    uint64_t latch_phase=955;    // shadow latch at TEZ (gate latch method 1), cycles after the period event
                                 // (taken modulo one period); the pulse frame starts there with either method
    uint64_t tep_lead=299;       // gate latch method 2 (TEP): the shadow latch is this many cycles before
                                 // latch_phase. 299 puts it at 640 in the engine's frame (the engine default)
    uint64_t count_zero=721;     // the timer count reads 0 from this many cycles after the period event
                                 // (entry_latency + 649: the engine's frame origin is then the edge it sees
                                 // minus 729, the board's SMSE_TV_OFFSET_CYC, within +-8 cycles)
    uint64_t entry_latency=72;   // period event to handler entry
    uint64_t reentry_gap=0;      // 0: a period event that arrives while the handler runs is served at the
                                 // next period event. >0: it is served this many cycles after the handler
                                 // returns, and no entry happens sooner than that after a return.
    uint64_t entry_jitter=0;     // seeded uniform extra entry latency, 0..entry_jitter cycles
    uint64_t gate_write_cost=0;  // cycles consumed before each gate register write lands
    uint64_t tail_cost=0;        // cycles the handler stays busy after the engine body returns
    bool record_events=true;     // false: note() drops events (multi-second runs)
    // Seeded stall inside the handler: about one handler in stall_gap (0 = never) loses
    // 0..stall_max cycles, either between the last gate write and the next cycle read
    // (the engine's timestamp) or, with stall_before_write, just before the first gate write.
    uint64_t stall_max=0,stall_gap=0;
    bool stall_before_write=false;
};
extern Timing timing;
// Trace ring (off until trace_enable). kind: E handler entry, X handler exit, W gate
// write (a=operator, b=register value), L shadow latch (b=bit i set when generator i is
// released), R STEP rising edge (a=axis, b=decoded sign), D DIR change (a=axis, b=level),
// M interrupts masked, U unmasked, S timer start, P timer stopped.
struct Trace {uint64_t cycle;char kind;int8_t a;int32_t b;};
void trace_enable(size_t capacity);
std::vector<Trace> trace_snapshot();
// Called in handler context right after the engine body returns (before tail_cost).
extern void (*after_isr)();
// Poll mode of the engine: while the period interrupt is disabled in int_ena and this is
// set, the model calls it where it would have entered the handler (same entry_latency,
// reentry_gap, jitter and masking knobs, now describing the poll loop), provided the
// period-event flag is up. It must clear the flag through int_clr and return true.
extern bool (*poll)();
// Fault injection: the timer count reads 0 until this cycle (0 = off), so a reading of the
// timer phase that ends before it fails.
extern uint64_t timer_stuck_until;
// Seeded interrupt-masked bursts: start gaps uniform in 0..2*mean_gap cycles after the
// previous burst ends, length uniform in min_len..max_len. mean_gap 0 switches them off.
void mask_bursts(uint64_t seed,uint64_t mean_gap,uint64_t min_len,uint64_t max_len);
// One masked burst at an absolute cycle (reproducers).
void mask_once(uint64_t start_cycle,uint64_t length);
void seed_jitter(uint64_t seed);
bool gates_idle();               // every gate closed in both the shadow and the latched register
extern uint64_t stall_count;
extern uint64_t timer_epoch;        // cycle of the last timer start (period events at epoch + k*960)
extern uint64_t last_gate_release;  // cycle of the last gate write that released any generator
extern uint64_t last_gate_write;    // cycle the last gate register write landed
extern uint64_t isr_entry_cycle;    // cycle the handler was last entered
extern uint64_t isr_entries,mask_burst_count;
extern std::array<Axis,6> axes;
extern std::vector<Event> events;
extern uint64_t cycle;
void require(bool,const std::string&);
void initialize(uint64_t epoch=0);
void advance(uint64_t cycles);
void run_us(uint64_t us);
void mask_irq(bool);
void independent_inhibit(bool);
bool hall_closed(int);
bool all_step_low();
bool timer_running();
uint64_t pulse_width_cycles();      // high width the generators emit (falling compare in force): 240 or 480
void external_pulses(int axis,int n);   // 1 us / 1 us pulses on a STEP pin from another source
bool dir_level(int axis);               // level of the DIR pin
void force_dir(int axis,bool high);     // fault injection: the DIR pin written from outside the engine
void note(const std::string&,int axis=-1,int64_t value=0);
void save(const std::string& path,const std::string& scenario,const std::string& error,
          const std::array<int32_t,6>& counted,int fault_code,bool stop_timing_fault);
}
