// The stream engine ("engine 1", DESIGN-STREAM-ENGINE.md), stage S2: the chain and the
// renderer of R14StreamModel.h on the LCD transport (R14LcdStream.h), on the twelve real
// pads (STEP 0..5 on LCD lines 0..5, DIR 0..5 on lines 6..11), dry.
// Dry rule: the engine takes the pads only while the field supply reads off
// (field_good_local=0), the E-stop pad reads 1 and the inhibit reads back asserted
// (GPIO47 high, GPIO48 low); it looks at the three pads again in every service call and at
// the field supply from its task, and makes a hard stop and gives the STEP pads up when one
// of them changes. Once the engine has been opened the hold (COM:PRB ENTER) is not given
// back: dry mode ends only by a reboot.
// Engine 0 (MCPWM) is not touched: nothing here runs before COM:PRB ENG OPEN is granted,
// except the boot release, which acts only when a restart left a pad on LCD_CAM.
// What the service does with the chain: R14StreamEngineModel.h (the PC tests run the same code).
#pragma once
#include <atomic>
#include <cstdint>
#include "R14StreamM0Model.h"
#include "R14EStopPause.h"
// text: what follows "COM:PRB ENG". Always answers with one line. held, busy: the hold and
// the claim of the probe (one test at a time, of the probe or of the engine). probe_open:
// the stream of the probe has the LCD block.
void r14_stream_engine_command(const char* text,const std::atomic<bool>& held,std::atomic<bool>& busy,bool probe_open);
// The engine has the twelve pads.
bool r14_stream_engine_open();
// Settings writes against a live stream (design 4.7; Gate in R14StreamEngineModel.h). The
// probe takes the hold while its stream is open: true when no write is under way any more.
// Every writing call of the settings store is refused while the engine or the probe holds.
bool r14_stream_settings_hold(bool on);
// Tests only (the control): the writes pass although a stream is live.
void r14_stream_settings_bypass(bool on);
uint32_t r14_stream_settings_refused();
// The engine was opened since the boot: the hold stays.
bool r14_stream_engine_dry();
// A running test ends with a hard stop at its next check.
void r14_stream_engine_abort();
// ---- Build 21: the engine on MOTOR 0 ALONE (R14StreamM0Model.h), for the commissioning code ----
// Only the STEP and the DIR pad of axis 0 (GPIO4, GPIO10) are ever pointed at the LCD lines;
// the ten pads of axes 1-5 stay what they were (engine 0's, stopped, low) for the whole life
// of the stream, and a block that holds a pulse of another axis is refused before it is
// rendered. No pulse is made by hand in this mode. The pin counter of axis 0 is the
// commissioning code's own unit (STEP0 by the level of DIR0), read in every service call:
// the bracket check of the engine runs on it.
// Two ways in. Motor: the caller (R14Commission.cpp, phase STREAM) has stopped engine 0 and
// holds the permission (r14_stream_m0_permit) true while its model allows the stream; the
// service looks at it, at the E-stop pad and at the inhibit readback every 250 us and makes
// a hard stop (inhibit first) when one of them is not as it must be. Dry: the dry rule of
// stage S2 in its place (the spare board).
struct R14StreamM0Result {
    int open_step=0,detail=0;          // 0: the engine was opened. Else the step that failed (nothing was played)
    int32_t linked=0,pin=0;            // pulses booked since OPEN (signed), and the pin counter over the same time
    int fault=0;                       // r14engine fault of the core (1 underrun, 3 bracket: booked and pin disagree, ...)
    bool dead=false,quiet=false,done=false,halted=false;
    uint32_t underruns=0,refused=0,dropped=0,stops=0,halts=0,bracket_bad=0,addr_bad=0,doubt=0;
    uint32_t r_n=0,r_max_us=0,r_over=0,svc_max_us=0,svc_gap_us=0,wake_max_us=0,cycles=0,ms=0;
    int32_t lead_min=0,peak_hi=0,peak_lo=0;
    uint64_t pulses=0,blocks=0;
    // Build 25, a LIVE run (r14m0::LiveGen): mailbox writes taken, blocks and spells without a
    // fresh one, blocks at 250 pulses and above 125, blocks each rule bounded, targets clamped
    // in, the largest |target - P| seen.
    bool live=false;
    uint32_t updates=0,stale_blocks=0,stales=0,n500=0,nfast=0,hit_rate=0,hit_acc=0,hit_win=0,hit_w100=0,hit_clamp=0,clamped_in=0;
    int32_t err_max=0;
};
// 0: started (the engine task opens the engine, plays the pattern, closes). Else refused: 1 busy
// or the S2 engine or the probe has the LCD, 2 no task, 3 the pin counter of axis 0 was not found.
int r14_stream_m0_start(const r14m0::Params& p,bool dry);
// Build 25: the LIVE run (r14m0::LiveGen in place of the pattern). Returns as r14_stream_m0_start.
int r14_stream_m0_start_live(const r14m0::LiveParams& p,bool dry);
// The mailbox of a LIVE run, written under the engine lock (any context but an interrupt).
// False: no LIVE run is open and alive (nothing written).
bool r14_stream_m0_live_put(int32_t target);
// The counters of the LIVE run in hand as they stand (r.live, updates.., peaks, linked in r.linked).
// False: no LIVE run is open (r is left alone).
bool r14_stream_m0_live_peek(R14StreamM0Result& r);
// ---- Build 28: LIVE6, a LIVE run of more than axis 0 (r14m0::LiveGen6, LiveParams::axes != 1) ----
// The pads of every lane of axes are taken (STEP a to LCD line a, DIR a to line 6+a), each STEP
// pad must read low first, and each counted lane's DIR sign is checked at the open. The counted
// lanes are axis 0's unit and the COM:PADSEL units of the lanes of axes, found by the GPIO
// matrix; the engine's bracket check runs on every counted lane in the run (one counting
// routine, as axis 0's: raw differences, never folded). The same states and calls as the stream
// of motor 0 (r14_stream_m0_state, _halt, _stop, _take, _permit); r14_stream_m0_live_put is
// refused in such a run (r14_stream_live6_put in its place).
// R14Live6Result: the books of the last LIVE run of any axes (a run of axis 0 has its timing and
// lane 0 only). Kept in a static of the engine, copied out whole under the engine lock; a caller
// keeps its own static copy (no stack grows: the 26b lesson).
struct R14Live6Result {
    bool have=false,running=false;
    int open_step=0,open_detail=0;
    uint32_t axes=1,counted=1;
    int32_t linked[6]={},pin[6]={};        // pin: counted lanes only (0 for the others)
    uint64_t pulses[6]={};
    int fault_axis=-1;int64_t bad_count=0,bad_lo=0,bad_hi=0;   // the engine's first disagreement (bracket or dwell)
    int32_t peak_hi[6]={},peak_lo[6]={},err_max[6]={};
    uint32_t n500[6]={},hit_rate[6]={},hit_acc[6]={},hit_win[6]={},hit_w100[6]={},hit_clamp[6]={};
    uint32_t updates=0,stale_blocks=0,stales=0,clamped_in=0,div_hits=0,div_over=0;int32_t div_peak=0;bool div_end=false;
    uint32_t n500_k[7]={};                 // blocks with k driven lanes at 250 pulses (500k pps) at once, k = 0..6
    uint32_t gen_max_us=0,hold_max_us=0;   // LiveGen(6)::step inside core.next; the first lock hold of render_one
    // The engine's own work per core over the run (cycle sums): renders (core 1) and their first lock hold,
    // service calls (core 0, esp_timer task); means in us, counts, and the run's time from its resume, ms.
    uint32_t r_n=0,r_avg_us=0,hold_avg_us=0,svc_n=0,svc_avg_us=0,run_ms=0;
    int can_lane=-1,can_mode=0,can_sign=0;bool can_done=false;uint32_t can_block=0,can_tries=0;
    // Build 31css (r14m0::LiveGen6): css of the run, blocks under the shared scale, scaled, held, forced, smallest scale permille.
    int css=0;uint32_t css_blocks=0,css_scaled=0,css_hold=0,css_forced=0;int32_t css_min_pm=1000;
    // Build 47: the cut of the hard stop that ended the run (R14EStopPause.h; es.have false: the run did not end by a hard
    // stop of the engine). es_pad: the E-stop input read asserted at that stop.
    r14pause::Raw es;bool es_pad=false;   // build 47b: the raw schedule and times (the commission side works backward from it)
};
// 0: started. 1 refused (busy, bounds, axes 1, a canary or no divergence ceiling on the motors),
// 2 no task, 3 the pin counter of axis 0 was not found. counted: the lanes the caller expects
// counted (axis 0 and its COM:PADSEL set inside axes); a different set found at the open fails
// it (open_step 3). engine_inv: engine 0's DIR inversion mask (COM:ENG? stats[15]).
int r14_stream_live6_start(const r14m0::LiveParams& p,bool dry,uint32_t counted,uint32_t engine_inv);
// The mailbox of a LIVE6 run: one whole set of six targets, under the engine lock.
bool r14_stream_live6_put(const int32_t t[r14m0::kAxes]);
// The six booked counts of the LIVE6 run in hand. False: none is open.
bool r14_stream_live6_linked(int32_t v[r14m0::kAxes]);
// Build 47b: the GPIO21 edge interrupt's ring (t us, level after the edge; n edges since boot, the newest at (n-1) & 15).
// Installs the interrupt when it is not yet. False: it could not be installed.
bool r14_stream_es_edges(int64_t t[16],uint8_t lvl[16],uint32_t& n);
// The books of the LIVE run in hand as they stand (running set). False: none is open (r left alone).
bool r14_stream_live6_peek(R14Live6Result& r);
// Build 36 (COM:LIVEM?): the window of the LIVE6 run in hand since the last read (r14m0::LiveGen6 err_w, div_w,
// peak_w, blocks_w, n500_w, stale_w), read and cleared in one hold of the engine lock, plus the run's divergence
// peak and ceiling, the longest LiveGen6::step and the run's time. The run's books are not touched.
struct R14Live6Win {
    int32_t err[6]={},peak[6]={},div=0,div_peak=0,div_max=0;
    uint32_t blocks=0,n500=0,stale=0,gen_max_us=0,run_ms=0;
};
// False: no LIVE6 run is open (w left alone).
bool r14_stream_live6_window(R14Live6Win& w);
// The divergence ceiling of the LIVE6 run in hand was passed (LiveGen6::div_end): it holds; the caller ends it in order.
bool r14_stream_live6_div_end();
// The books of the last LIVE run (have=false: none since the boot).
void r14_stream_live6_last(R14Live6Result& r);
// 0 idle, 1 opening, 2 the pattern plays, 3 ending (what is linked plays out, the pads go back), 4 done: take the result.
int r14_stream_m0_state();
// The engine is free for a stream of motor 0 (idle, the S2 engine closed, the pin counter of axis 0 found).
bool r14_stream_m0_can();
// The pulses linked so far (signed, from OPEN): the booked count of axis 0 while the stream
// runs. False: the engine is not open in this mode (v is left alone).
bool r14_stream_m0_linked(int32_t& v);
void r14_stream_m0_permit(bool on);
// The ordered end: no further block; what is linked plays out.
void r14_stream_m0_halt();
// The hard stop: inhibit, then the revoke of every block that has not begun; the block that
// plays ends at the pin, so the pulses linked and the pin counter stay equal. linked: the
// pulses linked after it. False: the engine is not open in this mode (the permission is the
// stop then: r14_stream_m0_permit(false)).
bool r14_stream_m0_stop(int32_t& linked);
// State 4 only: the result, and the engine is idle again (the pads are engine 0's).
bool r14_stream_m0_take(R14StreamM0Result& r);
// The dry rule as it reads now (task context).
bool r14_stream_m0_dry();
// Memory of the caller that the transport of the stream of motor 0 stands on while that stream
// is open (the heap of this firmware is too small for it): internal RAM, at least 2 kB a block.
// Given once; the caller does not use it while r14_stream_m0_state() is not 0.
void r14_stream_m0_lend(void* mem,uint32_t bytes);
// How many blocks of the last open stood in it.
int r14_stream_m0_lent();
// The memory the transport is made of (internal, DMA capable): free bytes and the largest block.
// The transport needs 18 blocks of 2 kB and two task stacks of 4 kB.
void r14_stream_m0_heap(uint32_t& free_bytes,uint32_t& largest);
#ifdef __cplusplus
extern "C" {
#endif
// From the panic handler, before anything else: inhibit, the six STEP pads to plain outputs
// (low), then the record of what was linked. Does nothing unless the engine is open.
void r14_stream_engine_panic_hook(void);
// At the boot, right after the inhibit pads are set and before any peripheral is: completes
// the record of a handler and takes pads and LCD_CAM back if a restart left them.
void r14_stream_engine_boot(void);
// From the wrapper of the flash layer (StepDirRuntime.cpp), cache still on: counts the flash
// operations that come while the engine is open.
void r14_stream_engine_flash_op(void);
#ifdef __cplusplus
}
#endif
