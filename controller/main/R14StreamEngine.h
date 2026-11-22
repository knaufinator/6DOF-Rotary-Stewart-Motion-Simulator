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
void r14_stream_svc_diag(uint32_t* n,uint64_t* sum_us);   // build 26 diagnostic
// The counters of the LIVE run in hand as they stand (r.live, updates.., peaks, linked in r.linked).
// False: no LIVE run is open (r is left alone).
bool r14_stream_m0_live_peek(R14StreamM0Result& r);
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
