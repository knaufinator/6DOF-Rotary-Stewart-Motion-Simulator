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
