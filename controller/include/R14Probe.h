// Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1b and 1c), in the commissioning firmware.
// No motion: only module pads that connect to nothing on the R14 board are driven (IO3, IO45,
// IO46; R14ProbeModel.h). Everything is off until COM:PRB ENTER is granted, which the
// commissioning poll task does only in phase OFF with the engine stopped; while the hold
// stands every other request is refused there. COM:PRB EXIT is granted only with the stream
// closed and no test running, so the pads and peripherals are back as they were.
// Grammar, parsing and refusals: R14ProbeModel.h (the PC tests run the same code).
#pragma once
#include <atomic>
// text: what follows "COM:PRB" (not ENTER or EXIT: those are requests of the poll task).
// Always answers with one line.
// held: the hold (COM:PRB ENTER granted). A test starts only with the hold standing at the
// moment it claims the probe (r14probe::claim_start).
void r14_probe_command(const char* text,const std::atomic<bool>& held);
// COM:PRB EXIT: gives the hold back if it stands, no test is running or starting and the
// stream is closed (r14probe::claim_release). True: given back.
bool r14_probe_release(std::atomic<bool>& held);
// A running test ends at its next check; an open stream stays in its idle block (pads low).
void r14_probe_abort();
// From the panic handler, before anything is printed: the pad counters of a deliberate
// panic or hang test are read there. Does nothing unless such a test is armed.
#ifdef __cplusplus
extern "C" {
#endif
void r14_probe_panic_hook(void);
#ifdef __cplusplus
}
#endif
