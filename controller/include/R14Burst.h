// Burst source of the 500 kHz drive test (PLAN-500K.md stage 1d), in the commissioning firmware.
// One RMT transmit channel sends a finite train of 1 us high / 1 us low pulses on STEP0 (IO4)
// by the hardware loop count with auto-stop. Off until COM:BURST OPEN: before that no RMT
// channel of this file exists (the status LED keeps its own). STEP0 belongs to the step engine
// (MCPWM generator) at all times except inside r14_burst_fire(), which re-points the pad to the
// RMT channel, sends, and gives the pad back before it returns, whatever happened.
// The commissioning poll task is the only caller. It decides when a burst may be sent (armed on
// axis 0 alone, at rest at the reference, engine idle; R14CommissionModel.h) and counts the
// pulses on the pad counter: nothing here is trusted for the count.
#pragma once
#include <cstdint>
// Makes the channel (once per boot; later calls only report). Only in phase OFF: making it
// re-points STEP0 for a moment, with the pulse gate closed. false: no channel, nothing changed.
bool r14_burst_open();
bool r14_burst_ready();
// n pulses as sym pulses per loop pass, n / sym passes (2..1023; the caller has checked the
// bounds). Returns after the train has ended and STEP0 is the engine's again. false: the
// driver refused or did not report the end in time.
bool r14_burst_fire(uint32_t n,uint32_t sym);
