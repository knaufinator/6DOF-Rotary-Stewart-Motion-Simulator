#pragma once
// Task-context bring-up diagnostics. No command in this interface arms motion.
void r14_hardware_start();
bool r14_hardware_command(const char* command, int source);

#if defined(R14_AXIS0_COMMISSION)
#include "R14BoardIo.h"
bool r14_hardware_snapshot(r14::BoardInputs&);
bool r14_hardware_torque_clock();
// Build 42b (torque-drop homing): assert torque clear (MCP23017 GPA7 low): the one all-six torque latch drops.
bool r14_hardware_torque_release();
#endif
