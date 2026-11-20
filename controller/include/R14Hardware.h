#pragma once
// Task-context bring-up diagnostics. No command in this interface arms motion.
void r14_hardware_start();
bool r14_hardware_command(const char* command, int source);

#if defined(R14_AXIS0_COMMISSION)
#include "R14BoardIo.h"
bool r14_hardware_snapshot(r14::BoardInputs&);
bool r14_hardware_torque_clock();
#endif
