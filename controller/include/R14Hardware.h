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
// Build 46 (auto-home as a board feature): switch the sensor field feed (as R14:FIELD=1 / =0 does), and whether this boot
// came from a power-on reset (esp_reset_reason() == ESP_RST_POWERON; brown-out, panic, watchdog, software: false).
void r14_hardware_field_request(bool on);
bool r14_hardware_power_on_reset();
#endif
