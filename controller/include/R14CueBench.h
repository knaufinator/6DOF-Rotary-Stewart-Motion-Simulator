#pragma once
// Build 44 step 1 (owner A32, 2026-12-01: "first a no-motion timing measurement of one cue step on the spare board"):
// the chip cost of the cue stage, the pose stage and the IK, and a CPU meter per core. Board only (main/R14CueBench.cpp);
// the host plant links stubs. Nothing here moves a motor or touches a run: the bench works on its own copies of the
// stages with the settings the board holds now, the meter only watches the idle tasks.
//
// COM:CUEBENCH [n] [prio]   one task on core 1 at priority prio (default 4: the planned cue task's), n steps (default 2000):
//   CUEBENCH:what=<w> hz=<hz> mode=<crit|task> n=<n> min=<cyc> mean=<cyc> p99=<cyc> max=<cyc> min_us=.. mean_us=.. p99_us=..
//   max_us=..   for w = cue (CueStage::feed at the tick rate hz, 100 / 250 / 500), pose (PoseStage::evaluate with the
//   board's IK, the COM:TUNE settings), ik (the IK of six arms alone). crit: each call inside a critical section on core
//   1 (interrupts of that core off: compute only); task: the same call in the task with nothing masked (preemption in).
// COM:CPU START | STOP | ?   idle-hook meter on both cores (the idle task's loop timed with esp_timer: a gap of at most
//   kIdleGapUs between two passes is idle time). CPU:busy0_pm=<per mille> busy1_pm=.. span_ms=.. on=..
#include <cstdint>
#include "R14CueStage.h"
#include "R14PoseStage.h"

struct R14CueBenchArgs {
    r14::CueTune cue; r14::PoseTune pose; float scale[6]={}; int (*ik)(const float*,int32_t*)=nullptr;
    int n=2000; int prio=4;
};
// false: a bench runs already or no task could be made. The task prints its lines and ends itself.
bool r14_cuebench_start(const R14CueBenchArgs& a);
// op 0 start (reset), 1 stop, 2 query; prints the CPU: line. false: refused (no hook could be registered).
bool r14_cpu_meter(int op);
// Busy share per core in per mille since START (or the last STOP), -1 when the meter never ran. For the fixed-tick status.
void r14_cpu_meter_read(int32_t busy_pm[2],int64_t* span_us);
// Build 44 (intake study): COM:RTS RESET | COM:RTS?  per-task run time since RESET (FreeRTOS run-time stats; only in an image
// built with CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS, otherwise "RTS:off") and the console read loop's counters
// (CobsTransport: cmd frames, cycles spent dispatching them, longest pause between two reads of the console task).
// op 0 reset, 1 report.
void r14_rts(int op);
// COM:RTS PRIO <n>: the console task's priority (diagnostic). Prints RTS:prio.
void r14_rts_prio(int prio);
// Build 44b: the console task's priority, silently (TICK runs: 4 from the open, 2 at the end). Board: vTaskPrioritySet.
void r14_console_prio(int prio);
// Build 44b: a task's priority (the pose task in a TICK run: 5 above the cue task, 3 again at the end). h: a TaskHandle_t.
void r14_task_prio(void* h,int prio);
// Build 44b: the console gives up its core for one tick (board: vTaskDelay(1); the plant: nothing).
void r14_console_yield();
