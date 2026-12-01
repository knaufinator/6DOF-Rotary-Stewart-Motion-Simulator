#pragma once
// Build 25: the one task R14Commission.cpp makes (the pose stage of a LIVE COM:RAW run, "r14pose").
// The plant has no scheduler: a notification runs one pass of the task body at once, in the caller
// (plant_commission.cpp: xTaskNotifyGive runs the body until its next ulTaskNotifyTake).
#include <glue_sdk.h>
#include <cstdint>
using TaskHandle_t=void*;
using TaskFunction_t=void(*)(void*);
#ifndef pdPASS
#define pdPASS 1
#endif
#ifndef portMAX_DELAY
#define portMAX_DELAY 0xffffffffu
#endif
int xTaskCreatePinnedToCore(TaskFunction_t fn,const char* name,uint32_t stack,void* arg,unsigned prio,TaskHandle_t* handle,int core);
void xTaskNotifyGive(TaskHandle_t handle);
// Build 44: from the cue timer's interrupt; the plant runs the task's pass at once, as xTaskNotifyGive.
#ifndef BaseType_t
using BaseType_t=int;
#endif
inline void vTaskNotifyGiveFromISR(TaskHandle_t handle,BaseType_t* woken){if(woken)*woken=0;xTaskNotifyGive(handle);}
// Build 29b: the core the caller runs on (the plant's board: r14_commission_init on core 1, as
// StepDirRuntime.cpp calls it; the poll task R14IO on core 0), and the end of a task.
int xPortGetCoreID();
void vTaskDelete(TaskHandle_t handle);
uint32_t ulTaskNotifyTake(int clear,uint32_t wait);
// Build 44: the cue task paces itself with vTaskDelayUntil on the 1 kHz FreeRTOS tick. On the plant a delay ends the task's pass;
// run_us wakes the task again at the tick it waits for (plant_commission.cpp), and that pass's vTaskDelayUntil returns at once.
using TickType_t=uint32_t;
#ifndef configTICK_RATE_HZ
#define configTICK_RATE_HZ 1000
#endif
TickType_t xTaskGetTickCount();
void vTaskDelayUntil(TickType_t* previous,TickType_t increment);
