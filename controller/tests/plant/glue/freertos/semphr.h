#pragma once
// Build 29b: the binary semaphore r14_commission_init waits on while a core-0 task makes axis 0's
// pad counter (setup_counter_core0). The plant runs that task at once, in the caller.
#include <glue_sdk.h>
#include <freertos/task.h>
using SemaphoreHandle_t=void*;
SemaphoreHandle_t xSemaphoreCreateBinary();
int xSemaphoreGive(SemaphoreHandle_t);
int xSemaphoreTake(SemaphoreHandle_t,uint32_t wait);
void vSemaphoreDelete(SemaphoreHandle_t);
