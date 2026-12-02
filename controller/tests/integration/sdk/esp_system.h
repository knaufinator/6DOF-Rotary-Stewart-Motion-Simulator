#pragma once
// Build 46 (test glue): R14Hardware.cpp includes esp_system.h for esp_reset_reason (r14_hardware_power_on_reset, used only with
// R14_AXIS0_COMMISSION). The integration targets compile R14Hardware.cpp without it; the declarations only.
typedef enum { ESP_RST_UNKNOWN = 0, ESP_RST_POWERON = 1 } esp_reset_reason_t;
esp_reset_reason_t esp_reset_reason(void);
