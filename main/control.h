#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

// Initialize servo control module
esp_err_t control_init(void);

// Set servo pulse for servo index (0..4)
void control_set_servo_pulse(int index, int microseconds);

// Set servo calibration ranges
void control_set_servo_range(int index, int16_t min_us, int16_t max_us);

// Start control task
void control_start_task(void);

#ifdef __cplusplus
}
#endif


