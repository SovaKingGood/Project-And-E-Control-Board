#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Initialize all system modules and start tasks. Returns ESP_OK on success.
// The return value specifically indicates accelerometer initialization status.
esp_err_t system_init(void);

#ifdef __cplusplus
}
#endif


