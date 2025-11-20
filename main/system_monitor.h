#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// System monitoring functions
void system_monitor_init(void);
void system_monitor_print_psram_info(void);
void system_monitor_test_psram_allocation(void);
void system_monitor_print_system_stats(void);
void system_monitor_print_device_info(void);

// PSRAM testing functions
void system_monitor_test_psram_read_write(void);
void system_monitor_show_psram_status(void);

#ifdef __cplusplus
}
#endif
