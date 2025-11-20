#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// Accelerometer data structure
typedef struct {
    float x;
    float y; 
    float z;
} accel_data_t;

// Gyroscope data structure
typedef struct {
    float x;
    float y;
    float z;
} gyro_data_t;

// Temperature data structure
typedef struct {
    float temperature_celsius;
} temp_data_t;

// Accelerometer module initialization
esp_err_t accelerometer_init(void);

// Check if accelerometer data is ready
bool accelerometer_data_available(void);

// Check if gyroscope data is ready  
bool gyroscope_data_available(void);

// Read accelerometer data (in g)
esp_err_t accelerometer_read(accel_data_t *data);

// Read gyroscope data (in dps)
esp_err_t gyroscope_read(gyro_data_t *data);

// Get latest cached samples (thread-safe getters)
esp_err_t accelerometer_get_latest(accel_data_t *out_accel);
esp_err_t gyroscope_get_latest(gyro_data_t *out_gyro);

// Read temperature data (in Celsius)
esp_err_t temperature_read(temp_data_t *data);

// Check if temperature data is ready
bool temperature_data_available(void);

// Start the sensor reading task
void accelerometer_start_task(void);

// Task function for continuous sensor reading
void accelerometer_task(void *pvParameters);

// Command control functions
void accelerometer_set_debug_mode(bool enabled);
void accelerometer_print_all_data(void);
void accelerometer_print_accel_only(void);
void accelerometer_print_gyro_only(void);
void accelerometer_print_temp_only(void);

// LSM6DSOX SPI functions (moved from lsm6dsox_spi.h)
esp_err_t lsm6dsox_add_device(spi_host_device_t host, int cs_gpio, int clock_hz, spi_device_handle_t *out_handle);
esp_err_t lsm6dsox_read_reg(spi_device_handle_t dev, uint8_t reg, uint8_t *out_val);
esp_err_t lsm6dsox_write_reg(spi_device_handle_t dev, uint8_t reg, uint8_t val);
esp_err_t lsm6dsox_read_multi(spi_device_handle_t dev, uint8_t start_reg, uint8_t *buf, size_t len);
void lsm6dsox_dump_regs(spi_device_handle_t dev);
bool lsm6dsox_recovery_attempt(spi_device_handle_t dev);

#ifdef __cplusplus
}
#endif
