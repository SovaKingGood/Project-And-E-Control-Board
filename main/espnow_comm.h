#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "system_config.h"
#include "servo_control.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Who initiated a change (for future merge logic) */
typedef enum {
    CTRL_SOURCE_CONTROLLER = 0,
    CTRL_SOURCE_DISPLAY    = 1,
} ctrl_source_t;

/* Drive modes - using system_config.h definition */

/* =================== CONTROLLER (command) PACKET =================== */
typedef struct {
    /* header */
    uint32_t packet_id;
    uint32_t timestamp_ms;

    /* analog */
    int16_t left_stick_x, left_stick_y;
    int16_t right_stick_x, right_stick_y;
    uint8_t left_trigger, right_trigger;

    /* digital */
    union {
        uint16_t buttons_raw;
        struct {
            uint16_t dpad_up:1, dpad_down:1, dpad_left:1, dpad_right:1;
            uint16_t button_x:1, button_a:1, button_b:1, button_y:1;
            uint16_t l1:1, r1:1, l3:1, r3:1;
            uint16_t select:1, start:1, home:1, reserved:1;
        } buttons;
    };
    uint8_t dpad;          /* as reported by Bluepad32 */
    uint8_t misc_buttons;  /* select/start/home, etc. */

    /* motion */
    int16_t gyro_x, gyro_y, gyro_z;
    int16_t accel_x, accel_y, accel_z;
    
    // Servo calibration ranges (min/max microseconds) for up to 5 servos
    int16_t servo_min[5];
    int16_t servo_max[5];
    
    // Throttle trim values (microseconds) - per drive mode
    int16_t throttle_trim_min[4];    // Minimum throttle for PARK/SPORT/DRIVE/ECO
    int16_t throttle_trim_max[4];    // Maximum throttle for PARK/SPORT/DRIVE/ECO
    int16_t throttle_trim_center[4]; // Center/neutral throttle for PARK/SPORT/DRIVE/ECO

    /* state */
    uint8_t controller_battery;   /* 0..100 */
    uint8_t drive_mode;           /* drive_mode_t */
    uint8_t park_request;         /* 1 => request PARK/STOP */
    uint8_t source;               /* ctrl_source_t */

    /* trailing book-keeping */
    uint32_t timestamp;           /* ms */
    uint8_t  checksum;
} __attribute__((packed)) espnow_controller_data_t;

/* =================== TELEMETRY PACKET (car -> UI) =================== */
typedef struct {
    int32_t rpm;
    float accel_x, accel_y, accel_z;  // Accelerometer data in g
    float gyro_x,  gyro_y,  gyro_z;   // Gyroscope data in dps
    uint16_t batt_mv;
    uint32_t timestamp_ms;
    uint8_t  reserved;
    uint8_t  checksum;
} __attribute__((packed)) espnow_telemetry_t;

// Function declarations
esp_err_t espnow_comm_init(void);
void espnow_send_data(void);
void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len);
void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status);

// ESP-NOW Statistics functions
void espnow_print_stats(void);
void espnow_get_stats(uint32_t* sent, uint32_t* success, uint32_t* failed, uint32_t* received);

// ESP-NOW sender task
void espnow_task_start(void);

// Controller data processing
void process_controller_data(const espnow_controller_data_t *data);



#ifdef __cplusplus
}
#endif
