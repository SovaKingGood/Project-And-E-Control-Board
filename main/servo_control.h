#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/ledc.h"
#include "system_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// SERVO CONTROL TYPES AND STRUCTURES
// ============================================================================

typedef struct {
    uint8_t pin;                    // GPIO pin number
    ledc_channel_t channel;         // LEDC channel
    uint16_t pulse_min_us;          // Minimum pulse width (microseconds)
    uint16_t pulse_max_us;          // Maximum pulse width (microseconds)
    uint16_t pulse_center_us;       // Center/neutral pulse width (microseconds)
    uint16_t current_pulse_us;      // Current pulse width (microseconds)
    bool is_initialized;            // Initialization status
} servo_config_t;

typedef struct {
    uint16_t min_us;                // Minimum throttle pulse (microseconds)
    uint16_t max_us;                // Maximum throttle pulse (microseconds)
    uint16_t center_us;             // Center/neutral throttle pulse (microseconds)
} throttle_trim_t;

// ============================================================================
// SERVO CONTROL FUNCTIONS
// ============================================================================

/**
 * @brief Initialize the servo control system
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_control_init(void);

/**
 * @brief Configure a specific servo with custom min/max/center values
 * @param servo_index Index of servo (0-4)
 * @param min_us Minimum pulse width in microseconds
 * @param max_us Maximum pulse width in microseconds
 * @param center_us Center pulse width in microseconds (optional, 0 for default)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_configure(uint8_t servo_index, uint16_t min_us, uint16_t max_us, uint16_t center_us);

/**
 * @brief Set servo position using raw pulse width
 * @param servo_index Index of servo (0-4)
 * @param pulse_us Pulse width in microseconds
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_set_pulse(uint8_t servo_index, uint16_t pulse_us);

/**
 * @brief Set servo position using percentage (-100 to +100)
 * @param servo_index Index of servo (0-4)
 * @param percent Position as percentage (-100 = min, 0 = center, +100 = max)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_set_percent(uint8_t servo_index, int8_t percent);

/**
 * @brief Map input value to servo position
 * @param servo_index Index of servo (0-4)
 * @param input_value Input value to map
 * @param input_min Minimum input value
 * @param input_max Maximum input value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_map_input(uint8_t servo_index, int16_t input_value, int16_t input_min, int16_t input_max);

/**
 * @brief Set servo to center/neutral position
 * @param servo_index Index of servo (0-4)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_center(uint8_t servo_index);

/**
 * @brief Set all servos to center/neutral position
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_center_all(void);

// ============================================================================
// THROTTLE CONTROL FUNCTIONS
// ============================================================================

/**
 * @brief Configure throttle trim values for a specific drive mode
 * @param drive_mode Drive mode (PARK, SPORT, DRIVE, ECO)
 * @param trim Throttle trim configuration
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t throttle_configure_trim(drive_mode_t drive_mode, const throttle_trim_t *trim);

/**
 * @brief Set throttle using controller input with drive mode trim applied
 * @param throttle_input Raw throttle input (e.g., from controller trigger)
 * @param input_min Minimum input value
 * @param input_max Maximum input value
 * @param drive_mode Current drive mode
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t throttle_set_with_trim(int16_t throttle_input, int16_t input_min, int16_t input_max, drive_mode_t drive_mode);

/**
 * @brief Set throttle for calibration mode (ignores trim, uses full range)
 * @param throttle_input Raw throttle input
 * @param input_min Minimum input value
 * @param input_max Maximum input value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t throttle_set_calibration(int16_t throttle_input, int16_t input_min, int16_t input_max);

/**
 * @brief Get current throttle pulse width
 * @return Current throttle pulse width in microseconds
 */
uint16_t throttle_get_pulse(void);

// ============================================================================
// CONVENIENCE FUNCTIONS FOR COMMON CONTROLS
// ============================================================================

/**
 * @brief Set steering using joystick input
 * @param stick_x Joystick X value
 * @param stick_min Minimum stick value
 * @param stick_max Maximum stick value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t steering_set(int16_t stick_x, int16_t stick_min, int16_t stick_max);

/**
 * @brief Set wing angle using joystick input
 * @param stick_y Joystick Y value
 * @param stick_min Minimum stick value
 * @param stick_max Maximum stick value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t wing_set(int16_t stick_y, int16_t stick_min, int16_t stick_max);

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

/**
 * @brief Get servo configuration
 * @param servo_index Index of servo (0-4)
 * @return Pointer to servo configuration, NULL if invalid index
 */
const servo_config_t* servo_get_config(uint8_t servo_index);

/**
 * @brief Print servo status for debugging
 */
void servo_print_status(void);

/**
 * @brief Emergency stop - set all servos to safe positions
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t servo_emergency_stop(void);

#ifdef __cplusplus
}
#endif
