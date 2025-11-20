#include "servo_control.h"
#include "esp_log.h"
#include <string.h>

static const char* TAG = "servo_control";

// ============================================================================
// STATIC VARIABLES
// ============================================================================

static servo_config_t servos[SERVO_COUNT];
static throttle_trim_t throttle_trims[4]; // For PARK, SPORT, DRIVE, ECO
static bool is_initialized = false;
static ledc_timer_t servo_timer = LEDC_TIMER_0;

// Pin mapping for servos
static const uint8_t servo_pins[SERVO_COUNT] = {
    SERVO_PIN_0, SERVO_PIN_1, SERVO_PIN_2, SERVO_PIN_3, SERVO_PIN_4
};

// ============================================================================
// PRIVATE FUNCTIONS
// ============================================================================

/**
 * @brief Convert microseconds to LEDC duty value
 * @param pulse_us Pulse width in microseconds
 * @return LEDC duty value
 */
static uint32_t pulse_us_to_duty(uint16_t pulse_us) {
    // For 50Hz PWM with 14-bit resolution:
    // Period = 20ms = 20000us
    // Max duty = 2^14 - 1 = 16383
    // duty = (pulse_us / 20000) * 16383
    return (uint32_t)((pulse_us * 16383UL) / 20000UL);
}

/**
 * @brief Validate servo index
 * @param servo_index Index to validate
 * @return true if valid, false otherwise
 */
static bool is_valid_servo_index(uint8_t servo_index) {
    return servo_index < SERVO_COUNT;
}

/**
 * @brief Validate drive mode for trim operations
 * @param drive_mode Drive mode to validate
 * @return true if valid for trim operations, false otherwise
 */
static bool is_valid_trim_mode(drive_mode_t drive_mode) {
    return (drive_mode >= DRIVE_MODE_PARK && drive_mode <= DRIVE_MODE_ECO);
}

/**
 * @brief Constrain pulse width to servo limits
 * @param servo_index Servo index
 * @param pulse_us Input pulse width
 * @return Constrained pulse width
 */
static uint16_t constrain_pulse(uint8_t servo_index, uint16_t pulse_us) {
    if (!is_valid_servo_index(servo_index)) {
        return SERVO_PULSE_NEUTRAL;
    }
    
    servo_config_t *servo = &servos[servo_index];
    
    if (pulse_us < servo->pulse_min_us) {
        return servo->pulse_min_us;
    }
    if (pulse_us > servo->pulse_max_us) {
        return servo->pulse_max_us;
    }
    return pulse_us;
}

/**
 * @brief Map input range to output range
 * @param input Input value
 * @param input_min Input minimum
 * @param input_max Input maximum
 * @param output_min Output minimum
 * @param output_max Output maximum
 * @return Mapped output value
 */
static int32_t map_range(int32_t input, int32_t input_min, int32_t input_max, 
                        int32_t output_min, int32_t output_max) {
    if (input_max == input_min) {
        return output_min; // Avoid division by zero
    }
    
    return output_min + ((input - input_min) * (output_max - output_min)) / (input_max - input_min);
}

// ============================================================================
// PUBLIC FUNCTIONS
// ============================================================================

esp_err_t servo_control_init(void) {
    if (is_initialized) {
        ESP_LOGW(TAG, "Servo control already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing servo control system");
    
    // Initialize LEDC timer
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = servo_timer,
        .duty_resolution = SERVO_PWM_RESOLUTION,
        .freq_hz = SERVO_PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };
    
    esp_err_t ret = ledc_timer_config(&timer_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Initialize servo configurations with defaults
    for (int i = 0; i < SERVO_COUNT; i++) {
        servos[i].pin = servo_pins[i];
        servos[i].channel = (ledc_channel_t)i;
        servos[i].pulse_min_us = SERVO_PULSE_MIN;
        servos[i].pulse_max_us = SERVO_PULSE_MAX;
        servos[i].pulse_center_us = SERVO_PULSE_NEUTRAL;
        servos[i].current_pulse_us = SERVO_PULSE_NEUTRAL;
        servos[i].is_initialized = false;
        
        // Configure LEDC channel
        ledc_channel_config_t channel_config = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = servos[i].channel,
            .timer_sel = servo_timer,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = servos[i].pin,
            .duty = pulse_us_to_duty(SERVO_PULSE_NEUTRAL),
            .hpoint = 0
        };
        
        ret = ledc_channel_config(&channel_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to configure LEDC channel %d: %s", i, esp_err_to_name(ret));
            return ret;
        }
        
        servos[i].is_initialized = true;
        ESP_LOGI(TAG, "Servo %d initialized on GPIO %d", i, servos[i].pin);
    }
    
    // Initialize default throttle trims
    for (int i = 0; i < 4; i++) {
        throttle_trims[i].min_us = SERVO_PULSE_MIN;
        throttle_trims[i].max_us = SERVO_PULSE_MAX;
        throttle_trims[i].center_us = SERVO_PULSE_NEUTRAL;
    }
    
    // Set more conservative defaults for different drive modes
    throttle_trims[DRIVE_MODE_PARK].min_us = SERVO_PULSE_MIN;    // Park: SAFETY - throttle OFF
    throttle_trims[DRIVE_MODE_PARK].max_us = SERVO_PULSE_MIN;    // Park: SAFETY - throttle OFF
    throttle_trims[DRIVE_MODE_PARK].center_us = SERVO_PULSE_MIN; // Park: SAFETY - throttle OFF
    
    throttle_trims[DRIVE_MODE_ECO].min_us = 1400;     // Eco: limited reverse
    throttle_trims[DRIVE_MODE_ECO].max_us = 1700;     // Eco: limited forward
    
    throttle_trims[DRIVE_MODE_DRIVE].min_us = 1200;   // Drive: moderate range
    throttle_trims[DRIVE_MODE_DRIVE].max_us = 1800;   // Drive: moderate range
    
    throttle_trims[DRIVE_MODE_SPORT].min_us = 1000;   // Sport: full range
    throttle_trims[DRIVE_MODE_SPORT].max_us = 2000;   // Sport: full range
    
    is_initialized = true;
    ESP_LOGI(TAG, "Servo control system initialized successfully");
    
    return ESP_OK;
}

esp_err_t servo_configure(uint8_t servo_index, uint16_t min_us, uint16_t max_us, uint16_t center_us) {
    if (!is_initialized) {
        ESP_LOGE(TAG, "Servo control not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!is_valid_servo_index(servo_index)) {
        ESP_LOGE(TAG, "Invalid servo index: %d", servo_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (min_us >= max_us) {
        ESP_LOGE(TAG, "Invalid pulse range: min=%d, max=%d", min_us, max_us);
        return ESP_ERR_INVALID_ARG;
    }
    
    servo_config_t *servo = &servos[servo_index];
    servo->pulse_min_us = min_us;
    servo->pulse_max_us = max_us;
    servo->pulse_center_us = (center_us == 0) ? ((min_us + max_us) / 2) : center_us;
    
    // Constrain current pulse to new limits
    servo->current_pulse_us = constrain_pulse(servo_index, servo->current_pulse_us);
    
    ESP_LOGI(TAG, "Servo %d configured: min=%d, max=%d, center=%d", 
             servo_index, min_us, max_us, servo->pulse_center_us);
    
    return ESP_OK;
}

esp_err_t servo_set_pulse(uint8_t servo_index, uint16_t pulse_us) {
    if (!is_initialized) {
        ESP_LOGE(TAG, "Servo control not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!is_valid_servo_index(servo_index)) {
        ESP_LOGE(TAG, "Invalid servo index: %d", servo_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    servo_config_t *servo = &servos[servo_index];
    if (!servo->is_initialized) {
        ESP_LOGE(TAG, "Servo %d not initialized", servo_index);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Constrain pulse to servo limits
    uint16_t constrained_pulse = constrain_pulse(servo_index, pulse_us);
    servo->current_pulse_us = constrained_pulse;
    
    // Convert to duty cycle and set
    uint32_t duty = pulse_us_to_duty(constrained_pulse);
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, servo->channel, duty);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set duty for servo %d: %s", servo_index, esp_err_to_name(ret));
        return ret;
    }
    
    ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, servo->channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update duty for servo %d: %s", servo_index, esp_err_to_name(ret));
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t servo_set_percent(uint8_t servo_index, int8_t percent) {
    if (!is_valid_servo_index(servo_index)) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Constrain percent to valid range
    if (percent < -100) percent = -100;
    if (percent > 100) percent = 100;
    
    servo_config_t *servo = &servos[servo_index];
    uint16_t pulse_us;
    
    if (percent == 0) {
        pulse_us = servo->pulse_center_us;
    } else if (percent > 0) {
        // Positive: center to max
        pulse_us = map_range(percent, 0, 100, servo->pulse_center_us, servo->pulse_max_us);
    } else {
        // Negative: min to center
        pulse_us = map_range(percent, -100, 0, servo->pulse_min_us, servo->pulse_center_us);
    }
    
    return servo_set_pulse(servo_index, pulse_us);
}

esp_err_t servo_map_input(uint8_t servo_index, int16_t input_value, int16_t input_min, int16_t input_max) {
    if (!is_valid_servo_index(servo_index)) {
        return ESP_ERR_INVALID_ARG;
    }
    
    servo_config_t *servo = &servos[servo_index];
    uint16_t pulse_us = map_range(input_value, input_min, input_max, 
                                 servo->pulse_min_us, servo->pulse_max_us);
    
    return servo_set_pulse(servo_index, pulse_us);
}

esp_err_t servo_center(uint8_t servo_index) {
    if (!is_valid_servo_index(servo_index)) {
        return ESP_ERR_INVALID_ARG;
    }
    
    servo_config_t *servo = &servos[servo_index];
    return servo_set_pulse(servo_index, servo->pulse_center_us);
}

esp_err_t servo_center_all(void) {
    esp_err_t ret = ESP_OK;
    
    for (int i = 0; i < SERVO_COUNT; i++) {
        esp_err_t servo_ret = servo_center(i);
        if (servo_ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to center servo %d", i);
            ret = servo_ret; // Return last error
        }
    }
    
    return ret;
}

// ============================================================================
// THROTTLE CONTROL FUNCTIONS
// ============================================================================

esp_err_t throttle_configure_trim(drive_mode_t drive_mode, const throttle_trim_t *trim) {
    if (!is_valid_trim_mode(drive_mode)) {
        ESP_LOGE(TAG, "Invalid drive mode for trim: %d", drive_mode);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (trim == NULL) {
        ESP_LOGE(TAG, "Trim configuration is NULL");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (trim->min_us >= trim->max_us) {
        ESP_LOGE(TAG, "Invalid throttle trim range: min=%d, max=%d", trim->min_us, trim->max_us);
        return ESP_ERR_INVALID_ARG;
    }
    
    throttle_trims[drive_mode] = *trim;
    
    ESP_LOGI(TAG, "Throttle trim configured for mode %d: min=%d, center=%d, max=%d",
             drive_mode, trim->min_us, trim->center_us, trim->max_us);
    
    return ESP_OK;
}

esp_err_t throttle_set_with_trim(int16_t throttle_input, int16_t input_min, int16_t input_max, drive_mode_t drive_mode) {
    if (!is_valid_trim_mode(drive_mode)) {
        ESP_LOGE(TAG, "Invalid drive mode for trim: %d", drive_mode);
        return ESP_ERR_INVALID_ARG;
    }
    
    const throttle_trim_t *trim = &throttle_trims[drive_mode];
    uint16_t pulse_us = map_range(throttle_input, input_min, input_max, trim->min_us, trim->max_us);
    
    return servo_set_pulse(SERVO_INDEX_THROTTLE, pulse_us);
}

esp_err_t throttle_set_calibration(int16_t throttle_input, int16_t input_min, int16_t input_max) {
    // In calibration mode, use full servo range (ignore trim)
    servo_config_t *throttle_servo = &servos[SERVO_INDEX_THROTTLE];
    uint16_t pulse_us = map_range(throttle_input, input_min, input_max, 
                                 throttle_servo->pulse_min_us, throttle_servo->pulse_max_us);
    
    return servo_set_pulse(SERVO_INDEX_THROTTLE, pulse_us);
}

uint16_t throttle_get_pulse(void) {
    if (is_valid_servo_index(SERVO_INDEX_THROTTLE)) {
        return servos[SERVO_INDEX_THROTTLE].current_pulse_us;
    }
    return 0;
}

// ============================================================================
// CONVENIENCE FUNCTIONS
// ============================================================================

esp_err_t steering_set(int16_t stick_x, int16_t stick_min, int16_t stick_max) {
    return servo_map_input(SERVO_INDEX_STEERING, stick_x, stick_min, stick_max);
}

esp_err_t wing_set(int16_t stick_y, int16_t stick_min, int16_t stick_max) {
    return servo_map_input(SERVO_INDEX_WING, stick_y, stick_min, stick_max);
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

const servo_config_t* servo_get_config(uint8_t servo_index) {
    if (!is_valid_servo_index(servo_index)) {
        return NULL;
    }
    return &servos[servo_index];
}

void servo_print_status(void) {
    ESP_LOGI(TAG, "=== Servo Control Status ===");
    ESP_LOGI(TAG, "Initialized: %s", is_initialized ? "YES" : "NO");
    
    if (!is_initialized) {
        return;
    }
    
    for (int i = 0; i < SERVO_COUNT; i++) {
        const servo_config_t *servo = &servos[i];
        ESP_LOGI(TAG, "Servo %d: GPIO%d, Range[%d-%d], Center=%d, Current=%d", 
                 i, servo->pin, servo->pulse_min_us, servo->pulse_max_us, 
                 servo->pulse_center_us, servo->current_pulse_us);
    }
    
    ESP_LOGI(TAG, "=== Throttle Trims ===");
    const char* mode_names[] = {"PARK", "SPORT", "DRIVE", "ECO"};
    for (int i = 0; i < 4; i++) {
        const throttle_trim_t *trim = &throttle_trims[i];
        ESP_LOGI(TAG, "%s: min=%d, center=%d, max=%d", 
                 mode_names[i], trim->min_us, trim->center_us, trim->max_us);
    }
}

esp_err_t servo_emergency_stop(void) {
    ESP_LOGW(TAG, "EMERGENCY STOP - Setting all servos to safe positions");
    
    esp_err_t ret = ESP_OK;
    
    // SAFETY: Set throttle to MINIMUM (OFF) not neutral
    esp_err_t throttle_ret = servo_set_pulse(SERVO_INDEX_THROTTLE, SERVO_PULSE_MIN);
    if (throttle_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to disable throttle");
        ret = throttle_ret;
    } else {
        ESP_LOGW(TAG, "THROTTLE DISABLED FOR SAFETY");
    }
    
    // Center all other servos
    for (int i = 1; i < SERVO_COUNT; i++) {
        esp_err_t servo_ret = servo_center(i);
        if (servo_ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to center servo %d", i);
            ret = servo_ret;
        }
    }
    
    return ret;
}
