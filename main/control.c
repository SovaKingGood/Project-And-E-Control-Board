#include "control.h"
#include "esp_log.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "system_config.h"
#include "servo_control.h"

static const char *TAG = "CONTROL";

// Servo pins (map to requested IOs but avoid SPI pins)
static const int servo_pins[5] = {11, 12, 13, 14, 15};

// Calibration ranges
static int16_t servo_min_us[5];
static int16_t servo_max_us[5];

static SemaphoreHandle_t servo_lock = NULL;

esp_err_t control_init(void) {
    ESP_LOGI(TAG, "Initializing control module...");
    servo_lock = xSemaphoreCreateMutex();
    if (!servo_lock) return ESP_ERR_NO_MEM;

    // Initialize defaults
    for (int i = 0; i < 5; ++i) {
        servo_min_us[i] = SERVO_PULSE_MIN;
        servo_max_us[i] = SERVO_PULSE_MAX;
    }

    // Initialize new modular servo control system
    esp_err_t ret = servo_control_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize servo control system: %s", esp_err_to_name(ret));
        return ret;
    }

    // Legacy LEDC initialization for compatibility (using different timer)
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_1,
        .duty_resolution = SERVO_PWM_RESOLUTION,
        .freq_hz = SERVO_PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    ESP_LOGI(TAG, "Control module initialized with new servo control system");
    return ESP_OK;
}

void control_set_servo_pulse(int index, int microseconds) {
    if (index < 0 || index >= 5) return;
    
    // Use new servo control system (thread-safe internally)
    servo_set_pulse(index, microseconds);
    
    // Update legacy tracking for compatibility
    if (xSemaphoreTake(servo_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (microseconds < servo_min_us[index]) servo_min_us[index] = microseconds;
        if (microseconds > servo_max_us[index]) servo_max_us[index] = microseconds;
        xSemaphoreGive(servo_lock);
    }
}

void control_set_servo_range(int index, int16_t min_us, int16_t max_us) {
    if (index < 0 || index >= 5) return;
    
    // Use new servo control system
    servo_configure(index, min_us, max_us, 0);
    
    // Update legacy tracking for compatibility
    if (xSemaphoreTake(servo_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        servo_min_us[index] = min_us;
        servo_max_us[index] = max_us;
        xSemaphoreGive(servo_lock);
    }
}

static void control_task(void *pvParameters) {
    // High priority task to manage servos
    while (1) {
        // Idle; servo updates happen via control_set_servo_pulse
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void control_start_task(void) {
    xTaskCreatePinnedToCore(
        control_task,
        "control_task",
        2048,
        NULL,
        8, // High priority
        NULL,
        0 // Run on core 0
    );
}


