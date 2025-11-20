#include "espnow_comm.h"
#include "esp_log.h"
#include "system_config.h"
#include "console.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "string.h"
#include "accelerometer.h"
#include "fft_processor.h"
#include "control.h"

static const char *TAG = "ESPNOW_COMM";

// Display MAC address (adjust as needed)
static uint8_t display_mac[6] = {0x5C, 0x01, 0x3B, 0x89, 0x81, 0xA4};  // Target device MAC

// ESP-NOW Statistics
static uint32_t espnow_sent_count = 0;
static uint32_t espnow_success_count = 0;
static uint32_t espnow_failed_count = 0;
static uint32_t espnow_received_count = 0;
static uint32_t espnow_last_send_time = 0;
static uint32_t espnow_last_receive_time = 0;


// Legacy PWM values for compatibility (now handled by servo_control module)
int pwm_throttle = 1500;
int pwm_steering = 1500;
int pwm_wing = 1500;



// Simple XOR checksum function
static uint8_t checksum8(const void* p, size_t n) {
    const uint8_t* b = (const uint8_t*)p;
    uint8_t c = 0;
    for (size_t i = 0; i < n; ++i) c ^= b[i];
    return c;
}

// Servo PWM configuration (now using centralized config)
// All servo and ESP-NOW configs moved to system_config.h

static int map_value(int x, int in_min, int in_max, int out_min, int out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

static uint16_t microseconds_to_duty(int microseconds) {
    // Convert microseconds to duty cycle for 14-bit resolution at 50Hz
    // Using centralized servo configuration
    return map_value(microseconds, SERVO_PULSE_MIN, SERVO_PULSE_MAX, 
                    (SERVO_PULSE_MIN * SERVO_PWM_FREQUENCY * 16384) / 1000000,
                    (SERVO_PULSE_MAX * SERVO_PWM_FREQUENCY * 16384) / 1000000);
}

esp_err_t servo_init(void) {
    ESP_LOGI(TAG, "Initializing servo control...");
    
    // Configure LEDC timer
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = SERVO_PWM_RESOLUTION,
        .freq_hz = SERVO_PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Configure ESC channel
    ledc_channel_config_t esc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = SERVO_ESC_PIN,
        .duty = microseconds_to_duty(SERVO_PULSE_MIN),  // Start at minimum
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&esc_channel));

    // Configure steering channel
    ledc_channel_config_t steer_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = SERVO_STEERING_PIN,
        .duty = microseconds_to_duty(SERVO_PULSE_NEUTRAL),  // Start at neutral
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&steer_channel));

    // Configure wing channel
    ledc_channel_config_t wing_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_2,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = SERVO_WING_PIN,
        .duty = microseconds_to_duty(SERVO_PULSE_NEUTRAL),  // Start at neutral
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&wing_channel));

    ESP_LOGI(TAG, "Servo control initialized - ESC: %d, Steering: %d, Wing: %d", 
             SERVO_ESC_PIN, SERVO_STEERING_PIN, SERVO_WING_PIN);
    
    // ESC arming sequence
    ESP_LOGI(TAG, "Arming ESC...");
    vTaskDelay(pdMS_TO_TICKS(2000));
    
    return ESP_OK;
}

void espnow_print_stats(void) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    uint32_t time_since_send = (espnow_last_send_time > 0) ? current_time - espnow_last_send_time : 0;
    uint32_t time_since_receive = (espnow_last_receive_time > 0) ? current_time - espnow_last_receive_time : 0;
    
    float success_rate = (espnow_sent_count > 0) ? (float)espnow_success_count / espnow_sent_count * 100.0f : 0.0f;
    
    ESP_LOGI(TAG, "📊 ESP-NOW Statistics:");
    ESP_LOGI(TAG, "   📤 Sent: %lu (Success: %lu, Failed: %lu)", 
             espnow_sent_count, espnow_success_count, espnow_failed_count);
    ESP_LOGI(TAG, "   📥 Received: %lu", espnow_received_count);
    ESP_LOGI(TAG, "   📈 Success Rate: %.1f%%", success_rate);
    ESP_LOGI(TAG, "   ⏱️  Last Send: %lu ms ago", time_since_send);
    ESP_LOGI(TAG, "   ⏱️  Last Receive: %lu ms ago", time_since_receive);
    ESP_LOGI(TAG, "   🎯 Target: " MACSTR, MAC2STR(display_mac));
}

void espnow_get_stats(uint32_t* sent, uint32_t* success, uint32_t* failed, uint32_t* received) {
    if (sent) *sent = espnow_sent_count;
    if (success) *success = espnow_success_count;
    if (failed) *failed = espnow_failed_count;
    if (received) *received = espnow_received_count;
}

void servo_set_throttle(int value) {
    uint16_t duty = microseconds_to_duty(value);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    pwm_throttle = value;
}

void servo_set_steering(int value) {
    uint16_t duty = microseconds_to_duty(value);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    pwm_steering = value;
}

void servo_set_wing(int value) {
    uint16_t duty = microseconds_to_duty(value);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
    pwm_wing = value;
}

void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    // ESP-NOW receive callback - called from WiFi driver ISR (highest priority)

    if (len == sizeof(espnow_controller_data_t)) {
        espnow_controller_data_t ctrl_data;
        memcpy(&ctrl_data, data, sizeof(ctrl_data));

        // Verify checksum
        uint8_t cs = ctrl_data.checksum;
        ((espnow_controller_data_t*)&ctrl_data)->checksum = 0;
        if (checksum8(&ctrl_data, sizeof(ctrl_data)) != cs) {
            ESP_LOGW(TAG, "❌ ESP-NOW Controller packet checksum failed");
            return;
        }

        // Track received packets
        espnow_received_count++;
        espnow_last_receive_time = esp_timer_get_time() / 1000;

        // Process received controller data using new modular system
        process_controller_data(&ctrl_data);

        // Log received data (controlled by debug state)
        if (is_espnow_receive_debug_enabled()) {
            ESP_LOGI(TAG, "📡 ESP-NOW Received - Throttle: %d, Steering: %d, Wing: %d",
                     pwm_throttle, pwm_steering, pwm_wing);
            ESP_LOGI(TAG, "   📊 Raw: T=%d, B=%d, H=%d, V=%d, DriveMode=%d",
                     ctrl_data.left_trigger, ctrl_data.right_trigger,
                     ctrl_data.left_stick_x, ctrl_data.left_stick_y,
                     ctrl_data.drive_mode);
        }
    } else {
        ESP_LOGW(TAG, "❌ ESP-NOW Received invalid packet length: %d (expected: %zu)",
                 len, sizeof(espnow_controller_data_t));
    }
}

void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    if (is_espnow_send_debug_enabled()) {
        ESP_LOGI(TAG, "Message sent to " MACSTR " - %s", 
                 MAC2STR(mac_addr), 
                 status == ESP_NOW_SEND_SUCCESS ? "Success" : "Failed");
    }
}

void espnow_send_data(void) {
    // Create telemetry packet in new format
    espnow_telemetry_t telemetry = {0};
    telemetry.rpm = fft_get_rpm();
    
    // Get latest cached accel/gyro samples (accelerometer task updates cache)
    accel_data_t accel;
    if (accelerometer_get_latest(&accel) == ESP_OK) {
        telemetry.accel_x = accel.x;
        telemetry.accel_y = accel.y;
        telemetry.accel_z = accel.z;
    } else {
        telemetry.accel_x = 0.0f;
        telemetry.accel_y = 0.0f;
        telemetry.accel_z = 0.0f;
    }

    gyro_data_t gyro;
    if (gyroscope_get_latest(&gyro) == ESP_OK) {
        telemetry.gyro_x = gyro.x;
        telemetry.gyro_y = gyro.y;
        telemetry.gyro_z = gyro.z;
    } else {
        telemetry.gyro_x = 0.0f;
        telemetry.gyro_y = 0.0f;
        telemetry.gyro_z = 0.0f;
    }
    
    telemetry.batt_mv = (uint16_t)fft_get_battery_mv();
    telemetry.timestamp_ms = esp_timer_get_time() / 1000;
    telemetry.reserved = 0;
    
    // Calculate checksum
    telemetry.checksum = 0;
    telemetry.checksum = checksum8(&telemetry, sizeof(telemetry));
    
    espnow_sent_count++;
    espnow_last_send_time = esp_timer_get_time() / 1000;
    
    esp_err_t result = esp_now_send(display_mac, (uint8_t*)&telemetry, sizeof(telemetry));
    if (result != ESP_OK) {
        espnow_failed_count++;
        ESP_LOGE(TAG, "❌ ESP-NOW Send Failed: %s", esp_err_to_name(result));
        
        // Get our own MAC address
        uint8_t our_mac[6];
        esp_read_mac(our_mac, ESP_MAC_WIFI_STA);
        
        ESP_LOGE(TAG, "   📤 FROM: %02x:%02x:%02x:%02x:%02x:%02x", 
                 our_mac[0], our_mac[1], our_mac[2], 
                 our_mac[3], our_mac[4], our_mac[5]);
        ESP_LOGE(TAG, "   📥 TO: %02x:%02x:%02x:%02x:%02x:%02x", 
                 display_mac[0], display_mac[1], display_mac[2], 
                 display_mac[3], display_mac[4], display_mac[5]);
    } else {
        espnow_success_count++;
        if (is_espnow_send_debug_enabled()) {
            ESP_LOGI(TAG, "✅ ESP-NOW Sent Successfully!");
            
            // Get our own MAC address
            uint8_t our_mac[6];
            esp_read_mac(our_mac, ESP_MAC_WIFI_STA);
            
            ESP_LOGI(TAG, "   📤 FROM: %02x:%02x:%02x:%02x:%02x:%02x", 
                     our_mac[0], our_mac[1], our_mac[2], 
                     our_mac[3], our_mac[4], our_mac[5]);
            ESP_LOGI(TAG, "   📥 TO: %02x:%02x:%02x:%02x:%02x:%02x", 
                     display_mac[0], display_mac[1], display_mac[2], 
                     display_mac[3], display_mac[4], display_mac[5]);
        }
    }
}

esp_err_t espnow_comm_init(void) {
    ESP_LOGI(TAG, "Initializing ESP-NOW communication...");
    
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Initialize WiFi
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    // Set WiFi channel
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    
    // Print MAC address
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    ESP_LOGI(TAG, "ESP32 MAC Address: " MACSTR, MAC2STR(mac));

    // Initialize ESP-NOW
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    
    // Add display peer
    esp_now_peer_info_t peer_info = {};
    memcpy(peer_info.peer_addr, display_mac, 6);
    peer_info.channel = ESPNOW_CHANNEL;
    peer_info.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer_info));
    
    ESP_LOGI(TAG, "ESP-NOW communication initialized successfully");
    ESP_LOGI(TAG, "Display MAC: " MACSTR, MAC2STR(display_mac));

    return ESP_OK;
}

// ESP-NOW sender task - SAFELY handles semaphores
static void espnow_sender_task(void *pvParameters) {
    ESP_LOGI(TAG, "ESP-NOW sender task starting...");

    // CRITICAL: Wait for ESP-NOW to be fully ready
    vTaskDelay(pdMS_TO_TICKS(2000)); // 2 second delay for full initialization

    ESP_LOGI(TAG, "ESP-NOW sender task ready to send");

    while (1) {
        // Double-check ESP-NOW is ready before each send
        if (esp_now_is_peer_exist(display_mac)) {
            espnow_send_data();
        } else {
            ESP_LOGD(TAG, "Peer not ready, skipping send");
        }

        // Send every 500ms (safe rate)
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void espnow_task_start(void) {
    // Use larger stack to prevent overflow
    xTaskCreatePinnedToCore(
        espnow_sender_task,
        "espnow_sender",
        4096, // Larger stack size
        NULL,
        3,    // Lower priority
        NULL,
        0     // Core 0
    );
}

void process_controller_data(const espnow_controller_data_t *data) {
    if (data == NULL) {
        ESP_LOGE(TAG, "Controller data is NULL");
        return;
    }
    
    // Update servo configurations from controller data
    for (int i = 0; i < SERVO_COUNT && i < 5; i++) {
        if (data->servo_min[i] >= 800 && data->servo_max[i] <= 2200 && 
            data->servo_min[i] < data->servo_max[i]) {
            servo_configure(i, data->servo_min[i], data->servo_max[i], 0);
        }
    }
    
    // Update throttle trim configurations
    for (int mode = 0; mode < 4; mode++) {
        if (data->throttle_trim_min[mode] >= 800 && data->throttle_trim_max[mode] <= 2200 &&
            data->throttle_trim_center[mode] >= 800 && data->throttle_trim_center[mode] <= 2200) {
            throttle_trim_t trim = {
                .min_us = data->throttle_trim_min[mode],
                .max_us = data->throttle_trim_max[mode],
                .center_us = data->throttle_trim_center[mode]
            };
            throttle_configure_trim((drive_mode_t)mode, &trim);
        }
    }
    
    // Process controls based on drive mode
    if (data->drive_mode == DRIVE_MODE_CALIBRATE) {
        // Calibration mode: use full throttle range, ignore trims
        int throttle_input = (data->right_trigger > 10) ? -data->right_trigger : data->left_trigger;
        throttle_set_calibration(throttle_input, -255, 255);
        
        ESP_LOGI(TAG, "CALIBRATE MODE: Throttle raw pulse = %d us", throttle_get_pulse());
    } else if (data->drive_mode == DRIVE_MODE_PARK) {
        // SAFETY: Park mode - throttle MUST be OFF (minimum pulse width)
        servo_set_pulse(SERVO_INDEX_THROTTLE, SERVO_PULSE_MIN);
        
        // Allow steering and wing control in park mode for setup
        steering_set(data->left_stick_x, -32768, 32767);
        wing_set(data->left_stick_y, -32768, 32767);
        
        ESP_LOGI(TAG, "PARK MODE: Throttle DISABLED for safety");
    } else {
        // Normal driving modes: apply throttle trim
        int throttle_input = (data->right_trigger > 10) ? -data->right_trigger : data->left_trigger;
        throttle_set_with_trim(throttle_input, -255, 255, (drive_mode_t)data->drive_mode);
        
        // Normal steering and wing control
        steering_set(data->left_stick_x, -32768, 32767);
        wing_set(data->left_stick_y, -32768, 32767);
    }
    
    // Update legacy PWM values for compatibility
    pwm_throttle = throttle_get_pulse();
    if (servo_get_config(SERVO_INDEX_STEERING)) {
        pwm_steering = servo_get_config(SERVO_INDEX_STEERING)->current_pulse_us;
    }
    if (servo_get_config(SERVO_INDEX_WING)) {
        pwm_wing = servo_get_config(SERVO_INDEX_WING)->current_pulse_us;
    }
    
    // Emergency stop check
    if (data->park_request) {
        ESP_LOGW(TAG, "Emergency stop requested!");
        servo_emergency_stop();
    }
}




