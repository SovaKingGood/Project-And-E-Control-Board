#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_mac.h"
#include "esp_psram.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "accelerometer.h"
#include "espnow_comm.h"
#include "fft_processor.h"
#include "system_monitor.h"
#include "system_config.h"
#include "console.h"
#include "audio_player.h"
#include "control.h"
#include "espnow_comm.h"

#include "system_init.h"

static const char *TAG = "ANDE_TRANSMITTER";

// Global variables for system status tracking
static esp_err_t accel_ret = ESP_FAIL;

// Debug state is now managed in debug_state.c

// Console/commands moved to separate modules (console.c / commands.c)









void app_main(void) {
    ESP_LOGI(TAG, "🚀 And-E RECEIVER SYSTEM STARTING! 🚀");
    ESP_LOGI(TAG, "ESP32-S3 WROOM with 8MB PSRAM and Flash");
    
    // Print device MAC addresses (minimal)
    ESP_LOGI(TAG, "🚀 And-E RECEIVER starting...");
    
    // Quick PSRAM check (no verbose output)
    if (esp_psram_is_initialized()) {
        ESP_LOGI(TAG, "✅ PSRAM: Available");
    } else {
        ESP_LOGW(TAG, "⚠️  PSRAM: Not Available");
    }

    // Initialize entire system
    ESP_LOGI(TAG, "=== Initializing System ===");
    accel_ret = system_init();
    if (accel_ret != ESP_OK) {
        ESP_LOGW(TAG, "Some system initialization failed (accelerometer): %s", esp_err_to_name(accel_ret));
        ESP_LOGI(TAG, "System will continue with reduced functionality");
    }

    // Main loop - monitor system
    while (1) {
        

        
        // Get FFT results (for future telemetry integration)
        int current_rpm = fft_get_rpm();
        
        // Serial input is now handled in a separate task
        
        // Periodically show status menu
        static int status_counter = 0;
        if (++status_counter >= (SYSTEM_MONITOR_INTERVAL_MS / TASK_DELAY_MAIN_LOOP)) {
            status_counter = 0;
            
            printf("\n");
            printf("╔══════════════════════════════════════════════════════════╗\n");
            printf("║                    AND-E RECEIVER STATUS                 ║\n");
            printf("╠══════════════════════════════════════════════════════════╣\n");
            printf("║  📡 ESP-NOW: Active    |  🧠 FFT: Running (Core 1)      ║\n");
            printf("║  🎮 Servos: Ready      |  📊 Accelerometer: %s          ║\n", 
                   (accel_ret == ESP_OK) ? "Active" : "Disabled");
            printf("║  🚀 PSRAM: %s |  ⏱️  Uptime: %02lld:%02lld:%02lld       ║\n",
                   esp_psram_is_initialized() ? "Available" : "Not Available",
                   (esp_timer_get_time() / 1000000) / 3600,
                   ((esp_timer_get_time() / 1000000) % 3600) / 60,
                   (esp_timer_get_time() / 1000000) % 60);
            printf("╠══════════════════════════════════════════════════════════╣\n");
            printf("║  🎛️  Controls: T:%d S:%d W:%d | 📊 RPM:%d Temp:--°C   ║\n",
                   pwm_throttle, pwm_steering, pwm_wing, current_rpm);
            printf("╠══════════════════════════════════════════════════════════╣\n");
            printf("║  🐛 DEBUG: FFT:%s ESP-NOW:%s                            ║\n",
                   is_fft_debug_enabled() ? "ON " : "OFF",
                   is_espnow_send_debug_enabled() ? "ON " : "OFF");
            printf("║  📋 COMMANDS: a=accel g=gyro t=temp all=all off=off      ║\n");
            printf("║  📋          q=quit fft=fft espnow_debug=espnow help=help║\n");
            printf("╚══════════════════════════════════════════════════════════╝\n");
            printf("\n");
        }
        
        vTaskDelay(MS_TO_TICKS(TASK_DELAY_MAIN_LOOP)); // Configurable main loop
    }
}
