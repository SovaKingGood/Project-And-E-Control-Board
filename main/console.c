#include "console.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "accelerometer.h"
#include "espnow_comm.h"
#include "fft_processor.h"
#include "audio_player.h"

// Forward declarations
void espnow_send_data(void);

static const char *TAG = "CONSOLE";

// Debug state variables (moved from debug_state.c)
static bool fft_debug_enabled = false;
static bool espnow_send_debug_enabled = false;
static bool espnow_receive_debug_enabled = false;

static void console_task(void *pvParameters) {
    char input_buffer[128];
    int idx = 0;
    while (1) {
        int c = getchar();
        if (c == EOF || c == -1) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (c == '\n' || c == '\r') {
            input_buffer[idx] = '\0';
            if (idx > 0) {
                // handle command inline
                ESP_LOGI(TAG, "📝 Processing command: '%s'", input_buffer);
                if (strcmp(input_buffer, "a") == 0 || strcmp(input_buffer, "accel") == 0) {
                    accelerometer_print_accel_only();
                } else if (strcmp(input_buffer, "g") == 0 || strcmp(input_buffer, "gyro") == 0) {
                    accelerometer_print_gyro_only();
                } else if (strcmp(input_buffer, "t") == 0 || strcmp(input_buffer, "temp") == 0) {
                    accelerometer_print_temp_only();
                } else if (strcmp(input_buffer, "all") == 0) {
                    accelerometer_print_all_data();
                } else if (strcmp(input_buffer, "off") == 0) {
                    accelerometer_set_debug_mode(false);
                    ESP_LOGI(TAG, "🔇 All sensor printing disabled");
                } else if (strcmp(input_buffer, "espnow") == 0) {
                    static bool espnow_debug_enabled = false;
                    espnow_debug_enabled = !espnow_debug_enabled;
                    set_espnow_receive_debug_enabled(espnow_debug_enabled);
                    espnow_print_stats();
                } else if (strcmp(input_buffer, "fft") == 0) {
                    bool current_state = is_fft_debug_enabled();
                    set_fft_debug_enabled(!current_state);
                } else if (strcmp(input_buffer, "send") == 0) {
                    // Simple manual send without peer check for now
                    espnow_send_data();
                    ESP_LOGI(TAG, "📤 Manual ESP-NOW send triggered");
                } else if (strncmp(input_buffer, "play ", 5) == 0) {
                    audio_player_play_music(input_buffer + 5);
                } else if (strcmp(input_buffer, "play") == 0) {
                    audio_player_control(AUDIO_PLAYER_PLAY);
                } else {
                    ESP_LOGW(TAG, "❌ Unknown command: '%s'", input_buffer);
                }
            }
            idx = 0;
        } else if (idx < (int)sizeof(input_buffer) - 1) {
            input_buffer[idx++] = (char)c;
        }
    }
}

void console_start(void) {
    xTaskCreate(console_task, "console", 3072, NULL, 3, NULL);
}

// Debug state functions (moved from debug_state.c)
bool is_fft_debug_enabled(void) {
    return fft_debug_enabled;
}

bool is_espnow_send_debug_enabled(void) {
    return espnow_send_debug_enabled;
}

void set_fft_debug_enabled(bool enabled) {
    fft_debug_enabled = enabled;
}

void set_espnow_send_debug_enabled(bool enabled) {
    espnow_send_debug_enabled = enabled;
}

bool is_espnow_receive_debug_enabled(void) {
    return espnow_receive_debug_enabled;
}

void set_espnow_receive_debug_enabled(bool enabled) {
    espnow_receive_debug_enabled = enabled;
}


