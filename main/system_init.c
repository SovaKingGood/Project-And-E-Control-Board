#include "system_init.h"
#include "esp_log.h"
#include "espnow_comm.h"
#include "control.h"
#include "fft_processor.h"
#include "accelerometer.h"
#include "audio_player.h"
#include "console.h"
#include "system_config.h"

static const char *TAG = "SYSTEM_INIT";

esp_err_t system_init(void) {
    esp_err_t ret;

    ESP_LOGI(TAG, "=== Initializing ESP-NOW Communication ===");
    ret = espnow_comm_init();
    if (ret != ESP_OK) return ret;

    // Start ESP-NOW sender task (with semaphore protection)
    espnow_task_start();



    ESP_LOGI(TAG, "=== Initializing Servo Control (control module) ===");
    ret = control_init();
    if (ret != ESP_OK) return ret;
    control_start_task();

    ESP_LOGI(TAG, "=== Initializing FFT Processor ===");
    ret = fft_processor_init();
    if (ret != ESP_OK) return ret;
    fft_start_task();

    ESP_LOGI(TAG, "=== Initializing Accelerometer ===");
    ret = accelerometer_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Accelerometer initialization failed: %s", esp_err_to_name(ret));
        // Continue without accelerometer - system can still function
    } else {
        accelerometer_start_task();
    }

    ESP_LOGI(TAG, "=== Initializing SD Card ===");
    audio_player_init_sd_card(AUDIO_SD_CS_PIN);

    ESP_LOGI(TAG, "=== Initializing Audio Player ===");
    audio_player_config_t audio_config = {
        .bclk_pin = AUDIO_I2S_BCLK_PIN,
        .lrclk_pin = AUDIO_I2S_LRCLK_PIN,
        .din_pin = AUDIO_I2S_DIN_PIN,
        .sd_cs_pin = AUDIO_SD_CS_PIN,
        .bt_name = "And-E_Audio"
    };
    audio_player_init(&audio_config);



    // Start console
    console_start();

    // Return accelerometer initialization status for status display
    return ret;
}


