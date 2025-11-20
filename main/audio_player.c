#include "audio_player.h"
#include "system_config.h"
#include "esp_log.h"
#include "driver/i2s.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/sdspi_host.h"
#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_heap_caps.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <dirent.h>
#include <stdlib.h>

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

static const char *TAG = "AUDIO_PLAYER";

// Global variables
static bool audio_player_initialized = false;
static bool sd_card_initialized = false;
static bool sd_card_mounted_flag = false;
static bool i2s_initialized = false;
static float current_volume = AUDIO_VOLUME_DEFAULT;
static bool filter_enabled = false;
static int filter_type = FILTER_TYPE_LOWPASS;
static float filter_frequency = 20000.0f;
static char current_filename[AUDIO_FILENAME_MAX_LEN] = "";
static uint8_t player_state = AUDIO_PLAYER_STOP;
static TaskHandle_t play_task_handle = NULL;
static QueueHandle_t command_queue = NULL;



// PSRAM audio buffer
static uint8_t *audio_buffer = NULL;
static size_t audio_buffer_size = AUDIO_BUFFER_SIZE;

// I2S configuration using system config
static const i2s_config_t i2s_config = {
    .mode = I2S_MODE_MASTER | I2S_MODE_TX,
    .sample_rate = AUDIO_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = AUDIO_DMA_BUF_COUNT,
    .dma_buf_len = AUDIO_DMA_BUF_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = true
};

// I2S pin configuration using system config
static const i2s_pin_config_t pin_config = {
    .bck_io_num = AUDIO_I2S_BCLK_PIN,
    .ws_io_num = AUDIO_I2S_LRCLK_PIN,
    .data_out_num = AUDIO_I2S_DIN_PIN,
    .data_in_num = I2S_PIN_NO_CHANGE
};

// WAV file header structure
typedef struct {
    char riff_id[4];          // "RIFF"
    uint32_t riff_size;       // File size - 8
    char wave_id[4];          // "WAVE"
    char fmt_id[4];           // "fmt "
    uint32_t fmt_size;        // Format chunk size
    uint16_t compression_code; // Audio format (1 = PCM)
    uint16_t num_channels;    // Number of channels
    uint32_t sample_rate;     // Sample rate
    uint32_t bytes_per_second; // Byte rate
    uint16_t block_align;     // Block align
    uint16_t bits_per_sample; // Bits per sample
    char data_id[4];          // "data"
    uint32_t data_size;       // Data chunk size
} wav_header_t;

// Command structure for audio control
typedef struct {
    uint8_t command;
    char filename[AUDIO_FILENAME_MAX_LEN];
} audio_command_t;

// Biquad filter structure (from Arduino library)
typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} biquad_filter_t;

static biquad_filter_t audio_filter;

// Initialize biquad filter
static void init_biquad_filter(biquad_filter_t *filter, int type, float frequency, float sample_rate) {
    float omega = 2.0f * M_PI * frequency / sample_rate;
    float sin_omega = sinf(omega);
    float cos_omega = cosf(omega);
    float alpha = sin_omega / (2.0f * 0.707f); // Q = 0.707 (Butterworth)
    
    if (type == FILTER_TYPE_LOWPASS) {
        filter->b0 = (1.0f - cos_omega) / 2.0f;
        filter->b1 = 1.0f - cos_omega;
        filter->b2 = (1.0f - cos_omega) / 2.0f;
        filter->a1 = -2.0f * cos_omega;
        filter->a2 = 1.0f - alpha;
    } else if (type == FILTER_TYPE_HIGHPASS) {
        filter->b0 = (1.0f + cos_omega) / 2.0f;
        filter->b1 = -(1.0f + cos_omega);
        filter->b2 = (1.0f + cos_omega) / 2.0f;
        filter->a1 = -2.0f * cos_omega;
        filter->a2 = 1.0f - alpha;
    }
    
    // Normalize coefficients
    float a0 = 1.0f + alpha;
    filter->b0 /= a0;
    filter->b1 /= a0;
    filter->b2 /= a0;
    filter->a1 /= a0;
    filter->a2 /= a0;
    
    // Initialize state
    filter->x1 = filter->x2 = filter->y1 = filter->y2 = 0.0f;
}

// Apply biquad filter to a sample
static float apply_biquad_filter(biquad_filter_t *filter, float input) {
    float output = filter->b0 * input + filter->b1 * filter->x1 + filter->b2 * filter->x2
                  - filter->a1 * filter->y1 - filter->a2 * filter->y2;
    
    // Update state
    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = output;
    
    return output;
}

// Audio playback task
static void audio_playback_task(void *pvParameters) {
    ESP_LOGI(TAG, "🎵 Audio playback task started");
    audio_command_t command;
    
    while (1) {
        if (xQueueReceive(command_queue, &command, portMAX_DELAY) == pdTRUE) {
            switch (command.command) {
                case AUDIO_PLAYER_PLAY:
                    if (strlen(command.filename) > 0) {
                        ESP_LOGI(TAG, "🎵 Playing: %s", command.filename);
                        strcpy(current_filename, command.filename);
                        player_state = AUDIO_PLAYER_PLAY;
                        
                        // Open and play the file
                        char full_path[256];
                        snprintf(full_path, sizeof(full_path), "/sdcard/%s", command.filename);
                        
                        FILE *file = fopen(full_path, "rb");
                        if (file == NULL) {
                            ESP_LOGE(TAG, "❌ Failed to open file: %s", full_path);
                            player_state = AUDIO_PLAYER_STOP;
                            break;
                        }
                        
                        // Read and validate WAV header
                        wav_header_t header;
                        if (fread(&header, sizeof(header), 1, file) != 1) {
                            ESP_LOGE(TAG, "❌ Failed to read WAV header");
                            fclose(file);
                            player_state = AUDIO_PLAYER_STOP;
                            break;
                        }
                        
                        // Validate WAV format
                        if (strncmp(header.riff_id, "RIFF", 4) != 0 || 
                            strncmp(header.wave_id, "WAVE", 4) != 0 ||
                            strncmp(header.data_id, "data", 4) != 0) {
                            ESP_LOGE(TAG, "❌ Invalid WAV file format");
                            fclose(file);
                            player_state = AUDIO_PLAYER_STOP;
                            break;
                        }
                        
                        ESP_LOGI(TAG, "📊 WAV Info: %luHz, %lu-bit, %lu channels, %lu bytes",
                                (unsigned long)header.sample_rate, (unsigned long)header.bits_per_sample, 
                                (unsigned long)header.num_channels, (unsigned long)header.data_size);
                        
                        // Set I2S sample rate if different
                        if (header.sample_rate != AUDIO_SAMPLE_RATE) {
                            i2s_set_sample_rates(I2S_NUM_0, header.sample_rate);
                        }
                        
                        // Stream audio data
                        size_t bytes_read;
                        size_t bytes_written;
                        uint32_t total_bytes_played = 0;
                        
                        while (player_state == AUDIO_PLAYER_PLAY && 
                               total_bytes_played < header.data_size) {
                            
                            // Read chunk from SD card
                            bytes_read = fread(audio_buffer, 1, 
                                             MIN(audio_buffer_size, AUDIO_READ_CHUNK_SIZE), file);
                            
                            if (bytes_read == 0) break;
                            
                            // Apply volume and filtering if enabled
                            if (current_volume != 1.0f || filter_enabled) {
                                int16_t *samples = (int16_t *)audio_buffer;
                                size_t sample_count = bytes_read / sizeof(int16_t);
                                
                                for (size_t i = 0; i < sample_count; i++) {
                                    float sample = (float)samples[i] * current_volume;
                                    
                                    if (filter_enabled) {
                                        sample = apply_biquad_filter(&audio_filter, sample);
                                    }
                                    
                                    // Clamp to 16-bit range
                                    if (sample > 32767.0f) sample = 32767.0f;
                                    if (sample < -32768.0f) sample = -32768.0f;
                                    
                                    samples[i] = (int16_t)sample;
                                }
                            }
                            
                            // Write to I2S
                            esp_err_t ret = i2s_write(I2S_NUM_0, audio_buffer, bytes_read, 
                                                     &bytes_written, portMAX_DELAY);
                            if (ret != ESP_OK) {
                                ESP_LOGE(TAG, "❌ I2S write error: %s", esp_err_to_name(ret));
                                break;
                            }
                            
                            total_bytes_played += bytes_written;
                            
                            // Check for pause/stop commands
                            if (xQueueReceive(command_queue, &command, 0) == pdTRUE) {
                                if (command.command == AUDIO_PLAYER_PAUSE) {
                                    player_state = AUDIO_PLAYER_PAUSE;
                                    ESP_LOGI(TAG, "⏸️ Playback paused");
                                    break;
                                } else if (command.command == AUDIO_PLAYER_STOP) {
                                    player_state = AUDIO_PLAYER_STOP;
                                    ESP_LOGI(TAG, "⏹️ Playback stopped");
                                    break;
                                }
                            }
                        }
                        
                        fclose(file);
                        
                        if (player_state == AUDIO_PLAYER_PLAY) {
                            ESP_LOGI(TAG, "✅ Playback completed: %s", command.filename);
                            player_state = AUDIO_PLAYER_STOP;
                        }
                        
                        // Restore original sample rate
                        if (header.sample_rate != AUDIO_SAMPLE_RATE) {
                            i2s_set_sample_rates(I2S_NUM_0, AUDIO_SAMPLE_RATE);
                        }
                    }
                    break;
                    
                case AUDIO_PLAYER_PAUSE:
                    if (player_state == AUDIO_PLAYER_PLAY) {
                        player_state = AUDIO_PLAYER_PAUSE;
                        ESP_LOGI(TAG, "⏸️ Playback paused");
                    } else if (player_state == AUDIO_PLAYER_PAUSE) {
                        player_state = AUDIO_PLAYER_PLAY;
                        ESP_LOGI(TAG, "▶️ Playback resumed");
                    }
                    break;
                    
                case AUDIO_PLAYER_STOP:
                    player_state = AUDIO_PLAYER_STOP;
                    ESP_LOGI(TAG, "⏹️ Playback stopped");
                    break;
            }
        }
    }
}

// Initialize audio player
esp_err_t audio_player_init(const audio_player_config_t *config) {
    if (audio_player_initialized) {
        ESP_LOGW(TAG, "Audio player already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🎵 Initializing audio player...");
    
    // Allocate PSRAM buffer for audio data
    audio_buffer = heap_caps_malloc(audio_buffer_size, MALLOC_CAP_SPIRAM);
    if (audio_buffer == NULL) {
        ESP_LOGE(TAG, "❌ Failed to allocate PSRAM buffer (%d bytes)", audio_buffer_size);
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "✅ Allocated %d bytes PSRAM buffer for audio", audio_buffer_size);
    
    // Initialize I2S
    esp_err_t ret = i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to install I2S driver: %s", esp_err_to_name(ret));
        heap_caps_free(audio_buffer);
        return ret;
    }
    
    ret = i2s_set_pin(I2S_NUM_0, &pin_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to set I2S pins: %s", esp_err_to_name(ret));
        i2s_driver_uninstall(I2S_NUM_0);
        heap_caps_free(audio_buffer);
        return ret;
    }
    
    i2s_initialized = true;
    ESP_LOGI(TAG, "✅ I2S initialized: BCLK=%d, LRCLK=%d, DIN=%d", 
             AUDIO_I2S_BCLK_PIN, AUDIO_I2S_LRCLK_PIN, AUDIO_I2S_DIN_PIN);
    
    // Create command queue
    command_queue = xQueueCreate(10, sizeof(audio_command_t));
    if (command_queue == NULL) {
        ESP_LOGE(TAG, "❌ Failed to create command queue");
        i2s_driver_uninstall(I2S_NUM_0);
        heap_caps_free(audio_buffer);
        return ESP_ERR_NO_MEM;
    }
    
    // Create audio playback task (malloc() will automatically use PSRAM)
    BaseType_t task_ret = xTaskCreate(
        audio_playback_task,
        "audio_playback",
        AUDIO_TASK_STACK_SIZE,
        NULL,
        AUDIO_TASK_PRIORITY,
        &play_task_handle
    );
    
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "❌ Failed to create audio playback task");
        vQueueDelete(command_queue);
        i2s_driver_uninstall(I2S_NUM_0);
        heap_caps_free(audio_buffer);
        return ESP_ERR_NO_MEM;
    }
    
    audio_player_initialized = true;
    ESP_LOGI(TAG, "🎉 Audio player initialized successfully!");
    
    return ESP_OK;
}

// Initialize SD card
esp_err_t audio_player_init_sd_card(int cs_pin) {
    if (sd_card_initialized) {
        ESP_LOGW(TAG, "SD card already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "💾 Initializing SD card...");
    
    // Configure SPI bus for SD card (dedicated SPI bus)
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = AUDIO_SD_MOSI_PIN,
        .miso_io_num = AUDIO_SD_MISO_PIN,
        .sclk_io_num = AUDIO_SD_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };
    
    esp_err_t ret = spi_bus_initialize(SPI3_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "❌ Failed to initialize SPI bus for SD card: %s", esp_err_to_name(ret));
        return ret;
    }
    
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI3_HOST;
    
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = cs_pin;
    slot_config.host_id = host.slot;
    
    // Mount FAT filesystem
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };
    
    sdmmc_card_t *card;
    ret = esp_vfs_fat_sdspi_mount("/sdcard", &host, &slot_config, 
                                           &mount_config, &card);
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to mount SD card: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Print card info
    ESP_LOGI(TAG, "✅ SD card mounted successfully");
    ESP_LOGI(TAG, "📊 SD Card Info:");
    ESP_LOGI(TAG, "  Name: %s", card->cid.name);
    ESP_LOGI(TAG, "  Type: %s", (card->ocr & 0x40000000) ? "SDHC/SDXC" : "SDSC");
    ESP_LOGI(TAG, "  Speed: %s", (card->csd.tr_speed > 25000000) ? "high speed" : "default speed");
    ESP_LOGI(TAG, "  Size: %lluMB", ((uint64_t) card->csd.capacity) * card->csd.sector_size / (1024 * 1024));
    
    sd_card_initialized = true;
    sd_card_mounted_flag = true;
    return ESP_OK;
}

// SD card functionality (merged from sd_card.c)
bool audio_player_sd_card_mounted(void) {
    return sd_card_mounted_flag;
}

// Scan for music files
esp_err_t audio_player_scan_music(char **music_list_out, int max_files, int *file_count) {
    if (!sd_card_initialized) {
        ESP_LOGE(TAG, "❌ SD card not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    ESP_LOGI(TAG, "🔍 Scanning for music files...");
    
    DIR *dir = opendir("/sdcard");
    if (dir == NULL) {
        ESP_LOGE(TAG, "❌ Failed to open SD card directory");
        return ESP_ERR_NOT_FOUND;
    }
    
    struct dirent *entry;
    int count = 0;
    
    while ((entry = readdir(dir)) != NULL && count < max_files) {
        // Check for WAV files (case insensitive)
        char *ext = strrchr(entry->d_name, '.');
        if (ext != NULL && (strcasecmp(ext, ".wav") == 0 || strcasecmp(ext, ".WAV") == 0)) {
            if (music_list_out[count] == NULL) {
                music_list_out[count] = malloc(AUDIO_FILENAME_MAX_LEN);
                if (music_list_out[count] == NULL) {
                    ESP_LOGE(TAG, "❌ Failed to allocate memory for filename");
                    break;
                }
            }
            strncpy(music_list_out[count], entry->d_name, AUDIO_FILENAME_MAX_LEN - 1);
            music_list_out[count][AUDIO_FILENAME_MAX_LEN - 1] = '\0';
            count++;
        }
    }
    
    closedir(dir);
    *file_count = count;
    
    ESP_LOGI(TAG, "✅ Found %d music files", count);
    return ESP_OK;
}

// Play music file
esp_err_t audio_player_play_music(const char *filename) {
    if (!audio_player_initialized) {
        ESP_LOGE(TAG, "❌ Audio player not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    audio_command_t command = {
        .command = AUDIO_PLAYER_PLAY
    };
    strncpy(command.filename, filename, AUDIO_FILENAME_MAX_LEN - 1);
    command.filename[AUDIO_FILENAME_MAX_LEN - 1] = '\0';
    
    if (xQueueSend(command_queue, &command, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "❌ Failed to send play command");
        return ESP_ERR_TIMEOUT;
    }
    
    return ESP_OK;
}

// Control playback
esp_err_t audio_player_control(uint8_t command) {
    if (!audio_player_initialized) {
        ESP_LOGE(TAG, "❌ Audio player not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    audio_command_t cmd = { .command = command };
    
    if (xQueueSend(command_queue, &cmd, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "❌ Failed to send control command");
        return ESP_ERR_TIMEOUT;
    }
    
    return ESP_OK;
}

// Set volume
esp_err_t audio_player_set_volume(float volume) {
    if (volume < 0.0f) volume = 0.0f;
    if (volume > 1.0f) volume = 1.0f;
    
    current_volume = volume;
    ESP_LOGI(TAG, "🔊 Volume set to %.1f%%", volume * 100.0f);
    
    return ESP_OK;
}

// Open audio filter
esp_err_t audio_player_open_filter(int type, float frequency) {
    filter_type = type;
    filter_frequency = frequency;
    init_biquad_filter(&audio_filter, type, frequency, AUDIO_SAMPLE_RATE);
    filter_enabled = true;
    
    ESP_LOGI(TAG, "🎛️ %s filter enabled at %.0fHz", 
             (type == FILTER_TYPE_LOWPASS) ? "Low-pass" : "High-pass", frequency);
    
    return ESP_OK;
}

// Close audio filter
esp_err_t audio_player_close_filter(void) {
    filter_enabled = false;
    ESP_LOGI(TAG, "🎛️ Audio filter disabled");
    return ESP_OK;
}

// Print music list
void audio_player_print_music_list(char **music_list, int file_count) {
    if (file_count == 0) {
        printf("📂 No music files found on SD card\n");
        return;
    }
    
    printf("\n🎵 Music Files (%d found):\n", file_count);
    printf("┌─────┬─────────────────────────────────────────────────────┐\n");
    printf("│ #   │ Filename                                            │\n");
    printf("├─────┼─────────────────────────────────────────────────────┤\n");
    
    for (int i = 0; i < file_count; i++) {
        printf("│ %-3d │ %-51s │\n", i + 1, music_list[i]);
    }
    
    printf("└─────┴─────────────────────────────────────────────────────┘\n\n");
}

// Get current player state
uint8_t audio_player_get_state(void) {
    return player_state;
}

// Get current filename
const char* audio_player_get_current_filename(void) {
    return current_filename;
}

// Deinitialize audio player
esp_err_t audio_player_deinit(void) {
    if (!audio_player_initialized) {
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🛑 Deinitializing audio player...");
    
    // Stop playback
    audio_player_control(AUDIO_PLAYER_STOP);
    
    // Delete task and queue
    if (play_task_handle) {
        vTaskDelete(play_task_handle);
        play_task_handle = NULL;
    }
    
    if (command_queue) {
        vQueueDelete(command_queue);
        command_queue = NULL;
    }
    
    // Cleanup I2S
    if (i2s_initialized) {
        i2s_driver_uninstall(I2S_NUM_0);
        i2s_initialized = false;
    }
    
    // Free PSRAM buffer
    if (audio_buffer) {
        heap_caps_free(audio_buffer);
        audio_buffer = NULL;
    }
    
    // Unmount SD card and cleanup SPI bus
    if (sd_card_initialized) {
        esp_vfs_fat_sdcard_unmount("/sdcard", NULL);
        spi_bus_free(SPI3_HOST);  // Free the dedicated SPI bus
        sd_card_initialized = false;
    }
    
    audio_player_initialized = false;
    ESP_LOGI(TAG, "✅ Audio player deinitialized");
    
    return ESP_OK;
}