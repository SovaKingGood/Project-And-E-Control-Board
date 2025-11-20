#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Audio player control commands
#define AUDIO_PLAYER_PLAY  1
#define AUDIO_PLAYER_PAUSE 2
#define AUDIO_PLAYER_STOP  3

// Filter types
#define FILTER_TYPE_LOWPASS  0
#define FILTER_TYPE_HIGHPASS 1

// Audio player configuration
typedef struct {
    int bclk_pin;      // I2S bit clock pin
    int lrclk_pin;     // I2S word select pin  
    int din_pin;       // I2S data pin
    int sd_cs_pin;     // SD card CS pin
    const char* bt_name; // Bluetooth device name
} audio_player_config_t;

// Function declarations
esp_err_t audio_player_init(const audio_player_config_t *config);
esp_err_t audio_player_deinit(void);

// SD card functions
esp_err_t audio_player_init_sd_card(int cs_pin);
bool audio_player_sd_card_mounted(void);
esp_err_t audio_player_scan_music(char **music_list, int max_files, int *file_count);
esp_err_t audio_player_play_music(const char *filename);
esp_err_t audio_player_control(uint8_t command);

// Volume and filter control
esp_err_t audio_player_set_volume(float volume);
esp_err_t audio_player_open_filter(int type, float frequency);
esp_err_t audio_player_close_filter(void);

// Bluetooth functions (if needed)
uint8_t audio_player_get_state(void);
const char* audio_player_get_current_filename(void);

// Utility functions
void audio_player_print_music_list(char **music_list, int file_count);

#ifdef __cplusplus
}
#endif
