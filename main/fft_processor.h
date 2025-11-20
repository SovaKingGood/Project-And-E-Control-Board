#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "system_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// FFT Configuration (now centralized in system_config.h)
// #define FFT_N, FFT_SAMPLE_RATE, FFT_LOW_CUTOFF_HZ, FFT_HIGH_CUTOFF_HZ, FFT_ADC_PIN
// are now defined in system_config.h

// FFT data structure for results
typedef struct {
    float peak_frequency;
    float peak_amplitude;
    int rpm;
} fft_result_t;

// Function declarations
esp_err_t fft_processor_init(void);
void fft_task(void *parameter);
float fft_get_peak_frequency(void);
int fft_get_rpm(void);
int fft_get_battery_mv(void);
void fft_start_task(void);

// Internal functions
esp_err_t fft_setup_continuous_adc(void);
void fft_remove_unwanted_frequencies(float *vReal, int low_cutoff_hz, int high_cutoff_hz);
float fft_find_peak_frequency(float *vReal);

#ifdef __cplusplus
}
#endif
