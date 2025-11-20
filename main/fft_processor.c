#include "fft_processor.h"
#include "espnow_comm.h"
#include "esp_log.h"
#include "console.h"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"
#include "driver/gpio.h"
#include <math.h>
#include <string.h>

static const char *TAG = "FFT_PROCESSOR";

// FFT arrays - allocated dynamically in PSRAM for ESP-IDF
static float *fft_real = NULL;
static float *fft_imag = NULL;



// FFT result
static volatile float current_peak_frequency = 0.0f;
static volatile int current_rpm = 0;
// Last measured battery voltage (mV)
static volatile int current_battery_mv = 0;

// ADC continuous mode handles
static adc_continuous_handle_t adc_handle = NULL;
static adc_cali_handle_t adc_cali_handle = NULL;

// Continuous ADC buffer in PSRAM
static uint8_t *adc_continuous_buffer = NULL;
static size_t adc_buffer_size = 0;

// Simple FFT implementation (Cooley-Tukey radix-2)
static void fft_compute(float *real, float *imag, int n, bool inverse) {
    // Bit-reverse permutation
    int j = 0;
    for (int i = 1; i < n; i++) {
        int bit = n >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        
        if (i < j) {
            // Swap real parts
            float temp = real[i];
            real[i] = real[j];
            real[j] = temp;
            
            // Swap imaginary parts
            temp = imag[i];
            imag[i] = imag[j];
            imag[j] = temp;
        }
    }
    
    // FFT computation
    for (int len = 2; len <= n; len <<= 1) {
        float wlen = inverse ? 2.0f * M_PI / len : -2.0f * M_PI / len;
        float wlen_cos = cosf(wlen);
        float wlen_sin = sinf(wlen);
        
        for (int i = 0; i < n; i += len) {
            float w_cos = 1.0f;
            float w_sin = 0.0f;
            
            for (int j = 0; j < len / 2; j++) {
                int u = i + j;
                int v = i + j + len / 2;
                
                float u_real = real[u];
                float u_imag = imag[u];
                float v_real = real[v] * w_cos - imag[v] * w_sin;
                float v_imag = real[v] * w_sin + imag[v] * w_cos;
                
                real[u] = u_real + v_real;
                imag[u] = u_imag + v_imag;
                real[v] = u_real - v_real;
                imag[v] = u_imag - v_imag;
                
                float next_w_cos = w_cos * wlen_cos - w_sin * wlen_sin;
                float next_w_sin = w_cos * wlen_sin + w_sin * wlen_cos;
                w_cos = next_w_cos;
                w_sin = next_w_sin;
            }
        }
    }
    
    if (inverse) {
        for (int i = 0; i < n; i++) {
            real[i] /= n;
            imag[i] /= n;
        }
    }
}

// Apply Hamming window
static void fft_apply_hamming_window(float *data, int n) {
    for (int i = 0; i < n; i++) {
        float window = 0.54f - 0.46f * cosf(2.0f * M_PI * i / (n - 1));
        data[i] *= window;
    }
}

// Convert complex to magnitude
static void fft_complex_to_magnitude(float *real, float *imag, int n) {
    for (int i = 0; i < n; i++) {
        real[i] = sqrtf(real[i] * real[i] + imag[i] * imag[i]);
        imag[i] = 0.0f; // Clear imaginary part
    }
}

void fft_remove_unwanted_frequencies(float *vReal, int low_cutoff_hz, int high_cutoff_hz) {
    int low_cutoff_bin = (low_cutoff_hz * FFT_N) / FFT_SAMPLE_RATE;
    int high_cutoff_bin = (high_cutoff_hz * FFT_N) / FFT_SAMPLE_RATE;
    
    // Remove DC and low frequencies
    for (int i = 0; i <= low_cutoff_bin && i < FFT_N; i++) {
        vReal[i] = 0.0f;
    }
    
    // Remove high frequencies (only up to Nyquist)
    for (int i = high_cutoff_bin; i < FFT_N / 2; i++) {
        vReal[i] = 0.0f;
    }
}

float fft_find_peak_frequency(float *vReal) {
    int peak_index = 0;
    float peak_value = 0.0f;
    
    // Only check first half (Nyquist limit)
    for (int i = 1; i < FFT_N / 2; i++) {
        if (vReal[i] > peak_value && vReal[i] > 10.0f) { // Threshold to avoid noise
            peak_value = vReal[i];
            peak_index = i;
        }
    }
    
    // Convert bin index to frequency
    float frequency = (float)peak_index * ((float)FFT_SAMPLE_RATE / FFT_N);
    
    if (is_fft_debug_enabled()) {
        ESP_LOGI(TAG, "Peak at bin %d: %.2f Hz (amplitude: %.2f)", 
                 peak_index, frequency, peak_value);
    }
    
    return frequency;
}

esp_err_t fft_setup_continuous_adc(void) {
    ESP_LOGI(TAG, "Setting up continuous ADC for ESP32-S3...");
    
    // Calculate buffer size for continuous ADC
    adc_buffer_size = FFT_N * sizeof(uint16_t) * 2; // Double buffer for continuous sampling
    
    // Allocate continuous ADC buffer in PSRAM
    adc_continuous_buffer = heap_caps_malloc(adc_buffer_size, MALLOC_CAP_SPIRAM);
    if (!adc_continuous_buffer) {
        ESP_LOGE(TAG, "Failed to allocate continuous ADC buffer in PSRAM");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Continuous ADC buffer allocated: %zu bytes in PSRAM", adc_buffer_size);
    
    // Configure continuous ADC
    adc_continuous_handle_cfg_t adc_config = {
        .max_store_buf_size = adc_buffer_size,
        .conv_frame_size = FFT_N,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&adc_config, &adc_handle));
    
    // Configure ADC pattern
    adc_digi_pattern_config_t adc_pattern = {
        .atten = ADC_ATTEN_DB_12,
        .channel = ADC_CHANNEL_0, // GPIO4 = ADC1_CH0 (RPM input)
        .unit = ADC_UNIT_1,
        .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    
    adc_continuous_config_t dig_cfg = {
        .pattern_num = 1,
        .adc_pattern = &adc_pattern,
        .sample_freq_hz = FFT_SAMPLE_RATE,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));
    
    // Initialize ADC calibration
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    esp_err_t ret = adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration initialized");
    } else {
        ESP_LOGW(TAG, "ADC calibration not available, using raw values");
    }
    
    ESP_LOGI(TAG, "Continuous ADC setup complete for GPIO%d", FFT_ADC_PIN);
    return ESP_OK;
}

void fft_task(void *parameter) {
    ESP_LOGI(TAG, "Starting FFT processing task on core %d", xPortGetCoreID());
    
    // Start continuous ADC
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
    ESP_LOGI(TAG, "Continuous ADC started - sampling at %d Hz", FFT_SAMPLE_RATE);
    
    TickType_t last_process_time = xTaskGetTickCount();
    
    while (1) {
        // Read continuous ADC data
        uint32_t out_length = 0;
        esp_err_t ret = adc_continuous_read(adc_handle, adc_continuous_buffer, adc_buffer_size, &out_length, 1000);
        
        if (ret == ESP_OK && out_length > 0) {
            // Convert raw ADC data to voltage and prepare for FFT
            // TYPE2 format: each sample is 2 bytes, but we need to extract the actual ADC value
            uint16_t *raw_data = (uint16_t*)adc_continuous_buffer;
            int samples_read = out_length / sizeof(uint16_t);
            
            // For TYPE2 format, we need to extract the ADC value from the 16-bit word
            // The ADC value is in the lower 12 bits for 12-bit ADC
            
            if (is_fft_debug_enabled()) {
                ESP_LOGI(TAG, "Received %d samples from continuous ADC", samples_read);
            }
            
            // Wait for full FFT_N samples for accurate FFT processing
            if (samples_read >= FFT_N) {
                if (is_fft_debug_enabled()) {
                    ESP_LOGI(TAG, "✅ Full buffer! Processing FFT with %d samples", FFT_N);
                }
                
                // Process exactly FFT_N samples for accurate frequency resolution
                int samples_to_process = FFT_N;
            
            int voltage_mv_sum = 0;
            for (int i = 0; i < samples_to_process; i++) {
                // Extract ADC value from TYPE2 format (lower 12 bits)
                uint16_t adc_value = raw_data[i] & 0xFFF; // Mask to get 12-bit value
                
                int voltage_mv = 0;
                if (adc_cali_handle) {
                    adc_cali_raw_to_voltage(adc_cali_handle, adc_value, &voltage_mv);
                } else {
                    // Fallback: approximate conversion without calibration
                    voltage_mv = (adc_value * 3300) / 4096; // 3.3V reference, 12-bit ADC
                }
                fft_real[i] = voltage_mv / 1000.0f; // Convert mV to V
                fft_imag[i] = 0.0f;
                voltage_mv_sum += voltage_mv;
            }
            
                // Apply windowing
                fft_apply_hamming_window(fft_real, FFT_N);
                
                // Compute FFT
                fft_compute(fft_real, fft_imag, FFT_N, false);
                
                // Convert to magnitude
                fft_complex_to_magnitude(fft_real, fft_imag, FFT_N);
                
                // Remove unwanted frequencies
                fft_remove_unwanted_frequencies(fft_real, FFT_LOW_CUTOFF_HZ, FFT_HIGH_CUTOFF_HZ);
                
                // Find peak frequency
                current_peak_frequency = fft_find_peak_frequency(fft_real);
                current_rpm = (int)current_peak_frequency; // Assuming 1 pulse per revolution
                
                // Update averaged battery voltage (mV)
                if (samples_to_process > 0) {
                    current_battery_mv = voltage_mv_sum / samples_to_process;
                }
                
                if (is_fft_debug_enabled()) {
                    ESP_LOGI(TAG, "🎯 FFT Complete - Peak: %.2f Hz, RPM: %d", current_peak_frequency, current_rpm);
                }
                
                            // Process every configured interval
            vTaskDelayUntil(&last_process_time, MS_TO_TICKS(TASK_DELAY_FFT_PROCESSOR));
            } else {
                // Not enough samples yet, wait for more data
                if (is_fft_debug_enabled()) {
                    ESP_LOGI(TAG, "⏳ Waiting for more samples... (%d/%d)", samples_read, FFT_N);
                }
                vTaskDelay(pdMS_TO_TICKS(10)); // Short delay before next read
            }
        } else {
            ESP_LOGW(TAG, "Continuous ADC read failed or no data");
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

float fft_get_peak_frequency(void) {
    return current_peak_frequency;
}

int fft_get_rpm(void) {
    return current_rpm;
}

int fft_get_battery_mv(void) {
    return current_battery_mv;
}

void fft_start_task(void) {
    xTaskCreatePinnedToCore(
        fft_task,
        "fft_task",
        TASK_STACK_SIZE_FFT_PROCESSOR,  // Stack size from config
        NULL,
        TASK_PRIORITY_FFT_PROCESSOR,    // Priority from config
        NULL,
        1                               // Core 1 (same as Arduino version)
    );
    ESP_LOGI(TAG, "FFT task started on core 1 (Priority: %d, Stack: %d bytes - auto PSRAM)", 
             TASK_PRIORITY_FFT_PROCESSOR, TASK_STACK_SIZE_FFT_PROCESSOR);
}

esp_err_t fft_processor_init(void) {
    ESP_LOGI(TAG, "Initializing FFT processor...");
    
    ESP_LOGI(TAG, "Initializing continuous ADC for GPIO%d", FFT_ADC_PIN);
    
    // Allocate FFT arrays in PSRAM with proper watchdog handling
    ESP_LOGI(TAG, "Allocating FFT arrays in PSRAM...");
    
    // Disable watchdog during memory allocation
    esp_task_wdt_deinit();
    
    fft_real = heap_caps_malloc(FFT_N * sizeof(float), MALLOC_CAP_SPIRAM);
    if (!fft_real) {
        ESP_LOGE(TAG, "Failed to allocate real array in PSRAM");
        esp_task_wdt_init(&(esp_task_wdt_config_t){.timeout_ms = 5000, .idle_core_mask = 0, .trigger_panic = true});
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "✅ Real array allocated in PSRAM: %zu bytes", FFT_N * sizeof(float));
    
    fft_imag = heap_caps_malloc(FFT_N * sizeof(float), MALLOC_CAP_SPIRAM);
    if (!fft_imag) {
        ESP_LOGE(TAG, "Failed to allocate imaginary array in PSRAM");
        heap_caps_free(fft_real);
        esp_task_wdt_init(&(esp_task_wdt_config_t){.timeout_ms = 5000, .idle_core_mask = 0, .trigger_panic = true});
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "✅ Imaginary array allocated in PSRAM: %zu bytes", FFT_N * sizeof(float));
    
    // Re-enable watchdog
    esp_task_wdt_init(&(esp_task_wdt_config_t){.timeout_ms = 5000, .idle_core_mask = 0, .trigger_panic = true});
    
    ESP_LOGI(TAG, "FFT arrays allocated successfully:");
    ESP_LOGI(TAG, "  • Real array: %zu bytes", FFT_N * sizeof(float));
    ESP_LOGI(TAG, "  • Imaginary array: %zu bytes", FFT_N * sizeof(float));
    
    // Initialize arrays (simple like original Arduino code)
    ESP_LOGI(TAG, "Initializing arrays...");
    memset(fft_real, 0, FFT_N * sizeof(float));
    memset(fft_imag, 0, FFT_N * sizeof(float));
    
    // Feed watchdog before ADC setup
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Setup continuous ADC
    ESP_LOGI(TAG, "Setting up continuous ADC...");
    ESP_ERROR_CHECK(fft_setup_continuous_adc());
    
    ESP_LOGI(TAG, "FFT processor initialized successfully");
    return ESP_OK;
}
