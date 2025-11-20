#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// TASK PRIORITIES (Higher number = Higher priority)
// ============================================================================
// NOTE: ESP-NOW RECEIVE runs at ISR level (higher than any task priority)
// Priority hierarchy: WiFi ISR > FFT > Accelerometer > ESP-NOW Send > System Monitor > Idle

#define TASK_PRIORITY_FFT_PROCESSOR      5    // FFT processing (Core 1)
#define TASK_PRIORITY_ACCELEROMETER      4    // Accelerometer reading
#define TASK_PRIORITY_ESPNOW_SEND        3    // ESP-NOW data transmission
#define TASK_PRIORITY_SYSTEM_MONITOR     2    // System statistics
#define TASK_PRIORITY_IDLE               1    // Background tasks

// ============================================================================
// TASK STACK SIZES (in bytes)
// ============================================================================
#define TASK_STACK_SIZE_FFT_PROCESSOR    3072  // Further reduced for IRAM
#define TASK_STACK_SIZE_ACCELEROMETER    2048  // Further reduced for IRAM
#define TASK_STACK_SIZE_ESPNOW_SEND      1536  // Further reduced for IRAM
#define TASK_STACK_SIZE_SYSTEM_MONITOR   1536  // Further reduced for IRAM
#define TASK_STACK_SIZE_DEFAULT          1536  // Further reduced for IRAM

// ============================================================================
// TASK DELAYS (in milliseconds)
// ============================================================================
#define TASK_DELAY_FFT_PROCESSOR         300   // FFT processing interval (ms)
#define TASK_DELAY_ACCELEROMETER         50    // Accelerometer reading interval (ms)
#define TASK_DELAY_ESPNOW_SEND           100   // ESP-NOW transmission interval (ms)
#define TASK_DELAY_SYSTEM_MONITOR        10000 // System stats every 10 seconds (ms)
#define TASK_DELAY_MAIN_LOOP             100   // Main loop interval (ms)

// ============================================================================
// FFT CONFIGURATION
// ============================================================================
#define FFT_SAMPLE_RATE                  20000 // Hz
#define FFT_N                            1024  // FFT size (must be power of 2)
#define FFT_LOW_CUTOFF_HZ                100   // Remove frequencies below this
#define FFT_HIGH_CUTOFF_HZ               1500  // Remove frequencies above this
#define FFT_ADC_PIN                      4     // GPIO pin for ADC input

// ============================================================================
// DRIVE MODES
// ============================================================================
typedef enum {
    DRIVE_MODE_PARK      = 0,    // SAFETY: Throttle OFF (minimum pulse width)
    DRIVE_MODE_SPORT     = 1,    // Full throttle range
    DRIVE_MODE_DRIVE     = 2,    // Moderate throttle range  
    DRIVE_MODE_ECO       = 3,    // Limited throttle range
    DRIVE_MODE_CALIBRATE = 4,    // Raw throttle for ESC calibration
} drive_mode_t;

// ============================================================================
// ESP-NOW CONFIGURATION
// ============================================================================
#define ESPNOW_CHANNEL                   1     // WiFi channel for ESP-NOW (match display project)
#define ESPNOW_RETRY_COUNT               3     // Number of retry attempts
#define ESPNOW_TIMEOUT_MS                1000  // Timeout for send operations

// ESP-NOW Receive Configuration (ISR-based, no task priority needed)
#define ESPNOW_RECEIVE_DEBUG_ENABLED     1     // Enable receive callback logging (0/1)
#define ESPNOW_SEND_DEBUG_ENABLED        0     // Enable send logging (0/1)
#define ESPNOW_RECEIVE_TIMEOUT_MS        100   // Timeout for receive operations
#define ESPNOW_MAX_PACKET_SIZE           250   // Maximum packet size in bytes

// ============================================================================
// SERVO CONFIGURATION
// ============================================================================
#define SERVO_PWM_FREQUENCY              50    // Hz (standard servo frequency)
#define SERVO_PWM_RESOLUTION             LEDC_TIMER_14_BIT
#define SERVO_COUNT                      5     // Number of servos/motor controllers

// Servo/Motor controller pins (GPIO 11-15)
#define SERVO_PIN_0                      11    // Servo/Motor 0
#define SERVO_PIN_1                      12    // Servo/Motor 1  
#define SERVO_PIN_2                      13    // Servo/Motor 2
#define SERVO_PIN_3                      14    // Servo/Motor 3
#define SERVO_PIN_4                      15    // Servo/Motor 4

// Default servo pulse widths (microseconds) - can be overridden per servo
#define SERVO_PULSE_MIN                  1000  // Minimum pulse width
#define SERVO_PULSE_NEUTRAL              1500  // Neutral/center position
#define SERVO_PULSE_MAX                  2000  // Maximum pulse width

// Servo assignments (indices into servo arrays)
#define SERVO_INDEX_THROTTLE             0     // Motor controller throttle
#define SERVO_INDEX_STEERING             1     // Steering servo
#define SERVO_INDEX_WING                 2     // Wing angle servo
#define SERVO_INDEX_AUX1                 3     // Auxiliary servo 1
#define SERVO_INDEX_AUX2                 4     // Auxiliary servo 2

// ============================================================================
// ACCELEROMETER CONFIGURATION
// ============================================================================
#define ACCEL_SPI_CLOCK_SPEED            1000000 // 1MHz SPI clock
// Pins from schematic: ACEL_CS = IO38, SD_CS = IO39, MOSI = IO40, SCLK = IO41, MISO = IO42
#define ACCEL_SPI_MOSI_PIN               40    // SPI MOSI pin (IO40)
#define ACCEL_SPI_MISO_PIN               42    // SPI MISO pin (IO42)
#define ACCEL_SPI_CLK_PIN                41    // SPI CLK pin (IO41)
#define ACCEL_SPI_CS_PIN                 38    // SPI CS pin (IO38)
#define ACCEL_SAMPLE_RATE                100   // Hz (accelerometer sampling)

// ============================================================================
// AUDIO PLAYER CONFIGURATION
// ============================================================================
#define AUDIO_TASK_PRIORITY              6     // Higher priority for real-time audio
#define AUDIO_TASK_STACK_SIZE            3072  // Further reduced for IRAM
#define AUDIO_BUFFER_SIZE                4096  // PSRAM buffer size for audio data
#define AUDIO_SAMPLE_RATE                44100 // Standard CD quality
#define AUDIO_BITS_PER_SAMPLE            16    // 16-bit audio
#define AUDIO_DMA_BUF_COUNT              2     // Reduced from 4 to save IRAM
#define AUDIO_DMA_BUF_LEN                400   // DMA buffer length

// I2S pins for MAX98357A amplifier (from schematic)
#define AUDIO_I2S_BCLK_PIN               16    // Bit clock (I2S_BCLK/IO17)
#define AUDIO_I2S_LRCLK_PIN              14    // Left/Right clock (I2S_LRC/IO21) 
#define AUDIO_I2S_DIN_PIN                1     // Data input (I2S_DOUT/IO18)

// SD Card pins (using SPI - from schematic)
#define SD_CARD_CS_PIN                   39    // Chip select for SD card (SD_CS / IO39)
#define SD_CARD_MOSI_PIN                 40    // MOSI (IO40)
#define SD_CARD_MISO_PIN                 42    // MISO (IO42)
#define SD_CARD_SCLK_PIN                 41    // SCLK (IO41)

// Backwards-compatible aliases for audio player
#define AUDIO_SD_CS_PIN                  SD_CARD_CS_PIN
#define AUDIO_SD_MOSI_PIN                SD_CARD_MOSI_PIN
#define AUDIO_SD_MISO_PIN                SD_CARD_MISO_PIN
#define AUDIO_SD_SCLK_PIN                SD_CARD_SCLK_PIN

// Audio player settings
#define AUDIO_MAX_FILES                  50    // Maximum music files to scan
#define AUDIO_FILENAME_MAX_LEN           128   // Maximum filename length
#define AUDIO_VOLUME_DEFAULT             0.7f  // Default volume (0.0 - 1.0)
#define AUDIO_READ_CHUNK_SIZE            2048  // Bytes to read from SD at once

// ============================================================================
// SYSTEM MONITORING CONFIGURATION
// ============================================================================
#define SYSTEM_MONITOR_INTERVAL_MS       10000 // How often to print system stats
#define SYSTEM_MONITOR_PSRAM_TEST_SIZES  {1024, 64*1024, 512*1024, 1024*1024, 4*1024*1024}
#define SYSTEM_MONITOR_CPU_ESTIMATE_THRESHOLD 1000 // Heap change threshold for CPU estimate

// ============================================================================
// MEMORY CONFIGURATION
// ============================================================================
#define PSRAM_BUFFER_SIZE_MULTIPLIER     2     // Double buffer for continuous ADC
#define HEAP_WARNING_THRESHOLD           10240 // Warn when free heap < 10KB
#define PSRAM_WARNING_THRESHOLD          1024*1024 // Warn when free PSRAM < 1MB

// ============================================================================
// ERROR HANDLING CONFIGURATION
// ============================================================================
#define MAX_INIT_RETRY_COUNT             3     // Maximum initialization retries
#define ERROR_RECOVERY_DELAY_MS          1000  // Delay between error recovery attempts
#define WATCHDOG_TIMEOUT_MS              5000  // Watchdog timeout

// ============================================================================
// DEBUG CONFIGURATION
// ============================================================================
#define DEBUG_ENABLE_VERBOSE_LOGGING     0     // Enable detailed logging (0/1)
#define DEBUG_ENABLE_PSRAM_TESTS         0     // Enable PSRAM testing on startup (0/1)
#define DEBUG_ENABLE_SYSTEM_STATS        0     // Enable periodic system statistics (0/1)
#define DEBUG_ENABLE_ESPNOW_LOGGING      0     // Enable ESP-NOW detailed logging (0/1)
#define DEBUG_ENABLE_FFT_LOGGING         0     // Enable FFT processing logging (0/1)

// ============================================================================
// MACRO HELPERS
// ============================================================================
#define MS_TO_TICKS(ms)                  pdMS_TO_TICKS(ms)
#define TICKS_TO_MS(ticks)               ((ticks) * portTICK_PERIOD_MS)

// ============================================================================
// CONFIGURATION VALIDATION
// ============================================================================
#if FFT_N & (FFT_N - 1)
#error "FFT_N must be a power of 2"
#endif

#if TASK_PRIORITY_FFT_PROCESSOR > configMAX_PRIORITIES
#error "FFT task priority too high"
#endif

#ifdef __cplusplus
}
#endif
