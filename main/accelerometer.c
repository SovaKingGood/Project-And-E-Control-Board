#include "accelerometer.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "ACCELEROMETER";

// Pin definitions for ESP32-S3 WROOM
#define PIN_SCLK    41  // SCLK/IO_41
#define PIN_MOSI    40  // MOSI/IO_40
#define PIN_MISO    42  // MISO/IO_42
#define PIN_CS      38  // ACEL_CS/IO_38

// SPI host to use
#define SPI_HOST    SPI2_HOST

// LSM6DSOX register definitions for data reading
#define LSM6DSOX_STATUS_REG         0x1E
#define LSM6DSOX_OUTX_L_XL          0x28
#define LSM6DSOX_OUTX_L_G           0x22
#define LSM6DSOX_OUT_TEMP_L         0x20
#define LSM6DSOX_OUT_TEMP_H         0x21

static spi_device_handle_t spi_device = NULL;

// Debug control variables
static bool debug_mode_enabled = false;
static bool print_accel = false;
static bool print_gyro = false;
static bool print_temp = false;

// Cached latest sensor samples (protected by simple flag/atomic usage)
static accel_data_t latest_accel = {0};
static gyro_data_t latest_gyro = {0};
static SemaphoreHandle_t accel_lock = NULL;

// Convert raw accelerometer data to g (±4g range, 16-bit)
static void convert_accel_data(uint8_t *raw_data, accel_data_t *accel) {
    int16_t raw_x = (int16_t)((raw_data[1] << 8) | raw_data[0]);
    int16_t raw_y = (int16_t)((raw_data[3] << 8) | raw_data[2]);
    int16_t raw_z = (int16_t)((raw_data[5] << 8) | raw_data[4]);
    
    // Scale factor: ±4g / 32768 LSB = 4.0/32768.0
    accel->x = raw_x * 4.0f / 32768.0f;
    accel->y = raw_y * 4.0f / 32768.0f;
    accel->z = raw_z * 4.0f / 32768.0f;
}

// Convert raw gyroscope data to dps (±2000dps range, 16-bit)
static void convert_gyro_data(uint8_t *raw_data, gyro_data_t *gyro) {
    int16_t raw_x = (int16_t)((raw_data[1] << 8) | raw_data[0]);
    int16_t raw_y = (int16_t)((raw_data[3] << 8) | raw_data[2]);
    int16_t raw_z = (int16_t)((raw_data[5] << 8) | raw_data[4]);
    
    // Scale factor: ±2000dps / 32768 LSB = 2000.0/32768.0
    gyro->x = raw_x * 2000.0f / 32768.0f;
    gyro->y = raw_y * 2000.0f / 32768.0f;
    gyro->z = raw_z * 2000.0f / 32768.0f;
}

// Convert raw temperature data to Celsius (from Arduino library)
static void convert_temp_data(uint8_t *raw_data, temp_data_t *temp) {
    int16_t raw_temp = (int16_t)((raw_data[1] << 8) | raw_data[0]);
    
    // Temperature conversion formula from Arduino LSM6DSOX library:
    // temperature_deg = (raw_temp / 256.0) + 25.0
    temp->temperature_celsius = (float)raw_temp / 256.0f + 25.0f;
    
    // Debug: Print raw values for calibration
    static int debug_count = 0;
    if (debug_count++ % 50 == 0) {  // Print every 50th reading
        ESP_LOGI(TAG, "TEMP DEBUG: Raw=0x%04X (%d), Converted=%.1f°C", 
                 (uint16_t)raw_temp, raw_temp, temp->temperature_celsius);
    }
}

static esp_err_t init_spi_bus(void) {
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,  // Small transfers for register I/O
        .flags = 0,
        .intr_flags = 0
    };

    esp_err_t ret = spi_bus_initialize(SPI_HOST, &bus_cfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize SPI bus: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "SPI bus initialized on pins: SCLK=%d, MOSI=%d, MISO=%d, CS=%d",
             PIN_SCLK, PIN_MOSI, PIN_MISO, PIN_CS);
    return ESP_OK;
}

static bool init_lsm6dsox(void) {
    // Try 5 MHz first (matching Arduino library)
    esp_err_t ret = lsm6dsox_add_device(SPI_HOST, PIN_CS, 5000000, &spi_device);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add LSM6DSOX SPI device: %s", esp_err_to_name(ret));
        return false;
    }

    // Check WHO_AM_I register first
    uint8_t who_am_i;
    if (lsm6dsox_read_reg(spi_device, 0x0F, &who_am_i) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I register");
        return false;
    }

    if (who_am_i == 0x6C || who_am_i == 0x69) {
        ESP_LOGI(TAG, "LSM6DSOX detected, WHO_AM_I=0x%02X ✓", who_am_i);
        
        // Try recovery/initialization sequence
        if (lsm6dsox_recovery_attempt(spi_device)) {
            ESP_LOGI(TAG, "LSM6DSOX initialization successful 🎉");
            return true;
        } else {
            ESP_LOGE(TAG, "LSM6DSOX recovery attempt failed");
        }
    } else {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X (expected 0x6C) 💀", who_am_i);
        ESP_LOGE(TAG, "Check wiring: SCLK->%d, MOSI->%d, MISO->%d, CS->%d", 
                 PIN_SCLK, PIN_MOSI, PIN_MISO, PIN_CS);
        ESP_LOGE(TAG, "Ensure CS idle HIGH, proper power supply, and SPI mode 3");
    }

    return false;
}

static bool debug_and_recover(void) {
    ESP_LOGE(TAG, "LSM6DSOX initialization failed, entering debug mode...");
    
    // Debug probe at 1 MHz (safer speed)
    spi_bus_remove_device(spi_device);
    if (lsm6dsox_add_device(SPI_HOST, PIN_CS, 1000000, &spi_device) == ESP_OK) {
        ESP_LOGI(TAG, "Debug probe @ 1 MHz, SPI mode 3:");
        lsm6dsox_dump_regs(spi_device);
        
        uint8_t who;
        lsm6dsox_read_reg(spi_device, 0x0F, &who);
        if (who != 0x6C && who != 0x69) {
            ESP_LOGE(TAG, "Hardware issue detected. Check connections and power.");
            return false;
        }
        
        // Try recovery at 1 MHz
        ESP_LOGI(TAG, "Attempting recovery at 1 MHz...");
        if (lsm6dsox_recovery_attempt(spi_device)) {
            ESP_LOGI(TAG, "Recovery successful at 1 MHz 🎯");
            return true;
        } else {
            ESP_LOGE(TAG, "Recovery failed even at 1 MHz");
            return false;
        }
    }
    return false;
}

// Public API functions
esp_err_t accelerometer_init(void) {
    ESP_LOGI(TAG, "Initializing accelerometer module...");

    // Initialize SPI bus
    esp_err_t ret = init_spi_bus();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus initialization failed");
        return ret;
    }

    // Initialize LSM6DSOX with debug probing
    if (!init_lsm6dsox()) {
        if (!debug_and_recover()) {
            return ESP_FAIL;
        }
    }

    ESP_LOGI(TAG, "Accelerometer module initialized successfully");
    return ESP_OK;
}

bool accelerometer_data_available(void) {
    uint8_t status;
    if (lsm6dsox_read_reg(spi_device, LSM6DSOX_STATUS_REG, &status) == ESP_OK) {
        return (status & 0x01) != 0;  // Bit 0 = accelerometer data ready
    }
    return false;
}

bool gyroscope_data_available(void) {
    uint8_t status;
    if (lsm6dsox_read_reg(spi_device, LSM6DSOX_STATUS_REG, &status) == ESP_OK) {
        return (status & 0x02) != 0;  // Bit 1 = gyroscope data ready
    }
    return false;
}

bool temperature_data_available(void) {
    uint8_t status;
    if (lsm6dsox_read_reg(spi_device, LSM6DSOX_STATUS_REG, &status) == ESP_OK) {
        return (status & 0x04) != 0;  // Bit 2 = temperature data ready
    }
    return false;
}

esp_err_t accelerometer_read(accel_data_t *data) {
    if (!data) return ESP_ERR_INVALID_ARG;
    
    uint8_t raw_data[6];
    if (lsm6dsox_read_multi(spi_device, LSM6DSOX_OUTX_L_XL, raw_data, 6) == ESP_OK) {
        convert_accel_data(raw_data, data);
        // Update cache
        if (accel_lock) {
            if (xSemaphoreTake(accel_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                latest_accel = *data;
                xSemaphoreGive(accel_lock);
            }
        }
        return ESP_OK;
    }
    return ESP_FAIL;
}

esp_err_t gyroscope_read(gyro_data_t *data) {
    if (!data) return ESP_ERR_INVALID_ARG;
    
    uint8_t raw_data[6];
    if (lsm6dsox_read_multi(spi_device, LSM6DSOX_OUTX_L_G, raw_data, 6) == ESP_OK) {
        convert_gyro_data(raw_data, data);
        if (accel_lock) {
            if (xSemaphoreTake(accel_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                latest_gyro = *data;
                xSemaphoreGive(accel_lock);
            }
        }
        return ESP_OK;
    }
    return ESP_FAIL;
}

esp_err_t accelerometer_get_latest(accel_data_t *out_accel) {
    if (!out_accel) return ESP_ERR_INVALID_ARG;
    if (!accel_lock) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(accel_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        *out_accel = latest_accel;
        xSemaphoreGive(accel_lock);
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t gyroscope_get_latest(gyro_data_t *out_gyro) {
    if (!out_gyro) return ESP_ERR_INVALID_ARG;
    if (!accel_lock) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(accel_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        *out_gyro = latest_gyro;
        xSemaphoreGive(accel_lock);
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t temperature_read(temp_data_t *data) {
    if (!data) return ESP_ERR_INVALID_ARG;
    
    uint8_t raw_data[2];  // Temperature is 16-bit (2 bytes)
    if (lsm6dsox_read_multi(spi_device, LSM6DSOX_OUT_TEMP_L, raw_data, 2) == ESP_OK) {
        convert_temp_data(raw_data, data);
        return ESP_OK;
    }
    return ESP_FAIL;
}

void accelerometer_task(void *pvParameters) {
    ESP_LOGI(TAG, "Starting sensor data streaming task...");
    ESP_LOGI(TAG, "📋 Commands: 'a'=accel, 'g'=gyro, 't'=temp, 'all'=all, 'off'=disable");
    
    TickType_t last_print = 0;
    accel_data_t accel;
    gyro_data_t gyro;
    temp_data_t temp;
    // Initialize lock
    accel_lock = xSemaphoreCreateMutex();
    if (!accel_lock) {
        ESP_LOGE(TAG, "Failed to create accel_lock mutex");
    }
    
    while (1) {
        // Only print if debug mode is enabled and interval has passed
        TickType_t now = xTaskGetTickCount();
        if (debug_mode_enabled && (now - last_print) >= pdMS_TO_TICKS(2000)) {  // 2 second interval
            last_print = now;
            
            bool printed_something = false;

            // Check if accelerometer data is ready and read it
            if (print_accel && accelerometer_data_available() && accelerometer_read(&accel) == ESP_OK) {
                printf("Acc [g]:    %.3f  %.3f  %.3f\n", accel.x, accel.y, accel.z);
                printed_something = true;
            }

            // Check if gyroscope data is ready and read it
            if (print_gyro && gyroscope_data_available() && gyroscope_read(&gyro) == ESP_OK) {
                printf("Gyro [dps]: %.2f  %.2f  %.2f\n", gyro.x, gyro.y, gyro.z);
                printed_something = true;
            }

            // Check if temperature data is ready and read it
            if (print_temp && temperature_data_available() && temperature_read(&temp) == ESP_OK) {
                printf("Temp [°C]:  %.1f\n", temp.temperature_celsius);
                printed_something = true;
            }

            if (printed_something) {
                printf("\n");  // Add spacing after each group
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));  // Reduced polling frequency to 10Hz
    }
}

void accelerometer_start_task(void) {
    xTaskCreate(
        accelerometer_task,
        "accelerometer_task",
        4096,
        NULL,
        5,
        NULL
    );
}

// Command control functions
void accelerometer_set_debug_mode(bool enabled) {
    debug_mode_enabled = enabled;
    if (enabled) {
        ESP_LOGI(TAG, "🔍 Debug mode ENABLED - sensor data will be printed");
    } else {
        ESP_LOGI(TAG, "🔇 Debug mode DISABLED - sensor data printing stopped");
    }
}

void accelerometer_print_all_data(void) {
    print_accel = true;
    print_gyro = true;
    print_temp = true;
    debug_mode_enabled = true;
    ESP_LOGI(TAG, "📊 All sensor data enabled: Accel ✓ Gyro ✓ Temp ✓");
}

void accelerometer_print_accel_only(void) {
    print_accel = true;
    print_gyro = false;
    print_temp = false;
    debug_mode_enabled = true;
    ESP_LOGI(TAG, "📊 Accelerometer data only: Accel ✓ Gyro ✗ Temp ✗");
}

void accelerometer_print_gyro_only(void) {
    print_accel = false;
    print_gyro = true;
    print_temp = false;
    debug_mode_enabled = true;
    ESP_LOGI(TAG, "📊 Gyroscope data only: Accel ✗ Gyro ✓ Temp ✗");
}

void accelerometer_print_temp_only(void) {
    print_accel = false;
    print_gyro = false;
    print_temp = true;
    debug_mode_enabled = true;
    ESP_LOGI(TAG, "📊 Temperature data only: Accel ✗ Gyro ✗ Temp ✓");
}

// LSM6DSOX SPI functions (moved from lsm6dsox_spi.c)

// LSM6DSOX Register definitions (from Arduino library)
#define LSM6DSOX_WHO_AM_I_REG       0x0F
#define LSM6DSOX_CTRL1_XL           0x10
#define LSM6DSOX_CTRL2_G            0x11
#define LSM6DSOX_CTRL3_C            0x12
#define LSM6DSOX_CTRL6_C            0x15
#define LSM6DSOX_CTRL7_G            0x16
#define LSM6DSOX_CTRL8_XL           0x17
#define LSM6DSOX_STATUS_REG         0x1E
#define LSM6DSOX_OUT_TEMP_L         0x20
#define LSM6DSOX_OUT_TEMP_H         0x21
#define LSM6DSOX_OUTX_L_G           0x22
#define LSM6DSOX_OUTX_H_G           0x23
#define LSM6DSOX_OUTY_L_G           0x24
#define LSM6DSOX_OUTY_H_G           0x25
#define LSM6DSOX_OUTZ_L_G           0x26
#define LSM6DSOX_OUTZ_H_G           0x27
#define LSM6DSOX_OUTX_L_XL          0x28
#define LSM6DSOX_OUTX_H_XL          0x29
#define LSM6DSOX_OUTY_L_XL          0x2A
#define LSM6DSOX_OUTY_H_XL          0x2B
#define LSM6DSOX_OUTZ_L_XL          0x2C
#define LSM6DSOX_OUTZ_H_XL          0x2D

esp_err_t lsm6dsox_add_device(spi_host_device_t host, int cs_gpio, int clock_hz,
                              spi_device_handle_t *out_handle) {
    spi_device_interface_config_t dev_cfg = {
        .command_bits = 0,
        .address_bits = 0,
        .dummy_bits = 0,
        .mode = 3,                    // SPI mode 3 (CPOL=1, CPHA=1)
        .duty_cycle_pos = 128,        // 50% duty cycle
        .cs_ena_pretrans = 0,
        .cs_ena_posttrans = 0,
        .clock_speed_hz = clock_hz,
        .input_delay_ns = 0,
        .spics_io_num = cs_gpio,
        .flags = 0,
        .queue_size = 1,
        .pre_cb = NULL,
        .post_cb = NULL,
    };

    return spi_bus_add_device(host, &dev_cfg, out_handle);
}

esp_err_t lsm6dsox_read_reg(spi_device_handle_t dev, uint8_t reg, uint8_t *out_val) {
    if (!dev || !out_val) return ESP_ERR_INVALID_ARG;

    spi_transaction_t trans = {
        .flags = 0,
        .cmd = 0,
        .addr = 0,
        .length = 16,  // 8 bits command + 8 bits data
        .rxlength = 16,
        .user = NULL,
    };

    uint8_t tx_data[2] = {reg | 0x80, 0x00};  // Read bit set, dummy byte
    uint8_t rx_data[2];

    trans.tx_buffer = tx_data;
    trans.rx_buffer = rx_data;

    esp_err_t ret = spi_device_transmit(dev, &trans);
    if (ret == ESP_OK) {
        *out_val = rx_data[1];  // Second byte contains the register value
    }

    return ret;
}

esp_err_t lsm6dsox_write_reg(spi_device_handle_t dev, uint8_t reg, uint8_t val) {
    if (!dev) return ESP_ERR_INVALID_ARG;

    spi_transaction_t trans = {
        .flags = 0,
        .cmd = 0,
        .addr = 0,
        .length = 16,  // 8 bits command + 8 bits data
        .rxlength = 0,
        .user = NULL,
    };

    uint8_t tx_data[2] = {reg & 0x7F, val};  // Write bit clear

    trans.tx_buffer = tx_data;

    return spi_device_transmit(dev, &trans);
}

esp_err_t lsm6dsox_read_multi(spi_device_handle_t dev, uint8_t start_reg, uint8_t *buf, size_t len) {
    if (!dev || !buf || len == 0) return ESP_ERR_INVALID_ARG;

    // Allocate buffer for SPI transaction (1 byte for register + len bytes for data)
    uint8_t *tx_buf = (uint8_t*)malloc(len + 1);
    if (!tx_buf) return ESP_ERR_NO_MEM;

    // Prepare transmit buffer
    tx_buf[0] = start_reg | 0x80;  // Read bit set, auto-increment enabled
    memset(tx_buf + 1, 0x00, len); // Fill with dummy data

    spi_transaction_t trans = {
        .flags = 0,
        .cmd = 0,
        .addr = 0,
        .length = (len + 1) * 8,  // Total bits
        .rxlength = (len + 1) * 8,
        .user = NULL,
    };

    trans.tx_buffer = tx_buf;
    trans.rx_buffer = tx_buf;  // Use same buffer for RX

    esp_err_t ret = spi_device_transmit(dev, &trans);
    if (ret == ESP_OK) {
        // Shift data left by 1 byte (remove the echoed register address)
        memmove(buf, tx_buf + 1, len);
    }

    free(tx_buf);
    return ret;
}

void lsm6dsox_dump_regs(spi_device_handle_t dev) {
    uint8_t who, ctrl1, ctrl2, ctrl3, status;

    lsm6dsox_read_reg(dev, LSM6DSOX_WHO_AM_I_REG, &who);
    lsm6dsox_read_reg(dev, LSM6DSOX_CTRL1_XL, &ctrl1);
    lsm6dsox_read_reg(dev, LSM6DSOX_CTRL2_G, &ctrl2);
    lsm6dsox_read_reg(dev, LSM6DSOX_CTRL3_C, &ctrl3);
    lsm6dsox_read_reg(dev, LSM6DSOX_STATUS_REG, &status);

    ESP_LOGI(TAG, "WHO_AM_I=0x%02X (expect 0x6C)", who);
    ESP_LOGI(TAG, "CTRL1_XL=0x%02X  CTRL2_G=0x%02X  CTRL3_C=0x%02X  STATUS=0x%02X",
             ctrl1, ctrl2, ctrl3, status);
}

bool lsm6dsox_recovery_attempt(spi_device_handle_t dev) {
    // Make sure IF_INC + BDU are set (CTRL3_C bit2 + bit6)
    uint8_t ctrl3;
    if (lsm6dsox_read_reg(dev, LSM6DSOX_CTRL3_C, &ctrl3) != ESP_OK) {
        return false;
    }

    uint8_t want = ctrl3 | 0x44;  // Set IF_INC (bit 2) and BDU (bit 6)
    if (ctrl3 != want) {
        lsm6dsox_write_reg(dev, LSM6DSOX_CTRL3_C, want);
    }

    // Set configuration registers similar to Arduino library begin()
    lsm6dsox_write_reg(dev, LSM6DSOX_CTRL2_G, 0x4C);   // Gyro: ODR=104 Hz, 2000 dps
    lsm6dsox_write_reg(dev, LSM6DSOX_CTRL1_XL, 0x4A);  // Accel: ODR=104 Hz, ±4g
    lsm6dsox_write_reg(dev, LSM6DSOX_CTRL7_G, 0x00);   // Gyro: HP mode
    lsm6dsox_write_reg(dev, LSM6DSOX_CTRL8_XL, 0x09);  // Accel: ODR/4 LPF

    // Verify WHO_AM_I after configuration
    uint8_t who;
    if (lsm6dsox_read_reg(dev, LSM6DSOX_WHO_AM_I_REG, &who) != ESP_OK) {
        return false;
    }

    return (who == 0x6C || who == 0x69);  // Both values are valid per Arduino lib
}
