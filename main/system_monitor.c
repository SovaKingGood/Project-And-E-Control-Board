#include "system_monitor.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "accelerometer.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "SYSTEM_MONITOR";

void system_monitor_init(void) {
    ESP_LOGI(TAG, "Initializing system monitor...");
}

void system_monitor_print_psram_info(void) {
    ESP_LOGI(TAG, "🧠 PSRAM Information:");
    
    // Check if PSRAM is available
    if (esp_psram_is_initialized()) {
        ESP_LOGI(TAG, "✅ PSRAM is initialized and available!");
        
        // Get PSRAM size
        size_t psram_size = esp_psram_get_size();
        ESP_LOGI(TAG, "📏 PSRAM Total Size: %zu bytes (%.2f MB)", 
                 psram_size, psram_size / (1024.0 * 1024.0));
        
        // Get heap information
        multi_heap_info_t heap_info;
        heap_caps_get_info(&heap_info, MALLOC_CAP_SPIRAM);
        
        ESP_LOGI(TAG, "📊 PSRAM Heap Info:");
        ESP_LOGI(TAG, "  • Total Free: %zu bytes (%.2f MB)", 
                 heap_info.total_free_bytes, heap_info.total_free_bytes / (1024.0 * 1024.0));
        ESP_LOGI(TAG, "  • Total Allocated: %zu bytes (%.2f MB)", 
                 heap_info.total_allocated_bytes, heap_info.total_allocated_bytes / (1024.0 * 1024.0));
        ESP_LOGI(TAG, "  • Largest Free Block: %zu bytes (%.2f KB)", 
                 heap_info.largest_free_block, heap_info.largest_free_block / 1024.0);
        ESP_LOGI(TAG, "  • Minimum Free Ever: %zu bytes (%.2f KB)", 
                 heap_info.minimum_free_bytes, heap_info.minimum_free_bytes / 1024.0);
        
    } else {
        ESP_LOGW(TAG, "❌ PSRAM is NOT initialized or not available");
    }
}

void system_monitor_test_psram_allocation(void) {
    ESP_LOGI(TAG, "🧪 Testing PSRAM Allocation:");
    
    // Test different allocation sizes
    size_t test_sizes[] = {1024, 64*1024, 512*1024, 1024*1024, 4*1024*1024}; // 1KB to 4MB
    int num_tests = sizeof(test_sizes) / sizeof(test_sizes[0]);
    
    for (int i = 0; i < num_tests; i++) {
        size_t size = test_sizes[i];
        
        // Try to allocate in PSRAM
        void *psram_ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
        if (psram_ptr != NULL) {
            ESP_LOGI(TAG, "✅ PSRAM allocation successful: %zu bytes (%.2f KB)", 
                     size, size / 1024.0);
            
            // Test write/read to verify it works
            memset(psram_ptr, 0xAA, size);
            bool test_passed = true;
            uint8_t *byte_ptr = (uint8_t*)psram_ptr;
            
            // Check first and last few bytes
            for (int j = 0; j < 10 && j < size; j++) {
                if (byte_ptr[j] != 0xAA || byte_ptr[size-1-j] != 0xAA) {
                    test_passed = false;
                    break;
                }
            }
            
            if (test_passed) {
                ESP_LOGI(TAG, "✅ PSRAM read/write test passed for %zu bytes", size);
            } else {
                ESP_LOGE(TAG, "❌ PSRAM read/write test FAILED for %zu bytes", size);
            }
            
            heap_caps_free(psram_ptr);
        } else {
            ESP_LOGW(TAG, "❌ PSRAM allocation failed for %zu bytes (%.2f KB)", 
                     size, size / 1024.0);
        }
    }
    
    system_monitor_show_psram_status();
}

void system_monitor_show_psram_status(void) {
    // Show final heap status
    ESP_LOGI(TAG, "📊 Final PSRAM status after tests:");
    size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t total_psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    ESP_LOGI(TAG, "  • Free: %zu bytes (%.2f MB)", free_psram, free_psram / (1024.0 * 1024.0));
    ESP_LOGI(TAG, "  • Total: %zu bytes (%.2f MB)", total_psram, total_psram / (1024.0 * 1024.0));
    ESP_LOGI(TAG, "  • Used: %zu bytes (%.2f MB)", 
             total_psram - free_psram, (total_psram - free_psram) / (1024.0 * 1024.0));
}

void system_monitor_print_system_stats(void) {
    ESP_LOGI(TAG, "=== System Statistics ===");
    
    // Temperature from LSM6DSOX accelerometer
    temp_data_t temp_data;
    if (temperature_data_available() && temperature_read(&temp_data) == ESP_OK) {
        ESP_LOGI(TAG, "🌡️  LSM6DSOX Temperature: %.1f°C", temp_data.temperature_celsius);
    } else {
        ESP_LOGW(TAG, "🌡️  LSM6DSOX Temperature: N/A (sensor not ready)");
    }
    
    // Memory Usage
    size_t free_heap = esp_get_free_heap_size();
    size_t min_free_heap = esp_get_minimum_free_heap_size();
    size_t total_heap = heap_caps_get_total_size(MALLOC_CAP_8BIT);
    
    ESP_LOGI(TAG, "💾 Internal RAM: %zu/%zu bytes free (%.1f%% used)", 
             free_heap, total_heap, ((float)(total_heap - free_heap) / total_heap) * 100.0f);
    ESP_LOGI(TAG, "📉 Min free heap: %zu bytes", min_free_heap);
    
    // PSRAM Usage
    if (esp_psram_is_initialized()) {
        size_t total_psram = esp_psram_get_size();
        size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        size_t used_psram = total_psram - free_psram;
        
        ESP_LOGI(TAG, "🚀 PSRAM: %zu/%zu bytes used (%.1f%% used)", 
                 used_psram, total_psram, ((float)used_psram / total_psram) * 100.0f);
    }
    
    // CPU Usage (approximate based on free heap changes)
    static size_t last_free_heap = 0;
    static uint32_t last_time = 0;
    uint32_t current_time = esp_timer_get_time() / 1000000; // Convert to seconds
    
    if (last_time > 0) {
        size_t heap_change = abs((int)(free_heap - last_free_heap));
        float cpu_usage = (heap_change > 1000) ? 85.0f : 45.0f; // Rough estimate
        ESP_LOGI(TAG, "⚡ CPU Usage: ~%.1f%% (estimated)", cpu_usage);
    }
    
    last_free_heap = free_heap;
    last_time = current_time;
    
    // Uptime
    uint32_t uptime_seconds = esp_timer_get_time() / 1000000; // Convert to seconds
    uint32_t hours = uptime_seconds / 3600;
    uint32_t minutes = (uptime_seconds % 3600) / 60;
    uint32_t seconds = uptime_seconds % 60;
    ESP_LOGI(TAG, "⏱️  Uptime: %02lu:%02lu:%02lu", hours, minutes, seconds);
}

void system_monitor_print_device_info(void) {
    uint8_t mac_addr[6];
    
    // Get WiFi MAC address
    esp_err_t ret = esp_read_mac(mac_addr, ESP_MAC_WIFI_STA);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "WiFi MAC: %02X:%02X:%02X:%02X:%02X:%02X", 
                 mac_addr[0], mac_addr[1], mac_addr[2], 
                 mac_addr[3], mac_addr[4], mac_addr[5]);
    }
    
    // Get Bluetooth MAC address
    ret = esp_read_mac(mac_addr, ESP_MAC_BT);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Bluetooth MAC: %02X:%02X:%02X:%02X:%02X:%02X", 
                 mac_addr[0], mac_addr[1], mac_addr[2], 
                 mac_addr[3], mac_addr[4], mac_addr[5]);
    }
    
    // Get Ethernet MAC address (if available)
    ret = esp_read_mac(mac_addr, ESP_MAC_ETH);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Ethernet MAC: %02X:%02X:%02X:%02X:%02X:%02X", 
                 mac_addr[0], mac_addr[1], mac_addr[2], 
                 mac_addr[3], mac_addr[4], mac_addr[5]);
    }
}
