# And-E Transmitter - ESP-IDF Port

ESP-IDF port of the Arduino LSM6DSOX accelerometer/gyroscope reader for ESP32-S3 WROOM with 8MB PSRAM and Flash.

## Hardware Configuration

### ESP32-S3 WROOM Pin Connections
```
LSM6DSOX  →  ESP32-S3 Pin
--------------------------
SCL/SCLK  →  GPIO 41
SDA/MOSI  →  GPIO 40  
SDO/MISO  →  GPIO 42
CS        →  GPIO 38
VDD       →  3.3V
GND       →  GND
```

### Requirements
- ESP32-S3 WROOM with 8MB PSRAM and Flash
- LSM6DSOX IMU sensor
- SPI connection (mode 3, up to 5MHz)
- Proper power supply and decoupling capacitors

## Software Setup

### Prerequisites
1. Install ESP-IDF v5.0 or later
2. Set up ESP-IDF environment:
   ```bash
   . $HOME/esp/esp-idf/export.sh  # Linux/macOS
   # OR
   %userprofile%\esp\esp-idf\export.bat  # Windows
   ```

### Building and Flashing

1. **Configure the project:**
   ```bash
   cd And-E_Transmitter
   idf.py set-target esp32s3
   idf.py menuconfig  # Optional: review/modify settings
   ```

2. **Build the project:**
   ```bash
   idf.py build
   ```

3. **Flash to device:**
   ```bash
   idf.py -p COMx flash monitor  # Windows
   idf.py -p /dev/ttyUSBx flash monitor  # Linux
   idf.py -p /dev/cu.usbserial-* flash monitor  # macOS
   ```

4. **Monitor output:**
   ```bash
   idf.py monitor  # If already flashed
   ```

## Features

### Robust Initialization
- **WHO_AM_I verification** (expects 0x6C or 0x69)
- **Multi-speed probing** (5MHz → 1MHz fallback)
- **Recovery sequence** for configuration issues
- **Detailed debug output** for troubleshooting

### Sensor Configuration
- **Accelerometer:** ±4g range, 104 Hz ODR
- **Gyroscope:** ±2000 dps range, 104 Hz ODR
- **SPI Mode 3** communication
- **Auto-scaling** to physical units (g, dps)

### Data Streaming
- **Real-time output** of acceleration and angular velocity
- **Status-based polling** (only read when data ready)
- **~20Hz display rate** (readable output)
- **Proper scaling** matching Arduino library

## Expected Output

### Successful Initialization
```
I (xxx) ANDE_TRANSMITTER: And-E Transmitter starting...
I (xxx) ANDE_TRANSMITTER: ESP32-S3 WROOM with 8MB PSRAM and Flash
I (xxx) ANDE_TRANSMITTER: SPI bus initialized on pins: SCLK=41, MOSI=40, MISO=42, CS=38
I (xxx) ANDE_TRANSMITTER: LSM6DSOX detected, WHO_AM_I=0x6C ✓
I (xxx) ANDE_TRANSMITTER: LSM6DSOX initialization successful 🎉
I (xxx) ANDE_TRANSMITTER: Starting sensor data streaming...

Acc [g]:    0.012  -0.045  0.987
Gyro [dps]: -0.15  0.23  -0.08

Acc [g]:    0.015  -0.042  0.991
Gyro [dps]: -0.18  0.19  -0.12
```

### Debug Mode (Connection Issues)
```
E (xxx) ANDE_TRANSMITTER: WHO_AM_I=0xFF (expected 0x6C) 💀
E (xxx) ANDE_TRANSMITTER: Check wiring: SCLK->41, MOSI->40, MISO->42, CS->38
I (xxx) ANDE_TRANSMITTER: Debug probe @ 1 MHz, SPI mode 3:
I (xxx) LSM6DSOX: WHO_AM_I=0xFF (expect 0x6C)
I (xxx) LSM6DSOX: CTRL1_XL=0xFF  CTRL2_G=0xFF  CTRL3_C=0xFF  STATUS=0xFF
```

## Troubleshooting

### WHO_AM_I Reads 0xFF or 0x00
- Check SPI wiring (SCLK, MOSI, MISO, CS)
- Verify power supply (3.3V, stable)
- Ensure CS is pulled HIGH when idle
- Check for proper ground connections

### WHO_AM_I Correct but Initialization Fails
- Verify SPI mode 3 compatibility
- Check for timing issues (try 1MHz speed)
- Ensure proper decoupling capacitors
- Verify SDO pin not strapped to ground

### No Data Updates
- Check STATUS register output in logs
- Verify sensor configuration registers
- Ensure proper SPI transaction timing
- Check for interrupt conflicts

## Project Structure

```
And-E_Transmitter/
├── CMakeLists.txt              # Main project CMake
├── sdkconfig.defaults          # ESP32-S3 configuration
├── README.md                   # This file
└── main/
    ├── CMakeLists.txt          # Component CMake
    ├── main.c                  # Main application
    ├── lsm6dsox_spi.h          # LSM6DSOX SPI interface
    └── lsm6dsox_spi.c          # SPI implementation
```

## License

Based on Arduino_LSM6DSOX library (LGPL 2.1) and ESP-IDF examples (Apache 2.0).

## Notes

- The implementation closely follows the Arduino library behavior
- SPI transactions use ESP-IDF's optimized SPI master driver
- Error handling includes comprehensive debug information
- Suitable for integration into larger IoT/sensor projects
