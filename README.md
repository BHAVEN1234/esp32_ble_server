# ESP32 BLE GPS Navigation System

A comprehensive ESP32-based navigation system that combines GPS positioning, compass heading, and Bluetooth Low Energy (BLE) communication for real-time location tracking and direction guidance.

## Features

### Core Navigation
- **Multi-source heading detection**: Compass (HMC5883), GPS movement tracking, and destination bearing
- **Smart servo control**: Physical servo pointer that follows your heading direction
- **OLED display**: Real-time status on 128x64 OLED screen
- **Audio/Visual feedback**: RGB LED and buzzer provide directional cues

### BLE Communication
- **React Native integration**: Receives destination coordinates via BLE
- **Base64 encoded transmission**: Secure coordinate transfer
- **Chunked data handling**: Supports large coordinate payloads
- **Auto-reconnection**: Robust BLE connection management

### Advanced GPS Features
- **Multi-baud rate detection**: Automatically detects GPS module communication speed
- **Comprehensive diagnostics**: Detailed GPS troubleshooting and status reporting  
- **Movement detection**: Uses GPS speed to determine when to switch heading sources
- **Distance/bearing calculation**: Haversine formula for accurate navigation

## Hardware Requirements

### ESP32 Board
- ESP32-S3 DevKit-C-1 (or compatible)
- At least 4MB flash memory

### Sensors & Modules
- **GPS Module**: Any NMEA-compatible GPS (tested with common UART GPS modules)
- **Compass**: HMC5883 3-axis magnetometer
- **Display**: 128x64 OLED display (SSD1306 compatible)
- **Servo**: Standard 180° servo motor
- **RGB LED**: Common cathode RGB LED
- **Buzzer**: Passive piezo buzzer

## Pin Configuration

| Component | ESP32-S3 Pin | Description |
|-----------|--------------|-------------|
| GPS TX | GPIO 46 (RXD2) | GPS data input |
| GPS RX | GPIO 45 (TXD2) | GPS command output |
| OLED SDA | GPIO 17 | Display data |
| OLED SCL | GPIO 18 | Display clock |
| OLED Reset | GPIO 21 | Display reset |
| Compass SDA | GPIO 41 | Compass data |
| Compass SCL | GPIO 42 | Compass clock |
| Servo Signal | GPIO 1 | Servo control |
| Red LED | GPIO 3 | RGB red channel |
| Green LED | GPIO 2 | RGB green channel |
| Blue LED | GPIO 5 | RGB blue channel |
| Buzzer | GPIO 4 | Audio feedback |

## Software Dependencies

### PlatformIO Libraries
```ini
lib_deps =
  madhephaestus/ESP32Servo@0.13.0
  olikraus/U8g2@^2.34.22
  mikalhart/TinyGPSPlus@^1.0.3
  adafruit/Adafruit HMC5883 Unified@^1.2.0
  adafruit/Adafruit Unified Sensor@^1.1.14
```

### Build Configuration
- **Platform**: Espressif ESP32
- **Board**: ESP32-S3-DevKitC-1
- **Framework**: Arduino
- **C++ Standard**: C++17
- **Debug Level**: Level 3

## Installation & Setup

### 1. Hardware Assembly
1. Connect GPS module to power and serial pins (46/45)
2. Wire I2C devices (OLED to 17/18, Compass to 41/42) 
3. Connect servo to GPIO 1 with appropriate power supply
4. Wire RGB LED with current limiting resistors
5. Connect buzzer to GPIO 4

### 2. Software Installation
```bash
# Clone the repository
git clone [repository-url]
cd esp32_ble_server

# Install PlatformIO dependencies
pio lib install

# Build and upload
pio run --target upload

# Monitor serial output  
pio device monitor
```

### 3. Configuration
- **Magnetic Declination**: Update `COMPASS_DECLINATION` for your location
- **Servo Offset**: Adjust `SERVO_CENTER_OFFSET` if servo center isn't 90°
- **Smoothing**: Modify `HEADING_SMOOTHING_FACTOR` for compass responsiveness

## BLE Protocol

### Service & Characteristics
- **Service UUID**: `12345678-1234-1234-1234-1234567890ab`
- **Characteristic UUID**: `abcd1234-abcd-1234-abcd-1234567890ab`
- **Device Name**: `LoRaV32`

### Data Format
Coordinates are sent as Base64 encoded strings:
```
Original: "SRC:lat1,lng1 DST:lat2,lng2"
Encoded: [Base64 string]
```

### React Native Integration
```javascript
// Example coordinate sending
const coordinates = "SRC:37.7749,-122.4194 DST:40.7128,-74.0060";
const encoded = btoa(coordinates);
await characteristic.writeValue(encoded);
```

## Operation Modes

### 1. Compass Mode
Uses HMC5883 magnetometer for accurate heading detection. Ideal for stationary or slow-moving scenarios.

### 2. GPS Tracking Mode  
Uses GPS movement vectors when speed > 1 km/h. Provides accurate heading during navigation.

### 3. Destination Navigation Mode
When coordinates are received via BLE, the system calculates bearing and distance to destination, overriding other heading sources.

### 4. Fallback Mode
If compass fails, system operates in GPS-only mode with comprehensive diagnostics.

## Troubleshooting

### GPS Issues
- **No GPS data**: Check wiring, try different baud rates (4800-115200)
- **No satellite fix**: Move outdoors, wait 15+ minutes for cold start
- **Intermittent data**: Verify stable power supply

### Compass Problems  
- **Compass not detected**: Check I2C connections, verify 3.3V power
- **Erratic readings**: Calibrate by rotating device, check for magnetic interference

### BLE Connection
- **Can't connect**: Ensure device name "LoRaV32" appears in BLE scan
- **Data corruption**: Check MTU settings, verify Base64 encoding

### Display Issues
- **Blank screen**: Check I2C wiring, verify OLED address (0x3C/0x3D)
- **Garbled text**: Confirm correct font selection and buffer management

## File Structure

```
esp32_ble_server/
├── src/
│   ├── main.cpp          # Main application code
│   └── base64.h          # Base64 encoding/decoding utilities
├── include/              # Header files directory  
├── lib/                  # Private libraries
├── test/                 # Unit tests
└── platformio.ini        # Build configuration
```

## Key Functions

### Navigation Core
- `displayFullInfo()`: Main display and processing loop
- `setServoForHeading()`: Controls servo based on heading
- `calculateBearing()`: Computes bearing to destination
- `calculateDistance()`: Haversine distance calculation

### GPS Processing
- `updateMovementHeading()`: GPS-based heading calculation
- `testGPSCommunication()`: Diagnostic GPS testing
- `normalizeHeading()`: Heading angle normalization

### BLE Communication  
- `MyCallbacks::onWrite()`: Handles incoming BLE data
- `processCoordinates()`: Parses and stores destination coordinates
- `clearBuffer()`: Manages BLE data buffer

## Performance Specifications

- **GPS Update Rate**: ~1Hz (module dependent)
- **Compass Update Rate**: 2Hz with smoothing
- **Servo Response**: <2° dead zone for stability
- **BLE Range**: ~10-100m (environment dependent)
- **Power Consumption**: ~200-300mA @ 5V (GPS dependent)

## Contributing

1. Fork the repository
2. Create a feature branch
3. Follow existing code style and documentation standards
4. Test thoroughly with actual hardware
5. Submit pull request with detailed description

## License

This project is open source. See LICENSE file for details.

## Support

For issues and questions:
1. Check the troubleshooting section
2. Review serial monitor output for diagnostics  
3. Open an issue with hardware details and error logs

---

**Note**: This system is designed for educational and hobbyist use. For safety-critical navigation applications, use professional GPS equipment with appropriate certifications.