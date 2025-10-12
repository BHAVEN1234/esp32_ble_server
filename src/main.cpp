#include <Arduino.h>
#include <Wire.h>
#include <TinyGPS++.h>
#include <U8g2lib.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>
#include <LittleFS.h>
#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "base64.h"

// -------------------------
// Pin Definitions
// -------------------------
#define RXD2 46
#define TXD2 45

#define OLED_RESET 21
#define OLED_SDA 17
#define OLED_SCL 18

#define COMPASS_SDA 41
#define COMPASS_SCL 42

#define BUZZER_PIN 8
#define RED_LED_PIN    3
#define GREEN_LED_PIN  2
#define BLUE_LED_PIN   5

#define SERVO_PIN 1 

// BLE Configuration
#define SERVICE_UUID        "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "abcd1234-abcd-1234-abcd-1234567890ab"

// -------------------------
// Configuration Constants
// -------------------------
#define HEADING_SMOOTHING_FACTOR 0.1  
#define MIN_SERVO_CHANGE 2           
#define COMPASS_DECLINATION 0.0      
#define SERVO_CENTER_OFFSET 0        

// New constants for steering logic
#define TURN_DETECTION_THRESHOLD 3.0  // Degrees per update to detect turning
#define MAX_TURN_RATE 30.0            // Maximum turn rate to track
#define SERVO_TURN_MULTIPLIER 3.0     // Amplify turn rate for servo movement
#define SERVO_RETURN_SPEED 5.0        // Speed to return to center when not turning

// -------------------------
// Module Initialization
// -------------------------
U8G2_SSD1306_128X64_NONAME_F_SW_I2C display(U8G2_R0, OLED_SCL, OLED_SDA, OLED_RESET);
TinyGPSPlus gps;
HardwareSerial SerialGPS(2);
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);
File logFile;
Servo directionServo;

// -------------------------
// Global Variables
// -------------------------
float smoothedHeading = 0.0;
float lastServoPosition = 90.0;
unsigned long lastHeadingUpdate = 0;
bool compassCalibrated = false;

// Navigation variables
float previousLat = 0.0, previousLng = 0.0;
float movementHeading = 0.0;
unsigned long lastGPSUpdate = 0;
bool useGPSHeading = false;

// Destination coordinates from React Native app
float destinationLat = 0.0, destinationLng = 0.0;
bool hasDestination = false;
float distanceToDestination = 0.0;
float bearingToDestination = 0.0;

// New variables for steering logic
float previousHeading = 0.0;
float turnRate = 0.0;
float targetServoPosition = 90.0;
unsigned long lastTurnUpdate = 0;
bool isFirstHeading = true;

// BLE variables
std::string bleBuffer;
unsigned long lastChunkTime = 0;
const unsigned long TRANSMISSION_TIMEOUT = 10000;

// -------------------------
// Function Prototypes
// -------------------------
void displayFullInfo();
String getCardinalDirection(float heading);
void checkI2CDevices();
void setColor(int redValue, int greenValue, int blueValue);
void showDirectionFeedback(String direction);
void setServoBasedOnTurning(float currentHeading);
void logToFS(float lat, float lng, float heading, String direction);
void displayMessage(String msg, u8g2_uint_t pos);
float normalizeHeading(float heading);
float smoothHeading(float newHeading, float oldHeading);
void calibrateCompass();
float calculateGPSHeading(float lat1, float lng1, float lat2, float lng2);
void updateMovementHeading();
String getServoStatus(float servoPosition);
String getServoStatusShort(float servoPosition);
void testGPSCommunication();
float calculateDistance(float lat1, float lng1, float lat2, float lng2);
float calculateBearing(float lat1, float lng1, float lat2, float lng2);
void clearBuffer();
void checkTransmissionTimeout();
void processCoordinates(String srcCoords, String dstCoords);
float calculateHeadingDifference(float heading1, float heading2);

// -------------------------
// BLE Functions and Classes
// -------------------------
void clearBuffer() {
    bleBuffer.clear();
    lastChunkTime = 0;
    Serial.println("🧹 Buffer cleared and timer reset");
}

void checkTransmissionTimeout() {
    if (bleBuffer.length() > 0 && lastChunkTime > 0) {
        if (millis() - lastChunkTime > TRANSMISSION_TIMEOUT) {
            Serial.println("⏰ Transmission timeout - clearing incomplete buffer");
            clearBuffer();
        }
    }
}

void processCoordinates(String srcCoords, String dstCoords) {
    Serial.println("🎯 Processing coordinates for navigation:");
    Serial.println("  Source: " + srcCoords);
    Serial.println("  Destination: " + dstCoords);
    
    int commaIndex = dstCoords.indexOf(',');
    if (commaIndex > 0) {
        destinationLat = dstCoords.substring(0, commaIndex).toFloat();
        destinationLng = dstCoords.substring(commaIndex + 1).toFloat();
        hasDestination = true;
        
        Serial.println("📍 Destination set:");
        Serial.println("  Latitude: " + String(destinationLat, 6));
        Serial.println("  Longitude: " + String(destinationLng, 6));
        Serial.println("✅ Navigation target updated!");
        
        if (gps.location.isValid()) {
            float currentLat = gps.location.lat();
            float currentLng = gps.location.lng();
            distanceToDestination = calculateDistance(currentLat, currentLng, destinationLat, destinationLng);
            bearingToDestination = calculateBearing(currentLat, currentLng, destinationLat, destinationLng);
            
            Serial.println("🧭 Initial navigation data:");
            Serial.println("  Distance: " + String(distanceToDestination, 1) + " km");
            Serial.println("  Bearing: " + String(bearingToDestination, 1) + "°");
        }
    } else {
        Serial.println("❌ Invalid destination coordinate format");
    }
}

class MyCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) override {
        std::string value = pCharacteristic->getValue();
        if (value.empty()) return;

        lastChunkTime = millis();
        bleBuffer += value;

        Serial.print("📥 BLE chunk (");
        Serial.print(value.length());
        Serial.print(" bytes): ");
        Serial.println(value.c_str());
        Serial.print("📦 Buffer length: ");
        Serial.println(bleBuffer.length());

        if (bleBuffer.find('=') != std::string::npos) {
            Serial.println("📦 Base64 complete. Decoding coordinates...");
            Serial.print("📋 Full data: ");
            Serial.println(bleBuffer.c_str());

            String encoded = String(bleBuffer.c_str());
            int len = encoded.length();
            
            if (len > 0 && len < 512) {
                char decoded[256];
                int decodedLen = decode_base64((const unsigned char*)encoded.c_str(), len, (unsigned char*)decoded);
                
                if (decodedLen > 0) {
                    decoded[decodedLen] = '\0';

                    Serial.print("📝 Decoded coordinates (");
                    Serial.print(decodedLen);
                    Serial.print(" bytes): ");
                    Serial.println(decoded);

                    String payload = String(decoded);
                    int srcStart = payload.indexOf("SRC:");
                    int dstStart = payload.indexOf("DST:");

                    if (srcStart != -1 && dstStart != -1) {
                        String src = payload.substring(srcStart + 4, dstStart - 1);
                        String dst = payload.substring(dstStart + 4);
                        processCoordinates(src, dst);
                    } else {
                        Serial.println("⚠️ Invalid coordinate format received");
                        Serial.print("🔍 Raw payload: ");
                        Serial.println(payload);
                    }
                } else {
                    Serial.println("❌ Base64 decode failed");
                }
            } else {
                Serial.println("❌ Invalid data length");
            }

            clearBuffer();
            Serial.println("🔄 Ready for next coordinate transmission");
        }
    }
};

class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
        Serial.println("📶 React Native app connected");
        clearBuffer();
        Serial.println("🆕 Ready for coordinate transmission");
    }

    void onDisconnect(BLEServer* pServer) override {
        Serial.println("📴 React Native app disconnected");
        clearBuffer();
        Serial.println("🔄 Restarting BLE advertising...");
        
        delay(100);
        BLEDevice::startAdvertising();
        Serial.println("✅ BLE advertising restarted");
    }
};

void setup() {
    Serial.begin(115200);
    delay(2000);

    // Initialize GPS
    Serial.println("🚀 Initializing GPS Module...");
    SerialGPS.begin(9600, SERIAL_8N1, RXD2, TXD2);
    delay(1000);
    
    // Test for GPS activity
    int initialCount = 0;
    for (int i = 0; i < 100; i++) {
        if (SerialGPS.available()) {
            SerialGPS.read();
            initialCount++;
        }
        delay(50);
    }
    
    if (initialCount > 0) {
        Serial.println("✅ GPS module detected! (" + String(initialCount) + " chars)");
    } else {
        Serial.println("❌ No GPS communication detected");
    }

    Wire.begin(COMPASS_SDA, COMPASS_SCL);

    display.begin();
    display.setFont(u8g2_font_6x10_tr);
    displayMessage("Initializing...", 20);

    // Setup buzzer
    pinMode(BUZZER_PIN, OUTPUT);
    ledcSetup(0, 2000, 8);
    ledcAttachPin(BUZZER_PIN, 0);
    ledcWrite(0, 0);

    // Setup RGB LED
    pinMode(RED_LED_PIN, OUTPUT);
    pinMode(GREEN_LED_PIN, OUTPUT);
    pinMode(BLUE_LED_PIN, OUTPUT);
    setColor(0, 0, 0);

    // Setup servo
    directionServo.attach(SERVO_PIN);
    directionServo.write(90 + SERVO_CENTER_OFFSET);
    lastServoPosition = 90;
    targetServoPosition = 90;

    checkI2CDevices();

    if (!mag.begin()) {
        Serial.println("⚠️  Compass not detected! Running in GPS-only mode.");
        displayMessage("Compass Error!", 20);
        displayMessage("GPS-only mode", 35);
        delay(2000);
        compassCalibrated = false;
    } else {
        Serial.println("✅ Compass initialized successfully!");
        compassCalibrated = true;
    }

    if (!LittleFS.begin(true)) {
        Serial.println("LittleFS Mount Failed");
        displayMessage("FS Error!", 30);
        while (1);
    }

    // Initialize log file
    logFile = LittleFS.open("/log.txt", FILE_APPEND);
    if (logFile && logFile.size() == 0) {
        logFile.println("Timestamp,Latitude,Longitude,CompassHeading,GPSHeading,Direction,ServoPosition,TurnRate");
    }
    if (logFile) logFile.close();

    displayMessage("Rotate device", 20);
    displayMessage("for calibration", 35);
    delay(2000);
    
    // Initialize BLE Server
    Serial.println("🔵 Initializing BLE Server for React Native...");
    clearBuffer();
    esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    
    BLEDevice::init("LoRaV32");
    BLEDevice::setPower(ESP_PWR_LVL_P9);
    BLEDevice::setMTU(128);
    
    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());
    
    BLEService *pService = pServer->createService(SERVICE_UUID);
    
    BLECharacteristic *pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_WRITE | 
        BLECharacteristic::PROPERTY_WRITE_NR |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    
    pCharacteristic->setCallbacks(new MyCallbacks());
    pCharacteristic->addDescriptor(new BLE2902());
    
    pService->start();
    
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinInterval(32);
    pAdvertising->setMaxInterval(48);
    
    BLEAdvertisementData advertisementData;
    advertisementData.setName("LoRaV32");
    advertisementData.setCompleteServices(BLEUUID(SERVICE_UUID));
    pAdvertising->setAdvertisementData(advertisementData);
    
    BLEDevice::startAdvertising();

    displayMessage("System Ready", 30);
    Serial.println("=== GPS Compass Navigation System ===");
    Serial.println("🎯 Servo: Steering mode - follows your turning movements");
    Serial.println("📡 GPS: Waiting for signal...");
    Serial.println("🧭 Compass: " + String(compassCalibrated ? "Available" : "Not detected"));
    Serial.println("🔵 BLE: Ready for React Native");
    delay(1000);
}

void loop() {
    checkTransmissionTimeout();
    
    // Process GPS data
    bool newData = false;
    while (SerialGPS.available()) {
        char c = SerialGPS.read();
        
        if (gps.encode(c)) {
            newData = true;
            updateMovementHeading();
            
            if (hasDestination && gps.location.isValid()) {
                float currentLat = gps.location.lat();
                float currentLng = gps.location.lng();
                distanceToDestination = calculateDistance(currentLat, currentLng, destinationLat, destinationLng);
                bearingToDestination = calculateBearing(currentLat, currentLng, destinationLat, destinationLng);
            }
        }
    }

    displayFullInfo();
    delay(100);  // Faster update for responsive steering

    if (millis() > 20000 && gps.charsProcessed() < 50) {
        static unsigned long lastGPSTest = 0;
        if (millis() - lastGPSTest > 10000) {
            testGPSCommunication();
            lastGPSTest = millis();
        }
    }
}

// -------------------------
// Main Display and Processing Function
// -------------------------
void displayFullInfo() {
    display.clearBuffer();
    display.setFont(u8g2_font_4x6_tr);

    // GPS Processing
    float lat = 0.0, lng = 0.0;
    String gpsLine;
    if (gps.location.isValid()) {
        lat = gps.location.lat();
        lng = gps.location.lng();
        gpsLine = "GPS: " + String(lat, 6) + ", " + String(lng, 6);
    } else {
        if (gps.charsProcessed() > 0) {
            gpsLine = "GPS: " + String(gps.satellites.value()) + " sats, searching...";
        } else {
            gpsLine = "GPS: Module check...";
        }
    }

    // Compass Processing
    float rawHeading = 0.0;
    float activeHeading = 0.0;
    String headingSource = "None";
    
    if (compassCalibrated) {
        sensors_event_t event;
        mag.getEvent(&event);
        
        rawHeading = atan2(event.magnetic.y, event.magnetic.x) * 180.0 / PI;
        rawHeading = normalizeHeading(rawHeading + COMPASS_DECLINATION);
        
        smoothedHeading = smoothHeading(rawHeading, smoothedHeading);
        activeHeading = smoothedHeading;
        headingSource = "Compass";
    }
    
    // Choose heading source
    if (hasDestination && gps.location.isValid()) {
        // Keep original heading for turning detection
        // but show destination bearing for navigation
        headingSource = "To Destination";
    } else if (useGPSHeading && gps.location.isValid() && gps.speed.kmph() > 1.0) {
        activeHeading = movementHeading;
        headingSource = "GPS Track";
    } else if (!compassCalibrated && gps.location.isValid()) {
        activeHeading = movementHeading;
        headingSource = "GPS Only";
    }

    String direction = getCardinalDirection(activeHeading);
    String headingLine;
    
    if (headingSource == "None") {
        headingLine = "Heading: Waiting...";
    } else {
        headingLine = headingSource + ": " + String(activeHeading, 1) + "° (" + direction + ")";
    }
    
    // Speed and turn rate info
    String speedLine = "Spd: ";
    if (gps.speed.isValid()) {
        speedLine += String(gps.speed.kmph(), 1) + "km/h";
    } else {
        speedLine += "0";
    }
    speedLine += " Turn:" + String(turnRate, 1) + "°/s";

    // **CRITICAL: Update servo based on turning movement**
    if (headingSource != "None") {
        setServoBasedOnTurning(activeHeading);
    }
    
    String servoStatusShort = getServoStatusShort(lastServoPosition);
    
    // Display Information
    if (hasDestination) {
        String destLine = "DST: " + String(distanceToDestination, 1) + "km @ " + String(bearingToDestination, 0) + "°";
        display.drawStr(0, 10, gpsLine.c_str());
        display.drawStr(0, 25, destLine.c_str());
        display.drawStr(0, 40, headingLine.c_str());
        display.drawStr(0, 55, servoStatusShort.c_str());
    } else {
        display.drawStr(0, 10, gpsLine.c_str());
        display.drawStr(0, 25, headingLine.c_str());
        display.drawStr(0, 40, speedLine.c_str());
        display.drawStr(0, 55, servoStatusShort.c_str());
    }
    display.sendBuffer();

    // Serial Output
    Serial.println("=== Navigation Update ===");
    Serial.println(gpsLine);
    
    if (hasDestination) {
        Serial.println("🎯 Destination Navigation:");
        Serial.println("  Target: " + String(destinationLat, 6) + ", " + String(destinationLng, 6));
        Serial.println("  Distance: " + String(distanceToDestination, 3) + " km");
        Serial.println("  Bearing: " + String(bearingToDestination, 2) + "°");
    }
    
    Serial.println(headingLine);
    Serial.println("Turn Rate: " + String(turnRate, 2) + "°/sec");
    Serial.println(getServoStatus(lastServoPosition));
    Serial.println();

    // Audio/Visual Feedback
    if (headingSource != "None") {
        showDirectionFeedback(direction);
    }
    
    // Data Logging
    if (gps.location.isValid()) {
        logFile = LittleFS.open("/log.txt", FILE_APPEND);
        if (logFile) {
            String timestamp = String(millis());
            if (gps.time.isValid()) {
                timestamp = String(gps.time.hour()) + ":" + String(gps.time.minute()) + ":" + String(gps.time.second());
            }
            
            logFile.printf("%s,%.6f,%.6f,%.2f,%.2f,%s,%.1f,%.2f\n", 
                          timestamp.c_str(), lat, lng, smoothedHeading, movementHeading, 
                          direction.c_str(), lastServoPosition, turnRate);
            logFile.close();
        }
    }
}

// -------------------------
// NEW: Steering-Based Servo Control
// -------------------------
void setServoBasedOnTurning(float currentHeading) {
    unsigned long currentTime = millis();
    
    // Initialize on first reading
    if (isFirstHeading) {
        previousHeading = currentHeading;
        isFirstHeading = false;
        lastTurnUpdate = currentTime;
        return;
    }
    
    // Calculate time delta
    float timeDelta = (currentTime - lastTurnUpdate) / 1000.0; // Convert to seconds
    if (timeDelta < 0.05) return; // Skip if too soon (less than 50ms)
    
    // Calculate heading change (handle wrap-around)
    float headingChange = calculateHeadingDifference(currentHeading, previousHeading);
    
    // Calculate turn rate (degrees per second)
    turnRate = headingChange / timeDelta;
    
    // Limit turn rate to reasonable values
    turnRate = constrain(turnRate, -MAX_TURN_RATE, MAX_TURN_RATE);
    
    // Determine servo position based on turn rate
    if (abs(turnRate) > TURN_DETECTION_THRESHOLD) {
        // We're turning - move servo proportionally
        // Positive turn rate = turning right = servo should turn right
        // Negative turn rate = turning left = servo should turn left
        
        float servoOffset = turnRate * SERVO_TURN_MULTIPLIER;
        targetServoPosition = 90 + servoOffset;
        
        // Add some dynamic response based on turn intensity
        if (abs(turnRate) > 15) {
            // Sharp turn - increase response
            targetServoPosition = 90 + (servoOffset * 1.5);
        }
        
    } else {
        // Not turning significantly - gradually return to center
        if (targetServoPosition > 90) {
            targetServoPosition -= SERVO_RETURN_SPEED;
            if (targetServoPosition < 90) targetServoPosition = 90;
        } else if (targetServoPosition < 90) {
            targetServoPosition += SERVO_RETURN_SPEED;
            if (targetServoPosition > 90) targetServoPosition = 90;
        }
    }
    
    // Apply center offset and constrain
    targetServoPosition += SERVO_CENTER_OFFSET;
    targetServoPosition = constrain(targetServoPosition, 10, 170); // Keep servo in safe range
    
    // Apply smoothing to servo movement
    float servoChange = targetServoPosition - lastServoPosition;
    if (abs(servoChange) > 1.0) {
        float newPosition = lastServoPosition + (servoChange * 0.3); // Smooth factor
        
        // Only move if change is significant
        if (abs(newPosition - lastServoPosition) >= MIN_SERVO_CHANGE) {
            directionServo.write((int)newPosition);
            lastServoPosition = newPosition;
            
            // Debug output
            Serial.println("🎯 Steering Control:");
            Serial.println("  Turn Rate: " + String(turnRate, 1) + "°/s");
            Serial.println("  Servo: " + String(lastServoPosition, 1) + "°");
            if (turnRate > TURN_DETECTION_THRESHOLD) {
                Serial.println("  → Turning RIGHT");
            } else if (turnRate < -TURN_DETECTION_THRESHOLD) {
                Serial.println("  ← Turning LEFT");
            } else {
                Serial.println("  ═ Going STRAIGHT");
            }
        }
    }
    
    // Update for next iteration
    previousHeading = currentHeading;
    lastTurnUpdate = currentTime;
}

// -------------------------
// Helper function to calculate heading difference
// -------------------------
float calculateHeadingDifference(float heading1, float heading2) {
    float diff = heading1 - heading2;
    
    // Handle wrap-around (e.g., 359° to 1° should be +2°, not -358°)
    if (diff > 180.0) {
        diff -= 360.0;
    } else if (diff < -180.0) {
        diff += 360.0;
    }
    
    return diff;
}

// -------------------------
// GPS Heading Calculation
// -------------------------
void updateMovementHeading() {
    if (gps.location.isValid() && gps.location.age() < 1000) {
        float currentLat = gps.location.lat();
        float currentLng = gps.location.lng();
        
        if (previousLat != 0.0 && previousLng != 0.0) {
            float newMovementHeading = calculateGPSHeading(previousLat, previousLng, currentLat, currentLng);
            
            if (gps.speed.kmph() > 1.0) {
                movementHeading = newMovementHeading;
                useGPSHeading = true;
            }
        }
        
        previousLat = currentLat;
        previousLng = currentLng;
        lastGPSUpdate = millis();
    }
    
    if (millis() - lastGPSUpdate > 5000) {
        useGPSHeading = false;
    }
}

float calculateGPSHeading(float lat1, float lng1, float lat2, float lng2) {
    float dLng = (lng2 - lng1) * PI / 180.0;
    lat1 = lat1 * PI / 180.0;
    lat2 = lat2 * PI / 180.0;
    
    float y = sin(dLng) * cos(lat2);
    float x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLng);
    
    float heading = atan2(y, x) * 180.0 / PI;
    return normalizeHeading(heading);
}

// -------------------------
// Heading Processing Functions
// -------------------------
float normalizeHeading(float heading) {
    while (heading < 0) heading += 360.0;
    while (heading >= 360.0) heading -= 360.0;
    return heading;
}

float smoothHeading(float newHeading, float oldHeading) {
    float diff = newHeading - oldHeading;
    if (diff > 180.0) diff -= 360.0;
    if (diff < -180.0) diff += 360.0;
    
    float smoothed = oldHeading + (diff * HEADING_SMOOTHING_FACTOR);
    return normalizeHeading(smoothed);
}

// -------------------------
// Direction and Feedback Functions
// -------------------------
String getCardinalDirection(float heading) {
    if (heading >= 337.5 || heading < 22.5) return "N";
    if (heading >= 22.5 && heading < 67.5) return "NE";
    if (heading >= 67.5 && heading < 112.5) return "E";
    if (heading >= 112.5 && heading < 157.5) return "SE";
    if (heading >= 157.5 && heading < 202.5) return "S";
    if (heading >= 202.5 && heading < 247.5) return "SW";
    if (heading >= 247.5 && heading < 292.5) return "W";
    if (heading >= 292.5 && heading < 337.5) return "NW";
    return "Unknown";
}

void showDirectionFeedback(String direction) {
    setColor(0, 0, 0);
    
    if (direction == "N") {
        setColor(255, 0, 0);
        tone(BUZZER_PIN, 800, 100);
    } else if (direction == "NE") {
        setColor(255, 165, 0);
        tone(BUZZER_PIN, 850, 100);
    } else if (direction == "E") {
        setColor(255, 255, 0);
        tone(BUZZER_PIN, 900, 100);
    } else if (direction == "SE") {
        setColor(0, 255, 0);
        tone(BUZZER_PIN, 950, 100);
    } else if (direction == "S") {
        setColor(0, 255, 255);
        tone(BUZZER_PIN, 1000, 100);
    } else if (direction == "SW") {
        setColor(0, 0, 255);
        tone(BUZZER_PIN, 1050, 100);
    } else if (direction == "W") {
        setColor(138, 43, 226);
        tone(BUZZER_PIN, 1100, 100);
    } else if (direction == "NW") {
        setColor(255, 0, 255);
        tone(BUZZER_PIN, 1150, 100);
    }
    
    delay(150);
    setColor(0, 0, 0);
    noTone(BUZZER_PIN);
}

// -------------------------
// Helper Functions
// -------------------------
void setColor(int redValue, int greenValue, int blueValue) {
    analogWrite(RED_LED_PIN, redValue);
    analogWrite(GREEN_LED_PIN, greenValue);
    analogWrite(BLUE_LED_PIN, blueValue);
}

void logToFS(float lat, float lng, float heading, String direction) {
    logFile = LittleFS.open("/log.txt", FILE_APPEND);
    if (logFile) {
        String timestamp = "";
        if (gps.time.isValid()) {
            timestamp = String(gps.time.hour()) + ":" + String(gps.time.minute()) + ":" + String(gps.time.second());
        } else {
            timestamp = String(millis());
        }
        
        logFile.printf("%s,%.6f,%.6f,%.2f,%.2f,%s,%.1f,%.2f\n", 
                      timestamp.c_str(), lat, lng, heading, movementHeading, 
                      direction.c_str(), lastServoPosition, turnRate);
        logFile.close();
    }
}

void displayMessage(String msg, u8g2_uint_t pos) {
    display.clearBuffer();
    display.drawStr(0, pos, msg.c_str());
    display.sendBuffer();
}

void checkI2CDevices() {
    byte error, address;
    int devices = 0;
    
    Serial.println("\n🔍 Scanning I2C devices on compass bus (GPIO " + String(COMPASS_SDA) + "/" + String(COMPASS_SCL) + ")...");
    
    for (address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        error = Wire.endTransmission();
        if (error == 0) {
            Serial.print("✅ I2C device found at 0x");
            if (address < 16) Serial.print("0");
            Serial.print(address, HEX);
            
            if (address == 0x1E) Serial.print(" (HMC5883 Compass)");
            else if (address == 0x3C || address == 0x3D) Serial.print(" (OLED Display)");
            else if (address == 0x68) Serial.print(" (MPU6050/DS3231)");
            else if (address == 0x77) Serial.print(" (BMP180/BMP280)");
            
            Serial.println();
            devices++;
        } else if (error == 4) {
            Serial.print("⚠️  Unknown error at 0x");
            if (address < 16) Serial.print("0");
            Serial.println(address, HEX);
        }
    }
    
    Serial.println("I2C scan complete. " + String(devices) + " device(s) found.");
    
    if (devices == 0) {
        Serial.println("\n❌ No I2C devices found!");
        Serial.println("🔧 Troubleshooting steps:");
        Serial.println("1. Check wiring: VCC→3.3V, GND→GND, SDA→GPIO" + String(COMPASS_SDA) + ", SCL→GPIO" + String(COMPASS_SCL));
        Serial.println("2. Verify compass module power (should be 3.3V, NOT 5V)");
        Serial.println("3. Check for loose connections");
        Serial.println("4. Try different GPIO pins if current ones conflict");
        Serial.println("5. System will continue in GPS-only mode\n");
        
        displayMessage("No I2C devices!", 20);
        displayMessage("Check wiring", 35);
        displayMessage("GPS-only mode", 50);
        delay(3000);
    } else {
        Serial.println("✅ I2C devices detected successfully!\n");
    }
}

// -------------------------
// Servo Status Functions  
// -------------------------
String getServoStatus(float servoPosition) {
    const float CENTER_POSITION = 90.0;
    const float DEAD_ZONE = 5.0;
    
    float deviation = servoPosition - CENTER_POSITION;
    
    String status = "";
    
    if (abs(deviation) <= DEAD_ZONE) {
        status = "Servo: ═══●═══ CENTER (" + String(servoPosition, 0) + "°)";
    } else if (deviation > DEAD_ZONE) {
        float rightAmount = deviation;
        String arrow = (rightAmount > 30) ? "→→→" : (rightAmount > 15) ? "→→" : "→";
        status = "Servo: ═══●" + arrow + " RIGHT " + String(rightAmount, 0) + "° (" + String(servoPosition, 0) + "°)";
    } else {
        float leftAmount = abs(deviation);
        String arrow = (leftAmount > 30) ? "←←←" : (leftAmount > 15) ? "←←" : "←";
        status = "Servo: " + arrow + "●═══ LEFT " + String(leftAmount, 0) + "° (" + String(servoPosition, 0) + "°)";
    }
    
    return status;
}

String getServoStatusShort(float servoPosition) {
    const float CENTER_POSITION = 90.0;
    const float DEAD_ZONE = 5.0;
    
    float deviation = servoPosition - CENTER_POSITION;
    
    String status = "";
    
    if (abs(deviation) <= DEAD_ZONE) {
        status = "Servo: CENTER " + String(servoPosition, 0) + "°";
    } else if (deviation > DEAD_ZONE) {
        float rightAmount = deviation;
        status = "Servo: RIGHT " + String(rightAmount, 0) + "° (" + String(servoPosition, 0) + "°)";
    } else {
        float leftAmount = abs(deviation);
        status = "Servo: LEFT " + String(leftAmount, 0) + "° (" + String(servoPosition, 0) + "°)";
    }
    
    return status;
}

// -------------------------
// GPS Communication Test
// -------------------------
void testGPSCommunication() {
    Serial.println("\n🔧 GPS Communication Test:");
    
    while (SerialGPS.available()) {
        SerialGPS.read();
    }
    
    unsigned long startTime = millis();
    int rawCharCount = 0;
    String sampleData = "";
    int dollarSigns = 0;
    int newlines = 0;
    int commas = 0;
    
    while (millis() - startTime < 3000) {
        if (SerialGPS.available()) {
            char c = SerialGPS.read();
            rawCharCount++;
            if (sampleData.length() < 200) {
                sampleData += c;
            }
            if (c == '$') dollarSigns++;
            if (c == '\n') newlines++;
            if (c == ',') commas++;
        }
    }
    
    Serial.println("Raw characters in 3 seconds: " + String(rawCharCount));
    Serial.println("NMEA markers: $ signs=" + String(dollarSigns) + ", newlines=" + String(newlines) + ", commas=" + String(commas));
    
    if (rawCharCount == 0) {
        Serial.println("❌ NO GPS DATA - Check wiring!");
        Serial.println("🔧 Troubleshooting:");
        Serial.println("   1. Verify GPS VCC → 5V (or 3.3V depending on module)");
        Serial.println("   2. Verify GPS GND → GND");
        Serial.println("   3. Verify GPS TX → GPIO46 (RX2)");
        Serial.println("   4. Verify GPS RX → GPIO45 (TX2)");
    } else if (dollarSigns == 0) {
        Serial.println("⚠️  GPS data present but no NMEA sentences detected");
        Serial.println("Sample data (first 100 chars): " + sampleData.substring(0, 100));
        Serial.println("🔧 This suggests wrong baud rate - trying alternatives...");
        
        int testRates[] = {4800, 38400, 57600, 115200};
        for (int i = 0; i < 4; i++) {
            Serial.println("Testing " + String(testRates[i]) + " baud...");
            SerialGPS.end();
            delay(100);
            SerialGPS.begin(testRates[i], SERIAL_8N1, RXD2, TXD2);
            delay(1000);
            
            String testData = "";
            int testDollars = 0;
            unsigned long testStart = millis();
            while (millis() - testStart < 2000) {
                if (SerialGPS.available()) {
                    char c = SerialGPS.read();
                    if (testData.length() < 50) testData += c;
                    if (c == '$') testDollars++;
                }
            }
            
            if (testDollars > 0) {
                Serial.println("✅ Found NMEA data at " + String(testRates[i]) + " baud!");
                Serial.println("Sample: " + testData);
                Serial.println("Restart system to use this baud rate.");
                return;
            }
        }
        
        SerialGPS.end();
        delay(100);
        SerialGPS.begin(9600, SERIAL_8N1, RXD2, TXD2);
        
    } else if (dollarSigns > 0 && commas > 0) {
        Serial.println("✅ Valid NMEA sentences detected!");
        Serial.println("Sample data: " + sampleData.substring(0, 100) + "...");
        Serial.println("🔧 GPS module communicating properly");
        Serial.println("   - NMEA sentences per 3 sec: ~" + String(dollarSigns));
        Serial.println("   - Issue: TinyGPS++ not parsing - possible reasons:");
        Serial.println("     * Incomplete sentences (timing issue)");
        Serial.println("     * Unsupported NMEA sentence types");
        Serial.println("     * Need to wait for satellite lock");
        Serial.println("   - Try moving outdoors for satellite reception");
    } else {
        Serial.println("⚠️  Partial GPS data");
        Serial.println("Sample: " + sampleData);
        Serial.println("🔧 Possible timing or parsing issues");
    }
    
    Serial.println("TinyGPS++ stats:");
    Serial.println("  - Sentences processed: " + String(gps.sentencesWithFix()));
    Serial.println("  - Characters processed: " + String(gps.charsProcessed()));
    Serial.println("  - Failed checksums: " + String(gps.failedChecksum()));
    Serial.println("  - Passed checksums: " + String(gps.passedChecksum()));
    Serial.println();
}

// -------------------------
// Distance and Bearing Calculation Functions
// -------------------------
float calculateDistance(float lat1, float lng1, float lat2, float lng2) {
    const float R = 6371.0; // Earth's radius in kilometers
    
    float dLat = (lat2 - lat1) * PI / 180.0;
    float dLng = (lng2 - lng1) * PI / 180.0;
    
    float a = sin(dLat / 2) * sin(dLat / 2) +
              cos(lat1 * PI / 180.0) * cos(lat2 * PI / 180.0) *
              sin(dLng / 2) * sin(dLng / 2);
              
    float c = 2 * atan2(sqrt(a), sqrt(1 - a));
    
    return R * c;
}

float calculateBearing(float lat1, float lng1, float lat2, float lng2) {
    float dLng = (lng2 - lng1) * PI / 180.0;
    lat1 = lat1 * PI / 180.0;
    lat2 = lat2 * PI / 180.0;
    
    float y = sin(dLng) * cos(lat2);
    float x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLng);
    
    float bearing = atan2(y, x) * 180.0 / PI;
    return normalizeHeading(bearing);
}