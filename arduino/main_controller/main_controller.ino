/**
 * Main Controller - Arduino Firmware
 *
 * Central system controller for auxiliary functions:
 * - Battery monitoring
 * - System health monitoring
 * - LED indicators
 * - Emergency beacon
 * - Sensor aggregation
 *
 * Commands via Serial:
 * - BATTERY
 * - SENSORS
 * - BEACON:on/off
 * - LED:pattern
 * - STATUS
 * - PING
 * - ESTOP
 * - RESET
 *
 * Author: Rescue Robotics Team
 */

// Battery monitoring
#define BATTERY_PIN A0
#define BATTERY_CELLS 4        // 4S LiPo
#define BATTERY_MIN_CELL 3.3   // Minimum safe voltage per cell
#define BATTERY_MAX_CELL 4.2   // Fully charged voltage per cell

// LED indicators
#define STATUS_LED_R 9
#define STATUS_LED_G 10
#define STATUS_LED_B 11
#define BEACON_LED 12

// Sensors
#define TEMP_SENSOR_PIN A1
#define CURRENT_SENSOR_PIN A2
#define VOLTAGE_DIVIDER_RATIO 5.0  // For battery voltage measurement

// Buzzer
#define BUZZER_PIN 8

// State
bool beaconActive = false;
bool emergencyMode = false;
int ledPattern = 0;
unsigned long lastBeaconToggle = 0;
unsigned long lastStatusUpdate = 0;

// Battery state
float batteryVoltage = 0;
float batteryPercent = 100;
float systemCurrent = 0;
float systemTemp = 0;

// Serial buffer
String inputBuffer = "";
bool inputComplete = false;

void setup() {
    Serial.begin(115200);

    // Initialize LED pins
    pinMode(STATUS_LED_R, OUTPUT);
    pinMode(STATUS_LED_G, OUTPUT);
    pinMode(STATUS_LED_B, OUTPUT);
    pinMode(BEACON_LED, OUTPUT);

    // Initialize buzzer
    pinMode(BUZZER_PIN, OUTPUT);

    // Initialize analog inputs
    pinMode(BATTERY_PIN, INPUT);
    pinMode(TEMP_SENSOR_PIN, INPUT);
    pinMode(CURRENT_SENSOR_PIN, INPUT);

    // Startup indication
    setStatusLED(0, 255, 0); // Green
    tone(BUZZER_PIN, 1000, 200);
    delay(300);
    tone(BUZZER_PIN, 1500, 200);

    Serial.println("MAIN_CONTROLLER_READY");
}

void loop() {
    // Read serial commands
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            inputComplete = true;
        } else {
            inputBuffer += c;
        }
    }

    // Process command
    if (inputComplete) {
        processCommand(inputBuffer);
        inputBuffer = "";
        inputComplete = false;
    }

    // Periodic updates
    unsigned long now = millis();

    // Update sensors every 500ms
    if (now - lastStatusUpdate >= 500) {
        lastStatusUpdate = now;
        updateSensors();
        updateStatusLED();
        checkBatteryLevel();
    }

    // Beacon blink
    if (beaconActive) {
        if (now - lastBeaconToggle >= 500) {
            lastBeaconToggle = now;
            digitalWrite(BEACON_LED, !digitalRead(BEACON_LED));
        }
    }

    // Emergency mode handling
    if (emergencyMode) {
        handleEmergencyMode();
    }
}

void processCommand(String cmd) {
    cmd.trim();

    if (cmd == "PING") {
        Serial.println("PONG");
    }
    else if (cmd == "ESTOP") {
        activateEmergencyMode();
        Serial.println("OK:EMERGENCY_MODE_ACTIVE");
    }
    else if (cmd == "RESET") {
        resetSystem();
        Serial.println("OK:RESET");
    }
    else if (cmd == "BATTERY") {
        Serial.println(String(batteryPercent, 1));
    }
    else if (cmd == "SENSORS") {
        sendSensorData();
    }
    else if (cmd == "STATUS") {
        sendFullStatus();
    }
    else if (cmd.startsWith("BEACON:")) {
        handleBeaconCommand(cmd);
    }
    else if (cmd.startsWith("LED:")) {
        handleLEDCommand(cmd);
    }
    else {
        Serial.println("ERROR:UNKNOWN_COMMAND");
    }
}

void handleBeaconCommand(String cmd) {
    String state = cmd.substring(7);
    state.toLowerCase();

    if (state == "on") {
        beaconActive = true;
        Serial.println("OK:BEACON_ON");
    } else if (state == "off") {
        beaconActive = false;
        digitalWrite(BEACON_LED, LOW);
        Serial.println("OK:BEACON_OFF");
    } else {
        Serial.println("ERROR:INVALID_BEACON_STATE");
    }
}

void handleLEDCommand(String cmd) {
    String pattern = cmd.substring(4);

    if (pattern == "off") {
        ledPattern = 0;
        setStatusLED(0, 0, 0);
    } else if (pattern == "ready") {
        ledPattern = 1;
    } else if (pattern == "busy") {
        ledPattern = 2;
    } else if (pattern == "warning") {
        ledPattern = 3;
    } else if (pattern == "error") {
        ledPattern = 4;
    } else if (pattern == "human_detected") {
        ledPattern = 5;
    } else {
        Serial.println("ERROR:INVALID_LED_PATTERN");
        return;
    }

    Serial.println("OK:LED_SET");
}

void updateSensors() {
    // Read battery voltage
    int rawBattery = analogRead(BATTERY_PIN);
    batteryVoltage = (rawBattery / 1023.0) * 5.0 * VOLTAGE_DIVIDER_RATIO;

    // Calculate percentage (based on LiPo discharge curve)
    float minVoltage = BATTERY_MIN_CELL * BATTERY_CELLS;
    float maxVoltage = BATTERY_MAX_CELL * BATTERY_CELLS;
    batteryPercent = ((batteryVoltage - minVoltage) / (maxVoltage - minVoltage)) * 100;
    batteryPercent = constrain(batteryPercent, 0, 100);

    // Read temperature (assuming TMP36 or similar)
    int rawTemp = analogRead(TEMP_SENSOR_PIN);
    float voltage = (rawTemp / 1023.0) * 5.0;
    systemTemp = (voltage - 0.5) * 100;  // TMP36 formula

    // Read current (assuming ACS712 or similar)
    int rawCurrent = analogRead(CURRENT_SENSOR_PIN);
    float currentVoltage = (rawCurrent / 1023.0) * 5.0;
    systemCurrent = (currentVoltage - 2.5) / 0.066;  // ACS712 30A formula
    systemCurrent = abs(systemCurrent);
}

void updateStatusLED() {
    switch (ledPattern) {
        case 0: // Off
            setStatusLED(0, 0, 0);
            break;
        case 1: // Ready (green)
            setStatusLED(0, 255, 0);
            break;
        case 2: // Busy (blue)
            setStatusLED(0, 0, 255);
            break;
        case 3: // Warning (yellow)
            setStatusLED(255, 255, 0);
            break;
        case 4: // Error (red)
            setStatusLED(255, 0, 0);
            break;
        case 5: // Human detected (flashing magenta)
            static bool toggle = false;
            toggle = !toggle;
            if (toggle) {
                setStatusLED(255, 0, 255);
            } else {
                setStatusLED(0, 0, 0);
            }
            break;
    }
}

void setStatusLED(int r, int g, int b) {
    analogWrite(STATUS_LED_R, r);
    analogWrite(STATUS_LED_G, g);
    analogWrite(STATUS_LED_B, b);
}

void checkBatteryLevel() {
    if (batteryPercent < 10) {
        // Critical battery - emergency shutdown warning
        ledPattern = 4; // Red
        if (!beaconActive) {
            tone(BUZZER_PIN, 2000, 100);
        }
    } else if (batteryPercent < 20) {
        // Low battery warning
        ledPattern = 3; // Yellow
    }
}

void activateEmergencyMode() {
    emergencyMode = true;
    beaconActive = true;
    ledPattern = 4; // Red

    // Sound alarm
    for (int i = 0; i < 3; i++) {
        tone(BUZZER_PIN, 2500, 500);
        delay(600);
    }
}

void handleEmergencyMode() {
    // Flash red LED rapidly
    static unsigned long lastFlash = 0;
    if (millis() - lastFlash >= 200) {
        lastFlash = millis();
        static bool on = false;
        on = !on;
        if (on) {
            setStatusLED(255, 0, 0);
        } else {
            setStatusLED(0, 0, 0);
        }
    }
}

void resetSystem() {
    emergencyMode = false;
    beaconActive = false;
    ledPattern = 1; // Ready
    digitalWrite(BEACON_LED, LOW);

    // Confirmation beep
    tone(BUZZER_PIN, 1000, 200);
}

void sendSensorData() {
    String data = "SENSORS:";
    data += "V=" + String(batteryVoltage, 2) + ",";
    data += "I=" + String(systemCurrent, 2) + ",";
    data += "T=" + String(systemTemp, 1) + ",";
    data += "B=" + String(batteryPercent, 0);

    Serial.println(data);
}

void sendFullStatus() {
    String status = "STATUS:";
    status += emergencyMode ? "EMERGENCY:" : "NORMAL:";
    status += "BAT=" + String(batteryPercent, 0) + "%:";
    status += "V=" + String(batteryVoltage, 2) + "V:";
    status += "I=" + String(systemCurrent, 2) + "A:";
    status += "T=" + String(systemTemp, 1) + "C:";
    status += "BEACON=" + String(beaconActive ? "ON" : "OFF");

    Serial.println(status);
}
