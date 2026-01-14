/**
 * Endoscope Controller - Arduino Firmware
 *
 * Controls endoscope deployment mechanism with thermal camera.
 *
 * Motor Configuration:
 * - Motor 1: Linear actuator for depth (extend/retract)
 * - Motor 2: Rotation servo for angle adjustment
 * - Motor 3: Tilt servo for camera angle
 *
 * Sensors:
 * - Limit switch for home position
 * - Encoder for depth tracking
 *
 * Commands via Serial:
 * - DEPLOY:depth:angle
 * - RETRACT
 * - SCAN:pattern
 * - TILT:angle
 * - STATUS
 * - PING
 * - ESTOP
 *
 * Author: Rescue Robotics Team
 */

#include <Servo.h>

// Motor pins
// Linear actuator (depth control)
#define LINEAR_EN    3   // PWM
#define LINEAR_DIR1  22
#define LINEAR_DIR2  23

// Rotation servo
#define ROTATION_SERVO_PIN 5

// Tilt servo
#define TILT_SERVO_PIN 6

// Sensors
#define HOME_SWITCH_PIN 7
#define ENCODER_A_PIN   2  // Interrupt pin
#define ENCODER_B_PIN   4

// LED indicator
#define STATUS_LED 13

// Servo objects
Servo rotationServo;
Servo tiltServo;

// Endoscope state
bool deployed = false;
float currentDepth = 0;        // cm
float targetDepth = 0;
int currentRotation = 90;      // degrees
int currentTilt = 90;          // degrees

// Depth tracking
volatile long encoderCount = 0;
const float CM_PER_COUNT = 0.1; // Calibrate this value

// Movement state
bool isMoving = false;
bool isRetracting = false;
bool isScanning = false;
String scanPattern = "";
int scanStep = 0;

// Serial buffer
String inputBuffer = "";
bool inputComplete = false;

// Timing
unsigned long lastUpdateTime = 0;
const int UPDATE_INTERVAL = 50; // ms

void setup() {
    Serial.begin(115200);

    // Initialize motor pins
    pinMode(LINEAR_EN, OUTPUT);
    pinMode(LINEAR_DIR1, OUTPUT);
    pinMode(LINEAR_DIR2, OUTPUT);

    // Initialize servos
    rotationServo.attach(ROTATION_SERVO_PIN);
    tiltServo.attach(TILT_SERVO_PIN);

    // Initialize sensors
    pinMode(HOME_SWITCH_PIN, INPUT_PULLUP);
    pinMode(ENCODER_A_PIN, INPUT_PULLUP);
    pinMode(ENCODER_B_PIN, INPUT_PULLUP);

    // Encoder interrupt
    attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR, RISING);

    pinMode(STATUS_LED, OUTPUT);

    // Home position
    rotationServo.write(90);
    tiltServo.write(90);
    stopLinearMotor();

    // Home endoscope at startup
    homeEndoscope();

    Serial.println("ENDOSCOPE_READY");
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

    // Update movement
    unsigned long now = millis();
    if (now - lastUpdateTime >= UPDATE_INTERVAL) {
        lastUpdateTime = now;
        updateMovement();

        if (isScanning) {
            updateScan();
        }
    }
}

void processCommand(String cmd) {
    cmd.trim();

    if (cmd == "PING") {
        Serial.println("PONG");
    }
    else if (cmd == "ESTOP") {
        emergencyStop();
        Serial.println("OK:EMERGENCY_STOP");
    }
    else if (cmd == "RETRACT") {
        retractEndoscope();
        Serial.println("OK:RETRACTING");
    }
    else if (cmd == "STATUS") {
        sendStatus();
    }
    else if (cmd.startsWith("DEPLOY:")) {
        handleDeployCommand(cmd);
    }
    else if (cmd.startsWith("SCAN:")) {
        handleScanCommand(cmd);
    }
    else if (cmd.startsWith("TILT:")) {
        handleTiltCommand(cmd);
    }
    else {
        Serial.println("ERROR:UNKNOWN_COMMAND");
    }
}

void handleDeployCommand(String cmd) {
    // Parse DEPLOY:depth:angle
    int firstColon = cmd.indexOf(':', 7);

    float depth = cmd.substring(7, firstColon).toFloat();
    int angle = cmd.substring(firstColon + 1).toInt();

    // Validate
    depth = constrain(depth, 0, 100);  // Max 100cm
    angle = constrain(angle, 0, 180);

    targetDepth = depth;
    rotationServo.write(angle);
    currentRotation = angle;

    isMoving = true;
    deployed = true;

    Serial.println("OK:DEPLOYING");
}

void handleScanCommand(String cmd) {
    // Parse SCAN:pattern
    scanPattern = cmd.substring(5);
    scanStep = 0;
    isScanning = true;

    Serial.println("OK:SCANNING");
}

void handleTiltCommand(String cmd) {
    // Parse TILT:angle
    int angle = cmd.substring(5).toInt();
    angle = constrain(angle, 45, 135);

    tiltServo.write(angle);
    currentTilt = angle;

    Serial.println("OK:TILTED");
}

void homeEndoscope() {
    // Retract until home switch is triggered
    setLinearMotor(-150); // Retract

    unsigned long startTime = millis();
    while (digitalRead(HOME_SWITCH_PIN) == HIGH) {
        // Timeout after 30 seconds
        if (millis() - startTime > 30000) {
            Serial.println("ERROR:HOME_TIMEOUT");
            stopLinearMotor();
            return;
        }
        delay(10);
    }

    stopLinearMotor();
    encoderCount = 0;
    currentDepth = 0;
    deployed = false;
}

void retractEndoscope() {
    isScanning = false;
    targetDepth = 0;
    isRetracting = true;
    isMoving = true;

    // Return servos to center
    rotationServo.write(90);
    tiltServo.write(90);
    currentRotation = 90;
    currentTilt = 90;
}

void updateMovement() {
    if (!isMoving) return;

    // Calculate current depth from encoder
    currentDepth = encoderCount * CM_PER_COUNT;

    float depthError = targetDepth - currentDepth;

    if (abs(depthError) < 0.5) {
        // Close enough
        stopLinearMotor();
        isMoving = false;

        if (isRetracting) {
            isRetracting = false;
            deployed = false;
            Serial.println("OK:RETRACTED");
        } else {
            Serial.println("OK:DEPLOYED");
        }
    } else {
        // Move towards target
        int speed = map(abs(depthError), 0, 50, 80, 255);
        speed = constrain(speed, 80, 255);

        if (depthError > 0) {
            setLinearMotor(speed);  // Extend
        } else {
            setLinearMotor(-speed); // Retract
        }
    }

    // Check home switch during retraction
    if (isRetracting && digitalRead(HOME_SWITCH_PIN) == LOW) {
        stopLinearMotor();
        encoderCount = 0;
        currentDepth = 0;
        isMoving = false;
        isRetracting = false;
        deployed = false;
        Serial.println("OK:RETRACTED");
    }
}

void updateScan() {
    // Execute scan pattern
    if (scanPattern == "spiral") {
        executeSpiralScan();
    } else if (scanPattern == "linear") {
        executeLinearScan();
    } else if (scanPattern == "sweep") {
        executeSweepScan();
    }
}

void executeSpiralScan() {
    // Spiral scan pattern
    static unsigned long lastScanUpdate = 0;
    if (millis() - lastScanUpdate < 500) return;
    lastScanUpdate = millis();

    int rotations[] = {90, 60, 120, 45, 135, 30, 150, 90};
    int tilts[] = {90, 75, 75, 60, 60, 45, 45, 90};

    if (scanStep < 8) {
        rotationServo.write(rotations[scanStep]);
        tiltServo.write(tilts[scanStep]);
        currentRotation = rotations[scanStep];
        currentTilt = tilts[scanStep];
        scanStep++;
    } else {
        isScanning = false;
        Serial.println("OK:SCAN_COMPLETE");
    }
}

void executeLinearScan() {
    // Linear scan (side to side)
    static unsigned long lastScanUpdate = 0;
    if (millis() - lastScanUpdate < 300) return;
    lastScanUpdate = millis();

    int rotations[] = {30, 60, 90, 120, 150, 120, 90, 60, 30};

    if (scanStep < 9) {
        rotationServo.write(rotations[scanStep]);
        currentRotation = rotations[scanStep];
        scanStep++;
    } else {
        isScanning = false;
        Serial.println("OK:SCAN_COMPLETE");
    }
}

void executeSweepScan() {
    // Full sweep scan
    static unsigned long lastScanUpdate = 0;
    if (millis() - lastScanUpdate < 100) return;
    lastScanUpdate = millis();

    static bool increasing = true;

    if (increasing) {
        currentRotation += 5;
        if (currentRotation >= 150) increasing = false;
    } else {
        currentRotation -= 5;
        if (currentRotation <= 30) {
            isScanning = false;
            Serial.println("OK:SCAN_COMPLETE");
            return;
        }
    }

    rotationServo.write(currentRotation);
}

void setLinearMotor(int speed) {
    if (speed > 0) {
        // Extend
        digitalWrite(LINEAR_DIR1, HIGH);
        digitalWrite(LINEAR_DIR2, LOW);
        analogWrite(LINEAR_EN, abs(speed));
    } else if (speed < 0) {
        // Retract
        digitalWrite(LINEAR_DIR1, LOW);
        digitalWrite(LINEAR_DIR2, HIGH);
        analogWrite(LINEAR_EN, abs(speed));
    } else {
        stopLinearMotor();
    }
}

void stopLinearMotor() {
    digitalWrite(LINEAR_DIR1, LOW);
    digitalWrite(LINEAR_DIR2, LOW);
    analogWrite(LINEAR_EN, 0);
}

void emergencyStop() {
    stopLinearMotor();
    isMoving = false;
    isScanning = false;
    isRetracting = false;
}

void encoderISR() {
    // Read direction from encoder B
    if (digitalRead(ENCODER_B_PIN) == HIGH) {
        encoderCount++;
    } else {
        encoderCount--;
    }
}

void sendStatus() {
    String status = "STATUS:";
    status += deployed ? "DEPLOYED:" : "RETRACTED:";
    status += String(currentDepth, 1) + ":";
    status += String(currentRotation) + ":";
    status += String(currentTilt) + ":";
    status += isScanning ? "SCANNING" : "IDLE";

    Serial.println(status);
}
