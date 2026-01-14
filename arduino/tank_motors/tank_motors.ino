/**
 * Tank Motors Controller - Arduino Firmware
 *
 * Controls 4 DC motors for tank locomotion.
 *
 * Motor Configuration:
 * - Motor 1 (M1): Front Left
 * - Motor 2 (M2): Front Right
 * - Motor 3 (M3): Rear Left
 * - Motor 4 (M4): Rear Right
 *
 * Using L298N Motor Driver (x2) or similar H-bridge drivers.
 *
 * Commands via Serial:
 * - MOVE:direction:speed:duration
 * - STOP
 * - STATUS
 * - PING
 * - ESTOP (Emergency Stop)
 *
 * Author: Rescue Robotics Team
 */

// Motor Driver Pins
// Motor 1 - Front Left
#define M1_EN  3   // PWM
#define M1_IN1 22
#define M1_IN2 23

// Motor 2 - Front Right
#define M2_EN  4   // PWM
#define M2_IN1 24
#define M2_IN2 25

// Motor 3 - Rear Left
#define M3_EN  5   // PWM
#define M3_IN1 26
#define M3_IN2 27

// Motor 4 - Rear Right
#define M4_EN  6   // PWM
#define M4_IN1 28
#define M4_IN2 29

// Status LED
#define STATUS_LED 13

// Motor state
bool motorsRunning = false;
unsigned long moveStartTime = 0;
unsigned long moveDuration = 0;

// Serial buffer
String inputBuffer = "";
bool inputComplete = false;

void setup() {
    Serial.begin(115200);

    // Initialize motor pins
    pinMode(M1_EN, OUTPUT);
    pinMode(M1_IN1, OUTPUT);
    pinMode(M1_IN2, OUTPUT);

    pinMode(M2_EN, OUTPUT);
    pinMode(M2_IN1, OUTPUT);
    pinMode(M2_IN2, OUTPUT);

    pinMode(M3_EN, OUTPUT);
    pinMode(M3_IN1, OUTPUT);
    pinMode(M3_IN2, OUTPUT);

    pinMode(M4_EN, OUTPUT);
    pinMode(M4_IN1, OUTPUT);
    pinMode(M4_IN2, OUTPUT);

    pinMode(STATUS_LED, OUTPUT);

    // Start with motors stopped
    stopAllMotors();

    Serial.println("TANK_MOTORS_READY");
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

    // Check for timed movement completion
    if (motorsRunning && moveDuration > 0) {
        if (millis() - moveStartTime >= moveDuration) {
            stopAllMotors();
            Serial.println("OK:MOVE_COMPLETE");
        }
    }
}

void processCommand(String cmd) {
    cmd.trim();

    if (cmd == "PING") {
        Serial.println("PONG");
    }
    else if (cmd == "STOP" || cmd == "ESTOP") {
        stopAllMotors();
        Serial.println("OK:STOPPED");
    }
    else if (cmd == "STATUS") {
        sendStatus();
    }
    else if (cmd.startsWith("MOVE:")) {
        handleMoveCommand(cmd);
    }
    else {
        Serial.println("ERROR:UNKNOWN_COMMAND");
    }
}

void handleMoveCommand(String cmd) {
    // Parse MOVE:direction:speed:duration
    int firstColon = cmd.indexOf(':', 5);
    int secondColon = cmd.indexOf(':', firstColon + 1);
    int thirdColon = cmd.indexOf(':', secondColon + 1);

    if (firstColon == -1 || secondColon == -1) {
        Serial.println("ERROR:INVALID_MOVE_FORMAT");
        return;
    }

    String direction = cmd.substring(5, firstColon);
    int speed = cmd.substring(firstColon + 1, secondColon).toInt();
    int duration = (thirdColon != -1) ? cmd.substring(secondColon + 1, thirdColon).toInt()
                                       : cmd.substring(secondColon + 1).toInt();

    // Constrain speed
    speed = constrain(speed, 0, 255);

    // Execute movement
    if (direction == "forward") {
        moveForward(speed);
    }
    else if (direction == "backward") {
        moveBackward(speed);
    }
    else if (direction == "left") {
        turnLeft(speed);
    }
    else if (direction == "right") {
        turnRight(speed);
    }
    else if (direction == "rotate_cw") {
        rotateCW(speed);
    }
    else if (direction == "rotate_ccw") {
        rotateCCW(speed);
    }
    else {
        Serial.println("ERROR:INVALID_DIRECTION");
        return;
    }

    motorsRunning = true;
    moveStartTime = millis();
    moveDuration = duration;

    Serial.println("OK:MOVING");
}

void moveForward(int speed) {
    // All motors forward
    setMotor(1, speed, true);
    setMotor(2, speed, true);
    setMotor(3, speed, true);
    setMotor(4, speed, true);
}

void moveBackward(int speed) {
    // All motors backward
    setMotor(1, speed, false);
    setMotor(2, speed, false);
    setMotor(3, speed, false);
    setMotor(4, speed, false);
}

void turnLeft(int speed) {
    // Left motors backward, right motors forward
    setMotor(1, speed, false);  // FL backward
    setMotor(2, speed, true);   // FR forward
    setMotor(3, speed, false);  // RL backward
    setMotor(4, speed, true);   // RR forward
}

void turnRight(int speed) {
    // Left motors forward, right motors backward
    setMotor(1, speed, true);   // FL forward
    setMotor(2, speed, false);  // FR backward
    setMotor(3, speed, true);   // RL forward
    setMotor(4, speed, false);  // RR backward
}

void rotateCW(int speed) {
    // Left side forward, right side backward (rotate clockwise)
    setMotor(1, speed, true);
    setMotor(2, speed, false);
    setMotor(3, speed, true);
    setMotor(4, speed, false);
}

void rotateCCW(int speed) {
    // Left side backward, right side forward (rotate counter-clockwise)
    setMotor(1, speed, false);
    setMotor(2, speed, true);
    setMotor(3, speed, false);
    setMotor(4, speed, true);
}

void setMotor(int motor, int speed, bool forward) {
    int enPin, in1Pin, in2Pin;

    switch (motor) {
        case 1:
            enPin = M1_EN; in1Pin = M1_IN1; in2Pin = M1_IN2;
            break;
        case 2:
            enPin = M2_EN; in1Pin = M2_IN1; in2Pin = M2_IN2;
            break;
        case 3:
            enPin = M3_EN; in1Pin = M3_IN1; in2Pin = M3_IN2;
            break;
        case 4:
            enPin = M4_EN; in1Pin = M4_IN1; in2Pin = M4_IN2;
            break;
        default:
            return;
    }

    if (forward) {
        digitalWrite(in1Pin, HIGH);
        digitalWrite(in2Pin, LOW);
    } else {
        digitalWrite(in1Pin, LOW);
        digitalWrite(in2Pin, HIGH);
    }

    analogWrite(enPin, speed);
}

void stopAllMotors() {
    // Stop all motors
    analogWrite(M1_EN, 0);
    analogWrite(M2_EN, 0);
    analogWrite(M3_EN, 0);
    analogWrite(M4_EN, 0);

    digitalWrite(M1_IN1, LOW);
    digitalWrite(M1_IN2, LOW);
    digitalWrite(M2_IN1, LOW);
    digitalWrite(M2_IN2, LOW);
    digitalWrite(M3_IN1, LOW);
    digitalWrite(M3_IN2, LOW);
    digitalWrite(M4_IN1, LOW);
    digitalWrite(M4_IN2, LOW);

    motorsRunning = false;
    moveDuration = 0;
}

void sendStatus() {
    String status = "STATUS:";
    status += motorsRunning ? "RUNNING" : "STOPPED";
    status += ":";
    status += String(motorsRunning ? (moveDuration > 0 ? moveDuration - (millis() - moveStartTime) : -1) : 0);
    Serial.println(status);
}
