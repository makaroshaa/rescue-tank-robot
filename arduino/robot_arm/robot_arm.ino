/**
 * Robot Arm Controller - Arduino Firmware
 *
 * Controls 5-DOF robotic arm for debris manipulation.
 *
 * Joint Configuration:
 * - Joint 0: Base rotation (0-180°)
 * - Joint 1: Shoulder (15-165°)
 * - Joint 2: Elbow (0-180°)
 * - Joint 3: Wrist rotation (0-180°)
 * - Joint 4: Gripper (0-180°, 0=closed, 180=open)
 *
 * Using servo motors controlled via PWM.
 *
 * Commands via Serial:
 * - MOVE:angle0,angle1,angle2,angle3,angle4
 * - HOME
 * - GRAB:x,y,z:size
 * - RELEASE
 * - STATUS
 * - PING
 * - ESTOP
 *
 * Author: Rescue Robotics Team
 */

#include <Servo.h>

// Number of joints
#define NUM_JOINTS 5

// Servo pins
const int SERVO_PINS[NUM_JOINTS] = {2, 3, 4, 5, 6};

// Joint limits
const int MIN_ANGLES[NUM_JOINTS] = {0, 15, 0, 0, 0};
const int MAX_ANGLES[NUM_JOINTS] = {180, 165, 180, 180, 180};

// Home position
const int HOME_ANGLES[NUM_JOINTS] = {90, 90, 90, 90, 90};

// Servo objects
Servo servos[NUM_JOINTS];

// Current angles
int currentAngles[NUM_JOINTS];
int targetAngles[NUM_JOINTS];

// Movement state
bool isMoving = false;
unsigned long lastMoveTime = 0;
const int MOVE_DELAY = 15; // ms between angle increments (smooth movement)

// Serial buffer
String inputBuffer = "";
bool inputComplete = false;

// Arm parameters for IK (in mm)
const float L1 = 100;  // Base to shoulder
const float L2 = 150;  // Upper arm
const float L3 = 150;  // Forearm
const float L4 = 80;   // Wrist to gripper tip

void setup() {
    Serial.begin(115200);

    // Attach servos
    for (int i = 0; i < NUM_JOINTS; i++) {
        servos[i].attach(SERVO_PINS[i]);
        currentAngles[i] = HOME_ANGLES[i];
        targetAngles[i] = HOME_ANGLES[i];
        servos[i].write(currentAngles[i]);
    }

    delay(1000); // Let servos reach home position

    Serial.println("ROBOT_ARM_READY");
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

    // Smooth movement update
    if (isMoving) {
        updateMovement();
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
    else if (cmd == "HOME") {
        goHome();
        Serial.println("OK:GOING_HOME");
    }
    else if (cmd == "RELEASE") {
        release();
        Serial.println("OK:RELEASED");
    }
    else if (cmd == "STATUS") {
        sendStatus();
    }
    else if (cmd.startsWith("MOVE:")) {
        handleMoveCommand(cmd);
    }
    else if (cmd.startsWith("GRAB:")) {
        handleGrabCommand(cmd);
    }
    else {
        Serial.println("ERROR:UNKNOWN_COMMAND");
    }
}

void handleMoveCommand(String cmd) {
    // Parse MOVE:angle0,angle1,angle2,angle3,angle4
    String anglesStr = cmd.substring(5);
    int angles[NUM_JOINTS];

    int startIdx = 0;
    for (int i = 0; i < NUM_JOINTS; i++) {
        int commaIdx = anglesStr.indexOf(',', startIdx);
        String angleStr;

        if (commaIdx == -1) {
            angleStr = anglesStr.substring(startIdx);
        } else {
            angleStr = anglesStr.substring(startIdx, commaIdx);
        }

        angles[i] = constrain(angleStr.toInt(), MIN_ANGLES[i], MAX_ANGLES[i]);
        startIdx = commaIdx + 1;
    }

    // Set target angles
    for (int i = 0; i < NUM_JOINTS; i++) {
        targetAngles[i] = angles[i];
    }

    isMoving = true;
    Serial.println("OK:MOVING");
}

void handleGrabCommand(String cmd) {
    // Parse GRAB:x,y,z:size
    // This performs a grab sequence at the specified position

    int firstColon = cmd.indexOf(':', 5);
    int secondColon = cmd.indexOf(':', firstColon + 1);

    String posStr = cmd.substring(5, secondColon);
    String size = cmd.substring(secondColon + 1);

    // Parse position
    int comma1 = posStr.indexOf(',');
    int comma2 = posStr.indexOf(',', comma1 + 1);

    float x = posStr.substring(0, comma1).toFloat();
    float y = posStr.substring(comma1 + 1, comma2).toFloat();
    float z = posStr.substring(comma2 + 1).toFloat();

    // Execute grab sequence
    executeGrabSequence(x, y, z, size);
}

void executeGrabSequence(float x, float y, float z, String size) {
    // 1. Calculate joint angles using inverse kinematics
    int angles[NUM_JOINTS];
    if (!calculateIK(x, y, z, angles)) {
        Serial.println("ERROR:POSITION_UNREACHABLE");
        return;
    }

    // 2. Open gripper
    int gripperOpen = 150;
    if (size == "small") gripperOpen = 120;
    else if (size == "large") gripperOpen = 180;

    setJointAngle(4, gripperOpen);
    delay(500);

    // 3. Move to position above target
    angles[1] -= 20; // Raise shoulder a bit
    for (int i = 0; i < 4; i++) {
        setJointAngle(i, angles[i]);
    }
    waitForMovement();

    // 4. Lower to target
    angles[1] += 20;
    setJointAngle(1, angles[1]);
    waitForMovement();

    // 5. Close gripper
    int gripperClose = 30;
    if (size == "small") gripperClose = 50;
    else if (size == "large") gripperClose = 10;

    setJointAngle(4, gripperClose);
    delay(700);

    // 6. Lift
    angles[1] -= 30;
    setJointAngle(1, constrain(angles[1], MIN_ANGLES[1], MAX_ANGLES[1]));
    waitForMovement();

    Serial.println("OK:GRABBED");
}

bool calculateIK(float x, float y, float z, int* angles) {
    // Simplified inverse kinematics for 5-DOF arm

    // Base rotation (joint 0)
    float baseAngle = atan2(x, z) * 180.0 / PI + 90;
    angles[0] = constrain((int)baseAngle, MIN_ANGLES[0], MAX_ANGLES[0]);

    // Distance in XZ plane
    float r = sqrt(x * x + z * z);

    // Height adjustment
    float h = y - L1;

    // Reach distance
    float reach = sqrt(r * r + h * h);

    // Check if reachable
    if (reach > (L2 + L3 + L4) || reach < abs(L2 - L3)) {
        return false;
    }

    // Elbow angle using law of cosines
    float cosElbow = (L2 * L2 + L3 * L3 - reach * reach) / (2 * L2 * L3);
    cosElbow = constrain(cosElbow, -1.0, 1.0);
    float elbowAngle = 180 - acos(cosElbow) * 180.0 / PI;
    angles[2] = constrain((int)elbowAngle, MIN_ANGLES[2], MAX_ANGLES[2]);

    // Shoulder angle
    float alpha = atan2(h, r);
    float cosBeta = (L2 * L2 + reach * reach - L3 * L3) / (2 * L2 * reach);
    cosBeta = constrain(cosBeta, -1.0, 1.0);
    float shoulderAngle = 90 - (alpha + acos(cosBeta)) * 180.0 / PI;
    angles[1] = constrain((int)shoulderAngle, MIN_ANGLES[1], MAX_ANGLES[1]);

    // Wrist angle to keep gripper horizontal
    float wristAngle = 180 - angles[1] - angles[2] + 90;
    angles[3] = constrain((int)wristAngle, MIN_ANGLES[3], MAX_ANGLES[3]);

    // Gripper stays unchanged
    angles[4] = currentAngles[4];

    return true;
}

void setJointAngle(int joint, int angle) {
    if (joint < 0 || joint >= NUM_JOINTS) return;

    angle = constrain(angle, MIN_ANGLES[joint], MAX_ANGLES[joint]);
    targetAngles[joint] = angle;
    isMoving = true;
}

void updateMovement() {
    unsigned long now = millis();
    if (now - lastMoveTime < MOVE_DELAY) return;

    lastMoveTime = now;
    bool stillMoving = false;

    for (int i = 0; i < NUM_JOINTS; i++) {
        if (currentAngles[i] != targetAngles[i]) {
            stillMoving = true;

            // Move 1 degree towards target
            if (currentAngles[i] < targetAngles[i]) {
                currentAngles[i]++;
            } else {
                currentAngles[i]--;
            }

            servos[i].write(currentAngles[i]);
        }
    }

    if (!stillMoving) {
        isMoving = false;
        Serial.println("OK:MOVE_COMPLETE");
    }
}

void waitForMovement() {
    while (isMoving) {
        updateMovement();
        delay(1);
    }
}

void goHome() {
    for (int i = 0; i < NUM_JOINTS; i++) {
        targetAngles[i] = HOME_ANGLES[i];
    }
    isMoving = true;
}

void release() {
    // Open gripper fully
    setJointAngle(4, 180);
}

void emergencyStop() {
    // Stop movement immediately
    isMoving = false;
    for (int i = 0; i < NUM_JOINTS; i++) {
        targetAngles[i] = currentAngles[i];
    }
}

void sendStatus() {
    String status = "STATUS:";
    status += isMoving ? "MOVING:" : "IDLE:";

    for (int i = 0; i < NUM_JOINTS; i++) {
        status += String(currentAngles[i]);
        if (i < NUM_JOINTS - 1) status += ",";
    }

    Serial.println(status);
}
