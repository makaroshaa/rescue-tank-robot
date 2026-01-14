# Hardware Setup Guide

## Components List

### Main Controller
- 1x Raspberry Pi 4 (4GB or 8GB RAM recommended)
- 1x MicroSD card (32GB+)
- 1x 5V 3A power supply for Pi

### Arduino Controllers
- 4x Arduino Mega 2560 (or compatible boards)
- 4x USB cables (USB-A to USB-B)

### Tank Drive System
- 4x DC motors with encoders (12V, 300+ RPM recommended)
- 2x L298N motor driver modules
- 4x Wheels (100mm+ diameter for debris traversal)
- Tank chassis or custom frame

### Robotic Arm (5-DOF)
- 5x Servo motors:
  - Joint 0 (Base): High-torque servo (20kg·cm+)
  - Joint 1 (Shoulder): High-torque servo (20kg·cm+)
  - Joint 2 (Elbow): Standard servo (15kg·cm)
  - Joint 3 (Wrist): Standard servo (10kg·cm)
  - Joint 4 (Gripper): Micro servo (5kg·cm)
- Arm linkages (3D printed or aluminum)
- Gripper mechanism

### Endoscope System
- 1x Linear actuator (100mm stroke)
- 2x Micro servos (rotation and tilt)
- 1x USB endoscope camera (5.5mm or 7mm diameter)
- 1x Thermal camera module (FLIR Lepton recommended)
- Flexible cable management

### Cameras
- 1x USB webcam (main camera, 720p+)
- 1x USB endoscope camera
- 1x Thermal camera (FLIR Lepton 3.5 or similar)

### Power System
- 1x 4S LiPo battery (5000mAh+ recommended)
- 1x Battery voltage monitor
- 1x 5V BEC for servo power
- 1x 12V regulator for motors
- Power distribution board

### Additional Components
- Limit switches for endoscope home position
- Encoder for endoscope depth
- RGB LED for status indication
- Piezo buzzer for alerts
- Current sensor (ACS712)
- Temperature sensor (TMP36)

## Wiring Diagrams

### Tank Motors Arduino (Arduino #1)

```
Arduino Mega 2560
├── Pin 3 (PWM)  → L298N #1 ENA (Motor 1)
├── Pin 22       → L298N #1 IN1
├── Pin 23       → L298N #1 IN2
├── Pin 4 (PWM)  → L298N #1 ENB (Motor 2)
├── Pin 24       → L298N #1 IN3
├── Pin 25       → L298N #1 IN4
├── Pin 5 (PWM)  → L298N #2 ENA (Motor 3)
├── Pin 26       → L298N #2 IN1
├── Pin 27       → L298N #2 IN2
├── Pin 6 (PWM)  → L298N #2 ENB (Motor 4)
├── Pin 28       → L298N #2 IN3
├── Pin 29       → L298N #2 IN4
├── GND          → Common Ground
└── USB          → Raspberry Pi USB

L298N Power:
├── 12V IN       → Battery 12V
└── GND          → Common Ground
```

### Robot Arm Arduino (Arduino #2)

```
Arduino Mega 2560
├── Pin 2 (PWM)  → Servo 0 (Base) Signal
├── Pin 3 (PWM)  → Servo 1 (Shoulder) Signal
├── Pin 4 (PWM)  → Servo 2 (Elbow) Signal
├── Pin 5 (PWM)  → Servo 3 (Wrist) Signal
├── Pin 6 (PWM)  → Servo 4 (Gripper) Signal
├── 5V           → Servo VCC (via BEC)
├── GND          → Common Ground
└── USB          → Raspberry Pi USB

Servo Power (separate 5V BEC):
├── 5V OUT       → All Servo VCC
└── GND          → Common Ground
```

### Endoscope Arduino (Arduino #3)

```
Arduino Mega 2560
├── Pin 3 (PWM)  → Linear Motor EN
├── Pin 22       → Linear Motor DIR1
├── Pin 23       → Linear Motor DIR2
├── Pin 5 (PWM)  → Rotation Servo Signal
├── Pin 6 (PWM)  → Tilt Servo Signal
├── Pin 7        → Home Limit Switch
├── Pin 2 (INT)  → Encoder A
├── Pin 4        → Encoder B
├── GND          → Common Ground
└── USB          → Raspberry Pi USB
```

### Main Controller Arduino (Arduino #4)

```
Arduino Mega 2560
├── Pin A0       → Battery Voltage Divider
├── Pin A1       → Temperature Sensor
├── Pin A2       → Current Sensor
├── Pin 9 (PWM)  → Status LED Red
├── Pin 10 (PWM) → Status LED Green
├── Pin 11 (PWM) → Status LED Blue
├── Pin 12       → Beacon LED
├── Pin 8        → Buzzer
├── GND          → Common Ground
└── USB          → Raspberry Pi USB
```

## Raspberry Pi Setup

### USB Connections
Connect Arduinos to Pi USB ports:
- `/dev/ttyUSB0` → Tank Motors Arduino
- `/dev/ttyUSB1` → Robot Arm Arduino
- `/dev/ttyUSB2` → Endoscope Arduino
- `/dev/ttyUSB3` → Main Controller Arduino

### Camera Connections
- `/dev/video0` → Main USB Camera
- `/dev/video1` → Endoscope Camera
- `/dev/video2` → Thermal Camera (may require special setup)

### Power
- Use 5V 3A power supply
- Consider powered USB hub for cameras

## Safety Considerations

1. **Battery Safety**
   - Use LiPo-safe charging
   - Monitor voltage during operation
   - Low-voltage cutoff at 3.3V/cell

2. **Motor Safety**
   - Current limiting on drivers
   - Emergency stop accessible
   - Soft-start for arm movements

3. **Mechanical Safety**
   - Arm movement limits in software
   - Collision avoidance
   - Secure mounting of all components

## Testing Procedure

1. Test each Arduino individually via serial monitor
2. Verify motor directions (forward/backward)
3. Calibrate arm servo limits
4. Test endoscope deployment/retraction
5. Verify camera feeds
6. Full system integration test
