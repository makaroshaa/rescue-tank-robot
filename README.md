# Rescue Tank Robot - Search and Rescue Autonomous System

An autonomous search and rescue robot designed for earthquake disaster response. The robot navigates debris fields, clears rubble using a 5-DOF robotic arm, and detects trapped survivors using thermal imaging.

## Features

- **Tank Locomotion**: 4-wheel tank drive for navigating rough terrain
- **5-DOF Robotic Arm**: Debris clearing and manipulation
- **Thermal Endoscope**: Deployable camera system with thermal imaging for survivor detection
- **Advanced Computer Vision**: Classical CV algorithms for debris detection (no YOLO/ML training required)
- **Autonomous Operation**: Can operate independently when server connection is lost
- **Real-time Control**: WebSocket-based communication for low-latency remote control

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         SERVER (Django)                         │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐  │
│  │   REST API   │  │  WebSocket   │  │   Computer Vision    │  │
│  │   Endpoints  │  │   Control    │  │      Engine          │  │
│  └──────────────┘  └──────────────┘  └──────────────────────┘  │
└─────────────────────────────────────────────────────────────────┘
                              │ WiFi
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                      RASPBERRY PI                                │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐  │
│  │   Camera     │  │  WebSocket   │  │   Arduino Serial     │  │
│  │   Manager    │  │   Client     │  │     Interface        │  │
│  └──────────────┘  └──────────────┘  └──────────────────────┘  │
└─────────────────────────────────────────────────────────────────┘
         │                    │                    │
         ▼                    ▼                    ▼
    ┌─────────┐         ┌─────────┐          ┌─────────┐
    │ Cameras │         │  USB    │          │  USB    │
    │ (x3)    │         │ Serial  │          │ Serial  │
    └─────────┘         └─────────┘          └─────────┘
                              │
        ┌─────────────────────┼─────────────────────┐
        │                     │                     │
        ▼                     ▼                     ▼
┌───────────────┐  ┌───────────────┐  ┌───────────────┐  ┌───────────────┐
│  Arduino #1   │  │  Arduino #2   │  │  Arduino #3   │  │  Arduino #4   │
│  Tank Motors  │  │  Robot Arm    │  │  Endoscope    │  │  Main Control │
│  (4 DC Motors)│  │  (5 Servos)   │  │  (3 Motors)   │  │  (Sensors)    │
└───────────────┘  └───────────────┘  └───────────────┘  └───────────────┘
```

## Directory Structure

```
rescue-tank-robot/
├── server/                     # Django REST Framework backend
│   ├── manage.py
│   ├── requirements.txt
│   └── rescue_robot/
│       ├── api/               # REST API endpoints
│       ├── control/           # WebSocket consumers
│       └── cv_engine/         # Computer Vision algorithms
│           ├── algorithms/    # Edge detection, contour analysis
│           └── thermal/       # Thermal image processing
│
├── raspberry_pi/              # Raspberry Pi client code
│   ├── main.py               # Main controller
│   ├── arduino_interface.py  # Arduino serial communication
│   ├── camera_manager.py     # Camera handling
│   ├── websocket_client.py   # Server communication
│   └── autonomous_controller.py  # Autonomous mode
│
├── arduino/                   # Arduino firmware
│   ├── tank_motors/          # Tank locomotion (4 DC motors)
│   ├── robot_arm/            # 5-DOF robotic arm
│   ├── endoscope/            # Endoscope deployment
│   └── main_controller/      # System monitoring
│
└── docs/                      # Documentation
```

## Hardware Requirements

### Server
- Any computer with Python 3.10+
- Network connectivity to robot

### Robot
- Raspberry Pi 4 (4GB+ recommended)
- 4x Arduino Mega 2560 (or compatible)
- 4x DC motors with encoders + motor drivers (L298N)
- 5x Servo motors (MG996R or similar)
- Linear actuator for endoscope
- USB camera (main)
- USB endoscope camera
- Thermal camera (FLIR Lepton or similar)
- 4S LiPo battery

## Installation

### Server Setup

```bash
cd server
python -m venv venv
source venv/bin/activate  # Windows: venv\Scripts\activate
pip install -r requirements.txt
python manage.py migrate
python manage.py runserver 0.0.0.0:8000
```

### Raspberry Pi Setup

```bash
cd raspberry_pi
python -m venv venv
source venv/bin/activate
pip install -r requirements.txt
cp config.env .env
# Edit .env with your configuration
python main.py
```

### Arduino Setup

Upload each firmware to corresponding Arduino:
1. `arduino/tank_motors/tank_motors.ino` → Arduino #1
2. `arduino/robot_arm/robot_arm.ino` → Arduino #2
3. `arduino/endoscope/endoscope.ino` → Arduino #3
4. `arduino/main_controller/main_controller.ino` → Arduino #4

## API Endpoints

### Robot Control
- `POST /api/tank/move/` - Move tank
- `POST /api/tank/stop/` - Stop tank
- `POST /api/arm/move/` - Move arm to position
- `POST /api/arm/grab/` - Execute grab sequence
- `POST /api/endoscope/deploy/` - Deploy endoscope
- `POST /api/endoscope/retract/` - Retract endoscope

### Vision Processing
- `POST /api/vision/debris/` - Analyze image for debris
- `POST /api/vision/thermal/` - Analyze thermal image for humans

### Mission Control
- `POST /api/mission/start/` - Start rescue mission
- `POST /api/mission/auto/` - Start autonomous mission
- `POST /api/mission/stop/` - Stop current mission

## Computer Vision Algorithms

The CV engine uses classical computer vision techniques (no ML training required):

1. **Multi-scale Edge Detection**: Combines Canny, Sobel, and LoG
2. **Contour Analysis**: Watershed segmentation, shape descriptors
3. **Texture Analysis**: GLCM, LBP, Gabor filters for material classification
4. **Monocular Depth Estimation**: Size/defocus/texture gradient cues
5. **Thermal Analysis**: Human body temperature detection (35-42°C)

## Serial Protocol

Commands are sent as text strings terminated with newline:

```
# Tank Motors
MOVE:forward:128:1000   # Move forward at speed 128 for 1000ms
STOP                     # Stop all motors

# Robot Arm
MOVE:90,90,90,90,90     # Set joint angles
GRAB:100,200,300:medium # Grab at position
HOME                     # Return to home position

# Endoscope
DEPLOY:50:0             # Deploy to 50cm depth, 0° rotation
RETRACT                  # Retract to home
SCAN:spiral             # Perform spiral scan
```

## Safety Features

- Emergency stop (ESTOP) command stops all motors immediately
- Autonomous fallback mode when server connection lost
- Battery monitoring with low-voltage warning
- Current limiting on motor drivers

## License

MIT License - See LICENSE file

## Team

Rescue Robotics Team - Earthquake Response Robotics Olympiad Project
