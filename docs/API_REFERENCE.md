# API Reference

## Base URL
```
http://<server-ip>:8000/api/
```

## WebSocket Endpoints
```
ws://<server-ip>:8000/ws/robot/   # Robot control
ws://<server-ip>:8000/ws/video/   # Video streaming
ws://<server-ip>:8000/ws/thermal/ # Thermal streaming
```

---

## REST API Endpoints

### Robot Status

#### GET /api/status/
Get current robot status including all subsystems.

**Response:**
```json
{
  "status": "operational",
  "subsystems": {
    "tank_motors": {"moving": false, "direction": "stopped", "speed": 0},
    "robot_arm": {"angles": [90, 90, 90, 90, 90], "moving": false, "gripper_closed": false},
    "endoscope": {"deployed": false, "depth": 0, "angle": 0},
    "cameras": {"main_camera": true, "endoscope_camera": false, "thermal_camera": false}
  },
  "battery_level": 85.5,
  "connection": true
}
```

---

### Tank Control

#### POST /api/tank/move/
Move tank in specified direction.

**Request:**
```json
{
  "direction": "forward",  // forward, backward, left, right, rotate_cw, rotate_ccw
  "speed": 128,            // 0-255
  "duration": 1000         // ms, 0 = continuous
}
```

**Response:**
```json
{
  "success": true,
  "response": "OK:MOVING"
}
```

#### POST /api/tank/stop/
Emergency stop tank movement.

**Response:**
```json
{
  "success": true,
  "response": "OK:STOPPED"
}
```

---

### Robot Arm Control

#### POST /api/arm/move/
Move arm to specified joint angles.

**Request:**
```json
{
  "angles": [90, 90, 90, 90, 90]  // [base, shoulder, elbow, wrist, gripper]
}
```

**Response:**
```json
{
  "success": true,
  "response": "OK:MOVING"
}
```

#### POST /api/arm/grab/
Execute grab sequence at specified position.

**Request:**
```json
{
  "position": {"x": 100, "y": 200, "z": 300},
  "size": "medium"  // small, medium, large
}
```

**Response:**
```json
{
  "success": true,
  "response": "OK:GRABBED"
}
```

#### POST /api/arm/home/
Return arm to home position.

**Response:**
```json
{
  "success": true,
  "response": "OK:GOING_HOME"
}
```

---

### Endoscope Control

#### POST /api/endoscope/deploy/
Deploy endoscope into debris.

**Request:**
```json
{
  "depth": 50,   // cm
  "angle": 0     // degrees
}
```

**Response:**
```json
{
  "success": true,
  "response": "OK:DEPLOYING"
}
```

#### POST /api/endoscope/retract/
Retract endoscope to safe position.

**Response:**
```json
{
  "success": true,
  "response": "OK:RETRACTING"
}
```

#### POST /api/endoscope/scan/
Perform thermal scan with endoscope.

**Request:**
```json
{
  "pattern": "spiral"  // spiral, linear, sweep
}
```

**Response:**
```json
{
  "success": true,
  "response": "OK:SCANNING"
}
```

---

### Vision Processing

#### POST /api/vision/process/
Full CV pipeline processing.

**Request:**
```json
{
  "image": "<base64-encoded-image>"
}
```

**Response:**
```json
{
  "debris_detected": true,
  "debris_count": 3,
  "debris_objects": [...],
  "recommended_actions": [...]
}
```

#### POST /api/vision/debris/
Detect debris for arm manipulation.

**Request:**
```json
{
  "image": "<base64-encoded-image>"
}
```

**Response:**
```json
{
  "debris_objects": [
    {
      "id": 0,
      "center_x": 320.5,
      "center_y": 240.3,
      "width": 150.0,
      "height": 120.0,
      "area": 15000.0,
      "estimated_depth_cm": 45.2,
      "graspable": true,
      "recommended_grip": "parallel",
      "estimated_weight": "medium",
      "confidence": 0.85
    }
  ],
  "arm_commands": [
    {
      "angles": [95, 75, 120, 85, 60],
      "reachable": true
    }
  ],
  "processing_time_ms": 125.4
}
```

#### POST /api/vision/thermal/
Analyze thermal image for human detection.

**Request:**
```json
{
  "thermal_image": "<base64-encoded-thermal-image>"
}
```

**Response:**
```json
{
  "human_detected": true,
  "heat_signatures": [
    {
      "id": 0,
      "center_x": 280.0,
      "center_y": 200.0,
      "temperature": 37.2,
      "is_human_likely": true,
      "confidence": 0.92
    }
  ],
  "max_temperature": 37.5,
  "alert_level": "critical",
  "recommended_action": "STOP_IMMEDIATELY - Possible survivor detected."
}
```

---

### Mission Control

#### POST /api/mission/start/
Start rescue mission.

**Request:**
```json
{
  "type": "search",  // search, clear, rescue
  "area": {"x_min": 0, "x_max": 100, "y_min": 0, "y_max": 100}  // optional
}
```

**Response:**
```json
{
  "success": true,
  "message": "Mission started"
}
```

#### POST /api/mission/auto/
Start fully autonomous mission.

**Request:**
```json
{
  "config": {
    "priority": "thorough",  // speed, thorough, balanced
    "human_detection_sensitivity": 0.8
  }
}
```

**Response:**
```json
{
  "success": true,
  "message": "Autonomous mission started"
}
```

#### POST /api/mission/stop/
Stop current mission.

**Response:**
```json
{
  "success": true,
  "message": "Mission stopped"
}
```

---

## WebSocket Protocol

### Robot Control WebSocket

Connect: `ws://<server-ip>:8000/ws/robot/`

#### Send Command
```json
{
  "action": "move_tank",
  "params": {
    "direction": "forward",
    "speed": 128
  }
}
```

#### Receive Response
```json
{
  "type": "response",
  "action": "move_tank",
  "result": {"success": true}
}
```

#### Available Actions
- `move_tank`
- `stop_tank`
- `move_arm`
- `arm_home`
- `grab`
- `deploy_endoscope`
- `retract_endoscope`
- `emergency_stop`
- `get_status`

---

## Error Responses

All endpoints return errors in this format:

```json
{
  "error": "Description of error",
  "success": false
}
```

Common HTTP status codes:
- `200` - Success
- `400` - Bad Request (invalid parameters)
- `404` - Not Found
- `500` - Server Error
