"""
Robot Controller - Central Control Interface.

This module provides the main interface for controlling all robot subsystems:
- Tank locomotion (4 motors via Arduino)
- Robotic arm (5-DOF, servo motors via Arduino)
- Endoscope deployment (3 motors via Arduino)
- Camera systems

Communicates with Raspberry Pi which relays commands to Arduinos.

Author: Rescue Robotics Team
"""

import json
import time
import asyncio
from typing import Dict, List, Optional, Tuple
from dataclasses import dataclass, field
import websockets
from django.conf import settings


@dataclass
class RobotState:
    """Current state of robot subsystems."""
    # Tank state
    tank_moving: bool = False
    tank_direction: str = 'stopped'
    tank_speed: int = 0

    # Arm state
    arm_angles: List[float] = field(default_factory=lambda: [90, 90, 90, 90, 90])
    arm_moving: bool = False
    gripper_closed: bool = False

    # Endoscope state
    endoscope_deployed: bool = False
    endoscope_depth: float = 0
    endoscope_angle: float = 0

    # Connection state
    rpi_connected: bool = False
    arduinos_connected: Dict[str, bool] = field(default_factory=dict)

    # Battery
    battery_level: float = 100.0


class RobotController:
    """
    Central controller for rescue robot systems.

    Manages communication with Raspberry Pi and coordinates
    all robot subsystems for rescue operations.
    """

    def __init__(self):
        """Initialize robot controller."""
        self.state = RobotState()
        self.config = getattr(settings, 'ROBOT_CONFIG', {})

        # Connection settings
        self.rpi_host = self.config.get('RASPBERRY_PI_HOST', '192.168.1.100')
        self.rpi_port = self.config.get('RASPBERRY_PI_PORT', 8765)
        self.rpi_ws_url = f"ws://{self.rpi_host}:{self.rpi_port}"

        # Arm configuration
        self.arm_home_position = self.config.get(
            'ARM_HOME_POSITION', [90, 90, 90, 90, 90]
        )
        self.arm_min_angles = self.config.get(
            'ARM_MIN_ANGLES', [0, 15, 0, 0, 0]
        )
        self.arm_max_angles = self.config.get(
            'ARM_MAX_ANGLES', [180, 165, 180, 180, 180]
        )

        # Mission state
        self.mission_active = False
        self.mission_type = None

    async def _send_to_rpi(self, command: Dict) -> Dict:
        """
        Send command to Raspberry Pi via WebSocket.

        Args:
            command: Command dictionary to send

        Returns:
            Response from Raspberry Pi
        """
        try:
            async with websockets.connect(self.rpi_ws_url) as ws:
                await ws.send(json.dumps(command))
                response = await asyncio.wait_for(ws.recv(), timeout=5.0)
                return json.loads(response)
        except Exception as e:
            return {'error': str(e), 'success': False}

    def _send_sync(self, command: Dict) -> Dict:
        """Synchronous wrapper for sending commands."""
        try:
            loop = asyncio.get_event_loop()
        except RuntimeError:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)

        return loop.run_until_complete(self._send_to_rpi(command))

    # ==================== Tank Control ====================

    def move_tank(self, direction: str, speed: int = 128, duration: int = 0) -> Dict:
        """
        Move tank in specified direction.

        Args:
            direction: forward, backward, left, right, rotate_cw, rotate_ccw
            speed: Motor speed (0-255)
            duration: Movement duration in ms (0 = continuous)

        Returns:
            Result dictionary
        """
        # Validate inputs
        valid_directions = ['forward', 'backward', 'left', 'right', 'rotate_cw', 'rotate_ccw']
        if direction not in valid_directions:
            return {'error': f'Invalid direction. Use: {valid_directions}', 'success': False}

        speed = max(0, min(255, speed))

        command = {
            'target': 'tank',
            'action': 'move',
            'params': {
                'direction': direction,
                'speed': speed,
                'duration': duration,
            }
        }

        result = self._send_sync(command)

        if result.get('success', False):
            self.state.tank_moving = True
            self.state.tank_direction = direction
            self.state.tank_speed = speed

        return result

    def stop_tank(self) -> Dict:
        """Stop all tank motors immediately."""
        command = {
            'target': 'tank',
            'action': 'stop',
        }

        result = self._send_sync(command)

        self.state.tank_moving = False
        self.state.tank_direction = 'stopped'
        self.state.tank_speed = 0

        return result

    def get_tank_status(self) -> Dict:
        """Get current tank status."""
        return {
            'moving': self.state.tank_moving,
            'direction': self.state.tank_direction,
            'speed': self.state.tank_speed,
        }

    # ==================== Arm Control ====================

    def move_arm(self, angles: List[float]) -> Dict:
        """
        Move robotic arm to specified joint angles.

        Args:
            angles: List of 5 joint angles [base, shoulder, elbow, wrist, gripper]

        Returns:
            Result dictionary
        """
        if len(angles) != 5:
            return {'error': 'Must provide exactly 5 angles', 'success': False}

        # Clamp angles to valid ranges
        clamped_angles = []
        for i, angle in enumerate(angles):
            clamped = max(self.arm_min_angles[i], min(self.arm_max_angles[i], angle))
            clamped_angles.append(clamped)

        command = {
            'target': 'arm',
            'action': 'move',
            'params': {
                'angles': clamped_angles,
            }
        }

        result = self._send_sync(command)

        if result.get('success', False):
            self.state.arm_angles = clamped_angles
            self.state.arm_moving = True

        return result

    def arm_home(self) -> Dict:
        """Return arm to home position."""
        return self.move_arm(self.arm_home_position)

    def execute_grab(self, position: Dict, size: str = 'medium') -> Dict:
        """
        Execute grab sequence for debris at specified position.

        This performs a multi-step grab operation:
        1. Position arm above target
        2. Open gripper
        3. Lower to target
        4. Close gripper
        5. Lift

        Args:
            position: Target position {x, y, z} in mm
            size: Debris size (small, medium, large)

        Returns:
            Result dictionary
        """
        command = {
            'target': 'arm',
            'action': 'grab_sequence',
            'params': {
                'position': position,
                'size': size,
            }
        }

        result = self._send_sync(command)

        if result.get('success', False):
            self.state.gripper_closed = True

        return result

    def release(self) -> Dict:
        """Release grabbed object."""
        # Open gripper
        current_angles = self.state.arm_angles.copy()
        current_angles[4] = 180  # Fully open gripper

        result = self.move_arm(current_angles)

        if result.get('success', False):
            self.state.gripper_closed = False

        return result

    def get_arm_status(self) -> Dict:
        """Get current arm status."""
        return {
            'angles': self.state.arm_angles,
            'moving': self.state.arm_moving,
            'gripper_closed': self.state.gripper_closed,
        }

    # ==================== Endoscope Control ====================

    def deploy_endoscope(self, depth: float = 50, angle: float = 0) -> Dict:
        """
        Deploy endoscope into debris.

        Args:
            depth: Deployment depth in cm
            angle: Rotation angle in degrees

        Returns:
            Result dictionary
        """
        command = {
            'target': 'endoscope',
            'action': 'deploy',
            'params': {
                'depth': depth,
                'angle': angle,
            }
        }

        result = self._send_sync(command)

        if result.get('success', False):
            self.state.endoscope_deployed = True
            self.state.endoscope_depth = depth
            self.state.endoscope_angle = angle

        return result

    def retract_endoscope(self) -> Dict:
        """Retract endoscope to safe position."""
        command = {
            'target': 'endoscope',
            'action': 'retract',
        }

        result = self._send_sync(command)

        if result.get('success', False):
            self.state.endoscope_deployed = False
            self.state.endoscope_depth = 0
            self.state.endoscope_angle = 0

        return result

    def endoscope_thermal_scan(self, pattern: str = 'spiral') -> Dict:
        """
        Perform thermal scan with endoscope.

        Args:
            pattern: Scan pattern (spiral, linear, sweep)

        Returns:
            Scan results with thermal data
        """
        command = {
            'target': 'endoscope',
            'action': 'thermal_scan',
            'params': {
                'pattern': pattern,
            }
        }

        return self._send_sync(command)

    def get_endoscope_status(self) -> Dict:
        """Get current endoscope status."""
        return {
            'deployed': self.state.endoscope_deployed,
            'depth': self.state.endoscope_depth,
            'angle': self.state.endoscope_angle,
        }

    # ==================== Camera Control ====================

    def get_camera_status(self) -> Dict:
        """Get status of all cameras."""
        return {
            'main_camera': True,
            'endoscope_camera': self.state.endoscope_deployed,
            'thermal_camera': self.state.endoscope_deployed,
        }

    # ==================== System Control ====================

    def emergency_stop(self) -> Dict:
        """Emergency stop all systems."""
        command = {
            'target': 'all',
            'action': 'emergency_stop',
        }

        result = self._send_sync(command)

        # Update all states to stopped
        self.state.tank_moving = False
        self.state.tank_direction = 'stopped'
        self.state.tank_speed = 0
        self.state.arm_moving = False

        return {'success': True, 'message': 'Emergency stop executed'}

    def send_command(self, target: str, command: str) -> Dict:
        """
        Send raw command to specific Arduino.

        Args:
            target: Arduino target (tank, arm, endoscope, main)
            command: Raw command string

        Returns:
            Result dictionary
        """
        cmd = {
            'target': target,
            'action': 'raw',
            'params': {
                'command': command,
            }
        }

        return self._send_sync(cmd)

    def is_connected(self) -> bool:
        """Check if connected to Raspberry Pi."""
        return self.state.rpi_connected

    def get_battery_level(self) -> float:
        """Get robot battery level."""
        # In real implementation, this would query the robot
        return self.state.battery_level

    # ==================== Mission Control ====================

    def start_mission(self, mission_type: str, area: Optional[Dict] = None) -> Dict:
        """
        Start rescue mission.

        Args:
            mission_type: Type of mission (search, clear, rescue)
            area: Optional area bounds for mission

        Returns:
            Result dictionary
        """
        if self.mission_active:
            return {'error': 'Mission already active', 'success': False}

        self.mission_active = True
        self.mission_type = mission_type

        command = {
            'target': 'mission',
            'action': 'start',
            'params': {
                'type': mission_type,
                'area': area,
            }
        }

        return self._send_sync(command)

    def stop_mission(self) -> Dict:
        """Stop current mission."""
        self.mission_active = False
        self.mission_type = None

        # Stop all movement
        self.stop_tank()

        command = {
            'target': 'mission',
            'action': 'stop',
        }

        return self._send_sync(command)

    def start_autonomous_mission(self, config: Dict) -> Dict:
        """
        Start fully autonomous rescue mission.

        The robot will:
        1. Systematically search the area
        2. Detect and clear debris
        3. Deploy endoscope when potential survivors detected
        4. Report findings to command center

        Args:
            config: Mission configuration

        Returns:
            Result dictionary
        """
        if self.mission_active:
            return {'error': 'Mission already active', 'success': False}

        self.mission_active = True
        self.mission_type = 'autonomous'

        command = {
            'target': 'mission',
            'action': 'autonomous',
            'params': config,
        }

        return self._send_sync(command)
