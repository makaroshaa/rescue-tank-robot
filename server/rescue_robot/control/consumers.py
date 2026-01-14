"""
WebSocket Consumers for Real-Time Robot Control.

Handles:
- Real-time control commands
- Video streaming from robot cameras
- Thermal camera streaming
- Status updates
"""

import json
import asyncio
from channels.generic.websocket import AsyncWebsocketConsumer
from .robot_controller import RobotController


class RobotControlConsumer(AsyncWebsocketConsumer):
    """
    WebSocket consumer for real-time robot control.

    Provides low-latency bidirectional communication for:
    - Movement commands
    - Arm control
    - Emergency stops
    - Status updates
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.robot_controller = RobotController()

    async def connect(self):
        """Handle WebSocket connection."""
        await self.accept()
        await self.send(json.dumps({
            'type': 'connected',
            'message': 'Robot control WebSocket connected',
        }))

    async def disconnect(self, close_code):
        """Handle WebSocket disconnection."""
        # Emergency stop on disconnect
        self.robot_controller.emergency_stop()

    async def receive(self, text_data):
        """
        Handle incoming commands.

        Command format:
        {
            "action": "move_tank" | "move_arm" | "endoscope" | "stop",
            "params": { ... }
        }
        """
        try:
            data = json.loads(text_data)
            action = data.get('action')
            params = data.get('params', {})

            result = await self._handle_action(action, params)

            await self.send(json.dumps({
                'type': 'response',
                'action': action,
                'result': result,
            }))

        except json.JSONDecodeError:
            await self.send(json.dumps({
                'type': 'error',
                'message': 'Invalid JSON',
            }))
        except Exception as e:
            await self.send(json.dumps({
                'type': 'error',
                'message': str(e),
            }))

    async def _handle_action(self, action: str, params: dict) -> dict:
        """Route action to appropriate handler."""
        handlers = {
            'move_tank': self._handle_move_tank,
            'stop_tank': self._handle_stop_tank,
            'move_arm': self._handle_move_arm,
            'arm_home': self._handle_arm_home,
            'grab': self._handle_grab,
            'deploy_endoscope': self._handle_deploy_endoscope,
            'retract_endoscope': self._handle_retract_endoscope,
            'emergency_stop': self._handle_emergency_stop,
            'get_status': self._handle_get_status,
        }

        handler = handlers.get(action)
        if handler:
            return await handler(params)
        else:
            return {'error': f'Unknown action: {action}'}

    async def _handle_move_tank(self, params: dict) -> dict:
        """Handle tank movement command."""
        direction = params.get('direction')
        speed = params.get('speed', 128)
        return self.robot_controller.move_tank(direction, speed)

    async def _handle_stop_tank(self, params: dict) -> dict:
        """Handle tank stop command."""
        return self.robot_controller.stop_tank()

    async def _handle_move_arm(self, params: dict) -> dict:
        """Handle arm movement command."""
        angles = params.get('angles')
        return self.robot_controller.move_arm(angles)

    async def _handle_arm_home(self, params: dict) -> dict:
        """Handle arm home command."""
        return self.robot_controller.arm_home()

    async def _handle_grab(self, params: dict) -> dict:
        """Handle grab command."""
        position = params.get('position')
        size = params.get('size', 'medium')
        return self.robot_controller.execute_grab(position, size)

    async def _handle_deploy_endoscope(self, params: dict) -> dict:
        """Handle endoscope deployment."""
        depth = params.get('depth', 50)
        angle = params.get('angle', 0)
        return self.robot_controller.deploy_endoscope(depth, angle)

    async def _handle_retract_endoscope(self, params: dict) -> dict:
        """Handle endoscope retraction."""
        return self.robot_controller.retract_endoscope()

    async def _handle_emergency_stop(self, params: dict) -> dict:
        """Handle emergency stop."""
        return self.robot_controller.emergency_stop()

    async def _handle_get_status(self, params: dict) -> dict:
        """Handle status request."""
        return {
            'tank': self.robot_controller.get_tank_status(),
            'arm': self.robot_controller.get_arm_status(),
            'endoscope': self.robot_controller.get_endoscope_status(),
            'cameras': self.robot_controller.get_camera_status(),
            'battery': self.robot_controller.get_battery_level(),
        }


class VideoStreamConsumer(AsyncWebsocketConsumer):
    """WebSocket consumer for main camera video streaming."""

    async def connect(self):
        await self.accept()

    async def disconnect(self, close_code):
        pass

    async def receive(self, text_data):
        """Handle incoming video frame requests or configs."""
        pass


class ThermalStreamConsumer(AsyncWebsocketConsumer):
    """WebSocket consumer for thermal camera streaming."""

    async def connect(self):
        await self.accept()

    async def disconnect(self, close_code):
        pass

    async def receive(self, text_data):
        """Handle incoming thermal frame requests."""
        pass
