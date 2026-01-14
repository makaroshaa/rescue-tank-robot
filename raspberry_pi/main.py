#!/usr/bin/env python3
"""
Raspberry Pi Main Controller for Rescue Tank Robot.

This is the main program running on Raspberry Pi that:
1. Connects to the server via WebSocket
2. Manages serial communication with 4 Arduino controllers
3. Captures and streams video from cameras
4. Relays commands between server and Arduinos
5. Handles autonomous operations when disconnected

Author: Rescue Robotics Team
"""

import asyncio
import json
import logging
import os
from dotenv import load_dotenv

from arduino_interface import ArduinoManager
from camera_manager import CameraManager
from websocket_client import ServerConnection
from autonomous_controller import AutonomousController

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger('RescueRobotRPi')

# Load environment variables
load_dotenv()


class RescueRobotController:
    """
    Main controller for Raspberry Pi rescue robot system.

    Coordinates all subsystems:
    - Arduino communication (4 Arduinos)
    - Camera management (main, endoscope, thermal)
    - Server communication
    - Autonomous operation fallback
    """

    def __init__(self):
        """Initialize rescue robot controller."""
        # Configuration from environment
        self.server_url = os.getenv('SERVER_URL', 'ws://192.168.1.50:8000/ws/robot/')
        self.video_stream_url = os.getenv('VIDEO_STREAM_URL', 'ws://192.168.1.50:8000/ws/video/')

        # Arduino ports configuration
        self.arduino_ports = {
            'tank': os.getenv('ARDUINO_TANK_PORT', '/dev/ttyUSB0'),
            'arm': os.getenv('ARDUINO_ARM_PORT', '/dev/ttyUSB1'),
            'endoscope': os.getenv('ARDUINO_ENDOSCOPE_PORT', '/dev/ttyUSB2'),
            'main': os.getenv('ARDUINO_MAIN_PORT', '/dev/ttyUSB3'),
        }

        # Initialize subsystems
        self.arduino_manager = ArduinoManager(self.arduino_ports)
        self.camera_manager = CameraManager()
        self.server_connection = ServerConnection(self.server_url)
        self.autonomous_controller = AutonomousController(
            self.arduino_manager,
            self.camera_manager
        )

        # State
        self.running = False
        self.connected_to_server = False
        self.autonomous_mode = False

    async def start(self):
        """Start the robot controller."""
        logger.info("Starting Rescue Robot Controller...")

        self.running = True

        # Initialize Arduino connections
        await self.arduino_manager.connect_all()

        # Initialize cameras
        await self.camera_manager.initialize()

        # Start main loops
        await asyncio.gather(
            self._server_communication_loop(),
            self._video_streaming_loop(),
            self._health_monitoring_loop(),
            self._autonomous_fallback_loop(),
        )

    async def stop(self):
        """Stop the robot controller."""
        logger.info("Stopping Rescue Robot Controller...")

        self.running = False

        # Stop all motors
        await self.arduino_manager.emergency_stop_all()

        # Close connections
        await self.arduino_manager.disconnect_all()
        await self.camera_manager.shutdown()
        await self.server_connection.disconnect()

    async def _server_communication_loop(self):
        """
        Main loop for server communication.

        Maintains WebSocket connection to server and handles
        incoming commands and outgoing status updates.
        """
        while self.running:
            try:
                # Connect to server
                connected = await self.server_connection.connect()

                if connected:
                    self.connected_to_server = True
                    self.autonomous_mode = False
                    logger.info("Connected to server")

                    # Handle messages
                    async for message in self.server_connection.receive_messages():
                        if not self.running:
                            break

                        response = await self._handle_server_command(message)
                        await self.server_connection.send(response)

                else:
                    self.connected_to_server = False
                    logger.warning("Failed to connect to server, will retry...")

            except Exception as e:
                logger.error(f"Server communication error: {e}")
                self.connected_to_server = False

            # Reconnect delay
            if self.running:
                await asyncio.sleep(5)

    async def _handle_server_command(self, message: dict) -> dict:
        """
        Handle command from server.

        Routes commands to appropriate Arduino or system.
        """
        target = message.get('target')
        action = message.get('action')
        params = message.get('params', {})

        logger.debug(f"Handling command: {target}/{action}")

        try:
            if target == 'tank':
                return await self._handle_tank_command(action, params)
            elif target == 'arm':
                return await self._handle_arm_command(action, params)
            elif target == 'endoscope':
                return await self._handle_endoscope_command(action, params)
            elif target == 'mission':
                return await self._handle_mission_command(action, params)
            elif target == 'all':
                return await self._handle_system_command(action, params)
            else:
                return {'error': f'Unknown target: {target}', 'success': False}

        except Exception as e:
            logger.error(f"Command handling error: {e}")
            return {'error': str(e), 'success': False}

    async def _handle_tank_command(self, action: str, params: dict) -> dict:
        """Handle tank motor commands."""
        if action == 'move':
            direction = params.get('direction')
            speed = params.get('speed', 128)
            duration = params.get('duration', 0)

            # Build Arduino command
            cmd = f"MOVE:{direction}:{speed}:{duration}"
            response = await self.arduino_manager.send_command('tank', cmd)

            return {'success': True, 'response': response}

        elif action == 'stop':
            response = await self.arduino_manager.send_command('tank', 'STOP')
            return {'success': True, 'response': response}

        else:
            return {'error': f'Unknown tank action: {action}', 'success': False}

    async def _handle_arm_command(self, action: str, params: dict) -> dict:
        """Handle robotic arm commands."""
        if action == 'move':
            angles = params.get('angles', [90, 90, 90, 90, 90])
            angles_str = ','.join(str(int(a)) for a in angles)
            cmd = f"MOVE:{angles_str}"

            response = await self.arduino_manager.send_command('arm', cmd)
            return {'success': True, 'response': response}

        elif action == 'grab_sequence':
            position = params.get('position')
            size = params.get('size', 'medium')

            # Execute grab sequence
            cmd = f"GRAB:{position['x']},{position['y']},{position['z']}:{size}"
            response = await self.arduino_manager.send_command('arm', cmd)

            return {'success': True, 'response': response}

        else:
            return {'error': f'Unknown arm action: {action}', 'success': False}

    async def _handle_endoscope_command(self, action: str, params: dict) -> dict:
        """Handle endoscope commands."""
        if action == 'deploy':
            depth = params.get('depth', 50)
            angle = params.get('angle', 0)

            cmd = f"DEPLOY:{depth}:{angle}"
            response = await self.arduino_manager.send_command('endoscope', cmd)

            return {'success': True, 'response': response}

        elif action == 'retract':
            response = await self.arduino_manager.send_command('endoscope', 'RETRACT')
            return {'success': True, 'response': response}

        elif action == 'thermal_scan':
            pattern = params.get('pattern', 'spiral')
            cmd = f"SCAN:{pattern}"
            response = await self.arduino_manager.send_command('endoscope', cmd)

            return {'success': True, 'response': response}

        else:
            return {'error': f'Unknown endoscope action: {action}', 'success': False}

    async def _handle_mission_command(self, action: str, params: dict) -> dict:
        """Handle mission control commands."""
        if action == 'autonomous':
            self.autonomous_mode = True
            await self.autonomous_controller.start_autonomous_mission(params)
            return {'success': True, 'message': 'Autonomous mission started'}

        elif action == 'stop':
            self.autonomous_mode = False
            await self.autonomous_controller.stop()
            return {'success': True, 'message': 'Mission stopped'}

        else:
            return {'error': f'Unknown mission action: {action}', 'success': False}

    async def _handle_system_command(self, action: str, params: dict) -> dict:
        """Handle system-wide commands."""
        if action == 'emergency_stop':
            await self.arduino_manager.emergency_stop_all()
            self.autonomous_mode = False
            return {'success': True, 'message': 'Emergency stop executed'}

        else:
            return {'error': f'Unknown system action: {action}', 'success': False}

    async def _video_streaming_loop(self):
        """
        Video streaming loop.

        Captures frames from cameras and sends to server
        for CV processing.
        """
        while self.running:
            try:
                if self.connected_to_server:
                    # Capture frame from main camera
                    frame = await self.camera_manager.capture_main()

                    if frame is not None:
                        # Send to server for processing
                        await self.server_connection.send_video_frame(frame)

                await asyncio.sleep(1 / 30)  # 30 FPS

            except Exception as e:
                logger.error(f"Video streaming error: {e}")
                await asyncio.sleep(1)

    async def _health_monitoring_loop(self):
        """
        Health monitoring loop.

        Monitors system health and reports to server.
        """
        while self.running:
            try:
                status = {
                    'arduinos': await self.arduino_manager.get_all_status(),
                    'cameras': self.camera_manager.get_status(),
                    'battery': await self._get_battery_level(),
                    'cpu_temp': await self._get_cpu_temperature(),
                }

                if self.connected_to_server:
                    await self.server_connection.send_status(status)

                await asyncio.sleep(5)  # Every 5 seconds

            except Exception as e:
                logger.error(f"Health monitoring error: {e}")
                await asyncio.sleep(5)

    async def _autonomous_fallback_loop(self):
        """
        Autonomous fallback loop.

        If connection to server is lost for extended period,
        enter autonomous mode to continue rescue operations.
        """
        disconnected_time = 0
        fallback_threshold = 30  # seconds

        while self.running:
            try:
                if not self.connected_to_server:
                    disconnected_time += 1

                    if disconnected_time >= fallback_threshold and not self.autonomous_mode:
                        logger.warning("Server connection lost. Entering autonomous mode.")
                        self.autonomous_mode = True
                        await self.autonomous_controller.start_autonomous_mission({})

                else:
                    disconnected_time = 0

                await asyncio.sleep(1)

            except Exception as e:
                logger.error(f"Autonomous fallback error: {e}")
                await asyncio.sleep(1)

    async def _get_battery_level(self) -> float:
        """Get battery level from main Arduino."""
        try:
            response = await self.arduino_manager.send_command('main', 'BATTERY')
            return float(response.strip())
        except:
            return 0.0

    async def _get_cpu_temperature(self) -> float:
        """Get Raspberry Pi CPU temperature."""
        try:
            with open('/sys/class/thermal/thermal_zone0/temp', 'r') as f:
                temp = int(f.read().strip()) / 1000
                return temp
        except:
            return 0.0


async def main():
    """Main entry point."""
    controller = RescueRobotController()

    try:
        await controller.start()
    except KeyboardInterrupt:
        logger.info("Shutdown requested...")
    finally:
        await controller.stop()


if __name__ == '__main__':
    asyncio.run(main())
