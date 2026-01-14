"""
Arduino Serial Interface Manager.

Handles serial communication with 4 Arduino controllers:
1. Tank Motors Arduino - Controls tank locomotion (4 DC motors)
2. Robot Arm Arduino - Controls 5-DOF robotic arm (5 servos)
3. Endoscope Arduino - Controls endoscope deployment (3 motors)
4. Main Controller Arduino - System monitoring, battery, aux functions

Author: Rescue Robotics Team
"""

import asyncio
import serial
import serial.tools.list_ports
import logging
from typing import Dict, Optional
from dataclasses import dataclass

logger = logging.getLogger('ArduinoInterface')


@dataclass
class ArduinoDevice:
    """Represents an Arduino device."""
    name: str
    port: str
    serial_conn: Optional[serial.Serial] = None
    connected: bool = False
    baud_rate: int = 115200


class ArduinoManager:
    """
    Manager for multiple Arduino serial connections.

    Handles:
    - Connection/reconnection to Arduinos
    - Command sending and response receiving
    - Status monitoring
    - Error recovery
    """

    def __init__(self, port_config: Dict[str, str]):
        """
        Initialize Arduino manager.

        Args:
            port_config: Dictionary mapping Arduino names to serial ports
                        {'tank': '/dev/ttyUSB0', 'arm': '/dev/ttyUSB1', ...}
        """
        self.arduinos: Dict[str, ArduinoDevice] = {}

        for name, port in port_config.items():
            self.arduinos[name] = ArduinoDevice(
                name=name,
                port=port,
                baud_rate=115200
            )

        self._command_lock = asyncio.Lock()

    async def connect_all(self):
        """Connect to all configured Arduinos."""
        logger.info("Connecting to all Arduinos...")

        for name, arduino in self.arduinos.items():
            await self._connect_arduino(arduino)

        connected = sum(1 for a in self.arduinos.values() if a.connected)
        logger.info(f"Connected to {connected}/{len(self.arduinos)} Arduinos")

    async def _connect_arduino(self, arduino: ArduinoDevice) -> bool:
        """
        Connect to a single Arduino.

        Args:
            arduino: Arduino device to connect

        Returns:
            True if connected successfully
        """
        try:
            arduino.serial_conn = serial.Serial(
                port=arduino.port,
                baudrate=arduino.baud_rate,
                timeout=1.0,
                write_timeout=1.0
            )

            # Wait for Arduino to reset
            await asyncio.sleep(2)

            # Clear any startup messages
            arduino.serial_conn.reset_input_buffer()

            # Send handshake
            arduino.serial_conn.write(b'PING\n')
            response = arduino.serial_conn.readline().decode().strip()

            if response == 'PONG':
                arduino.connected = True
                logger.info(f"Connected to {arduino.name} on {arduino.port}")
                return True
            else:
                logger.warning(f"Handshake failed for {arduino.name}: {response}")
                return False

        except serial.SerialException as e:
            logger.error(f"Failed to connect to {arduino.name}: {e}")
            arduino.connected = False
            return False

    async def disconnect_all(self):
        """Disconnect from all Arduinos."""
        for arduino in self.arduinos.values():
            if arduino.serial_conn and arduino.serial_conn.is_open:
                try:
                    arduino.serial_conn.close()
                except:
                    pass
                arduino.connected = False

        logger.info("Disconnected from all Arduinos")

    async def send_command(
        self,
        target: str,
        command: str,
        timeout: float = 2.0
    ) -> str:
        """
        Send command to specific Arduino and get response.

        Args:
            target: Arduino name ('tank', 'arm', 'endoscope', 'main')
            command: Command string to send
            timeout: Response timeout in seconds

        Returns:
            Response string from Arduino
        """
        arduino = self.arduinos.get(target)

        if not arduino:
            raise ValueError(f"Unknown Arduino target: {target}")

        if not arduino.connected or not arduino.serial_conn:
            # Try to reconnect
            if not await self._connect_arduino(arduino):
                raise ConnectionError(f"Arduino {target} not connected")

        async with self._command_lock:
            try:
                # Clear input buffer
                arduino.serial_conn.reset_input_buffer()

                # Send command
                cmd_bytes = (command + '\n').encode()
                arduino.serial_conn.write(cmd_bytes)

                logger.debug(f"Sent to {target}: {command}")

                # Read response
                arduino.serial_conn.timeout = timeout
                response = arduino.serial_conn.readline().decode().strip()

                logger.debug(f"Response from {target}: {response}")

                return response

            except serial.SerialException as e:
                logger.error(f"Serial error with {target}: {e}")
                arduino.connected = False
                raise

    async def emergency_stop_all(self):
        """Send emergency stop to all Arduinos."""
        logger.warning("EMERGENCY STOP - All systems")

        for name, arduino in self.arduinos.items():
            try:
                if arduino.connected and arduino.serial_conn:
                    arduino.serial_conn.write(b'ESTOP\n')
            except Exception as e:
                logger.error(f"Emergency stop failed for {name}: {e}")

    async def get_all_status(self) -> Dict[str, Dict]:
        """Get status from all Arduinos."""
        status = {}

        for name, arduino in self.arduinos.items():
            if arduino.connected:
                try:
                    response = await self.send_command(name, 'STATUS', timeout=1.0)
                    status[name] = {
                        'connected': True,
                        'status': response,
                    }
                except Exception as e:
                    status[name] = {
                        'connected': False,
                        'error': str(e),
                    }
            else:
                status[name] = {
                    'connected': False,
                }

        return status

    def list_available_ports(self) -> list:
        """List all available serial ports."""
        ports = serial.tools.list_ports.comports()
        return [
            {
                'port': p.device,
                'description': p.description,
                'hwid': p.hwid,
            }
            for p in ports
        ]


class ArduinoProtocol:
    """
    Protocol definitions for Arduino communication.

    Command format: COMMAND:PARAM1:PARAM2:...
    Response format: OK:DATA or ERROR:MESSAGE
    """

    # Tank commands
    TANK_MOVE = 'MOVE'  # MOVE:direction:speed:duration
    TANK_STOP = 'STOP'
    TANK_STATUS = 'STATUS'

    # Arm commands
    ARM_MOVE = 'MOVE'  # MOVE:angle1,angle2,angle3,angle4,angle5
    ARM_HOME = 'HOME'
    ARM_GRAB = 'GRAB'  # GRAB:x,y,z:size
    ARM_RELEASE = 'RELEASE'
    ARM_STATUS = 'STATUS'

    # Endoscope commands
    ENDOSCOPE_DEPLOY = 'DEPLOY'  # DEPLOY:depth:angle
    ENDOSCOPE_RETRACT = 'RETRACT'
    ENDOSCOPE_SCAN = 'SCAN'  # SCAN:pattern
    ENDOSCOPE_STATUS = 'STATUS'

    # System commands
    PING = 'PING'
    ESTOP = 'ESTOP'
    BATTERY = 'BATTERY'
    RESET = 'RESET'
